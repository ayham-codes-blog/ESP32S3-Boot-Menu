// Boot_Menu/Boot_Menu.ino
#include <SPI.h>           // must stay above LovyanGFX (SPIClass on core 3.1.1)
#include <LovyanGFX.hpp>
#include <BleGamepad.h>
#include <time.h>
#include <sys/time.h>
// 0 = this sketch never reads or writes NVS; the clock survives soft reboots only.
#define BOOT_CLOCK_NVS 0
#if BOOT_CLOCK_NVS
#include "nvs.h"
#endif
#include "driver/gpio.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "usb/usb_host.h"   // ESP-IDF USB host stack (GPIO19 = D-, GPIO20 = D+)
#include "ps2.h"           // PS/2 keyboard and wheel mouse on GPIO 1/2 and 5/6

// Types live up here so the Arduino auto-generated prototypes can see them
enum NavCmd { NAV_UP, NAV_DOWN, NAV_LEFT, NAV_RIGHT, NAV_OK, NAV_BACK, NAV_CLOCK };
enum StoreState : uint8_t { ST_NONE, ST_READING, ST_READY, ST_UNREADABLE };
enum StoreId { STORE_SD = 0, STORE_USB = 1 };
struct StoreInfo {
  StoreState state;
  bool usedKnown;
  uint64_t total;     // bytes
  uint64_t used;      // bytes
  char fs[8];
};
typedef bool (*SectorReader)(uint32_t lba, uint8_t* out512);
struct BootEntry {
  char title[24];
  const esp_partition_t* part;   // NULL = built-in BLE pad
  bool empty;                    // unused slot that keeps Browser on page 2
};

// =====================================================================
//  SD CARD SLOT PINS  -  VERIFY THESE AGAINST YOUR WIRING
//  Set any pin to -1 to disable SD completely.
// =====================================================================
constexpr int PIN_SD_CS   = 10;
constexpr int PIN_SD_MOSI = 11;
constexpr int PIN_SD_MISO = 9;
constexpr int PIN_SD_SCK  = 13;   // <-- ASSUMED. Check which GPIO your module's SCK really uses.
constexpr uint32_t SD_SPI_HZ = 10000000;

// GPIOs that SD must never touch: PS/2, mic, amp, TFT, pads, USB, flash/PSRAM (26-37)
constexpr bool sdPinAllowed(int p) {
  return p == -1 || (p >= 0 && p <= 48 && p != 3 && p != 4 && p != 5 && p != 6 && p != 7 &&
         p != 12 && p != 1 && p != 2 && p != 8 && p != 14 && !(p >= 40 && p <= 42) && !(p >= 15 && p <= 20) && !(p >= 26 && p <= 37) && p != 39 && p != 47 && p != 48);
}
static_assert(sdPinAllowed(PIN_SD_CS) && sdPinAllowed(PIN_SD_MOSI) &&
              sdPinAllowed(PIN_SD_MISO) && sdPinAllowed(PIN_SD_SCK),
              "An SD pin collides with a reserved GPIO");

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel;
  lgfx::Bus_SPI       _bus;
  lgfx::Light_PWM     _light;
public:
  LGFX(void) {
    {
      auto cfg = _bus.config();
      cfg.spi_host   = SPI2_HOST;
      cfg.spi_mode   = 0;
      cfg.freq_write = 40000000;
      cfg.pin_sclk   = 48;
      cfg.pin_mosi   = 12;
      cfg.pin_miso   = -1;
      cfg.pin_dc     = 47;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs       = -1;
      cfg.pin_rst      = 3;
      cfg.panel_width  = 240;
      cfg.panel_height = 320;
      cfg.invert       = false;
      cfg.rgb_order    = false;
      _panel.config(cfg);
    }
    {
      auto cfg = _light.config();
      cfg.pin_bl      = 39;
      cfg.invert      = false;
      cfg.freq        = 44100;
      cfg.pwm_channel = 7;
      _light.config(cfg);
      _panel.setLight(&_light);
    }
    setPanel(&_panel);
  }
};

LGFX lcd;
// The UI is drawn into a PSRAM canvas so the mouse pointer can be moved without reading the panel.
// Without PSRAM it draws straight to the panel and the pointer is hidden.
static LGFX_Sprite canvas(&lcd);
static lgfx::LovyanGFX* ui = &lcd;
static bool uiDirty = true;
int appMode = 0;
static bool ps2PortB = false;        // PS/2 device on GPIO 5/6: Sega polling is disabled
static bool mousePresent = false;
static int mouseX = 160, mouseY = 120;

// Flicker-free pointer: it is composed into the canvas, only the changed rectangles are pushed,
// then the pixels under it are put back, so the canvas never keeps a pointer.
constexpr int CUR_W = 8, CUR_H = 11;

static void pushRegion(int x, int y) {
  lcd.setClipRect(x, y, CUR_W, CUR_H);
  canvas.pushSprite(0, 0);
  lcd.clearClipRect();
}

// Save-under pointer. Every draw function calls beginDraw() first, so nothing is ever painted over
// (or saved from) a canvas that still holds the pointer.
static uint16_t curUnder[CUR_W * CUR_H];
static int curX = 0, curY = 0;
static bool curInCanvas = false;

static void cursorRestore() {
  if (!curInCanvas) return;
  for (int j = 0; j < CUR_H; j++)
    for (int i = 0; i < CUR_W; i++) canvas.drawPixel(curX + i, curY + j, curUnder[j * CUR_W + i]);
  curInCanvas = false;
}

static void beginDraw() {
  cursorRestore();
  uiDirty = true;
}

// Call after every draw pass: the pointer is redrawn each time the screen changes or it moves
static void present() {
  static int oldX = -1, oldY = -1;
  if (ui != &canvas) return;
  bool show = mousePresent && appMode == 0;
  int x = show ? mouseX : -1, y = show ? mouseY : -1;
  if (!uiDirty && x == oldX && y == oldY) return;

  cursorRestore();
  if (show) {
    curX = x;
    curY = y;
    for (int j = 0; j < CUR_H; j++)
      for (int i = 0; i < CUR_W; i++) curUnder[j * CUR_W + i] = canvas.readPixel(x + i, y + j);
    canvas.fillTriangle(x, y, x, y + 10, x + 7, y + 7, TFT_WHITE);
    canvas.drawTriangle(x, y, x, y + 10, x + 7, y + 7, TFT_BLACK);
    curInCanvas = true;
  }

  lcd.startWrite();
  if (uiDirty) {
    canvas.pushSprite(0, 0);
  } else {
    if (oldX >= 0) pushRegion(oldX, oldY);      // erases the old pointer
    if (show) pushRegion(x, y);                 // draws the new one
  }
  lcd.endWrite();

  cursorRestore();
  oldX = x;
  oldY = y;
  uiDirty = false;
}
BleGamepad bleGamepad("PS1 & Sega BLE Pad", "Espressif", 100);

// =====================================================================
//  Storage status shared between the SD task, the USB task and the UI
// =====================================================================
static StoreInfo stores[2] = {};
static volatile uint32_t storeGen = 0;          // bumps on every change
static volatile bool storagePaused = false;     // true while in BLE pad mode
static portMUX_TYPE storeMux = portMUX_INITIALIZER_UNLOCKED;

static void publishStore(StoreId id, const StoreInfo& in) {
  portENTER_CRITICAL(&storeMux);
  stores[id] = in;
  storeGen++;
  portEXIT_CRITICAL(&storeMux);
}

static void publishState(StoreId id, StoreState st) {
  StoreInfo s = {};
  s.state = st;
  publishStore(id, s);
}

static StoreInfo readStore(StoreId id) {
  portENTER_CRITICAL(&storeMux);
  StoreInfo s = stores[id];
  portEXIT_CRITICAL(&storeMux);
  return s;
}

// =====================================================================
//  Read-only filesystem probe for SD cards and USB drives (never writes)
// =====================================================================
static inline uint16_t rd16(const uint8_t* p) { return p[0] | (p[1] << 8); }
static inline uint32_t rd32(const uint8_t* p) { return rd16(p) | ((uint32_t)rd16(p + 2) << 16); }
static inline uint64_t rd64(const uint8_t* p) { return rd32(p) | ((uint64_t)rd32(p + 4) << 32); }

static bool sdReadSector(uint32_t lba, uint8_t* out);   // defined in the SD section below

static bool isVolumeBootSector(const uint8_t* s) {
  if (s[510] != 0x55 || s[511] != 0xAA) return false;
  if (memcmp(s + 3, "EXFAT   ", 8) == 0 || memcmp(s + 3, "NTFS    ", 8) == 0) return true;
  return (s[0] == 0xEB || s[0] == 0xE9) && rd16(s + 11) == 512 && s[13] != 0 && rd16(s + 14) != 0 &&
         (s[16] == 1 || s[16] == 2);
}

// s holds the boot sector of the volume at "start"; it is reused as scratch space
static bool probeVolume(SectorReader rd, uint32_t start, uint8_t* s, StoreInfo& out) {
  if (!isVolumeBootSector(s)) return false;

  if (memcmp(s + 3, "EXFAT   ", 8) == 0) {
    uint32_t clusters = rd32(s + 92);
    unsigned shift = s[108] + s[109];
    if (shift > 25) return false;
    out.total = (uint64_t)clusters << shift;
    if (s[112] <= 100) { out.used = out.total / 100 * s[112]; out.usedKnown = true; }
    strcpy(out.fs, "exFAT");
    return true;
  }
  if (memcmp(s + 3, "NTFS    ", 8) == 0) {
    out.total = rd64(s + 40) * 512ULL;
    strcpy(out.fs, "NTFS");
    return true;
  }

  uint32_t spc = s[13], rsvd = rd16(s + 14), nfats = s[16], rootEnt = rd16(s + 17);
  uint32_t totSec = rd16(s + 19) ? rd16(s + 19) : rd32(s + 32);
  uint32_t fatSz16 = rd16(s + 22);
  uint32_t fatSz = fatSz16 ? fatSz16 : rd32(s + 36);
  uint32_t fsInfo = rd16(s + 48);
  uint64_t meta = rsvd + (uint64_t)nfats * fatSz + (rootEnt * 32 + 511) / 512;
  if (totSec <= meta) return false;
  uint32_t clusters = (totSec - (uint32_t)meta) / spc;
  uint64_t clusterBytes = spc * 512ULL;
  out.total = clusters * clusterBytes;

  uint32_t freeClusters = 0xFFFFFFFF;
  if (fatSz16 == 0) {                                   // FAT32: free count is cached in FSInfo
    strcpy(out.fs, "FAT32");
    if (rd(start + fsInfo, s) && rd32(s) == 0x41615252 && rd32(s + 484) == 0x61417272)
      freeClusters = rd32(s + 488);
    if (freeClusters > clusters && rd == sdReadSector) {  // no cached count: scan the FAT (SD only)
      uint32_t count = 0;
      bool ok = true;
      for (uint32_t c = 2; ok && c < clusters + 2; c++) {
        if (c == 2 || (c % 128) == 0) ok = rd(start + rsvd + c / 128, s);
        if (ok && (rd32(s + (c % 128) * 4) & 0x0FFFFFFF) == 0) count++;
      }
      if (ok) freeClusters = count;
    }
  } else if (clusters >= 4085) {                        // FAT16: small table, just count it
    strcpy(out.fs, "FAT16");
    uint32_t count = 0;
    bool ok = true;
    for (uint32_t c = 2; c < clusters + 2; c++) {
      if (c == 2 || (c % 256) == 0) ok = rd(start + rsvd + c / 256, s);
      if (!ok) break;
      if (rd16(s + (c % 256) * 2) == 0) count++;
    }
    if (ok) freeClusters = count;
  } else {
    strcpy(out.fs, "FAT12");
  }
  if (freeClusters <= clusters) {
    out.used = (clusters - freeClusters) * clusterBytes;
    out.usedKnown = true;
  }
  return true;
}

// Handles a bare volume, an MBR disk or a GPT disk (reports the largest recognised volume)
// "s" is a 512-byte scratch buffer owned by the calling task
static bool probeDisk(SectorReader rd, uint8_t* s, StoreInfo& out) {
  uint32_t starts[4] = {0};
  if (!rd(0, s)) return false;
  if (isVolumeBootSector(s)) return probeVolume(rd, 0, s, out);
  if (s[510] != 0x55 || s[511] != 0xAA) return false;

  bool gpt = false;
  for (int i = 0; i < 4; i++) {
    const uint8_t* e = s + 446 + i * 16;
    if (e[4] == 0xEE) gpt = true;
    else if (e[4] != 0) starts[i] = rd32(e + 8);
  }
  if (gpt) {
    if (!rd(1, s) || memcmp(s, "EFI PART", 8) != 0) return false;
    uint32_t table = rd32(s + 72);
    if (!rd(table, s)) return false;
    for (int i = 0; i < 4; i++) starts[i] = rd32(s + i * 128 + 32);
  }

  bool found = false;
  for (int i = 0; i < 4; i++) {
    if (starts[i] == 0 || !rd(starts[i], s)) continue;
    StoreInfo v = out;
    if (probeVolume(rd, starts[i], s, v) && (!found || v.total > out.total)) {
      out = v;
      found = true;
    }
  }
  return found;
}

// =====================================================================
//  SD card: minimal read-only SPI-mode driver on its own SPI3 bus and task.
//  No SD / FS / FatFs libraries, and no write command exists in this code.
// =====================================================================
static SPIClass sdSpi(HSPI);                    // HSPI = SPI3 on the S3; the TFT owns SPI2
static bool sdBlockAddr = false;                // true for SDHC / SDXC

static void sdRelease() {
  digitalWrite(PIN_SD_CS, HIGH);
  sdSpi.transfer(0xFF);                         // lets the card let go of MISO
  sdSpi.endTransaction();
}

static bool sdWaitByte(uint8_t& b, uint8_t skip, uint32_t ms) {
  uint32_t t0 = millis();
  do {
    b = sdSpi.transfer(0xFF);
    if (b != skip) return true;
    vTaskDelay(0);
  } while (millis() - t0 < ms);
  return false;
}

// Sends one command and returns R1 (0xFF = no answer). CS stays low until sdRelease().
static uint8_t sdCommand(uint8_t cmd, uint32_t arg, uint32_t hz) {
  sdSpi.beginTransaction(SPISettings(hz, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_SD_CS, LOW);
  if (cmd != 0) {                               // wait until the card is not busy
    uint32_t t0 = millis();
    while (sdSpi.transfer(0xFF) != 0xFF) {
      if (millis() - t0 > 500) return 0xFF;
      vTaskDelay(1);
    }
  }
  // Only CMD0 and CMD8 need a real CRC in SPI mode
  const uint8_t frame[6] = { (uint8_t)(0x40 | cmd), (uint8_t)(arg >> 24), (uint8_t)(arg >> 16),
                             (uint8_t)(arg >> 8), (uint8_t)arg,
                             (uint8_t)(cmd == 0 ? 0x95 : cmd == 8 ? 0x87 : 0x01) };
  for (int i = 0; i < 6; i++) sdSpi.transfer(frame[i]);
  uint8_t r1 = 0xFF;
  for (int i = 0; i < 10 && (r1 & 0x80); i++) r1 = sdSpi.transfer(0xFF);
  return r1;
}

// Receives a data block after a successful command, then releases the card
static bool sdReadData(uint8_t* out, size_t len) {
  uint8_t token = 0xFF;
  bool ok = sdWaitByte(token, 0xFF, 300) && token == 0xFE;
  if (ok) {
    sdSpi.transferBytes(NULL, out, len);
    sdSpi.transfer(0xFF);                       // CRC, unused
    sdSpi.transfer(0xFF);
  }
  sdRelease();
  return ok;
}

static bool sdReadSector(uint32_t lba, uint8_t* out) {
  if (sdCommand(17, sdBlockAddr ? lba : lba * 512, SD_SPI_HZ) != 0) { sdRelease(); return false; }
  return sdReadData(out, 512);
}

// Initialises the card and returns its raw capacity in bytes
static bool sdInitCard(uint64_t& capacity) {
  const uint32_t slow = 400000;
  sdSpi.beginTransaction(SPISettings(slow, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_SD_CS, HIGH);
  for (int i = 0; i < 10; i++) sdSpi.transfer(0xFF);    // 80 wake-up clocks
  sdSpi.endTransaction();

  uint8_t r1 = 0xFF;
  for (int i = 0; i < 5 && r1 != 0x01; i++) { r1 = sdCommand(0, 0, slow); sdRelease(); }
  if (r1 != 0x01) return false;                         // empty slot

  bool v2 = false;
  if (sdCommand(8, 0x1AA, slow) == 0x01) {
    uint8_t r[4];
    for (int i = 0; i < 4; i++) r[i] = sdSpi.transfer(0xFF);
    v2 = (r[2] == 0x01 && r[3] == 0xAA);
  }
  sdRelease();

  uint32_t t0 = millis();
  do {                                                  // ACMD41 until the card leaves idle
    sdCommand(55, 0, slow); sdRelease();
    r1 = sdCommand(41, v2 ? 0x40000000UL : 0, slow); sdRelease();
    if (r1 != 0) vTaskDelay(pdMS_TO_TICKS(10));
  } while (r1 != 0 && millis() - t0 < 1500);
  if (r1 != 0) return false;

  sdBlockAddr = false;
  if (v2) {
    r1 = sdCommand(58, 0, slow);
    uint8_t ocr[4];
    for (int i = 0; i < 4; i++) ocr[i] = sdSpi.transfer(0xFF);
    sdRelease();
    if (r1 != 0) return false;
    sdBlockAddr = (ocr[0] & 0x40) != 0;
  }
  if (!sdBlockAddr) {
    r1 = sdCommand(16, 512, slow); sdRelease();
    if (r1 != 0) return false;
  }

  uint8_t csd[16];
  if (sdCommand(9, 0, slow) != 0) { sdRelease(); return false; }
  if (!sdReadData(csd, sizeof(csd))) return false;
  if ((csd[0] >> 6) == 1) {                             // CSD v2
    uint32_t cSize = ((uint32_t)(csd[7] & 0x3F) << 16) | ((uint32_t)csd[8] << 8) | csd[9];
    capacity = (uint64_t)(cSize + 1) * 524288ULL;
  } else {                                              // CSD v1
    uint32_t cSize = ((uint32_t)(csd[6] & 0x03) << 10) | ((uint32_t)csd[7] << 2) | (csd[8] >> 6);
    unsigned mult = ((csd[9] & 0x03) << 1) | (csd[10] >> 7);
    capacity = (uint64_t)(cSize + 1) << (mult + 2 + (csd[5] & 0x0F));
  }
  return true;
}

static void sdTask(void* arg) {
  static uint8_t sector[512];
  bool mounted = false;
  pinMode(PIN_SD_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);
  sdSpi.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, -1);   // CS is driven by hand
  gpio_pullup_en((gpio_num_t)PIN_SD_MISO);      // no floating line with an empty slot

  for (;;) {
    if (!storagePaused) {
      if (!mounted) {
        uint64_t capacity = 0;
        if (sdInitCard(capacity)) {
          mounted = true;
          publishState(STORE_SD, ST_READING);
          StoreInfo s = {};
          s.state = ST_READY;
          s.total = capacity;
          if (probeDisk(sdReadSector, sector, s)) publishStore(STORE_SD, s);  // FAT32 scan can take seconds
          else publishState(STORE_SD, ST_UNREADABLE);
        }
      } else if (!sdReadSector(0, sector)) {    // card pulled out
        mounted = false;
        publishState(STORE_SD, ST_NONE);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(3000));
  }
}

static void startSdMonitor() {
  if (PIN_SD_CS < 0 || PIN_SD_MOSI < 0 || PIN_SD_MISO < 0 || PIN_SD_SCK < 0) return;
  xTaskCreatePinnedToCore(sdTask, "sd_mon", 6144, NULL, 1, NULL, 0);
}

// =====================================================================
//  USB host on GPIO 19 / 20: HID boot keyboard OR mass-storage drive.
//  Plain ESP-IDF usb_host API, one install. The device must be plugged in
//  directly (no hub support in core 3.1.1), so only one at a time.
// =====================================================================
static QueueHandle_t kbQueue = NULL;        // HID usage codes of new key presses
static volatile bool kbConnected = false;   // a boot keyboard is enumerated and streaming

static usb_host_client_handle_t kbClient = NULL;
static usb_device_handle_t      kbDev = NULL;
static usb_transfer_t*          kbIn = NULL;
static uint8_t                  kbIface = 0;
static volatile bool            kbActive = false;     // allow resubmitting the IN transfer
static volatile bool            kbInFlight = false;   // IN transfer currently owned by the host
static volatile uint8_t         pendingAddr = 0;      // new device waiting to be examined
static volatile bool            goneFlag = false;
static volatile usb_device_handle_t goneDev = NULL;
static volatile bool            ctrlDone = false;
static uint8_t                  prevKeys[6] = {0};

static void kbHandleReport(const uint8_t* r) {
  if (r[2] == 0x01) return;                 // rollover error report, ignore
  for (int i = 2; i < 8; i++) {
    uint8_t k = r[i];
    if (k < 0x04) continue;
    bool wasDown = false;
    for (int j = 0; j < 6; j++) if (prevKeys[j] == k) wasDown = true;
    if (!wasDown && kbQueue) xQueueSend(kbQueue, &k, 0);
  }
  memcpy(prevKeys, r + 2, 6);
}

static void kbInCb(usb_transfer_t* t) {
  kbInFlight = false;
  if (t->status == USB_TRANSFER_STATUS_COMPLETED) {
    if (t->actual_num_bytes >= 8) kbHandleReport(t->data_buffer);
    if (kbActive) {
      kbInFlight = true;
      if (usb_host_transfer_submit(t) != ESP_OK) { kbInFlight = false; kbActive = false; }
    }
  } else {
    kbActive = false;                       // NO_DEVICE / CANCELED / STALL / ERROR
  }
}

static void kbCtrlCb(usb_transfer_t* t) { ctrlDone = true; }

// Control request with no data stage
static bool usbControl(usb_device_handle_t dev, uint8_t type, uint8_t req, uint16_t val, uint16_t idx) {
  usb_transfer_t* t = NULL;
  if (usb_host_transfer_alloc(sizeof(usb_setup_packet_t), 0, &t) != ESP_OK) return false;
  usb_setup_packet_t* s = (usb_setup_packet_t*)t->data_buffer;
  s->bmRequestType = type;
  s->bRequest = req;
  s->wValue = val;
  s->wIndex = idx;
  s->wLength = 0;
  t->num_bytes = sizeof(usb_setup_packet_t);
  t->device_handle = dev;
  t->bEndpointAddress = 0;
  t->callback = kbCtrlCb;
  t->context = NULL;
  ctrlDone = false;
  if (usb_host_transfer_submit_control(kbClient, t) != ESP_OK) {
    usb_host_transfer_free(t);
    return false;
  }
  uint32_t t0 = millis();
  while (!ctrlDone && millis() - t0 < 500) usb_host_client_handle_events(kbClient, pdMS_TO_TICKS(20));
  if (!ctrlDone) return false;              // still owned by the host: leak instead of freeing
  bool ok = (t->status == USB_TRANSFER_STATUS_COMPLETED);
  usb_host_transfer_free(t);
  return ok;
}

static void kbDetach() {
  kbActive = false;
  uint32_t t0 = millis();
  while (kbInFlight && millis() - t0 < 300) usb_host_client_handle_events(kbClient, pdMS_TO_TICKS(20));
  if (kbIn && !kbInFlight) { usb_host_transfer_free(kbIn); kbIn = NULL; }
  if (kbDev) {
    usb_host_interface_release(kbClient, kbDev, kbIface);
    usb_host_device_close(kbClient, kbDev);
    kbDev = NULL;
  }
  memset(prevKeys, 0, sizeof(prevKeys));
  kbConnected = false;
}

// ---------------- Mass storage (Bulk-Only Transport, SCSI, read only) ----------------
static usb_device_handle_t mscDev = NULL;
static usb_transfer_t*     mscX = NULL;
static uint8_t             mscIface = 0, mscEpIn = 0, mscEpOut = 0;
static uint16_t            mscMps = 64;
static volatile bool       mscDone = false;
static uint32_t            mscTag = 1;

static void mscCb(usb_transfer_t* t) { mscDone = true; }

static void mscClearHalt(uint8_t ep) {
  usb_host_endpoint_flush(mscDev, ep);
  usb_host_endpoint_clear(mscDev, ep);
  usbControl(mscDev, 0x02, 0x01, 0, ep);     // CLEAR_FEATURE(ENDPOINT_HALT)
}

// Returns bytes transferred, -1 on STALL (already cleared), -2 on any other failure
static int mscBulk(uint8_t ep, int len) {
  if (!mscX) return -2;
  mscX->device_handle = mscDev;
  mscX->bEndpointAddress = ep;
  mscX->num_bytes = len;
  mscX->callback = mscCb;
  mscX->context = NULL;
  mscDone = false;
  if (usb_host_transfer_submit(mscX) != ESP_OK) return -2;
  uint32_t t0 = millis();
  while (!mscDone && millis() - t0 < 2000) usb_host_client_handle_events(kbClient, pdMS_TO_TICKS(20));
  if (!mscDone) {                             // timed out: take the transfer back
    usb_host_endpoint_halt(mscDev, ep);
    usb_host_endpoint_flush(mscDev, ep);
    t0 = millis();
    while (!mscDone && millis() - t0 < 500) usb_host_client_handle_events(kbClient, pdMS_TO_TICKS(20));
    if (!mscDone) { mscX = NULL; return -2; } // still owned by the host: leak it
    usb_host_endpoint_clear(mscDev, ep);
    return -2;
  }
  if (mscX->status == USB_TRANSFER_STATUS_STALL) { mscClearHalt(ep); return -1; }
  if (mscX->status != USB_TRANSFER_STATUS_COMPLETED) return -2;
  return mscX->actual_num_bytes;
}

static bool mscCommand(const uint8_t* cb, uint8_t cbLen, int dataLen, uint8_t* out) {
  if (!mscX) return false;
  uint8_t* b = mscX->data_buffer;
  memset(b, 0, 31);
  uint32_t tag = mscTag++;
  memcpy(b, "USBC", 4);
  memcpy(b + 4, &tag, 4);
  uint32_t dl = dataLen;
  memcpy(b + 8, &dl, 4);
  b[12] = dataLen ? 0x80 : 0x00;              // direction IN
  b[14] = cbLen;
  memcpy(b + 15, cb, cbLen);
  if (mscBulk(mscEpOut, 31) != 31) return false;

  bool dataOk = true;
  int n = 0;
  bool haveCsw = false;
  if (dataLen) {
    n = mscBulk(mscEpIn, ((dataLen + mscMps - 1) / mscMps) * mscMps);
    if (n == -2) return false;
    haveCsw = (n == 13 && memcmp(mscX->data_buffer, "USBS", 4) == 0);   // failed with no data
    dataOk = !haveCsw && n >= dataLen;
    if (dataOk) memcpy(out, mscX->data_buffer, dataLen);
  }
  if (!haveCsw) {
    int cswLen = ((13 + mscMps - 1) / mscMps) * mscMps;
    n = mscBulk(mscEpIn, cswLen);
    if (n == -1) n = mscBulk(mscEpIn, cswLen);
  }
  if (!mscX || n < 13) return false;
  const uint8_t* c = mscX->data_buffer;
  return dataOk && memcmp(c, "USBS", 4) == 0 && c[12] == 0;
}

static bool mscReadSector(uint32_t lba, uint8_t* out) {
  uint8_t cb[10] = { 0x28, 0, (uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8), (uint8_t)lba, 0, 0, 1, 0 };
  return mscCommand(cb, sizeof(cb), 512, out);
}

static void mscProbe() {
  publishState(STORE_USB, ST_READING);

  bool ready = false;
  for (int i = 0; i < 15 && !ready && !goneFlag; i++) {
    const uint8_t tur[6] = { 0x00, 0, 0, 0, 0, 0 };
    ready = mscCommand(tur, sizeof(tur), 0, NULL);
    if (!ready) {
      const uint8_t sense[6] = { 0x03, 0, 0, 0, 18, 0 };
      uint8_t junk[18];
      mscCommand(sense, sizeof(sense), sizeof(junk), junk);
      vTaskDelay(pdMS_TO_TICKS(200));
    }
  }

  const uint8_t capCmd[10] = { 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
  uint8_t cap[8];
  if (!ready || !mscCommand(capCmd, sizeof(capCmd), sizeof(cap), cap)) {
    publishState(STORE_USB, ST_UNREADABLE);
    return;
  }
  uint32_t last = ((uint32_t)cap[0] << 24) | ((uint32_t)cap[1] << 16) | (cap[2] << 8) | cap[3];
  uint32_t bs   = ((uint32_t)cap[4] << 24) | ((uint32_t)cap[5] << 16) | (cap[6] << 8) | cap[7];

  StoreInfo s = {};
  s.state = ST_READY;
  s.total = ((uint64_t)last + 1) * bs;
  if (bs == 512) {
    static uint8_t scratch[512];
    StoreInfo v = s;
    if (probeDisk(mscReadSector, scratch, v)) s = v;
  }
  publishStore(STORE_USB, s);
}

static void mscDetach() {
  if (!mscDev) return;
  if (mscX) { usb_host_transfer_free(mscX); mscX = NULL; }
  usb_host_interface_release(kbClient, mscDev, mscIface);
  usb_host_device_close(kbClient, mscDev);
  mscDev = NULL;
  publishState(STORE_USB, ST_NONE);
}

static void mscStart(usb_device_handle_t dev, int ifNum, uint8_t epIn, uint8_t epOut, uint16_t mps) {
  if (usb_host_interface_claim(kbClient, dev, ifNum, 0) != ESP_OK) {
    usb_host_device_close(kbClient, dev);
    return;
  }
  mscDev = dev;
  mscIface = ifNum;
  mscEpIn = epIn;
  mscEpOut = epOut;
  mscMps = mps;
  if (usb_host_transfer_alloc(512, 0, &mscX) != ESP_OK) { mscDetach(); return; }
  mscProbe();
}

// ---------------- Attach: keyboard first, otherwise mass storage ----------------
static void usbTryAttach(uint8_t addr) {
  if (kbDev || mscDev) return;              // one device at a time (no hub)
  usb_device_handle_t dev = NULL;
  if (usb_host_device_open(kbClient, addr, &dev) != ESP_OK) return;

  const usb_config_desc_t* cfg = NULL;
  if (usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK || !cfg) {
    usb_host_device_close(kbClient, dev);
    return;
  }

  // Walk the descriptors for a HID boot keyboard and a mass-storage (SCSI, bulk-only) interface
  const uint8_t* p = (const uint8_t*)cfg;
  int total = cfg->wTotalLength;
  int pos = 0;
  int ifNum = -1;
  bool inKbIface = false;
  uint8_t epAddr = 0;
  uint16_t epMps = 0;
  int mscIf = -1;
  bool inMscIface = false;
  uint8_t inEp = 0, outEp = 0;
  uint16_t bulkMps = 0;
  while (pos + 2 <= total && p[pos] >= 2) {
    uint8_t len = p[pos], type = p[pos + 1];
    if (type == 0x04 && len >= 9) {         // interface descriptor
      inKbIface = (ifNum < 0) && p[pos + 5] == 0x03 && p[pos + 6] == 0x01 && p[pos + 7] == 0x01;
      if (inKbIface) ifNum = p[pos + 2];
      inMscIface = (mscIf < 0) && p[pos + 3] == 0 && p[pos + 5] == 0x08 && p[pos + 6] == 0x06 && p[pos + 7] == 0x50;
      if (inMscIface) mscIf = p[pos + 2];
    } else if (type == 0x05 && len >= 7 && inKbIface && epAddr == 0) {   // endpoint descriptor
      if ((p[pos + 2] & 0x80) && (p[pos + 3] & 0x03) == 0x03) {         // interrupt IN
        epAddr = p[pos + 2];
        epMps = p[pos + 4] | (p[pos + 5] << 8);
      }
    } else if (type == 0x05 && len >= 7 && inMscIface && (p[pos + 3] & 0x03) == 0x02) {   // bulk
      if (p[pos + 2] & 0x80) { inEp = p[pos + 2]; bulkMps = p[pos + 4] | (p[pos + 5] << 8); }
      else outEp = p[pos + 2];
    }
    pos += len;
  }
  if (ifNum < 0 || epAddr == 0 || epMps == 0) {
    if (mscIf >= 0 && inEp && outEp && bulkMps) mscStart(dev, mscIf, inEp, outEp, bulkMps);
    else usb_host_device_close(kbClient, dev);
    return;
  }

  if (usb_host_interface_claim(kbClient, dev, ifNum, 0) != ESP_OK) {
    usb_host_device_close(kbClient, dev);
    return;
  }
  kbDev = dev;
  kbIface = ifNum;

  usbControl(kbDev, 0x21, 0x0B, 0, ifNum);  // SET_PROTOCOL: boot protocol (errors ignored)
  usbControl(kbDev, 0x21, 0x0A, 0, ifNum);  // SET_IDLE: 0 (many keyboards stall this, ignored)

  if (usb_host_transfer_alloc(epMps, 0, &kbIn) != ESP_OK) { kbDetach(); return; }
  kbIn->device_handle = kbDev;
  kbIn->bEndpointAddress = epAddr;
  kbIn->num_bytes = epMps;                  // must be a multiple of the endpoint's max packet size
  kbIn->callback = kbInCb;
  kbIn->context = NULL;
  kbActive = true;
  kbInFlight = true;
  if (usb_host_transfer_submit(kbIn) != ESP_OK) {
    kbInFlight = false;
    kbDetach();
    return;
  }
  kbConnected = true;
}

static void kbClientEventCb(const usb_host_client_event_msg_t* msg, void* arg) {
  if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
    pendingAddr = msg->new_dev.address;
  } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
    goneDev = msg->dev_gone.dev_hdl;
    goneFlag = true;
  }
}

static void usbDaemonTask(void* arg) {
  for (;;) {
    uint32_t flags = 0;
    usb_host_lib_handle_events(portMAX_DELAY, &flags);
  }
}

static void usbClientTask(void* arg) {
  usb_host_client_config_t cc = {};
  cc.is_synchronous = false;
  cc.max_num_event_msg = 5;
  cc.async.client_event_callback = kbClientEventCb;
  cc.async.callback_arg = NULL;
  if (usb_host_client_register(&cc, &kbClient) != ESP_OK) { vTaskDelete(NULL); return; }

  // A keyboard that was already plugged in before we registered
  uint8_t addrs[8];
  int n = 0;
  if (usb_host_device_addr_list_fill(sizeof(addrs), addrs, &n) == ESP_OK) {
    for (int i = 0; i < n; i++) usbTryAttach(addrs[i]);
  }

  for (;;) {
    usb_host_client_handle_events(kbClient, pdMS_TO_TICKS(100));
    if (goneFlag) {
      goneFlag = false;
      if (kbDev && goneDev == kbDev) kbDetach();
      if (mscDev && goneDev == mscDev) mscDetach();
    }
    if (pendingAddr) {
      uint8_t a = pendingAddr;
      pendingAddr = 0;
      usbTryAttach(a);
    }
  }
}

static void startUsbHost() {
  kbQueue = xQueueCreate(16, sizeof(uint8_t));
  usb_host_config_t hc = {};
  hc.skip_phy_setup = false;
  hc.intr_flags = ESP_INTR_FLAG_LEVEL1;
  if (usb_host_install(&hc) != ESP_OK) return;
  xTaskCreatePinnedToCore(usbDaemonTask, "usb_daemon", 4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(usbClientTask, "usb_client", 6144, NULL, 2, NULL, 0);
}

// Shared PS1 + Sega Pins
const byte PIN_PSX_DAT  = 15; // Also Sega Pin 1 (White - Up / Z)
const byte PIN_PSX_CMD  = 16; // Also Sega Pin 2 (Blue - Down / Y)
const byte PIN_PSX_ATT  = 17; // Also Sega Pin 3 (Green - Left / X)
const byte PIN_PSX_CLK  = 18; // Also Sega Pin 4 (Brown - Right / Mode)

// Dedicated Sega DB9 Pins (GPIO 4 avoided because it is Battery ADC)
const byte PIN_SEGA_BA  = 7;  // Sega Pin 6 (Orange - B / A)
const byte PIN_SEGA_SEL = 5;  // Sega Pin 7 (Red - SELECT Mux)
const byte PIN_SEGA_CS  = 6;  // Sega Pin 9 (Grey - C / Start)

uint8_t psxData[9];
uint16_t btnCurr = 0;
uint16_t btnPrev = 0;
int padType = 0; // 0 = None, 1 = PS1 / Wireless, 2 = Sega 6-Button
int lastPadType = -1;

// Unified Button Bitmasks
#define BTN_SELECT   (1 << 0)  // PS1 Select / Sega Mode
#define BTN_L3       (1 << 1)
#define BTN_R3       (1 << 2)
#define BTN_START    (1 << 3)  // PS1 Start / Sega Start
#define BTN_UP       (1 << 4)
#define BTN_RIGHT    (1 << 5)
#define BTN_DOWN     (1 << 6)
#define BTN_LEFT     (1 << 7)
#define BTN_L2       (1 << 8)
#define BTN_R2       (1 << 9)
#define BTN_L1       (1 << 10) // PS1 L1 / Sega Y
#define BTN_R1       (1 << 11) // PS1 R1 / Sega Z
#define BTN_TRIANGLE (1 << 12) // PS1 Triangle / Sega X
#define BTN_CIRCLE   (1 << 13) // PS1 Circle / Sega B
#define BTN_CROSS    (1 << 14) // PS1 Cross / Sega A
#define BTN_SQUARE   (1 << 15) // PS1 Square / Sega C

void setPsxPinModes() {
  pinMode(PIN_PSX_DAT, INPUT_PULLUP);
  pinMode(PIN_PSX_CMD, OUTPUT);
  pinMode(PIN_PSX_ATT, OUTPUT);
  pinMode(PIN_PSX_CLK, OUTPUT);
  digitalWrite(PIN_PSX_ATT, HIGH);
  digitalWrite(PIN_PSX_CLK, HIGH);
  digitalWrite(PIN_PSX_CMD, HIGH);

  pinMode(PIN_SEGA_BA, INPUT_PULLUP);
  if (!ps2PortB) {
    pinMode(PIN_SEGA_CS, INPUT_PULLUP);
    pinMode(PIN_SEGA_SEL, INPUT_PULLUP);
  }
}

void setSegaPinModes() {
  pinMode(PIN_PSX_DAT, INPUT_PULLUP); // Pin 1: Up / Z
  pinMode(PIN_PSX_CMD, INPUT_PULLUP); // Pin 2: Down / Y
  pinMode(PIN_PSX_ATT, INPUT_PULLUP); // Pin 3: Left / X
  pinMode(PIN_PSX_CLK, INPUT_PULLUP); // Pin 4: Right / Mode
  pinMode(PIN_SEGA_BA, INPUT_PULLUP); // Pin 6: B / A
  pinMode(PIN_SEGA_CS, INPUT_PULLUP); // Pin 9: C / Start
  pinMode(PIN_SEGA_SEL, OUTPUT);      // Pin 7: SELECT
  digitalWrite(PIN_SEGA_SEL, HIGH);
}

byte psxTransfer(byte outByte) {
  byte inByte = 0;
  for (int i = 0; i < 8; i++) {
    digitalWrite(PIN_PSX_CMD, (outByte & (1 << i)) ? HIGH : LOW);
    digitalWrite(PIN_PSX_CLK, LOW);
    delayMicroseconds(12);
    if (digitalRead(PIN_PSX_DAT)) inByte |= (1 << i);
    digitalWrite(PIN_PSX_CLK, HIGH);
    delayMicroseconds(12);
  }
  delayMicroseconds(20);
  return inByte;
}

bool tryPsxPoll() {
  setPsxPinModes();
  delayMicroseconds(20);
  digitalWrite(PIN_PSX_ATT, LOW);
  delayMicroseconds(20);
  psxData[0] = psxTransfer(0x01);
  psxData[1] = psxTransfer(0x42);
  psxData[2] = psxTransfer(0x00);
  psxData[3] = psxTransfer(0x00);
  psxData[4] = psxTransfer(0x00);
  if ((psxData[1] & 0xF0) == 0x70) {
    for (int i = 5; i < 9; i++) psxData[i] = psxTransfer(0x00);
  } else {
    psxData[5] = psxData[6] = psxData[7] = psxData[8] = 128;
  }
  digitalWrite(PIN_PSX_ATT, HIGH);

  if (psxData[2] == 0x5A) {
    btnCurr = ~((uint16_t)psxData[3] | ((uint16_t)psxData[4] << 8));
    return true;
  }
  return false;
}

bool trySegaPoll() {
  setSegaPinModes();
  psxData[5] = psxData[6] = psxData[7] = psxData[8] = 128;

  // Cycle 0: SEL = HIGH (Up, Down, Left, Right, B, C)
  digitalWrite(PIN_SEGA_SEL, HIGH);
  delayMicroseconds(20);
  bool up1    = !digitalRead(PIN_PSX_DAT);
  bool down1  = !digitalRead(PIN_PSX_CMD);
  bool left1  = !digitalRead(PIN_PSX_ATT);
  bool right1 = !digitalRead(PIN_PSX_CLK);
  bool btnB   = !digitalRead(PIN_SEGA_BA);
  bool btnC   = !digitalRead(PIN_SEGA_CS);

  // Cycle 1: SEL = LOW (Up, Down, Left=LOW, Right=LOW, A, Start)
  digitalWrite(PIN_SEGA_SEL, LOW);
  delayMicroseconds(20);
  bool left0  = !digitalRead(PIN_PSX_ATT);
  bool right0 = !digitalRead(PIN_PSX_CLK);
  bool btnA   = !digitalRead(PIN_SEGA_BA);
  bool start  = !digitalRead(PIN_SEGA_CS);

  // Sega Mux signature: Pin 3 (Left) & Pin 4 (Right) read LOW when SEL=LOW
  if (!(left0 && right0)) {
    return false;
  }

  // Pulse SEL twice more to read 6-button extra buttons (Z, Y, X, Mode)
  digitalWrite(PIN_SEGA_SEL, HIGH); delayMicroseconds(15);
  digitalWrite(PIN_SEGA_SEL, LOW);  delayMicroseconds(15);
  digitalWrite(PIN_SEGA_SEL, HIGH); delayMicroseconds(15);
  digitalWrite(PIN_SEGA_SEL, LOW);  delayMicroseconds(15);
  bool is6Btn = (!digitalRead(PIN_PSX_DAT) && !digitalRead(PIN_PSX_CMD));

  digitalWrite(PIN_SEGA_SEL, HIGH);
  delayMicroseconds(15);
  bool btnZ = false, btnY = false, btnX = false, mode = false;
  if (is6Btn) {
    btnZ = !digitalRead(PIN_PSX_DAT);
    btnY = !digitalRead(PIN_PSX_CMD);
    btnX = !digitalRead(PIN_PSX_ATT);
    mode = !digitalRead(PIN_PSX_CLK);
  }

  uint16_t mask = 0;
  if (up1)    mask |= BTN_UP;
  if (down1)  mask |= BTN_DOWN;
  if (left1)  mask |= BTN_LEFT;
  if (right1) mask |= BTN_RIGHT;
  if (btnA)   mask |= BTN_CROSS;
  if (btnB)   mask |= BTN_CIRCLE;
  if (btnC)   mask |= BTN_SQUARE;
  if (btnX)   mask |= BTN_TRIANGLE;
  if (btnY)   mask |= BTN_L1;
  if (btnZ)   mask |= BTN_R1;
  if (start)  mask |= BTN_START;
  if (mode)   mask |= BTN_SELECT;

  btnCurr = mask;
  return true;
}

int pollController() {
  btnPrev = btnCurr;
  if (tryPsxPoll()) {
    padType = 1;
    return 1;
  }
  if (!ps2PortB && trySegaPoll()) {
    padType = 2;
    return 2;
  }
  btnCurr = 0;
  padType = 0;
  return 0;
}

bool btnPressed(uint16_t mask) {
  return (btnCurr & mask) != 0;
}

bool btnJustPressed(uint16_t mask) {
  return (btnCurr & mask) && !(btnPrev & mask);
}

int16_t formatAxis(byte val) {
  int diff = (int)val - 128;
  if (abs(diff) < 12) return 0;
  if (diff < -127) diff = -127;
  if (diff > 127) diff = 127;
  return (int16_t)(diff * 258);
}

bool bleStarted = false;
bool lastBleConn = false;
bool screenSleeping = false;
bool manualWake = false;
unsigned long bleWakeTimer = 0;

constexpr int MAX_ENTRIES = 16;   // ESP32 allows at most 16 OTA app slots
constexpr int PER_PAGE = 8;
constexpr int PER_COL = 4;

BootEntry entries[MAX_ENTRIES];
int numEntries = 0;
int selected = 0;
bool editingClock = false;

// Friendly names for partitions by label. Order here = order in the menu.
struct KnownApp { const char* label; const char* title; };
static const KnownApp KNOWN_APPS[] = {
  { "usb-hid",        "USB HID + Pad" },
  { "mediabox",       "MediaBox" },
  { "xiaozhi-gemini", "Xiaozhi Gemini" },
  { "ps2-ble",        "PS2 BLE HID" },
  { "snes9x",         "SNES9x" },
  { "aviplayer",      "AVI Player" },
};
// Retro-Go partitions: reached through the "launcher" entry, never listed on their own
static const char* HIDDEN_LABELS[] = { "launcher", "retro-core", "prboom-go", "gwenesis", "fmsx" };

static bool partHasImage(const esp_partition_t* p) {
  uint8_t magic = 0;
  return esp_partition_read(p, 0, &magic, 1) == ESP_OK && magic == 0xE9;
}

static bool labelIn(const char* label, const char* const* list, int n) {
  for (int i = 0; i < n; i++) if (strcmp(label, list[i]) == 0) return true;
  return false;
}

static void addEntry(const char* title, const esp_partition_t* p) {
  if (numEntries >= MAX_ENTRIES) return;
  snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "%s", title);
  entries[numEntries].part = p;
  entries[numEntries].empty = false;
  numEntries++;
}

void scanPartitions() {
  numEntries = 0;
  addEntry("PS1/Sega BLE Pad", NULL);

  const esp_partition_t* rg = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "launcher");
  if (rg != NULL) addEntry("Retro-Go Console", rg);

  const esp_partition_t* running = esp_ota_get_running_partition();
  const size_t nKnown = sizeof(KNOWN_APPS) / sizeof(KNOWN_APPS[0]);

  // Named apps first, in a fixed order
  for (size_t k = 0; k < nKnown; k++) {
    const esp_partition_t* p = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, KNOWN_APPS[k].label);
    if (p == NULL || p == running || !partHasImage(p)) continue;
    addEntry(KNOWN_APPS[k].title, p);
  }

  // Anything else that holds a valid image (future apps), shown by label
  esp_partition_iterator_t it = esp_partition_find(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);
  while (it != NULL) {
    const esp_partition_t* p = esp_partition_get(it);
    bool known = false;
    for (size_t k = 0; k < nKnown; k++)
      if (strcmp(p->label, KNOWN_APPS[k].label) == 0) known = true;
    bool hidden = labelIn(p->label, HIDDEN_LABELS, sizeof(HIDDEN_LABELS) / sizeof(HIDDEN_LABELS[0]));
    if (!known && !hidden && strcmp(p->label, "browser") != 0 && p != running && partHasImage(p)) addEntry(p->label, p);
    it = esp_partition_next(it);
  }
  esp_partition_iterator_release(it);

  // Browser is always the first card of page 2
  const esp_partition_t* br = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "browser");
  if (br != NULL && br != running && partHasImage(br)) {
    while (numEntries < PER_PAGE) {             // blank filler if page 1 is not full
      entries[numEntries] = BootEntry{};
      entries[numEntries++].empty = true;
    }
    if (numEntries < MAX_ENTRIES) {
      memmove(&entries[PER_PAGE + 1], &entries[PER_PAGE], (numEntries - PER_PAGE) * sizeof(BootEntry));
      snprintf(entries[PER_PAGE].title, sizeof(entries[PER_PAGE].title), "Browser");
      entries[PER_PAGE].part = br;
      entries[PER_PAGE].empty = false;
      numEntries++;
    }
  }
}

// =====================================================================
//  Clock (system time + a private NVS namespace, nothing is ever erased)
// =====================================================================
static const time_t CLOCK_MIN_VALID = 1735689600;   // 2025-01-01
static const time_t CLOCK_DEFAULT   = 1767225600;   // 2026-01-01

static void clockSetSystem(time_t t) {
  struct timeval tv = {};
  tv.tv_sec = t;
  settimeofday(&tv, NULL);
}

static void clockSave() {
#if BOOT_CLOCK_NVS
  nvs_handle_t h;
  if (nvs_open("boot_clk", NVS_READWRITE, &h) != ESP_OK) return;
  if (nvs_set_i64(h, "epoch", (int64_t)time(NULL)) == ESP_OK) nvs_commit(h);
  nvs_close(h);
#endif
}

static void clockRestore() {
  if (time(NULL) >= CLOCK_MIN_VALID) return;        // RTC kept the time over a soft reboot
  int64_t saved = 0;
#if BOOT_CLOCK_NVS
  nvs_handle_t h;
  if (nvs_open("boot_clk", NVS_READONLY, &h) == ESP_OK) {
    nvs_get_i64(h, "epoch", &saved);
    nvs_close(h);
  }
#endif
  clockSetSystem(saved >= CLOCK_MIN_VALID ? (time_t)saved : CLOCK_DEFAULT);
}

// =====================================================================
//  UI (320 x 240 landscape)
// =====================================================================
constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
constexpr uint16_t C_BG     = rgb(10, 12, 18);
constexpr uint16_t C_CARD   = rgb(24, 28, 40);
constexpr uint16_t C_SEL    = rgb(30, 50, 86);
constexpr uint16_t C_BORDER = rgb(52, 60, 80);
constexpr uint16_t C_ACCENT = rgb(0, 210, 255);
constexpr uint16_t C_TEXT   = rgb(232, 236, 244);
constexpr uint16_t C_DIM    = rgb(130, 140, 160);
constexpr uint16_t C_OK     = rgb(70, 210, 120);
constexpr uint16_t C_WARN   = rgb(255, 170, 50);
constexpr uint16_t C_BAD    = rgb(240, 80, 80);

// Single-line text clipped to maxW pixels with a ".." tail. Uses the current font.
static void drawFit(const char* text, int x, int y, int maxW, uint16_t fg, uint16_t bg) {
  beginDraw();
  char buf[64];
  snprintf(buf, sizeof(buf), "%s", text);
  size_t n = strlen(buf);
  if (ui->textWidth(buf) > maxW) {
    while (n > 0) {
      snprintf(buf + n - 1, sizeof(buf) - (n - 1), "..");
      if (ui->textWidth(buf) <= maxW) break;
      n--;
    }
  }
  ui->setTextColor(fg, bg);
  ui->setCursor(x, y);
  ui->print(buf);
}

static void useSmallFont() { ui->setFont(&fonts::Font0); ui->setTextSize(1); ui->setTextWrap(false); }
static void useCardFont()  { ui->setFont(&fonts::Font2); ui->setTextSize(1); ui->setTextWrap(false); }

static int pageOf(int idx) { return idx / PER_PAGE; }

void drawHeader() {
  beginDraw();
  ui->fillRect(0, 0, 320, 25, C_BG);
  useCardFont();
  drawFit("ESP32-S3 BOOT MENU", 6, 4, 150, C_ACCENT, C_BG);

  if (numEntries > PER_PAGE) {
    char pg[24];
    snprintf(pg, sizeof(pg), "%d/%d", pageOf(selected) + 1, pageOf(numEntries - 1) + 1);
    useSmallFont();
    drawFit(pg, 162, 8, 30, C_DIM, C_BG);
  }

  time_t now = time(NULL);
  struct tm tmv;
  localtime_r(&now, &tmv);
  char ts[24];
  strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M", &tmv);
  useCardFont();
  drawFit(ts, 314 - ui->textWidth(ts), 4, 130, C_TEXT, C_BG);
  ui->drawFastHLine(4, 23, 312, C_BORDER);
}

void drawCard(int idx) {
  beginDraw();
  if (idx < 0 || pageOf(idx) != pageOf(selected)) return;
  int slot = idx % PER_PAGE;
  int x = (slot < PER_COL) ? 4 : 162;
  int y = 28 + (slot % PER_COL) * 34;
  const int w = 154, h = 30;

  ui->setClipRect(x, y, w, h);
  ui->fillRect(x, y, w, h, C_BG);
  if (idx < numEntries && !entries[idx].empty) {
    bool sel = (idx == selected);
    uint16_t bg = sel ? C_SEL : C_CARD;
    ui->fillRoundRect(x, y, w, h, 6, bg);
    ui->drawRoundRect(x, y, w, h, 6, sel ? C_ACCENT : C_BORDER);
    if (sel) ui->drawRoundRect(x + 1, y + 1, w - 2, h - 2, 5, C_ACCENT);

    ui->fillRoundRect(x + 5, y + 6, 18, 18, 4, sel ? C_ACCENT : C_BORDER);
    useCardFont();
    char num[4];
    snprintf(num, sizeof(num), "%d", slot + 1);
    drawFit(num, x + 14 - ui->textWidth(num) / 2, y + 7, 16, sel ? C_BG : C_TEXT, sel ? C_ACCENT : C_BORDER);
    drawFit(entries[idx].title, x + 28, y + 7, w - 33, C_TEXT, bg);
  }
  ui->clearClipRect();
}

void drawGrid() {
  int first = pageOf(selected) * PER_PAGE;
  for (int i = first; i < first + PER_PAGE; i++) drawCard(i);
}

static void formatSize(uint64_t bytes, char* out, size_t len) {
  if (bytes >= (1ULL << 30)) snprintf(out, len, "%.1fGB", bytes / 1073741824.0);
  else snprintf(out, len, "%.0fMB", bytes / 1048576.0);
}

static void drawStoreRow(StoreId id, int y) {
  beginDraw();
  const char* name = (id == STORE_SD) ? "SD " : "USB";
  StoreInfo s = readStore(id);
  char line[64], a[12], b[12];
  uint16_t color = C_DIM;
  int fill = 0;

  if (s.state == ST_NONE) {
    snprintf(line, sizeof(line), "%s: Not attached", name);
  } else if (s.state == ST_READING) {
    snprintf(line, sizeof(line), "%s: Attached, reading...", name);
    color = C_WARN;
  } else if (s.state == ST_UNREADABLE) {
    snprintf(line, sizeof(line), "%s: Attached, cannot read", name);
    color = C_BAD;
  } else if (s.usedKnown && s.total) {
    uint64_t used = s.used > s.total ? s.total : s.used;
    formatSize(used, a, sizeof(a));
    formatSize(s.total - used, b, sizeof(b));
    snprintf(line, sizeof(line), "%s: %s used / %s free  %s", name, a, b, s.fs);
    color = C_TEXT;
    fill = (int)(used * 310 / s.total);
  } else {
    formatSize(s.total, a, sizeof(a));
    snprintf(line, sizeof(line), "%s: %s %s, usage unknown", name, a, s.fs);
    color = C_WARN;
  }

  ui->fillRect(0, y, 320, 17, C_BG);
  useSmallFont();
  drawFit(line, 5, y, 310, color, C_BG);
  ui->fillRect(5, y + 11, 310, 4, C_CARD);
  if (fill > 0) ui->fillRect(5, y + 11, fill, 4, fill > 279 ? C_BAD : C_OK);
}

void drawStorage() {
  drawStoreRow(STORE_SD, 167);
  drawStoreRow(STORE_USB, 186);
}

static bool ps2Keyboard() { return ps2_ports[0].kind == PS2_KEYBOARD || ps2_ports[1].kind == PS2_KEYBOARD; }
static bool ps2Mouse()    { return ps2_ports[0].kind == PS2_MOUSE || ps2_ports[1].kind == PS2_MOUSE; }
static int  inputState()  { return (kbConnected ? 1 : 0) | (ps2Keyboard() ? 2 : 0) | (ps2Mouse() ? 4 : 0); }

// Page indicator, bottom right: "1/2" followed by one dot per page
static int totalPages() { return (numEntries + 7) / 8; }
static int indicatorX() { return 316 - (18 + 4 + 9 * totalPages()); }

static void drawPageIndicator() {
  beginDraw();
  int x = indicatorX();
  char pg[24];
  snprintf(pg, sizeof(pg), "%d/%d", pageOf(selected) + 1, totalPages());
  drawFit(pg, x, 230, 18, C_TEXT, C_BG);
  for (int i = 0; i < totalPages(); i++) {
    int cx = x + 26 + i * 9;
    if (i == pageOf(selected)) ui->fillCircle(cx, 233, 3, C_ACCENT);
    else ui->drawCircle(cx, 233, 3, C_DIM);
  }
}

// Footer: selected partition, input status, key hints
void drawFooter() {
  beginDraw();
  ui->fillRect(0, 204, 320, 36, C_BG);
  ui->drawFastHLine(4, 204, 312, C_BORDER);
  useSmallFont();

  char line[64];
  const esp_partition_t* p = entries[selected].part;
  if (p) snprintf(line, sizeof(line), "%s @ 0x%06lX  %luK", p->label,
                  (unsigned long)p->address, (unsigned long)(p->size / 1024));
  else snprintf(line, sizeof(line), "built-in Bluetooth gamepad mode");
  drawFit(line, 5, 208, 310, C_ACCENT, C_BG);

  const char* pad = (padType == 1) ? "Pad: PS1/Wireless" : (padType == 2) ? "Pad: Sega 6B" : "Pad: none";
  drawFit(pad, 5, 219, 108, padType ? C_OK : C_WARN, C_BG);
  drawFit(kbConnected ? "KB: USB" : ps2Keyboard() ? "KB: PS/2" : "KB: none", 122, 219, 72,
          (kbConnected || ps2Keyboard()) ? C_OK : C_DIM, C_BG);
  drawFit(ps2Mouse() ? "Mouse: PS/2" : "Mouse: none", 202, 219, 113, ps2Mouse() ? C_OK : C_DIM, C_BG);
  drawFit("Move:D-pad/WASD  Boot:X/Enter  Clock:SEL/T", 5, 230, 310, C_DIM, C_BG);
  drawPageIndicator();
}

void drawMenuScreen() {
  beginDraw();
  screenSleeping = false;
  editingClock = false;
  storagePaused = false;
  lcd.setBrightness(220);
  ui->fillScreen(C_BG);
  drawHeader();
  drawGrid();
  drawStorage();
  drawFooter();
}

// =====================================================================
//  Set Date & Time overlay
// =====================================================================
static int edVal[5];          // year, month, day, hour, minute
static int edField = 0;       // 0..4 values, 5 Save, 6 Cancel

static int daysInMonth(int y, int m) {
  static const uint8_t d[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
  bool leap = (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);
  return (m == 2 && leap) ? 29 : d[m - 1];
}

static void drawBox(int x, int y, int w, const char* text, bool sel) {
  beginDraw();
  uint16_t bg = sel ? C_ACCENT : C_BG;
  ui->fillRoundRect(x, y, w, 24, 4, bg);
  ui->drawRoundRect(x, y, w, 24, 4, sel ? C_ACCENT : C_BORDER);
  useCardFont();
  drawFit(text, x + (w - ui->textWidth(text)) / 2, y + 4, w - 4, sel ? C_BG : C_TEXT, bg);
}

static void drawEditorFields() {
  static const int xs[5] = { 24, 94, 138, 196, 252 };
  static const int ws[5] = { 60, 36, 36, 36, 36 };
  for (int i = 0; i < 5; i++) {
    char v[8];
    snprintf(v, sizeof(v), i == 0 ? "%04d" : "%02d", edVal[i]);
    drawBox(xs[i], 100, ws[i], v, edField == i);
  }
  drawBox(64, 144, 80, "Save", edField == 5);
  drawBox(176, 144, 80, "Cancel", edField == 6);
}

void openClockEditor() {
  beginDraw();
  time_t now = time(NULL);
  struct tm t;
  localtime_r(&now, &t);
  edVal[0] = constrain(t.tm_year + 1900, 2025, 2099);
  edVal[1] = t.tm_mon + 1;
  edVal[2] = t.tm_mday;
  edVal[3] = t.tm_hour;
  edVal[4] = t.tm_min;
  edField = 0;
  editingClock = true;

  ui->fillRoundRect(12, 40, 296, 160, 8, C_CARD);
  ui->drawRoundRect(12, 40, 296, 160, 8, C_ACCENT);
  useCardFont();
  drawFit("Set Date & Time", 24, 48, 270, C_ACCENT, C_CARD);
  useSmallFont();
  drawFit("Year      Month   Day    Hour    Min", 30, 86, 270, C_DIM, C_CARD);
  drawFit("L/R: field   U/D: change", 24, 176, 270, C_DIM, C_CARD);
  drawFit("X/Enter: save   O/Esc: cancel", 24, 186, 270, C_DIM, C_CARD);
  drawEditorFields();
}

static void closeClockEditor(bool save) {
  if (save) {
    struct tm t = {};
    t.tm_year = edVal[0] - 1900;
    t.tm_mon = edVal[1] - 1;
    t.tm_mday = edVal[2];
    t.tm_hour = edVal[3];
    t.tm_min = edVal[4];
    t.tm_isdst = -1;
    clockSetSystem(mktime(&t));
    clockSave();
  }
  drawMenuScreen();
}

static void editorNav(NavCmd c) {
  if (c == NAV_BACK) { closeClockEditor(false); return; }
  if (c == NAV_OK)   { closeClockEditor(edField != 6); return; }
  if (c == NAV_LEFT)       edField = (edField + 6) % 7;
  else if (c == NAV_RIGHT) edField = (edField + 1) % 7;
  else if ((c == NAV_UP || c == NAV_DOWN) && edField < 5) {
    const int lo[5] = { 2025, 1, 1, 0, 0 };
    const int hi[5] = { 2099, 12, daysInMonth(edVal[0], edVal[1]), 23, 59 };
    int v = edVal[edField] + (c == NAV_UP ? 1 : -1);
    if (v > hi[edField]) v = lo[edField];
    if (v < lo[edField]) v = hi[edField];
    edVal[edField] = v;
    edVal[2] = min(edVal[2], daysInMonth(edVal[0], edVal[1]));
  }
  drawEditorFields();
}

void drawBleScreen(bool keepAwake) {
  beginDraw();
  screenSleeping = false;
  useSmallFont();
  bleWakeTimer = millis();
  lcd.setBrightness(140);
  ui->fillScreen(TFT_BLACK);
  ui->setTextSize(2);
  ui->setTextColor(TFT_CYAN, TFT_BLACK);
  ui->setCursor(20, 18);
  ui->println("PS1 & SEGA BLE PAD");
  ui->drawFastHLine(20, 44, 280, TFT_DARKGREY);

  bool connected = bleGamepad.isConnected();
  lastBleConn = connected;
  lastPadType = padType;

  ui->setCursor(20, 72);
  ui->setTextColor(connected ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
  ui->println(connected ? "BT: CONNECTED" : "BT: Pairing / Waiting...");

  ui->setCursor(20, 104);
  if (padType == 1) {
    ui->setTextColor(TFT_GREEN, TFT_BLACK);
    ui->println("Pad: PS1 / WIRELESS");
  } else if (padType == 2) {
    ui->setTextColor(TFT_GREEN, TFT_BLACK);
    ui->println("Pad: SEGA 6-BUTTON");
  } else {
    ui->setTextColor(TFT_RED, TFT_BLACK);
    ui->println("Pad: NOT DETECTED");
  }

  ui->setTextSize(1);
  ui->setTextColor(TFT_YELLOW, TFT_BLACK);
  ui->setCursor(20, 148);
  ui->println(keepAwake ? "Screen stays ON (SEL/MODE+X to sleep)" : "Screen sleeps in 3s to save battery...");

  ui->setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  ui->setCursor(20, 185);
  ui->println("PS1: SEL+TRIANGLE | Sega: MODE+X -> Screen");
  ui->setCursor(20, 202);
  ui->println("PS1: SEL+ST+L1+R1 | Sega: ST+MODE+A+C -> Menu");
  ui->setCursor(20, 219);
  ui->println("USB keyboard: Esc -> Menu");
}

void enterBleMode() {
  appMode = 1;
  storagePaused = true;
  if (!bleStarted) {
    BleGamepadConfiguration config;
    config.setAutoReport(false);
    config.setControllerType(CONTROLLER_TYPE_GAMEPAD);
    config.setAxesMin(-32767);
    config.setAxesMax(32767);
    bleGamepad.begin(&config);
    bleStarted = true;
  }
  drawBleScreen(false);
}

void bootSlot(int idx) {
  if (idx < 0 || idx >= numEntries || entries[idx].empty) return;

  if (entries[idx].part == NULL) {
    enterBleMode();
    return;
  }

  const esp_partition_t* part = entries[idx].part;
  lcd.setBrightness(220);
  ui->fillScreen(C_BG);
  useCardFont();
  char line[48];
  snprintf(line, sizeof(line), "Booting %s", entries[idx].title);
  drawFit(line, 20, 105, 280, C_OK, C_BG);
  clockSave();                              // best baseline for the next start
  present();
  delay(300);

  esp_err_t err = esp_ota_set_boot_partition(part);
  if (err == ESP_OK) {
    esp_restart();
  } else {
    snprintf(line, sizeof(line), "OTA Err: 0x%X", (unsigned)err);
    drawFit(line, 20, 135, 280, C_BAD, C_BG);
    present();
    delay(2500);
    drawMenuScreen();
  }
}

static void selectIndex(int idx) {
  if (idx == selected || idx < 0 || idx >= numEntries || entries[idx].empty) return;
  int old = selected;
  selected = idx;
  if (pageOf(old) != pageOf(selected)) {
    drawHeader();
    drawGrid();
  } else {
    drawCard(old);
    drawCard(selected);
  }
  drawFooter();
}

// Shared by gamepad, analog stick and keyboard
void handleNav(NavCmd c) {
  if (editingClock) { editorNav(c); return; }

  int first = pageOf(selected) * PER_PAGE;
  int slot = selected - first;
  int colStart = first + (slot / PER_COL) * PER_COL;
  int colCount = min(PER_COL, numEntries - colStart);
  while (colCount > 1 && entries[colStart + colCount - 1].empty) colCount--;
  int row = selected - colStart;

  switch (c) {
    case NAV_UP:   selectIndex(colStart + (row + colCount - 1) % colCount); break;
    case NAV_DOWN: selectIndex(colStart + (row + 1) % colCount); break;
    case NAV_RIGHT: {
      int t = selected + PER_COL;
      if (slot < PER_COL) {                         // left -> right column
        int to = min(t, numEntries - 1);
        while (to > first + PER_COL && entries[to].empty) to--;
        if (to >= first + PER_COL) selectIndex(to);
      } else if (first + PER_PAGE < numEntries) {   // next page
        selectIndex(min(t, numEntries - 1));
      }
      break;
    }
    case NAV_LEFT: {
      int to = selected - PER_COL;
      while (to > 0 && entries[to].empty) to--;
      selectIndex(to);
      break;
    }   // ignored at the first column
    case NAV_OK:    manualWake = false; bootSlot(selected); break;
    case NAV_CLOCK: openClockEditor(); break;
    default: break;
  }
}

static void showPage(int page) {
  if (page < 0 || page >= totalPages()) return;
  selectIndex(page * PER_PAGE);
}

// USB or PS/2 keyboard (HID usage codes): PgUp/PgDn pages, arrows/WASD move, Enter/Space boot, 1-8 jump+boot, T clock, Esc back
void handleKey(uint8_t k) {
  if (appMode != 0) {
    if (k == 0x29) { appMode = 0; drawMenuScreen(); }
    return;
  }
  if      (k == 0x52 || k == 0x1A) handleNav(NAV_UP);
  else if (k == 0x51 || k == 0x16) handleNav(NAV_DOWN);
  else if (k == 0x50 || k == 0x04) handleNav(NAV_LEFT);
  else if (k == 0x4F || k == 0x07) handleNav(NAV_RIGHT);
  else if (k == 0x28 || k == 0x58 || k == 0x2C) handleNav(NAV_OK);
  else if (k == 0x29) handleNav(NAV_BACK);
  else if (k == 0x4B && !editingClock) showPage(pageOf(selected) - 1);   // PgUp
  else if (k == 0x4E && !editingClock) showPage(pageOf(selected) + 1);   // PgDn
  else if (k == 0x17) { if (!editingClock) handleNav(NAV_CLOCK); }
  else if (k >= 0x1E && k <= 0x25 && !editingClock) {          // 1..8 on the current page
    int idx = pageOf(selected) * PER_PAGE + (k - 0x1E);
    if (idx < numEntries) {
      selectIndex(idx);
      manualWake = false;
      bootSlot(idx);
    }
  }
}

static void editorMouse(uint8_t pressed, int wheel) {
  if (wheel && edField < 5) editorNav(wheel < 0 ? NAV_UP : NAV_DOWN);
  if (!editingClock) return;
  if (pressed & 0x02) { editorNav(NAV_BACK); return; }
  if (!(pressed & 0x01) || ui != &canvas) return;

  static const int xs[5] = { 24, 94, 138, 196, 252 };
  static const int ws[5] = { 60, 36, 36, 36, 36 };
  if (mouseY >= 100 && mouseY < 124) {
    for (int i = 0; i < 5; i++)
      if (mouseX >= xs[i] && mouseX < xs[i] + ws[i]) { edField = i; drawEditorFields(); }
  } else if (mouseY >= 144 && mouseY < 168) {
    if (mouseX >= 64 && mouseX < 144) closeClockEditor(true);
    else if (mouseX >= 176 && mouseX < 256) closeClockEditor(false);
  }
}

// Card under the pointer on the current page, or -1
static int tileAt() {
  if (mouseY < 28 || mouseY >= 28 + PER_COL * 34 || (mouseY - 28) % 34 >= 30) return -1;
  int col;
  if (mouseX >= 4 && mouseX < 158) col = 0;
  else if (mouseX >= 162 && mouseX < 316) col = 1;
  else return -1;
  int idx = pageOf(selected) * PER_PAGE + col * PER_COL + (mouseY - 28) / 34;
  return (idx < numEntries && !entries[idx].empty) ? idx : -1;
}

// Pointer moved with no button held. selectIndex() redraws only when the selection changes.
static void menuHover() {
  if (mouseY >= 224) {                             // page dots
    int dot = mouseX - (indicatorX() + 22);
    if (dot >= 0 && dot / 9 < totalPages() && dot / 9 != pageOf(selected)) showPage(dot / 9);
  } else {
    selectIndex(tileAt());
  }
}

// Left click boots the card under the pointer. Page dots and "1/2" work too.
static void menuClick() {
  if (mouseY >= 224 && mouseX >= indicatorX() - 4) {
    int dot = mouseX - (indicatorX() + 22);       // dots are 9 px apart
    if (dot >= 0 && dot / 9 < totalPages()) showPage(dot / 9);
    else showPage((pageOf(selected) + 1) % totalPages());
    return;
  }
  int idx = tileAt();
  if (idx < 0) return;
  selectIndex(idx);
  manualWake = false;
  bootSlot(idx);
}

static void handlePs2() {
  static uint8_t buttons = 0;
  static uint32_t lastWheel = 0;
  ps2_event_t e;
  while (ps2_poll(&e)) {
    if (e.type == PS2_EV_KEY) { handleKey(e.hid); continue; }
    uint8_t now = e.buttons;                      // already debounced, includes middle
    uint8_t pressed = now & ~buttons;             // edge triggered
    buttons = now;
    mousePresent = true;
    mouseX = constrain(mouseX + e.dx, 0, 319);
    mouseY = constrain(mouseY + e.dy, 0, 239);
    if (appMode != 0) continue;
    if (editingClock) { editorMouse(pressed, e.wheel); continue; }
    if (e.wheel && millis() - lastWheel >= 200) {
      lastWheel = millis();
      showPage(pageOf(selected) + e.wheel);
    }
    if (ui != &canvas) continue;                  // no pointer without PSRAM
    if (pressed & 0x04) openClockEditor();
    else if (pressed & 0x02) showPage((pageOf(selected) + 1) % totalPages());
    else if (pressed & 0x01) menuClick();
    else if (!now && (e.dx || e.dy)) menuHover();
  }
}

// Probing lives in ps2.h (only after 2 s of silence).
// GPIO 5/6 is shared with the Sega pad, so that port is re-probed only if PS/2 was there at boot.
static void ps2Hotplug() {
  if (ps2_hotplug(ps2PortB ? 3 : 1)) mousePresent = ps2Mouse();
}

static void handlePadMenu() {
  static unsigned long lastStickMove = 0;

  if      (btnJustPressed(BTN_UP))    handleNav(NAV_UP);
  else if (btnJustPressed(BTN_DOWN))  handleNav(NAV_DOWN);
  else if (btnJustPressed(BTN_LEFT))  handleNav(NAV_LEFT);
  else if (btnJustPressed(BTN_RIGHT)) handleNav(NAV_RIGHT);
  else if (btnJustPressed(BTN_CROSS) || btnJustPressed(BTN_START)) handleNav(NAV_OK);
  else if (btnJustPressed(BTN_CIRCLE)) handleNav(NAV_BACK);
  else if (btnJustPressed(BTN_SELECT)) { if (!editingClock) handleNav(NAV_CLOCK); }
  else if (padType == 1 && millis() - lastStickMove > 220) {   // PS1 left stick
    int lx = psxData[7], ly = psxData[8];
    if      (ly < 55)  handleNav(NAV_UP);
    else if (ly > 200) handleNav(NAV_DOWN);
    else if (lx < 55)  handleNav(NAV_LEFT);
    else if (lx > 200) handleNav(NAV_RIGHT);
    else return;
    lastStickMove = millis();
  }
}

void setup() {
  lcd.init();
  lcd.setRotation(3);
  canvas.setPsram(true);
  canvas.setColorDepth(16);
  if (canvas.createSprite(320, 240) != nullptr) ui = &canvas;
  clockRestore();
  delay(400);                                  // PS/2 devices need a moment after power-on
  int ps2a = ps2_init_port(0, 1, 2);
  int ps2b = ps2_init_port(1, 5, 6);
  ps2PortB = ps2b != PS2_NONE;
  mousePresent = ps2a == PS2_MOUSE || ps2b == PS2_MOUSE;
  pollController();
  lastPadType = padType;
  scanPartitions();
  drawMenuScreen();
  present();
  startUsbHost();
  startSdMonitor();
}

void loop() {
  static uint32_t lastStoreGen = 0;
  static time_t lastMinute = 0;
  static int lastInput = -1;
  int currentPad = pollController();

  uint8_t key;
  while (kbQueue && xQueueReceive(kbQueue, &key, 0) == pdTRUE) handleKey(key);
  handlePs2();
  if (appMode == 0) ps2Hotplug();
  present();

  if (appMode == 0) {
    if (currentPad > 0) handlePadMenu();
    if (appMode != 0) return;                   // the BLE pad entry was just chosen

    time_t minute = time(NULL) / 60;
    if (minute != lastMinute) { lastMinute = minute; drawHeader(); }

    if (!editingClock) {                        // don't paint over the overlay
      if (currentPad != lastPadType || inputState() != lastInput) {
        lastPadType = currentPad;
        lastInput = inputState();
        drawFooter();
      }
      if (storeGen != lastStoreGen) {
        lastStoreGen = storeGen;
        drawStorage();
      }
    }
    present();
    delay(20);
  } else {
    bool bleNow = bleGamepad.isConnected();

    if (!screenSleeping && !manualWake && (millis() - bleWakeTimer > 3000)) {
      screenSleeping = true;
      lcd.setBrightness(0);
    }

    if (currentPad != lastPadType || bleNow != lastBleConn) {
      manualWake = false;
      drawBleScreen(false);
      present();
    }

    if (currentPad == 0) {
      delay(10);
      return;
    }

    if (btnPressed(BTN_SELECT) && btnJustPressed(BTN_TRIANGLE)) {
      if (screenSleeping) {
        manualWake = true;
        drawBleScreen(true);
        present();
      } else {
        manualWake = false;
        screenSleeping = true;
        lcd.setBrightness(0);
      }
    }

    bool exitPsx  = (currentPad == 1 && btnPressed(BTN_SELECT) && btnPressed(BTN_START) && btnPressed(BTN_L1) && btnPressed(BTN_R1));
    bool exitSega = (currentPad == 2 && btnPressed(BTN_SELECT) && btnPressed(BTN_START) && btnPressed(BTN_CROSS) && btnPressed(BTN_SQUARE));
    if (exitPsx || exitSega) {
      appMode = 0;
      drawMenuScreen();
      delay(300);
      return;
    }

    if (bleNow) {
      btnPressed(BTN_CROSS)    ? bleGamepad.press(BUTTON_1) : bleGamepad.release(BUTTON_1);
      btnPressed(BTN_CIRCLE)   ? bleGamepad.press(BUTTON_2) : bleGamepad.release(BUTTON_2);
      btnPressed(BTN_SQUARE)   ? bleGamepad.press(BUTTON_3) : bleGamepad.release(BUTTON_3);
      btnPressed(BTN_TRIANGLE) ? bleGamepad.press(BUTTON_4) : bleGamepad.release(BUTTON_4);
      btnPressed(BTN_L1)       ? bleGamepad.press(BUTTON_5) : bleGamepad.release(BUTTON_5);
      btnPressed(BTN_R1)       ? bleGamepad.press(BUTTON_6) : bleGamepad.release(BUTTON_6);
      btnPressed(BTN_L2)       ? bleGamepad.press(BUTTON_7) : bleGamepad.release(BUTTON_7);
      btnPressed(BTN_R2)       ? bleGamepad.press(BUTTON_8) : bleGamepad.release(BUTTON_8);
      btnPressed(BTN_SELECT)   ? bleGamepad.press(BUTTON_9) : bleGamepad.release(BUTTON_9);
      btnPressed(BTN_START)    ? bleGamepad.press(BUTTON_10): bleGamepad.release(BUTTON_10);
      btnPressed(BTN_L3)       ? bleGamepad.press(BUTTON_11): bleGamepad.release(BUTTON_11);
      btnPressed(BTN_R3)       ? bleGamepad.press(BUTTON_12): bleGamepad.release(BUTTON_12);

      uint8_t hat = HAT_CENTERED;
      bool up = btnPressed(BTN_UP);
      bool down = btnPressed(BTN_DOWN);
      bool left = btnPressed(BTN_LEFT);
      bool right = btnPressed(BTN_RIGHT);

      if (up && right) hat = HAT_UP_RIGHT;
      else if (up && left) hat = HAT_UP_LEFT;
      else if (down && right) hat = HAT_DOWN_RIGHT;
      else if (down && left) hat = HAT_DOWN_LEFT;
      else if (up) hat = HAT_UP;
      else if (down) hat = HAT_DOWN;
      else if (left) hat = HAT_LEFT;
      else if (right) hat = HAT_RIGHT;
      bleGamepad.setHat1(hat);

      bleGamepad.setRightThumb(formatAxis(psxData[5]), formatAxis(psxData[6]));
      bleGamepad.setLeftThumb(formatAxis(psxData[7]), formatAxis(psxData[8]));

      bleGamepad.sendReport();
    }
    delay(10);
  }
}
