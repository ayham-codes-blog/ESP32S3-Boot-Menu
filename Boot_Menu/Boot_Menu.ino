#include <LovyanGFX.hpp>
#include <BleGamepad.h>
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "usb/usb_host.h"   // ESP-IDF USB host stack (GPIO19 = D-, GPIO20 = D+)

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

LGFX tft;
BleGamepad bleGamepad("PS1 & Sega BLE Pad", "Espressif", 100);

// =====================================================================
//  USB HID boot-keyboard host (GPIO 19 / 20, same pins RetroGo uses)
//  Plain ESP-IDF usb_host API, no extra library. Keyboard must be plugged
//  in directly (the IDF host in core 3.1.1 has no hub support).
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

// HID class request, no data stage (SET_PROTOCOL / SET_IDLE)
static bool hidClassRequest(uint8_t req, uint16_t val, uint16_t idx) {
  usb_transfer_t* t = NULL;
  if (usb_host_transfer_alloc(sizeof(usb_setup_packet_t), 0, &t) != ESP_OK) return false;
  usb_setup_packet_t* s = (usb_setup_packet_t*)t->data_buffer;
  s->bmRequestType = 0x21;                  // host->device, class, interface
  s->bRequest = req;
  s->wValue = val;
  s->wIndex = idx;
  s->wLength = 0;
  t->num_bytes = sizeof(usb_setup_packet_t);
  t->device_handle = kbDev;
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

static void kbTryAttach(uint8_t addr) {
  if (kbDev) return;                        // already have a keyboard
  usb_device_handle_t dev = NULL;
  if (usb_host_device_open(kbClient, addr, &dev) != ESP_OK) return;

  const usb_config_desc_t* cfg = NULL;
  if (usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK || !cfg) {
    usb_host_device_close(kbClient, dev);
    return;
  }

  // Walk the descriptors for a HID boot-keyboard interface and its interrupt IN endpoint
  const uint8_t* p = (const uint8_t*)cfg;
  int total = cfg->wTotalLength;
  int pos = 0;
  int ifNum = -1;
  bool inKbIface = false;
  uint8_t epAddr = 0;
  uint16_t epMps = 0;
  while (pos + 2 <= total && p[pos] >= 2) {
    uint8_t len = p[pos], type = p[pos + 1];
    if (type == 0x04 && len >= 9) {         // interface descriptor
      inKbIface = (ifNum < 0) && p[pos + 5] == 0x03 && p[pos + 6] == 0x01 && p[pos + 7] == 0x01;
      if (inKbIface) ifNum = p[pos + 2];
    } else if (type == 0x05 && len >= 7 && inKbIface && epAddr == 0) {   // endpoint descriptor
      if ((p[pos + 2] & 0x80) && (p[pos + 3] & 0x03) == 0x03) {         // interrupt IN
        epAddr = p[pos + 2];
        epMps = p[pos + 4] | (p[pos + 5] << 8);
      }
    }
    pos += len;
  }
  if (ifNum < 0 || epAddr == 0 || epMps == 0) {
    usb_host_device_close(kbClient, dev);
    return;
  }

  if (usb_host_interface_claim(kbClient, dev, ifNum, 0) != ESP_OK) {
    usb_host_device_close(kbClient, dev);
    return;
  }
  kbDev = dev;
  kbIface = ifNum;

  hidClassRequest(0x0B, 0, ifNum);          // SET_PROTOCOL: boot protocol (errors ignored)
  hidClassRequest(0x0A, 0, ifNum);          // SET_IDLE: 0 (many keyboards stall this, ignored)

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
    for (int i = 0; i < n; i++) kbTryAttach(addrs[i]);
  }

  for (;;) {
    usb_host_client_handle_events(kbClient, pdMS_TO_TICKS(100));
    if (goneFlag) {
      goneFlag = false;
      if (kbDev && goneDev == kbDev) kbDetach();
    }
    if (pendingAddr) {
      uint8_t a = pendingAddr;
      pendingAddr = 0;
      kbTryAttach(a);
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
  pinMode(PIN_SEGA_CS, INPUT_PULLUP);
  pinMode(PIN_SEGA_SEL, INPUT_PULLUP);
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
  if (trySegaPoll()) {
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

int appMode = 0;
bool bleStarted = false;
bool lastBleConn = false;
bool screenSleeping = false;
bool manualWake = false;
bool lastKbConn = false;
unsigned long bleWakeTimer = 0;

struct BootEntry {
  char title[36];
  const esp_partition_t* part;
};

BootEntry entries[10];
int numEntries = 0;
int selected = 0;
// Friendly names for partitions by label. Order here = order in the menu.
struct KnownApp { const char* label; const char* title; };
static const KnownApp KNOWN_APPS[] = {
  { "usb-hid",  "USB KB/Mouse + Pad" },
  { "mediabox", "MediaBox" },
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

void scanPartitions() {
  numEntries = 0;

  snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "1. PS1/Sega BLE Pad");
  entries[numEntries].part = NULL;
  numEntries++;

  const esp_partition_t* rg = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "launcher");
  if (rg != NULL) {
    snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "2. Retro-Go Console");
    entries[numEntries].part = rg;
    numEntries++;
  }

  const esp_partition_t* running = esp_ota_get_running_partition();

  // Named apps first, in a fixed order
  for (size_t k = 0; k < sizeof(KNOWN_APPS) / sizeof(KNOWN_APPS[0]) && numEntries < 10; k++) {
    const esp_partition_t* p = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, KNOWN_APPS[k].label);
    if (p == NULL || p == running || !partHasImage(p)) continue;
    snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
             "%d. %s", numEntries + 1, KNOWN_APPS[k].title);
    entries[numEntries].part = p;
    numEntries++;
  }

  // Anything else that holds a valid image (future apps), shown by label + address
  esp_partition_iterator_t it = esp_partition_find(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);
  while (it != NULL && numEntries < 10) {
    const esp_partition_t* p = esp_partition_get(it);
    bool known = false;
    for (size_t k = 0; k < sizeof(KNOWN_APPS) / sizeof(KNOWN_APPS[0]); k++)
      if (strcmp(p->label, KNOWN_APPS[k].label) == 0) known = true;
    bool hidden = labelIn(p->label, HIDDEN_LABELS, sizeof(HIDDEN_LABELS) / sizeof(HIDDEN_LABELS[0]));
    if (!known && !hidden && p != running && partHasImage(p)) {
      snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
               "%d. %s (0x%lX)", numEntries + 1, p->label, (unsigned long)p->address);
      entries[numEntries].part = p;
      numEntries++;
    }
    it = esp_partition_next(it);
  }
  esp_partition_iterator_release(it);
}

void drawMenuItems() {
  const int VISIBLE = 5;
  int top = (selected >= VISIBLE) ? selected - VISIBLE + 1 : 0;
  for (int row = 0; row < VISIBLE; row++) {
    int i = top + row;
    int y = 48 + (row * 30);
    if (i >= numEntries) {
      tft.fillRect(16, y - 4, 288, 24, TFT_BLACK);
      continue;
    }
    if (i == selected) {
      tft.fillRoundRect(16, y - 4, 288, 24, 5, TFT_NAVY);
      tft.setTextSize(2);
      tft.setTextColor(TFT_YELLOW, TFT_NAVY);
    } else {
      tft.fillRect(16, y - 4, 288, 24, TFT_BLACK);
      tft.setTextSize(2);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
    }
    tft.setCursor(24, y);
    tft.println(entries[i].title);
  }
}

void drawStatus() {
  tft.fillRect(16, 200, 290, 40, TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(20, 202);
  if (padType == 1) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.print("Pad: PS1 / WIRELESS CONNECTED");
  } else if (padType == 2) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.print("Pad: SEGA 6-BUTTON CONNECTED");
  } else {
    tft.setTextColor(TFT_ORANGE, TFT_BLACK);
    tft.print("Pad: Waiting for PS1 or Sega...");
  }

  tft.setCursor(20, 213);
  if (kbConnected) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.print("Keyboard: USB CONNECTED");
  } else {
    tft.setTextColor(TFT_ORANGE, TFT_BLACK);
    tft.print("Keyboard: plug in USB (GPIO 19/20)");
  }

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(20, 226);
  tft.print("Arrows/D-Pad: Select | Enter/X/Start: Boot");
}

void drawMenuScreen() {
  screenSleeping = false;
  tft.setBrightness(220);
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(20, 14);
  tft.println("ESP32-S3 BOOT MENU");
  tft.drawFastHLine(20, 38, 280, TFT_DARKGREY);

  drawMenuItems();
  drawStatus();
}

void drawBleScreen(bool keepAwake) {
  screenSleeping = false;
  bleWakeTimer = millis();
  tft.setBrightness(140);
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(20, 18);
  tft.println("PS1 & SEGA BLE PAD");
  tft.drawFastHLine(20, 44, 280, TFT_DARKGREY);

  bool connected = bleGamepad.isConnected();
  lastBleConn = connected;
  lastPadType = padType;

  tft.setCursor(20, 72);
  tft.setTextColor(connected ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
  tft.println(connected ? "BT: CONNECTED" : "BT: Pairing / Waiting...");

  tft.setCursor(20, 104);
  if (padType == 1) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.println("Pad: PS1 / WIRELESS");
  } else if (padType == 2) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.println("Pad: SEGA 6-BUTTON");
  } else {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.println("Pad: NOT DETECTED");
  }

  tft.setTextSize(1);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.setCursor(20, 148);
  tft.println(keepAwake ? "Screen stays ON (SEL/MODE+X to sleep)" : "Screen sleeps in 3s to save battery...");

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(20, 185);
  tft.println("PS1: SEL+TRIANGLE | Sega: MODE+X -> Screen");
  tft.setCursor(20, 202);
  tft.println("PS1: SEL+ST+L1+R1 | Sega: ST+MODE+A+C -> Menu");
  tft.setCursor(20, 219);
  tft.println("USB keyboard: Esc -> Menu");
}

void enterBleMode() {
  appMode = 1;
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
  if (idx < 0 || idx >= numEntries) return;

  if (entries[idx].part == NULL) {
    enterBleMode();
    return;
  }

  const esp_partition_t* part = entries[idx].part;
  tft.setBrightness(220);
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setCursor(20, 95);
  tft.printf("Booting %s", part->label);
  tft.setCursor(20, 125);
  tft.printf("Addr: 0x%lX", (unsigned long)part->address);
  delay(300);

  esp_err_t err = esp_ota_set_boot_partition(part);
  if (err == ESP_OK) {
    esp_restart();
  } else {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.setCursor(20, 160);
    tft.printf("OTA Err: 0x%X", err);
    delay(2500);
    drawMenuScreen();
  }
}

// USB keyboard: arrows/WASD move, Enter/Space boot, 1-9 jump+boot, Esc leaves BLE pad mode
void handleKey(uint8_t k) {
  if (appMode == 0) {
    if (k == 0x51 || k == 0x4F || k == 0x16) {            // Down, Right, S
      if (numEntries > 0) { selected = (selected + 1) % numEntries; drawMenuItems(); }
    } else if (k == 0x52 || k == 0x50 || k == 0x1A) {     // Up, Left, W
      if (numEntries > 0) { selected = (selected - 1 + numEntries) % numEntries; drawMenuItems(); }
    } else if (k == 0x28 || k == 0x58 || k == 0x2C) {     // Enter, keypad Enter, Space
      manualWake = false;
      bootSlot(selected);
    } else if (k >= 0x1E && k <= 0x26) {                  // 1..9
      int idx = k - 0x1E;
      if (idx < numEntries) {
        selected = idx;
        drawMenuItems();
        manualWake = false;
        bootSlot(idx);
      }
    }
  } else if (k == 0x29) {                                 // Esc
    appMode = 0;
    drawMenuScreen();
  }
}

void setup() {
  tft.init();
  tft.setRotation(3);
  pollController();
  lastPadType = padType;
  scanPartitions();
  startUsbHost();
  drawMenuScreen();
}

void loop() {
  static unsigned long lastStickMove = 0;
  int currentPad = pollController();

  uint8_t key;
  while (kbQueue && xQueueReceive(kbQueue, &key, 0) == pdTRUE) handleKey(key);
  if (kbConnected != lastKbConn) {
    lastKbConn = kbConnected;
    if (appMode == 0) drawStatus();
  }

  if (appMode == 0) {
    if (currentPad != lastPadType) {
      lastPadType = currentPad;
      drawStatus();
    }

    if (currentPad > 0 && numEntries > 0) {
      bool moveDown = btnJustPressed(BTN_DOWN);
      bool moveUp   = btnJustPressed(BTN_UP);

      if (currentPad == 1 && (millis() - lastStickMove > 220)) {
        if (psxData[8] > 200) { moveDown = true; lastStickMove = millis(); }
        else if (psxData[8] < 55) { moveUp = true; lastStickMove = millis(); }
      }

      if (moveDown) {
        selected = (selected + 1) % numEntries;
        drawMenuItems();
      } else if (moveUp) {
        selected = (selected - 1 + numEntries) % numEntries;
        drawMenuItems();
      } else if (btnJustPressed(BTN_CROSS) || btnJustPressed(BTN_START)) {
        manualWake = false;
        bootSlot(selected);
      }
    }
    delay(20);
  } else {
    bool bleNow = bleGamepad.isConnected();

    if (!screenSleeping && !manualWake && (millis() - bleWakeTimer > 3000)) {
      screenSleeping = true;
      tft.setBrightness(0);
    }

    if (currentPad != lastPadType || bleNow != lastBleConn) {
      manualWake = false;
      drawBleScreen(false);
    }

    if (currentPad == 0) {
      delay(10);
      return;
    }

    if (btnPressed(BTN_SELECT) && btnJustPressed(BTN_TRIANGLE)) {
      if (screenSleeping) {
        manualWake = true;
        drawBleScreen(true);
      } else {
        manualWake = false;
        screenSleeping = true;
        tft.setBrightness(0);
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
