#include <LovyanGFX.hpp>
#include "esp_ota_ops.h"
#include "esp_partition.h"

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

// Direct Retro-Go-style PSX/PS2 SPI reader (wired PS1 + 2.4GHz wireless receivers)
const byte PIN_PSX_DAT = 15; // DI (10k pull-up to 3.3V)
const byte PIN_PSX_CMD = 16; // DO
const byte PIN_PSX_ATT = 17; // CS1
const byte PIN_PSX_CLK = 18; // CLK

uint8_t psxData[9];
uint16_t btnCurr = 0;
uint16_t btnPrev = 0;
bool psxConnected = false;

void psxInit() {
  pinMode(PIN_PSX_DAT, INPUT_PULLUP);
  pinMode(PIN_PSX_CMD, OUTPUT);
  pinMode(PIN_PSX_ATT, OUTPUT);
  pinMode(PIN_PSX_CLK, OUTPUT);
  digitalWrite(PIN_PSX_ATT, HIGH);
  digitalWrite(PIN_PSX_CLK, HIGH);
  digitalWrite(PIN_PSX_CMD, HIGH);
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

bool psxPoll() {
  btnPrev = btnCurr;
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
  btnCurr = 0;
  return false;
}

#define PSX_SELECT   (1 << 0)
#define PSX_START    (1 << 3)
#define PSX_UP       (1 << 4)
#define PSX_RIGHT    (1 << 5)
#define PSX_DOWN     (1 << 6)
#define PSX_LEFT     (1 << 7)
#define PSX_CROSS    (1 << 14)

bool btnJustPressed(uint16_t mask) {
  return (btnCurr & mask) && !(btnPrev & mask);
}

struct BootEntry {
  char title[36];
  const esp_partition_t* part;
};

BootEntry entries[10];
int numEntries = 0;
int selected = 0;

void scanPartitions() {
  numEntries = 0;
  esp_partition_iterator_t it = esp_partition_find(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);

  while (it != NULL && numEntries < 10) {
    const esp_partition_t* p = esp_partition_get(it);
    bool isSubCore = (strcmp(p->label, "retro-core") == 0 ||
                      strcmp(p->label, "prboom-go") == 0 ||
                      strcmp(p->label, "gwenesis") == 0 ||
                      strcmp(p->label, "fmsx") == 0);

    if (p->address != 0x4C0000 && !isSubCore) {
      uint8_t magic = 0;
      esp_partition_read(p, 0, &magic, 1);
      if (magic == 0xE9) {
        if (p->address == 0x10000) {
          snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
                   "1. Retro-Go Console");
          entries[numEntries].part = p;
          if (numEntries > 0) {
            BootEntry tmp = entries[0];
            entries[0] = entries[numEntries];
            entries[numEntries] = tmp;
          }
        } else if (p->address == 0x5C0000 || strcmp(p->label, "ext-app") == 0) {
          snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
                   "2. PS1 BLE Controller");
          entries[numEntries].part = p;
        } else {
          snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
                   "%d. %s (0x%lX)", numEntries + 1, p->label, (unsigned long)p->address);
          entries[numEntries].part = p;
        }
        numEntries++;
      }
    }
    it = esp_partition_next(it);
  }
  esp_partition_iterator_release(it);
}

void drawMenuItems() {
  int maxShow = numEntries > 5 ? 5 : numEntries;
  for (int i = 0; i < maxShow; i++) {
    int y = 48 + (i * 30);
    if (i == selected) {
      tft.fillRoundRect(16, y - 4, 288, 24, 5, TFT_NAVY);
      tft.setTextSize(2);
      tft.setTextColor(TFT_YELLOW, TFT_NAVY);
    } else {
      // Overwrite only this row's background in black (no full-screen clear!)
      tft.fillRect(16, y - 4, 288, 24, TFT_BLACK);
      tft.setTextSize(2);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
    }
    tft.setCursor(24, y);
    tft.println(entries[i].title);
  }
}

void drawStatus() {
  tft.fillRect(16, 202, 290, 36, TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(psxConnected ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
  tft.setCursor(20, 204);
  tft.print(psxConnected ? "PS1/Wireless Pad: CONNECTED" : "PS1/Wireless Pad: Waiting...");

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(20, 220);
  tft.print("D-Pad / Stick: Select  |  X / Start: Boot");
}

void drawFullScreen() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(20, 14);
  tft.println("ESP32-S3 BOOT MENU");
  tft.drawFastHLine(20, 38, 280, TFT_DARKGREY);

  drawMenuItems();
  drawStatus();
}

void bootSlot(int idx) {
  if (idx < 0 || idx >= numEntries || entries[idx].part == NULL) return;
  const esp_partition_t* part = entries[idx].part;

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
    drawFullScreen();
  }
}

void setup() {
  tft.init();
  tft.setRotation(3);
  tft.setBrightness(220);

  psxInit();
  psxConnected = psxPoll();
  scanPartitions();
  drawFullScreen();
}

void loop() {
  static unsigned long lastStickMove = 0;

  bool nowConnected = psxPoll();
  if (nowConnected != psxConnected) {
    psxConnected = nowConnected;
    drawStatus();
  }

  if (psxConnected && numEntries > 0) {
    bool moveDown = btnJustPressed(PSX_DOWN);
    bool moveUp   = btnJustPressed(PSX_UP);

    if ((millis() - lastStickMove > 220)) {
      if (psxData[8] > 200) { moveDown = true; lastStickMove = millis(); }
      else if (psxData[8] < 55) { moveUp = true; lastStickMove = millis(); }
    }

    if (moveDown) {
      selected = (selected + 1) % numEntries;
      drawMenuItems(); // Updates only the rows—zero flicker!
    } else if (moveUp) {
      selected = (selected - 1 + numEntries) % numEntries;
      drawMenuItems(); // Updates only the rows—zero flicker!
    } else if (btnJustPressed(PSX_CROSS) || btnJustPressed(PSX_START)) {
      bootSlot(selected);
    }
  }
  delay(20);
}
