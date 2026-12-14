#include <LovyanGFX.hpp>
#include <PsxControllerBitBang.h>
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
PsxControllerBitBang<17, 16, 15, 18> psx;

struct BootEntry {
  char title[32];
  const esp_partition_t* part;
};

BootEntry entries[8];
int numEntries = 0;
int selected = 0;
unsigned long startTime;
bool userMoved = false;
bool psxConnected = false;

void scanPartitions() {
  numEntries = 0;
  esp_partition_iterator_t it = esp_partition_find(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);

  while (it != NULL && numEntries < 8) {
    const esp_partition_t* p = esp_partition_get(it);
    if (p->address == 0x4C0000) {
      snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "1. Retro-Go Console");
      entries[numEntries].part = p;
      numEntries++;
    } else if (p->address == 0x5C0000) {
      snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "2. PS1 BLE Controller");
      entries[numEntries].part = p;
      numEntries++;
    } else if (p->address == 0x740000) {
      snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "3. Extra App Slot");
      entries[numEntries].part = p;
      numEntries++;
    }
    it = esp_partition_next(it);
  }
  esp_partition_iterator_release(it);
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
  delay(350);

  esp_err_t err = esp_ota_set_boot_partition(part);
  if (err == ESP_OK) {
    esp_restart();
  } else {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.setCursor(20, 160);
    tft.printf("OTA Err: 0x%X", err);
    delay(2500);
    drawMenu();
  }
}

void drawStatus(int rem) {
  tft.fillRect(16, 195, 290, 40, TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(psxConnected ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
  tft.setCursor(20, 198);
  tft.print(psxConnected ? "PS1 Pad: CONNECTED (D-Pad/Stick + X)" : "PS1 Pad: Waiting...");

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(20, 215);
  if (!userMoved && numEntries > 0) {
    tft.printf("Auto-booting #1 in %ds...", rem);
  } else {
    tft.print("Auto-boot paused.");
  }
}

void drawMenu() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(20, 18);
  tft.println("ESP32-S3 BOOT MENU");
  tft.drawFastHLine(20, 44, 280, TFT_DARKGREY);

  for (int i = 0; i < numEntries; i++) {
    int y = 60 + (i * 36);
    if (i == selected) {
      tft.fillRoundRect(16, y - 5, 288, 28, 6, TFT_NAVY);
      tft.setTextColor(TFT_YELLOW, TFT_NAVY);
    } else {
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
    }
    tft.setCursor(24, y);
    tft.println(entries[i].title);
  }

  drawStatus(4);
}

void setup() {
  tft.init();
  tft.setRotation(3);
  tft.setBrightness(220);

  psxConnected = psx.begin();
  scanPartitions();
  startTime = millis();
  drawMenu();
}

void loop() {
  static int lastSec = -1;
  static unsigned long lastStickMove = 0;

  bool nowConnected = psx.read();
  if (nowConnected != psxConnected) {
    psxConnected = nowConnected;
    drawStatus(4 - ((millis() - startTime) / 1000));
  }

  if (!userMoved && numEntries > 0) {
    int sec = (millis() - startTime) / 1000;
    if (sec >= 4) {
      bootSlot(0);
    } else if (sec != lastSec) {
      lastSec = sec;
      drawStatus(4 - sec);
    }
  }

  if (psxConnected && numEntries > 0) {
    bool moveDown = psx.buttonJustPressed(PSB_PAD_DOWN);
    bool moveUp   = psx.buttonJustPressed(PSB_PAD_UP);

    byte lx, ly;
    if (psx.getLeftAnalog(lx, ly) && (millis() - lastStickMove > 220)) {
      if (ly > 200) { moveDown = true; lastStickMove = millis(); }
      else if (ly < 55) { moveUp = true; lastStickMove = millis(); }
    }

    if (moveDown) {
      userMoved = true;
      selected = (selected + 1) % numEntries;
      drawMenu();
    } else if (moveUp) {
      userMoved = true;
      selected = (selected - 1 + numEntries) % numEntries;
      drawMenu();
    } else if (psx.buttonJustPressed(PSB_CROSS) || psx.buttonJustPressed(PSB_START)) {
      bootSlot(selected);
    }
  }
  delay(20);
}
