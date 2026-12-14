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
  char title[36];
  const esp_partition_t* part;
};

BootEntry entries[12];
int numEntries = 0;
int selected = 0;
bool psxConnected = false;

void scanPartitions() {
  numEntries = 0;
  esp_partition_iterator_t it = esp_partition_find(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);

  while (it != NULL && numEntries < 12) {
    const esp_partition_t* p = esp_partition_get(it);
    if (p->address != 0x10000) {
      uint8_t magic = 0;
      esp_partition_read(p, 0, &magic, 1);
      if (strcmp(p->label, "ext-app") == 0) {
        snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
                 "PS1 BLE Pad (0x%lX)", (unsigned long)p->address);
      } else {
        snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
                 "%s 0x%lX [%02X]", p->label, (unsigned long)p->address, magic);
      }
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
  delay(300);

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

void drawStatus() {
  tft.fillRect(16, 206, 290, 34, TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(psxConnected ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
  tft.setCursor(20, 208);
  tft.print(psxConnected ? "PS1 Pad: CONNECTED" : "PS1 Pad: Waiting...");

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(20, 222);
  tft.print("D-Pad / Stick: Select  |  X / Start: Boot");
}

void drawMenu() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(20, 10);
  tft.println("ESP32-S3 BOOT MENU");
  tft.drawFastHLine(20, 32, 280, TFT_DARKGREY);

  int maxShow = numEntries > 7 ? 7 : numEntries;
  for (int i = 0; i < maxShow; i++) {
    int y = 38 + (i * 23);
    if (i == selected) {
      tft.fillRoundRect(16, y - 2, 288, 20, 4, TFT_NAVY);
      tft.setTextColor(TFT_YELLOW, TFT_NAVY);
    } else {
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
    }
    tft.setCursor(22, y);
    tft.println(entries[i].title);
  }

  drawStatus();
}

void setup() {
  tft.init();
  tft.setRotation(3);
  tft.setBrightness(220);

  psxConnected = psx.begin();
  scanPartitions();
  drawMenu();
}

void loop() {
  static unsigned long lastStickMove = 0;

  bool nowConnected = psx.read();
  if (nowConnected != psxConnected) {
    psxConnected = nowConnected;
    drawStatus();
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
      selected = (selected + 1) % numEntries;
      drawMenu();
    } else if (moveUp) {
      selected = (selected - 1 + numEntries) % numEntries;
      drawMenu();
    } else if (psx.buttonJustPressed(PSB_CROSS) || psx.buttonJustPressed(PSB_START)) {
      bootSlot(selected);
    }
  }
  delay(20);
}
