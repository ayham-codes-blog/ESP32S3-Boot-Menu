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

struct MenuItem {
  const char* label;
  const char* partName;
  esp_partition_subtype_t fallbackSubtype;
};

MenuItem items[] = {
  { "1. Retro-Go Console",   "launcher", ESP_PARTITION_SUBTYPE_APP_OTA_5 },
  { "2. PS1 BLE Controller", "ext-app",  ESP_PARTITION_SUBTYPE_APP_OTA_6 },
  { "3. Extra App Slot",     "ext-app2", ESP_PARTITION_SUBTYPE_APP_OTA_7 }
};
const int NUM_ITEMS = 3;
int selected = 0;
unsigned long startTime;
bool userMoved = false;

void bootSlot(int idx) {
  // Look up by partition name first, fallback to OTA subtype
  const esp_partition_t* part = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, items[idx].partName);
  if (part == NULL) {
    part = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, items[idx].fallbackSubtype, NULL);
  }

  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  if (part != NULL) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.setCursor(25, 100);
    tft.printf("Booting 0x%X...", part->address);
    delay(300);
    esp_err_t err = esp_ota_set_boot_partition(part);
    if (err == ESP_OK) {
      esp_restart();
    } else {
      tft.setTextColor(TFT_RED, TFT_BLACK);
      tft.setCursor(25, 130);
      tft.printf("OTA Err: 0x%X", err);
      delay(3000);
    }
  } else {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.setCursor(25, 110);
    tft.println("Partition not found!");
    delay(3000);
  }
}

void drawCountdown(int rem) {
  tft.fillRect(20, 218, 280, 16, TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(20, 220);
  if (!userMoved) {
    tft.printf("Auto-booting #1 in %ds...", rem);
  } else {
    tft.print("Auto-boot paused.");
  }
}

void drawMenu() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(20, 20);
  tft.println("ESP32-S3 BOOT MENU");
  tft.drawFastHLine(20, 46, 280, TFT_DARKGREY);

  for (int i = 0; i < NUM_ITEMS; i++) {
    int y = 65 + (i * 38);
    if (i == selected) {
      tft.fillRoundRect(16, y - 6, 288, 30, 6, TFT_NAVY);
      tft.setTextColor(TFT_YELLOW, TFT_NAVY);
    } else {
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
    }
    tft.setCursor(26, y);
    tft.println(items[i].label);
  }

  tft.setTextSize(1);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(20, 202);
  tft.println("PS1 D-Pad: Select  |  X / Start: Boot");
  drawCountdown(4);
}

void setup() {
  tft.init();
  tft.setRotation(3); // Flipped 180 degrees right-side up!
  tft.setBrightness(220);
  startTime = millis();
  drawMenu();
}

void loop() {
  static int lastSec = -1;
  if (!userMoved) {
    int sec = (millis() - startTime) / 1000;
    if (sec >= 4) {
      bootSlot(0);
    } else if (sec != lastSec) {
      lastSec = sec;
      drawCountdown(4 - sec);
    }
  }

  if (psx.read()) {
    if (psx.buttonJustPressed(PSB_PAD_DOWN)) {
      userMoved = true;
      selected = (selected + 1) % NUM_ITEMS;
      drawMenu();
    } else if (psx.buttonJustPressed(PSB_PAD_UP)) {
      userMoved = true;
      selected = (selected - 1 + NUM_ITEMS) % NUM_ITEMS;
      drawMenu();
    } else if (psx.buttonJustPressed(PSB_CROSS) || psx.buttonJustPressed(PSB_START)) {
      bootSlot(selected);
    }
  }
  delay(20);
}
