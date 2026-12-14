#include <LovyanGFX.hpp>
#include <PsxControllerBitBang.h>
#include "esp_ota_ops.h"
#include "esp_partition.h"

// Exact ILI9341 Display Pins from your config.h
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
      cfg.pin_sclk   = 48; // RG_GPIO_LCD_CLK
      cfg.pin_mosi   = 12; // RG_GPIO_LCD_MOSI
      cfg.pin_miso   = -1; // RG_GPIO_LCD_MISO (NC)
      cfg.pin_dc     = 47; // RG_GPIO_LCD_DC
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs       = -1; // RG_GPIO_LCD_CS (NC)
      cfg.pin_rst      = 3;  // RG_GPIO_LCD_RST
      cfg.panel_width  = 240;
      cfg.panel_height = 320;
      cfg.invert       = false;
      cfg.rgb_order    = false;
      _panel.config(cfg);
    }
    {
      auto cfg = _light.config();
      cfg.pin_bl      = 39; // RG_GPIO_LCD_BCKL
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

// Exact PS1 Controller Pins (GPIO 15-18)
PsxControllerBitBang<17, 16, 15, 18> psx;

struct MenuItem {
  const char* label;
  esp_partition_subtype_t subtype;
};

// Partition map matching your env.py
MenuItem items[] = {
  { "1. Retro-Go Console",   ESP_PARTITION_SUBTYPE_APP_OTA_5 }, // 0x460000
  { "2. PS1 BLE Controller", ESP_PARTITION_SUBTYPE_APP_OTA_6 }, // 0x560000
  { "3. Extra App Slot",     ESP_PARTITION_SUBTYPE_APP_OTA_7 }  // 0x6E0000
};
const int NUM_ITEMS = 3;
int selected = 0;
unsigned long startTime;
bool userMoved = false;

void bootPartition(esp_partition_subtype_t subtype) {
  const esp_partition_t* part = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, subtype, NULL);
  if (part != NULL) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.setTextSize(2);
    tft.setCursor(40, 110);
    tft.println("Booting...");
    delay(150);
    esp_ota_set_boot_partition(part);
    esp_restart();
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
  tft.setCursor(20, 205);
  tft.println("PS1 D-Pad: Select  |  X / Start: Boot");
  if (!userMoved) {
    int rem = 4 - ((millis() - startTime) / 1000);
    if (rem < 0) rem = 0;
    tft.setCursor(20, 220);
    tft.printf("Auto-booting #1 in %ds...", rem);
  }
}

void setup() {
  tft.init();
  tft.setRotation(1);
  tft.setBrightness(220);
  startTime = millis();
  drawMenu();
}

void loop() {
  static int lastSec = -1;
  if (!userMoved) {
    int sec = (millis() - startTime) / 1000;
    if (sec >= 4) {
      bootPartition(items[0].subtype);
    } else if (sec != lastSec) {
      lastSec = sec;
      drawMenu();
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
      bootPartition(items[selected].subtype);
    }
  }
  delay(20);
}
