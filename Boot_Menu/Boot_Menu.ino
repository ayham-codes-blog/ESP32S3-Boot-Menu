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
// DAT=15, CMD=16, ATT=17, CLK=18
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
  // Find Retro-Go launcher and external apps directly from partition table
  const char* targets[] = { "launcher", "ext-app", "ext-app2" };
  const char* names[]   = { "1. Retro-Go Console", "2. PS1 BLE Controller", "3. Extra App Slot" };

  for (int i = 0; i < 3; i++) {
    const esp_partition_t* p = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, targets[i]);
    if (p != NULL && p->address != 0x10000) {
      snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "%s", names[i]);
      entries[numEntries].part = p;
      numEntries++;
    }
  }

  // Fallback: list all non-0x10000 OTA partitions if custom labels weren't found
  if (numEntries == 0) {
    esp_partition_iterator_t it = esp_partition_find(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);
    while (it != NULL && numEntries < 8) {
      const esp_partition_t* p = esp_partition_get(it);
      if (p->address != 0x10000) {
        snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
                 "%s (0x%lX)", p->label, (unsigned long)p->address);
        entries[numEntries].part = p;
        numEntries++;
      }
      it = esp_partition_next(it);
    }
    esp_partition_iterator_release(it);
  }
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
  delay(400);

  esp_err_t err = esp_ota_set_boot_partition(part);
  if (err == ESP_OK) {
    esp_restart();
  } else {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.setCursor(20, 160);
    tft.printf("OTA Err: 0x%X", err);
    delay(3000);
  }
}

void drawStatus(int rem) {
  tft.fillRect(16, 195, 290, 40, TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(psxConnected ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
  tft.setCursor(20, 198);
  tft.print(psxConnected ? "PS1 Pad: CONNECTED (D-Pad + X)" : "PS1 Pad: Waiting...");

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

  // Initialize PS1 controller GPIO pins!
  psxConnected = psx.begin();

  scanPartitions();
  startTime = millis();
  drawMenu();
}

void loop() {
  static int lastSec = -1;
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

  if (psxConnected) {
    if (psx.buttonJustPressed(PSB_PAD_DOWN)) {
      userMoved = true;
      selected = (selected + 1) % numEntries;
      drawMenu();
    } else if (psx.buttonJustPressed(PSB_PAD_UP)) {
      userMoved = true;
      selected = (selected - 1 + numEntries) % numEntries;
      drawMenu();
    } else if (psx.buttonJustPressed(PSB_CROSS) || psx.buttonJustPressed(PSB_START)) {
      bootSlot(selected);
    }
  }
  delay(20);
}
