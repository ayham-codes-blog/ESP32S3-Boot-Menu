#include <LovyanGFX.hpp>
#include <BleGamepad.h>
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
BleGamepad bleGamepad("PS1 BLE Controller", "Espressif", 100);

const byte PIN_PSX_DAT = 15;
const byte PIN_PSX_CMD = 16;
const byte PIN_PSX_ATT = 17;
const byte PIN_PSX_CLK = 18;

uint8_t psxData[9];
uint16_t btnCurr = 0;
uint16_t btnPrev = 0;
bool psxConnected = false;

#define PSX_SELECT   (1 << 0)
#define PSX_L3       (1 << 1)
#define PSX_R3       (1 << 2)
#define PSX_START    (1 << 3)
#define PSX_UP       (1 << 4)
#define PSX_RIGHT    (1 << 5)
#define PSX_DOWN     (1 << 6)
#define PSX_LEFT     (1 << 7)
#define PSX_L2       (1 << 8)
#define PSX_R2       (1 << 9)
#define PSX_L1       (1 << 10)
#define PSX_R1       (1 << 11)
#define PSX_TRIANGLE (1 << 12)
#define PSX_CIRCLE   (1 << 13)
#define PSX_CROSS    (1 << 14)
#define PSX_SQUARE   (1 << 15)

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
unsigned long bleWakeTimer = 0;

struct BootEntry {
  char title[36];
  const esp_partition_t* part;
};

BootEntry entries[10];
int numEntries = 0;
int selected = 0;
void scanPartitions() {
  numEntries = 0;

  snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "1. PS1 BLE Controller");
  entries[numEntries].part = NULL;
  numEntries++;

  const esp_partition_t* rg = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "launcher");
  if (rg != NULL) {
    snprintf(entries[numEntries].title, sizeof(entries[numEntries].title), "2. Retro-Go Console");
    entries[numEntries].part = rg;
    numEntries++;
  }

  esp_partition_iterator_t it = esp_partition_find(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);

  while (it != NULL && numEntries < 10) {
    const esp_partition_t* p = esp_partition_get(it);
    bool isSystemPart = (p->address == 0x10000 ||
                         p->address == 0x4C0000 ||
                         strcmp(p->label, "retro-core") == 0 ||
                         strcmp(p->label, "prboom-go") == 0 ||
                         strcmp(p->label, "gwenesis") == 0 ||
                         strcmp(p->label, "fmsx") == 0);

    if (!isSystemPart) {
      uint8_t magic = 0;
      esp_partition_read(p, 0, &magic, 1);
      if (magic == 0xE9) {
        snprintf(entries[numEntries].title, sizeof(entries[numEntries].title),
                 "%d. %s (0x%lX)", numEntries + 1, p->label, (unsigned long)p->address);
        entries[numEntries].part = p;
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
  tft.println("PS1 BLE CONTROLLER");
  tft.drawFastHLine(20, 44, 280, TFT_DARKGREY);

  bool connected = bleGamepad.isConnected();
  lastBleConn = connected;

  tft.setCursor(20, 74);
  tft.setTextColor(connected ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
  tft.println(connected ? "BT: CONNECTED" : "BT: Pairing / Waiting...");

  tft.setCursor(20, 108);
  tft.setTextColor(psxConnected ? TFT_GREEN : TFT_RED, TFT_BLACK);
  tft.println(psxConnected ? "Pad: ACTIVE" : "Pad: NOT DETECTED");

  tft.setTextSize(1);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.setCursor(20, 155);
  tft.println(keepAwake ? "Screen stays ON (SELECT+TRIANGLE to sleep)" : "Screen sleeps in 3s to save battery...");

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(20, 195);
  tft.println("SELECT + TRIANGLE : Toggle Screen");
  tft.setCursor(20, 212);
  tft.println("SELECT + START + L1 + R1 : Boot Menu");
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

void setup() {
  tft.init();
  tft.setRotation(3);
  psxInit();
  psxConnected = psxPoll();
  scanPartitions();
  drawMenuScreen();
}

void loop() {
  static unsigned long lastStickMove = 0;
  static bool manualWake = false;
  bool nowConnected = psxPoll();

  if (appMode == 0) {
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
        drawMenuItems();
      } else if (moveUp) {
        selected = (selected - 1 + numEntries) % numEntries;
        drawMenuItems();
      } else if (btnJustPressed(PSX_CROSS) || btnJustPressed(PSX_START)) {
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

    if (nowConnected != psxConnected || bleNow != lastBleConn) {
      psxConnected = nowConnected;
      manualWake = false;
      drawBleScreen(false);
    }

    if (!psxConnected) {
      delay(10);
      return;
    }

    if (btnPressed(PSX_SELECT) && btnJustPressed(PSX_TRIANGLE)) {
      if (screenSleeping) {
        manualWake = true;
        drawBleScreen(true);
      } else {
        manualWake = false;
        screenSleeping = true;
        tft.setBrightness(0);
      }
    }

    if (btnPressed(PSX_SELECT) && btnPressed(PSX_START) &&
        btnPressed(PSX_L1) && btnPressed(PSX_R1)) {
      appMode = 0;
      drawMenuScreen();
      delay(300);
      return;
    }

    if (bleNow) {
      btnPressed(PSX_CROSS)    ? bleGamepad.press(BUTTON_1) : bleGamepad.release(BUTTON_1);
      btnPressed(PSX_CIRCLE)   ? bleGamepad.press(BUTTON_2) : bleGamepad.release(BUTTON_2);
      btnPressed(PSX_SQUARE)   ? bleGamepad.press(BUTTON_3) : bleGamepad.release(BUTTON_3);
      btnPressed(PSX_TRIANGLE) ? bleGamepad.press(BUTTON_4) : bleGamepad.release(BUTTON_4);
      btnPressed(PSX_L1)       ? bleGamepad.press(BUTTON_5) : bleGamepad.release(BUTTON_5);
      btnPressed(PSX_R1)       ? bleGamepad.press(BUTTON_6) : bleGamepad.release(BUTTON_6);
      btnPressed(PSX_L2)       ? bleGamepad.press(BUTTON_7) : bleGamepad.release(BUTTON_7);
      btnPressed(PSX_R2)       ? bleGamepad.press(BUTTON_8) : bleGamepad.release(BUTTON_8);
      btnPressed(PSX_SELECT)   ? bleGamepad.press(BUTTON_9) : bleGamepad.release(BUTTON_9);
      btnPressed(PSX_START)    ? bleGamepad.press(BUTTON_10): bleGamepad.release(BUTTON_10);
      btnPressed(PSX_L3)       ? bleGamepad.press(BUTTON_11): bleGamepad.release(BUTTON_11);
      btnPressed(PSX_R3)       ? bleGamepad.press(BUTTON_12): bleGamepad.release(BUTTON_12);

      uint8_t hat = HAT_CENTERED;
      bool up = btnPressed(PSX_UP);
      bool down = btnPressed(PSX_DOWN);
      bool left = btnPressed(PSX_LEFT);
      bool right = btnPressed(PSX_RIGHT);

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
