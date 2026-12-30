// Boot_Menu/ps2.h
// Two-port PS/2 host: keyboard + wheel mouse, strict packet framing, mouse hot-plug. Header only, C and C++.
#pragma once
#include <stdint.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

enum { PS2_NONE = 0, PS2_KEYBOARD = 1, PS2_MOUSE = 2 };
enum { PS2_EV_KEY = 1, PS2_EV_MOUSE = 2 };
#define PS2_MOD_SHIFT 1
#define PS2_MOD_CTRL  2
#define PS2_MOD_ALT   4
#define PS2_GAP_MS    15      // longest pause allowed inside one mouse packet
#define PS2_PROBE_MS  1500    // idle time between hot-plug checks

typedef struct {
    uint8_t type;
    uint8_t hid;      // HID usage code (keys)
    char    ch;       // printable ASCII, 0 if none
    uint8_t mods;
    int     dx, dy;   // screen direction: +dy is down
    int     wheel;    // +1 = scroll down
    uint8_t buttons;  // bit0 left, bit1 right, bit2 middle
} ps2_event_t;

typedef struct {
    gpio_num_t clk, data;
    uint8_t kind, packet_len, pkt[4], pkt_n;
    uint8_t brk, ext, mods, caps;
    uint8_t armed, id, misses, last_byte, announce;
    uint32_t rx_ms, pkt_ms, check_ms, due_ms;
    volatile uint32_t qms[64];          // arrival time of each queued byte
    volatile uint8_t q[64], head, tail;
    volatile uint8_t bit, shift, ones, tx_on, tx_byte, tx_parity;
    volatile int64_t last_us;
} ps2_port_t;

static ps2_port_t ps2_ports[2];

static void IRAM_ATTR ps2_isr(void *arg) {
    ps2_port_t *p = (ps2_port_t *)arg;
    int64_t now = esp_timer_get_time();
    if (p->tx_on) {
        uint8_t n = p->bit + 1;
        p->bit = n;
        if (n <= 8)       gpio_set_level(p->data, (p->tx_byte >> (n - 1)) & 1);
        else if (n == 9)  gpio_set_level(p->data, p->tx_parity);
        else if (n == 10) gpio_set_level(p->data, 1);
        else { p->tx_on = 0; p->bit = 0; }          // ACK clock
        p->last_us = now;
        return;
    }
    if (now - p->last_us > 2000) p->bit = 0;        // resync after a gap
    p->last_us = now;
    int d = gpio_get_level(p->data);
    if (p->bit == 0) {
        if (d) return;                              // start bit must be low
        p->shift = 0; p->ones = 0; p->bit = 1;
    } else if (p->bit <= 8) {
        if (d) { p->shift |= 1 << (p->bit - 1); p->ones++; }
        p->bit++;
    } else if (p->bit == 9) {
        p->ones += d;
        p->bit++;
    } else {
        uint8_t next = (p->head + 1) & 63;
        if (d && (p->ones & 1) && next != p->tail) {
            p->q[p->head] = p->shift;
            p->qms[p->head] = (uint32_t)(now / 1000);
            p->head = next;
        }
        p->bit = 0;
    }
}

static int ps2_read(ps2_port_t *p, int timeout_ms) {
    int64_t end = esp_timer_get_time() + timeout_ms * 1000LL;
    do {
        if (p->tail != p->head) {
            uint8_t b = p->q[p->tail];
            p->rx_ms = p->qms[p->tail];
            p->tail = (p->tail + 1) & 63;
            return b;
        }
        if (timeout_ms) vTaskDelay(1);
    } while (esp_timer_get_time() < end);
    return -1;
}

static uint32_t ps2_now(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// Reads until "want" arrives, skipping stray movement bytes
static int ps2_expect(ps2_port_t *p, int want, int timeout_ms) {
    uint32_t start = ps2_now();
    do {
        if (ps2_read(p, 10) == want) return 1;
    } while (ps2_now() - start < (uint32_t)timeout_ms);
    return 0;
}

static int ps2_send(ps2_port_t *p, uint8_t b) {
    gpio_set_intr_type(p->clk, GPIO_INTR_DISABLE);
    gpio_set_level(p->clk, 0);
    esp_rom_delay_us(120);
    gpio_set_level(p->data, 0);                     // request to send
    p->tx_byte = b;
    p->tx_parity = !(__builtin_popcount(b) & 1);
    p->bit = 0;
    p->tx_on = 1;
    p->head = p->tail = 0;
    gpio_set_intr_type(p->clk, GPIO_INTR_NEGEDGE);
    gpio_set_level(p->clk, 1);
    for (int i = 0; i < 5 && p->tx_on; i++) vTaskDelay(pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1);
    if (p->tx_on) { p->tx_on = 0; gpio_set_level(p->data, 1); return 0; }
    return ps2_expect(p, 0xFA, 60);
}

static void ps2_release(ps2_port_t *p) {
    gpio_isr_handler_remove(p->clk);
    gpio_reset_pin(p->clk);
    gpio_reset_pin(p->data);
    p->kind = PS2_NONE;
    p->armed = 0;
}

// Full reset, IntelliMouse knock and data reporting on. Returns 1 on success.
static int ps2_setup_mouse(ps2_port_t *p) {
    if (!ps2_send(p, 0xFF) || !ps2_expect(p, 0xAA, 900)) return 0;
    ps2_expect(p, 0x00, 100);
    static const uint8_t knock[3] = { 200, 100, 80 };
    int ok = 1;
    for (int i = 0; i < 3; i++) ok = ok && ps2_send(p, 0xF3) && ps2_send(p, knock[i]);
    if (!ps2_send(p, 0xF2)) return 0;
    int id = ps2_read(p, 50);
    p->id = (ok && (id == 3 || id == 4)) ? (uint8_t)id : 0;
    p->packet_len = p->id ? 4 : 3;
    ps2_send(p, 0xF3);
    ps2_send(p, 100);
    if (!ps2_send(p, 0xF4)) return 0;
    p->head = p->tail = 0;
    p->pkt_n = p->misses = p->last_byte = 0;
    p->rx_ms = ps2_now();
    p->kind = PS2_MOUSE;
    return 1;
}

static int ps2_identify(ps2_port_t *p) {
    if (!ps2_send(p, 0xF5) || !ps2_send(p, 0xF2)) return PS2_NONE;
    int id = ps2_read(p, 40);
    if (id == 0xAB || id == 0xAC) {
        ps2_read(p, 40);
        ps2_send(p, 0xF4);
        p->head = p->tail = 0;
        p->kind = PS2_KEYBOARD;
    } else {
        ps2_setup_mouse(p);
    }
    return p->kind;
}

// Returns PS2_NONE / PS2_KEYBOARD / PS2_MOUSE.
// Port 0 stays armed when empty so a mouse can be plugged in later.
// Port 1 is released when empty, because GPIO 5/6 are shared with the Sega pad.
static int ps2_init_port(int idx, int data_pin, int clk_pin) {
    ps2_port_t *p = &ps2_ports[idx];
    memset((void *)p, 0, sizeof(*p));
    p->data = (gpio_num_t)data_pin;
    p->clk = (gpio_num_t)clk_pin;

    gpio_config_t io;
    memset(&io, 0, sizeof(io));
    io.pin_bit_mask = (1ULL << data_pin) | (1ULL << clk_pin);
    io.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    gpio_set_level(p->data, 1);
    gpio_set_level(p->clk, 1);
    gpio_config(&io);
    gpio_install_isr_service(0);                    // "already installed" is fine
    gpio_set_intr_type(p->clk, GPIO_INTR_NEGEDGE);
    gpio_isr_handler_add(p->clk, ps2_isr, p);
    gpio_intr_enable(p->clk);
    p->armed = 1;

    if (ps2_identify(p) == PS2_NONE && idx != 0) ps2_release(p);
    return p->kind;
}

static int ps2_mouse_connected(void) {
    return ps2_ports[0].kind == PS2_MOUSE || ps2_ports[1].kind == PS2_MOUSE;
}

static int ps2_keyboard_connected(void) {
    return ps2_ports[0].kind == PS2_KEYBOARD || ps2_ports[1].kind == PS2_KEYBOARD;
}

// Hot-plug. An empty socket reads low (22k pull-downs), so checking it costs nothing.
static void ps2_service(ps2_port_t *p) {
    if (!p->armed || p->kind == PS2_KEYBOARD) return;
    uint32_t now = ps2_now();
    if (p->kind == PS2_MOUSE) {
        if (now - p->rx_ms < PS2_PROBE_MS || now - p->check_ms < PS2_PROBE_MS) return;
        p->check_ms = now;
        if (gpio_get_level(p->clk) && ps2_send(p, 0xF2)) {
            int id = ps2_read(p, 50);
            p->misses = 0;
            // A replugged mouse forgets the wheel mode and reporting: set it up again
            if (id >= 0 && (id != p->id && !(id == 0 && p->id == 0))) p->kind = PS2_NONE;
            else if (p->id == 0) ps2_send(p, 0xF4);
        } else if (++p->misses >= 2) {
            p->kind = PS2_NONE;
            p->pkt_n = 0;
        }
        return;
    }
    if (!gpio_get_level(p->clk)) { p->due_ms = 0; return; }
    if (!p->due_ms) { p->due_ms = (now + 700) | 1; return; }   // let the device finish its self-test
    if ((int32_t)(now - p->due_ms) < 0) return;
    p->due_ms = 0;
    if (ps2_identify(p) == PS2_MOUSE) p->announce = 1;
}

typedef struct { uint8_t sc, hid; char lo, hi; } ps2_key_t;
static const ps2_key_t PS2_KEYS[] = {
    {0x1C,0x04,'a','A'},{0x32,0x05,'b','B'},{0x21,0x06,'c','C'},{0x23,0x07,'d','D'},{0x24,0x08,'e','E'},
    {0x2B,0x09,'f','F'},{0x34,0x0A,'g','G'},{0x33,0x0B,'h','H'},{0x43,0x0C,'i','I'},{0x3B,0x0D,'j','J'},
    {0x42,0x0E,'k','K'},{0x4B,0x0F,'l','L'},{0x3A,0x10,'m','M'},{0x31,0x11,'n','N'},{0x44,0x12,'o','O'},
    {0x4D,0x13,'p','P'},{0x15,0x14,'q','Q'},{0x2D,0x15,'r','R'},{0x1B,0x16,'s','S'},{0x2C,0x17,'t','T'},
    {0x3C,0x18,'u','U'},{0x2A,0x19,'v','V'},{0x1D,0x1A,'w','W'},{0x22,0x1B,'x','X'},{0x35,0x1C,'y','Y'},
    {0x1A,0x1D,'z','Z'},{0x16,0x1E,'1','!'},{0x1E,0x1F,'2','@'},{0x26,0x20,'3','#'},{0x25,0x21,'4','$'},
    {0x2E,0x22,'5','%'},{0x36,0x23,'6','^'},{0x3D,0x24,'7','&'},{0x3E,0x25,'8','*'},{0x46,0x26,'9','('},
    {0x45,0x27,'0',')'},{0x5A,0x28,0,0},{0x76,0x29,0,0},{0x66,0x2A,0,0},{0x0D,0x2B,0,0},{0x29,0x2C,' ',' '},
    {0x4E,0x2D,'-','_'},{0x55,0x2E,'=','+'},{0x54,0x2F,'[','{'},{0x5B,0x30,']','}'},{0x5D,0x31,'\\','|'},
    {0x4C,0x33,';',':'},{0x52,0x34,'\'','"'},{0x0E,0x35,'`','~'},{0x41,0x36,',','<'},{0x49,0x37,'.','>'},
    {0x4A,0x38,'/','?'},{0x05,0x3A,0,0},{0x06,0x3B,0,0},{0x04,0x3C,0,0},{0x0C,0x3D,0,0},{0x03,0x3E,0,0},
    {0x0B,0x3F,0,0},{0x07,0x45,0,0},
};
// Extended (E0) keys
static const ps2_key_t PS2_EXT[] = {
    {0x6C,0x4A,0,0},{0x7D,0x4B,0,0},{0x71,0x4C,0,0},{0x69,0x4D,0,0},{0x7A,0x4E,0,0},
    {0x74,0x4F,0,0},{0x6B,0x50,0,0},{0x72,0x51,0,0},{0x75,0x52,0,0},{0x5A,0x58,0,0},
};

static int ps2_decode_key(ps2_port_t *p, uint8_t b, ps2_event_t *e) {
    if (b == 0xE0) { p->ext = 1; return 0; }
    if (b == 0xF0) { p->brk = 1; return 0; }
    uint8_t brk = p->brk, ext = p->ext;
    p->brk = p->ext = 0;
    uint8_t m = (b == 0x12 || b == 0x59) ? PS2_MOD_SHIFT : b == 0x14 ? PS2_MOD_CTRL : b == 0x11 ? PS2_MOD_ALT : 0;
    if (m) { if (brk) p->mods &= ~m; else p->mods |= m; return 0; }
    if (brk) return 0;
    if (b == 0x58) { p->caps = !p->caps; return 0; }
    const ps2_key_t *t = ext ? PS2_EXT : PS2_KEYS;
    int n = ext ? (int)(sizeof(PS2_EXT) / sizeof(PS2_EXT[0])) : (int)(sizeof(PS2_KEYS) / sizeof(PS2_KEYS[0]));
    for (int i = 0; i < n; i++) {
        if (t[i].sc != b) continue;
        int shift = (p->mods & PS2_MOD_SHIFT) != 0;
        if (p->caps && t[i].lo >= 'a' && t[i].lo <= 'z') shift = !shift;
        e->type = PS2_EV_KEY;
        e->hid = t[i].hid;
        e->ch = shift ? t[i].hi : t[i].lo;
        e->mods = p->mods;
        return 1;
    }
    return 0;
}

// Returns 1 and fills *e when a key press or mouse packet is ready.
// Normally non-blocking; re-initialising a replugged mouse takes under a second.
static int ps2_poll(ps2_event_t *e) {
    for (int i = 0; i < 2; i++) {
        ps2_port_t *p = &ps2_ports[i];
        int b;
        while (p->kind != PS2_NONE && (b = ps2_read(p, 0)) >= 0) {
            memset(e, 0, sizeof(*e));
            if (p->kind == PS2_KEYBOARD) {
                if (ps2_decode_key(p, (uint8_t)b, e)) return 1;
                continue;
            }
            if (p->pkt_n && p->rx_ms - p->pkt_ms > PS2_GAP_MS) p->pkt_n = 0;   // stale partial packet
            uint8_t prev = p->last_byte;
            p->last_byte = (uint8_t)b;
            p->pkt_ms = p->rx_ms;
            if (p->pkt_n == 0) {
                if (prev == 0xAA && b == 0x00) {        // self-test report: the mouse was replugged
                    if (ps2_setup_mouse(p)) p->announce = 1;
                    continue;
                }
                if ((b & 0xC8) != 0x08) continue;       // bit 3 set, overflow bits clear
            }
            p->pkt[p->pkt_n++] = (uint8_t)b;
            if (p->pkt_n < p->packet_len) continue;
            p->pkt_n = 0;
            p->last_byte = 0;
            e->type = PS2_EV_MOUSE;
            e->buttons = p->pkt[0] & 7;
            e->dx = (int)p->pkt[1] - ((p->pkt[0] & 0x10) ? 256 : 0);
            e->dy = -((int)p->pkt[2] - ((p->pkt[0] & 0x20) ? 256 : 0));
            if (p->packet_len == 4) {
                int z = p->id == 4 ? ((p->pkt[3] & 0x0F) ^ 8) - 8 : (int8_t)p->pkt[3];
                e->wheel = z > 0 ? 1 : z < 0 ? -1 : 0;
            }
            return 1;
        }
        ps2_service(p);
        if (p->announce) {                              // tell the app: connected, nothing pressed
            p->announce = 0;
            memset(e, 0, sizeof(*e));
            e->type = PS2_EV_MOUSE;
            return 1;
        }
    }
    return 0;
}
