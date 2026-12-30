// Boot_Menu/ps2.h
// Two-port PS/2 host: keyboard (with LEDs) + wheel mouse. Header only, C and C++.
// The clock ISR frames every byte (start 0, odd parity, stop 1) into a ring buffer, so LCD SPI
// traffic cannot corrupt reception. Bad frames are dropped and the parser resynchronises.
#pragma once
#include <stdint.h>
#include <string.h>
#include "driver/gpio.h"
#include "hal/gpio_ll.h"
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
#define PS2_LED_SCROLL 0x01
#define PS2_LED_NUM    0x02
#define PS2_LED_CAPS   0x04
#define PS2_GAP_US     5000       // longest pause allowed inside one mouse packet
#define PS2_SYNC_US    3000       // pause that marks a packet boundary while resyncing
#define PS2_CONFIRM_US 25000      // quiet time before asking a still mouse to confirm a button change
#define PS2_PROBE_US   2000000    // complete bus silence required before a hot-plug probe
#define PS2_QN         128        // ring size, power of two
#define PS2_ERR        0x100      // ring marker: a frame was lost or malformed here
#define PS2_GLITCH_US  20         // real clock edges are 60..100 us apart
#define PS2_DISCARD    0xFF       // ISR state: ignore the rest of a bad frame

typedef struct {
    uint8_t type;
    uint8_t hid;      // HID usage code (keys)
    char    ch;       // printable ASCII, 0 if none
    uint8_t mods;
    int     dx, dy;   // screen direction: +dy is down
    int     wheel;    // +1 = scroll down
    uint8_t buttons;  // debounced: bit0 left, bit1 right, bit2 middle
} ps2_event_t;

typedef struct {
    gpio_num_t clk, data;
    uint8_t kind, armed, id, misses, announce, emit;
    // mouse parser
    uint8_t packet_len, pkt[4], pkt_n, last_byte, hunting, mute, cand, stable, pending;
    uint32_t prev_us;
    // keyboard
    uint8_t brk, ext, skip, mods, locks, held, leds_dirty;
    uint32_t lock_ms[3], check_ms;
    // shared with the ISR
    volatile uint16_t q[PS2_QN];
    volatile uint32_t qus[PS2_QN];
    volatile uint8_t head, tail, ovf, bit, shift, ones, tx_on, tx_byte, tx_parity;
    volatile int64_t last_us;
} ps2_port_t;

static ps2_port_t ps2_ports[2];
static uint32_t ps2_input_count;   // real key bytes and mouse movement/buttons seen since boot

static void IRAM_ATTR ps2_push(ps2_port_t *p, uint16_t v, int64_t now) {
    uint8_t next = (uint8_t)((p->head + 1) & (PS2_QN - 1));
    if (next == p->tail) { p->ovf = 1; return; }
    p->q[p->head] = v;
    p->qus[p->head] = (uint32_t)now;
    p->head = next;
}

static void IRAM_ATTR ps2_isr(void *arg) {
    ps2_port_t *p = (ps2_port_t *)arg;
    int64_t now = esp_timer_get_time();
    if (gpio_ll_get_level(&GPIO, p->clk)) return;       // spike: clock is not really low
    int64_t gap = now - p->last_us;
    if (gap < PS2_GLITCH_US) return;                    // ringing
    p->last_us = now;
    if (p->tx_on) {
        uint8_t n = (uint8_t)(p->bit + 1);
        p->bit = n;
        if (n <= 8)       gpio_ll_set_level(&GPIO, p->data, (p->tx_byte >> (n - 1)) & 1);
        else if (n == 9)  gpio_ll_set_level(&GPIO, p->data, p->tx_parity);
        else if (n == 10) gpio_ll_set_level(&GPIO, p->data, 1);
        else { p->tx_on = 0; p->bit = 0; }              // ACK clock
        return;
    }
    if (p->bit == PS2_DISCARD) {
        if (gap < 150) return;
        p->bit = 0;
    } else if (p->bit && gap > 250) {                   // an edge went missing: frame is truncated
        ps2_push(p, PS2_ERR, now);
        p->bit = 0;
    }
    int d = gpio_ll_get_level(&GPIO, p->data);
    if (p->bit == 0) {
        if (d) { ps2_push(p, PS2_ERR, now); p->bit = PS2_DISCARD; return; }   // start must be 0
        p->shift = 0; p->ones = 0; p->bit = 1;
    } else if (p->bit <= 8) {
        if (d) { p->shift = (uint8_t)(p->shift | (1 << (p->bit - 1))); p->ones = (uint8_t)(p->ones + 1); }
        p->bit = (uint8_t)(p->bit + 1);
    } else if (p->bit == 9) {
        p->ones = (uint8_t)(p->ones + d);               // parity bit
        p->bit = 10;
    } else {
        bool good = d && (p->ones & 1);                 // stop 1 and odd parity
        ps2_push(p, good ? p->shift : PS2_ERR, now);
        p->bit = good ? 0 : PS2_DISCARD;
    }
}

static uint32_t ps2_now(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void ps2_flush(ps2_port_t *p) {
    p->tail = p->head;
    p->ovf = 0;
    p->pkt_n = 0;
    p->last_byte = 0;
    p->brk = p->ext = p->skip = 0;
}

// Something was lost: drop partial state and ignore buttons on the next 2 frames
static void ps2_resync(ps2_port_t *p) {
    p->pkt_n = 0;
    p->hunting = 1;
    p->mute = 2;
    p->cand = 0xFF;
    p->pending = 0;
    p->brk = p->ext = p->skip = p->mods = 0;
}

static int ps2_pop(ps2_port_t *p, uint16_t *v, uint32_t *t) {
    if (p->tail == p->head) return 0;
    *v = p->q[p->tail];
    *t = p->qus[p->tail];
    p->tail = (uint8_t)((p->tail + 1) & (PS2_QN - 1));
    return 1;
}

// Short waits (<= 20 ms) spin so the bound holds with any tick rate
static void ps2_pause(int budget_ms) {
    if (budget_ms <= 20) esp_rom_delay_us(50);
    else vTaskDelay(1);
}

// Next good byte of a command reply, or -1
static int ps2_read(ps2_port_t *p, int timeout_ms) {
    int64_t end = esp_timer_get_time() + timeout_ms * 1000LL;
    do {
        uint16_t v;
        uint32_t t;
        while (ps2_pop(p, &v, &t))
            if (!(v & PS2_ERR)) return v;
        ps2_pause(timeout_ms);
    } while (esp_timer_get_time() < end);
    return -1;
}

// Reads until "want" arrives, skipping stray movement bytes
static int ps2_expect(ps2_port_t *p, int want, int timeout_ms) {
    int64_t end = esp_timer_get_time() + timeout_ms * 1000LL;
    do {
        uint16_t v;
        uint32_t t;
        while (ps2_pop(p, &v, &t))
            if (v == want) return 1;
        ps2_pause(timeout_ms);
    } while (esp_timer_get_time() < end);
    return 0;
}

// Sends one byte and waits for 0xFA. Flushes the ring first; the caller flushes after the reply.
static int ps2_send_t(ps2_port_t *p, uint8_t b, int tx_ms, int ack_ms) {
    gpio_set_intr_type(p->clk, GPIO_INTR_DISABLE);
    gpio_set_level(p->clk, 0);                          // inhibit the device
    esp_rom_delay_us(120);
    ps2_flush(p);
    gpio_set_level(p->data, 0);                         // request to send
    p->tx_byte = b;
    p->tx_parity = !(__builtin_popcount(b) & 1);
    p->bit = 0;
    p->last_us = 0;
    p->tx_on = 1;
    gpio_set_intr_type(p->clk, GPIO_INTR_NEGEDGE);
    gpio_set_level(p->clk, 1);
    int64_t end = esp_timer_get_time() + tx_ms * 1000LL;
    while (p->tx_on && esp_timer_get_time() < end) ps2_pause(tx_ms);
    if (p->tx_on) { p->tx_on = 0; p->bit = 0; gpio_set_level(p->data, 1); return 0; }
    return ps2_expect(p, 0xFA, ack_ms);
}

static int ps2_send(ps2_port_t *p, uint8_t b) { return ps2_send_t(p, b, 50, 60); }

static void ps2_set_leds(ps2_port_t *p) {
    p->leds_dirty = 0;
    if (ps2_send_t(p, 0xED, 20, 20)) ps2_send_t(p, p->locks & 7, 20, 20);
    ps2_flush(p);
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
    ps2_flush(p);
    static const uint8_t knock[3] = { 200, 100, 80 };
    int ok = 1;
    for (int i = 0; i < 3; i++) ok = ok && ps2_send(p, 0xF3) && ps2_send(p, knock[i]);
    ps2_flush(p);
    if (!ps2_send(p, 0xF2)) return 0;
    int id = ps2_read(p, 50);
    ps2_flush(p);
    p->id = (ok && (id == 3 || id == 4)) ? (uint8_t)id : 0;
    p->packet_len = p->id ? 4 : 3;
    ps2_send(p, 0xF3);
    ps2_send(p, 100);
    ps2_flush(p);
    if (!ps2_send(p, 0xF4)) return 0;
    ps2_flush(p);
    ps2_resync(p);
    p->hunting = 0;
    p->stable = 0;
    p->misses = 0;
    p->kind = PS2_MOUSE;
    return 1;
}

static int ps2_identify(ps2_port_t *p) {
    if (!ps2_send(p, 0xF5) || !ps2_send(p, 0xF2)) return PS2_NONE;
    int id = ps2_read(p, 40);
    if (id == 0xAB || id == 0xAC) {
        ps2_read(p, 40);
        ps2_flush(p);
        ps2_send(p, 0xF4);
        ps2_flush(p);
        p->kind = PS2_KEYBOARD;
        p->locks = PS2_LED_NUM;
        ps2_set_leds(p);
    } else {
        ps2_flush(p);
        ps2_setup_mouse(p);
    }
    return p->kind;
}

// Returns PS2_NONE / PS2_KEYBOARD / PS2_MOUSE.
// Port 0 stays armed when empty so a mouse can be plugged in later.
// Port 1 is released when empty, because GPIO 5/6 are shared with the Sega pad.
static int ps2_init_port(int idx, int data_pin, int clk_pin) {
    ps2_port_t *p = &ps2_ports[idx];
    if (p->armed) gpio_set_intr_type(p->clk, GPIO_INTR_DISABLE);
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
    gpio_install_isr_service(0);                        // "already installed" is fine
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

// Call from the main loop. port_mask: bit0 = port 0, bit1 = port 1.
// Probes one port per second, and only after 2 s with no clock edge on either bus.
// Returns 1 if a device appeared or disappeared.
static int ps2_hotplug(int port_mask) {
    static uint32_t last;
    static uint8_t port;
    uint32_t now = ps2_now();
    if (now - last < 1000) return 0;
    int64_t us = esp_timer_get_time();
    if (us - ps2_ports[0].last_us < PS2_PROBE_US || us - ps2_ports[1].last_us < PS2_PROBE_US) return 0;
    last = now;
    port ^= 1;
    if (!(port_mask & (1 << port))) return 0;
    ps2_port_t *p = &ps2_ports[port];
    int before = p->kind;
    if (p->kind == PS2_NONE) {
        if (p->clk == p->data) return 0;                // never initialised
        if (ps2_init_port(port, p->data, p->clk) == PS2_MOUSE) p->announce = 1;
    } else {
        if (now - p->check_ms < 2000) return 0;
        p->check_ms = now;
        int mouse = p->kind == PS2_MOUSE;
        if (ps2_send(p, mouse ? 0xF2 : 0xF4)) {
            p->misses = 0;
            if (mouse) {
                int id = ps2_read(p, 50);
                ps2_flush(p);
                if (id >= 0 && id != p->id) {           // replugged: wheel mode was forgotten
                    if (ps2_setup_mouse(p)) p->announce = 1;
                } else if (p->id == 0) {
                    ps2_send(p, 0xF4);
                }
            }
            ps2_flush(p);
        } else if (++p->misses >= 2) {
            p->misses = 0;
            if (port) ps2_release(p);
            else p->kind = PS2_NONE;
        }
    }
    return p->kind != before;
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
    if (p->skip) { p->skip--; return 0; }               // rest of the Pause sequence (contains 0x77)
    if (b == 0xAA && !p->brk && !p->ext) {              // keyboard was replugged
        p->mods = p->held = 0;
        p->leds_dirty = 1;
        return 0;
    }
    if (b == 0xE1) { p->skip = 7; return 0; }
    if (b == 0xE0) { p->ext = 1; return 0; }
    if (b == 0xF0) { p->brk = 1; return 0; }
    uint8_t brk = p->brk, ext = p->ext;
    p->brk = p->ext = 0;
    ps2_input_count++;

    uint8_t lock = ext ? 0 : b == 0x77 ? PS2_LED_NUM : b == 0x58 ? PS2_LED_CAPS : b == 0x7E ? PS2_LED_SCROLL : 0;
    if (lock) {
        int n = lock >> 1;                              // 1,2,4 -> 0,1,2
        if (brk) { p->held &= (uint8_t)~lock; return 0; }
        uint32_t now = ps2_now();
        // typematic repeats arrive < 700 ms apart; a lost break code cannot wedge the key
        if (!(p->held & lock) || now - p->lock_ms[n] > 700) { p->locks ^= lock; p->leds_dirty = 1; }
        p->held |= lock;
        p->lock_ms[n] = now;
        return 0;
    }

    uint8_t m = (b == 0x12 || b == 0x59) ? PS2_MOD_SHIFT : b == 0x14 ? PS2_MOD_CTRL : b == 0x11 ? PS2_MOD_ALT : 0;
    if (m) { if (brk) p->mods &= (uint8_t)~m; else p->mods |= m; return 0; }
    if (brk) return 0;
    const ps2_key_t *t = ext ? PS2_EXT : PS2_KEYS;
    int n = ext ? (int)(sizeof(PS2_EXT) / sizeof(PS2_EXT[0])) : (int)(sizeof(PS2_KEYS) / sizeof(PS2_KEYS[0]));
    for (int i = 0; i < n; i++) {
        if (t[i].sc != b) continue;
        int shift = (p->mods & PS2_MOD_SHIFT) != 0;
        if ((p->locks & PS2_LED_CAPS) && t[i].lo >= 'a' && t[i].lo <= 'z') shift = !shift;
        e->type = PS2_EV_KEY;
        e->hid = t[i].hid;
        e->ch = shift ? t[i].hi : t[i].lo;
        e->mods = p->mods;
        return 1;
    }
    return 0;
}

// Feeds one mouse byte. Returns 1 when a whole packet has been turned into *e.
static int ps2_mouse_byte(ps2_port_t *p, uint8_t b, uint32_t t, ps2_event_t *e) {
    uint32_t gap = t - p->prev_us;
    uint8_t prev = p->last_byte;
    p->prev_us = t;
    p->last_byte = b;
    if (p->pkt_n && gap > PS2_GAP_US) ps2_resync(p);    // stale partial packet
    if (p->pkt_n == 0) {
        if (prev == 0xAA && b == 0x00) {                // self-test report: the mouse was replugged
            if (ps2_setup_mouse(p)) p->announce = 1;
            return 0;
        }
        if (p->hunting && gap < PS2_SYNC_US) return 0;  // wait for a packet boundary
        if ((b & 0xC8) != 0x08) { ps2_resync(p); return 0; }   // bit 3 set, overflow bits clear
        p->hunting = 0;
    }
    p->pkt[p->pkt_n++] = b;
    if (p->pkt_n < p->packet_len) return 0;
    p->pkt_n = 0;
    p->last_byte = 0;

    uint8_t raw = p->pkt[0] & 7;
    if (p->mute) {
        p->mute--;
    } else {                                            // two identical frames in a row
        if (raw == p->cand) p->stable = raw;
        p->cand = raw;
        p->pending = raw != p->stable;
    }
    e->type = PS2_EV_MOUSE;
    e->buttons = p->stable;
    e->dx = (int)p->pkt[1] - ((p->pkt[0] & 0x10) ? 256 : 0);
    e->dy = -((int)p->pkt[2] - ((p->pkt[0] & 0x20) ? 256 : 0));
    if (p->packet_len == 4) {
        int z = p->id == 4 ? ((p->pkt[3] & 0x0F) ^ 8) - 8 : (int8_t)p->pkt[3];
        e->wheel = z > 0 ? 1 : z < 0 ? -1 : 0;
    }
    if (e->dx || e->dy || e->wheel || raw) ps2_input_count++;
    return 1;
}

// Deferred work that needs a quiet bus
static void ps2_service(ps2_port_t *p) {
    if (p->tail != p->head) return;
    int64_t quiet = esp_timer_get_time() - p->last_us;
    if (p->kind == PS2_KEYBOARD) {
        if (p->leds_dirty && quiet > 5000 && !p->brk && !p->ext && !p->skip) ps2_set_leds(p);
    } else if (p->pending && !p->pkt_n && quiet > PS2_CONFIRM_US) {
        // A still mouse sends a button change only once: ask for a second frame (0xEB, Read Data).
        // No flush after the ACK, because the reply is the frame we want.
        p->pending = 0;
        if (!ps2_send_t(p, 0xEB, 20, 20)) {             // mouse without 0xEB: accept the valid frame
            p->stable = p->cand;
            p->emit = 1;
        }
    }
}

// Returns 1 and fills *e when a key press or mouse packet is ready.
// Normally non-blocking; re-initialising a replugged mouse takes under a second.
static int ps2_poll(ps2_event_t *e) {
    for (int i = 0; i < 2; i++) {
        ps2_port_t *p = &ps2_ports[i];
        if (p->kind == PS2_NONE) continue;
        if (p->ovf) { ps2_flush(p); ps2_resync(p); }    // ring overflowed during a long stall
        uint16_t v;
        uint32_t t;
        while (p->kind != PS2_NONE && ps2_pop(p, &v, &t)) {
            if (v & PS2_ERR) {
                ps2_resync(p);
                p->prev_us = t;
                p->last_byte = 0;
                continue;
            }
            memset(e, 0, sizeof(*e));
            if (p->kind == PS2_KEYBOARD) {
                if (ps2_decode_key(p, (uint8_t)v, e)) return 1;
            } else if (ps2_mouse_byte(p, (uint8_t)v, t, e)) {
                return 1;
            }
        }
        if (p->kind != PS2_NONE) ps2_service(p);
        if (p->announce || p->emit) {                   // (re)connected, or a confirmed button change
            p->announce = p->emit = 0;
            memset(e, 0, sizeof(*e));
            e->type = PS2_EV_MOUSE;
            e->buttons = p->stable;
            return 1;
        }
    }
    return 0;
}
