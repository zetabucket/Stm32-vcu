/*
 * Grayhill 3K series J1939 keypad (3K012-4RC3AG, 12 keys, 3 LEDs per key).
 * RX-7 FD EV conversion. Plain C99, no HAL calls, so the same file runs on
 * the ZombieVerter and in the host tests (test/rx7).
 *
 * What this layer does:
 *   - decodes the key state message (PGN 0xFF02, 2 bits per key)
 *   - supervises the link: timeout, keypad reboot (a new address claim),
 *     wrong unit (NAME identity number), key error state, stuck keys
 *   - gives single-key, hold-timed, release-gated "actions" for the
 *     vehicle logic to use, and raw key states for "always wins" keys
 *   - builds the LED (Aux I/O #2 / #3) and brightness frames
 *
 * What it does NOT do: decide anything about gears, HV or contactors.
 * Those rules belong to the vehicle logic that calls gh_take_action().
 *
 * Bus: J1939, 29-bit IDs, 250 kbit/s (fixed in the keypad).
 *
 * VERIFY ON THE BENCH (manual text did not include the figures):
 *   - key numbering vs physical position (assumed key 1 top left,
 *     left to right, row by row)
 *   - LED bit order in Aux I/O frames (assumed LED n = key*3 + position,
 *     2 bits each, least significant bits first, position 0 = left)
 *   - Aux I/O PGNs need keypad firmware Rev B or later
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef RX7_GH_KEYPAD_H
#define RX7_GH_KEYPAD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GH_NUM_KEYS 12
#define GH_LEDS_PER_KEY 3

#define GH_PGN_KEYS 0xFF02u        /* key state, PDU2 broadcast */
#define GH_PGN_PROP_A 0xEF00u      /* proprietary A commands, PDU1 */
#define GH_PGN_AUX2 0xA700u        /* LED control, keys 1-10, PDU1 */
#define GH_PGN_AUX3 0xA600u        /* LED control, keys 11-20, PDU1 */
#define GH_PGN_ADDR_CLAIM 0xEE00u  /* address claimed, PDU1 to global */

#define GH_SA_NULL 0xFEu           /* "cannot claim address" source */
#define GH_DEFAULT_SA 0x80u        /* factory source address */
#define GH_CMD_BRIGHTNESS 0x80u    /* proprietary A command */

#define GH_STUCK_MS 30000u         /* key down longer than this = stuck */

/* LED states as sent in Aux I/O frames (2 bits per LED) */
enum gh_led {
  GH_LED_OFF = 0,
  GH_LED_ON = 1,
  GH_LED_BLINK = 2,    /* keypad's own medium blink, about 1 Hz */
  GH_LED_KEEP = 3      /* no change */
};

enum gh_link {
  GH_LINK_INIT = 0,    /* no valid key frame since power-up */
  GH_LINK_OK = 1,
  GH_LINK_LOST = 2,    /* timeout or keypad reboot; recovers when all keys read released */
  GH_LINK_WRONG_UNIT = 3 /* NAME identity number does not match: ignored until power cycle */
};

typedef struct {
  uint8_t sa;            /* keypad source address */
  uint32_t name_id;      /* 21-bit NAME identity number; 0 = do not check */
  uint16_t timeout_ms;   /* no valid key frame for this long = LOST */
} gh_cfg_t;

typedef struct {
  gh_cfg_t cfg;
  uint8_t link;          /* enum gh_link */
  uint16_t raw;          /* keys reading "pressed" in the last frame */
  uint16_t err;          /* keys reading "error" (latched) */
  uint16_t stuck;        /* keys latched as stuck (until gh_init) */
  uint16_t prev;         /* valid keys at the previous tick */
  uint32_t last_rx_ms;
  uint32_t down_ms[GH_NUM_KEYS]; /* time each key went down */
  bool fresh;            /* next frame is the first after (re)connection */
  bool need_release;     /* an action fired: wait for all keys released */
  uint16_t frames;       /* valid key frames received (wraps) */
  uint16_t reboots;      /* address claims seen while connected (wraps) */
  uint8_t led[GH_NUM_KEYS][GH_LEDS_PER_KEY]; /* enum gh_led */
  uint8_t ind_bright;    /* indicator brightness 0-254 */
  uint8_t back_bright;   /* backlight brightness 0-254 */
} gh_keypad_t;

/* 29-bit J1939 identifier. For PDU1 PGNs (PF < 0xF0) da is placed in PS. */
uint32_t gh_id(uint8_t prio, uint32_t pgn, uint8_t da, uint8_t sa);

void gh_init(gh_keypad_t *kp, const gh_cfg_t *cfg);

/* Offer a received extended frame. Returns true if it belonged to this
 * keypad (key state or its address claim). */
bool gh_rx(gh_keypad_t *kp, uint32_t id, const uint8_t d[8], uint8_t dlc,
           uint32_t now_ms);

/* Call every 10 ms. Runs the timeout and stuck-key checks. */
void gh_tick(gh_keypad_t *kp, uint32_t now_ms);

/* Keys that are down and trustworthy: link OK, not stuck, not in error.
 * 0 whenever the link is not OK. */
uint16_t gh_valid(const gh_keypad_t *kp);

/* Number of keys in gh_valid(). */
int gh_count(uint16_t mask);

/* How long key k (0-based) has been down, 0 if not a valid down key. */
uint32_t gh_held_ms(const gh_keypad_t *kp, int k, uint32_t now_ms);

/* The press-to-act gate. Returns true ONCE when key k is the only valid
 * key down, has been held at least hold_ms, and all keys were released
 * since the last action. After it fires, nothing fires again until every
 * key reads released. hold_ms = 0 fires on the press. */
bool gh_take_action(gh_keypad_t *kp, int k, uint32_t hold_ms, uint32_t now_ms);

/* LEDs */
void gh_set_led(gh_keypad_t *kp, int k, uint8_t left, uint8_t centre, uint8_t right);
void gh_set_led_all(gh_keypad_t *kp, int k, uint8_t state);
void gh_leds_off(gh_keypad_t *kp);

/* Build the LED frame: which = 0 for keys 1-10 (Aux I/O #2), 1 for keys
 * 11-20 (Aux I/O #3). Unused LED fields are "no change". */
void gh_build_leds(const gh_keypad_t *kp, int which, uint8_t src_sa,
                   uint32_t *id, uint8_t d[8]);

/* Brightness command (proprietary A, command 0x80). 255 = no change. */
void gh_build_brightness(const gh_keypad_t *kp, uint8_t src_sa, uint32_t *id,
                         uint8_t d[8]);

#ifdef __cplusplus
}
#endif

#endif
