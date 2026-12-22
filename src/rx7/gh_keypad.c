/*
 * Grayhill 3K J1939 keypad: decode, supervision, actions, LED frames.
 * See include/rx7/gh_keypad.h. RX-7 FD EV conversion.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/gh_keypad.h"

#include <string.h>

#define ALL_KEYS ((uint16_t)((1u << GH_NUM_KEYS) - 1u))

uint32_t gh_id(uint8_t prio, uint32_t pgn, uint8_t da, uint8_t sa) {
  uint32_t pf = (pgn >> 8) & 0xFFu;
  uint32_t id = ((uint32_t)(prio & 7u) << 26) | ((pgn & 0x30000u) << 8) | (pf << 16);
  if (pf < 0xF0u)
    id |= (uint32_t)da << 8;   /* PDU1: PS is the destination */
  else
    id |= (pgn & 0xFFu) << 8;  /* PDU2: PS is the group extension */
  return id | sa;
}

static uint32_t pgn_of(uint32_t id) {
  uint32_t pf = (id >> 16) & 0xFFu;
  uint32_t pgn = (id >> 8) & 0x3FF00u;   /* EDP, DP and PF */
  if (pf >= 0xF0u)
    pgn |= (id >> 8) & 0xFFu;            /* PDU2: keep group extension */
  return pgn;
}

void gh_init(gh_keypad_t *kp, const gh_cfg_t *cfg) {
  memset(kp, 0, sizeof(*kp));
  kp->cfg = *cfg;
  kp->link = GH_LINK_INIT;
  kp->fresh = true;
  kp->need_release = true;   /* nothing acts until all keys read released */
  kp->ind_bright = 254;
  kp->back_bright = 128;
}

static void lose_link(gh_keypad_t *kp) {
  if (kp->link == GH_LINK_WRONG_UNIT)
    return;
  kp->link = GH_LINK_LOST;
  kp->raw = 0;
  kp->prev = 0;
  kp->fresh = true;
  kp->need_release = true;
}

static void on_keys(gh_keypad_t *kp, const uint8_t d[8], uint32_t now) {
  uint16_t pressed = 0, error = 0;
  int k;
  for (k = 0; k < GH_NUM_KEYS; k++) {
    uint8_t v = (uint8_t)((d[k / 4] >> ((k % 4) * 2)) & 3u);
    if (v == 1u)
      pressed |= (uint16_t)(1u << k);
    else if (v == 2u)
      error |= (uint16_t)(1u << k);
    /* 3 = not available: treated as released */
  }

  kp->last_rx_ms = now;
  kp->frames++;
  kp->err |= error;   /* latched until power cycle */

  if (kp->fresh) {
    /* First frame after power-up or after a loss: anything already down
     * was not pressed by the driver just now. At power-up that is a stuck
     * key; after a loss, the link only returns once every key is up. */
    if (kp->link == GH_LINK_INIT)
      kp->stuck |= pressed;
    if (pressed & (uint16_t)~kp->stuck)
      return;                      /* stay INIT / LOST until released */
    kp->fresh = false;
    kp->link = GH_LINK_OK;
  }

  for (k = 0; k < GH_NUM_KEYS; k++) {
    uint16_t bit = (uint16_t)(1u << k);
    if ((pressed & bit) && !(kp->raw & bit))
      kp->down_ms[k] = now;
  }
  kp->raw = pressed;
}

static void on_claim(gh_keypad_t *kp, const uint8_t d[8]) {
  uint32_t identity = (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
                      ((uint32_t)(d[2] & 0x1Fu) << 16);
  if (kp->cfg.name_id != 0u && identity != kp->cfg.name_id) {
    /* Another unit is using this address: never trust it. */
    kp->link = GH_LINK_WRONG_UNIT;
    kp->raw = 0;
    kp->prev = 0;
    kp->need_release = true;
    return;
  }
  /* A claim before the first key frame is the normal power-up sequence.
   * A claim after that means the keypad has rebooted. */
  if (kp->link == GH_LINK_INIT)
    return;
  if (kp->link == GH_LINK_OK)
    kp->reboots++;
  lose_link(kp);
}

bool gh_rx(gh_keypad_t *kp, uint32_t id, const uint8_t d[8], uint8_t dlc,
           uint32_t now_ms) {
  uint8_t sa = (uint8_t)(id & 0xFFu);
  uint32_t pgn = pgn_of(id);

  if (pgn == GH_PGN_ADDR_CLAIM && dlc == 8u) {
    if (sa == kp->cfg.sa) {
      on_claim(kp, d);
      return true;
    }
    return false;
  }
  if (sa != kp->cfg.sa || pgn != GH_PGN_KEYS)
    return false;
  if (dlc != 8u || kp->link == GH_LINK_WRONG_UNIT)
    return true;   /* ours, but not usable */
  on_keys(kp, d, now_ms);
  return true;
}

void gh_tick(gh_keypad_t *kp, uint32_t now_ms) {
  int k;
  if (kp->link == GH_LINK_OK || (kp->link == GH_LINK_LOST && !kp->fresh)) {
    if ((uint32_t)(now_ms - kp->last_rx_ms) > kp->cfg.timeout_ms)
      lose_link(kp);
  }
  if (kp->link != GH_LINK_OK)
    return;

  for (k = 0; k < GH_NUM_KEYS; k++) {
    uint16_t bit = (uint16_t)(1u << k);
    if ((kp->raw & bit) && (uint32_t)(now_ms - kp->down_ms[k]) > GH_STUCK_MS)
      kp->stuck |= bit;
  }

  if (kp->need_release && (kp->raw & (uint16_t)~kp->stuck & ALL_KEYS) == 0u)
    kp->need_release = false;
  kp->prev = gh_valid(kp);
}

uint16_t gh_valid(const gh_keypad_t *kp) {
  if (kp->link != GH_LINK_OK)
    return 0;
  return (uint16_t)(kp->raw & (uint16_t)~(kp->stuck | kp->err) & ALL_KEYS);
}

int gh_count(uint16_t mask) {
  int n = 0;
  while (mask) {
    n += (int)(mask & 1u);
    mask >>= 1;
  }
  return n;
}

uint32_t gh_held_ms(const gh_keypad_t *kp, int k, uint32_t now_ms) {
  if (k < 0 || k >= GH_NUM_KEYS || !(gh_valid(kp) & (1u << k)))
    return 0;
  return (uint32_t)(now_ms - kp->down_ms[k]);
}

bool gh_take_action(gh_keypad_t *kp, int k, uint32_t hold_ms, uint32_t now_ms) {
  uint16_t v = gh_valid(kp);
  if (k < 0 || k >= GH_NUM_KEYS || kp->need_release)
    return false;
  /* Exactly this key and nothing else: a second finger means no action.
   * A latched stuck key is left out, so one bad key does not lock the
   * whole keypad. */
  if (v != (uint16_t)(1u << k) ||
      (kp->raw & (uint16_t)~kp->stuck & ALL_KEYS) != (uint16_t)(1u << k))
    return false;
  if ((uint32_t)(now_ms - kp->down_ms[k]) < hold_ms)
    return false;
  kp->need_release = true;
  return true;
}

void gh_set_led(gh_keypad_t *kp, int k, uint8_t left, uint8_t centre, uint8_t right) {
  if (k < 0 || k >= GH_NUM_KEYS)
    return;
  kp->led[k][0] = (uint8_t)(left & 3u);
  kp->led[k][1] = (uint8_t)(centre & 3u);
  kp->led[k][2] = (uint8_t)(right & 3u);
}

void gh_set_led_all(gh_keypad_t *kp, int k, uint8_t state) {
  gh_set_led(kp, k, state, state, state);
}

void gh_leds_off(gh_keypad_t *kp) {
  memset(kp->led, GH_LED_OFF, sizeof(kp->led));
}

void gh_build_leds(const gh_keypad_t *kp, int which, uint8_t src_sa,
                   uint32_t *id, uint8_t d[8]) {
  int first = which ? 10 : 0;
  int n;
  memset(d, 0xFF, 8);   /* every field "no change" (binary 11) */
  for (n = 0; n < 10 * GH_LEDS_PER_KEY; n++) {
    int k = first + n / GH_LEDS_PER_KEY;
    uint8_t v;
    if (k >= GH_NUM_KEYS)
      break;
    v = kp->led[k][n % GH_LEDS_PER_KEY];
    d[n / 4] = (uint8_t)((d[n / 4] & ~(3u << ((n % 4) * 2))) | ((uint32_t)v << ((n % 4) * 2)));
  }
  *id = gh_id(6, which ? GH_PGN_AUX3 : GH_PGN_AUX2, kp->cfg.sa, src_sa);
}

void gh_build_brightness(const gh_keypad_t *kp, uint8_t src_sa, uint32_t *id,
                         uint8_t d[8]) {
  memset(d, 0xFF, 8);
  d[0] = GH_CMD_BRIGHTNESS;
  d[1] = kp->ind_bright > 254u ? 254u : kp->ind_bright;
  d[2] = kp->back_bright > 254u ? 254u : kp->back_bright;
  *id = gh_id(6, GH_PGN_PROP_A, kp->cfg.sa, src_sa);
}
