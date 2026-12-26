/*
 * RX-7 FD EV: contactor weld watchdog, pure logic. See include/rx7/weld_core.h.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/weld_core.h"

void weld_init(weld_t *w) {
  w->state = WELD_ST_NOSENSE;
  w->latched = false;
  w->off_ticks = 0;
  w->high_ticks = 0;
}

static uint32_t inc_sat(uint32_t v) { return v < 0xFFFFFFFFu ? v + 1u : v; }

bool weld_step(weld_t *w, weld_mode_t mode, bool cmd_closed, bool sense_ok, float udc) {
  /* Track how long the coils have been off and how long the bus has been
     high, in every mode, so switching the check on mid-way starts from truth. */
  if (cmd_closed)
    w->off_ticks = 0;
  else
    w->off_ticks = inc_sat(w->off_ticks);

  /* A NaN or stale reading never counts as high: only a measured high
     voltage can latch the fault. */
  if (sense_ok && udc >= WELD_UDC_V)
    w->high_ticks = inc_sat(w->high_ticks);
  else
    w->high_ticks = 0;

  if (w->latched) {
    w->state = WELD_ST_WELDED;
    return false;
  }
  if (mode == WELD_MODE_OFF) {
    w->state = WELD_ST_OFF;
    return false;
  }
  if (cmd_closed) {
    w->state = WELD_ST_CLOSED;
    return false;
  }
  if (!sense_ok) {
    w->state = WELD_ST_NOSENSE;
    return false;
  }
  if (w->high_ticks == 0) {
    w->state = WELD_ST_OK;
    return false;
  }
  if (w->off_ticks >= WELD_BLEED_TICKS && w->high_ticks >= WELD_CONFIRM_TICKS) {
    w->latched = true;
    w->state = WELD_ST_WELDED;
    return true;
  }
  w->state = WELD_ST_BLEEDING;
  return false;
}

bool weld_close_allowed(const weld_t *w, weld_mode_t mode) {
  if (w->latched)
    return false;  /* latched in every mode, even if the check is switched off later */
  if (mode == WELD_MODE_OFF)
    return true;
  switch (w->state) {
  case WELD_ST_CLOSED:   /* still inside the stock 3 s shutdown wait: quick restart as stock */
  case WELD_ST_OK:
    return true;
  case WELD_ST_NOSENSE:
    return mode != WELD_MODE_STRICT;
  default:               /* BLEEDING (cannot tell charge from weld yet), WELDED */
    return false;
  }
}
