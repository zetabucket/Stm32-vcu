/*
 * RX-7 FD EV: contactor watchdog, pure logic. See include/rx7/contmon_core.h.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/contmon_core.h"

void cm_init(cm_t *c) {
  c->state = CM_ST_NOSENSE;
  c->latched = CM_FAULT_NONE;
  c->off_ticks = 0;
  c->high_ticks = 0;
  c->main_ticks = 0;
  c->dead_ticks = 0;
}

static uint32_t inc_sat(uint32_t v) { return v < 0xFFFFFFFFu ? v + 1u : v; }

static float absf(float x) { return x < 0.0f ? -x : x; }

cm_fault_t cm_step(cm_t *c, cm_mode_t mode, bool any_closed, bool main_closed,
                   bool sense_ok, float udc, float idc) {
  /* Timers run in every mode, so switching the check on mid-way starts from
     the truth. A stale or NaN reading never counts as high or as dead: only
     a measured value can latch a fault. */
  c->off_ticks = any_closed ? 0u : inc_sat(c->off_ticks);
  c->main_ticks = main_closed ? inc_sat(c->main_ticks) : 0u;
  c->high_ticks = (sense_ok && udc >= CM_UDC_V) ? inc_sat(c->high_ticks) : 0u;
  c->dead_ticks = (sense_ok && udc < CM_UDC_V && absf(idc) < CM_LOST_IDC_A)
                      ? inc_sat(c->dead_ticks) : 0u;

  if (c->latched != CM_FAULT_NONE) {
    c->state = c->latched == CM_FAULT_WELDED ? CM_ST_WELDED : CM_ST_BUSLOST;
    return CM_FAULT_NONE;
  }
  if (mode == CM_MODE_OFF) {
    c->state = CM_ST_OFF;
    return CM_FAULT_NONE;
  }

  if (any_closed) {
    if (main_closed && c->main_ticks >= CM_CLOSE_SETTLE_TICKS &&
        c->dead_ticks >= CM_LOST_CONFIRM_TICKS) {
      c->latched = CM_FAULT_BUSLOST;
      c->state = CM_ST_BUSLOST;
      return CM_FAULT_BUSLOST;
    }
    c->state = CM_ST_CLOSED;
    return CM_FAULT_NONE;
  }

  if (!sense_ok) {
    c->state = CM_ST_NOSENSE;
    return CM_FAULT_NONE;
  }
  if (c->high_ticks == 0) {
    c->state = CM_ST_OK;
    return CM_FAULT_NONE;
  }
  if (c->off_ticks >= CM_BLEED_TICKS && c->high_ticks >= CM_WELD_CONFIRM_TICKS) {
    c->latched = CM_FAULT_WELDED;
    c->state = CM_ST_WELDED;
    return CM_FAULT_WELDED;
  }
  c->state = CM_ST_BLEEDING;
  return CM_FAULT_NONE;
}

bool cm_close_allowed(const cm_t *c, cm_mode_t mode) {
  if (c->latched != CM_FAULT_NONE)
    return false;  /* in every mode, even if the check is switched off later */
  if (mode == CM_MODE_OFF)
    return true;
  switch (c->state) {
  case CM_ST_CLOSED:   /* still inside the stock 3 s shutdown wait: quick restart as stock */
  case CM_ST_OK:
    return true;
  case CM_ST_NOSENSE:
    return mode != CM_MODE_STRICT;
  default:             /* BLEEDING: can't tell charge from a weld yet */
    return false;
  }
}

bool cm_open_required(const cm_t *c) { return c->latched == CM_FAULT_BUSLOST; }
