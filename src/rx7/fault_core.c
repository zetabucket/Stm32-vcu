/*
 * RX-7 FD EV: driver fault manager, pure logic. See include/rx7/fault_core.h.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/fault_core.h"

#include "rx7/contmon_core.h"

typedef struct {
  uint8_t actions;   /* FA_* taken at level Act */
  uint8_t debounce;  /* 100 ms ticks the condition must hold before the bit sets */
} fault_def_t;

static const fault_def_t defs[F_COUNT] = {
    [F_CONTWELD] = {FA_NONE, 1},     /* contmon latches and acts */
    [F_BUSLOST] = {FA_NONE, 1},      /* contmon latches and acts */
    [F_PRECHARGE] = {FA_NONE, 1},    /* stock: PchFail state */
    [F_OVERVOLT] = {FA_NONE, 1},     /* stock: goes Off, opens main at standstill */
    [F_HVIL] = {FA_NOSTART | FA_NOCHARGE, 2},
    [F_BMSLOST] = {FA_NOSTART | FA_NOCHARGE, 1},
    [F_CELLHIGH] = {FA_NOCHARGE, 5},
    [F_CELLLOW] = {FA_NOSTART, 20},  /* 2 s: ride through load sag */
    [F_BATTHOT] = {FA_NOSTART | FA_NOCHARGE, 5},
    [F_MOTORHOT] = {FA_NOSTART, 5},
    [F_INVHOT] = {FA_NOSTART, 5},
    [F_LVFAIL] = {FA_NOSTART, 20},
    [F_ISOFAULT] = {FA_NOSTART | FA_NOCHARGE, 10},
    [F_SOCCRIT] = {FA_NONE, 50},     /* driver must still reach a charger */
    [F_BATTCOLD] = {FA_NOCHARGE, 5}, /* no charging below the BMS minimum */
    [F_IMBALANCE] = {FA_NONE, 50},
    [F_SOCLOW] = {FA_NONE, 50},
    [F_HOTDERATE] = {FA_NONE, 5},
    [F_LVLOW] = {FA_NONE, 50},
    [F_SHUNTLOST] = {FA_NONE, 1},
    [F_CONTNOSENSE] = {FA_NONE, 1},
    [F_KEYPADLOST] = {FA_NONE, 1},
    [F_INVCANLOST] = {FA_NONE, 10},
    [F_ISOLOW] = {FA_NONE, 10},
};

bool fault_is_red(fault_id_t id) { return id < F_FIRST_AMBER; }
uint32_t fault_actions(fault_id_t id) { return id < F_COUNT ? defs[id].actions : FA_NONE; }
uint32_t fault_debounce_ticks(fault_id_t id) { return id < F_COUNT ? defs[id].debounce : 0u; }

void fault_init(fault_t *f) {
  int i;
  for (i = 0; i < F_COUNT; i++) {
    f->on_ticks[i] = 0;
    f->hold[i] = 0;
    f->active[i] = false;
  }
  f->clr = FC_IDLE;
  f->clr_ticks = 0;
}

/* Raw conditions, before debounce and hold. NaN compares false everywhere,
   so a NaN input never raises a fault on its own. */
static void conditions(const fault_in_t *in, bool c[F_COUNT]) {
  const bool hv_on = in->opmode == FO_RUN || in->opmode == FO_CHARGE || in->opmode == FO_PREHEAT;
  const bool bms = in->bms_used && in->bms_fresh;
  const bool soc_valid = bms || (in->shunt_used && in->shunt_fresh);
  const bool iso = in->iso_ohm > 0.0f;

  c[F_CONTWELD] = in->cont_stat == CM_ST_WELDED;
  c[F_BUSLOST] = in->cont_stat == CM_ST_BUSLOST;
  c[F_PRECHARGE] = in->opmode == FO_PCHFAIL;
  c[F_OVERVOLT] = in->overvolt;
  c[F_HVIL] = in->hvil_assigned && !in->hvil_ok;
  c[F_BMSLOST] = in->bms_used && !in->bms_fresh;
  c[F_CELLHIGH] = bms && in->cell_vmax > in->lim_vmax;
  c[F_CELLLOW] = bms && in->cell_vmin < in->lim_vmin;
  c[F_BATTHOT] = bms && in->cell_tmax > in->lim_tmax;
  c[F_MOTORHOT] = in->tmpm >= in->tmpmmax;
  c[F_INVHOT] = in->tmphs >= in->tmphsmax;
  c[F_LVFAIL] = hv_on && in->uaux < FAULT_LV_FAIL_V;
  c[F_ISOFAULT] = iso && in->iso_ohm < FAULT_ISO_TRIP_OHM;
  c[F_SOCCRIT] = soc_valid && in->soc < FAULT_SOC_CRIT_PCT;
  c[F_BATTCOLD] = bms && in->cell_tmin < in->lim_tmin;
  c[F_IMBALANCE] = bms && (in->cell_vmax - in->cell_vmin) > FAULT_IMBALANCE_V;
  c[F_SOCLOW] = soc_valid && in->soc < FAULT_SOC_LOW_PCT;
  c[F_HOTDERATE] = in->tmphs >= in->tmphsmax - FAULT_DERATE_BAND_C ||
                   in->tmpm >= in->tmpmmax - FAULT_DERATE_BAND_C ||
                   (bms && in->cell_tmax >= in->lim_tmax - FAULT_BATT_BAND_C);
  c[F_LVLOW] = hv_on && in->uaux < FAULT_LV_LOW_V;
  c[F_SHUNTLOST] = in->shunt_used && !in->shunt_fresh;
  c[F_CONTNOSENSE] = in->cont_check_on && in->cont_stat == CM_ST_NOSENSE;
  c[F_KEYPADLOST] = in->kp_enabled && in->kp_lost;
  c[F_INVCANLOST] = in->inv_used && !in->inv_fresh;
  c[F_ISOLOW] = iso && in->iso_ohm < FAULT_ISO_WARN_OHM;
}

static bool latched_id(int i) { return i == F_CONTWELD || i == F_BUSLOST; }

void fault_step(fault_t *f, const fault_in_t *in, fault_out_t *out) {
  bool c[F_COUNT];
  int i;
  bool start_clear = false;

  out->reset_pchfail = false;

  /* Clear request state machine (handshake with the keypad side). */
  switch (f->clr) {
  case FC_IDLE:
    if (in->clr_req) {
      if (in->opmode == FO_OFF || in->opmode == FO_PCHFAIL) {
        f->clr = FC_INPROGRESS;
        f->clr_ticks = 0;
        start_clear = true;
        out->reset_pchfail = in->opmode == FO_PCHFAIL;
      } else {
        f->clr = FC_REFUSED;  /* never while driving, charging or precharging */
      }
    }
    break;
  case FC_INPROGRESS:
    break;
  case FC_CLEARED:
  case FC_REFUSED:
    if (!in->clr_req)
      f->clr = FC_IDLE;
    break;
  }

  conditions(in, c);

  out->red = out->amber = out->red_en = out->amber_en = 0;
  out->block_start = out->block_charge = false;

  for (i = 0; i < F_COUNT; i++) {
    const uint32_t bit = fault_is_red((fault_id_t)i) ? (1u << i) : (1u << (i - F_FIRST_AMBER));
    const bool on = in->level[i] != FL_OFF;

    f->on_ticks[i] = c[i] ? (f->on_ticks[i] < 0xFFFFFFFFu ? f->on_ticks[i] + 1u : f->on_ticks[i]) : 0u;
    if (start_clear && !latched_id(i))
      f->hold[i] = 0;

    if (!on) {
      f->active[i] = false;
      f->hold[i] = 0;
    } else if (f->on_ticks[i] >= defs[i].debounce) {
      f->active[i] = true;
      f->hold[i] = FAULT_HOLD_TICKS;
    } else if (f->active[i]) {
      if (latched_id(i)) {
        /* mirrors contmon: its state stays Welded / BusLost until power cycle */
      } else if (f->hold[i] > 0 && f->clr != FC_INPROGRESS) {
        f->hold[i]--;
      } else {
        f->active[i] = false;
      }
    }

    if (on) {
      if (fault_is_red((fault_id_t)i))
        out->red_en |= bit;
      else
        out->amber_en |= bit;
    }
    if (f->active[i]) {
      if (fault_is_red((fault_id_t)i))
        out->red |= bit;
      else
        out->amber |= bit;
      if (in->level[i] == FL_ACT) {
        if (defs[i].actions & FA_NOSTART)
          out->block_start = true;
        if (defs[i].actions & FA_NOCHARGE)
          out->block_charge = true;
      }
    }
  }

  if (f->clr == FC_INPROGRESS && !start_clear && ++f->clr_ticks >= FAULT_CLEAR_TICKS)
    f->clr = out->red ? FC_REFUSED : FC_CLEARED;

  out->clr = f->clr;
}
