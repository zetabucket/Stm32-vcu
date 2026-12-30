/*
 * RX-7 FD EV: driver fault manager, pure logic (no hardware, host-testable).
 *
 * SAFETY-CRITICAL (BMS limits, contactor coordination, precharge). This is
 * a supervisory layer on top of the stock ZombieVerter checks, the Orion
 * BMS 2 and the hardware chain. It never closes a contactor, never restores
 * torque, and never opens contactors while driving: its only actions are to
 * refuse a NEW start or charge, and to end a charge in progress through the
 * stock delayed shutdown. The contactor watchdog (contmon_core) owns the
 * weld and bus-lost actions.
 *
 * Every 100 ms the wrapper fills a fault_in_t, calls fault_step(), and
 * publishes FltRed / FltAmber / FltRedEn / FltAmbEn as spot values.
 * Interface for the dash and keypads: project-files zombieverter/rx7_fault_frame.md
 *
 * Each fault has a level parameter: 0 = Off (never sets, no action),
 * 1 = Warn (bit only), 2 = Act (bit plus its action, where it has one).
 *
 * Bit rules: a bit's tier never changes. A fault sets after its condition
 * has been true for its debounce time, and clears FAULT_HOLD_TICKS after the
 * condition goes away. Weld and bus-lost mirror the contactor watchdog
 * latch (power cycle only).
 *
 * Clear request (keypad 1 key 12, 5 s hold): accepted only in Off or
 * PchFail. It asks the wrapper to move PchFail to Off, drops the hold on
 * every fault, re-checks for FAULT_CLEAR_TICKS, then reports Cleared if no
 * red fault is active, else Refused.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef RX7_FAULT_CORE_H
#define RX7_FAULT_CORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fixed in firmware on purpose (reviewed release, not the web page). */
#define FAULT_HOLD_TICKS 20u       /* 2 s: a cleared condition keeps its bit this long */
#define FAULT_CLEAR_TICKS 10u      /* 1 s re-check after a clear request */
#define FAULT_LV_FAIL_V 11.0f      /* 12 V failing, HV on */
#define FAULT_LV_LOW_V 12.6f       /* 12 V low (DC-DC not charging), HV on */
#define FAULT_SOC_CRIT_PCT 5.0f
#define FAULT_SOC_LOW_PCT 15.0f
#define FAULT_IMBALANCE_V 0.05f    /* cell max - min */
#define FAULT_ISO_TRIP_OHM 200000.0f
#define FAULT_ISO_WARN_OHM 500000.0f
#define FAULT_DERATE_BAND_C 10.0f  /* inverter / motor derate zone below the max */
#define FAULT_BATT_BAND_C 5.0f     /* battery derate zone below BMS_TmaxLimit */

/* Fault ids. Red ids 0-13 = FltRed bits 0-13. Amber ids 14-23 = FltAmber bits 0-9. */
typedef enum {
  F_CONTWELD = 0,
  F_BUSLOST,
  F_PRECHARGE,
  F_OVERVOLT,
  F_HVIL,
  F_BMSLOST,
  F_CELLHIGH,
  F_CELLLOW,
  F_BATTHOT,
  F_MOTORHOT,
  F_INVHOT,
  F_LVFAIL,
  F_ISOFAULT,
  F_SOCCRIT,
  F_BATTCOLD, /* first amber */
  F_IMBALANCE,
  F_SOCLOW,
  F_HOTDERATE,
  F_LVLOW,
  F_SHUNTLOST,
  F_CONTNOSENSE,
  F_KEYPADLOST,
  F_INVCANLOST,
  F_ISOLOW,
  F_COUNT
} fault_id_t;

#define F_FIRST_AMBER F_BATTCOLD

typedef enum { FL_OFF = 0, FL_WARN = 1, FL_ACT = 2 } fault_level_t;

typedef enum {
  FC_IDLE = 0,
  FC_INPROGRESS = 1,
  FC_CLEARED = 2,
  FC_REFUSED = 3
} fault_clr_state_t;

/* Actions a fault may take at level Act */
#define FA_NONE 0u
#define FA_NOSTART 1u   /* refuse a new drive or preheat start */
#define FA_NOCHARGE 2u  /* refuse a new charge, end a charge in progress */

/* opmode values, as the ZombieVerter defines them */
#define FO_OFF 0
#define FO_RUN 1
#define FO_PRECHARGE 2
#define FO_PCHFAIL 3
#define FO_CHARGE 4
#define FO_PREHEAT 5

typedef struct {
  int opmode;
  bool overvolt;          /* udc > udclim */
  bool hvil_assigned, hvil_ok;
  bool bms_used, bms_fresh;
  float cell_vmin, cell_vmax, cell_tmin, cell_tmax;
  float lim_vmin, lim_vmax, lim_tmin, lim_tmax;
  float tmphs, tmphsmax, tmpm, tmpmmax;
  float uaux;
  float soc;
  float iso_ohm;          /* 0 = no reading */
  bool shunt_used, shunt_fresh;
  bool cont_check_on;     /* ContChk != 0 */
  int cont_stat;          /* contmon cm_state_t value */
  bool kp_enabled, kp_lost;
  bool inv_used, inv_fresh;
  uint8_t level[F_COUNT]; /* fault_level_t per fault (weld/bus lost: from ContChk) */
  bool clr_req;
} fault_in_t;

typedef struct {
  uint32_t on_ticks[F_COUNT];   /* consecutive ticks with the condition true */
  uint32_t hold[F_COUNT];       /* ticks left before a set bit may clear */
  bool active[F_COUNT];
  fault_clr_state_t clr;
  uint32_t clr_ticks;
} fault_t;

typedef struct {
  uint32_t red, amber;          /* active bit masks */
  uint32_t red_en, amber_en;    /* checks switched on */
  bool block_start, block_charge;
  bool reset_pchfail;           /* clear request: move PchFail to Off this tick */
  fault_clr_state_t clr;
} fault_out_t;

void fault_init(fault_t *f);
void fault_step(fault_t *f, const fault_in_t *in, fault_out_t *out);

/* Table lookups, also used by the host tests and the documentation */
bool fault_is_red(fault_id_t id);
uint32_t fault_actions(fault_id_t id);
uint32_t fault_debounce_ticks(fault_id_t id);

#ifdef __cplusplus
}
#endif

#endif
