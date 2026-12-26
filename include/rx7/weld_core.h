/*
 * RX-7 FD EV: contactor weld watchdog, pure logic (no hardware, host-testable).
 *
 * SAFETY-CRITICAL. This is a software monitor only. It cannot open a welded
 * contactor. Its job is to notice that the HV bus is still live while every
 * contactor is commanded open, latch a fault, and keep the VCU from closing
 * anything else (precharge, drive, charge, preheat) until a power cycle.
 *
 * Signals, stepped every 10 ms:
 *   cmd_closed  any contactor coil output (main, precharge, negative) is on
 *   sense_ok    a fresh bus voltage reading arrived recently
 *   udc         bus (load-side) voltage, V
 *
 * State machine:
 *   CLOSED   a coil is commanded on. Nothing to check. Bleed timer reset.
 *   BLEEDING all coils off, bus still >= WELD_UDC_V, inside the bleed window.
 *            Could be normal capacitor charge or a weld: closing is blocked.
 *   OK       all coils off and bus < WELD_UDC_V.
 *   NOSENSE  all coils off but no fresh voltage. Mode 1 allows closing,
 *            mode 2 (strict) blocks it.
 *   WELDED   all coils off for WELD_BLEED_TICKS and the bus has stayed
 *            >= WELD_UDC_V for WELD_CONFIRM_TICKS. Latched in RAM: only a
 *            power cycle clears it.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef RX7_WELD_CORE_H
#define RX7_WELD_CORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fixed in firmware on purpose: changed by a reviewed release, not the web page. */
#define WELD_UDC_V 60.0f            /* bus above this with all coils off = live (SELV limit) */
#define WELD_BLEED_TICKS 1000u      /* 10 s: DC link must bleed below WELD_UDC_V within this */
#define WELD_CONFIRM_TICKS 50u      /* 0.5 s continuous above threshold after the bleed window */
#define WELD_SENSE_TIMEOUT_TICKS 50u /* 0.5 s without a bus voltage frame = no sense */

typedef enum {
  WELD_MODE_OFF = 0,
  WELD_MODE_ON = 1,     /* latch on weld; missing sense does not block */
  WELD_MODE_STRICT = 2  /* as ON, and missing sense blocks closing */
} weld_mode_t;

typedef enum {
  WELD_ST_OFF = 0,
  WELD_ST_CLOSED = 1,
  WELD_ST_BLEEDING = 2,
  WELD_ST_OK = 3,
  WELD_ST_NOSENSE = 4,
  WELD_ST_WELDED = 5
} weld_state_t;

typedef struct {
  weld_state_t state;
  bool latched;
  uint32_t off_ticks;   /* ticks since every coil was last commanded off (saturates) */
  uint32_t high_ticks;  /* consecutive fresh ticks with udc >= WELD_UDC_V (saturates) */
} weld_t;

void weld_init(weld_t *w);

/* One 10 ms step. Returns true on the tick the fault latches. */
bool weld_step(weld_t *w, weld_mode_t mode, bool cmd_closed, bool sense_ok, float udc);

/* May the VCU close a contactor (start precharge) now? */
bool weld_close_allowed(const weld_t *w, weld_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif
