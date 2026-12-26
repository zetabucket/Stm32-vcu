/*
 * RX-7 FD EV: contactor watchdog, pure logic (no hardware, host-testable).
 *
 * SAFETY-CRITICAL (contactor coordination). A software monitor only: the
 * hardware chain (E-stop, HVIL, coil supply) stays the first line. It
 * compares what the VCU commanded the contactors to do with what the bus
 * voltage and current say happened, and latches two faults:
 *
 *   WELDED   every coil commanded off, but the bus is still live.
 *            Main positive or precharge contact welded. Software can't open
 *            it: the VCU holds Off and refuses to close anything else.
 *   BUSLOST  main positive (and negative) commanded closed, but the bus is
 *            dead and no current flows. A pyro fuse, the MSD fuse or a
 *            thermal fuse has opened, or a contactor has dropped out (coil
 *            supply lost). The VCU opens the contactors and holds Off.
 *
 * Both latch in RAM: only a power cycle clears them.
 *
 * Signals, stepped every 10 ms:
 *   any_closed   any coil output (main, precharge, negative) is on
 *   main_closed  main positive on, and negative on if one is assigned
 *   sense_ok     fresh bus voltage AND current readings arrived recently
 *   udc          bus (load-side) voltage, V
 *   idc          pack current, A (either sign)
 *
 * Why BUSLOST needs |idc| low as well: an open fuse means no current can
 * flow. If current is flowing the bus is plainly alive and a low udc is a
 * sense fault. Opening the contactors then would mean opening under load
 * (contact damage) and losing drive on the road, for a sensor problem.
 *
 * State (CM_ST_*), shown as ContStat:
 *   OFF       check disabled (ContChk = 0) and nothing latched
 *   CLOSED    coils commanded on, bus healthy or still settling
 *   BLEEDING  all coils off, bus still >= CM_UDC_V inside the bleed window.
 *             Can't tell capacitor charge from a weld yet: closing blocked.
 *   OK        all coils off, bus < CM_UDC_V
 *   NOSENSE   no fresh voltage/current. ContChk 1 allows closing, 2 blocks it
 *   WELDED, BUSLOST  latched faults, above
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef RX7_CONTMON_CORE_H
#define RX7_CONTMON_CORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fixed in firmware on purpose: changed by a reviewed release, not the web page. */
#define CM_UDC_V 60.0f               /* bus live / dead threshold (SELV limit) */
#define CM_BLEED_TICKS 1000u         /* 10 s: link must bleed below CM_UDC_V after opening */
#define CM_WELD_CONFIRM_TICKS 50u    /* 0.5 s continuous high after the bleed window */
#define CM_CLOSE_SETTLE_TICKS 50u    /* 0.5 s after main closes before BUSLOST is checked */
#define CM_LOST_CONFIRM_TICKS 20u    /* 0.2 s continuous dead bus with no current */
#define CM_LOST_IDC_A 5.0f           /* |idc| below this = no current flowing */
#define CM_SENSE_TIMEOUT_TICKS 50u   /* 0.5 s without voltage or current frame = no sense */

typedef enum {
  CM_MODE_OFF = 0,
  CM_MODE_ON = 1,     /* latch faults; missing sense does not block closing */
  CM_MODE_STRICT = 2  /* as ON, and missing sense blocks closing */
} cm_mode_t;

typedef enum {
  CM_ST_OFF = 0,
  CM_ST_CLOSED = 1,
  CM_ST_BLEEDING = 2,
  CM_ST_OK = 3,
  CM_ST_NOSENSE = 4,
  CM_ST_WELDED = 5,
  CM_ST_BUSLOST = 6
} cm_state_t;

typedef enum { CM_FAULT_NONE = 0, CM_FAULT_WELDED, CM_FAULT_BUSLOST } cm_fault_t;

typedef struct {
  cm_state_t state;
  cm_fault_t latched;   /* first fault latched; never cleared except by cm_init */
  uint32_t off_ticks;   /* ticks since every coil was last commanded off (saturates) */
  uint32_t high_ticks;  /* consecutive fresh ticks with udc >= CM_UDC_V */
  uint32_t main_ticks;  /* ticks since main (and negative) were commanded closed */
  uint32_t dead_ticks;  /* consecutive fresh ticks with udc < CM_UDC_V and no current */
} cm_t;

void cm_init(cm_t *c);

/* One 10 ms step. Returns the fault that latched on this tick, if any. */
cm_fault_t cm_step(cm_t *c, cm_mode_t mode, bool any_closed, bool main_closed,
                   bool sense_ok, float udc, float idc);

/* May the VCU close a contactor (start precharge) now? */
bool cm_close_allowed(const cm_t *c, cm_mode_t mode);

/* Must the VCU open the contactors now? (BUSLOST latched) */
bool cm_open_required(const cm_t *c);

#ifdef __cplusplus
}
#endif

#endif
