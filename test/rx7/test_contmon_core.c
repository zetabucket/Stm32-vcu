/* Host tests for src/rx7/contmon_core.c. Build and run: make -C test/rx7 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "rx7/contmon_core.h"

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static cm_t c;
static int welds, losts;

/* Coil patterns */
#define OPEN 0     /* every coil off */
#define PRE 1      /* negative + precharge (main still open) */
#define MAIN 2     /* negative + main closed */

/* run n 10 ms ticks with fixed inputs, counting latch edges */
static void run(uint32_t n, cm_mode_t m, int coils, bool sense, float udc, float idc) {
  while (n--) {
    cm_fault_t f = cm_step(&c, m, coils != OPEN, coils == MAIN, sense, udc, idc);
    if (f == CM_FAULT_WELDED) welds++;
    if (f == CM_FAULT_BUSLOST) losts++;
  }
}

static void reset(void) { cm_init(&c); welds = losts = 0; }

/* ---------------- weld (all off, bus live) ---------------- */

/* Normal drive cycle: closed, open, link bleeds inside 10 s. No fault, restart
   blocked only while the link is still above 60 V. */
static void test_normal_shutdown(void) {
  reset();
  run(100, CM_MODE_ON, PRE, true, 300.0f, 2.0f);
  run(500, CM_MODE_ON, MAIN, true, 400.0f, 80.0f);
  CHECK(c.state == CM_ST_CLOSED);
  CHECK(cm_close_allowed(&c, CM_MODE_ON) && !cm_open_required(&c));
  run(300, CM_MODE_ON, OPEN, true, 200.0f, 0.0f);         /* 3 s bleeding */
  CHECK(c.state == CM_ST_BLEEDING);
  CHECK(!cm_close_allowed(&c, CM_MODE_ON));
  run(2000, CM_MODE_ON, OPEN, true, 5.0f, 0.0f);          /* bled */
  CHECK(c.state == CM_ST_OK);
  CHECK(cm_close_allowed(&c, CM_MODE_ON));
  CHECK(welds == 0 && losts == 0 && c.latched == CM_FAULT_NONE);
}

/* Main positive welded: bus stays at pack voltage after the coils drop. */
static void test_weld_latches(void) {
  reset();
  run(100, CM_MODE_ON, MAIN, true, 400.0f, 10.0f);
  run(CM_BLEED_TICKS - 1, CM_MODE_ON, OPEN, true, 400.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE && c.state == CM_ST_BLEEDING);
  run(1, CM_MODE_ON, OPEN, true, 400.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_WELDED && welds == 1);
  CHECK(c.state == CM_ST_WELDED);
  CHECK(!cm_close_allowed(&c, CM_MODE_ON));
  CHECK(!cm_open_required(&c));   /* coils already off; nothing to open */
  /* stays latched: bus falls (MSD pulled), check switched off */
  run(1000, CM_MODE_ON, OPEN, true, 0.0f, 0.0f);
  run(10, CM_MODE_OFF, OPEN, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_WELDED && c.state == CM_ST_WELDED);
  CHECK(!cm_close_allowed(&c, CM_MODE_OFF));
  CHECK(welds == 1 && losts == 0);
  cm_init(&c);                                            /* power cycle */
  CHECK(c.latched == CM_FAULT_NONE);
}

/* Weld present at power-up: coils never on. */
static void test_weld_at_boot(void) {
  reset();
  run(CM_BLEED_TICKS, CM_MODE_ON, OPEN, true, 430.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_WELDED && welds == 1);
}

/* Bus rises again after it had bled: 0.5 s continuous above threshold. */
static void test_weld_late_rise_debounced(void) {
  reset();
  run(1500, CM_MODE_ON, OPEN, true, 0.0f, 0.0f);
  run(CM_WELD_CONFIRM_TICKS - 1, CM_MODE_ON, OPEN, true, 300.0f, 0.0f);
  run(1, CM_MODE_ON, OPEN, true, 0.0f, 0.0f);             /* one low sample resets */
  run(CM_WELD_CONFIRM_TICKS - 1, CM_MODE_ON, OPEN, true, 300.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE);
  run(1, CM_MODE_ON, OPEN, true, 300.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_WELDED);
}

/* Threshold edge: 59.9 V never latches, 60 V does. */
static void test_weld_threshold(void) {
  reset();
  run(3000, CM_MODE_ON, OPEN, true, 59.9f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE && c.state == CM_ST_OK);
  reset();
  run(CM_BLEED_TICKS, CM_MODE_ON, OPEN, true, CM_UDC_V, 0.0f);
  CHECK(c.latched == CM_FAULT_WELDED);
}

/* ---------------- bus lost (main closed, bus dead) ---------------- */

/* Pyro or MSD fuse opens while driving at light load: bus collapses, current
   goes to zero. Latches after 0.2 s, requires opening, blocks closing. */
static void test_buslost_latches(void) {
  reset();
  run(100, CM_MODE_ON, PRE, true, 380.0f, 1.0f);
  run(1000, CM_MODE_ON, MAIN, true, 400.0f, 60.0f);
  run(CM_LOST_CONFIRM_TICKS - 1, CM_MODE_ON, MAIN, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE && c.state == CM_ST_CLOSED);
  run(1, CM_MODE_ON, MAIN, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_BUSLOST && losts == 1);
  CHECK(c.state == CM_ST_BUSLOST);
  CHECK(cm_open_required(&c));
  CHECK(!cm_close_allowed(&c, CM_MODE_ON));
  /* VCU opens: stays latched, never becomes a weld, never re-allows */
  run(3000, CM_MODE_ON, OPEN, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_BUSLOST && c.state == CM_ST_BUSLOST);
  CHECK(!cm_close_allowed(&c, CM_MODE_ON) && cm_open_required(&c));
  run(10, CM_MODE_OFF, OPEN, true, 0.0f, 0.0f);
  CHECK(!cm_close_allowed(&c, CM_MODE_OFF));
  CHECK(losts == 1 && welds == 0);
}

/* Current still flowing (either direction) means the bus is alive: a low
   udc is a sense fault. Never open under load for that. */
static void test_buslost_needs_zero_current(void) {
  reset();
  run(1000, CM_MODE_ON, MAIN, true, 0.0f, 150.0f);
  CHECK(c.latched == CM_FAULT_NONE);
  run(1000, CM_MODE_ON, MAIN, true, 0.0f, -40.0f);        /* regen */
  CHECK(c.latched == CM_FAULT_NONE);
  run(1000, CM_MODE_ON, MAIN, true, 0.0f, CM_LOST_IDC_A); /* edge: 5 A is current */
  CHECK(c.latched == CM_FAULT_NONE);
  run(CM_LOST_CONFIRM_TICKS, CM_MODE_ON, MAIN, true, 0.0f, 4.9f);
  CHECK(c.latched == CM_FAULT_BUSLOST);
}

/* Bus dead with zero current but sense stale, or NaN: never latches. */
static void test_buslost_needs_sense(void) {
  reset();
  run(2000, CM_MODE_ON, MAIN, false, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE);
  run(2000, CM_MODE_ON, MAIN, true, NAN, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE);
  run(2000, CM_MODE_ON, MAIN, true, 0.0f, NAN);
  CHECK(c.latched == CM_FAULT_NONE);
}

/* The first 0.5 s after main closes is not judged (dead bus already present
   before closing counts only after settle), and precharge alone never trips
   BUSLOST (the stock precharge timeout owns that). */
static void test_buslost_settle_and_precharge(void) {
  reset();
  run(5000, CM_MODE_ON, PRE, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE);
  run(CM_CLOSE_SETTLE_TICKS - 1, CM_MODE_ON, MAIN, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE);
  run(1, CM_MODE_ON, MAIN, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_BUSLOST);
}

/* A short dip below 60 V shorter than 0.2 s does not trip. */
static void test_buslost_debounce(void) {
  reset();
  run(500, CM_MODE_ON, MAIN, true, 400.0f, 0.0f);
  run(CM_LOST_CONFIRM_TICKS - 1, CM_MODE_ON, MAIN, true, 10.0f, 0.0f);
  run(1, CM_MODE_ON, MAIN, true, 400.0f, 0.0f);
  run(CM_LOST_CONFIRM_TICKS - 1, CM_MODE_ON, MAIN, true, 10.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE);
}

/* ---------------- common ---------------- */

/* No fresh sense with coils off: ON allows closing, STRICT blocks it. */
static void test_no_sense(void) {
  reset();
  run(3000, CM_MODE_ON, OPEN, false, 400.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE && c.state == CM_ST_NOSENSE);
  CHECK(cm_close_allowed(&c, CM_MODE_ON));
  CHECK(!cm_close_allowed(&c, CM_MODE_STRICT));
  /* sense comes back high long after opening: still needs 0.5 s */
  reset();
  run(2000, CM_MODE_ON, OPEN, false, 0.0f, 0.0f);
  run(CM_WELD_CONFIRM_TICKS - 1, CM_MODE_ON, OPEN, true, 400.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE && !cm_close_allowed(&c, CM_MODE_ON));
  run(1, CM_MODE_ON, OPEN, true, 400.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_WELDED);
}

/* Check switched off: never latches, never blocks. Turning it on later uses
   the true timers, so a fault present the whole time latches at once. */
static void test_mode_off(void) {
  reset();
  run(3000, CM_MODE_OFF, OPEN, true, 400.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE && c.state == CM_ST_OFF);
  CHECK(cm_close_allowed(&c, CM_MODE_OFF));
  run(1, CM_MODE_ON, OPEN, true, 400.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_WELDED);
  reset();
  run(3000, CM_MODE_OFF, MAIN, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE && !cm_open_required(&c));
  run(1, CM_MODE_ON, MAIN, true, 0.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_BUSLOST);
}

/* Any coil on resets the bleed window; quick restart in the shutdown wait. */
static void test_closed_resets_window(void) {
  reset();
  run(900, CM_MODE_ON, OPEN, true, 400.0f, 0.0f);
  run(1, CM_MODE_ON, PRE, true, 400.0f, 0.0f);
  CHECK(c.state == CM_ST_CLOSED && c.off_ticks == 0);
  CHECK(cm_close_allowed(&c, CM_MODE_STRICT));
  run(900, CM_MODE_ON, OPEN, true, 400.0f, 0.0f);
  CHECK(c.latched == CM_FAULT_NONE);
}

int main(void) {
  test_normal_shutdown();
  test_weld_latches();
  test_weld_at_boot();
  test_weld_late_rise_debounced();
  test_weld_threshold();
  test_buslost_latches();
  test_buslost_needs_zero_current();
  test_buslost_needs_sense();
  test_buslost_settle_and_precharge();
  test_buslost_debounce();
  test_no_sense();
  test_mode_off();
  test_closed_resets_window();
  printf("%d checks, %d failed\n", checks, fails);
  return fails ? EXIT_FAILURE : EXIT_SUCCESS;
}
