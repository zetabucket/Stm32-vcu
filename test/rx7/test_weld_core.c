/* Host tests for src/rx7/weld_core.c. Build and run: make -C test/rx7 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "rx7/weld_core.h"

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static weld_t w;
static int latches;

/* run n 10 ms ticks with fixed inputs, counting latch edges */
static void run(uint32_t n, weld_mode_t m, bool closed, bool sense, float udc) {
  while (n--)
    if (weld_step(&w, m, closed, sense, udc))
      latches++;
}

static void reset(void) { weld_init(&w); latches = 0; }

/* Normal drive cycle: closed, open, link bleeds inside 10 s. No fault, restart
   blocked only while the link is still above 60 V. */
static void test_normal_shutdown(void) {
  reset();
  run(500, WELD_MODE_ON, true, true, 400.0f);
  CHECK(w.state == WELD_ST_CLOSED);
  CHECK(weld_close_allowed(&w, WELD_MODE_ON));
  run(300, WELD_MODE_ON, false, true, 200.0f);           /* 3 s bleeding */
  CHECK(w.state == WELD_ST_BLEEDING);
  CHECK(!weld_close_allowed(&w, WELD_MODE_ON));
  run(2000, WELD_MODE_ON, false, true, 5.0f);            /* bled */
  CHECK(w.state == WELD_ST_OK);
  CHECK(weld_close_allowed(&w, WELD_MODE_ON));
  CHECK(latches == 0 && !w.latched);
}

/* Main positive welded: bus stays at pack voltage after the coils drop. */
static void test_weld_latches(void) {
  reset();
  run(100, WELD_MODE_ON, true, true, 400.0f);
  run(WELD_BLEED_TICKS - 1, WELD_MODE_ON, false, true, 400.0f);
  CHECK(!w.latched && w.state == WELD_ST_BLEEDING);
  run(1, WELD_MODE_ON, false, true, 400.0f);             /* bleed window over */
  CHECK(w.latched && latches == 1);                      /* high for > 0.5 s already */
  CHECK(w.state == WELD_ST_WELDED);
  CHECK(!weld_close_allowed(&w, WELD_MODE_ON));
  /* stays latched: bus falls (MSD pulled), check switched off, coils commanded */
  run(1000, WELD_MODE_ON, false, true, 0.0f);
  CHECK(w.latched && !weld_close_allowed(&w, WELD_MODE_ON));
  run(10, WELD_MODE_OFF, false, true, 0.0f);
  CHECK(w.latched && !weld_close_allowed(&w, WELD_MODE_OFF));
  CHECK(w.state == WELD_ST_WELDED);
  CHECK(latches == 1);                                   /* one edge only */
  weld_init(&w);                                         /* power cycle */
  CHECK(!w.latched);
}

/* Weld present at power-up (e.g. welded on the last drive): coils never on. */
static void test_weld_at_boot(void) {
  reset();
  run(WELD_BLEED_TICKS, WELD_MODE_ON, false, true, 430.0f);
  CHECK(w.latched && latches == 1);
}

/* Bus rises again after it had bled (e.g. intermittent weld): needs 0.5 s
   continuous above threshold, then latches. */
static void test_late_rise_debounced(void) {
  reset();
  run(1500, WELD_MODE_ON, false, true, 0.0f);
  CHECK(w.state == WELD_ST_OK);
  run(WELD_CONFIRM_TICKS - 1, WELD_MODE_ON, false, true, 300.0f);
  CHECK(!w.latched);
  run(1, WELD_MODE_ON, false, true, 0.0f);               /* one low sample resets */
  run(WELD_CONFIRM_TICKS - 1, WELD_MODE_ON, false, true, 300.0f);
  CHECK(!w.latched);
  run(1, WELD_MODE_ON, false, true, 300.0f);
  CHECK(w.latched);
}

/* Threshold edge: 59.9 V never latches, 60 V does. */
static void test_threshold(void) {
  reset();
  run(3000, WELD_MODE_ON, false, true, 59.9f);
  CHECK(!w.latched && w.state == WELD_ST_OK);
  reset();
  run(WELD_BLEED_TICKS, WELD_MODE_ON, false, true, WELD_UDC_V);
  CHECK(w.latched);
}

/* No fresh voltage: never latches. ON allows closing, STRICT blocks it.
   A stale high reading must not latch either. NaN never counts as high. */
static void test_no_sense(void) {
  reset();
  run(3000, WELD_MODE_ON, false, false, 400.0f);
  CHECK(!w.latched && w.state == WELD_ST_NOSENSE);
  CHECK(weld_close_allowed(&w, WELD_MODE_ON));
  CHECK(!weld_close_allowed(&w, WELD_MODE_STRICT));
  run(3000, WELD_MODE_ON, false, true, NAN);
  CHECK(!w.latched && w.state == WELD_ST_OK);
  /* sense comes back high long after the coils opened: still needs 0.5 s */
  reset();
  run(2000, WELD_MODE_ON, false, false, 0.0f);
  run(WELD_CONFIRM_TICKS - 1, WELD_MODE_ON, false, true, 400.0f);
  CHECK(!w.latched && !weld_close_allowed(&w, WELD_MODE_ON));
  run(1, WELD_MODE_ON, false, true, 400.0f);
  CHECK(w.latched);
}

/* Check switched off: never latches, never blocks. Turning it on later uses
   the true off time, so a weld present the whole time latches at once. */
static void test_mode_off(void) {
  reset();
  run(3000, WELD_MODE_OFF, false, true, 400.0f);
  CHECK(!w.latched && w.state == WELD_ST_OFF);
  CHECK(weld_close_allowed(&w, WELD_MODE_OFF));
  run(1, WELD_MODE_ON, false, true, 400.0f);
  CHECK(w.latched);
}

/* Coils commanded on (stock 3 s shutdown wait, precharge, run): no check, and
   any closing in progress resets the bleed window. */
static void test_closed_resets_window(void) {
  reset();
  run(900, WELD_MODE_ON, false, true, 400.0f);
  run(1, WELD_MODE_ON, true, true, 400.0f);
  CHECK(w.state == WELD_ST_CLOSED && w.off_ticks == 0);
  CHECK(weld_close_allowed(&w, WELD_MODE_STRICT));
  run(900, WELD_MODE_ON, false, true, 400.0f);
  CHECK(!w.latched);
}

int main(void) {
  test_normal_shutdown();
  test_weld_latches();
  test_weld_at_boot();
  test_late_rise_debounced();
  test_threshold();
  test_no_sense();
  test_mode_off();
  test_closed_resets_window();
  printf("%d checks, %d failed\n", checks, fails);
  return fails ? EXIT_FAILURE : EXIT_SUCCESS;
}
