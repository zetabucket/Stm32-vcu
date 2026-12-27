/* Host tests for src/rx7/fault_core.c. Build and run: make -C test/rx7 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rx7/contmon_core.h"
#include "rx7/fault_core.h"

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static fault_t f;
static fault_in_t in;
static fault_out_t out;

#define RED(id) (1u << (id))
#define AMB(id) (1u << ((id) - F_FIRST_AMBER))

/* A healthy car, parked, every check on at its default level */
static void healthy(void) {
  int i;
  memset(&in, 0, sizeof in);
  in.opmode = FO_OFF;
  in.hvil_assigned = true; in.hvil_ok = true;
  in.bms_used = true; in.bms_fresh = true;
  in.cell_vmin = 3.70f; in.cell_vmax = 3.72f; in.cell_tmin = 20.0f; in.cell_tmax = 22.0f;
  in.lim_vmin = 3.0f; in.lim_vmax = 4.15f; in.lim_tmin = 5.0f; in.lim_tmax = 50.0f;
  in.tmphs = 30.0f; in.tmphsmax = 85.0f; in.tmpm = 30.0f; in.tmpmmax = 150.0f;
  in.uaux = 13.8f; in.soc = 60.0f; in.iso_ohm = 0.0f;
  in.shunt_used = true; in.shunt_fresh = true;
  in.cont_check_on = true; in.cont_stat = CM_ST_OK;
  in.kp_enabled = true; in.kp_lost = false;
  in.inv_used = false; in.inv_fresh = false;
  for (i = 0; i < F_COUNT; i++)
    in.level[i] = (fault_actions((fault_id_t)i) != FA_NONE) ? FL_ACT : FL_WARN;
  fault_init(&f);
}

static void run(int n) { while (n--) fault_step(&f, &in, &out); }

static void test_healthy_quiet(void) {
  healthy();
  run(100);
  CHECK(out.red == 0 && out.amber == 0);
  CHECK(!out.block_start && !out.block_charge);
  CHECK(out.red_en == 0x3FFFu && out.amber_en == 0x3FFu);
  in.opmode = FO_RUN;
  run(100);
  CHECK(out.red == 0 && out.amber == 0);
}

/* Debounce, action and 2 s hold, on cell high (5 ticks, NOCHARGE) */
static void test_debounce_hold_action(void) {
  healthy();
  in.cell_vmax = 4.20f;
  run(4);
  CHECK(!(out.red & RED(F_CELLHIGH)));
  run(1);
  CHECK(out.red & RED(F_CELLHIGH));
  CHECK(out.block_charge && !out.block_start);
  in.cell_vmax = 4.10f;
  run(FAULT_HOLD_TICKS);
  CHECK(out.red & RED(F_CELLHIGH));       /* still held */
  run(1);
  CHECK(!(out.red & RED(F_CELLHIGH)));
  CHECK(!out.block_charge);
}

/* Level Warn: bit, no action. Level Off: no bit, no enable bit. */
static void test_levels(void) {
  healthy();
  in.level[F_BATTHOT] = FL_WARN;
  in.cell_tmax = 60.0f;
  run(10);
  CHECK(out.red & RED(F_BATTHOT));
  CHECK(!out.block_start && !out.block_charge);
  in.level[F_BATTHOT] = FL_OFF;
  run(1);
  CHECK(!(out.red & RED(F_BATTHOT)));
  CHECK(!(out.red_en & RED(F_BATTHOT)));
  /* HOTDERATE (amber) is still on: battery within 5 C of its max */
  CHECK(out.amber & AMB(F_HOTDERATE));
}

/* BMS stale: BMSLOST red with both actions; cell checks don't run on stale data */
static void test_bms_lost(void) {
  healthy();
  in.bms_fresh = false;
  in.cell_vmax = 9.9f;                     /* garbage must not raise CELLHIGH */
  run(1);
  CHECK(out.red & RED(F_BMSLOST));
  CHECK(!(out.red & RED(F_CELLHIGH)));
  CHECK(out.block_start && out.block_charge);
  in.bms_used = false;                     /* no BMS configured: no check */
  run(FAULT_HOLD_TICKS + 1);
  CHECK(!(out.red & RED(F_BMSLOST)));
}

/* Battery cold: amber that blocks charging, not driving */
static void test_batt_cold(void) {
  healthy();
  in.cell_tmin = -2.0f;
  run(5);
  CHECK(out.amber & AMB(F_BATTCOLD));
  CHECK(out.block_charge && !out.block_start);
  CHECK(out.red == 0);
}

/* 12 V: only judged with HV on; amber at 12.6 V after 5 s, red at 11.0 V after 2 s */
static void test_lv(void) {
  healthy();
  in.uaux = 10.5f;
  run(100);
  CHECK(out.red == 0 && out.amber == 0);   /* HV off: DC-DC isn't expected to run */
  in.opmode = FO_RUN;
  run(19);
  CHECK(!(out.red & RED(F_LVFAIL)));
  run(1);
  CHECK(out.red & RED(F_LVFAIL));
  CHECK(out.block_start);
  run(30);
  CHECK(out.amber & AMB(F_LVLOW));
}

/* Isolation: 0 = no reading; < 500 k amber; < 200 k red (both bits set) */
static void test_isolation(void) {
  healthy();
  run(20);
  CHECK(out.red == 0 && out.amber == 0);
  in.iso_ohm = 400000.0f;
  run(10);
  CHECK((out.amber & AMB(F_ISOLOW)) && !(out.red & RED(F_ISOFAULT)));
  in.iso_ohm = 150000.0f;
  run(10);
  CHECK((out.amber & AMB(F_ISOLOW)) && (out.red & RED(F_ISOFAULT)));
  CHECK(out.block_start && out.block_charge);
}

/* SOC: needs a valid source; low amber, critical red without action */
static void test_soc(void) {
  healthy();
  in.soc = 3.0f;
  run(50);
  CHECK((out.amber & AMB(F_SOCLOW)) && (out.red & RED(F_SOCCRIT)));
  CHECK(!out.block_start && !out.block_charge);
  healthy();
  in.soc = 0.0f; in.bms_used = false; in.shunt_used = false;
  run(100);
  CHECK(out.red == 0 && out.amber == 0);  /* no SOC source: no fault */
}

/* Weld and bus lost mirror contmon and never time out */
static void test_latched(void) {
  healthy();
  in.cont_stat = CM_ST_WELDED;
  run(1);
  CHECK(out.red & RED(F_CONTWELD));
  run(1000);
  CHECK(out.red & RED(F_CONTWELD));
  in.cont_check_on = false;                /* ContChk off: level Off, bit hidden */
  in.level[F_CONTWELD] = in.level[F_BUSLOST] = FL_OFF;
  run(1);
  CHECK(!(out.red & RED(F_CONTWELD)) && !(out.red_en & RED(F_CONTWELD)));
}

/* NaN inputs never raise a fault */
static void test_nan(void) {
  healthy();
  in.opmode = FO_RUN;
  in.cell_vmax = NAN; in.cell_vmin = NAN; in.cell_tmax = NAN; in.cell_tmin = NAN;
  in.tmphs = NAN; in.tmpm = NAN; in.uaux = NAN; in.soc = NAN; in.iso_ohm = NAN;
  run(100);
  CHECK(out.red == 0 && out.amber == 0);
}

/* Clear request: refused while driving; in PchFail it asks for the reset,
   drops the hold, re-checks 1 s, and reports Cleared; handshake back to Idle */
static void test_clear(void) {
  healthy();
  in.opmode = FO_RUN;
  in.clr_req = true;
  run(1);
  CHECK(out.clr == FC_REFUSED);
  run(5);
  CHECK(out.clr == FC_REFUSED);            /* stays until the request drops */
  in.clr_req = false;
  run(1);
  CHECK(out.clr == FC_IDLE);

  healthy();
  in.opmode = FO_PCHFAIL;
  run(5);
  CHECK(out.red & RED(F_PRECHARGE));
  in.clr_req = true;
  run(1);
  CHECK(out.clr == FC_INPROGRESS && out.reset_pchfail);
  in.opmode = FO_OFF;                      /* the wrapper moved it to Off */
  run(1);
  CHECK(!out.reset_pchfail);
  CHECK(!(out.red & RED(F_PRECHARGE)));    /* hold dropped by the clear */
  run(FAULT_CLEAR_TICKS);
  CHECK(out.clr == FC_CLEARED);
  in.clr_req = false;
  run(1);
  CHECK(out.clr == FC_IDLE);
}

/* Clear refused while a red condition persists, and with a latched weld */
static void test_clear_refused(void) {
  healthy();
  in.cell_tmax = 60.0f;
  run(10);
  in.clr_req = true;
  run(FAULT_CLEAR_TICKS + 2);
  CHECK(out.clr == FC_REFUSED);
  CHECK(out.red & RED(F_BATTHOT));

  healthy();
  in.cont_stat = CM_ST_BUSLOST;
  run(1);
  in.clr_req = true;
  run(FAULT_CLEAR_TICKS + 2);
  CHECK(out.clr == FC_REFUSED);            /* power cycle only */
  CHECK(out.red & RED(F_BUSLOST));

  /* amber only: still Cleared */
  healthy();
  in.soc = 10.0f;
  run(50);
  in.clr_req = true;
  run(FAULT_CLEAR_TICKS + 2);
  CHECK(out.clr == FC_CLEARED);
  CHECK(out.amber & AMB(F_SOCLOW));
}

/* Table sanity: every red fits 14 bits, amber 10 bits, tiers fixed */
static void test_table(void) {
  CHECK(F_FIRST_AMBER == 14 && F_COUNT == 24);
  CHECK(fault_is_red(F_SOCCRIT) && !fault_is_red(F_BATTCOLD));
  CHECK(fault_actions(F_SOCCRIT) == FA_NONE);
  CHECK(fault_actions(F_BATTCOLD) == FA_NOCHARGE);
  CHECK(fault_debounce_ticks(F_CELLLOW) == 20);
}

int main(void) {
  test_healthy_quiet();
  test_debounce_hold_action();
  test_levels();
  test_bms_lost();
  test_batt_cold();
  test_lv();
  test_isolation();
  test_soc();
  test_latched();
  test_nan();
  test_clear();
  test_clear_refused();
  test_table();
  printf("%d checks, %d failed\n", checks, fails);
  return fails ? EXIT_FAILURE : EXIT_SUCCESS;
}
