/*
 * RX-7 FD EV: driver fault manager, ZombieVerter wrapper. See rx7_faults.h.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/rx7_faults.h"

#include <libopencm3/stm32/rtc.h>

#include "digio.h"
#include "iomatrix.h"
#include "params.h"
#include "rx7/fault_core.h"
#include "rx7/rx7_contmon.h"

namespace Rx7Faults {

static fault_t flt;
static fault_out_t out;
static bool initDone = false;
static volatile bool bmsFrameSeen = false;  // set by the CAN receive interrupt
static uint32_t bmsAgeTicks = 0xFFFF;       // 100 ms ticks since the last BMS frame
static volatile bool pchFailReset = false;
// After a clear leaves PchFail, hold off any start until the start input has
// been released, so a held start can't retry precharge by itself.
static bool waitStartRelease = false;

// Level parameter per fault id, in fault_id_t order. Weld and bus lost use
// ContChk (handled separately below).
static const Param::PARAM_NUM levelParam[F_COUNT] = {
    Param::ContChk,     Param::ContChk,    Param::FltPrechg, Param::FltOvervolt,
    Param::FltHvil,     Param::FltBmsLost, Param::FltCellHi, Param::FltCellLo,
    Param::FltBattHot,  Param::FltMotHot,  Param::FltInvHot, Param::FltLvFail,
    Param::FltIsoFault, Param::FltSocCrit, Param::FltBattCold, Param::FltImbal,
    Param::FltSocLow,   Param::FltHotDer,  Param::FltLvLow,  Param::FltShunt,
    Param::FltContSns,  Param::FltKeypad,  Param::FltInvCan, Param::FltIsoLow,
};

void OnCanFrame(uint32_t id) {
  if (id == SIMPBMS_CELL_ID && Param::GetInt(Param::BMS_Mode) == 1)
    bmsFrameSeen = true;
}

static bool BmsFresh() {
  if (bmsFrameSeen) {
    bmsFrameSeen = false;
    bmsAgeTicks = 0;
  } else if (bmsAgeTicks < 0xFFFF) {
    bmsAgeTicks++;
  }
  // Only the SimpBMS-format link (BMS_Mode 1, the Orion set up to send
  // 0x373) can be timed here. Other BMS modes keep their own timeouts.
  if (Param::GetInt(Param::BMS_Mode) != 1)
    return true;
  return bmsAgeTicks < (uint32_t)Param::GetInt(Param::BMS_Timeout) * 10u;
}

void Task100Ms(CanHardware *invCan) {
  if (!initDone) {
    fault_init(&flt);
    initDone = true;
  }

  fault_in_t in;
  in.opmode = Param::GetInt(Param::opmode);
  in.overvolt = Param::GetFloat(Param::udc) > Param::GetFloat(Param::udclim);

  DigIo *hvil = IOMatrix::GetPinIn(IOMatrix::HVIL);
  in.hvil_assigned = hvil != &DigIo::dummypin;
  in.hvil_ok = in.hvil_assigned && hvil->Get();

  in.bms_used = Param::GetInt(Param::BMS_Mode) != 0;
  in.bms_fresh = BmsFresh();
  in.cell_vmin = Param::GetFloat(Param::BMS_Vmin);
  in.cell_vmax = Param::GetFloat(Param::BMS_Vmax);
  in.cell_tmin = Param::GetFloat(Param::BMS_Tmin);
  in.cell_tmax = Param::GetFloat(Param::BMS_Tmax);
  in.lim_vmin = Param::GetFloat(Param::BMS_VminLimit);
  in.lim_vmax = Param::GetFloat(Param::BMS_VmaxLimit);
  in.lim_tmin = Param::GetFloat(Param::BMS_TminLimit);
  in.lim_tmax = Param::GetFloat(Param::BMS_TmaxLimit);

  in.tmphs = Param::GetFloat(Param::tmphs);
  in.tmphsmax = Param::GetFloat(Param::tmphsmax);
  in.tmpm = Param::GetFloat(Param::tmpm);
  in.tmpmmax = Param::GetFloat(Param::tmpmmax);
  in.uaux = Param::GetFloat(Param::uaux);
  in.soc = Param::GetFloat(Param::SOC);
  in.iso_ohm = Param::GetFloat(Param::BMS_Isolation);

  int shunt = Param::GetInt(Param::ShuntType);
  in.shunt_used = shunt == 1 || shunt == 4;
  in.shunt_fresh = Rx7ContMon::SenseOk();
  in.cont_check_on = Param::GetInt(Param::ContChk) != 0;
  in.cont_stat = Param::GetInt(Param::ContStat);

  in.kp_enabled = Param::GetInt(Param::KpEnable) != 0;
  in.kp_lost = Param::GetInt(Param::Kp1Link) >= 2 || Param::GetInt(Param::Kp2Link) >= 2;

  in.inv_used = Param::GetInt(Param::Inverter) != 0;
  in.inv_fresh = invCan != 0 && (rtc_get_counter_val() - invCan->GetLastRxTimestamp()) < 2;

  for (int i = 0; i < F_COUNT; i++) {
    int lvl = Param::GetInt(levelParam[i]);
    // Weld and bus lost: ContChk 1 (On) and 2 (Strict) both mean the check acts.
    in.level[i] = (uint8_t)(lvl <= 0 ? FL_OFF : (lvl >= 2 ? FL_ACT : FL_WARN));
  }
  in.level[F_CONTWELD] = in.level[F_BUSLOST] = in.cont_check_on ? FL_ACT : FL_OFF;
  in.clr_req = Param::GetInt(Param::FltClrReq) != 0;

  fault_step(&flt, &in, &out);
  if (out.reset_pchfail) {
    pchFailReset = true;
    waitStartRelease = true;
  }
  if (Param::GetInt(Param::din_start) == 0)
    waitStartRelease = false;

  Param::SetInt(Param::FltRed, out.red);
  Param::SetInt(Param::FltAmber, out.amber);
  Param::SetInt(Param::FltRedEn, out.red_en);
  Param::SetInt(Param::FltAmbEn, out.amber_en);
  Param::SetInt(Param::FltClrState, out.clr);
}

// No verdict before the first pass: hold off rather than allow.
bool BlockStart() { return !initDone || out.block_start || waitStartRelease; }
bool BlockCharge() { return !initDone || out.block_charge; }

bool TakePchFailReset() {
  if (!pchFailReset)
    return false;
  pchFailReset = false;
  return true;
}

}
