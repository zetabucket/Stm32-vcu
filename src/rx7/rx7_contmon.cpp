/*
 * RX-7 FD EV: contactor watchdog, ZombieVerter wrapper. See rx7_contmon.h.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/rx7_contmon.h"

#include "digio.h"
#include "errormessage.h"
#include "iomatrix.h"
#include "params.h"
#include "rx7/contmon_core.h"

namespace Rx7ContMon {

static cm_t cm;
static bool initDone = false;
// Set by the CAN receive interrupt, consumed by the 10 ms task.
static volatile bool udcFrameSeen = false;
static volatile bool idcFrameSeen = false;
static uint32_t udcAgeTicks = CM_SENSE_TIMEOUT_TICKS;  // start as stale
static uint32_t idcAgeTicks = CM_SENSE_TIMEOUT_TICKS;

static bool IsaShunt() {
  int shunt = Param::GetInt(Param::ShuntType);
  return shunt == 1 || shunt == 4;
}

void OnCanFrame(uint32_t id) {
  if (!IsaShunt())
    return;
  if (id == ISA_UDC_ID)
    udcFrameSeen = true;
  else if (id == ISA_IDC_ID)
    idcFrameSeen = true;
}

static cm_mode_t Mode() {
  int m = Param::GetInt(Param::ContChk);
  if (m == CM_MODE_STRICT)
    return CM_MODE_STRICT;
  return m == CM_MODE_OFF ? CM_MODE_OFF : CM_MODE_ON;
}

static void Age(volatile bool &seen, uint32_t &age) {
  if (seen) {
    seen = false;
    age = 0;
  } else if (age < CM_SENSE_TIMEOUT_TICKS) {
    age++;
  }
}

void Task10Ms() {
  if (!initDone) {
    cm_init(&cm);
    initDone = true;
  }

  Age(udcFrameSeen, udcAgeTicks);
  Age(idcFrameSeen, idcAgeTicks);
  bool senseOk = IsaShunt() && udcAgeTicks < CM_SENSE_TIMEOUT_TICKS &&
                 idcAgeTicks < CM_SENSE_TIMEOUT_TICKS;

  // The negative contactor only counts when an output is assigned to it:
  // the unassigned "dummy" pin reads back garbage.
  DigIo *neg = IOMatrix::GetPinOut(IOMatrix::NEGCONTACTOR);
  bool negAssigned = neg != &DigIo::dummypin;
  bool negOn = negAssigned && neg->Get();
  bool mainOn = DigIo::dcsw_out.Get();
  bool anyOn = mainOn || DigIo::prec_out.Get() || negOn;
  bool mainClosed = mainOn && (negOn || !negAssigned);

  cm_step(&cm, Mode(), anyOn, mainClosed, senseOk, Param::GetFloat(Param::udc),
          Param::GetFloat(Param::idc));

  // Re-post every pass: harmless when already posted, and it comes back if
  // anything else calls UnpostAll() (Run and Charge do, every pass).
  if (cm.latched == CM_FAULT_WELDED)
    ErrorMessage::Post(ERR_CONTWELD);
  else if (cm.latched == CM_FAULT_BUSLOST)
    ErrorMessage::Post(ERR_BUSLOST);

  if (cm.latched != CM_FAULT_NONE)
    IOMatrix::GetPinOut(IOMatrix::WARNINDICATION)->Set();
  else
    IOMatrix::GetPinOut(IOMatrix::WARNINDICATION)->Clear();
  Param::SetInt(Param::ContStat, cm.state);
}

bool CloseAllowed() {
  if (!initDone)
    return false;  // no verdict before the first 10 ms pass
  return cm_close_allowed(&cm, Mode());
}

bool OpenRequired() { return initDone && cm_open_required(&cm); }

bool SenseOk() {
  return IsaShunt() && udcAgeTicks < CM_SENSE_TIMEOUT_TICKS &&
         idcAgeTicks < CM_SENSE_TIMEOUT_TICKS;
}

}
