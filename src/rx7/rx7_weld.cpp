/*
 * RX-7 FD EV: contactor weld watchdog, ZombieVerter wrapper. See rx7_weld.h.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/rx7_weld.h"

#include "digio.h"
#include "errormessage.h"
#include "iomatrix.h"
#include "params.h"
#include "rx7/weld_core.h"

namespace Rx7Weld {

static weld_t weld;
static bool initDone = false;
static volatile bool udcFrameSeen = false;  // set by the CAN receive interrupt
static uint32_t udcAgeTicks = WELD_SENSE_TIMEOUT_TICKS;  // start as stale

static bool IsaShunt() {
  int shunt = Param::GetInt(Param::ShuntType);
  return shunt == 1 || shunt == 4;
}

void OnCanFrame(uint32_t id) {
  if (id == ISA_UDC_ID && IsaShunt())
    udcFrameSeen = true;
}

static weld_mode_t Mode() {
  int m = Param::GetInt(Param::WeldChk);
  if (m == WELD_MODE_STRICT)
    return WELD_MODE_STRICT;
  return m == WELD_MODE_OFF ? WELD_MODE_OFF : WELD_MODE_ON;
}

// Any coil commanded on. The negative contactor only counts when an output
// is assigned to it: the unassigned "dummy" pin reads back garbage.
static bool AnyCoilCommanded() {
  DigIo *neg = IOMatrix::GetPinOut(IOMatrix::NEGCONTACTOR);
  bool negOn = (neg != &DigIo::dummypin) && neg->Get();
  return DigIo::dcsw_out.Get() || DigIo::prec_out.Get() || negOn;
}

void Task10Ms() {
  if (!initDone) {
    weld_init(&weld);
    initDone = true;
  }

  if (udcFrameSeen) {
    udcFrameSeen = false;
    udcAgeTicks = 0;
  } else if (udcAgeTicks < WELD_SENSE_TIMEOUT_TICKS) {
    udcAgeTicks++;
  }
  bool senseOk = IsaShunt() && udcAgeTicks < WELD_SENSE_TIMEOUT_TICKS;

  weld_mode_t mode = Mode();
  weld_step(&weld, mode, AnyCoilCommanded(), senseOk, Param::GetFloat(Param::udc));

  if (weld.latched) {
    // Re-post every pass: harmless when already posted, and it comes back
    // if anything else ever calls UnpostAll().
    ErrorMessage::Post(ERR_CONTWELD);
    IOMatrix::GetPinOut(IOMatrix::WARNINDICATION)->Set();
  } else {
    IOMatrix::GetPinOut(IOMatrix::WARNINDICATION)->Clear();
  }
  Param::SetInt(Param::WeldStat, weld.state);
}

bool CloseAllowed() {
  if (!initDone)
    return false;  // no verdict before the first 10 ms pass
  return weld_close_allowed(&weld, Mode());
}

}
