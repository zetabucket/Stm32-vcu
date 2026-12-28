/*
 * RX-7 FD EV: driver fault manager, ZombieVerter wrapper. See fault_core.h.
 *
 * SAFETY-CRITICAL (BMS limits, contactor coordination, precharge). Gathers
 * the inputs every 100 ms, publishes FltRed / FltAmber / FltRedEn / FltAmbEn
 * and FltClrState, and gives the mode state machine three answers:
 *   BlockStart()   refuse a new drive or preheat start
 *   BlockCharge()  refuse a new charge, end a charge in progress
 *   TakePchFailReset()  a clear request asked to leave PchFail (one shot)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef RX7_FAULTS_H
#define RX7_FAULTS_H

#include <stdint.h>

#include "canhardware.h"

namespace Rx7Faults {

const uint32_t SIMPBMS_CELL_ID = 0x373;  // SimpBMS-format cell min/max frame

// Called from the CAN receive callback for every frame.
void OnCanFrame(uint32_t id);

// Called from the 100 ms task. invCan = the inverter's CAN interface.
void Task100Ms(CanHardware *invCan);

bool BlockStart();
bool BlockCharge();
bool TakePchFailReset();

}

#endif
