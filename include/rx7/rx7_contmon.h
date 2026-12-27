/*
 * RX-7 FD EV: contactor watchdog, ZombieVerter wrapper. See contmon_core.h.
 *
 * SAFETY-CRITICAL (contactor coordination). Watches the coil outputs
 * (dcsw_out = main positive, prec_out = precharge, NegContactor if assigned)
 * against the bus voltage udc and current idc, and latches:
 *   CONTWELD  bus live 10 s after every coil was commanded off
 *   BUSLOST   bus dead with no current while main is closed (fuse/pyro open)
 * On either it posts the error, shows ContStat, drives WarnIndication, and
 * holds the VCU in Off until the power is cycled. BUSLOST also opens the
 * contactors at once (no current is flowing, so it is not opening under load).
 *
 * Sense: only the ISA/IVT shunt (ShuntType 1 or 4) keeps udc live while the
 * VCU is Off. Every other shunt type, or a shunt whose voltage (0x522) or
 * current (0x521) frame has stopped, reads as ContStat = NoSense.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef RX7_CONTMON_H
#define RX7_CONTMON_H

#include <stdint.h>

namespace Rx7ContMon {

const uint32_t ISA_IDC_ID = 0x521;  // ISA/IVT current message, read into idc
const uint32_t ISA_UDC_ID = 0x522;  // ISA/IVT U1 message, read into udc

// Called from the CAN receive callback for every frame.
void OnCanFrame(uint32_t id);

// Called from the 10 ms task, after udc and idc have been updated.
void Task10Ms();

// False while the bus may be live with every coil off, or after a fault.
bool CloseAllowed();

// True once BUSLOST has latched: go to Off and open the contactors now.
bool OpenRequired();

// True while fresh shunt voltage and current are arriving (ISA/IVT only).
bool SenseOk();

}

#endif
