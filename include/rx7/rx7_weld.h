/*
 * RX-7 FD EV: contactor weld watchdog, ZombieVerter wrapper.
 *
 * SAFETY-CRITICAL (contactor coordination). Watches the three coil outputs
 * (dcsw_out = main positive, prec_out = precharge, NegContactor if assigned)
 * and the bus voltage udc. If the bus stays live after every coil has been
 * off for 10 s, it posts ERR_CONTWELD, sets WeldStat = Welded, drives the
 * WarnIndication output, and holds the VCU in Off (no precharge, drive,
 * charge or preheat) until the power is cycled. See weld_core.h.
 *
 * Bus voltage source: only the ISA/IVT shunt (ShuntType 1 or 4) keeps udc
 * live while the VCU is Off. Every other shunt type, or a shunt whose voltage
 * frame (0x522) has stopped, reads as WeldStat = NoSense.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef RX7_WELD_H
#define RX7_WELD_H

#include <stdint.h>

namespace Rx7Weld {

const uint32_t ISA_UDC_ID = 0x522;  // ISA/IVT U1 message, read into udc

// Called from the CAN receive callback for every frame.
void OnCanFrame(uint32_t id);

// Called from the 10 ms task, after udc has been updated.
void Task10Ms();

// False while the bus may be live with every coil off, or after a weld fault.
bool CloseAllowed();

}

#endif
