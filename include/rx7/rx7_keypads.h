/*
 * RX-7 FD EV: two Grayhill 3K012-4RC3AG J1939 keypads on CAN3 (250 kbit/s).
 *
 * Keypad 1 (drive and HV) and keypad 2 (body and comfort) are both owned by
 * the VCU. This module only reads, supervises and lights them:
 *   - key states and link health are published as Kp1* / Kp2* values
 *   - keypad 2's valid keys are forwarded to the PDMs on CAN1 (0x2E4)
 *   - LEDs show "key accepted as pressed" (centre LED) until the vehicle
 *     logic takes them over
 * It does NOT change gear, HV or contactor state. The RX-7 vehicle logic
 * will call gh_take_action() on Keypad(0) for that, behind its interlocks.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef RX7_KEYPADS_H
#define RX7_KEYPADS_H

#include <stdint.h>

#include "canhardware.h"
#include "rx7/gh_keypad.h"

namespace Rx7Keypads {

const uint8_t VCU_SA = 0x27;           // our J1939 source address on CAN3
const uint32_t BODY_FRAME_ID = 0x2E4;  // keypad 2 keys to the PDMs, CAN1
const uint32_t DIMMER_FRAME_ID = 0x2E5; // dimmer duties to the dingoPDM, CAN3
const uint16_t KP1_TIMEOUT_MS = 300;
const uint16_t KP2_TIMEOUT_MS = 500;

// Read the parameters and reset both keypads (power-up or parameter change).
void Init(CanHardware *bodyCan);

// Called from the CAN3 interrupt for every received frame.
void OnCan3Frame(uint32_t id, bool extended, const uint8_t data[8], uint8_t dlc);

// Called from the 10 ms task.
void Task10Ms();

// 0 = keypad 1 (drive and HV), 1 = keypad 2 (body)
gh_keypad_t *Keypad(int n);

}

#endif
