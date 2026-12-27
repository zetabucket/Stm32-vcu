/*
 * RX-7 FD EV: Grayhill J1939 keypads on CAN3. See include/rx7/rx7_keypads.h.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/rx7_keypads.h"

#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/f1/nvic.h>

#include "CANSPI.h"
#include "MCP2515.h"
#include "params.h"

namespace Rx7Keypads {

namespace {

struct Frame {
  uint32_t id;
  uint8_t dlc;
  uint8_t d[8];
};

// Single producer (CAN3 interrupt), single consumer (10 ms task).
const uint8_t RING = 32;  // 2 keypads x 2 frames per 50 ms leaves lots of room
Frame ring[RING];
volatile uint8_t head = 0, tail = 0;
volatile uint16_t overflows = 0;
// CAN3 diagnostics, shown as spot values
volatile uint32_t rxCount = 0;
volatile uint32_t lastRxId = 0;
uint32_t txCount = 0, txFail = 0;

gh_keypad_t kp[2];
CanHardware *body = nullptr;
uint32_t nowMs = 0;
bool active = false;
uint8_t bodyCounter = 0;
uint16_t lastBodyKeys = 0xFFFF;

bool Enabled() {
  return Param::GetInt(Param::KpEnable) == 1 && Param::GetInt(Param::CAN3Speed) == 3;
}

void Can3Send(uint32_t id, const uint8_t d[8], bool extended = true) {
  uCAN_MSG m;
  m.frame.idType = extended ? dEXTENDED_CAN_MSG_ID_2_0B : dSTANDARD_CAN_MSG_ID_2_0B;
  m.frame.id = id;
  m.frame.dlc = 8;
  m.frame.data0 = d[0]; m.frame.data1 = d[1]; m.frame.data2 = d[2]; m.frame.data3 = d[3];
  m.frame.data4 = d[4]; m.frame.data5 = d[5]; m.frame.data6 = d[6]; m.frame.data7 = d[7];
  // The CAN3 interrupt also talks to the MCP25625 over SPI: keep it out
  // while we load a transmit buffer. A frame that arrives meanwhile leaves
  // the EXTI line pending and is read as soon as the interrupt is enabled.
  nvic_disable_irq(NVIC_EXTI15_10_IRQ);
  if (CANSPI_Transmit(&m))
    txCount++;
  else
    txFail++;  // all three transmit buffers still busy
  nvic_enable_irq(NVIC_EXTI15_10_IRQ);
}

void SendLeds(gh_keypad_t *k, int which) {
  uint32_t id;
  uint8_t d[8];
  gh_build_leds(k, which, VCU_SA, &id, d);
  Can3Send(id, d);
}

void SendBrightness(gh_keypad_t *k) {
  uint32_t id;
  uint8_t d[8];
  gh_build_brightness(k, VCU_SA, &id, d);
  Can3Send(id, d);
}

// Until the vehicle logic owns the LEDs: centre LED on while a key is
// accepted as pressed, so the bench can see what the VCU sees.
void FeedbackLeds(gh_keypad_t *k) {
  uint16_t v = gh_valid(k);
  for (int i = 0; i < GH_NUM_KEYS; i++)
    gh_set_led(k, i, GH_LED_OFF, (v >> i) & 1 ? GH_LED_ON : GH_LED_OFF, GH_LED_OFF);
}

// Dimmer (KpDimmer = 1): keypad 2 keys 1-8 each step a level 0-5 on every
// accepted press, wrapping back to 0. Key n's level sets the PWM duty of
// dingoPDM output n (level x 20 %) through frame 0x2E5 on CAN3 (byte n-1 =
// duty %), and
// the key's three LEDs show the level:
//   0 off | 1 one solid | 2 one blinking | 3 two solid | 4 two blinking | 5 all
// Levels start at 0 at power-up and hold if the keypad drops out. If the VCU
// stops sending 0x2E5, the dingoPDM's CAN input timeout turns the outputs off.
const int DIM_KEYS = 8;  // dingoPDM V7 has 8 outputs
const uint8_t DIM_LEVELS = 6;
uint8_t dimLevel[DIM_KEYS];
uint8_t lastSentDuty[DIM_KEYS];

bool DimmerOn() { return Param::GetInt(Param::KpDimmer) == 1; }

void DimmerLeds(gh_keypad_t *k, int key, uint8_t level) {
  const uint8_t B = GH_LED_BLINK, O = GH_LED_ON, X = GH_LED_OFF;
  switch (level) {
  case 1: gh_set_led(k, key, O, X, X); break;
  case 2: gh_set_led(k, key, B, X, X); break;
  case 3: gh_set_led(k, key, O, O, X); break;
  case 4: gh_set_led(k, key, B, B, X); break;
  case 5: gh_set_led(k, key, O, O, O); break;
  default: gh_set_led(k, key, X, X, X); break;
  }
}

void SendDimmer() {
  uint8_t d[8];
  for (int i = 0; i < DIM_KEYS; i++) {
    d[i] = dimLevel[i] * 20;  // PWM duty for output i+1, %
    lastSentDuty[i] = d[i];
  }
  Can3Send(DIMMER_FRAME_ID, d, false);
}

void UpdateDimmer() {
  gh_keypad_t *k = &kp[1];
  for (int i = 0; i < DIM_KEYS; i++) {
    if (gh_take_action(k, i, 0, nowMs))
      dimLevel[i] = (uint8_t)((dimLevel[i] + 1) % DIM_LEVELS);
    DimmerLeds(k, i, dimLevel[i]);
  }
  static const Param::PARAM_NUM dutyVal[DIM_KEYS] = {
      Param::PdmDuty1, Param::PdmDuty2, Param::PdmDuty3, Param::PdmDuty4,
      Param::PdmDuty5, Param::PdmDuty6, Param::PdmDuty7, Param::PdmDuty8};
  for (int i = 0; i < DIM_KEYS; i++)
    Param::SetInt(dutyVal[i], dimLevel[i] * 20);
}

bool DimmerChanged() {
  for (int i = 0; i < DIM_KEYS; i++)
    if (lastSentDuty[i] != dimLevel[i] * 20)
      return true;
  return false;
}

// Fault clear: keypad 1 key 12, held alone for 5 s, asks the fault manager
// to attempt a clear. Handshake through two spot values that the fault
// manager owns (rx7_faults, IDs 2320/2321), looked up by ID so this file
// builds with or without it:
//   FltClrReq   (we write)  0 idle, 1 requested - held at 1 until answered
//   FltClrState (they write) 0 Idle, 1 InProgress, 2 Cleared, 3 Refused
// Key 12 LEDs: all three blink while waiting; then 2 s of all three solid
// (cleared) or left + right solid (refused). No answer within 10 s, or no
// fault manager in this build, counts as refused. This only asks: the fault
// manager decides, and it never closes a contactor or starts anything.
const int FC_KEY = 11;            // key 12, 0-based
const uint32_t FC_HOLD_MS = 5000;
const uint32_t FC_TIMEOUT_MS = 10000;
const uint32_t FC_SHOW_MS = 2000;
const uint32_t FLT_CLR_REQ_ID = 2320;
const uint32_t FLT_CLR_STATE_ID = 2321;
enum FcState { FC_IDLE, FC_WAIT, FC_SHOW_OK, FC_SHOW_REFUSED };
FcState fcState = FC_IDLE;
uint32_t fcSince = 0;
Param::PARAM_NUM fcReq = Param::PARAM_INVALID;
Param::PARAM_NUM fcAns = Param::PARAM_INVALID;

void FcEnter(FcState st) {
  fcState = st;
  fcSince = nowMs;
  if (st != FC_WAIT && fcReq != Param::PARAM_INVALID)
    Param::SetInt(fcReq, 0);
}

void UpdateFaultClear() {
  gh_keypad_t *k = &kp[0];
  uint32_t age = nowMs - fcSince;
  switch (fcState) {
  case FC_IDLE:
    if (gh_take_action(k, FC_KEY, FC_HOLD_MS, nowMs)) {
      if (fcReq == Param::PARAM_INVALID || fcAns == Param::PARAM_INVALID) {
        FcEnter(FC_SHOW_REFUSED);  // no fault manager in this build
      } else {
        Param::SetInt(fcReq, 1);
        FcEnter(FC_WAIT);
      }
    }
    break;
  case FC_WAIT: {
    int ans = Param::GetInt(fcAns);
    if (ans == 2)
      FcEnter(FC_SHOW_OK);
    else if (ans == 3 || age > FC_TIMEOUT_MS)
      FcEnter(FC_SHOW_REFUSED);
    break;
  }
  case FC_SHOW_OK:
  case FC_SHOW_REFUSED:
    if (age > FC_SHOW_MS)
      FcEnter(FC_IDLE);
    break;
  }

  const uint8_t B = GH_LED_BLINK, O = GH_LED_ON, X = GH_LED_OFF;
  switch (fcState) {
  case FC_WAIT: gh_set_led(k, FC_KEY, B, B, B); break;
  case FC_SHOW_OK: gh_set_led(k, FC_KEY, O, O, O); break;
  case FC_SHOW_REFUSED: gh_set_led(k, FC_KEY, O, X, O); break;
  default: break;  // normal pressed feedback
  }
}

void SendBody(uint16_t keys) {
  uint8_t d[8] = {0};
  const gh_keypad_t *k = &kp[1];
  d[0] = keys & 0xFF;
  d[1] = (keys >> 8) & 0x0F;
  d[2] = (k->link & 0x03) | (((k->stuck | k->err) != 0) ? 0x04 : 0);
  d[3] = bodyCounter++ & 0x0F;
  body->Send(BODY_FRAME_ID, d, 8);
}

// Read the MCP25625's mode and error registers (CAN3 interrupt masked,
// since it shares the SPI link) and publish them with the counters.
void PublishCan3Diag() {
  nvic_disable_irq(NVIC_EXTI15_10_IRQ);
  uint8_t mode = MCP2515_Read_Byte(MCP2515_CANSTAT) >> 5;  // 0 normal, 4 config
  uint8_t eflg = MCP2515_Read_Byte(MCP2515_EFLG);
  uint8_t tec = MCP2515_Read_Byte(MCP2515_TEC);
  uint8_t rec = MCP2515_Read_Byte(MCP2515_REC);
  nvic_enable_irq(NVIC_EXTI15_10_IRQ);
  // Values are fixed point with a limited range: keep counters below 1 M
  // and split the 29-bit ID into PGN and source address.
  Param::SetInt(Param::Can3Rx, rxCount % 1000000);
  Param::SetInt(Param::Can3Tx, txCount % 1000000);
  Param::SetInt(Param::Can3TxFail, txFail % 1000000);
  Param::SetInt(Param::Can3Mode, mode);
  Param::SetInt(Param::Can3Eflg, eflg);
  Param::SetInt(Param::Can3Tec, tec);
  Param::SetInt(Param::Can3Rec, rec);
  Param::SetInt(Param::Can3LastPgn, (lastRxId >> 8) & 0x3FFFF);
  Param::SetInt(Param::Can3LastSa, lastRxId & 0xFF);
}

void Publish() {
  Param::SetInt(Param::Kp1Link, kp[0].link);
  Param::SetInt(Param::Kp1Keys, gh_valid(&kp[0]));
  Param::SetInt(Param::Kp1Bad, kp[0].stuck | kp[0].err);
  Param::SetInt(Param::Kp2Link, kp[1].link);
  Param::SetInt(Param::Kp2Keys, gh_valid(&kp[1]));
  Param::SetInt(Param::Kp2Bad, kp[1].stuck | kp[1].err);
}

}  // namespace

void Init(CanHardware *bodyCan) {
  gh_cfg_t c1 = {(uint8_t)Param::GetInt(Param::Kp1Addr),
                 (uint32_t)Param::GetInt(Param::Kp1NameId), KP1_TIMEOUT_MS};
  gh_cfg_t c2 = {(uint8_t)Param::GetInt(Param::Kp2Addr),
                 (uint32_t)Param::GetInt(Param::Kp2NameId), KP2_TIMEOUT_MS};
  body = bodyCan;
  gh_init(&kp[0], &c1);
  gh_init(&kp[1], &c2);
  head = tail = 0;
  fcReq = Param::NumFromId(FLT_CLR_REQ_ID);
  fcAns = Param::NumFromId(FLT_CLR_STATE_ID);
  FcEnter(FC_IDLE);
  for (int i = 0; i < DIM_KEYS; i++) {
    dimLevel[i] = 0;
    lastSentDuty[i] = 0xFF;
  }
  lastBodyKeys = 0xFFFF;
  active = Enabled();
  Publish();
}

void OnCan3Frame(uint32_t id, bool extended, const uint8_t data[8], uint8_t dlc) {
  rxCount++;
  lastRxId = id;
  if (!active || !extended)
    return;
  uint8_t next = (uint8_t)((head + 1) % RING);
  if (next == tail) {
    overflows++;
    return;
  }
  Frame &f = ring[head];
  f.id = id;
  f.dlc = dlc & 0x0F;
  for (int i = 0; i < 8; i++)
    f.d[i] = data[i];
  head = next;
}

void Task10Ms() {
  if (!active)
    return;
  nowMs += 10;

  while (tail != head) {
    const Frame &f = ring[tail];
    if (!gh_rx(&kp[0], f.id, f.d, f.dlc, nowMs))
      gh_rx(&kp[1], f.id, f.d, f.dlc, nowMs);
    tail = (uint8_t)((tail + 1) % RING);
  }
  gh_tick(&kp[0], nowMs);
  gh_tick(&kp[1], nowMs);
  FeedbackLeds(&kp[0]);
  FeedbackLeds(&kp[1]);
  if (DimmerOn())
    UpdateDimmer();  // overrides keypad 2 keys 1-8 LEDs
  UpdateFaultClear();  // keypad 1 key 12: 5 s hold asks for a fault clear

  // Spread CAN3 transmits so the MCP25625's three buffers never fill:
  // each keypad gets its two LED frames every 100 ms, brightness every 1 s.
  uint32_t slot = (nowMs / 10) % 100;
  switch (slot % 10) {
  case 0: SendLeds(&kp[0], 0); break;
  case 1: SendLeds(&kp[0], 1); break;
  case 5: SendLeds(&kp[1], 0); break;
  case 6: SendLeds(&kp[1], 1); break;
  case 3: if (slot == 3) SendBrightness(&kp[0]); break;
  case 8: if (slot == 8) SendBrightness(&kp[1]); break;
  default: break;
  }

  // Dimmer levels to the dingoPDM on CAN3: every 50 ms, at once on change.
  if (DimmerOn() && (slot % 5 == 4 || DimmerChanged()))
    SendDimmer();

  // Keypad 2 to the PDMs: every 50 ms, and at once when a key changes.
  uint16_t keys = gh_valid(&kp[1]);
  if (body && (slot % 5 == 2 || keys != lastBodyKeys)) {
    SendBody(keys);
    lastBodyKeys = keys;
  }

  Publish();
  if (slot % 10 == 9)
    PublishCan3Diag();
}

gh_keypad_t *Keypad(int n) { return &kp[n ? 1 : 0]; }

}  // namespace Rx7Keypads
