/*
 * This file is part of the stm32-vcu project.
 *
 * MQB EPS rack test-frame generator. See include/MqbEps.h.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#include "rx7/MqbEps.h"
#ifndef MQBEPS_HOST_TEST
#include "params.h"
#endif

// AUTOSAR CRC8 "8H2F" (poly 0x2F, init 0xFF, xorout 0xFF) as VW uses it:
// run over bytes 1..len-1 (byte 0 holds the CRC), then one extra round with
// a per-message salt. Matches opendbc volkswagen_mqb_meb_checksum().
static uint8_t crcStep(uint8_t crc) {
  for (int b = 0; b < 8; b++)
    crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x2F) : (uint8_t)(crc << 1);
  return crc;
}

uint8_t MqbEps::Crc(const uint8_t *d, uint8_t len, uint8_t salt) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 1; i < len; i++)
    crc = crcStep(crc ^ d[i]);
  crc = crcStep(crc ^ salt);
  return crc ^ 0xFF;
}

// Intel (little endian) bit field, DBC "start|len@1+" convention.
void MqbEps::SetBits(uint8_t *d, uint8_t start, uint8_t len, uint32_t val) {
  for (uint8_t i = 0; i < len; i++) {
    uint8_t bit = start + i;
    if (val & (1u << i))
      d[bit / 8] |= (uint8_t)(1u << (bit % 8));
    else
      d[bit / 8] &= (uint8_t)~(1u << (bit % 8));
  }
}

static const uint8_t SALT_KLEMMEN = 0xC3; // 0x3C0, same for every counter
static const uint8_t SALT_ESP21[16] = {0xB4, 0xEF, 0xF8, 0x49, 0x1E, 0xE5,
                                       0xC2, 0xC0, 0x97, 0x19, 0x3C, 0xC9,
                                       0xF1, 0x98, 0xD6, 0x61};
static const uint8_t SALT_MOTOR14[16] = {0x1F, 0x28, 0xC6, 0x85, 0xE6, 0xF8,
                                         0xB0, 0x19, 0x5B, 0x64, 0x35, 0x21,
                                         0xE4, 0xF7, 0x9C, 0x24};

static uint32_t clampRaw(float v, uint32_t max) {
  if (v < 0)
    return 0;
  if (v > (float)max)
    return max;
  return (uint32_t)(v + 0.5f);
}

void MqbEps::BuildKlemmen(uint8_t d[4], uint8_t ctr, bool kl15) {
  for (int i = 0; i < 4; i++)
    d[i] = 0;
  SetBits(d, 8, 4, ctr & 0xF); // COUNTER
  SetBits(d, 16, 1, kl15);     // ZAS_Kl_S (key inserted)
  SetBits(d, 17, 1, kl15);     // ZAS_Kl_15 (ignition on)
  d[0] = Crc(d, 4, SALT_KLEMMEN);
}

void MqbEps::BuildEsp21(uint8_t d[8], uint8_t ctr, float kph) {
  for (int i = 0; i < 8; i++)
    d[i] = 0;
  SetBits(d, 8, 4, ctr & 0xF);                      // COUNTER
  SetBits(d, 12, 10, 509);                          // BR_Eingriffsmoment = 0 Nm (offset -509)
  SetBits(d, 32, 16, clampRaw(kph / 0.01f, 65532)); // ESP_v_Signal, 0.01 km/h
  // ESP_QBit_v_Signal (bit 55) left 0 = speed valid
  d[0] = Crc(d, 8, SALT_ESP21[ctr & 0xF]);
}

void MqbEps::BuildEsp19(uint8_t d[8], float kph) {
  uint32_t raw = clampRaw(kph / 0.0075f, 65532); // 0.0075 km/h per bit
  for (int i = 0; i < 8; i++)
    d[i] = 0;
  SetBits(d, 0, 16, raw);  // HL
  SetBits(d, 16, 16, raw); // HR
  SetBits(d, 32, 16, raw); // VL
  SetBits(d, 48, 16, raw); // VR
}

void MqbEps::BuildMotor14(uint8_t d[8], uint8_t ctr, bool running) {
  for (int i = 0; i < 8; i++)
    d[i] = 0;
  SetBits(d, 8, 4, ctr & 0xF); // COUNTER
  SetBits(d, 39, 1, running);  // MO_Motor_laeuft
  d[0] = Crc(d, 8, SALT_MOTOR14[ctr & 0xF]);
}

void MqbEps::BuildMotor04(uint8_t d[8], float rpm) {
  for (int i = 0; i < 8; i++)
    d[i] = 0;
  SetBits(d, 24, 12, clampRaw(rpm / 3.0f, 4094)); // MO_Anzeigedrehz, 3 rpm/bit
}

#ifndef MQBEPS_HOST_TEST
void MqbEps::Task10Ms(CanHardware *can, bool kl15) {
  if (!Param::GetBool(Param::MqbEpsTx) || can == 0) {
    speedNow = 0;
    Param::SetFloat(Param::MqbSpdOut, 0);
    return;
  }

  int frames = Param::GetInt(Param::MqbFrames);
  float target = Param::GetFloat(Param::MqbEpsSpd);
  float step = Param::GetFloat(Param::MqbSpdRamp) / 100.0f; // per 10 ms
  // Ignition off means the car is parked: drive the reported speed to zero.
  if (!kl15)
    target = 0;
  if (speedNow < target)
    speedNow = (speedNow + step > target) ? target : speedNow + step;
  else if (speedNow > target)
    speedNow = (speedNow - step < target) ? target : speedNow - step;

  bool running = kl15;
  float rpm = running ? Param::GetFloat(Param::MqbEngRpm) : 0;
  uint8_t d[8];

  if (frames & FRM_ESP19) { // 10 ms
    BuildEsp19(d, speedNow);
    can->Send(0x0B2, d, 8);
  }
  if ((tick % 2) == 0 && (frames & FRM_ESP21)) { // 20 ms
    BuildEsp21(d, ctrEsp21, speedNow);
    can->Send(0x0FD, d, 8);
    ctrEsp21 = (ctrEsp21 + 1) & 0xF;
  }
  // Stagger the 100 ms frames across different 10 ms slots so they never
  // all land in the CAN mailboxes in the same tick.
  if ((tick % 10) == 1 && (frames & FRM_KLEMMEN)) {
    BuildKlemmen(d, ctrKlemmen, kl15);
    can->Send(0x3C0, d, 4);
    ctrKlemmen = (ctrKlemmen + 1) & 0xF;
  }
  if ((tick % 10) == 3 && (frames & FRM_MOTOR14)) {
    BuildMotor14(d, ctrMotor14, running);
    can->Send(0x3BE, d, 8);
    ctrMotor14 = (ctrMotor14 + 1) & 0xF;
  }
  if ((tick % 10) == 5 && (frames & FRM_MOTOR04)) {
    BuildMotor04(d, rpm);
    can->Send(0x107, d, 8);
  }

  tick++;
  Param::SetFloat(Param::MqbSpdOut, speedNow);
}
#endif
