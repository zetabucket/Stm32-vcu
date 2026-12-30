/*
 * This file is part of the stm32-vcu project.
 *
 * MQB (VW Golf Mk7 and siblings) electric power steering rack
 * test-frame generator.
 *
 * Transmits the minimum set of "car is alive" frames that an MQB EPS rack
 * looks for so it gives speed-sensitive assist off its home car:
 *   0x3C0 Klemmen_Status_01 (KL15 / ignition)       100 ms, CRC + counter
 *   0x0FD ESP_21            (vehicle speed)           20 ms, CRC + counter
 *   0x0B2 ESP_19            (four wheel speeds)       10 ms, no CRC
 *   0x3BE Motor_14          (engine running bit)     100 ms, CRC + counter
 *   0x107 Motor_04          (engine rpm)             100 ms, no CRC
 *
 * Signal layouts and CRC constants are from commaai/opendbc vw_mqb.dbc and
 * opendbc/car/volkswagen/mqbcan.py (AUTOSAR CRC8 poly 0x2F + per-ID salt).
 *
 * BENCH TEST TOOL. The speed comes from a parameter, not from the car.
 * Steering is safety-critical: do not drive with MqbSpdSrc on a fixed value.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifndef MQBEPS_H
#define MQBEPS_H

#include <stdint.h>
#include "canhardware.h"

class MqbEps {
public:
  enum Frames {
    FRM_KLEMMEN = 1,  // 0x3C0
    FRM_ESP21 = 2,    // 0x0FD
    FRM_ESP19 = 4,    // 0x0B2
    FRM_MOTOR14 = 8,  // 0x3BE
    FRM_MOTOR04 = 16, // 0x107
  };

  // Call every 10 ms. kl15 = state of the hardwired ignition input.
  void Task10Ms(CanHardware *can, bool kl15);

  // Frame builders, public so they can be unit tested on a PC.
  static void BuildKlemmen(uint8_t d[4], uint8_t ctr, bool kl15);
  static void BuildEsp21(uint8_t d[8], uint8_t ctr, float kph);
  static void BuildEsp19(uint8_t d[8], float kph);
  static void BuildMotor14(uint8_t d[8], uint8_t ctr, bool running);
  static void BuildMotor04(uint8_t d[8], float rpm);
  static uint8_t Crc(const uint8_t *d, uint8_t len, uint8_t salt);
  static void SetBits(uint8_t *d, uint8_t start, uint8_t len, uint32_t val);

private:
  uint32_t tick = 0;
  uint8_t ctrKlemmen = 0, ctrEsp21 = 0, ctrMotor14 = 0;
  float speedNow = 0; // ramped speed actually sent, km/h
};

#endif
