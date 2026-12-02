#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "opendbc/safety/can.h"
#include "opendbc/safety/helpers.h"

bool ignition_can = false;
uint32_t ignition_can_cnt = 0U;

void ignition_can_hook(const CANPacket_t *msg) {
  // GM exception
  if (msg_matches(msg, 0x1F1U, 0U, 8U)) {
    // SystemPowerMode (2=Run, 3=Crank Request)
    ignition_can = (msg->data[0] & 0x2U) != 0U;
    ignition_can_cnt = 0U;
  }

  // Rivian R1S/T GEN1 exception
  if (msg_matches(msg, 0x152U, 0U, 8U)) {
    // 0x152 overlaps with Subaru pre-global which has this bit as the high beam
    int counter = msg->data[1] & 0xFU;  // max is only 14

    static int prev_counter_rivian = -1;
    if ((counter == ((prev_counter_rivian + 1) % 15)) && (prev_counter_rivian != -1)) {
      // VDM_OutputSignals->VDM_EpasPowerMode
      ignition_can = ((msg->data[7] >> 4U) & 0x3U) == 1U;  // VDM_EpasPowerMode_Drive_On=1
      ignition_can_cnt = 0U;
    }
    prev_counter_rivian = counter;
  }

  // Tesla Model 3/Y exception
  if (msg_matches(msg, 0x221U, 0U, 8U)) {
    // 0x221 overlaps with Rivian which has random data on byte 0
    int counter = msg->data[6] >> 4;

    static int prev_counter_tesla = -1;
    if ((counter == ((prev_counter_tesla + 1) % 16)) && (prev_counter_tesla != -1)) {
      // VCFRONT_LVPowerState->VCFRONT_vehiclePowerState
      int power_state = (msg->data[0] >> 5U) & 0x3U;
      ignition_can = power_state == 0x3;  // VEHICLE_POWER_STATE_DRIVE=3
      ignition_can_cnt = 0U;
    }
    prev_counter_tesla = counter;
  }

  // Mazda exception
  if (msg_matches(msg, 0x9EU, 0U, 8U)) {
    ignition_can = (msg->data[0] >> 5) == 0x6U;
    ignition_can_cnt = 0U;
  }

  // Volkswagen MEB exception
  if (msg_matches(msg, 0x3C0U, 0U, 4U)) {
    int counter = msg->data[1] & 0xFU;

    static int prev_counter_vw_meb = -1;
    if ((counter == ((prev_counter_vw_meb + 1) % 16)) && (prev_counter_vw_meb != -1)) {
      // Klemmen_Status_01->ZAS_Kl_15
      ignition_can = ((msg->data[2] >> 1) & 1U) != 0U;
      ignition_can_cnt = 0U;
    }
    prev_counter_vw_meb = counter;
  }

  // BluePilot TRON test branch: CAN ignition from commaai/opendbc#4069 (e999885bb1, dropped upstream in 35dc5d5298),
  // gated by the "Use CAN Ignition Signal" toggle via ALT_EXP_BP_CAN_IGNITION.
  // Ford exception, TRON cars (2026 F-150) send a 16-byte frame with the DBC payload in bytes 0-7
  if (((alternative_experience & ALT_EXP_BP_CAN_IGNITION) != 0) && msg_matches(msg, 0x3B3U, 0U, 16U)) {
    // BodyInfo_3_FD1->Ignition_Status (1=Off, 2=Accessory, 4=Run, 8=Start)
    uint8_t ignition_status = msg->data[0] >> 4U;
    ignition_can = (ignition_status == 4U) || (ignition_status == 8U);
    ignition_can_cnt = 0U;
  }
  // End BluePilot
}
