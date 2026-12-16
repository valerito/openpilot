#ifndef SAFETY_MODES_TESLA_PREAP_H
#define SAFETY_MODES_TESLA_PREAP_H

// ============================================
// SAFETY_TESLA_PREAP — Pre-Autopilot Tesla Model S (2012-2014)
// NotAutopilot (NAP), ported to the opendbc safety framework of openpilot 1.0
// ============================================
//
// Pre-AP cars have NO Autopilot ECU, NO harness relay, and a different EPAS/CAN
// layout than HW1+ Teslas. Spiritual successor of Tinkla (tesla_unity_betaC3).
//
// WHY check_relay=false AND disable_static_blocking=true:
//   There is no relay and no AP ECU, the panda sits directly on the car's CAN.
//   check_relay=true would flag a "relay malfunction" and block all TX.
//
// WHY ignore_checksum=true AND ignore_counter=true on RX:
//   The pre-AP EPAS checksum is not verified across all EPAS firmware versions;
//   a mismatch caused a silent 21 s steering dropout during NAP testing.
//
// ALL ACTUAL SAFETY CHECKS REMAIN ACTIVE:
//   - steering angle + rate limits via steer_angle_cmd_checks_vm()
//   - controls gating on all TX
//   - disengage on hands-on override (level >= 3) and EPAS rejection (error codes 6-9)
//   - disengage on door open and on leaving Drive
//   - disengage on stalk cancel (with 600 ms echo filter for our own spoofed pulls)
//   - AEB events blocked, EPB_epasControl mode validated
//   - Comma Pedal TX gated by the ENABLE_PEDAL flag + get_longitudinal_allowed()
//
// openpilot 1.0 runs every safety hook twice (dual computation, UM2331), so all
// state lives in safety/safety_setup. The radar gateway (GTW) emulation sends CAN
// frames, so it is not a safety hook: it runs once per message from
// tesla_preap_rx_side_effects(), outside the redundant copies.

#include "opendbc/safety/declarations.h"

// on the panda (STM32H7), can_send() and can_set_checksum() are declared in board/drivers/drivers.h,
// which panda includes before the safety code

// safety param flags, must match opendbc/car/tesla/preap/interface.py
#define TESLA_PREAP_FLAG_ENABLE_PEDAL 1U
#define TESLA_PREAP_FLAG_RADAR_EMULATION 2U
#define TESLA_PREAP_FLAG_RADAR_BEHIND_NOSECONE 4U

#define TESLA_PREAP_GEAR_DRIVE 4U
#define TESLA_PREAP_CANCEL_ECHO_WINDOW_US 600000U  // 600 ms

// Gas-press threshold for the Comma Pedal sensor (0x552), from real pre-AP drive data:
//   at rest: raw 424-633 (p99.9 = 602), pressed: p10 = 607, p50 = 802
#define TESLA_PREAP_PEDAL_PRESSED_RAW 650U

// ============================================
// Checksum and counter (EPAS)
// ============================================

static uint8_t tesla_preap_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0U;
  if (msg->addr == 0x370U) {
    cnt = msg->data[6] & 0x0FU;  // EPAS_sysStatusCounter
  }
  return cnt;
}

static uint32_t tesla_preap_checksum_byte(uint32_t addr) {
  uint32_t checksum_byte = 7U;  // EPAS_sysStatusChecksum
  if (addr == 0x488U) {
    checksum_byte = 3U;  // DAS_steeringControlChecksum
  }
  return checksum_byte;
}

static uint32_t tesla_preap_get_checksum(const CANPacket_t *msg) {
  return msg->data[tesla_preap_checksum_byte(msg->addr)];
}

static uint32_t tesla_preap_compute_checksum(const CANPacket_t *msg) {
  const uint32_t checksum_byte = tesla_preap_checksum_byte(msg->addr);
  uint8_t chksum = (uint8_t)((msg->addr & 0xFFU) + ((msg->addr >> 8) & 0xFFU));
  const uint32_t len = GET_LEN(msg);
  for (uint32_t i = 0U; i < len; i++) {
    if (i != checksum_byte) {
      chksum += msg->data[i];
    }
  }
  return chksum;
}

// ============================================
// GTW emulation: chassis CAN (bus 0) -> radar CAN (bus 1) for a Bosch radar
// ============================================

#ifdef STM32H7
static void tesla_preap_put_word(uint8_t *dst, uint32_t src) {
  dst[0] = (uint8_t)(src & 0xFFU);
  dst[1] = (uint8_t)((src >> 8) & 0xFFU);
  dst[2] = (uint8_t)((src >> 16) & 0xFFU);
  dst[3] = (uint8_t)((src >> 24) & 0xFFU);
}

static uint8_t tesla_preap_crc8(uint32_t lo, uint32_t hi, uint32_t msg_len) {
  // CRC-8, polynomial 0x1D, init 0xFF, xorout 0xFF
  uint8_t crc = 0xFFU;
  for (uint32_t x = 0U; x < msg_len; x++) {
    const uint32_t word = (x <= 3U) ? lo : hi;
    const uint32_t shift = (x <= 3U) ? (x * 8U) : ((x - 4U) * 8U);
    crc = crc8_update(crc, (uint8_t)((word >> shift) & 0xFFU), 0x1DU);
  }
  return crc ^ 0xFFU;
}

static uint8_t tesla_preap_byte_sum_checksum(const CANPacket_t *pkt) {
  uint8_t chksum = (uint8_t)((pkt->addr & 0xFFU) + ((pkt->addr >> 8) & 0xFFU));
  const uint32_t len = GET_LEN(pkt);
  for (uint32_t i = 0U; (i + 1U) < len; i++) {
    chksum += pkt->data[i];
  }
  return chksum;
}

static void tesla_preap_radar_send(CANPacket_t *pkt) {
  pkt->returned = 0U;
  pkt->rejected = 0U;
  pkt->bus = 1U;
  can_set_checksum(pkt);
  can_send(pkt, 1U, true);
}

static void tesla_preap_radar_readdr(const CANPacket_t *src, uint32_t new_addr) {
  CANPacket_t pkt = {0};
  pkt.extended = src->extended;
  pkt.addr = new_addr;
  pkt.data_len_code = src->data_len_code;
  const uint32_t len = GET_LEN(src);
  for (uint32_t i = 0U; i < len; i++) {
    pkt.data[i] = src->data[i];
  }
  tesla_preap_radar_send(&pkt);
}

static void tesla_preap_gtw_emulation(const CANPacket_t *msg, uint32_t radar_position, uint32_t radar_epas_type) {
  const uint32_t addr = msg->addr;

  // Simple re-addresses
  if (addr == 0x45U) {
    tesla_preap_radar_readdr(msg, 0x219U);  // STW_ACTN_RQ
  } else if (addr == 0x108U) {
    tesla_preap_radar_readdr(msg, 0x109U);  // DI_torque1
  } else if (addr == 0x145U) {
    tesla_preap_radar_readdr(msg, 0x149U);  // ESP_145h
  } else if (addr == 0x20AU) {
    tesla_preap_radar_readdr(msg, 0x159U);  // BrakeMessage -> ESP_C
  } else if (addr == 0x308U) {
    tesla_preap_radar_readdr(msg, 0x209U);  // GTW_odo
  } else if (addr == 0x30AU) {
    tesla_preap_radar_readdr(msg, 0x2D9U);  // BC_status
  } else if (addr == 0x405U) {
    tesla_preap_radar_readdr(msg, 0x2B9U);  // VIP_405HS
  } else {
  }

  // GTW_carConfig (0x398) -> 0x2A9 with bitfield patching
  if (addr == 0x398U) {
    CANPacket_t pkt = {0};
    pkt.extended = msg->extended;
    pkt.addr = 0x2A9U;
    pkt.data_len_code = msg->data_len_code;
    uint32_t lo = GET_BYTES_LE(msg, 0, 4);
    uint32_t hi = GET_BYTES_LE(msg, 4, 4);
    lo = (lo & 0xFFFFF33FU) | 0x100U | 0x440U;  // country = US, radar type = Bosch
    hi = (hi & 0xCFFF0F0FU) | 0x10000000U | (radar_position << 4) | (radar_epas_type << 12);
    tesla_preap_put_word(&pkt.data[0], lo);
    tesla_preap_put_word(&pkt.data[4], hi);
    pkt.data[7] = tesla_preap_byte_sum_checksum(&pkt);
    tesla_preap_radar_send(&pkt);
  }

  // STW_ANGLHP_STAT (0x0E) -> 0x199 with SNA replacement
  if (addr == 0x0EU) {
    CANPacket_t pkt = {0};
    pkt.extended = msg->extended;
    pkt.addr = 0x199U;
    pkt.data_len_code = msg->data_len_code;
    uint32_t lo = GET_BYTES_LE(msg, 0, 4);
    uint32_t hi = GET_BYTES_LE(msg, 4, 4);
    if (((lo >> 16) & 0xFF3FU) == 0xFF3FU) {
      lo = (lo & 0x00C0FFFFU) | 0x00200000U;
      hi = (hi & 0x00FFFFF0U) | 0x00000004U;  // force DELPHI sensor ID
      hi = hi | ((uint32_t)tesla_preap_crc8(lo, hi, 7U) << 24);
    }
    tesla_preap_put_word(&pkt.data[0], lo);
    tesla_preap_put_word(&pkt.data[4], hi);
    tesla_preap_radar_send(&pkt);
  }

  // ESP_115h (0x115) -> 0x129 + synthetic DI_espControl (0x1A9)
  if (addr == 0x115U) {
    tesla_preap_radar_readdr(msg, 0x129U);
    const uint32_t counter = (GET_BYTES_LE(msg, 4, 4) >> 4) & 0x0FU;
    CANPacket_t pkt = {0};
    pkt.addr = 0x1A9U;
    pkt.data_len_code = 5U;
    tesla_preap_put_word(&pkt.data[0], 0x000C0000U | (counter << 28));
    tesla_preap_put_word(&pkt.data[4], (0x38U + 0x0CU + (counter << 4)) & 0xFFU);
    tesla_preap_radar_send(&pkt);
  }

  // DI_torque2 (0x118) -> 0x119 + synthetic ESP_wheelSpeeds (0x169)
  if (addr == 0x118U) {
    tesla_preap_radar_readdr(msg, 0x119U);
    const uint32_t lo = GET_BYTES_LE(msg, 0, 4);
    const uint32_t ws_counter = GET_BYTES_LE(msg, 4, 4) & 0x0FU;
    const int raw_speed = (int)((lo & 0xFFF0000U) >> 16);
    uint32_t speed;
    if (raw_speed == 0xFFF) {
      speed = 0x1FFFU;
    } else {
      const int mph_x100 = (raw_speed * 5) - 2500;
      const int kph_x100 = (mph_x100 * 1609) / 1000;
      speed = (kph_x100 < 0) ? 0U : (((uint32_t)kph_x100 / 4U) & 0x1FFFU);
    }
    const uint32_t ws_lo = speed | (speed << 13) | (speed << 26);
    uint32_t ws_hi = ((speed >> 6) | (speed << 7) | (ws_counter << 20)) & 0x00FFFFFFU;
    uint32_t ws_cksm = 0x76U;
    for (uint32_t i = 0U; i < 4U; i++) {
      ws_cksm += (ws_lo >> (i * 8U)) & 0xFFU;
    }
    for (uint32_t i = 0U; i < 3U; i++) {
      ws_cksm += (ws_hi >> (i * 8U)) & 0xFFU;
    }
    ws_hi = ws_hi | ((ws_cksm & 0xFFU) << 24);
    CANPacket_t pkt = {0};
    pkt.addr = 0x169U;
    pkt.data_len_code = 8U;
    tesla_preap_put_word(&pkt.data[0], ws_lo);
    tesla_preap_put_word(&pkt.data[4], ws_hi);
    tesla_preap_radar_send(&pkt);
  }
}
#endif

// Called exactly once per received message, outside the redundant safety copies.
// Must not change any safety state.
static void tesla_preap_rx_side_effects(const CANPacket_t *msg) {
#ifdef STM32H7
  const SafetySetup *preap_setup = &safety_a.setup;
  if ((preap_setup->current_safety_mode == SAFETY_TESLA_PREAP) && preap_setup->tesla_preap_radar_emulation && (msg->bus == 0U)) {
    tesla_preap_gtw_emulation(msg, preap_setup->tesla_preap_radar_position, preap_setup->tesla_preap_radar_epas_type);
  }
#else
  SAFETY_UNUSED(msg);
#endif
}

// ============================================
// RX hook
// ============================================

static void tesla_preap_rx_hook(const CANPacket_t *msg) {
  // Comma Pedal sensor (GAS_SENSOR), bus 0 or bus 2 depending on wiring.
  // DI_pedalPos in Python is the primary gas-override detection, this is a backstop.
  if (safety_setup.tesla_preap_enable_pedal && (msg->addr == 0x552U)) {
    const uint32_t pedal_val = GET_BYTES_BE(msg, 0, 2);
    safety.gas_pressed = pedal_val > TESLA_PREAP_PEDAL_PRESSED_RAW;
  }

  // EPAS_sysStatus: steering angle, hands-on level, EPAS rejection
  if (msg_matches(msg, 0x370U, 0U)) {
    const int angle_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x3FFFU, 8192);
    update_sample(&safety.angle_meas, angle_meas_new);

    const uint8_t hands_on_level = msg->data[4] >> 6;
    const uint8_t eac_status = msg->data[6] >> 5;
    const uint8_t eac_error_code = msg->data[2] >> 4;

    // error codes 6/7/8: EPAS request validators rejected angle/rate, 9: EPAS safety layer
    const bool epas_rejecting = (eac_status == 0U) && (eac_error_code >= 6U) && (eac_error_code <= 9U);
    const bool steering_disengage = (hands_on_level >= 3U) || epas_rejecting;

    // re-arm: reset the cruise edge detector on steering disengage so the next stalk pull is a clean rising edge
    if (steering_disengage && !safety.steering_disengage) {
      pcm_cruise_check(false);
    }
    safety.steering_disengage = steering_disengage;
  }

  // ESP_B: vehicle speed
  if (msg_matches(msg, 0x155U, 0U)) {
    const float speed = ((float)GET_BYTES_BE(msg, 5, 2) * 0.01f) * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);
    safety.vehicle_moving = speed > (0.5f * KPH_TO_MS);
  }

  // DI_torque1: gas pressed, only without the Comma Pedal
  if (msg_matches(msg, 0x108U, 0U) && !safety_setup.tesla_preap_enable_pedal) {
    safety.gas_pressed = msg->data[6] != 0U;
  }

  // BrakeMessage: NAP keeps lateral on brake (steering-only), longitudinal is dropped
  // in openpilot (selfdrived). Brake must therefore not exit controls here.
  if (msg_matches(msg, 0x20AU, 0U)) {
    safety.brake_pressed = false;
  }

  // DI_state: standstill backup for vehicle_moving, engagement comes from the stalk
  if (msg_matches(msg, 0x368U, 0U)) {
    const uint8_t cruise_state = (msg->data[1] >> 4) & 0x07U;
    if (cruise_state == 3U) {  // STANDSTILL
      safety.vehicle_moving = false;
    }
  }

  // DI_torque2: exit controls when leaving Drive
  if (msg_matches(msg, 0x118U, 0U)) {
    safety.tesla_preap_gear = (msg->data[1] >> 4) & 0x07U;
    if ((safety.tesla_preap_gear_prev == TESLA_PREAP_GEAR_DRIVE) && (safety.tesla_preap_gear != TESLA_PREAP_GEAR_DRIVE)) {
      exit_controls();
    }
    safety.tesla_preap_gear_prev = safety.tesla_preap_gear;
  }

  // GTW_carState: exit controls on any open door
  if (msg_matches(msg, 0x318U, 0U)) {
    const uint8_t d_fl = (msg->data[1] >> 4) & 0x03U;
    const uint8_t d_fr = (msg->data[1] >> 6) & 0x03U;
    const uint8_t d_rl = (msg->data[2] >> 6) & 0x03U;
    const uint8_t d_rr = (msg->data[3] >> 5) & 0x03U;
    const uint8_t d_ft = (msg->data[6] >> 2) & 0x03U;
    const uint8_t d_tr = (msg->data[5] >> 6) & 0x03U;
    safety.tesla_preap_doors_open = (d_fl == 1U) || (d_fr == 1U) || (d_rl == 1U) || (d_rr == 1U) || (d_ft == 1U) || (d_tr == 1U);
    if (safety.tesla_preap_doors_open) {
      exit_controls();
    }
  }

  // STW_ACTN_RQ: stalk engagement, with echo-filtered cancel
  if (msg_matches(msg, 0x45U, 0U)) {
    const uint8_t lever = msg->data[0] & 0x3FU;
    if (lever == 2U) {  // RWD = pull toward driver = enable
      if ((safety.tesla_preap_gear == TESLA_PREAP_GEAR_DRIVE) && !safety.tesla_preap_doors_open) {
        pcm_cruise_check(true);
        safety.tesla_preap_last_stalk_engage_us = safety_ts;
      }
    } else if (lever == 1U) {  // FWD = push away = cancel
      if (safety_get_ts_elapsed(safety_ts, safety.tesla_preap_last_stalk_engage_us) > TESLA_PREAP_CANCEL_ECHO_WINDOW_US) {
        pcm_cruise_check(false);
      }
    } else {
    }
  }
}

// ============================================
// TX hook
// ============================================

static bool tesla_preap_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits TESLA_PREAP_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10.f,
    .frequency = 50U,
  };

  // Pre-AP Model S is physically the same car as the HW1/HW2/HW3 Model S:
  // must match VehicleModel(TESLA_MODEL_S_PREAP) in opendbc/car/tesla/carcontroller.py
  const AngleSteeringParams TESLA_PREAP_STEERING_PARAMS = {
    .slip_factor = -0.0005666494060103723f,  // calc_slip_factor(VM)
    .steer_ratio = 15.f,
    .wheelbase = 2.96f,
  };

  bool violation = false;

  // DAS_steeringControl
  if (msg->addr == 0x488U) {
    const int desired_angle = from_offset(GET_BYTES_BE(msg, 0, 2) & 0x7FFFU, 16384);
    const uint8_t steer_control_type = msg->data[2] >> 6;  // 2-bit DAS_steeringControlType on pre-AP EPAS
    const bool steer_control_enabled = steer_control_type == 1U;  // ANGLE_CONTROL

    if (steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, TESLA_PREAP_STEERING_LIMITS, TESLA_PREAP_STEERING_PARAMS)) {
      violation = true;
    }
    if ((steer_control_type != 0U) && (steer_control_type != 1U)) {
      violation = true;
    }
  }

  // EPB_epasControl: only EAC disable (0) or enable (1)
  if (msg->addr == 0x214U) {
    if ((msg->data[0] & 0x07U) > 1U) {
      violation = true;
    }
  }

  // DAS_control: no AEB events from openpilot
  if (msg->addr == 0x2B9U) {
    if ((msg->data[2] & 0x03U) != 0U) {
      violation = true;
    }
  }

  // Comma Pedal GAS_COMMAND
  //   ENABLE (bit 39): 1 = actuation command, gated by get_longitudinal_allowed()
  //                    0 = driver passthrough, only near-zero GAS_COMMAND (raw <= 500, physical 0 = raw 450)
  if (msg->addr == 0x551U) {
    if (!safety_setup.tesla_preap_enable_pedal) {
      violation = true;
    } else {
      const bool pedal_enable = (msg->data[4] & 0x80U) != 0U;
      const uint32_t raw_gas_cmd = GET_BYTES_BE(msg, 0, 2);
      if (pedal_enable) {
        if (!get_longitudinal_allowed()) {
          violation = true;
        }
      } else if (raw_gas_cmd > 500U) {
        violation = true;
      } else {
      }
    }
  }

  return !violation;
}

static bool tesla_preap_fwd_hook(int bus_num, int addr) {
  SAFETY_UNUSED(bus_num);
  SAFETY_UNUSED(addr);
  // no AP ECU on bus 2: block the default 0 <-> 2 forwarding
  return true;
}

// ============================================
// Init
// ============================================

static safety_config tesla_preap_init(uint16_t param) {
  safety_setup.tesla_preap_enable_pedal = GET_FLAG(param, TESLA_PREAP_FLAG_ENABLE_PEDAL);
  safety_setup.tesla_preap_radar_emulation = GET_FLAG(param, TESLA_PREAP_FLAG_RADAR_EMULATION);
  safety_setup.tesla_preap_radar_position = GET_FLAG(param, TESLA_PREAP_FLAG_RADAR_BEHIND_NOSECONE) ? 1U : 0U;
  safety_setup.tesla_preap_radar_epas_type = 0U;

  // start in Drive to avoid a false exit on startup
  safety.tesla_preap_gear = TESLA_PREAP_GEAR_DRIVE;
  safety.tesla_preap_gear_prev = TESLA_PREAP_GEAR_DRIVE;

  static const CanMsg TESLA_PREAP_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = false, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2B9, 0, 8, .check_relay = false, .disable_static_blocking = true},  // DAS_control
    {0x214, 0, 3, .check_relay = false, .disable_static_blocking = true},  // EPB_epasControl
    {0x551, 0, 6, .check_relay = false, .disable_static_blocking = true},  // Comma Pedal on bus 0
    {0x551, 2, 6, .check_relay = false, .disable_static_blocking = true},  // Comma Pedal on bus 2
    {0x45,  0, 8, .check_relay = false, .disable_static_blocking = true},  // STW_ACTN_RQ (stalk spoof)
  };

  static const RxCheck tesla_preap_rx_checks[] = {
    {.msg = {{0x370, 0, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // EPAS_sysStatus
    {.msg = {{0x108, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque1
    {.msg = {{0x118, 0, 6, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque2
    {.msg = {{0x20a, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
    {.msg = {{0x368, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
    {.msg = {{0x318, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // GTW_carState
    {.msg = {{0x45,  0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // STW_ACTN_RQ
    {.msg = {{0x155, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // ESP_B
  };

  // with the Comma Pedal: GAS_SENSOR (0x552) at 50 Hz, on bus 0 or bus 2
  static const RxCheck tesla_preap_pedal_rx_checks[] = {
    {.msg = {{0x370, 0, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x108, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x118, 0, 6, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x20a, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x368, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x318, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x45,  0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x155, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x552, 0, 6, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true},
             {0x552, 2, 6, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }}},  // GAS_SENSOR
  };

  safety_config ret;
  if (safety_setup.tesla_preap_enable_pedal) {
    ret = BUILD_SAFETY_CFG(tesla_preap_pedal_rx_checks, TESLA_PREAP_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(tesla_preap_rx_checks, TESLA_PREAP_TX_MSGS);
  }
  return ret;
}

static const safety_hooks tesla_preap_hooks = {
  .init = tesla_preap_init,
  .rx = tesla_preap_rx_hook,
  .tx = tesla_preap_tx_hook,
  .fwd = tesla_preap_fwd_hook,
  .get_counter = tesla_preap_get_counter,
  .get_checksum = tesla_preap_get_checksum,
  .compute_checksum = tesla_preap_compute_checksum,
  .get_quality_flag_valid = NULL,
};

#endif  // SAFETY_MODES_TESLA_PREAP_H
