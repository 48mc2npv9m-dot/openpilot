#pragma once

#include "opendbc/safety/declarations.h"

#define PSA_STEERING              757U  // RX from XXX, driver torque
#define PSA_STEERING_ALT          773U  // RX from EPS, steering angle
#define PSA_DRIVER                1390U  // RX from XXX, gas pedal
#define PSA_DYN5_CMM              552U  // RX from CMM, gas pedal
#define PSA_HS2_DYN_ABR_38D       909U  // RX from UC_FREIN, speed
#define PSA_HS2_DYN_UCF_MDD_32D   813U  // RX from UC_FREIN, brake
#define PSA_HS2_DAT_MDD_CMD_452   1106U  // RX from BSI, cruise state
#define PSA_DYN_V2_BVMP           841U  // RX from BVA, gear selector
#define PSA_LANE_KEEP_ASSIST      1010U  // TX from OP,  EPS
#define PSA_REQ_DIAG_ARTIV        1718U  // TX from OP,  radar diagnostics
#define PSA_HS2_DYN1_MDD_ETAT_2B6 694U  // TX from OP,  radar emulation
#define PSA_HS2_DYN_MDD_ETAT_2F6  758U  // TX from OP,  radar emulation

// CAN bus
#define PSA_MAIN_BUS 0U
#define PSA_ADAS_BUS 1U
#define PSA_CAM_BUS  2U

#define PSA_PARAM_LONGITUDINAL 1U
#define PSA_PARAM_EPS_CAM_BUS 2U
#define PSA_PARAM_GAS_CMM 4U
#define PSA_PARAM_MAIN_ON_MODE 8U
#define PSA_PARAM_CAUTIOUS_STEER 32U

#define PSA_GEAR_DRIVE 3U

// the 508 has the EPS on the camera bus
#define PSA_RX_CHECKS(eps_bus)                                                                                                                                         \
  {.msg = {{PSA_HS2_DAT_MDD_CMD_452, PSA_ADAS_BUS, 6, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* cruise state */                       \
  {.msg = {{PSA_HS2_DYN_ABR_38D, PSA_MAIN_BUS, 8, 25U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* speed */                                  \
  {.msg = {{PSA_HS2_DYN_UCF_MDD_32D, PSA_ADAS_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* brake */                              \
  {.msg = {{PSA_STEERING_ALT, (eps_bus), 7, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* steering angle */ \
  {.msg = {{PSA_STEERING, PSA_MAIN_BUS, 7, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* driver torque */   \

#define PSA_GAS_RX_CHECK                                                                                                                                                       \
  {.msg = {{PSA_DRIVER, PSA_CAM_BUS, 6, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},  /* gas pedal, 6 bytes on the 208 */       \
           {PSA_DRIVER, PSA_CAM_BUS, 7, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}},  /* 7 bytes on the 508 */         \

// the BSI leaves the gas pedal in DRIVER at 0 on the Expert
#define PSA_GAS_CMM_RX_CHECK \
  {.msg = {{PSA_DYN5_CMM, PSA_ADAS_BUS, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* gas pedal */ \

// the radar is silent with openpilot long
#define PSA_RADAR_RX_CHECK                                                                                                                              \
  {.msg = {{PSA_HS2_DYN1_MDD_ETAT_2B6, PSA_ADAS_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* stock ACC state */ \

#define PSA_GEAR_RX_CHECK \
  {.msg = {{PSA_DYN_V2_BVMP, PSA_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* gear selector */ \

static uint32_t psa_eps_bus = PSA_MAIN_BUS;
static bool psa_longitudinal = false;
static bool psa_gas_cmm = false;
static bool psa_main_on_mode = false;
static bool psa_angle_valid = true;
static bool psa_cautious_steer = false;
static uint8_t psa_gear = 0U;

static uint8_t psa_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == PSA_HS2_DAT_MDD_CMD_452) {
    cnt = (msg->data[3] >> 4) & 0xFU;
  }
  if (msg->addr == PSA_HS2_DYN_ABR_38D) {
    cnt = (msg->data[5] >> 4) & 0xFU;
  }
  if (msg->addr == PSA_DYN5_CMM) {
    cnt = (msg->data[3] >> 4) & 0xFU;
  }
  if ((msg->addr == PSA_HS2_DYN_UCF_MDD_32D) || (msg->addr == PSA_HS2_DYN1_MDD_ETAT_2B6)) {
    cnt = (msg->data[7] >> 4) & 0xFU;
  }
  return cnt;
}

static uint32_t psa_get_checksum(const CANPacket_t *msg) {
  int chk_pos = ((msg->addr == PSA_HS2_DYN_UCF_MDD_32D) || (msg->addr == PSA_HS2_DYN1_MDD_ETAT_2B6)) ? 7 : 5;
  if (msg->addr == PSA_DYN5_CMM) {
    chk_pos = 3;
  }
  return msg->data[chk_pos] & 0xFU;
}

static uint8_t _psa_compute_checksum(const CANPacket_t *msg, uint8_t chk_ini, int chk_pos) {
  int len = GET_LEN(msg);

  uint8_t sum = 0;
  for (int i = 0; i < len; i++) {
    uint8_t b = msg->data[i];

    if (i == chk_pos) {
      // set checksum in low nibble to 0
      b &= 0xF0U;
    }
    sum += (b >> 4) + (b & 0xFU);
  }
  return (chk_ini - sum) & 0xFU;
}

static uint32_t psa_compute_checksum(const CANPacket_t *msg) {
  uint8_t chk = 0;
  if (msg->addr == PSA_HS2_DAT_MDD_CMD_452) {
    chk = _psa_compute_checksum(msg, 0x4, 5);
  }
  if (msg->addr == PSA_HS2_DYN_ABR_38D) {
    chk = _psa_compute_checksum(msg, 0x7, 5);
  }
  if (msg->addr == PSA_HS2_DYN_UCF_MDD_32D) {
    chk = _psa_compute_checksum(msg, 0xD, 7);
  }
  if (msg->addr == PSA_HS2_DYN1_MDD_ETAT_2B6) {
    chk = _psa_compute_checksum(msg, 0xC, 7);
  }
  if (msg->addr == PSA_DYN5_CMM) {
    chk = _psa_compute_checksum(msg, 0x3, 3);
  }
  return chk;
}

static void psa_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, PSA_STEERING_ALT, psa_eps_bus)) {
    int angle_meas_new = to_signed((msg->data[0] << 8) | msg->data[1], 16);  // ANGLE
    // the EPS sends 0x7FFF until it has found its center
    psa_angle_valid = angle_meas_new != 0x7FFF;
    if (psa_angle_valid) {
      update_sample(&angle_meas, angle_meas_new);
    }
  }
  if (msg_matches(msg, PSA_STEERING, PSA_MAIN_BUS)) {
    update_sample(&torque_driver, to_signed(msg->data[1], 8));  // DRIVER_TORQUE, 0.1 Nm
  }
  if (msg_matches(msg, PSA_DYN_V2_BVMP, PSA_MAIN_BUS)) {
    psa_gear = msg->data[3] & 0xFU;  // P287_Com_stGearRat
  }
  if (msg_matches(msg, PSA_HS2_DYN_ABR_38D, PSA_MAIN_BUS)) {
    int speed = (msg->data[0] << 8) | msg->data[1];
    vehicle_moving = speed > 0;
    UPDATE_VEHICLE_SPEED(speed * 0.01 * KPH_TO_MS);  // VITESSE_VEHICULE_ROUES
  }

  if (msg_matches(msg, PSA_HS2_DAT_MDD_CMD_452, PSA_ADAS_BUS)) {
    pcm_cruise_check((msg->data[2U] >> 7U) & 1U);  // RVV_ACC_ACTIVATION_REQ
    // the radar is silent with openpilot long, so its ACC state is not available
    if (psa_longitudinal) {
      acc_main_on = true;
    }
    if (psa_main_on_mode) {
      acc_main_on = (msg->data[0U] & 0x3U) != 0U;  // LONGITUDINAL_REGULATION_TYPE, LIMIT or ASSIST
    }
  }
  if (msg_matches(msg, PSA_HS2_DYN1_MDD_ETAT_2B6, PSA_ADAS_BUS) && !psa_main_on_mode) {
    acc_main_on = (msg->data[3U] & 0xFU) > 2U;  // ACC_STATUS above inhibited
  }

  if (psa_gas_cmm) {
    if (msg_matches(msg, PSA_DYN5_CMM, PSA_ADAS_BUS)) {
      gas_pressed = msg->data[2] > 0U;  // P334_ACCPed_Position
    }
  } else if (msg_matches(msg, PSA_DRIVER, PSA_CAM_BUS)) {
    gas_pressed = msg->data[3] > 0U;  // GAS_PEDAL
  } else {
  }
  if (msg_matches(msg, PSA_HS2_DYN_UCF_MDD_32D, PSA_ADAS_BUS)) {
    brake_pressed = (msg->data[2U] & 0x3U) == 2U;  // APPUI_FREIN_RECONSTRUIT
  }
}

// extra limits for the first steering tests, on top of steer_angle_cmd_checks_vm. All angles in 0.1 deg
static bool psa_cautious_steer_violation(int desired_angle, int angle_last, const AngleSteeringParams params) {
  static const int MIN_SPEED = 2778;             // 10 km/h
  static const int MAX_DRIVER_TORQUE = 25;       // 2.5 Nm, the stock LKA gives up at 2.5-3.1 Nm
  static const int MAX_ANGLE = 310;
  static const int MAX_ANGLE_DELTA = 3;          // per frame
  static const int MAX_ANGLE_ERROR = 60;         // command away from the wheel
  static const float MAX_LATERAL_ACCEL = 1.5 + (EARTH_G * AVERAGE_ROAD_ROLL);  // ~2.1 m/s^2
  static const float MAX_LATERAL_JERK = 1.0 + (EARTH_G * AVERAGE_ROAD_ROLL);   // ~1.6 m/s^3

  bool violation = (psa_gear != PSA_GEAR_DRIVE) || (vehicle_speed.min <= MIN_SPEED) || brake_pressed;
  violation |= (torque_driver.max > MAX_DRIVER_TORQUE) || (torque_driver.min < -MAX_DRIVER_TORQUE);
  violation |= safety_max_limit_check(desired_angle, angle_meas.max + MAX_ANGLE_ERROR, angle_meas.min - MAX_ANGLE_ERROR);

  const float speed = SAFETY_MAX((vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.0, 1.0);
  const float curvature_factor = get_curvature_factor(speed, params);
  const int accel_angle = (get_angle_from_curvature(MAX_LATERAL_ACCEL / (speed * speed), curvature_factor, params) * 10.) + 1.;
  const int max_angle = SAFETY_MIN(accel_angle, MAX_ANGLE);
  violation |= safety_max_limit_check(desired_angle, max_angle, -max_angle);

  const int jerk_delta = (get_angle_from_curvature(MAX_LATERAL_JERK / (speed * speed), curvature_factor, params) * 0.1) + 1.;
  const int max_delta = SAFETY_MIN(jerk_delta, MAX_ANGLE_DELTA);
  violation |= safety_max_limit_check(desired_angle, angle_last + max_delta, angle_last - max_delta);
  return violation;
}

static bool psa_tx_hook(const CANPacket_t *msg) {
  static const AngleSteeringLimits PSA_STEERING_LIMITS = {
    .max_angle = 3900,
    .angle_deg_to_can = 10,
    .frequency = 100U,
  };

  // NOTE: based off PSA_PEUGEOT_208 to match openpilot
  static const AngleSteeringParams PSA_STEERING_PARAMS = {
    .slip_factor = -0.0006603473577153204,  // calc_slip_factor(VM)
    .steer_ratio = 17.6,
    .wheelbase = 2.54,
  };

  // torques are offset by 4000 Nm
  static const LongitudinalLimits PSA_LONG_LIMITS = {
    .max_accel = 253,       // 2.0 m/s^2
    .min_accel = 143,       // -3.5 m/s^2
    .inactive_accel = 254,  // 2.05 m/s^2
    .max_gas = 5500,        // 1500 Nm
    .min_gas = 3600,        // -400 Nm
    .inactive_gas = 0,      // -4000 Nm
  };

  bool tx = true;

  if (msg->addr == PSA_LANE_KEEP_ASSIST) {
    // SET_ANGLE
    int desired_angle = to_signed((msg->data[6] << 6) | ((msg->data[7] & 0xFCU) >> 2), 14);
    // TORQUE_FACTOR
    uint8_t torque_factor = (msg->data[5] & 0xFEU) >> 1;
    bool lka_active = torque_factor == 100U;
    const int angle_last = desired_angle_last;
    tx = !steer_angle_cmd_checks_vm(desired_angle, lka_active, PSA_STEERING_LIMITS, PSA_STEERING_PARAMS);
    // no steering without a measured angle
    if (lka_active && !psa_angle_valid) {
      tx = false;
    }
    if (psa_cautious_steer) {
      if (lka_active && psa_cautious_steer_violation(desired_angle, angle_last, PSA_STEERING_PARAMS)) {
        tx = false;
      }
      // nothing between off and on
      if (!lka_active && (torque_factor != 0U)) {
        tx = false;
      }
      if (!tx) {
        desired_angle_last = SAFETY_CLAMP(angle_meas.values[0], -PSA_STEERING_LIMITS.max_angle, PSA_STEERING_LIMITS.max_angle);
      }
    }
  }

  // only the programming session and tester present, which keep the radar silent
  if (msg->addr == PSA_REQ_DIAG_ARTIV) {
    uint64_t data = GET_BYTES_64_LE(msg, 0, 8);
    tx = (data == 0x80021002ULL) || (data == 0x3E02ULL);
  }

  if (msg->addr == PSA_HS2_DYN1_MDD_ETAT_2B6) {
    int decel = msg->data[0];  // MDD_DESIRED_DECELERATION
    int potential_torque = ((msg->data[2] << 4) | (msg->data[3] >> 4)) << 2;  // GMP_POTENTIAL_WHEEL_TORQUE
    int wheel_torque = (msg->data[4] << 6) | (msg->data[5] >> 2);  // GMP_WHEEL_TORQUE
    bool decel_req = GET_BIT(msg, 53U);  // MDD_DECEL_CONTROL_REQ

    // the lowest decel holds the car, the stock radar sends it from 0.3 m/s, margin for the speed window
    bool hold = decel_req && (decel == 0) && ((vehicle_speed.max / VEHICLE_SPEED_FACTOR) < 1.0);

    bool violation = hold ? !get_longitudinal_allowed() : longitudinal_accel_checks(decel, PSA_LONG_LIMITS);
    violation |= longitudinal_gas_checks(potential_torque, PSA_LONG_LIMITS);
    violation |= longitudinal_gas_checks(wheel_torque, PSA_LONG_LIMITS);
    violation |= decel_req && !get_longitudinal_allowed();
    tx = !violation;
  }

  return tx;
}

static safety_config psa_init(uint16_t param) {
  static const CanMsg PSA_TX_MSGS[] = {
    {PSA_LANE_KEEP_ASSIST, PSA_MAIN_BUS, 8, .check_relay = true},  // EPS steering
  };

  static const CanMsg PSA_LONG_TX_MSGS[] = {
    {PSA_LANE_KEEP_ASSIST, PSA_MAIN_BUS, 8, .check_relay = true},          // EPS steering
    {PSA_REQ_DIAG_ARTIV, PSA_ADAS_BUS, 8, .check_relay = false},         // radar diagnostics
    {PSA_HS2_DYN1_MDD_ETAT_2B6, PSA_ADAS_BUS, 8, .check_relay = false},  // radar emulation
    {PSA_HS2_DYN_MDD_ETAT_2F6, PSA_ADAS_BUS, 8, .check_relay = false},   // radar emulation
  };

  static RxCheck psa_rx_checks[] = {
    PSA_RX_CHECKS(PSA_MAIN_BUS)
    PSA_GAS_RX_CHECK
    PSA_RADAR_RX_CHECK
  };

  static RxCheck psa_eps_cam_rx_checks[] = {
    PSA_RX_CHECKS(PSA_CAM_BUS)
    PSA_GAS_RX_CHECK
    PSA_RADAR_RX_CHECK
  };

  static RxCheck psa_long_rx_checks[] = {
    PSA_RX_CHECKS(PSA_MAIN_BUS)
    PSA_GAS_RX_CHECK
  };

  static RxCheck psa_long_eps_cam_rx_checks[] = {
    PSA_RX_CHECKS(PSA_CAM_BUS)
    PSA_GAS_RX_CHECK
  };

  static RxCheck psa_gas_cmm_rx_checks[] = {
    PSA_RX_CHECKS(PSA_MAIN_BUS)
    PSA_GAS_CMM_RX_CHECK
    PSA_RADAR_RX_CHECK
  };

  static RxCheck psa_gas_cmm_eps_cam_rx_checks[] = {
    PSA_RX_CHECKS(PSA_CAM_BUS)
    PSA_GAS_CMM_RX_CHECK
    PSA_RADAR_RX_CHECK
  };

  static RxCheck psa_cautious_rx_checks[] = {
    PSA_RX_CHECKS(PSA_MAIN_BUS)
    PSA_GAS_CMM_RX_CHECK
    PSA_RADAR_RX_CHECK
    PSA_GEAR_RX_CHECK
  };

  psa_eps_bus = GET_FLAG(param, PSA_PARAM_EPS_CAM_BUS) ? PSA_CAM_BUS : PSA_MAIN_BUS;
  psa_gas_cmm = GET_FLAG(param, PSA_PARAM_GAS_CMM);
  psa_main_on_mode = GET_FLAG(param, PSA_PARAM_MAIN_ON_MODE);
  psa_angle_valid = true;
  psa_cautious_steer = GET_FLAG(param, PSA_PARAM_CAUTIOUS_STEER);
  psa_gear = 0U;
  // openpilot long is not validated on the Expert
  psa_longitudinal = GET_FLAG(param, PSA_PARAM_LONGITUDINAL) && !psa_gas_cmm;

  safety_config ret = BUILD_SAFETY_CFG(psa_rx_checks, PSA_TX_MSGS);
  if (psa_longitudinal) {
    SET_TX_MSGS(PSA_LONG_TX_MSGS, ret);
    if (psa_eps_bus == PSA_CAM_BUS) {
      SET_RX_CHECKS(psa_long_eps_cam_rx_checks, ret);
    } else {
      SET_RX_CHECKS(psa_long_rx_checks, ret);
    }
  } else if (psa_cautious_steer) {
    SET_RX_CHECKS(psa_cautious_rx_checks, ret);
  } else if (psa_gas_cmm) {
    if (psa_eps_bus == PSA_CAM_BUS) {
      SET_RX_CHECKS(psa_gas_cmm_eps_cam_rx_checks, ret);
    } else {
      SET_RX_CHECKS(psa_gas_cmm_rx_checks, ret);
    }
  } else if (psa_eps_bus == PSA_CAM_BUS) {
    SET_RX_CHECKS(psa_eps_cam_rx_checks, ret);
  } else {
  }
  return ret;
}

const safety_hooks psa_hooks = {
  .init = psa_init,
  .rx = psa_rx_hook,
  .tx = psa_tx_hook,
  .get_counter = psa_get_counter,
  .get_checksum = psa_get_checksum,
  .compute_checksum = psa_compute_checksum,
};
