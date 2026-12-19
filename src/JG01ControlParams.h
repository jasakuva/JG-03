#pragma once

#include <Arduino.h>

// The parameter names intentionally mirror JG-01. The Flutter application uses
// these names as the stable wire-level API, even though the implementation runs
// on a different MCU and sensor.
//
// Defaults are the values JG-01 really runs with on a fresh profile (the
// defaults of its loadSettingsProfile_2(), not of params_list.h).
struct JG01ControlParams {
  float gain = 1.0f;
  int gyro_avg = 3;
  float steering_prio = 0.0f;
  float steer_prio_thr = 0.40f;
  float steer_prio_str = 0.50f;
  float st_prio_2_th = 0.0f;
  float st_prio_2_gain = 0.0f;
  int debug_serial = 0;
  float correction_exp = 1.0f;
  int gyro_lp_hz = 0;
  int derivative_lp_hz = 60;
  int steer_in_lp_hz = 40;
  int steer_out_lp_hz = 40;
  float pid_p = 5.0f;
  float pid_d = 0.0f;
  float wobble_det_a = 0.2f;
  float dd_min_steer = 0.05f;
  float dd_min_yaw = 15.0f;
  float dd_multiplier = 0.0f;
  float max_d_corr = 13.0f;
  float corr_lp_hz = 60.0f;
  float acc_lat_multip = 0.0f;
  int imu_orientation = 0;
  int imu_r_filt_hz = 68;
  int imu_a12_filt_hz = 68;
  int imu_a3_filt_hz = 68;
  int rollmaxcorr = 13;
  int dual_servo_enabled = 0;
  int receiver_input_mode = 0;
  int servo_hz = 200;
  int profile_secondary = 1;
  int profile_switch_channel = 0;
  String device_ssid = "JASAGYRO-01";
  String device_pwd = "12345678";

  int epa_low_us = 1100;
  int epa_center_us = 1500;
  int epa_high_us = 1900;
  int epa_t_low_us = 1100;
  int epa_t_center_us = 1500;
  int epa_t_high_us = 1900;
  int steer_in_reverse = 0;
  int dual_servo_left_reverse = 0;
  int dual_servo_right_reverse = 0;
  int table_left[9] = {100, 80, 50, 20, 0, 20, 50, 80, 100};
  int table_right[9] = {100, 80, 50, 20, 0, 20, 50, 80, 100};
};

bool jg01GetFloat(const JG01ControlParams& p, const String& name, float& value);
bool jg01GetString(const JG01ControlParams& p, const String& name, String& value);
bool jg01SetText(JG01ControlParams& p, const String& name, const String& text, String* error = nullptr);
String jg01ParamListJson(const JG01ControlParams& p);