#include "JG01ControlParams.h"

namespace {
bool number(const String& text, float& out) {
  if (text.length() == 0) return false;
  char* end = nullptr;
  out = strtof(text.c_str(), &end);
  return end != text.c_str() && *end == '\0';
}

String esc(const String& in) {
  String out;
  out.reserve(in.length() + 8);
  for (size_t i = 0; i < in.length(); ++i) {
    const char c = in[i];
    if (c == '\\') out += "\\\\";
    else if (c == '"') out += "\\\"";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else out += c;
  }
  return out;
}

#define FLOAT_PARAMS(X) \
  X(gain) X(steering_prio) X(steer_prio_thr) X(steer_prio_str) X(st_prio_2_th) \
  X(st_prio_2_gain) X(correction_exp) X(pid_p) X(pid_d) X(wobble_det_a) \
  X(dd_min_steer) X(dd_min_yaw) X(dd_multiplier) X(max_d_corr) X(corr_lp_hz) X(acc_lat_multip)
#define INT_PARAMS(X) \
  X(gyro_avg) X(debug_serial) X(gyro_lp_hz) X(derivative_lp_hz) X(steer_in_lp_hz) \
  X(steer_out_lp_hz) X(imu_orientation) X(imu_r_filt_hz) X(imu_a12_filt_hz) \
  X(imu_a3_filt_hz) X(rollmaxcorr) X(dual_servo_enabled) X(receiver_input_mode) \
  X(servo_hz) X(profile_secondary) X(profile_switch_channel)
}

bool jg01GetFloat(const JG01ControlParams& p, const String& name, float& value) {
#define X(n) if (name == #n) { value = p.n; return true; }
  FLOAT_PARAMS(X)
#undef X
#define X(n) if (name == #n) { value = static_cast<float>(p.n); return true; }
  INT_PARAMS(X)
#undef X
  return false;
}

bool jg01GetString(const JG01ControlParams& p, const String& name, String& value) {
  if (name == "device_ssid") { value = p.device_ssid; return true; }
  if (name == "device_pwd") { value = p.device_pwd; return true; }
  return false;
}

bool jg01SetText(JG01ControlParams& p, const String& name, const String& text, String* error) {
  if (name == "device_ssid") { p.device_ssid = text; return true; }
  if (name == "device_pwd") { p.device_pwd = text; return true; }
  float value = 0.0f;
  if (!number(text, value)) { if (error) *error = "invalid_number"; return false; }

  if ((name == "steer_prio_thr" || name == "steer_prio_str" || name == "st_prio_2_th" || name == "st_prio_2_gain") && (value < 0.0f || value > 1.0f)) {
    if (error) *error = "invalid_steering_priority_range";
    return false;
  }
  if (name == "imu_orientation" && (value < 0 || value > 7)) { if (error) *error = "invalid_imu_orientation"; return false; }
  if (name == "receiver_input_mode" && value != 0 && value != 1) { if (error) *error = "invalid_receiver_input_mode"; return false; }
  if (name == "servo_hz" && value != 200 && value != 250 && value != 300 && value != 333 && value != 400) { if (error) *error = "invalid_servo_hz"; return false; }
  if (name == "profile_switch_channel" && value != 0 && (value < 4 || value > 16)) { if (error) *error = "invalid_profile_switch_channel"; return false; }

#define XF(n) if (name == #n) { p.n = value; return true; }
  FLOAT_PARAMS(XF)
#undef XF
#define XI(n) if (name == #n) { p.n = static_cast<int>(value); return true; }
  INT_PARAMS(XI)
#undef XI
  if (error) *error = "unknown_parameter_or_type";
  return false;
}

String jg01ParamListJson(const JG01ControlParams& p) {
  String out = "[";
  bool first = true;
#define XF(n) do { if (!first) out += ","; first = false; out += "{\"name\":\"" #n "\",\"type\":\"float\",\"value\":" + String(p.n, 6) + "}"; } while (0);
  FLOAT_PARAMS(XF)
#undef XF
#define XI(n) do { if (!first) out += ","; first = false; out += "{\"name\":\"" #n "\",\"type\":\"int\",\"value\":" + String(p.n) + "}"; } while (0);
  INT_PARAMS(XI)
#undef XI
  if (!first) out += ",";
  out += "{\"name\":\"device_ssid\",\"type\":\"string\",\"value\":\"" + esc(p.device_ssid) + "\"},";
  out += "{\"name\":\"device_pwd\",\"type\":\"string\",\"value\":\"" + esc(p.device_pwd) + "\"}";
  out += "]";
  return out;
}