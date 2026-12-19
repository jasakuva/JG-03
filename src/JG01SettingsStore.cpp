#include "JG01SettingsStore.h"
#include <InternalFileSystem.h>

namespace {
constexpr char kActiveFile[] = "/jg01_active.txt";
constexpr char kProfilePrefix[] = "/jg01_p";
int activeProfile = 0;
String names[JG01_PROFILE_COUNT] = {"Profile 1", "Profile 2", "Profile 3", "Profile 4"};
int secondaryProfile = 1;
int switchChannel = 0;

String fileName(int index) { return String(kProfilePrefix) + String(index) + ".txt"; }
String esc(const String& value) { String out = value; out.replace("%", "%25"); out.replace("\n", "%0A"); out.replace("=", "%3D"); return out; }
String unesc(String value) { value.replace("%3D", "="); value.replace("%0A", "\n"); value.replace("%25", "%"); return value; }

void writeValue(Adafruit_LittleFS_Namespace::File& file, const char* name, const String& value) { file.print(name); file.print('='); file.println(esc(value)); }
void writeParams(Adafruit_LittleFS_Namespace::File& file, const JG01ControlParams& p) {
#define WRITE_FLOAT(n) writeValue(file, #n, String(p.n, 6));
  WRITE_FLOAT(gain) WRITE_FLOAT(steering_prio) WRITE_FLOAT(steer_prio_thr) WRITE_FLOAT(steer_prio_str) WRITE_FLOAT(st_prio_2_th) WRITE_FLOAT(st_prio_2_gain) WRITE_FLOAT(correction_exp) WRITE_FLOAT(pid_p) WRITE_FLOAT(pid_d) WRITE_FLOAT(wobble_det_a) WRITE_FLOAT(dd_min_steer) WRITE_FLOAT(dd_min_yaw) WRITE_FLOAT(dd_multiplier) WRITE_FLOAT(max_d_corr) WRITE_FLOAT(corr_lp_hz) WRITE_FLOAT(acc_lat_multip)
#undef WRITE_FLOAT
#define I(n) writeValue(file, #n, String(p.n));
  I(gyro_avg) I(debug_serial) I(gyro_lp_hz) I(derivative_lp_hz) I(steer_in_lp_hz) I(steer_out_lp_hz) I(imu_orientation) I(imu_r_filt_hz) I(imu_a12_filt_hz) I(imu_a3_filt_hz) I(rollmaxcorr) I(dual_servo_enabled) I(receiver_input_mode) I(servo_hz) I(profile_secondary) I(profile_switch_channel) I(epa_low_us) I(epa_center_us) I(epa_high_us) I(epa_t_low_us) I(epa_t_center_us) I(epa_t_high_us) I(steer_in_reverse) I(dual_servo_left_reverse) I(dual_servo_right_reverse)
#undef I
  writeValue(file, "device_ssid", p.device_ssid); writeValue(file, "device_pwd", p.device_pwd);
  for (int i = 0; i < 9; ++i) { writeValue(file, (String("table_left_") + i).c_str(), String(p.table_left[i])); writeValue(file, (String("table_right_") + i).c_str(), String(p.table_right[i])); }
}

void readParams(Adafruit_LittleFS_Namespace::File& file, JG01ControlParams& p) {
  String line;
  while (file.available()) {
    line = file.readStringUntil('\n'); line.trim();
    int equals = line.indexOf('='); if (equals <= 0) continue;
    String name = line.substring(0, equals); String value = unesc(line.substring(equals + 1));
    if (name.startsWith("table_left_")) { int i = name.substring(11).toInt(); if (i >= 0 && i < 9) p.table_left[i] = value.toInt(); continue; }
    if (name.startsWith("table_right_")) { int i = name.substring(12).toInt(); if (i >= 0 && i < 9) p.table_right[i] = value.toInt(); continue; }
    // EPA and reverse values are stored in the profile but are not app
    // parameters (list_params), so jg01SetText() does not know them.
#define READ_INT(n) if (name == #n) { p.n = value.toInt(); continue; }
    READ_INT(epa_low_us) READ_INT(epa_center_us) READ_INT(epa_high_us)
    READ_INT(epa_t_low_us) READ_INT(epa_t_center_us) READ_INT(epa_t_high_us)
    READ_INT(steer_in_reverse) READ_INT(dual_servo_left_reverse) READ_INT(dual_servo_right_reverse)
#undef READ_INT
    jg01SetText(p, name, value, nullptr);
  }
}
}

void jg01StoreBegin() { InternalFS.begin(); }

bool jg01SaveProfile(int index, const JG01ControlParams& params) {
  if (index < 0 || index >= JG01_PROFILE_COUNT) return false;
  const String path = fileName(index); InternalFS.remove(path.c_str());
  auto file = InternalFS.open(path.c_str(), Adafruit_LittleFS_Namespace::FILE_O_WRITE);
  if (!file) return false;
  writeParams(file, params);
  file.close();
  return true;
}

bool jg01LoadProfile(int index, JG01ControlParams& params) {
  if (index < 0 || index >= JG01_PROFILE_COUNT) return false;
  const String path = fileName(index); if (!InternalFS.exists(path.c_str())) return false;
  auto file = InternalFS.open(path.c_str(), Adafruit_LittleFS_Namespace::FILE_O_READ); if (!file) return false;
  params = JG01ControlParams(); readParams(file, params); file.close(); return true;
}

void jg01LoadActive(JG01ControlParams& params) { if (!jg01LoadProfile(activeProfile, params)) { params = JG01ControlParams(); jg01SaveProfile(activeProfile, params); } }
bool jg01SaveActive(const JG01ControlParams& params) { return jg01SaveProfile(activeProfile, params); }
int jg01ActiveProfile() { return activeProfile; }
bool jg01SelectProfile(int index, JG01ControlParams& params) { if (index < 0 || index >= JG01_PROFILE_COUNT) return false; activeProfile = index; return jg01LoadProfile(index, params); }
bool jg01CopyProfile(int from, int to) { JG01ControlParams p; return jg01LoadProfile(from, p) && jg01SaveProfile(to, p); }
String jg01ProfileName(int index) { return (index >= 0 && index < JG01_PROFILE_COUNT) ? names[index] : String(); }
bool jg01SetProfileName(int index, const String& name) { if (index < 0 || index >= JG01_PROFILE_COUNT) return false; names[index] = name; return true; }
int jg01SecondaryProfile() { return secondaryProfile; }
int jg01ProfileSwitchChannel() { return switchChannel; }
bool jg01SetProfileSwitch(int secondary, int channel) { if (secondary < 0 || secondary >= JG01_PROFILE_COUNT || (channel != 0 && (channel < 4 || channel > 16))) return false; secondaryProfile = secondary; switchChannel = channel; return true; }