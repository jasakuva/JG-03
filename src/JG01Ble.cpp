#include "JG01Ble.h"
#include <bluefruit.h>
#include "JG01SettingsApi.h"
#include "JG01SettingsStore.h"

namespace {
// These UUIDs are the JasaGyro mobile app's wire-level contract (same as JG-01,
// see JG-01/jasagyro_app/lib/main.dart). Do not change them.
constexpr char SERVICE_UUID[] = "7f2c0001-8f4d-4b6a-9b2a-0f5a6d7e0001";
constexpr char RX_UUID[] = "7f2c0002-8f4d-4b6a-9b2a-0f5a6d7e0001";
constexpr char TX_UUID[] = "7f2c0003-8f4d-4b6a-9b2a-0f5a6d7e0001";
constexpr char OTA_CONTROL_UUID[] = "7f2c0004-8f4d-4b6a-9b2a-0f5a6d7e0001";
constexpr char OTA_DATA_UUID[] = "7f2c0005-8f4d-4b6a-9b2a-0f5a6d7e0001";
// Like JG-01: replies longer than this are split into JSON chunk notifications.
constexpr size_t BLE_CHUNK_DATA_LEN = 96;
BLEService service(SERVICE_UUID); BLECharacteristic rx(RX_UUID), tx(TX_UUID), otaControl(OTA_CONTROL_UUID), otaData(OTA_DATA_UUID);
volatile bool pending = false; String request; bool connected = false; bool authenticated = false; JG01ControlParams* active = nullptr;
String jsonStringField(const String& json, const char* name) {
  const String key = String("\"") + name + "\"";
  const int keyPos = json.indexOf(key);
  if (keyPos < 0) return "";
  const int colon = json.indexOf(':', keyPos + key.length());
  if (colon < 0) return "";
  int start = colon + 1;
  while (start < (int)json.length() && isspace((unsigned char)json[start])) ++start;
  if (start >= (int)json.length() || json[start] != '"') return "";
  String value;
  bool escaped = false;
  for (int i = start + 1; i < (int)json.length(); ++i) {
    const char c = json[i];
    if (escaped) {
      if (c == 'n') value += '\n';
      else if (c == 'r') value += '\r';
      else if (c == 't') value += '\t';
      else value += c;
      escaped = false;
    } else if (c == '\\') {
      escaped = true;
    } else if (c == '"') {
      return value;
    } else {
      value += c;
    }
  }
  return "";
}
String flutterSettings(const JG01ControlParams& p) {
  return "{\"type\":\"settings\",\"gain\":" + String(p.gain, 6) +
         ",\"gyro_avg\":" + String(p.gyro_avg) +
         ",\"debug_serial\":" + String(p.debug_serial) +
         ",\"steering_prio\":" + String(p.steering_prio, 6) +
         ",\"pid_p\":" + String(p.pid_p, 6) +
         ",\"pid_d\":" + String(p.pid_d, 6) +
         ",\"correction_exp\":" + String(p.correction_exp, 6) +
         ",\"gyro_lp_hz\":" + String(p.gyro_lp_hz) +
         ",\"derivative_lp_hz\":" + String(p.derivative_lp_hz) +
         ",\"steer_in_lp_hz\":" + String(p.steer_in_lp_hz) +
         ",\"steer_out_lp_hz\":" + String(p.steer_out_lp_hz) +
         ",\"wobble_det_a\":" + String(p.wobble_det_a, 6) +
         ",\"max_d_corr\":" + String(p.max_d_corr, 6) +
         ",\"dd_min_steer\":" + String(p.dd_min_steer, 6) +
         ",\"dd_min_yaw\":" + String(p.dd_min_yaw, 6) +
         ",\"dd_multiplier\":" + String(p.dd_multiplier, 6) +
         ",\"corr_lp_hz\":" + String(p.corr_lp_hz, 6) +
         ",\"acc_lat_multip\":" + String(p.acc_lat_multip, 6) +
         ",\"imu_orientation\":" + String(p.imu_orientation) +
         ",\"imu_r_filt_hz\":" + String(p.imu_r_filt_hz) +
         ",\"imu_a12_filt_hz\":" + String(p.imu_a12_filt_hz) +
         ",\"imu_a3_filt_hz\":" + String(p.imu_a3_filt_hz) +
         ",\"rollmaxcorr\":" + String(p.rollmaxcorr) + "}";
}
void applyFlutterSet(const String& json, JG01ControlParams& params) {
  static const char* names[] = {"gain", "gyro_avg", "debug_serial", "steering_prio", "pid_p", "pid_d", "correction_exp", "gyro_lp_hz", "derivative_lp_hz", "steer_in_lp_hz", "steer_out_lp_hz", "wobble_det_a", "max_d_corr", "dd_min_steer", "dd_min_yaw", "dd_multiplier", "corr_lp_hz", "acc_lat_multip", "imu_orientation", "imu_r_filt_hz", "imu_a12_filt_hz", "imu_a3_filt_hz", "rollmaxcorr"};
  for (const char* name : names) {
    String value = jsonStringField(json, name);
    if (!value.length()) {
      const String key = String("\"") + name + "\"";
      int at = json.indexOf(key);
      if (at >= 0) { int colon = json.indexOf(':', at + key.length()); int end = colon < 0 ? -1 : json.indexOf(',', colon + 1); if (end < 0) end = json.indexOf('}', colon + 1); if (colon >= 0 && end > colon) { value = json.substring(colon + 1, end); value.trim(); } }
    }
    if (value.length()) jg01SetText(params, name, value, nullptr);
  }
}
void bleLog(const String& text) { Serial.print("BLE: "); Serial.println(text); }
void notify(const String& text) { if (!connected) { bleLog("notify skipped, not connected"); return; } { BLEConnection* conn = Bluefruit.Connection(Bluefruit.connHandle()); bleLog(String("notify len=") + text.length() + " cccd=" + (tx.notifyEnabled() ? 1 : 0) + " mtu=" + (conn ? conn->getMtu() : 0) + " text=" + text.substring(0, 80)); } if (text.length() <= BLE_CHUNK_DATA_LEN) { bool ok = tx.notify(text.c_str()); bleLog(String("notify result=") + (ok ? 1 : 0)); return; } for (size_t pos = 0; pos < text.length(); pos += BLE_CHUNK_DATA_LEN) { if (!connected) return; String part = text.substring(pos, min(pos + BLE_CHUNK_DATA_LEN, text.length())); String chunk = "{\"type\":\"chunk\",\"seq\":" + String(pos / BLE_CHUNK_DATA_LEN) + ",\"last\":" + String(pos + BLE_CHUNK_DATA_LEN >= text.length() ? "true" : "false") + ",\"data\":\""; part.replace("\\", "\\\\"); part.replace("\"", "\\\""); chunk += part + "\"}"; tx.notify(chunk.c_str()); delay(20); } }
void onConnect(uint16_t conn) { connected = true; authenticated = false; bleLog(String("connected handle=") + conn); }
void onCccdWrite(uint16_t, BLECharacteristic*, uint16_t value) { bleLog(String("tx cccd=") + value); }
void onDisconnect(uint16_t, uint8_t reason) { bleLog(String("disconnected reason=0x") + String(reason, HEX)); connected = false; authenticated = false; Bluefruit.Advertising.start(0); }
void processRequest(const String& current, JG01ControlParams& params);
void onWrite(uint16_t, BLECharacteristic*, uint8_t* data, uint16_t len) {
  // BLE write data is not null-terminated: copy exactly len bytes.
  if (len == 0) return;
  String value;
  value.reserve(len);
  for (uint16_t i = 0; i < len; ++i) value += (char)data[i];
  bleLog(String("rx write len=") + len + " " + value);
  // Handle the request right here in Bluefruit's callback task, so replies do
  // not depend on the main control loop running (a stalled loop() previously
  // meant the app never got its auth reply).
  if (active) processRequest(value, *active);
}
void setupAdvertising() {
  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  // Use the already initialized service UUID. Constructing a temporary
  // BLEUuid from the string here leaves Bluefruit without its parsed 128-bit
  // UUID buffer, so the service may not appear in the advertising packet.
  Bluefruit.Advertising.addService(service);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.start(0);
}
}
namespace JG01Ble {
void begin(JG01ControlParams& params) { active = &params; if (!params.device_pwd.length()) params.device_pwd = "12345678"; String name = params.device_ssid; if (!name.length()) name = "JG03"; Bluefruit.configUuid128Count(5); /* Large ATT MTU (247) like JG-01 setMTU(185); default 23 truncates JSON replies. */ Bluefruit.configPrphBandwidth(BANDWIDTH_MAX); Bluefruit.begin(); Bluefruit.setName(name.c_str()); Bluefruit.setTxPower(4); Bluefruit.Periph.setConnectCallback(onConnect); Bluefruit.Periph.setDisconnectCallback(onDisconnect); service.begin(); rx.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP); rx.setPermission(SECMODE_OPEN, SECMODE_OPEN); rx.setMaxLen(244); rx.setWriteCallback(onWrite); rx.begin(); tx.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY); tx.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS); tx.setMaxLen(244); tx.setCccdWriteCallback(onCccdWrite); tx.begin(); tx.write("{\"ok\":true,\"status\":\"ready\"}"); otaControl.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP); otaControl.setMaxLen(244); otaControl.begin(); otaData.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP); otaData.setMaxLen(244); otaData.begin(); setupAdvertising(); }
void loop(JG01ControlParams&) {}
}
namespace {
void processRequest(const String& current, JG01ControlParams& params) { const String command = jsonStringField(current, "cmd"); if (command == "auth") { String password = jsonStringField(current, "password"); if (!password.length()) password = jsonStringField(current, "pwd"); String configured = params.device_pwd; configured.trim(); if (!configured.length()) configured = "12345678"; bleLog(String("auth got len=") + password.length() + " expected len=" + configured.length() + (password == configured ? " MATCH" : " MISMATCH")); if (password == configured) { authenticated = true; notify("{\"ok\":true,\"cmd\":\"auth\"}"); } else { authenticated = false; notify("{\"ok\":false,\"cmd\":\"auth\",\"error\":\"invalid_password\"}"); } return; } { String configured = params.device_pwd; configured.trim(); if (configured.length() > 0 && !authenticated) { notify("{\"ok\":false,\"cmd\":\"" + command + "\",\"error\":\"not_authenticated\"}"); return; } } if (command == "get") { notify(flutterSettings(params)); return; } if (command == "set") { applyFlutterSet(current, params); jg01SaveActive(params); notify("{\"type\":\"ack\"}"); return; } notify(JG01SettingsApi::handle(current, params)); }
}
namespace JG01Ble {
bool isConnected() { return connected; }
String deviceName() { char name[32] = {}; Bluefruit.getName(name, sizeof(name)); return String(name); }
}