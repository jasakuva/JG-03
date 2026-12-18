#include "JG01Ble.h"
#include <bluefruit.h>
#include "JG01SettingsApi.h"

namespace {
constexpr char SERVICE_UUID[] = "7f2c0001-8f4d-4b6a-9b2a-0f5a6d7e0001";
constexpr char RX_UUID[] = "7f2c0002-8f4d-4b6a-9b2a-0f5a6d7e0001";
constexpr char TX_UUID[] = "7f2c0003-8f4d-4b6a-9b2a-0f5a6d7e0001";
constexpr char OTA_CONTROL_UUID[] = "7f2c0004-8f4d-4b6a-9b2a-0f5a6d7e0001";
constexpr char OTA_DATA_UUID[] = "7f2c0005-8f4d-4b6a-9b2a-0f5a6d7e0001";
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
void notify(const String& text) { if (!connected) return; if (text.length() <= 180) { tx.notify(text.c_str()); return; } for (size_t pos = 0; pos < text.length(); pos += 96) { String part = text.substring(pos, min(pos + 96, text.length())); String chunk = "{\"type\":\"chunk\",\"seq\":" + String(pos / 96) + ",\"last\":" + String(pos + 96 >= text.length() ? "true" : "false") + ",\"data\":\""; part.replace("\\", "\\\\"); part.replace("\"", "\\\""); chunk += part + "\"}"; tx.notify(chunk.c_str()); delay(20); } }
void onConnect(uint16_t) { connected = true; authenticated = false; }
void onDisconnect(uint16_t, uint8_t) { connected = false; authenticated = false; Bluefruit.Advertising.start(0); }
void onWrite(uint16_t, BLECharacteristic*, uint8_t* data, uint16_t len) { request = String((char*)data).substring(0, len); pending = true; }
void setupAdvertising() { Bluefruit.Advertising.addService(service); Bluefruit.ScanResponse.addName(); Bluefruit.Advertising.restartOnDisconnect(true); Bluefruit.Advertising.setInterval(32, 244); Bluefruit.Advertising.start(0); }
}
namespace JG01Ble {
void begin(JG01ControlParams& params) { active = &params; if (!params.device_pwd.length()) params.device_pwd = "12345678"; String name = params.device_ssid; if (!name.length()) name = "JG03"; Bluefruit.begin(); Bluefruit.setName(name.c_str()); Bluefruit.setTxPower(4); Bluefruit.Periph.setConnectCallback(onConnect); Bluefruit.Periph.setDisconnectCallback(onDisconnect); service.begin(); rx.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP); rx.setPermission(SECMODE_OPEN, SECMODE_OPEN); rx.setMaxLen(244); rx.setWriteCallback(onWrite); rx.begin(); tx.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY); tx.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS); tx.setMaxLen(244); tx.begin(); tx.write("{\"ok\":true,\"status\":\"ready\"}"); otaControl.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP); otaControl.setMaxLen(244); otaControl.begin(); otaData.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP); otaData.setMaxLen(244); otaData.begin(); setupAdvertising(); }
void loop(JG01ControlParams& params) { if (!pending) return; noInterrupts(); String current = request; request = ""; pending = false; interrupts(); const String command = jsonStringField(current, "cmd"); if (command == "auth") { String password = jsonStringField(current, "password"); if (!password.length()) password = jsonStringField(current, "pwd"); String configured = params.device_pwd; configured.trim(); if (!configured.length()) configured = "12345678"; if (password == configured) { authenticated = true; notify("{\"ok\":true,\"cmd\":\"auth\"}"); } else { authenticated = false; notify("{\"ok\":false,\"cmd\":\"auth\",\"error\":\"invalid_password\"}"); } return; } if (params.device_pwd.length() > 0 && !authenticated) { notify("{\"ok\":false,\"error\":\"not_authenticated\"}"); return; } notify(JG01SettingsApi::handle(current, params)); }
bool isConnected() { return connected; }
String deviceName() { char name[32] = {}; Bluefruit.getName(name, sizeof(name)); return String(name); }
}