#include "JG01SettingsApi.h"
#include "JG01SettingsStore.h"

namespace {
String field(const String& json, const char* name) {
  const String key = String("\"") + name + "\"";
  int at = json.indexOf(key); if (at < 0) return "";
  int colon = json.indexOf(':', at + key.length()); if (colon < 0) return "";
  int start = colon + 1; while (start < (int)json.length() && isspace((unsigned char)json[start])) ++start;
  if (start >= (int)json.length()) return "";
  if (json[start] == '"') {
    String out; bool escaped = false;
    for (int i = start + 1; i < (int)json.length(); ++i) {
      char c = json[i]; if (escaped) { out += c; escaped = false; }
      else if (c == '\\') escaped = true;
      else if (c == '"') return out;
      else out += c;
    }
    return "";
  }
  int end = start; while (end < (int)json.length() && json[end] != ',' && json[end] != '}') ++end;
  String out = json.substring(start, end); out.trim(); return out;
}
String esc(const String& in) { String out; for (size_t i = 0; i < in.length(); ++i) { char c = in[i]; if (c == '\\') out += "\\\\"; else if (c == '"') out += "\\\""; else out += c; } return out; }
String error(const String& cmd, const String& text) { return "{\"ok\":false,\"cmd\":\"" + esc(cmd) + "\",\"error\":\"" + esc(text) + "\"}"; }
String profileList() { String out = "["; for (int i = 0; i < JG01_PROFILE_COUNT; ++i) { if (i) out += ","; out += "{\"id\":" + String(i + 1) + ",\"name\":\"" + esc(jg01ProfileName(i)) + "\"}"; } return out + "]"; }
}

namespace JG01SettingsApi {
String handle(const String& request, JG01ControlParams& params) {
  const String cmd = field(request, "cmd");
  if (cmd == "get_info") return "{\"ok\":true,\"cmd\":\"get_info\",\"version\":\"JG03-JG01-port\",\"commit\":\"local\",\"branch\":\"feature-jg01\",\"dirty\":0,\"ble_name\":\"" + esc(params.device_ssid) + "\"}";
  if (cmd == "list_params") return "{\"ok\":true,\"cmd\":\"list_params\",\"params\":" + jg01ParamListJson(params) + "}";
  if (cmd == "get_param") { String name = field(request, "name"), value; float number = 0; if (jg01GetString(params, name, value)) return "{\"ok\":true,\"cmd\":\"get_param\",\"name\":\"" + esc(name) + "\",\"value\":\"" + esc(value) + "\"}"; if (jg01GetFloat(params, name, number)) return "{\"ok\":true,\"cmd\":\"get_param\",\"name\":\"" + esc(name) + "\",\"value\":" + String(number, 6) + "}"; return error(cmd, "unknown_parameter"); }
  if (cmd == "set_param" || cmd == "set_param_save") { String name = field(request, "name"), value = field(request, "value"), why; if (!jg01SetText(params, name, value, &why)) return error(cmd, why); bool saved = cmd == "set_param_save" ? jg01SaveActive(params) : true; if (!saved) return error(cmd, "save_failed"); return "{\"ok\":true,\"cmd\":\"" + cmd + "\",\"name\":\"" + esc(name) + "\"}"; }
  if (cmd == "set_params") {
    const int values = request.indexOf("\"values\"");
    const int start = values < 0 ? -1 : request.indexOf('{', values);
    const int end = start < 0 ? -1 : request.indexOf('}', start);
    if (start < 0 || end < 0) return error(cmd, "missing_values");
    String object = request.substring(start + 1, end);
    int pos = 0;
    int changed = 0;
    while (pos < (int)object.length()) {
      int nameStart = object.indexOf('"', pos);
      if (nameStart < 0) break;
      int nameEnd = object.indexOf('"', nameStart + 1);
      int colon = nameEnd < 0 ? -1 : object.indexOf(':', nameEnd + 1);
      if (nameEnd < 0 || colon < 0) return error(cmd, "invalid_values");
      int valueStart = colon + 1;
      while (valueStart < (int)object.length() && isspace((unsigned char)object[valueStart])) ++valueStart;
      int valueEnd = object.indexOf(',', valueStart);
      if (valueEnd < 0) valueEnd = object.length();
      String why;
      if (!jg01SetText(params, object.substring(nameStart + 1, nameEnd), object.substring(valueStart, valueEnd), &why)) return error(cmd, why);
      ++changed;
      pos = valueEnd + 1;
    }
    return "{\"ok\":true,\"cmd\":\"set_params\",\"changed\":" + String(changed) + "}";
  }
  if (cmd == "save_params") return jg01SaveActive(params) ? "{\"ok\":true,\"cmd\":\"save_params\",\"saved\":true}" : error(cmd, "save_failed");
  if (cmd == "get_profiles") return "{\"ok\":true,\"cmd\":\"get_profiles\",\"active\":" + String(jg01ActiveProfile() + 1) + ",\"profiles\":" + profileList() + "}";
  if (cmd == "get_profileinfo" || cmd == "get_profile_info") return "{\"ok\":true,\"cmd\":\"get_profileinfo\",\"active\":" + String(jg01ActiveProfile() + 1) + ",\"active_name\":\"" + esc(jg01ProfileName(jg01ActiveProfile())) + "\",\"count\":" + String(JG01_PROFILE_COUNT) + ",\"secondary\":" + String(jg01SecondaryProfile() + 1) + ",\"switch_channel\":" + String(jg01ProfileSwitchChannel()) + ",\"profiles\":" + profileList() + "}";
  if (cmd == "load_profile") { int index = field(request, "profile").toInt() - 1; if (!jg01SelectProfile(index, params)) return error(cmd, "invalid_profile"); return "{\"ok\":true,\"cmd\":\"load_profile\",\"active\":" + String(index + 1) + "}"; }
  if (cmd == "set_profile_name") { int index = field(request, "profile").toInt() - 1; if (!jg01SetProfileName(index, field(request, "name"))) return error(cmd, "invalid_profile"); return "{\"ok\":true,\"cmd\":\"set_profile_name\",\"profile\":" + String(index + 1) + "}"; }
  if (cmd == "set_profile_switch") { if (!jg01SetProfileSwitch(field(request, "secondary").toInt() - 1, field(request, "switch_channel").toInt())) return error(cmd, "invalid_switch_channel"); return "{\"ok\":true,\"cmd\":\"set_profile_switch\"}"; }
  if (cmd == "copy_profile") { int to = field(request, "to").toInt() - 1; if (to < 0 || to >= JG01_PROFILE_COUNT || !jg01CopyProfile(jg01ActiveProfile(), to)) return error(cmd, "copy_failed"); return "{\"ok\":true,\"cmd\":\"copy_profile\",\"to\":" + String(to + 1) + "}"; }
  if (cmd == "get_logging" || cmd == "start_logging" || cmd == "stop_logging") return "{\"ok\":true,\"cmd\":\"" + cmd + "\",\"running\":false,\"started_us\":0,\"dropped_samples\":0}";
  if (cmd == "enter_epa" || cmd == "exit_epa" || cmd == "get_epa" || cmd == "capture_epa" || cmd == "save_epa") return "{\"ok\":true,\"cmd\":\"" + cmd + "\",\"steer\":1500,\"throttle\":1500,\"steering_input\":1500,\"throttle_input\":1500,\"epa_low\":" + String(params.epa_low_us) + ",\"epa_center\":" + String(params.epa_center_us) + ",\"epa_high\":" + String(params.epa_high_us) + "}";
  if (cmd.startsWith("ota_")) return error(cmd, "ota_not_supported");
  if (cmd.startsWith("dual_servo")) return error(cmd, "dual_servo_not_available_on_current_hardware");
  return error(cmd, cmd.length() ? "unknown_cmd" : "missing_cmd");
}
}