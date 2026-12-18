#pragma once

#include <Arduino.h>
#include "JG01ControlParams.h"

namespace JG01SettingsApi {
String handle(const String& request, JG01ControlParams& params);
}