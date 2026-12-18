#pragma once

#include <Arduino.h>
#include "JG01ControlParams.h"

namespace JG01Ble {
void begin(JG01ControlParams& params);
void loop(JG01ControlParams& params);
bool isConnected();
String deviceName();
}