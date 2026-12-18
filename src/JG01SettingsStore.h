#pragma once

#include "JG01ControlParams.h"

constexpr int JG01_PROFILE_COUNT = 4;

void jg01StoreBegin();
void jg01LoadActive(JG01ControlParams& params);
bool jg01SaveActive(const JG01ControlParams& params);
bool jg01LoadProfile(int index, JG01ControlParams& params);
bool jg01SaveProfile(int index, const JG01ControlParams& params);
bool jg01CopyProfile(int from, int to);
int jg01ActiveProfile();
bool jg01SelectProfile(int index, JG01ControlParams& params);
String jg01ProfileName(int index);
bool jg01SetProfileName(int index, const String& name);
int jg01SecondaryProfile();
int jg01ProfileSwitchChannel();
bool jg01SetProfileSwitch(int secondary, int channel);