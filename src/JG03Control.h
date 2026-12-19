#pragma once

#include <Arduino.h>
#include "JG01ControlParams.h"

// JG-01's control chain (rc_drift_gyro_01.ino, controlTask) ported to JG-03.
// Parameter names and meanings are the same as in JG-01, because the JasaGyro
// mobile app uses them as its API. Hardware access stays in main.cpp; this
// module only does the math, so it can also be checked on a PC.
namespace JG03Control {

// Same loop period as JG-01 (2.5 ms = 400 Hz). Several parameters are defined
// per loop step (max_d_corr, rollmaxcorr), so keeping the same rate keeps
// their meaning the same as in JG-01.
constexpr uint32_t LoopPeriodUs = 2500;
constexpr float LoopPeriodS = LoopPeriodUs * 1e-6f;

struct Inputs {
  uint16_t steerUs = 1500;   // raw receiver pulse
  uint16_t gainUs = 1000;    // raw receiver pulse
  bool steerValid = false;   // false -> 1500 us (as JG-01)
  bool gainValid = false;    // false -> 1000 us = gyro off (as JG-01)
  bool imuValid = false;     // false -> no gyro correction
  float ax = 0, ay = 0, az = 0;  // sensor frame, m/s^2 (JG-01 units)
  float gz = 0;                  // sensor frame, deg/s
};

struct Outputs {
  uint16_t servoUs = 1500;
  float steerInUs = 1500;    // filtered steering input (used by EPA capture)
  float normSteering = 0;
  float gainInput = 0;       // receiver gain 0..1
  float yawRateFilt = 0;     // body-frame yaw rate after filters, deg/s
  float gyroCorrection = 0;  // PID output before the shaping stages, us
  float corr = 0;            // final correction added to steering, us
  float driftValue = 0;
};

void reset();
Outputs step(const Inputs& in, const JG01ControlParams& p);

// Same eight mounting options as JG-01 (applyImuOrientation).
void applyOrientation(float rawX, float rawY, float rawZ, float rawGz, int orientation,
                      float& bodyX, float& bodyY, float& bodyZ, float& bodyGz);

// Accelerometer rest offsets in the sensor frame (m/s^2), measured at boot.
// The lateral-acceleration term (acc_lat_multip) uses them as its zero point.
void setAccelCalibration(float rawX, float rawY, float rawZ);

// Gyro Z zero-rate offset in deg/s (sensor frame), measured at boot while
// still. The LSM6DS3 has a bias of a few deg/s, which would otherwise give a
// constant correction (JG-01's SCH16T did not need this).
void setGyroBias(float rawGz);

// EPA settings mode (app: enter_epa / exit_epa). While on, the output is not
// clamped to the EPA limits, so the end points can be found and captured.
void setEpaMode(bool on);
bool epaMode();
uint16_t liveSteerInUs();

// The EPA values the control chain really uses: falls back to 1100/1500/1900
// if the stored values are not in low < center < high order.
void sanitizedEpa(const JG01ControlParams& p, int& low, int& center, int& high);

}  // namespace JG03Control
