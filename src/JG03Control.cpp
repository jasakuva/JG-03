#include "JG03Control.h"
#include <math.h>

namespace JG03Control {
namespace {

constexpr float RcMid = 1500.0f;
constexpr float RcMin = 1000.0f;
// Absolute safety limits for the servo pulse (also while EPA mode is on).
constexpr float ServoAbsMinUs = 800.0f;
constexpr float ServoAbsMaxUs = 2200.0f;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// First-order low-pass, same formula as JG-01 lpfilter (cutoff 0 = no filter).
// Unlike JG-01 it starts from the first sample instead of 0, so the servo does
// not sweep from 0 us at boot.
struct Lpf {
  float y = 0.0f;
  bool primed = false;
  float update(float x, float cutoffHz) {
    if (!primed) { y = x; primed = true; return y; }
    float k = 1.0f;
    if (cutoffHz > 0.0f) {
      const float o = 2.0f * PI * cutoffHz * LoopPeriodS;
      k = o / (o + 1.0f);
    }
    y += k * (x - y);
    return y;
  }
  void reset() { primed = false; y = 0.0f; }
};

// Backward difference per second, first call returns 0 (JG-01 derivative).
struct Derivative {
  float last = 0.0f;
  bool primed = false;
  float update(float x) {
    if (!primed) { last = x; primed = true; return 0.0f; }
    const float d = (x - last) / LoopPeriodS;
    last = x;
    return d;
  }
  void reset() { primed = false; last = 0.0f; }
};

// JG-01 DriftDetector: rises 1/s while the car yaws against the steering,
// falls 3/s otherwise, limited to 0..1.
struct DriftDetector {
  float value = 0.0f;
  float update(float steering, float yaw, float gain, float minSteer, float minYaw) {
    bool drifting;
    if (gain < 0) {
      drifting = (steering > minSteer && yaw < -minYaw) || (steering < -minSteer && yaw > minYaw);
    } else {
      drifting = (steering > minSteer && -yaw < -minYaw) || (steering < -minSteer && -yaw > minYaw);
    }
    value += drifting ? (1.0f * LoopPeriodS) : (-3.0f * LoopPeriodS);
    value = clampf(value, 0.0f, 1.0f);
    return value;
  }
};

// JG-01 RollingMaxAbsFloat: largest |value| in the last N samples and its age.
struct RollingMaxAbs {
  static constexpr int Capacity = 250;
  float values[Capacity] = {};
  uint32_t ids[Capacity] = {};
  int window = 0, index = 0, count = 0;
  uint32_t counter = 0;
  uint16_t bestAge = 0;
  void begin(int n) {
    window = n; index = 0; count = 0; counter = 0; bestAge = 0;
  }
  float update(float v) {
    values[index] = v;
    ids[index] = counter;
    if (++index >= window) index = 0;
    if (count < window) ++count;
    float bestAbs = -INFINITY, best = 0.0f;
    bestAge = 0;
    for (int i = 0; i < count; ++i) {
      if (values[i] != values[i]) continue;  // NaN
      const float a = fabsf(values[i]);
      if (a > bestAbs) { bestAbs = a; best = values[i]; bestAge = (uint16_t)(counter - ids[i]); }
    }
    ++counter;
    return best;
  }
};

// Reduces only the part of the correction that exceeds thresholdFraction of
// the calibrated steering span (JG-01 applySteeringSpanPriority).
float applySteeringSpanPriority(float correction, int epaLowUs, int epaHighUs,
                                float thresholdFraction, float reductionStrength) {
  const float fullSpanUs = (float)epaHighUs - (float)epaLowUs;
  if (fullSpanUs <= 0.0f || correction == 0.0f) return correction;
  thresholdFraction = clampf(thresholdFraction, 0.0f, 1.0f);
  reductionStrength = clampf(reductionStrength, 0.0f, 1.0f);
  const float thresholdUs = fullSpanUs * thresholdFraction;
  const float magnitudeUs = fabsf(correction);
  if (magnitudeUs <= thresholdUs || reductionStrength <= 0.0f) return correction;
  const float excessUs = magnitudeUs - thresholdUs;
  return copysignf(thresholdUs + excessUs * (1.0f - reductionStrength), correction);
}

// Multiplier that fades the correction near full steering lock
// (JG-01 steeringSpanPriorityMultiplier).
float steeringSpanPriorityMultiplier(float normalizedSteering, float threshold, float maxReduction) {
  const float span = clampf(fabsf(normalizedSteering), 0.0f, 1.0f);
  threshold = clampf(threshold, 0.0f, 1.0f);
  maxReduction = clampf(maxReduction, 0.0f, 1.0f);
  if (span <= threshold || threshold >= 1.0f || maxReduction <= 0.0f) return 1.0f;
  const float progress = (span - threshold) / (1.0f - threshold);
  return 1.0f - progress * maxReduction;
}

Lpf steerInLp, servoOutLp, gyroLp, derivativeLp, corrLp, accLatLp;
Lpf imuRateLp, imuAccXLp, imuAccYLp, imuAccZLp;
Derivative yawDerivative, steeringDerivative;
DriftDetector drift;
RollingMaxAbs rollingMaxCorr;
float lastCorrection = 0.0f;
float calX = 0.0f, calY = 0.0f, calZ = 0.0f;
bool calibrated = false;
float gyroBias = 0.0f;
volatile bool epaModeOn = false;
volatile uint16_t liveSteerIn = 1500;

}  // namespace

void applyOrientation(float rawX, float rawY, float rawZ, float rawGz, int orientation,
                      float& bodyX, float& bodyY, float& bodyZ, float& bodyGz) {
  switch (orientation) {
    case 1: bodyX = rawY;  bodyY = -rawX; bodyZ = rawZ;  bodyGz = rawGz;  break;
    case 2: bodyX = -rawX; bodyY = -rawY; bodyZ = rawZ;  bodyGz = rawGz;  break;
    case 3: bodyX = -rawY; bodyY = rawX;  bodyZ = rawZ;  bodyGz = rawGz;  break;
    case 4: bodyX = rawX;  bodyY = -rawY; bodyZ = -rawZ; bodyGz = -rawGz; break;
    case 5: bodyX = rawY;  bodyY = rawX;  bodyZ = -rawZ; bodyGz = -rawGz; break;
    case 6: bodyX = -rawX; bodyY = rawY;  bodyZ = -rawZ; bodyGz = -rawGz; break;
    case 7: bodyX = -rawY; bodyY = -rawX; bodyZ = -rawZ; bodyGz = -rawGz; break;
    case 0:
    default: bodyX = rawX; bodyY = rawY; bodyZ = rawZ; bodyGz = rawGz; break;
  }
}

void setAccelCalibration(float rawX, float rawY, float rawZ) {
  calX = rawX; calY = rawY; calZ = rawZ; calibrated = true;
}

void setGyroBias(float rawGz) { gyroBias = rawGz; }

void setEpaMode(bool on) { epaModeOn = on; }
bool epaMode() { return epaModeOn; }
uint16_t liveSteerInUs() { return liveSteerIn; }

void sanitizedEpa(const JG01ControlParams& p, int& low, int& center, int& high) {
  low = p.epa_low_us; center = p.epa_center_us; high = p.epa_high_us;
  if (!(low >= 800 && low < center && center < high && high <= 2200)) {
    low = 1100; center = 1500; high = 1900;
  }
}

void reset() {
  steerInLp.reset(); servoOutLp.reset(); gyroLp.reset(); derivativeLp.reset();
  corrLp.reset(); accLatLp.reset(); imuRateLp.reset(); imuAccXLp.reset();
  imuAccYLp.reset(); imuAccZLp.reset();
  yawDerivative.reset(); steeringDerivative.reset();
  drift = DriftDetector();
  rollingMaxCorr.begin(0);
  lastCorrection = 0.0f;
}

Outputs step(const Inputs& in, const JG01ControlParams& p) {
  Outputs o;
  int epaLow, epaCenter, epaHigh;
  sanitizedEpa(p, epaLow, epaCenter, epaHigh);

  // --- Receiver -----------------------------------------------------------
  float steerIn = in.steerValid ? (float)in.steerUs : RcMid;
  const float gainIn = in.gainValid ? (float)in.gainUs : RcMin;
  if (p.steer_in_reverse) steerIn = clampf(2.0f * epaCenter - steerIn, 1000.0f, 2000.0f);

  const float gain = clampf((gainIn - 1000.0f) / 1000.0f, 0.0f, 1.0f);
  o.gainInput = gain;

  steerIn = steerInLp.update(steerIn, (float)p.steer_in_lp_hz);
  o.steerInUs = steerIn;
  liveSteerIn = (uint16_t)lroundf(clampf(steerIn, 0.0f, 3000.0f));

  // SteeringMap: -1 at EPA low, 0 at center, +1 at EPA high.
  const float normSteering = steerIn > epaCenter
      ? (steerIn - epaCenter) / (float)(epaHigh - epaCenter)
      : -(epaCenter - steerIn) / (float)(epaCenter - epaLow);
  o.normSteering = normSteering;

  // --- IMU ----------------------------------------------------------------
  // imu_r_filt_hz / imu_a12_filt_hz / imu_a3_filt_hz were the SCH16T's own
  // filters in JG-01. The LSM6DS3 has no matching setting, so the same cutoff
  // is done here in software.
  float gyroDps = 0.0f, accLat = 0.0f;
  if (in.imuValid) {
    const float rgz = imuRateLp.update(in.gz - gyroBias, (float)p.imu_r_filt_hz);
    const float rax = imuAccXLp.update(in.ax, (float)p.imu_a12_filt_hz);
    const float ray = imuAccYLp.update(in.ay, (float)p.imu_a12_filt_hz);
    const float raz = imuAccZLp.update(in.az, (float)p.imu_a3_filt_hz);
    float bx, by, bz, bgz;
    applyOrientation(rax, ray, raz, rgz, p.imu_orientation, bx, by, bz, bgz);
    gyroDps = bgz;
    if (calibrated) {
      float cx, cy, cz, unused;
      applyOrientation(calX, calY, calZ, 0.0f, p.imu_orientation, cx, cy, cz, unused);
      accLat = bx - cx;  // JG-01: bodyAx - acc_lateral_setpoint
    }
  }
  const float accLatFilt = accLatLp.update(accLat, 20.0f);

  const float yawRateFilt = gyroLp.update(gyroDps, (float)p.gyro_lp_hz);           // P
  const float yawDerivFilt = derivativeLp.update(yawDerivative.update(gyroDps),
                                                 (float)p.derivative_lp_hz);       // D
  o.yawRateFilt = yawRateFilt;

  // --- Drift detector -> correction boost while drifting ------------------
  o.driftValue = drift.update(normSteering, yawRateFilt, p.gain, p.dd_min_steer, p.dd_min_yaw);
  const float driftMultiplier = 1.0f + (o.driftValue / 10.0f) * p.dd_multiplier;

  // --- PID (base gain x receiver gain) ------------------------------------
  const float gyroCorrection = driftMultiplier * p.gain * gain *
                               (p.pid_p * yawRateFilt + p.pid_d * yawDerivFilt);
  o.gyroCorrection = gyroCorrection;

  // --- Steering priority: fast stick movement reduces the correction ------
  float corr = gyroCorrection /
               (1.0f + (fabsf(steeringDerivative.update(normSteering)) / 2.0f) * p.steering_prio);

  // --- Expo (correction_exp), normalised so 150 us stays 150 us ------------
  if (corr != 0.0f) {
    corr = (corr > 0.0f ? 1.0f : -1.0f) * powf(fabsf(corr), p.correction_exp) *
           (150.0f / powf(150.0f, p.correction_exp));
  }

  // --- Steering-span priorities --------------------------------------------
  corr = applySteeringSpanPriority(corr, epaLow, epaHigh, p.steer_prio_thr, p.steer_prio_str);
  corr *= steeringSpanPriorityMultiplier(normSteering, p.st_prio_2_th, p.st_prio_2_gain);

  // --- Lateral acceleration term ------------------------------------------
  corr += clampf(accLatFilt * p.acc_lat_multip, -50.0f, 50.0f);

  // --- Slowdowns: peak hold (rollmaxcorr), low-pass (corr_lp_hz), slew
  //     limit per loop (max_d_corr) ----------------------------------------
  if (p.rollmaxcorr > 0) {
    const int window = p.rollmaxcorr > RollingMaxAbs::Capacity ? RollingMaxAbs::Capacity : p.rollmaxcorr;
    if (window != rollingMaxCorr.window) rollingMaxCorr.begin(window);
    const float maxCorr = rollingMaxCorr.update(corr);
    const float maxAge = (float)rollingMaxCorr.bestAge;
    const float rollMax = (float)p.rollmaxcorr;
    const float limit = rollMax * 0.6f;
    if (maxAge < limit) {
      corr = maxCorr;
    } else if (rollMax - limit > 0.0f) {
      const float w = clampf((maxAge - limit) / (rollMax - limit), 0.0f, 1.0f);
      corr = (1.0f - w) * maxCorr + w * corr;
    }
  }

  corr = corrLp.update(corr, p.corr_lp_hz);

  const float delta = corr - lastCorrection;
  if (fabsf(delta) > p.max_d_corr) {
    corr = lastCorrection + (delta > 0.0f ? p.max_d_corr : -p.max_d_corr);
  }
  lastCorrection = corr;
  o.corr = corr;

  // --- Output: steering + correction, EPA limits, output filter -----------
  float out = steerIn + corr;
  if (!epaModeOn) out = clampf(out, (float)epaLow, (float)epaHigh);
  out = servoOutLp.update(out, (float)p.steer_out_lp_hz);
  out = clampf(out, ServoAbsMinUs, ServoAbsMaxUs);
  o.servoUs = (uint16_t)lroundf(out);
  return o;
}

}  // namespace JG03Control
