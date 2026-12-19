#include <Arduino.h>
#include <Wire.h>
#include "JG01Ble.h"
#include "JG01SettingsStore.h"
#include "JG03Control.h"
#include "JG03ServoOut.h"
#include "JG03PwmIn.h"

namespace {
constexpr uint8_t ImuAddress = 0x6A;
constexpr uint8_t WhoAmIRegister = 0x0F;
constexpr uint8_t WhoAmIValue = 0x6A;
constexpr uint8_t Ctrl1XlRegister = 0x10;
constexpr uint8_t Ctrl2GRegister = 0x11;
constexpr uint8_t Ctrl3CRegister = 0x12;
constexpr uint8_t OutTempLRegister = 0x20;  // temp, gyro xyz, accel xyz: 14 bytes

// 833 Hz output rate for both, faster than the 400 Hz control loop.
constexpr uint8_t Ctrl1XlValue = 0x78;  // 833 Hz, +-4 g
constexpr uint8_t Ctrl2GValue = 0x78;   // 833 Hz, +-1000 dps
constexpr uint8_t Ctrl3CValue = 0x44;   // BDU + register auto-increment
constexpr float AccelScaleMs2 = 0.000122f * 9.80665f;  // 0.122 mg/LSB -> m/s^2
constexpr float GyroScaleDps = 0.035f;                 // 35 mdps/LSB
constexpr float TemperatureOffsetC = 25.0f;

constexpr uint8_t ControlInputPin = D0;
constexpr uint8_t GainInputPin = D1;
constexpr uint8_t ServoOutputPin = D2;

// Same signal timeout as JG-01 (pulse range 800..2200 us is in JG03PwmIn).
constexpr uint32_t RcTimeoutUs = 100000;

constexpr uint32_t SerialPeriodMs = 200;

// DEBUG: true = gyro correction off (treated as gain channel at 1000 us), so
// the servo only follows the receiver. For finding where servo jitter comes from.
constexpr bool DebugForceGyroOff = false;

JG03ServoOut servoOutput;
JG01ControlParams jg01Params;


uint32_t nextLoopUs = 0;
uint32_t nextSerialAt = 0;
uint32_t nextImuRetryAt = 0;
uint32_t loopMaxUs = 0;
uint16_t steerMinUs = 0xFFFF, steerMaxUs = 0;  // raw steering input range per CSV line
bool imuReady = false;

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(ImuAddress);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t *buffer, size_t length) {
  Wire1.beginTransmission(ImuAddress);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) {
    return false;
  }

  const size_t received = Wire1.requestFrom(ImuAddress, length);
  if (received != length) {
    while (Wire1.available()) {
      Wire1.read();
    }
    return false;
  }

  for (size_t i = 0; i < length; ++i) {
    buffer[i] = Wire1.read();
  }
  return true;
}

int16_t toInt16(uint8_t low, uint8_t high) {
  return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
}

bool initializeImu() {
  uint8_t whoAmI = 0;
  if (!readRegisters(WhoAmIRegister, &whoAmI, 1)) {
    return false;
  }

  if (whoAmI != WhoAmIValue) {
    Serial.print("IMU WHO_AM_I unexpected: 0x");
    Serial.println(whoAmI, HEX);
    return false;
  }

  return writeRegister(Ctrl1XlRegister, Ctrl1XlValue) &&
         writeRegister(Ctrl2GRegister, Ctrl2GValue) &&
         writeRegister(Ctrl3CRegister, Ctrl3CValue);
}

// One 14-byte I2C read: temperature, gyro and accelerometer.
// Accelerometer in m/s^2 and gyro in deg/s, the same units JG-01 uses.
bool readImu(float &ax, float &ay, float &az, float &gx, float &gy,
             float &gz, float &temperature) {
  uint8_t raw[14] = {};
  if (!readRegisters(OutTempLRegister, raw, sizeof(raw))) {
    return false;
  }

  temperature = TemperatureOffsetC + toInt16(raw[0], raw[1]) / 256.0f;
  gx = toInt16(raw[2], raw[3]) * GyroScaleDps;
  gy = toInt16(raw[4], raw[5]) * GyroScaleDps;
  gz = toInt16(raw[6], raw[7]) * GyroScaleDps;
  ax = toInt16(raw[8], raw[9]) * AccelScaleMs2;
  ay = toInt16(raw[10], raw[11]) * AccelScaleMs2;
  az = toInt16(raw[12], raw[13]) * AccelScaleMs2;
  return true;
}

// Like JG-01 calibrateImu(): if the car is standing still at boot, take the
// accelerometer reading as the zero point for the lateral acceleration term
// (acc_lat_multip). Gives up after ~3 s and then runs without it.
void calibrateAccel() {
  constexpr int Samples = 20;
  constexpr int IntervalMs = 25;
  constexpr float AccelThreshold = 0.10f;  // m/s^2 change between samples
  constexpr float GyroThreshold = 2.0f;    // deg/s
  const uint32_t start = millis();
  while (millis() - start < 3000) {
    float sx = 0, sy = 0, sz = 0, sgz = 0, lastX = 0, lastY = 0, lastZ = 0, maxDelta = 0, maxGyro = 0;
    bool ok = true;
    for (int i = 0; i < Samples && ok; ++i) {
      float ax, ay, az, gx, gy, gz, t;
      ok = readImu(ax, ay, az, gx, gy, gz, t);
      if (!ok) break;
      if (i > 0) {
        maxDelta = max(maxDelta, fabsf(ax - lastX));
        maxDelta = max(maxDelta, fabsf(ay - lastY));
        maxDelta = max(maxDelta, fabsf(az - lastZ));
      }
      maxGyro = max(maxGyro, fabsf(gz));
      lastX = ax; lastY = ay; lastZ = az;
      sx += ax; sy += ay; sz += az; sgz += gz;
      delay(IntervalMs);
    }
    if (ok && maxDelta <= AccelThreshold && maxGyro <= GyroThreshold) {
      JG03Control::setAccelCalibration(sx / Samples, sy / Samples, sz / Samples);
      JG03Control::setGyroBias(sgz / Samples);
      Serial.print("ACC_GYRO_CALIBRATED gz_bias_dps=");
      Serial.println(sgz / Samples, 2);
      return;
    }
  }
  Serial.println("ACC_CALIBRATION_SKIPPED (not still)");
}

void readRcInputs(JG03Control::Inputs &in) {
  JG03PwmIn::Pulse steer, gain;
  JG03PwmIn::read(steer, gain);
  const uint32_t now = micros();
  in.steerUs = steer.widthUs;
  in.gainUs = gain.widthUs;
  in.steerValid = steer.updatedUs != 0 && now - steer.updatedUs <= RcTimeoutUs;
  in.gainValid = gain.updatedUs != 0 && now - gain.updatedUs <= RcTimeoutUs;
}

void printStatus(const JG03Control::Inputs &in, const JG03Control::Outputs &o,
                 float gx, float gy, float temperature) {
  Serial.print(millis());
  Serial.print(',');
  Serial.print(in.steerUs);
  Serial.print(',');
  Serial.print(in.gainUs);
  Serial.print(',');
  Serial.print((in.steerValid ? 1 : 0) + (in.gainValid ? 2 : 0));
  Serial.print(',');
  Serial.print(in.ax, 3);
  Serial.print(',');
  Serial.print(in.ay, 3);
  Serial.print(',');
  Serial.print(in.az, 3);
  Serial.print(',');
  Serial.print(gx, 2);
  Serial.print(',');
  Serial.print(gy, 2);
  Serial.print(',');
  Serial.print(in.gz, 2);
  Serial.print(',');
  Serial.print(o.yawRateFilt, 2);
  Serial.print(',');
  Serial.print(temperature, 1);
  Serial.print(',');
  Serial.print(o.servoUs);
  Serial.print(',');
  Serial.print(o.corr, 1);
  Serial.print(',');
  Serial.print(o.normSteering, 3);
  Serial.print(',');
  Serial.print(o.driftValue, 2);
  Serial.print(',');
  Serial.print(loopMaxUs);
  Serial.print(',');
  Serial.print(steerMinUs);
  Serial.print(',');
  Serial.println(steerMaxUs);
}
} // namespace

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);
  // Wait up to 3 s for the serial monitor so the SETUP lines are not lost.
  while (!Serial && millis() < 10000) delay(10);  // debug: wait up to 10 s for the monitor
  delay(100);
  Serial.println("BOOT");

  Serial.println("SETUP 1 store");
  jg01StoreBegin();
  jg01LoadActive(jg01Params);
  Serial.println("SETUP 2 ble");
  JG01Ble::begin(jg01Params);
  Serial.println("SETUP 3 rc+servo");

  // After BLE: the hardware pulse capture is wired through the SoftDevice.
  if (!JG03PwmIn::begin(ControlInputPin, GainInputPin)) {
    Serial.println("PWM_IN_INIT_ERROR");
  }

  if (!servoOutput.begin(ServoOutputPin, jg01Params.servo_hz)) {
    Serial.println("SERVO_PWM_INIT_ERROR");
  }

  Serial.println("SETUP 4 imu");
  // Debug: green LED (active low) on while the IMU is being set up.
  pinMode(LED_GREEN, OUTPUT);
  digitalWrite(LED_GREEN, LOW);
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  // The IMU is powered from this pin (P1.08). Like Seeed's LSM6DS3 library,
  // use high drive: with standard drive the voltage sags, the IMU does not
  // start and the I2C bus stays stuck, so Wire1 waits forever.
  NRF_P1->PIN_CNF[8] = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
                       (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos) |
                       (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos) |
                       (GPIO_PIN_CNF_DRIVE_H0H1 << GPIO_PIN_CNF_DRIVE_Pos) |
                       (GPIO_PIN_CNF_SENSE_Disabled << GPIO_PIN_CNF_SENSE_Pos);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  delay(50);
  Serial.println("SETUP 4a imu powered");
  Wire1.begin();
  Wire1.setClock(400000);
  Serial.println("SETUP 4b wire1 ok");

  imuReady = initializeImu();
  if (imuReady) {
    Serial.println("IMU_READY");
    delay(50);  // let the new output rate settle
    calibrateAccel();
  } else {
    Serial.println("IMU_INIT_ERROR");
    nextImuRetryAt = millis() + 1000;
  }

  Serial.println("time_ms,control_us,gain_us,rc_valid,ax_ms2,ay_ms2,az_ms2,gx_dps,gy_dps,gz_dps,yaw_rate_dps,temp_c,servo_us,corr_us,steer_norm,drift,loop_max_us,steer_min_us,steer_max_us");
  JG03Control::reset();
  Serial.println("SETUP DONE");
  digitalWrite(LED_GREEN, HIGH);
  nextLoopUs = micros();
  nextSerialAt = millis();
}

void loop() {
  static bool firstLoop = true;
  if (firstLoop) { firstLoop = false; Serial.println("LOOP START"); }
  JG01Ble::loop(jg01Params);
  const uint32_t now = millis();
  // LED: 1 Hz heartbeat while loop() runs, 5 Hz in EPA settings mode.
  // Steady LED = loop stalled.
  digitalWrite(LED_BUILTIN, JG03Control::epaMode() ? (now / 100) % 2 : (now / 500) % 2);

  if (!imuReady && static_cast<int32_t>(now - nextImuRetryAt) >= 0) {
    imuReady = initializeImu();
    nextImuRetryAt = now + 1000;
    if (imuReady) {
      Serial.println("IMU_READY");
    }
  }

  const uint32_t startUs = micros();
  if (static_cast<int32_t>(startUs - nextLoopUs) < 0) {
    return;
  }
  nextLoopUs += JG03Control::LoopPeriodUs;
  // If we fell far behind (e.g. a long blocking call), do not try to catch up.
  if (static_cast<int32_t>(startUs - nextLoopUs) > static_cast<int32_t>(4 * JG03Control::LoopPeriodUs)) {
    nextLoopUs = startUs + JG03Control::LoopPeriodUs;
  }

  JG03Control::Inputs in;
  readRcInputs(in);
  if (DebugForceGyroOff) in.gainValid = false;
  if (in.steerUs < steerMinUs) steerMinUs = in.steerUs;
  if (in.steerUs > steerMaxUs) steerMaxUs = in.steerUs;

  float gx = 0.0f, gy = 0.0f, temperature = 0.0f;
  in.imuValid = imuReady && readImu(in.ax, in.ay, in.az, gx, gy, in.gz, temperature);

  const JG03Control::Outputs out = JG03Control::step(in, jg01Params);
  servoOutput.setHz(jg01Params.servo_hz);  // no-op unless servo_hz changed
  servoOutput.writeMicroseconds(out.servoUs);

  const uint32_t tookUs = micros() - startUs;
  if (tookUs > loopMaxUs) loopMaxUs = tookUs;

  if (static_cast<int32_t>(now - nextSerialAt) >= 0) {
    nextSerialAt = now + SerialPeriodMs;
    // DEBUG: active control parameters every 2 s.
    static uint8_t paramLineCounter = 0;
    if (++paramLineCounter >= 10) {
      paramLineCounter = 0;
      const JG01ControlParams &p = jg01Params;
      Serial.print("PARAMS gain="); Serial.print(p.gain, 3);
      Serial.print(" pid_p="); Serial.print(p.pid_p, 3);
      Serial.print(" pid_d="); Serial.print(p.pid_d, 3);
      Serial.print(" max_d_corr="); Serial.print(p.max_d_corr, 3);
      Serial.print(" corr_lp_hz="); Serial.print(p.corr_lp_hz, 1);
      Serial.print(" gyro_lp_hz="); Serial.print(p.gyro_lp_hz);
      Serial.print(" exp="); Serial.print(p.correction_exp, 2);
      Serial.print(" steering_prio="); Serial.print(p.steering_prio, 2);
      Serial.print(" thr/str="); Serial.print(p.steer_prio_thr, 2); Serial.print('/'); Serial.print(p.steer_prio_str, 2);
      Serial.print(" st2="); Serial.print(p.st_prio_2_th, 2); Serial.print('/'); Serial.print(p.st_prio_2_gain, 2);
      Serial.print(" rollmaxcorr="); Serial.print(p.rollmaxcorr);
      Serial.print(" acc_lat_multip="); Serial.print(p.acc_lat_multip, 2);
      Serial.print(" dd_mult="); Serial.print(p.dd_multiplier, 2);
      Serial.print(" orient="); Serial.print(p.imu_orientation);
      Serial.print(" epa="); Serial.print(p.epa_low_us); Serial.print('/'); Serial.print(p.epa_center_us); Serial.print('/'); Serial.print(p.epa_high_us);
      Serial.print(" gyro_off="); Serial.print(DebugForceGyroOff ? 1 : 0);
      Serial.print(" pre_shape_corr="); Serial.println(out.gyroCorrection, 1);
      JG03PwmIn::printDiagnostics(Serial);
    }
    if (!in.imuValid) {
      Serial.println("IMU_READ_ERROR");
    } else {
      printStatus(in, out, gx, gy, temperature);
    }
    loopMaxUs = 0;
    steerMinUs = 0xFFFF;
    steerMaxUs = 0;
  }
}
