#include <Arduino.h>
#include <Servo.h>
#include <Wire.h>
#include "JG01Ble.h"
#include "JG01SettingsStore.h"

namespace {
constexpr uint8_t ImuAddress = 0x6A;
constexpr uint8_t WhoAmIRegister = 0x0F;
constexpr uint8_t WhoAmIValue = 0x6A;
constexpr uint8_t Ctrl1XlRegister = 0x10;
constexpr uint8_t Ctrl2GRegister = 0x11;
constexpr uint8_t Ctrl3CRegister = 0x12;
constexpr uint8_t OutxLGRegister = 0x22;
constexpr uint8_t OutTempLRegister = 0x20;

constexpr uint8_t ControlInputPin = D0;
constexpr uint8_t GainInputPin = D1;
constexpr uint8_t ServoOutputPin = D2;

constexpr uint16_t RcMinUs = 1000;
constexpr uint16_t RcMaxUs = 2000;
constexpr uint16_t ServoCenterUs = 1500;
constexpr uint32_t RcTimeoutUs = 100000;
constexpr float YawCorrectionUsPerDps = 2.0f;

constexpr float AccelScaleG = 0.000061f;
constexpr float GyroScaleDps = 0.00875f;
constexpr float TemperatureOffsetC = 25.0f;
constexpr uint32_t ControlLoopPeriodMs = 5;
constexpr uint32_t SerialPeriodMs = 200;

Servo servoOutput;
JG01ControlParams jg01Params;

volatile uint32_t controlRiseUs = 0;
volatile uint32_t controlPulseUs = 0;
volatile uint32_t controlUpdatedUs = 0;
volatile uint32_t gainRiseUs = 0;
volatile uint32_t gainPulseUs = 0;
volatile uint32_t gainUpdatedUs = 0;

uint32_t nextSampleAt = 0;
uint32_t nextSerialAt = 0;
uint32_t nextImuRetryAt = 0;
bool imuReady = false;

void controlPwmIsr() {
  const uint32_t now = micros();
  if (digitalRead(ControlInputPin)) {
    controlRiseUs = now;
  } else if (controlRiseUs != 0) {
    controlPulseUs = now - controlRiseUs;
    controlUpdatedUs = now;
  }
}

void gainPwmIsr() {
  const uint32_t now = micros();
  if (digitalRead(GainInputPin)) {
    gainRiseUs = now;
  } else if (gainRiseUs != 0) {
    gainPulseUs = now - gainRiseUs;
    gainUpdatedUs = now;
  }
}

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

  return writeRegister(Ctrl1XlRegister, 0x60) &&
         writeRegister(Ctrl2GRegister, 0x60) &&
         writeRegister(Ctrl3CRegister, 0x44);
}

bool readImu(float &ax, float &ay, float &az, float &gx, float &gy,
             float &gz, float &temperature) {
  uint8_t raw[12] = {};
  uint8_t rawTemperature[2] = {};
  if (!readRegisters(OutxLGRegister, raw, sizeof(raw)) ||
      !readRegisters(OutTempLRegister, rawTemperature, sizeof(rawTemperature))) {
    return false;
  }

  const int16_t rawGx = toInt16(raw[0], raw[1]);
  const int16_t rawGy = toInt16(raw[2], raw[3]);
  const int16_t rawGz = toInt16(raw[4], raw[5]);
  const int16_t rawAx = toInt16(raw[6], raw[7]);
  const int16_t rawAy = toInt16(raw[8], raw[9]);
  const int16_t rawAz = toInt16(raw[10], raw[11]);
  const int16_t rawTemperatureValue = toInt16(rawTemperature[0], rawTemperature[1]);

  ax = rawAx * AccelScaleG;
  ay = rawAy * AccelScaleG;
  az = rawAz * AccelScaleG;
  gx = rawGx * GyroScaleDps;
  gy = rawGy * GyroScaleDps;
  gz = rawGz * GyroScaleDps;
  temperature = TemperatureOffsetC + rawTemperatureValue / 256.0f;
  return true;
}

void readRcInputs(uint16_t &controlUs, uint16_t &gainUs, bool &valid) {
  uint32_t localControlPulse;
  uint32_t localControlUpdated;
  uint32_t localGainPulse;
  uint32_t localGainUpdated;

  noInterrupts();
  localControlPulse = controlPulseUs;
  localControlUpdated = controlUpdatedUs;
  localGainPulse = gainPulseUs;
  localGainUpdated = gainUpdatedUs;
  interrupts();

  const uint32_t now = micros();
  valid = localControlPulse >= RcMinUs && localControlPulse <= RcMaxUs &&
          localGainPulse >= RcMinUs && localGainPulse <= RcMaxUs &&
          now - localControlUpdated <= RcTimeoutUs &&
          now - localGainUpdated <= RcTimeoutUs;

  controlUs = constrain(localControlPulse, RcMinUs, RcMaxUs);
  gainUs = constrain(localGainPulse, RcMinUs, RcMaxUs);
}

void printStatus(uint16_t controlUs, uint16_t gainUs, float yawRate,
                 uint16_t servoUs, bool rcValid, float ax, float ay, float az,
                 float gx, float gy, float gz, float temperature) {
  Serial.print(millis());
  Serial.print(',');
  Serial.print(controlUs);
  Serial.print(',');
  Serial.print(gainUs);
  Serial.print(',');
  Serial.print(rcValid ? 1 : 0);
  Serial.print(',');
  Serial.print(ax, 4);
  Serial.print(',');
  Serial.print(ay, 4);
  Serial.print(',');
  Serial.print(az, 4);
  Serial.print(',');
  Serial.print(gx, 3);
  Serial.print(',');
  Serial.print(gy, 3);
  Serial.print(',');
  Serial.print(gz, 3);
  Serial.print(',');
  Serial.print(yawRate, 3);
  Serial.print(',');
  Serial.print(temperature, 2);
  Serial.print(',');
  Serial.println(servoUs);
}
} // namespace

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);
  delay(100);
  Serial.println("BOOT");

  jg01StoreBegin();
  jg01LoadActive(jg01Params);
  JG01Ble::begin(jg01Params);

  pinMode(ControlInputPin, INPUT);
  pinMode(GainInputPin, INPUT);
  attachInterrupt(digitalPinToInterrupt(ControlInputPin), controlPwmIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(GainInputPin), gainPwmIsr, CHANGE);

  servoOutput.attach(ServoOutputPin, RcMinUs, RcMaxUs);
  servoOutput.writeMicroseconds(ServoCenterUs);

  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  delay(10);
  Wire1.begin();
  Wire1.setClock(400000);

  Serial.println("time_ms,control_us,gain_us,rc_valid,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,yaw_rate_dps,temp_c,servo_us");
  imuReady = initializeImu();
  if (imuReady) {
    Serial.println("IMU_READY");
  } else {
    Serial.println("IMU_INIT_ERROR");
    nextImuRetryAt = millis() + 1000;
  }
  nextSampleAt = millis();
  nextSerialAt = nextSampleAt;
}

void loop() {
  JG01Ble::loop(jg01Params);
  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  const uint32_t now = millis();

  if (!imuReady && static_cast<int32_t>(now - nextImuRetryAt) >= 0) {
    imuReady = initializeImu();
    nextImuRetryAt = now + 1000;
    if (imuReady) {
      Serial.println("IMU_READY");
    }
  }

  if (static_cast<int32_t>(now - nextSampleAt) < 0) {
    return;
  }
  nextSampleAt += ControlLoopPeriodMs;

  uint16_t controlUs = ServoCenterUs;
  uint16_t gainUs = RcMinUs;
  bool rcValid = false;
  readRcInputs(controlUs, gainUs, rcValid);

  float ax = 0.0f;
  float ay = 0.0f;
  float az = 0.0f;
  float gx = 0.0f;
  float gy = 0.0f;
  float gz = 0.0f;
  float temperature = 0.0f;
  const bool imuReadOk = imuReady && readImu(ax, ay, az, gx, gy, gz, temperature);

  const float gainInput = (gainUs - RcMinUs) /
                          static_cast<float>(RcMaxUs - RcMinUs);
  const float configuredGain = jg01Params.gain == 0.0f ? 1.0f : jg01Params.gain;
  const float correctionUs = gainInput * configuredGain * gz * YawCorrectionUsPerDps;
  uint16_t outputUs = ServoCenterUs;
  if (rcValid && imuReadOk) {
    outputUs = constrain(static_cast<int32_t>(controlUs + correctionUs),
                         RcMinUs, RcMaxUs);
  }
  servoOutput.writeMicroseconds(outputUs);

  if (!imuReadOk) {
    if (static_cast<int32_t>(now - nextSerialAt) >= 0) {
      Serial.println("IMU_READ_ERROR");
      nextSerialAt += SerialPeriodMs;
    }
    return;
  }

  if (static_cast<int32_t>(now - nextSerialAt) >= 0) {
    printStatus(controlUs, gainUs, gz, outputUs, rcValid, ax, ay, az, gx, gy,
                gz, temperature);
    nextSerialAt += SerialPeriodMs;
  }
}