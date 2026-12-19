#pragma once

#include <Arduino.h>

// Servo pulse output on its own nRF52 PWM peripheral.
//
// - 1 MHz PWM clock: 1 us steps (the Arduino Servo library has 8 us steps at
//   a fixed 50 Hz).
// - Period 1 000 000 / servo_hz ticks (JG-01's 200..400 Hz).
// - The PWM plays its sequence in an endless hardware loop and reads the
//   pulse width from RAM by DMA at the start of every period. A new value is
//   only written to RAM, so the running period is never cut or restarted
//   (HardwarePWM::writePin restarts the sequence on every write, which at a
//   400 Hz control loop produced broken pulses).
class JG03ServoOut {
public:
  bool begin(uint8_t pin, int hz);
  void setHz(int hz);  // 200, 250, 300, 333 or 400; anything else -> 200
  void writeMicroseconds(uint16_t us);
  int hz() const { return _hz; }

private:
  NRF_PWM_Type* _pwm = nullptr;
  int _hz = 0;
  // EasyDMA buffer: one value per PWM channel (individual decoder mode).
  volatile uint16_t _seq[4] = {0, 0, 0, 0};
};
