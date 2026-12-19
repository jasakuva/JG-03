#include "JG03ServoOut.h"

namespace {
constexpr uint32_t OwnerToken = 0x3330474A;  // 'J' 'G' '0' '3'
// Bit 15 selects the edge polarity: set = pin high for the first <value>
// ticks of the period, then low (the same as HardwarePWM non-inverted).
constexpr uint16_t PolarityHighFirst = 0x8000;
NRF_PWM_Type* const Modules[] = {NRF_PWM0, NRF_PWM1, NRF_PWM2
#ifdef NRF_PWM3
                                 , NRF_PWM3
#endif
};

int validHz(int hz) {
  return (hz == 200 || hz == 250 || hz == 300 || hz == 333 || hz == 400) ? hz : 200;
}
}  // namespace

bool JG03ServoOut::begin(uint8_t pin, int hz) {
  // Reserve a whole PWM module so analogWrite() or other code cannot use it.
  // HwPWMx[i] drives NRF_PWMi.
  for (int i = 0; i < HWPWM_MODULE_NUM && !_pwm; ++i) {
    if (HwPWMx[i]->takeOwnership(OwnerToken)) _pwm = Modules[i];
  }
  if (!_pwm) return false;

  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);

  _hz = validHz(hz);
  _seq[0] = 1500 | PolarityHighFirst;
  _seq[1] = PolarityHighFirst;  // channels 1..3 not connected
  _seq[2] = PolarityHighFirst;
  _seq[3] = PolarityHighFirst;

  _pwm->PSEL.OUT[0] = g_ADigitalPinMap[pin];
  _pwm->PSEL.OUT[1] = 0xFFFFFFFFUL;  // disconnected
  _pwm->PSEL.OUT[2] = 0xFFFFFFFFUL;
  _pwm->PSEL.OUT[3] = 0xFFFFFFFFUL;
  _pwm->ENABLE = PWM_ENABLE_ENABLE_Enabled;
  _pwm->MODE = PWM_MODE_UPDOWN_Up;
  _pwm->PRESCALER = PWM_PRESCALER_PRESCALER_DIV_16;  // 1 MHz
  _pwm->COUNTERTOP = (uint16_t)(1000000UL / (uint32_t)_hz);
  _pwm->DECODER = (PWM_DECODER_LOAD_Individual << PWM_DECODER_LOAD_Pos) |
                  (PWM_DECODER_MODE_RefreshCount << PWM_DECODER_MODE_Pos);

  // Sequence 0 and 1 are the same one-period buffer; LOOPSDONE restarts
  // sequence 0, so playback runs forever without software.
  for (int s = 0; s < 2; ++s) {
    _pwm->SEQ[s].PTR = (uint32_t)_seq;
    _pwm->SEQ[s].CNT = 4;
    _pwm->SEQ[s].REFRESH = 0;
    _pwm->SEQ[s].ENDDELAY = 0;
  }
  _pwm->LOOP = 1;
  _pwm->SHORTS = PWM_SHORTS_LOOPSDONE_SEQSTART0_Msk;
  _pwm->TASKS_SEQSTART[0] = 1;
  return true;
}

void JG03ServoOut::setHz(int hz) {
  hz = validHz(hz);
  if (!_pwm || hz == _hz) return;
  _hz = hz;
  _pwm->COUNTERTOP = (uint16_t)(1000000UL / (uint32_t)hz);
}

void JG03ServoOut::writeMicroseconds(uint16_t us) {
  // Picked up by DMA at the start of the next PWM period.
  _seq[0] = (uint16_t)(us & 0x7FFF) | PolarityHighFirst;
}
