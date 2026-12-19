#include "JG03PwmIn.h"
#include <nrf_soc.h>

namespace JG03PwmIn {
namespace {

// TIMER0 belongs to the SoftDevice and TIMER2 CC[0] holds the bootloader
// version, so TIMER3 is used. It runs free at 1 MHz; 32-bit wraps after
// ~71 minutes and unsigned subtraction handles that.
NRF_TIMER_Type* const Timer = NRF_TIMER3;
// PPI channels 0..16 are free for the application with the S140 SoftDevice.
constexpr uint8_t PpiFirstChannel = 10;

struct Channel {
  uint8_t pin = 0;
  uint8_t cc = 0;                 // TIMER3 capture register used for this pin
  volatile uint32_t riseTicks = 0;
  volatile bool haveRise = false;
  volatile uint16_t widthUs = 1500;
  volatile uint32_t updatedUs = 0;
  // Diagnostics
  volatile uint32_t edges = 0;
  volatile uint32_t accepted = 0;
  volatile uint32_t lastRawWidth = 0;
  int gpioteChannel = -1;
  uint32_t ppiError = 0xFFFFFFFF;
};

Channel channels[2];

void handleEdge(Channel& c) {
  const uint32_t edgeTicks = Timer->CC[c.cc];  // time of the latest edge, set by hardware
  c.edges = c.edges + 1;
  if (digitalRead(c.pin)) {
    c.riseTicks = edgeTicks;
    c.haveRise = true;
    return;
  }
  if (!c.haveRise) return;
  c.haveRise = false;
  const uint32_t width = edgeTicks - c.riseTicks;
  c.lastRawWidth = width;
  if (width >= PulseMinUs && width <= PulseMaxUs) {
    c.widthUs = (uint16_t)width;
    c.updatedUs = micros();
    c.accepted = c.accepted + 1;
  }
}

void steerIsr() { handleEdge(channels[0]); }
void gainIsr() { handleEdge(channels[1]); }

bool connect(int index, uint8_t pin, voidFuncPtr isr) {
  Channel& c = channels[index];
  c.pin = pin;
  c.cc = (uint8_t)index;
  pinMode(pin, INPUT);
  // attachInterrupt(CHANGE) gives the pin its own GPIOTE channel in toggle
  // mode and returns that channel as a bit mask.
  const int mask = attachInterrupt(digitalPinToInterrupt(pin), isr, CHANGE);
  if (mask == 0) return false;
  const int gpioteChannel = __builtin_ctz((unsigned)mask);
  c.gpioteChannel = gpioteChannel;

  const uint8_t ppi = PpiFirstChannel + index;
  volatile void* event = &NRF_GPIOTE->EVENTS_IN[gpioteChannel];
  volatile void* task = &Timer->TASKS_CAPTURE[c.cc];
  c.ppiError = sd_ppi_channel_assign(ppi, event, task);
  if (c.ppiError == NRF_SUCCESS) c.ppiError = sd_ppi_channel_enable_set(1UL << ppi);
  if (c.ppiError != NRF_SUCCESS) {
    // SoftDevice not enabled: PPI registers may be written directly.
    NRF_PPI->CH[ppi].EEP = (uint32_t)event;
    NRF_PPI->CH[ppi].TEP = (uint32_t)task;
    NRF_PPI->CHENSET = 1UL << ppi;
  }
  return true;
}

}  // namespace

bool begin(uint8_t steerPin, uint8_t gainPin) {
  Timer->TASKS_STOP = 1;
  Timer->MODE = TIMER_MODE_MODE_Timer;
  Timer->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
  Timer->PRESCALER = 4;  // 16 MHz / 2^4 = 1 MHz -> 1 tick = 1 us
  Timer->TASKS_CLEAR = 1;
  Timer->TASKS_START = 1;

  const bool steerOk = connect(0, steerPin, steerIsr);
  const bool gainOk = connect(1, gainPin, gainIsr);
  return steerOk && gainOk;
}

void printDiagnostics(Stream& out) {
  for (int i = 0; i < 2; ++i) {
    const Channel& c = channels[i];
    out.print(i == 0 ? "PWMIN steer" : " | gain");
    out.print(" pin="); out.print(c.pin);
    out.print(" gpiote="); out.print(c.gpioteChannel);
    out.print(" ppi_err="); out.print(c.ppiError);
    out.print(" edges="); out.print(c.edges);
    out.print(" ok="); out.print(c.accepted);
    out.print(" raw="); out.print(c.lastRawWidth);
    out.print(" level="); out.print(digitalRead(c.pin));
  }
  out.println();
}

void read(Pulse& steer, Pulse& gain) {
  noInterrupts();
  steer.widthUs = channels[0].widthUs;
  steer.updatedUs = channels[0].updatedUs;
  gain.widthUs = channels[1].widthUs;
  gain.updatedUs = channels[1].updatedUs;
  interrupts();
}

}  // namespace JG03PwmIn
