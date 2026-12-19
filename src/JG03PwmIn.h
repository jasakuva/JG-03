#pragma once

#include <Arduino.h>

// RC pulse measurement with hardware timestamps.
//
// A plain pin interrupt that reads micros() is late by however long the BLE
// stack (SoftDevice, always the highest interrupt priority) keeps it waiting:
// tens to hundreds of microseconds, which is several degrees of servo jitter.
//
// Here every edge on the input pin makes the GPIOTE event fire, and PPI
// connects that event straight to a TIMER3 capture task, so the timer value is
// stored in hardware at the edge itself. The interrupt that follows only reads
// the stored value and checks whether the pin is now high (rising edge) or
// low (falling edge), so its own delay no longer matters as long as it runs
// before the next edge (at least 800 us later).
namespace JG03PwmIn {

constexpr uint32_t PulseMinUs = 800;
constexpr uint32_t PulseMaxUs = 2200;

// Call after Bluefruit.begin() (PPI is set up through the SoftDevice).
bool begin(uint8_t steerPin, uint8_t gainPin);

struct Pulse {
  uint16_t widthUs;     // last accepted pulse width
  uint32_t updatedUs;   // micros() when it was accepted, 0 = never
};

void read(Pulse& steer, Pulse& gain);

// DEBUG: one line per channel state (edge count, accepted pulses, last raw
// width, GPIOTE channel, PPI setup error).
void printDiagnostics(Stream& out);

}  // namespace JG03PwmIn
