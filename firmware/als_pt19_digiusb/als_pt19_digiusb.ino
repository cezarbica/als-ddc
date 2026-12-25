/*
 * ALS-PT19 Ambient Light Sensor over DigiUSB (Digispark / ATtiny85)
 *
 * Wiring:
 *   ALS-PT19 VCC -> Digispark 5V
 *   ALS-PT19 GND -> Digispark GND
 *   ALS-PT19 OUT -> Digispark P2 (ADC1)
 *
 * Anti-flicker sampling:
 *   Integrates continuous back-to-back ADC readings across a full 100 ms window.
 *   100 ms spans an exact integer number of AC mains light-ripple cycles for both
 *   50 Hz (100 Hz optical = 10 cycles) and 60 Hz (120 Hz optical = 12 cycles),
 *   as well as hundreds of LED PWM cycles, eliminating stroboscopic aliasing.
 *
 * Sends one newline-terminated ASCII "seq,val.tenths" frame every ~500 ms:
 *   seq        = wrapping 0..255 decimal counter
 *   val.tenths = oversampled 10-bit ADC average with 0.1 sub-LSB resolution (0.0..1023.0)
 */

#include <DigiUSB.h>

// Analog channel 1 == physical pin P2 on Digispark ATtiny85
const uint8_t ALS_ADC_CHANNEL = 1;

// 100 ms covers exactly 10 cycles of 100 Hz (50 Hz mains) and 12 cycles of 120 Hz (60 Hz mains)
const unsigned long INTEGRATION_WINDOW_MS = 100;

// Total period between transmitted frames in milliseconds
const unsigned long REPORT_INTERVAL_MS = 500;

uint8_t frameSeq = 0;

void setup() {
  // Keep P2 as pure high-impedance analog input (no pull-up)
  pinMode(2, INPUT);
  // Discard first ADC conversion after startup
  analogRead(ALS_ADC_CHANNEL);
  DigiUSB.begin();
}

static uint16_t readIntegratedLightTenths() {
  uint32_t sum = 0;
  uint16_t count = 0;
  unsigned long startMs = millis();

  // Sample continuously across the full 100 ms window (~500-800 ADC conversions)
  while ((millis() - startMs) < INTEGRATION_WINDOW_MS) {
    for (uint8_t i = 0; i < 8; i++) {
      sum += analogRead(ALS_ADC_CHANNEL);
      count++;
    }
    // Service V-USB every ~0.9 ms so USB host polling never stalls
    DigiUSB.refresh();
  }

  if (count == 0) {
    return (uint16_t)(analogRead(ALS_ADC_CHANNEL) * 10U);
  }
  // Return rounded 10x fixed-point value (0..10230 -> 0.0..1023.0)
  return (uint16_t)((sum * 10UL + (count / 2U)) / count);
}

void loop() {
  unsigned long cycleStartMs = millis();
  DigiUSB.refresh();

  uint16_t tenths = readIntegratedLightTenths();

  // Send ASCII "seq,whole.frac\n" (no float formatting bloat)
  DigiUSB.print((unsigned int)frameSeq++);
  DigiUSB.print(',');
  DigiUSB.print((unsigned int)(tenths / 10U));
  DigiUSB.print('.');
  DigiUSB.println((unsigned int)(tenths % 10U));

  unsigned long elapsed = millis() - cycleStartMs;
  if (elapsed < REPORT_INTERVAL_MS) {
    DigiUSB.delay(REPORT_INTERVAL_MS - elapsed);
  }
}
