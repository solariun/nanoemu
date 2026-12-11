// arduinoEmu Mega example: Arduino Mega 2560 peripherals the Nano does not have
// (Timers 3..5, ADC8..15, INT4 on D2 and INT0 on D21, ports A..L), a table in
// far flash read with ELPM, and a few locals / structs for the Locals view.
#include <avr/pgmspace.h>

struct Sample {
  uint16_t raw;
  float volts;
  bool high;
};

volatile unsigned long d2_presses = 0, d21_presses = 0;
void onD2() { d2_presses++; }
void onD21() { d21_presses++; }

// Tables placed after the code (.fini7, the usual "far PROGMEM" idiom) so the F() strings stay
// below 64 KB; together they push the image past 64 KB, so they are read with ELPM (pgm_read_byte_far)
#define PROGMEM_FAR __attribute__((section(".fini7")))
const uint8_t far_table[30000] PROGMEM_FAR = {1, 2, 3, 4, 5, 6, 7, 8};
const uint8_t far_table2[30000] PROGMEM_FAR = {9, 8, 7, 6, 5, 4, 3, 2};
const uint8_t far_table3[30000] PROGMEM_FAR = {42};

static Sample measure(uint8_t pin) {
  Sample s;
  s.raw = analogRead(pin);
  s.volts = s.raw * (5.0f / 1023.0f);
  s.high = s.raw > 511;
  return s;
}

static uint8_t far_sum(uint8_t n) {
  uint8_t sum = 0;
  uint32_t base = pgm_get_far_address(far_table2);
  for (uint8_t i = 0; i < n; i++) sum += pgm_read_byte_far(base + i);
  return sum;
}

void setup() {
  Serial.begin(115200);
  pinMode(13, OUTPUT);
  for (int p = 22; p <= 29; p++) pinMode(p, OUTPUT); // port A: a running light
  pinMode(2, INPUT_PULLUP);
  pinMode(21, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), onD2, FALLING);
  attachInterrupt(digitalPinToInterrupt(21), onD21, FALLING);
  Serial.print(F("nanoemu Mega example, far table sum = "));
  Serial.println(far_sum(8));
  Serial.println(pgm_read_byte_far(pgm_get_far_address(far_table) + 3) + pgm_read_byte_far(pgm_get_far_address(far_table3)));
}

void loop() {
  static unsigned long last = 0;
  static uint8_t step = 0, fade = 0;
  unsigned long now = millis();
  if (now - last >= 250) {
    last = now;
    step = (step + 1) & 7;
    PORTA = 1 << step;
    digitalWrite(13, !digitalRead(13));
    Sample a0 = measure(A0), a8 = measure(A8);
    Serial.print(F("t="));
    Serial.print(now);
    Serial.print(F("ms A0="));
    Serial.print(a0.volts, 2);
    Serial.print(F("V A8="));
    Serial.print(a8.volts, 2);
    Serial.print(F("V D2="));
    Serial.print(d2_presses);
    Serial.print(F(" D21="));
    Serial.println(d21_presses);
  }
  analogWrite(5, fade);        // Timer3 OC3A
  analogWrite(6, 64);          // Timer4 OC4A
  analogWrite(44, 255 - fade); // Timer5 OC5C (not emulated: shows as a plain output)
  analogWrite(45, 128);        // Timer5 OC5B
  analogWrite(46, 192);        // Timer5 OC5A
  fade += 5;
  delay(10);
}
