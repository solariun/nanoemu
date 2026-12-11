// Arduino Zero / Genuino Zero example for arduinoemu: blink, serial echo and println, analogRead, PWM, millis and
// a pin interrupt. examples/due/due.ino is the same sketch for the Arduino Due.
struct Sample {
  uint16_t raw;
  float volts;
  bool high;
};

static const uint32_t PERIOD_MS = 100;
static const uint8_t PWM_PIN = 9, BUTTON_PIN = 2;
static const uint8_t DUTY_QUARTER = 64;     // of 255
static const float VREF = 3.3f;
static const uint16_t ADC_MAX = 1023;

volatile uint32_t presses = 0;
uint32_t last = 0;
bool led = false;

void on_press() { presses++; }

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), on_press, FALLING);
  analogWrite(PWM_PIN, DUTY_QUARTER);
  Serial.println("ready");
}

void loop() {
  while (Serial.available()) {
    int c = Serial.read();
    Serial.print("echo:");
    Serial.println((char)c);
  }
  uint32_t now = millis();
  if (now - last >= PERIOD_MS) {
    last = now;
    Sample a0;
    a0.raw = analogRead(A0);
    a0.volts = a0.raw * VREF / ADC_MAX;
    a0.high = a0.raw > ADC_MAX / 2;
    led = !led;
    digitalWrite(LED_BUILTIN, led ? HIGH : LOW);
    Serial.print("t=");
    Serial.print(now);
    Serial.print(" a0=");
    Serial.print(a0.raw);
    Serial.print(" v=");
    Serial.print(a0.volts, 2);
    Serial.print(a0.high ? " high" : " low");
    Serial.print(" presses=");
    Serial.println(presses);
  }
}
