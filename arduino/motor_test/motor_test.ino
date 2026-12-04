/**
 * @file motor_test.ino
 * @brief Non-blocking millis()-timed 4WD motor & polarity verification sketch (115200 baud).
 *
 * Safety: Elevate the chassis off the floor before flashing; cycles left/right pairs
 * and all 4 wheels at PWM 180 without ultrasonic obstacle sensing.
 */

#ifndef UNIT_TEST
#include <Arduino.h>
#endif

constexpr int kPinEna = 5;
constexpr int kPinIn1 = 7;
constexpr int kPinIn2 = 8;
constexpr int kPinIn3 = 9;
constexpr int kPinIn4 = 10;
constexpr int kPinEnb = 6;
constexpr int kTestPwm = 180;
constexpr unsigned long kRunDurationMs = 2000UL;
constexpr unsigned long kPauseDurationMs = 1000UL;
constexpr unsigned long kCyclePauseMs = 2000UL;
constexpr long kSerialBaud = 115200;

struct TestPhase {
  int left_pwm;
  int right_pwm;
  unsigned long duration_ms;
  const char* label;
};

const TestPhase kPhases[] = {
    {kTestPwm, 0, kRunDurationMs, "LEFT pair forward"},
    {0, 0, kPauseDurationMs, "pause"},
    {-kTestPwm, 0, kRunDurationMs, "LEFT pair backward"},
    {0, 0, kPauseDurationMs, "pause"},
    {0, kTestPwm, kRunDurationMs, "RIGHT pair forward"},
    {0, 0, kPauseDurationMs, "pause"},
    {0, -kTestPwm, kRunDurationMs, "RIGHT pair backward"},
    {0, 0, kPauseDurationMs, "pause"},
    {kTestPwm, kTestPwm, kRunDurationMs, "--- all 4 wheels forward ---"},
    {0, 0, kCyclePauseMs, "cycle pause"},
};
constexpr size_t kNumPhases = sizeof(kPhases) / sizeof(kPhases[0]);

size_t phase_idx = 0;
unsigned long phase_started_ms = 0;

void applyPair(int pin_a, int pin_b, int pin_en, int pwm) {
  digitalWrite(pin_a, pwm > 0 ? HIGH : LOW);
  digitalWrite(pin_b, pwm < 0 ? HIGH : LOW);
  analogWrite(pin_en, abs(pwm));
}

void startPhase(size_t idx, unsigned long now) {
  phase_idx = idx;
  phase_started_ms = now;
  const TestPhase& p = kPhases[idx];
  Serial.println(p.label);
  applyPair(kPinIn1, kPinIn2, kPinEna, p.left_pwm);
  applyPair(kPinIn3, kPinIn4, kPinEnb, p.right_pwm);
}

void setup() {
  pinMode(kPinEna, OUTPUT);
  pinMode(kPinEnb, OUTPUT);
  pinMode(kPinIn1, OUTPUT);
  pinMode(kPinIn2, OUTPUT);
  pinMode(kPinIn3, OUTPUT);
  pinMode(kPinIn4, OUTPUT);
  Serial.begin(kSerialBaud);
  startPhase(0, millis());
}

void loop() {
  unsigned long now = millis();
  if (now - phase_started_ms >= kPhases[phase_idx].duration_ms) {
    startPhase((phase_idx + 1) % kNumPhases, now);
  }
}
