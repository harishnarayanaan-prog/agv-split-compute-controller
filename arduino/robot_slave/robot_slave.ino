/**
 * @file robot_slave.ino
 * @brief Arduino Uno hardware I/O bridge delegating protocol & safety logic to safety_controller.
 *
 * Wiring: ENA=D5, ENB=D6, IN1=D7, IN2=D8, IN3=D9, IN4=D10, ECHO=D11 (PCINT3), TRIG=D12
 * Timing: Uses non-blocking millis() loops and AVR PCINT0 echo timing (no pulseIn blocking
 *         stall during motor watchdog operation on hardware; pulseIn hook preserved for tests).
 */

#ifndef UNIT_TEST
#include <Arduino.h>
#endif

#include "safety_controller.h"

constexpr int ENA = 5;
constexpr int IN1 = 7;
constexpr int IN2 = 8;
constexpr int IN3 = 9;
constexpr int IN4 = 10;
constexpr int ENB = 6;
constexpr int TRIG = 12;
constexpr int ECHO = 11;
constexpr long kSerialBaud = 115200;
constexpr unsigned int kTrigSettleUs = 3;
constexpr unsigned int kTrigPulseUs = 10;

// Legacy aliases retained for host C++ safety tests.
const int STOP_CM = kStopCm;
const int MAX_PWM_ABS = kMaxPwmAbs;

unsigned long stopAt = 0;
unsigned long lastPing = 0;
bool moving = false;
FaultState fault = FAULT_NONE;
int dist = -1;
byte obstacleHits = 0;
byte sensorFaultHits = 0;
char buf[kCmdBufferSize];
byte n = 0;

#ifdef __AVR__
volatile unsigned long echo_rise_us = 0;
volatile unsigned long echo_pulse_us = 0;
volatile bool echo_high = false;
volatile bool echo_done = false;
bool sonar_waiting = false;
unsigned long trig_started_us = 0;

ISR(PCINT0_vect) {
  bool level = (PINB & _BV(PB3)) != 0;
  unsigned long now_us = micros();
  if (level && !echo_high) {
    echo_high = true;
    echo_rise_us = now_us;
  } else if (!level && echo_high) {
    echo_high = false;
    echo_pulse_us = now_us - echo_rise_us;
    echo_done = true;
  }
}

void triggerSonarPulse() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(kTrigSettleUs);
  noInterrupts();
  echo_high = false;
  echo_done = false;
  echo_pulse_us = 0;
  interrupts();
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(kTrigPulseUs);
  digitalWrite(TRIG, LOW);
  trig_started_us = micros();
  sonar_waiting = true;
}
#endif

void setMotor(int a, int b, int en, int spd) {
  int clamped = clampMotorPwm(spd);
  digitalWrite(a, clamped > 0 ? HIGH : LOW);
  digitalWrite(b, clamped < 0 ? HIGH : LOW);
  analogWrite(en, abs(clamped));
}

void drive(int l, int r) {
  setMotor(IN1, IN2, ENA, l * kLeftPolarity);
  setMotor(IN3, IN4, ENB, r * kRightPolarity);
}

void stopMotors() {
  drive(0, 0);
  moving = false;
}

int readCmBlockingFallback() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(kTrigSettleUs);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(kTrigPulseUs);
  digitalWrite(TRIG, LOW);
  unsigned long d = pulseIn(ECHO, HIGH, kEchoTimeoutUs);
  return pulseUsToCm(d);
}

void applyPingResult(int cm) {
  SafetyState st{stopAt, lastPing, moving, fault, dist, obstacleHits, sensorFaultHits};
  bool halt_now = updateSafetyFromPing(&st, cm);
  fault = st.fault;
  dist = st.dist_cm;
  obstacleHits = st.obstacle_hits;
  sensorFaultHits = st.sensor_fault_hits;
  if (halt_now) {
    stopMotors();
  }
}

void handleLine() {
  buf[n] = '\0';
  if (n == 0) return;

  int reset_cm = (buf[0] == 'R' && buf[1] == '\0') ? readCmBlockingFallback() : dist;
  CommandOutcome outcome = evaluateCommand(buf, reset_cm, fault, dist);
  if (outcome.start_estop) {
    fault = FAULT_ESTOP;
  }
  if (outcome.request_reset) {
    dist = reset_cm;
    if (reset_cm >= kStopCm) {
      fault = FAULT_NONE;
      obstacleHits = 0;
      sensorFaultHits = 0;
    }
  }
  if (outcome.stop_motors) {
    stopMotors();
  }
  if (outcome.drive_motors) {
    stopAt = millis() + outcome.duration_ms;
    moving = true;
    drive(outcome.left_pwm, outcome.right_pwm);
  }
  if (outcome.reply[0] != '\0') {
    Serial.println(outcome.reply);
  }
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
#ifdef __AVR__
  PCICR |= _BV(PCIE0);
  PCMSK0 |= _BV(PCINT3);
#endif
  Serial.begin(kSerialBaud);
  stopMotors();
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') {
      handleLine();
      n = 0;
    } else if (ch != '\r') {
      if (n < sizeof(buf) - 1) {
        buf[n++] = ch;
      } else {
        stopMotors();
        n = 0;
        while (Serial.available() && Serial.read() != '\n') {
        }
        Serial.println("ERR,OVERFLOW");
      }
    }
  }

  unsigned long now = millis();
#ifdef __AVR__
  if (sonar_waiting) {
    bool finished = false;
    unsigned long captured = 0;
    noInterrupts();
    if (echo_done) {
      finished = true;
      captured = echo_pulse_us;
      echo_done = false;
    }
    interrupts();
    if (finished) {
      sonar_waiting = false;
      applyPingResult(pulseUsToCm(captured));
    } else if (micros() - trig_started_us >= kEchoTimeoutUs) {
      sonar_waiting = false;
      applyPingResult(-1);
    }
  } else if (now - lastPing >= kPingIntervalMs) {
    lastPing = now;
    triggerSonarPulse();
  }
#else
  if (now - lastPing >= kPingIntervalMs) {
    lastPing = now;
    applyPingResult(readCmBlockingFallback());
  }
#endif

  if (moving && static_cast<long>(now - stopAt) >= 0) {
    stopMotors();
  }
}
