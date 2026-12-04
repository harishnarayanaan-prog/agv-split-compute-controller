/**
 * @file robot_slave.ino
 * @brief Arduino Uno hardware I/O bridge delegating protocol & safety logic to safety_controller.
 *
 * Wiring: ENA=D5, ENB=D6, IN1=D7, IN2=D8, IN3=D9, IN4=D10, ECHO=D11, TRIG=D12
 * Serial Protocol (115200 baud, '\n'-terminated):
 *   P                      -> PONG
 *   M,<left>,<right>,<ms>  -> OK,M,<l>,<r>,<ms> | ERR,LATCHED | ERR,BAD_*
 *   S                      -> OK,S
 *   E                      -> OK,ESTOP
 *   R                      -> OK,RESET | ERR,RESET_BLOCKED
 *   D                      -> D,<cm>,<STATE>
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

// Legacy aliases retained so existing C++ host tests stay compatible.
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

int readCm() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long d = pulseIn(ECHO, HIGH, kEchoTimeoutUs);
  return pulseUsToCm(d);
}

void handleLine() {
  buf[n] = '\0';
  if (n == 0) return;

  int reset_cm = (buf[0] == 'R' && buf[1] == '\0') ? readCm() : dist;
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
  if (now - lastPing >= kPingIntervalMs) {
    lastPing = now;
    SafetyState st{stopAt, lastPing, moving, fault, dist, obstacleHits, sensorFaultHits};
    bool halt_now = updateSafetyFromPing(&st, readCm());
    fault = st.fault;
    dist = st.dist_cm;
    obstacleHits = st.obstacle_hits;
    sensorFaultHits = st.sensor_fault_hits;
    if (halt_now) {
      stopMotors();
    }
  }
  if (moving && static_cast<long>(now - stopAt) >= 0) {
    stopMotors();
  }
}
