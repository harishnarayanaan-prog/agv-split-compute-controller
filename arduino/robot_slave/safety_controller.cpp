/**
 * @file safety_controller.cpp
 * @brief Deterministic ultrasonic fault latch and strict serial command evaluator.
 */

#include "safety_controller.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char* faultName(FaultState f) {
  switch (f) {
    case FAULT_OBSTACLE:
      return "FAULT_OBSTACLE";
    case FAULT_SENSOR:
      return "FAULT_SENSOR";
    case FAULT_ESTOP:
      return "FAULT_ESTOP";
    default:
      return "OK";
  }
}

int clampMotorPwm(int pwm) {
  if (pwm > kMaxPwmAbs) return kMaxPwmAbs;
  if (pwm < -kMaxPwmAbs) return -kMaxPwmAbs;
  return pwm;
}

bool parseStrictLong(const char* s, long* out) {
  if (!s || *s == '\0') return false;
  char* endp = nullptr;
  long val = strtol(s, &endp, 10);
  if (endp == s || *endp != '\0') return false;
  *out = val;
  return true;
}

int pulseUsToCm(unsigned long pulse_us) {
  if (pulse_us == 0) return -1;
  long cm = static_cast<long>(pulse_us * kHalfSpeedOfSoundCmPerUs);
  if (cm <= 0 || cm > kMaxValidCm) return -1;
  return static_cast<int>(cm);
}

bool updateSafetyFromPing(SafetyState* state, int cm) {
  if (cm < 0) {
    if (state->sensor_fault_hits < kMaxHitCounter) state->sensor_fault_hits++;
    state->obstacle_hits = 0;
    state->dist_cm = -1;
    if (state->sensor_fault_hits >= kSensorFaultHitsReq) {
      state->fault = FAULT_SENSOR;
      state->moving = false;
      return true;
    }
    return false;
  }

  state->sensor_fault_hits = 0;
  state->dist_cm = cm;
  if (cm < kStopCm) {
    if (state->obstacle_hits < kMaxHitCounter) state->obstacle_hits++;
    if (state->obstacle_hits >= kObstacleHitsReq) {
      state->fault = FAULT_OBSTACLE;
      state->moving = false;
      return true;
    }
  } else {
    state->obstacle_hits = 0;
  }
  return false;
}

static void initOutcome(CommandOutcome* out) {
  out->stop_motors = false;
  out->drive_motors = false;
  out->start_estop = false;
  out->request_reset = false;
  out->left_pwm = 0;
  out->right_pwm = 0;
  out->duration_ms = 0;
  out->reply[0] = '\0';
}

static bool parseMotorArgs(char* payload, long* l, long* r, long* dur) {
  char* a = strtok(payload, ",");
  char* b = strtok(nullptr, ",");
  char* c = strtok(nullptr, ",");
  char* extra = strtok(nullptr, ",");
  if (!a || !b || !c || extra != nullptr) return false;
  return parseStrictLong(a, l) && parseStrictLong(b, r) && parseStrictLong(c, dur);
}

CommandOutcome evaluateCommand(char* line_buf, int current_sonar_cm, FaultState current_fault,
                               int current_dist_cm) {
  CommandOutcome out;
  initOutcome(&out);
  if (line_buf == nullptr || line_buf[0] == '\0') return out;

  if (line_buf[0] == 'P' && line_buf[1] == '\0') {
    snprintf(out.reply, sizeof(out.reply), "PONG");
    return out;
  }
  if (line_buf[0] == 'S' && line_buf[1] == '\0') {
    out.stop_motors = true;
    snprintf(out.reply, sizeof(out.reply), "OK,S");
    return out;
  }
  if (line_buf[0] == 'E' && line_buf[1] == '\0') {
    out.stop_motors = true;
    out.start_estop = true;
    snprintf(out.reply, sizeof(out.reply), "OK,ESTOP");
    return out;
  }
  if (line_buf[0] == 'R' && line_buf[1] == '\0') {
    out.request_reset = true;
    if (current_sonar_cm >= kStopCm) {
      snprintf(out.reply, sizeof(out.reply), "OK,RESET");
    } else {
      out.stop_motors = true;
      snprintf(out.reply, sizeof(out.reply), "ERR,RESET_BLOCKED");
    }
    return out;
  }
  if (line_buf[0] == 'D' && line_buf[1] == '\0') {
    int reported = (current_fault == FAULT_SENSOR) ? -1 : current_dist_cm;
    snprintf(out.reply, sizeof(out.reply), "D,%d,%s", reported, faultName(current_fault));
    return out;
  }
  if (line_buf[0] == 'M' && line_buf[1] == ',') {
    if (current_fault != FAULT_NONE) {
      out.stop_motors = true;
      snprintf(out.reply, sizeof(out.reply), "ERR,LATCHED,%s", faultName(current_fault));
      return out;
    }
    long l = 0;
    long r = 0;
    long dur = 0;
    if (!parseMotorArgs(line_buf + 2, &l, &r, &dur)) {
      out.stop_motors = true;
      snprintf(out.reply, sizeof(out.reply), "ERR,BAD_ARGS");
      return out;
    }
    if (l < kMinSerialPwm || l > kMaxSerialPwm || r < kMinSerialPwm || r > kMaxSerialPwm) {
      out.stop_motors = true;
      snprintf(out.reply, sizeof(out.reply), "ERR,BAD_PWM");
      return out;
    }
    if (dur <= 0 || static_cast<unsigned long>(dur) > kMaxPulseMs) {
      out.stop_motors = true;
      snprintf(out.reply, sizeof(out.reply), "ERR,BAD_DUR");
      return out;
    }
    out.drive_motors = true;
    out.left_pwm = clampMotorPwm(static_cast<int>(l));
    out.right_pwm = clampMotorPwm(static_cast<int>(r));
    out.duration_ms = static_cast<unsigned long>(dur);
    snprintf(out.reply, sizeof(out.reply), "OK,M,%d,%d,%ld", out.left_pwm, out.right_pwm, dur);
    return out;
  }

  out.stop_motors = true;
  snprintf(out.reply, sizeof(out.reply), "ERR,UNKNOWN");
  return out;
}
