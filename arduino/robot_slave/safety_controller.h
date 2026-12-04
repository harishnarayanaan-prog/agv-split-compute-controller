/**
 * @file safety_controller.h
 * @brief Hardware-independent safety latch and serial protocol parser for robot_slave.
 */

#ifndef ROBOT_SLAVE_SAFETY_CONTROLLER_H_
#define ROBOT_SLAVE_SAFETY_CONTROLLER_H_

#include <stddef.h>
#include <stdint.h>

enum FaultState {
  FAULT_NONE = 0,
  FAULT_OBSTACLE = 1,
  FAULT_SENSOR = 2,
  FAULT_ESTOP = 3
};

constexpr int kLeftPolarity = 1;   // Set -1 if left wheels spin backwards.
constexpr int kRightPolarity = 1;  // Set -1 if right wheels spin backwards.
constexpr int kStopCm = 20;
constexpr int kMaxValidCm = 400;
constexpr int kMaxPwmAbs = 175;  // Caps RMS voltage on 6 V BO motors on 3S 18650 via L298N.
constexpr unsigned long kMaxPulseMs = 500UL;
constexpr unsigned long kPingIntervalMs = 60UL;
constexpr unsigned long kEchoTimeoutUs = 25000UL;
constexpr double kHalfSpeedOfSoundCmPerUs = 0.0343 / 2.0;
constexpr int kMinSerialPwm = -255;
constexpr int kMaxSerialPwm = 255;
constexpr uint8_t kMaxHitCounter = 10;
constexpr uint8_t kObstacleHitsReq = 2;
constexpr uint8_t kSensorFaultHitsReq = 3;
constexpr size_t kCmdBufferSize = 48;

struct SafetyState {
  unsigned long stop_at_ms;
  unsigned long last_ping_ms;
  bool moving;
  FaultState fault;
  int dist_cm;
  uint8_t obstacle_hits;
  uint8_t sensor_fault_hits;
};

struct CommandOutcome {
  bool stop_motors;
  bool drive_motors;
  bool start_estop;
  bool request_reset;
  int left_pwm;
  int right_pwm;
  unsigned long duration_ms;
  char reply[48];
};

const char* faultName(FaultState f);
int clampMotorPwm(int pwm);
bool parseStrictLong(const char* s, long* out);
int pulseUsToCm(unsigned long pulse_us);
bool updateSafetyFromPing(SafetyState* state, int cm);
CommandOutcome evaluateCommand(char* line_buf, int current_sonar_cm, FaultState current_fault,
                               int current_dist_cm);

#endif  // ROBOT_SLAVE_SAFETY_CONTROLLER_H_
