#define UNIT_TEST
#include "arduino_mock.h"
#include "../arduino/robot_slave/robot_slave.ino"

#include <cstdlib>
#include <iostream>
#include <string>

static void check_eq(const std::string& got, const std::string& want, const char* label) {
  if (got != want) {
    std::cerr << "FAIL [" << label << "]: expected=" << want << " got=" << got << "\n";
    std::exit(1);
  }
}

static void check_true(bool cond, const char* label) {
  if (!cond) {
    std::cerr << "FAIL [" << label << "]: condition evaluated false\n";
    std::exit(1);
  }
}

static void reset_env(unsigned long pulse_us = 5000) {
  auto& st = mock_state();
  st = MockArduinoState();
  st.mock_pulse_us = pulse_us;
  moving = false;
  fault = FAULT_NONE;
  dist = -1;
  obstacleHits = 0;
  sensorFaultHits = 0;
  lastPing = 0;
  stopAt = 0;
  n = 0;
  setup();
}

static std::string send_cmd(const std::string& cmd, unsigned long advance_ms = 0) {
  auto& st = mock_state();
  st.tx_log.clear();
  for (char c : cmd) st.rx_buf.push_back(c);
  st.rx_buf.push_back('\n');
  st.now_ms += advance_ms;
  loop();
  return st.tx_log;
}

int main() {
  // 1. Handshake & initial distance query
  reset_env(5000);  // ~85 cm
  check_eq(send_cmd("P", 60), "PONG\n", "handshake");
  std::string d_resp = send_cmd("D", 0);
  check_true(d_resp.find("D,85,OK") == 0, "initial_dist");

  // 2. Valid motor command & PWM safety cap (220 clamped to MAX_PWM_ABS=175)
  check_eq(send_cmd("M,150,220,300", 10), "OK,M,150,175,300\n", "motor_clamp");
  check_true(mock_state().pin_pwm[ENA] == 150, "ena_pwm");
  check_true(mock_state().pin_pwm[ENB] == 175, "enb_clamped");

  // 3. Watchdog halts motors after duration expires
  mock_state().now_ms += 310;
  loop();
  check_true(mock_state().pin_pwm[ENA] == 0, "watchdog_ena_stop");
  check_true(mock_state().pin_pwm[ENB] == 0, "watchdog_enb_stop");
  check_true(!moving, "watchdog_moving_false");

  // 4. Reject malformed, out-of-range PWM, and >500ms duration commands
  check_eq(send_cmd("M,150,150,900", 10), "ERR,BAD_DUR\n", "bad_dur");
  check_eq(send_cmd("M,300,150,200", 10), "ERR,BAD_PWM\n", "bad_pwm");
  check_eq(send_cmd("M,abc,150,200", 10), "ERR,BAD_ARGS\n", "bad_args_non_numeric");
  check_eq(send_cmd("M,150,150,200,99", 10), "ERR,BAD_ARGS\n", "bad_args_extra");
  check_eq(send_cmd("XYZ", 10), "ERR,UNKNOWN\n", "unknown_cmd");

  // 5. Ultrasonic sensor failure (pulseIn == 0) must FAIL SAFE (never return 200cm clear)
  reset_env(5000);
  check_eq(send_cmd("M,150,150,400", 60), "OK,M,150,150,400\n", "pre_fault_move");
  check_true(mock_state().pin_pwm[ENA] == 150, "pre_fault_ena");
  mock_state().mock_pulse_us = 0;  // unplugged / missing echo
  for (int k = 0; k < 3; k++) {
    mock_state().now_ms += 60;
    loop();
  }
  check_true(fault == FAULT_SENSOR, "sensor_fault_latched");
  check_true(mock_state().pin_pwm[ENA] == 0, "sensor_fault_ena_zero");
  check_true(mock_state().pin_pwm[ENB] == 0, "sensor_fault_enb_zero");
  check_eq(send_cmd("D", 0), "D,-1,FAULT_SENSOR\n", "sensor_fault_dist");
  mock_state().mock_pulse_us = 5000;
  check_eq(send_cmd("M,150,150,200", 60), "ERR,LATCHED,FAULT_SENSOR\n", "sensor_latch_blocks");
  check_true(mock_state().pin_pwm[ENA] == 0, "sensor_latch_pwm_zero");
  check_eq(send_cmd("R", 0), "OK,RESET\n", "sensor_reset_ok");
  check_eq(send_cmd("M,150,150,200", 0), "OK,M,150,150,200\n", "post_reset_move");

  // 6. Obstacle < 20cm (2 consecutive hits) latches FAULT_OBSTACLE and NEVER auto-resumes
  reset_env(700);  // ~12 cm
  mock_state().now_ms += 60;
  loop();
  mock_state().now_ms += 60;
  loop();
  check_true(fault == FAULT_OBSTACLE, "obstacle_latched");
  check_true(mock_state().pin_pwm[ENA] == 0, "obstacle_pwm_zero");
  mock_state().mock_pulse_us = 5000;
  mock_state().now_ms += 60;
  loop();
  check_true(fault == FAULT_OBSTACLE, "obstacle_stays_latched");
  check_eq(send_cmd("M,150,150,200", 0), "ERR,LATCHED,FAULT_OBSTACLE\n", "obstacle_blocks_m");
  mock_state().mock_pulse_us = 700;
  check_eq(send_cmd("R", 0), "ERR,RESET_BLOCKED\n", "reset_blocked_near_wall");
  mock_state().mock_pulse_us = 5000;
  check_eq(send_cmd("R", 0), "OK,RESET\n", "reset_ok_clear");

  // 7. Explicit E-Stop (E) latches FAULT_ESTOP until R
  check_eq(send_cmd("M,150,150,400", 0), "OK,M,150,150,400\n", "pre_estop_move");
  check_eq(send_cmd("E", 10), "OK,ESTOP\n", "estop_ack");
  check_true(mock_state().pin_pwm[ENA] == 0, "estop_pwm_zero");
  check_eq(send_cmd("M,150,150,200", 0), "ERR,LATCHED,FAULT_ESTOP\n", "estop_blocks_m");
  check_eq(send_cmd("R", 0), "OK,RESET\n", "estop_reset_ok");

  std::cout << "ARDUINO_FIRMWARE_CPP_TESTS_PASS (7/7 scenarios)\n";
  return 0;
}
