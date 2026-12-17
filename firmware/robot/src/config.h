// How the robot drives. Its sizes, parts and speeds come from hardware/config.py by way of
// physical.h: change them there, then run python3 -m hardware.update. Fine-tune the rest here.
#pragma once

#include "physical.h"

namespace wh {

struct Config {
  // ---- Robot geometry ----
  float wheel_base_mm = physical::WHEEL_BASE;              // distance between the middles of the two wheels
  float wheel_diameter_mm = physical::WHEEL_DIAMETER;
  float sensor_to_axle_mm = physical::SENSOR_TO_AXLE;      // line sensor to the wheel axle, along the robot
  float sensor_pitch_mm = physical::SENSOR_PITCH;          // between neighbouring sensors

  // ---- Drive train ----
  float gear_ratio = physical::GEAR_RATIO;
  float counts_per_motor_rev = physical::COUNTS_PER_MOTOR_REV;
  // wheel speed at full power, only used as a first guess
  float top_speed_mm_s = physical::MOTOR_RPM * physical::BATTERY_USUAL / 6 / 60 * 3.14159265f * physical::WHEEL_DIAMETER;

  // ---- Floor ----
  float cell_mm = physical::CELL;  // between tape lines
  float tape_mm = physical::TAPE;  // tape width

  // ---- Line sensor ----
  float white_us = physical::LINE_WHITE_US;  // reading above the white board
  float black_us = physical::LINE_BLACK_US;  // reading above the tape

  // ---- Driving ----
  float speed_mm_s = physical::SPEED;        // between intersections
  float creep_mm_s = 25.0f;          // slowest speed when pulling up to a node
  float accel_mm_s2 = physical::ACCEL;
  float turn_rad_s = physical::TURN_SPEED;
  float turn_creep_rad_s = 0.35f;
  float turn_accel_rad_s2 = physical::TURN_ACCEL;

  // Line following: steering in radians per mm driven, for a line `e` mm to the left
  float line_kp = 0.004f;
  float line_ki = 0.0f;
  float line_kd = 0.02f;

  // Wheel speed control: motor power (0 to 1) per mm/s of error
  float wheel_kp = 0.0015f;
  float wheel_ki = 0.012f;
  float max_power = physical::MAX_POWER;

  // ---- Lift ----
  float lift_s = physical::LIFT_SECONDS;     // time to raise or lower a pod smoothly
  float lift_settle_s = 0.2f;

  // ---- When something is wrong ----
  float failsafe_s = 2.0f;           // silence from the Mac before stopping
  float node_window_mm = 40.0f;      // a crossing this far from where it should be isn't it
  float lost_line_mm = 15.0f;        // distance without seeing tape before giving up
  float stuck_s = 1.0f;              // motors on, wheels not turning
};

}  // namespace wh
