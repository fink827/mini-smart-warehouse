// Every number that describes the robot or how it drives. Replace the MEASURE ones with
// values from the CAD model, then fine-tune on the real robot.
#pragma once

namespace wh {

struct Config {
  // ---- Robot geometry: MEASURE (these are from hardware/design.py) ----
  float wheel_base_mm = 79.0f;       // distance between the middles of the two wheels
  float wheel_diameter_mm = 40.0f;
  float sensor_to_axle_mm = 45.0f;   // line sensor to the wheel axle, along the robot
  float sensor_pitch_mm = 8.0f;      // between neighbouring sensors on the QTR-MD-05RC

  // ---- Drive train ----
  float gear_ratio = 100.37f;        // Pololu's "100:1"
  float counts_per_motor_rev = 12.0f;
  float top_speed_mm_s = 650.0f;     // wheel speed at full power, only used as a first guess

  // ---- Floor ----
  float cell_mm = 160.0f;            // between tape lines
  float tape_mm = 19.0f;             // tape width: MEASURE

  // ---- Line sensor: MEASURE, see the README in this folder ----
  float white_us = 250.0f;           // reading above the white board
  float black_us = 1800.0f;          // reading above the tape

  // ---- Driving ----
  float speed_mm_s = 250.0f;         // between intersections
  float creep_mm_s = 25.0f;          // slowest speed when pulling up to a node
  float accel_mm_s2 = 600.0f;
  float turn_rad_s = 3.5f;
  float turn_creep_rad_s = 0.35f;
  float turn_accel_rad_s2 = 15.0f;

  // Line following: steering in radians per mm driven, for a line `e` mm to the left
  float line_kp = 0.004f;
  float line_ki = 0.0f;
  float line_kd = 0.02f;

  // Wheel speed control: motor power (0 to 1) per mm/s of error
  float wheel_kp = 0.0015f;
  float wheel_ki = 0.012f;
  float max_power = 0.8f;

  // ---- Lift ----
  float lift_s = 0.6f;               // time to raise or lower a pod smoothly
  float lift_settle_s = 0.2f;

  // ---- When something is wrong ----
  float failsafe_s = 2.0f;           // silence from the Mac before stopping
  float node_window_mm = 40.0f;      // a crossing this far from where it should be isn't it
  float lost_line_mm = 15.0f;        // distance without seeing tape before giving up
  float stuck_s = 1.0f;              // motors on, wheels not turning
};

}  // namespace wh
