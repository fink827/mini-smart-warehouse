// Made by python3 -m hardware.update from hardware/config.py. Change the numbers there, not here.
#pragma once

namespace physical {

constexpr float WHEEL_BASE = 79.0f;
constexpr float WHEEL_DIAMETER = 40.0f;
constexpr float SENSOR_TO_AXLE = 45.0f;
constexpr float SENSOR_PITCH = 8.0f;
constexpr float GEAR_RATIO = 100.0f;
constexpr float COUNTS_PER_MOTOR_REV = 12.0f;
constexpr float MOTOR_RPM = 150.0f;
constexpr float CELL = 160.0f;
constexpr float TAPE = 19.0f;
constexpr float LINE_WHITE_US = 250.0f;
constexpr float LINE_BLACK_US = 1800.0f;
constexpr float SPEED = 200.0f;
constexpr float ACCEL = 600.0f;
constexpr float TURN_SPEED = 3.5f;
constexpr float TURN_ACCEL = 15.0f;
constexpr float MAX_POWER = 0.8f;
constexpr float BATTERY_USUAL = 7.2f;
constexpr float LIFT_SECONDS = 0.6f;
constexpr float SERVO_DOWN_US = 1050.0f;
constexpr float SERVO_UP_US = 1950.0f;
constexpr float BATTERY_DIVIDER = 3.0f;

}  // namespace physical
