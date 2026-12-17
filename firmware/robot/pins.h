// Which wire goes where on the ESP32 DevKitC with 38 pins. Change these to match your wiring.
//
// Chosen around the board's limits: 34, 35, 36 (marked VP) and 39 (VN) can only be inputs, the
// battery needs one of 32 to 39 because the other analog pins stop working when Wi-Fi is on, and
// 6 to 11 belong to the board's own memory. 0, 2, 5, 12 and 15 are left free because a wire on them
// can keep the board from starting.
//
// Power the encoders and the line sensor from the board's 3V3 pin, NOT from 5 V: their
// outputs go as high as their supply, and more than 3.3 V damages the ESP32's pins.
#pragma once

#include "src/physical.h"

// TB6612 motor driver. If a wheel turns the wrong way, swap its IN1 and IN2 here.
constexpr int PIN_LEFT_PWM = 26, PIN_LEFT_IN1 = 25, PIN_LEFT_IN2 = 4;
constexpr int PIN_RIGHT_PWM = 27, PIN_RIGHT_IN1 = 33, PIN_RIGHT_IN2 = 14;
constexpr int PIN_STANDBY = 13;     // low = motors off, which is also how the driver starts

// Encoders. If a wheel counts down when it rolls forward, swap its A and B here. These pins have
// no pull-up resistors of their own: if a count never changes, add 10k from A and from B to 3V3.
constexpr int PIN_LEFT_A = 34, PIN_LEFT_B = 35;
constexpr int PIN_RIGHT_A = 36, PIN_RIGHT_B = 39;

// QTR-MD-05RC line sensor, leftmost sensor first (seen from above, facing forward)
constexpr int PIN_LINE[5] = {21, 19, 18, 17, 16};

// Lift servo. Its two positions and the battery's divider are in hardware/config.py.
constexpr int PIN_SERVO = 22;
constexpr float SERVO_DOWN_US = physical::SERVO_DOWN_US, SERVO_UP_US = physical::SERVO_UP_US;

// Battery, through two resistors: 200k from battery plus to the pin, 100k from the pin to ground.
constexpr int PIN_BATTERY = 32;
constexpr float BATTERY_DIVIDER = physical::BATTERY_DIVIDER;

// The board's BOOT button: press it just after power-up for sensor readings. Holding it DURING
// power-up makes the board wait for an upload instead.
constexpr int PIN_BUTTON = 0;
