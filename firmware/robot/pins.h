// Which wire goes where on the Adafruit ESP32 Feather V2. Change these to match your wiring.
//
// Chosen around the board's limits: 34, 36, 37 and 39 can only be inputs (fine for encoders,
// whose board has its own pull-up resistors), the battery needs one of 32 to 39 because the
// other analog pins stop working when Wi-Fi is on, and 12 is left free because the board
// won't start if something pulls it high.
//
// Power the encoders and the line sensor from the Feather's 3V pin, NOT from 5 V: their
// outputs go as high as their supply, and more than 3.3 V damages the ESP32's pins.
#pragma once

// TB6612 motor driver. If a wheel turns the wrong way, swap its IN1 and IN2 here.
constexpr int PIN_LEFT_PWM = 26, PIN_LEFT_IN1 = 25, PIN_LEFT_IN2 = 4;
constexpr int PIN_RIGHT_PWM = 27, PIN_RIGHT_IN1 = 33, PIN_RIGHT_IN2 = 14;
constexpr int PIN_STANDBY = 13;     // low = motors off, which is also how the driver starts

// Encoders. If a wheel counts down when it rolls forward, swap its A and B here.
constexpr int PIN_LEFT_A = 34, PIN_LEFT_B = 39;
constexpr int PIN_RIGHT_A = 36, PIN_RIGHT_B = 37;

// QTR-MD-05RC line sensor, leftmost sensor first (seen from above, facing forward)
constexpr int PIN_LINE[5] = {5, 19, 21, 7, 8};

// Lift servo. MEASURE the two pulse lengths; the MG90D accepts roughly 1000 to 2000.
constexpr int PIN_SERVO = 22;
constexpr int SERVO_DOWN_US = 1050;
constexpr int SERVO_UP_US = 1950;

// Battery, through two resistors: 200k from battery plus to the pin, 100k from the pin to ground.
constexpr int PIN_BATTERY = 32;
constexpr float BATTERY_DIVIDER = 3.0f;

constexpr int PIN_BUTTON = 38;      // the Feather's own button: hold it at power-up for sensor readings
