// Mini Smart Warehouse robot, for the Adafruit ESP32 Feather V2 (ESP32 core 3.x, no libraries).
//
// This file only moves data between the hardware and the robot's brain (src/robot.cpp), which
// is tested on a computer. Wi-Fi gets its own task, so a slow network never holds up driving.
#include <WiFi.h>

#include "pins.h"
#include "secrets.h"
#include "src/robot.h"

constexpr int MAC_PORT = 7070;
constexpr uint32_t TICK_US = 5000;
constexpr int LINE_TIMEOUT_US = 2500;
constexpr int PWM_HZ = 20000, PWM_BITS = 10, SERVO_HZ = 50, SERVO_BITS = 14;

// Arduino declares every function just above the first one, so types they use come first.
struct Encoder {
  int a, b;
  volatile long count;
  volatile uint8_t last;
};

// ------------------------------------------------------------------ between the two tasks
struct Note {
  enum Kind : uint8_t { LINE, CONNECTED, DISCONNECTED } kind;
  uint32_t connection;        // so that nothing meant for an old connection goes out on a new one
  char text[256];
};
QueueHandle_t to_brain, to_mac;
volatile bool hang_up = false;
uint32_t connection = 0;      // the one the brain is talking on

void send_line(void*, const char* line) {
  Note n{Note::LINE, connection, ""};
  strlcpy(n.text, line, sizeof n.text);
  xQueueSend(to_mac, &n, 0);
}

wh::Config config;
wh::Robot robot(config, ROBOT_NUMBER, send_line, nullptr);

void network_task(void*) {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);       // answers faster
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  WiFiClient mac;
  uint32_t number = 0;
  Note n;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED || !mac.connect(MAC_ADDRESS, MAC_PORT, 1000)) {
      delay(1000);            // the ESP32 looks for a lost network by itself
      continue;
    }
    mac.setNoDelay(true);
    hang_up = false;
    n = {Note::CONNECTED, ++number, ""};
    xQueueSend(to_brain, &n, portMAX_DELAY);
    size_t length = 0;
    bool too_long = false;
    Note in{Note::LINE, number, ""};
    while (mac.connected() && !hang_up) {
      while (mac.available()) {
        const int c = mac.read();
        if (c < 0) break;
        if (c != '\n') {
          if (length < sizeof in.text - 1) in.text[length++] = char(c);
          else too_long = true;
          continue;
        }
        in.text[length] = 0;
        if (!too_long) xQueueSend(to_brain, &in, portMAX_DELAY);
        length = 0;
        too_long = false;
      }
      while (xQueueReceive(to_mac, &n, 0)) {
        if (n.connection != number) continue;
        strlcat(n.text, "\n", sizeof n.text);
        mac.write(reinterpret_cast<const uint8_t*>(n.text), strlen(n.text));
      }
      delay(2);
    }
    mac.stop();
    n = {Note::DISCONNECTED, number, ""};
    xQueueSend(to_brain, &n, portMAX_DELAY);
    delay(1000);
  }
}

// ------------------------------------------------------------------ encoders
Encoder left_wheel{PIN_LEFT_A, PIN_LEFT_B, 0, 0}, right_wheel{PIN_RIGHT_A, PIN_RIGHT_B, 0, 0};

void IRAM_ATTR on_edge(void* arg) {
  static const DRAM_ATTR int8_t STEP[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
  Encoder* e = static_cast<Encoder*>(arg);
  const uint8_t now = digitalRead(e->a) << 1 | digitalRead(e->b);
  e->count = e->count + STEP[e->last << 2 | now];
  e->last = now;
}

void start_encoder(Encoder& e) {
  pinMode(e.a, INPUT);
  pinMode(e.b, INPUT);
  e.last = digitalRead(e.a) << 1 | digitalRead(e.b);
  attachInterruptArg(e.a, on_edge, &e, CHANGE);
  attachInterruptArg(e.b, on_edge, &e, CHANGE);
}

// ------------------------------------------------------------------ line sensor
// Charge each sensor, then time how long it takes to drain: quickly over white, slowly over black.
void read_line(float* us) {
  for (int pin : PIN_LINE) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }
  delayMicroseconds(12);
  const uint32_t start = micros();
  for (int i = 0; i < wh::SENSORS; i++) {
    pinMode(PIN_LINE[i], INPUT);
    us[i] = LINE_TIMEOUT_US;
  }
  int waiting = wh::SENSORS;
  bool done[wh::SENSORS] = {};
  uint32_t t;
  while (waiting && (t = micros() - start) < LINE_TIMEOUT_US) {
    for (int i = 0; i < wh::SENSORS; i++) {
      if (!done[i] && !digitalRead(PIN_LINE[i])) {
        us[i] = t;
        done[i] = true;
        waiting--;
      }
    }
  }
}

// ------------------------------------------------------------------ motors and servo
void set_motor(int pwm, int in1, int in2, float power) {
  // At zero both inputs are high, which makes the driver brake.
  digitalWrite(in1, power >= 0);
  digitalWrite(in2, power <= 0);
  const int full = (1 << PWM_BITS) - 1;
  ledcWrite(pwm, power == 0 ? full : int(fabsf(power) * full));
}

void set_servo(float lift) {
  const float us = SERVO_DOWN_US + lift * (SERVO_UP_US - SERVO_DOWN_US);
  ledcWrite(PIN_SERVO, uint32_t(us * SERVO_HZ * (1 << SERVO_BITS) / 1e6f));
}

// ------------------------------------------------------------------ main program
void setup() {
  Serial.begin(115200);
  for (int pin : {PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_STANDBY}) pinMode(pin, OUTPUT);
  ledcAttach(PIN_LEFT_PWM, PWM_HZ, PWM_BITS);
  ledcAttach(PIN_RIGHT_PWM, PWM_HZ, PWM_BITS);
  ledcAttach(PIN_SERVO, SERVO_HZ, SERVO_BITS);
  set_servo(0);
  start_encoder(left_wheel);
  start_encoder(right_wheel);

  pinMode(PIN_BUTTON, INPUT);
  while (digitalRead(PIN_BUTTON) == LOW || millis() < 300) {
    if (digitalRead(PIN_BUTTON) == LOW) sensor_readings();   // never returns
  }

  set_motor(PIN_LEFT_PWM, PIN_LEFT_IN1, PIN_LEFT_IN2, 0);
  set_motor(PIN_RIGHT_PWM, PIN_RIGHT_IN1, PIN_RIGHT_IN2, 0);
  digitalWrite(PIN_STANDBY, HIGH);
  to_brain = xQueueCreate(16, sizeof(Note));
  to_mac = xQueueCreate(16, sizeof(Note));
  xTaskCreatePinnedToCore(network_task, "network", 8192, nullptr, 1, nullptr, 0);   // loop() runs on core 1
}

// For setting white_us, black_us and the encoder directions: motors stay off.
void sensor_readings() {
  for (;;) {
    float us[wh::SENSORS];
    read_line(us);
    Serial.printf("line %4.0f %4.0f %4.0f %4.0f %4.0f   wheels %ld %ld   battery %.2f V\n", us[0], us[1], us[2], us[3],
                  us[4], left_wheel.count, right_wheel.count, battery());
    delay(200);
  }
}

float battery() { return analogReadMilliVolts(PIN_BATTERY) / 1000.0f * BATTERY_DIVIDER; }

void loop() {
  static uint32_t last = micros();
  while (micros() - last < TICK_US) {}
  const uint32_t now = micros();
  const float dt = (now - last) / 1e6f;
  last = now;

  Note n;
  while (xQueueReceive(to_brain, &n, 0)) {
    switch (n.kind) {
      case Note::CONNECTED:
        connection = n.connection;
        robot.connected();
        break;
      case Note::DISCONNECTED: robot.disconnected(); break;
      case Note::LINE: robot.received(n.text); break;
    }
  }
  if (robot.silent()) hang_up = true;

  wh::Inputs in;
  read_line(in.line_us);
  in.left = left_wheel.count;
  in.right = right_wheel.count;
  static float volts = battery();
  volts += (battery() - volts) * 0.01f;
  in.battery_v = volts;
  const wh::Outputs out = robot.tick(dt, in);
  set_motor(PIN_LEFT_PWM, PIN_LEFT_IN1, PIN_LEFT_IN2, out.left);
  set_motor(PIN_RIGHT_PWM, PIN_RIGHT_IN1, PIN_RIGHT_IN2, out.right);
  set_servo(out.lift);
}
