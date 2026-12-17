// A simulated robot on the real floor, for testing the firmware's brain on a computer.
// It has slow motors, unequal wheels, encoders that count in steps and a blurry, noisy
// line sensor. The firmware only ever sees those; tests look at where it really is.
#pragma once

#include <math.h>
#include <stdlib.h>

#include <random>
#include <string>
#include <vector>

#include "../robot/src/robot.h"

namespace sim {

constexpr float CELL = physical::CELL, TAPE = physical::TAPE, MARK = 25;  // mm; MARK: half length of the pick mark
constexpr int COLS = 7, ROWS = 6;
inline float tail = 0;             // mm of tape beyond the outermost crossings
constexpr float TICK = 0.005f, STEP = 0.001f;

// How the real robot differs from what config.h says.
struct Flaws {
  float left_wheel = 1.0f, right_wheel = 1.0f;  // diameter, relative
  float wheel_base = 1.0f;
  float left_motor = 1.0f, right_motor = 1.0f;  // strength, relative
  float noise_us = 30;
  float slip = 0.002f;                          // random wheel slip
};

// x runs east along the columns and y north, so row r is at y = -r * CELL.
class Body {
 public:
  Body(const wh::Config& c, const Flaws& f, int id, float col, float row, float heading_deg, unsigned seed)
      : c_(c), f_(f), rng_(seed), x(col * CELL), y(-row * CELL), th(heading_deg * float(M_PI) / 180),
        brain(c, id, &Body::collect, this) {}

  void run(float seconds) {
    for (int i = 0, n = int(lroundf(seconds / TICK)); i < n; i++) tick();
  }

  void tick() {
    wh::Inputs in;
    in.left = long(floor(enc_l_));
    in.right = long(floor(enc_r_));
    in.battery_v = 7.6f;
    for (int i = 0; i < wh::SENSORS; i++) in.line_us[i] = sensor(i);
    out = brain.tick(TICK, in);
    if (jammed) out.left = out.right = 0;
    if (left_jammed) out.left = 0;
    for (int i = 0; i < int(lroundf(TICK / STEP)); i++) move();
    time += TICK;
  }

  // Puts it down by hand.
  void place(float col, float row, float heading_deg) {
    x = col * CELL;
    y = -row * CELL;
    th = heading_deg * float(M_PI) / 180;
  }

  float speed() const { return (vl_ + vr_) / 2; }

  static bool tape_at(float x, float y, float* depth) {
    // depth: how far inside the tape (negative: outside), over all the strips of tape
    const float w = (COLS - 1) * CELL, h = (ROWS - 1) * CELL, t = TAPE / 2, e = fmaxf(t, tail);
    float best = -1e9f;
    auto strip = [&](float x0, float x1, float y0, float y1) {
      best = fmaxf(best, fminf(fminf(x - x0, x1 - x), fminf(y - y0, y1 - y)));
    };
    for (int c = 0; c < COLS; c++) strip(c * CELL - t, c * CELL + t, -h - e, e);
    for (int r = 0; r < ROWS; r++) strip(-e, w + e, -r * CELL - t, -r * CELL + t);
    strip(w - MARK, w + MARK, -2.5f * CELL - t, -2.5f * CELL + t);
    *depth = best;
    return best > 0;
  }

 private:
  static void collect(void* self, const char* line) { static_cast<Body*>(self)->sent.push_back(line); }
  float gauss(float sd) { return std::normal_distribution<float>(0, sd)(rng_); }

  float sensor(int i) {
    const float side = (2 - i) * c_.sensor_pitch_mm, front = c_.sensor_to_axle_mm;
    const float sx = x + front * cosf(th) - side * sinf(th), sy = y + front * sinf(th) + side * cosf(th);
    float depth;
    tape_at(sx, sy, &depth);
    const float dark = no_tape ? 0 : fminf(1, fmaxf(0, depth / 5 + 0.5f));  // sees a spot about 5 mm wide
    return c_.white_us + dark * (c_.black_us - c_.white_us) + gauss(f_.noise_us);
  }

  void move() {
    // Below a few percent of power, friction wins.
    auto target = [&](float p, float strength) { return fabsf(p) < 0.03f ? 0 : p * strength * c_.top_speed_mm_s; };
    const float mix = STEP / 0.06f;
    vl_ += (target(out.left, f_.left_motor) - vl_) * mix;
    vr_ += (target(out.right, f_.right_motor) - vr_) * mix;
    const float dl = vl_ * STEP, dr = vr_ * STEP;
    const float counts = c_.gear_ratio * c_.counts_per_motor_rev / (float(M_PI) * c_.wheel_diameter_mm);
    enc_l_ += dl * counts / f_.left_wheel;
    enc_r_ += dr * counts / f_.right_wheel;
    const float gl = dl * (1 - fabsf(gauss(f_.slip))), gr = dr * (1 - fabsf(gauss(f_.slip)));
    const float d = (gl + gr) / 2, turn = (gr - gl) / (c_.wheel_base_mm * f_.wheel_base);
    x += d * cosf(th + turn / 2);
    y += d * sinf(th + turn / 2);
    th += turn;
  }

  const wh::Config c_;
  const Flaws f_;
  std::mt19937 rng_;
  float vl_ = 0, vr_ = 0;
  double enc_l_ = 0, enc_r_ = 0;

 public:
  float x, y, th;                  // the middle of the axle, in mm, and the heading in radians
  float time = 0;
  bool no_tape = false, jammed = false, left_jammed = false;
  wh::Outputs out;
  std::vector<std::string> sent;
  wh::Robot brain;
};

}  // namespace sim
