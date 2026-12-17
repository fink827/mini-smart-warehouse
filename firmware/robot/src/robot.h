// The robot's brain: everything except pins, Wi-Fi and sockets, so that it can be tested
// on a computer against a simulated robot (firmware/test).
//
// Call tick() every few milliseconds with fresh sensor readings and apply its Outputs.
// Call connected(), disconnected() and received() as the connection to the Mac changes.
// Messages for the Mac come out through `send`.
#pragma once

#include "config.h"
#include "message.h"

namespace wh {

constexpr int SENSORS = 5;
constexpr int QUEUE = 8;

struct Inputs {
  long left = 0, right = 0;     // encoder counts, increasing when driving forward
  float line_us[SENSORS] = {};  // line sensor readings, leftmost first
  float battery_v = 0;
};

struct Outputs {
  float left = 0, right = 0;    // motor power, -1 to 1
  float lift = 0;               // 0 = down, 1 = up
};

// What the line sensor sees.
struct Line {
  bool visible = false;         // any tape at all
  bool crossing = false;        // more tape than one line can cover
  bool side = false;            // line plus an outer sensor: a crossing to one side, or off-centre
  float offset_mm = 0;          // where the line is, positive = to the left
};
Line look(const Config& c, const float* us);

class Robot {
 public:
  typedef void (*Send)(void* ctx, const char* line);
  Robot(const Config& c, int id, Send send, void* ctx) : c_(c), id_(id), send_(send), ctx_(ctx) {}

  void connected();
  void disconnected();
  void received(const char* line);
  // True when the Mac has been silent for too long: close the connection and dial again.
  bool silent() const { return online_ && quiet_s_ >= c_.failsafe_s; }

  // `dt` is the time since the previous call, in seconds.
  Outputs tick(float dt, const Inputs& in);

  bool moving() const { return going_ && phase_ != IDLE; }
  const char* error() const { return error_; }
  int queued() const { return n_; }

 private:
  enum Phase { IDLE, TURN, ALIGN, DRIVE, LIFT };

  void say(const char* format, ...) __attribute__((format(printf, 2, 3)));
  void begin();
  void finish();
  void fail(const char* why);
  void turn(float dt);
  void align(float dt);
  void watch();
  void drive(float dt);
  void lift(float dt);
  bool rolls_on() const;
  void wheels(float dt, Outputs& out);

  const Config c_;
  const int id_;
  Send send_;
  void* ctx_;

  // connection
  bool online_ = false, has_session_ = false;
  long session_ = 0, done_ = -1;
  float quiet_s_ = 0;

  // work
  Message q_[QUEUE];
  int n_ = 0;                    // q_[0] is being done
  bool going_ = false;
  const char* error_ = nullptr;
  Phase phase_ = IDLE;
  float time_ = 0;               // spent in this phase

  // odometry
  bool first_ = true;
  long left0_ = 0, right0_ = 0;
  float s_ = 0, a_ = 0;          // mm driven forward, radians turned left
  float vl_ = 0, vr_ = 0;        // wheel speeds, smoothed
  float battery_ = 0;
  Line line_;

  // motion
  float v_ = 0, w_ = 0;          // wanted speeds: mm/s, rad/s
  float il_ = 0, ir_ = 0;        // wheel control integrals
  float stuck_ = 0, blocked_ = 0;   // seconds that both wheels, or one, have not turned
  float node_s_ = 0;             // where (in s_) the axle was exactly over the last node
  float goal_a_ = 0;
  float end_s_ = 0;              // where the axle will be over the next node
  bool seen_ = false;            // the next node's crossing has been seen
  bool at_crossing_ = false;     // the sensor is over it
  int crossing_ticks_ = 0;
  float edge_s_ = 0;             // where the sensor reached it
  float dark_s_ = 0;             // where tape was last seen
  float sum_e_ = 0, last_e_ = 0, last_e_s_ = 0, slope_ = 0;
  float usual_e_ = 0;            // where the line has been over the last centimetre or two
  float lift_ = 0;
};

}  // namespace wh
