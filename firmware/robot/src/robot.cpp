#include "robot.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

namespace wh {

static constexpr float PI_F = 3.14159265f;
static float clamp(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
static float toward(float x, float goal, float step) { return clamp(goal, x - step, x + step); }

Line look(const Config& c, const float* us) {
  Line l;
  float dark[SENSORS], sum = 0, moment = 0;
  int n = 0;
  for (int i = 0; i < SENSORS; i++) {
    dark[i] = clamp((us[i] - c.white_us) / (c.black_us - c.white_us), 0, 1);
    if (dark[i] < 0.15f) dark[i] = 0;      // shadows and smudges
    if (dark[i] > 0.5f) n++;
    sum += dark[i];
    moment += dark[i] * ((SENSORS - 1) / 2.0f - i) * c.sensor_pitch_mm;
  }
  l.visible = n > 0;
  l.crossing = n >= 4;
  l.side = n == 3 && dark[SENSORS / 2] > 0.5f && (dark[0] > 0.5f || dark[SENSORS - 1] > 0.5f);
  if (sum > 0) l.offset_mm = moment / sum;
  return l;
}

// ------------------------------------------------------------------ the Mac
void Robot::say(const char* format, ...) {
  char line[160];
  va_list args;
  va_start(args, format);
  vsnprintf(line, sizeof line, format, args);
  va_end(args);
  send_(ctx_, line);
}

void Robot::connected() {
  online_ = true;
  quiet_s_ = 0;
  char session[16] = "null", err[48] = "null";
  if (has_session_) snprintf(session, sizeof session, "%ld", session_);
  if (error_) snprintf(err, sizeof err, "\"%s\"", error_);
  say("{\"t\":\"hello\",\"robot\":%d,\"session\":%s,\"done\":%ld,\"err\":%s}", id_, session, done_, err);
}

void Robot::disconnected() {
  online_ = false;
  going_ = false;
}

void Robot::received(const char* line) {
  const Message m = parse(line);
  if (m.kind == Message::BAD) return;      // doesn't count as hearing from the Mac either
  quiet_s_ = 0;
  switch (m.kind) {
    case Message::WELCOME:
      going_ = false;
      if (!has_session_ || m.session != session_) {
        has_session_ = true;
        session_ = m.session;
        done_ = -1;
        n_ = 0;
        phase_ = IDLE;
        node_s_ = s_;
      }
      break;
    case Message::CLEAR:
      error_ = nullptr;
      node_s_ = s_;                        // a person has put it exactly on a node
      break;
    case Message::ACT: {
      if (error_ || m.seq <= done_) break;
      for (int i = 0; i < n_; i++)
        if (q_[i].seq == m.seq) return;
      if (n_ == QUEUE) { fail("queue full"); break; }
      q_[n_++] = m;
      break;
    }
    case Message::GO:
      if (!error_) going_ = true;
      break;
    case Message::STOP:
      going_ = false;
      break;
    case Message::PING:
      say("{\"t\":\"state\",\"battery\":%.2f,\"queue\":%d}", (double)battery_, n_);
      break;
    case Message::BAD:
      break;
  }
}

// ------------------------------------------------------------------ actions
void Robot::begin() {
  const Message& m = q_[0];
  time_ = 0;
  stuck_ = blocked_ = 0;
  if (m.op != Message::MOVE || lift_ != (m.up ? 1.0f : 0.0f)) {
    phase_ = LIFT;                         // a move gets here only after a restart
    return;
  }
  seen_ = at_crossing_ = false;
  crossing_ticks_ = 0;
  if (m.turn != 0) {
    phase_ = TURN;
    goal_a_ = a_ + m.turn * PI_F / 180;
    return;
  }
  phase_ = DRIVE;
  dark_s_ = last_e_s_ = s_;
}

void Robot::finish() {
  done_ = q_[0].seq;
  for (int i = 1; i < n_; i++) q_[i - 1] = q_[i];
  n_--;
  phase_ = IDLE;
  say("{\"t\":\"done\",\"seq\":%ld}", done_);
  if (n_ > 0) begin();                     // right away, so it doesn't lose speed
}

void Robot::fail(const char* why) {
  error_ = why;
  const long seq = n_ > 0 ? q_[0].seq : done_ + 1;
  n_ = 0;
  phase_ = IDLE;
  going_ = false;
  say("{\"t\":\"err\",\"seq\":%ld,\"why\":\"%s\"}", seq, why);
}

Outputs Robot::tick(float dt, const Inputs& in) {
  Outputs out;
  battery_ = in.battery_v;
  if (first_) {
    first_ = false;
    left0_ = in.left;
    right0_ = in.right;
  }
  const float mm = PI_F * c_.wheel_diameter_mm / (c_.gear_ratio * c_.counts_per_motor_rev);
  const float dl = (in.left - left0_) * mm, dr = (in.right - right0_) * mm;
  left0_ = in.left;
  right0_ = in.right;
  s_ += (dl + dr) / 2;
  a_ += (dr - dl) / c_.wheel_base_mm;
  if (dt > 0) {
    const float mix = dt / (dt + 0.02f);   // about 20 ms of smoothing
    vl_ += (dl / dt - vl_) * mix;
    vr_ += (dr / dt - vr_) * mix;
  }
  line_ = look(c_, in.line_us);

  quiet_s_ += dt;
  if (quiet_s_ >= c_.failsafe_s) going_ = false;

  if (phase_ == DRIVE) watch();            // also when told to stop: it rolls on a little
  if (going_ && phase_ == IDLE && n_ > 0) begin();
  if (going_ && phase_ != IDLE) {
    time_ += dt;
    switch (phase_) {
      case TURN: turn(dt); break;
      case ALIGN: align(dt); break;
      case DRIVE: drive(dt); break;
      case LIFT: lift(dt); break;
      case IDLE: break;
    }
  }
  if (!going_ || phase_ == IDLE || phase_ == LIFT) v_ = w_ = 0;
  wheels(dt, out);
  out.lift = lift_;
  return out;
}

void Robot::turn(float dt) {
  v_ = 0;
  const float left = goal_a_ - a_, side = left > 0 ? 1 : -1;
  if (fabsf(left) < 0.02f || side != (q_[0].turn > 0 ? 1 : -1)) {
    w_ = 0;
    phase_ = ALIGN;
    time_ = 0;
    // After turning around, having stopped a little past the node means being short of it.
    node_s_ = q_[0].turn == 180 ? s_ + (s_ - node_s_) : s_;
    return;
  }
  const float fastest = sqrtf(2 * 0.6f * c_.turn_accel_rad_s2 * fabsf(left));
  const float want = clamp(fastest, c_.turn_creep_rad_s, c_.turn_rad_s);
  w_ = toward(w_, side * want, c_.turn_accel_rad_s2 * dt);
  if (time_ > 8) fail("turn took too long");
}

// The encoders get a turn almost right. The new line, seen well ahead of the wheels,
// shows what's still missing.
void Robot::align(float) {
  const float off = line_.offset_mm;
  const bool far = fabsf(a_ - goal_a_) > 0.3f;
  if (!line_.visible || fabsf(off) < 1.5f || far || time_ > 0.6f) {
    w_ = 0;
    if (time_ < 0.1f) return;              // let it come to rest
    if (!line_.visible) { fail("no line after turning"); return; }
    phase_ = DRIVE;
    time_ = 0;
    dark_s_ = last_e_s_ = s_;
    last_e_ = usual_e_ = off;
    slope_ = sum_e_ = 0;
    return;
  }
  w_ = clamp(off * 0.12f, -0.6f, 0.6f);
  if (fabsf(w_) < 0.2f) w_ = w_ > 0 ? 0.2f : -0.2f;
}

bool Robot::rolls_on() const {
  return n_ > 1 && q_[1].op == Message::MOVE && q_[1].turn == 0;
}

// Looks out for the next node's crossing.
void Robot::watch() {
  const float ahead = s_ - node_s_ + c_.sensor_to_axle_mm;   // of the sensor, from the last node
  // At the edge of the floor the crossing line only leaves to one side. With the robot
  // a bit off-centre that looks like a line far to the side, except that it comes suddenly.
  at_crossing_ = fabsf(ahead - q_[0].dist * c_.cell_mm) < c_.node_window_mm &&
                 (line_.crossing || (line_.side && fabsf(usual_e_) < 5));
  if (line_.visible) dark_s_ = s_;
  if (seen_) return;
  if (!at_crossing_) crossing_ticks_ = 0;
  else if (++crossing_ticks_ == 1) edge_s_ = s_;
  else {
    seen_ = true;
    end_s_ = edge_s_ + c_.tape_mm / 2 + c_.sensor_to_axle_mm;
  }
}

void Robot::drive(float dt) {
  const float length = q_[0].dist * c_.cell_mm;
  const float ahead = s_ - node_s_ + c_.sensor_to_axle_mm;

  // Steering
  const bool leaving = fabsf(ahead) < c_.tape_mm;            // still over the last crossing
  if (line_.visible && !at_crossing_ && !leaving && !(seen_ && line_.crossing)) {
    const float e = line_.offset_mm, ds = s_ - last_e_s_;
    if (ds > 0.5f) {
      slope_ += (clamp((e - last_e_) / ds, -1, 1) - slope_) * 0.3f;
      sum_e_ = clamp(sum_e_ + e * ds, -500, 500);
      last_e_ = e;
      usual_e_ += (e - usual_e_) * fminf(1, ds / 15);
      last_e_s_ = s_;
    }
    w_ = v_ * (c_.line_kp * e + c_.line_ki * sum_e_ + c_.line_kd * slope_);
  } else {
    w_ = 0;                                // over a crossing: straight on
    last_e_s_ = s_;
  }

  if (!seen_ && ahead > length + c_.node_window_mm) {
    fail("missed a crossing");
    return;
  }
  if (!seen_ && s_ - dark_s_ > c_.lost_line_mm) {
    fail("lost the line");
    return;
  }
  const float left = (seen_ ? end_s_ : node_s_ + length) - s_;

  // Speed: full, unless it has to stop at the node
  float want = c_.speed_mm_s;
  if (!rolls_on()) {
    const float brake = sqrtf(2 * 0.7f * c_.accel_mm_s2 * fmaxf(left, 0));
    want = clamp(brake, c_.creep_mm_s, c_.speed_mm_s);
  }
  v_ = v_ > want ? want : toward(v_, want, c_.accel_mm_s2 * dt);

  if (seen_ && left <= (rolls_on() ? 0 : 1.0f)) {
    node_s_ = end_s_;
    finish();
  }
}

void Robot::lift(float dt) {
  const bool move = q_[0].op == Message::MOVE;
  const float goal = (move ? q_[0].up : q_[0].op == Message::LIFT) ? 1 : 0;
  lift_ = toward(lift_, goal, dt / c_.lift_s);
  if (time_ >= c_.lift_s + c_.lift_settle_s && lift_ == goal) {
    if (move) begin();
    else finish();
  }
}

// ------------------------------------------------------------------ wheels
void Robot::wheels(float dt, Outputs& out) {
  if (v_ == 0 && w_ == 0) {
    il_ = ir_ = 0;
    stuck_ = blocked_ = 0;
    return;                                // motors off; TB6612 brakes when both inputs are high
  }
  const float want_l = v_ - w_ * c_.wheel_base_mm / 2, want_r = v_ + w_ * c_.wheel_base_mm / 2;
  const float el = want_l - vl_, er = want_r - vr_;
  il_ = clamp(il_ + el * c_.wheel_ki * dt, -0.5f, 0.5f);
  ir_ = clamp(ir_ + er * c_.wheel_ki * dt, -0.5f, 0.5f);
  out.left = clamp(want_l / c_.top_speed_mm_s + c_.wheel_kp * el + il_, -c_.max_power, c_.max_power);
  out.right = clamp(want_r / c_.top_speed_mm_s + c_.wheel_kp * er + ir_, -c_.max_power, c_.max_power);

  stuck_ = fabsf(vl_) + fabsf(vr_) < 4 ? stuck_ + dt : 0;
  // One wheel alone
  const bool left = fabsf(want_l) > 20 && fabsf(vl_) < 2, right = fabsf(want_r) > 20 && fabsf(vr_) < 2;
  blocked_ = left || right ? blocked_ + dt : 0;
  if (stuck_ > c_.stuck_s || blocked_ > c_.stuck_s) {
    fail("wheels are stuck");
    out.left = out.right = 0;
  }
}

}  // namespace wh
