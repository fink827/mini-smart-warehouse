// A C interface to the simulated robot, so that tests/test_firmware.py can put real firmware
// under the real controller.
#include "sim.h"

extern "C" {

void* robot_new(int id, float col, float row, float heading, float flaw, unsigned seed) {
  std::mt19937 rng(seed);
  auto off = [&](float x) { return 1 + flaw * x * ((rng() % 2001) / 1000.0f - 1); };
  sim::Flaws f;
  f.left_wheel = off(0.015f);
  f.right_wheel = off(0.015f);
  f.wheel_base = off(0.04f);
  f.left_motor = off(0.15f);
  f.right_motor = off(0.15f);
  return new sim::Body(wh::Config(), f, id, col, row, heading, seed);
}
// How far the tape runs past the outermost crossings, in mm.
void floor_tail(float mm) { sim::tail = mm; }

void robot_free(void* r) { delete static_cast<sim::Body*>(r); }
void robot_run(void* r, float seconds) { static_cast<sim::Body*>(r)->run(seconds); }
void robot_connected(void* r) { static_cast<sim::Body*>(r)->brain.connected(); }
void robot_disconnected(void* r) { static_cast<sim::Body*>(r)->brain.disconnected(); }
void robot_received(void* r, const char* line) { static_cast<sim::Body*>(r)->brain.received(line); }
int robot_silent(void* r) { return static_cast<sim::Body*>(r)->brain.silent(); }
void robot_place(void* r, float col, float row, float heading) { static_cast<sim::Body*>(r)->place(col, row, heading); }
void robot_jam(void* r, int on) { static_cast<sim::Body*>(r)->jammed = on; }

// x (cells east), y (cells south), heading (degrees), lift (0 to 1), speed (mm/s)
void robot_state(void* r, float* out) {
  auto* b = static_cast<sim::Body*>(r);
  out[0] = b->x / sim::CELL;
  out[1] = -b->y / sim::CELL;
  out[2] = b->th * 180 / float(M_PI);
  out[3] = b->out.lift;
  out[4] = b->speed();
}

// The oldest message for the Mac, or 0 if there is none.
int robot_pop(void* r, char* out, int size) {
  auto& sent = static_cast<sim::Body*>(r)->sent;
  if (sent.empty()) return 0;
  snprintf(out, size, "%s", sent.front().c_str());
  sent.erase(sent.begin());
  return 1;
}
}
