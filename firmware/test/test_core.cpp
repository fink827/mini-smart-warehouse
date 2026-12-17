// Tests for the firmware's brain, run on a computer:  sh firmware/test/run.sh
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <functional>

#include "sim.h"

using sim::Body;
using sim::CELL;
using sim::Flaws;

static int failures = 0;

// What CHECK prints after the failed condition, if anything. (printf("" ...) would do, but GCC
// on Linux refuses an empty format.)
static void detail() {}
__attribute__((format(printf, 1, 2))) static void detail(const char* format, ...) {
  va_list args;
  va_start(args, format);
  vprintf(format, args);
  va_end(args);
}

#define CHECK(ok, ...)                                  \
  do {                                                  \
    if (!(ok)) {                                        \
      failures++;                                       \
      printf("  FAILED %s:%d: %s  ", __FILE__, __LINE__, #ok); \
      detail(__VA_ARGS__);                              \
      printf("\n");                                     \
    }                                                   \
  } while (0)

struct Course {
  wh::Config c;
  Body b;
  int seq = 0;
  bool up = false;
  Course(float col, float row, float heading, Flaws f = {}, unsigned seed = 1) : b(c, f, 3, col, row, heading, seed) {
    b.brain.connected();
    b.brain.received("{\"t\":\"welcome\",\"session\":7}");
    b.brain.received("{\"t\":\"go\"}");
  }
  void move(int turn, float dist = 1) {
    char line[160];
    snprintf(line, sizeof line, "{\"t\":\"act\",\"seq\":%d,\"op\":\"move\",\"turn\":%d,\"until\":\"%s\",\"to\":[1,2],\"dist\":%g,\"up\":%d}",
             seq++, turn, dist == 1 ? "intersection" : "marker", (double)dist, up);
    b.brain.received(line);
  }
  void op(const char* name) {
    char line[80];
    snprintf(line, sizeof line, "{\"t\":\"act\",\"seq\":%d,\"op\":\"%s\"}", seq++, name);
    b.brain.received(line);
  }
  // Runs, pinging as the Mac does, until everything is done. Returns the time it took.
  float finish(float limit = 60) {
    const float start = b.time;
    while (b.brain.queued() && !b.brain.error() && b.time - start < limit) {
      b.brain.received("{\"t\":\"ping\"}");
      b.run(0.1f);
    }
    const float took = b.time - start;
    b.run(0.3f);
    return took;
  }
  float off(float col, float row) const { return hypotf(b.x - col * CELL, b.y + row * CELL); }
  float crooked(float heading) const {
    return fabsf(remainderf(b.th * 180 / float(M_PI) - heading, 360));
  }
  int count(const char* what) const {
    int n = 0;
    for (auto& s : b.sent) n += s.find(what) != std::string::npos;
    return n;
  }
};

static void messages() {
  using wh::Message;
  wh::Message m = wh::parse("{\"t\":\"act\",\"seq\":12,\"op\":\"move\",\"turn\":-90,\"until\":\"marker\",\"to\":\"P\",\"dist\":0.5,\"up\":1}");
  CHECK(m.kind == Message::ACT && m.up && m.seq == 12 && m.op == Message::MOVE && m.turn == -90 && m.dist == 0.5f);
  m = wh::parse(" { \"seq\" : 4 , \"new\" : [1,\"]\",2] , \"x\":null, \"op\":\"lower\", \"t\":\"act\" } ");
  CHECK(m.kind == Message::ACT && m.seq == 4 && m.op == Message::LOWER);
  CHECK(wh::parse("{\"t\":\"welcome\",\"session\":2147483647}").session == 2147483647);
  const char* bad[] = {"", "{", "{}", "go", "{\"t\":\"go\"", "{\"t\":\"go\"}x", "{\"t\":\"fly\"}", "{\"t\":\"go\",}",
                       "{\"t\":\"act\",\"op\":\"lift\"}", "{\"t\":\"act\",\"seq\":1,\"op\":\"jump\"}",
                       "{\"t\":\"act\",\"seq\":1.5,\"op\":\"lift\"}", "{\"t\":\"act\",\"seq\":-1,\"op\":\"lift\"}",
                       "{\"t\":\"act\",\"seq\":1,\"op\":\"move\"}", "{\"t\":\"act\",\"seq\":1,\"op\":\"move\",\"turn\":45,\"dist\":1,\"up\":0}",
                       "{\"t\":\"act\",\"seq\":1,\"op\":\"move\",\"turn\":0,\"dist\":1}", "{\"t\":\"act\",\"seq\":1,\"op\":\"move\",\"turn\":0,\"dist\":9,\"up\":0}",
                       "{\"t\":\"welcome\"}", "{\"t\":\"welcome\",\"session\":nan}", "{\"t\":\"welcome\",\"session\":1e99}", "{\"t\":\"go\\"};
  for (const char* line : bad) CHECK(wh::parse(line).kind == Message::BAD, "%s", line);
  std::mt19937 rng(1);
  const std::string good = "{\"t\":\"act\",\"seq\":12,\"op\":\"move\",\"turn\":-90,\"to\":[3,2],\"dist\":0.5}";
  for (int i = 0; i < 200000; i++) {       // mangled lines must never crash it
    std::string s = good.substr(0, rng() % (good.size() + 1));
    for (int k = rng() % 4; k > 0 && !s.empty(); k--) s[rng() % s.size()] = char(1 + rng() % 126);
    wh::parse(s.c_str());
  }
}

static void sensor() {
  wh::Config c;
  auto see = [&](float a, float b, float d, float e, float f) {
    float us[5], v[5] = {a, b, d, e, f};
    for (int i = 0; i < 5; i++) us[i] = c.white_us + v[i] * (c.black_us - c.white_us);
    return wh::look(c, us);
  };
  CHECK(!see(0, 0, 0, 0, 0).visible);
  CHECK(see(0, 1, 1, 1, 0).visible && !see(0, 1, 1, 1, 0).crossing && see(0, 1, 1, 1, 0).offset_mm == 0);
  CHECK(see(0, 1, 1, 0, 0).offset_mm > 2 && see(0, 0, 1, 1, 0).offset_mm < -2);
  CHECK(see(1, 1, 1, 1, 1).crossing && see(1, 1, 1, 1, 0).crossing && see(0, 1, 1, 1, 1).crossing);
  CHECK(see(1, 1, 1, 0, 0).side && !see(1, 1, 1, 0, 0).crossing && !see(0, 1, 1, 1, 0).side);
}

static void straight_without_stopping() {
  Course k(0, 5, 0);                       // along the bottom edge: crossings on one side only
  for (int i = 0; i < 6; i++) k.move(0);
  float slowest = 1e9f;
  while (k.count("\"t\":\"done\"") < 5) {
    k.b.brain.received("{\"t\":\"ping\"}");
    k.b.run(0.005f);
    if (k.count("\"t\":\"done\"") >= 1) slowest = fminf(slowest, k.b.speed());
    if (k.b.time > 30 || k.b.brain.error()) break;
  }
  CHECK(slowest > 90, "slowest %.0f mm/s between the first and fifth node", (double)slowest);
  k.finish();
  CHECK(!k.b.brain.error(), "%s", k.b.brain.error());
  CHECK(k.count("\"t\":\"done\"") == 6);
  CHECK(k.off(6, 5) < 5, "%.1f mm off", (double)k.off(6, 5));
}

static void reports_nodes_when_the_axle_is_there() {
  Course k(1, 3, 0);
  k.move(0);
  k.move(0);
  while (!k.count("\"seq\":0") && k.b.time < 10) k.b.run(0.005f);
  CHECK(fabsf(k.b.x - 2 * CELL) < 6, "done at %.1f mm from the node", (double)(k.b.x - 2 * CELL));
}

static void turns() {
  for (int turn : {90, -90, 180}) {
    Course k(3, 2, 90);
    k.move(turn);
    k.finish();
    const float h = 90 + turn;
    CHECK(!k.b.brain.error(), "%s", k.b.brain.error());
    const float col = 3 + (turn == 90 ? -1 : turn == -90 ? 1 : 0), row = 2 + (turn == 180 ? 1 : 0);
    CHECK(k.off(col, row) < 6, "turn %d: %.1f mm off", turn, (double)k.off(col, row));
    CHECK(k.crooked(h) < 3, "turn %d: %.1f degrees crooked", turn, (double)k.crooked(h));
  }
}

static void pick_point() {
  Course k(6, 1, -90);                     // down column 6 to the mark, pick, turn around, home
  k.move(0);
  k.move(0, 0.5f);
  k.finish();
  CHECK(k.off(6, 2.5f) < 5, "%.1f mm off the pick point", (double)k.off(6, 2.5f));
  k.move(180, 0.5f);
  k.move(0);
  k.finish();
  CHECK(!k.b.brain.error(), "%s", k.b.brain.error());
  CHECK(k.off(6, 1) < 6, "%.1f mm off", (double)k.off(6, 1));
  Course m(6, 1, -90);                     // straight through, without stopping at the mark
  m.move(0);
  m.move(0, 0.5f);
  m.move(0, 0.5f);
  m.move(0);
  m.finish();
  CHECK(!m.b.brain.error() && m.off(6, 4) < 5, "%.1f mm off", (double)m.off(6, 4));
}

static void lift() {
  Course k(1, 1, 90);
  k.op("lift");
  k.b.run(0.3f);
  const float early = k.b.out.lift;
  CHECK(early > 0.1f && early < 0.5f, "lift at %.2f after 0.3 s: it should move smoothly", (double)early);
  k.finish();
  CHECK(k.b.out.lift == 1 && k.count("\"t\":\"done\"") == 1);
  k.op("lower");
  k.finish();
  CHECK(k.b.out.lift == 0 && k.count("\"t\":\"done\"") == 2);
  CHECK(k.off(1, 1) < 0.5f);
  Course r(1, 2, 0);                       // restarted with a pod on top, so its lift is down
  r.up = true;
  r.move(0);
  r.b.run(0.7f);
  CHECK(r.b.out.lift > 0.5f && r.off(1, 2) < 0.5f, "drove before its lift was up");
  r.finish();
  CHECK(r.b.out.lift == 1 && r.off(2, 2) < 5);
}

// Random walks on robots that don't match config.h: this is what it has to survive.
static void random_drives(float tail, float most_mm, float most_degrees) {
  sim::tail = tail;
  float worst = 0;
  std::vector<float> crooked;
  int moves = 0;
  for (unsigned seed = 1; seed <= 300; seed++) {
    std::mt19937 rng(seed);
    auto rnd = [&](float lo, float hi) { return lo + (hi - lo) * (rng() % 10001) / 10000.0f; };
    Flaws f;
    f.left_wheel = rnd(0.985f, 1.015f);
    f.right_wheel = rnd(0.985f, 1.015f);
    f.wheel_base = rnd(0.96f, 1.04f);
    f.left_motor = rnd(0.8f, 1.1f);
    f.right_motor = rnd(0.8f, 1.1f);
    f.noise_us = rnd(0, 80);
    int c = 3, r = 3, h = 90;
    Course k(3, 3, 90, f, seed);
    for (int leg = 0; leg < 40 && !k.b.brain.error(); leg++) {
      for (int i = 1 + rng() % 3; i > 0; i--) {     // send a few at a time, as the Mac does
        int nc, nr, nh, turn;
        do {
          turn = (int[]){0, 0, 0, 90, -90, 180}[rng() % 6];
          nh = ((h + turn) % 360 + 360) % 360;
          nc = c + (nh == 0) - (nh == 180);
          nr = r + (nh == 270) - (nh == 90);
        } while (nc < 0 || nc > 6 || nr < 0 || nr > 5 || (c == 6 && nc == 6 && r + nr == 5));
        c = nc, r = nr, h = nh;
        k.move(turn);
        moves++;
      }
      k.finish();
      worst = fmaxf(worst, k.off(c, r));
      crooked.push_back(k.crooked(h));
    }
    CHECK(!k.b.brain.error(), "seed %u: %s after %d moves", seed, k.b.brain.error(), k.count("\"t\":\"done\""));
  }
  std::sort(crooked.begin(), crooked.end());
  const float most = crooked[crooked.size() * 99 / 100];
  sim::tail = 0;
  printf("  tape ends %.0f mm past the edge, %d moves on 300 imperfect robots: at most %.1f mm from the node; 99%% of stops within %.1f degrees, worst %.1f\n",
         (double)tail, moves, (double)worst, (double)most, (double)crooked.back());
  CHECK(worst < most_mm);
  CHECK(most < most_degrees);
}
// Where the tape ends at the last crossing, the sensor has nothing to follow for the final
// centimetres. Tape that runs on a little makes the robots stop much straighter.
static void long_random_drives() {
  random_drives(0, 8, 6);
  random_drives(50, 4, 2);
}

static void stops_when_the_mac_is_silent() {
  Course k(0, 2, 0);
  for (int i = 0; i < 5; i++) k.move(0);
  k.b.run(1.9f);
  CHECK(k.b.speed() > 90);
  k.b.run(0.5f);                           // 2.4 s of silence
  CHECK(k.b.speed() < 1, "still doing %.0f mm/s", (double)k.b.speed());
  CHECK(k.b.brain.silent() && !k.b.brain.moving());
  const float x = k.b.x;
  k.b.brain.received("{\"t\":\"ping\"}");  // hearing from the Mac again isn't enough: it needs a go
  k.b.run(0.5f);
  CHECK(fabsf(k.b.x - x) < 0.5f);
  k.b.brain.received("{\"t\":\"go\"}");
  k.finish();
  CHECK(!k.b.brain.error() && k.off(5, 2) < 5, "%.1f mm off after carrying on", (double)k.off(5, 2));
}

static void stops_and_carries_on_anywhere() {
  for (int i = 1; i < 60; i++) {           // stop at 60 different moments of a drive with turns
    Course k(2, 3, 0);
    k.move(0);
    k.move(90);
    k.move(180);
    k.b.run(i * 0.1f < 1.9f ? i * 0.1f : 1.9f);
    for (float t = 1.9f; t < i * 0.1f; t += 0.1f) {
      k.b.brain.received("{\"t\":\"ping\"}");
      k.b.run(0.1f);
    }
    k.b.brain.received("{\"t\":\"stop\"}");
    k.b.run(0.4f);
    CHECK(fabsf(k.b.speed()) < 1);
    k.b.brain.disconnected();
    k.b.run(1);
    k.b.brain.connected();
    k.b.brain.received("{\"t\":\"welcome\",\"session\":7}");
    k.b.brain.received("{\"t\":\"go\"}");
    k.finish();
    CHECK(!k.b.brain.error() && k.off(3, 3) < 6, "stopped after %.1f s: %s, %.1f mm off", i * 0.1,
          k.b.brain.error() ? k.b.brain.error() : "ok", (double)k.off(3, 3));
    CHECK(k.count("\"t\":\"done\"") == 3);
  }
}

// It keeps rolling for a moment after losing the Mac, perhaps over the edge of a crossing.
static void stops_right_at_a_crossing() {
  float worst = 0;
  for (int i = 0; i < 100; i++) {
    Course k(2, 3, 0);
    k.move(0);
    k.b.run(0.2f + i * 0.01f);
    k.b.brain.disconnected();
    k.b.run(1);
    k.b.brain.connected();
    k.b.brain.received("{\"t\":\"welcome\",\"session\":7}");
    k.b.brain.received("{\"t\":\"go\"}");
    k.finish();
    CHECK(!k.b.brain.error(), "stopped after %.2f s: %s", 0.2 + i * 0.01, k.b.brain.error());
    worst = fmaxf(worst, k.off(3, 3));
  }
  CHECK(worst < 4, "%.1f mm off after stopping near a crossing", (double)worst);
}

static void notices_one_blocked_wheel() {
  Course k(2, 3, 0);
  k.b.left_jammed = true;
  k.move(90);
  k.b.run(1.6f);
  CHECK(k.b.brain.error() && std::string(k.b.brain.error()) == "wheels are stuck", "%s",
        k.b.brain.error() ? k.b.brain.error() : "no error");
}

static void notices_trouble() {
  struct { const char* why; std::function<void(Body&)> harm; } cases[] = {
      {"lost the line", [](Body& b) { b.no_tape = true; }},
      {"wheels are stuck", [](Body& b) { b.jammed = true; }},
      {"lost the line", [](Body& b) { b.y += 60; }},        // pushed aside
  };
  for (auto& t : cases) {
    Course k(1, 2, 0);
    k.move(0);
    k.move(0);
    k.b.run(0.35f);                        // still on its way to the first node
    t.harm(k.b);
    k.finish(5);
    CHECK(k.b.brain.error() && !strcmp(k.b.brain.error(), t.why), "expected %s, got %s", t.why,
          k.b.brain.error() ? k.b.brain.error() : "nothing");
    CHECK(fabsf(k.b.speed()) < 1 && !k.b.brain.moving());
    CHECK(k.count("\"err\",\"seq\":0") == 1);
    k.b.brain.received("{\"t\":\"go\"}");            // it must not move until a person has helped
    k.move(0);
    const float x = k.b.x;
    k.b.run(0.5f);
    CHECK(fabsf(k.b.x - x) < 0.5f && k.b.brain.queued() == 0);
    k.b.brain.disconnected();
    k.b.brain.connected();
    CHECK(k.b.sent.back().find(std::string("\"err\":\"") + t.why) != std::string::npos);
    k.b.no_tape = k.b.jammed = false;
    k.b.place(1, 2, 0);
    k.b.brain.received("{\"t\":\"welcome\",\"session\":7}");
    k.b.brain.received("{\"t\":\"clear\"}");
    k.seq = 0;
    k.move(0);
    k.move(0);
    k.b.brain.received("{\"t\":\"go\"}");
    k.finish();
    CHECK(!k.b.brain.error() && k.off(3, 2) < 5);
  }
}

static void follows_the_protocol() {
  wh::Config c;
  Body b(c, {}, 3, 0, 5, 90, 1);
  b.brain.connected();
  CHECK(b.sent.back() == "{\"t\":\"hello\",\"robot\":3,\"session\":null,\"done\":-1,\"err\":null}", "%s", b.sent.back().c_str());
  b.brain.received("{\"t\":\"welcome\",\"session\":7}");
  b.brain.received("{\"t\":\"act\",\"seq\":0,\"op\":\"lift\"}");
  b.run(1);
  CHECK(b.out.lift == 0, "moved without go");
  b.brain.received("{\"t\":\"act\",\"seq\":0,\"op\":\"lift\"}");
  CHECK(b.brain.queued() == 1, "took the same action twice");
  b.brain.received("{\"t\":\"ping\"}");
  b.brain.received("{\"t\":\"go\"}");
  b.run(1.9f);
  CHECK(b.sent.back() == "{\"t\":\"done\",\"seq\":0}", "%s", b.sent.back().c_str());
  b.brain.received("{\"t\":\"act\",\"seq\":0,\"op\":\"lift\"}");
  CHECK(b.brain.queued() == 0, "did a finished action again");
  b.brain.received("{\"t\":\"ping\"}");
  CHECK(b.sent.back() == "{\"t\":\"state\",\"battery\":7.60,\"queue\":0}", "%s", b.sent.back().c_str());
  b.brain.disconnected();
  b.brain.connected();
  CHECK(b.sent.back() == "{\"t\":\"hello\",\"robot\":3,\"session\":7,\"done\":0,\"err\":null}", "%s", b.sent.back().c_str());
  b.brain.received("{\"t\":\"welcome\",\"session\":8}");
  b.brain.received("{\"t\":\"act\",\"seq\":0,\"op\":\"lower\"}");
  CHECK(b.brain.queued() == 1, "a new session starts counting from 0");
}

int main() {
  struct { const char* name; void (*run)(); } tests[] = {
      {"messages", messages},
      {"sensor", sensor},
      {"follows the protocol", follows_the_protocol},
      {"straight without stopping", straight_without_stopping},
      {"reports nodes when the axle is there", reports_nodes_when_the_axle_is_there},
      {"turns", turns},
      {"pick point", pick_point},
      {"lift", lift},
      {"stops when the Mac is silent", stops_when_the_mac_is_silent},
      {"stops and carries on anywhere", stops_and_carries_on_anywhere},
      {"stops right at a crossing", stops_right_at_a_crossing},
      {"notices trouble", notices_trouble},
      {"notices one blocked wheel", notices_one_blocked_wheel},
      {"long random drives", long_random_drives},
  };
  for (auto& t : tests) {
    const int before = failures;
    t.run();
    printf("%s  %s\n", failures == before ? "ok  " : "FAIL", t.name);
  }
  printf(failures ? "%d checks failed\n" : "all firmware tests passed\n", failures);
  return failures != 0;
}
