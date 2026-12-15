#include "message.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace wh {
namespace {

struct Reader {
  const char* p;
  bool ok = true;

  void space() { while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++; }

  bool take(char c) {
    space();
    if (*p != c) return false;
    p++;
    return true;
  }

  // Copies a string's text. Longer ones are cut: no name we know is that long.
  void text(char* out, int size) {
    int n = 0;
    if (!take('"')) { ok = false; return; }
    while (*p && *p != '"') {
      if (*p == '\\' && *++p == 0) break;
      if (n < size - 1) out[n++] = *p;
      p++;
    }
    out[n] = 0;
    if (*p != '"') { ok = false; return; }
    p++;
  }

  double number() {
    space();
    // strtod also takes "nan", "inf" and hex, which aren't JSON
    if (*p != '-' && (*p < '0' || *p > '9')) { ok = false; return 0; }
    char* end;
    double v = strtod(p, &end);
    if (end == p || !isfinite(v)) ok = false;
    p = end;
    return v;
  }

  // Steps over a value we don't need: a string, number, word or flat array.
  void skip() {
    char ignore[2];
    space();
    if (*p == '"') {
      text(ignore, sizeof ignore);
    } else if (*p == '[') {
      p++;
      while (ok && !take(']')) {
        space();
        if (*p == '"') text(ignore, sizeof ignore);
        else if (*p == ',') p++;
        else if (*p == 0 || *p == '[' || *p == '{') ok = false;
        else p++;
      }
    } else if (*p == '-' || (*p >= '0' && *p <= '9')) {
      number();
    } else {
      const char* start = p;
      while (*p >= 'a' && *p <= 'z') p++;
      if (p == start) ok = false;
    }
  }
};

bool whole(double v, double limit) { return v == floor(v) && fabs(v) <= limit; }

}  // namespace

Message parse(const char* line) {
  Message m;
  const Message bad;
  Reader r{line};
  char type[12] = "", op[12] = "";
  double seq = NAN, session = NAN, turn = NAN, dist = NAN, up = NAN;
  if (!r.take('{')) return bad;
  do {
    char key[12];
    r.text(key, sizeof key);
    if (!r.ok || !r.take(':')) return bad;
    if (!strcmp(key, "t")) r.text(type, sizeof type);
    else if (!strcmp(key, "op")) r.text(op, sizeof op);
    else if (!strcmp(key, "seq")) seq = r.number();
    else if (!strcmp(key, "session")) session = r.number();
    else if (!strcmp(key, "turn")) turn = r.number();
    else if (!strcmp(key, "dist")) dist = r.number();
    else if (!strcmp(key, "up")) up = r.number();
    else r.skip();
    if (!r.ok) return bad;
  } while (r.take(','));
  if (!r.take('}')) return bad;
  r.space();
  if (*r.p) return bad;

  const double big = 2147483647.0;
  if (!strcmp(type, "go")) m.kind = Message::GO;
  else if (!strcmp(type, "stop")) m.kind = Message::STOP;
  else if (!strcmp(type, "clear")) m.kind = Message::CLEAR;
  else if (!strcmp(type, "ping")) m.kind = Message::PING;
  else if (!strcmp(type, "welcome")) {
    if (!whole(session, big)) return bad;
    m.kind = Message::WELCOME;
    m.session = (long)session;
  } else if (!strcmp(type, "act")) {
    if (!whole(seq, big) || seq < 0) return bad;
    m.kind = Message::ACT;
    m.seq = (long)seq;
    if (!strcmp(op, "lift")) m.op = Message::LIFT;
    else if (!strcmp(op, "lower")) m.op = Message::LOWER;
    else if (!strcmp(op, "move")) {
      m.op = Message::MOVE;
      if (!(turn == 0 || turn == 90 || turn == -90 || turn == 180)) return bad;
      if (!(dist == 1.0 || dist == 0.5)) return bad;
      if (!(up == 0 || up == 1)) return bad;
      m.up = up == 1;
      m.turn = (int)turn;
      m.dist = (float)dist;
    } else {
      return bad;
    }
  }
  return m;
}

}  // namespace wh
