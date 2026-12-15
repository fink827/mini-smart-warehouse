// Reads one line from the Mac. The messages are flat JSON objects (see controller/protocol.py),
// so this is a small checker for exactly that, not a general JSON library.
#pragma once

namespace wh {

struct Message {
  enum Kind { BAD, WELCOME, ACT, GO, STOP, CLEAR, PING } kind = BAD;
  enum Op { MOVE, LIFT, LOWER } op = MOVE;
  long session = 0;
  long seq = 0;
  int turn = 0;       // degrees, positive = left
  float dist = 1.0f;  // cells to drive
  bool up = false;    // lift up while driving
};

// Returns a message of kind BAD if the line isn't a complete, valid message.
Message parse(const char* line);

}  // namespace wh
