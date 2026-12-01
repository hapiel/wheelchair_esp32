#pragma once

// Text commands executed on the chair. They arrive relayed from the dongle
// (any serial line the dongle doesn't handle itself) or on the chair's own USB
// serial. Transport-agnostic: replies go to a callback, one line each.
//
// Never handles driving or heartbeats: those stay in the dongle's 50 Hz
// control stream (D / H), so a relayed line can't keep the chair driving.

#include <Arduino.h>
#include <functional>

using ReplyFn = std::function<void(const String &line)>;

// Executes one line; always produces at least one reply line.
void commandExecute(const char *line, const ReplyFn &reply);
