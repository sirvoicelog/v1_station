#pragma once
#include <cstddef>

#include "protocol.hpp"
#include "station_core.hpp"

namespace station {

// Start the receive task and the heartbeat task. Call after comms::start() (needs its rx queue).
//
// Receive task: drains comms::rx_queue(), tracks every drone that talks to us (online /
//   offline, latest telemetry), prints Log messages, answers a drone's heartbeat Request.
// Heartbeat task: sends HeartbeatType::Send at cfg::kHeartbeatPeriodMs to every drone that
//   has heartbeats enabled. A drone's failsafe disarms when these stop. Every
//   cfg::kPingPeriodMs it also sends a Heartbeat Request: the drone answers those (never the
//   keepalives), and the answers are what keep the drone "online".
void start();

// Enable or disable keepalives for one drone. False = not a unicast MAC, or the table is full.
bool set_heartbeat(const cmd::Mac &drone, bool on);
void clear_heartbeats();

// Wait for one specific answer, for the console's request commands. One waiter at a time
// (the console is single-threaded): expect() arms it and discards anything older, then send
// the request, then wait_reply(). False = nothing matching arrived within timeout_ms.
// The reply is still recorded in the drone table either way.
void expect(const cmd::Mac &from, cmd::Cmd c, uint8_t sub);
bool wait_reply(uint32_t timeout_ms, cmd::Message &out);

// The drone that most recently asked a y/n question (the liftoff test's "apply est?"), so a bare
// `y` or `n` knows whom it answers. False = nobody is waiting for an answer.
bool pending_prompt(cmd::Mac &out);
// Forget the question, but only if it was this drone's (it was answered, or a new test began).
void clear_prompt(const cmd::Mac &drone);

// Copy of the drone table (thread-safe). Returns how many entries were written.
size_t snapshot(Drone *out, size_t cap);

}  // namespace station
