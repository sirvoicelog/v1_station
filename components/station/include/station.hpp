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
//   has heartbeats enabled. A drone's failsafe disarms when these stop.
void start();

// Enable or disable keepalives for one drone. False = not a unicast MAC, or the table is full.
bool set_heartbeat(const cmd::Mac &drone, bool on);
void clear_heartbeats();

// Copy of the drone table (thread-safe). Returns how many entries were written.
size_t snapshot(Drone *out, size_t cap);

}  // namespace station
