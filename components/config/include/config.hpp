#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"

// Station configuration. (The drone-only pins, PWM, battery and sensor settings that
// came over with the drone project are gone.)
namespace cfg {

// ---- Cores and task priorities ----
// The Wi-Fi task runs at priority 23, so everything here stays below it.
// Highest first: heartbeat 5 > rx 4 > comms tx 3 > console REPL 2 (the IDF default).
constexpr BaseType_t  kCommsCore     = 0;   // ESP-NOW tx task
constexpr BaseType_t  kAppCore       = 1;   // station rx + heartbeat tasks

constexpr UBaseType_t kHeartbeatPrio = 5;
constexpr UBaseType_t kRxPrio        = 4;
constexpr UBaseType_t kCommsTxPrio   = 3;

constexpr uint32_t    kStackDefault  = 4096;
constexpr uint32_t    kReplStack     = 6144;   // console task: 'local status' prints floats

// ---- ESP-NOW ----
constexpr size_t   kTxQueueCapacity = 16;
constexpr size_t   kRxQueueLen      = 16;      // up to kMaxDrones streams at once
constexpr uint32_t kTxTimeoutMs     = 100;     // how long the tx task waits for the radio's verdict
constexpr uint32_t kLinkResyncMs    = 1000;    // a sender silent this long may restart its counters
constexpr size_t   kMaxRxPeers      = 8;       // replay-filter slots in comms (one per sender)
constexpr uint8_t  kChannel         = 1;       // every node must use the same one

// Role. The station accepts what drones send (SensorData, Log, Heartbeat) and drops anything
// that only a drone should receive (Motion, MotionRaw, ...).
constexpr bool kIsDrone = false;

// DEV ONLY. When false, comms accepts packets only from kPeerMac. A station hears many
// drones, so one fixed MAC does not fit; real pairing should come from the alias table.
constexpr bool kAcceptAnySource = true;
constexpr std::array<uint8_t, 6> kPeerMac = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };   // unused while kAcceptAnySource

// ---- Station ----
constexpr uint8_t  kRetries           = 3;     // extra attempts for commands (no ACK -> resend)
constexpr uint32_t kHeartbeatPeriodMs = 100;   // a drone's failsafe wants >= 10 Hz (it trips at 400 ms)
constexpr uint32_t kOnlineTimeoutMs   = 1500;  // silent this long -> reported offline
constexpr uint32_t kPingPeriodMs      = 500;   // drones with heartbeats on are also pinged (Heartbeat Request) this often,
                                               // so their replies keep "online" truthful (the drone never answers keepalives)
constexpr uint32_t kReplyWaitMs       = 300;   // how long `drone ... request` commands wait for the answer
constexpr size_t   kMaxDrones         = kMaxRxPeers;

// The range the drone accepts for a motor strength (its cfg::kStrengthMin / kStrengthMax: keep them in step).
// The drone refuses anything else; this only saves a round trip.
constexpr float    kStrengthMin       = 0.50f;
constexpr float    kStrengthMax       = 2.00f;

// ---- Defaults loaded at boot ----
// Aliases that exist as soon as the station starts, so there is nothing to retype after a
// reset. `local alias add/remove` still work on top of them (those changes last until reset).
// Heartbeats are never on by default: a drone only gets them when you turn them on.
struct DefaultAlias {
    const char                *name;   // no ':' and not "all"
    std::array<uint8_t, 6>     mac;    // the drone's "my STA MAC", printed at its boot
};
constexpr DefaultAlias kDefaultAliases[] = {
    { "d", { 0x98, 0xA3, 0x16, 0xEF, 0xB9, 0xB8 } },   // the bench drone
};

static_assert(kMaxDrones >= 1, "need room for at least one drone");
static_assert(kPingPeriodMs >= kHeartbeatPeriodMs, "ping is a multiple of the heartbeat tick");

}  // namespace cfg
