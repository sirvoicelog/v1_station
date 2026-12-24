#pragma once
// Pure bookkeeping for the drones this station talks to: who is online, who gets
// keepalive heartbeats, and the latest telemetry from each. NO ESP-IDF includes, so
// test/host_tests.cpp runs all of it on a PC. station.cpp adds the mutex and the tasks.

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "protocol.hpp"

namespace station {

struct Drone {
    bool     used       = false;
    cmd::Mac mac{};
    bool     heartbeat  = false;   // the station is sending keepalives to this drone
    bool     online     = false;   // something was heard from it within the online timeout
    int64_t  last_rx_us = 0;       // esp_timer time of the newest packet from it
    uint32_t rx_total   = 0;       // packets accepted from it

    // SensorData packets per cmd::SensorType (indexed by the type value, 1..6) and the
    // arrival time of the newest one.
    static constexpr size_t kSensorSlots = 7;
    uint32_t count[kSensorSlots]     = {};
    int64_t  sample_us[kSensorSlots] = {};

    cmd::ImuBody    imu{};
    cmd::FlowBody   flow{};
    cmd::ScalarBody batt{};            // pack volts
    cmd::ScalarBody temp{};            // deg C
    uint8_t         tof_valid      = 0;   // zones with a reading, of 64
    uint16_t        tof_nearest_mm = 0;   // 0 = none
};

// ---- Questions a drone asks ----
// The liftoff test ends a tip report with a line starting like this, and `y` / `n` answer it
// (drone/components/control/command_task.cpp prints it; keep the two in step).
constexpr char kApplyPrompt[] = "apply est?";
inline bool is_apply_prompt(const char *text, size_t n)
{
    constexpr size_t k = sizeof(kApplyPrompt) - 1;
    return text != nullptr && n >= k && std::memcmp(text, kApplyPrompt, k) == 0;
}

// ---- What the console is waiting for ----
// expect() on a sub with this value matches any sub of that cmd.
constexpr uint8_t kAnySub = 0xFF;

struct Expectation {
    bool     armed = false;
    cmd::Mac from{};
    cmd::Cmd c     = cmd::Cmd::Heartbeat;
    uint8_t  sub   = 0;
};

// Is `m` the answer? A drone answers a request with the data asked for, or with a Log packet
// saying what happened or why it can't ("no data: sensor 4", "arm refused: no link"). Both
// count, but only from the drone that was asked.
inline bool answers(const Expectation &e, const cmd::Message &m)
{
    if (!e.armed || !(e.from == m.src)) return false;
    if (m.h.cmd == cmd::Cmd::Log) return true;
    return m.h.cmd == e.c && (e.sub == kAnySub || m.h.sub == e.sub);
}

// Zones with a reading (of 64) and the nearest one in mm (0 = none).
inline void tof_summary(const cmd::TofBody &b, uint8_t &valid, uint16_t &nearest)
{
    valid = 0;
    nearest = 0;
    for (int i = 0; i < 64; i++) {
        const uint16_t mm = b.mm[i];
        if (mm == 0) continue;                       // 0 = invalid zone
        ++valid;
        if (nearest == 0 || mm < nearest) nearest = mm;
    }
}

template <size_t N>
class DroneTable {
public:
    Drone *find(const cmd::Mac &mac)
    {
        for (Drone &d : d_) if (d.used && d.mac == mac) return &d;
        return nullptr;
    }

    // nullptr when `mac` is not a unicast address or the table is full.
    Drone *find_or_add(const cmd::Mac &mac)
    {
        if (!cmd::is_unicast(mac)) return nullptr;
        if (Drone *d = find(mac)) return d;
        for (Drone &d : d_) {
            if (!d.used) { d = Drone{}; d.used = true; d.mac = mac; return &d; }
        }
        return nullptr;
    }

    // A validated packet arrived (cmd::Message::src / rx_us are stamped by comms).
    // Marks the sender online and keeps the newest telemetry. `came_online` is true
    // when this packet flipped it from offline to online. False = sender not tracked.
    bool record(const cmd::Message &m, bool &came_online)
    {
        came_online = false;
        Drone *d = find_or_add(m.src);
        if (d == nullptr) return false;

        if (m.rx_us > d->last_rx_us) d->last_rx_us = m.rx_us;
        ++d->rx_total;
        if (!d->online) { d->online = true; came_online = true; }
        if (m.h.cmd == cmd::Cmd::SensorData) store(*d, m);
        return true;
    }

    // Turning it on for a drone not seen yet adds it. Turning it off for an unknown
    // drone is a no-op, and one that never spoke is dropped again so a mistyped MAC does
    // not hold a slot. False = bad address or table full.
    bool set_heartbeat(const cmd::Mac &mac, bool on)
    {
        if (!cmd::is_unicast(mac)) return false;
        if (!on) {
            if (Drone *d = find(mac)) { d->heartbeat = false; release_if_unheard(*d); }
            return true;
        }
        Drone *d = find_or_add(mac);
        if (d == nullptr) return false;
        d->heartbeat = true;
        return true;
    }

    void clear_heartbeats()
    {
        for (Drone &d : d_) { d.heartbeat = false; release_if_unheard(d); }
    }

    size_t heartbeat_targets(cmd::Mac *out, size_t cap) const
    {
        size_t n = 0;
        for (const Drone &d : d_) {
            if (d.used && d.heartbeat && n < cap) out[n++] = d.mac;
        }
        return n;
    }

    // Marks drones silent for longer than timeout_us as offline and reports each once.
    size_t expire(int64_t now_us, int64_t timeout_us, cmd::Mac *out, size_t cap)
    {
        size_t n = 0;
        for (Drone &d : d_) {
            if (!d.used || !d.online || now_us - d.last_rx_us <= timeout_us) continue;
            d.online = false;
            if (n < cap) out[n++] = d.mac;
        }
        return n;
    }

    size_t snapshot(Drone *out, size_t cap) const
    {
        size_t n = 0;
        for (const Drone &d : d_) if (d.used && n < cap) out[n++] = d;
        return n;
    }

private:
    static void release_if_unheard(Drone &d) { if (d.used && d.rx_total == 0) d = Drone{}; }

    static void store(Drone &d, const cmd::Message &m)
    {
        const uint8_t t = m.h.sub;
        if (t == 0 || t >= Drone::kSensorSlots) return;
        ++d.count[t];
        d.sample_us[t] = m.rx_us;

        switch (static_cast<cmd::SensorType>(t)) {
        case cmd::SensorType::Imu:     d.imu  = m.get<cmd::ImuBody>();    break;
        case cmd::SensorType::Flow:    d.flow = m.get<cmd::FlowBody>();   break;
        case cmd::SensorType::Voltage: d.batt = m.get<cmd::ScalarBody>(); break;
        case cmd::SensorType::Temp:    d.temp = m.get<cmd::ScalarBody>(); break;
        case cmd::SensorType::Tof:
            tof_summary(m.get<cmd::TofBody>(), d.tof_valid, d.tof_nearest_mm);
            break;
        case cmd::SensorType::Uwb: break;                    // no body defined yet
        }
    }

    Drone d_[N];
};

}  // namespace station
