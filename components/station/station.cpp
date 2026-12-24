#include "station.hpp"

#include <algorithm>
#include <cstdint>
#include <mutex>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"

#include "comms.hpp"
#include "config.hpp"

namespace station {
namespace {

constexpr const char *TAG = "station";

DroneTable<cfg::kMaxDrones> g_table;   // guarded by g_mtx
std::mutex                  g_mtx;

// The console's pending request (see expect()). Guarded by g_mtx; the semaphore wakes the console.
struct Waiter {
    Expectation  e;
    cmd::Message msg;
};
Waiter            g_wait;
SemaphoreHandle_t g_wait_sem = nullptr;

// Who last asked a y/n question. Guarded by g_mtx.
struct Prompt { bool armed = false; cmd::Mac from{}; };
Prompt g_prompt;

TickType_t ms_to_ticks(uint32_t ms)
{
    const TickType_t t = pdMS_TO_TICKS(ms);
    return t == 0 ? 1 : t;   // never 0: a zero wait would spin
}

void handle(const cmd::Message &m)
{
    bool came_online = false;
    bool tracked     = false;
    bool announce    = false;   // only drones we are heartbeating are expected to stay up
    {
        std::lock_guard<std::mutex> lk(g_mtx);
        tracked = g_table.record(m, came_online);
        if (tracked) {
            const Drone *d = g_table.find(m.src);
            announce = d != nullptr && d->heartbeat;
        }
    }

    if (!tracked) {
        static int64_t last_warn_us = 0;   // rx task only
        const int64_t now = esp_timer_get_time();
        if (now - last_warn_us > 1'000'000) {
            last_warn_us = now;
            ESP_LOGW(TAG, "drone table full, ignoring " MACSTR, MAC2STR(m.src));
        }
        return;
    }
    if (came_online && announce) ESP_LOGI(TAG, MACSTR " online", MAC2STR(m.src));

    bool hit = false;   // is this what the console is waiting for?
    {
        std::lock_guard<std::mutex> lk(g_mtx);
        if (answers(g_wait.e, m)) {
            g_wait.msg      = m;
            g_wait.e.armed  = false;
            hit = true;
        }
    }
    if (hit) xSemaphoreGive(g_wait_sem);

    switch (m.h.cmd) {
    case cmd::Cmd::Log: {
        const cmd::LogBody b = m.get<cmd::LogBody>();
        const int n = std::min<int>(b.len, static_cast<int>(sizeof(b.text)));   // not null-terminated
        const bool prompt = is_apply_prompt(b.text, static_cast<size_t>(n));
        if (prompt) {   // remember whom a bare `y` / `n` answers
            std::lock_guard<std::mutex> lk(g_mtx);
            g_prompt.armed = true;
            g_prompt.from  = m.src;
        }
        if (hit) break;   // the console prints it on the line of the command it answers
        switch (static_cast<cmd::LogType>(m.h.sub)) {
        case cmd::LogType::Error:   ESP_LOGE(TAG, MACSTR " %.*s", MAC2STR(m.src), n, b.text); break;
        case cmd::LogType::Warning: ESP_LOGW(TAG, MACSTR " %.*s", MAC2STR(m.src), n, b.text); break;
        case cmd::LogType::Info:    ESP_LOGI(TAG, MACSTR " %.*s", MAC2STR(m.src), n, b.text); break;
        }
        if (prompt) ESP_LOGI(TAG, MACSTR " -> type 'y' to apply the estimate, 'n' to drop it", MAC2STR(m.src));
        break;
    }
    case cmd::Cmd::Heartbeat:
        if (m.h.sub == static_cast<uint8_t>(cmd::HeartbeatType::Request)) {   // "are you alive?" -> yes
            comms::send_cmd(m.src, cmd::Cmd::Heartbeat,
                            static_cast<uint8_t>(cmd::HeartbeatType::Send), sendq::Priority::Normal);
        }
        break;
    default:
        break;   // SensorData is already stored by record()
    }
}

void expire_offline()
{
    cmd::Mac gone[cfg::kMaxDrones];
    size_t n;
    {
        std::lock_guard<std::mutex> lk(g_mtx);
        n = g_table.expire(esp_timer_get_time(),
                           static_cast<int64_t>(cfg::kOnlineTimeoutMs) * 1000, gone, cfg::kMaxDrones);
        size_t keep = 0;   // a drone nobody is heartbeating just went quiet after a one-shot request: not news
        for (size_t i = 0; i < n; i++) {
            const Drone *d = g_table.find(gone[i]);
            if (d != nullptr && d->heartbeat) gone[keep++] = gone[i];
        }
        n = keep;
    }
    for (size_t i = 0; i < n; i++) {
        ESP_LOGW(TAG, MACSTR " offline (silent for %u ms)", MAC2STR(gone[i]),
                 static_cast<unsigned>(cfg::kOnlineTimeoutMs));
    }
}

void rx_task(void *)
{
    cmd::Message m;
    for (;;) {
        if (xQueueReceive(comms::rx_queue(), &m, ms_to_ticks(100)) == pdTRUE) handle(m);
        expire_offline();   // also runs when nothing arrives: silence is what it detects
    }
}

void heartbeat_task(void *)
{
    constexpr unsigned kPingEvery = cfg::kPingPeriodMs / cfg::kHeartbeatPeriodMs;   // in ticks
    unsigned tick = 0;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, ms_to_ticks(cfg::kHeartbeatPeriodMs));

        cmd::Mac targets[cfg::kMaxDrones];
        size_t n;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            n = g_table.heartbeat_targets(targets, cfg::kMaxDrones);
        }
        if (n == 0) continue;

        // One packet, one counter, queued once per drone. Retries 0: a late heartbeat is
        // useless and the next one is only kHeartbeatPeriodMs away.
        comms::send_cmd_multi(targets, n, cmd::Cmd::Heartbeat,
                              static_cast<uint8_t>(cmd::HeartbeatType::Send),
                              sendq::Priority::High, 0);

        // Same priority as the keepalives so the shared Heartbeat counter stays in order.
        if (++tick % kPingEvery == 0) {
            comms::send_cmd_multi(targets, n, cmd::Cmd::Heartbeat,
                                  static_cast<uint8_t>(cmd::HeartbeatType::Request),
                                  sendq::Priority::High, 0);
        }
    }
}

}  // namespace

void start()
{
    g_wait_sem = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(rx_task,        "station_rx", cfg::kStackDefault, nullptr,
                            cfg::kRxPrio,        nullptr, cfg::kAppCore);
    xTaskCreatePinnedToCore(heartbeat_task, "station_hb", cfg::kStackDefault, nullptr,
                            cfg::kHeartbeatPrio, nullptr, cfg::kAppCore);
}

void expect(const cmd::Mac &from, cmd::Cmd c, uint8_t sub)
{
    {
        std::lock_guard<std::mutex> lk(g_mtx);
        g_wait.e = Expectation{true, from, c, sub};
    }
    xSemaphoreTake(g_wait_sem, 0);   // forget a stale wake-up from an earlier request
}

bool wait_reply(uint32_t timeout_ms, cmd::Message &out)
{
    if (xSemaphoreTake(g_wait_sem, ms_to_ticks(timeout_ms)) == pdTRUE) {
        std::lock_guard<std::mutex> lk(g_mtx);
        out = g_wait.msg;
        return true;
    }
    std::lock_guard<std::mutex> lk(g_mtx);
    g_wait.e.armed = false;   // gave up; a late answer is printed normally
    return false;
}

bool pending_prompt(cmd::Mac &out)
{
    std::lock_guard<std::mutex> lk(g_mtx);
    if (!g_prompt.armed) return false;
    out = g_prompt.from;
    return true;
}

void clear_prompt(const cmd::Mac &drone)
{
    std::lock_guard<std::mutex> lk(g_mtx);
    if (g_prompt.armed && g_prompt.from == drone) g_prompt.armed = false;
}

bool set_heartbeat(const cmd::Mac &drone, bool on)
{
    std::lock_guard<std::mutex> lk(g_mtx);
    return g_table.set_heartbeat(drone, on);
}

void clear_heartbeats()
{
    std::lock_guard<std::mutex> lk(g_mtx);
    g_table.clear_heartbeats();
}

size_t snapshot(Drone *out, size_t cap)
{
    std::lock_guard<std::mutex> lk(g_mtx);
    return g_table.snapshot(out, cap);
}

}  // namespace station
