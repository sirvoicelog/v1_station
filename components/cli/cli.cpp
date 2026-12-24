#include "cli.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_console.h"
#include "esp_err.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "cli_parse.hpp"
#include "comms.hpp"
#include "comms_wrapper.hpp"
#include "config.hpp"
#include "protocol.hpp"
#include "station.hpp"

namespace cli {

namespace {

constexpr const char *TAG  = "cli";
constexpr const char *kAll = "all";   // reserved target: every alias

// ---- Name -> enum tables for `local` (command and subcommands) ----
enum class LocalCommands : uint8_t {
    Alias = 0,
    Heartbeat,
    Status,
    Stats,
    Config,
    COUNT
};
enum class AliasSubcommand : uint8_t {
    Add = 0,
    Remove,
    List,
    COUNT
};
enum class ConfigSubcommand : uint8_t {
    Test = 0,
    COUNT
};

// ---- Name -> enum tables for `drone` (command and subcommands) ----
enum class DroneCommands : uint8_t {
    Motion = 0,
    MotionRaw,
    SensorReq,
    Heartbeat,
    Test,
    Config,
    COUNT
};
enum class MotionSubcommand : uint8_t {
    Prearm = 0,
    Arm,
    Disarm,
    Cut,
    Launch,
    Land,
    Hover,
    SetAltitude,
    SetYaw,
    MoveTo,
    AbsMoveTo,
    COUNT
};
enum class MotionRawSubcommand : uint8_t {
    SetRates = 0,
    SetAttitude,
    SetVelocity,
    COUNT
};
enum class SensorReqSubcommand : uint8_t {
    RequestData = 0,
    Restart,
    COUNT
};
enum class HeartbeatSubcommand : uint8_t {
    Request = 0,
    COUNT
};

enum class TestSubcommand : uint8_t {
    Test = 0,
    Ramp,
    Corner,
    BiasCorner,
    Liftoff,
    Accept,
    Decline,
    COUNT
};
enum class ParamSubcommand : uint8_t {   // `drone <t> config ...`: the drone's live-tunable values
    Set = 0,
    Get,
    Reset,
    COUNT
};

constexpr std::array<std::pair<std::string_view, LocalCommands>, static_cast<size_t>(LocalCommands::COUNT)> commandTable = {{
    {"alias",     LocalCommands::Alias},
    {"heartbeat", LocalCommands::Heartbeat},
    {"status",    LocalCommands::Status},
    {"stats",     LocalCommands::Stats},
    {"config",    LocalCommands::Config},
}};

constexpr std::array<std::pair<std::string_view, AliasSubcommand>, static_cast<size_t>(AliasSubcommand::COUNT)> aliasSubcommandTable = {{
    {"add",    AliasSubcommand::Add},
    {"remove", AliasSubcommand::Remove},
    {"list",   AliasSubcommand::List},
}};

constexpr std::array<std::pair<std::string_view, ConfigSubcommand>, static_cast<size_t>(ConfigSubcommand::COUNT)> configSubcommandTable = {{
    {"test", ConfigSubcommand::Test},
}};

constexpr std::array<std::pair<std::string_view, DroneCommands>, static_cast<size_t>(DroneCommands::COUNT)> droneCommandTable = {{
    {"motion",     DroneCommands::Motion},
    {"motion_raw", DroneCommands::MotionRaw},
    {"sensor_req", DroneCommands::SensorReq},
    {"heartbeat",  DroneCommands::Heartbeat},
    {"test",       DroneCommands::Test},
    {"config",     DroneCommands::Config},
}};

constexpr std::array<std::pair<std::string_view, MotionSubcommand>, static_cast<size_t>(MotionSubcommand::COUNT)> motionSubcommandTable = {{
    {"prearm",       MotionSubcommand::Prearm},
    {"arm",          MotionSubcommand::Arm},
    {"disarm",       MotionSubcommand::Disarm},
    {"cut",          MotionSubcommand::Cut},
    {"launch",       MotionSubcommand::Launch},
    {"land",         MotionSubcommand::Land},
    {"hover",        MotionSubcommand::Hover},
    {"set_altitude", MotionSubcommand::SetAltitude},
    {"set_yaw",      MotionSubcommand::SetYaw},
    {"move_to",      MotionSubcommand::MoveTo},
    {"abs_move_to",  MotionSubcommand::AbsMoveTo},
}};

constexpr std::array<std::pair<std::string_view, MotionRawSubcommand>, static_cast<size_t>(MotionRawSubcommand::COUNT)> motionRawSubcommandTable = {{
    {"set_rates",    MotionRawSubcommand::SetRates},
    {"set_attitude", MotionRawSubcommand::SetAttitude},
    {"set_velocity", MotionRawSubcommand::SetVelocity},
}};

constexpr std::array<std::pair<std::string_view, SensorReqSubcommand>, static_cast<size_t>(SensorReqSubcommand::COUNT)> sensorReqSubcommandTable = {{
    {"request_data", SensorReqSubcommand::RequestData},
    {"restart",      SensorReqSubcommand::Restart},
}};

constexpr std::array<std::pair<std::string_view, HeartbeatSubcommand>, static_cast<size_t>(HeartbeatSubcommand::COUNT)> heartbeatSubcommandTable = {{
    {"request", HeartbeatSubcommand::Request},
}};

constexpr std::array<std::pair<std::string_view, TestSubcommand>, static_cast<size_t>(TestSubcommand::COUNT)> testSubcommandTable = {{
    {"test", TestSubcommand::Test},
    {"ramp", TestSubcommand::Ramp},
    {"corner", TestSubcommand::Corner},
    {"bias_corner", TestSubcommand::BiasCorner},
    {"liftoff", TestSubcommand::Liftoff},
    {"accept", TestSubcommand::Accept},
    {"decline", TestSubcommand::Decline},
}};

constexpr std::array<std::pair<std::string_view, ParamSubcommand>, static_cast<size_t>(ParamSubcommand::COUNT)> paramSubcommandTable = {{
    {"set",   ParamSubcommand::Set},
    {"get",   ParamSubcommand::Get},
    {"reset", ParamSubcommand::Reset},
}};

template <typename Enum, size_t N>
constexpr std::optional<Enum> convert_to_enum(
    std::string_view s,
    const std::array<std::pair<std::string_view, Enum>, N>& table) {

    const auto it = std::ranges::find(table, s, &std::pair<std::string_view, Enum>::first);
    if (it != table.end()) {
        return it->second;
    }
    return std::nullopt;
}

// Only touched from the console task (every command runs there), so no lock.
std::vector<DroneAlias> g_aliases;

// ---- Formatting -------------------------------------------------------------------

std::string mac_str(const cmd::Mac &m)
{
    char b[18];
    std::snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
    return b;
}

// "drone1 (AA:BB:..)" when the MAC has an alias, otherwise just the MAC.
std::string label(const cmd::Mac &m)
{
    for (const DroneAlias &a : g_aliases) {
        if (a.mac == m) return a.name + " (" + mac_str(m) + ")";
    }
    return mac_str(m);
}

// "412 ms", "27.5 s", "3 min 4 s"
std::string fmt_age(long long ms)
{
    char b[32];
    if (ms < 1000)       std::snprintf(b, sizeof(b), "%lld ms", ms);
    else if (ms < 60000) std::snprintf(b, sizeof(b), "%.1f s", static_cast<double>(ms) / 1000.0);
    else                 std::snprintf(b, sizeof(b), "%lld min %lld s", ms / 60000, (ms % 60000) / 1000);
    return b;
}

std::string imu_str(const cmd::ImuBody &b)
{
    char s[128];
    std::snprintf(s, sizeof(s), "rpy[%.1f %.1f %.1f] gyro[%.1f %.1f %.1f] acc[%.2f %.2f %.2f]",
                  b.rpy[0], b.rpy[1], b.rpy[2], b.gyro[0], b.gyro[1], b.gyro[2], b.acc[0], b.acc[1], b.acc[2]);
    return s;
}

std::string flow_str(const cmd::FlowBody &b)
{
    char s[96];
    std::snprintf(s, sizeof(s), "dist %d mm  quality range %u flow %u  v(%.2f, %.2f)",
                  static_cast<int>(b.dist_mm), static_cast<unsigned>(b.range_q), static_cast<unsigned>(b.flow_q),
                  b.vx, b.vy);
    return s;
}

std::string tof_str(uint8_t valid, uint16_t nearest)
{
    char s[64];
    std::snprintf(s, sizeof(s), "%u/64 zones valid, nearest %u mm", static_cast<unsigned>(valid),
                  static_cast<unsigned>(nearest));
    return s;
}

// A SensorData message as one line: "imu  rpy[..] ...", "batt 11.84 V", ...
std::string sensor_str(const cmd::Message &m)
{
    char s[24];
    switch (static_cast<cmd::SensorType>(m.h.sub)) {
    case cmd::SensorType::Imu:  return "imu   " + imu_str(m.get<cmd::ImuBody>());
    case cmd::SensorType::Flow: return "flow  " + flow_str(m.get<cmd::FlowBody>());
    case cmd::SensorType::Tof: {
        uint8_t valid; uint16_t nearest;
        station::tof_summary(m.get<cmd::TofBody>(), valid, nearest);
        return "tof   " + tof_str(valid, nearest);
    }
    case cmd::SensorType::Voltage:
        std::snprintf(s, sizeof(s), "batt  %.2f V", m.get<cmd::ScalarBody>().value);
        return s;
    case cmd::SensorType::Temp:
        std::snprintf(s, sizeof(s), "temp  %.1f C", m.get<cmd::ScalarBody>().value);
        return s;
    case cmd::SensorType::Uwb:  return "uwb";
    }
    return "?";
}

// "[warn] arm refused: no link"
std::string log_str(const cmd::Message &m)
{
    const cmd::LogBody b = m.get<cmd::LogBody>();
    const char *lv = "info";
    if (m.h.sub == static_cast<uint8_t>(cmd::LogType::Warning)) lv = "warn";
    if (m.h.sub == static_cast<uint8_t>(cmd::LogType::Error))   lv = "error";
    const size_t n = std::min<size_t>(b.len, sizeof(b.text));   // not null-terminated
    return std::string("[") + lv + "] " + std::string(b.text, n);
}

void print_drone_usage()
{
    std::printf(
        "usage: drone <alias|MAC|all> <command> <sub> [args...]\n"
        "  motion      prearm | arm | disarm | cut | launch | land | hover   (no args)\n"
        "              (prearm needs a live heartbeat; arm only works after prearm and spins the motors)\n"
        "              set_altitude <f> | set_yaw <f>\n"
        "              move_to | abs_move_to   <f> <f> <f> <f>\n"
        "  motion_raw  set_rates <roll> <pitch> <yaw> <thrust>\n"
        "              set_attitude <qw> <qx> <qy> <qz> <thrust>\n"
        "              set_velocity <vx> <vy> <vz> <yawrate>\n"
        "  sensor_req  request_data | restart   <sensor: 1 imu, 2 flow, 3 tof, 4 uwb, 5 volt, 6 temp>\n"
        "  heartbeat   request   (one ping; for keepalives use 'local heartbeat')\n"
        "request_data and heartbeat request wait for the drone's answer and print it.\n"
        "  test        test   spin the motors for a second (drone-side macro)\n"
        "              ramp   raise all motors slowly until the drone moves; reports the duty\n"
        "              corner ramp ONE motor at a time (m1..m4), pausing until the drone is flat again;\n"
        "                     reports each lift duty and a multiplier per motor (takes about a minute)\n"
        "              bias_corner  same, with the other three held near lift while one ramps (m1..m4);\n"
        "                     a corner whose bias alone tips the drone is logged as 'bias tipped' (about 2 minutes)\n"
        "              (ramp/corner/bias_corner: props off or restrained; keep 'local heartbeat' on until they end)\n"
        "              liftoff  all motors up (each scaled by its strength, see config) until it moves. Must start level\n"
        "                     and still. If it TIPS the motors are cut at once, the tilt is reported and better strengths are\n"
        "                     proposed: answer with 'y' (apply) or 'n' (drop). If it rises level it holds ~0.4 s and lands.\n"
        "                     (restrained, with slack for a few cm of rise; keep 'local heartbeat' on; a hand near 'motion cut')\n"
        "              accept | decline   the same as 'y' / 'n' (explicit target)\n"
        "  config      set <m1..m4> <strength>   a motor's relative strength, live: 1.0 = average, 0.5..2.0.\n"
        "                     Above 1 = the motor gets more out of each volt, so liftoff gives it LESS command.\n"
        "                     (the inverse of the corner test's multiplier). Takes effect at the next 'test liftoff'.\n"
        "              get | reset   show all four | all back to 1.0\n"
        "y / n [alias|MAC]  answer the drone's 'apply est?' question (no target: whoever asked last)\n"
    );
}

void print_local_usage()
{
    std::printf(
        "usage: local <command>\n"
        "  alias add <name> <MAC> | alias remove <name> | alias list\n"
        "  heartbeat                            list the drones being heartbeated\n"
        "  heartbeat <alias|MAC|all> <on|off>   keepalive stream; a drone disarms without it\n"
        "  heartbeat off                        stop every heartbeat\n"
        "  status                               every drone: online, heartbeat, latest telemetry\n"
        "  stats                                radio counters (why a packet did not arrive)\n"
        "  config test\n");
}

// ---- Target lookup ----------------------------------------------------------------

// Alias, then "AA:BB:CC:DD:EE:FF". "all" becomes every alias. Prints why when it fails.
bool resolve_targets(const char *arg, std::vector<cmd::Mac> &out)
{
    out.clear();
    if (std::strcmp(arg, kAll) == 0) {
        for (const DroneAlias &a : g_aliases) out.push_back(a.mac);
        if (out.empty()) {
            std::printf("no aliases defined: add one with 'local alias add <name> <MAC>'\n");
            return false;
        }
        return true;
    }

    cmd::Mac m = get_mac(arg);
    if (!cmd::is_unicast(m) && !parse::to_mac(arg, m)) {
        std::printf("unknown alias or invalid MAC: %s\n", arg);
        return false;
    }
    if (!cmd::is_unicast(m)) {
        std::printf("not a unicast MAC (broadcast, multicast and all-zero are refused): %s\n", arg);
        return false;
    }
    out.push_back(m);
    return true;
}

// ---- `drone` ----------------------------------------------------------------------

enum class Kind { None, Float1, Float4, Float5, Sensor, ParamSet };

int arg_count(Kind k)
{
    switch (k) {
    case Kind::None:   return 0;
    case Kind::Float1: return 1;
    case Kind::Float4: return 4;
    case Kind::Float5: return 5;
    case Kind::Sensor: return 1;
    case Kind::ParamSet: return 2;   // <m1..m4> <value>
    }
    return 0;
}

// What arguments a (cmd, sub) takes, or nullopt if the station does not send it.
std::optional<Kind> kind_of(cmd::Cmd c, uint8_t sub)
{
    switch (c) {
    case cmd::Cmd::Motion:
        switch (static_cast<cmd::MotionType>(sub)) {
        case cmd::MotionType::Prearm:
        case cmd::MotionType::Arm:
        case cmd::MotionType::Disarm:
        case cmd::MotionType::Cut:
        case cmd::MotionType::Launch:
        case cmd::MotionType::Land:
        case cmd::MotionType::Hover:       return Kind::None;
        case cmd::MotionType::SetAltitude:
        case cmd::MotionType::SetYaw:      return Kind::Float1;
        case cmd::MotionType::MoveTo:
        case cmd::MotionType::AbsMoveTo:   return Kind::Float4;
        }
        break;
    case cmd::Cmd::MotionRaw:
        switch (static_cast<cmd::MotionRawType>(sub)) {
        case cmd::MotionRawType::SetRates:
        case cmd::MotionRawType::SetVelocity: return Kind::Float4;
        case cmd::MotionRawType::SetAttitude: return Kind::Float5;
        }
        break;
    case cmd::Cmd::SensorReq:
        switch (static_cast<cmd::SensorAction>(sub)) {
        case cmd::SensorAction::RequestData:
        case cmd::SensorAction::Restart:   return Kind::Sensor;
        }
        break;
    case cmd::Cmd::Heartbeat:
        if (sub == static_cast<uint8_t>(cmd::HeartbeatType::Request)) return Kind::None;
        break;   // Send is the keepalive: 'local heartbeat'
    case cmd::Cmd::Test:
        if (sub == static_cast<uint8_t>(cmd::TestType::Test) ||
            sub == static_cast<uint8_t>(cmd::TestType::Ramp) ||
            sub == static_cast<uint8_t>(cmd::TestType::Corner) ||
            sub == static_cast<uint8_t>(cmd::TestType::BiasCorner) ||
            sub == static_cast<uint8_t>(cmd::TestType::Liftoff) ||
            sub == static_cast<uint8_t>(cmd::TestType::Accept) ||
            sub == static_cast<uint8_t>(cmd::TestType::Decline)) return Kind::None;
        break;
    case cmd::Cmd::Config:
        switch (static_cast<cmd::ConfigType>(sub)) {
        case cmd::ConfigType::SetParam: return Kind::ParamSet;
        case cmd::ConfigType::GetParam:
        case cmd::ConfigType::Reset:    return Kind::None;
        }
        break;
    default:
        break;
    }
    return std::nullopt;
}

const char *result_text(cli_err_t r)
{
    switch (r) {
    case cli_err_t::Executed:    return "queued";
    case cli_err_t::Failed:      return "FAILED: TX queue full";
    case cli_err_t::InvalidArgs: return "REJECTED: invalid arguments";
    }
    return "?";
}

bool resolve_drone_cmd_sub(const char *cmd_arg, const char *sub_arg, cmd::Cmd &out_cmd, uint8_t &out_sub)
{
    switch (convert_to_enum<DroneCommands>(cmd_arg, droneCommandTable).value_or(DroneCommands::COUNT)) {
    case DroneCommands::Motion: {
        out_cmd = cmd::Cmd::Motion;
        switch (convert_to_enum<MotionSubcommand>(sub_arg, motionSubcommandTable).value_or(MotionSubcommand::COUNT)) {
        case MotionSubcommand::Prearm:      out_sub = static_cast<uint8_t>(cmd::MotionType::Prearm);      return true;
        case MotionSubcommand::Arm:         out_sub = static_cast<uint8_t>(cmd::MotionType::Arm);         return true;
        case MotionSubcommand::Disarm:      out_sub = static_cast<uint8_t>(cmd::MotionType::Disarm);      return true;
        case MotionSubcommand::Cut:         out_sub = static_cast<uint8_t>(cmd::MotionType::Cut);         return true;
        case MotionSubcommand::Launch:      out_sub = static_cast<uint8_t>(cmd::MotionType::Launch);      return true;
        case MotionSubcommand::Land:        out_sub = static_cast<uint8_t>(cmd::MotionType::Land);        return true;
        case MotionSubcommand::Hover:       out_sub = static_cast<uint8_t>(cmd::MotionType::Hover);       return true;
        case MotionSubcommand::SetAltitude: out_sub = static_cast<uint8_t>(cmd::MotionType::SetAltitude); return true;
        case MotionSubcommand::SetYaw:      out_sub = static_cast<uint8_t>(cmd::MotionType::SetYaw);      return true;
        case MotionSubcommand::MoveTo:      out_sub = static_cast<uint8_t>(cmd::MotionType::MoveTo);      return true;
        case MotionSubcommand::AbsMoveTo:   out_sub = static_cast<uint8_t>(cmd::MotionType::AbsMoveTo);   return true;
        case MotionSubcommand::COUNT:       break;
        }
        return false;
    }
    case DroneCommands::MotionRaw: {
        out_cmd = cmd::Cmd::MotionRaw;
        switch (convert_to_enum<MotionRawSubcommand>(sub_arg, motionRawSubcommandTable).value_or(MotionRawSubcommand::COUNT)) {
        case MotionRawSubcommand::SetRates:    out_sub = static_cast<uint8_t>(cmd::MotionRawType::SetRates);    return true;
        case MotionRawSubcommand::SetAttitude: out_sub = static_cast<uint8_t>(cmd::MotionRawType::SetAttitude); return true;
        case MotionRawSubcommand::SetVelocity: out_sub = static_cast<uint8_t>(cmd::MotionRawType::SetVelocity); return true;
        case MotionRawSubcommand::COUNT:       break;
        }
        return false;
    }
    case DroneCommands::SensorReq: {
        out_cmd = cmd::Cmd::SensorReq;
        switch (convert_to_enum<SensorReqSubcommand>(sub_arg, sensorReqSubcommandTable).value_or(SensorReqSubcommand::COUNT)) {
        case SensorReqSubcommand::RequestData: out_sub = static_cast<uint8_t>(cmd::SensorAction::RequestData); return true;
        case SensorReqSubcommand::Restart:     out_sub = static_cast<uint8_t>(cmd::SensorAction::Restart);     return true;
        case SensorReqSubcommand::COUNT:       break;
        }
        return false;
    }
    case DroneCommands::Heartbeat: {
        out_cmd = cmd::Cmd::Heartbeat;
        switch (convert_to_enum<HeartbeatSubcommand>(sub_arg, heartbeatSubcommandTable).value_or(HeartbeatSubcommand::COUNT)) {
        case HeartbeatSubcommand::Request: out_sub = static_cast<uint8_t>(cmd::HeartbeatType::Request); return true;
        case HeartbeatSubcommand::COUNT:   break;
        }
        return false;
    }
    case DroneCommands::Test: {
        out_cmd = cmd::Cmd::Test;
        switch (convert_to_enum<TestSubcommand>(sub_arg, testSubcommandTable).value_or(TestSubcommand::COUNT)) {
        case TestSubcommand::Test: out_sub = static_cast<uint8_t>(cmd::TestType::Test); return true;
        case TestSubcommand::Ramp: out_sub = static_cast<uint8_t>(cmd::TestType::Ramp); return true;
        case TestSubcommand::Corner: out_sub = static_cast<uint8_t>(cmd::TestType::Corner); return true;
        case TestSubcommand::BiasCorner: out_sub = static_cast<uint8_t>(cmd::TestType::BiasCorner); return true;
        case TestSubcommand::Liftoff: out_sub = static_cast<uint8_t>(cmd::TestType::Liftoff); return true;
        case TestSubcommand::Accept:  out_sub = static_cast<uint8_t>(cmd::TestType::Accept);  return true;
        case TestSubcommand::Decline: out_sub = static_cast<uint8_t>(cmd::TestType::Decline); return true;
        case TestSubcommand::COUNT:   break;
        }
        return false;
    }
    case DroneCommands::Config: {
        out_cmd = cmd::Cmd::Config;
        switch (convert_to_enum<ParamSubcommand>(sub_arg, paramSubcommandTable).value_or(ParamSubcommand::COUNT)) {
        case ParamSubcommand::Set:   out_sub = static_cast<uint8_t>(cmd::ConfigType::SetParam); return true;
        case ParamSubcommand::Get:   out_sub = static_cast<uint8_t>(cmd::ConfigType::GetParam); return true;
        case ParamSubcommand::Reset: out_sub = static_cast<uint8_t>(cmd::ConfigType::Reset);    return true;
        case ParamSubcommand::COUNT: break;
        }
        return false;
    }
    case DroneCommands::COUNT:
        break;
    }
    return false;
}

// The answer a request command should produce (so the console can wait for it), if any.
struct Expected { cmd::Cmd c; uint8_t sub; };
std::optional<Expected> reply_for(cmd::Cmd c, uint8_t sub, uint8_t sensor)
{
    if (c == cmd::Cmd::Heartbeat && sub == static_cast<uint8_t>(cmd::HeartbeatType::Request)) {
        return Expected{cmd::Cmd::Heartbeat, static_cast<uint8_t>(cmd::HeartbeatType::Send)};
    }
    if (c == cmd::Cmd::SensorReq && sub == static_cast<uint8_t>(cmd::SensorAction::RequestData)) {
        return Expected{cmd::Cmd::SensorData, sensor};   // the drone answers with that sensor's packet
    }
    return std::nullopt;
}

int cmd_drone(int argc, char **argv)
{
    if (argc < 4) {
        print_drone_usage();
        return argc == 1 ? 0 : 1;   // a bare `drone` just asks for help: not an error
    }

    cmd::Cmd c = cmd::Cmd::Motion;
    uint8_t sub = 0;
    if (!resolve_drone_cmd_sub(argv[2], argv[3], c, sub)) {
        std::printf("unsupported command: %s %s\n", argv[2], argv[3]);
        print_drone_usage();
        return 1;
    }

    const std::optional<Kind> kind = kind_of(c, sub);
    if (!kind) {
        std::printf("unsupported command: %s %s\n", argv[2], argv[3]);
        print_drone_usage();
        return 1;
    }
    if (argc != 4 + arg_count(*kind)) {
        std::printf("%s %s takes %d argument(s), got %d\n", argv[2], argv[3], arg_count(*kind), argc - 4);
        print_drone_usage();
        return 1;
    }

    float   f[5]   = { NAN, NAN, NAN, NAN, NAN };
    uint8_t sensor = UINT8_MAX;   // UINT8_MAX = "not given" to CommsWrapper
    const int nf = (*kind == Kind::Sensor || *kind == Kind::ParamSet) ? 0 : arg_count(*kind);
    for (int i = 0; i < nf; i++) {
        if (!parse::to_float(argv[4 + i], f[i])) {
            std::printf("not a number: %s\n", argv[4 + i]);
            return 1;
        }
    }
    if (*kind == Kind::ParamSet) {   // <m1..m4> <value>: the wrapper takes the Param key as its integer argument
        int m = 0;
        if (!parse::to_motor(argv[4], m)) {
            std::printf("motor must be m1..m4: %s\n", argv[4]);
            return 1;
        }
        if (!parse::to_float(argv[5], f[0])) {
            std::printf("not a number: %s\n", argv[5]);
            return 1;
        }
        if (f[0] < cfg::kStrengthMin || f[0] > cfg::kStrengthMax) {
            std::printf("strength must be %.2f..%.2f (1.0 = average): %s\n", cfg::kStrengthMin, cfg::kStrengthMax, argv[5]);
            return 1;
        }
        sensor = static_cast<uint8_t>(static_cast<int>(cmd::Param::MotorStrength1) + (m - 1));
    }
    if (c == cmd::Cmd::Config && sub == static_cast<uint8_t>(cmd::ConfigType::GetParam)) {
        sensor = static_cast<uint8_t>(cmd::Param::MotorStrength1);   // any key answers with all four
    }
    if (*kind == Kind::Sensor) {
        int s = 0;
        if (!parse::to_int(argv[4], 1, 6, s)) {
            std::printf("sensor must be 1..6 (1 imu, 2 flow, 3 tof, 4 uwb, 5 volt, 6 temp): %s\n", argv[4]);
            return 1;
        }
        sensor = static_cast<uint8_t>(s);
    }

    std::vector<cmd::Mac> targets;
    if (!resolve_targets(argv[1], targets)) return 1;

    // A new test, or an answer, settles any "apply est?" that was open for that drone.
    if (c == cmd::Cmd::Test) for (const cmd::Mac &mac : targets) station::clear_prompt(mac);

    const std::optional<Expected> request = reply_for(c, sub, sensor);   // data requests: the answer is the point
    // Other commands get a Log reply from the drone ("armed", "arm refused: no link", ...).
    // Wait for it only when there is one drone: with several, every command is sent first
    // (a Cut must not queue behind a wait) and the replies print as they arrive.
    const bool waiting = request.has_value() || targets.size() == 1;

    // One unicast per drone. "all" is just every alias in turn: there is no broadcast, so a
    // command only ever reaches drones that were named (or aliased). Data requests wait for
    // their answer one drone at a time (up to cfg::kReplyWaitMs each).
    CommsWrapper wrapper;
    int rc = 0;
    for (const cmd::Mac &mac : targets) {
        if (waiting) {
            station::expect(mac, request ? request->c : cmd::Cmd::Log,
                                 request ? request->sub : station::kAnySub);
        }
        const int64_t t0 = esp_timer_get_time();

        const cli_err_t r = wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries,
                                            (nf > 0 || *kind == Kind::ParamSet) ? f : nullptr, sensor);
        if (r != cli_err_t::Executed) {
            std::printf("  %s: %s\n", label(mac).c_str(), result_text(r));
            rc = 1;
            continue;
        }
        if (!waiting) {   // several drones: "queued" is all there is to say now
            std::printf("  %s: %s\n", label(mac).c_str(), result_text(r));
            continue;
        }

        cmd::Message reply;
        if (!station::wait_reply(cfg::kReplyWaitMs, reply)) {
            if (!request) {
                std::printf("  %s: queued, no confirmation from the drone within %u ms\n",
                            label(mac).c_str(), static_cast<unsigned>(cfg::kReplyWaitMs));
            } else {
                std::printf("  %s: no reply within %u ms (%s)\n", label(mac).c_str(),
                            static_cast<unsigned>(cfg::kReplyWaitMs),
                            c == cmd::Cmd::Heartbeat ? "drone off, out of range, or on another channel"
                                                     : "drone off, or that sensor has no sample yet");
            }
            continue;
        }
        const long long ms = std::max<long long>(0, (reply.rx_us - t0) / 1000);
        if (reply.h.cmd == cmd::Cmd::Log) {
            std::printf("  %s: %s  (%lld ms)\n", label(mac).c_str(), log_str(reply).c_str(), ms);
        } else if (c == cmd::Cmd::Heartbeat) {
            std::printf("  %s: heartbeat reply (%lld ms)\n", label(mac).c_str(), ms);
        } else {
            std::printf("  %s: %s  (%lld ms)\n", label(mac).c_str(), sensor_str(reply).c_str(), ms);
        }
    }
    return rc;
}

// ---- `y` / `n`: the answer to a drone's "apply est?" ---------------------------------

// With no argument it answers whichever drone asked last. The drone keeps the proposal until the next
// liftoff run, so a late answer still works; one that was already answered gets "no estimate pending".
int answer_prompt(bool yes, int argc, char **argv)
{
    cmd::Mac mac{};
    if (argc == 2) {
        std::vector<cmd::Mac> targets;
        if (!resolve_targets(argv[1], targets)) return 1;
        if (targets.size() != 1) {
            std::printf("name one drone, not 'all'\n");
            return 1;
        }
        mac = targets[0];
    } else if (argc == 1) {
        if (!station::pending_prompt(mac)) {
            std::printf("nothing to answer: no drone has asked 'apply est?' (or name one: %s <alias|MAC>)\n", yes ? "y" : "n");
            return 1;
        }
    } else {
        std::printf("usage: %s [alias|MAC]\n", yes ? "y" : "n");
        return 1;
    }

    const uint8_t sub = static_cast<uint8_t>(yes ? cmd::TestType::Accept : cmd::TestType::Decline);
    CommsWrapper wrapper;
    station::expect(mac, cmd::Cmd::Log, station::kAnySub);   // the drone answers with a Log line
    const int64_t t0 = esp_timer_get_time();
    const cli_err_t r = wrapper.command(cmd::Cmd::Test, sub, mac, sendq::Priority::Critical, cfg::kRetries);
    if (r != cli_err_t::Executed) {
        std::printf("  %s: %s\n", label(mac).c_str(), result_text(r));   // the question stays open: try again
        return 1;
    }
    station::clear_prompt(mac);

    cmd::Message reply;
    if (!station::wait_reply(cfg::kReplyWaitMs, reply)) {
        std::printf("  %s: queued, no confirmation from the drone within %u ms\n", label(mac).c_str(),
                    static_cast<unsigned>(cfg::kReplyWaitMs));
        return 0;
    }
    const long long ms = std::max<long long>(0, (reply.rx_us - t0) / 1000);
    std::printf("  %s: %s  (%lld ms)\n", label(mac).c_str(), log_str(reply).c_str(), ms);
    return 0;
}

int cmd_yes(int argc, char **argv) { return answer_prompt(true,  argc, argv); }
int cmd_no (int argc, char **argv) { return answer_prompt(false, argc, argv); }

// ---- `local` ----------------------------------------------------------------------

int local_alias(int argc, char **argv)
{
    if (argc < 3) { print_local_usage(); return 1; }

    switch (convert_to_enum<AliasSubcommand>(argv[2], aliasSubcommandTable).value_or(AliasSubcommand::COUNT)) {
    case AliasSubcommand::Add: {
        if (argc != 5) { print_local_usage(); return 1; }
        cmd::Mac mac{};
        if (!parse::to_mac(argv[4], mac)) {
            std::printf("invalid MAC address: %s\n", argv[4]);
            return 1;
        }
        if (!add_alias(argv[3], mac)) {
            std::printf("refused: the name must be non-empty, not '%s', and have no ':'; the MAC must be unicast\n", kAll);
            return 1;
        }
        std::printf("alias %s -> %s\n", argv[3], mac_str(mac).c_str());
        return 0;
    }
    case AliasSubcommand::Remove:
        if (argc != 4) { print_local_usage(); return 1; }
        remove_alias(argv[3]);
        std::printf("removed alias %s\n", argv[3]);
        return 0;
    case AliasSubcommand::List:
        if (argc != 3) { print_local_usage(); return 1; }
        list_aliases();
        return 0;
    case AliasSubcommand::COUNT:
        break;
    }
    std::printf("unsupported alias subcommand: %s\n", argv[2]);
    return 1;
}

int local_config(int argc, char **argv)
{
    if (argc < 3) { print_local_usage(); return 1; }

    switch (convert_to_enum<ConfigSubcommand>(argv[2], configSubcommandTable).value_or(ConfigSubcommand::COUNT)) {
    case ConfigSubcommand::Test:
        if (argc != 3) { print_local_usage(); return 1; }
        std::printf("test\n");
        return 0;
    case ConfigSubcommand::COUNT:
        break;
    }
    std::printf("unsupported config subcommand: %s\n", argv[2]);
    return 1;
}

void print_heartbeat_list()
{
    std::vector<station::Drone> drones(cfg::kMaxDrones);
    drones.resize(station::snapshot(drones.data(), drones.size()));
    int n = 0;
    for (const station::Drone &d : drones) {
        if (!d.heartbeat) continue;
        std::printf("  %s: heartbeat ON\n", label(d.mac).c_str());
        ++n;
    }
    if (n == 0) std::printf("  no heartbeats running\n");
}

int local_heartbeat(int argc, char **argv)
{
    if (argc == 2) { print_heartbeat_list(); return 0; }   // what is running right now

    // `local heartbeat off` is what people type to stop it: take it as "all".
    if (argc == 3 && std::strcmp(argv[2], "off") == 0) {
        station::clear_heartbeats();
        std::printf("heartbeats off for every drone\n");
        return 0;
    }
    if (argc == 3 && std::strcmp(argv[2], "on") == 0) {
        std::printf("which drone? local heartbeat <alias|MAC|all> on\n");
        return 1;
    }
    if (argc != 4) { print_local_usage(); return 1; }

    bool on;
    if      (std::strcmp(argv[3], "on")  == 0) on = true;
    else if (std::strcmp(argv[3], "off") == 0) on = false;
    else { print_local_usage(); return 1; }

    if (!on && std::strcmp(argv[2], kAll) == 0) {   // also drones that were enabled by MAC only
        station::clear_heartbeats();
        std::printf("heartbeats off for every drone\n");
        return 0;
    }

    std::vector<cmd::Mac> targets;
    if (!resolve_targets(argv[2], targets)) return 1;

    int rc = 0;
    for (const cmd::Mac &mac : targets) {
        if (station::set_heartbeat(mac, on)) {
            std::printf("  %s: heartbeat %s\n", label(mac).c_str(), on ? "ON" : "off");
        } else {
            std::printf("  %s: FAILED (drone table full)\n", label(mac).c_str());
            rc = 1;
        }
    }
    return rc;
}

long long age_ms(int64_t now_us, int64_t then_us) { return static_cast<long long>((now_us - then_us) / 1000); }

// ONLINE: heard recently. OFFLINE: heartbeats are on, so it should be talking and is not.
// idle: nobody is heartbeating it, so silence is normal (e.g. after a one-shot request).
const char *state_text(const station::Drone &d)
{
    if (d.online) return "ONLINE";
    return d.heartbeat ? "OFFLINE" : "idle";
}

int local_status(int argc, char **)
{
    if (argc != 2) { print_local_usage(); return 1; }

    std::vector<station::Drone> drones(cfg::kMaxDrones);
    drones.resize(station::snapshot(drones.data(), drones.size()));
    const int64_t now = esp_timer_get_time();

    using ST = cmd::SensorType;
    for (const station::Drone &d : drones) {
        std::string last = "never heard";   // heartbeats can be enabled for a drone before it has spoken
        if (d.rx_total > 0) last = "last heard " + fmt_age(age_ms(now, d.last_rx_us)) + " ago";
        std::printf("%s  %s  heartbeat %s  %s  %u pkts\n",
                    label(d.mac).c_str(), state_text(d), d.heartbeat ? "ON" : "off",
                    last.c_str(), static_cast<unsigned>(d.rx_total));

        auto n  = [&](ST t) { return static_cast<unsigned>(d.count[static_cast<size_t>(t)]); };
        auto ag = [&](ST t) { return fmt_age(age_ms(now, d.sample_us[static_cast<size_t>(t)])); };
        char v[24];

        if (n(ST::Imu))
            std::printf("    imu   n=%u age %s  %s\n", n(ST::Imu), ag(ST::Imu).c_str(), imu_str(d.imu).c_str());
        if (n(ST::Flow))
            std::printf("    flow  n=%u age %s  %s\n", n(ST::Flow), ag(ST::Flow).c_str(), flow_str(d.flow).c_str());
        if (n(ST::Tof))
            std::printf("    tof   n=%u age %s  %s\n", n(ST::Tof), ag(ST::Tof).c_str(),
                        tof_str(d.tof_valid, d.tof_nearest_mm).c_str());
        if (n(ST::Voltage)) {
            std::snprintf(v, sizeof(v), "%.2f V", d.batt.value);
            std::printf("    batt  n=%u age %s  %s\n", n(ST::Voltage), ag(ST::Voltage).c_str(), v);
        }
        if (n(ST::Temp)) {
            std::snprintf(v, sizeof(v), "%.1f C", d.temp.value);
            std::printf("    temp  n=%u age %s  %s\n", n(ST::Temp), ag(ST::Temp).c_str(), v);
        }
    }

    // Aliases the station has never heard from (and never enabled heartbeats for).
    bool any_silent = false;
    for (const DroneAlias &a : g_aliases) {
        const bool known = std::any_of(drones.begin(), drones.end(),
                                       [&](const station::Drone &d) { return d.mac == a.mac; });
        if (known) continue;
        std::printf("%s  never heard\n", label(a.mac).c_str());
        any_silent = true;
    }
    if (drones.empty() && !any_silent) std::printf("no drones yet\n");
    return 0;
}

int local_stats(int argc, char **)
{
    if (argc != 2) { print_local_usage(); return 1; }

    comms::Stats s;
    comms::get_stats(s);
    std::printf("this station: %s\n", mac_str(comms::own_mac()).c_str());
    std::printf("rx: ok %u  bad_packet %u  not_for_me %u  wrong_direction %u  unpaired %u  stale %u  peer_table_full %u  queue_full %u\n",
                static_cast<unsigned>(s.rx_ok), static_cast<unsigned>(s.rx_bad_packet),
                static_cast<unsigned>(s.rx_not_for_me), static_cast<unsigned>(s.rx_wrong_direction),
                static_cast<unsigned>(s.rx_unpaired), static_cast<unsigned>(s.rx_stale),
                static_cast<unsigned>(s.rx_peer_table_full), static_cast<unsigned>(s.rx_queue_full));
    std::printf("tx: ok %u  failed %u (no ACK)  rejected %u\n",
                static_cast<unsigned>(s.tx_ok), static_cast<unsigned>(s.tx_failed),
                static_cast<unsigned>(s.tx_rejected));
    return 0;
}

int cmd_local(int argc, char **argv)
{
    if (argc < 2) { print_local_usage(); return 0; }   // bare `local` asks for help: not an error

    switch (convert_to_enum<LocalCommands>(argv[1], commandTable).value_or(LocalCommands::COUNT)) {
    case LocalCommands::Alias:     return local_alias(argc, argv);
    case LocalCommands::Heartbeat: return local_heartbeat(argc, argv);
    case LocalCommands::Status:    return local_status(argc, argv);
    case LocalCommands::Stats:     return local_stats(argc, argv);
    case LocalCommands::Config:    return local_config(argc, argv);
    case LocalCommands::COUNT:     break;
    }
    std::printf("unsupported local command: %s\n", argv[1]);
    print_local_usage();
    return 1;
}

void register_commands()
{
    esp_console_cmd_t drone{};
    drone.command = "drone";
    drone.help    = "send a command to a drone, or to every alias with 'all' (no arguments: usage)";
    drone.hint    = nullptr;
    drone.func    = cmd_drone;
    ESP_ERROR_CHECK(esp_console_cmd_register(&drone));

    esp_console_cmd_t local{};
    local.command = "local";
    local.help    = "the station itself: aliases, heartbeats, status, radio stats (no arguments: usage)";
    local.hint    = nullptr;
    local.func    = cmd_local;
    ESP_ERROR_CHECK(esp_console_cmd_register(&local));

    esp_console_cmd_t yes{};
    yes.command = "y";
    yes.help    = "answer yes to a drone's 'apply est?' (liftoff test): store the proposed motor strengths. Optional: alias|MAC";
    yes.hint    = nullptr;
    yes.func    = cmd_yes;
    ESP_ERROR_CHECK(esp_console_cmd_register(&yes));

    esp_console_cmd_t no{};
    no.command = "n";
    no.help    = "answer no to a drone's 'apply est?': drop the proposal. Optional: alias|MAC";
    no.hint    = nullptr;
    no.func    = cmd_no;
    ESP_ERROR_CHECK(esp_console_cmd_register(&no));
}

}  // namespace

// ---- Public API -------------------------------------------------------------------

bool add_alias(const std::string &name, const cmd::Mac &mac)
{
    if (name.empty() || name == kAll || name.find(':') != std::string::npos) return false;
    if (!cmd::is_unicast(mac)) return false;

    for (DroneAlias &a : g_aliases) {
        if (a.name == name) {
            // Re-pointed: the old MAC would keep its heartbeat with no name left to stop it by.
            if (!(a.mac == mac)) station::set_heartbeat(a.mac, false);
            a.mac = mac;
            return true;
        }
    }
    g_aliases.push_back({name, mac});
    return true;
}

cmd::Mac get_mac(const std::string &name)
{
    for (const DroneAlias &a : g_aliases) {
        if (a.name == name) return a.mac;
    }
    return {};
}

void remove_alias(const std::string &name)
{
    // Same reason: stop its heartbeat before the name that could stop it is gone.
    const cmd::Mac mac = get_mac(name);
    if (cmd::is_unicast(mac)) station::set_heartbeat(mac, false);

    g_aliases.erase(std::remove_if(g_aliases.begin(), g_aliases.end(),
                                   [&name](const DroneAlias &a) { return a.name == name; }),
                    g_aliases.end());
}

void list_aliases()
{
    if (g_aliases.empty()) std::printf("  (none)\n");
    for (const DroneAlias &a : g_aliases) {
        std::printf("  %s: %s\n", a.name.c_str(), mac_str(a.mac).c_str());
    }
}

void start()
{
    for (const cfg::DefaultAlias &a : cfg::kDefaultAliases) {
        if (!add_alias(a.name, a.mac)) ESP_LOGW(TAG, "default alias '%s' refused (bad name or MAC)", a.name);
    }

    // The REPL reads whichever console menuconfig selected (UART, USB-Serial-JTAG or USB CDC).
    // The new_repl_*() calls initialise the console themselves, so there is no esp_console_init() here.
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt             = "station> ";
    repl_config.max_cmdline_length = 256;
    repl_config.task_stack_size    = cfg::kReplStack;   // float printf in 'local status' is stack hungry

    esp_console_repl_t *repl = nullptr;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0)
    ESP_ERROR_CHECK(esp_console_new_repl_stdio(&repl_config, &repl));   // follows the menuconfig console
#elif CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM
    // IDF 6.0 has no new_repl_stdio(): pick the backend that matches menuconfig.
    esp_console_dev_uart_config_t dev_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&dev_config, &repl_config, &repl));
#elif CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    esp_console_dev_usb_serial_jtag_config_t dev_config = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&dev_config, &repl_config, &repl));
#elif CONFIG_ESP_CONSOLE_USB_CDC
    esp_console_dev_usb_cdc_config_t dev_config = ESP_CONSOLE_DEV_CDC_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_cdc(&dev_config, &repl_config, &repl));
#else
#error "cli: unsupported console backend (menuconfig > Component config > ESP System Settings > Channel for console output)"
#endif

    ESP_ERROR_CHECK(esp_console_register_help_command());
    register_commands();

    ESP_ERROR_CHECK(esp_console_start_repl(repl));   // creates the REPL task and returns
    ESP_LOGI(TAG, "console ready: try 'help' or 'local status'");
}

}  // namespace cli
