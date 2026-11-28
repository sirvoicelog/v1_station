#include <esp_console.h>
#include <cstdio>
#include <cmath>
#include <array>
#include <vector>
#include <optional>
#include <algorithm>

#include "cli.hpp"
#include "comms.hpp"
#include "comms_wrapper.hpp"
#include "protocol.hpp"
#include "config.hpp"

namespace cli {

namespace {

enum class LocalCommands : uint8_t {
    Alias = 0,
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

constexpr std::array<std::pair<std::string_view, LocalCommands>, static_cast<size_t>(LocalCommands ::COUNT)> commandTable = {{
    {"alias",   LocalCommands::Alias},
    {"config",    LocalCommands::Config},
}};

constexpr std::array<std::pair<std::string_view, AliasSubcommand>, static_cast<size_t>(AliasSubcommand::COUNT)> aliasSubcommandTable = {{
    {"add",     AliasSubcommand::Add},
    {"remove",  AliasSubcommand::Remove},
    {"list",    AliasSubcommand::List},
}};

constexpr std::array<std::pair<std::string_view, ConfigSubcommand>, static_cast<size_t>(ConfigSubcommand::COUNT)> configSubcommandTable = {{
    {"test",    ConfigSubcommand::Test},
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


std::vector<DroneAlias> g_drone_aliases = {
    {"all", { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF } },
    { "drone1", { 0xAB, 0xCD, 0xEF, 0x00, 0x00, 0x00 } },  
};

} // namespace

bool add_alias(const std::string &name, const cmd::Mac &mac) {
    if (name.empty()) {
        return false;
    }

    for (auto &entry : g_drone_aliases) {
        if (entry.name == name) {
            entry.mac = mac;
            return true;
        }
    }

    g_drone_aliases.push_back({name, mac});
    return true;
}

cmd::Mac get_mac(const std::string &name) {
    for (const auto &entry : g_drone_aliases) {
        if (entry.name == name) {
            return entry.mac;
        }
    }
    return {};
}

void remove_alias(const std::string &name) {
    g_drone_aliases.erase(
        std::remove_if(g_drone_aliases.begin(), g_drone_aliases.end(),
            [&name](const DroneAlias &entry) { return entry.name == name; }),
        g_drone_aliases.end()
    );
}

void list_aliases() {
    for (const auto &entry : g_drone_aliases) {
        printf("  %s: %02X:%02X:%02X:%02X:%02X:%02X\n", entry.name.data(),
               entry.mac[0], entry.mac[1], entry.mac[2], entry.mac[3], entry.mac[4], entry.mac[5]);
    }
}

void start() {
    esp_console_config_t console_config{};
    console_config.max_cmdline_length = 256;
    console_config.max_cmdline_args = 8;

    esp_console_init(&console_config);

    esp_console_cmd_t drone{};
    drone.command = "drone";
    drone.help = "lock in gng";
    drone.hint = NULL;
    drone.func = [](int argc, char **argv) -> int {
        if (argc < 4) {
            printf("idk some hint add later gl bro\n");
            return 1;
        }

        cmd::Mac mac = get_mac(argv[1]);
        if (mac == cmd::Mac{}) {
            unsigned int b[6];
            if (std::sscanf(argv[1], "%x:%x:%x:%x:%x:%x",
                            &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
                for (int i = 0; i < 6; ++i) {
                    mac[i] = static_cast<uint8_t>(b[i]);
                }
            } else {
                printf("Unknown alias or invalid MAC: %s\n", argv[1]);
                return 1;
            }
        }

        cmd::Cmd c = static_cast<cmd::Cmd>(std::stoi(argv[2]));
        uint8_t sub = static_cast<uint8_t>(std::stoi(argv[3]));
        
        CommsWrapper comms_wrapper;
        switch (c) {
            case cmd::Cmd::Motion:
                switch (static_cast<cmd::MotionType>(sub)) {
                    case cmd::MotionType::Arm:
                    case cmd::MotionType::Disarm:
                    case cmd::MotionType::Cut:
                    case cmd::MotionType::Launch:
                    case cmd::MotionType::Land:
                    case cmd::MotionType::Hover:{
                        if (argc != 4) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries);
                        break;
                    }
                    case cmd::MotionType::SetAltitude:
                    case cmd::MotionType::SetYaw: {
                        if (argc != 5) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        float args[5] = { std::stof(argv[4]), NAN, NAN, NAN, NAN };
                        comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries, args);
                        break;
                    }
                    case cmd::MotionType::MoveTo:
                    case cmd::MotionType::AbsMoveTo: {
                        if (argc != 8) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        float args[5] = { std::stof(argv[4]), std::stof(argv[5]), std::stof(argv[6]), std::stof(argv[7]), NAN };
                        comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries, args);
                        break;
                    }
                    default:
                        printf("Unsupported motion subcommand: %d\n", static_cast<int>(sub));
                        return 1;
                }
                break;
            case cmd::Cmd::MotionRaw:
                switch (static_cast<cmd::MotionRawType>(sub)) {
                    case cmd::MotionRawType::SetRates:
                    case cmd::MotionRawType::SetVelocity:
                    case cmd::MotionRawType::SetAttitude: {
                        if (argc != 9) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        float args[5] = { std::stof(argv[4]), std::stof(argv[5]), std::stof(argv[6]), std::stof(argv[7]), std::stof(argv[8]) };
                        comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries, args);
                        break;
                    }
                    default:
                        printf("Unsupported motion raw subcommand: %d\n", static_cast<int>(sub));
                        return 1;
                }
                break;
            case cmd::Cmd::SensorReq:
                switch (static_cast<cmd::SensorAction>(sub)) {
                    case cmd::SensorAction::RequestData:
                    case cmd::SensorAction::Restart: {
                        if (argc != 5) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries, nullptr, static_cast<uint8_t>(std::stoi(argv[4])));
                        break;
                    }
                    default:
                        printf("Unsupported sensor request subcommand: %d\n", static_cast<int>(sub));
                        return 1;
                }
                break;
            case cmd::Cmd::Heartbeat: {
                if (argc != 4) {
                    printf("idk some hint add later gl bro\n");
                    return 1;
                }
                comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries);
                break;
            }
            default:
                printf("Unsupported command: %d\n", static_cast<int>(c));
                return 1;
        }

        return 0;
    };

    esp_console_cmd_t local{};
    local.command = "local";
    local.help = "lock in gng 2: electric boogaloo";
    local.hint = NULL;
    local.func = [](int argc, char **argv) -> int {
        if (argc < 3) {
            printf("idk some hint add later gl bro\n");
            return 1;
        }
        switch (convert_to_enum<LocalCommands>(argv[1], commandTable).value_or(LocalCommands::COUNT)) {
            case cli::LocalCommands::Alias: {
                switch (convert_to_enum<AliasSubcommand>(argv[2], aliasSubcommandTable).value_or(AliasSubcommand::COUNT)) {
                    case cli::AliasSubcommand::Add: {
                        if (argc != 5) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        cmd::Mac mac;
                        unsigned int b[6];
                        if (std::sscanf(argv[4], "%x:%x:%x:%x:%x:%x",
                                        &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
                            for (int i = 0; i < 6; ++i) {
                                mac[i] = static_cast<uint8_t>(b[i]);
                            }
                            add_alias(argv[3], mac);
                            printf("Added alias: %s -> %02X:%02X:%02X:%02X:%02X:%02X\n", argv[3],
                                   mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
                        } else {
                            printf("Invalid MAC address format: %s\n", argv[4]);
                            return 1;
                        }
                        break;
                    }
                    case cli::AliasSubcommand::Remove: {
                        if (argc != 4) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        remove_alias(argv[3]);
                        printf("Removed alias: %s\n", argv[3]);
                        break;
                    }
                    case cli::AliasSubcommand::List: {
                        if (argc != 3) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        list_aliases();
                        break;
                    }
                    case cli::AliasSubcommand::COUNT:
                    default:
                        printf("Unsupported alias subcommand: %s\n", argv[2]);
                        return 1;
                }
                break;
            }
            case cli::LocalCommands::Config: {
                switch (convert_to_enum<ConfigSubcommand>(argv[2], configSubcommandTable).value_or(ConfigSubcommand::COUNT)) {
                    case cli::ConfigSubcommand::Test: {
                        if (argc != 3) {
                            printf("idk some hint add later gl bro\n");
                            return 1;
                        }
                        printf("test\n");
                        break;
                    }
                    case cli::ConfigSubcommand::COUNT:
                    default:
                        printf("Unsupported config subcommand: %s\n", argv[2]);
                        return 1;
                }
                break;
            }
            case cli::LocalCommands::COUNT:
            default:
                printf("Unsupported local command: %s\n", argv[1]);
                return 1;
        }
        return 0;
    };

    esp_console_cmd_register(&drone);
    esp_console_cmd_register(&local);
}

} // namespace cli