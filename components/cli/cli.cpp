#include <esp_console.h>
#include <cstdio>
#include <vector>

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
constexpr std::array<std::pair<std::string_view, LocalCommands>, static_cast<size_t>(LocalCommands ::COUNT)> commandTable = {{
    {"alias",   LocalCommands::Alias},
    {"config",    LocalCommands::Config},
}};

constexpr std::array<std::pair<std::string_view, AliasSubcommand>, static_cast<size_t>(AliasSubcommand::COUNT)> aliasSubcommandTable = {{
    {"add",     AliasSubcommand::Add},
    {"remove",  AliasSubcommand::Remove},
    {"list",    AliasSubcommand::List},
}};

constexpr std::optional<AliasSubcommand> convert_to_enum(std::string_view s) {
    const auto it = std::ranges::find(
        aliasSubcommandTable, 
        s, 
        &std::pair<std::string_view, AliasSubcommand>::first
    );

    if (it != aliasSubcommandTable.end()) {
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

void start() {
    esp_console_config_t console_config = {
        .max_cmdline_length = 256,
        .max_cmdline_args = 10,
        .history_save_path = NULL,
    };
    esp_console_init(&console_config);

    esp_console_cmd_t drone = {
        .command = "drone",
        .help = "lock in gng",
        .hint = NULL,
        .func = [](int argc, char **argv) -> int {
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
                            comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries);
                            break;
                        }
                        case cmd::MotionType::SetAltitude:
                        case cmd::MotionType::SetYaw: {
                            float args[5] = { std::stof(argv[4]), NAN, NAN, NAN, NAN };
                            comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries, args);
                            break;
                        }
                        case cmd::MotionType::MoveTo:
                        case cmd::MotionType::AbsMoveTo: {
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
                            comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries, nullptr, static_cast<uint8_t>(std::stoi(argv[4])));
                            break;
                        }
                        default:
                            printf("Unsupported sensor request subcommand: %d\n", static_cast<int>(sub));
                            return 1;
                    }
                    break;
                case cmd::Cmd::Heartbeat: {
                    comms_wrapper.command(c, sub, mac, sendq::Priority::Critical, cfg::kRetries);
                    break;
                }
                default:
                    printf("Unsupported command: %d\n", static_cast<int>(c));
                    return 1;
            }

            return 0;
        },
    };

    esp_consome_cmd_t local = {
        .command = "local",
        .help = "lock in gng",
        .hint = NULL,
        .func = [](int argc, char **argv) -> int {
            if (argc < 3) {
                printf("idk some hint add later gl bro\n");
                return 1;
            }
            switch (std::stoi(argv[1])) {
                case 1: {
                    // Handle local command 1
                    break;
                }
                case 2: {
                    // Handle local command 2
                    break;
                }
                default:
                    printf("Unsupported local command: %d\n", std::stoi(argv[1]));
                    return 1;
            }
        },
    };
    esp_console_cmd_register(&drone);
}

} // namespace cli