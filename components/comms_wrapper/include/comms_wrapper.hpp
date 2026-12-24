#pragma once
#include "config.hpp"
#include "comms.hpp"
#include "protocol.hpp"

#include <cstring>
#include <cstdint>
#include <cmath>

enum class cli_err_t : uint8_t {
    Executed = 0,
    Failed,
    InvalidArgs,
};

class CommsWrapper {
public:
    cli_err_t command(const cmd::Cmd cmd, const uint8_t sub, const cmd::Mac dest, sendq::Priority prio, uint8_t retries, const float* floatArgs = nullptr, const uint8_t intArg = UINT8_MAX) {
        static const float defaultFloats[5] = { NAN, NAN, NAN, NAN, NAN };
        const float* args = floatArgs ? floatArgs : defaultFloats;
        sendq::PushResult r = sendq::PushResult::Invalid;
        switch (cmd) {
            case cmd::Cmd::Motion:
                r = handle_motion(sub, dest, prio, retries, args);
                break;
            case cmd::Cmd::MotionRaw:
                r =  handle_motion_raw(sub, dest, prio, retries, args);
                break;
            case cmd::Cmd::SensorReq:
                r =  handle_sensor_req(sub, dest, prio, retries, intArg);
                break;
            case cmd::Cmd::Heartbeat:
                if (sub != static_cast<uint8_t>(cmd::HeartbeatType::Request)) {
                    return cli_err_t::InvalidArgs;
                }
                r = comms::send_cmd_raw(dest, cmd, sub, nullptr, 0, prio, retries);
                break;
            case cmd::Cmd::Test:
                switch (static_cast<cmd::TestType>(sub)) {
                    case cmd::TestType::Test:
                    case cmd::TestType::Ramp:
                    case cmd::TestType::Corner:
                    case cmd::TestType::BiasCorner:
                    case cmd::TestType::Liftoff:
                    case cmd::TestType::Accept:     // "y" to the liftoff test's proposal
                    case cmd::TestType::Decline:    // "n"
                        break;
                    default:
                        return cli_err_t::InvalidArgs;
                }
                r = comms::send_cmd_raw(dest, cmd, sub, nullptr, 0, prio, retries);
                break;
            case cmd::Cmd::Config:
                r = handle_config(sub, dest, prio, retries, args, intArg);
                break;
            default:
                r = sendq::PushResult::Invalid;
        }
        switch (r) {
            case sendq::PushResult::Ok:
            case sendq::PushResult::OkEvicted:
                return cli_err_t::Executed;
            case sendq::PushResult::Full:
            case sendq::PushResult::NoMem:
                return cli_err_t::Failed;
            case sendq::PushResult::Invalid:
                return cli_err_t::InvalidArgs;
            default:
                return cli_err_t::Failed;  
        }
    }
private:
    alignas(alignof(cmd::Quat5)) uint8_t body_buf[cmd::kMaxBody]{};
    const void *body_ptr_ = nullptr;
    sendq::PushResult handle_motion(const uint8_t sub, cmd::Mac dest, sendq::Priority prio, uint8_t retries, const float floatArgs[5]) {
        switch (static_cast<cmd::MotionType>(sub)) {
            case cmd::MotionType::Prearm:
            case cmd::MotionType::Arm:
            case cmd::MotionType::Disarm:
            case cmd::MotionType::Cut:
            case cmd::MotionType::Launch:
            case cmd::MotionType::Land:
            case cmd::MotionType::Hover: {
                body_ptr_ = nullptr;
                break;
            }
            case cmd::MotionType::SetAltitude:
            case cmd::MotionType::SetYaw: {
                if (std::isnan(floatArgs[0])) {
                    return sendq::PushResult::Invalid;
                }
                cmd::Float1 body{ floatArgs[0] };
                std::memcpy(body_buf, &body, sizeof(body));
                body_ptr_ = body_buf;
                break;
            }
            case cmd::MotionType::MoveTo:
            case cmd::MotionType::AbsMoveTo: {
                if (std::isnan(floatArgs[0]) || std::isnan(floatArgs[1]) || std::isnan(floatArgs[2]) || std::isnan(floatArgs[3])) {
                    return sendq::PushResult::Invalid;
                }
                cmd::Float4 body{ {floatArgs[0], floatArgs[1], floatArgs[2], floatArgs[3] } };
                std::memcpy(body_buf, &body, sizeof(body));
                body_ptr_ = body_buf;
                break;
            }
            default: {
                return sendq::PushResult::Invalid;
            }
        }
        return comms::send_cmd_raw(dest, cmd::Cmd::Motion, sub, body_ptr_, static_cast<size_t>(cmd::body_size(cmd::Cmd::Motion, sub)), prio, retries);
    }
    sendq::PushResult handle_motion_raw(const uint8_t sub, cmd::Mac dest, sendq::Priority prio, uint8_t retries, const float floatArgs[5]) {
        switch (static_cast<cmd::MotionRawType>(sub)) {
            case cmd::MotionRawType::SetRates:
            case cmd::MotionRawType::SetVelocity: {
                if (std::isnan(floatArgs[0]) || std::isnan(floatArgs[1]) || std::isnan(floatArgs[2]) || std::isnan(floatArgs[3])) {
                    return sendq::PushResult::Invalid;
                }
                cmd::Float4 body{ {floatArgs[0], floatArgs[1], floatArgs[2], floatArgs[3] } };
                std::memcpy(body_buf, &body, sizeof(body));
                body_ptr_ = body_buf;
                break;
            }
            case cmd::MotionRawType::SetAttitude: {
                if (std::isnan(floatArgs[0]) || std::isnan(floatArgs[1]) || std::isnan(floatArgs[2]) || std::isnan(floatArgs[3]) || std::isnan(floatArgs[4])) {
                    return sendq::PushResult::Invalid;
                }
                cmd::Quat5 body{ {floatArgs[0], floatArgs[1], floatArgs[2], floatArgs[3]}, floatArgs[4] };
                std::memcpy(body_buf, &body, sizeof(body));
                body_ptr_ = body_buf;
                break;
            }
            default: {
                return sendq::PushResult::Invalid;
            }
        }
        return comms::send_cmd_raw(dest, cmd::Cmd::MotionRaw, sub, body_ptr_, static_cast<size_t>(cmd::body_size(cmd::Cmd::MotionRaw, sub)), prio, retries);
    }
    // intArg is the cmd::Param key (SetParam, GetParam); floatArgs[0] is the value (SetParam).
    sendq::PushResult handle_config(const uint8_t sub, cmd::Mac dest, sendq::Priority prio, uint8_t retries, const float floatArgs[5], const uint8_t intArg) {
        switch (static_cast<cmd::ConfigType>(sub)) {
            case cmd::ConfigType::SetParam: {
                if (intArg == UINT8_MAX || std::isnan(floatArgs[0])) {
                    return sendq::PushResult::Invalid;
                }
                cmd::SetParamBody body{ intArg, floatArgs[0] };
                std::memcpy(body_buf, &body, sizeof(body));
                body_ptr_ = body_buf;
                break;
            }
            case cmd::ConfigType::GetParam: {
                if (intArg == UINT8_MAX) {
                    return sendq::PushResult::Invalid;
                }
                cmd::ParamKey body{ intArg };
                std::memcpy(body_buf, &body, sizeof(body));
                body_ptr_ = body_buf;
                break;
            }
            case cmd::ConfigType::Reset: {
                body_ptr_ = nullptr;
                break;
            }
            default: {
                return sendq::PushResult::Invalid;
            }
        }
        return comms::send_cmd_raw(dest, cmd::Cmd::Config, sub, body_ptr_, static_cast<size_t>(cmd::body_size(cmd::Cmd::Config, sub)), prio, retries);
    }
    sendq::PushResult handle_sensor_req(const uint8_t sub, cmd::Mac dest, sendq::Priority prio, uint8_t retries, const uint8_t intArg) {
        if (intArg == UINT8_MAX) {
            return sendq::PushResult::Invalid;
        }
        switch (static_cast<cmd::SensorAction>(sub)) {
            case cmd::SensorAction::RequestData:
            case cmd::SensorAction::Restart: {
                cmd::SensorSel body{ intArg };
                std::memcpy(body_buf, &body, sizeof(body));
                body_ptr_ = body_buf;
                break;
            }
            default: {
                return sendq::PushResult::Invalid;
            }
        }
        return comms::send_cmd_raw(dest, cmd::Cmd::SensorReq, sub, body_ptr_, static_cast<size_t>(cmd::body_size(cmd::Cmd::SensorReq, sub)), prio, retries);
    }
};