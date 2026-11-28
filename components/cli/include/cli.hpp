#pragma once
#include <string>
#include <string_view>
#include "protocol.hpp"

namespace cli {
    struct DroneAlias {
    std::string_view name;
    cmd::Mac mac;
    };
    

    bool add_alias(const std::string &name, const cmd::Mac &mac);
    cmd::Mac get_mac(const std::string &name);
    void remove_alias(const std::string &name);
    void list_aliases();
    void start();
}