#pragma once
#include <string>

#include "protocol.hpp"

namespace cli {

struct DroneAlias {
    std::string name;   // owned: it must outlive the console line it was typed on
    cmd::Mac    mac;
};

// "all" is reserved (it means every alias). A name containing ':' is refused too, so it
// can never be mistaken for a MAC. The MAC must be unicast. False = refused.
bool add_alias(const std::string &name, const cmd::Mac &mac);

// All zeros when the alias is unknown.
cmd::Mac get_mac(const std::string &name);

void remove_alias(const std::string &name);
void list_aliases();

// Start the serial console (REPL) with the `drone` and `local` commands.
void start();

}  // namespace cli
