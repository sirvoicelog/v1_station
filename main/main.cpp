/*
 * Station entry point.
 *
 *   comms   - ESP-NOW node, unicast only, validated receive queue
 *   station - drains the receive queue, tracks each drone, sends keepalive heartbeats
 *   cli     - serial console: `drone ...` sends commands, `local ...` manages the station
 */

#include "cli.hpp"
#include "comms.hpp"
#include "station.hpp"

extern "C" void app_main(void)
{
    comms::start();     // creates the rx queue and the tx task
    station::start();   // rx + heartbeat tasks (needs the rx queue)
    cli::start();       // console REPL
}
