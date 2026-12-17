#include "miboxer_commands.h"
#include "modules/NRF24/nrf_miboxer.h"
#include <globals.h>

namespace {

int zoneArg(Command &cmd) {
    String zone = cmd.getArgument("zone").getValue();
    zone.trim();
    return zone.length() ? zone.toInt() : -1;
}

uint32_t report(bool ok, const String &success) {
    serialDevice->println(ok ? success : "Echec: " + miboxer_last_error());
    return ok;
}

uint32_t onCallback(cmd *c) {
    Command cmd(c);
    return report(miboxer_send_status(true, zoneArg(cmd)), "MiBoxer ON envoye");
}

uint32_t offCallback(cmd *c) {
    Command cmd(c);
    return report(miboxer_send_status(false, zoneArg(cmd)), "MiBoxer OFF envoye");
}

uint32_t replayCallback(cmd *c) { return report(miboxer_send_replay(), "MiBoxer capture rejouee"); }

uint32_t infoCallback(cmd *c) {
    serialDevice->println(miboxer_describe_saved());
    return true;
}

} // namespace

void createMiboxerCommands(SimpleCLI *cli) {
    Command cmd = cli->addCompositeCommand("miboxer");

    Command cmdOn = cmd.addCommand("on", onCallback);
    cmdOn.addPosArg("zone", "");

    Command cmdOff = cmd.addCommand("off", offCallback);
    cmdOff.addPosArg("zone", "");

    cmd.addCommand("replay", replayCallback);
    cmd.addCommand("info", infoCallback);
}
