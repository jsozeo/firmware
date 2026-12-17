#ifndef __NRF_MIBOXER_H
#define __NRF_MIBOXER_H
#include <Arduino.h>

// MiBoxer / MiLight 2.4GHz remotes, emulated on the nRF24 (protocol from sidoh/esp8266_milight_hub).
// A capture stores the remote identity so the T-Embed can act as that remote.

void miboxer_capture();
void miboxer_turn_on();
void miboxer_turn_off();
void miboxer_replay_last();
void miboxer_show_saved();

// zone: 0 = all zones, 1..N = single zone, -1 = zone of the captured remote
bool miboxer_send_status(bool on, int zone = -1);
bool miboxer_send_replay();
String miboxer_describe_saved();
String miboxer_last_error();

#endif
