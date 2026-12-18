#pragma once
// One network name lookup / connection set-up at a time.
//
// The crash of 18.12. was in lwIP's DNS timer (tcpip_thread -> dns_tmr -> dns_send -> udp_sendto with a
// broken pcb). Host names are resolved by the data download task (core 0, HTTPS every 2 min) and by the
// main loop (NTP time sync, IP geolocation) at the same time; the name lookup of this Arduino core is
// not known to be safe for concurrent use. Every user of host names takes this lock first.

#include <Arduino.h>

bool netLockTake(uint32_t timeoutMs); // true = got it (then call netLockGive)
void netLockGive();
