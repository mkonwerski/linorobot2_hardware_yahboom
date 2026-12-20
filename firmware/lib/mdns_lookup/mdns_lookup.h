#ifndef MDNS_LOOKUP_H_
#define MDNS_LOOKUP_H_

#include <IPAddress.h>
#include "config.h"

#ifdef WIFI_AP_LIST
// Resolve "<host>.local" over mDNS (starts the responder once, shared by all
// users: MDNS.begin() fails if called again). Returns IPAddress() (0.0.0.0) if
// WiFi is down or the host is not found. Blocks up to ~1 s: call only where
// the motors are stopped. A found address is cached for a few seconds, so
// several users resolving the same host in a row cost one query.
IPAddress mdnsQueryHost(const char *host);
#else
#define mdnsQueryHost(host) IPAddress()
#endif

#endif
