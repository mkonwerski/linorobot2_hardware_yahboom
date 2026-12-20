#include <Arduino.h>
#include "config.h"
#include "mdns_lookup.h"

#ifdef WIFI_AP_LIST
#include <WiFi.h>
#include <ESPmDNS.h>

IPAddress mdnsQueryHost(const char *host)
{
  if (WiFi.status() != WL_CONNECTED)
    return IPAddress();
  static bool mdns_started = false;
  if (!mdns_started)
    mdns_started = MDNS.begin(DEVICE_HOSTNAME);
  return mdns_started ? MDNS.queryHost(host, 1000) : IPAddress();
}
#endif
