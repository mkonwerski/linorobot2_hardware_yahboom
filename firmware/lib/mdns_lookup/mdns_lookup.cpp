#include <Arduino.h>
#include "config.h"
#include "mdns_lookup.h"

#ifdef WIFI_AP_LIST
#include <WiFi.h>
#include <ESPmDNS.h>

// A successful answer is reused for this long, so callers that resolve the same
// host back to back (syslog and lidar at WiFi init / agent connect) share one
// query instead of each blocking for it. Failures are not cached, so the next
// caller retries (the first query right after WiFi connects can miss). Later
// events (agent reconnect) query again.
#define MDNS_CACHE_MS 5000

IPAddress mdnsQueryHost(const char *host)
{
  if (WiFi.status() != WL_CONNECTED)
    return IPAddress();
  static bool mdns_started = false;
  if (!mdns_started)
    mdns_started = MDNS.begin(DEVICE_HOSTNAME);
  if (!mdns_started)
    return IPAddress();

  static String cached_host;
  static IPAddress cached_ip;
  static unsigned long cached_ms = 0;
  if (cached_ip != IPAddress() && cached_host == host && millis() - cached_ms < MDNS_CACHE_MS)
    return cached_ip;

  IPAddress ip = MDNS.queryHost(host, 1000);
  if (ip != IPAddress())
  {
    cached_host = host;
    cached_ip = ip;
    cached_ms = millis();
  }
  return ip;
}
#endif
