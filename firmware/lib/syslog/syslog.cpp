#include <Arduino.h>
#include "config.h"

#ifdef USE_SYSLOG
#include <WiFiUdp.h>
#include <Syslog.h>
WiFiUDP udpClient;
Syslog syslogv(udpClient, SYSLOG_SERVER, SYSLOG_PORT, DEVICE_HOSTNAME, APP_NAME, LOG_KERN);
void syslog(uint16_t priority, const char *fmt, ...)
{
  va_list args;
  va_start(args, fmt);
  syslogv.vlogf(priority, fmt, args);
  va_end(args);
};

#if defined(SYSLOG_SERVER_MDNS) && defined(WIFI_AP_LIST)
#include <ESPmDNS.h>
#include <WiFi.h>
void syslogResolveServer(void)
{
  if (WiFi.status() != WL_CONNECTED)
    return;
  static bool mdns_started = false;
  if (!mdns_started)
    mdns_started = MDNS.begin(DEVICE_HOSTNAME);
  IPAddress ip = mdns_started ? MDNS.queryHost(SYSLOG_SERVER_MDNS, 1000) : IPAddress();
  if (ip != IPAddress())
  {
    syslogv.server(ip, SYSLOG_PORT);
    syslog(LOG_INFO, "%s %s.local -> %s", __FUNCTION__, SYSLOG_SERVER_MDNS, ip.toString().c_str());
  }
  else
  {
    // keep the fixed SYSLOG_SERVER fallback; this message goes there (if it is still right)
    syslog(LOG_WARNING, "%s %s.local not found, using fallback IP", __FUNCTION__, SYSLOG_SERVER_MDNS);
  }
}
#else
void syslogResolveServer(void) {}
#endif
#endif
