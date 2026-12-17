#ifndef SYSLOG_H_
#define SYSLOG_H_

#include <Syslog.h>
#include "config.h"

#ifdef USE_SYSLOG
void syslog(uint16_t priority, const char *fmt, ...);
// Look up SYSLOG_SERVER_MDNS (if defined) and send logs there instead of the
// fixed SYSLOG_SERVER IP. Blocks up to ~1 s; no-op while WiFi is down.
void syslogResolveServer(void);
#else
#define syslog(...)
#define syslogResolveServer()
#endif

#endif
