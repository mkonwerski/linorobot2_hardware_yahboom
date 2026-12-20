// Copyright (c) 2023 Thomas Chou
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include <Arduino.h>
#include "config.h"
#include "syslog.h"
#include "wifis.h"

#ifdef WIFI_AP_LIST
#include <WiFi.h>
#include <WiFiMulti.h>

#ifndef WIFI_RETRY_MS
#define WIFI_RETRY_MS 30000UL // background reconnect attempt period when WiFi is down
#endif

#ifndef WIFI_CONNECT_TIMEOUT_MS
#define WIFI_CONNECT_TIMEOUT_MS 30000UL
#endif

#define EXECUTE_EVERY_N_MS(MS, X)                      \
    do                                                 \
    {                                                  \
        static volatile unsigned long init = millis(); \
        if (millis() - init > MS)                      \
        {                                              \
            X;                                         \
            init = millis();                           \
        }                                              \
    } while (0)

const char *wifi_ap_list[][2] = WIFI_AP_LIST;
WiFiMulti wifiMulti;

bool initWifis(void)
{
    for (int i = 0; wifi_ap_list[i][0] != NULL; i++)
    {
        wifiMulti.addAP(wifi_ap_list[i][0], wifi_ap_list[i][1]);
    }

    unsigned long start_ms = millis();
    while (wifiMulti.run() != WL_CONNECTED)
    {
        delay(500);

        WDT_RESET();

        if (millis() - start_ms > WIFI_CONNECT_TIMEOUT_MS)
        {
            Serial.println("WIFI connect timeout");
            syslog(LOG_ERR, "%s timeout after %lu ms", __FUNCTION__, (unsigned long)WIFI_CONNECT_TIMEOUT_MS);
            break;
        }
    }

    if (WiFi.status() == WL_CONNECTED)
    {
        // Resolve the syslog server by name first, so the logs below already go there.
        syslogResolveServer();
        Serial.println("WIFI connected");
        Serial.print("IP address: ");
        Serial.println(WiFi.localIP());
        syslog(LOG_INFO, "%s ssid %s rssi %d ip %s", __FUNCTION__, WiFi.SSID(), WiFi.RSSI(),
               WiFi.localIP().toString().c_str());
    }

    return WiFi.status() == WL_CONNECTED;
}

// Called from every loop() pass, also while the robot drives: must never block.
// WiFiMulti::run() would scan (seconds) once the link drops, and roaming
// (disconnect on low RSSI) triggered that on purpose, freezing the control loop
// with motors on. WiFi only carries syslog and lidar UDP, so instead just retry the first AP
// in the background; WiFi.begin() returns immediately.
void runWifis(void)
{
#ifdef WIFI_MONITOR
    EXECUTE_EVERY_N_MS(WIFI_MONITOR * 60 * 1000, syslog(LOG_INFO, "%s ssid %s rssi %d",
                                                        __FUNCTION__, WiFi.SSID(), WiFi.RSSI()));
#endif
    EXECUTE_EVERY_N_MS(WIFI_RETRY_MS, if (WiFi.status() != WL_CONNECTED) WiFi.begin(wifi_ap_list[0][0], wifi_ap_list[0][1]));
}
#endif // WIFI_AP_LIST
