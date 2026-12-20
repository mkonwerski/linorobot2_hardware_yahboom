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
//
// Push lidar data to a UDP server, which will push laser scan message
// TODO: add PWM closed loop control the scan frequency
// TODO: add TCP for reliable data packet sequence
//
#include <Arduino.h>
#include "config.h"
#include "syslog.h"
#include "mdns_lookup.h"

#ifdef USE_LIDAR_UDP
#include <HardwareSerial.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#define BUFSIZE 512

HardwareSerial comm(LIDAR_SERIAL);
WiFiUDP udp;
uint8_t buf[BUFSIZE];

// Destination as a single 32-bit word: rx_callback runs in the UART event task
// while lidarResolveServer() runs in loop(), so updates must not tear.
static const IPAddress lidar_server_fallback LIDAR_SERVER;
static volatile uint32_t lidar_server = (uint32_t)lidar_server_fallback;

void rx_err_callback(hardwareSerial_error_t err)
{
  syslog(LOG_INFO, "%s err %d", __FUNCTION__, err);
}

size_t len = 0;
void rx_callback(void)
{
  size_t cc = comm.read(buf + len, BUFSIZE - len);
  // syslog(LOG_INFO, "%s recv %d", __FUNCTION__, cc);
  // send larger UDP packet
  if ((len += cc) && (len > 128))
  {
    udp.beginPacket(IPAddress(lidar_server), LIDAR_PORT);
    udp.write(buf, len);
    udp.endPacket();
    // syslog(LOG_INFO, "%s send %d", __FUNCTION__, len);
    len = 0;
  }
}

void lidarResolveServer(void)
{
#if defined(LIDAR_SERVER_MDNS) && defined(WIFI_AP_LIST)
  if (WiFi.status() != WL_CONNECTED)
    return;
  IPAddress ip = mdnsQueryHost(LIDAR_SERVER_MDNS);
  if (ip != IPAddress())
  {
    lidar_server = (uint32_t)ip;
    syslog(LOG_INFO, "%s %s.local -> %s", __FUNCTION__, LIDAR_SERVER_MDNS, ip.toString().c_str());
  }
  else
  {
    // keep the last address (initially the fixed LIDAR_SERVER fallback)
    syslog(LOG_WARNING, "%s %s.local not found, using %s", __FUNCTION__, LIDAR_SERVER_MDNS,
           IPAddress(lidar_server).toString().c_str());
  }
#endif
}

void poweronLidar(void)
{
#ifdef LIDAR_POWEROFF
  digitalWrite(LIDAR_POWEROFF, LOW);
#endif
}

void poweroffLidar(void)
{
#ifdef LIDAR_POWEROFF
  digitalWrite(LIDAR_POWEROFF, HIGH);
#endif
}

void initLidar(void)
{
  pinMode(LIDAR_RXD, INPUT);
#ifdef LIDAR_POWEROFF
  pinMode(LIDAR_POWEROFF, OUTPUT);
#endif
  poweronLidar();
  comm.setRxBufferSize(1024);
  comm.onReceiveError(rx_err_callback);
  comm.onReceive(rx_callback);
  comm.begin(LIDAR_BAUDRATE, SERIAL_8N1, LIDAR_RXD);
};
#else
void lidarResolveServer(void) {};
void initLidar(void) {};
void poweronLidar(void) {};
void poweroffLidar(void) {};
#endif
