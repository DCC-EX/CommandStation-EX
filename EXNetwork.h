/*
 *  © 2026 Chris Harlow (with Github copilot)
 *  © 2026 Mathew Winters (with Github copilot)
 *  © 2026 Herb Morton
 *
 *  All rights reserved.
 *
 *  This file is part of CommandStation-EX
 *
 *  This is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  It is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with CommandStation.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef EXNetwork_h
#define EXNetwork_h
#include "defines.h"
#include "IPAddress.h"

#if defined(ARDUINO_ARCH_ESP32)
#define HAS_EXNETWORK
#include "EXNetworkESP32.h"
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3 && !defined(ETHERNET_CS_PIN)
    #define EXNETWORK_ACCEPT(srv) ((srv).accept())
    #define EXNETWORK_CLEAR_RX(io) ((io).clear())
  #else
    #define EXNETWORK_ACCEPT(srv) ((srv).available())
    #define EXNETWORK_CLEAR_RX(io) ((io).flush())
  #endif
#else
#include "EthernetInterface.h"
#ifdef HAS_ETHERNET
#define HAS_EXNETWORK
typedef EthernetClient EXNetworkClient;
typedef EthernetServer EXNetworkServer;
  typedef EthernetUDP EXNetworkUDP;
  typedef EthernetUDP  EXNetworkUDPTx;
  #define _SHIM_ EthernetInterface
  #define EXNETWORK_ACCEPT(srv) ((srv).available())
  #define EXNETWORK_CLEAR_RX(io) ((io).flush())
#endif
#endif

#ifdef HAS_EXNETWORK
class EXNetwork {
public:
  static void setup();
  static void teardown();
  static void loop();
  static bool isUp();
  static void udpMulticast(const char *buffer);
  static void udpNodeMulticast(const char *buffer);
  static EXNetworkClient acceptWebInput();
  static IPAddress getMyIPAddress();
  static void restartNetworkServices();
  
private:
  static bool sendUDP(const IPAddress &ip, uint16_t port, const uint8_t *data, size_t len);
  static bool transmitUDP(const IPAddress &ip, uint16_t port, const uint8_t *data, size_t len);
  static bool processOneUdpPacket();
  static IPAddress myipaddress;
};
#else
class EXNetwork {
public:
  static void setup() {}
  static void teardown() {}
  static void loop() {}
  static bool isUp() { return false; }
  static void udpMulticast(const char *) {}
  static void udpNodeMulticast(const char *) {}
  static IPAddress getMyIPAddress() { return IPAddress(0, 0, 0, 0); }
};
#endif
#endif
