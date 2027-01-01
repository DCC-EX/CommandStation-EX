/*
 *  © 2026 Mathew Winters (with Github copilot)
 *  © 2026 Herb Morton
 *  © 2023-2024 Paul M. Antoine
 *  © 2021 Neil McKechnie
 *  © 2021 Mike S
 *  © 2021 Fred Decker
 *  © 2020-2024 Harald Barth
 *  © 2020-2026 Chris Harlow
 *  © 2020 Gregor Baues
 * 
 *  All rights reserved.
 *  
 *  This file is part of DCC-EX/CommandStation-EX
 *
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
 * 
 *  Ethernet Interface added by Gregor Baues
 */

#ifndef EthernetInterface_h
#define EthernetInterface_h

#include "defines.h"
#include <Arduino.h>

#if defined(ETHERNET_CS_PIN) || (defined(ARDUINO_ARCH_STM32) && __has_include("STM32Ethernet.h"))
#define HAS_ETHERNET
#define HAS_ETHERNET_HW
#elif defined(ARDUINO_ARCH_ESP32)
#define HAS_ETHERNET
#endif

#ifdef HAS_ETHERNET

#if defined(ARDUINO_ARCH_ESP32) && defined(ETHERNET_CS_PIN)
#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>

// The ESP32 core's Server base class declares begin(uint16_t port=0) as pure
// virtual, but arduino-libraries/Ethernet's EthernetServer only overrides the
// no-arg begin(), leaving it abstract. Provide the missing override here.
// end() is also added since arduino-libraries/Ethernet has no such call.
class EthernetServerESP32 : public EthernetServer {
 public:
  EthernetServerESP32(uint16_t port) : EthernetServer(port) {}
  using EthernetServer::begin;
  void begin(uint16_t) { EthernetServer::begin(); }
  void end() {}
};
#elif defined(ARDUINO_ARCH_STM32) && __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
  // Nucleo devices with builtin ethernet
  // Refer to platformio.ini library configs
  #include <LwIP.h>
  #include <STM32Ethernet.h>
  #include <lwip/netif.h>
  extern "C" struct netif gnetif;
  #include <EthernetUdp.h>
#elif defined(ETHERNET_CS_PIN)
  //Nucleo devices with external ethernet module
  // Refer to platformio.ini library configs
  #include <Ethernet.h>
  #include <EthernetUdp.h>
#endif

#include "EXNetworkUdp.h"

#if defined(ETHERNET_CS_PIN)
#if defined(ETHERNET_LARGE_BUFFERS)
#error "ETHERNET_LARGE_BUFFERS limits W5500 to 4 sockets; remove it so all 8 sockets are available for TCP + UDP."
#endif
#include <utility/w5100.h>
class EthernetUDP_Exposed : public EthernetUDP {
public:
  uint8_t getSocketIndex() const { return sockindex; }
};
#endif

class EthernetInterface {

 public:
     
  static bool setup();
  static void loop();
  static bool isUp();
  static IPAddress getIPAddress();
  static void setupMDNS();
  static void addService(const char *name, const char *proto, uint16_t port);
  static void addServiceTxt(const char *name, const char *proto, const char *key, const char *value);
#if defined(ARDUINO_ARCH_STM32) && !defined(ETHERNET_CS_PIN)
  static bool takeLinkLost() { return false; }
  static bool takeLinkRestored() { return false; }
  static void restartMDNS() {}
#else
  static bool takeLinkLost();
  static bool takeLinkRestored();
  static void restartMDNS();
#endif
#if defined(ETHERNET_CS_PIN)
  static bool needsWebServerRestart();
  static bool serversNeedRestartFlag;
  static bool serversNeedRestart();
#endif
  static void teardown();
  static bool startUDPListener(const IPAddress &ip, uint16_t port);
  static void stopUDPListeners();
  static bool startUDPTx();
  static void stopUDPTx();
  static bool transmitUDP(const IPAddress &ip, uint16_t port, const uint8_t *data, size_t len);
#if defined(ARDUINO_ARCH_STM32)
  static void networkRestored() {}
  static void startNetworkServices() {}
  static void loopNetworkServices() {}
  static void stopNetworkServices() {}
#endif
  template<class Server>
  static void startServers(Server &throttle, Server &web) {
#if defined(ETHERNET_CS_PIN)
    static bool started = false;
    if (started && !serversNeedRestartFlag) return;
#endif
    throttle.begin();
    web.begin();
#if defined(ETHERNET_CS_PIN)
    serversNeedRestartFlag = false; 
    started = true;
#endif
  }
  template<class Server>
  static void stopServers(Server &throttle, Server &web) {
#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
    web.end();
    throttle.end();
#else
    (void)throttle;
    (void)web;
#endif
  }

  static bool connected;   
 private:
  static bool receiveUDPPacket();
    
};
#endif // HAS_ETHERNET
#endif
