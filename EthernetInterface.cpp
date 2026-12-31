/*
 *  © 2024 Morten "Doc" Nielsen
 *  © 2023-2024 Paul M. Antoine
 *  © 2022 Bruno Sanches
 *  © 2021 Fred Decker
 *  © 2020-2022 Harald Barth
 *  © 2020-2026 Chris Harlow
 *  © 2020 Gregor Baues
 *  All rights reserved.
 *  
 *  This file is part of DCC-EX/CommandStation-EX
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
 */
#ifdef ARDUINO_ARCH_STM32
#include "defines.h" 
#include "EXNetwork.h"
#include "EthernetInterface.h"
#ifdef HAS_ETHERNET
#include "EXNetworkPreferences.h"

extern "C" struct netif gnetif;

#include "DIAG.h"
#include "DCCTimer.h"
#include "EXmDNS.h"

EthernetUDP udpMdns;
MDNS mdns(udpMdns);

struct UdpListener {
  EthernetUDP udp;
  uint16_t port = 0;
};
static UdpListener udpListeners[2];

bool EthernetInterface::startUDPListener(const IPAddress &group, uint16_t port) {
  for (auto &listener : udpListeners) {
    if (listener.port) continue;
    if (!listener.udp.beginMulticast(group, port)) {
      listener.udp.stop();
      return false;
    }
    listener.port = port;
    return true;
  }
  DIAG(F("No free UDP listener for port %d"), port);
  return false;
}

void EthernetInterface::stopUDPListeners() {
  for (auto &listener : udpListeners) {
    listener.udp.stop();
    listener.port = 0;
  }
}

bool EthernetInterface::receiveUDPPacket() {
  bool gotPacket = false;
  for (auto &listener : udpListeners) {
    if (!listener.port) continue;
    while (listener.udp.parsePacket() > 0) {
      int packetSize = listener.udp.available();
      if (packetSize <= 2) {
        listener.udp.flush();
        continue;
       }
      byte packetBuffer[EXNETWORK_UDP_MAX_SIZE+1]; 
      int length = listener.udp.read(packetBuffer, EXNETWORK_UDP_MAX_SIZE);
      if (length < packetSize) {
        listener.udp.flush();
        continue;
      }
      // ignore packets from own broadcast or multicast send
      if (listener.udp.remoteIP() == Ethernet.localIP() ) continue; 
      
      EXNetworkUdp::addPacket(true, listener.udp.remoteIP(), listener.port, packetBuffer, length);
      gotPacket = true;
      break;
    }
    if (gotPacket) break;
  }
  return gotPacket;
}

bool EthernetInterface::connected=false;
bool EthernetInterface::isUp() { 
  return connected;
}

void EthernetInterface::teardown() {
  connected = false;
  udpMdns.stop();
  stopUDPListeners();
}

bool EthernetInterface::setup() 
{
  if (connected && Ethernet.linkStatus() == LinkON && Ethernet.localIP() != IPAddress(0, 0, 0, 0)) return true;
  connected=false;
  DIAG(F("Ethernet starting (with mDNS). Please be patient, especially if no cable is connected!"));
    
    byte mac[6];
    DCCTimer::getSimulatedMacAddress(mac);
    DIAG(F("Generated MAC Address: %02X:%02X:%02X:%02X:%02X:%02X"),
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  
  #ifdef ETHERNET_CS_PIN
    Ethernet.init(ETHERNET_CS_PIN);
  #endif

  #ifdef IP_ADDRESS
    static IPAddress myIP(IP_ADDRESS);
    Ethernet.begin(mac,myIP);
  #else
    if (Ethernet.begin(mac, 10000) == 0) {
      return true;
    }
  #endif

  #ifndef ETHERNET_CS_PIN
  // Accept all multicast frames. STM32Ethernet registers multicast MAC hashes,
  // but its hash-filter path is unreliable on this MAC. This does not enable
  // promiscuous unicast reception.
  ETH->MACFFR |= (1UL << 4);
  #endif

  #ifndef ETHERNET_CS_PIN
  // The link-state handler enables IGMP before multicast listeners are started.
  Ethernet.schedule();
  #endif

  LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
  connected=true;
  return connected;
}

void EthernetInterface::setupMDNS() {
  mdns.begin(getIPAddress(), EXNetworkPreferences::getHostName());
}

void EthernetInterface::addService(const char *name, const char *proto, uint16_t port) {
  auto ptype= MDNSServiceTCP;
  if (strcmp(proto, "udp") == 0) ptype = MDNSServiceUDP;
  
  if (!mdns.addServiceRecord(name, port ,ptype)) {
    DIAG(F("addService failed %s %s %d"), name, proto, port);
  }
}

void EthernetInterface::addServiceTxt(const char *name, const char *proto, const char *key, const char *value) {
  auto serviceProto = MDNSServiceTCP;
  if (strcmp(proto, "udp") == 0) serviceProto = MDNSServiceUDP;

  if (!mdns.addTextRecord(name, serviceProto, key, value)) {
    DIAG(F("addServiceTxt failed %s=%s"), key, value);
  }
}

IPAddress EthernetInterface::getIPAddress() {
  return connected ? Ethernet.localIP(): IPAddress(0,0,0,0);
}

void EthernetInterface::loop()  {
#ifndef ETHERNET_CS_PIN
  Ethernet.schedule();
#endif
  static bool downWarn = false;
  static uint32_t tOff = 0, tOn = 0; uint32_t ms = millis();
  if (!connected) {
#ifndef ETHERNET_CS_PIN
    Ethernet.schedule();
#endif
    if (Ethernet.linkStatus() == LinkON && Ethernet.localIP() != IPAddress(0,0,0,0)) {
      ETH->MACFFR |= (1UL << 4);
      connected = true;
      setupMDNS();
      EXNetwork::setup();
      LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
    }
    return;
  }
  if (Ethernet.linkStatus() == LinkOFF) {
    tOn = 0;
    if (!tOff) tOff = ms;
    if (!downWarn && (ms - tOff >= 500)) {
      downWarn = true;
      DIAG(F("Ethernet link OFF"));
    }
    return;
  }
  tOff = 0;
  if (downWarn) {
    if (!tOn) tOn = ms;
    if (ms - tOn < 1000) return;
    downWarn = false;
    tOn = 0;
    DIAG(F("Ethernet link RESTORED"));
    udpMdns.stop();
    EXNetwork::setup();
    setupMDNS();
  }
#ifndef ETHERNET_CS_PIN
  Ethernet.schedule();
#endif
  mdns.run();
  receiveUDPPacket();
}

#endif
#endif
