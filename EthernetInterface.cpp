/*
 *  © 2026 Mathew Winters (with Github copilot)
 *  © 2026 Herb Morton
 *  © 2024 Morten "Doc" Nielsen
 *  © 2023-2024 Paul M. Antoine
 *  © 2022 Bruno Sanches
 *  © 2021 Fred Decker
 *  © 2020-2022 Harald Barth
 *  © 2020-2026 Chris Harlow
 *  © 2020 Gregor Baues
 * 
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
#include "defines.h"

#define DHCP_CHECK_RENEW_FAIL   (1)
#define DHCP_CHECK_REBIND_FAIL  (3)

#include "EthernetInterface.h"
#ifdef HAS_ETHERNET
#include <SPI.h>
#include "EXNetworkPreferences.h"
#include "DIAG.h"
#include "DCCTimer.h"
#include "EXmDNS.h"
#include "EXNetwork.h"

struct UdpListener {
  EthernetUDP udp;
  IPAddress group;
  uint16_t port = 0;
  uint32_t lastIgmpRefreshMs = 0;
};
static UdpListener udpListeners[2];
static EthernetUDP udpTx;

bool EthernetInterface::startUDPTx() {
  return udpTx.begin(2562);
}

void EthernetInterface::stopUDPTx() {
  udpTx.stop();
}

bool EthernetInterface::transmitUDP(const IPAddress &ip, uint16_t port,
                                    const uint8_t *data, size_t len) {
  if (!udpTx.beginPacket(ip, port) || udpTx.write(data, len) != len) return false;
#if defined(ETHERNET_CS_PIN)
  if (ip[0] >= 224 && ip[0] <= 239) {
    uint8_t txSocket = ((EthernetUDP_Exposed *)&udpTx)->getSocketIndex();
    if (txSocket >= MAX_SOCK_NUM) return false;
    uint8_t multicastMAC[6] = {0x01, 0x00, 0x5E, (uint8_t)(ip[1] & 0x7F), ip[2], ip[3]};
    SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
    W5100.writeSnIR(txSocket, 0xFF);
    W5100.writeSnDHAR(txSocket, multicastMAC);
    W5100.execCmdSn(txSocket, Sock_SEND_MAC);
    uint32_t startUs = micros();
    while ((W5100.readSnIR(txSocket) & SnIR::SEND_OK) != SnIR::SEND_OK) {
      if ((W5100.readSnIR(txSocket) & SnIR::TIMEOUT) || micros() - startUs >= 5000UL) {
        W5100.writeSnIR(txSocket, SnIR::SEND_OK | SnIR::TIMEOUT);
        SPI.endTransaction();
        return false;
      }
    }
    W5100.writeSnIR(txSocket, SnIR::SEND_OK);
    SPI.endTransaction();
    return true;
  }
#endif
  const bool ok = udpTx.endPacket() != 0;
#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
  Ethernet.schedule();
#endif
  return ok;
}

#if defined(ETHERNET_CS_PIN)
static void sendW5500IgmpReport(const IPAddress &multicastIP) {
  uint8_t rawSock = MAX_SOCK_NUM;
  SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
  for (uint8_t s = 0; s < MAX_SOCK_NUM; s++) {
    if (W5100.readSnSR(s) == SnSR::CLOSED) {
      rawSock = s;
      break;
    }
  }
  if (rawSock >= MAX_SOCK_NUM) {
    SPI.endTransaction();
    return;
  }
  uint8_t igmp[8] = {
    0x16, 0x00, 0x00, 0x00,
    multicastIP[0], multicastIP[1], multicastIP[2], multicastIP[3]
  };
  uint32_t sum = 0;
  for (int i = 0; i < 8; i += 2) sum += (uint16_t(igmp[i]) << 8) | igmp[i + 1];
  while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
  uint16_t csum = ~static_cast<uint16_t>(sum);
  igmp[2] = static_cast<uint8_t>(csum >> 8);
  igmp[3] = static_cast<uint8_t>(csum & 0xFF);
  uint8_t ipBuf[4] = {multicastIP[0], multicastIP[1], multicastIP[2], multicastIP[3]};
  uint8_t multicastMAC[6] = {
    0x01, 0x00, 0x5E, (uint8_t)(multicastIP[1] & 0x7F), multicastIP[2], multicastIP[3]};
  W5100.writeSnMR(rawSock, 0x03);
  W5100.writeSnPROTO(rawSock, 2);
  W5100.writeSnDHAR(rawSock, multicastMAC);
  W5100.writeSnDIPR(rawSock, ipBuf);
  W5100.writeSnIR(rawSock, 0xFF);
  W5100.execCmdSn(rawSock, Sock_OPEN);
  if (W5100.readSnSR(rawSock) == 0x32) {
    uint16_t ptr = W5100.readSnTX_WR(rawSock);
    uint16_t offset = ptr & W5100.SMASK;
    uint16_t dstAddr = offset + W5100.SBASE(rawSock);
    if (W5100.hasOffsetAddressMapping() || offset + sizeof(igmp) <= W5100.SSIZE) {
      W5100.write(dstAddr, igmp, sizeof(igmp));
    } else {
      uint16_t firstPart = W5100.SSIZE - offset;
      W5100.write(dstAddr, igmp, firstPart);
      W5100.write(W5100.SBASE(rawSock), igmp + firstPart, sizeof(igmp) - firstPart);
    }
    W5100.writeSnTX_WR(rawSock, ptr + sizeof(igmp));
    W5100.execCmdSn(rawSock, Sock_SEND_MAC);
    uint32_t startUs = micros();
    while ((W5100.readSnIR(rawSock) & SnIR::SEND_OK) != SnIR::SEND_OK) {
      if ((W5100.readSnIR(rawSock) & SnIR::TIMEOUT) || micros() - startUs >= 5000UL) break;
    }
    W5100.writeSnIR(rawSock, SnIR::SEND_OK | SnIR::TIMEOUT);
  }
  W5100.execCmdSn(rawSock, Sock_CLOSE);
  SPI.endTransaction();
}

static bool w5500Port80NeedsRestart = false;
static void maintainW5500TcpSockets() {
  static uint32_t halfClosedSince[MAX_SOCK_NUM] = {0};
  static uint32_t noListenerSince = 0;
  const uint32_t now = millis();
  bool port80Listening = false;
  uint8_t closedCount = 0;
  SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
  for (uint8_t s = 0; s < MAX_SOCK_NUM; s++) {
    uint8_t sr = W5100.readSnSR(s);
    uint16_t sport = W5100.readSnPORT(s);
    if (sr == SnSR::LISTEN && sport == 80) port80Listening = true;
    if (sr == SnSR::CLOSED) {
      closedCount++;
      halfClosedSince[s] = 0;
    } else if (sr == SnSR::CLOSE_WAIT || sr == SnSR::FIN_WAIT ||
               sr == SnSR::CLOSING || sr == SnSR::TIME_WAIT ||
               sr == SnSR::LAST_ACK) {
      if (halfClosedSince[s] == 0) halfClosedSince[s] = now;
      else if (now - halfClosedSince[s] >= 2000UL) {
        W5100.execCmdSn(s, Sock_CLOSE);
        halfClosedSince[s] = 0;
        closedCount++;
      }
    } else {
      halfClosedSince[s] = 0;
    }
  }
  SPI.endTransaction();
  if (!port80Listening && closedCount > 0) {
    if (noListenerSince == 0) noListenerSince = now;
    else if (now - noListenerSince >= 500UL) {
      w5500Port80NeedsRestart = true;
      noListenerSince = now;
    }
  } else {
    noListenerSince = 0;
  }
}

bool EthernetInterface::needsWebServerRestart() {
  const bool needed = w5500Port80NeedsRestart;
  w5500Port80NeedsRestart = false;
  return needed;
}

bool EthernetInterface::serversNeedRestartFlag = false;

bool EthernetInterface::serversNeedRestart() {
  const bool needed = EthernetInterface::serversNeedRestartFlag;
  EthernetInterface::serversNeedRestartFlag = false;
  return needed;
}

#ifdef ARDUINO_ARCH_STM32
static void softResetW5500() {
  SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
  W5100.writeMR(0x80);
  SPI.endTransaction();
  delay(20);
  Ethernet.init(ETHERNET_CS_PIN);
  EthernetInterface::serversNeedRestartFlag = true;
}
#endif
#endif

static bool bindW5500Multicast(EthernetUDP &udp, const IPAddress &multicastIP, uint16_t port) {
  if (udp.beginMulticast(multicastIP, port)) return true;
#if defined(ETHERNET_CS_PIN)
  if (udp.begin(port)) {
    uint8_t sock = ((EthernetUDP_Exposed *)&udp)->getSocketIndex();
    if (sock < MAX_SOCK_NUM) {
      uint8_t mac[6] = {0x01, 0x00, 0x5E, (uint8_t)(multicastIP[1] & 0x7F), multicastIP[2], multicastIP[3]};
      uint8_t ipBuf[4] = {multicastIP[0], multicastIP[1], multicastIP[2], multicastIP[3]};
      SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
      W5100.writeSnMR(sock, 0x02 | 0x80);
      W5100.writeSnDHAR(sock, mac);
      W5100.writeSnDIPR(sock, ipBuf);
      W5100.writeSnDPORT(sock, port);
      SPI.endTransaction();
      sendW5500IgmpReport(multicastIP);
      return true;
    }
  }
#endif
  return false;
}

bool EthernetInterface::startUDPListener(const IPAddress &group, uint16_t port) {
  for (auto &listener : udpListeners) {
    if (listener.port) continue;
    if (!bindW5500Multicast(listener.udp, group, port)) {
      listener.udp.stop();
      return false;
    }
    listener.group = group;
    listener.port = port;
    listener.lastIgmpRefreshMs = millis();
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
    for (uint8_t n = 0; n < 8 && listener.udp.parsePacket() > 0; ++n) {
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
      const IPAddress remoteIP = listener.udp.remoteIP();
      if (remoteIP != getIPAddress() && remoteIP != Ethernet.localIP())
        EXNetworkUdp::addPacket(true, remoteIP, listener.port, packetBuffer, length);
      gotPacket = true;
      break;
    }
    if (gotPacket) break;
  }

#if defined(ETHERNET_CS_PIN)
  const uint32_t now = millis();
  for (auto &listener : udpListeners) {
    if (!listener.port) continue;
    if (now - listener.lastIgmpRefreshMs >= 45000UL) {
      listener.lastIgmpRefreshMs = now;
      DIAG(F("IGMP Refresh %s:%d"), listener.group.toString().c_str(), listener.port);
      sendW5500IgmpReport(listener.group);
    }
  }
#endif
  return gotPacket;
}


#ifdef ARDUINO_ARCH_STM32

#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
extern "C" struct netif gnetif;
#endif

EthernetUDP udpMdns;
MDNS mdns(udpMdns);

bool EthernetInterface::connected=false;
static bool ethernetInitialized = false;
bool EthernetInterface::isUp() { 
  return connected;
}

bool EthernetInterface::setup() 
{
  connected=false;
  DIAG(F("Ethernet starting (with mDNS). Please be patient, especially if no cable is connected!"));

  if (!EXNetworkPreferences::getEthernetEnabled()) {
    DIAG(F(" Ethernet disabled in preferences "));
    return false;
  }

  byte mac[6];
  DCCTimer::getSimulatedMacAddress(mac);
  DIAG(F("Generated MAC Address: %02X:%02X:%02X:%02X:%02X:%02X"),
       mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

#ifdef ETHERNET_CS_PIN
  // Remap STM32 SPI peripheral pins when using an external SPI Ethernet controller (e.g., W5500)
#if defined(ETHERNET_MOSI_PIN) && defined(ETHERNET_MISO_PIN) && defined(ETHERNET_SCK_PIN)
  DIAG(F(" SPI Pins: CS = %d, SCK = %d, MISO = %d, MOSI = %d "),
         ETHERNET_CS_PIN, ETHERNET_SCK_PIN, ETHERNET_MISO_PIN, ETHERNET_MOSI_PIN);
  //DIAG(F("ETHERNET_MOSI_PIN:%d ETHERNET_MISO_PIN:%d ETHERNET_SCK_PIN:%d"), ETHERNET_MOSI_PIN, ETHERNET_MISO_PIN, ETHERNET_SCK_PIN);
  SPI.setMOSI(ETHERNET_MOSI_PIN);
  SPI.setMISO(ETHERNET_MISO_PIN);
  SPI.setSCLK(ETHERNET_SCK_PIN);
#endif
  SPI.begin();
#if defined(ETHERNET_RST_PIN) && ETHERNET_RST_PIN >= 0
  pinMode(ETHERNET_RST_PIN, OUTPUT);
  digitalWrite(ETHERNET_RST_PIN, LOW);
  delay(10);
  digitalWrite(ETHERNET_RST_PIN, HIGH);
  delay(50);
#endif
  Ethernet.init(ETHERNET_CS_PIN);
  SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
  W5100.writeMR(0x80);
  SPI.endTransaction();
  delay(50);
  DIAG(F("CS:%d"), ETHERNET_CS_PIN);
  Ethernet.init(ETHERNET_CS_PIN);
  ethernetInitialized = true;
  const unsigned long hwWaitStarted = millis();
  while (Ethernet.hardwareStatus() == EthernetNoHardware &&
         millis() - hwWaitStarted < 1000) {
    delay(50);
  }
  const unsigned long linkWaitStarted = millis();
  while (Ethernet.hardwareStatus() != EthernetNoHardware &&
         Ethernet.linkStatus() == LinkOFF &&
         millis() - linkWaitStarted < 5000) {
    delay(100);
  }
  if (Ethernet.hardwareStatus() != EthernetNoHardware &&
      Ethernet.linkStatus() == LinkOFF) {
    DIAG(F("Ethernet: no link, waiting for cable"));
    connected = false;
    return true;
  }
#endif

#ifdef IP_ADDRESS
  static IPAddress myIP(IP_ADDRESS);
  Ethernet.begin(mac,myIP);
#else
#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
  if (Ethernet.begin(mac, 10000) == 0) {
    DIAG(F("Ethernet: no DHCP at boot, waiting for link"));
    LCD(4, F("IP: No DHCP"));
    connected = false;
    ethernetInitialized = true;
    return true;
  }
#else
  if (Ethernet.begin(mac, 10000, 4000)==0) {
    delay(500);
  }
  if (Ethernet.localIP() == IPAddress(0, 0, 0, 0) && Ethernet.begin(mac, 10000, 4000)==0) {
#ifdef ETHERNET_CS_PIN
    if (Ethernet.hardwareStatus() == EthernetNoHardware) {
      DIAG(F("Ethernet hardware not found"));
    return false;
    }
#endif
    LCD(4,F("IP: No DHCP"));
    return true;
  }
#endif
#endif

#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
  // Native STM32 MAC (F429ZI/F439ZI): Accept all multicast frames.
  // STM32Ethernet registers multicast MAC hashes, but its
  // multicast hash-filter path is unreliable on this MAC.
  // This does not enable promiscuous unicast reception.
  ETH->MACFFR |= (1UL << 4);
#endif

#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
  // The link-state handler enables IGMP before multicast listeners are started.
  Ethernet.schedule();
  #endif

  LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
  connected=true;
  ethernetInitialized = true;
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

void EthernetInterface::teardown() {
  connected = false;
  if (ethernetInitialized) {
#if !defined(ETHERNET_CS_PIN)
    mdns.end();
#endif
    stopUDPListeners();
    stopUDPTx();
#if defined(ETHERNET_CS_PIN)
    SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
    W5100.writeMR(0x80);
    SPI.endTransaction();
    delay(10);
#endif
    ethernetInitialized = false;
  }
#if defined(ETHERNET_RST_PIN) && ETHERNET_RST_PIN >= 0
  pinMode(ETHERNET_RST_PIN, OUTPUT);
  digitalWrite(ETHERNET_RST_PIN, LOW);
  delay(10);
  digitalWrite(ETHERNET_RST_PIN, HIGH);
  delay(50);
#endif
}

void EthernetInterface::loop()
{
  static bool warnedAboutLink = false;
  static uint32_t linkOffCandidateSince = 0;
  static uint32_t linkOnCandidateSince = 0;
  const uint32_t now = millis();
  if (!connected) {
    if (!EXNetworkPreferences::getEthernetEnabled()) return;
#ifdef ETHERNET_CS_PIN
    if (Ethernet.hardwareStatus() != EthernetNoHardware &&
        Ethernet.linkStatus() == LinkON) {
      byte mac[6];
      DCCTimer::getSimulatedMacAddress(mac);
      softResetW5500();
#ifdef IP_ADDRESS
      static IPAddress myIP(IP_ADDRESS);
      Ethernet.begin(mac, myIP);
      connected = true;
#else
    static uint32_t lastDhcpRetryMs = 0;
    if (millis() - lastDhcpRetryMs >= 5000UL) {
      lastDhcpRetryMs = millis();
      if (Ethernet.begin(mac, 3000, 1000) != 0 && Ethernet.localIP() != IPAddress(0, 0, 0, 0)) {
       connected = true;
      }
    }
#endif
    }
#endif
#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
    Ethernet.schedule();
    if (Ethernet.linkStatus() == LinkON && Ethernet.localIP() != IPAddress(0, 0, 0, 0)) {
      ETH->MACFFR |= (1UL << 4);
      connected = true;
    }
#endif
    if (connected) {
      warnedAboutLink = false;
      linkOffCandidateSince = 0;
      linkOnCandidateSince = 0;
      LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
      DIAG(F("Ethernet link restored, IP %s"), Ethernet.localIP().toString().c_str());
      udpMdns.stop();
      EXNetwork::restartNetworkServices();
      setupMDNS();
    }
    return;
  }
      
    if (Ethernet.linkStatus() == LinkOFF){
#ifdef ETHERNET_CS_PIN
    if (Ethernet.hardwareStatus() == EthernetNoHardware) {
      softResetW5500();
      EXNetwork::restartNetworkServices();
      return;
    }
#endif
    // Only return early once warnedAboutLink is true
    if (warnedAboutLink) return;
    linkOnCandidateSince = 0;
    if (!warnedAboutLink) {
      if (linkOffCandidateSince == 0) linkOffCandidateSince = now;
      else if (now - linkOffCandidateSince >= 500UL) {
        DIAG(F("Ethernet link OFF"));
        warnedAboutLink = true;
      }
    }
        return;
    }
    linkOffCandidateSince = 0;
    
    // link status must be ok here 
    if (warnedAboutLink) {
    if (linkOnCandidateSince == 0) {
      linkOnCandidateSince = now;
      return;
    }
    if (now - linkOnCandidateSince < 1000UL) return;
      DIAG(F("Ethernet link RESTORED"));
      warnedAboutLink=false;
      linkOnCandidateSince = 0;
#ifdef ETHERNET_CS_PIN
      byte mac[6];
      DCCTimer::getSimulatedMacAddress(mac);
#ifdef IP_ADDRESS
      static IPAddress myIP(IP_ADDRESS);
      Ethernet.begin(mac, myIP);
#else
      EXNetworkUdp::clear();
      stopUDPTx();
      stopUDPListeners();
      udpMdns.stop();
      softResetW5500();
      if (Ethernet.begin(mac, 5000, 2000) == 0 || Ethernet.localIP() == IPAddress(0, 0, 0, 0)) {
        connected = false;
        return;
      }
#endif
#endif
    LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
    udpMdns.stop();
    EXNetwork::restartNetworkServices();
    setupMDNS();
  } 

  if (Ethernet.localIP() == IPAddress(0, 0, 0, 0)) {
    connected = false;
    return;
  } 
    
#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
  Ethernet.schedule();
  mdns.run();
  receiveUDPPacket();
  return;
#endif

    // Always do this because we don't want traffic to intefere with being found!
    mdns.run();
    
    switch (Ethernet.maintain()) {
    case DHCP_CHECK_RENEW_FAIL:
        DIAG(F("Ethernet Error: renewed fail"));
        return;
    case DHCP_CHECK_REBIND_FAIL:
        DIAG(F("Ethernet Error: rebind fail"));
        connected = false;
        return;
    default:
        break;
    }
#if defined(ETHERNET_CS_PIN)
    maintainW5500TcpSockets();
#endif
    receiveUDPPacket();
}

#elif defined(ARDUINO_ARCH_ESP32)
#if __has_include(<esp_mac.h>)
#include <esp_mac.h>
#else
#include <esp_system.h>
#endif
#if defined(HAS_ETHERNET_HW)
static bool getEthernetMacAddress(byte mac[6]) {
  const esp_err_t error = esp_read_mac(mac, ESP_MAC_ETH);
  if (error != ESP_OK) {
    DIAG(F("Ethernet: failed to obtain MAC address: %d"), error);
    return false;
  }
  mac[0] = (mac[0] & 0xFE) | 0x02;
  mac[5] ^= 0x01;
  return true;
}
#endif
// No default pins - define ETHERNET_PINS or individual SPI pins. see EthernetPins.h

EthernetUDP udpMdns;
MDNS mdns(udpMdns);

bool EthernetInterface::connected = false;
static bool ethernetLinkLost = false;
static bool ethernetLinkRestored = false;
bool EthernetInterface::isUp() {
  return connected;
}

bool EthernetInterface::setup()
{
  connected=false;
  ethernetLinkLost = false;
  ethernetLinkRestored = false;
#if !defined(HAS_ETHERNET_HW)
  DIAG(F("Ethernet: No hardware/pins compiled, using WiFi"));
  return false;
#else
  if (!EXNetworkPreferences::getEthernetEnabled()) {
    DIAG(F("Ethernet disabled in preferences"));
    return false;
  }
  DIAG(F("Ethernet (W5500) starting (with mDNS). Please be patient, especially if no cable is connected!"));
  DIAG(F("SPI Pins: CS = %d, SCK = %d, MISO = %d, MOSI = %d, RST = %d"), ETHERNET_CS_PIN,ETHERNET_SCK_PIN,ETHERNET_MISO_PIN,ETHERNET_MOSI_PIN,ETHERNET_RST_PIN);
  #if defined(ETHERNET_RST_PIN) && ETHERNET_RST_PIN >= 0
  // Some W5500 boards need their reset line pulsed before SPI comms will work.
  pinMode(ETHERNET_RST_PIN, OUTPUT);
  digitalWrite(ETHERNET_RST_PIN, LOW);
  delay(10);
  digitalWrite(ETHERNET_RST_PIN, HIGH);
  delay(50);
  #endif

  SPI.begin(ETHERNET_SCK_PIN, ETHERNET_MISO_PIN, ETHERNET_MOSI_PIN, ETHERNET_CS_PIN);
  Ethernet.init(ETHERNET_CS_PIN);

  Ethernet.linkStatus(); // init the hardware
  switch (Ethernet.hardwareStatus()) {
    case EthernetW5100:
      DIAG(F("Ethernet: W5100 found"));
      break;
    case EthernetW5200:
      DIAG(F("Ethernet: W5200 found"));
      break;
    case EthernetW5500:
      DIAG(F("Ethernet: W5500 found"));
      break;

    case EthernetNoHardware:
    default:
      DIAG(F("Ethernet: W5*00 not found, using WiFi"));
      return false;
  }

  const unsigned long linkWaitStarted = millis();
  auto linkStatus = Ethernet.linkStatus();
  while (linkStatus == LinkOFF && millis() - linkWaitStarted < 5000) {
    delay(100);
    linkStatus = Ethernet.linkStatus();
  }
  if (linkStatus == LinkOFF) {
    if (!EXNetworkPreferences::getEnabled()) {
      DIAG(F("Ethernet: no link and WiFi disabled; waiting for cable"));
      connected = false;
      return true;
    }
    DIAG(F("Ethernet: no link, falling back to WiFi"));
    return false;
  }

  DIAG(F("Ethernet: Link Found"));
  byte mac[6];
  if (!getEthernetMacAddress(mac)) return false;
  DIAG(F("Ethernet MAC Address: %02X:%02X:%02X:%02X:%02X:%02X"),
       mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  #ifdef IP_ADDRESS
    static IPAddress myIP(IP_ADDRESS);
    Ethernet.begin(mac,myIP);
    DIAG(F("Ethernet static IP configured: %s"), Ethernet.localIP().toString().c_str());
  #else
    const int dhcpResult = Ethernet.begin(mac);
    DIAG(F("Ethernet DHCP begin result %d"), dhcpResult);
    if (dhcpResult == 0) {
      if (Ethernet.hardwareStatus() == EthernetNoHardware) {
        DIAG(F("Ethernet: W5*00 not found, check wiring/pins"));
      }
      LCD(4,F("IP: No DHCP"));
      return false;
    }
  #endif

  if (Ethernet.linkStatus() == LinkOFF) {
    DIAG(F("Ethernet: no link, falling back to WiFi"));
    return false;
  }

  LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
  DIAG(F("Ethernet ready: IP %s, gateway %s, subnet %s, link %d"),
       Ethernet.localIP().toString().c_str(),
       Ethernet.gatewayIP().toString().c_str(),
       Ethernet.subnetMask().toString().c_str(), Ethernet.linkStatus());
  connected = true;
  return connected;
#endif // HAS_ETHERNET_HW
}

void EthernetInterface::setupMDNS() {
  mdns.begin(getIPAddress(), EXNetworkPreferences::getHostName());
}

bool EthernetInterface::takeLinkLost() {
  const bool lost = ethernetLinkLost;
  ethernetLinkLost = false;
  return lost;
}

bool EthernetInterface::takeLinkRestored() {
  const bool restored = ethernetLinkRestored;
  ethernetLinkRestored = false;
  return restored;
}

void EthernetInterface::restartMDNS() {
  udpMdns.stop();
  const int result = mdns.begin(getIPAddress(), EXNetworkPreferences::getHostName());
  DIAG(F("Ethernet mDNS restart result %d on %s"),
       result, getIPAddress().toString().c_str());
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

void EthernetInterface::teardown() {
  connected = false;
#if defined(HAS_ETHERNET_HW)
  mdns.end();
  #if defined(ETHERNET_RST_PIN) && ETHERNET_RST_PIN >= 0
    pinMode(ETHERNET_RST_PIN, OUTPUT);
    digitalWrite(ETHERNET_RST_PIN, LOW);
    delay(10);
    digitalWrite(ETHERNET_RST_PIN, HIGH);
    delay(50);
  #endif
    SPI.end();
#endif
}

void EthernetInterface::loop()
{
#if defined(HAS_ETHERNET_HW)
  if (!connected) {
    if (Ethernet.linkStatus() == LinkON) {
      byte mac[6];
      if (!getEthernetMacAddress(mac)) return;
#ifdef IP_ADDRESS
      static IPAddress myIP(IP_ADDRESS);
      Ethernet.begin(mac, myIP);
      connected = true;
#else
      if (Ethernet.begin(mac) != 0) {
        connected = true;
      }
#endif
      if (connected) {
        LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
        ethernetLinkRestored = true;
        DIAG(F("Ethernet link restored, IP %s"), Ethernet.localIP().toString().c_str());
      }
    }
    return;
  }

    static constexpr unsigned long LINK_DOWN_DEBOUNCE_MS = 500;
    static bool warnedAboutDisconnected = false;
    if (!connected) {
        if (!warnedAboutDisconnected) {
            DIAG(F("Ethernet link polling stopped: interface disconnected"));
            warnedAboutDisconnected = true;
        }
        return;
    }
    warnedAboutDisconnected = false;

    static bool warnedAboutLink = false;
    static bool confirmingLink = false;
    static bool confirmingLinkOff = false;
    static unsigned long lastLinkDiagnostic = 0;
    static unsigned long linkOnSince = 0;
    static unsigned long linkOffSince = 0;
    static unsigned long linkOffCandidateSince = 0;
    const auto linkStatus = Ethernet.linkStatus();
    const unsigned long now = millis();

    if (!warnedAboutLink) {
      if (linkStatus == LinkOFF) {
        if (!confirmingLinkOff) {
          confirmingLinkOff = true;
          linkOffCandidateSince = now;
        } else if (now - linkOffCandidateSince >= LINK_DOWN_DEBOUNCE_MS) {
          warnedAboutLink = true;
          confirmingLinkOff = false;
          confirmingLink = false;
          linkOffSince = linkOffCandidateSince;
          lastLinkDiagnostic = now;
          ethernetLinkLost = true;
          DIAG(F("Ethernet link OFF confirmed at %lu ms after %lu ms; IP %s, hardware %d"),
               now, now - linkOffSince, Ethernet.localIP().toString().c_str(),
               Ethernet.hardwareStatus());
        }
        return;
      }
      if (confirmingLinkOff) {
        DIAG(F("Ethernet transient link OFF ignored after %lu ms (status %d)"),
             now - linkOffCandidateSince, linkStatus);
        confirmingLinkOff = false;
      }
    }

    if (linkStatus == LinkOFF) {
      confirmingLink = false;
      if (now - lastLinkDiagnostic >= 10000) {
        DIAG(F("Ethernet link still OFF at %lu ms (status %d, hardware %d, IP %s)"),
             now, linkStatus, Ethernet.hardwareStatus(),
             Ethernet.localIP().toString().c_str());
        lastLinkDiagnostic = now;
      }
      return;
    }

    // link status must be ok here
    if (warnedAboutLink) {
      if (linkStatus == LinkON) {
        if (!confirmingLink) {
          confirmingLink = true;
          linkOnSince = now;
          DIAG(F("Ethernet link ON detected at %lu ms after %lu ms down; IP %s"),
               now, now - linkOffSince,
               Ethernet.localIP().toString().c_str());
        } else if (now - linkOnSince >= 1000) {
          DIAG(F("Ethernet link RESTORED at %lu ms; IP %s"),
               now, Ethernet.localIP().toString().c_str());
          warnedAboutLink = false;
          confirmingLink = false;
          if (Ethernet.localIP() == IPAddress(0, 0, 0, 0)) {
            byte mac[6];
            if (!getEthernetMacAddress(mac)) return;
#ifdef IP_ADDRESS
            static IPAddress myIP(IP_ADDRESS);
            Ethernet.begin(mac, myIP);
#else
            if (Ethernet.begin(mac, 5000, 2000) == 0 || Ethernet.localIP() == IPAddress(0, 0, 0, 0)) return;
#endif
            LCD(7, F(" IP: %s"), Ethernet.localIP().toString().c_str());
          }
          ethernetLinkRestored = true;
          DIAG(F("Ethernet recovery event queued"));
        }
      } else {
        confirmingLink = false;
        DIAG(F("Ethernet link status unknown (%d)"), linkStatus);
        return;
      }
      if (warnedAboutLink) return;
    }

    // Always do this because we don't want traffic to intefere with being found!
    mdns.run();

    const int dhcpResult = Ethernet.maintain();
    if (dhcpResult != 0) {
      DIAG(F("Ethernet DHCP maintain result %d at %lu ms; IP %s"),
           dhcpResult, millis(), Ethernet.localIP().toString().c_str());
    }
    switch (dhcpResult) {
    case DHCP_CHECK_RENEW_FAIL:
        DIAG(F("Ethernet Error: renewed fail"));
        return;
    case DHCP_CHECK_REBIND_FAIL:
        DIAG(F("Ethernet Error: rebind fail"));
        return;
    default:
        break;
    }
#if defined(ETHERNET_CS_PIN)
  maintainW5500TcpSockets();
#endif
    receiveUDPPacket();
#endif // HAS_ETHERNET_HW
}

#endif

#endif
