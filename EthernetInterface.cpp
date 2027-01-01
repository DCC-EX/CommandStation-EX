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
#define DHCP_CHECK_RENEW_OK     (2)
#define DHCP_CHECK_REBIND_FAIL  (3)
#define DHCP_CHECK_REBIND_OK    (4)

#include "EXNetwork.h"
#include "EthernetInterface.h"
#ifdef HAS_ETHERNET
#include <SPI.h>
#include "EXNetworkPreferences.h"
#include "DIAG.h"
#include "DCCTimer.h"
#include "EXmDNS.h"
#ifdef HAS_ETHERNET_HW
struct UdpListener {
  EthernetUDP udp;
  IPAddress group;
  uint16_t port = 0;
  uint32_t lastIgmpRefreshMs = 0;
};
static UdpListener udpListeners[2];
static EthernetUDP udpTx;

#if defined(ETHERNET_CS_PIN)
static uint8_t consecutiveTxFails = 0;
static bool resetW5500Hardware(unsigned long waitMs = 3000);
static bool fetchEthMac(byte m[6]);
static void restoreW5500NetworkConfig() {
  DIAG(F("Ethernet: restoring W5500 network config"));
  byte mac[6];
  if (!fetchEthMac(mac)) return;
  EthernetInterface::stopUDPListeners();
  EthernetInterface::stopUDPTx();
  IPAddress ip = Ethernet.localIP();
  IPAddress dns = Ethernet.dnsServerIP();
  IPAddress gw = Ethernet.gatewayIP();
  IPAddress sub = Ethernet.subnetMask();
  if (!resetW5500Hardware(3000)) {
    DIAG(F("Ethernet: W5500 hardware reset failed or no link"));
    EthernetInterface::connected = false;
    return;
  }
  if (ip != IPAddress(0, 0, 0, 0)) {
    Ethernet.begin(mac, ip, dns, gw, sub);
    DIAG(F("Ethernet: restored static/cached IP %s"), Ethernet.localIP().toString().c_str());
  } else if (Ethernet.begin(mac, 5000, 2000) == 0) { 
    DIAG(F("Ethernet: DHCP failed during W5500 restore"));
    EthernetInterface::connected = false;
    return;
  } else {
    DIAG(F("Ethernet: restored DHCP IP %s"), Ethernet.localIP().toString().c_str());
  }
  EXNetwork::restartNetworkServices();
  EthernetInterface::restartMDNS();
}
static bool recordTxResult(bool ok) {
  if (ok) {
    consecutiveTxFails = 0;
    return true;
  }
  if (++consecutiveTxFails >= 3) {
    DIAG(F("Ethernet: 3 consecutive UDP TX failures, triggering W5500 recovery"));
    consecutiveTxFails = 0;
    restoreW5500NetworkConfig();
  }
  return false;
}
#endif

bool EthernetInterface::startUDPTx() {
  return udpTx.begin(2562);
}

void EthernetInterface::stopUDPTx() {
  udpTx.stop();
}

bool EthernetInterface::transmitUDP(const IPAddress &ip, uint16_t port,
                                    const uint8_t *data, size_t len) {
  if (!udpTx.beginPacket(ip, port) || udpTx.write(data, len) != len) {
#if defined(ETHERNET_CS_PIN)
    return recordTxResult(false);
#else
    return false;
#endif
  }
#if defined(ETHERNET_CS_PIN)
  if (ip[0] >= 224 && ip[0] <= 239) {
    uint8_t txSocket = ((EthernetUDP_Exposed *)&udpTx)->getSocketIndex();
    if (txSocket >= MAX_SOCK_NUM) {
      return recordTxResult(false);
    }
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
        return recordTxResult(false);
      }
    }
    W5100.writeSnIR(txSocket, SnIR::SEND_OK);
    SPI.endTransaction();
    return recordTxResult(true);
  }
#endif
  const bool ok = udpTx.endPacket() != 0;
#if __has_include("STM32Ethernet.h") && !defined(ETHERNET_CS_PIN)
  Ethernet.schedule();
#endif
#if defined(ETHERNET_CS_PIN)
  return recordTxResult(ok);
#else
  return ok;
#endif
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
static const char *w5500SockStateName(uint8_t sr) {
  switch (sr) {
    case SnSR::SYNRECV:     return "SYNRECV";
    case SnSR::ESTABLISHED: return "ESTABLISHED";
    case SnSR::FIN_WAIT:    return "FIN_WAIT";
    case SnSR::CLOSING:     return "CLOSING";
    case SnSR::TIME_WAIT:   return "TIME_WAIT";
    case SnSR::CLOSE_WAIT:  return "CLOSE_WAIT";
    case SnSR::LAST_ACK:    return "LAST_ACK";
    default:                return "UNKNOWN";
  }
}

static void maintainW5500TcpSockets() {
  static uint32_t halfClosedSince[MAX_SOCK_NUM] = {0};
  static uint32_t httpActiveSince[MAX_SOCK_NUM] = {0};
  static uint32_t noListenerSince = 0;
  const uint32_t now = millis();
  uint8_t port80Listeners = 0;
  uint8_t closedCount = 0;
  uint8_t closedReason[MAX_SOCK_NUM] = {0}; // 1 = stalled HTTP, 2 = half-closed
  uint8_t closedState[MAX_SOCK_NUM] = {0};

  SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
  for (uint8_t s = 0; s < MAX_SOCK_NUM; s++) {
    uint8_t sr = W5100.readSnSR(s);
    uint16_t sport = W5100.readSnPORT(s);
    if (sr == SnSR::LISTEN && sport == 80) port80Listeners++;
    if (sr == SnSR::CLOSED) {
      closedCount++;
      halfClosedSince[s] = httpActiveSince[s] = 0;
    } else if (sport == 80 && (sr == SnSR::ESTABLISHED || sr == SnSR::SYNRECV)) {
      halfClosedSince[s] = 0;
      if (W5100.readSnRX_RSR(s) > 0) httpActiveSince[s] = now;
      else if (httpActiveSince[s] == 0) httpActiveSince[s] = now;
      else if (now - httpActiveSince[s] >= 5000UL) {
        closedReason[s] = 1;
        closedState[s] = sr;
        W5100.execCmdSn(s, Sock_CLOSE);
        httpActiveSince[s] = 0;
        closedCount++;
      }
    } else if (sr == SnSR::CLOSE_WAIT || sr == SnSR::FIN_WAIT ||
               sr == SnSR::CLOSING || sr == SnSR::TIME_WAIT ||
               sr == SnSR::LAST_ACK) {
      httpActiveSince[s] = 0;
      if (halfClosedSince[s] == 0) halfClosedSince[s] = now;
      else if (now - halfClosedSince[s] >= 2000UL) {
        closedReason[s] = 2;
        closedState[s] = sr;
        W5100.execCmdSn(s, Sock_CLOSE);
        halfClosedSince[s] = 0;
        closedCount++;
      }
    } else {
      halfClosedSince[s] = httpActiveSince[s] = 0;
    }
  }
  SPI.endTransaction();

  for (uint8_t s = 0; s < MAX_SOCK_NUM; s++) {
    if (closedReason[s] == 1) {
      DIAG(F("Ethernet: closing stalled HTTP socket %d (state %s / 0x%02X)"),
           s, w5500SockStateName(closedState[s]), closedState[s]);
    } else if (closedReason[s] == 2) {
      DIAG(F("Ethernet: closing half-closed socket %d (state %s / 0x%02X)"),
           s, w5500SockStateName(closedState[s]), closedState[s]);
    }
  }

  if (port80Listeners == 0) {
    if (noListenerSince == 0) noListenerSince = now;
    else if (now - noListenerSince >= 3000UL && closedCount > 0) {
      DIAG(F("Ethernet: no port 80 listener for 3000ms, flagging server restart"));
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

static bool resetW5500Hardware(unsigned long waitMs) {
#if defined(ETHERNET_RST_PIN) && ETHERNET_RST_PIN >= 0
  pinMode(ETHERNET_RST_PIN, OUTPUT);
  digitalWrite(ETHERNET_RST_PIN, LOW);
  delay(10);
  digitalWrite(ETHERNET_RST_PIN, HIGH);
  delay(50);
#endif
  Ethernet.init(ETHERNET_CS_PIN);
  EthernetInterface::serversNeedRestartFlag = true;
  unsigned long t0 = millis();
  while (Ethernet.hardwareStatus() == EthernetNoHardware && millis() - t0 < 1000) delay(10);
  while (Ethernet.linkStatus() == LinkOFF && millis() - t0 < waitMs) delay(10);
  return Ethernet.linkStatus() == LinkON;
}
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
#endif // HAS_ETHERNET_HW

#if defined(ETHERNET_CS_PIN)
#ifdef ARDUINO_ARCH_ESP32
#include <esp_mac.h>
#endif
static bool fetchEthMac(byte m[6]) {
#ifdef ARDUINO_ARCH_ESP32
  if (esp_read_mac(m, ESP_MAC_ETH) != ESP_OK) {
    DIAG(F("Ethernet: failed to obtain MAC address"));
    return false;
  }
  m[0] = (m[0] & 0xFE) | 0x02; m[5] ^= 0x01;
  return true;
#else
  DCCTimer::getSimulatedMacAddress(m);
  return true;
#endif
}

static EthernetUDP udpMdns;
static MDNS mdns(udpMdns);
bool EthernetInterface::connected = false;
static bool ethernetLinkLost = false, ethernetLinkRestored = false;

bool EthernetInterface::isUp() {
  return connected;
  }

IPAddress EthernetInterface::getIPAddress() {
  return connected ? Ethernet.localIP() : IPAddress(0,0,0,0);
  }

bool EthernetInterface::takeLinkLost() {
  bool v = ethernetLinkLost;
  ethernetLinkLost = false;
  return v;
  }

bool EthernetInterface::takeLinkRestored() {
  bool v = ethernetLinkRestored;
  ethernetLinkRestored = false;
  return v;
  }

void EthernetInterface::setupMDNS() {
  mdns.begin(getIPAddress(), EXNetworkPreferences::getHostName());
  }

void EthernetInterface::restartMDNS() {
  udpMdns.stop();
  const int result = mdns.begin(getIPAddress(), EXNetworkPreferences::getHostName());
  DIAG(F("Ethernet mDNS restart result %d on %s"),
       result, getIPAddress().toString().c_str());
  }

void EthernetInterface::addService(const char *n, const char *p, uint16_t port) {
  if (!mdns.addServiceRecord(n, port, strcmp(p, "udp") == 0 ? MDNSServiceUDP : MDNSServiceTCP)) {
    DIAG(F("addService failed %s %s %d"), n, p, port);
  }
}

void EthernetInterface::addServiceTxt(const char *n, const char *p, const char *k, const char *val) {
  if (!mdns.addTextRecord(n, strcmp(p, "udp") == 0 ? MDNSServiceUDP : MDNSServiceTCP, k, val)) {
    DIAG(F("addServiceTxt failed %s=%s"), k, val);
  }
}

void EthernetInterface::teardown() {
  connected = false;
  mdns.end(); stopUDPListeners(); stopUDPTx();
  resetW5500Hardware(0);
  SPI.end();
}

bool EthernetInterface::setup() {
  connected = ethernetLinkLost = ethernetLinkRestored = false;
  DIAG(F("Ethernet (W5500) starting (with mDNS). Please be patient, especially if no cable is connected!"));
  if (!EXNetworkPreferences::getEthernetEnabled()) {
    DIAG(F("Ethernet disabled in preferences"));
    return false;
  }
  DIAG(F("SPI Pins: CS = %d, SCK = %d, MISO = %d, MOSI = %d, RST = %d"),
       ETHERNET_CS_PIN, ETHERNET_SCK_PIN, ETHERNET_MISO_PIN, ETHERNET_MOSI_PIN, ETHERNET_RST_PIN);
#if defined(ARDUINO_ARCH_STM32)
  SPI.setMOSI(ETHERNET_MOSI_PIN);
  SPI.setMISO(ETHERNET_MISO_PIN);
  SPI.setSCLK(ETHERNET_SCK_PIN);
  SPI.begin();
#else
  SPI.begin(ETHERNET_SCK_PIN, ETHERNET_MISO_PIN, ETHERNET_MOSI_PIN, ETHERNET_CS_PIN);
#endif
  if (!resetW5500Hardware(3000) && Ethernet.hardwareStatus() == EthernetNoHardware) {
    DIAG(F("Ethernet: W5*00 not found, check wiring/pins"));
    return false;
  }

  if (Ethernet.linkStatus() == LinkOFF) {
    DIAG(F("Ethernet: no link, waiting for cable"));
    connected = false;
    return !EXNetworkPreferences::getEnabled();
  }
  DIAG(F("Ethernet: Link Found"));
  byte mac[6];
  if (!fetchEthMac(mac)) return false;
  DIAG(F("Ethernet MAC Address: %02X:%02X:%02X:%02X:%02X:%02X"),
       mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
#ifdef IP_ADDRESS
  static IPAddress myIP(IP_ADDRESS);
  Ethernet.begin(mac, myIP);
  DIAG(F("Ethernet static IP configured: %s"), Ethernet.localIP().toString().c_str());
#else
  const int dhcpResult = Ethernet.begin(mac, 5000, 2000);
  if (dhcpResult == 0 || Ethernet.localIP() == IPAddress(0,0,0,0)) {
    DIAG(F("Ethernet: DHCP failed (%s)"), dhcpResult == 0 ? "timeout/no lease" : "zero IP");
    LCD(4, F("IP: No DHCP"));
    return false;
  }
  DIAG(F("Ethernet: DHCP lease acquired (%s)"), Ethernet.localIP().toString().c_str());
#endif
  LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
  DIAG(F("Ethernet ready: IP %s, gateway %s, subnet %s, link %d"),
       Ethernet.localIP().toString().c_str(),
       Ethernet.gatewayIP().toString().c_str(),
       Ethernet.subnetMask().toString().c_str(), Ethernet.linkStatus());
  return (connected = true);
}

void EthernetInterface::loop() {
  static bool linkLostWarned = false;
  static uint32_t downSince = 0, upSince = 0;
  uint32_t t = millis();
  if (!connected) {
    if (EXNetworkPreferences::getEthernetEnabled() && Ethernet.linkStatus() == LinkON && resetW5500Hardware(3000)) {
      byte mac[6]; if (!fetchEthMac(mac)) return;
#ifdef IP_ADDRESS
      static IPAddress myIP(IP_ADDRESS); Ethernet.begin(mac, myIP);
#else
      if (Ethernet.begin(mac, 5000, 2000) == 0 || Ethernet.localIP() == IPAddress(0,0,0,0)) return;
#endif
      connected = ethernetLinkRestored = true;
      linkLostWarned = false;
      downSince = upSince = 0;
      LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
      DIAG(F("Ethernet link restored, IP %s"), Ethernet.localIP().toString().c_str());
    }
    return;
  }
  if (Ethernet.hardwareStatus() == EthernetNoHardware) {
    restoreW5500NetworkConfig();
    return;
  }
  if (Ethernet.linkStatus() == LinkOFF) {
    upSince = 0;
    if (!linkLostWarned) {
      if (!downSince) downSince = t;
  } else {
    if (t - downSince >= 500) {
      linkLostWarned = ethernetLinkLost = true;
      DIAG(F("Ethernet link OFF"));
    } 
    }
    return;
  }
  downSince = 0;
  if (linkLostWarned) {
    if (!upSince) {
      upSince = t; return;
    }
    if (t - upSince < 1000) return;
    linkLostWarned = false;
    upSince = 0;
    if (Ethernet.localIP() == IPAddress(0,0,0,0)) {
      byte mac[6];
      if (!fetchEthMac(mac) || !resetW5500Hardware(3000) || Ethernet.begin(mac, 5000, 2000) == 0) {
        connected = false; return;
      }
    }
    ethernetLinkRestored = true;
    restartMDNS();
    DIAG(F("Ethernet link RESTORED"));
  }

  mdns.run();
  const int dhcpResult = Ethernet.maintain();
  switch (dhcpResult) {
    case DHCP_CHECK_RENEW_FAIL:
      DIAG(F("Ethernet DHCP: renew failed at %lu ms; IP %s"), millis(), Ethernet.localIP().toString().c_str());
      return;
    case DHCP_CHECK_RENEW_OK:
      DIAG(F("Ethernet DHCP: lease renewed at %lu ms; IP %s"), millis(), Ethernet.localIP().toString().c_str());
      break;
    case DHCP_CHECK_REBIND_FAIL:
      DIAG(F("Ethernet DHCP: rebind failed at %lu ms; IP %s"), millis(), Ethernet.localIP().toString().c_str());
      connected = false;
      return;
    case DHCP_CHECK_REBIND_OK:
      DIAG(F("Ethernet DHCP: rebind succeeded at %lu ms; IP %s"), millis(), Ethernet.localIP().toString().c_str());
      break;
  }
  maintainW5500TcpSockets();
  receiveUDPPacket();
}

#elif defined(ARDUINO_ARCH_STM32)

static EthernetUDP udpMdns;
static MDNS mdns(udpMdns);
bool EthernetInterface::connected = false;

bool EthernetInterface::isUp() {
  return connected;
  }

IPAddress EthernetInterface::getIPAddress() {
  return connected ? Ethernet.localIP() : IPAddress(0,0,0,0);
  }

void EthernetInterface::setupMDNS() {
  mdns.begin(getIPAddress(), EXNetworkPreferences::getHostName());
  }

void EthernetInterface::addService(const char *n, const char *p, uint16_t port) {
  mdns.addServiceRecord(n, port, strcmp(p, "udp") == 0 ? MDNSServiceUDP : MDNSServiceTCP);
  }

void EthernetInterface::addServiceTxt(const char *n, const char *p, const char *k, const char *val) {
  mdns.addTextRecord(n, strcmp(p, "udp") == 0 ? MDNSServiceUDP : MDNSServiceTCP, k, val);
  }

void EthernetInterface::teardown() {
  connected = false;
  mdns.end();
  stopUDPListeners();
  stopUDPTx();
  }

bool EthernetInterface::setup() {
  if (!EXNetworkPreferences::getEthernetEnabled()) return false;
  byte addr[6];
  DCCTimer::getSimulatedMacAddress(addr);
  if (Ethernet.begin(addr, 10000) == 0) return true;
  ETH->MACFFR |= (1UL << 4);
  Ethernet.schedule();
  LCD(7, F("IP: %s"), Ethernet.localIP().toString().c_str());
  return (connected = true);
  }

void EthernetInterface::loop()  {
  static bool downWarn = false;
  static uint32_t tOff = 0, tOn = 0; uint32_t ms = millis();
  if (!connected) {
    Ethernet.schedule();
    if (Ethernet.linkStatus() == LinkON && Ethernet.localIP() != IPAddress(0,0,0,0)) {
      ETH->MACFFR |= (1UL << 4);
      connected = true;
      setupMDNS();
      EXNetwork::restartNetworkServices();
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
  Ethernet.schedule();
  mdns.run();
  receiveUDPPacket();
  }

#else
bool EthernetInterface::connected = false;
bool EthernetInterface::isUp() {
  return false;
  }
IPAddress EthernetInterface::getIPAddress() {
  return IPAddress(0,0,0,0);
  }
void EthernetInterface::setupMDNS() {}
void EthernetInterface::restartMDNS() {}
void EthernetInterface::addService(const char *, const char *, uint16_t) {}
void EthernetInterface::addServiceTxt(const char *, const char *, const char *, const char *) {}
bool EthernetInterface::takeLinkLost() {
  return false;
  }
bool EthernetInterface::takeLinkRestored() {
  return false;
  }
void EthernetInterface::teardown() {}
bool EthernetInterface::setup() {
  DIAG(F("Ethernet: No hardware/pins compiled, using WiFi"));
  return false;
  }
void EthernetInterface::loop() {}
bool EthernetInterface::startUDPListener(const IPAddress &, uint16_t) { return false; }
void EthernetInterface::stopUDPListeners() {}
bool EthernetInterface::startUDPTx() { return false; }
void EthernetInterface::stopUDPTx() {}
bool EthernetInterface::transmitUDP(const IPAddress &, uint16_t, const uint8_t *, size_t) { return false; }
bool EthernetInterface::receiveUDPPacket() { return false; }

#endif // ETHERNET_CS_PIN / ARDUINO_ARCH_STM32
#endif // HAS_ETHERNET
