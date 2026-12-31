/*
    © 2023 Thierry Paris / Locoduino
    © 2023,2024 Harald Barth
    © 2026 Ulrich Gerlach
    Patched for Z21 LAN Protocol V1.13 / WLANMAUS newGen compatibility
    All rights reserved.

    This file is part of CommandStation-EX-Labox

    This is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    It is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with CommandStation.  If not, see <https://www.gnu.org/licenses/>.
*/
#include <Arduino.h>
#include <vector>
#include <cstring>
#include "defines.h"

#if defined(ARDUINO_ARCH_ESP32)

#include "Z21Throttle.h"
#include "DCC.h"
#include "WifiESP32.h"
#include "DCCWaveform.h"
#include "StringFormatter.h"
#include "Turnouts.h"
#include "Sensors.h"
#include "DIAG.h"
#include "GITHUB_SHA.h"
#include "version.h"
#include "EXRAIL2.h"
#include "TrackManager.h"
#include "DCCTimer.h"
#include "LocoSlot.h"
#include "CommandDistributor.h"

static std::vector<NetworkClientUDP> clientsUDP; // a list to hold all UDP clients

bool Z21Throttle::DIAGBASE = false;
bool Z21Throttle::DIAGRWCV = false;
bool Z21Throttle::DIAGBROADCAST = false;
bool Z21Throttle::DIAGDATA = false;
bool Z21Throttle::DIAGVERBOSE = false;

#define DIAG_Z21	 		if (Z21Throttle::DIAGBASE) DIAG
#define DIAG_Z21RWCV		if (Z21Throttle::DIAGRWCV) DIAG
#define DIAG_Z21BROADCAST	if (Z21Throttle::DIAGBROADCAST) DIAG
#define DIAG_Z21DATA		if (Z21Throttle::DIAGDATA) DIAG
#define DIAG_Z21VERBOSE	 	if (Z21Throttle::DIAGVERBOSE) DIAG

#define LOOPLOCOS(CAB)  for (int loco=0;loco<MAX_MY_LOCO;loco++)
#define LOOPTHROTTLES  Z21Throttle *pLoopThrottle = Z21Throttle::getFirstThrottle(); for (; pLoopThrottle != NULL; pLoopThrottle = pLoopThrottle->getNextThrottle())
#define LOOPCLIENTS  for (int clientId = 0; clientId < clientsUDP.size(); clientId++)

#define TURNOUT_FAR_TO_ADDRESS(inMSB, inLSB) ((inMSB << 8) + inLSB + 1)
#define TURNOUT_ADDRESS_TO_FARMSB(addr) ((byte)((addr-1) >> 8))
#define TURNOUT_ADDRESS_TO_FARLSB(addr) ((byte)((addr-1) & 0xFF))

Z21Throttle *Z21Throttle::firstThrottle = NULL;
byte Z21Throttle::commBuffer[100];
byte Z21Throttle::replyBuffer[24];

Z21Throttle* Z21Throttle::readWriteThrottle = NULL;
int Z21Throttle::cvAddress = -1;
int Z21Throttle::cvValue = -1;
WiFiUDP NetworkClientUDP::client;
static bool z21Started = false;
static bool emergencyStopActive = false;

bool Z21Throttle::begin() {
  if (z21Started) return true;
  if (!NetworkClientUDP::client.begin(Z21_UDPPORT)) {
    DIAG(F("[Z21] UDP port %d failed"), Z21_UDPPORT);
    return false;
  }
  z21Started = true;
  DIAG(F("[Z21] UDP port %d active"), Z21_UDPPORT);
  return true;
}
/*
  void Z21Throttle::broadcastLoco(int16_t cab) {
  for (Z21Throttle *t=firstThrottle; t; t=t->nextThrottle)
    if (t->clientid >= 0 && clientsUDP[t->clientid].ok() && t->isBroadcastFlag())
      t->notifyLocoInfo((cab >> 8) & 0x3F, cab & 0xFF);
  }  */

void Z21Throttle::broadcastLoco(int16_t cab) {
  for (Z21Throttle *t = firstThrottle; t; t = t->nextThrottle) {
    if (t->clientid >= 0 && clientsUDP[t->clientid].ok()) {
      if ((t->broadcastFlags & BROADCAST_BASE_LOCOINFO) ||
          ((t->broadcastFlags & BROADCAST_BASE) && t->isCabInUse(cab))) {
        t->notifyLocoInfo((cab >> 8) & 0x3F, cab & 0xFF);
      }
    }
  }
}

void Z21Throttle::broadcastSensor(int16_t id, bool value) {
  for (Z21Throttle *t = firstThrottle; t; t = t->nextThrottle)
    if (t->clientid >= 0 && clientsUDP[t->clientid].ok() && (t->broadcastFlags & BROADCAST_LOCONET_DETECTOR))
      t->notifySensor(id, value);
}

void Z21Throttle::broadcastTurnout(int16_t id, bool isClosed) {
  if (id <= 0) return;
  for (Z21Throttle *t = firstThrottle; t; t = t->nextThrottle)
    if (t->clientid >= 0 && clientsUDP[t->clientid].ok() && (t->broadcastFlags & BROADCAST_BASE))
      t->notifyTurnoutInfo((id - 1) >> 8, (id - 1) & 0xFF, isClosed);
}

void Z21Throttle::broadcastPower() {
  bool powerIsOn = (TrackManager::getMainPower() == POWERMODE::ON);
  for (Z21Throttle *t = firstThrottle; t; t = t->nextThrottle) {
    if (t->clientid >= 0 && clientsUDP[t->clientid].ok()) {
      t->notifyTrPw(powerIsOn ? 1 : 0); // 0x61 0x01 (Dauerlicht) oder 0x61 0x00 (Blinken)
      if (emergencyStopActive && powerIsOn) {
        t->notifyStopped();             // 0x81 0x00 (Nothalt aktiv)
      }
      t->notifyXStatusChanged();        // 0x62 0x22 <State> (Z21 App Balken & STOP!)
      t->notifyStatus();                // 0x84 SystemState für Z21 App
    }
  }
}

void Z21Throttle::broadcastFastClock(int16_t timeMinutes, int8_t rate) {
  for (Z21Throttle *t = firstThrottle; t; t = t->nextThrottle)
    if (t->clientid >= 0 && clientsUDP[t->clientid].ok() && (t->broadcastFlags & BROADCAST_FASTCLOCK))
      t->notifyFastClockData(timeMinutes, rate);
}

void Z21Throttle::loop() {
  if (!z21Started) return;
  // One complete UDP datagram at a time. Do not concatenate datagrams.
  int len = NetworkClientUDP::client.parsePacket();
  if (len <= 0) return;
  if (len > 512) {
    while (NetworkClientUDP::client.available()) NetworkClientUDP::client.read();
    return;
  }
  byte data[512];
  int received = NetworkClientUDP::client.read(data, sizeof(data));
  if (received < 4) return;

  IPAddress ip = NetworkClientUDP::client.remoteIP();
  uint16_t port = NetworkClientUDP::client.remotePort();
  int id = -1;

  for (size_t i = 0; i < clientsUDP.size(); ++i)
    if (clientsUDP[i].inUse && clientsUDP[i].remoteIP == ip && clientsUDP[i].remotePort == port) {
      id = (int)i;
      break;
    }

  if (id < 0) {
    for (size_t i = 0; i < clientsUDP.size(); ++i)
      if (!clientsUDP[i].inUse) {
        id = (int)i;
        break;
      }
    if (id < 0) {
      if (clientsUDP.size() >= 12) return;
      clientsUDP.emplace_back();
      id = (int)clientsUDP.size() - 1;
    }
    clientsUDP[id].remoteIP = ip;
    clientsUDP[id].remotePort = port;
    clientsUDP[id].inUse = true;
    clientsUDP[id].connected = true;
    // Never switch track power on just because a client connects.
    Z21Throttle *t = getOrAddThrottle(id);
    if (t) {
      t->notifyTrPw(TrackManager::getMainPower() == POWERMODE::ON ? 1 : 0);
      t->notifyXStatusChanged();
      t->notifyStatus();
    }
  }

  clientsUDP[id].connected = true;
  Z21Throttle *t = getOrAddThrottle(id);
  if (!t) return;
  t->lastHeartBeatDate = millis();
  t->parse(data, received);
  /*
    for (Z21Throttle *it=firstThrottle; it; it=it->nextThrottle)
      if (it->clientid>=0 && millis()-it->lastHeartBeatDate > Z21_TIMEOUT)
        clientsUDP[it->clientid].connected=false;
    } */

  // Abgelaufene Clients bereinigen (Kap. 1.1: 1 Minute Timeout)
  for (Z21Throttle *it = firstThrottle; it != NULL; ) {
    Z21Throttle *next = it->nextThrottle;
    if (it->clientid >= 0 && millis() - it->lastHeartBeatDate > Z21_TIMEOUT) {
      int cid = it->clientid;
      clientsUDP[cid].connected = false;
      clientsUDP[cid].inUse = false;
      delete it;
    }
    it = next;
  }
}

/** Print the list of assigned locomotives. */
void Z21Throttle::printLocomotives(bool addTab) {
  if (!Z21Throttle::DIAGBASE) return;
  DIAG(F("[Z21]       Locomotives ------------------"));
  for (int loco = 0; loco < MAX_MY_LOCO; loco++)
    if (this->cabs[loco] != 0)
      DIAG(F("[Z21] %s         %d : cab %d on throttle %d"), addTab ? "   " : "", loco, this->cabs[loco], this->clientid);
}

/** Print the list of UDP clients. */
void printClientsUDP() {
  if (!Z21Throttle::DIAGBASE) return;

  DIAG(F("[Z21]       UDP Clients ------------------"));
  for (size_t clientId = 0; clientId < clientsUDP.size(); clientId++)
    if (clientsUDP[clientId].ok())
      DIAG(F("[Z21]          %d %s: %s:%d"), clientId, clientsUDP[clientId].connected ? "Connected" : "Not connected", clientsUDP[clientId].remoteIP.toString().c_str(), clientsUDP[clientId].remotePort);
    else
      DIAG(F("[Z21]          %d unused"), clientId);
}

/** Print the list of throttles. */
void Z21Throttle::printThrottles(bool inPrintLocomotives) {
  if (!Z21Throttle::DIAGBASE)	return;
  DIAG(F("[Z21]       Throttles ---------------"));
  for (Z21Throttle* wt = firstThrottle; wt != NULL; wt = wt->nextThrottle) {
    if (wt->clientid == -1)
      DIAG(F("[Z21]          unused"));
    else {
      DIAG(F("[Z21]          %d : %d.%d.%d.%d:%d"), wt->clientid,
           clientsUDP[wt->clientid].remoteIP[0],
           clientsUDP[wt->clientid].remoteIP[1],
           clientsUDP[wt->clientid].remoteIP[2],
           clientsUDP[wt->clientid].remoteIP[3],
           clientsUDP[wt->clientid].remotePort);
      if (inPrintLocomotives) wt->printLocomotives(true);
    }
  }
}

Z21Throttle* Z21Throttle::getOrAddThrottle(int clientId) {
  for (Z21Throttle* wt = firstThrottle; wt != NULL; wt = wt->nextThrottle) {
    if (wt->clientid == clientId) return wt;
  }
  Z21Throttle *p = new Z21Throttle(clientId);
  printThrottles(false);
  return p;
}

void Z21Throttle::forget(byte clientId) {
  if (clientId < clientsUDP.size()) {
    clientsUDP[clientId].inUse = false;
    clientsUDP[clientId].connected = false;
  }
  for (Z21Throttle* wt = firstThrottle; wt != NULL ; wt = wt->nextThrottle) {
    if (wt->clientid == clientId) {
      delete wt;
      break;
    }
  }
}

bool Z21Throttle::isThrottleInUse(int cab) {
  for (Z21Throttle* wt = firstThrottle; wt != NULL ; wt = wt->nextThrottle)
    if (wt->isCabInUse(cab)) return true;
  return false;
}

// One instance of Z21Throttle per connected client, so we know what the locos are
Z21Throttle::Z21Throttle(int inClientId) {
  this->clientid = inClientId;
  DIAG_Z21(F("[Z21] new Throttle for client UDP %d"), this->clientid);
  this->nextThrottle = firstThrottle;
  firstThrottle = this;
  this->turnoutListHash = -1;  // make sure turnout list is sent once
  this->exRailSent = false;
  this->lastHeartBeatDate = millis();
  // Because if the LaBox restarts but not the Z21 app, the Z21 app will not resend the LAN_SET_BROADCASTFLAGS, we need to set the default value of broadcast flags to be able to broadcast loco and turnout infos to the app.
  this->broadcastFlags = BROADCAST_BASE; // by default, basic broadcast flag is on
  for (int loco = 0; loco < MAX_MY_LOCO; loco++)
    this->cabs[loco] = 0;
}

Z21Throttle::~Z21Throttle() {
  DIAG_Z21(F("[Z21] Deleting Throttle client UDP %d"), this->clientid);
  if (readWriteThrottle == this) readWriteThrottle = NULL;
  if (firstThrottle == this) {
    firstThrottle = this->nextThrottle;
    return;
  }

  for (Z21Throttle* wt = firstThrottle; wt != NULL ; wt = wt->nextThrottle) {
    if (wt->nextThrottle == this) {
      wt->nextThrottle = this->nextThrottle;
      return;
    }
  }
}

void Z21Throttle::write(byte* inpData, int inLengthData) {
  if (this->clientid < 0 || (size_t)this->clientid >= clientsUDP.size() || !clientsUDP[this->clientid].ok())
    return;

  //	if (this->dontReply)
  //		return;

  int errorCode = NetworkClientUDP::client.beginPacket(clientsUDP[this->clientid].remoteIP, clientsUDP[this->clientid].remotePort);
  if (errorCode != 1) {
    DIAG_Z21(F("[Z21] %d: UDP beginPacket failed (%d)"), this->clientid, errorCode);
    return;
  }
  size_t size = NetworkClientUDP::client.write(inpData, inLengthData);
  errorCode = NetworkClientUDP::client.endPacket();
  if (errorCode != 1) {
    DIAG_Z21(F("[Z21] %d: UDP endPacket failed (%d)"), this->clientid, errorCode);
    return;
  }

  DIAG_Z21DATA(F("[Z21] %d: %s SENT 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x"), this->clientid,
               size == 0 ? "BINARY NOT" : "",
               (inLengthData > 0) ? inpData[0] : 0,
               (inLengthData > 1) ? inpData[1] : 0,
               (inLengthData > 2) ? inpData[2] : 0,
               (inLengthData > 3) ? inpData[3] : 0,
               (inLengthData > 4) ? inpData[4] : 0,
               (inLengthData > 5) ? inpData[5] : 0,
               (inLengthData > 6) ? inpData[6] : 0,
               (inLengthData > 7) ? inpData[7] : 0,
               (inLengthData > 8) ? inpData[8] : 0,
               (inLengthData > 9) ? inpData[9] : 0);
}

// sizes : [       2        ][       2        ][inLengthData]
// bytes : [length1, length2][Header1, Header2][Data........]
bool Z21Throttle::notify(unsigned int inHeader, byte* inpData, unsigned int inLengthData, bool inXorInData) {
  int realLength = (inLengthData + 4 + (inXorInData == false ? 1 : 0));

  Z21Throttle::commBuffer[0] = realLength % 256;
  Z21Throttle::commBuffer[1] = realLength / 256;
  Z21Throttle::commBuffer[2] = inHeader % 256;
  Z21Throttle::commBuffer[3] = inHeader / 256;
  if (inLengthData > 0 && inpData != NULL)
    memcpy(Z21Throttle::commBuffer + 4, inpData, inLengthData);

  if (!inXorInData) {    // if xor byte not included in data, compute and write it !
    byte xxor = 0;
    for (unsigned int i = 0; i < inLengthData; i++) xxor ^= inpData[i];
    Z21Throttle::commBuffer[inLengthData + 4] = xxor;
  }
  write(Z21Throttle::commBuffer, realLength);
  return true;
}

// sizes : [       2        ][       2        ][   1   ][inLengthData]
// bytes : [length1, length2][Header1, Header2][XHeader][Data........]
bool Z21Throttle::notify(unsigned int inHeader, unsigned int inXHeader, byte* inpData, unsigned int inLengthData, bool inXorInData) {
  int realLength = (inLengthData + 5 + (inXorInData == false ? 1 : 0));
  Z21Throttle::commBuffer[0] = realLength % 256;
  Z21Throttle::commBuffer[1] = realLength / 256;
  Z21Throttle::commBuffer[2] = inHeader % 256;
  Z21Throttle::commBuffer[3] = inHeader / 256;
  Z21Throttle::commBuffer[4] = inXHeader;
  if (inLengthData > 0 && inpData != NULL)
    memcpy(Z21Throttle::commBuffer + 5, inpData, inLengthData);

  if (!inXorInData) {    // if xor byte not included in data, compute and write it !
    byte xxor = inXHeader;
    for (unsigned int i = 0; i < inLengthData; i++) xxor ^= inpData[i];
    Z21Throttle::commBuffer[inLengthData + 5] = xxor;
  }
  write(Z21Throttle::commBuffer, realLength);
  return true;
}

// sizes : [       2        ][       2        ][   1   ][ 1 ][inLengthData]
// bytes : [length1, length2][Header1, Header2][XHeader][DB0][Data........]
bool Z21Throttle::notify(unsigned int inHeader, unsigned int inXHeader, byte inDB0, byte* inpData, unsigned int inLengthData, bool inXorInData) {
  int realLength = (inLengthData + 6 + (inXorInData == false ? 1 : 0));

  Z21Throttle::commBuffer[0] = realLength % 256;
  Z21Throttle::commBuffer[1] = realLength / 256;
  Z21Throttle::commBuffer[2] = inHeader % 256;
  Z21Throttle::commBuffer[3] = inHeader / 256;
  Z21Throttle::commBuffer[4] = inXHeader;
  Z21Throttle::commBuffer[5] = inDB0;
  if (inLengthData > 0 && inpData != NULL)
    memcpy(Z21Throttle::commBuffer + 6, inpData, inLengthData);
  if (!inXorInData) {   // if xor byte not included in data, compute and write it !
    byte xxor = inXHeader ^ inDB0;
    for (unsigned int i = 0; i < inLengthData; i++) xxor ^= inpData[i];
    Z21Throttle::commBuffer[inLengthData + 6] = xxor;
  }
  write(Z21Throttle::commBuffer, realLength);
  return true;
}
// Kap. 2.18 LAN_SYSTEMSTATE_DATACHANGED (inkl. Capabilities ab FW 1.42)
void Z21Throttle::notifyStatus() {
  memset(Z21Throttle::replyBuffer, 0, 16);
  // Supply & VCC Spannung simulieren (16000 mV = 0x3E80)
  Z21Throttle::replyBuffer[8] = 0x80;
  Z21Throttle::replyBuffer[9] = 0x3E;
  Z21Throttle::replyBuffer[10] = 0x80;
  Z21Throttle::replyBuffer[11] = 0x3E;
  byte centralState = 0x00;
  if (emergencyStopActive)                            centralState |= 0x01; // csEmergencyStop
  if (TrackManager::getMainPower() == POWERMODE::OFF) centralState |= 0x02; // csTrackVoltageOff
  if (Z21Throttle::readWriteThrottle != NULL)         centralState |= 0x20; // csProgrammingModeActive
  Z21Throttle::replyBuffer[12] = centralState;
  Z21Throttle::replyBuffer[13] = 0x00; // CentralStateEx
  Z21Throttle::replyBuffer[14] = 0x00; // reserved
  // Capabilities (ab FW 1.42): capDCC (0x01) | capLocoCmds (0x10) | capAccessoryCmds (0x20) | capDetectorCmds (0x40)
  Z21Throttle::replyBuffer[15] = 0x71;
  notify(HEADER_LAN_SYSTEMSTATE, Z21Throttle::replyBuffer, 16, true);
}
// Kap. 2.13: LAN_X_STATUS_CHANGED (0x40 0x00 0x62 0x22 <DB1> <XOR>) - wichtig für Z21 App!
void Z21Throttle::notifyXStatusChanged() {
  byte centralState = 0x00;
  if (emergencyStopActive)                            centralState |= 0x01; // csEmergencyStop
  if (TrackManager::getMainPower() == POWERMODE::OFF) centralState |= 0x02; // csTrackVoltageOff
  if (Z21Throttle::readWriteThrottle != NULL)         centralState |= 0x20; // csProgrammingModeActive

  Z21Throttle::replyBuffer[0] = 0x22;         // DB0
  Z21Throttle::replyBuffer[1] = centralState; // DB1
  notify(HEADER_LAN_XPRESS_NET, 0x62, Z21Throttle::replyBuffer, 2, false);
}
// Kap. 2.3 LAN_X_GET_VERSION Antwort
void Z21Throttle::notifyVersion() {
  Z21Throttle::replyBuffer[0] = 0x21; // DB0
  Z21Throttle::replyBuffer[1] = 0x36; // DB1: X-Bus V3.6
  Z21Throttle::replyBuffer[2] = 0x12; // DB2: Command Station ID Z21
  notify(HEADER_LAN_XPRESS_NET, 0x63, Z21Throttle::replyBuffer, 3, false);
}
// Kap. 2.14 LAN_X_BC_STOPPED
void Z21Throttle::notifyStopped() {
  Z21Throttle::replyBuffer[0] = 0x00;
  notify(HEADER_LAN_XPRESS_NET, 0x81, Z21Throttle::replyBuffer, 1, false);
}
// Kap. 2.17 LAN_GET_BROADCASTFLAGS Antwort
void Z21Throttle::notifyBroadcastFlags() {
  Z21Throttle::replyBuffer[0] = (byte)(this->broadcastFlags & 0xFF);
  Z21Throttle::replyBuffer[1] = (byte)((this->broadcastFlags >> 8) & 0xFF);
  Z21Throttle::replyBuffer[2] = (byte)((this->broadcastFlags >> 16) & 0xFF);
  Z21Throttle::replyBuffer[3] = (byte)((this->broadcastFlags >> 24) & 0xFF);
  notify(HEADER_LAN_GET_BROADCASTFLAGS, Z21Throttle::replyBuffer, 4, true);
}
// Kap. 2.21 LAN_GET_CODE Antwort (0x00 = Z21_NO_LOCK / 0x02 = z21_START_UNLOCKED)
void Z21Throttle::notifyCode() {
  Z21Throttle::replyBuffer[0] = 0x00;
  notify(HEADER_LAN_GET_CODE, Z21Throttle::replyBuffer, 1, true);
}

int Z21Throttle::getOrAddLoco(int cab) {
  for (int loco = 0; loco < MAX_MY_LOCO; loco++) {
    if (this->cabs[loco] == cab) return loco;
  }
  for (int loco = 0; loco < MAX_MY_LOCO; loco++) {
    if (this->cabs[loco] == 0) {
      this->cabs[loco] = cab;
      return loco;
    }
  }
  // FIFO-Ersetzung wie in Kap. 4 beschrieben, wenn > 16 Loks
  for (int i = 0; i < MAX_MY_LOCO - 1; i++) this->cabs[i] = this->cabs[i + 1];
  this->cabs[MAX_MY_LOCO - 1] = cab;
  return MAX_MY_LOCO - 1;
}
void Z21Throttle::removeLoco(int cab) {
  for (int loco = 0; loco < MAX_MY_LOCO; loco++) {
    if (this->cabs[loco] == cab) this->cabs[loco] = 0;
  }
}

int Z21Throttle::countLocos() {
  int count = 0;
  for (int loco = 0; loco < MAX_MY_LOCO; loco++) {
    if (this->cabs[loco] != 0) count++;
  }
  return count;
}

bool Z21Throttle::isCabInUse(int cab) {
  // try to find the cab
  for (int loco = 0; loco < MAX_MY_LOCO; loco++) {
    if (this->cabs[loco] == cab) return true;
  }
  return false;
}

// Kap. 4.4 LAN_X_LOCO_INFO (inkl. F29-F31 ab FW 1.42)
void Z21Throttle::notifyLocoInfo(byte inMSB, byte inLSB) {
  int locoAddress = ((inMSB & 0x3F) << 8) + inLSB;
  getOrAddLoco(locoAddress);
  LocoSlot *slot = LocoSlot::getSlot(locoAddress, true);
  if (slot == NULL) {
    DIAG_Z21(F("[Z21] %d: Loco %d not found"), this->clientid, locoAddress);
    return;
  }
  Z21Throttle::replyBuffer[0] = inMSB & 0x3F;;	// loco address msb
  Z21Throttle::replyBuffer[1] = inLSB;            // loco address lsb
  Z21Throttle::replyBuffer[2] = 0b00000100; // 0000CKKK	 C = already controlled    KKK = speed steps 000:14, 010:28, 100:128
  Z21Throttle::replyBuffer[3] = slot->getTargetSpeed() & 0x7F; // RVVVVVVV  R = forward    VVVVVVV = speed
  if ((slot->getTargetSpeed() & 0x80) != 0) bitSet(Z21Throttle::replyBuffer[3], 7);

  uint32_t functionMap = slot->getFunctions();

  // Byte 4: 0DSLFGHJ
  // D = double traction  S = Smartsearch  L = F0  F = F4  G = F3  H = F2  J = F1
  Z21Throttle::replyBuffer[4] = (functionMap >> 1) & 0x0F; // functions F1 to F4
  if (functionMap & 1) Z21Throttle::replyBuffer[4] += 16;  // set F0 (Light)
  functionMap >>= 5;                    // shift out the 5 bits which are not needed any more

  Z21Throttle::replyBuffer[5] = functionMap & 0xFF; // function  F5 to F12;  F5 is bit0
  functionMap >>= 8; // shift out 8 more
  Z21Throttle::replyBuffer[6] = functionMap & 0xFF; // function F13 to F20; F13 is bit0
  functionMap >>= 8; // shift out 8 more
  Z21Throttle::replyBuffer[7] = functionMap & 0xFF; // function F21 to F28; F21 is bit0
  functionMap >>= 8; // shift out 8 more
  Z21Throttle::replyBuffer[8] = functionMap & 0x07; // function F29 to F31; F28 is bit0

  notify(HEADER_LAN_XPRESS_NET, LAN_X_HEADER_LOCO_INFO, Z21Throttle::replyBuffer, 9, false);

  DIAG_Z21BROADCAST(F("[Z21] %d: Notify loco %d"), this->clientid, locoAddress);
  /*
    if (TrackManager::getMainPower()==POWERMODE::OFF)
      notifyTrPw(0);
    else
      notifyTrPw(1);  */
}

// This variant is called from the broadcast function when turnouts change
// from the "inside" where we know the turnout state
void Z21Throttle::notifyTurnoutInfo(uint16_t addr, bool isClosed) {
  notifyTurnoutInfo(TURNOUT_ADDRESS_TO_FARMSB(addr), TURNOUT_ADDRESS_TO_FARLSB(addr), isClosed);
}

// This variant is called from the Xnet protocol when the client queries
// the state of a turnout (which may or may not exist)
void Z21Throttle::notifyTurnoutInfo(byte inMSB, byte inLSB) {
  uint16_t addr = TURNOUT_FAR_TO_ADDRESS(inMSB, inLSB);
  Turnout *tt = Turnout::get(addr);
  if (tt) {
    notifyTurnoutInfo(inMSB, inLSB, tt->isClosed());
    return;
  }
  // if the tt does not exist we fall through with replyBuffer set to invalid
  Z21Throttle::replyBuffer[0] = inMSB;	// turnout address msb
  Z21Throttle::replyBuffer[1] = inLSB;	// turnout address lsb
  Z21Throttle::replyBuffer[2] = 0x00;		//  000000ZZ  ZZ: 00=not-switched 01=pos1 10=pos2 11=invalid
  DIAG_Z21BROADCAST(F("[Z21] Throttle %d : Turnoutinfo %d (invalid)"), clientid, addr);
  notify(HEADER_LAN_XPRESS_NET, LAN_X_HEADER_TURNOUT_INFO, Z21Throttle::replyBuffer, 3, false);
}

// This variant is called when we know that turnout exists and it's state.
void Z21Throttle::notifyTurnoutInfo(byte inMSB, byte inLSB, bool isClosed) {
  Z21Throttle::replyBuffer[0] = inMSB;
  Z21Throttle::replyBuffer[1] = inLSB;
#if Z21_TURNOUT_ROCO_POLARITY
  Z21Throttle::replyBuffer[2] = isClosed ? 0x01 : 0x02; // 01=pos1 (Gerade), 02=pos2 (Abzweigend)
#else
  Z21Throttle::replyBuffer[2] = isClosed ? 0x02 : 0x01;
#endif
  notify(HEADER_LAN_XPRESS_NET, LAN_X_HEADER_TURNOUT_INFO, Z21Throttle::replyBuffer, 3, false);
}


void Z21Throttle::notifySensor(uint16_t addr) {
  Sensor *s = Sensor::get(addr);
  if (s) notifySensor(addr, s->active);
}
// Kap. 9.5 LAN_LOCONET_DETECTOR (OHNE XOR-Byte!)
void Z21Throttle::notifySensor(uint16_t addr, bool state) {
  Z21Throttle::replyBuffer[0] = 0x01; 	// Typ 0x01: belegt/frei
  Z21Throttle::replyBuffer[1] = (byte)(addr & 0xFF);
  Z21Throttle::replyBuffer[2] = (byte)(addr >> 8);
  Z21Throttle::replyBuffer[3] = state ? 0x01 : 0x00;
  DIAG_Z21BROADCAST(F("[Z21] Throttle %d : notifySensor %d 0x%x"), clientid, addr, Z21Throttle::replyBuffer[3]);
  notify(HEADER_LAN_LOCONET_DETECTOR, Z21Throttle::replyBuffer, 4, true);
}
void Z21Throttle::notifyLocoMode(byte inMSB, byte inLSB) {
  Z21Throttle::replyBuffer[0] = inMSB;	// loco address msb
  Z21Throttle::replyBuffer[1] = inLSB; 	// loco address lsb
  Z21Throttle::replyBuffer[2] = 0x00; // DCC
  notify(HEADER_LAN_GET_LOCOMODE, Z21Throttle::replyBuffer, 3, true);
}
void Z21Throttle::notifyTurnoutMode(byte inMSB, byte inLSB) {
  Z21Throttle::replyBuffer[0] = inMSB;
  Z21Throttle::replyBuffer[1] = inLSB;
  Z21Throttle::replyBuffer[2] = 0x00; // DCC
  notify(HEADER_LAN_GET_TURNOUTMODE, Z21Throttle::replyBuffer, 3, true);
}
void Z21Throttle::notifyTrPw(byte TrPw) {
  Z21Throttle::replyBuffer[0] = TrPw ? 0x01 : 0x00; // 0x61 0x01 = Track Power On, 0x61 0x00 = Off (Kap. 2.7/2.8)
  notify(HEADER_LAN_XPRESS_NET, 0x61, Z21Throttle::replyBuffer, 1, false);

  DIAG_Z21BROADCAST(F("[Z21] %d: Notify power %d "), this->clientid, TrPw);
}
void Z21Throttle::notifyFirmwareVersion() {
  Z21Throttle::replyBuffer[0] = 0x01;	// Version major in BCD
  //	Z21Throttle::replyBuffer[1] = 0x23;	// Version minor in BCD
  Z21Throttle::replyBuffer[1] = 0x43;	// Minor 43 (newGen Kompatibilität)
  notify(HEADER_LAN_XPRESS_NET, LAN_X_HEADER_FIRMWARE_VERSION, 0x0A, Z21Throttle::replyBuffer, 2, false);
}
// Kap. 2.1 LAN_GET_SERIAL_NUMBER (32 Bit little endian, OHNE XOR!)
void Z21Throttle::notifySerialNumber() {
  Z21Throttle::replyBuffer[0] = 0x02;	// Serial number little endian
  Z21Throttle::replyBuffer[1] = 0x05;
  Z21Throttle::replyBuffer[2] = 0x01;
  Z21Throttle::replyBuffer[3] = 0x00;
  notify(HEADER_LAN_GET_SERIAL_NUMBER, Z21Throttle::replyBuffer, 4, true);
}
// Kap. 2.20 LAN_GET_HWINFO (D_HWT_Z21_NEW = 0x201, FW = 1.43)
void Z21Throttle::notifyHWInfo() {
  Z21Throttle::replyBuffer[0] = 0x01;
  Z21Throttle::replyBuffer[1] = 0x02;
  Z21Throttle::replyBuffer[2] = 0x00;
  Z21Throttle::replyBuffer[3] = 0x00;
  Z21Throttle::replyBuffer[4] = 0x43;	// FW Minor BCD
  Z21Throttle::replyBuffer[5] = 0x01;	// FW Major BCD
  Z21Throttle::replyBuffer[6] = 0x00;
  Z21Throttle::replyBuffer[7] = 0x00;
  notify(HEADER_LAN_GET_HWINFO, Z21Throttle::replyBuffer, 8, true);
}
// Kap. 12.2 LAN_FAST_CLOCK_DATA
void Z21Throttle::notifyFastClockData(int16_t timeMinutes, int8_t rate) {
  if (timeMinutes < 0) timeMinutes = 0;
  byte hh = (timeMinutes / 60) % 24;
  byte mm = timeMinutes % 60;
  Z21Throttle::replyBuffer[0] = 0x66;
  Z21Throttle::replyBuffer[1] = 0x25;
  Z21Throttle::replyBuffer[2] = hh & 0x1F; // Wochentag 0 (Mo) + Stunde
  Z21Throttle::replyBuffer[3] = mm & 0x3F; // Minute
  Z21Throttle::replyBuffer[4] = (rate <= 0) ? 0x80 : 0x00; // STOP-Flag wenn Rate 0
  Z21Throttle::replyBuffer[5] = rate & 0x3F;
  Z21Throttle::replyBuffer[6] = 0x80; // fcFastClockEnabled
  byte xxor = 0xCD;
  for (int i = 0; i < 7; i++) xxor ^= Z21Throttle::replyBuffer[i];
  Z21Throttle::replyBuffer[7] = xxor;
  notify(HEADER_LAN_FAST_CLOCK_DATA, Z21Throttle::replyBuffer, 8, true);
}
// Kap. 12.3 LAN_FAST_CLOCK_SETTINGS_GET
void Z21Throttle::notifyFastClockSettings() {
  Z21Throttle::replyBuffer[0] = 0x80; // FcSettings: Enabled
  Z21Throttle::replyBuffer[1] = 0x01; // Rate: 1
  Z21Throttle::replyBuffer[2] = 0x00; // StartDDDhhhhh
  Z21Throttle::replyBuffer[3] = 0x00; // StartMMMMMM
  notify(HEADER_LAN_FAST_CLOCK_SETTINGS_GET, Z21Throttle::replyBuffer, 4, true);
}
void Z21Throttle::notifyCvNACK(int inCvAddress) {
  //	Z21Throttle::replyBuffer[0] = highByte(inCvAddress); // cv address msb
  //	Z21Throttle::replyBuffer[1] = lowByte(inCvAddress); // cv address lsb
  //	notify(HEADER_LAN_XPRESS_NET, LAN_X_HEADER_CV_NACK, LAN_X_DB0_CV_NACK, Z21Throttle::replyBuffer, 0, false);
  (void)inCvAddress;
  notify(HEADER_LAN_XPRESS_NET, LAN_X_HEADER_CV_NACK, LAN_X_DB0_CV_NACK, NULL, 0, false);
}

void Z21Throttle::notifyCvRead(int inCvAddress, int inValue) {
  Z21Throttle::replyBuffer[0] = highByte(inCvAddress);	// cv address msb
  Z21Throttle::replyBuffer[1] = lowByte(inCvAddress);		// cv address lsb
  Z21Throttle::replyBuffer[2] = inValue;					// cv value
  notify(HEADER_LAN_XPRESS_NET, LAN_X_HEADER_CV_RESULT, 0x14, Z21Throttle::replyBuffer, 3, false);
}
// Kap. 4.2 LAN_X_SET_LOCO_DRIVE (inkl. exakter 14/28/128 Fahrstufen-Umrechnung)
void Z21Throttle::setSpeed(byte inNbSteps, byte inDB1, byte inDB2, byte inDB3) {
  bool isForward = bitRead(inDB3, 7);
  byte rawSpeed = inDB3 & 0x7F;
  byte dccexSpeed = 0;
  if (inNbSteps == 128) {
    dccexSpeed = rawSpeed; // 0=Stop, 1=E-Stop, 2..127 = Step 1..126
  } else if (inNbSteps == 14) {
    byte step14 = rawSpeed & 0x0F;
    if (step14 == 0) dccexSpeed = 0;
    else if (step14 == 1) dccexSpeed = 1; // E-Stop
    else dccexSpeed = map(step14, 2, 15, 2, 127);
  } else if (inNbSteps == 28) {
    // Bei DCC 28 liegt das Zwischenbit in Bit 4 (0x10), die Basisstufen in Bit 0..3
    byte base = rawSpeed & 0x0F;
    byte half = (rawSpeed & 0x10) ? 1 : 0;
    if (base == 0) dccexSpeed = 0;
    else if (base == 1) dccexSpeed = 1; // E-Stop
    else {
      byte step28 = (base - 2) * 2 + 1 + half; // Ergibt 1..28
      dccexSpeed = map(step28, 1, 28, 2, 127);
    }
  }
  int locoAddress = ((inDB1 & 0x3F) << 8) + inDB2;
  if (getOrAddLoco(locoAddress) == -1) return;
  if (emergencyStopActive && dccexSpeed > 1) {
    emergencyStopActive = false;
    CommandDistributor::broadcastPower();
  }
  DCC::setThrottle(locoAddress, dccexSpeed, isForward);
  notifyLocoInfo(inDB1, inDB2); // Sofortige Bestätigung an die WLANMAUS (inkl. Richtung & F-Tasten)!
}
// Kap. 4.5 LAN_X_SET_LOCO_E_STOP
void Z21Throttle::setLocoEStop(byte inDB1, byte inDB2) {
  int locoAddress = ((inDB1 & 0x3F) << 8) + inDB2;
  if (getOrAddLoco(locoAddress) == -1) return;
  DCC::setThrottle(locoAddress, 1, DCC::getThrottleDirection(locoAddress));
  notifyLocoInfo(inDB1, inDB2);
}

void Z21Throttle::setTurnout(byte addrMSB, byte addrLSB, byte command) {
  // 10Q0A00P
  // A=0 ... Deactivate turnout output
  // A=1 ... Activate turnout output
  // P=0 ... Select output 1 of the turnout
  // P=1 ... Select output 2 of the turnout
  // Q=0 ... Execute command immediately
  //         means that the client (app/mouse) does send activate and deactive
  // Q=1 ... From Z21 FW V1.24: Insert turnout command into the queue of Z21
  bool activate = (command & 0x08) != 0;
  byte output = command & 0x01;
  uint16_t addr = TURNOUT_FAR_TO_ADDRESS(addrMSB, addrLSB);
  if (!Turnout::exists(addr)) {
    if (addr == 0) return;
    int mainaddr = ((addr - 1) / 4) + 1;
    int subaddr = (addr - 1) % 4;
    DCCTurnout::create(addr, mainaddr, subaddr);
    DIAG_Z21(F("[Z21] Throttle %d : turnout %d created"), clientid, addr);
  }
  if (activate) {
#if Z21_TURNOUT_ROCO_POLARITY
    Turnout::setClosed(addr, output == 0);
#else
    Turnout::setClosed(addr, output == 1);
#endif
  }
}

void Z21Throttle::setFunction(byte inDB1, byte inDB2, byte inDB3) {
  byte action = (inDB3 >> 6) & 0x03;
  byte function = inDB3 & 0x3F;
  if (action == 0b11) return; // nicht erlaubt laut Kap. 4.3.1
  int locoAddress = ((inDB1 & 0x3F) << 8) + inDB2;
  if (getOrAddLoco(locoAddress) == -1) return;

  bool activeFlag = (action == 0b01);
  if (action == 0b10) { // Toggle
    activeFlag = !DCC::getFn(locoAddress, function);
  }
  DCC::setFn(locoAddress, function, activeFlag);
}
// Kap. 4.3.2 LAN_X_SET_LOCO_FUNCTION_GROUP
void Z21Throttle::setFunctionGroup(byte inGroup, byte inDB1, byte inDB2, byte inFunctions) {
  int locoAddress = ((inDB1 & 0x3F) << 8) + inDB2;
  if (getOrAddLoco(locoAddress) == -1) return;
  if (inGroup == 0x20) {
    DCC::setFn(locoAddress, 0, (inFunctions & 0x10) != 0);
    for (int i = 0; i < 4; i++) DCC::setFn(locoAddress, 1 + i, (inFunctions & (1 << i)) != 0);
  } else {
    int startFn = -1;
    if (inGroup == 0x21) startFn = 5;
    else if (inGroup == 0x22) startFn = 9;
    else if (inGroup == 0x23) startFn = 13;
    else if (inGroup == 0x28) startFn = 21;
    else if (inGroup == 0x29) startFn = 29;
    if (startFn > 0) {
      int maxBits = (startFn == 29) ? 3 : 8; // F29-F31
      for (int i = 0; i < maxBits; i++) {
        DCC::setFn(locoAddress, startFn + i, (inFunctions & (1 << i)) != 0);
      }
    }
  }
}

void Z21CvValueCallback(int16_t inValue) {
  Z21Throttle::cvValue = inValue;
  if (Z21Throttle::readWriteThrottle) {
    if (inValue == -1) {
      Z21Throttle::readWriteThrottle->notifyCvNACK(Z21Throttle::cvAddress);
    } else {
      Z21Throttle::readWriteThrottle->notifyCvRead(Z21Throttle::cvAddress, inValue);
    }
    // Programmiermodus beenden und Gleisspannung wieder melden (Z21 Spez. Kap. 6.1/6.2)
    Z21Throttle::readWriteThrottle->notifyTrPw(TrackManager::getMainPower() == POWERMODE::ON ? 1 : 0);
  }
  Z21Throttle::readWriteThrottle = NULL;
}

void Z21Throttle::cvReadProg(byte inDB1, byte inDB2) {
  if (Z21Throttle::readWriteThrottle != NULL) return;
  int cvAddress = ((inDB1 & 0x3F) << 8) + inDB2 + 1;
  Z21Throttle::readWriteThrottle = this;
  Z21Throttle::cvAddress = cvAddress - 1;

  // Client informieren, dass die Zentrale in den Programmiermodus wechselt (0x61 0x02)
  byte progMode = 0x02;
  notify(HEADER_LAN_XPRESS_NET, 0x61, &progMode, 1, false);

  DIAG(F("[Z21] %d: cvRead Prog CV %d"), clientid, cvAddress);
  DCC::readCV(cvAddress, &Z21CvValueCallback);
}

void Z21Throttle::cvWriteProg(byte inDB1, byte inDB2, byte inDB3) {
  if (Z21Throttle::readWriteThrottle != NULL) return;
  int cvAddress = ((inDB1 & 0x3F) << 8) + inDB2 + 1;
  Z21Throttle::readWriteThrottle = this;
  Z21Throttle::cvAddress = cvAddress - 1;

  // Client informieren, dass die Zentrale in den Programmiermodus wechselt (0x61 0x02)
  byte progMode = 0x02;
  notify(HEADER_LAN_XPRESS_NET, 0x61, &progMode, 1, false);

  DIAG(F("[Z21] %d: cvWrite Prog CV %d = %d"), clientid, cvAddress, inDB3);
  DCC::writeCVByte(cvAddress, inDB3, &Z21CvValueCallback);
}


// cvReadMain working as cvReadProg for the moment...
void Z21Throttle::cvReadMain(byte inDB1, byte inDB2) {
  /*	if (Z21Throttle::readWriteThrottle != NULL) return;
  	int cvAddress = ((inDB1 & 0x3F) << 8) + inDB2 + 1;
  	Z21Throttle::readWriteThrottle = this;
  	Z21Throttle::cvAddress = cvAddress - 1;

  	DIAG_Z21RWCV(F("[Z21] %d: cvRead Main cv %d"), clientid, cvAddress);

    //	void (*ptr)(int16_t) = &Z21CvValueCallback;
    //	DCC::readCV(cvAddress, ptr);
  	DCC::readCV(cvAddress, &Z21CvValueCallback);  */
}

// cvReadPom working as cvReadProg for the moment...
int Z21Throttle::cvReadPom(byte inDB1, byte inDB2, byte inDB3, byte inDB4) {
  int cvAddress = ((inDB3 & 0x03) << 8) + inDB4 + 1;
  /*	int locoAddress = ((inDB1 & 0x3F) << 8) + inDB2;

  	DIAG_Z21RWCV(F("[Z21] %d: cvRead Pom Loco %d cv %d"), clientid, locoAddress, cvAddress);

  	Z21Throttle::cvAddress = cvAddress - 1;

  	void (*ptr)(int16_t) = &Z21CvValueCallback;
  	DCC::readCV(cvAddress, ptr);*/
  return cvAddress;
}

void Z21Throttle::cvWriteBytePom(byte inDB1, byte inDB2, byte inDB3, byte inDB4, byte inDB5) {
  int locoAddress = ((inDB1 & 0x3F) << 8) + inDB2;
  int cvAddress = ((inDB3 & 0x03) << 8) + inDB4 + 1;

  DIAG_Z21RWCV(F("[Z21] %d: cvWrite Byte Pom Loco %d cv %d = %d"), clientid, locoAddress, cvAddress, inDB5);

  Z21Throttle::cvAddress = cvAddress - 1;
  DCC::writeCVByteMain(locoAddress, cvAddress, inDB5);
}
// Kap. 6.7: DB5 = 0000VPPP (Bit 3 = 0x08 ist Wert V!)
void Z21Throttle::cvWriteBitPom(byte inDB1, byte inDB2, byte inDB3, byte inDB4, byte inDB5) {
  int locoAddress = ((inDB1 & 0x3F) << 8) + inDB2;
  int cvAddress = ((inDB3 & 0x03) << 8) + inDB4 + 1;

  Z21Throttle::cvAddress = cvAddress - 1;

  byte bitNum = inDB5 & 0x07;
  bool value = (inDB5 & 0x08) != 0; // Repariert: 0x08 statt 0x04
  DCC::writeCVBitMain(locoAddress, cvAddress, bitNum, value);

  DIAG_Z21RWCV(F("[Z21] %d: cvWrite Bit Pom Loco %d cv %d : bit %d = %s"), clientid, locoAddress, cvAddress, bitNum, value ? "1" : "0");

}
// Funktion für STOP-Taste
void Z21Throttle::handleStopButton() {
  // Stufe 3: Wenn Gleisspannung bereits AUS ist -> wieder EIN schalten!
  if (TrackManager::getMainPower() == POWERMODE::OFF) {
    emergencyStopActive = false;
    TrackManager::setTrackPower(TRACK_ALL, POWERMODE::ON);
    return;
  }

  // Prüfen, ob aktuell mindestens eine Lok mit Fahrstufe > 1 fährt
  bool anyLocoMoving = false;
  for (Z21Throttle *t = firstThrottle; t != NULL; t = t->nextThrottle) {
    for (int loco = 0; loco < MAX_MY_LOCO; loco++) {
      int cab = t->cabs[loco];
      if (cab != 0) {
        LocoSlot *slot = LocoSlot::getSlot(cab, false);
        if (slot != NULL && (slot->getTargetSpeed() & 0x7F) > 1) {
          anyLocoMoving = true;
          break;
        }
      }
    }
    if (anyLocoMoving) break;
  }

  if (anyLocoMoving && !emergencyStopActive) {
    // Stufe 1: Mindestens eine Lok fährt -> Nothalt (E-Stop) auslösen!
    emergencyStopActive = true;
    for (Z21Throttle *t = firstThrottle; t != NULL; t = t->nextThrottle) {
      for (int loco = 0; loco < MAX_MY_LOCO; loco++) {
        int cab = t->cabs[loco];
        if (cab != 0) {
          DCC::setThrottle(cab, 1, DCC::getThrottleDirection(cab));
          t->notifyLocoInfo((cab >> 8) & 0x3F, cab & 0xFF);
        }
      }
    }
    DCC::setThrottle(0, 1, true);
    CommandDistributor::broadcastPower();
  } else {
    // Stufe 2: Alle Loks stehen (Fahrstufe <= 1) oder Nothalt war schon aktiv -> Gleisspannung AUS!
    emergencyStopActive = false;
    TrackManager::setJoin(false);
    TrackManager::setTrackPower(TRACK_ALL, POWERMODE::OFF);
  }
}

// Kap. 1.3: Zerlegt beliebig viele kombinierte Z21-Datensätze innerhalb eines UDP-Pakets
bool Z21Throttle::parse(const byte *rawPacket, size_t rawPacketLen) {
  if (!rawPacket || rawPacketLen < 4) return false;
  /*
    DIAG_Z21DATA(F("[Z21] RECV len=%d: 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x"),  //Eingehende Pakete im Monitor sichtbar machen
                 rawPacketLen,
                 rawPacket[0], rawPacket[1], rawPacket[2], rawPacket[3],
                 rawPacketLen > 4 ? rawPacket[4] : 0,
                 rawPacketLen > 5 ? rawPacket[5] : 0,
                 rawPacketLen > 6 ? rawPacket[6] : 0,
                 rawPacketLen > 7 ? rawPacket[7] : 0); */
  size_t offset = 0;
  while (offset + 4 <= rawPacketLen) {
    const byte *packet = rawPacket + offset;
    const unsigned int total = packet[0] | (packet[1] << 8);
    if (total < 4 || offset + total > rawPacketLen) break;
    const unsigned int header = packet[2] | (packet[3] << 8);
    const int lengthData = (int)total - 4;
    const byte *DB = packet + 4;
    byte Xheader = 0;
    byte DB0 = 0;
    switch (header) {
      case HEADER_LAN_XPRESS_NET: {
          if (lengthData < 2) break;
          Xheader = DB[0];
          switch (Xheader) {
            case LAN_X_HEADER_GENERAL:
              DB0 = DB[1];
              switch (DB0) {
                case LAN_X_DB0_GET_VERSION:
                  notifyVersion();
                  break;

                case LAN_X_DB0_GET_STATUS:
                  notifyXStatusChanged(); // Direkte Z21-Spezifikations-Antwort auf 0x21 0x24!
                  break;

                case LAN_X_DB0_SET_TRACK_POWER_OFF: // Case 1: 0x21 0x80
                  handleStopButton();
                  break;

                case LAN_X_DB0_SET_TRACK_POWER_ON:  // Case 2: 0x21 0x81
                  emergencyStopActive = false;
                  if (TrackManager::getMainPower() != POWERMODE::ON) {
                    TrackManager::setTrackPower(TRACK_ALL, POWERMODE::ON);
                  } else {
                    CommandDistributor::broadcastPower();
                  }
                  break;
              }
              break;

            case LAN_X_HEADER_SET_STOP:             // Case 3: 0x80 0x80
              handleStopButton();
              break;

            case LAN_X_HEADER_SET_LOCO_E_STOP:
              if (lengthData >= 4) setLocoEStop(DB[1], DB[2]);
              break;
            case LAN_X_HEADER_SET_LOCO:
              if (lengthData < 6) break;
              DB0 = DB[1];
              switch (DB0) {
                case LAN_X_DB0_LOCO_DCC14:
                  setSpeed(14, DB[2], DB[3], DB[4]);
                  break;
                case LAN_X_DB0_LOCO_DCC28:
                  setSpeed(28, DB[2], DB[3], DB[4]);
                  break;
                case LAN_X_DB0_LOCO_DCC128:
                  setSpeed(128, DB[2], DB[3], DB[4]);
                  break;
                case LAN_X_DB0_SET_LOCO_FUNCTION:
                  setFunction(DB[2], DB[3], DB[4]);
                  break;
                case 0x20: case 0x21: case 0x22: case 0x23: case 0x28: case 0x29:
                  setFunctionGroup(DB0, DB[2], DB[3], DB[4]);
                  break;
              }
              break;
            case LAN_X_HEADER_GET_LOCO_INFO:
              if (lengthData >= 5 && DB[1] == LAN_X_DB0_LOCO_INFO) {
                notifyLocoInfo(DB[2], DB[3]);
              } else if (lengthData >= 5 && DB[1] == LAN_X_DB0_PURGE_LOCO) {
                removeLoco(((DB[2] & 0x3F) << 8) + DB[3]);
              }
              break;
            case LAN_X_HEADER_GET_TURNOUT_INFO:
              if (lengthData >= 4) notifyTurnoutInfo(DB[1], DB[2]);
              break;
            case LAN_X_HEADER_SET_TURNOUT:
              if (lengthData >= 5) setTurnout(DB[1], DB[2], DB[3]);
              break;
            case LAN_X_HEADER_GET_FIRMWARE_VERSION:
              notifyFirmwareVersion();
              break;
            case LAN_X_HEADER_READ_REGISTER: // 0x22 (X-Bus Direct-Mode CV Read für CV 1..256)
              if (lengthData >= 4 && DB[1] == 0x15) {
                // DB[2] ist die 1-basierte CV-Nummer (1..255, 0 = 256).
                // Da cvReadProg intern +1 rechnet, übergeben wir (cv - 1) als 16-Bit-Wert:
                uint16_t cv0 = (DB[2] == 0) ? 255 : (DB[2] - 1);
                cvReadProg((cv0 >> 8) & 0xFF, cv0 & 0xFF);
              }
              break;
            case LAN_X_HEADER_CV_READ: // 0x23 (Z21 16-Bit CV Read ODER X-Bus 8-Bit CV Write!)
              if (lengthData >= 5 && DB[1] == 0x11) {
                // Z21 Direct-Mode CV Read (CV 1..1024)
                cvReadProg(DB[2], DB[3]);
              } else if (lengthData >= 5 && (DB[1] == 0x12 || DB[1] == 0x16)) {
                // X-Bus V3 Direct-Mode CV Write (CV 1..256: DB[2]=CV, DB[3]=Wert)
                uint16_t cv0 = (DB[2] == 0) ? 255 : (DB[2] - 1);
                cvWriteProg((cv0 >> 8) & 0xFF, cv0 & 0xFF, DB[3]);
              }
              break;
            case LAN_X_HEADER_CV_WRITE:
              if (lengthData >= 6)
                cvWriteProg(DB[2], DB[3], DB[4]);
              break;
            case LAN_X_HEADER_CV_POM:
              if (lengthData >= 8 && DB[1] == LAN_X_DB0_CV_POM_WRITE) {
                byte code = DB[4] & 0xFC;
                if (code == LAN_X_DB3_CV_POM_READ_BYTE) {
                  notifyCvNACK(cvReadPom(DB[2], DB[3], DB[4], DB[5]));
                } else if (code == LAN_X_DB3_CV_POM_WRITE_BYTE) {
                  cvWriteBytePom(DB[2], DB[3], DB[4], DB[5], DB[6]);
                } else if (code == LAN_X_DB3_CV_POM_WRITE_BIT) {
                  cvWriteBitPom(DB[2], DB[3], DB[4], DB[5], DB[6]);
                }
              }
              break;
          }
          break;
        }
      case HEADER_LAN_SET_BROADCASTFLAGS:
        if (lengthData >= 4) {
          this->broadcastFlags = ((uint32_t)DB[0] | ((uint32_t)DB[1] << 8) | ((uint32_t)DB[2] << 16) | ((uint32_t)DB[3] << 24));
        }
        break;
      case HEADER_LAN_GET_BROADCASTFLAGS:
        notifyBroadcastFlags();
        break;
      case HEADER_LAN_GET_LOCOMODE:
        if (lengthData >= 2) notifyLocoMode(DB[0], DB[1]);
        break;
      case HEADER_LAN_GET_TURNOUTMODE:
        if (lengthData >= 2) notifyTurnoutMode(DB[0], DB[1]);
        break;
      case HEADER_LAN_GET_HWINFO:
        notifyHWInfo();
        break;
      case HEADER_LAN_GET_CODE:
        notifyCode();
        break;
      case HEADER_LAN_GET_SERIAL_NUMBER:
        notifySerialNumber();
        break;
      case HEADER_LAN_SYSTEMSTATE_GETDATA:
        notifyStatus();
        break;
      case HEADER_LAN_FAST_CLOCK_CONTROL:
        if (lengthData >= 2 && DB[0] == 0x21 && DB[1] == 0x2A) {
          notifyFastClockData(CommandDistributor::retClockTime(), 1);
        }
        break;
      case HEADER_LAN_FAST_CLOCK_SETTINGS_GET:
        notifyFastClockSettings();
        break;
      case HEADER_LAN_LOGOFF: {
          int cid = this->clientid;
          forget(cid); // Gibt UDP-Slot und Speicher frei!
          return true; // Objekt wurde gelöscht -> sofort aus parse() aussteigen
        }
      case HEADER_LAN_LOCONET_DETECTOR:
        if (lengthData >= 3 && DB[0] == LAN_LOCONET_TYPE_UHL_REPORTER) {
          uint16_t addr = (DB[2] << 8) + DB[1]; // Little Endian laut Kap. 9.5
          notifySensor(addr);
        }
        break;
    }
    offset += total;
  }
  return true;
}
#endif
