/*
 *  © 2026 Chris Harlow
 *  © 2026 Herb Morton
 *  All rights reserved.
 *  
 *  This file is part of DCC-EX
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
#include "NodeManager.h"
#include "DCCEXParser.h"
#include "EXNetwork.h"
#include "StringFormatter.h"
#include "DIAG.h"
#include "Turnouts.h"
#include "EXNetworkPreferences.h"
#include "Sensors.h"
#include "Turntables.h"
#include "Signals.h"
#include "CommandDistributor.h"



bool NodeManager::enabled = false;
OtherNode * NodeManager::firstOtherNode = nullptr;

static uint8_t currentSenderSlot = 0;
static uint8_t nextPeerSlot = 1; // Slot 0 is reserved for local host
static bool localHostOnline = false;
#ifdef NODE_STATUS_VPIN
static int16_t statusBaseVpin = NODE_STATUS_VPIN;
#else
static int16_t statusBaseVpin = -1;
#endif

// --- Helper macros for NODE_SCREEN (supports both `100` and `100, 10`) ---
#ifdef NODE_SCREEN
#define _NODE_SCREEN_APPLY(macro, ...) macro(__VA_ARGS__)
#define _GET_NODE_SCREEN_ID_IMPL(id, ...) (id)
#define _GET_NODE_SCREEN_ROW_IMPL(id, row, ...) (row)
#define _GET_NODE_SCREEN_ID(...) _NODE_SCREEN_APPLY(_GET_NODE_SCREEN_ID_IMPL, __VA_ARGS__)
#define _GET_NODE_SCREEN_ROW(...) _NODE_SCREEN_APPLY(_GET_NODE_SCREEN_ROW_IMPL, __VA_ARGS__, 0)
static constexpr uint8_t nodeScreenId = _GET_NODE_SCREEN_ID(NODE_SCREEN);
static constexpr uint8_t nodeScreenBaseRow = _GET_NODE_SCREEN_ROW(NODE_SCREEN);
#endif

static void updateSlotStatus(uint8_t slot, const char *name, const char *ipOrOffline, bool online, bool force = false) {
  if (statusBaseVpin >= 0) {
    Sensor::updateRemoteSensor(statusBaseVpin + slot, !online);
  }
#ifdef NODE_SCREEN
  static uint16_t lastScreenHash[24] = {0};
  const char *label = (name && name[0]) ? name : "unknown";
  const char *stateText = online ? ipOrOffline : "OFFLINE";
  uint16_t h = 21661UL;
  for (const char *p = label; *p; p++) h = (h ^ (uint8_t)*p) * 16777U;
  h ^= (online ? 0x55AAU : 0xAA55U);
  for (const char *p = stateText; *p; p++) h = (h ^ (uint8_t)*p) * 16777U;
  if (h == 0) h = 1;
  if (!force && slot < 24 && lastScreenHash[slot] == h) return;
  if (slot < 24) lastScreenHash[slot] = h;
  SCREEN(nodeScreenId, nodeScreenBaseRow + slot, F("%-10s %s"), label, stateText);
#else
  (void)name;
  (void)ipOrOffline;
  (void)force;
#endif
}

static void refreshAllSlotStatuses() {
  IPAddress myIp = EXNetwork::getMyIPAddress();
  char myIpStr[16];
  snprintf(myIpStr, sizeof(myIpStr), "%d.%d.%d.%d", myIp[0], myIp[1], myIp[2], myIp[3]);
  updateSlotStatus(0, EXNetworkPreferences::getHostName(), myIpStr, localHostOnline, true);
  for (OtherNode * node = NodeManager::firstOtherNode; node != nullptr; node = node->next) {
    updateSlotStatus(node->slot, node->name, node->ipAddress, node->online, true);
  }
}

static OtherNode * findPeerByIPOrName(const char *ipStr, const char *name) {
  if (ipStr && ipStr[0]) {
    for (OtherNode * node = NodeManager::firstOtherNode; node != nullptr; node = node->next) {
      if (strcmp(node->ipAddress, ipStr) == 0) return node;
    }
  }
  if (name && name[0]) {
    for (OtherNode * node = NodeManager::firstOtherNode; node != nullptr; node = node->next) {
      if (strcmp(node->name, name) == 0) return node;
    }
  }
  return nullptr;
}


static uint8_t touchPeerByIP(const IPAddress &ip, const char *name = nullptr) {
  if (ip == IPAddress(0, 0, 0, 0) || ip == EXNetwork::getMyIPAddress()) return 0;
  char ipStr[16];
  snprintf(ipStr, sizeof(ipStr), "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
  OtherNode * node = findPeerByIPOrName(ipStr, name);
  if (node) {
    const bool ipChanged = (strcmp(node->ipAddress, ipStr) != 0);
    strncpy(node->ipAddress, ipStr, sizeof(node->ipAddress) - 1);
    node->ipAddress[sizeof(node->ipAddress) - 1] = '\0';
    node->lastSeenMs = millis();
    if (name && name[0]) {
      strncpy(node->name, name, sizeof(node->name) - 1);
      node->name[sizeof(node->name) - 1] = '\0';
    }
    if (!node->online || ipChanged) {
      node->resyncAttempts = 0;
      node->online = true;
      DIAG(F("Node %s (%s) ONLINE"), node->name[0] ? node->name : "peer", node->ipAddress);
      updateSlotStatus(node->slot, node->name, node->ipAddress, true);
     }
    return node->slot;
  }
#ifdef NODE_PEERS
  // Wait for <N> or <n> (which provides hostname) so configured NODE_PEERS claim their reserved slots
  if (!name || !name[0]) return 0;
#endif
  node = new OtherNode();
  node->name[0] = '\0';
  if (name && name[0]) {
    strncpy(node->name, name, sizeof(node->name) - 1);
    node->name[sizeof(node->name) - 1] = '\0';
  }
  strncpy(node->ipAddress, ipStr, sizeof(node->ipAddress) - 1);
  node->ipAddress[sizeof(node->ipAddress) - 1] = '\0';
  node->hashLo = 0;
  node->hashHi = 0;
  node->lastSeenMs = millis();
  node->resyncAttempts = 0;
  node->slot = nextPeerSlot++;
  node->online = true;
  node->next = NodeManager::firstOtherNode;
  NodeManager::firstOtherNode = node;
  DIAG(F("Node %s (%s) ONLINE"), node->name[0] ? node->name : "peer", node->ipAddress);
  updateSlotStatus(node->slot, node->name, node->ipAddress, true);
  return node->slot;
}

uint8_t NodeManager::getCurrentSenderSlot() {
  return currentSenderSlot;
}

bool NodeManager::isSlotOnline(uint8_t slot) {
  if (slot == 0) return localHostOnline;
  for (OtherNode * node = firstOtherNode; node != nullptr; node = node->next) {
    if (node->slot == slot) return node->online;
  }
  return true;
}

void NodeManager::setStatusBaseVpin(int16_t baseVpin) {
  statusBaseVpin = baseVpin;
  IPAddress myIp = EXNetwork::getMyIPAddress();
  char myIpStr[16];
  snprintf(myIpStr, sizeof(myIpStr), "%d.%d.%d.%d", myIp[0], myIp[1], myIp[2], myIp[3]);
  updateSlotStatus(0, EXNetworkPreferences::getHostName(), myIpStr, localHostOnline);
  for (OtherNode * node = firstOtherNode; node != nullptr; node = node->next) {
    updateSlotStatus(node->slot, node->name, node->ipAddress, node->online);
  }
}

void NodeManager::addOtherNode(const char * name, const char * ipAddress) {
    // if we receive a new node after we have gone through the node sharing phase,
    // all bets afre off and everything will start by sharing again.
    
    if(sodState > SOD_NAMES_SHARED) {
        // reset SOD sequence to share state again
        sodState = SOD_WAITING_TO_START;
        sodTime = 0;
    }

    // add node to list
    IPAddress peerIp;
    if (peerIp.fromString(ipAddress)) touchPeerByIP(peerIp, name);
		OtherNode * existing = findPeerByIPOrName(ipAddress, name);
		if (existing) {
			strncpy(existing->name, name, sizeof(existing->name) - 1);
			existing->name[sizeof(existing->name) - 1] = '\0';
			strncpy(existing->ipAddress, ipAddress, sizeof(existing->ipAddress) - 1);
			existing->ipAddress[sizeof(existing->ipAddress) - 1] = '\0';
			existing->lastSeenMs = millis();
			if (!existing->online) {
				existing->online = true;
				DIAG(F("Node %s (%s) ONLINE"), existing->name[0] ? existing->name : "peer", existing->ipAddress);
				updateSlotStatus(existing->slot, existing->name, existing->ipAddress, true);
			}
			return; // Node already exists
    }

    OtherNode * node = new OtherNode();
    strncpy(node->name, name, sizeof(node->name) - 1);
    node->name[sizeof(node->name) - 1] = '\0';
    strncpy(node->ipAddress, ipAddress, sizeof(node->ipAddress) - 1);
    node->ipAddress[sizeof(node->ipAddress) - 1] = '\0';
    node->hashLo = 0;
    node->hashHi = 0;
    node->lastSeenMs = millis();
    node->resyncAttempts = 0;
    node->slot = nextPeerSlot++;
    node->online = true;
    node->next = firstOtherNode;
    firstOtherNode = node;
    updateSlotStatus(node->slot, node->name, node->ipAddress, true);

}

uint32_t NodeManager::computeLocalStateHash(uint8_t ownerSlot) {
  uint32_t hash = 2166136261UL; // FNV-1a offset basis
  hash = Turnout::hashOwnedStates(hash, ownerSlot);
  hash = Sensor::hashOwnedStates(hash, ownerSlot);
  hash = IODevice::hashSharedVpins(hash);
  return hash ? hash : 1UL; // reserve 0 for "uninitialized"
}

void NodeManager::onHeartbeat(const char * name, const char * ipAddress, uint16_t hashLo, uint16_t hashHi) {
  IPAddress peerIp;
  if (peerIp.fromString(ipAddress)) touchPeerByIP(peerIp, name);
  for (OtherNode * node = firstOtherNode; node != nullptr; node = node->next) {
    if (strcmp(node->name, name) == 0 && strcmp(node->ipAddress, ipAddress) == 0) {
      node->lastSeenMs = millis();
      node->hashLo = hashLo;
      node->hashHi = hashHi;
      if (sodState == SOD_DONE && node->slot > 0) {
        uint32_t myHash = computeLocalStateHash(node->slot);
        uint16_t myLo = (uint16_t)(myHash & 0x7FFF);
        uint16_t myHi = (uint16_t)((myHash >> 15) & 0x7FFF);
        if (myLo == 0 && myHi == 0) myLo = 1;
        if (myLo != hashLo || myHi != hashHi) {
          if (node->resyncAttempts < 2) {
            node->resyncAttempts++;
            DIAG(F(" State hash mismatch with %s (mine %u:%u != theirs %u:%u); resyncing (%u/2)"),
                 name, myLo, myHi, hashLo, hashHi, node->resyncAttempts);
            cast(F("<R \"%s\">"), name);
          } else if (node->resyncAttempts == 2) {
            node->resyncAttempts++;
            DIAG(F(" State hash resync attempts exceeded for %s (mine %u:%u != theirs %u:%u)"),
                 name, myLo, myHi, hashLo, hashHi);
          }
        } else {
          if (node->resyncAttempts > 0)
            DIAG(F(" State hash synced with %s (%u:%u)"), name, hashLo, hashHi);
          node->resyncAttempts = 0;
        }
      }
      return;
    }
  }
  // Unknown peer heard via heartbeat -> register and resync
  DIAG(F("Node %s (%s) discovered via heartbeat; resyncing"), name, ipAddress);
  addOtherNode(name, ipAddress);
  for (OtherNode * node = firstOtherNode; node != nullptr; node = node->next) {
    if (strcmp(node->name, name) == 0 && strcmp(node->ipAddress, ipAddress) == 0) {
      node->hashLo = hashLo;
      node->hashHi = hashHi;
      break;
    }
  }
}

void NodeManager::shareNodeNameToCS() {
    cast(F("<N \"%s\" \"%d.%d.%d.%d\">"), 
         EXNetworkPreferences::getHostName(),
         EXNetwork::getMyIPAddress()[0], EXNetwork::getMyIPAddress()[1],
         EXNetwork::getMyIPAddress()[2], EXNetwork::getMyIPAddress()[3]);
}


void NodeManager::setup(bool enabledFlag) {
		if (enabledFlag && !enabled) {
			while (firstOtherNode) {
				OtherNode *tmp = firstOtherNode->next;
				delete firstOtherNode;
				firstOtherNode = tmp;
			}
			nextPeerSlot = 1;
			localHostOnline = false;
			updateSlotStatus(0, EXNetworkPreferences::getHostName(), "OFFLINE", false);

		#ifdef NODE_PEERS
			const char * const configuredPeers[] = { NODE_PEERS };
			OtherNode *tail = nullptr;
			for (size_t i = 0; i < sizeof(configuredPeers) / sizeof(configuredPeers[0]); i++) {
				OtherNode *node = new OtherNode();
				strncpy(node->name, configuredPeers[i], sizeof(node->name) - 1);
				node->name[sizeof(node->name) - 1] = '\0';
				node->ipAddress[0] = '\0';
				node->hashLo = 0;
				node->hashHi = 0;
				node->lastSeenMs = 0;
				node->resyncAttempts = 0;
				node->slot = nextPeerSlot++;
				node->online = false;
				node->next = nullptr;
				if (!firstOtherNode) firstOtherNode = node;
				else tail->next = node;
				tail = node;
				updateSlotStatus(node->slot, node->name, "OFFLINE", false);
			}
		#endif
			SODReset();
    } else if (!enabledFlag) {
        while (firstOtherNode) {
            OtherNode *tmp = firstOtherNode->next;
            delete firstOtherNode;
            firstOtherNode = tmp;
        }
    }
    enabled = enabledFlag;
}


void NodeManager::cast(const FSH* format...) {
    if (!enabled) return;
    StringBuffer buffer(260);
    va_list args;
    va_start(args, format);
    StringFormatter::send2(&buffer, format, args);
    va_end(args);
    cast(&buffer);
}

void NodeManager::cast(StringBuffer *buffer) {
    if (!enabled || buffer == nullptr || buffer->getLength() <= 0) return;
    if (EXNetwork::getMyIPAddress() == IPAddress(0, 0, 0, 0)) return;
    EXNetwork::udpNodeMulticast(buffer->getString());
    // diag will be done by udp queue to show outgoing merged messages 
}

void NodeManager::castSensorChange(char cmd,VPIN vpin) {
    if (!enabled) return;
    StringBuffer buffer(32);
    StringFormatter::send(&buffer, F("<%c %d>"), cmd,vpin);
    cast(&buffer);
}

PendingTurnoutCmd NodeManager::pendingTurnouts[4] = {};

void NodeManager::castTurnoutChange(uint16_t id, bool thrown) {
  if (!enabled) return;
  cast(F("<H %d %d>"), id, thrown ? 1 : 0);
  for (int i = 0; i < 4; i++) {
    if (pendingTurnouts[i].retriesLeft == 0 || pendingTurnouts[i].id == id) {
      pendingTurnouts[i].id = id;
      pendingTurnouts[i].thrown = thrown ? 1 : 0;
      pendingTurnouts[i].retriesLeft = 2;
      pendingTurnouts[i].nextSendMs = millis() + 60UL;
      return;
    }
  }
}

void NodeManager::castVpin(VPIN vpin, int16_t count, int16_t value) {
    if (!enabled || !IODevice::isSharedWrite(vpin, count)) return;
    StringBuffer buffer(128);
    StringFormatter::send(&buffer, F("<z %d %d %d>"), vpin, value, count);
    cast(&buffer);
}

void NodeManager::castVpin(VPIN vpin, int16_t count, int16_t value,
                           int16_t param1, int16_t param2) {
    if (!enabled || !IODevice::isSharedWrite(vpin, count)) return;
    StringBuffer buffer(128);
    StringFormatter::send(&buffer, F("<z %d %d %d %d %d>"),
                          vpin, value, (uint16_t)param1, param2, count);
    cast(&buffer);
}

void NodeManager::parse(byte *cmd, const IPAddress &senderIP) {
    currentSenderSlot = touchPeerByIP(senderIP);
    if (Diag::NODE) DIAG(F("Node in: %s"), cmd);
    DCCEXParser::parseNodeTraffic(cmd);
    currentSenderSlot = 0;
}


/* Start Of Day (SOD) state and timing variables
   used to manage the sequence of actions at the start of the day.
   This code is used to allow all nodes to advertise their presence
   by calling shareNodeNameToCS() almost immediately after startup. 
   Nothing further happens until a significant delay has been reached to allow all nodes to be ready.

   Then each node is able to share its state using a slightly randomized and delayed sequence.
   this means that all nodes starting at roughly the same time will be able to share with each other without repetition.

   Should another node start after the initial sequence, its initial sharteNodeNameToCS() can be detected 
   and used to reset the SOD state of every started node. 
   Thus all previous nodes will share their state again with the new node.
   
*/

SODState NodeManager::sodState = SOD_WAITING_TO_START;
unsigned long NodeManager::sodTime = 0;
unsigned long NodeManager::nextHeartbeatTime = 0;


void NodeManager::loop() {
    if (!enabled) return;
		unsigned long nowMs = millis();

		uint8_t peerCount = 0;
		uint8_t onlineCount = 0;
		for (OtherNode * node = firstOtherNode; node != nullptr; node = node->next) {
			peerCount++;
			if (node->online && (nowMs - node->lastSeenMs >= NODE_OFFLINE_TIMEOUT_MS)) {
				node->online = false;
				DIAG(F("Node %s (%s) OFFLINE"), node->name[0] ? node->name : "peer", node->ipAddress);
				updateSlotStatus(node->slot, node->name, "OFFLINE", false);
				}
			if (node->online) onlineCount++;
		}
		IPAddress myIp = EXNetwork::getMyIPAddress();
		const bool hasIp = (myIp != IPAddress(0, 0, 0, 0));
		const bool hostOnline = hasIp && (peerCount == 0 || onlineCount > 0);
		if (hostOnline != localHostOnline) {
			localHostOnline = hostOnline;
			char myIpStr[16];
			snprintf(myIpStr, sizeof(myIpStr), "%d.%d.%d.%d", myIp[0], myIp[1], myIp[2], myIp[3]);
			DIAG(F("Local node %s"), hostOnline ? F("ONLINE") : F("OFFLINE"));
			updateSlotStatus(0, EXNetworkPreferences::getHostName(), myIpStr, hostOnline);
		}

		for (int i = 0; i < 4; i++) {
			if (pendingTurnouts[i].retriesLeft > 0 && (long)(nowMs - pendingTurnouts[i].nextSendMs) >= 0) {
				cast(F("<H %d %d>"), pendingTurnouts[i].id, pendingTurnouts[i].thrown);
				pendingTurnouts[i].retriesLeft--;
				pendingTurnouts[i].nextSendMs = nowMs + 90UL;
			}
		}
		if (sodState == SOD_DONE) {
			if ((long)(millis() - nextHeartbeatTime) >= 0) {
				uint32_t h = computeLocalStateHash();
				uint16_t hashLo = (uint16_t)(h & 0x7FFF);
				uint16_t hashHi = (uint16_t)((h >> 15) & 0x7FFF);
				if (hashLo == 0 && hashHi == 0) hashLo = 1;
				IPAddress myIp = EXNetwork::getMyIPAddress();
				cast(F("<n \"%s\" \"%d.%d.%d.%d\" %u %u>"),
						EXNetworkPreferences::getHostName(),
						myIp[0], myIp[1], myIp[2], myIp[3], hashLo, hashHi);
				nextHeartbeatTime = millis() + 60000UL + ((myIp[3] & 0x0F) * 250UL);
			}
			return;
		}
    if (millis()<sodTime) return;

    switch(sodState) {
        case SOD_WAITING_TO_START:
            sodTime=millis()+micros()%1000; // do it soon but randomize a bit to avoid collisions
            sodState=SOD_SHARE_HOSTNAME;
            break;
        case SOD_SHARE_HOSTNAME:
            shareNodeNameToCS();
            sodTime = millis() + 4000UL + ((EXNetwork::getMyIPAddress()[3] & 0x0F) * 150UL);
            sodState = SOD_NAMES_SHARED;
            break;
        case SOD_NAMES_SHARED:
            // get here after sturtup hello phase sharing node names
            sodState = SOD_SHARE_TURNOUTS;
            break;
        case SOD_SHARE_TURNOUTS:
            Turnout::shareNodesToCS();
            sodTime = millis() + 1000;
            sodState = SOD_SHARE_SENSORS;
            break;
        case SOD_SHARE_SENSORS:
            Sensor::shareNodesToCS();
            sodTime = millis() + 1000;
            sodState = SOD_SHARE_SIGNALS;
            break;
        case SOD_SHARE_SIGNALS:
            Signal::shareNodesToCS();
            sodTime = millis() + 1000;
            sodState = SOD_SHARE_TURNTABLES;
            break;
        case SOD_SHARE_TURNTABLES:
            Turntable::shareNodesToCS();
            sodTime = millis() + 1000;
            sodState = SOD_SHARE_DISPLAYS;
            break;
        case SOD_SHARE_DISPLAYS:
            Display::shareNodesToCS();
            sodTime = millis() + 1000;
            sodState = SOD_BROADCAST_POWER;
            break;
        case SOD_BROADCAST_POWER:
            CommandDistributor::broadcastPower();
            sodTime = millis() + 1000;
            refreshAllSlotStatuses();
            sodState = SOD_DONE;
            break;
        case SOD_DONE:
            // Nothing to do... see top of function!
            break;
    }
}

void NodeManager::SODReset() {
        // reset SOD sequence to share state again
        sodState = SOD_WAITING_TO_START;
        sodTime = 0;
}

void NodeManager::showNodes(Print *stream) {
  IPAddress myIp = EXNetwork::getMyIPAddress();
  char myIpStr[16];
  snprintf(myIpStr, sizeof(myIpStr), "%d.%d.%d.%d", myIp[0], myIp[1], myIp[2], myIp[3]);
  StringFormatter::send(stream, F("<* Slot 0 [HOST]: %-12s %-15s %S *>\n"),
                        EXNetworkPreferences::getHostName(), myIpStr,
                        localHostOnline ? F("ONLINE") : F("OFFLINE"));
  for (uint8_t s = 1; s < nextPeerSlot; s++) {
    for (OtherNode * node = firstOtherNode; node != nullptr; node = node->next) {
      if (node->slot == s) {
        unsigned long ageSec = node->lastSeenMs ? (millis() - node->lastSeenMs) / 1000UL : 0;
        uint32_t expected = computeLocalStateHash(node->slot);
        uint16_t expLo = (uint16_t)(expected & 0x7FFF);
        uint16_t expHi = (uint16_t)((expected >> 15) & 0x7FFF);
        if (expLo == 0 && expHi == 0) expLo = 1;
        const FSH *syncState = (node->hashLo == 0 && node->hashHi == 0) ? F("WAIT")
          : (expLo == node->hashLo && expHi == node->hashHi) ? F("SYNCED")
          : (node->resyncAttempts > 2) ? F("SYNC FAILED") : F("MISMATCH");
        StringFormatter::send(stream, F("<* Slot %u [PEER]: %-12s %-15s %S (%ds) %S *>\n"),
                              node->slot,
                              node->name[0] ? node->name : "unknown",
                              node->ipAddress[0] ? node->ipAddress : "-",
                              node->online ? F("ONLINE") : F("OFFLINE"),
                              (int)ageSec, syncState);
        break;
      }
    }
  }
}

void NodeManager::onResyncRequest(const char *name) {
  if (!enabled || sodState != SOD_DONE || !name || strcmp(name, EXNetworkPreferences::getHostName()) != 0) return;
  sodState = SOD_SHARE_TURNOUTS;
  sodTime = 0;
}
