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
#ifndef NODEMANAGER_H
#define NODEMANAGER_H

#include <Arduino.h>
#include "FSH.h"
#include "StringBuffer.h"
#include "IODevice.h"
#include <IPAddress.h>

#ifndef NODE_OFFLINE_TIMEOUT_MS
#define NODE_OFFLINE_TIMEOUT_MS 135000UL
#endif

class OtherNode {
    public:
        char name[32];
        char ipAddress[16];
        uint16_t hashLo;
        uint16_t hashHi;
        unsigned long lastSeenMs;
        uint8_t resyncAttempts;
        uint8_t slot;
        bool online;
        OtherNode * next;
};

enum SODState: byte {
    SOD_WAITING_TO_START,
    SOD_SHARE_HOSTNAME,
    SOD_NAMES_SHARED,
    SOD_SHARE_TURNOUTS,
    SOD_SHARE_SENSORS,
    SOD_SHARE_SIGNALS,
    SOD_SHARE_TURNTABLES,
    SOD_SHARE_DISPLAYS,
    SOD_BROADCAST_POWER,
    SOD_DONE
};

struct PendingTurnoutCmd {
  uint16_t id;
  uint8_t thrown;
  uint8_t retriesLeft;
  unsigned long nextSendMs;
};

struct PendingSensorCmd {
  VPIN vpin;
  char cmd;
  uint8_t retriesLeft;
  unsigned long nextSendMs;
};
class NodeManager {
    public:
        static void setup(bool enabled);
        static void cast(StringBuffer * writer); 
        static void cast(const FSH* format...);
        static void castVpin(VPIN vpin, int16_t count,int16_t value);
        static void castVpin(VPIN vpin, int16_t count,int16_t value, int16_t param1, int16_t param2);
        static void castSensorChange(char cmd, VPIN vpin);
        static void castTurnoutChange(uint16_t id, bool thrown);
        static void parse(byte * cmd, const IPAddress &senderIP = IPAddress(0, 0, 0, 0));
        static uint8_t getCurrentSenderSlot();
        static bool isSlotOnline(uint8_t slot);
        static void setStatusBaseVpin(int16_t baseVpin, uint16_t maxCount = 0);
        static void setSyncBaseVpin(int16_t baseVpin, uint16_t maxCount = 0);
        static void setNodeScreen(int16_t screenId, uint8_t baseRow = 0);
        static void setOfflineTimeout(unsigned long timeoutMs);
        static void addConfiguredPeers(const char * const *peers, size_t count);

        static void resetAllSync();
        static bool anySyncActive(VPIN baseVpin, uint16_t count = 0);
        static bool anyStatusActive(VPIN baseVpin, uint16_t count = 0);
        static bool isEnabled();
        static OtherNode * firstOtherNode;
        static void shareNodeNameToCS();
        static void addOtherNode(const char * name, const char * ipAddress);
        static void onHeartbeat(const char * name, const char * ipAddress, uint16_t hashLo, uint16_t hashHi);
        static uint32_t computeLocalStateHash(uint8_t ownerSlot = 0);
        static void onResyncRequest(const char *name);
        static void loop();
        static void SODReset();
        static void showNodes(Print *stream);

   private:
        static bool enabled;
        static SODState sodState;
        static unsigned long sodTime;
        static unsigned long nextHeartbeatTime;
        static PendingTurnoutCmd pendingTurnouts[4];
        static PendingSensorCmd pendingSensors[6];
    
};
#endif // NODEMANAGER_H
