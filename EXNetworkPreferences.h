/*
 *  © 2026 Chris Harlow
 *  © 2026 Herb Morton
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

#ifndef EXNetworkPreferences_h
#define EXNetworkPreferences_h
#include <Arduino.h>
#include "SystemPreferences.h"

class EXNetworkPreferences {
public:
  static bool load();
  static void saveSTA(const char *_ssid, const char *_password, bool sticky);
  static void saveAP(const char *_ssid, const char *_password, byte _channel, bool _hidden);
  static void saveHostName(const char *_hostname);
  static void saveThrottleNode(bool throttleNode);
  static void saveNodeGroup(byte nodeGroup);
  static void enableEthernet(bool enable);
  static void clear();
  static void enable(bool enable);
  static void enableWifiBoth(bool enable);
  static bool getWifiBoth();
  static bool getThrottleNode();
  static bool getEnabled();
  static bool getEthernetEnabled();
  static const char *getSsidSTA();
  static const char *getPasswordSTA();
  static const char *getSsidAP();
  static const char *getPasswordAP();
  static const char *getHostName();
  static byte getChannelAP();
  static bool getHiddenAP();
  static void dump(Print * stream);
  
  static byte getNodeGroup();
private:
  static char tempssidSTA[32];
  static char tempPasswordSTA[64];
};
#endif //EXNetworkPreferences_h
