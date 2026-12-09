/*
 *  © 2025 Harald Barth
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
#ifdef ARDUINO_ARCH_ESP32
#include "DCCDecoder.h"
#include "LocoSlot.h"
#include "DCCEXParser.h"
#include "DIAG.h"
#include "DCC.h"

bool DCCDecoder::parse(DCCPacket &p) {
  if (!active)
    return false;
  const byte DECODER_MOBILE = 1;
  const byte DECODER_ACCESSORY = 2;
  byte decoderType = 0; // use 0 as none
  byte *d = p.data();
  byte *instr = 0;      // will be set to point to the instruction part of the DCC packet (instr[0] to instr[n])
  uint16_t addr;        // will be set to decoder addr (long/shor mobile or accessory) 
  bool locoInfoChanged = false;

  if (d[0] ==  0B11111111) {  // Idle packet
    return false;
  }
  // do not bother with packets that are too short
  // or too long anyway
  if (p.len() < 3 || p.len() > 6) {
    return false;
  }
  // CRC verification here
  byte checksum = 0;
  for (byte n = 0; n < p.len(); n++)
    checksum ^= d[n];
  if (checksum) {  // Result should be zero, if not it's an error!
    if (Diag::SNIFFER) {
      DIAG(F("Checksum error:"));
      p.print();
    }
    return false;
  }

/*
  Serial.print("< ");
  for(int n=0; n<8; n++) {
    Serial.print(d[0]&(1<<n)?"1":"0");
  }
  Serial.println(" >");
*/
  if (bitRead(d[0],7) == 0) { // bit7 == 0 => loco short addr
    decoderType = DECODER_MOBILE;
    instr = d+1;
    addr = d[0];
  } else {
    if (bitRead(d[0],6) == 1) { // bit7 == 1 and bit6 == 1 => loco long addr
      decoderType = DECODER_MOBILE;
      instr = d+2;
      addr = 256 * (d[0] & 0B00111111) + d[1];
    } else { // bit7 == 1 and bit 6 == 0
      decoderType = DECODER_ACCESSORY;
      instr = d+1;
      addr = d[0] &  0B00111111;
    }
  }
  if (decoderType == DECODER_MOBILE) {
    if (addr == 0) { // do not care about loco addr 0 broadcasts
      return false;
    }
    switch (instr[0] & 0xE0) {
    case 0x20: // 001x-xxxx Extended commands
      if (instr[0] == 0B00111111) { // 128 speed steps
	if ((locoInfoChanged = updateLoco(addr, instr[1])) == true) {
	  byte speed = instr[1] & 0B01111111;
	  byte direction = instr[1] & 0B10000000;
	  DCC::setThrottle(addr, speed, direction);
	  //DIAG(F("UPDATE"));
	  // send speed change to DCCEX here
	}
      }
      break;
    case 0x40: // 010x-xxxx 28 (or 14 step) speed we assume 28
    case 0x60: // 011x-xxxx
      if ((locoInfoChanged = updateLoco(addr, instr[0] & 0B00111111)) == true) {
	byte speed = instr[0] & 0B00001111; // first only look at 4 bits
	if (speed > 1) {               // neither stop nor emergency stop, recalculate speed
	  speed = ((instr[0] & 0B00001111) << 1) + bitRead(instr[0], 4); // reshuffle bits
	  speed = (speed - 3) * 9/2;
	}
	byte direction = instr[0] & 0B00100000;
	DCC::setThrottle(addr, speed, direction);
      }
      break;
    case 0x80: // 100x-xxxx Function group 1
      if ((locoInfoChanged = updateFunc(addr, instr[0], 1)) == true) {
	byte normalized = (instr[0] << 1 & 0x1e) | (instr[0] >> 4 & 0x01);
	DCCEXParser::funcmap(addr, normalized, 0, 4);
      }
      break;
    case 0xA0: // 101x-xxxx Function group 3 and 2
    {
      byte low, high;
      if (bitRead(instr[0], 4)) {
	low = 5;
	high = 8;
      } else {
	low = 9;
	high = 12;
      }
      if ((locoInfoChanged = updateFunc(addr, instr[0], low)) == true) {
	DCCEXParser::funcmap(addr, instr[0], low, high);
      }
    }
    break;
    case 0xC0: // 110x-xxxx Extended (here are functions F13 and up
      switch (instr[0] & 0B00011111) {
      case 0B00011110:  // F13-F20 Function Control
	if ((locoInfoChanged = updateFunc(addr, instr[1], 13)) == true) {
	  DCCEXParser::funcmap(addr, instr[1], 13, 16);
	}
        // updateFunc handles only the 4 low bits as that is the most common case
	if ((locoInfoChanged = updateFunc(addr, instr[1]>>4, 17)) == true) {
	  DCCEXParser::funcmap(addr, instr[1]>>4, 17, 20); // adjust instr[1] to align with pos 17
	}
      break;
      case 0B00011111:  // F21-F28 Function Control
	if ((locoInfoChanged = updateFunc(addr, instr[1], 21)) == true) {
	  DCCEXParser::funcmap(addr, instr[1], 21, 24);
	}
        // updateFunc handles only the 4 low bits as that is the most common case
	if ((locoInfoChanged = updateFunc(addr, instr[1]>>4, 25)) == true) {
	  DCCEXParser::funcmap(addr, instr[1]>>4, 25, 28); // adjust instr[1] to align with pos 25
	}
	break;
	/* do that later
      case 0B00011000:  // F29-F36 Function Control
	break;
      case 0B00011001:  // F37-F44 Function Control
	break;
      case 0B00011010:  // F45-F52 Function Control
	break;
      case 0B00011011:  // F53-F60 Function Control
	break;
      case 0B00011100:  // F61-F68 Function Control
	break;
	*/
      }
      break;
    case 0xE0: // 111x-xxxx Config vars (POM CV instructions)
    {
      if (p.len() >= 4) {
        byte operation = instr[0] & 0xFC;
        uint16_t cv = (((uint16_t)(instr[0] & 0x03) << 8) | instr[1]) + 1;

        switch (operation) {
        case 0xE4: // Read CV byte on main
          if (Diag::SNIFFER)
            DIAG(F("POM read loco=%d cv=%d"), addr, cv);
          DCCQueue::scheduleDCCPacket(d, p.len()-1, 2, addr);
          locoInfoChanged = true;
          break;
        case 0xE8: // Write CV bit on main
          if (p.len() >= 5) {
            byte bitData = instr[2];
            byte bitNumber = bitData & 0x07;
            bool bitValue = bitData & 0x08;
            if (Diag::SNIFFER)
              DIAG(F("POM bit loco=%d cv=%d bit=%d value=%d"), addr, cv, bitNumber, bitValue);
            DCCQueue::scheduleDCCPacket(d, p.len()-1, 4, addr);
            locoInfoChanged = true;
          }
          break;
        case 0xEC: // Write CV byte on main
          if (p.len() >= 5) {
            byte value = instr[2];
            if (Diag::SNIFFER)
              DIAG(F("POM write loco=%d cv=%d value=%d"), addr, cv, value);
            DCCQueue::scheduleDCCPacket(d, p.len()-1, 4, addr);
            locoInfoChanged = true;
          }
          break;
        }
      }
      break;
    }
    }
    return locoInfoChanged;
  }
  if (decoderType == DECODER_ACCESSORY) {
      if (instr[0] & 0B10000000) {  // Basic Accessory
	addr = (((~instr[0]) & 0B01110000) << 2) + addr;
	byte port = (instr[0] & 0B00000110) >> 1;
	byte activate = (instr[0] & 0B00001000) >> 3;
	byte coil = (instr[0] & 0B00000001);
	// all accessory PoM packets are of length 6 and otherwise identical to the ordinary accessory packets
	// which are of length 3. According to RCN 214 this is the only difference, so we need to filter
	if (p.len() == 3) {
	  locoInfoChanged = true;
	  //DIAG(F("HL=%d LL=%d C=%d A=%d"), addr, port, coil, activate);
	  DCC::setAccessory(addr, port, coil, activate);
	}
#ifdef DEBUG_POM_ACC
	if (p.len() == 6) {
	  uint16_t cv = ((d[2] & 0B00000011) << 8) + d[3] + 1;
	  uint16_t val = d[4];
	  DIAG(F("Accessory POM: HL=%d LL=%d LIN=%d C=0=%d A=1=%d CV=%d VAL=%d"), addr, port, (addr-1)*4 + port + 1, coil, activate, cv, val);
	}
#endif //DEBUG_POM_ACC
      } else { // Accessory Extended NMRA spec, do we need to decode this?
	/*
	addr = (addr << 5) +
	  ((instr[0] & 0B01110000) >> 2) +
	  ((instr[0] & 0B00000110) >> 1);
	*/
      }
    return locoInfoChanged;
  }
  return false;
}

// returns false only if loco existed but nothing was changed
bool DCCDecoder::updateLoco(uint16_t loco, byte speedCode) {
  if (loco==0) return true; // its a broadcast
  
  // determine speed reg for this loco
  auto slot=LocoSlot::getSlot(loco, true);
  if (speedCode == slot->getSnifferSpeedCode()) {
    return false; // nothing changed
  }

  slot->setSnifferSpeedCode(speedCode);
  return true; // loco speed changed
  
}

bool DCCDecoder::updateFunc(uint16_t loco, byte func, int shift) {
  unsigned long previous;
  unsigned long newfunc;
  auto slot= LocoSlot::getSlot(loco, true);
  previous=slot->getSnifferFunctions();
  newfunc=previous;
  if(shift == 1) { // special case for light
    newfunc &= ~1UL;
    newfunc |= ((func & 0B10000) >> 4);
  }
  newfunc &= ~(0B1111UL << shift);
  newfunc |=  ((func & 0B1111) << shift);

  if (newfunc == previous) return false; // nothing changed
  slot->setSnifferFunctions(newfunc);
  return true;
}

#endif // ARDUINO_ARCH_ESP32
