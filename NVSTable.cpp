/*
 *  © 2020-2026 Chris Harlow
 *  © 2026 Ross Scanlon
 *  All rights reserved.
 *  
 *  This file is part of DCC-EX API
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

/**********************************************************************

The NVS Table class for DCC-EX Command Station Nodes

**********************************************************************/

#include "NVSTable.h"
#include "DIAG.h"
#include "StringFormatter.h"
#include "StringBuffer.h"


// nvs values are held as a linked list of key-value pairs.
// The key is an int16 end the value may be int16 or char*

class NVSentry {
  public:
    static NVSentry * first;
    static bool savePending;
    NVSentry * next;
    uint16_t nvsNumber;
    int nvsValue;
    char * nvsStringValue;
    bool bootNeeded;
    
    // Find an existing NVS entry by its number
    static NVSentry * find(uint16_t number) {
      for (auto e=first; e ; e = e->next) {
        if (e->nvsNumber == number) return e;
      }
      return nullptr;
    }

    // Remove an NVS entry by number.
    static bool remove(uint16_t number) {
      NVSentry **entry = &first;
      while (*entry) {
        if ((*entry)->nvsNumber == number) {
          NVSentry *removed = *entry;
          *entry = removed->next;
          if (removed->nvsStringValue) {
            free(removed->nvsStringValue);
          }
          delete removed;
          savePending = true;
          return true;
        }
        entry = &(*entry)->next;
      }
      return false;
    }
    
    // Set the numeric value of this NVS entry.
    void set(int value) {
      if (nvsStringValue) {
        free(nvsStringValue);
        nvsStringValue = nullptr;
        savePending=true;
      }
      if (nvsValue != value) {
        nvsValue = value;
        savePending=true;
      }
    }

    // Set the string value of this NVS entry.
void set(const char * value) {
      if (nvsStringValue) {
        free(nvsStringValue);
        nvsStringValue = nullptr;
        savePending=true;
      }
     if (value) {
        nvsStringValue = new char[strlen(value) + 1];
        strcpy(nvsStringValue, value);
        nvsValue=0;
        savePending=true;
      }
     }

    // dump the value as a <C NVS> command
    void dump(Print * stream) {
    if (nvsStringValue)  
         StringFormatter::send(stream,F("<C NVS %3d \"%s\">\n"),nvsNumber, nvsStringValue);
    else StringFormatter::send(stream,F("<C NVS %3d %d>\n"), nvsNumber, nvsValue);
    }
    
    // Save the value to a stream in a format suitable for reloading later.
  void save(Print * stream) {
    if (nvsStringValue) {
      StringFormatter::send(stream, F("%d=\""), nvsNumber);
      for (const char *value = nvsStringValue; *value; ++value) {
        if (*value == '"' || *value == '\\') stream->write('\\');
        stream->write(*value);
      }
      StringFormatter::send(stream, F("\","));
    } else {
      StringFormatter::send(stream, F("%d=%d,"),
         nvsNumber, nvsValue);
    }
  }

  // stream format suitable for web interface
  void streamJSEntry(Print * stream) {
    if (nvsStringValue) {
      StringFormatter::send(stream, F("NVSTable[%d]=\""), nvsNumber);
      for (const char *value = nvsStringValue; *value; ++value) {
        if (*value == '"' || *value == '\\') stream->write('\\');
        stream->write(*value);
      }
      StringFormatter::send(stream, F("\";\n"));
    } else {
      StringFormatter::send(stream, F("NVSTable[%d]=%d;\n"),
         nvsNumber, nvsValue);
    }
    if (bootNeeded) {
      StringFormatter::send(stream, F("NVSBootNeeded[%d]=true;\n"), nvsNumber);
    }
  }
 
    NVSentry(int16_t number)  : nvsNumber(number), nvsValue(0), nvsStringValue(nullptr), bootNeeded(false) {
      next = first;
      first = this;
    }
};

NVSentry * NVSentry::first = nullptr;
bool NVSentry::savePending = false;

static const char EEPROM_HEADER[] = "DCC-EX-NVS";

void NVSTable::save()  {
  StringBuffer buffer(4096); // Create a buffer to hold the serialized NVS data
  for (auto e = NVSentry::first; e; e = e->next) e->save(&buffer);
  DIAG(F("Saving NVS: %s"), buffer.getString());
  save2(buffer.getString());
  NVSentry::savePending = false; // Reset the save pending flag after saving 
}

#ifdef ARDUINO_ARCH_ESP32
#include "Preferences.h"

// Load NVS values from Preferences
void NVSTable::load() {
  Preferences prefs;
  prefs.begin(EEPROM_HEADER, true); // Read-only
  auto savedSize = prefs.getBytesLength("NVSTable");  
  if (savedSize) {
    char buffer[savedSize+1];
    prefs.getBytes("NVSTable", buffer, savedSize);
    buffer[savedSize] = '\0'; // Null-terminate the buffer just in case
    applyChanges(buffer, true); // Load the saved NVS values into the nvs array
  }
  prefs.end();
}

void NVSTable::save2(const char * data) {
  // ESP32 Preferences library requires a key-value pair for each entry, so we will store the entire NVS table as a single byte array under the key "NVSTable".
  Preferences prefs;
  prefs.begin(EEPROM_HEADER, false); // Read-write
  prefs.putBytes("NVSTable", data, strlen(data));
  prefs.end();
}

#else

// STM32 version uses EEPROM to store NVS values string
// But the EEPROM.h is several thousand time slower than  this internal buffered approach
#include "EEPROM.h"
struct eeprom_map {
  uint64_t alignment[0];
  char header[sizeof(EEPROM_HEADER)];
  char data[4000];
  char force_end;
};

void NVSTable::load() {
  (void)EEPROM;   
  eeprom_buffer_fill();
  eeprom_map mapping;
  uint8_t *destPtr = (uint8_t *)&mapping;
  for (uint16_t i = 0; i < sizeof(mapping); i++) {
    destPtr[i] = eeprom_buffered_read_byte(i);
  }
  if (strcmp(mapping.header, EEPROM_HEADER) != 0) {
    DIAG(F("EEPROM header mismatch or not initialized"));
    return;
  }
  applyChanges(mapping.data, true); // Load the saved NVS values into the nvs array  
}

void NVSTable::save2(const char * data)  {
  DIAG(F("Saving NVS to EEPROM: %s"), data);
  eeprom_map mapping;
  strcpy(mapping.header, EEPROM_HEADER);
  strlcpy(mapping.data, data, sizeof(mapping.data));
  mapping.force_end = '\0';
  uint8_t *sourcePtr = (uint8_t *)&mapping;
  uint16_t structSize = sizeof(mapping);

  // Step A: Stage the changes to the internal core array (Zero latency / pure RAM)
  for (uint16_t i = 0; i < structSize; i++) {
    eeprom_buffered_write_byte(i, sourcePtr[i]);
  }
  eeprom_buffer_flush();
  DIAG(F("NVS saved"));
}
 
#endif



bool NVSTable::saveNeeded() {
  return NVSentry::savePending;
}

// SUpport <D NVS> command to show NVS values from DIAG interface
void NVSTable::dump(Print * stream) {
  stream->print(F("<* All non-zero NVS values *>\n"));
  for (auto e=NVSentry::first; e ; e = e->next) e->dump(stream);
}

void NVSTable::dump(Print * stream, uint16_t nvsNumber) {
  auto e = NVSentry::find(nvsNumber);
  if (e) e->dump(stream);
}

void NVSTable::streamJSArray(Print * stream) {
  stream->print(F("NVSTable=[];\nNVSBootNeeded=[];\n"));
   for (auto e=NVSentry::first; e ; e = e->next) e->streamJSEntry(stream);
   stream->print(F("NVSTableBefore=NVSTable.slice();\n"));  
}

void NVSTable::setNVS(uint16_t nvsNumber, int value, bool autosave) {
  if (value == 0) {
    NVSentry::remove(nvsNumber);
    if (autosave && NVSentry::savePending) save();
    return;
  }
  auto e = NVSentry::find(nvsNumber);
  if (!e) {
    e = new NVSentry(nvsNumber);
  }
  e->set(value); // Set the new value
  if (autosave && NVSentry::savePending) save();
}

void NVSTable::setNVS(uint16_t nvsNumber, const char * value, bool autosave) {
  auto e = NVSentry::find(nvsNumber);
  if (!e) {
    if (!value || value[0]=='\0') return; // No need to create an entry for a null or empty string
    e = new NVSentry(nvsNumber);
  }
  e->set(value); // Set the new string value
  if (autosave && NVSentry::savePending) save();
}

bool NVSTable::hasNVS(uint16_t nvsNumber) {
  return NVSentry::find(nvsNumber)!=nullptr;
}

void NVSTable::applyChanges(char * changes,bool fromNewBoot) {
  char *cursor = changes;
  while (*cursor) {
    while (*cursor == ',' || *cursor == ' ' || *cursor == '\t' ||
           *cursor == '\r' || *cursor == '\n') ++cursor;
    if (!*cursor) break;

    uint16_t nvsid = 0;
    while (*cursor >= '0' && *cursor <= '9') {
      nvsid = static_cast<uint16_t>(nvsid * 10 + (*cursor - '0'));
      ++cursor;
    }
    while (*cursor == ' ') ++cursor;
    if (*cursor != '=') {
      while (*cursor && *cursor != ',') ++cursor;
      continue;
    }
    ++cursor;
    while (*cursor == ' ') ++cursor;

    if (*cursor == '"') {
      ++cursor;
      char *value = cursor;
      char *output = cursor;
      while (*cursor) {
        if (*cursor == '\\' && (cursor[1] == '"' || cursor[1] == '\\')) {
          ++cursor;
          *output++ = *cursor++;
        } else if (*cursor == '"') {
          ++cursor;
          break;
        } else {
          *output++ = *cursor++;
        }
      }
      *output = '\0';
      setNVS(nvsid, value, false);
    } else {
      int nvsvalue = 0;
      bool negate = false;
      if (*cursor == '-') {
        negate = true;
        ++cursor;
      }
      while (*cursor >= '0' && *cursor <= '9') {
        nvsvalue = nvsvalue * 10 + (*cursor - '0');
        ++cursor;
      }
      if (negate) nvsvalue = -nvsvalue;
      setNVS(nvsid, nvsvalue, false);
    }

    while (*cursor == ' ') ++cursor;
    if (*cursor == ',') ++cursor;
  }
  if (NVSTable::saveNeeded() && !fromNewBoot) NVSTable::save(); // Save changes if needed and not during boot
}



int NVSTable::getNVS(uint16_t nvsNumber, bool atBoot) {
  auto e=NVSentry::find(nvsNumber);
  if (!e) return 0; // No entry found, return default value of 0
  if (atBoot) e->bootNeeded=true; // Mark this NVS entry as needing to be set during boot  
  return e->nvsValue;
}

int NVSTable::getNVSWithDefault(uint16_t nvsNumber, int defaultValue, bool atBoot) {
  auto e=NVSentry::find(nvsNumber);
  if (!e) return defaultValue; // No entry found, return default value
  if (atBoot) e->bootNeeded=true; // Mark this NVS entry as needing to be set during boot  
  return e->nvsValue;
}

const char * NVSTable::getTextNVS(uint16_t nvsNumber) {
    auto e=NVSentry::find(nvsNumber);
  if (!e) return ""; // No entry found, return default value of 0
  e->bootNeeded=true; // Mark this NVS entry as needing to be set during boot  
  return e->nvsStringValue;
}

// Decode a token into its corresponding NVS value. 
// This identifies EXRAIL type 32-bit tokens which may represnt
// NVS[x]+y or just return y.
// This allows things like DELAY(NVS(6)) DELAY(1000+NVS(6)) or DELAY(1000)  in exrail.
int NVSTable::decodeNVSToken(int token, bool atBoot) {
  
  // Token is an nvs reference if first 2 bits are 01, otherwise it's just a number.
  if ((token & 0xC0000000) != 0x40000000) {
      // this is just a number, not an NVS token, return it as is.
      return token;
  }
  uint16_t nvsNumber = (token >> 16) & 0x3FFF;
  auto addition=(token & 0xFFFF);
  auto e=NVSentry::find(nvsNumber);
  if (!e) return addition; // No entry found, return the addition as the value
  if (atBoot) e->bootNeeded=true; // Mark this NVS entry as needing to be set during boot
  return e->nvsValue+addition;
}
