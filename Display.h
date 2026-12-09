/*
 *  © 2026, Paul M. Antoine
 *  © 2021,2026 Chris Harlow, Neil McKechnie. All rights reserved.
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
#ifndef Display_h
#define Display_h
#include <Arduino.h>
#include <functional>
#include "defines.h"
#include "DisplayDevice.h"

// Allow maximum message length to be overridden from config.h
#if !defined(MAX_MSG_SIZE)
#define MAX_MSG_SIZE 200 
#endif
#define MAX_CHARACTER_COLS MAX_MSG_SIZE
#if !defined (MAX_CHARACTER_ROWS)
  #if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_STM32)
    static const int MAX_CHARACTER_ROWS = 17;
  #else
    static const int MAX_CHARACTER_ROWS = 8;
  #endif
#endif

// Set default scroll mode (overridable in config.h)
#if !defined(SCROLLMODE) 
#define SCROLLMODE 1
#endif

class DisplayRow {
public:
  void setRow(const char * text,int16_t driverWidth);
  void tick(int16_t width);
  int16_t countDisplayablCharacters();
  
  char buffer[MAX_CHARACTER_COLS+1];
  byte displayableCharacterCount;
  int16_t tickerIndent;
  int16_t renderedInSlot=-1;
};


class Display  {
public:
  Display(DisplayDevice *deviceDriver, uint16_t displayNo, std::function<void()> flushFunction = nullptr);
  static void loop();
  static void shareNodesToCS();
  static void setRow(int16_t displayNo,int16_t row, const char * text);
  int16_t getDisplayNo() { return _displayNo; }
  

protected:
private:  

  static Display * firstDisplay;
  static Display * nextToLoop;
  void setRow(int16_t row, const char * text);
  int16_t _displayNo;
  Display *nextDisplay = nullptr;
  DisplayDevice *_deviceDriver;
  static unsigned long tickerMillis;
  void tick();
  void loop2();
  void shareNodeToCS();
  unsigned long lastScrollTime = 0;
  int16_t slot = -1;
  int16_t rowFirst = 0;
  int16_t rowCurrent = -1;
  const char* bufferPointer = 0;
  int16_t bufferIndex = 0;
  int16_t runningTicker;  
  std::function<void()> _flushFunction = nullptr;
  bool _changes = false;
  int16_t firstTrailingBlankSlot=0;
  int16_t pendingTextPosition;
  DisplayRow * row[MAX_CHARACTER_ROWS];

  int16_t emitBuffer(const char * buffer, int16_t position,int16_t indent);
  uint16_t _convertRGBtoRGB565(int32_t rgb888);
  void tout(uint8_t reason,const char * text,uint8_t length);
  byte unhex(char c);
  enum EmitBufferState {
    NORMAL,
    START_ESCAPE,
    BUILD_FOREGROUND,
    BUILD_BACKGROUND
  };
  EmitBufferState emitState;
  bool emitUnderline=false;
  bool emitHorizontalLine=false;
  int16_t emitColumnCount;

  void setBufferPointer(const char * buffer, int16_t tickerIndent);
};

#endif
