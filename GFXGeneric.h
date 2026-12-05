/*
 *  © 2026, Chris Harlow. All rights reserved.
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

// generic adafruit gfx based lcd/oled system  


#ifndef GFXGeneric_H
#define GFXGeneric_H

#if __has_include(<Adafruit_GFX.h>)

#include <Arduino.h>
#include "SPI.h"
#include "DisplayDevice.h"
#include <Adafruit_GFX.h>

class GFXGeneric : public DisplayDevice {
public:
    GFXGeneric(Adafruit_GFX *gfx, int16_t backLightPin, uint8_t textSize = 2);
    bool begin();
    void clearNative();
    void setRowNative(uint8_t row);
    size_t writeNativeText(const char * text, size_t length);
    void writeForegroundColour(uint16_t rgb565);
    void writeBackgroundColour(uint16_t rgb565);
    void writeUnderline(bool underline);
    bool isBusy();
    uint16_t getNumRows();
    uint16_t getNumCols();

private:
  Adafruit_GFX *_gfx;
  uint8_t _textSize = 2;
  uint16_t _defaultBackgroundColour = 0x0000;
  uint16_t _writeBackgroundColour = 0x0000;
  uint16_t _defaultTextColour = 0xFFFF;
  uint16_t _writeTextColour = 0xFFFF;
  uint16_t _fontHeight = 16;
  uint16_t _fontWidth = 12;
  uint16_t _maxRow = 0;
  uint16_t _maxColumn = 0;
  bool _underlined = false;
  uint16_t backLightPin = 0;
};

#endif // has include gfx
#endif // GFXGeneric_H
