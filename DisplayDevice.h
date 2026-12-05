/*
 *  © 2021 Neil McKechnie
 *  © 2021,2026 Chris Harlow
 *  All rights reserved.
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
#ifndef DisplayDevice_h
#define DisplayDevice_h

#include <Arduino.h>


// Hardware drivers that drive displays (LCD, OLED etc) implement this intertface. 
// They provide the low-level operations for clearing the display, setting the cursor position, writing characters, and optionally handling formatting like colours and underlines.

class DisplayDevice {
public:
  virtual bool begin() { return true; }
  virtual void clearNative() = 0;
  virtual void setRowNative(uint8_t line) = 0;
  virtual size_t writeNativeText(const char * text, size_t length) = 0;
  virtual void writeForegroundColour(uint16_t rgb565) {
    (void)rgb565;
    // Ignore by default when the display does not support formatting
  }
  virtual void writeBackgroundColour(uint16_t rgb565) {
    (void)rgb565;
    // Ignore by default when the display does not support formatting
  }
  virtual void writeUnderline(bool underline) {
    (void)underline;
    // Ignore by default when the display does not support formatting
  }
  virtual bool isBusy() = 0;
  virtual uint16_t getNumRows() = 0;
  virtual uint16_t getNumCols() = 0;
};
#endif
