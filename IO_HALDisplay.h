/*
 *  © 2024-6, Paul Antoine
 *  © 2023, Neil McKechnie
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

/* 
 * This driver provides a more immediate interface into the OLED display
 * than the one installed through the config.h file.  When an LCD(...) call
 * is made, the text is output immediately to the specified display line,
 * without waiting for the next 2.5 second refresh.  However, if the line 
 * specified is off the screen then the text in the bottom line will be 
 * overwritten.  There is however a special case that if line 255 is specified, 
 * the existing text will scroll up and the new line added to the bottom
 * line of the screen.
 * 
 * 
 * Valid width and height are 128x32 (SSD1306 controller), 
 * 128x64 (SSD1306) and 132x64 (SH1106).  The driver uses
 * a 5x7 character set in a 6x8 pixel cell.
 * 
 * OR
 * 
 *    HALDisplay<LiquidCrystal>::create(address, width, height);
 * 
 * where address is the I2C address of the LCD display (0x27 typically),
 * width is the width in characters (16 or 20 typically),
 * and height is the height in characters (2 or 4 typically).
 *
 * OR in myAutomation.h:
 *
 *    HAL(ST7789, cs, dc, rst, width, height, rotation, textSize, backlight, active)
 *    HAL(ST7789, displayNo, cs, dc, rst, width, height, rotation, textSize, backlight, active)
 *
 * where width and height are the native pixel dimensions before rotation.
 */


#ifndef IO_HALDisplay_H
#define IO_HALDisplay_H

#include "IODevice.h"
#include "DisplayDevice.h"
#include "SSD1306Ascii.h"
#include "LiquidCrystal_I2C.h"
#if __has_include(<Adafruit_GFX.h>) && __has_include(<Adafruit_ST7789.h>)
#include "Display.h"
#include "ST7789Display.h"
#endif
#include "version.h"

typedef SSD1306AsciiWire OLED;
typedef LiquidCrystal_I2C LiquidCrystal; 

template <class T> 
class HALDisplay : public IODevice, public Display {
  
public:
  //  Static function to handle "HALDisplay::create(...)" calls.
  static void create(I2CAddress i2cAddress, int width, int height) {
    create(0, i2cAddress, width, height);
  } 
  static void create(uint8_t displayNo, I2CAddress i2cAddress, int width, int height) {
    if (checkNoOverlap(displayNo, i2cAddress)) new HALDisplay(displayNo, i2cAddress, width, height);
  } 

protected:
  // Constructor
  HALDisplay(uint8_t displayNo, I2CAddress i2cAddress, int width, int height) 
  : Display(new T(i2cAddress, width, height), displayNo) {
    _I2CAddress = i2cAddress;
    // Add device to list of HAL devices (not necessary but allows
    // status to be displayed using <D HAL SHOW> and device to be
    // reinitialised using <D HAL RESET>).
    IODevice::addDevice(this);
  }
   
  // Display information about the device.
  void _display() {
    DIAG(F("HALDisplay %d configured on addr %s"), _displayNo, _I2CAddress.toString());
  }
    
};

#if __has_include(<Adafruit_GFX.h>) && __has_include(<Adafruit_ST7789.h>)

class ST7789 {
public:
  static void create(int8_t cs, int8_t dc, int8_t rst,
                     uint16_t width, uint16_t height,
                     uint8_t rotation = 0, uint8_t textSize = 2,
                     int8_t backlightPin = -1,
                     uint8_t backlightActiveLevel = HIGH) {
    create(0, cs, dc, rst, width, height, rotation, textSize,
           backlightPin, backlightActiveLevel);
  }

  static void create(uint8_t displayNo, int8_t cs, int8_t dc, int8_t rst,
                     uint16_t width, uint16_t height,
                     uint8_t rotation, uint8_t textSize,
                     int8_t backlightPin,
                     uint8_t backlightActiveLevel) {
    DisplayInterface *display = new Display(
      new ST7789Display(cs, dc, rst, width, height, rotation, textSize,
                        backlightPin, backlightActiveLevel),
      displayNo);
     display->begin();
  }
};

#endif // Adafruit ST7789 library available

#endif // IO_HALDisplay_H
