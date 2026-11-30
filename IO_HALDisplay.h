/*
 *  © 2021, Neil McKechnie. All rights reserved.
 *  Updated for CommandStation-EX by Paul Antoine, 2026.
 *  Cleaned for HAL() support of old template create by Chris Harlow 2026
 *  
 *  This file is part of DCC++EX API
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

#ifndef IO_HALDisplay_H
#define IO_HALDisplay_H

#include "IODevice.h"
#include "Display.h"
#include "SSD1306Ascii.h"
#include "LiquidCrystal_I2C.h"
#include "version.h"


// Small HAL wrapper for a Display device so that it
// can be seen by <D HAL SHOW>
class HALDisplay2: public IODevice {
  private:
    Display *displayPtr;
  public:
    HALDisplay2( I2CAddress addr, Display * display) {
      displayPtr=display;
      _I2CAddress = addr;
      IODevice::addDevice(this);
      _display();
    };
 
  void _display() override { 
    DIAG(F("HALDisplay %d configured on %s"), displayPtr->getDisplayNo(), _I2CAddress.toString());
  }
};


// Template class for simple HAL Display devices
// required for old code/doc compatibility
// eg HAL(HalDisplay<OLED>,add, width, height)
typedef SSD1306AsciiWire OLED;
typedef LiquidCrystal_I2C LiquidCrystal;

template <class T> 
class HALDisplay {
  
public:
  // Static factory method
  static void create(I2CAddress i2cAddress, int width, int height) {
    create(0, i2cAddress, width, height);
  } 
  
  static void create(uint8_t displayNo, I2CAddress i2cAddress, int width, int height) {
    if (IODevice::checkNoOverlap(0, 1, i2cAddress)) {
      new HALDisplay2(i2cAddress, new Display(new T(i2cAddress, width, height), displayNo ));
    }
  } 
};

#endif // IO_HALDisplay_H
