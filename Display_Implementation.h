/*
 *  © 2026, Paul M. Antoine
 *  © 2021-2026, Chris Harlow, 
 *  © 2021 Neil McKechnie. All rights reserved.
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

////////////////////////////////////////////////////////////////////////////////////
// This implementation is designed to be #included ONLY ONCE in the .ino 
//
// It will create a driver implemntation and a shim class implementation.
// This means that other classes can reference the shim without knowing
// which library is involved.
////////////////////////////////////////////////////////////////////////////////////

#ifndef DISPLAY_IMPLEMENTATION_H
#define DISPLAY_IMPLEMENTATION_H
    
#if defined(OLED_DRIVER)
  #include "IO_HALDisplay.h"
  #include "SSD1306Ascii.h"
#endif    
  
#if defined(LCD_DRIVER)
  #include "IO_HALDisplay.h"
  #include "LiquidCrystal_I2C.h"
#endif

#if defined(ST7789_DRIVER)
  #include "ST7789Display.h"
#endif

void setupDisplaysFromOldStyleDefines() {

#if defined(OLED_DRIVER)
    HALDisplay<SSD1306AsciiWire>::create(0,OLED_DRIVER);
#endif    
  
#if defined(LCD_DRIVER)
    HALDisplay<LiquidCrystal_I2C>::create(0,LCD_DRIVER);
#endif

#if defined(ST7789_DRIVER)
   ST7789Display::create(0,ST7789_DRIVER);
#endif
}
#endif // DISPLAY_IMPLEMENTATION_H
