/*
 *  © 2026, Paul M. Antoine
 *  © 2021, Chris Harlow, Neil McKechnie. All rights reserved.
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
  

// This file implements a setup for screens in config.h defines.
// This method is deprecated.. displays are best setup with HAL statements 
// in EXRAIL.
// This file creates a setupDisplaysFromOldStyleDefines() function for use by the .ino
// It is not designed to be used anywhere else.
// Multiple screens may be set up as display 0 if you choose, they will be
// kept in sync but may have very different hardware characteristics.
  
#if defined(OLED_DRIVER)
    #include "SSD1306Ascii.h"
#endif    
  
#if defined(LCD_DRIVER)
   #include "LiquidCrystal_I2C.h"
#endif

#if defined(ST7789_DRIVER)
  #include "ST7789Display.h"
#endif

void setupDisplaysFromOldStyleDefines() {

#if defined(OLED_DRIVER)
    new Display(new SSD1306AsciiWire(OLED_DRIVER),0);
#endif    
  
#if defined(LCD_DRIVER)
    new Display(new LiquidCrystal_I2C(LCD_DRIVER),0);
#endif

#if defined(ST7789_DRIVER)
   new Display(new ST7789Display(ST7789_DRIVER),0);
#endif
}
#endif // DISPLAY_IMPLEMENTATION_H
