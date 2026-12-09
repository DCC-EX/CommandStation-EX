/*
 *  © 2024, Chris Harlow. All rights reserved.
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

/* This file contains HAL() compatible create calls for various Adafruit GFX displays 
 many of which are untested.
 */

#ifndef IO_ADAFRUITGFX_H
#define IO_ADAFRUITGFX_H

#include "SSD1306Ascii.h"

// ssd1306 and sh1106 displays use dcc-ex code as the Adafruit drivers are incompatible with I2Cmanager
class SSD1306 {
  public:
    static void create(uint16_t displayNumber, I2CAddress i2cAddress) {
      auto tft = new SSD1306AsciiWire(i2cAddress, 128, 64);
      new Display(tft, displayNumber);
    }
  };

class SH1106 {
  public:
    static void create(uint16_t displayNumber, I2CAddress i2cAddress) {
      auto tft = new SSD1306AsciiWire(i2cAddress, 132, 64);
      new Display(tft, displayNumber);
    }
};


#if __has_include(<Adafruit_GFX.h>)

#include "GFXGeneric.h"

// IO interface for Adafruit GFX displays, including support for CheapYellowDeviceV2

#if __has_include(<Adafruit_ST7789.h>)
#include <Adafruit_ST7789.h>

class CheapYellowDeviceV3{
    // CYD Display with single usbc connector
    
    public:
     static void create(uint16_t displayNumber) {
        const uint8_t TFT_CS   = 15;
        const uint8_t TFT_DC    = 2;
        const int     TFT_RST  = -1;
        const uint8_t TFT_BL   = 21;

      auto tftSpi=new SPIClass(HSPI);
      // Allocate display object on heap to persist after function returns
      auto tft = new Adafruit_ST7789(tftSpi, TFT_CS, TFT_DC, TFT_RST);
      tftSpi->begin(14, 12, 13, TFT_CS);
      tft->init(240, 320);        // Initializes full 240x320 GRAM (eliminates the 1/4 red bar)
      tft->invertDisplay(false);   // Required on USB-C CYD ST7789 panels
      tft->setRotation(1);
      new Display(new GFXGeneric(tft, TFT_BL,2), displayNumber);
    }
  };
#endif // __has_include(<Adafruit_ST7789.h>)

#if __has_include(<Adafruit_ST7735.h>)
#include <Adafruit_ST7735.h>
class ST7735 {
  public:
    static void create(uint16_t displayNumber,int8_t cs, int8_t dc, int8_t rst = -1, int8_t bl = 21) {
      auto tft = new Adafruit_ST7735(cs, dc, rst);
      tft->initR(INITR_BLACKTAB); // Initialize the display
      new Display(new GFXGeneric(tft, bl, 2), displayNumber);
    }
};
#endif

#if __has_include(<Adafruit_ST7789.h>)
#include <Adafruit_ST7789.h>
class ST7789 {
  public:
    static void create(uint16_t displayNumber,int8_t cs, int8_t dc, int8_t rst = -1, int8_t bl = 21) {
      auto tft = new Adafruit_ST7789(cs, dc, rst);
      tft->init(240, 320); // Initialize the display with standard dimensions
      new Display(new GFXGeneric(tft, bl, 2), displayNumber);
    }
  };
#endif


#if __has_include(<Adafruit_ILI9341.h>)
#include <Adafruit_ILI9341.h>
class ILI9341 {
  public:
    static void create(uint16_t displayNumber,int8_t cs, int8_t dc, int8_t rst = -1, int8_t bl = 21) {
      auto tft = new Adafruit_ILI9341(cs, dc, rst);
      // ILI9341 auto-detects resolution (typically 240x320)
      new Display(new GFXGeneric(tft, bl, 2), displayNumber);
    }
};
#endif

#endif // __has_include(<Adafruit_GFX.h>)
#endif // IO_ADAFRUITGFX_H
