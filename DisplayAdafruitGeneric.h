// generic adafruit gfx based lcd/oled 


#ifndef DisplayAdafruitGeneric_H
#define DisplayAdafruitGeneric_H

#if __has_include(<Adafruit_GFX.h>)

#include "SPI.h"

#include <Arduino.h>
#include "Display.h"
#include "DisplayDevice.h"
#include <Adafruit_GFX.h>

class DisplayAdafruitGeneric : public DisplayDevice {
public:
  DisplayAdafruitGeneric(Adafruit_GFX *gfx, int16_t backLightPin) : _gfx(gfx), backLightPin(backLightPin) { 
    pinMode(backLightPin, OUTPUT);
    digitalWrite(backLightPin, HIGH);
    // Calculate the maximum number of rows and columns based on the font size
    _textSize = 2;
    _gfx->setTextSize(_textSize); // Set the text size to 2
    _fontHeight = 8 * _textSize;  // actual font height is 8 * textSize
    _fontWidth = 6 * _textSize;   // actual font width is 6 * textSize
    _maxRow = gfx->height() / _fontHeight;
    _maxColumn = gfx->width() / _fontWidth;
  }

  bool begin()  {
    // Initialize the display if needed
    return true;
  }

  void clearNative()  {
    DIAG("AF clearNative");
    _gfx->fillScreen(_defaultBackgroundColour);
    digitalWrite(backLightPin, HIGH);
  }

  void setRowNative(uint8_t row)  {
    DIAG("AF setRow %d at y=%d" ,row, row * _fontHeight);
    
    // Set the cursor to the beginning of the specified row
    _writeBackgroundColour = _defaultBackgroundColour;
    _writeTextColour = _defaultTextColour;
    _gfx->setTextColor(_defaultTextColour, _defaultBackgroundColour);
    _underlined=false;
    _gfx->fillRect(0, row * _fontHeight, _gfx->width(), _fontHeight, _defaultBackgroundColour);
    _gfx->setCursor(0, row * _fontHeight); // Ensure cursor is at the start of the row
  }

  size_t writeNativeText(const char * text, size_t length)  {
    char debug[length+1];
    strncpy(debug, text, length);
    debug[length] = '\0';
    DIAG("AF writeNativeText%c fg=0x%04X bg=0x%04X %s", _underlined ? 'U' : ' ', _writeTextColour, _writeBackgroundColour, debug);
    // Ensure text color is set before writing
    _gfx->setTextColor(_writeTextColour, _writeBackgroundColour);
    if (_underlined) {
        // remember where we are
      auto xpos=_gfx->getCursorX();
      auto ypos=_gfx->getCursorY();
      auto yline = ypos + _fontHeight - 1;
      _gfx->write(text, length);
      // go back and underline the character just printed
      auto xline = _gfx->getCursorX();  // x after char drawn
      _gfx->drawLine(xpos, yline, xline , yline, _writeTextColour);
      // reset ypos moved by drawline
      _gfx->setCursor(_gfx->getCursorX(), ypos);
    }
    else _gfx->write(text, length);
    delayMicroseconds(1); // small delay to ensure text is written before next operation
    digitalWrite(backLightPin, HIGH);
    return length;
  }

  void writeForegroundColour(uint16_t rgb565)  {
    DIAG("AF writeForegroundColour 0x%04X", rgb565);
    _writeTextColour = rgb565;
    _gfx->setTextColor(_writeTextColour, _writeBackgroundColour);
  }

  void writeBackgroundColour(uint16_t rgb565)  {
    DIAG("AF writeBackgroundColour 0x%04X", rgb565);
    _writeBackgroundColour = rgb565;
    _gfx->setTextColor(_writeTextColour, _writeBackgroundColour);
  }

  void writeUnderline(bool underline)  {
    _underlined = underline;
  }

  bool isBusy()  {
    return false;
  }

  uint16_t getNumRows()  {
    return _maxRow;
  }

  uint16_t getNumCols()  {
    return _maxColumn;
  }

private:
  Adafruit_GFX *_gfx;
  uint8_t _textSize = 2;
  uint16_t _defaultBackgroundColour = 0x0f0f;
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

#if __has_include(<Adafruit_ST7735.h>)
#include <Adafruit_ST7735.h>
class ST7735 {
  public:
    static void create(uint16_t displayNumber,int8_t cs, int8_t dc, int8_t rst = -1) {
      new Display(new DisplayAdafruitGeneric( new Adafruit_ST7735(cs, dc, rst),21),displayNumber);
    }
};
#endif

#if __has_include(<Adafruit_ST7789.h>)
#include <Adafruit_ST7789.h>
class ST7789 {
  public:
    static void create(uint16_t displayNumber,int8_t cs, int8_t dc, int8_t rst = -1) {
      new Display(new DisplayAdafruitGeneric( new Adafruit_ST7789(cs, dc, rst),21),displayNumber);
    }
  };
#endif

#if __has_include(<Adafruit_SSD1306.h>)
#include <Adafruit_SSD1306.h>
class SSD1306 {
  public:
    static void create(uint16_t displayNumber,int8_t rst = -1) {
      new Display(new DisplayAdafruitGeneric( new Adafruit_SSD1306(rst),21),displayNumber);
    }
};
#endif

#if __has_include(<Adafruit_ILI9341.h>)
#include <Adafruit_ILI9341.h>
class ILI9341 {
  public:
    static void create(uint16_t displayNumber,int8_t cs, int8_t dc, int8_t rst = -1) {
      new Display(new DisplayAdafruitGeneric( new Adafruit_ILI9341(cs, dc, rst),21),displayNumber);
    }
};


class CheapYellowDevice {
    // CYD Display Pins
    static const int TFT_CS   = 15;
    static const int TFT_DC    = 2;
    static const int TFT_RST  = -1;
    static const int TFT_BL   = 21;
    
    public:
     static void create(uint16_t displayNumber) {
        auto tftSpi=new SPIClass(HSPI);
        // Create HSPI instance for the display
      
        
         pinMode(TFT_BL, OUTPUT);
         digitalWrite(TFT_BL, HIGH);

         // 2. Start HSPI on CYD's display pins (SCLK, MISO, MOSI, CS)
         tftSpi->begin(14, 12, 13, TFT_CS);

         // Allocate display object on heap to persist after function returns
        Adafruit_ILI9341 *tft = new Adafruit_ILI9341(tftSpi, TFT_DC, TFT_CS, TFT_RST);

         DIAG("CheapYellowDevice initialized");

        // 3. Initialize display (optional: pass SPI frequency like 40000000)
        tft->begin(40000000);
        tft->invertDisplay(true);
        tft->setRotation(1);
        tft->fillScreen(ILI9341_RED);
        delay(5000);
       new Display(new DisplayAdafruitGeneric(tft,TFT_BL), displayNumber);
    }
};

#endif

#if __has_include(<Adafruit_ST7789.h>)
#include <Adafruit_ST7789.h>
class CheapYellowDeviceV2{
    // CYD Display Pins
    static const uint8_t TFT_CS   = 15;
    static const uint8_t TFT_DC    = 2;
    static const int     TFT_RST  = -1;
    static const uint8_t TFT_BL   = 21;
    
    public:
     static void create(uint16_t displayNumber) {
      auto tftSpi=new SPIClass(HSPI);
      // Allocate display object on heap to persist after function returns
      auto tft = new Adafruit_ST7789(tftSpi, TFT_CS, TFT_DC, TFT_RST);
      tftSpi->begin(14, 12, 13, TFT_CS);


      // 3. Initialize display (optional: pass SPI frequency like 40000000)
      tft->init(240, 320);        // Initializes full 240x320 GRAM (eliminates the 1/4 red bar)
      tft->invertDisplay(false);   // Required on USB-C CYD ST7789 panels
      tft->setRotation(1);
      
      tft->fillScreen(ST77XX_YELLOW);
      tft->setCursor(0, 0);
      tft->setTextColor(ST77XX_WHITE, ST77XX_BLACK);
      tft->setTextSize(2);
      tft->print("DCC-EX starting\nCheapYellowDevice v2\nSCREEN ");
      tft->print(displayNumber);
      new Display(new DisplayAdafruitGeneric(tft, TFT_BL), displayNumber);
      DIAG("CheapYellowDeviceV2 initialized for screen %D", displayNumber);
    }
  };
#endif

#endif // has include gfx
#endif // DisplayAdafruitGeneric_H