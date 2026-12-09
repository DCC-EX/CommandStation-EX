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


#if __has_include(<Adafruit_GFX.h>)
#include "GFXGeneric.h"
#include "DIAG.h"

GFXGeneric::GFXGeneric(Adafruit_GFX *gfx, int16_t backLightPin, uint8_t textSize) : _gfx(gfx), _textSize(textSize), backLightPin(backLightPin) { 
    pinMode(backLightPin, OUTPUT);
    digitalWrite(backLightPin, HIGH);
    // Calculate the maximum number of rows and columns based on the actual font size
    _gfx->setTextSize(_textSize);
    
    // Measure the actual width and height of a character using getTextBounds
    int16_t x, y;
    _gfx->getTextBounds("W", 0, 0, &x, &y, &_fontWidth, &_fontHeight);
    
    // getTextBounds returns visible pixels only - add 1 pixel for inter-character spacing
    // This matches Adafruit GFX's standard advance width calculation
    _fontWidth += 1 * _textSize;
    
    DIAG("GFXGeneric DEBUG: gfx->width()=%d gfx->height()=%d", gfx->width(), gfx->height());
    DIAG("GFXGeneric DEBUG: fontWidth (before)=%d fontHeight (before)=%d", _fontWidth - 1*_textSize, _fontHeight);
    
    _maxRow = gfx->height() / _fontHeight;
    _maxColumn = gfx->width() / _fontWidth;

    // Because of a historical off-by-one quirk in Adafruit GFX's font table, you must enable cp437(true) in setup() for those hex codes to match the standard chart:
    _gfx->cp437(true);
    DIAG("GFXGeneric: fontWidth=%d fontHeight=%d maxRow=%d maxColumn=%d", _fontWidth, _fontHeight, _maxRow, _maxColumn);
  }

  bool GFXGeneric::begin()  {
    // Initialize the display if needed
    return true;
  }

  void GFXGeneric::clearNative()  {
   // DIAG("AF clearNative");
    _gfx->fillScreen(_defaultBackgroundColour);
    if (backLightPin) digitalWrite(backLightPin, HIGH); // Ensure backlight is on after clearing
  }

  void GFXGeneric::setRowNative(uint8_t row)  {
   // DIAG("AF setRow %d at y=%d" ,row, row * _fontHeight);
    
    // Set the cursor to the beginning of the specified row
    _writeBackgroundColour = _defaultBackgroundColour;
    _writeTextColour = _defaultTextColour;
    _gfx->setTextColor(_defaultTextColour, _defaultBackgroundColour);
    _underlined=false;
    //_gfx->fillRect(0, row * _fontHeight, _gfx->width(), _fontHeight, _defaultBackgroundColour);
    _gfx->setCursor(0, row * _fontHeight); // Ensure cursor is at the start of the row
  }

  size_t GFXGeneric::writeNativeText(const char * text, size_t length)  {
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
    return length;
  }

  void GFXGeneric::writeForegroundColour(uint16_t rgb565)  {
   // DIAG("AF writeForegroundColour 0x%04X", rgb565);
    _writeTextColour = rgb565;
    _gfx->setTextColor(_writeTextColour, _writeBackgroundColour);
  }

  void GFXGeneric::writeBackgroundColour(uint16_t rgb565)  {
    // DIAG("AF writeBackgroundColour 0x%04X", rgb565);
    _writeBackgroundColour = rgb565;
    _gfx->setTextColor(_writeTextColour, _writeBackgroundColour);
  }

  void GFXGeneric::writeUnderline(bool underline)  {
    _underlined = underline;
  }

  bool GFXGeneric::isBusy()  {
    return false;
  }

  uint16_t GFXGeneric::getNumRows()  {
    return _maxRow;
  }

  uint16_t GFXGeneric   ::getNumCols()  {
    return _maxColumn;
  }



#endif // has include gfx