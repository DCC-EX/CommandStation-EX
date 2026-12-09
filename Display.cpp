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

// CAUTION: the device dependent parts of this class are created in the .ini
// using LCD_Implementation.h

/* The strategy for drawing the screen is as follows.
 *  1) There are a variable number of rows of text to be displayed.
 *  2) Blank rows of text are ignored.
 *  3) If there are less non-blank rows than screen lines,
 *     then all of the rows are displayed, with the rest of the
 *     screen being blank.
 *  4) If there are more non-blank rows than screen lines,
 *     then a scrolling strategy is adopted so that, on each screen
 *     refresh, a different subset of the rows is presented.
 *  5) On each entry into loop2(), a single character is sent to the 
 *     screenThis spreads the onerous work of updating the screen
 *     and ensures that other loop() functions in the application are
 *     not held up significantly.
 * 
 *  TODO: Implement scroll mode selection.
 *  The scroll mode is selected by defining SCROLLMODE as 0, 1 or 2
 *  in the config.h.
 *  #define SCROLLMODE 0 is scroll continuous (fill screen if poss),
 *  #define SCROLLMODE 1 is by page (alternate between pages),
 *  #define SCROLLMODE 2 is by row (move up 1 row at a time).

 */

#include "Display.h"
#include "NodeManager.h"
#include "version.h"

Display* Display::firstDisplay = nullptr;
Display* Display::nextToLoop = nullptr;

int16_t DisplayRow::countDisplayablCharacters() {
  int16_t count = 0;
  bool inBacktick = false;
  auto text=buffer;
  while (*text) {
    if (*text == '`') inBacktick = !inBacktick;
    else if (!inBacktick) count++;
    text++;
  }
  return count;
}

void Display::setRow(int16_t displayNo,int16_t row, const char * text) {
  if (row<0 || row>=MAX_CHARACTER_ROWS) return;
  for (auto d = firstDisplay; d != nullptr; d = d->nextDisplay) {
    if (d->_displayNo == displayNo) d->setRow(row,text);
  }
}

void Display::setRow(int16_t rowNumber, const char * text) {
      auto r=row[rowNumber];
      if (!r) {
        if (text[0] == '\0') return; // Don't create a row for empty text
        r = new DisplayRow();
        row[rowNumber] = r;
      }
      
      if (text[0]=='\0' && r->buffer[0] == '\0') return; // Don't update if both are empty

      // this row may affect other rows scrolling if it changes to/from empty
      bool mayChangeScroll= (r->buffer[0] == '\0' && text[0] != '\0') 
                         || (r->buffer[0] != '\0' && text[0] == '\0');

      
      r->setRow(text,_deviceDriver->getNumCols());
      r->renderedInSlot=-1; // this row always needs re-rendering

      // kill slot rendering for all following rows, as this may have chenged the scroll state
      if (mayChangeScroll)
        for (int i = rowNumber; i < MAX_CHARACTER_ROWS; i++)
          if (row[i]) row[i]->renderedInSlot = -1;
    }

void DisplayRow::setRow(const char * text, int16_t driverWidth) {
      strncpy(buffer, text, MAX_CHARACTER_COLS);
      buffer[MAX_CHARACTER_COLS] = '\0'; // Ensure null termination
      displayableCharacterCount = countDisplayablCharacters();
      if (displayableCharacterCount > driverWidth)
        tickerIndent = driverWidth-1;
      else tickerIndent = 0;
}

// Constructor - allocates device driver.
Display::Display(DisplayDevice *deviceDriver, uint16_t displayNo, std::function<void()> flushFunction) {
  _deviceDriver = deviceDriver;
  _flushFunction = flushFunction;
  // Get device dimensions in characters (e.g. 16x2).
  nextDisplay = firstDisplay;
  firstDisplay = this;
  for(int i=0;i<MAX_CHARACTER_ROWS;i++) row[i] = nullptr;
  _displayNo = displayNo;
  _deviceDriver->begin();
  _deviceDriver->clearNative();
  if (_flushFunction) _flushFunction();  // Flush the cleared screen to display
  tickerMillis = millis();
  if (displayNo == 0) {
    setRow(0,"DCC-EX v" VERSION );
    setRow(1,"Lic GPLv3");
  }
  DIAG("Display initialized: d=%d w=%d", displayNo, _deviceDriver->getNumCols());
}

void Display::shareNodesToCS() {
  for (auto d = firstDisplay; d != nullptr; d = d->nextDisplay)
    d->shareNodeToCS();
}

void Display::shareNodeToCS() {
  if (_displayNo==0 && StringFormatter::alternativeScreen0==0) return;

  for (int i = 0; i < MAX_CHARACTER_ROWS; i++) {
    auto r=row[i];
    if (!r) continue;
    if (r->buffer[0] == '\0') continue;  // Skip empty rows
    auto displayForNodes = _displayNo;
    auto rowForNodes = i;
    if (displayForNodes==0) {
      rowForNodes+=StringFormatter::alternativeScreen0RowOffset;
      displayForNodes=StringFormatter::alternativeScreen0; // for node screen sharing
    } 
    NodeManager::cast(F("<@ %d %d \"%s\">"), displayForNodes, rowForNodes, r->buffer );
  }
}

unsigned long Display::tickerMillis = 0;

// On normal loop entries, loop will only make one output request on each
// entry, to avoid blocking while waiting for the I2C.
void Display::loop() {
  auto currentMillis = millis();

  // handle the ticker changes by adjusting the ticker indent for scrolling text
  if (currentMillis - tickerMillis > 400) {
    tickerMillis = currentMillis;
    for (auto d=firstDisplay; d != nullptr; d = d->nextDisplay) d->tick();
  }

  if (nextToLoop) nextToLoop=nextToLoop->nextDisplay; 
  else nextToLoop=firstDisplay; 
  if (nextToLoop) nextToLoop->loop2();
}

void Display::tick() {
  auto width=_deviceDriver->getNumCols();
  for (int i = 0; i < MAX_CHARACTER_ROWS; i++) {
    auto r = row[i];
    if (r) r->tick(width);
  }
  if (_changes) {
    _changes = false;
    if (_flushFunction) _flushFunction();
  }
}

void DisplayRow::tick(int16_t width) {
  if (displayableCharacterCount > width) {
    tickerIndent--;
    // when the entire text has scrolled of the left side, 
    // reset the ticker indent to start scrolling from the right side again
    if (tickerIndent <= - displayableCharacterCount) tickerIndent = width;
    renderedInSlot = -1; 
  }
}

void Display::loop2() {
    
  if (_deviceDriver->isBusy()) return;

  if (bufferPointer) { 
      // write the next character from the current buffer
      bufferIndex=emitBuffer(bufferPointer, bufferIndex,runningTicker);
      if (bufferIndex >=0) return; // continue on next call
      bufferPointer=nullptr; // will be replaceed later
    }
  
  slot++;
  
  if (slot >= _deviceDriver->getNumRows()) {
    // screen full... go back to first slot
    slot=0;
    rowCurrent = -1;  // scroll mode TODO
  }
  
    
  // find next non blank row to display
  for (rowCurrent = rowCurrent+1 ; rowCurrent < MAX_CHARACTER_ROWS ; rowCurrent++) {
    auto r=row[rowCurrent];
    if (!r) continue;
    if (r->buffer[0]) {
      if (r->renderedInSlot == slot) {// skip rows already rendered in a slot
        setBufferPointer(nullptr,0);
        return; // next loop will pick next slot
      }
      r->renderedInSlot = slot;
      setBufferPointer(r->buffer, r->tickerIndent);
       _deviceDriver->setRowNative(slot);  // Set position for display
      // DIAG(F("Display::render s=%d r=%d"), slot, rowCurrent);
      return; // found a non-blank row, exit loop
    }
  }
  // no non-blank rows found
  // clear any previously written slots beyond the current one
  for (auto blankSlot=slot; blankSlot<firstTrailingBlankSlot && blankSlot < _deviceDriver->getNumRows(); blankSlot++) {
    _deviceDriver->setRowNative(blankSlot);  // Set position for display
  }
  firstTrailingBlankSlot=slot;
  setBufferPointer(nullptr,0);  // loop continues in next slot
  slot=_deviceDriver->getNumRows();
  return;
}

/* 
  The following code block is for handling different scroll modes and updating the display accordingly.
  It is currently commented out and serves as a reference for scroll behavior.

  unsigned long currentMillis = millis();
  // See if we're in the time between updates
    if ((currentMillis - lastScrollTime) < DISPLAY_SCROLL_TIME)
      return;

          // Last slot on screen written, so get ready for next screen update.
#if SCROLLMODE==0
          // Scrollmode 0 scrolls continuously.  If the rows fit on the screen,
          // then restart at row 0, but otherwise continue with the row
          // after the last one displayed.
          if (countNonBlankRows() <= numScreenRows)
            rowCurrent = 0;
          rowFirst = rowCurrent;
#elif SCROLLMODE==1
          // Scrollmode 1 scrolls by page, so if the last page has just completed then
          // next time restart with row 0.
          if (noMoreRowsToDisplay) 
            rowFirst = rowCurrent = 0;
#else
          // Scrollmode 2 scrolls by row.  If the rows don't fit on the screen,
          // then start one row further on next time.  If they do fit, then 
          // show them in order and start next page at row 0.
          if (countNonBlankRows() <= numScreenRows) {
            rowFirst = rowCurrent = 0;
          } else {
            // Find first non-blank row after the previous first row
            rowCurrent = rowFirst;
            do {
              moveToNextRow();
            } while (isCurrentRowBlank());
            rowFirst = rowCurrent;
          }
#endif
          noMoreRowsToDisplay = false;
          slot = 0;
          _deviceDriver->setRowNative(slot);  // Set position for display
          return NULL;
        }
      }
    }
  } while (force);
  lastScrollTime = currentMillis;

*/

void Display::setBufferPointer(const char * buffer, int16_t tickerIndent) {
  bufferPointer = buffer;
  runningTicker = tickerIndent;
  // DIAG(F("setBufferPointer: d=%d s=%d r=%d \"%s\""), _displayNo, slot,rowCurrent, buffer);
  bufferIndex = -1; // trigger start of buffer emission
  }
  
byte Display::unhex(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return 0xFF;  // Invalid hex digit
}

uint16_t Display::_convertRGBtoRGB565(int32_t rgb888) {
  uint8_t r = rgb888 >> 16;
  uint8_t g = (rgb888 >> 8) & 0xFF;
  uint8_t b = rgb888 & 0xFF;
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

const char blanks[] =
                        "        " "        " "        " "        "
                        "        " "        " "        " "        "
                        ;

int16_t Display::emitBuffer(const char * buffer, int16_t position, int16_t indent) {

  // this function emits a buffer to the display as text chunks to minimize
  // driver write calls. Trailing spaces on each chunk are omitted.

  // position indicates the starting position in the buffer to emit from.
  // so first call for a buffer should be at position 0... 
  // returns position for next call or -1 for end of buffer (or width of display reached)

  // The indent is the number of spaces to insert before the actual buffer content.
  // Positive indent adds spaces, negative indent skips characters in the buffer.
  // this allows for tickertape style scrolling of text across the display.

  const int32_t defaultForeground = 0xFFFFFF; // default foreground colour white
  const int32_t defaultBackground = 0x000000; // default background colour black
  const int32_t colourUnchanged = 0xFF000000;
  
    
  if (position==-1) {
    // Initialize emission state for new buffer
    emitColumnCount = 0;
    emitState = NORMAL;
    emitUnderline = false;
    emitHorizontalLine = false;
    _deviceDriver->writeForegroundColour(_convertRGBtoRGB565(defaultForeground));
    _deviceDriver->writeBackgroundColour(_convertRGBtoRGB565(defaultBackground));
    _deviceDriver->writeUnderline(emitUnderline);
    pendingTextPosition = 0;
    position=0; // and carry on from the start of the buffer
  }
  
  // positive indent is how many spaces before the actual buffer content starts
  // negative indent is how many characters to skip before starting the buffer content

  if  (position==0) {

    if (indent>0) {
      // write blanks until we reach the indent or the end of the display width
      // ie.. ticker text appearing from right side of display 
      tout(1,blanks,indent);
      emitColumnCount+=indent;
      if (indent >= _deviceDriver->getNumCols()) return -1;
    }

    if (indent < 0) {
      // we must ignore the first -indent output characters in the buffer
      // ie, ticker text already partially scrolled off the left of the display
      emitColumnCount= indent; // skip negative indent characters
    }
  }

  int32_t colour = 0; // colour building area for parsing escape sequences
  
    
  for (; ; position++) {
    char c = buffer[position];
    if (!c) {
        // End of buffer reached - emit any pending text
        if (position > pendingTextPosition) {
          tout(2,&buffer[pendingTextPosition], position - pendingTextPosition);
        }
        // emit spaces to end of display width
        auto padlength = _deviceDriver->getNumCols() - emitColumnCount;
        if (padlength > 0) {
          _deviceDriver->writeUnderline(false);
          tout(3, blanks, padlength);
        }
        return -1; // end of buffer
    }
   
    switch (emitState) {
      case NORMAL:
        if (c == '`') { // Escape character
          emitState = START_ESCAPE;
          // Emit any collected plaintext before starting escape sequence
          if (position > pendingTextPosition) {
            tout(4, &buffer[pendingTextPosition], position - pendingTextPosition);
            pendingTextPosition=MAX_MSG_SIZE+1; // nothing pending
          }
          if (emitColumnCount >= _deviceDriver->getNumCols()) return -1;
          break;
        } 
        // non escape char - accumulate in chunk
        if (emitColumnCount < 0) {
          // Character is tickertaped off the left side, skip it
          pendingTextPosition = position + 1;
          emitColumnCount++;
          break;
        } 

          emitColumnCount++;
          if (emitColumnCount >= _deviceDriver->getNumCols()) {
            // Display full - emit accumulated chunk and stop
            if (position >= pendingTextPosition) {
              tout(5,&buffer[pendingTextPosition], position - pendingTextPosition + 1);
              pendingTextPosition=MAX_MSG_SIZE+1; // nothing pending
            }
            return -1;
          }
        break; // accumulate more chars into this chunk
 
      case START_ESCAPE:
        
        if (c == '`') {
          // Found end of escape pattern
          emitState = NORMAL;
          pendingTextPosition = position + 1;
          break;
        }

        if (c == '#') {
          colour=colourUnchanged;  // default colour marker 
          emitState = BUILD_FOREGROUND;
          break;
        }
        if (c == '/') {
          colour=colourUnchanged;  // default colour marker 
          emitState = BUILD_BACKGROUND;
          break;
        }

        if (c == '_') {
          emitUnderline=!emitUnderline;
          _deviceDriver->writeUnderline(emitUnderline); // tell driver underline state
          break;
        }
        if (c == '-') {
          emitHorizontalLine=!emitHorizontalLine;
          break;
        }
        
        // other chars inside escape are ignored for now
        break;

      case BUILD_FOREGROUND:
      case BUILD_BACKGROUND:
        { 
          auto hex4 = unhex(c);
          if (hex4 <= 0x0f) {
            colour = (colour << 4) | hex4;
            break;
          }
          // end of colour detected at first non-hex character
          if (emitState == BUILD_FOREGROUND) {
            if (colour==colourUnchanged) colour=defaultForeground; // revert to default if unchanged
            _deviceDriver->writeForegroundColour(_convertRGBtoRGB565(colour)); // tell driver foreground colour
          }
          else {
            if (colour==colourUnchanged) colour=defaultBackground; // revert to default if unchanged
            _deviceDriver->writeBackgroundColour(_convertRGBtoRGB565(colour)); // tell driver background colour
          }
          
          emitState = START_ESCAPE;
          position--; // check again from same place
        }
       break;
    }
  }
}

void Display::tout(uint8_t reason,const char * text,uint8_t length) { 
  if (false) {
    uint8_t buffer[length+1];
    memcpy(buffer, text, length);
    buffer[length] = '\0';
    DIAG(F("Display::tout(%d) \"%s\""), reason,buffer);
  }
  _deviceDriver->writeNativeText(text, length);
  _changes = true;
  }
