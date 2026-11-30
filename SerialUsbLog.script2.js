const oledScreens = new Map();

// Parse escape sequences from Display::emitBuffer()
// Format: `#RRGGBB` for foreground, `/RRGGBB` for background, `_` for underline
// Multiple sequences can appear within one escape pair: `#FF0000_/00FF00`
// Escape sequences: `...` where ... can be any combination of #, /, _ commands
function parseDisplayText(text) {
  const container = document.createElement('span');
  let currentSpan = document.createElement('span');
  let currentStyle = {
    foreground: '#FFFFFF',
    background: null,
    underline: false
  };
  
  container.appendChild(currentSpan);
  
  let i = 0;
  while (i < text.length) {
    const char = text[i];
    
    if (char === '`') {
      // Start of escape sequence
      i++;
      
      // Process commands within the escape sequence until closing backtick
      while (i < text.length) {
        if (text[i] === '`') {
          // End of escape sequence
          i++;
          break;
        }
        
        const cmd = text[i];
        i++;
        let styleChanged = false;
        
        if (cmd === '#') {
          // Foreground color - read up to 6 hex digits
          let colorStr = '';
          while (i < text.length && colorStr.length < 6) {
            const hex = text[i];
            if (/[0-9A-Fa-f]/.test(hex)) {
              colorStr += hex;
              i++;
            } else {
              break;
            }
          }
          if (colorStr.length === 6) {
            currentStyle.foreground = '#' + colorStr;
            styleChanged = true;
          } else if (colorStr.length === 0) {
            // Empty = use default
            if (currentStyle.foreground !== '#FFFFFF') {
              currentStyle.foreground = '#FFFFFF';
              styleChanged = true;
            }
          }
        } else if (cmd === '/') {
          // Background color - read up to 6 hex digits
          let colorStr = '';
          while (i < text.length && colorStr.length < 6) {
            const hex = text[i];
            if (/[0-9A-Fa-f]/.test(hex)) {
              colorStr += hex;
              i++;
            } else {
              break;
            }
          }
          if (colorStr.length === 6) {
            currentStyle.background = '#' + colorStr;
            styleChanged = true;
          } else if (colorStr.length === 0) {
            // Empty = use default (no background)
            if (currentStyle.background !== null) {
              currentStyle.background = null;
              styleChanged = true;
            }
          }
        } else if (cmd === '_') {
          // Toggle underline
          currentStyle.underline = !currentStyle.underline;
          styleChanged = true;
        }
        // Note: other characters in escape sequence are ignored (as in Display::emitBuffer)
        
        // If style changed, create a new span with the updated style
        if (styleChanged) {
          currentSpan = document.createElement('span');
          applyStyle(currentSpan, currentStyle);
          container.appendChild(currentSpan);
        }
      }
    } else {
      // Regular character - add to current span
      currentSpan.appendChild(document.createTextNode(char));
      i++;
    }
  }
  
  return container;
}

// Apply current style to a span element
function applyStyle(span, style) {
  span.style.color = style.foreground;
  if (style.background) {
    span.style.backgroundColor = style.background;
  } else {
    span.style.backgroundColor = '';
  }
  if (style.underline) {
    span.style.textDecoration = 'underline';
  } else {
    span.style.textDecoration = '';
  }
}

function syncOLEDWidths() {
  // Find the maximum natural width among all screens
  let maxWidth = 0;
  for (const screen of oledScreens.values()) {
    // Temporarily remove width constraint to measure natural content width
    const originalWidth = screen.frame.style.width;
    const originalMaxWidth = screen.frame.style.maxWidth;
    screen.frame.style.width = 'auto';
    screen.frame.style.maxWidth = 'none';
    
    // Measure the natural width needed
    const naturalWidth = screen.frame.offsetWidth;
    if (naturalWidth > maxWidth) {
      maxWidth = naturalWidth;
    }
    
    // Restore original constraints
    screen.frame.style.width = originalWidth;
    screen.frame.style.maxWidth = originalMaxWidth;
  }
  
  // Apply the maximum width to all screens
  if (maxWidth > 0) {
    for (const screen of oledScreens.values()) {
      screen.frame.style.width = maxWidth + 'px';
      screen.frame.style.maxWidth = 'none';
    }
  }
}

function OLED(screenNum, row, text) {
  // Create screen container if it doesn't exist
  if (!oledScreens.has(screenNum)) {
    const frame = document.createElement('div');
    frame.id = `oled-screen-${screenNum}`;
    frame.className = 'oled-screen-frame';
    
    // Create screen number label (positioned absolutely within frame)
    const screenLabel = document.createElement('div');
    screenLabel.className = 'oled-screen-label';
    screenLabel.textContent = screenNum;
    frame.appendChild(screenLabel);
    
    // Create a content container for the text (separate from label)
    const contentDiv = document.createElement('div');
    contentDiv.id = `oled-screen-${screenNum}-content`;
    contentDiv.className = 'oled-screen-content';
    frame.appendChild(contentDiv);
    
    // Create a wrapper to position both frame and label
    const wrapper = document.createElement('div');
    wrapper.className = 'oled-screen-wrapper';
    wrapper.id = `oled-screen-${screenNum}-wrapper`;
    wrapper.appendChild(frame);
    
    // Position relative to the log textarea
    const logEl = document.getElementById('log');
    if (logEl) {
      logEl.parentNode.style.position = 'relative';
      logEl.parentNode.appendChild(wrapper);
      
      // Position screens over the right side of textarea, stacked vertically
      const updatePosition = () => {
        const rect = logEl.getBoundingClientRect();
        const parentRect = logEl.parentNode.getBoundingClientRect();
        
        // Calculate vertical offset based on screen number and previously positioned screens
        let topOffset = rect.top - parentRect.top;
        for (const [num, screen] of oledScreens) {
          if (num < screenNum) {
            topOffset += screen.wrapper.offsetHeight + 10; // Add height of previous screen + gap
          }
        }
        
        wrapper.style.top = topOffset + 'px';
        wrapper.style.right = '30px';
        wrapper.style.width = 'auto';
        wrapper.style.height = 'auto';
        frame.style.maxHeight = (rect.height - topOffset + (rect.top - parentRect.top)) + 'px';
        frame.style.overflowY = 'auto';
      };
      updatePosition();
      window.addEventListener('resize', updatePosition);
      window.addEventListener('scroll', updatePosition);
    }
    
    oledScreens.set(screenNum, {
      frame: frame,
      contentDiv: contentDiv,
      wrapper: wrapper,
      rows: new Map(),
      updatePosition: null  // Will be set after storing in map
    });
  }
  
  const screen = oledScreens.get(screenNum);
  const rows = screen.rows;
  
  // Store or update the row
  if (text && text.trim()) {
    rows.set(row, text);
  } else {
    rows.delete(row);
  }
  
  // Render only non-empty rows, sorted by row number
  const sortedRows = Array.from(rows.entries()).sort((a, b) => a[0] - b[0]);
  screen.contentDiv.innerHTML = '';
  for (const [, rowText] of sortedRows) {
    if (screen.contentDiv.children.length > 0) {
      screen.contentDiv.appendChild(document.createElement('br'));
    }
    screen.contentDiv.appendChild(parseDisplayText(rowText));
  }
  
  // Hide frame if no rows
  screen.frame.style.display = sortedRows.length > 0 ? 'block' : 'none';
  
  // Recalculate positions of all screens after content changes
  recalculateAllPositions();
  
  // Sync all screen widths to match the widest one
  syncOLEDWidths();
  screen.frame.style.display = sortedRows.length > 0 ? 'block' : 'none';
}

// Recalculate positions of all OLED screens
function recalculateAllPositions() {
  const logEl = document.getElementById('log');
  if (!logEl) return;
  
  const rect = logEl.getBoundingClientRect();
  const parentRect = logEl.parentNode.getBoundingClientRect();
  
  // Sort screens by screen number
  const sortedScreens = Array.from(oledScreens.entries()).sort((a, b) => a[0] - b[0]);
  
  let topOffset = rect.top - parentRect.top;
  for (const [screenNum, screen] of sortedScreens) {
    screen.wrapper.style.top = topOffset + 'px';
    screen.wrapper.style.right = '30px';
    screen.wrapper.style.width = 'auto';
    screen.wrapper.style.height = 'auto';
    screen.frame.style.maxHeight = (rect.height - topOffset + (rect.top - parentRect.top)) + 'px';
    screen.frame.style.overflowY = 'auto';
    
    topOffset += screen.wrapper.offsetHeight + 10; // Add height + gap for next screen
  }
}

async function tick(){
try{
if(!paused && logEl.selectionStart===logEl.selectionEnd){
  const chunk=2048;
  let cmd=cmdWaiting ? cmdInput.value.trim() : '';
  cmdWaiting=false;
  if (cmd.length>0 && cmd[0]!='<') cmd='<' + cmd + '>';
  const cmdpart = cmd.length>0 ? ("&cmd="+encodeURIComponent(cmd)) : "";
  const uri='/log?from='+seq+'&chunk='+chunk+cmdpart;
  console.log("Fetching URI:", uri);
  const r=await fetch(uri,{cache:'no-store'});
  if(r.ok){
    const t=await r.text();
    const nxt=r.headers.get('X-Next-Seq');
    if(nxt !== null) {
        const nextSeq = parseInt(nxt,10);
        if(nextSeq < seq) buf += '\n- - - - -  Reset  - - - - -\n';
        seq = nextSeq;
      }
    if(t && t.length){
      buf+=t;
      
      // Scan for <@ lines and call OLED function
      const lines=t.split('\n');
      for(const line of lines){
        if(line.includes('<@')){
          const match=line.match(/\[\d+\]<@\s+(\d+)\s+(\d+)\s+"(.*)"/);
          if(match){
            OLED(parseInt(match[1]), parseInt(match[2]), match[3]);
          }
        }
      }
      
      logEl.value=applyFilter(buf);
      if(followCb.checked&&!userScrolled) logEl.scrollTop=logEl.scrollHeight;
    }
    stat.textContent=(paused?'paused':'live')+' • seq '+seq+' • '+buf.length+' chars';
  } else {
    stat.textContent='http '+r.status;
  }
} else {
  stat.textContent='paused • seq '+seq+' • '+buf.length+' chars';
}
}catch(e){
stat.textContent='offline';
}
setTimeout(tick, 400);
}
const hostName = window.location.hostname || window.location.host;
if (hostName && hostName!="DCC-EX") {
  showHostName.textContent = "(" + hostName + ")";
  document.title = "DCC-EX " + showHostName.textContent;
}
logEl.addEventListener('copy', () => {
  setTimeout(() => { logEl.selectionStart = logEl.selectionEnd; }, 50);
});
tick();
