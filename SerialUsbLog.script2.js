const oledScreens = new Map();

function positionOLEDscreens() {
  const logEl = document.getElementById('log');
  if (!logEl || !logEl.parentNode) return;

  const rect = logEl.getBoundingClientRect();
  const parentRect = logEl.parentNode.getBoundingClientRect();
  const bottomOffset = rect.bottom - parentRect.top;
  let topOffset = rect.top - parentRect.top;

  const screens = Array.from(oledScreens.entries())
    .sort(([a], [b]) => a - b);
  for (const [, screen] of screens) {
    screen.wrapper.style.top = topOffset + 'px';
    screen.wrapper.style.right = '30px';
    screen.wrapper.style.width = 'auto';
    screen.wrapper.style.height = 'auto';
    screen.frame.style.maxHeight = Math.max(0, bottomOffset - topOffset) + 'px';
    screen.frame.style.overflowY = 'auto';

    if (screen.frame.style.display !== 'none') {
      topOffset += screen.wrapper.offsetHeight + 10;
    }
  }
}

window.addEventListener('resize', positionOLEDscreens);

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
    }
    
    oledScreens.set(screenNum, {
      frame: frame,
      contentDiv: contentDiv,
      wrapper: wrapper,
      rows: new Map()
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
  screen.contentDiv.textContent = sortedRows.map(([, text]) => text).join('\n');
  
  // Hide frame if no rows
  screen.frame.style.display = sortedRows.length > 0 ? 'block' : 'none';
  
  // Sync all screen widths to match the widest one
  syncOLEDWidths();
  screen.frame.style.display = sortedRows.length > 0 ? 'block' : 'none';
  positionOLEDscreens();
  requestAnimationFrame(positionOLEDscreens);
}

function formatLogChunkWithWallClock(text, nowMsHeader, fetchEpochMs) {
  if (nowMsHeader === null) return text;
  const nowMod = parseInt(nowMsHeader, 10) % 100000000;
  if (Number.isNaN(nowMod)) return text;
  const pad = (n, w = 2) => String(n).padStart(w, '0');
  return text.replace(/^\[(\d{5,8})\]/gm, (_, msStr) => {
    let delta = nowMod - parseInt(msStr, 10);
    if (delta < 0) delta += 100000000;
    const d = new Date(fetchEpochMs - delta);
    return `[${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}.${pad(d.getMilliseconds(), 3)}]`;
  });
}

let pendingLine = '';
async function sendCommandNow(raw) {
  let cmd = raw.trim();
  if (!cmd) return;
  if (cmd[0] !== '<') cmd = '<' + cmd + '>';
  try {
    await fetch('/parse', {
      method: 'POST',
      headers: { 'Content-Type': 'text/plain' },
      body: cmd,
      cache: 'no-store'
    });
  } catch (e) {
    stat.textContent = 'send failed';
  }
}

let inFlight = false;
async function tick(){
let timer = null;
try{
if(!inFlight && !paused && logEl.selectionStart===logEl.selectionEnd){
  inFlight = true;
  const chunk=2048;
  const uri='/log?from='+seq+'&chunk='+chunk;
  console.log("Fetching URI:", uri);
  const ctrl = new AbortController();
  timer = setTimeout(() => ctrl.abort(), 3000);
  const r= await fetch( uri,{ cache:'no-store', signal: ctrl.signal });
  if(r.ok){
    const t=await r.text();
    const nowMs=r.headers.get('X-Now-Ms');
    const fetchEpochMs=Date.now();
    const nxt=r.headers.get('X-Next-Seq');
    if(nxt !== null) {
			const nextSeq = parseInt(nxt,10);
				if(nextSeq < seq) {
					pendingLine = '';
					buf += '\n- - - - - Reset - - - - -\n';
				}
      seq = nextSeq;
      }
    if(t && t.length){
			const combined = pendingLine + t;
			const lastNl = combined.lastIndexOf('\n');
			pendingLine = lastNl >= 0 ? combined.slice(lastNl + 1) : combined;
			const completeText = lastNl >= 0 ? combined.slice(0, lastNl + 1) : '';
      // Scan for <@ lines and call OLED function
      const lines=completeText.split('\n');
      for(const line of lines){
        if(line.includes('<@')){
          const match=line.match(/\[\d+\]<@\s+(\d+)\s+(\d+)\s+"(.*)"/);
          if(match){
            OLED(parseInt(match[1]), parseInt(match[2]), match[3]);
          }
        }
      }

      if (completeText) buf+=formatLogChunkWithWallClock(completeText, nowMs, fetchEpochMs);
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
}finally{
if (timer) clearTimeout(timer);
inFlight = false;
}
setTimeout(tick, 400);
}
window.setNodeHostName = function(nvsHostName) {
  const addr = window.location.hostname || window.location.host || "";
  const label = (nvsHostName && nvsHostName.trim()) ? nvsHostName.trim() : "DCC-EX";
  if (addr && addr.toLowerCase() !== label.toLowerCase()) {
    if (showHostName) showHostName.textContent = label + " (" + addr + ")";
    document.title = label + " (" + addr + ")";
  } else {
    if (showHostName) showHostName.textContent = label;
    document.title = label;
  }
};
logEl.addEventListener('copy', () => {
  setTimeout(() => { logEl.selectionStart = logEl.selectionEnd; }, 50);
});
window.setNodeHostName("");
tick();
