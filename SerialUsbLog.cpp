/*
 *  © 2026 Chris Harlow
 *  © 2026 Paul M. Antoine
 *  © 2026 Herb Morton
 *  All rights reserved.
 *
 *  This file is part of DCC-EX CommandStation-EX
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
 * SerialUsbLog.cpp
 *
 * This code acts as a serial output log collector.
 * This is pointed to by defines.h as the USB_SERIAL object so that the remainder
 * of the code does not have to be aware of the difference.
 *
 * All output to the serial log is collected in a rolling buffer that can be:
 *  - dumped as a one-shot stream (streamOut)
 *  - or streamed incrementally via a lightweight HTTP endpoint
 *
 * ESP32 Web UI improvements:
 *  - Small HTML “console” page at "/" (no giant page reloads)
 *  - Incremental log feed at "/log?from=<seq>&chunk=<n>
 *  - Nicer UX: Follow (tail) behaviour only when user is at bottom, Pause/Resume,
 *    Wrap toggle, Clear, Copy, simple Filter.
 *
 * Notes:
 *  - For incremental output, the buffer includes < > & chars as plain text
 */

#include "defines.h"

#include "Arduino.h"
#include "DIAG.h"
#include "EXNetwork.h"
#include "SerialUsbLog.h"
#include "StringBuffer.h"
#include "DCCEXParser.h"
#include "NVSTable.h"
#include "EXNetworkPreferences.h"
#include "EXNetwork.h"
#include "Roster.h"
#include "SystemPreferences.h"
#include "NodeManager.h"


// Log buffer size. You you have RAM to spare on these devices, so feel free to bump this.
  // Keep it sensible; very large buffers make /dump and filter operations heavier.
	#ifndef LOG_BUFFER
	#if defined(ARDUINO_ARCH_ESP32)
		#define LOG_BUFFER 16384
	#else
		#define LOG_BUFFER 8192
	#endif
	#endif

  // Maximum bytes returned per /log request (upper safety bound)
  #ifndef LOG_CHUNK_MAX
	#if defined(ETHERNET_CS_PIN)
		#define LOG_CHUNK_MAX 1000
	#else
		#define LOG_CHUNK_MAX 2048
	#endif
	#endif

// Global instance
SerialUsbLog SerialLog(LOG_BUFFER);
StringBuffer dummyClient(2048); // buffering client for response construction

#ifdef HAS_EXNETWORK
// --------------------------- Small helpers (ESP32 only) ---------------------------

static inline bool startsWithNoCase(const String& s, const char* prefix) {
  int n = (int)strlen(prefix);
  if ((int)s.length() < n) return false;
  for (int i = 0; i < n; i++) {
    char a = s[i];
    char b = prefix[i];
    if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
    if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
    if (a != b) return false;
  }
  return true;
}

static String urlPathOnly(const String& uri) {
  int q = uri.indexOf('?');
  return (q >= 0) ? uri.substring(0, q) : uri;
}

static String queryParamRaw(const String& uri, const char* key, String defaultValue) {
  int q = uri.indexOf('?');
  if (q < 0) return defaultValue;

  String qs = uri.substring(q + 1);
  String k = String(key) + "=";

  int p = qs.indexOf(k);
  if (p < 0) return defaultValue;

  int vStart = p + k.length();
  int amp = qs.indexOf('&', vStart);
  String v = (amp >= 0) ? qs.substring(vStart, amp) : qs.substring(vStart);

  v.trim();
  if (!v.length()) return defaultValue;
  return v;
}
static int queryParamInt(const String& uri, const char* key, int defaultValue) {
  String v = queryParamRaw(uri, key, "");
  if (v.length() == 0) return defaultValue;
  return v.toInt();
}

static String uriDecode(const String& str) {
  String result;
  for (unsigned int i = 0; i < str.length(); i++) {
    if (str[i] == '%' && i + 2 < str.length()) {
      // hex decode: %20 → space, %2B → +
      char hex[3] = { str[i+1], str[i+2], 0 };
      char c = (char)strtol(hex, NULL, 16);
      result += c;
      i += 2;
    } else if (str[i] == '+') {
      result += ' ';
    } else {
      result += str[i];
    }
  }
  return result;
}

static String queryParamString(const String& uri, const char* key, String defaultValue) {
  String v = queryParamRaw(uri, key, "");
  if (v.length() == 0) return defaultValue;
  return uriDecode(v);
}

static void drainHttpHeaders(Client& client) {
  // Read until blank line. Keep it short to avoid blocking too long.
  uint32_t start = millis();
  while (client.connected() && (millis() - start) < 50) {
    String line = client.readStringUntil('\n');
    if (line.length() == 0 || line == "\r") break;
  }
}

static inline void finishHttpClient(Client& client) {
#if defined(ETHERNET_CS_PIN)
  if (client) {
    client.flush();
  }
#endif
  client.stop();
}
#endif // HAS_EXNETWORK

/**
 * Constructor
 * @param len Maximum length of the log buffer
 */
SerialUsbLog::SerialUsbLog(const uint16_t len) {
  _bufferSize = len;
  _buffer = new byte[len];
  _pos_write = 0;
  _overflow = false;
  // Monotonic write sequence counter (increments per byte stored into the ring).
  _seq_write = 0;
  _timestampPending = true; // first write will trigger timestamp

#ifdef HAS_EXNETWORK
  // Add static pages to the log page list
  #define _PAGE(href,name,displayName ...) \
  extern const unsigned char name##_gz[]; \
  extern const unsigned int name##_gz_len; \
  new LogPage(href, name##_gz, name##_gz_len, "" displayName);

    _PAGE("/style.css",SerialUsbLog_style_css)
    _PAGE("/script1.js",SerialUsbLog_script1_js)
    _PAGE("/script2.js",SerialUsbLog_script2_js)
    _PAGE("/script3.js",SerialUsbLog_script3_js)
    _PAGE("/favicon.ico",SerialUsbLog_favicon_ico)
    _PAGE("/",SerialUsbLog_html)

    // config dialog sub-pages 
    _PAGE("/EXNetworkPreferences.html",EXNetworkPreferences_html,"Network Preferences")
    #ifdef MOTOR_SHIELD_TYPE
      _PAGE("/Roster.html",Roster_html,"Roster Editor")
    #endif
#endif  // HAS_EXNETWORK
}

/**
 * Write a single byte to the log buffer and to the underlying serial port.
 */
size_t SerialUsbLog::write(uint8_t b) {
  Serial.write(b);
#if defined(ARDUINO_ARCH_ESP32)
  static portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;
  portENTER_CRITICAL(&logMux);
#endif
  if (_timestampPending) {
    auto timestamp = millis();
    shoveToBuffer('[');
    shoveToBuffer((timestamp / 10000000) % 10 + '0');
    shoveToBuffer((timestamp / 1000000) % 10 + '0');
    shoveToBuffer((timestamp / 100000) % 10 + '0');
    shoveToBuffer((timestamp / 10000) % 10 + '0');
    shoveToBuffer((timestamp /  1000) % 10 + '0');
    shoveToBuffer((timestamp /   100) % 10 + '0');
    shoveToBuffer((timestamp /    10) % 10 + '0');
    shoveToBuffer((timestamp        ) % 10 + '0');
    shoveToBuffer(']');
    _timestampPending = false;
  }
  // Store directly (no translation)
  shoveToBuffer(b);
  _timestampPending = b=='\n';
#if defined(ARDUINO_ARCH_ESP32)
  portEXIT_CRITICAL(&logMux);
#endif
  return 1;
}

/**
 * Internal ring-buffer write (single byte).
 * On ESP32 we guard ring/seq updates with a critical section.
 */
void SerialUsbLog::shoveToBuffer(uint8_t b) {
// #if defined(ARDUINO_ARCH_ESP32)
//   portENTER_CRITICAL(&_mux);
// #endif

  if (_pos_write >= _bufferSize) {
    _overflow = true;
    _pos_write = 0;
  }
  _buffer[_pos_write++] = b;
  _seq_write = _seq_write + 1;

// #if defined(ARDUINO_ARCH_ESP32)
//   portEXIT_CRITICAL(&_mux);
// #endif
}

/**
 * Stream the entire log buffer contents to a target Print stream.
 * This is the legacy one-shot dump of the current ring buffer snapshot.
 */
void SerialUsbLog::streamOut(Print* targetStream) {
  if (targetStream == nullptr) return;

// #if defined(ARDUINO_ARCH_ESP32)
//   portENTER_CRITICAL(&_mux);
// #endif

  if (_overflow) {
    // output from current position to end, then start to current position
    targetStream->write(_buffer + _pos_write, _bufferSize - _pos_write);
    targetStream->write(_buffer, _pos_write);
  } else {
    targetStream->write(_buffer, _pos_write);
  }

// #if defined(ARDUINO_ARCH_ESP32)
//   portEXIT_CRITICAL(&_mux);
// #endif
}

/**
 * Return current write sequence number.
 * (Monotonic counter of bytes written into the ring.)
 */
uint32_t SerialUsbLog::getWriteSeq() const {
  return _seq_write;
}

/**
 * Stream from a given sequence number up to maxBytes (incremental streaming).
 *
 * fromSeq:
 *   - Client's last seen sequence number.
 *   - If too old, we fast-forward to earliest available.
 *
 * nextSeq (out):
 *   - Updated sequence number after streaming.
 *
 * Returns:
 *   - Number of bytes written to targetStream.
 */
size_t SerialUsbLog::streamOutFrom(Print* targetStream, uint32_t fromSeq, size_t maxBytes, uint32_t& nextSeq) {
  if (!targetStream) { nextSeq = fromSeq; return 0; }


  const uint32_t writeSeq = _seq_write;
  const uint32_t earliest = (writeSeq > (uint32_t)_bufferSize) ? (writeSeq - (uint32_t)_bufferSize) : 0;

  uint32_t start = fromSeq;
  if (start < earliest) start = earliest;
  if (start > writeSeq) start = writeSeq;

  uint32_t available = writeSeq - start;
  if (available > (uint32_t)maxBytes) available = (uint32_t)maxBytes;

  for (uint32_t s = 0; s < available; s++) {
    const uint32_t seq = start + s;
    const uint32_t pos = seq % (uint32_t)_bufferSize;
    targetStream->write(_buffer[pos]);
  }

  nextSeq = start + available;


  return (size_t)available;
}

// begin() shim
void SerialUsbLog::begin(unsigned long baud) {
    Serial.flush();
    Serial.begin(baud);
  }


// while(!Serial) shim
bool SerialUsbLog::operator!() const {
  return !Serial;
}

// available() shim
int SerialUsbLog::available() {
  return Serial.available();
}

// read() shim
int SerialUsbLog::read() {
  return Serial.read();
}

// peek() shim
int SerialUsbLog::peek() {
  return Serial.peek();
}

#ifdef HAS_EXNETWORK
const char jsHeader[] PROGMEM = 
  "HTTP/1.1 200 OK\r\n"
  "Content-Type: text/javascript; charset=utf-8\r\n"
  "Cache-Control: no-store\r\n"
  "Connection: close\r\n\r\n"
  ;

LogPage::LogPage(const String& _path, const unsigned char * _data, size_t _len,
    const String& _displayName) 
  : path(_path), displayName(_displayName), content(_data), content_len(_len) {
  
  // pre-calculate the content type based on the file extension
  contentType = "text/html; charset=utf-8";
  cacheControl="no-store";

  if (path.endsWith(".css")) contentType = "text/css; charset=utf-8";
  else if (path.endsWith(".js")) contentType = "text/javascript; charset=utf-8";
  else if (path.endsWith(".ico")) {
    contentType = "image/x-icon";
    cacheControl = "public, max-age=86400";
  }

      next=first;
      first=this;
    }

void LogPage::render(Print* stream) {
  if (stream==nullptr) return;
  
  // Send HTTP headers with gzip encoding
  // Modern browsers will automatically decompress
  stream->print("HTTP/1.1 200 OK\r\n");
  stream->print("Content-Type: ");
  stream->print(contentType);
  stream->print("; charset=utf-8\r\n");
  stream->print("Content-Encoding: gzip\r\n");
  stream->print("Cache-Control: ");
  stream->print(cacheControl);
  stream->print("\r\n");
  stream->print("Connection: close\r\n");
  stream->print("Content-Length: ");
  stream->print(content_len);
  stream->print("\r\n\r\n");
  
  // Send compressed data directly
  for (size_t i = 0; i < content_len; i++) {
      stream->write(pgm_read_byte(&content[i]));
    }
}


LogPage * LogPage::first = nullptr;

/**
 * Lightweight HTTP server loop 
 *
 * Endpoints:
 *  - GET /                : HTML log console (polling)
 *  - GET /log?from=N&chunk=M : returns text/plain chunk and X-Next-Seq header
 */


void SerialUsbLog::loop() {

  static bool started = false;
  if (!started && EXNetwork::isUp()) { 
    started = true;
    return;
  }

  auto client = EXNetwork::acceptWebInput();
  if (!client) return;
  
  // Read request line: "GET /path?... HTTP/1.1"
  String reqLine = client.readStringUntil('\n');
  reqLine.trim();
  if (reqLine.length() == 0) { client.stop(); return; }
  if (Diag::WIFI || Diag::ETHERNET) {
    StringFormatter::send(Serial,F("<* http: %s *>\n"), reqLine.c_str());
  }
  int sp1 = reqLine.indexOf(' ');
  int sp2 = reqLine.indexOf(' ', sp1 + 1);
  if (sp1 < 0 || sp2 < 0) { client.stop(); return; }

  String method = reqLine.substring(0, sp1);
  String uri    = reqLine.substring(sp1 + 1, sp2);
  String path   = urlPathOnly(uri);

  // Drain the rest of the headers to keep the TCP state clean-ish.
  drainHttpHeaders(client);
  
  if (method == "POST" && path == "/savenvs") {
    DIAG(F("POST /savenvs"));
    // Handle POST request to NVSTable save endpoint.
    // Preferred format is id=value pairs, values may be int or string.
    String body = client.readStringUntil(';'); // Read until end of stream // Terminated with ';' by script3.js
    //DIAG(F("POST body: %s"), body.c_str());
    auto headerEnd = body.indexOf("\r\n\r\n");
    if (headerEnd >= 0) {
      body = body.substring(headerEnd + 4); // Skip past headers
    }
    body.trim();
    DIAG(F("POST data: %s"), body.c_str());
    
    // read id=value, id="value" pairs from the full body.
    if (body.indexOf('=') >= 0) {
      char changes[body.length() + 1];
      body.toCharArray(changes, sizeof(changes));
      NVSTable::applyChanges(changes,false);
    }
		client.print(
      "HTTP/1.1 200 OK\r\n"
				"Content-Type: text/plain; charset=utf-8\r\n"
				"Cache-Control: no-store\r\n"
      "Connection: close\r\n\r\n"
    );
    finishHttpClient(client);
    return;
  }

  if (method == "POST" && path == "/parse") {
    String body = client.readStringUntil('>');
    auto headerEnd = body.indexOf("\r\n\r\n");
    if (headerEnd >= 0) body = body.substring(headerEnd + 4);
    body.trim();
    if (body.length() > 0 && body[0] == '<') body += '>';
    DIAG(F("POST /parse %s"), body.c_str());
    DCCEXParser::parse(&USB_SERIAL, body.c_str());
    client.print(
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: text/plain; charset=utf-8\r\n"
      "Cache-Control: no-store\r\n"
      "Connection: close\r\n\r\n"
    );
    finishHttpClient(client);
    return;
  }

  if (method != "GET") {
      client.print(
        "HTTP/1.1 405 Method Not Allowed\r\n"
        "Connection: close\r\n\r\n"
      );
      finishHttpClient(client);
      return;
    }

  // ----------------------------- /log incremental feed -----------------------------
  if (path == "/log") {
    String cmd= queryParamString(uri, "cmd", "");
    if (cmd.length()>0)  DCCEXParser::parse(&USB_SERIAL,cmd.c_str());

    uint32_t from = (uint32_t)queryParamInt(uri, "from", 0);

    int chunk = queryParamInt(uri, "chunk", 1024);
    if (chunk < 64) chunk = 64;
    if (chunk > LOG_CHUNK_MAX) chunk = LOG_CHUNK_MAX;
    
    // Compute next seq (for header) using the same logic as streamOutFrom.
    uint32_t writeSeq = SerialLog.getWriteSeq();
    //uint32_t from = (fromParam < 0) ? writeSeq : (uint32_t)fromParam;
    uint32_t earliest = (writeSeq > (uint32_t)_bufferSize) ? (writeSeq - (uint32_t)_bufferSize) : 0;
    uint32_t start = from;
		bool wrapped = false;
		if (start < earliest) {
			start = earliest;
			wrapped = true;
			// Advance to the start of the next complete line so we never start mid-line
			while (start < writeSeq) {
				uint32_t pos = start % (uint32_t)_bufferSize;
				start++;
				if (_buffer[pos] == '\n') break;
			}
		}
		if (start > writeSeq) start = writeSeq;
    uint32_t avail = writeSeq - start;
    if (avail > (uint32_t)chunk) avail = (uint32_t)chunk;

		// Scan backward from the end of the chunk to align
		// the payload on the last complete newline (\n) without stalling on 1-line packets.
		if (avail > 0) {
			for (uint32_t i = avail; i > 0; i--) {
				uint32_t pos = (start + i - 1) % (uint32_t)_bufferSize;
				if (_buffer[pos] == '\n') {
					avail = i;
					break;
				}
			}
		}

    uint32_t next = start + avail;

    client.print(
			F("HTTP/1.1 200 OK\r\n"
				"Content-Type: text/plain; charset=utf-8\r\n"
				"Cache-Control: no-store\r\n"
				"Connection: close\r\n"
        "X-Now-Ms: "));
    client.print(millis());
    client.print(F("\r\nX-Next-Seq: "));
    client.print(next);
    client.print(F("\r\n\r\n"));

    uint32_t nextSeqOut = from;
    if (wrapped) client.print(F("\n... [log wrapped] ...\n"));
    SerialLog.streamOutFrom(&client, start, (size_t)avail, nextSeqOut);
    finishHttpClient(client);
    return;
  }
  
  if (path == "/configs.js") {
    client.print(jsHeader);
    const char *hostName = EXNetworkPreferences::getHostName();
    if (hostName && hostName[0] != '\0') {
      client.print("if (typeof window.setNodeHostName === 'function') window.setNodeHostName(\"");
      client.print(hostName);
      client.print("\");\n");
    }
    for (auto page = LogPage::first; page != nullptr; page = page->next) {
      if (page->displayName && page->displayName.length() > 0) {
        client.print("addConfig(\"");
        client.print(page->displayName);
        client.print("\", \"");
        client.print(page->path);
        client.print("\");\n");
      }
    }
    for (OtherNode * node = NodeManager::firstOtherNode; node != nullptr; node = node->next) {
      if (node->name[0] != '\0') {
        // window.addNodeMenuItem('Node Name', '192.168.1.100');
        client.print("window.addNodeMenuItem(\"");
        client.print(node->name);
        client.print("\", \"");
        client.print(node->ipAddress);
        client.print("\");\n");
      }
    }
    finishHttpClient(client);
    return;
  }

  if (path == "/nvsValues.js") {
    client.print(jsHeader);
    NVSTable::streamJSArray(&client);
    SystemPreferences::streamSystemPreferenceIds(&client);
    finishHttpClient(client);
    return;
  }

  if (path == "/rosterValues.js") {
    client.print(jsHeader);
    Roster::sendAsJavascript(&client);
    finishHttpClient(client);
    return;
  }

  // try for registered static pages 
  for (auto page = LogPage::first; page != nullptr; page = page->next) {
    // DIAG(F("SerialUsbLog: %s checking page %s"), path.c_str(), page->path.c_str());
    if (path == page->path) {
      // DIAG(F("SerialUsbLog:found"));
      page->render(&client);
      finishHttpClient(client);
      return;
    }
  }
  
  // --------------------------------- 404 ---------------------------------
  DIAG(F("SerialUsbLog: 404 %s"), path.c_str());
  client.print(
    "HTTP/1.1 404 Not Found\r\n"
    "Connection: close\r\n\r\n"
  );
  finishHttpClient(client);
}
#else
  void SerialUsbLog::loop() {}
#endif // HAS_EXNETWORK

// --------------------------- End of SerialUsbLog.cpp ---------------------------
