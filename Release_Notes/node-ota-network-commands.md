# Node Management, Networking & Ethernet Enhancements

## Summary
This update introduces fixed peer slot pre-assignment, automated node health monitoring with state hash verification, VPIN and display screen integration for node status, unified ESP32/STM32 Ethernet configuration, and improved network teardown/startup stability.

---

## New Commands

### User & Diagnostic Commands
* **`<D NODE SHOW>`**
  Displays the live Node status table in the serial console, listing Slot 0 (`[HOST]`) and all peer slots (`[PEER]`), node names, IP addresses, `ONLINE`/`OFFLINE` state, time since last heartbeat, and state sync status (`WAIT`, `SYNCED`, `MISMATCH`, or `SYNC FAILED`).
* **`<D ETHERNET SHOW>`** *(now supported on ESP32 in addition to STM32)*
  Prints active network preferences, assigned Ethernet/WiFi IP addresses, compiled Ethernet pin mappings, and build environment/branch metadata.
* **`<C NETWORK DEFAULT>`**
  Resets both WiFi and Ethernet preferences in NVS to factory defaults, tears down active network interfaces, and re-initializes the network stack.
* **`<C WIFI BOTH>`** *(ESP32 only)*
  Allows WiFi to run concurrently alongside Ethernet so additional wireless throttles can connect while the Command Station communicates over wired Ethernet. Appends `-t` to the WiFi hostname/mDNS name to avoid mDNS name collisions.
* **`<C NODE RESET_SYNC>`** Resets all `NODE_SYNC_VPIN` virtual sensor flags back to `0` (LOW) after a resync event has been acknowledged.


### Internal Node-to-Node Multicast Commands
* **`<n "name" "ipAddress" hashLo hashHi>`**
  Broadcast every 30 seconds by each node as a heartbeat containing a 30-bit FNV-1a state hash (split into two 15-bit integers) of its owned turnouts, sensors, and shared VPINs.
* **`<R "name">`**
  Targeted resync request automatically sent when a node detects a heartbeat state hash mismatch, prompting the target peer to re-broadcast its current state.

---

## Revised Commands
* **`<C ETHERNET ON>` / `<C ETHERNET OFF>`**
  Now supported on both **ESP32 and STM32** architectures. Uses a dedicated `ethernetEnabled` NVS preference independent of WiFi settings and performs a clean `EXNetwork::teardown()` before `EXNetwork::setup()`.
* **`<C WIFI ...>` Commands (`ON`, `OFF`, `HOSTNAME`, `DEFAULT`, `TEMP`, `AP`, `HIDDENAP`, `"ssid" "pass"`)**
  Now check whether Ethernet is the primary active interface (`!exNetworkUsingEthernet`) before tearing down and restarting the network stack, preventing WiFi configuration changes from interrupting active Ethernet connections.
* **`<C HOSTNAME "hostname">` & `<C NODE ON>`**
  Now explicitly invoke `EXNetwork::teardown()` prior to re-initializing the network stack.
* **`<D ETHERNET ON>` / `<D ETHERNET OFF>`**
  Added explicit console confirmation messages (`Ethernet diagnostics enabled` / `disabled`).

---

## New Configuration Defines

### Node Management & Status (`config.h` / `platformio.ini` / `myAutomation.h`)
  Commands have been updated for use in myAutomation.h
* **`NODE_PEERS`**
  Pre-assigns peer node names to fixed slots starting at Slot 1 (Slot 0 is reserved for the local host) at boot before peers come online.
  * `myAutomation.h`: `NODE_PEERS("NodeA", "NodeB")`
  * `config.h`: `#define NODE_PEERS "NodeA", "NodeB"`
  * `platformio.ini`: `-DNODE_PEERS='"NodeA","NodeB"'`
* **`NODE_STATUS_VPIN`**
  Maps node online/offline states to consecutive virtual sensors starting at the specified base VPIN (`NODE_STATUS_VPIN + slot`, where `0` = online and `1` = offline).
  `NODE_STATUS_VPIN(900,20)`
* **`IFNODE_STATUS_VPIN(vpin, count...)`** Conditional block that evaluates true if any node status VPIN in the range (all allocated slots by default, or limited to the first `count` slots) is offline/active (`1`).
  `IFNODE_STATUS_VPIN(900)`
* **`NODE_SYNC_VPIN`**
  Sets virtual flag to report that a state hash mismatch and resync have occurred.
  `NODE_SYNC_VPIN(920,20)`
* **`IFNODE_SYNC_VPIN(vpin, count...)`** Conditional block that evaluates true if any sync VPIN in the range (all allocated slots by default, or limited to the first `count` slots) is active (`1`).
  `IFNODE_SYNC_VPIN(920)`
* **`NODE_RESET_SYNC`** Clears all `NODE_SYNC_VPIN` flags back to `0` from within an EXRAIL sequence.
  `NODE_RESET_SYNC`
* **`NODE_SCREEN`**
  Renders a live node status table onto the specified OLED/LCD screen ID and optional starting row (e.g., `#define NODE_SCREEN 2` or `#define NODE_SCREEN 2, 1`).
  `NODE_SCREEN(0,8)` to display on the OLED, screen 0.
* **`NODE_OFFLINE_TIMEOUT_MS`**
  Sets the silence timeout in milliseconds before a peer node is marked `OFFLINE` (defaults to `135000UL` / 135 seconds).

### Ethernet Hardware & Build Configuration
* **`ETHERNET_PINS` & `ETHERNET_PINS_OVERRIDE`**
  Selects predefined SPI/RMII pinout presets (`CSB1_SPI`, `ESP32_SPI`, `ESP32_SPI2`, `NUCLEO64_SPI1`, `NUCLEO64_SPI2`, `NUCLEO144_SPI2`, `NUCLEO144_SPI2B`, `NUCLEO144_F4X9`). `ETHERNET_PINS_OVERRIDE` allows `platformio.ini` build flags to override `config.h`.
* **`ETHERNET_CS_PIN`, `ETHERNET_SCK_PIN`, `ETHERNET_MISO_PIN`, `ETHERNET_MOSI_PIN`, `ETHERNET_RST_PIN`**
  Enables custom SPI pin overrides for W5500 Ethernet modules on ESP32 and STM32 (set `ETHERNET_RST_PIN` to `-1` to disable hardware reset pulsing).
* **`DCCHOSTNAME`**
  Compile-time override (e.g., `-DDCCHOSTNAME='"MyCS"'`) that forces the device hostname in NVS on boot.
* **`OTA_AUTH`**
  Configures the authentication password for ESP32 network OTA updates (port 3232 over WiFi or Ethernet); defaults to `"dccex-ota"`.
* **`PIO_ENV_NAME` & `GIT_BRANCH`**
  Automatically injected at build time to display the active PlatformIO environment and Git branch in `<D ETHERNET SHOW>` and `<D WIFI SHOW>` diagnostics.
* **`ETHERNET_LARGE_BUFFERS` (Guard Added)**
  Triggers a compile-time error if enabled alongside `ETHERNET_CS_PIN` so all 8 W5500 hardware sockets remain available for Command Station and Node traffic.
