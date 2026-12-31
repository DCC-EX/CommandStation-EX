# What is DCC-EX?
DCC-EX is a team of dedicated enthusiasts producing open source DCC & DC solutions for you to run your complete model railroad layout. Our easy to use, do-it-yourself, and free open source products run on off-the-shelf Arduino technology and are supported by numerous third party hardware and apps like JMRI, Engine Driver, wiThrottle, Rocrail and more. 

Currently, our products include the following:

* [EX-CommandStation](https://github.com/DCC-EX/CommandStation-EX/releases)
* [EX-WebThrottle](https://github.com/DCC-EX/exWebThrottle)
* [EX-Installer](https://github.com/DCC-EX/EX-Installer)
* [EX-MotoShield8874](https://dcc-ex.com/reference/hardware/motorboards/ex-motor-shield-8874.html#gsc.tab=0)
* [EX-DCCInspector](https://github.com/DCC-EX/DCCInspector-EX)
* [EX-Toolbox](https://github.com/DCC-EX/EX-Toolbox)
* [EX-Turntable](https://github.com/DCC-EX/EX-Turntable)
* [EX-IOExpander](https://github.com/DCC-EX/EX-IOExpander)
* [EX-FastClock](https://github.com/DCC-EX/EX-FastClock)
* [DCCEXProtocol](https://github.com/DCC-EX/DCCEXProtocol)

Details of these projects can be found on [our web site](https://dcc-ex.com/).

# What’s in this Repository?

This repository, CommandStation-EX, contains a complete DCC-EX *EX-CommmandStation* sketch designed for compiling and uploading into an Arduino Uno, Mega, or Nano.

To utilize this sketch, you can use the following: 

1. (recommended for all levels of user) our [automated installer](https://github.com/DCC-EX/EX-Installer)
2. (intermediate) download the latest version from the [releases page](https://github.com/DCC-EX/CommandStation-EX/releases)
3. (advanced) use git clone on this repository 

Refer to [our web site](https://https://dcc-ex.com/ex-commandstation/get-started/index.html#/) for the hardware required for this project.

Z21 LAN Protocol Support (V1.13) for CommandStation-EX (ESP32)

This fork extends DCC-EX CommandStation-EX (v5.6.6) on ESP32 with native Z21 LAN Protocol V1.13 (Firmware 1.43) support over UDP port 21105. It provides full compatibility with the Roco Z21 WLANMAUS newGen, the classic Z21 WLANMAUS, and the Z21 Mobile App.

Supported Features
• Z21 LAN Protocol V1.13 & Firmware 1.43 Emulation:
• Full handshake and hardware identification (LAN_X_GET_VERSION / X-Bus V3.6, LAN_GET_HWINFO reporting D_HWT_Z21_NEW, LAN_GET_SERIAL_NUMBER, LAN_GET_CODE).
• Multi-packet UDP datagram parsing and per-client broadcast flag management (LAN_SET_BROADCASTFLAGS / LAN_GET_BROADCASTFLAGS).
• Real-time status synchronization (LAN_X_STATUS_CHANGED 0x62 0x22 and LAN_SYSTEMSTATE_DATACHANGED 0x84 with FW 1.42+ capabilities).
• Locomotive & Function Control (F0–F31):
• Supports 14, 28, and 128 DCC speed steps.
• Extended 15-byte LAN_X_LOCO_INFO (0xEF) and function group 0x29 to support functions F0 through F31.
• Selective locomotive emergency stop (LAN_X_SET_LOCO_E_STOP, 0x92) and immediate loco state feedback.
• 3-Stage Stop / Emergency Stop Logic:
1. Locomotive(s) moving (speed > 1) + STOP: Triggers global emergency stop (E-Stop) while keeping track power enabled.
2. All locomotives stopped + STOP: Turns track power off (POWERMODE::OFF).
3. Track power off + STOP: Restores track power (POWERMODE::ON).
• Turnouts & Sensors:
• Dynamic turnout creation on first switch command (LAN_X_SET_TURNOUT, 0x53) and live turnout state feedback (0x43).
• LocoNet detector / sensor feedback (LAN_LOCONET_DETECTOR, 0xA4).
• CV Programming (Programming Track & POM):
• Programming track read/write supporting both 8-bit X-Bus V3 commands (0x22 0x15 / 0x23 0x16 for CVs 1–256) and 16-bit Z21 commands (0x23 0x11 / 0x24 0x12 for CVs 1–1024), including programming mode status notifications (0x61 0x02).
• Program on Main (POM) byte and bit write commands (0xE6).
• FastClock Synchronization:
• Broadcasts DCC-EX model time updates (LAN_FAST_CLOCK_DATA, 0xCD) to subscribed Z21 throttles.
Configuration
By default, the Z21 UDP server starts automatically on port 21105 when Wi-Fi is enabled on an ESP32.
Turnout Polarity
If your turnout decoders switch in the opposite direction of the display icon on your WLANMAUS or Z21 App, add the following line to your config.h:
cpp
// 1 = Roco/Z21 standard (default), 0 = Inverted polarity
#define Z21_TURNOUT_ROCO_POLARITY 0
Verwende Code mit Vorsicht.


Turnout Address Offset (+4)
Depending on your throttle settings, Roco devices may apply a +4 offset to accessory addresses. You can disable or adjust this directly in your WLANMAUS or Z21 App settings (Turnout addressing / Weichenadressierung).
Serial Diagnostics
You can toggle live Z21 protocol logging at runtime via the DCC-EX Serial Monitor (115200 baud):
• Enable Z21 debug output: <D Z21 ON>
• Disable Z21 debug output: <D Z21 OFF>
Credits & License
• Original Z21Throttle module for EX-LaBox by Thierry Paris / Locoduino (2023) and Harald Barth (2023, 2024).
• Z21 LAN Protocol V1.13, WLANMAUS newGen, Z21 App status sync, and CommandStation-EX 5.6.6 integration by Ulrich Gerlach (2026).
• Licensed under the GNU General Public License v3.0 (GPLv3) — see the LICENSE file for details.

