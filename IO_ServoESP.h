/*
 * @file IO_ServoESP.h
 *
 *  © 2026 Ross Scanlon
 * 
 * 
 *  This file is part of DCC++EX API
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

  This driver should be reworked so that it does fit into the rest of the CS
  
  * Despite the name, the HI and LOW speed ledc channels do not have different max speeds.
  * Two channels (0,1), (2,3) .... (14,15) share a timer
  * The lowest 8 channels / 4 timers are mapped to HI
  * newer ESP32 like the S3 don't have the feature of HW fading and glitch free frequency
    change (that's what is called "HI") any more

  The DC PWM code take #tracks timers from top. For an ESP32 with max
  4 tracks that are the 4 timers / 8 channels (8,9)(10,11)(12,13)(14,15).

  The inrush current throttle takes timer/chanel (0,1)
  
  If we take ledc channels (2,3)(4,5)(6,7) for servos, we can set
  these 3 timers to the same frequency and run 6 servos from those
  timers. As each servo has a timer, these do not need to be
  enabled/disabled but can run all the time without CPU intervention.
  As these channels have HW fading slow servo movement without CPU
  intervention might be possible.

  //// 01 Jan 2027
  first default ledc channel moved to 2.
  This can be overridden by -DFIRSTLEDC_CHANNEL=x in myPlatformio.ini env.



  * The HAL statement according to

  `The first number is the first virtual pin (VPIN), the second is the
  number of servos, and then the list of ESP32 GPIO pins in order`

  Does not make sense. Why would I need a VPIN for a pin that already
  exists on the device? So instead of:

  HAL(ServoESP, 100, 2, 13, 23)

  I suggest to just `HAL(ServoESP, pin) where the number is the pin
  which is the VPIN as well` Like this:

  HAL(ServoESP, 13)
  HAL(ServoESP, 23)
  ...

  For max 6 servos that is not a heavy burden and as the pins need to
  be listed individually anyway no gain to use VPINS to decribe pins.
  If one does not like the numbers, use ALIAS for Servo1, Servo2...
 
 */
/**
 * @brief Driver for handling hobby servos (eg. SG90) directly via ESP32 GPIO pins using LEDC PWM.
 *
 * @details
 * # IO_ServoESP
 * `IO_ServoESP` drives hobby servos directly from ESP32 GPIO pins it does not require a separate
 * PWM controller. The driver is compiled for ESP32 builds with `DCCEX_NODE` defined, 
 * provided `MOTOR_SHIELD_TYPE` is not defined.
 * It is included automatically through `IODeviceList.h` in those builds.
 *
 * ## Define the device
 * Add a `HAL` declaration in `myAutomation.h`. The first number is the first virtual pin (VPIN), 
 * the second is the number of servos, and then the list of ESP32 GPIO pins in order:
 *
 * @code{.cpp}
 * HAL(ServoESP, 100, 2, 13, 23)
 * @endcode
 * 
 * or an initializer list gives the ESP32 GPIO used for each VPIN, in order:
 * 
 * @code{.cpp}
 * HAL(ServoESP, 100, 2, {13, 23})
 * @endcode
 *
 * This assigns VPIN 100 to GPIO 13 and VPIN 101 to GPIO 23. The number of GPIOs
 * must match the number of VPINs, and a GPIO cannot be repeated. The GPIOs may be non-consecutive.
 *
 * To use consecutive GPIO numbers, the shorter form is also supported:
 *
 * @code{.cpp}
 * HAL(ServoESP, 100, 2, 13) // VPIN 100 -> GPIO 13; VPIN 101 -> GPIO 14
 * @endcode
 *
 * The driver supports up to four servos by default (`MAXSERVOS`); builds may override that limit. 
 * Each servo uses one VPIN and one distinct GPIO. The default LEDC channel range starts at channel 2. 
 * An optional fourth argument to the initializer-list form can set the first LEDC channel; leave it 
 * at its default unless you have checked that it does not conflict with other LEDC users.
 * 
 * @code{.cpp}
 * HAL(ServoESP, 100, 2, {13, 23}, 2)
 * @endcode
 *
 * ## Available output GPIOs
 * The driver validates GPIOs against this exact list:
 * For ESP32-WROOM
 * **GPIO 13, 14, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33**
 * For ESP32-C3
 * **GPIO 0, 1, 3, 10
 *
 * Only these pins can be selected, even if another pin on a particular ESP32 board is capable of 
 * digital output. Check your board's pinout and any board peripherals before wiring a servo; 
 * some listed GPIOs may be used by other hardware on a specific board.
 * For example gpio21 and 22 are the usual i2c pins for a ESP32-Wroom.
 *
 * ## Compiler overrides
 * Maximum number of servos that can be declared
 * -D MAXSERVOS=6
 * Default ledc channel
 * -D FIRSTLEDC_CHANNEL=2
 * 
 * @note
 * The GPIO supplies the PWM signal only; power the servo from a suitable external supply, 
 * and connect the supply ground to ESP32 ground. Do not power the servo from an ESP32 GPIO.
 * 
 */


#ifndef IO_SERVOESP_H
#define IO_SERVOESP_H

#if defined(ARDUINO_ARCH_ESP32) && defined(DCCEX_NODE)

#if !defined(MOTOR_SHIELD_TYPE) && !defined(MOTOR_SHIELD_OVERRIDE)

#warning "IO_ServoESP compiling without motor shield"


#include "IODevice.h"
#include "DIAG.h"
#include <cstdarg>
#include <initializer_list>

#if defined(ARDUINO_ARCH_ESP32)
#include <Arduino.h>
#if defined(__has_include)
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#endif

#ifndef MAXSERVOS
#define MAXSERVOS 4
#endif

#ifndef FIRSTLEDC_CHANNEL
#define FIRSTLEDC_CHANNEL 2
#endif

#ifndef SERVO_PWM_FREQUENCY
#define SERVO_PWM_FREQUENCY 50
#endif

#ifndef SERVO_PWM_RESOLUTION
#define SERVO_PWM_RESOLUTION 16
#endif


class ServoESP : public IODevice {
public:
  enum ProfileType : uint8_t {
    Instant = 0,
    UseDuration = 0,
    Fast = 1,
    Medium = 2,
    Slow = 3,
    NoPowerOff = 0x80,
  };


/**
 * @brief Provides servo control on ESP32-Wroom MCU without external hardware.
 *        Maximum MaxServos servos. GPIO pins can be supplied as a list or as a
 *        consecutive range.
 * @param firstVpin first vpin for IO_Device
 * @param nPins number of vpins
 * @param gpioPins ESP32 GPIO pins, one per VPIN must be consecutive gpio
 **/


  static void create(VPIN firstVpin, int nPins, uint8_t firstGpioPin) {
    if (nPins < 1 || nPins > MaxServos) return;
    uint8_t gpioPins[MaxServos];
    for (int pin = 0; pin < nPins; pin++) gpioPins[pin] = firstGpioPin + pin;
    const uint8_t firstLedcChannel = FIRSTLEDC_CHANNEL;
    createWithPins(firstVpin, nPins, gpioPins, firstLedcChannel);
  }

/**
 * @brief Provides servo control on ESP32-Wroom MCU without external hardware.
 *        Maximum MaxServos servos. GPIO pins can be supplied as a list or as a
 *        consecutive range.
 * @param firstVpin first vpin for IO_Device
 * @param nPins number of vpins
 * @param p1, ... ESP32 GPIO pins, one per VPIN
 **/

  static void create(VPIN firstVpin, int nPins, uint8_t p1, ...) {
    if (nPins < 1 || nPins > MaxServos) return;
    uint8_t gpioPins[MaxServos] = {p1};
    va_list pinArguments;
    va_start(pinArguments, p1);
    for (int pin = 1; pin < nPins; pin++)
      gpioPins[pin] = (uint8_t)va_arg(pinArguments, int);
    va_end(pinArguments);

    const uint8_t firstLedcChannel = FIRSTLEDC_CHANNEL;
    createWithPins(firstVpin, nPins, gpioPins, firstLedcChannel);
  }


/**
 * @brief Provides servo control on ESP32-Wroom MCU without external hardware.
 *        Maximum MaxServos servos. GPIO pins can be supplied as a list or as a
 *        consecutive range.
 * @param firstVpin first vpin for IO_Device
 * @param nPins number of vpins
 * @param gpioPins ESP32 GPIO pins, one per VPIN
 * @param firstLedcChannel first ledc channel to use (default = 8)(optional)
 * @note  Only provide the firstLedcChannel if you really know what you are doing.
 *        In myAutomation.h create with HAL(ServoESP, vpin, numberofpins, {gpiolist})  {} are required.
 **/


  static void create(VPIN firstVpin, int nPins, std::initializer_list<uint8_t> gpioPins, uint8_t firstLedcChannel = FIRSTLEDC_CHANNEL) {
    if (gpioPins.size() != nPins) {
      DIAG(F("ServoESP GPIO count %u does not match VPIN count %d"),
           (unsigned)gpioPins.size(), nPins);
      return;
    }
    createWithPins(firstVpin, nPins, gpioPins.begin(), firstLedcChannel);
  }

private:
  struct ServoData {
    uint16_t activePosition;
    uint16_t inactivePosition;
    uint16_t currentPosition;
    uint16_t startPosition;
    uint16_t targetPosition;
    uint32_t travelTimeMs;
    uint16_t duration;
    unsigned long startedAt;
    unsigned long lastActionAt;
    uint8_t profile;
    bool moving;
    bool outputAttached;
    bool keepPowerOn;
    bool positionInitialized;
  };

  static const uint8_t MaxServos = MAXSERVOS;
  static const uint16_t MaxPosition = 4095;
  static const unsigned long DetachDelayMs = 200;
  static const unsigned long RefreshIntervalMs = 50;

  uint8_t _gpioPins[MaxServos] = {};
  uint8_t _firstLedcChannel;
  ServoData _servoData[MaxServos] = {};

  ServoESP(VPIN firstVpin, int nPins, const uint8_t *gpioPins, uint8_t firstLedcChannel) {
    _firstVpin = firstVpin;
    _nPins = (nPins > MaxServos) ? MaxServos : nPins;
    _firstLedcChannel = firstLedcChannel;
    for (int pin = 0; pin < _nPins; pin++) {
      _gpioPins[pin] = gpioPins[pin];
      _servoData[pin].activePosition = MaxPosition;
      _servoData[pin].inactivePosition = 0;
      _servoData[pin].profile = Instant | NoPowerOff;
    }
    addDevice(this);
  }

  void _begin() override {
    for (uint8_t pin = 0; pin < _nPins; pin++) {
      ServoData &servo = _servoData[pin];
      const uint16_t startPosition = servo.positionInitialized ? servo.currentPosition : servo.inactivePosition;
      _writeAnalogue(_firstVpin + pin, startPosition, Instant | NoPowerOff);
    }
  }

  bool _configure(VPIN vpin, ConfigTypeEnum configType, int paramCount, int params[]) override {
    if (configType != CONFIGURE_SERVO || paramCount != 5 || vpin < _firstVpin || vpin >= _firstVpin + _nPins) {
      return false;
    }
    const uint8_t pin = vpin - _firstVpin;
    ServoData &servo = _servoData[pin];
    servo.activePosition = clampPosition(params[0]);
    servo.inactivePosition = clampPosition(params[1]);
    servo.profile = params[2];
    servo.duration = params[3] < 0 ? 0 : params[3];
    if (params[4] != -1) {
      _writeAnalogue(vpin, params[4] ? servo.activePosition : servo.inactivePosition, servo.profile, servo.duration);
    }
    return true;
  }

  void _write(VPIN vpin, int value) override {
    if (vpin < _firstVpin || vpin >= _firstVpin + _nPins) {
      return;
    }
    const uint8_t pin = vpin - _firstVpin;
    ServoData &servo = _servoData[pin];
    _writeAnalogue(vpin, value ? servo.activePosition : servo.inactivePosition, servo.profile, servo.duration);
  }

/**
 * @brief Device specific writeAnalogue function, invoked from IODevice::writeAnalogue()
 * @param vpin CS vpin
 * @param value postion value
 * @param profile movement profile (default = 0) see ProfileType
 * @param duration duration of movement (default = 0)
 **/
  void _writeAnalogue(VPIN vpin, int value, uint8_t profile = 0, uint16_t duration = 0) override {
    if (_deviceState == DEVSTATE_FAILED || vpin < _firstVpin || vpin >= _firstVpin + _nPins) {
      return;
    }
    ServoData &servo = _servoData[vpin - _firstVpin];
    const unsigned long now = millis();
    servo.keepPowerOn = (profile & NoPowerOff) != 0;
    servo.travelTimeMs = travelTime(profile & ~NoPowerOff, duration);
    servo.targetPosition = clampPosition(value);
    servo.startedAt = now;
    servo.lastActionAt = now;
    if (!servo.positionInitialized) {
      servo.currentPosition = servo.targetPosition;
      servo.positionInitialized = true;
      servo.moving = false;
    } else {
      servo.startPosition = servo.currentPosition;
      servo.moving = servo.startPosition != servo.targetPosition && servo.travelTimeMs != 0;
    }

    if (!attachOutput(vpin - _firstVpin)) {
      return;
    }
    if (!servo.moving) {
      servo.currentPosition = servo.targetPosition;
      writePosition(vpin - _firstVpin, servo.currentPosition);
    }
  }

  int _read(VPIN vpin) override {
    if (vpin < _firstVpin || vpin >= _firstVpin + _nPins) return 0;
    return _servoData[vpin - _firstVpin].moving;
  }

  void _loop(unsigned long currentMicros) override {
    const unsigned long now = millis();
    for (uint8_t pin = 0; pin < _nPins; pin++) updatePosition(pin, now);
    delayUntil(currentMicros + RefreshIntervalMs * 1000UL);
  }

  void _display() override {
    DIAG(F("ServoESP GPIO:%u,%u Vpins:%u-%u %S"), _gpioPins[0], _nPins > 1 ? _gpioPins[1] : 0, (int)_firstVpin,
            (int)_firstVpin + _nPins - 1, (_deviceState == DEVSTATE_FAILED) ? F("OFFLINE") : F(""));
  }

  static uint16_t clampPosition(int value) {
    if (value < 0) {
      return 0;
    }
    return value > MaxPosition ? MaxPosition : value;
  }

  static uint32_t travelTime(uint8_t profile, uint16_t duration) {
    if (profile == Fast) return 500;
    if (profile == Medium) return 1000;
    if (profile == Slow) return 2000;
    return (uint32_t)duration * 100;
  }

  static bool isValidGpio(uint8_t gpioPin) {
    switch (gpioPin) {
#ifdef ARDUINO_ESP32C3_DEV
      case 0: case 1: case 3: case 10:
        return true;
#elif defined ARDUINO_ESP32_DEV
      case 13: case 14: case 16: case 17: case 18: case 19:
      case 21: case 22: case 23: case 25: case 26: case 27:
      case 32: case 33:
        return true;
#endif
      default:
        return false;
    }
  }

  static void createWithPins(VPIN firstVpin, int nPins, const uint8_t *gpioPins, uint8_t firstLedcChannel) {
    if (nPins < 1 || nPins > MaxServos || gpioPins == nullptr || firstLedcChannel + nPins > 16) {
      DIAG(F("ServoESP invalid configuration: VPIN:%u Pins:%d LEDC:%u"),
           firstVpin, nPins, firstLedcChannel);
      return;
    }
    for (int pin = 0; pin < nPins; pin++) {
      if (!isValidGpio(gpioPins[pin])) {
        DIAG(F("ServoESP invalid GPIO:%u for VPIN:%u"), gpioPins[pin], firstVpin + pin);
        return;
      }
      for (int other = 0; other < pin; other++) {
        if (gpioPins[pin] == gpioPins[other]) {
          DIAG(F("ServoESP duplicate GPIO:%u"), gpioPins[pin]);
          return;
        }
      }
    }
    if (checkNoOverlap(firstVpin, nPins)) {
      new ServoESP(firstVpin, nPins, gpioPins, firstLedcChannel);
    }
  }

  bool attachOutput(uint8_t pin) {
    ServoData &servo = _servoData[pin];
    if (servo.outputAttached) {
      return true;
    }

    const uint8_t gpioPin = _gpioPins[pin];
    pinMode(gpioPin, OUTPUT);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    servo.outputAttached = ledcAttach(gpioPin, SERVO_PWM_FREQUENCY, SERVO_PWM_RESOLUTION);
#else
    const uint8_t channel = _firstLedcChannel + pin;
    servo.outputAttached = ledcSetup(channel, SERVO_PWM_FREQUENCY, SERVO_PWM_RESOLUTION) > 0;
    if (servo.outputAttached) ledcAttachPin(gpioPin, channel);
#endif
    return servo.outputAttached;
  }

/**
 * @brief takes a pin in the range 0 to nPins-1 and a value between 0 and 4095 for the PWM mark-to-period ratio, with 4095 being 100%
 * @param pin range 0 to _nPins -1
 * @param position PWM mark-to-period ratio, 0 - 4095, 4095 = 100%
 **/
  void writePosition(uint8_t pin, uint16_t position) {
    const uint32_t resolution = UINT32_C(1) << SERVO_PWM_RESOLUTION;
    const uint32_t duty = position == MaxPosition ? resolution - 1 :
      (uint32_t)position * resolution / (MaxPosition + 1);

    DIAG(F("ServoESP position:%u duty:%lu"), position, (unsigned long)duty);
    

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(_gpioPins[pin], duty);
#else
    ledcWrite(_firstLedcChannel + pin, duty);
#endif
  }

  void detachOutput(uint8_t pin) {
    ServoData &servo = _servoData[pin];
    if (!servo.outputAttached) return;
    const uint8_t gpioPin = _gpioPins[pin];
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(gpioPin);
#else
    ledcDetachPin(gpioPin);
#endif
    digitalWrite(gpioPin, LOW);
    servo.outputAttached = false;
  }

  void updatePosition(uint8_t pin, unsigned long now) {
    ServoData &servo = _servoData[pin];
    if (servo.moving) {
      const unsigned long elapsed = now - servo.startedAt;
      if (elapsed >= servo.travelTimeMs) {
        servo.currentPosition = servo.targetPosition;
        servo.moving = false;
        servo.lastActionAt = now;
      } else {
        const int32_t change = (int32_t)servo.targetPosition - servo.startPosition;
        servo.currentPosition = servo.startPosition +
          (int32_t)(change * (int32_t)elapsed / (int32_t)servo.travelTimeMs);
        servo.lastActionAt = now;
      }
      writePosition(pin, servo.currentPosition);
    } else {
      if (servo.outputAttached && !servo.keepPowerOn && now - servo.lastActionAt >= DetachDelayMs) {
        detachOutput(pin);
      }
    }
  }
};

#endif // !MOTOR_SHIELD_TYPE
#endif // ARDUINO_ARCH_ESP32
#endif // DCCEX_NODE
#endif // IO_SERVOESP_H
