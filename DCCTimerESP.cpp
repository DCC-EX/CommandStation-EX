/*
 *  © 2020-2022 Harald Barth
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

// ATTENTION: this file only compiles on an ESP32 with IDF version 4
// On ESP32 we do not even use the functions but they are here for completeness sake
// Please refer to DCCTimer.h for general comments about how this class works
// This is to avoid repetition and duplication.


////////////////////////////////////////////////////////////////////////
#ifdef ARDUINO_ARCH_ESP32

#if __has_include("esp_idf_version.h")
#include "esp_idf_version.h"
#endif
#if ESP_IDF_VERSION_MAJOR == 4
// all well correct IDF version
#else
#ifdef MOTOR_SHIELD_TYPE
  #error "DCC-EX does not support compiling for motor shields with IDF version 5.0 or later. Downgrade your ESP32 library to a version that contains IDF version 4. Arduino ESP32 library 3.0.0 is too new. Downgrade to one of 2.0.9 to 2.0.17"
#endif
#endif

// protect all the rest of the code from IDF version 5
#if ESP_IDF_VERSION_MAJOR == 4
#include "DIAG.h"
#include <driver/adc.h>
#include <soc/sens_reg.h>
#include <soc/sens_struct.h>
#undef ADC_INPUT_MAX_VALUE
#define ADC_INPUT_MAX_VALUE 4095 // 12 bit ADC
#define pinToADC1Channel(X) (adc1_channel_t)(((X) > 35) ? (X)-36 : (X)-28)

int IRAM_ATTR local_adc1_get_raw(int channel) {
  uint16_t adc_value;
  SENS.sar_meas_start1.sar1_en_pad = (1 << channel); // only one channel is selected
  while (SENS.sar_slave_addr1.meas_status != 0);
  SENS.sar_meas_start1.meas1_start_sar = 0;
  SENS.sar_meas_start1.meas1_start_sar = 1;
  while (SENS.sar_meas_start1.meas1_done_sar == 0);
  adc_value = SENS.sar_meas_start1.meas1_data_sar;
  return adc_value;
}

#include "DCCTimer.h"
INTERRUPT_CALLBACK interruptHandler=0;

// https://www.visualmicro.com/page/Timer-Interrupts-Explained.aspx

portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

void DCCTimer::begin(INTERRUPT_CALLBACK callback) {
  // This should not be called on ESP32 so disable it
  return;
  interruptHandler = callback;
  hw_timer_t *timer = NULL;
  timer = timerBegin(0, 2, true); // prescaler can be 2 to 65536 so choose 2
  timerAttachInterrupt(timer, interruptHandler, true);
  timerAlarmWrite(timer, CLOCK_CYCLES / 6, true); // divide by prescaler*3 (Clockbase is 80Mhz and not F_CPU 240Mhz)
  timerAlarmEnable(timer);
}

// We do not support to use PWM to make the Waveform on ESP
bool IRAM_ATTR DCCTimer::isPWMPin(byte pin) {
  return false;
}
void IRAM_ATTR DCCTimer::setPWM(byte pin, bool high) {
}
void IRAM_ATTR DCCTimer::clearPWM() {
}

// Fake this as it should not be used
void   DCCTimer::getSimulatedMacAddress(byte mac[6]) {
  mac[0] = 0xFE;
  mac[1] = 0xBE;
  mac[2] = 0xEF;
  mac[3] = 0xC0;
  mac[4] = 0xFF;
  mac[5] = 0xEE;
}

// Return low memory value... 
int DCCTimer::getMinimumFreeMemory() {
  return ESP.getMinFreeHeap();
}

void DCCTimer::reset() {
   ESP.restart();
}

void DCCTimer::DCCEXanalogWriteFrequency(uint8_t pin, uint32_t f) {
  if (f >= 16)
    DCCTimer::DCCEXanalogWriteFrequencyInternal(pin, f);
/*
  else if (f == 7) // not used on ESP32
    DCCTimer::DCCEXanalogWriteFrequencyInternal(pin, 62500);
*/
  else if (f >= 4)
    DCCTimer::DCCEXanalogWriteFrequencyInternal(pin, 32000);
  else if (f >= 3)
    DCCTimer::DCCEXanalogWriteFrequencyInternal(pin, 16000);
  else if (f >= 2)
    DCCTimer::DCCEXanalogWriteFrequencyInternal(pin, 3400);
  else if (f == 1)
    DCCTimer::DCCEXanalogWriteFrequencyInternal(pin, 480);
  else
    DCCTimer::DCCEXanalogWriteFrequencyInternal(pin, 131);
}

#include "esp32-hal.h"
#include "soc/soc_caps.h"

#ifdef SOC_LEDC_SUPPORT_HS_MODE
#define LEDC_CHANNELS           (SOC_LEDC_CHANNEL_NUM<<1)
#else
#define LEDC_CHANNELS           (SOC_LEDC_CHANNEL_NUM)
#endif

static int8_t pin_to_channel[SOC_GPIO_PIN_COUNT] = { 0 };
static int pwm_ledc_channel_min = LEDC_CHANNELS;   // number which is one higher than next channel to
                                          // allocate for DC PWM.
static int servo_ledc_channel_max = 1;             // number of highest servo channel already allocated
                                          // 1 is a dummy that occupies inrush throttle timer on
                                          // channels (0,1) as first allocation should start at 2.

void DCCTimer::DCCEXanalogWriteFrequencyInternal(uint8_t pin, uint32_t frequency) {
  if (pin < SOC_GPIO_PIN_COUNT) {
    if (pin_to_channel[pin] != 0) {
      ledcSetup(pin_to_channel[pin], frequency, 8);
    }
  }
}

void DCCTimer::DCCEXledcDetachPin(uint8_t pin) {
#ifdef DIAG_IO
  DIAG(F("Clear pin %d from ledc channel"), pin);
#endif
  pin_to_channel[pin] = 0;
  pinMatrixOutDetach(pin, false, false);
}

static byte LEDCToMux[] = {
  LEDC_HS_SIG_OUT0_IDX,
  LEDC_HS_SIG_OUT1_IDX,
  LEDC_HS_SIG_OUT2_IDX,
  LEDC_HS_SIG_OUT3_IDX,
  LEDC_HS_SIG_OUT4_IDX,
  LEDC_HS_SIG_OUT5_IDX,
  LEDC_HS_SIG_OUT6_IDX,
  LEDC_HS_SIG_OUT7_IDX,
  LEDC_LS_SIG_OUT0_IDX,
  LEDC_LS_SIG_OUT1_IDX,
  LEDC_LS_SIG_OUT2_IDX,
  LEDC_LS_SIG_OUT3_IDX,
  LEDC_LS_SIG_OUT4_IDX,
  LEDC_LS_SIG_OUT5_IDX,
  LEDC_LS_SIG_OUT6_IDX,
  LEDC_LS_SIG_OUT7_IDX,
};

void DCCTimer::DCCEXledcAttachPin(uint8_t pin, int8_t channel, bool inverted) {
  // DIAG(F("Attaching pin %d to channel %d %c"), pin, channel, inverted ? 'I' : ' ');
  ledcAttachPin(pin, channel);
  if (inverted) // we attach again but with inversion
    gpio_matrix_out(pin, LEDCToMux[channel], inverted, 0);
}

void DCCTimer::DCCEXanalogCopyChannel(int16_t frompin, int16_t topin) {
  // arguments are signed depending on inversion of pins
  //DIAG(F("Pin %d copied to %d"), frompin, topin);
  bool inverted = false;
  if (frompin<0)
    frompin = -frompin;
  if (topin<0) {
    inverted = true;
    topin = -topin;
  }
  int channel = pin_to_channel[frompin]; // after abs(frompin)
  pin_to_channel[topin] = channel;
  DCCTimer::DCCEXledcAttachPin(topin, channel, inverted);
}

static int DCCEXNextFreeTimer() {
  // This allocates channels 15, 13, 11, ....
  // so each channel gets its own timer.
  // returns -1 on no channels available
  int search_channel;
  int n;
  // 15 down to next higher number odd number of servo_ledc_channel_max
  for (search_channel=LEDC_CHANNELS-1; search_channel > (servo_ledc_channel_max|1); search_channel -= 2) {
    bool timerused = false;
    for (n=0; n < SOC_GPIO_PIN_COUNT; n++) {
      if (pin_to_channel[n] == search_channel || pin_to_channel[n] == search_channel-1) {
	timerused = true;
	break;
      }
    }
    if (timerused)
      continue;
    if (n == SOC_GPIO_PIN_COUNT) // current search_channel unused
      return search_channel;
  }
  return -1;
}

static int DCCEXNextFreeChannel() {
  // This allocates channels 2, 3, ...
  // returns -1 on no channels available
  int search_channel;
  int n;
  // 2 up to pwm_ledc_channel_min-1 (upper parts used for PWM timers)
  for (search_channel=2; search_channel < pwm_ledc_channel_min; search_channel++) {
    bool channelused = false;
    for (n=0; n < SOC_GPIO_PIN_COUNT; n++) {
      if (pin_to_channel[n] == search_channel) {
	channelused = true;
	break;
      }
    }
    if (channelused)
      continue;
    if (n == SOC_GPIO_PIN_COUNT) // current search_channel unused
      return search_channel;
  }
  return -1;
}

static bool DCCEXAllocateServoChannel(uint8_t pin) {
  // get new servo channel for pin. Returns true on succuess
  if (pin < SOC_GPIO_PIN_COUNT) {
    if (pin_to_channel[pin] == 0) {
      int search_channel = DCCEXNextFreeChannel();
      if (search_channel > 0) {
	pin_to_channel[pin] = search_channel;
	if (search_channel > servo_ledc_channel_max)
	  servo_ledc_channel_max = search_channel;
	ledcSetup(pin_to_channel[pin], 50 /*frequency*/, 16 /*resolution*/);
	return true; // found new
      }
      DIAG(F("Warning: Could not allocate Servo channel for pin %d"), pin);
      return false;  // did not find new
    }
    return true; // have existing
  }
  return false;  // did ask for wrong pin
}

static bool DCCEXAllocatePWMChannel(uint8_t pin, bool invert) {
  // get new DC PWM channel for pin. Returns true on succuess
  if (pin < SOC_GPIO_PIN_COUNT) {
    if (pin_to_channel[pin] == 0) {
      int search_channel = DCCEXNextFreeTimer();
      if (search_channel > 0) {
	pin_to_channel[pin] = search_channel;
	if (search_channel < pwm_ledc_channel_min)
	  pwm_ledc_channel_min = search_channel -1;
	ledcSetup(pin_to_channel[pin], 1000, 8);
	DCCTimer::DCCEXledcAttachPin(pin, pin_to_channel[pin], invert);
	return true; // found new
      }
      DIAG(F("Warning: Could not allocate PWM channel for pin %d"), pin);
      return false;  // did not find new
    }
    return true; // continue on existing
  }
  return false;  // asked for wrong pin
}


void DCCTimer::DCCEXanalogWrite(uint8_t pin, int value, bool invert) {
  // allocates channel if necessary
  if (pin < SOC_GPIO_PIN_COUNT) {
    /*
    DIAG(F("Request write pin %d"), pin);
    if (pin_to_channel[pin] == 0) {
      DIAG(F("FreeTimer=%d FreeChannel=%d"), DCCEXNextFreeTimer(), DCCEXNextFreeChannel());
    }
    if (pin == 12) DCCEXAllocateServoChannel(17);
    if (pin == 2) DCCEXAllocateServoChannel(39);
    */
    if (DCCEXAllocatePWMChannel(pin, invert) == false) {
      return;
    }
    /*
    for (int8_t n=0; n < SOC_GPIO_PIN_COUNT; n++) {
      if (pin_to_channel[n] != 0)
	DIAG(F("Pin %d chan %d"), n, pin_to_channel[n]);
    }
    */
    ledcWrite(pin_to_channel[pin], value);
  }
}

bool DCCTimer::DCCEXanalogServoWrite(uint8_t pin, int value) {
  // allocates channel if necessary
  if (pin < SOC_GPIO_PIN_COUNT) {
    if (DCCEXAllocateServoChannel(pin) == false) {
      return false;
    }
    /*
    for (int8_t n=0; n < SOC_GPIO_PIN_COUNT; n++) {
      if (pin_to_channel[n] != 0)
	DIAG(F("Pin %d chan %d"), n, pin_to_channel[n]);
    }
    */
    ledcWrite(pin_to_channel[pin], value);
  }
  return true;
}

void DCCTimer::DCCEXInrushControlOn(uint8_t pin, int duty, bool inverted) {
  // this uses hardcoded channel 0
  static bool first=true;
  if (first) { // ledcSetup is "expensive" in the 750uSec range so only do it once
    first = false;
    ledcSetup(0, 62500, 8);
  }
  DCCEXledcAttachPin(pin, 0, inverted);
  ledcWrite(0, duty);
}

int ADCee::init(uint8_t pin) {
  pinMode(pin, ANALOG);
  adc1_config_width(ADC_WIDTH_BIT_12);
// Espressif deprecated ADC_ATTEN_DB_11 somewhere between 2.0.9 and 2.0.17
#ifdef ADC_ATTEN_11db
  adc1_config_channel_atten(pinToADC1Channel(pin),ADC_ATTEN_11db);
#else
  adc1_config_channel_atten(pinToADC1Channel(pin),ADC_ATTEN_DB_11);
#endif
  return adc1_get_raw(pinToADC1Channel(pin));
}
int16_t ADCee::ADCmax() {
  return 4095;
}
/*
 * Read function ADCee::read(pin) to get value instead of analogRead(pin)
 */
int ADCee::read(uint8_t pin, bool fromISR) {
  return local_adc1_get_raw(pinToADC1Channel(pin));
}
/*
 * Scan function that is called from interrupt
 */
void ADCee::scan() {
}

void ADCee::begin() {
}
#endif //IDF v4
#endif //ESP32
