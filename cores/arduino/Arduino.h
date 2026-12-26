/*
BSD 3-Clause License

Copyright (c) 2021-2022 WPI Group
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#ifndef _ARDUINO_H_
#define _ARDUINO_H_

#include <stdint.h>
#include <stdbool.h>

#include "pinmapping.h"
#include "wiring_digital.h"
#include "wiring_time.h"
#include "adc.h"
#include "pwm.h"
#include "timers.h"
#include <binary.h>

/* Flash is memory-mapped: the AVR program-memory helpers Arduino libraries
 * expect are plain reads. */
#ifndef PROGMEM
  #define PROGMEM
#endif
#ifndef pgm_read_byte
  #define pgm_read_byte(addr) (*(const unsigned char *)(addr))
#endif
#ifndef pgm_read_word
  #define pgm_read_word(addr) (*(const unsigned short *)(addr))
#endif
#ifndef pgm_read_dword
  #define pgm_read_dword(addr) (*(const unsigned long *)(addr))
#endif

#ifndef interrupts
  #define interrupts() __enable_irq()
#endif
#ifndef noInterrupts
  #define noInterrupts() __disable_irq()
#endif

/* C++-only headers. Arduino.h has to stay includable from C - U8glib and other
 * libraries compile .c sources that include it. */
#ifdef __cplusplus
  #include "CDCSerial.h"
  #include "HardwareSerial.h"
  #include "masstorage1.h"
  #include "Wire.h"
  #include "SPI.h"
  #include "WMath.h"        // map(), random(), randomSeed(), makeWord()
  #include <const_functions.h>
#endif
// #include "I2SOut.h"


enum{
    INPUT = 0x00,
    OUTPUT,
    INPUT_PULLUP,
    INPUT_PULLDOWN,
    OUTPUT_OPEN_DRAIN
};

#define HIGH            0x01
#define LOW             0x00

// Interrupt modes for attachInterrupt(), alongside LOW and HIGH
#define CHANGE          0x02
#define FALLING         0x03
#define RISING          0x04

enum BitOrder {
  LSBFIRST = 0,
  MSBFIRST = 1
};

typedef uint8_t byte;
typedef int16_t pin_t;

#define constrain(value, arg_min, arg_max) ((value) < (arg_min) ? (arg_min) :((value) > (arg_max) ? (arg_max) : (value)))

void cli(void); // Disable
void sei(void); // Enable

#ifdef __cplusplus
  int32_t random(int32_t);            // Overloads: C++ only
  int32_t random(int32_t, int32_t);
#endif
void randomSeed(uint32_t);

char *dtostrf (double __val, signed char __width, unsigned char __prec, char *__s);
/*
 * External interrupts (WInterrupts.cpp). Any pin can be used, eight at a time.
 * attachInterrupt() returns false when the pin or mode is not valid or all
 * eight slots are taken. digitalPinToInterruptSlot() gives the slot (0 to 7)
 * a pin is attached to, which is also the index of its PIN_INTn interrupt,
 * or -1.
 */
#define digitalPinToInterrupt(P) (P)
bool attachInterrupt(uint32_t pin, void (*callback)(void), uint32_t mode);
void detachInterrupt(uint32_t pin);
int8_t digitalPinToInterruptSlot(uint32_t pin);

#ifdef __cplusplus
  void tone(const pin_t _pin, const uint32_t frequency, const uint32_t duration = 0);
#else
  void tone(const pin_t _pin, const uint32_t frequency, const uint32_t duration);
#endif
void noTone(const pin_t _pin);

extern void setup(void) ;
extern void loop(void) ;

#endif // _ARDUINO_H_
