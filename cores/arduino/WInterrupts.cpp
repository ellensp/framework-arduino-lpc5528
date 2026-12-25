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

#include "Arduino.h"

#include "fsl_pint.h"
#include "fsl_inputmux.h"

/*
 * External interrupts through the pin interrupt block (PINT).
 *
 * PINT has eight slots, and INPUTMUX can route any of the 64 GPIO pins to any
 * slot (UM11126, "Pin interrupt and pattern match"). A slot is taken on the
 * first attachInterrupt() for a pin and given back by detachInterrupt().
 */

#define PINT_SLOTS 8

static void (*pint_user[PINT_SLOTS])(void);
static int16_t pint_pin[PINT_SLOTS] = { -1, -1, -1, -1, -1, -1, -1, -1 };

static void pint_callback(pint_pin_int_t slot, uint32_t pmatch_status) {
  (void)pmatch_status;
  if (pint_user[slot]) pint_user[slot]();
}

static int8_t pint_slot_for(const int16_t pin) {
  for (int8_t i = 0; i < PINT_SLOTS; i++) if (pint_pin[i] == pin) return i;
  return -1;
}

bool attachInterrupt(uint32_t pin, void (*callback)(void), uint32_t mode) {
  static bool initialised = false;
  if (!PIN_CHECK_VALID(pin) || callback == NULL) return false;

  pint_pin_enable_t enable;
  switch (mode) {
    case CHANGE:  enable = kPINT_PinIntEnableBothEdges; break;
    case RISING:  enable = kPINT_PinIntEnableRiseEdge;  break;
    case FALLING: enable = kPINT_PinIntEnableFallEdge;  break;
    case LOW:     enable = kPINT_PinIntEnableLowLevel;  break;
    case HIGH:    enable = kPINT_PinIntEnableHighLevel; break;
    default: return false;
  }

  int8_t slot = pint_slot_for((int16_t)pin);
  if (slot < 0) slot = pint_slot_for(-1);       // A free one
  if (slot < 0) return false;                   // All eight are in use

  if (!initialised) {
    PINT_Init(PINT);
    initialised = true;
  }

  PINT_DisableCallbackByIndex(PINT, (pint_pin_int_t)slot);
  pint_pin[slot]  = (int16_t)pin;
  pint_user[slot] = callback;

  // Route the pin to the slot. The connection values for P0_00 to P1_31 are consecutive.
  INPUTMUX_Init(INPUTMUX);
  INPUTMUX_AttachSignal(INPUTMUX, slot, (inputmux_connection_t)((uint32_t)kINPUTMUX_GpioPort0Pin0ToPintsel + pin));
  INPUTMUX_Deinit(INPUTMUX);                    // Only gates the clock. The routing stays.

  PINT_PinInterruptConfig(PINT, (pint_pin_int_t)slot, enable, pint_callback);
  PINT_EnableCallbackByIndex(PINT, (pint_pin_int_t)slot);
  return true;
}

void detachInterrupt(uint32_t pin) {
  const int8_t slot = pint_slot_for((int16_t)pin);
  if (slot < 0) return;
  PINT_DisableCallbackByIndex(PINT, (pint_pin_int_t)slot);
  PINT_PinInterruptConfig(PINT, (pint_pin_int_t)slot, kPINT_PinIntEnableNone, pint_callback);
  pint_user[slot] = NULL;
  pint_pin[slot]  = -1;
}

int8_t digitalPinToInterruptSlot(uint32_t pin) {
  return pint_slot_for((int16_t)pin);
}
