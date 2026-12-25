
#include <pinmapping.h>
#include "Arduino.h"
#include "fsl_mrt.h"

/*
 * Tones come from channel 0 of the Multi-Rate Timer, which has no pin
 * functions and nothing else in the core uses. Every CTIMER is taken: 0 and 1
 * by timer_start() users, 2 and 3 by PWM outputs, 4 by SoftwareSerial.
 */

pin_t tone_pin = P_NC;
volatile int32_t toggles = 0;
bool initialised_tone_timer = false;

void tone(const pin_t _pin, const uint32_t frequency, const uint32_t duration) {
  if ((tone_pin != P_NC && tone_pin != _pin) || _pin == P_NC || frequency == 0) return;

  if (!initialised_tone_timer) {
    mrt_config_t config;
    MRT_GetDefaultConfig(&config);
    MRT_Init(MRT0, &config);
    MRT_SetupChannelMode(MRT0, kMRT_Channel_0, kMRT_RepeatMode);
    NVIC_SetPriority(MRT0_IRQn, 3);
    NVIC_EnableIRQ(MRT0_IRQn);
    initialised_tone_timer = true;
  }

  // One interrupt for each half cycle. The interval is 24 bits wide.
  uint32_t ticks = CLOCK_GetFreq(kCLOCK_BusClk) / (2 * frequency);
  if (ticks > MRT_CHANNEL_INTVAL_IVALUE_MASK) ticks = MRT_CHANNEL_INTVAL_IVALUE_MASK;

  MRT_DisableInterrupts(MRT0, kMRT_Channel_0, kMRT_TimerInterruptEnable);
  tone_pin = _pin;
  toggles = duration ? 2 * frequency * duration / 1000 : -1;
  pinMode(_pin, OUTPUT);
  MRT_EnableInterrupts(MRT0, kMRT_Channel_0, kMRT_TimerInterruptEnable);
  MRT_StartTimer(MRT0, kMRT_Channel_0, ticks | MRT_CHANNEL_INTVAL_LOAD_MASK);
}

void noTone(const pin_t _pin) {
  if (initialised_tone_timer) {
    MRT_DisableInterrupts(MRT0, kMRT_Channel_0, kMRT_TimerInterruptEnable);
    MRT_StopTimer(MRT0, kMRT_Channel_0);
  }
  digitalWrite(_pin, LOW);
  tone_pin = P_NC;
}

extern "C" [[gnu::optimize("O3")]] void MRT0_IRQHandler(void) {
  static bool pin_state = false;
  MRT_ClearStatusFlags(MRT0, kMRT_Channel_0, kMRT_TimerInterruptFlag);

  if (toggles != 0) {
    if (toggles > 0) toggles--;
    pin_state = !pin_state;
    digitalWrite(tone_pin, pin_state ? HIGH : LOW);
  }
  else {
    pin_state = false;
    noTone(tone_pin);
  }
}
