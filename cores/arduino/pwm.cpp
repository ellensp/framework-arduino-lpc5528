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

#include "pwm.h"

/*******************************************************************************
 * Variables
 ******************************************************************************/
uint32_t ResulotionBit = 100;
uint8_t  sct_init_flag = 1;


/*******************************************************************************
 * PWM Functions
 ******************************************************************************/

void analogWriteResolution(uint16_t bit)
{
	SCTIMER_StopTimer(SCT0, (uint32_t)kSCTIMER_Counter_U);
	if(bit>=100&&bit<=65535)
	{
   		ResulotionBit = bit;
	}
	SCTIMER_StartTimer(SCT0, (uint32_t)kSCTIMER_Counter_U);
}

void analogWrite(uint8_t pwm_pin,uint16_t pwm_duty)
{
    uint32_t freq = 0;
	uint32_t pwm_freq=0;
	uint32_t pwm_period = 0;
	uint32_t pwm_pulse = 0;
	sctimer_config_t sctimerInfo;

	SCTIMER_GetDefaultConfig(&sctimerInfo);
	sctimerInfo.enableCounterUnify = false;
	freq = CLOCK_GetFreq(kCLOCK_BusClk);
	pwm_freq = PwmFrequency;

	pwm_period = freq / pwm_freq -1;
	pwm_pulse = pwm_period * pwm_duty / ResulotionBit;
    SCTIMER_StopTimer(SCT0, (uint32_t)kSCTIMER_Counter_L);

	if(sct_init_flag == 1)
	{
		/* Initialize SCTimer module */
		SCTIMER_Init(SCT0, &sctimerInfo);
		SCT0->CONFIG &= ~(1 << 0);      // two 16-bit timers,
		SCT0->CONFIG |= ( 1 << 17);     // auto limit
		SCT0->MATCHREL[0] = pwm_period; // match 0
		SCT0->EV[0].STATE = 0XFFFFFFFF; // event 0 happens in all states
		SCT0->EV[0].CTRL = (1 << 12);   // match 0 condition only
		sct_init_flag= 2;
	}
    CLOCK_EnableClock(kCLOCK_Iocon);
	switch(pwm_pin)
	{
		//SCT_OUT0
		case 0x02: //PIO0_2
		case 0x11: //PIO0_17
		case 0x24: //PIO1_4
		case 0x37: //PIO1_23
        if(pwm_pin==0x02) IOCON_PinMuxSet(IOCON, 0U, 2U,  SCTOUT_PIN_CONFIG_03);
				if(pwm_pin==0x11) IOCON_PinMuxSet(IOCON, 0U, 17U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x24) IOCON_PinMuxSet(IOCON, 1U, 4U,  SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x37) IOCON_PinMuxSet(IOCON, 1U, 23U, SCTOUT_PIN_CONFIG_02);
				SCT0->MATCHREL[1] = pwm_pulse;// match 1 used for duty cycle
				SCT0->EV[1].STATE = 0XFFFFFFFF; // event 1 happens in all states
				SCT0->EV[1].CTRL = (0x1 << 0) | (1 << 12); // match 1 condition only
				SCT0->OUT[0].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT0
				SCT0->OUT[0].CLR = ( 1 << 1); // event 1 will clear SCTx_OUT0
		break;

		//SCT_OUT1
		case 0x03: //PIO0_3
		case 0x12: //PIO0_18
		case 0x28: //PIO1_8
		case 0x38: //PIO1_24
			  if(pwm_pin==0x03) IOCON_PinMuxSet(IOCON, 0U, 3U,  SCTOUT_PIN_CONFIG_03);
				if(pwm_pin==0x12) IOCON_PinMuxSet(IOCON, 0U, 18U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x28) IOCON_PinMuxSet(IOCON, 1U, 8U,  SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x38) IOCON_PinMuxSet(IOCON, 1U, 24U, SCTOUT_PIN_CONFIG_02);
				SCT0->MATCHREL[2] = pwm_pulse;// match 2 used for duty cycle
				SCT0->EV[2].STATE = 0XFFFFFFFF; // event 2 happens in all states
				SCT0->EV[2].CTRL = (0x2 << 0) | (1 << 12); // match 2 condition only
				SCT0->OUT[1].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT1
				SCT0->OUT[1].CLR = ( 1 << 2); // event 2 will clear SCTx_OUT1
		break;

		//SCT_OUT2
		case 0x0A: //P0_10
        case 0x0F: //P0_15
		case 0x13: //P0_19
		case 0x29: //P1_09
		case 0x39: //P1_25
			  if(pwm_pin==0x0A) IOCON_PinMuxSet(IOCON, 0U, 10U, SCTOUT_PIN_CONFIG_05);
				if(pwm_pin==0x0F) IOCON_PinMuxSet(IOCON, 0U, 15U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x13) IOCON_PinMuxSet(IOCON, 0U, 19U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x29) IOCON_PinMuxSet(IOCON, 1U, 9U,  SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x39) IOCON_PinMuxSet(IOCON, 1U, 25U, SCTOUT_PIN_CONFIG_02);
				SCT0->MATCHREL[3] = pwm_pulse;// match 3 used for duty cycle
				SCT0->EV[3].STATE = 0XFFFFFFFF; // event 3 happens in all states
				SCT0->EV[3].CTRL = (0x3 << 0) | (1 << 12); // match 3 condition only
				SCT0->OUT[2].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT2
				SCT0->OUT[2].CLR = ( 1 << 3); // event 3 will clear SCTx_OUT2
		break;

		//SCT_OUT3
		case 0x16: //P0_22
		case 0x1F: //P0_31
		case 0x2A: //P1_10
		case 0x3A: //P1_26
			    if(pwm_pin==0x16) IOCON_PinMuxSet(IOCON, 0U, 22U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x1F) IOCON_PinMuxSet(IOCON, 0U, 31U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x2A) IOCON_PinMuxSet(IOCON, 1U, 10U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x3A) IOCON_PinMuxSet(IOCON, 1U, 26U, SCTOUT_PIN_CONFIG_02);
				SCT0->MATCHREL[4] = pwm_pulse;// match 4 used for duty cycle
				SCT0->EV[4].STATE = 0XFFFFFFFF; // event 4 happens in all states
				SCT0->EV[4].CTRL = (0x4 << 0) | (1 << 12); // match 4 condition only
				SCT0->OUT[3].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT3
				SCT0->OUT[3].CLR = ( 1 << 4); // event 4 will clear SCTx_OUT3
		break;

		//SCT_OUT4
		case 0x17: //P0_23
		case 0x23: //P1_03
		case 0x31: //P1_17
			    if(pwm_pin==0x17) IOCON_PinMuxSet(IOCON, 0U, 23U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x23) IOCON_PinMuxSet(IOCON, 1U, 3U,  SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x31) IOCON_PinMuxSet(IOCON, 1U, 17U, SCTOUT_PIN_CONFIG_04);
				SCT0->MATCHREL[5] = pwm_pulse;// match 5 used for duty cycle
				SCT0->EV[5].STATE = 0XFFFFFFFF; // event 5 happens in all states
				SCT0->EV[5].CTRL = (0x5 << 0) | (1 << 12); // match 5 condition only
				SCT0->OUT[4].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT4
				SCT0->OUT[4].CLR = ( 1 << 5); // event 5 will clear SCTx_OUT4
		break;

		//SCT_OUT5
		case 0x1A: //P0_26
		case 0x32: //P1_18
			    if(pwm_pin==0x1A) IOCON_PinMuxSet(IOCON, 0U, 26U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x32) IOCON_PinMuxSet(IOCON, 1U, 18U, SCTOUT_PIN_CONFIG_04);
				SCT0->MATCHREL[6] = pwm_pulse;// match 6 used for duty cycle
				SCT0->EV[6].STATE = 0XFFFFFFFF; // event 6 happens in all states
				SCT0->EV[6].CTRL = (0x6 << 0) | (1 << 12); // match 6 condition only
				SCT0->OUT[5].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT5
				SCT0->OUT[5].CLR = ( 1 << 6); // event 6 will clear SCTx_OUT5
		break;

		//SCT_OUT6
		case 0x1B: //P0_27
		case 0x3F: //P1_31
			    if(pwm_pin==0x1B) IOCON_PinMuxSet(IOCON, 0U, 27U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x3F) IOCON_PinMuxSet(IOCON, 1U, 31U, SCTOUT_PIN_CONFIG_04);
				SCT0->MATCHREL[7] = pwm_pulse;// match 7 used for duty cycle
				SCT0->EV[7].STATE = 0XFFFFFFFF; // event 7 happens in all states
				SCT0->EV[7].CTRL = (0x7 << 0) | (1 << 12); // match 7 condition only
				SCT0->OUT[6].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT6
				SCT0->OUT[6].CLR = ( 1 << 7); // event 7 will clear SCTx_OUT6
		break;

        //SCT_OUT7
		case 0x1C: //P0_28
		case 0x33: //P1_19
			    if(pwm_pin==0x1C) IOCON_PinMuxSet(IOCON, 0U, 28U, SCTOUT_PIN_CONFIG_04);
				if(pwm_pin==0x33) IOCON_PinMuxSet(IOCON, 1U, 19U, SCTOUT_PIN_CONFIG_02);
				SCT0->MATCHREL[8] = pwm_pulse;// match 5 used for duty cycle
				SCT0->EV[8].STATE = 0XFFFFFFFF; // event 5 happens in all states
				SCT0->EV[8].CTRL = (0x8 << 0) | (1 << 12); // match 8 condition only
				SCT0->OUT[7].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT4
				SCT0->OUT[7].CLR = ( 1 << 8); // event 5 will clear SCTx_OUT4
		break;

		//SCT_OUT8
		case 0x1D: //P0_29
			    IOCON_PinMuxSet(IOCON, 0U, 29U, SCTOUT_PIN_CONFIG_04);
				SCT0->MATCHREL[9] = pwm_pulse;// match 6 used for duty cycle
				SCT0->EV[9].STATE = 0XFFFFFFFF; // event 6 happens in all states
				SCT0->EV[9].CTRL = (0x9 << 0) | (1 << 12); // match 6 condition only
				SCT0->OUT[8].SET = ( 1 << 0); 	// event 0 will set SCTx_OUT5
				SCT0->OUT[8].CLR = ( 1 << 9); // event 6 will clear SCTx_OUT5
		break;

		//SCT_OUT9
	    case 0x1E: //P0_30
			    IOCON_PinMuxSet(IOCON, 0U, 30U, SCTOUT_PIN_CONFIG_04);
				SCT0->MATCHREL[10] = pwm_pulse;             // match 7 used for duty cycle
				SCT0->EV[10].STATE = 0XFFFFFFFF;            // event 7 happens in all states
				SCT0->EV[10].CTRL = (0xA << 0) | (1 << 12); // match 7 condition only
				SCT0->OUT[9].SET = ( 1 << 0); 	            // event 0 will set SCTx_OUT6
				SCT0->OUT[9].CLR = ( 1 << 10);              // event 7 will clear SCTx_OUT6
		break;

		default :
		break;
	}
	CLOCK_DisableClock(kCLOCK_Iocon);
	SCTIMER_StartTimer(SCT0, (uint32_t)kSCTIMER_Counter_L);
}


void analogWriteDuty(uint8_t pwm_pin,uint16_t pwm_duty) {
	uint32_t pwm_pulse = 0;
	SCT0->CONFIG |= (1 << 7);

	pwm_pulse = SCT0->MATCHREL[0] * pwm_duty / ResulotionBit;
	SCT0->MATCHREL[(pwm_pin + 1)] = pwm_pulse;

	SCT0->CONFIG &= ~(1 << 7);
}


/*******************************************************************************
 * CTIMER PWM
 *
 * The SCTimer above gives ten PWM outputs that all share one cycle length
 * (UM11126 27 "features"). Some pins have no SCTimer output at all, and a
 * second, independent PWM frequency is often needed (a servo at 50 Hz next to
 * heaters and fans in the kHz range), so the standard counter/timers are
 * offered here as well.
 *
 * Each CTIMER provides three single edge controlled PWM outputs on MAT[2:0];
 * one further match register - MR3 here - sets the cycle length
 * (UM11126 25.6.12). Per UM11126 25.7.1 the outputs go LOW at the start of
 * every cycle and HIGH when their own match fires, so the match value is the
 * inverse of the duty cycle, and a match beyond the cycle length never fires
 * and leaves the output LOW.
 *
 * CTIMER0 and CTIMER1 are the Marlin step and temperature timers and CTIMER4
 * is used by SoftwareSerial, so only CTIMER2 and CTIMER3 are exposed.
 ******************************************************************************/

#define CTIMER_PWM_COUNT       2      // CTIMER2 and CTIMER3
#define CTIMER_PWM_FIRST       2      // index 0 refers to CTIMER2
#define CTIMER_PWM_DEFAULT_HZ  1000

typedef struct {
  uint8_t pin;    // port << 5 | bit
  uint8_t timer;  // CTIMER number
  uint8_t match;  // match/output 0..2
  uint8_t func;   // IOCON function select
} ctimer_pwm_pin_t;

/* From the LPC55S2x/LPC552x data sheet pin description tables. */
static const ctimer_pwm_pin_t ctimer_pwm_pins[] = {
  // CTIMER2
  { P0_10, 2, 0, 3 }, { P1_05, 2, 0, 3 },
  { P1_04, 2, 1, 3 }, { P1_06, 2, 1, 3 },
  { P0_11, 2, 2, 2 }, { P1_07, 2, 2, 3 },
  // CTIMER3
  { P0_05, 3, 0, 3 },
  { P1_19, 3, 1, 3 },
  { P0_27, 3, 2, 3 }, { P1_21, 3, 2, 3 },
};

static CTIMER_Type *const ctimer_pwm_base[CTIMER_PWM_COUNT] = { CTIMER2, CTIMER3 };
static const clock_attach_id_t ctimer_pwm_clk[CTIMER_PWM_COUNT] = { kPLL0_to_CTIMER2, kPLL0_to_CTIMER3 };

static uint32_t ctimer_pwm_period[CTIMER_PWM_COUNT]    = { 0, 0 };
static uint32_t ctimer_pwm_duty[CTIMER_PWM_COUNT][3]   = { { 0, 0, 0 }, { 0, 0, 0 } };  // Q16 fraction

static const ctimer_pwm_pin_t *ctimer_pwm_lookup(const uint8_t pin) {
  for (uint32_t i = 0; i < sizeof(ctimer_pwm_pins) / sizeof(ctimer_pwm_pins[0]); i++)
    if (ctimer_pwm_pins[i].pin == pin) return &ctimer_pwm_pins[i];
  return NULL;
}

/* Apply a Q16 duty fraction to one match output. */
static void ctimer_pwm_apply(const uint8_t idx, const uint8_t match) {
  CTIMER_Type *base = ctimer_pwm_base[idx];
  const uint32_t period = ctimer_pwm_period[idx];
  const uint32_t duty   = ctimer_pwm_duty[idx][match];

  if (duty == 0U)               // never matches -> output stays LOW
    base->MR[match] = period + 1U;
  else if (duty >= 0x10000U)    // matches at count 0 -> HIGH for the whole cycle
    base->MR[match] = 0U;
  else
    base->MR[match] = period - (uint32_t)(((uint64_t)period * duty) >> 16);
}

static void ctimer_pwm_set_period(const uint8_t idx, const uint32_t frequency) {
  CTIMER_Type *base = ctimer_pwm_base[idx];
  const uint32_t clk = CLOCK_GetCTimerClkFreq(idx + CTIMER_PWM_FIRST);
  uint32_t period = frequency ? (clk / frequency) : 0U;
  if (period < 2U) period = 2U;

  ctimer_pwm_period[idx] = period - 1U;
  base->MR[3] = period - 1U;

  // Re-apply every enabled channel so duty cycles survive a frequency change.
  for (uint8_t m = 0; m < 3; m++)
    if (base->PWMC & (1UL << m)) ctimer_pwm_apply(idx, m);
}

static void ctimer_pwm_init(const uint8_t idx, const uint32_t frequency) {
  if (ctimer_pwm_period[idx]) return;   // already running

  ctimer_config_t config;
  CTIMER_GetDefaultConfig(&config);
  CLOCK_AttachClk(ctimer_pwm_clk[idx]);
  CTIMER_Init(ctimer_pwm_base[idx], &config);

  CTIMER_Type *base = ctimer_pwm_base[idx];
  base->PR   = 0U;              // count at the full timer clock
  base->MCR |= (1UL << 10);     // MR3R: reset TC when MR3 matches
  ctimer_pwm_set_period(idx, frequency);
  base->TCR  = 1U;              // enable the counter
}

//********************************************
void pwm_init(const uint16_t frequency) {
    uint32_t Clockfreq = 0;
	// uint32_t pwm_period = 0;
	sctimer_config_t sctimerInfo;

	SCTIMER_GetDefaultConfig(&sctimerInfo);
	// sctimerInfo.enableCounterUnify = false;
	Clockfreq = CLOCK_GetFreq(kCLOCK_BusClk);

	// pwm_period = (Clockfreq / frequency) -1;
    // SCTIMER_StopTimer(SCT0, (uint32_t)kSCTIMER_Counter_L);
	// SCTIMER_StopTimer(SCT0, (uint32_t)kSCTIMER_Counter_U);

	/* Initialize SCTimer module */
	SCTIMER_Init(SCT0, &sctimerInfo);
	SCT0->CONFIG |= (1 << 0);       // 32-bit timers,
	// SCT0->CONFIG &= ~(1 << 0);       // two 16-bit timers,
	SCT0->CONFIG |= ( 1 << 17);      // auto limit
	// SCT0->MATCHREL[0] = pwm_period;  // match 0
	SCT0->MATCHREL[0] = (Clockfreq / frequency) -1;  // match 0
	SCT0->EV[0].STATE = 0XFFFFFFFF;  // event 0 happens in all states
	SCT0->EV[0].CTRL = (1 << 12);    // match 0 condition only
}


bool pwm_attach_pin(const uint8_t pwm_pin, const uint32_t value) {
	    uint32_t pwm_pulse = 0;

		// Pins with a CTIMER match output are driven from CTIMER2/CTIMER3,
		// which have their own cycle length independent of the SCTimer.
		const ctimer_pwm_pin_t * const ct = ctimer_pwm_lookup(pwm_pin);
		if (ct) {
			const uint8_t idx = ct->timer - CTIMER_PWM_FIRST;
			ctimer_pwm_init(idx, CTIMER_PWM_DEFAULT_HZ);
			CLOCK_EnableClock(kCLOCK_Iocon);
			IOCON_PinMuxSet(IOCON, get_gpio_port(pwm_pin), get_gpio_pin(pwm_pin),
			                (uint32_t)ct->func | 0x100u);
			CLOCK_DisableClock(kCLOCK_Iocon);
			ctimer_pwm_duty[idx][ct->match] =
				ResulotionBit ? (uint32_t)(((uint64_t)value << 16) / ResulotionBit) : 0U;
			ctimer_pwm_apply(idx, ct->match);
			ctimer_pwm_base[idx]->PWMC |= (1UL << ct->match);
			return true;
		}

		// The SCTimer needs its cycle length set before any output is useful.
		// Callers that never call pwm_init() (Marlin's heater/fan PWM) would
		// otherwise attach against a zero period.
		if (SCT0->MATCHREL[0] == 0U) pwm_init(PwmFrequency);

		pwm_pulse = SCT0->MATCHREL[0] * value / ResulotionBit;
	    CLOCK_EnableClock(kCLOCK_Iocon);
		switch(pwm_pin)
		{
			//SCT_OUT0
			case 0x02: //PIO0_2
			case 0x11: //PIO0_17
			case 0x24: //PIO1_4
			case 0x37: //PIO1_23
					if(pwm_pin==0x02) IOCON_PinMuxSet(IOCON, 0U, 2U,  SCTOUT_PIN_CONFIG_03);
					if(pwm_pin==0x11) IOCON_PinMuxSet(IOCON, 0U, 17U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x24) IOCON_PinMuxSet(IOCON, 1U, 4U,  SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x37) IOCON_PinMuxSet(IOCON, 1U, 23U, SCTOUT_PIN_CONFIG_02);
					SCT0->MATCHREL[1] = SCT0->MATCHREL[0] * value / ResulotionBit;
					// SCT0->MATCHREL[1] = pwm_pulse;             // match 1 used for duty cycle
					SCT0->EV[1].STATE = 0XFFFFFFFF;            // event 1 happens in all states
					SCT0->EV[1].CTRL = (0x1 << 0) | (1 << 12); // match 1 condition only
					SCT0->OUT[0].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT0
					SCT0->OUT[0].CLR = ( 1 << 1);              // event 1 will clear SCTx_OUT0
			break;

			//SCT_OUT1
			case 0x03: //PIO0_3
			case 0x12: //PIO0_18
			case 0x28: //PIO1_8
			case 0x38: //PIO1_24
					if(pwm_pin==0x03) IOCON_PinMuxSet(IOCON, 0U, 3U,  SCTOUT_PIN_CONFIG_03);
					if(pwm_pin==0x12) IOCON_PinMuxSet(IOCON, 0U, 18U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x28) IOCON_PinMuxSet(IOCON, 1U, 8U,  SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x38) IOCON_PinMuxSet(IOCON, 1U, 24U, SCTOUT_PIN_CONFIG_02);
					SCT0->MATCHREL[2] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 2 used for duty cycle
					SCT0->EV[2].STATE = 0XFFFFFFFF;            // event 2 happens in all states
					SCT0->EV[2].CTRL = (0x2 << 0) | (1 << 12); // match 2 condition only
					SCT0->OUT[1].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT1
					SCT0->OUT[1].CLR = ( 1 << 2);              // event 2 will clear SCTx_OUT1
			break;

			//SCT_OUT2
			case 0x0A: //P0_10
			case 0x0F: //P0_15
			case 0x13: //P0_19
			case 0x29: //P1_09
			case 0x39: //P1_25
					if(pwm_pin==0x0A) IOCON_PinMuxSet(IOCON, 0U, 10U, SCTOUT_PIN_CONFIG_05);
					if(pwm_pin==0x0F) IOCON_PinMuxSet(IOCON, 0U, 15U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x13) IOCON_PinMuxSet(IOCON, 0U, 19U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x29) IOCON_PinMuxSet(IOCON, 1U, 9U,  SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x39) IOCON_PinMuxSet(IOCON, 1U, 25U, SCTOUT_PIN_CONFIG_02);
					SCT0->MATCHREL[3] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 3 used for duty cycle
					SCT0->EV[3].STATE = 0XFFFFFFFF;            // event 3 happens in all states
					SCT0->EV[3].CTRL = (0x3 << 0) | (1 << 12); // match 3 condition only
					SCT0->OUT[2].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT2
					SCT0->OUT[2].CLR = ( 1 << 3);              // event 3 will clear SCTx_OUT2
			break;

			//SCT_OUT3
			case 0x16: //P0_22
			case 0x1F: //P0_31
			case 0x2A: //P1_10
			case 0x3A: //P1_26
					if(pwm_pin==0x16) IOCON_PinMuxSet(IOCON, 0U, 22U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x1F) IOCON_PinMuxSet(IOCON, 0U, 31U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x2A) IOCON_PinMuxSet(IOCON, 1U, 10U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x3A) IOCON_PinMuxSet(IOCON, 1U, 26U, SCTOUT_PIN_CONFIG_02);
					SCT0->MATCHREL[4] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 4 used for duty cycle
					SCT0->EV[4].STATE = 0XFFFFFFFF;            // event 4 happens in all states
					SCT0->EV[4].CTRL = (0x4 << 0) | (1 << 12); // match 4 condition only
					SCT0->OUT[3].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT3
					SCT0->OUT[3].CLR = ( 1 << 4);              // event 4 will clear SCTx_OUT3
			break;

			//SCT_OUT4
			case 0x17: //P0_23
			case 0x23: //P1_03
			case 0x31: //P1_17
					if(pwm_pin==0x17) IOCON_PinMuxSet(IOCON, 0U, 23U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x23) IOCON_PinMuxSet(IOCON, 1U, 3U,  SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x31) IOCON_PinMuxSet(IOCON, 1U, 17U, SCTOUT_PIN_CONFIG_04);
					SCT0->MATCHREL[5] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 5 used for duty cycle
					SCT0->EV[5].STATE = 0XFFFFFFFF;            // event 5 happens in all states
					SCT0->EV[5].CTRL = (0x5 << 0) | (1 << 12); // match 5 condition only
					SCT0->OUT[4].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT4
					SCT0->OUT[4].CLR = ( 1 << 5);              // event 5 will clear SCTx_OUT4
			break;

			//SCT_OUT5
			case 0x1A: //P0_26
			case 0x32: //P1_18
					if(pwm_pin==0x1A) IOCON_PinMuxSet(IOCON, 0U, 26U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x32) IOCON_PinMuxSet(IOCON, 1U, 18U, SCTOUT_PIN_CONFIG_04);
					SCT0->MATCHREL[6] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 6 used for duty cycle
					SCT0->EV[6].STATE = 0XFFFFFFFF;            // event 6 happens in all states
					SCT0->EV[6].CTRL = (0x6 << 0) | (1 << 12); // match 6 condition only
					SCT0->OUT[5].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT5
					SCT0->OUT[5].CLR = ( 1 << 6);              // event 6 will clear SCTx_OUT5
			break;

			//SCT_OUT6
			case 0x1B: //P0_27
			case 0x3F: //P1_31
					if(pwm_pin==0x1B) IOCON_PinMuxSet(IOCON, 0U, 27U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x3F) IOCON_PinMuxSet(IOCON, 1U, 31U, SCTOUT_PIN_CONFIG_04);
					SCT0->MATCHREL[7] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 7 used for duty cycle
					SCT0->EV[7].STATE = 0XFFFFFFFF;            // event 7 happens in all states
					SCT0->EV[7].CTRL = (0x7 << 0) | (1 << 12); // match 7 condition only
					SCT0->OUT[6].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT6
					SCT0->OUT[6].CLR = ( 1 << 7);              // event 7 will clear SCTx_OUT6
			break;

			//SCT_OUT7
			case 0x1C: //P0_28
			case 0x33: //P1_19
					if(pwm_pin==0x1C) IOCON_PinMuxSet(IOCON, 0U, 28U, SCTOUT_PIN_CONFIG_04);
					if(pwm_pin==0x33) IOCON_PinMuxSet(IOCON, 1U, 19U, SCTOUT_PIN_CONFIG_02);
					SCT0->MATCHREL[8] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 5 used for duty cycle
					SCT0->EV[8].STATE = 0XFFFFFFFF;            // event 5 happens in all states
					SCT0->EV[8].CTRL = (0x8 << 0) | (1 << 12); // match 8 condition only
					SCT0->OUT[7].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT4
					SCT0->OUT[7].CLR = ( 1 << 8);              // event 5 will clear SCTx_OUT4
			break;

			//SCT_OUT8
			case 0x1D: //P0_29
					IOCON_PinMuxSet(IOCON, 0U, 29U, SCTOUT_PIN_CONFIG_04);
					SCT0->MATCHREL[9] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 6 used for duty cycle
					SCT0->EV[9].STATE = 0XFFFFFFFF;            // event 6 happens in all states
					SCT0->EV[9].CTRL = (0x9 << 0) | (1 << 12); // match 6 condition only
					SCT0->OUT[8].SET = ( 1 << 0); 	           // event 0 will set SCTx_OUT5
					SCT0->OUT[8].CLR = ( 1 << 9);              // event 6 will clear SCTx_OUT5
			break;

			//SCT_OUT9
			case 0x1E: //P0_30
					IOCON_PinMuxSet(IOCON, 0U, 30U, SCTOUT_PIN_CONFIG_04);
					SCT0->MATCHREL[10] = SCT0->MATCHREL[0] * value / ResulotionBit;             // match 7 used for duty cycle
					SCT0->EV[10].STATE = 0XFFFFFFFF;            // event 7 happens in all states
					SCT0->EV[10].CTRL = (0xA << 0) | (1 << 12); // match 7 condition only
					SCT0->OUT[9].SET = ( 1 << 0); 	            // event 0 will set SCTx_OUT6
					SCT0->OUT[9].CLR = ( 1 << 10);              // event 7 will clear SCTx_OUT6
			break;

			default :
			break;
		}
		CLOCK_DisableClock(kCLOCK_Iocon);
		SCTIMER_StartTimer(SCT0, (uint32_t)kSCTIMER_Counter_U);
		// SCTIMER_StartTimer(SCT0, (uint32_t)kSCTIMER_Counter_L);
		return true;
}

bool pwm_detach_pin(const uint8_t pin) {
		// Release just this output. Stopping the shared counter here would
		// take every other PWM pin down with it - detaching a servo would
		// stop the heater and fan outputs.
		const ctimer_pwm_pin_t * const ct = ctimer_pwm_lookup(pin);
		if (ct) {
			const uint8_t idx = ct->timer - CTIMER_PWM_FIRST;
			ctimer_pwm_base[idx]->PWMC &= ~(1UL << ct->match);
			ctimer_pwm_duty[idx][ct->match] = 0U;
		}
		else {
			const uint8_t ch = pwm_outchannel_id(pin);
			if (ch <= 9) {
				SCT0->OUT[ch].SET = 0U;      // stop the period event setting it
				SCT0->OUT[ch].CLR = 0U;      // stop the duty event clearing it
				SCT0->CONFIG |= (1 << 7);
				SCT0->MATCHREL[ch + 1] = 0U;
				SCT0->CONFIG &= ~(1 << 7);
			}
		}
		pinMode(pin,OUTPUT);
		digitalWrite(pin,LOW);
		return true;
}

uint32_t pwm_get_period(const uint8_t pin) {
	const ctimer_pwm_pin_t * const ct = ctimer_pwm_lookup(pin);
	if (ct) return ctimer_pwm_period[ct->timer - CTIMER_PWM_FIRST] + 1U;
	return (SCT0->MATCHREL[0]+1);
}

bool pwm_set_frequency(const uint8_t pin, const uint32_t frequency) {
	if (frequency == 0U) return false;

	const ctimer_pwm_pin_t * const ct = ctimer_pwm_lookup(pin);
	if (ct) {
		const uint8_t idx = ct->timer - CTIMER_PWM_FIRST;
		if (!ctimer_pwm_period[idx]) return false;
		// Shared by the three match outputs of this CTIMER; duty cycles are
		// re-applied so they keep their ratio across the change.
		ctimer_pwm_set_period(idx, frequency);
		return true;
	}

	if (pwm_outchannel_id(pin) > 9) return false;

	// The SCTimer's cycle length is common to all ten outputs (UM11126 27), so
	// this retunes every SCTimer PWM pin. Rescale the live duty cycles.
	const uint32_t old_period = SCT0->MATCHREL[0] + 1U;
	uint32_t period = CLOCK_GetFreq(kCLOCK_BusClk) / frequency;
	if (period < 2U) period = 2U;

	SCT0->CONFIG |= (1 << 7);
	for (uint8_t ch = 0; ch < 10; ch++) {
		const uint32_t pulse = SCT0->MATCHREL[ch + 1];
		if (pulse) SCT0->MATCHREL[ch + 1] = (uint32_t)(((uint64_t)pulse * period) / old_period);
	}
	SCT0->MATCHREL[0] = period - 1U;
	SCT0->CONFIG &= ~(1 << 7);
	return true;
}

bool pwm_write(const uint8_t pin, const uint32_t value) {
	uint32_t pwm_pulse = 0;
	uint8_t pwmid=0;

	const ctimer_pwm_pin_t * const ct = ctimer_pwm_lookup(pin);
	if (ct) {
		const uint8_t idx = ct->timer - CTIMER_PWM_FIRST;
		if (!ctimer_pwm_period[idx]) return false;   // not attached
		ctimer_pwm_duty[idx][ct->match] =
			ResulotionBit ? (uint32_t)(((uint64_t)value << 16) / ResulotionBit) : 0U;
		ctimer_pwm_apply(idx, ct->match);
		return true;
	}

	SCT0->CONFIG |= (1 << 7);
	pwm_pulse = SCT0->MATCHREL[0] * ((float)(value) / (float)(ResulotionBit));
    pwmid = pwm_outchannel_id(pin);
	if(pwmid>=0&&pwmid<=9) SCT0->MATCHREL[pwmid+1] = pwm_pulse;
    // if(pwmid>=0&&pwmid<=9) SCT0->MATCHREL[pwmid+1] = SCT0->MATCHREL[0] * value / ResulotionBit;
	SCT0->CONFIG &= ~(1 << 7);
	return 1;
}

bool pwm_write_us(const uint8_t pin, const uint32_t value) {
	uint32_t pwm_pulse = 0;
	uint8_t pwmid=0;

    SCT0->CONFIG |= (1 << 7);
	pwm_pulse = CLOCK_GetFreq(kCLOCK_BusClk) / 1000000 * value;
    pwmid = pwm_outchannel_id(pin);
	if(pwmid>=0&&pwmid<=9) SCT0->MATCHREL[pwmid+1] = pwm_pulse;

	SCT0->CONFIG &= ~(1 << 7);
	return 1;
}

uint8_t pwm_outchannel_id(const uint8_t pin) {
	switch(pin)
		{
			//SCT_OUT0
			case 0x02: //PIO0_2
			case 0x11: //PIO0_17
			case 0x24: //PIO1_4
			case 0x37: //PIO1_23
					return 0;
			break;

			//SCT_OUT1
			case 0x03: //PIO0_3
			case 0x12: //PIO0_18
			case 0x28: //PIO1_8
			case 0x38: //PIO1_24
					return 1;
			break;

			//SCT_OUT2
			case 0x0A: //P0_10
			case 0x0F: //P0_15
			case 0x13: //P0_19
			case 0x29: //P1_09
			case 0x39: //P1_25
					return 2;
			break;

			//SCT_OUT3
			case 0x16: //P0_22
			case 0x1F: //P0_31
			case 0x2A: //P1_10
			case 0x3A: //P1_26
					return 3;
			break;

			//SCT_OUT4
			case 0x17: //P0_23
			case 0x23: //P1_03
			case 0x31: //P1_17
					return 4;
			break;

			//SCT_OUT5
			case 0x1A: //P0_26
			case 0x32: //P1_18
					return 5;
			break;

			//SCT_OUT6
			case 0x1B: //P0_27
			case 0x3F: //P1_31
					return 6;
			break;

			//SCT_OUT7
			case 0x1C: //P0_28
			case 0x33: //P1_19
					return 7;
			break;

			//SCT_OUT8
			case 0x1D: //P0_29
					return 8;
			break;

			//SCT_OUT9
			case 0x1E: //P0_30
					return 9;
			break;

			default :
			 		return 100;
			break;
		}
}


bool pwm_pin_has_hardware(const uint8_t pin) {
	return ctimer_pwm_lookup(pin) != NULL || pwm_outchannel_id(pin) <= 9;
}

bool pwm_write_scaled(const uint8_t pin, const uint32_t value, const uint32_t scale) {
	if (scale == 0U) return false;

	const ctimer_pwm_pin_t * const ct = ctimer_pwm_lookup(pin);
	if (ct) {
		const uint8_t idx = ct->timer - CTIMER_PWM_FIRST;
		if (!ctimer_pwm_period[idx]) return false;
		ctimer_pwm_duty[idx][ct->match] = (uint32_t)(((uint64_t)value << 16) / scale);
		ctimer_pwm_apply(idx, ct->match);
		return true;
	}

	const uint8_t ch = pwm_outchannel_id(pin);
	if (ch > 9) return false;

	const uint32_t period = SCT0->MATCHREL[0];
	SCT0->CONFIG |= (1 << 7);
	if (value == 0U) {                       // hold LOW
		SCT0->OUT[ch].SET = 0U;
		SCT0->OUT[ch].CLR = (1UL << (ch + 1));
		SCT0->MATCHREL[ch + 1] = 0U;
	}
	else if (value >= scale) {               // hold HIGH
		SCT0->OUT[ch].SET = (1UL << 0);
		SCT0->OUT[ch].CLR = 0U;
		SCT0->MATCHREL[ch + 1] = period;
	}
	else {
		SCT0->OUT[ch].SET = (1UL << 0);
		SCT0->OUT[ch].CLR = (1UL << (ch + 1));
		SCT0->MATCHREL[ch + 1] = (uint32_t)(((uint64_t)period * value) / scale);
	}
	SCT0->CONFIG &= ~(1 << 7);
	return true;
}
