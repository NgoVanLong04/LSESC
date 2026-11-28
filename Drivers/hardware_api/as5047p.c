/*
 * as5047p.c - AS5047P over bit-banged SPI (mode 1: CPOL=0, CPHA=1, 16 bit).
 *
 * Why bit-bang: the encoder is wired to PC6/PC7/PC8 (old hall pins), which
 * have no SPI alternate function on the STM32F405.
 *
 * Timing uses the DWT cycle counter, so it does not depend on the compiler
 * optimisation level. GPIO is driven through BSRR/IDR directly (no HAL) so a
 * frame takes about 6 us at 168 MHz.
 */

#include <stddef.h>

#include "as5047p.h"
#include "hal_config.h"
#include "main.h"

#define CS_BIT		(1u << AS5047_CS_PIN)
#define SCK_BIT		(1u << AS5047_SCK_PIN)
#define MISO_BIT	(1u << AS5047_MISO_PIN)
#define SET(b)		(b)
#define RST(b)		((uint32_t)(b) << 16)

/* Read ANGLECOM (0x3FFF): bit14 = read, bit15 = even parity -> 0xFFFF.
 * Same word a MOSI tied high sends, so both wirings behave the same. */
#define CMD_READ_ANGLECOM	0xFFFFu

volatile uint16_t g_as5047_raw;
volatile uint16_t g_as5047_frame;
volatile uint32_t g_as5047_err_parity;
volatile uint32_t g_as5047_err_ef;

static uint32_t s_half_cyc;
static uint32_t s_cs_cyc;
static uint32_t s_t_cs_high;	/* DWT->CYCCNT when CSn last went high */
static volatile int s_ready;

__attribute__((always_inline)) static inline void wait_cycles(uint32_t n) {
	const uint32_t t0 = DWT->CYCCNT;
	while ((DWT->CYCCNT - t0) < n) {
	}
}

static uint32_t ns_to_cycles(uint32_t ns) {
	return (uint32_t)(((uint64_t)SystemCoreClock * ns + 999999999u) / 1000000000u);
}

/* Even parity over all 16 bits must hold for a valid frame.
 * XOR-fold instead of __builtin_popcount: at -O0 the builtin becomes a libgcc
 * call (__popcountsi2) inside the FOC interrupt. */
__attribute__((always_inline)) static inline int parity_ok(uint16_t w) {
	w ^= (uint16_t)(w >> 8);
	w ^= (uint16_t)(w >> 4);
	w ^= (uint16_t)(w >> 2);
	w ^= (uint16_t)(w >> 1);
	return (w & 1u) == 0u;
}

void as5047p_init(void) {
	const uint32_t pins = CS_BIT | SCK_BIT | MISO_BIT
#ifdef AS5047_MOSI_PIN
			| (1u << AS5047_MOSI_PIN)
#endif
			;

	s_ready = 0;

	/* The pins used to be hall inputs with EXTI on both edges. DeInit clears
	 * their EXTI lines too, otherwise every SCK edge would fire the old hall
	 * ISR. EXTI9_5 only served the halls, so it goes off as well. */
	HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);
	HAL_GPIO_DeInit(AS5047_GPIO, pins);
	__HAL_GPIO_EXTI_CLEAR_IT(pins);
	HAL_NVIC_ClearPendingIRQ(EXTI9_5_IRQn);

	AS5047_GPIO->BSRR = SET(CS_BIT) | RST(SCK_BIT);	/* idle: CS high, SCK low */

	GPIO_InitTypeDef gi = {0};
	gi.Pin = CS_BIT | SCK_BIT
#ifdef AS5047_MOSI_PIN
			| (1u << AS5047_MOSI_PIN)
#endif
			;
	gi.Mode = GPIO_MODE_OUTPUT_PP;
	gi.Pull = GPIO_NOPULL;
	gi.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	HAL_GPIO_Init(AS5047_GPIO, &gi);

#ifdef AS5047_MOSI_PIN
	AS5047_GPIO->BSRR = SET(1u << AS5047_MOSI_PIN);	/* constant 0xFFFF command */
#endif

	gi.Pin = MISO_BIT;
	gi.Mode = GPIO_MODE_INPUT;
	gi.Pull = GPIO_PULLUP;			/* MISO is Hi-Z while CSn is high */
	HAL_GPIO_Init(AS5047_GPIO, &gi);

	/* DWT cycle counter for the bit timing */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	s_half_cyc = ns_to_cycles(AS5047_SCK_HALF_NS);
	s_cs_cyc = ns_to_cycles(AS5047_CS_SETUP_NS);

	/* First answer after power-up is meaningless; two frames also clear EF. */
	(void)as5047p_transfer(CMD_READ_ANGLECOM);
	(void)as5047p_transfer(CMD_READ_ANGLECOM);

	s_ready = 1;
}

/* Always optimised: the project builds at -O0, which would roughly double
 * the frame time spent inside the FOC interrupt. */
__attribute__((optimize("O2")))
uint16_t as5047p_transfer(uint16_t tx) {
	GPIO_TypeDef *const p = AS5047_GPIO;
	uint32_t rx = 0;
	(void)tx;	/* without a MOSI pin the board sends 0xFFFF regardless */

	/* CSn must have been high for >= 350 ns. Frames are normally a whole control
	 * period apart, so this does not wait; it only matters for back-to-back
	 * frames (as5047p_init) and costs nothing in the FOC interrupt. */
	while ((DWT->CYCCNT - s_t_cs_high) < s_cs_cyc) {
	}

	p->BSRR = RST(CS_BIT);
	wait_cycles(s_cs_cyc);

	for (int i = 15; i >= 0; i--) {
#ifdef AS5047_MOSI_PIN
		p->BSRR = ((tx >> i) & 1u) ? SET(1u << AS5047_MOSI_PIN)
								   : RST(1u << AS5047_MOSI_PIN);
#endif
		/* Rising edge: AS5047P shifts the next MISO bit out */
		p->BSRR = SET(SCK_BIT);
		wait_cycles(s_half_cyc);

		/* Falling edge: both sides sample. MISO has been stable for half a period. */
		rx = (rx << 1) | ((p->IDR & MISO_BIT) ? 1u : 0u);
		p->BSRR = RST(SCK_BIT);
		wait_cycles(s_half_cyc);
	}

	p->BSRR = SET(CS_BIT);
	s_t_cs_high = DWT->CYCCNT;	/* the next frame waits for CSn high time itself */

#ifdef AS5047_MOSI_PIN
	p->BSRR = SET(1u << AS5047_MOSI_PIN);
#endif

	return (uint16_t)rx;
}

/* Same reason as as5047p_transfer: called from the FOC interrupt of a -O0 build. */
__attribute__((optimize("O2")))
as5047_status_t as5047p_read(uint16_t *raw) {
	if (!s_ready) {
		if (raw != NULL) {
			*raw = g_as5047_raw;
		}
		return AS5047_ERR_NOINIT;
	}

	const uint16_t f = as5047p_transfer(CMD_READ_ANGLECOM);
	g_as5047_frame = f;

	if (!parity_ok(f)) {
		g_as5047_err_parity++;
		if (raw != NULL) {
			*raw = g_as5047_raw;
		}
		return AS5047_ERR_PARITY;
	}

	if (f & 0x4000u) {
		/* EF: the datasheet says "an error occurred in the previous SPI command
		 * frame" (framing / invalid command / parity). It only states that
		 * reading ERRFL (0x0001) clears the ERRFL register; it does NOT say a
		 * good frame clears EF. Without MOSI we cannot read ERRFL, so
		 * "EF clears by itself on the next good frame" is the behaviour
		 * observed on this board, not a documented one. If g_as5047_err_ef ever
		 * keeps counting after a glitch, wire MOSI and read ERRFL here. */
		g_as5047_err_ef++;
		if (raw != NULL) {
			*raw = g_as5047_raw;
		}
		return AS5047_ERR_EF;
	}

	const uint16_t a = f & 0x3FFFu;
	g_as5047_raw = a;
	if (raw != NULL) {
		*raw = a;
	}
	return AS5047_OK;
}
