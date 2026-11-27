#ifndef HAL_CONFIG
#define HAL_CONFIG

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define MAX_ARR ARR_TIM
#define BLDC_POLER_PAIR		7

#define INL_A_Pin GPIO_PIN_13
#define INL_A_GPIO_Port GPIOB
#define INL_B_Pin GPIO_PIN_14
#define INL_B_GPIO_Port GPIOB
#define INL_C_Pin GPIO_PIN_15
#define INL_C_GPIO_Port GPIOB

/* ---- Tunable parameters, see the notes on how to choose them ---- */
#define DRV_GATE_CURRENT	DRV8301_GATE_CURRENT_0P25A
#define DRV_OC_MODE			DRV8301_OC_MODE_LATCH_SHUTDOWN
#define DRV_OC_ADJ			10		/* placeholder: pick from the OC_ADJ_SET table */
#define DRV_AMP_GAIN		10		/* internal amp unused, keep a valid value */

/* ---- AS5047P on the old hall connector (bit-banged SPI, see as5047p.c) ----
 * PC6/PC7/PC8 have no SPI alternate function, so SPI is done in software.
 * Mapping from the board: CS=PC8, MISO=PC7, SCK=PC6.
 * (SCK on PC6 rules out USART6 synchronous mode, whose CK is only on PC8,
 * so the bit-bang stays.) */
#define AS5047_GPIO			GPIOC	/* all pins on the same port */
#define AS5047_CS_PIN		8u		/* pin number, not GPIO_PIN_x mask */
#define AS5047_MISO_PIN		7u
#define AS5047_SCK_PIN		6u
/* Define this only if the AS5047P MOSI is routed to the MCU. If it is not,
 * MOSI must be tied HIGH on the board: every frame is then 0xFFFF, which is
 * "read ANGLECOM" - exactly what FOC needs. Floating MOSI = garbage. */
/* #define AS5047_MOSI_PIN	x */

#define AS5047_SCK_HALF_NS	120u	/* half SCK period -> about 3 MHz incl. overhead (max 10 MHz) */
#define AS5047_CS_SETUP_NS	400u	/* CSn fall -> first SCK, and CSn high time (datasheet: >= 350 ns) */


#ifdef __cplusplus
}
#endif

#endif
