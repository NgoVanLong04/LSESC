/*
 * as5047p.h - AS5047P magnetic encoder, bit-banged SPI on the old hall pins.
 *
 * Pins and timing are in hal_config.h.
 *
 * Call as5047p_read() from the FOC interrupt (ADC injected callback), never
 * from a task: it is short (~6 us), lock-free and does not touch FreeRTOS.
 * Only ONE context may call it (the bus has no lock).
 *
 * Latency: the AS5047P answers a command in the NEXT frame. Since every frame
 * is the same command (read ANGLECOM), each read returns the angle latched at
 * the end of the previous frame, i.e. one control period old. Compensate with
 * angle += omega * Ts if it matters at high speed.
 */

#ifndef AS5047P_H_
#define AS5047P_H_

#include <stdint.h>

#define AS5047_CPR			16384u		/* 14 bit per mechanical turn */

typedef enum {
	AS5047_OK = 0,
	AS5047_ERR_PARITY = -1,		/* frame corrupted (wiring / noise / timing) */
	AS5047_ERR_EF = -2,			/* chip flagged an error on the previous frame */
	AS5047_ERR_NOINIT = -3,
} as5047_status_t;

/* Debug watch values */
extern volatile uint16_t g_as5047_raw;			/* last good angle 0..16383 */
extern volatile uint16_t g_as5047_frame;		/* last raw 16-bit frame */
extern volatile uint32_t g_as5047_err_parity;
extern volatile uint32_t g_as5047_err_ef;

/* Reconfigures the pins (removes the hall EXTI), primes the encoder.
 * Call once from a task before the FOC interrupt starts reading. */
void as5047p_init(void);

/* Reads the compensated angle (ANGLECOM). On error *raw keeps the last good
 * value, so the caller can decide to coast for a cycle or fault. */
as5047_status_t as5047p_read(uint16_t *raw);

/* One raw 16-bit frame (CS low, 16 clocks, CS high). */
uint16_t as5047p_transfer(uint16_t tx);

static inline float as5047p_raw_to_rad(uint16_t raw) {
	return (float)raw * (6.28318530718f / (float)AS5047_CPR);
}

#endif /* AS5047P_H_ */
