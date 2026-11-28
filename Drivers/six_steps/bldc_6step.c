#include "main.h"
#include "bldc_6step.h"
#include "drv8301.h"
#include "hal_config.h"

volatile int g_comm_offset = 4;
volatile int g_comm_offset_ccw = 0;
volatile int g_comm_dir = 1;
volatile int g_comm_reverse = 1;

static const int8_t k_hi[6] = { 1, 0, 0, 2, 2, 1 };
static const int8_t k_lo[6] = { 2, 2, 1, 1, 0, 0 };

void bldc_all_float(void) {
	tim_set_duty(0.0f, 0.0f, 0.0f);
	tim_set_mode(PH_FLOAT, PH_FLOAT, PH_FLOAT);
}

int set_phase(int phase, float duty) {
	if (phase < 1 || phase > 6) {
		bldc_all_float();
		return -1;
	}

	int base = g_comm_reverse ? phase : (6 - phase);
	int off = (g_comm_dir >= 0) ? g_comm_offset : g_comm_offset_ccw;
	int step = (base + off) % 6;
	int hi = k_hi[step];
	int lo = k_lo[step];

	phase_state_t mode[3] = { PH_FLOAT, PH_FLOAT, PH_FLOAT };
	float duty3[3] = { 0.0f, 0.0f, 0.0f };

	mode[hi] = PH_PWM;
	duty3[hi] = duty;
	mode[lo] = PH_LOW;

	tim_set_duty(duty3[0], duty3[1], duty3[2]);
	tim_set_mode(mode[0], mode[1], mode[2]);
	return 0;
}

int bldc_init(void) {
	int fault_read;
	tim_set_duty(0.0f, 0.0f, 0.0f);
	bldc_all_float();
	tim_init();

	drv_start(&fault_read);
	return fault_read;
}
