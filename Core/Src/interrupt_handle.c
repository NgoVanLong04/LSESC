#include "main.h"
#include "cmsis_os.h"
#include "hal_adc.h"
#include "math.h"
#include "bldc_6step.h"
#include "as5047p.h"
#include "hal_timer.h"

#include "foc_clarke.h"
#include "foc_park.h"
#include "foc_svpwm.h"

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;

uint16_t debug_adc_raw[6] = {0};
float debug_adc[6] = {0};
float current_sum = 0.0f;
uint32_t raw_vbus = 0;
float vbus	= 0.0f;
extern float duty_a;

/* Mechanical angle 0..2pi from the AS5047P, updated every PWM period */
volatile float g_mech_angle;
volatile uint32_t g_enc_bad_streak;	/* consecutive failed reads; FOC should fault if this grows */

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
    	HAL_GPIO_WritePin(TEST1_GPIO_Port, TEST1_Pin, GPIO_PIN_SET);
        uint32_t current_a = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
//        uint32_t voltage_a = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
        uint32_t current_b = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
//		uint32_t voltage_b = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
		uint32_t current_c = HAL_ADCEx_InjectedGetValue(&hadc3, ADC_INJECTED_RANK_1);
//		uint32_t voltage_c = HAL_ADCEx_InjectedGetValue(&hadc3, ADC_INJECTED_RANK_2);
		debug_adc_raw[0] = current_a;	debug_adc_raw[1] = current_b;	debug_adc_raw[2] = current_c;
//		debug_adc_raw[3] = voltage_a;	debug_adc_raw[4] = voltage_b;	debug_adc_raw[5] = voltage_c;

		debug_adc[0] = adc_to_amps(current_a);	debug_adc[1] = adc_to_amps(current_b);	debug_adc[2] = adc_to_amps(current_c);
//		debug_adc[3] = adc_to_vfet(voltage_a);	debug_adc[4] = adc_to_vfet(voltage_b);	debug_adc[5] = adc_to_vfet(voltage_c);
		current_sum = debug_adc[0] + debug_adc[1] + debug_adc[2];

		/* Encoder: ~6 us of bit-banged SPI. TEST1 high time on a scope shows
		 * the whole ISR, keep it well below the PWM period. */
		uint16_t enc_raw;
		if (as5047p_read(&enc_raw) == AS5047_OK) {
			g_enc_bad_streak = 0;
		} else {
			g_enc_bad_streak++;		/* enc_raw holds the last good angle */
		}
		float ia = current_a, ib = current_b, ic = current_c;
		float theta = enc_raw;
		float inv_vdc = 1/vbus;

		float i_alpha, i_beta, id, iq;
		float vq, vd, v_alpha, v_beta;
		float va, vb, vc, da, db, dc;

		float s = sinf(theta), c = cosf(theta);        // tính 1 lần cho cả 2 hàm Park
		clarke_3ph(ia, ib, ic, &i_alpha, &i_beta);         // hoặc clarke_3ph nếu đo đủ 3 pha
		park(i_alpha, i_beta, s, c, &id, &iq);
		/* ... PI cho id, iq -> vd, vq ... */
		inv_park(vd, vq, s, c, &v_alpha, &v_beta);
		inv_clarke(v_alpha, v_beta, &va, &vb, &vc);
		svpwm_minmax(va, vb, vc, inv_vdc, &da, &db, &dc);   // inv_vdc = 1.0f / Vdc
		tim_set_duty(da, db, dc);

		HAL_GPIO_WritePin(TEST1_GPIO_Port, TEST1_Pin, GPIO_PIN_RESET);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc){
	if (hadc->Instance == ADC1) {
		vbus = adc_to_vbus(raw_vbus);
	}
}
