#include "main.h"
#include "cmsis_os.h"
#include "hal_adc.h"
#include "foc_control.h"


extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;

uint16_t debug_adc_raw[6] = {0};
float debug_adc[6] = {0};
float current_sum = 0.0f;

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
    	HAL_GPIO_WritePin(TEST1_GPIO_Port, TEST1_Pin, GPIO_PIN_SET);
        uint32_t current_a = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
        uint32_t current_b = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
		uint32_t current_c = HAL_ADCEx_InjectedGetValue(&hadc3, ADC_INJECTED_RANK_1);
		const float ia = adc_to_amps(current_a);
		const float ib = adc_to_amps(current_b);
		const float ic = adc_to_amps(current_c);
		debug_adc[0] = ia;  debug_adc[1] = ib;  debug_adc[2] = ic;
		foc_itr_handler(ia, ib, ic);

		HAL_GPIO_WritePin(TEST1_GPIO_Port, TEST1_Pin, GPIO_PIN_RESET);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc){
	if (hadc->Instance == ADC1) {

	}
}
