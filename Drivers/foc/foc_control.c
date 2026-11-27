#include "foc_control.h"
#include "cmsis_os.h"
#include "main.h"
#include <math.h>

#include "hal_timer.h"
#include "drv8301.h"
#include "as5047p.h"

#include "foc_clarke.h"
#include "foc_park.h"
#include "foc_svpwm.h"


static float target_iq = 0.0f, target_id = 0.0f;
static float offset_theta = 0.0f;

static float current_theta = 0.0f;

void foc_prepare(float i_d_set){
	uint32_t theta_sum = 0;
	tim_set_mode(PH_PWM, PH_PWM, PH_PWM);
	foc_set_current(0.0f, i_d_set);
	HAL_Delay(500);
	for(int i = 0; i < 100; i++){
		theta_sum+= current_theta;
	}



}

int foc_init(void){
	int fault_read;
	tim_set_duty(0.0f, 0.0f, 0.0f);
	tim_set_mode(PH_FLOAT, PH_FLOAT, PH_FLOAT);
	tim_init();

	drv_start(&fault_read);
	return fault_read;
}

void foc_set_current(float iq, float id){
	taskENTER_CRITICAL();
	target_iq = iq;
	target_id = id;
	taskEXIT_CRITICAL();
}



void foc_itr_handler(float ia, float ib, float ic, float theta){
//	float inv_vdc = 1/vbus;
	float inv_vdc = 1 / 24.0f;
	float i_alpha, i_beta, id, iq;
	float vq, vd, v_alpha, v_beta;
	float va, vb, vc, da, db, dc;

	float s = sinf(theta), c = cosf(theta);
	clarke_3ph(ia, ib, ic, &i_alpha, &i_beta);
	park(i_alpha, i_beta, s, c, &id, &iq);
	/* ... PI cho id, iq -> vd, vq ... */
	inv_park(vd, vq, s, c, &v_alpha, &v_beta);
	inv_clarke(v_alpha, v_beta, &va, &vb, &vc);
	svpwm_minmax(va, vb, vc, inv_vdc, &da, &db, &dc);
	tim_set_duty(da, db, dc);
}

