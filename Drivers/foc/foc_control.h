#ifndef FOC_CONTROL_H_
#define FOC_CONTROL_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FOC_STATE_IDLE = 0,
    FOC_STATE_CALIB,
    FOC_STATE_ALIGN,
    FOC_STATE_RUN,
    FOC_STATE_FAULT
} foc_state_t;

typedef enum {
    FOC_FAULT_NONE = 0,
    FOC_FAULT_OVERCURRENT,
    FOC_FAULT_ENCODER
} foc_fault_t;

#define FOC_OK            0
#define FOC_ERR_STATE    (-1)
#define FOC_ERR_PARAM    (-2)
#define FOC_ERR_ENCODER  (-3)
#define FOC_ERR_CALIB    (-4)
#define FOC_ERR_ALIGN    (-5)
#define FOC_ERR_MOTION   (-6)
#define FOC_ERR_FAULT    (-7)

int foc_init(void);
int foc_prepare(float i_d_set);
int foc_set_current(float iq_ref, float id_ref);
void foc_stop(void);
void foc_clear_fault(void);
foc_state_t foc_get_state(void);
foc_fault_t foc_get_fault(void);
void foc_itr_handler(float ia, float ib, float ic);

extern volatile float    g_elec_angle;
extern volatile uint32_t g_enc_bad_streak;
extern volatile int32_t  g_foc_hyst_cnt;
extern volatile float    g_foc_id, g_foc_iq, g_foc_vd, g_foc_vq;

#ifdef __cplusplus
}
#endif

#endif
