#include "foc_control.h"

#include <math.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "hal_config.h"
#include "drv8301.h"

#include "foc_clarke.h"
#include "foc_park.h"
#include "foc_pi.h"
#include "foc_svpwm.h"

#ifndef FOC_LOOP_FREQ_HZ
#warning "FOC_LOOP_FREQ_HZ chua duoc dinh nghia trong hal_config.h: tam dung 20 kHz. Dat dung tan so goi foc_itr_handler()."
#define FOC_LOOP_FREQ_HZ          20000.0f
#endif

#ifndef FOC_I_MAX_A
#define FOC_I_MAX_A               20.0f
#endif

#ifndef FOC_ENC_BAD_MAX
#define FOC_ENC_BAD_MAX           5u
#endif

#ifndef FOC_CALIB_SAMPLES
#define FOC_CALIB_SAMPLES         1024u
#endif
#ifndef FOC_CALIB_TIMEOUT_MS
#define FOC_CALIB_TIMEOUT_MS      500u
#endif
#ifndef FOC_CALIB_OFFSET_MAX_A
#define FOC_CALIB_OFFSET_MAX_A    3.0f
#endif

#ifndef FOC_BOOTSTRAP_MS
#define FOC_BOOTSTRAP_MS          20u
#endif

#ifndef FOC_ALIGN_RAMP_MS
#define FOC_ALIGN_RAMP_MS         1000u
#endif
#ifndef FOC_ALIGN_TIMEOUT_MS
#define FOC_ALIGN_TIMEOUT_MS      3000u
#endif
#ifndef FOC_ALIGN_SPREAD_MAX_CNT
#define FOC_ALIGN_SPREAD_MAX_CNT  48u
#endif
#ifndef FOC_SWEEP_MS
#define FOC_SWEEP_MS              400u
#endif
#ifndef FOC_SWEEP_TOL_PCT
#define FOC_SWEEP_TOL_PCT         12
#endif

#if defined(__GNUC__) && !defined(__clang__)
  #define FOC_ISR_FAST            __attribute__((optimize("O2")))
#else
  #define FOC_ISR_FAST
#endif

#define FOC_STEP_MS               10u
#define FOC_WINDOW_N              64u
#define FOC_WINDOW_DT_MS          2u

#define FOC_ENC_COUNTS            16384
#define FOC_ENC_MASK              0x3FFFu
#define FOC_TWO_PI_F              6.28318530717958647692f
#define FOC_HALF_PI_F             1.57079632679489661923f
#define FOC_RAD_PER_COUNT         (FOC_TWO_PI_F / 16384.0f)
#define FOC_TS                    (1.0f / FOC_LOOP_FREQ_HZ)

#define FOC_V_LIM                 (0.95f * VBUS * FOC_ONE_OVER_SQRT3_F)

static const float k_inv_vdc = 1.0f / VBUS;

static volatile foc_state_t g_state = FOC_STATE_IDLE;
static volatile foc_fault_t g_fault = FOC_FAULT_NONE;

static volatile float    g_target_id   = 0.0f;
static volatile float    g_target_iq   = 0.0f;
static volatile float    g_align_theta = 0.0f;
static volatile uint16_t g_offset_mech = 0;
static volatile int32_t  g_enc_dir     = 1;

static volatile uint16_t g_mech_angle  = 0;
static volatile float    g_off_a = 0.0f, g_off_b = 0.0f, g_off_c = 0.0f;

static foc_pi_t     s_pi_d, s_pi_q;
static foc_state_t  s_prev_state = FOC_STATE_IDLE;
static float        s_cal_sum[3];
static uint32_t     s_cal_n;
static uint32_t     s_cal_enc_bad_max;

volatile float    g_elec_angle     = 0.0f;
volatile uint32_t g_enc_bad_streak = 0;
volatile int32_t  g_foc_hyst_cnt   = 0;
volatile float    g_foc_id = 0.0f, g_foc_iq = 0.0f, g_foc_vd = 0.0f, g_foc_vq = 0.0f;

static inline int32_t wrap14(int32_t d)
{
    d = (int32_t)((uint32_t)d & FOC_ENC_MASK);
    return (d >= (FOC_ENC_COUNTS / 2)) ? (d - FOC_ENC_COUNTS) : d;
}

static float sanitize_ref(float x)
{
    if (!(x == x))               { return 0.0f; }
    if (x >  FOC_I_MAX_A)        { return  FOC_I_MAX_A; }
    if (x < -FOC_I_MAX_A)        { return -FOC_I_MAX_A; }
    return x;
}

static inline void pwm_float(void)
{
    tim_set_mode(PH_FLOAT, PH_FLOAT, PH_FLOAT);
}

static void foc_trip(foc_fault_t code)
{
    pwm_float();
    g_fault = code;
    g_state = FOC_STATE_FAULT;
}

FOC_INLINE void update_encoder(void)
{
    uint16_t raw = 0;
    if (as5047p_read(&raw) == AS5047_OK) {
        g_mech_angle     = (uint16_t)(raw & FOC_ENC_MASK);
        g_enc_bad_streak = 0;
    } else {
        g_enc_bad_streak++;
    }
}

FOC_INLINE float elec_angle_rad(void)
{
    int32_t d = (int32_t)g_mech_angle - (int32_t)g_offset_mech;
    d *= g_enc_dir * (int32_t)BLDC_POLER_PAIR;
    return (float)((uint32_t)d & FOC_ENC_MASK) * FOC_RAD_PER_COUNT;
}

static void calib_accumulate(float ia, float ib, float ic)
{
    update_encoder();
    if (g_enc_bad_streak > s_cal_enc_bad_max) {
        s_cal_enc_bad_max = g_enc_bad_streak;
    }

    s_cal_sum[0] += ia;
    s_cal_sum[1] += ib;
    s_cal_sum[2] += ic;
    if (++s_cal_n >= FOC_CALIB_SAMPLES) {
        const float k = 1.0f / (float)FOC_CALIB_SAMPLES;
        g_off_a = s_cal_sum[0] * k;
        g_off_b = s_cal_sum[1] * k;
        g_off_c = s_cal_sum[2] * k;
        g_state = FOC_STATE_IDLE;
    }
}

FOC_ISR_FAST void foc_itr_handler(float ia, float ib, float ic)
{
    const foc_state_t state = g_state;

    if (state != s_prev_state) {
        foc_pi_reset(&s_pi_d);
        foc_pi_reset(&s_pi_q);
        s_prev_state = state;
    }

    if (state == FOC_STATE_CALIB) {
        calib_accumulate(ia, ib, ic);
        return;
    }
    if ((state != FOC_STATE_ALIGN) && (state != FOC_STATE_RUN)) {
        return;
    }

    ia -= g_off_a;
    ib -= g_off_b;
    ic -= g_off_c;

    if (!(fabsf(ia) <= FOC_I_MAX_A) ||
        !(fabsf(ib) <= FOC_I_MAX_A) ||
        !(fabsf(ic) <= FOC_I_MAX_A)) {
        foc_trip(FOC_FAULT_OVERCURRENT);
        return;
    }

    update_encoder();
    if (g_enc_bad_streak > FOC_ENC_BAD_MAX) {
        foc_trip(FOC_FAULT_ENCODER);
        return;
    }

    const float theta = (state == FOC_STATE_ALIGN) ? g_align_theta : elec_angle_rad();
    g_elec_angle = theta;
    HAL_GPIO_TogglePin(TEST2_GPIO_Port, TEST2_Pin);
    const float s = sinf(theta);
    const float c = cosf(theta);
    HAL_GPIO_TogglePin(TEST2_GPIO_Port, TEST2_Pin);
    float i_alpha, i_beta, id, iq;
    clarke_3ph(ia, ib, ic, &i_alpha, &i_beta);
    park(i_alpha, i_beta, s, c, &id, &iq);

    const float vd      = foc_pi_run(&s_pi_d, g_target_id - id, FOC_V_LIM);
    const float vq_lim  = sqrtf(fmaxf(0.0f, (FOC_V_LIM * FOC_V_LIM) - (vd * vd)));
    const float vq      = foc_pi_run(&s_pi_q, g_target_iq - iq, vq_lim);

    HAL_GPIO_TogglePin(TEST2_GPIO_Port, TEST2_Pin);
    float v_alpha, v_beta, va, vb, vc, da, db, dc;
    inv_park(vd, vq, s, c, &v_alpha, &v_beta);
    inv_clarke(v_alpha, v_beta, &va, &vb, &vc);
    svpwm_minmax(va, vb, vc, k_inv_vdc, &da, &db, &dc);
    tim_set_duty(da, db, dc);
    HAL_GPIO_TogglePin(TEST2_GPIO_Port, TEST2_Pin);
    g_foc_id = id;  g_foc_iq = iq;
    g_foc_vd = vd;  g_foc_vq = vq;
}

int foc_init(void)
{
    int fault_read = 0;

    const float w  = 2.0f * PI_VAL * (float)BLDC_BANDWIDTH;
    const float kp = BLDC_L * w;
    const float ki = BLDC_R * w;
    foc_pi_init(&s_pi_d, kp, ki, FOC_TS);
    foc_pi_init(&s_pi_q, kp, ki, FOC_TS);

    g_state       = FOC_STATE_IDLE;
    g_fault       = FOC_FAULT_NONE;
    s_prev_state  = FOC_STATE_IDLE;
    g_target_id   = 0.0f;
    g_target_iq   = 0.0f;
    g_align_theta = 0.0f;
    g_offset_mech = 0;
    g_enc_dir     = 1;
    g_off_a = g_off_b = g_off_c = 0.0f;
    g_enc_bad_streak = 0;

    as5047p_init();

    tim_set_duty(0.0f, 0.0f, 0.0f);
    pwm_float();
    tim_init();

    drv_start(&fault_read);
    return fault_read;
}

int foc_set_current(float iq_ref, float id_ref)
{
    if (g_state != FOC_STATE_RUN) {
        return FOC_ERR_STATE;
    }
    g_target_iq = sanitize_ref(iq_ref);
    g_target_id = sanitize_ref(id_ref);
    return FOC_OK;
}

void foc_stop(void)
{
    pwm_float();
    g_target_id = 0.0f;
    g_target_iq = 0.0f;
    if (g_state != FOC_STATE_FAULT) {
        g_state = FOC_STATE_IDLE;
    }
}

void foc_clear_fault(void)
{
    if (g_state == FOC_STATE_FAULT) {
        g_fault = FOC_FAULT_NONE;
        g_state = FOC_STATE_IDLE;
    }
}

foc_state_t foc_get_state(void) { return g_state; }
foc_fault_t foc_get_fault(void) { return g_fault; }

static int wait_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
    return (g_state == FOC_STATE_FAULT) ? 1 : 0;
}

static int calibrate_current(void)
{
    g_off_a = g_off_b = g_off_c = 0.0f;
    s_cal_sum[0] = s_cal_sum[1] = s_cal_sum[2] = 0.0f;
    s_cal_n = 0;
    s_cal_enc_bad_max = 0;
    g_enc_bad_streak  = 0;

    g_state = FOC_STATE_CALIB;
    for (uint32_t t = 0; (t < FOC_CALIB_TIMEOUT_MS) && (g_state == FOC_STATE_CALIB); t += 5u) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (g_state == FOC_STATE_CALIB) {
        g_state = FOC_STATE_IDLE;
        return FOC_ERR_CALIB;
    }

    if ((s_cal_enc_bad_max > FOC_ENC_BAD_MAX) || (g_enc_bad_streak != 0u)) {
        return FOC_ERR_ENCODER;
    }

    if (!(fabsf(g_off_a) <= FOC_CALIB_OFFSET_MAX_A) ||
        !(fabsf(g_off_b) <= FOC_CALIB_OFFSET_MAX_A) ||
        !(fabsf(g_off_c) <= FOC_CALIB_OFFSET_MAX_A)) {
        g_off_a = g_off_b = g_off_c = 0.0f;
        return FOC_ERR_CALIB;
    }
    return FOC_OK;
}

static int sample_mech(uint16_t *mean, uint32_t *spread)
{
    const int32_t s0 = (int32_t)g_mech_angle;
    int32_t dmin = 0, dmax = 0, dsum = 0;

    for (uint32_t i = 0; i < FOC_WINDOW_N; i++) {
        if (wait_ms(FOC_WINDOW_DT_MS)) { return FOC_ERR_FAULT; }
        const int32_t d = wrap14((int32_t)g_mech_angle - s0);
        dsum += d;
        if (d < dmin) { dmin = d; }
        if (d > dmax) { dmax = d; }
    }
    const int32_t half = (int32_t)(FOC_WINDOW_N / 2u);
    const int32_t avg  = (dsum >= 0) ? ((dsum + half) / (int32_t)FOC_WINDOW_N)
                                     : ((dsum - half) / (int32_t)FOC_WINDOW_N);
    *mean   = (uint16_t)((uint32_t)(s0 + avg) & FOC_ENC_MASK);
    *spread = (uint32_t)(dmax - dmin);
    return FOC_OK;
}

static int align_hold(uint16_t *mean)
{
    const uint32_t window_ms = FOC_WINDOW_N * FOC_WINDOW_DT_MS;
    for (uint32_t t = 0; t < FOC_ALIGN_TIMEOUT_MS; t += window_ms) {
        uint32_t spread = 0;
        const int err = sample_mech(mean, &spread);
        if (err != FOC_OK) { return err; }
        if (spread <= FOC_ALIGN_SPREAD_MAX_CNT) { return FOC_OK; }
    }
    return FOC_ERR_ALIGN;
}

static int move_theta(float from, float to)
{
    const uint32_t steps = FOC_SWEEP_MS / FOC_STEP_MS;
    for (uint32_t k = 1; k <= steps; k++) {
        g_align_theta = from + (to - from) * ((float)k / (float)steps);
        if (wait_ms(FOC_STEP_MS)) { return FOC_ERR_FAULT; }
    }
    g_align_theta = to;
    return FOC_OK;
}

static int prepare_impl(float i_d_set)
{
    int err;

    if (!(i_d_set > 0.0f) || !(i_d_set <= 0.8f * FOC_I_MAX_A)) { return FOC_ERR_PARAM; }
    if (g_state != FOC_STATE_IDLE)                              { return FOC_ERR_STATE; }

    err = calibrate_current();
    if (err != FOC_OK) { return err; }

    g_target_id = 0.0f;
    g_target_iq = 0.0f;
    g_align_theta = -FOC_HALF_PI_F;
    g_enc_dir     = 1;
    g_offset_mech = 0;
    g_enc_bad_streak = 0;
    tim_set_duty(0.0f, 0.0f, 0.0f);
    tim_set_mode(PH_PWM, PH_PWM, PH_PWM);
    vTaskDelay(pdMS_TO_TICKS(FOC_BOOTSTRAP_MS));

    g_state = FOC_STATE_ALIGN;

    const uint32_t ramp_steps = FOC_ALIGN_RAMP_MS / FOC_STEP_MS;
    for (uint32_t k = 1; k <= ramp_steps; k++) {
        g_target_id = i_d_set * ((float)k / (float)ramp_steps);
        if (wait_ms(FOC_STEP_MS)) { return FOC_ERR_FAULT; }
    }

    uint16_t m_start = 0;
    err = align_hold(&m_start);
    if (err != FOC_OK) { return err; }

    uint16_t m_a = 0, m_b = 0, m_c = 0;

    err = move_theta(-FOC_HALF_PI_F, 0.0f);
    if (err != FOC_OK) { return err; }
    err = align_hold(&m_a);
    if (err != FOC_OK) { return err; }

    err = move_theta(0.0f, FOC_HALF_PI_F);
    if (err != FOC_OK) { return err; }
    err = align_hold(&m_b);
    if (err != FOC_OK) { return err; }

    err = move_theta(FOC_HALF_PI_F, 0.0f);
    if (err != FOC_OK) { return err; }
    err = align_hold(&m_c);
    if (err != FOC_OK) { return err; }

    const int32_t delta  = wrap14((int32_t)m_b - (int32_t)m_a);
    const int32_t expect = FOC_ENC_COUNTS / (4 * (int32_t)BLDC_POLER_PAIR);
    const int32_t mag    = (delta >= 0) ? delta : -delta;
    const int32_t diff   = (mag >= expect) ? (mag - expect) : (expect - mag);
    if ((diff * 100) > (expect * FOC_SWEEP_TOL_PCT)) {
        return FOC_ERR_MOTION;
    }
    g_enc_dir = (delta > 0) ? 1 : -1;

    const int32_t hyst = wrap14((int32_t)m_c - (int32_t)m_a);
    g_foc_hyst_cnt = (hyst >= 0) ? hyst : -hyst;
    g_offset_mech  = (uint16_t)((uint32_t)((int32_t)m_a + (hyst / 2)) & FOC_ENC_MASK);

    const uint32_t down_steps = 20u;
    for (uint32_t k = 1; k <= down_steps; k++) {
        g_target_id = i_d_set * (1.0f - ((float)k / (float)down_steps));
        if (wait_ms(5u)) { return FOC_ERR_FAULT; }
    }
    g_target_id = 0.0f;
    g_state = FOC_STATE_RUN;
    return FOC_OK;
}

int foc_prepare(float i_d_set)
{
    const int err = prepare_impl(i_d_set);
    if ((err != FOC_OK) && (err != FOC_ERR_STATE) && (err != FOC_ERR_PARAM)) {
        foc_stop();
    }
    return err;
}
