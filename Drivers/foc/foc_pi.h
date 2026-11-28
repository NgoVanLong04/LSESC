#ifndef FOC_PI_H_
#define FOC_PI_H_

#ifndef FOC_INLINE
  #if defined(__GNUC__) || defined(__clang__) || defined(__ARMCC_VERSION)
    #define FOC_INLINE static inline __attribute__((always_inline))
  #else
    #define FOC_INLINE static inline
  #endif
#endif

typedef struct {
    float kp;
    float ki_ts;
    float integ;
} foc_pi_t;

FOC_INLINE void foc_pi_init(foc_pi_t *pi, float kp, float ki, float ts)
{
    pi->kp    = kp;
    pi->ki_ts = ki * ts;
    pi->integ = 0.0f;
}

FOC_INLINE void foc_pi_reset(foc_pi_t *pi)
{
    pi->integ = 0.0f;
}

FOC_INLINE float foc_pi_run(foc_pi_t *pi, float err, float lim)
{
    const float p     = pi->kp * err;
    float       integ = pi->integ + pi->ki_ts * err;
    float       u     = p + integ;

    if (u > lim) {
        u     = lim;
        integ = lim - p;
    } else if (u < -lim) {
        u     = -lim;
        integ = -lim - p;
    }

    pi->integ = integ;
    return u;
}

#endif
