#ifndef FOC_PARK_H_
#define FOC_PARK_H_

#ifndef FOC_INLINE
  #if defined(__GNUC__) || defined(__clang__) || defined(__ARMCC_VERSION)
    #define FOC_INLINE static inline __attribute__((always_inline))
  #else
    #define FOC_INLINE static inline
  #endif
#endif

#ifndef FOC_RESTRICT
  #define FOC_RESTRICT __restrict
#endif

FOC_INLINE void park(float i_alpha, float i_beta,
                     float sin_theta, float cos_theta,
                     float *FOC_RESTRICT i_d,
                     float *FOC_RESTRICT i_q)
{
    *i_d = i_alpha * cos_theta + i_beta * sin_theta;
    *i_q = i_beta  * cos_theta - i_alpha * sin_theta;
}

FOC_INLINE void inv_park(float v_d, float v_q,
                         float sin_theta, float cos_theta,
                         float *FOC_RESTRICT v_alpha,
                         float *FOC_RESTRICT v_beta)
{
    *v_alpha = v_d * cos_theta - v_q * sin_theta;
    *v_beta  = v_d * sin_theta + v_q * cos_theta;
}

#endif
