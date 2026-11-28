#ifndef FOC_SVPWM_H_
#define FOC_SVPWM_H_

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

FOC_INLINE float foc_clamp01(float x)
{
    return (x < 0.0f) ? 0.0f : ((x > 1.0f) ? 1.0f : x);
}

FOC_INLINE void svpwm_minmax(float va, float vb, float vc, float inv_vdc,
                             float *FOC_RESTRICT duty_a,
                             float *FOC_RESTRICT duty_b,
                             float *FOC_RESTRICT duty_c)
{
    float vmax = (va > vb) ? va : vb;
    float vmin = (va < vb) ? va : vb;
    vmax = (vmax > vc) ? vmax : vc;
    vmin = (vmin < vc) ? vmin : vc;

    const float base = 0.5f - 0.5f * (vmax + vmin) * inv_vdc;

    *duty_a = foc_clamp01(base + va * inv_vdc);
    *duty_b = foc_clamp01(base + vb * inv_vdc);
    *duty_c = foc_clamp01(base + vc * inv_vdc);
}

#endif
