#ifndef FOC_CLARKE_H_
#define FOC_CLARKE_H_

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

#define FOC_ONE_OVER_SQRT3_F   0.57735026918962576f
#define FOC_SQRT3_OVER_2_F     0.86602540378443865f
#define FOC_ONE_THIRD_F        0.33333333333333333f

FOC_INLINE void clarke_3ph(float ia, float ib, float ic,
                           float *FOC_RESTRICT i_alpha,
                           float *FOC_RESTRICT i_beta)
{
    *i_alpha = (2.0f * ia - ib - ic) * FOC_ONE_THIRD_F;
    *i_beta  = (ib - ic) * FOC_ONE_OVER_SQRT3_F;
}

FOC_INLINE void clarke_2ph(float ia, float ib,
                           float *FOC_RESTRICT i_alpha,
                           float *FOC_RESTRICT i_beta)
{
    *i_alpha = ia;
    *i_beta  = (ia + 2.0f * ib) * FOC_ONE_OVER_SQRT3_F;
}

FOC_INLINE void inv_clarke(float v_alpha, float v_beta,
                           float *FOC_RESTRICT v_a,
                           float *FOC_RESTRICT v_b,
                           float *FOC_RESTRICT v_c)
{
    const float half_alpha = 0.5f * v_alpha;
    const float k_beta     = FOC_SQRT3_OVER_2_F * v_beta;

    *v_a = v_alpha;
    *v_b = k_beta - half_alpha;
    *v_c = -half_alpha - k_beta;
}

#endif
