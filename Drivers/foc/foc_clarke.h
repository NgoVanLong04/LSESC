/**
 * foc_clarke.h - Clarke / Inverse Clarke (amplitude-invariant), header-only.
 *
 *   Clarke (3 pha):  alpha = (2a - b - c) / 3
 *                    beta  = (b - c) / sqrt(3)
 *   Clarke (2 pha):  alpha = a
 *                    beta  = (a + 2b) / sqrt(3)        (gia su a + b + c = 0)
 *   Inverse Clarke:  a = alpha
 *                    b = (-alpha + sqrt(3) * beta) / 2
 *                    c = (-alpha - sqrt(3) * beta) / 2
 *
 * Quy uoc: dau vao truyen theo gia tri (nam trong thanh ghi FPU),
 *          dau ra truyen qua con tro. Co the goi in-place, vi du:
 *          clarke_2ph(ia, ib, &ia, &ib) van dung.
 */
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

/* Hang so dang float (hau to f) de tranh bi nang len double tren FPU 32-bit */
#define FOC_ONE_OVER_SQRT3_F   0.57735026918962576f   /* 1 / sqrt(3) */
#define FOC_SQRT3_OVER_2_F     0.86602540378443865f   /* sqrt(3) / 2 */
#define FOC_ONE_THIRD_F        0.33333333333333333f   /* 1 / 3       */

/** Clarke dung ca 3 dong dien pha. Khong can a + b + c = 0. */
FOC_INLINE void clarke_3ph(float ia, float ib, float ic,
                           float *FOC_RESTRICT i_alpha,
                           float *FOC_RESTRICT i_beta)
{
    *i_alpha = (2.0f * ia - ib - ic) * FOC_ONE_THIRD_F;
    *i_beta  = (ib - ic) * FOC_ONE_OVER_SQRT3_F;
}

/** Clarke chi dung 2 pha a, b (phu hop khi chi do 2 shunt). Gia su a + b + c = 0. */
FOC_INLINE void clarke_2ph(float ia, float ib,
                           float *FOC_RESTRICT i_alpha,
                           float *FOC_RESTRICT i_beta)
{
    *i_alpha = ia;
    *i_beta  = (ia + 2.0f * ib) * FOC_ONE_OVER_SQRT3_F;
}

/** Inverse Clarke: (alpha, beta) -> (a, b, c). */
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

#endif /* FOC_CLARKE_H_ */
