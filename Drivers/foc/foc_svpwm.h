/**
 * foc_svpwm.h - SVPWM bang phuong phap MIN-MAX (tiem common-mode), header-only.
 *
 *   offset = (max(va,vb,vc) + min(va,vb,vc)) / 2
 *   duty_x = 0.5 + (v_x - offset) / Vdc        (x = a, b, c), ket qua kep [0, 1]
 *
 * Tru offset chung khoi ca 3 pha khong lam doi dien ap day (line-to-line) nhung
 * tuong duong tiem hai bac 3, cho phep bien do pha toi da Vdc/sqrt(3)
 * (cao hon 15.5% so voi SPWM thuong, la Vdc/2).
 *
 * Dau vao  : va, vb, vc don vi Volt (lay tu inv_clarke), inv_vdc = 1.0f / Vdc.
 *            Tinh inv_vdc mot lan ngoai ngat (hoac khi Vdc thay doi cham).
 * Dau ra   : duty 0..1. Doi ra thanh ghi timer:  CCR = (uint32_t)(duty * ARR).
 *
 * Gioi han tuyen tinh: |V_alpha,beta| <= Vdc / sqrt(3). Vuot qua se bi kep
 * (over-modulation tho); nen gioi han vector (Vd, Vq) o phia tren.
 *
 * Ghi chu: phuong phap "tiem truc tiep hai bac 3" trong tai lieu Microsemi chi
 * dung khi tao song sin open-loop tu goc theta; trong FOC, vector dien ap da
 * co san tu inv_park -> inv_clarke nen dung MIN-MAX la dung va nhanh hon.
 */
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

/** Kep ve [0, 1]. */
FOC_INLINE float foc_clamp01(float x)
{
    return (x < 0.0f) ? 0.0f : ((x > 1.0f) ? 1.0f : x);
}

/** SVPWM MIN-MAX: (va, vb, vc) [V] -> duty (da, db, dc) trong [0, 1]. */
FOC_INLINE void svpwm_minmax(float va, float vb, float vc, float inv_vdc,
                             float *FOC_RESTRICT duty_a,
                             float *FOC_RESTRICT duty_b,
                             float *FOC_RESTRICT duty_c)
{
    float vmax = (va > vb) ? va : vb;
    float vmin = (va < vb) ? va : vb;
    vmax = (vmax > vc) ? vmax : vc;
    vmin = (vmin < vc) ? vmin : vc;

    /* base = 0.5 - offset / Vdc, roi duty_x = base + v_x / Vdc */
    const float base = 0.5f - 0.5f * (vmax + vmin) * inv_vdc;

    *duty_a = foc_clamp01(base + va * inv_vdc);
    *duty_b = foc_clamp01(base + vb * inv_vdc);
    *duty_c = foc_clamp01(base + vc * inv_vdc);
}

#endif /* FOC_SVPWM_H_ */
