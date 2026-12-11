#pragma once
#include <cstdint>

// Hot inner loops for tdoa. On the Pico they are hand-written Cortex-M0+ assembly
// (tdoa_dsp.S, placed in RAM); elsewhere (PC unit tests) the C versions below are used.
//
//   cmac_conj: out[0] + j*out[1] = sum_k (xr[k] + j*xi[k]) * conj(tr[k] + j*ti[k])
//   fir2     : out[0] = sum_k a[k]*h[k],  out[1] = sum_k b[k]*h[k]
//
// Inputs are int16, sums are int32: callers keep magnitudes small enough not to overflow.
extern "C" {
#if defined(__arm__) && !defined(TDOA_PORTABLE_DSP)
void cmac_conj(const int16_t* xr, const int16_t* xi, const int16_t* tr, const int16_t* ti,
               int n, int32_t* out);
void fir2(const int16_t* a, const int16_t* b, const int16_t* h, int n, int32_t* out);
#else
static inline void cmac_conj(const int16_t* xr, const int16_t* xi, const int16_t* tr,
                             const int16_t* ti, int n, int32_t* out) {
    int32_t re = 0, im = 0;
    for (int k = 0; k < n; ++k) {
        re += xr[k] * tr[k] + xi[k] * ti[k];
        im += xi[k] * tr[k] - xr[k] * ti[k];
    }
    out[0] = re;
    out[1] = im;
}
static inline void fir2(const int16_t* a, const int16_t* b, const int16_t* h, int n, int32_t* out) {
    int32_t sa = 0, sb = 0;
    for (int k = 0; k < n; ++k) {
        sa += a[k] * h[k];
        sb += b[k] * h[k];
    }
    out[0] = sa;
    out[1] = sb;
}
#endif
}
