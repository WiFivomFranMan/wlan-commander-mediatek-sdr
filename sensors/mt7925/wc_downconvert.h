/* SPDX-License-Identifier: MIT */
/* Vector helpers shared by the Bluetooth and 802.15.4 decoders: shift one channel to 0 MHz, filter and
 * decimate. Plain C with GCC/Clang vector extensions; the compiler may not reorder a float sum itself. */
#ifndef WC_DOWNCONVERT_H
#define WC_DOWNCONVERT_H

#include <math.h>
#include <stddef.h>
#include <string.h>

typedef float wc_v4 __attribute__((vector_size(16)));

static inline wc_v4 wc_v4_load(const float *p) {
    wc_v4 v;
    memcpy(&v, p, sizeof(v));
    return v;
}

/* Sums h[t] * re[t] and h[t] * im[t] over n taps. */
static inline void wc_fir2(const float *h, const float *re, const float *im, size_t n, float *out_r, float *out_i) {
    wc_v4 r0 = { 0 }, r1 = { 0 }, r2 = { 0 }, r3 = { 0 }, i0 = { 0 }, i1 = { 0 }, i2 = { 0 }, i3 = { 0 };
    size_t t = 0;
    for (; t + 16 <= n; t += 16) {
        wc_v4 h0 = wc_v4_load(h + t), h1 = wc_v4_load(h + t + 4), h2 = wc_v4_load(h + t + 8), h3 = wc_v4_load(h + t + 12);
        r0 += h0 * wc_v4_load(re + t);
        r1 += h1 * wc_v4_load(re + t + 4);
        r2 += h2 * wc_v4_load(re + t + 8);
        r3 += h3 * wc_v4_load(re + t + 12);
        i0 += h0 * wc_v4_load(im + t);
        i1 += h1 * wc_v4_load(im + t + 4);
        i2 += h2 * wc_v4_load(im + t + 8);
        i3 += h3 * wc_v4_load(im + t + 12);
    }
    for (; t + 4 <= n; t += 4) {
        wc_v4 h0 = wc_v4_load(h + t);
        r0 += h0 * wc_v4_load(re + t);
        i0 += h0 * wc_v4_load(im + t);
    }
    r0 += r1 + (r2 + r3);
    i0 += i1 + (i2 + i3);
    float ar = r0[0] + r0[1] + r0[2] + r0[3], ai = i0[0] + i0[1] + i0[2] + i0[3];
    for (; t < n; t++) {
        ar += h[t] * re[t];
        ai += h[t] * im[t];
    }
    *out_r = ar;
    *out_i = ai;
}

/* Filters with n_taps (odd) centred on every dec-th input sample; samples outside the input count as 0. */
static inline void wc_fir_decimate(const float *h, size_t n_taps, size_t dec, const float *re, const float *im,
                                   size_t n_in, float *out_r, float *out_i, size_t n_out) {
    const size_t half = (n_taps - 1u) / 2u;
    for (size_t k = 0; k < n_out; k++) {
        size_t c = k * dec, from = c < half ? half - c : 0u, to = n_taps;
        if (c >= n_in + half) { out_r[k] = out_i[k] = 0.0f; continue; }
        if (c + half >= n_in) to = n_in + half - c;
        wc_fir2(h + from, re + (c + from - half), im + (c + from - half), to - from, &out_r[k], &out_i[k]);
    }
}

/* out[k] = in[from + k] * exp(-j 2 pi df (from + k) / rate). Both are whole MHz, so the oscillator repeats
 * every `rate` samples: osc_r / osc_i hold rate + 3 entries from wc_oscillator(). */
static inline void wc_oscillator(int df_mhz, size_t rate, float *osc_r, float *osc_i) {
    for (size_t k = 0; k < rate + 3u; k++) {
        double a = -2.0 * M_PI * (double)(((long long)df_mhz * (long long)k) % (long long)rate) / (double)rate;
        osc_r[k] = (float)cos(a);
        osc_i[k] = (float)sin(a);
    }
}

static inline void wc_mix(const float *re, const float *im, size_t from, size_t n, const float *osc_r,
                          const float *osc_i, size_t rate, float *out_r, float *out_i) {
    size_t p = from % rate, k = 0;
    re += from;
    im += from;
    for (; k + 4 <= n; k += 4) {
        wc_v4 xr = wc_v4_load(re + k), xi = wc_v4_load(im + k), c = wc_v4_load(osc_r + p), s = wc_v4_load(osc_i + p);
        wc_v4 yr = xr * c - xi * s, yi = xr * s + xi * c;
        memcpy(out_r + k, &yr, sizeof(yr));
        memcpy(out_i + k, &yi, sizeof(yi));
        p += 4;
        if (p >= rate) p -= rate;
    }
    for (; k < n; k++) {
        out_r[k] = re[k] * osc_r[p] - im[k] * osc_i[p];
        out_i[k] = re[k] * osc_i[p] + im[k] * osc_r[p];
        if (++p >= rate) p -= rate;
    }
}

/* Shift by -df_mhz and decimate by dec, a cache-sized piece at a time. mix_* hold chunk * dec + n_taps. */
static inline void wc_shift_decimate(const float *re, const float *im, size_t n_in, int df_mhz, size_t rate,
                                     const float *h, size_t n_taps, size_t dec, size_t chunk,
                                     float *mix_r, float *mix_i, float *out_r, float *out_i, size_t n_out) {
    float osc_r[163], osc_i[163]; /* rate is at most 160 */
    const size_t half = (n_taps - 1u) / 2u;
    wc_oscillator(df_mhz, rate, osc_r, osc_i);
    for (size_t k0 = 0; k0 < n_out; k0 += chunk) {
        size_t n = n_out - k0 < chunk ? n_out - k0 : chunk;
        size_t first = k0 * dec, lead = first < half ? half - first : 0u; /* zeros before the input */
        size_t len = (n - 1u) * dec + n_taps, avail = n_in > first + lead - half ? n_in - (first + lead - half) : 0u;
        size_t fill = len - lead < avail ? len - lead : avail;
        memset(mix_r, 0, lead * sizeof(float));
        memset(mix_i, 0, lead * sizeof(float));
        wc_mix(re, im, first + lead - half, fill, osc_r, osc_i, rate, mix_r + lead, mix_i + lead);
        memset(mix_r + lead + fill, 0, (len - lead - fill) * sizeof(float));
        memset(mix_i + lead + fill, 0, (len - lead - fill) * sizeof(float));
        for (size_t k = 0; k < n; k++) wc_fir2(h, mix_r + k * dec, mix_i + k * dec, n_taps, &out_r[k0 + k], &out_i[k0 + k]);
    }
}

#endif
