#pragma once

#include "base.hpp"
#if defined(__AVX2__)
#include <immintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace orwink::simd {

// Fast premultiplied source-over compositing of a flat color with coverage array
// dst = src * cov + dst * (1 - src.a * cov)
inline void blend_solid_over_span(PremulRGBA* __restrict dst,
                                  const float* __restrict cov,
                                  int count,
                                  PremulRGBA src) noexcept {
    const float sr = src.r, sg = src.g, sb = src.b, sa = src.a;
    int i = 0;
#if defined(__AVX2__)
    // Process 2 pixels (8 floats) at a time using AVX2
    const __m256 vsrc = _mm256_setr_ps(sr, sg, sb, sa, sr, sg, sb, sa);
    const __m256 vone = _mm256_set1_ps(1.0f);
    const __m256 vsa  = _mm256_set1_ps(sa);
    for (; i + 2 <= count; i += 2) {
        float c0 = cov[i];
        float c1 = cov[i + 1];
        if (c0 == 0.0f && c1 == 0.0f) continue;
        __m256 vc = _mm256_setr_ps(c0, c0, c0, c0, c1, c1, c1, c1);
        __m256 vdst = _mm256_loadu_ps(reinterpret_cast<const float*>(dst + i));
        __m256 vinv = _mm256_sub_ps(vone, _mm256_mul_ps(vsa, vc));
        __m256 vout = _mm256_add_ps(_mm256_mul_ps(vsrc, vc), _mm256_mul_ps(vdst, vinv));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + i), vout);
    }
#endif
    for (; i < count; ++i) {
        float c = cov[i];
        if (c <= 0.0f) continue;
        if (c >= 1.0f && sa >= 1.0f) {
            dst[i] = src;
        } else {
            float inv = 1.0f - sa * c;
            dst[i].r = sr * c + dst[i].r * inv;
            dst[i].g = sg * c + dst[i].g * inv;
            dst[i].b = sb * c + dst[i].b * inv;
            dst[i].a = sa * c + dst[i].a * inv;
        }
    }
}

// Fast opaque/semitransparent solid fill over a span (cov == 1.0)
inline void blend_solid_full_span(PremulRGBA* __restrict dst,
                                  int count,
                                  PremulRGBA src) noexcept {
    if (src.a >= 1.0f) {
        for (int i = 0; i < count; ++i) dst[i] = src;
        return;
    }
    const float inv = 1.0f - src.a;
    int i = 0;
#if defined(__AVX2__)
    const __m256 vsrc = _mm256_setr_ps(src.r, src.g, src.b, src.a, src.r, src.g, src.b, src.a);
    const __m256 vinv = _mm256_set1_ps(inv);
    for (; i + 2 <= count; i += 2) {
        __m256 vdst = _mm256_loadu_ps(reinterpret_cast<const float*>(dst + i));
        __m256 vout = _mm256_add_ps(vsrc, _mm256_mul_ps(vdst, vinv));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + i), vout);
    }
#endif
    for (; i < count; ++i) {
        dst[i].r = src.r + dst[i].r * inv;
        dst[i].g = src.g + dst[i].g * inv;
        dst[i].b = src.b + dst[i].b * inv;
        dst[i].a = src.a + dst[i].a * inv;
    }
}

// Resolve premultiplied RGBA buffer over white paper and quantize to RGB8
inline void resolve_over_white_rgb8(const PremulRGBA* __restrict src,
                                    uint8_t* __restrict out_rgb,
                                    int count) noexcept {
    int i = 0;
#if defined(__AVX2__)
    const __m256 vzero = _mm256_setzero_ps();
    const __m256 vone = _mm256_set1_ps(1.0f);
    const __m256 v255 = _mm256_set1_ps(255.0f);
    const __m256 vhalf = _mm256_set1_ps(0.5f);
    for (; i + 2 <= count; i += 2) {
        // out = src.rgb + (1 - src.a)
        __m256 p = _mm256_loadu_ps(reinterpret_cast<const float*>(src + i));
        __m256 a = _mm256_permute_ps(p, _MM_SHUFFLE(3, 3, 3, 3));
        __m256 inv_a = _mm256_sub_ps(vone, a);
        __m256 c = _mm256_add_ps(p, inv_a);
        c = _mm256_min_ps(vone, _mm256_max_ps(vzero, c));
        c = _mm256_floor_ps(_mm256_add_ps(_mm256_mul_ps(c, v255), vhalf));
        __m256i ci = _mm256_cvttps_epi32(c);
        alignas(32) int32_t tmp[8];
        _mm256_store_si256(reinterpret_cast<__m256i*>(tmp), ci);
        uint8_t* o = out_rgb + i * 3;
        o[0] = static_cast<uint8_t>(tmp[0]);
        o[1] = static_cast<uint8_t>(tmp[1]);
        o[2] = static_cast<uint8_t>(tmp[2]);
        o[3] = static_cast<uint8_t>(tmp[4]);
        o[4] = static_cast<uint8_t>(tmp[5]);
        o[5] = static_cast<uint8_t>(tmp[6]);
    }
#endif
    for (; i < count; ++i) {
        float inv_a = 1.0f - src[i].a;
        uint8_t* o = out_rgb + i * 3;
        o[0] = quantize_u8(src[i].r + inv_a);
        o[1] = quantize_u8(src[i].g + inv_a);
        o[2] = quantize_u8(src[i].b + inv_a);
    }
}

} // namespace orwink::simd
