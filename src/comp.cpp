#include "comp.hpp"
#include <algorithm>
#include <cmath>

namespace orwink::comp {

namespace {

inline float lum(float r, float g, float b) noexcept {
    return 0.3f * r + 0.59f * g + 0.11f * b;
}

inline void clip_color(float& r, float& g, float& b) noexcept {
    float l = lum(r, g, b);
    float n = std::min({r, g, b});
    float x = std::max({r, g, b});
    if (n < 0.0f && l != n) {
        float t = l / (l - n);
        r = l + (r - l) * t;
        g = l + (g - l) * t;
        b = l + (b - l) * t;
    }
    if (x > 1.0f && x != l) {
        float t = (1.0f - l) / (x - l);
        r = l + (r - l) * t;
        g = l + (g - l) * t;
        b = l + (b - l) * t;
    }
}

inline void set_lum(float& r, float& g, float& b, float l) noexcept {
    float d = l - lum(r, g, b);
    r += d; g += d; b += d;
    clip_color(r, g, b);
}

inline float sat(float r, float g, float b) noexcept {
    return std::max({r, g, b}) - std::min({r, g, b});
}

inline void set_sat(float& r, float& g, float& b, float s) noexcept {
    float* c[3] = {&r, &g, &b};
    if (*c[0] > *c[1]) std::swap(c[0], c[1]);
    if (*c[1] > *c[2]) std::swap(c[1], c[2]);
    if (*c[0] > *c[1]) std::swap(c[0], c[1]);
    if (*c[2] > *c[0]) {
        *c[1] = ((*c[1] - *c[0]) * s) / (*c[2] - *c[0]);
        *c[2] = s;
    } else {
        *c[1] = 0.0f;
        *c[2] = 0.0f;
    }
    *c[0] = 0.0f;
}

inline float blend_sep(float cb, float cs, BlendMode bm) noexcept {
    switch (bm) {
    case BlendMode::Normal: return cs;
    case BlendMode::Multiply: return cb * cs;
    case BlendMode::Screen: return cb + cs - cb * cs;
    case BlendMode::Overlay:
        return (cb <= 0.5f) ? (2.0f * cb * cs) : (1.0f - 2.0f * (1.0f - cb) * (1.0f - cs));
    case BlendMode::Darken: return std::min(cb, cs);
    case BlendMode::Lighten: return std::max(cb, cs);
    case BlendMode::ColorDodge:
        if (cb <= 0.0f) return 0.0f;
        if (cs >= 1.0f) return 1.0f;
        return std::min(1.0f, cb / (1.0f - cs));
    case BlendMode::ColorBurn:
        if (cb >= 1.0f) return 1.0f;
        if (cs <= 0.0f) return 0.0f;
        return 1.0f - std::min(1.0f, (1.0f - cb) / cs);
    case BlendMode::HardLight:
        return (cs <= 0.5f) ? (2.0f * cb * cs) : (1.0f - 2.0f * (1.0f - cb) * (1.0f - cs));
    case BlendMode::SoftLight: {
        if (cs <= 0.5f) {
            return cb - (1.0f - 2.0f * cs) * cb * (1.0f - cb);
        } else {
            float d = (cb <= 0.25f) ? (((16.0f * cb - 12.0f) * cb + 4.0f) * cb) : std::sqrt(cb);
            return cb + (2.0f * cs - 1.0f) * (d - cb);
        }
    }
    case BlendMode::Difference: return std::abs(cb - cs);
    case BlendMode::Exclusion: return cb + cs - 2.0f * cb * cs;
    default: return cs;
    }
}

inline void blend_rgb(float br, float bg, float bb, float sr, float sg, float sb,
                      BlendMode bm, float& rr, float& rg, float& rb) noexcept {
    if (bm <= BlendMode::Exclusion) {
        rr = blend_sep(br, sr, bm);
        rg = blend_sep(bg, sg, bm);
        rb = blend_sep(bb, sb, bm);
        return;
    }
    if (bm == BlendMode::Hue) {
        rr = sr; rg = sg; rb = sb;
        set_sat(rr, rg, rb, sat(br, bg, bb));
        set_lum(rr, rg, rb, lum(br, bg, bb));
    } else if (bm == BlendMode::Saturation) {
        rr = br; rg = bg; rb = bb;
        set_sat(rr, rg, rb, sat(sr, sg, sb));
        set_lum(rr, rg, rb, lum(br, bg, bb));
    } else if (bm == BlendMode::Color) {
        rr = sr; rg = sg; rb = sb;
        set_lum(rr, rg, rb, lum(br, bg, bb));
    } else { // Luminosity
        rr = br; rg = bg; rb = bb;
        set_lum(rr, rg, rb, lum(sr, sg, sb));
    }
}

} // namespace

BlendMode parse_blend_mode(std::string_view name) noexcept {
    if (name == "Normal" || name == "Compatible") return BlendMode::Normal;
    if (name == "Multiply") return BlendMode::Multiply;
    if (name == "Screen") return BlendMode::Screen;
    if (name == "Overlay") return BlendMode::Overlay;
    if (name == "Darken") return BlendMode::Darken;
    if (name == "Lighten") return BlendMode::Lighten;
    if (name == "ColorDodge") return BlendMode::ColorDodge;
    if (name == "ColorBurn") return BlendMode::ColorBurn;
    if (name == "HardLight") return BlendMode::HardLight;
    if (name == "SoftLight") return BlendMode::SoftLight;
    if (name == "Difference") return BlendMode::Difference;
    if (name == "Exclusion") return BlendMode::Exclusion;
    if (name == "Hue") return BlendMode::Hue;
    if (name == "Saturation") return BlendMode::Saturation;
    if (name == "Color") return BlendMode::Color;
    if (name == "Luminosity") return BlendMode::Luminosity;
    return BlendMode::Normal;
}

PremulRGBA blend_pixel(PremulRGBA dst, RGBA src, float coverage, BlendMode bm) noexcept {
    float sa = clamp01(src.a * coverage);
    if (sa <= 0.0f) return dst;

    if (bm == BlendMode::Normal) {
        float inv = 1.0f - sa;
        return {
            src.r * sa + dst.r * inv,
            src.g * sa + dst.g * inv,
            src.b * sa + dst.b * inv,
            sa + dst.a * inv
        };
    }

    float da = clamp01(dst.a);
    float inv_sa = 1.0f - sa;
    float inv_da = 1.0f - da;

    float br = 0.0f, bg = 0.0f, bb = 0.0f;
    if (da > 1e-6f) {
        float inv = 1.0f / da;
        br = clamp01(dst.r * inv);
        bg = clamp01(dst.g * inv);
        bb = clamp01(dst.b * inv);
    }

    float mr, mg, mb;
    blend_rgb(br, bg, bb, src.r, src.g, src.b, bm, mr, mg, mb);

    // ISO 32000 §11.3.4 premultiplied compositing formula:
    // C_r * a_r = (1 - a_s) * (C_b * a_b) + (1 - a_b) * (C_s * a_s) + a_b * a_s * B(C_b, C_s)
    float ab_as = da * sa;
    return {
        inv_sa * dst.r + inv_da * (src.r * sa) + ab_as * mr,
        inv_sa * dst.g + inv_da * (src.g * sa) + ab_as * mg,
        inv_sa * dst.b + inv_da * (src.b * sa) + ab_as * mb,
        sa + da * inv_sa
    };
}

void composite_solid(Surface& surf, const raster::CoverageMask& cov, RGBA src,
                     BlendMode bm, const ClipState& clip, const SoftMask* smask) {
    if (cov.empty() || clip.empty || (src.a <= 0.0f && !surf.knockout)) return;

    int x0 = std::max(cov.x0, static_cast<int>(std::floor(clip.bbox.x0)));
    int y0 = std::max(cov.y0, static_cast<int>(std::floor(clip.bbox.y0)));
    int x1 = std::min(cov.x1, static_cast<int>(std::ceil(clip.bbox.x1)));
    int y1 = std::min(cov.y1, static_cast<int>(std::ceil(clip.bbox.y1)));
    x0 = std::clamp(x0, 0, surf.width);
    y0 = std::clamp(y0, 0, surf.height);
    x1 = std::clamp(x1, 0, surf.width);
    y1 = std::clamp(y1, 0, surf.height);
    if (x0 >= x1 || y0 >= y1) return;

    const int cw = cov.width();
    const bool fast_normal = (bm == BlendMode::Normal && !clip.has_mask && !smask && !surf.knockout && surf.shape.empty() && surf.galpha.empty());

    if (fast_normal) {
        PremulRGBA ps = PremulRGBA::from_straight(src);
        int span = x1 - x0;
        for (int y = y0; y < y1; ++y) {
            PremulRGBA* dst_row = surf.pixels.data() + static_cast<size_t>(y) * surf.width + x0;
            const float* cov_row = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw + (x0 - cov.x0);
            simd::blend_solid_over_span(dst_row, cov_row, span, ps);
        }
        return;
    }

    const float* clip_m = (clip.has_mask && clip.mask) ? clip.mask->data() : nullptr;
    const float* sm_m = (smask && smask->width == surf.width && smask->height == surf.height)
                        ? smask->alpha.data() : nullptr;

    for (int y = y0; y < y1; ++y) {
        size_t row_off = static_cast<size_t>(y) * surf.width;
        const float* cov_row = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw;
        for (int x = x0; x < x1; ++x) {
            float c = cov_row[x - cov.x0];
            if (c <= 0.0f) continue;
            size_t idx = row_off + x;
            if (clip_m) {
                c *= clip_m[idx];
                if (c <= 0.0f) continue;
            }
            if (sm_m) {
                c *= sm_m[idx];
                if (c <= 0.0f) continue;
            }
            if (surf.knockout && !surf.init_backdrop.empty()) {
                // Knockout (ISO 32000 §11.4.6): blend against group's initial backdrop, then interpolate by shape c
                // Even if src.a == 0, shape c > 0 knocks out prior objects to reveal initial backdrop!
                PremulRGBA b = surf.init_backdrop[idx];
                PremulRGBA blended = (src.a > 0.0f) ? blend_pixel(b, src, 1.0f, bm) : b;
                float inv = 1.0f - c;
                surf.pixels[idx].r = blended.r * c + surf.pixels[idx].r * inv;
                surf.pixels[idx].g = blended.g * c + surf.pixels[idx].g * inv;
                surf.pixels[idx].b = blended.b * c + surf.pixels[idx].b * inv;
                surf.pixels[idx].a = blended.a * c + surf.pixels[idx].a * inv;
                if (!surf.shape.empty()) surf.shape[idx] = c + surf.shape[idx] * inv;
                if (!surf.galpha.empty()) {
                    float sa = clamp01(src.a * c);
                    surf.galpha[idx] = sa + surf.galpha[idx] * inv;
                }
            } else {
                surf.pixels[idx] = blend_pixel(surf.pixels[idx], src, c, bm);
                if (!surf.shape.empty()) surf.shape[idx] = c + surf.shape[idx] * (1.0f - c);
                if (!surf.galpha.empty()) {
                    float sa = clamp01(src.a * c);
                    surf.galpha[idx] = sa + surf.galpha[idx] * (1.0f - sa);
                }
            }
        }
    }
}

void composite_paint(Surface& surf, const raster::CoverageMask& cov,
                     const std::function<RGBA(int, int)>& paint_fn,
                     BlendMode bm, const ClipState& clip, const SoftMask* smask) {
    if (cov.empty() || clip.empty) return;

    int x0 = std::max(cov.x0, static_cast<int>(std::floor(clip.bbox.x0)));
    int y0 = std::max(cov.y0, static_cast<int>(std::floor(clip.bbox.y0)));
    int x1 = std::min(cov.x1, static_cast<int>(std::ceil(clip.bbox.x1)));
    int y1 = std::min(cov.y1, static_cast<int>(std::ceil(clip.bbox.y1)));
    x0 = std::clamp(x0, 0, surf.width);
    y0 = std::clamp(y0, 0, surf.height);
    x1 = std::clamp(x1, 0, surf.width);
    y1 = std::clamp(y1, 0, surf.height);
    if (x0 >= x1 || y0 >= y1) return;

    const int cw = cov.width();
    const float* clip_m = (clip.has_mask && clip.mask) ? clip.mask->data() : nullptr;
    const float* sm_m = (smask && smask->width == surf.width && smask->height == surf.height)
                        ? smask->alpha.data() : nullptr;

    for (int y = y0; y < y1; ++y) {
        size_t row_off = static_cast<size_t>(y) * surf.width;
        const float* cov_row = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw;
        for (int x = x0; x < x1; ++x) {
            float c = cov_row[x - cov.x0];
            if (c <= 0.0f) continue;
            size_t idx = row_off + x;
            if (clip_m) {
                c *= clip_m[idx];
                if (c <= 0.0f) continue;
            }
            if (sm_m) {
                c *= sm_m[idx];
                if (c <= 0.0f) continue;
            }
            RGBA src = paint_fn(x, y);
            if (src.a <= 0.0f && !surf.knockout) continue;
            if (surf.knockout && !surf.init_backdrop.empty()) {
                PremulRGBA b = surf.init_backdrop[idx];
                PremulRGBA blended = (src.a > 0.0f) ? blend_pixel(b, src, 1.0f, bm) : b;
                float inv = 1.0f - c;
                surf.pixels[idx].r = blended.r * c + surf.pixels[idx].r * inv;
                surf.pixels[idx].g = blended.g * c + surf.pixels[idx].g * inv;
                surf.pixels[idx].b = blended.b * c + surf.pixels[idx].b * inv;
                surf.pixels[idx].a = blended.a * c + surf.pixels[idx].a * inv;
                if (!surf.shape.empty()) surf.shape[idx] = c + surf.shape[idx] * inv;
                if (!surf.galpha.empty()) {
                    float sa = clamp01(src.a * c);
                    surf.galpha[idx] = sa + surf.galpha[idx] * inv;
                }
            } else {
                surf.pixels[idx] = blend_pixel(surf.pixels[idx], src, c, bm);
                if (!surf.shape.empty()) surf.shape[idx] = c + surf.shape[idx] * (1.0f - c);
                if (!surf.galpha.empty()) {
                    float sa = clamp01(src.a * c);
                    surf.galpha[idx] = sa + surf.galpha[idx] * (1.0f - sa);
                }
            }
        }
    }
}

void composite_group(Surface& parent, const Surface& group, float group_alpha,
                     BlendMode bm, const ClipState& clip, const SoftMask* smask) {
    if (clip.empty || (group_alpha <= 0.0f && !parent.knockout)) return;
    int x0 = std::clamp(static_cast<int>(std::floor(clip.bbox.x0)), 0, parent.width);
    int y0 = std::clamp(static_cast<int>(std::floor(clip.bbox.y0)), 0, parent.height);
    int x1 = std::clamp(static_cast<int>(std::ceil(clip.bbox.x1)), 0, parent.width);
    int y1 = std::clamp(static_cast<int>(std::ceil(clip.bbox.y1)), 0, parent.height);
    if (x0 >= x1 || y0 >= y1) return;

    const float* clip_m = (clip.has_mask && clip.mask) ? clip.mask->data() : nullptr;
    const float* sm_m = (smask && smask->width == parent.width && smask->height == parent.height)
                        ? smask->alpha.data() : nullptr;
    const bool parent_ko = (parent.knockout && !parent.init_backdrop.empty());

    for (int y = y0; y < y1; ++y) {
        size_t row_off = static_cast<size_t>(y) * parent.width;
        for (int x = x0; x < x1; ++x) {
            size_t idx = row_off + x;
            float mask_c = 1.0f;
            if (clip_m) mask_c *= clip_m[idx];
            if (sm_m) mask_c *= sm_m[idx];
            if (mask_c <= 0.0f) continue;

            float factor = group_alpha * mask_c;
            PremulRGBA gp = group.pixels[idx];
            PremulRGBA& dst_px = parent.pixels[idx];
            PremulRGBA eff_bg = parent_ko ? parent.init_backdrop[idx] : dst_px;
            float gshape = !group.shape.empty() ? clamp01(group.shape[idx]) : clamp01(gp.a);

            if (!group.isolated && !group.init_backdrop.empty()) {
                PremulRGBA b0 = group.init_backdrop[idx];
                float ag = !group.galpha.empty() ? clamp01(group.galpha[idx]) : gshape;
                if (gshape <= 1e-6f && ag <= 1e-6f && gp.r == b0.r && gp.g == b0.g && gp.b == b0.b && gp.a == b0.a) continue;
                // ISO 32000-1 §11.4.4 Non-Isolated group backdrop removal:
                // C_g = C_n + (C_n - C_0) * (a_0 / a_g - a_0)
                PremulRGBA res;
                if (bm == BlendMode::Normal && !parent_ko) {
                    float f = factor;
                    float inv = 1.0f - f;
                    res = {
                        gp.r * f + eff_bg.r * inv,
                        gp.g * f + eff_bg.g * inv,
                        gp.b * f + eff_bg.b * inv,
                        gp.a * f + eff_bg.a * inv
                    };
                } else if (ag <= 1e-6f) {
                    res = eff_bg;
                } else {
                    float an = clamp01(gp.a);
                    float a0 = clamp01(b0.a);
                    float cnr = (an > 1e-6f) ? gp.r / an : 0.0f;
                    float cng = (an > 1e-6f) ? gp.g / an : 0.0f;
                    float cnb = (an > 1e-6f) ? gp.b / an : 0.0f;
                    float c0r = (a0 > 1e-6f) ? b0.r / a0 : 0.0f;
                    float c0g = (a0 > 1e-6f) ? b0.g / a0 : 0.0f;
                    float c0b = (a0 > 1e-6f) ? b0.b / a0 : 0.0f;
                    float k = a0 * (1.0f / ag - 1.0f);
                    RGBA cg{
                        clamp01(cnr + (cnr - c0r) * k),
                        clamp01(cng + (cng - c0g) * k),
                        clamp01(cnb + (cnb - c0b) * k),
                        ag
                    };
                    res = blend_pixel(eff_bg, cg, factor, bm);
                }
                float eff_ga = clamp01(ag * factor);
                if (parent_ko) {
                    float c = clamp01(gshape * mask_c);
                    float inv = 1.0f - c;
                    dst_px.r = res.r * c + dst_px.r * inv;
                    dst_px.g = res.g * c + dst_px.g * inv;
                    dst_px.b = res.b * c + dst_px.b * inv;
                    dst_px.a = res.a * c + dst_px.a * inv;
                    if (!parent.shape.empty()) parent.shape[idx] = c + parent.shape[idx] * inv;
                    if (!parent.galpha.empty()) parent.galpha[idx] = eff_ga + parent.galpha[idx] * inv;
                } else {
                    dst_px = res;
                    if (!parent.shape.empty()) parent.shape[idx] = clamp01(gshape * mask_c) + parent.shape[idx] * (1.0f - clamp01(gshape * mask_c));
                    if (!parent.galpha.empty()) parent.galpha[idx] = eff_ga + parent.galpha[idx] * (1.0f - eff_ga);
                }
            } else {
                float ga = clamp01(gp.a);
                if (ga <= 1e-6f && !parent_ko) continue;
                PremulRGBA res = eff_bg;
                if (ga > 1e-6f && factor > 0.0f) {
                    RGBA gs{clamp01(gp.r / ga), clamp01(gp.g / ga), clamp01(gp.b / ga), ga};
                    res = blend_pixel(eff_bg, gs, factor, bm);
                }
                float eff_ga = clamp01(ga * factor);
                if (parent_ko) {
                    float c = clamp01(gshape * mask_c);
                    float inv = 1.0f - c;
                    dst_px.r = res.r * c + dst_px.r * inv;
                    dst_px.g = res.g * c + dst_px.g * inv;
                    dst_px.b = res.b * c + dst_px.b * inv;
                    dst_px.a = res.a * c + dst_px.a * inv;
                    if (!parent.shape.empty()) parent.shape[idx] = c + parent.shape[idx] * inv;
                    if (!parent.galpha.empty()) parent.galpha[idx] = eff_ga + parent.galpha[idx] * inv;
                } else {
                    dst_px = res;
                    if (!parent.shape.empty()) parent.shape[idx] = clamp01(gshape * mask_c) + parent.shape[idx] * (1.0f - clamp01(gshape * mask_c));
                    if (!parent.galpha.empty()) parent.galpha[idx] = eff_ga + parent.galpha[idx] * (1.0f - eff_ga);
                }
            }
        }
    }
}

void clip_intersect(ClipState& clip, const raster::CoverageMask& cov, int dev_w, int dev_h) {
    if (clip.empty) return;
    if (cov.empty()) {
        clip.empty = true;
        clip.bbox = Rect::empty();
        clip.has_mask = false;
        clip.mask.reset();
        return;
    }

    Rect cov_rect{static_cast<double>(cov.x0), static_cast<double>(cov.y0),
                  static_cast<double>(cov.x1), static_cast<double>(cov.y1)};
    Rect nb = clip.bbox.intersect(cov_rect);
    if (nb.is_empty()) {
        clip.empty = true;
        clip.bbox = Rect::empty();
        clip.has_mask = false;
        clip.mask.reset();
        return;
    }

    // Check if cov is a pure full-coverage rectangle (all 1.0s) — fast path!
    bool all_one = true;
    for (float c : cov.cov) {
        if (c < 0.9999f) { all_one = false; break; }
    }
    clip.bbox = nb;
    if (all_one && !clip.has_mask) {
        return;
    }

    // In-place copy-on-write per-pixel mask with tight non-zero bbox shrinking!
    int x0 = std::clamp(static_cast<int>(std::floor(nb.x0)), 0, dev_w);
    int y0 = std::clamp(static_cast<int>(std::floor(nb.y0)), 0, dev_h);
    int x1 = std::clamp(static_cast<int>(std::ceil(nb.x1)), 0, dev_w);
    int y1 = std::clamp(static_cast<int>(std::ceil(nb.y1)), 0, dev_h);

    const int cw = cov.width();
    bool in_place = (clip.has_mask && clip.mask && clip.mask.use_count() == 1 &&
                     clip.mask->size() == static_cast<size_t>(dev_w) * dev_h);
    std::shared_ptr<std::vector<float>> next_mask;
    if (in_place) {
        next_mask = clip.mask;
    } else {
        next_mask = std::make_shared<std::vector<float>>(static_cast<size_t>(dev_w) * dev_h, 0.0f);
    }

    const float* prev_m = (clip.has_mask && clip.mask) ? clip.mask->data() : nullptr;
    float* dst_m = next_mask->data();

    int nx0 = dev_w, ny0 = dev_h, nx1 = 0, ny1 = 0;
    for (int y = y0; y < y1; ++y) {
        size_t dst_row = static_cast<size_t>(y) * dev_w;
        const float* cov_row = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw;
        for (int x = x0; x < x1; ++x) {
            float c = cov_row[x - cov.x0];
            if (prev_m) c = std::min(c, prev_m[dst_row + x]); // region intersection, not alpha multiplication!
            dst_m[dst_row + x] = c;
            if (c > 0.0f) {
                if (x < nx0) nx0 = x;
                if (x + 1 > nx1) nx1 = x + 1;
                if (y < ny0) ny0 = y;
                if (y + 1 > ny1) ny1 = y + 1;
            }
        }
    }
    if (nx0 >= nx1 || ny0 >= ny1) {
        clip.empty = true;
        clip.bbox = Rect::empty();
        clip.has_mask = false;
        clip.mask.reset();
    } else {
        clip.bbox = {static_cast<double>(nx0), static_cast<double>(ny0),
                     static_cast<double>(nx1), static_cast<double>(ny1)};
        clip.has_mask = true;
        clip.mask = std::move(next_mask);
    }
}

} // namespace orwink::comp
