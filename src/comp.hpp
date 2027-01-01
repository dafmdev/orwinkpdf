#pragma once

#include "base.hpp"
#include "raster.hpp"
#include "simd.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <string_view>
#include <vector>

namespace orwink::comp {

enum class BlendMode : uint8_t {
    Normal = 0,
    Multiply,
    Screen,
    Overlay,
    Darken,
    Lighten,
    ColorDodge,
    ColorBurn,
    HardLight,
    SoftLight,
    Difference,
    Exclusion,
    Hue,
    Saturation,
    Color,
    Luminosity
};

BlendMode parse_blend_mode(std::string_view name) noexcept;

// Cropped or uniform SoftMask buffer (f32 scalar alpha in [0, 1])
struct SoftMask {
    int x0 = 0;
    int y0 = 0;
    int width = 0;
    int height = 0;
    float outside_alpha = 0.0f;
    std::vector<float> alpha; // width * height (empty if uniform)

    inline float at(int x, int y) const noexcept {
        if (alpha.empty() || x < x0 || x >= x0 + width || y < y0 || y >= y0 + height) {
            return outside_alpha;
        }
        return alpha[static_cast<size_t>(y - y0) * static_cast<size_t>(width) + static_cast<size_t>(x - x0)];
    }
};

// Clip layer: optional cropped per-pixel coverage mask + tight pixel bounding box
struct ClipState {
    Rect bbox{0, 0, 0, 0};
    bool has_mask = false;
    bool empty = false;
    // Cropped mask [mask_x0..mask_x0+mask_w, mask_y0..mask_y0+mask_h) only allocated when non-rect clip is active
    int mask_x0 = 0;
    int mask_y0 = 0;
    int mask_w = 0;
    int mask_h = 0;
    std::shared_ptr<std::vector<float>> mask;

    inline float mask_at(int x, int y) const noexcept {
        if (!has_mask || !mask) return 1.0f;
        if (x < mask_x0 || x >= mask_x0 + mask_w || y < mask_y0 || y >= mask_y0 + mask_h) return 0.0f;
        return (*mask)[static_cast<size_t>(y - mask_y0) * static_cast<size_t>(mask_w) + static_cast<size_t>(x - mask_x0)];
    }

    ClipState translated(int dx, int dy, int max_w, int max_h) const noexcept {
        ClipState out = *this;
        if (empty) return out;
        out.bbox = {bbox.x0 + dx, bbox.y0 + dy, bbox.x1 + dx, bbox.y1 + dy};
        out.bbox = out.bbox.intersect({0.0, 0.0, static_cast<double>(max_w), static_cast<double>(max_h)});
        if (out.bbox.is_empty()) {
            out.empty = true;
            out.has_mask = false;
            out.mask.reset();
            return out;
        }
        if (out.has_mask) {
            out.mask_x0 += dx;
            out.mask_y0 += dy;
        }
        return out;
    }
};

// Pixel surface with premultiplied RGBA f32
struct Surface {
    int width = 0;
    int height = 0;
    PixelVec pixels;
    // Separate shape buffer used inside Knockout & Non-Isolated groups
    std::vector<float> shape;
    // Separate group-alpha buffer used inside Non-Isolated groups (ISO 32000 §11.4.4)
    std::vector<float> galpha;
    bool isolated = true;
    bool knockout = false;
    // Initial backdrop snapshot for Non-Isolated groups (for backdrop removal on pop)
    PixelVec init_backdrop;

    void init(int w, int h, PremulRGBA fill) {
        width = w;
        height = h;
        size_t n = static_cast<size_t>(w) * static_cast<size_t>(h);
        pixels.resize(n);
        if (fill.r == 0.0f && fill.g == 0.0f && fill.b == 0.0f && fill.a == 0.0f) {
            if (n >= 262144) {
                ThreadPool::global().parallel_for(static_cast<size_t>(h), [&](size_t y) {
                    std::memset(pixels.data() + y * static_cast<size_t>(w), 0, static_cast<size_t>(w) * sizeof(PremulRGBA));
                });
            } else if (n > 0) {
                std::memset(pixels.data(), 0, n * sizeof(PremulRGBA));
            }
        } else {
            if (n >= 262144) {
                ThreadPool::global().parallel_for(static_cast<size_t>(h), [&](size_t y) {
                    PremulRGBA* row = pixels.data() + y * static_cast<size_t>(w);
                    for (int x = 0; x < w; ++x) row[x] = fill;
                });
            } else {
                for (size_t i = 0; i < n; ++i) pixels[i] = fill;
            }
        }
        shape.clear();
        galpha.clear();
        init_backdrop.clear();
    }
};

// Core compositing function: blend single pixel (src straight RGB + alpha, dst premul RGBA)
// with full ISO 32000 §11.3 Porter-Duff + BlendMode + SoftMask + Coverage!
PremulRGBA blend_pixel(PremulRGBA dst, RGBA src, float coverage, BlendMode bm) noexcept;

// Composite a coverage mask with solid straight RGBA color onto a Surface, respecting ClipState & SoftMask
void composite_solid(Surface& surf, const raster::CoverageMask& cov, RGBA src,
                     BlendMode bm, const ClipState& clip, const SoftMask* smask);

// Composite a coverage mask with per-pixel paint callback `paint(x, y) -> RGBA`
void composite_paint(Surface& surf, const raster::CoverageMask& cov,
                     const std::function<RGBA(int, int)>& paint_fn,
                     BlendMode bm, const ClipState& clip, const SoftMask* smask);

// Composite an entire child transparency group Surface (placed at dst_ox, dst_oy) onto parent Surface
void composite_group(Surface& parent, const Surface& group, float group_alpha,
                     BlendMode bm, const ClipState& clip, const SoftMask* smask,
                     int dst_ox = 0, int dst_oy = 0);

// Intersect a new clip CoverageMask into ClipState
void clip_intersect(ClipState& clip, const raster::CoverageMask& cov, int dev_w, int dev_h);

} // namespace orwink::comp
