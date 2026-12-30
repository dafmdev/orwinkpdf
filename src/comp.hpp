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

// Soft mask buffer (full-page or clipped bbox, f32 scalar alpha in [0, 1])
struct SoftMask {
    int width = 0;
    int height = 0;
    std::vector<float> alpha; // width * height
};

// Clip layer: optional per-pixel coverage mask + tight pixel bounding box
struct ClipState {
    Rect bbox{0, 0, 0, 0};
    bool has_mask = false;
    bool empty = false;
    // Full-canvas mask (w*h) only allocated when non-rectangular clip is active
    std::shared_ptr<std::vector<float>> mask;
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

// Composite an entire child transparency group Surface onto parent Surface
void composite_group(Surface& parent, const Surface& group, float group_alpha,
                     BlendMode bm, const ClipState& clip, const SoftMask* smask);

// Intersect a new clip CoverageMask into ClipState
void clip_intersect(ClipState& clip, const raster::CoverageMask& cov, int dev_w, int dev_h);

} // namespace orwink::comp
