#pragma once

#include "base.hpp"
#include "pdf.hpp"
#include "psfn.hpp"
#include <array>
#include <memory>
#include <string>
#include <vector>

namespace orwink::color {

struct IccProfile;

struct ColorSpace {
    enum class Kind : uint8_t {
        DeviceGray,
        DeviceRGB,
        DeviceCMYK,
        CalGray,
        CalRGB,
        Lab,
        ICCBased,
        Indexed,
        Separation,
        DeviceN,
        Pattern
    };

    Kind kind = Kind::DeviceGray;
    int n_comps = 1;

    // CalGray / CalRGB / Lab
    double white_point[3] = {0.9505, 1.0, 1.0890};
    double gamma[3] = {1.0, 1.0, 1.0};
    double matrix[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double lab_range[4] = {-100.0, 100.0, -100.0, 100.0};

    // Indexed
    std::shared_ptr<ColorSpace> base;
    int hival = 255;
    std::vector<uint8_t> lookup;

    // Separation / DeviceN / ICCBased alternate
    std::shared_ptr<ColorSpace> alternate;
    std::shared_ptr<psfn::Function> tint_fn;
    std::string sep_name; // "None", "All", etc.

    // Pattern
    std::shared_ptr<ColorSpace> underlying; // for uncolored tiling patterns

    // Parsed ICC v2/v4 profile (matrix-TRC, kTRC, mft1/mft2/mAB CLUT, or near-sRGB fast path)
    std::shared_ptr<IccProfile> icc;
    bool has_icc_range = false;
    double icc_range[8] = {0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0};

    // Optional pre-baked fast L1 RGB8 lookup table for ICC profiles (9^4 CMYK or 17^3 RGB)
    struct FastClut {
        int dim = 0;  // 3 or 4
        int grid = 0; // 17 or 9
        std::vector<uint8_t> rgb; // grid^dim * 3
    };
    std::shared_ptr<FastClut> fast_clut;

    // Convert component values (n_comps doubles) to DeviceRGB (r, g, b in [0, 1])
    void to_rgb(const double* comps, float& r, float& g, float& b) const noexcept;

    // Fast 8-bit component -> RGB8 conversion (uses SWAR CMYK / pre-baked ICC CLUT / direct indexed LUT!)
    void to_rgb8_u8(const uint8_t* comps, uint8_t& r, uint8_t& g, uint8_t& b) const noexcept;

    // Pre-bake L1 fast CLUT if ICCBased (idempotent)
    void prepare_fast_lut() noexcept;

    // Default initial color in this color space (ISO 32000 §8.6.5)
    void default_color(double* out) const noexcept;
};

std::shared_ptr<ColorSpace> make_device_gray();
std::shared_ptr<ColorSpace> make_device_rgb();
std::shared_ptr<ColorSpace> make_device_cmyk();

// Parse a PDF ColorSpace object (Name or Array), resolving resource names if given
std::shared_ptr<ColorSpace> parse_colorspace(pdf::Document& doc,
                                             const pdf::PdfObj& cs_obj,
                                             const pdf::PdfObj* resources = nullptr,
                                             int depth = 0,
                                             bool allow_abbrev = false);

// Accurate Coated-Press SWOP DeviceCMYK -> sRGB conversion (f32 and fast SWAR u8!)
void cmyk_to_rgb(double c, double m, double y, double k, float& r, float& g, float& b) noexcept;
void cmyk_u8_to_rgb8(uint8_t c, uint8_t m, uint8_t y, uint8_t k, uint8_t& r, uint8_t& g, uint8_t& b) noexcept;

} // namespace orwink::color
