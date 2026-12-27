#pragma once

#include "base.hpp"
#include "pdf.hpp"
#include "psfn.hpp"
#include <array>
#include <memory>
#include <string>
#include <vector>

namespace orwink::color {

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

    // ICC matrix-TRC fast path
    bool icc_has_matrix = false;
    double icc_mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double icc_gamma[3] = {1.0, 1.0, 1.0};

    // Convert component values (n_comps doubles) to DeviceRGB (r, g, b in [0, 1])
    void to_rgb(const double* comps, float& r, float& g, float& b) const noexcept;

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
                                             int depth = 0);

// Accurate DeviceCMYK -> RGB conversion
void cmyk_to_rgb(double c, double m, double y, double k, float& r, float& g, float& b) noexcept;

} // namespace orwink::color
