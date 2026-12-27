#include "color.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace orwink::color {

namespace {

inline double xyz_to_srgb_comp(double c) noexcept {
    if (c <= 0.0) return 0.0;
    if (c >= 1.0) return 1.0;
    return (c <= 0.0031308) ? (12.92 * c) : (1.055 * std::pow(c, 1.0 / 2.4) - 0.055);
}

// Convert CIE XYZ (D65 or Bradford-adapted from wp) to sRGB
inline void xyz_to_srgb(double X, double Y, double Z, const double wp[3],
                        float& r, float& g, float& b) noexcept {
    // Simple von Kries scaling to D65 (0.95047, 1.0, 1.08883)
    double sx = (wp[0] > 1e-6) ? (0.95047 / wp[0]) : 1.0;
    double sy = (wp[1] > 1e-6) ? (1.00000 / wp[1]) : 1.0;
    double sz = (wp[2] > 1e-6) ? (1.08883 / wp[2]) : 1.0;
    double xd = X * sx, yd = Y * sy, zd = Z * sz;

    double lr =  3.2406 * xd - 1.5372 * yd - 0.4986 * zd;
    double lg = -0.9689 * xd + 1.8758 * yd + 0.0415 * zd;
    double lb =  0.0557 * xd - 0.2040 * yd + 1.0570 * zd;

    r = static_cast<float>(xyz_to_srgb_comp(lr));
    g = static_cast<float>(xyz_to_srgb_comp(lg));
    b = static_cast<float>(xyz_to_srgb_comp(lb));
}

inline uint32_t read_u32_be(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}
inline int32_t read_s15f16(const uint8_t* p) noexcept {
    return static_cast<int32_t>(read_u32_be(p));
}

void try_parse_icc_matrix(const std::vector<uint8_t>& icc, ColorSpace& cs) {
    if (icc.size() < 132) return;
    uint32_t tag_count = read_u32_be(icc.data() + 128);
    if (tag_count > 256 || 132 + static_cast<size_t>(tag_count) * 12 > icc.size()) return;

    bool has_r = false, has_g = false, has_b = false;
    double rxyz[3]{}, gxyz[3]{}, bxyz[3]{};

    auto parse_trc = [&](uint32_t off, uint32_t sz, double& gam) {
        if (off + sz > icc.size() || sz < 12) return;
        const uint8_t* p = icc.data() + off;
        if (std::memcmp(p, "curv", 4) == 0) {
            uint32_t cnt = read_u32_be(p + 8);
            if (cnt == 0) gam = 1.0;
            else if (cnt == 1 && sz >= 14) {
                uint16_t u88 = static_cast<uint16_t>((p[12] << 8) | p[13]);
                gam = static_cast<double>(u88) / 256.0;
            } else if (cnt >= 2 && sz >= 12 + cnt * 2) {
                // Estimate gamma from midpoint
                uint16_t mid = static_cast<uint16_t>((p[12 + (cnt / 2) * 2] << 8) | p[12 + (cnt / 2) * 2 + 1]);
                double mv = static_cast<double>(mid) / 65535.0;
                if (mv > 0.01 && mv < 0.99) gam = std::log(mv) / std::log(0.5);
            }
        } else if (std::memcmp(p, "para", 4) == 0 && sz >= 16) {
            gam = static_cast<double>(read_s15f16(p + 12)) / 65536.0;
        }
    };

    for (uint32_t i = 0; i < tag_count; ++i) {
        const uint8_t* t = icc.data() + 132 + i * 12;
        uint32_t off = read_u32_be(t + 4);
        uint32_t sz = read_u32_be(t + 8);
        if (off + sz > icc.size()) continue;
        if (std::memcmp(t, "rXYZ", 4) == 0 && sz >= 20) {
            rxyz[0] = read_s15f16(icc.data() + off + 8) / 65536.0;
            rxyz[1] = read_s15f16(icc.data() + off + 12) / 65536.0;
            rxyz[2] = read_s15f16(icc.data() + off + 16) / 65536.0;
            has_r = true;
        } else if (std::memcmp(t, "gXYZ", 4) == 0 && sz >= 20) {
            gxyz[0] = read_s15f16(icc.data() + off + 8) / 65536.0;
            gxyz[1] = read_s15f16(icc.data() + off + 12) / 65536.0;
            gxyz[2] = read_s15f16(icc.data() + off + 16) / 65536.0;
            has_g = true;
        } else if (std::memcmp(t, "bXYZ", 4) == 0 && sz >= 20) {
            bxyz[0] = read_s15f16(icc.data() + off + 8) / 65536.0;
            bxyz[1] = read_s15f16(icc.data() + off + 12) / 65536.0;
            bxyz[2] = read_s15f16(icc.data() + off + 16) / 65536.0;
            has_b = true;
        } else if (std::memcmp(t, "rTRC", 4) == 0) parse_trc(off, sz, cs.icc_gamma[0]);
        else if (std::memcmp(t, "gTRC", 4) == 0) parse_trc(off, sz, cs.icc_gamma[1]);
        else if (std::memcmp(t, "bTRC", 4) == 0) parse_trc(off, sz, cs.icc_gamma[2]);
        else if (std::memcmp(t, "kTRC", 4) == 0) parse_trc(off, sz, cs.icc_gamma[0]);
    }
    if (has_r && has_g && has_b && cs.n_comps == 3) {
        cs.icc_has_matrix = true;
        // Matrix columns are rXYZ, gXYZ, bXYZ (D50 PCS)
        cs.icc_mat[0] = rxyz[0]; cs.icc_mat[1] = gxyz[0]; cs.icc_mat[2] = bxyz[0];
        cs.icc_mat[3] = rxyz[1]; cs.icc_mat[4] = gxyz[1]; cs.icc_mat[5] = bxyz[1];
        cs.icc_mat[6] = rxyz[2]; cs.icc_mat[7] = gxyz[2]; cs.icc_mat[8] = bxyz[2];
    }
}

} // namespace

void cmyk_to_rgb(double c, double m, double y, double k, float& r, float& g, float& b) noexcept {
    c = clamp01d(c); m = clamp01d(m); y = clamp01d(y); k = clamp01d(k);
    // Standard PDF DeviceCMYK formula (ISO 32000 §10.3.5)
    r = static_cast<float>(1.0 - std::min(1.0, c + k));
    g = static_cast<float>(1.0 - std::min(1.0, m + k));
    b = static_cast<float>(1.0 - std::min(1.0, y + k));
}

void ColorSpace::default_color(double* out) const noexcept {
    switch (kind) {
    case Kind::DeviceGray:
    case Kind::CalGray:
        out[0] = 0.0; break;
    case Kind::DeviceRGB:
    case Kind::CalRGB:
        out[0] = out[1] = out[2] = 0.0; break;
    case Kind::DeviceCMYK:
        out[0] = out[1] = out[2] = 0.0; out[3] = 1.0; break;
    case Kind::Lab:
        out[0] = 0.0;
        out[1] = std::clamp(0.0, lab_range[0], lab_range[1]);
        out[2] = std::clamp(0.0, lab_range[2], lab_range[3]);
        break;
    case Kind::Indexed:
        out[0] = 0.0; break;
    case Kind::Separation:
    case Kind::DeviceN:
        for (int i = 0; i < n_comps; ++i) out[i] = 1.0;
        break;
    default:
        for (int i = 0; i < n_comps; ++i) out[i] = 0.0;
        break;
    }
}

void ColorSpace::to_rgb(const double* comps, float& r, float& g, float& b) const noexcept {
    switch (kind) {
    case Kind::DeviceGray: {
        float v = static_cast<float>(clamp01d(comps[0]));
        r = g = b = v;
        return;
    }
    case Kind::DeviceRGB: {
        r = static_cast<float>(clamp01d(comps[0]));
        g = static_cast<float>(clamp01d(comps[1]));
        b = static_cast<float>(clamp01d(comps[2]));
        return;
    }
    case Kind::DeviceCMYK: {
        cmyk_to_rgb(comps[0], comps[1], comps[2], comps[3], r, g, b);
        return;
    }
    case Kind::CalGray: {
        double a = clamp01d(comps[0]);
        double ag = std::pow(a, gamma[0]);
        xyz_to_srgb(white_point[0] * ag, white_point[1] * ag, white_point[2] * ag, white_point, r, g, b);
        return;
    }
    case Kind::CalRGB: {
        double a = std::pow(clamp01d(comps[0]), gamma[0]);
        double b_ = std::pow(clamp01d(comps[1]), gamma[1]);
        double c = std::pow(clamp01d(comps[2]), gamma[2]);
        double X = matrix[0] * a + matrix[3] * b_ + matrix[6] * c;
        double Y = matrix[1] * a + matrix[4] * b_ + matrix[7] * c;
        double Z = matrix[2] * a + matrix[5] * b_ + matrix[8] * c;
        xyz_to_srgb(X, Y, Z, white_point, r, g, b);
        return;
    }
    case Kind::Lab: {
        double L = std::clamp(comps[0], 0.0, 100.0);
        double a = std::clamp(comps[1], lab_range[0], lab_range[1]);
        double b_ = std::clamp(comps[2], lab_range[2], lab_range[3]);
        double M = (L + 16.0) / 116.0;
        double l_ = M + a / 500.0;
        double n_ = M - b_ / 200.0;
        auto gfn = [](double x) -> double {
            return (x >= 6.0 / 29.0) ? (x * x * x) : ((108.0 / 841.0) * (x - 4.0 / 29.0));
        };
        double X = white_point[0] * gfn(l_);
        double Y = white_point[1] * gfn(M);
        double Z = white_point[2] * gfn(n_);
        xyz_to_srgb(X, Y, Z, white_point, r, g, b);
        return;
    }
    case Kind::ICCBased: {
        if (icc_has_matrix && n_comps == 3) {
            double c0 = std::pow(clamp01d(comps[0]), icc_gamma[0]);
            double c1 = std::pow(clamp01d(comps[1]), icc_gamma[1]);
            double c2 = std::pow(clamp01d(comps[2]), icc_gamma[2]);
            double X = icc_mat[0] * c0 + icc_mat[1] * c1 + icc_mat[2] * c2;
            double Y = icc_mat[3] * c0 + icc_mat[4] * c1 + icc_mat[5] * c2;
            double Z = icc_mat[6] * c0 + icc_mat[7] * c1 + icc_mat[8] * c2;
            static constexpr double D50[3] = {0.96422, 1.0, 0.82521};
            xyz_to_srgb(X, Y, Z, D50, r, g, b);
            return;
        }
        if (alternate) {
            alternate->to_rgb(comps, r, g, b);
            return;
        }
        if (n_comps == 1) { float v = static_cast<float>(clamp01d(comps[0])); r = g = b = v; }
        else if (n_comps == 3) {
            r = static_cast<float>(clamp01d(comps[0]));
            g = static_cast<float>(clamp01d(comps[1]));
            b = static_cast<float>(clamp01d(comps[2]));
        } else if (n_comps == 4) {
            cmyk_to_rgb(comps[0], comps[1], comps[2], comps[3], r, g, b);
        } else {
            r = g = b = 0.0f;
        }
        return;
    }
    case Kind::Indexed: {
        if (!base) { r = g = b = 0.0f; return; }
        int idx = static_cast<int>(std::floor(comps[0] + 0.5));
        idx = std::clamp(idx, 0, hival);
        int bn = base->n_comps;
        size_t off = static_cast<size_t>(idx) * static_cast<size_t>(bn);
        double bc[16]{};
        if (off + static_cast<size_t>(bn) <= lookup.size()) {
            for (int i = 0; i < bn && i < 16; ++i) {
                double u = static_cast<double>(lookup[off + i]) / 255.0;
                if (base->kind == Kind::Lab) {
                    if (i == 0) bc[i] = u * 100.0;
                    else if (i == 1) bc[i] = base->lab_range[0] + u * (base->lab_range[1] - base->lab_range[0]);
                    else if (i == 2) bc[i] = base->lab_range[2] + u * (base->lab_range[3] - base->lab_range[2]);
                } else {
                    bc[i] = u;
                }
            }
        }
        base->to_rgb(bc, r, g, b);
        return;
    }
    case Kind::Separation:
    case Kind::DeviceN: {
        if (alternate && tint_fn) {
            double out[16]{};
            // Ensure input array has enough elements for tint_fn->m
            double tin[16]{};
            for (int i = 0; i < n_comps && i < 16; ++i) tin[i] = clamp01d(comps[i]);
            if (tint_fn->m <= 16 && tint_fn->n <= 16) {
                tint_fn->eval(tin, out);
                alternate->to_rgb(out, r, g, b);
                return;
            }
        }
        r = g = b = 0.0f;
        return;
    }
    case Kind::Pattern:
        r = g = b = 0.0f;
        return;
    }
}

std::shared_ptr<ColorSpace> make_device_gray() {
    static auto cs = [] {
        auto c = std::make_shared<ColorSpace>();
        c->kind = ColorSpace::Kind::DeviceGray;
        c->n_comps = 1;
        return c;
    }();
    return cs;
}

std::shared_ptr<ColorSpace> make_device_rgb() {
    static auto cs = [] {
        auto c = std::make_shared<ColorSpace>();
        c->kind = ColorSpace::Kind::DeviceRGB;
        c->n_comps = 3;
        return c;
    }();
    return cs;
}

std::shared_ptr<ColorSpace> make_device_cmyk() {
    static auto cs = [] {
        auto c = std::make_shared<ColorSpace>();
        c->kind = ColorSpace::Kind::DeviceCMYK;
        c->n_comps = 4;
        return c;
    }();
    return cs;
}

std::shared_ptr<ColorSpace> parse_colorspace(pdf::Document& doc,
                                             const pdf::PdfObj& cs_obj,
                                             const pdf::PdfObj* resources,
                                             int depth) {
    if (depth > 8) return make_device_rgb();
    pdf::PdfObj obj = doc.resolve(cs_obj);

    if (obj.is_name()) {
        const std::string& name = obj.sval;
        if (name == "DeviceGray" || name == "G") return make_device_gray();
        if (name == "DeviceRGB" || name == "RGB") return make_device_rgb();
        if (name == "DeviceCMYK" || name == "CMYK") return make_device_cmyk();
        if (name == "Pattern") {
            auto cs = std::make_shared<ColorSpace>();
            cs->kind = ColorSpace::Kind::Pattern;
            cs->n_comps = 0;
            return cs;
        }
        // Lookup in page/form /Resources /ColorSpace
        if (resources && resources->is_dict()) {
            pdf::PdfObj cs_dict = doc.dict_get_resolved(*resources, "ColorSpace");
            if (cs_dict.is_dict()) {
                if (const pdf::PdfObj* entry = cs_dict.dict_get(name)) {
                    return parse_colorspace(doc, *entry, resources, depth + 1);
                }
            }
        }
        return make_device_rgb();
    }

    if (!obj.is_array() || obj.arr->empty()) return make_device_rgb();
    pdf::PdfObj kind_obj = doc.resolve((*obj.arr)[0]);
    if (!kind_obj.is_name()) return make_device_rgb();
    const std::string& k = kind_obj.sval;

    if (k == "DeviceGray" || k == "G") return make_device_gray();
    if (k == "DeviceRGB" || k == "RGB") return make_device_rgb();
    if (k == "DeviceCMYK" || k == "CMYK") return make_device_cmyk();

    if (k == "CalGray" && obj.arr->size() >= 2) {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::CalGray;
        cs->n_comps = 1;
        pdf::PdfObj d = doc.resolve((*obj.arr)[1]);
        if (d.is_dict()) {
            pdf::PdfObj wp = doc.dict_get_resolved(d, "WhitePoint");
            if (wp.is_array() && wp.arr->size() >= 3) {
                for (int i = 0; i < 3; ++i) cs->white_point[i] = doc.resolve((*wp.arr)[i]).as_num(1.0);
            }
            pdf::PdfObj g = doc.dict_get_resolved(d, "Gamma");
            if (g.is_num()) cs->gamma[0] = g.as_num(1.0);
        }
        return cs;
    }

    if (k == "CalRGB" && obj.arr->size() >= 2) {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::CalRGB;
        cs->n_comps = 3;
        pdf::PdfObj d = doc.resolve((*obj.arr)[1]);
        if (d.is_dict()) {
            pdf::PdfObj wp = doc.dict_get_resolved(d, "WhitePoint");
            if (wp.is_array() && wp.arr->size() >= 3) {
                for (int i = 0; i < 3; ++i) cs->white_point[i] = doc.resolve((*wp.arr)[i]).as_num(1.0);
            }
            pdf::PdfObj g = doc.dict_get_resolved(d, "Gamma");
            if (g.is_array() && g.arr->size() >= 3) {
                for (int i = 0; i < 3; ++i) cs->gamma[i] = doc.resolve((*g.arr)[i]).as_num(1.0);
            }
            pdf::PdfObj m = doc.dict_get_resolved(d, "Matrix");
            if (m.is_array() && m.arr->size() >= 9) {
                for (int i = 0; i < 9; ++i) cs->matrix[i] = doc.resolve((*m.arr)[i]).as_num(0.0);
            }
        }
        return cs;
    }

    if (k == "Lab" && obj.arr->size() >= 2) {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::Lab;
        cs->n_comps = 3;
        pdf::PdfObj d = doc.resolve((*obj.arr)[1]);
        if (d.is_dict()) {
            pdf::PdfObj wp = doc.dict_get_resolved(d, "WhitePoint");
            if (wp.is_array() && wp.arr->size() >= 3) {
                for (int i = 0; i < 3; ++i) cs->white_point[i] = doc.resolve((*wp.arr)[i]).as_num(1.0);
            }
            pdf::PdfObj rg = doc.dict_get_resolved(d, "Range");
            if (rg.is_array() && rg.arr->size() >= 4) {
                for (int i = 0; i < 4; ++i) cs->lab_range[i] = doc.resolve((*rg.arr)[i]).as_num(0.0);
            }
        }
        return cs;
    }

    if (k == "ICCBased" && obj.arr->size() >= 2) {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::ICCBased;
        pdf::PdfObj st = doc.resolve((*obj.arr)[1]);
        if (st.is_stream()) {
            cs->n_comps = static_cast<int>(doc.dict_get_resolved(st, "N").as_int(3));
            if (cs->n_comps != 1 && cs->n_comps != 3 && cs->n_comps != 4) cs->n_comps = 3;
            if (const pdf::PdfObj* alt = st.dict_get("Alternate")) {
                cs->alternate = parse_colorspace(doc, *alt, resources, depth + 1);
            } else {
                if (cs->n_comps == 1) cs->alternate = make_device_gray();
                else if (cs->n_comps == 3) cs->alternate = make_device_rgb();
                else cs->alternate = make_device_cmyk();
            }
            auto dec = doc.decode_stream(*st.stream, false, 16ULL * 1024 * 1024);
            if (dec.ok) try_parse_icc_matrix(dec.data, *cs);
        } else {
            cs->n_comps = 3;
            cs->alternate = make_device_rgb();
        }
        return cs;
    }

    if ((k == "Indexed" || k == "I") && obj.arr->size() >= 4) {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::Indexed;
        cs->n_comps = 1;
        cs->base = parse_colorspace(doc, (*obj.arr)[1], resources, depth + 1);
        cs->hival = std::clamp(static_cast<int>(doc.resolve((*obj.arr)[2]).as_int(255)), 0, 255);
        pdf::PdfObj lut = doc.resolve((*obj.arr)[3]);
        if (lut.is_string()) {
            cs->lookup.assign(lut.sval.begin(), lut.sval.end());
        } else if (lut.is_stream()) {
            auto dec = doc.decode_stream(*lut.stream, false, 1024 * 1024);
            if (dec.ok) cs->lookup = std::move(dec.data);
        }
        return cs;
    }

    if (k == "Separation" && obj.arr->size() >= 4) {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::Separation;
        cs->n_comps = 1;
        pdf::PdfObj nm = doc.resolve((*obj.arr)[1]);
        if (nm.is_name()) cs->sep_name = nm.sval;
        cs->alternate = parse_colorspace(doc, (*obj.arr)[2], resources, depth + 1);
        cs->tint_fn = psfn::parse_function(doc, (*obj.arr)[3]);
        return cs;
    }

    if (k == "DeviceN" && obj.arr->size() >= 4) {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::DeviceN;
        pdf::PdfObj names = doc.resolve((*obj.arr)[1]);
        cs->n_comps = names.is_array() ? std::clamp<int>(static_cast<int>(names.arr->size()), 1, 16) : 1;
        cs->alternate = parse_colorspace(doc, (*obj.arr)[2], resources, depth + 1);
        cs->tint_fn = psfn::parse_function(doc, (*obj.arr)[3]);
        return cs;
    }

    if (k == "Pattern") {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::Pattern;
        if (obj.arr->size() >= 2) {
            cs->underlying = parse_colorspace(doc, (*obj.arr)[1], resources, depth + 1);
            cs->n_comps = cs->underlying->n_comps;
        } else {
            cs->n_comps = 0;
        }
        return cs;
    }

    return make_device_rgb();
}

} // namespace orwink::color
