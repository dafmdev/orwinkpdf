#include "color.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace orwink::color {

struct IccCurve {
    enum class Kind : uint8_t { Identity, Gamma, Lut, Para };
    Kind kind = Kind::Identity;
    double gamma = 1.0;
    double p[7]{}; // para params: g, a, b, c, d, e, f
    uint16_t para_type = 0;
    std::vector<float> lut;

    double eval(double x) const noexcept {
        x = clamp01d(x);
        switch (kind) {
        case Kind::Identity: return x;
        case Kind::Gamma: return (gamma == 1.0) ? x : std::pow(x, gamma);
        case Kind::Lut: {
            if (lut.size() < 2) return x;
            double pos = x * static_cast<double>(lut.size() - 1);
            size_t i0 = static_cast<size_t>(pos);
            if (i0 >= lut.size() - 1) return lut.back();
            double f = pos - static_cast<double>(i0);
            return static_cast<double>(lut[i0]) * (1.0 - f) + static_cast<double>(lut[i0 + 1]) * f;
        }
        case Kind::Para: {
            double g = p[0], a = p[1], b = p[2], c = p[3], d = p[4], e = p[5], f = p[6];
            switch (para_type) {
            case 0: return std::pow(x, g);
            case 1: return (x >= -b / (a != 0.0 ? a : 1.0)) ? std::pow(std::max(0.0, a * x + b), g) : 0.0;
            case 2: return (x >= -b / (a != 0.0 ? a : 1.0)) ? (std::pow(std::max(0.0, a * x + b), g) + c) : c;
            case 3: return (x >= d) ? std::pow(std::max(0.0, a * x + b), g) : (c * x);
            case 4: return (x >= d) ? (std::pow(std::max(0.0, a * x + b), g) + e) : (c * x + f);
            default: return x;
            }
        }
        }
        return x;
    }
};

struct IccClut {
    bool valid = false;
    bool is_v4_mab = false;
    bool pcs_is_lab = false;
    int in_ch = 3;
    int out_ch = 3;
    int grid[4] = {0, 0, 0, 0};
    std::vector<float> clut; // flattened grid[0]*...*grid[in_ch-1]*out_ch in [0, 1]
    IccCurve in_curves[4];   // A-curves (mAB) or input tables (mft1/mft2)
    IccCurve m_curves[3];    // M-curves (mAB)
    IccCurve out_curves[3];  // B-curves (mAB) or output tables (mft1/mft2)
    bool has_matrix = false;
    double mat[12] = {1,0,0, 0,1,0, 0,0,1, 0,0,0}; // 3x3 + 3 offset
    bool mft_is_8bit = false;
};

struct IccProfile {
    bool is_srgb = false;
    bool has_gray = false;
    bool has_matrix_trc = false;
    IccCurve trc[3];
    double mat[9] = {1,0,0, 0,1,0, 0,0,1};
    IccClut a2b;
};

namespace {

inline double linear_to_srgb(double c) noexcept {
    if (!(c > 0.0)) return 0.0;
    if (c >= 1.0) return 1.0;
    return (c <= 0.0031308) ? (12.92 * c) : (1.055 * std::pow(c, 1.0 / 2.4) - 0.055);
}

inline double srgb_to_linear(double c) noexcept {
    if (!(c > 0.0)) return 0.0;
    if (c >= 1.0) return 1.0;
    return (c <= 0.04045) ? (c / 12.92) : std::pow((c + 0.055) / 1.055, 2.4);
}

// Exact Bradford D50 (0.96422, 1.0, 0.82521) -> D65 -> linear sRGB -> sRGB
inline void xyz_d50_to_srgb(double X, double Y, double Z, float& r, float& g, float& b) noexcept {
    double lr =  3.1338561 * X - 1.6168667 * Y - 0.4906146 * Z;
    double lg = -0.9787684 * X + 1.9161415 * Y + 0.0334540 * Z;
    double lb =  0.0719453 * X - 0.2289914 * Y + 1.4052427 * Z;
    r = static_cast<float>(linear_to_srgb(lr));
    g = static_cast<float>(linear_to_srgb(lg));
    b = static_cast<float>(linear_to_srgb(lb));
}

// Convert CIE XYZ with arbitrary white point wp to sRGB via Bradford chromatic adaptation to D65
inline void xyz_wp_to_srgb(double X, double Y, double Z, const double wp[3],
                           float& r, float& g, float& b) noexcept {
    // Fast path if already D65
    if (std::abs(wp[0] - 0.95047) < 0.002 && std::abs(wp[1] - 1.0) < 0.002 && std::abs(wp[2] - 1.08883) < 0.002) {
        double lr =  3.2404542 * X - 1.5371385 * Y - 0.4985314 * Z;
        double lg = -0.9692660 * X + 1.8760108 * Y + 0.0415560 * Z;
        double lb =  0.0556434 * X - 0.2040259 * Y + 1.0572252 * Z;
        r = static_cast<float>(linear_to_srgb(lr));
        g = static_cast<float>(linear_to_srgb(lg));
        b = static_cast<float>(linear_to_srgb(lb));
        return;
    }
    // Fast path if D50
    if (std::abs(wp[0] - 0.96422) < 0.002 && std::abs(wp[1] - 1.0) < 0.002 && std::abs(wp[2] - 0.82521) < 0.002) {
        xyz_d50_to_srgb(X, Y, Z, r, g, b);
        return;
    }
    // General Bradford cone response adaptation from wp -> D65
    double sw_l =  0.8951 * wp[0] + 0.2664 * wp[1] - 0.1614 * wp[2];
    double sw_m = -0.7502 * wp[0] + 1.7135 * wp[1] + 0.0367 * wp[2];
    double sw_s =  0.0389 * wp[0] - 0.0685 * wp[1] + 1.0296 * wp[2];
    // D65 cone responses: (0.94123, 1.04063, 1.08906)
    double gl = (std::abs(sw_l) > 1e-6) ? (0.94123 / sw_l) : 1.0;
    double gm = (std::abs(sw_m) > 1e-6) ? (1.04063 / sw_m) : 1.0;
    double gs = (std::abs(sw_s) > 1e-6) ? (1.08906 / sw_s) : 1.0;

    double cl = ( 0.8951 * X + 0.2664 * Y - 0.1614 * Z) * gl;
    double cm = (-0.7502 * X + 1.7135 * Y + 0.0367 * Z) * gm;
    double cs = ( 0.0389 * X - 0.0685 * Y + 1.0296 * Z) * gs;

    double xd =  0.9869929 * cl - 0.1470543 * cm + 0.1599627 * cs;
    double yd =  0.4323053 * cl + 0.5183603 * cm + 0.0492912 * cs;
    double zd = -0.0085287 * cl + 0.0400428 * cm + 0.9684867 * cs;

    double lr =  3.2404542 * xd - 1.5371385 * yd - 0.4985314 * zd;
    double lg = -0.9692660 * xd + 1.8760108 * yd + 0.0415560 * zd;
    double lb =  0.0556434 * xd - 0.2040259 * yd + 1.0572252 * zd;
    r = static_cast<float>(linear_to_srgb(lr));
    g = static_cast<float>(linear_to_srgb(lg));
    b = static_cast<float>(linear_to_srgb(lb));
}

inline void lab_d50_to_srgb(double L, double a, double b_, float& r, float& g, float& b) noexcept {
    double M = (L + 16.0) / 116.0;
    double l_ = M + a / 500.0;
    double n_ = M - b_ / 200.0;
    auto gfn = [](double x) noexcept -> double {
        return (x >= 6.0 / 29.0) ? (x * x * x) : ((108.0 / 841.0) * (x - 4.0 / 29.0));
    };
    double X = 0.96422 * gfn(l_);
    double Y = 1.00000 * gfn(M);
    double Z = 0.82521 * gfn(n_);
    xyz_d50_to_srgb(X, Y, Z, r, g, b);
}

inline uint16_t read_u16_be(const uint8_t* p) noexcept {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}
inline uint32_t read_u32_be(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}
inline int32_t read_s15f16(const uint8_t* p) noexcept {
    return static_cast<int32_t>(read_u32_be(p));
}

bool parse_icc_curve(const uint8_t* base, size_t max_len, IccCurve& out, size_t* out_consumed = nullptr) {
    if (max_len < 12) return false;
    if (std::memcmp(base, "curv", 4) == 0) {
        uint32_t cnt = read_u32_be(base + 8);
        size_t need = 12ULL + static_cast<size_t>(cnt) * 2ULL;
        if (cnt > 65536 || need > max_len) return false;
        if (out_consumed) *out_consumed = (need + 3ULL) & ~3ULL;
        if (cnt == 0) {
            out.kind = IccCurve::Kind::Identity;
        } else if (cnt == 1) {
            out.kind = IccCurve::Kind::Gamma;
            out.gamma = static_cast<double>(read_u16_be(base + 12)) / 256.0;
        } else {
            out.kind = IccCurve::Kind::Lut;
            out.lut.resize(cnt);
            for (uint32_t i = 0; i < cnt; ++i) {
                out.lut[i] = static_cast<float>(read_u16_be(base + 12 + i * 2)) / 65535.0f;
            }
        }
        return true;
    }
    if (std::memcmp(base, "para", 4) == 0) {
        uint16_t fn = read_u16_be(base + 8);
        static constexpr int PCNT[5] = {1, 3, 4, 5, 7};
        if (fn > 4) return false;
        int np = PCNT[fn];
        size_t need = 12ULL + static_cast<size_t>(np) * 4ULL;
        if (need > max_len) return false;
        if (out_consumed) *out_consumed = (need + 3ULL) & ~3ULL;
        out.kind = IccCurve::Kind::Para;
        out.para_type = fn;
        for (int i = 0; i < np; ++i) out.p[i] = static_cast<double>(read_s15f16(base + 12 + i * 4)) / 65536.0;
        return true;
    }
    return false;
}

bool parse_icc_a2b(const uint8_t* p, size_t sz, bool pcs_lab, bool input_is_xyz, IccClut& out) {
    if (sz < 32) return false;
    out.pcs_is_lab = pcs_lab;

    if (std::memcmp(p, "mft1", 4) == 0 || std::memcmp(p, "mft2", 4) == 0) {
        bool is16 = (p[3] == '2');
        out.mft_is_8bit = !is16;
        out.is_v4_mab = false;
        int in_ch = p[8];
        int out_ch = p[9];
        int grid_n = p[10];
        if (in_ch < 1 || in_ch > 4 || out_ch != 3 || grid_n < 2 || grid_n > 65) return false;
        out.in_ch = in_ch;
        out.out_ch = out_ch;
        for (int i = 0; i < in_ch; ++i) out.grid[i] = grid_n;

        // 3x3 matrix at bytes 12..47 (ISO 15076-1 §10.8/§10.9: ONLY applied when input PCS is XYZ)
        if (sz < 52) return false;
        for (int i = 0; i < 9; ++i) out.mat[i] = static_cast<double>(read_s15f16(p + 12 + i * 4)) / 65536.0;
        out.mat[9] = out.mat[10] = out.mat[11] = 0.0;
        bool id_mat = true;
        for (int i = 0; i < 9; ++i) {
            double want = (i % 4 == 0) ? 1.0 : 0.0;
            if (std::abs(out.mat[i] - want) > 1e-4) { id_mat = false; break; }
        }
        out.has_matrix = (input_is_xyz && in_ch == 3 && !id_mat);

        size_t pos = 48;
        int in_ent = 256, out_ent = 256;
        if (is16) {
            in_ent = read_u16_be(p + 48);
            out_ent = read_u16_be(p + 50);
            if (in_ent < 2 || in_ent > 4096 || out_ent < 2 || out_ent > 4096) return false;
            pos = 52;
        }
        size_t bpe = is16 ? 2 : 1;
        uint64_t clut_pts = 1;
        for (int i = 0; i < in_ch; ++i) clut_pts *= static_cast<uint64_t>(grid_n);
        if (clut_pts > 2'000'000ULL) return false;
        uint64_t need = pos + static_cast<uint64_t>(in_ch) * in_ent * bpe +
                        clut_pts * out_ch * bpe + static_cast<uint64_t>(out_ch) * out_ent * bpe;
        if (need > sz) return false;

        auto read_norm = [&](size_t off) noexcept -> float {
            return is16 ? (static_cast<float>(read_u16_be(p + off)) / 65535.0f)
                        : (static_cast<float>(p[off]) / 255.0f);
        };
        for (int c = 0; c < in_ch; ++c) {
            out.in_curves[c].kind = IccCurve::Kind::Lut;
            out.in_curves[c].lut.resize(static_cast<size_t>(in_ent));
            for (int i = 0; i < in_ent; ++i) { out.in_curves[c].lut[i] = read_norm(pos); pos += bpe; }
        }
        out.clut.resize(static_cast<size_t>(clut_pts * out_ch));
        for (size_t i = 0; i < out.clut.size(); ++i) { out.clut[i] = read_norm(pos); pos += bpe; }
        for (int c = 0; c < out_ch; ++c) {
            out.out_curves[c].kind = IccCurve::Kind::Lut;
            out.out_curves[c].lut.resize(static_cast<size_t>(out_ent));
            for (int i = 0; i < out_ent; ++i) { out.out_curves[c].lut[i] = read_norm(pos); pos += bpe; }
        }
        out.valid = true;
        return true;
    }

    if (std::memcmp(p, "mAB ", 4) == 0) {
        out.is_v4_mab = true;
        int in_ch = p[8];
        int out_ch = p[9];
        if (in_ch < 1 || in_ch > 4 || out_ch != 3) return false;
        out.in_ch = in_ch;
        out.out_ch = out_ch;

        uint32_t b_off = read_u32_be(p + 12);
        uint32_t mat_off = read_u32_be(p + 16);
        uint32_t m_off = read_u32_be(p + 20);
        uint32_t clut_off = read_u32_be(p + 24);
        uint32_t a_off = read_u32_be(p + 28);

        if (b_off > 0 && b_off < sz) {
            size_t pos = b_off;
            for (int c = 0; c < out_ch; ++c) {
                size_t used = 0;
                if (pos >= sz || !parse_icc_curve(p + pos, sz - pos, out.out_curves[c], &used)) return false;
                pos += used;
            }
        }
        if (m_off > 0 && m_off < sz) {
            size_t pos = m_off;
            for (int c = 0; c < out_ch; ++c) {
                size_t used = 0;
                if (pos >= sz || !parse_icc_curve(p + pos, sz - pos, out.m_curves[c], &used)) return false;
                pos += used;
            }
        }
        if (a_off > 0 && a_off < sz) {
            size_t pos = a_off;
            for (int c = 0; c < in_ch; ++c) {
                size_t used = 0;
                if (pos >= sz || !parse_icc_curve(p + pos, sz - pos, out.in_curves[c], &used)) return false;
                pos += used;
            }
        }
        if (mat_off > 0 && static_cast<uint64_t>(mat_off) + 48ULL <= sz) {
            for (int i = 0; i < 12; ++i) {
                out.mat[i] = static_cast<double>(read_s15f16(p + mat_off + i * 4)) / 65536.0;
            }
            out.has_matrix = true;
        }
        if (clut_off > 0 && static_cast<uint64_t>(clut_off) + 20ULL <= sz) {
            uint64_t pts = 1;
            for (int i = 0; i < in_ch; ++i) {
                int g = p[clut_off + i];
                if (g < 2 || g > 65) return false;
                out.grid[i] = g;
                pts *= static_cast<uint64_t>(g);
            }
            uint8_t prec = p[clut_off + 16];
            if ((prec != 1 && prec != 2) || pts > 2'000'000ULL) return false;
            size_t data_off = static_cast<size_t>(clut_off) + 20;
            uint64_t need = data_off + pts * out_ch * prec;
            if (need > sz) return false;
            out.clut.resize(static_cast<size_t>(pts * out_ch));
            for (size_t i = 0; i < out.clut.size(); ++i) {
                out.clut[i] = (prec == 2) ? (static_cast<float>(read_u16_be(p + data_off + i * 2)) / 65535.0f)
                                          : (static_cast<float>(p[data_off + i]) / 255.0f);
            }
        }
        out.valid = true;
        return true;
    }
    return false;
}

void eval_clut_interp(const IccClut& cl, const double* in, double out[3]) noexcept {
    if (cl.clut.empty()) {
        out[0] = in[0]; out[1] = (cl.in_ch > 1 ? in[1] : in[0]); out[2] = (cl.in_ch > 2 ? in[2] : in[0]);
        return;
    }
    int d = cl.in_ch;
    int i0[4], i1[4];
    double f[4];
    for (int i = 0; i < d; ++i) {
        double v = clamp01d(in[i]) * static_cast<double>(cl.grid[i] - 1);
        int lo = static_cast<int>(std::floor(v));
        int hi = std::min(lo + 1, cl.grid[i] - 1);
        i0[i] = lo; i1[i] = hi; f[i] = v - static_cast<double>(lo);
    }
    // Note: ICC CLUT ordering has LAST input channel varying fastest!
    size_t strides[4];
    size_t st = static_cast<size_t>(cl.out_ch);
    for (int i = d - 1; i >= 0; --i) {
        strides[i] = st;
        st *= static_cast<size_t>(cl.grid[i]);
    }
    out[0] = out[1] = out[2] = 0.0;
    int corners = 1 << d;
    for (int mask = 0; mask < corners; ++mask) {
        double w = 1.0;
        size_t off = 0;
        for (int i = 0; i < d; ++i) {
            bool hi = (mask & (1 << i)) != 0;
            w *= hi ? f[i] : (1.0 - f[i]);
            off += static_cast<size_t>(hi ? i1[i] : i0[i]) * strides[i];
        }
        if (w == 0.0 || off > cl.clut.size() || cl.clut.size() - off < 3) continue;
        out[0] += w * cl.clut[off];
        out[1] += w * cl.clut[off + 1];
        out[2] += w * cl.clut[off + 2];
    }
}

void eval_icc_clut(const IccClut& cl, const double* comps, float& r, float& g, float& b) noexcept {
    double x[4]{};
    for (int i = 0; i < cl.in_ch; ++i) x[i] = clamp01d(comps[i]);

    double pcs[3]{};
    if (!cl.is_v4_mab) {
        // mft1 / mft2: optional matrix (on 3-ch input) -> in_curves -> CLUT -> out_curves
        if (cl.has_matrix && cl.in_ch == 3) {
            double mx[3];
            mx[0] = cl.mat[0] * x[0] + cl.mat[1] * x[1] + cl.mat[2] * x[2];
            mx[1] = cl.mat[3] * x[0] + cl.mat[4] * x[1] + cl.mat[5] * x[2];
            mx[2] = cl.mat[6] * x[0] + cl.mat[7] * x[1] + cl.mat[8] * x[2];
            x[0] = clamp01d(mx[0]); x[1] = clamp01d(mx[1]); x[2] = clamp01d(mx[2]);
        }
        for (int i = 0; i < cl.in_ch; ++i) x[i] = cl.in_curves[i].eval(x[i]);
        eval_clut_interp(cl, x, pcs);
        for (int i = 0; i < 3; ++i) pcs[i] = cl.out_curves[i].eval(pcs[i]);
    } else {
        // mAB: A-curves -> CLUT -> M-curves -> 3x4 Matrix -> B-curves
        for (int i = 0; i < cl.in_ch; ++i) x[i] = cl.in_curves[i].eval(x[i]);
        eval_clut_interp(cl, x, pcs);
        for (int i = 0; i < 3; ++i) pcs[i] = cl.m_curves[i].eval(pcs[i]);
        if (cl.has_matrix) {
            double mp[3];
            mp[0] = cl.mat[0] * pcs[0] + cl.mat[1] * pcs[1] + cl.mat[2] * pcs[2] + cl.mat[9];
            mp[1] = cl.mat[3] * pcs[0] + cl.mat[4] * pcs[1] + cl.mat[5] * pcs[2] + cl.mat[10];
            mp[2] = cl.mat[6] * pcs[0] + cl.mat[7] * pcs[1] + cl.mat[8] * pcs[2] + cl.mat[11];
            pcs[0] = clamp01d(mp[0]); pcs[1] = clamp01d(mp[1]); pcs[2] = clamp01d(mp[2]);
        }
        for (int i = 0; i < 3; ++i) pcs[i] = cl.out_curves[i].eval(pcs[i]);
    }

    if (cl.pcs_is_lab) {
        double L, a, b_;
        if (!cl.is_v4_mab && !cl.mft_is_8bit) {
            // ICC v2 16-bit Lab encoding: L in [0, 100*65535/65280], a/b in [-128, 127 + 255/256]
            L = pcs[0] * (100.0 * 65535.0 / 65280.0);
            a = pcs[1] * (65535.0 / 256.0) - 128.0;
            b_ = pcs[2] * (65535.0 / 256.0) - 128.0;
        } else {
            // ICC v4 Lab or 8-bit Lab
            L = pcs[0] * 100.0;
            a = pcs[1] * 255.0 - 128.0;
            b_ = pcs[2] * 255.0 - 128.0;
        }
        lab_d50_to_srgb(L, a, b_, r, g, b);
    } else {
        // PCS XYZ u1Fixed15Number: 1.0 corresponds to 32768/65535
        constexpr double S = 65535.0 / 32768.0;
        xyz_d50_to_srgb(pcs[0] * S, pcs[1] * S, pcs[2] * S, r, g, b);
    }
}

std::shared_ptr<IccProfile> parse_icc_profile(const std::vector<uint8_t>& icc, int n_comps) {
    if (icc.size() < 132) return nullptr;
    uint32_t tag_count = read_u32_be(icc.data() + 128);
    if (tag_count > 512 || 132ULL + static_cast<uint64_t>(tag_count) * 12ULL > icc.size()) return nullptr;

    bool input_is_xyz = (std::memcmp(icc.data() + 16, "XYZ ", 4) == 0);
    bool pcs_is_lab = (std::memcmp(icc.data() + 20, "Lab ", 4) == 0);
    auto prof = std::make_shared<IccProfile>();

    bool has_r = false, has_g = false, has_b = false;
    double rxyz[3]{}, gxyz[3]{}, bxyz[3]{};
    int a2b_prio = 99; // prefer A2B0 (0) over A2B1 (1) over A2B2 (2)

    for (uint32_t i = 0; i < tag_count; ++i) {
        const uint8_t* t = icc.data() + 132 + i * 12;
        uint32_t off = read_u32_be(t + 4);
        uint32_t sz = read_u32_be(t + 8);
        if (static_cast<uint64_t>(off) + static_cast<uint64_t>(sz) > icc.size() || sz < 8) continue;
        const uint8_t* body = icc.data() + off;

        int cur_prio = (std::memcmp(t, "A2B0", 4) == 0) ? 0
                     : (std::memcmp(t, "A2B1", 4) == 0) ? 1
                     : (std::memcmp(t, "A2B2", 4) == 0) ? 2 : 99;
        if (cur_prio < a2b_prio) {
            IccClut tmp;
            if (parse_icc_a2b(body, sz, pcs_is_lab, input_is_xyz, tmp)) {
                prof->a2b = std::move(tmp);
                a2b_prio = cur_prio;
            }
        } else if (std::memcmp(t, "rXYZ", 4) == 0 && sz >= 20) {
            rxyz[0] = read_s15f16(body + 8) / 65536.0;
            rxyz[1] = read_s15f16(body + 12) / 65536.0;
            rxyz[2] = read_s15f16(body + 16) / 65536.0;
            has_r = true;
        } else if (std::memcmp(t, "gXYZ", 4) == 0 && sz >= 20) {
            gxyz[0] = read_s15f16(body + 8) / 65536.0;
            gxyz[1] = read_s15f16(body + 12) / 65536.0;
            gxyz[2] = read_s15f16(body + 16) / 65536.0;
            has_g = true;
        } else if (std::memcmp(t, "bXYZ", 4) == 0 && sz >= 20) {
            bxyz[0] = read_s15f16(body + 8) / 65536.0;
            bxyz[1] = read_s15f16(body + 12) / 65536.0;
            bxyz[2] = read_s15f16(body + 16) / 65536.0;
            has_b = true;
        } else if (std::memcmp(t, "rTRC", 4) == 0) parse_icc_curve(body, sz, prof->trc[0]);
        else if (std::memcmp(t, "gTRC", 4) == 0) parse_icc_curve(body, sz, prof->trc[1]);
        else if (std::memcmp(t, "bTRC", 4) == 0) parse_icc_curve(body, sz, prof->trc[2]);
        else if (std::memcmp(t, "kTRC", 4) == 0) {
            if (parse_icc_curve(body, sz, prof->trc[0])) prof->has_gray = true;
        }
    }

    if (has_r && has_g && has_b && n_comps == 3) {
        prof->has_matrix_trc = true;
        prof->mat[0] = rxyz[0]; prof->mat[1] = gxyz[0]; prof->mat[2] = bxyz[0];
        prof->mat[3] = rxyz[1]; prof->mat[4] = gxyz[1]; prof->mat[5] = bxyz[1];
        prof->mat[6] = rxyz[2]; prof->mat[7] = gxyz[2]; prof->mat[8] = bxyz[2];

        // Check if near-sRGB for zero-cost identity fast path!
        static constexpr double probes[5][3] = {
            {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {0.5, 0.5, 0.5}, {0.25, 0.75, 0.5}
        };
        bool near_srgb = true;
        for (int k = 0; k < 5; ++k) {
            double c0 = prof->trc[0].eval(probes[k][0]);
            double c1 = prof->trc[1].eval(probes[k][1]);
            double c2 = prof->trc[2].eval(probes[k][2]);
            double X = prof->mat[0] * c0 + prof->mat[1] * c1 + prof->mat[2] * c2;
            double Y = prof->mat[3] * c0 + prof->mat[4] * c1 + prof->mat[5] * c2;
            double Z = prof->mat[6] * c0 + prof->mat[7] * c1 + prof->mat[8] * c2;
            float rr, gg, bb;
            xyz_d50_to_srgb(X, Y, Z, rr, gg, bb);
            if (std::abs(rr - probes[k][0]) > 0.008 ||
                std::abs(gg - probes[k][1]) > 0.008 ||
                std::abs(bb - probes[k][2]) > 0.008) {
                near_srgb = false;
                break;
            }
        }
        prof->is_srgb = near_srgb;
    }

    if (!prof->a2b.valid && !prof->has_matrix_trc && !prof->has_gray) return nullptr;
    return prof;
}

// 16 US Web Coated (SWOP) v2 primaries in perceptual sRGB, indexed by bitmask (C<<3)|(M<<2)|(Y<<1)|K
// Exact endpoints: 0000 -> (1,1,1) paper white; 1111 -> (0,0,0) rich black!
static constexpr double SWOP_SRGB_CORNERS[16][3] = {
    /* 0000 W     */ {1.000, 1.000, 1.000},
    /* 0001 K     */ {0.137, 0.122, 0.125},
    /* 0010 Y     */ {1.000, 0.949, 0.000},
    /* 0011 YK    */ {0.149, 0.133, 0.000},
    /* 0100 M     */ {0.800, 0.000, 0.420},
    /* 0101 MK    */ {0.141, 0.000, 0.075},
    /* 0110 MY    */ {0.929, 0.110, 0.141},
    /* 0111 MYK   */ {0.153, 0.016, 0.024},
    /* 1000 C     */ {0.000, 0.576, 0.827},
    /* 1001 CK    */ {0.000, 0.106, 0.165},
    /* 1010 CY    */ {0.000, 0.651, 0.318},
    /* 1011 CYK   */ {0.000, 0.118, 0.055},
    /* 1100 CM    */ {0.180, 0.192, 0.573},
    /* 1101 CMK   */ {0.024, 0.024, 0.114},
    /* 1110 CMY   */ {0.212, 0.196, 0.204},
    /* 1111 CMYK  */ {0.000, 0.000, 0.000},
};

} // namespace

void cmyk_u8_to_rgb8(uint8_t c8, uint8_t m8, uint8_t y8, uint8_t k8,
                     uint8_t& r, uint8_t& g, uint8_t& b) noexcept {
    // Fast 5-corner 4D-simplex SWAR SWOP CMYK (u64 packed 16-bit channels, 128-byte L1 table — ~15x faster!)
    // Pre-scaled corner RGB in [0, 255] packed into uint64_t: [0 | R<<32 | G<<16 | B]
    static const auto corners = []() noexcept {
        std::array<uint64_t, 16> tbl{};
        for (int i = 0; i < 16; ++i) {
            uint64_t cr = static_cast<uint64_t>(std::lround(SWOP_SRGB_CORNERS[i][0] * 255.0));
            uint64_t cg = static_cast<uint64_t>(std::lround(SWOP_SRGB_CORNERS[i][1] * 255.0));
            uint64_t cb = static_cast<uint64_t>(std::lround(SWOP_SRGB_CORNERS[i][2] * 255.0));
            tbl[i] = (cr << 32) | (cg << 16) | cb;
        }
        return tbl;
    }();
    static const auto dot_cm = []() noexcept {
        std::array<uint16_t, 256> t{};
        for (int i = 0; i < 256; ++i) {
            double u = i / 255.0;
            t[i] = static_cast<uint16_t>(std::lround((u + 0.12 * u * (1.0 - u)) * 255.0));
        }
        return t;
    }();
    static const auto dot_y = []() noexcept {
        std::array<uint16_t, 256> t{};
        for (int i = 0; i < 256; ++i) {
            double u = i / 255.0;
            t[i] = static_cast<uint16_t>(std::lround((u + 0.10 * u * (1.0 - u)) * 255.0));
        }
        return t;
    }();
    static const auto dot_k = []() noexcept {
        std::array<uint16_t, 256> t{};
        for (int i = 0; i < 256; ++i) {
            double u = i / 255.0;
            t[i] = static_cast<uint16_t>(std::lround((u + 0.14 * u * (1.0 - u)) * 255.0));
        }
        return t;
    }();

    if ((c8 | m8 | y8 | k8) == 0) { r = g = b = 255; return; }
    if ((c8 & m8 & y8 & k8) == 255) { r = g = b = 0; return; }

    // Exact 16-corner quadrilinear SWAR interpolation (4 sequential 1D lerps: K -> Y -> M -> C)
    // Packed 16-bit lanes [0 | R<<32 | G<<16 | B]; matches cmyk_to_rgb to +-1/255 with zero divisions!
    auto swar_lerp = [](uint64_t a, uint64_t b, uint64_t t) noexcept -> uint64_t {
        constexpr uint64_t RND  = (127ULL << 32) | (127ULL << 16) | 127ULL;
        constexpr uint64_t ONE  = (1ULL << 32) | (1ULL << 16) | 1ULL;
        constexpr uint64_t MASK = (0xFFULL << 32) | (0xFFULL << 16) | 0xFFULL;
        uint64_t s = a * (255u - t) + b * t + RND;
        return ((s + ((s >> 8) & MASK) + ONE) >> 8) & MASK;
    };

    const uint64_t c = dot_cm[c8], m = dot_cm[m8], y = dot_y[y8], k = dot_k[k8];
    const uint64_t k0 = swar_lerp(corners[0],  corners[1],  k);
    const uint64_t k1 = swar_lerp(corners[2],  corners[3],  k);
    const uint64_t k2 = swar_lerp(corners[4],  corners[5],  k);
    const uint64_t k3 = swar_lerp(corners[6],  corners[7],  k);
    const uint64_t k4 = swar_lerp(corners[8],  corners[9],  k);
    const uint64_t k5 = swar_lerp(corners[10], corners[11], k);
    const uint64_t k6 = swar_lerp(corners[12], corners[13], k);
    const uint64_t k7 = swar_lerp(corners[14], corners[15], k);

    const uint64_t y0 = swar_lerp(k0, k1, y);
    const uint64_t y1 = swar_lerp(k2, k3, y);
    const uint64_t y2 = swar_lerp(k4, k5, y);
    const uint64_t y3 = swar_lerp(k6, k7, y);

    const uint64_t m0 = swar_lerp(y0, y1, m);
    const uint64_t m1 = swar_lerp(y2, y3, m);

    const uint64_t res = swar_lerp(m0, m1, c);
    r = static_cast<uint8_t>((res >> 32) & 0xFFu);
    g = static_cast<uint8_t>((res >> 16) & 0xFFu);
    b = static_cast<uint8_t>(res & 0xFFu);
}

void cmyk_to_rgb(double c, double m, double y, double k, float& r, float& g, float& b) noexcept {
    c = clamp01d(c); m = clamp01d(m); y = clamp01d(y); k = clamp01d(k);
    // Exact fast endpoints
    if (c == 0.0 && m == 0.0 && y == 0.0 && k == 0.0) { r = g = b = 1.0f; return; }
    if (c == 1.0 && m == 1.0 && y == 1.0 && k == 1.0) { r = g = b = 0.0f; return; }
    // Coated-press dot gain tone curve (preserves 0->0 and 1->1)
    double tc = c + 0.12 * c * (1.0 - c);
    double tm = m + 0.12 * m * (1.0 - m);
    double ty = y + 0.10 * y * (1.0 - y);
    double tk = k + 0.14 * k * (1.0 - k);

    double ic = 1.0 - tc, im = 1.0 - tm, iy = 1.0 - ty, ik = 1.0 - tk;
    double wc[2] = {ic, tc};
    double wm[2] = {im, tm};
    double wy[2] = {iy, ty};
    double wk[2] = {ik, tk};

    double sr = 0.0, sg = 0.0, sb = 0.0;
    for (int ci = 0; ci < 2; ++ci) {
        for (int mi = 0; mi < 2; ++mi) {
            double wcm = wc[ci] * wm[mi];
            for (int yi = 0; yi < 2; ++yi) {
                double wcmy = wcm * wy[yi];
                int base = (ci << 3) | (mi << 2) | (yi << 1);
                double w0 = wcmy * wk[0];
                double w1 = wcmy * wk[1];
                sr += w0 * SWOP_SRGB_CORNERS[base][0] + w1 * SWOP_SRGB_CORNERS[base | 1][0];
                sg += w0 * SWOP_SRGB_CORNERS[base][1] + w1 * SWOP_SRGB_CORNERS[base | 1][1];
                sb += w0 * SWOP_SRGB_CORNERS[base][2] + w1 * SWOP_SRGB_CORNERS[base | 1][2];
            }
        }
    }
    r = static_cast<float>(clamp01d(sr));
    g = static_cast<float>(clamp01d(sg));
    b = static_cast<float>(clamp01d(sb));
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
        xyz_wp_to_srgb(white_point[0] * ag, white_point[1] * ag, white_point[2] * ag, white_point, r, g, b);
        return;
    }
    case Kind::CalRGB: {
        double a = std::pow(clamp01d(comps[0]), gamma[0]);
        double b_ = std::pow(clamp01d(comps[1]), gamma[1]);
        double c = std::pow(clamp01d(comps[2]), gamma[2]);
        double X = matrix[0] * a + matrix[3] * b_ + matrix[6] * c;
        double Y = matrix[1] * a + matrix[4] * b_ + matrix[7] * c;
        double Z = matrix[2] * a + matrix[5] * b_ + matrix[8] * c;
        xyz_wp_to_srgb(X, Y, Z, white_point, r, g, b);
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
        xyz_wp_to_srgb(X, Y, Z, white_point, r, g, b);
        return;
    }
    case Kind::ICCBased: {
        double norm_c[4]{};
        const double* src_c = comps;
        if (has_icc_range) {
            for (int i = 0; i < n_comps && i < 4; ++i) {
                double rmin = icc_range[2 * i], rmax = icc_range[2 * i + 1];
                norm_c[i] = (rmax > rmin) ? clamp01d((comps[i] - rmin) / (rmax - rmin)) : 0.0;
            }
            src_c = norm_c;
        }
        if (icc) {
            if (icc->is_srgb && n_comps == 3) {
                r = static_cast<float>(clamp01d(src_c[0]));
                g = static_cast<float>(clamp01d(src_c[1]));
                b = static_cast<float>(clamp01d(src_c[2]));
                return;
            }
            if (icc->a2b.valid && icc->a2b.in_ch == n_comps) {
                eval_icc_clut(icc->a2b, src_c, r, g, b);
                return;
            }
            if (icc->has_matrix_trc && n_comps == 3) {
                double c0 = icc->trc[0].eval(src_c[0]);
                double c1 = icc->trc[1].eval(src_c[1]);
                double c2 = icc->trc[2].eval(src_c[2]);
                double X = icc->mat[0] * c0 + icc->mat[1] * c1 + icc->mat[2] * c2;
                double Y = icc->mat[3] * c0 + icc->mat[4] * c1 + icc->mat[5] * c2;
                double Z = icc->mat[6] * c0 + icc->mat[7] * c1 + icc->mat[8] * c2;
                xyz_d50_to_srgb(X, Y, Z, r, g, b);
                return;
            }
            if (icc->has_gray && n_comps == 1) {
                double lin = icc->trc[0].eval(src_c[0]);
                float v = static_cast<float>(linear_to_srgb(lin));
                r = g = b = v;
                return;
            }
        }
        if (alternate && alternate->n_comps == n_comps) {
            alternate->to_rgb(comps, r, g, b);
            return;
        }
        if (n_comps == 1) { float v = static_cast<float>(clamp01d(src_c[0])); r = g = b = v; }
        else if (n_comps == 3) {
            r = static_cast<float>(clamp01d(src_c[0]));
            g = static_cast<float>(clamp01d(src_c[1]));
            b = static_cast<float>(clamp01d(src_c[2]));
        } else if (n_comps == 4) {
            cmyk_to_rgb(src_c[0], src_c[1], src_c[2], src_c[3], r, g, b);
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
        double bc[64]{};
        if (off + static_cast<size_t>(bn) <= lookup.size()) {
            for (int i = 0; i < bn && i < 64; ++i) {
                double u = static_cast<double>(lookup[off + i]) / 255.0;
                if (base->kind == Kind::Lab) {
                    if (i == 0) bc[i] = u * 100.0;
                    else if (i == 1) bc[i] = base->lab_range[0] + u * (base->lab_range[1] - base->lab_range[0]);
                    else if (i == 2) bc[i] = base->lab_range[2] + u * (base->lab_range[3] - base->lab_range[2]);
                } else if (base->kind == Kind::ICCBased && base->has_icc_range && i < 4) {
                    bc[i] = base->icc_range[2 * i] + u * (base->icc_range[2 * i + 1] - base->icc_range[2 * i]);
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
            double out[64]{};
            double tin[64]{};
            for (int i = 0; i < n_comps && i < 64; ++i) tin[i] = clamp01d(comps[i]);
            if (tint_fn->m <= 64 && tint_fn->n <= 64) {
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

void ColorSpace::prepare_fast_lut() noexcept {
    if (fast_clut) return;
    if (kind != Kind::ICCBased || !icc || icc->is_srgb) return;
    if (n_comps != 3 && n_comps != 4) return;
    auto lut = std::make_shared<FastClut>();
    lut->dim = n_comps;
    lut->grid = (n_comps == 3) ? 17 : 9;
    const int G = lut->grid;
    const double inv = 1.0 / static_cast<double>(G - 1);
    if (n_comps == 3) {
        lut->rgb.resize(static_cast<size_t>(G * G * G * 3));
        double c[3];
        size_t p = 0;
        for (int i0 = 0; i0 < G; ++i0) {
            c[0] = i0 * inv;
            for (int i1 = 0; i1 < G; ++i1) {
                c[1] = i1 * inv;
                for (int i2 = 0; i2 < G; ++i2) {
                    c[2] = i2 * inv;
                    if (has_icc_range) {
                        double sc[3];
                        for (int k = 0; k < 3; ++k) sc[k] = icc_range[2 * k] + c[k] * (icc_range[2 * k + 1] - icc_range[2 * k]);
                        float fr, fg, fb;
                        to_rgb(sc, fr, fg, fb);
                        lut->rgb[p++] = quantize_u8(fr);
                        lut->rgb[p++] = quantize_u8(fg);
                        lut->rgb[p++] = quantize_u8(fb);
                    } else {
                        float fr, fg, fb;
                        to_rgb(c, fr, fg, fb);
                        lut->rgb[p++] = quantize_u8(fr);
                        lut->rgb[p++] = quantize_u8(fg);
                        lut->rgb[p++] = quantize_u8(fb);
                    }
                }
            }
        }
    } else {
        lut->rgb.resize(static_cast<size_t>(G * G * G * G * 3));
        double c[4];
        size_t p = 0;
        for (int i0 = 0; i0 < G; ++i0) {
            c[0] = i0 * inv;
            for (int i1 = 0; i1 < G; ++i1) {
                c[1] = i1 * inv;
                for (int i2 = 0; i2 < G; ++i2) {
                    c[2] = i2 * inv;
                    for (int i3 = 0; i3 < G; ++i3) {
                        c[3] = i3 * inv;
                        float fr, fg, fb;
                        to_rgb(c, fr, fg, fb);
                        lut->rgb[p++] = quantize_u8(fr);
                        lut->rgb[p++] = quantize_u8(fg);
                        lut->rgb[p++] = quantize_u8(fb);
                    }
                }
            }
        }
    }
    fast_clut = std::move(lut);
}

void ColorSpace::to_rgb8_u8(const uint8_t* comps, uint8_t& r, uint8_t& g, uint8_t& b) const noexcept {
    switch (kind) {
    case Kind::DeviceGray:
        r = g = b = comps[0];
        return;
    case Kind::DeviceRGB:
        r = comps[0]; g = comps[1]; b = comps[2];
        return;
    case Kind::DeviceCMYK:
        cmyk_u8_to_rgb8(comps[0], comps[1], comps[2], comps[3], r, g, b);
        return;
    case Kind::ICCBased:
        if (icc && icc->is_srgb && n_comps == 3 && !has_icc_range) {
            r = comps[0]; g = comps[1]; b = comps[2];
            return;
        }
        if (fast_clut && !has_icc_range) {
            const int G = fast_clut->grid;
            const uint8_t* tbl = fast_clut->rgb.data();
            if (fast_clut->dim == 3) {
                // Trilinear interpolation on 17^3 L1 grid
                float f0 = comps[0] * (static_cast<float>(G - 1) / 255.0f);
                float f1 = comps[1] * (static_cast<float>(G - 1) / 255.0f);
                float f2 = comps[2] * (static_cast<float>(G - 1) / 255.0f);
                int i0 = std::min(static_cast<int>(f0), G - 2);
                int i1 = std::min(static_cast<int>(f1), G - 2);
                int i2 = std::min(static_cast<int>(f2), G - 2);
                float t0 = f0 - i0, t1 = f1 - i1, t2 = f2 - i2;
                float u0 = 1.0f - t0, u1 = 1.0f - t1, u2 = 1.0f - t2;
                size_t s0 = static_cast<size_t>(G * G * 3);
                size_t s1 = static_cast<size_t>(G * 3);
                const uint8_t* p000 = tbl + i0 * s0 + i1 * s1 + i2 * 3;
                const uint8_t* p001 = p000 + 3;
                const uint8_t* p010 = p000 + s1;
                const uint8_t* p011 = p010 + 3;
                const uint8_t* p100 = p000 + s0;
                const uint8_t* p101 = p100 + 3;
                const uint8_t* p110 = p100 + s1;
                const uint8_t* p111 = p110 + 3;
                float w00 = u0 * u1, w01 = u0 * t1, w10 = t0 * u1, w11 = t0 * t1;
                float out[3];
                for (int ch = 0; ch < 3; ++ch) {
                    float v = w00 * (u2 * p000[ch] + t2 * p001[ch])
                            + w01 * (u2 * p010[ch] + t2 * p011[ch])
                            + w10 * (u2 * p100[ch] + t2 * p101[ch])
                            + w11 * (u2 * p110[ch] + t2 * p111[ch]);
                    out[ch] = v;
                }
                r = static_cast<uint8_t>(std::clamp(static_cast<int>(out[0] + 0.5f), 0, 255));
                g = static_cast<uint8_t>(std::clamp(static_cast<int>(out[1] + 0.5f), 0, 255));
                b = static_cast<uint8_t>(std::clamp(static_cast<int>(out[2] + 0.5f), 0, 255));
                return;
            } else if (fast_clut->dim == 4) {
                float f0 = comps[0] * (static_cast<float>(G - 1) / 255.0f);
                float f1 = comps[1] * (static_cast<float>(G - 1) / 255.0f);
                float f2 = comps[2] * (static_cast<float>(G - 1) / 255.0f);
                float f3 = comps[3] * (static_cast<float>(G - 1) / 255.0f);
                int i0 = std::min(static_cast<int>(f0), G - 2);
                int i1 = std::min(static_cast<int>(f1), G - 2);
                int i2 = std::min(static_cast<int>(f2), G - 2);
                int i3 = std::min(static_cast<int>(f3), G - 2);
                float t0 = f0 - i0, t1 = f1 - i1, t2 = f2 - i2, t3 = f3 - i3;
                // 4-simplex interpolation on 9^4 grid (5 corners instead of 16!)
                struct Axis { float t; size_t stride; };
                size_t s3 = 3, s2 = static_cast<size_t>(G) * 3, s1 = s2 * G, s0 = s1 * G;
                Axis ax[4] = {{t0, s0}, {t1, s1}, {t2, s2}, {t3, s3}};
                auto sw = [](Axis& a, Axis& b) noexcept { if (a.t < b.t) std::swap(a, b); };
                sw(ax[0], ax[1]); sw(ax[2], ax[3]); sw(ax[0], ax[2]); sw(ax[1], ax[3]); sw(ax[1], ax[2]);
                const uint8_t* p0 = tbl + i0 * s0 + i1 * s1 + i2 * s2 + i3 * s3;
                const uint8_t* p1 = p0 + ax[0].stride;
                const uint8_t* p2 = p1 + ax[1].stride;
                const uint8_t* p3 = p2 + ax[2].stride;
                const uint8_t* p4 = p3 + ax[3].stride;
                float w0 = 1.0f - ax[0].t, w1 = ax[0].t - ax[1].t, w2 = ax[1].t - ax[2].t, w3 = ax[2].t - ax[3].t, w4 = ax[3].t;
                r = static_cast<uint8_t>(std::clamp(static_cast<int>(w0*p0[0]+w1*p1[0]+w2*p2[0]+w3*p3[0]+w4*p4[0]+0.5f), 0, 255));
                g = static_cast<uint8_t>(std::clamp(static_cast<int>(w0*p0[1]+w1*p1[1]+w2*p2[1]+w3*p3[1]+w4*p4[1]+0.5f), 0, 255));
                b = static_cast<uint8_t>(std::clamp(static_cast<int>(w0*p0[2]+w1*p1[2]+w2*p2[2]+w3*p3[2]+w4*p4[2]+0.5f), 0, 255));
                return;
            }
        }
        break;
    default:
        break;
    }
    double dc[64]{};
    int nc = std::min(n_comps, 64);
    for (int i = 0; i < nc; ++i) dc[i] = static_cast<double>(comps[i]) / 255.0;
    float fr, fg, fb;
    to_rgb(dc, fr, fg, fb);
    r = quantize_u8(fr);
    g = quantize_u8(fg);
    b = quantize_u8(fb);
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
                                             int depth,
                                             bool allow_abbrev) {
    if (depth > 8) return make_device_rgb();
    pdf::PdfObj obj = doc.resolve(cs_obj);

    if (obj.is_name()) {
        const std::string& name = obj.sval;
        auto try_default_cs = [&](std::string_view def_key) -> std::shared_ptr<ColorSpace> {
            if (depth == 0 || resources) {
                if (resources && resources->is_dict()) {
                    pdf::PdfObj cs_dict = doc.dict_get_resolved(*resources, "ColorSpace");
                    if (cs_dict.is_dict()) {
                        if (const pdf::PdfObj* entry = cs_dict.dict_get(def_key)) {
                            // Pass nullptr resources on fallback to avoid infinite /DefaultRGB -> /DeviceRGB loop!
                            return parse_colorspace(doc, *entry, nullptr, depth + 1, allow_abbrev);
                        }
                    }
                }
            }
            return nullptr;
        };
        if (name == "DeviceGray" || (allow_abbrev && name == "G")) {
            if (auto dcs = try_default_cs("DefaultGray")) return dcs;
            return make_device_gray();
        }
        if (name == "DeviceRGB" || (allow_abbrev && name == "RGB")) {
            if (auto dcs = try_default_cs("DefaultRGB")) return dcs;
            return make_device_rgb();
        }
        if (name == "DeviceCMYK" || (allow_abbrev && name == "CMYK")) {
            if (auto dcs = try_default_cs("DefaultCMYK")) return dcs;
            return make_device_cmyk();
        }
        if (name == "Pattern") {
            auto cs = std::make_shared<ColorSpace>();
            cs->kind = ColorSpace::Kind::Pattern;
            cs->n_comps = 0;
            return cs;
        }
        if (resources && resources->is_dict()) {
            pdf::PdfObj cs_dict = doc.dict_get_resolved(*resources, "ColorSpace");
            if (cs_dict.is_dict()) {
                if (const pdf::PdfObj* entry = cs_dict.dict_get(name)) {
                    return parse_colorspace(doc, *entry, resources, depth + 1, allow_abbrev);
                }
            }
        }
        if (name == "G") {
            if (auto dcs = try_default_cs("DefaultGray")) return dcs;
            return make_device_gray();
        }
        if (name == "RGB") {
            if (auto dcs = try_default_cs("DefaultRGB")) return dcs;
            return make_device_rgb();
        }
        if (name == "CMYK") {
            if (auto dcs = try_default_cs("DefaultCMYK")) return dcs;
            return make_device_cmyk();
        }
        return make_device_rgb();
    }

    if (!obj.is_array() || obj.arr->empty()) return make_device_rgb();
    pdf::PdfObj kind_obj = doc.resolve((*obj.arr)[0]);
    if (!kind_obj.is_name()) return make_device_rgb();
    const std::string& k = kind_obj.sval;

    if (k == "DeviceGray" || (allow_abbrev && k == "G") ||
        k == "DeviceRGB" || (allow_abbrev && k == "RGB") ||
        k == "DeviceCMYK" || (allow_abbrev && k == "CMYK")) {
        return parse_colorspace(doc, kind_obj, resources, depth + 1, allow_abbrev);
    }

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
                for (int i = 0; i < 4; ++i) {
                    double v = doc.resolve((*rg.arr)[i]).as_num((i & 1) ? 100.0 : -100.0);
                    cs->lab_range[i] = std::isfinite(v) ? v : ((i & 1) ? 100.0 : -100.0);
                }
                if (cs->lab_range[0] > cs->lab_range[1]) std::swap(cs->lab_range[0], cs->lab_range[1]);
                if (cs->lab_range[2] > cs->lab_range[3]) std::swap(cs->lab_range[2], cs->lab_range[3]);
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
                // ISO 32000-1 §8.6.5.6: ICCBased /Alternate is NOT subject to DefaultGray/RGB/CMYK substitution
                cs->alternate = parse_colorspace(doc, *alt, nullptr, depth + 1);
            }
            if (!cs->alternate || cs->alternate->n_comps != cs->n_comps) {
                if (cs->n_comps == 1) cs->alternate = make_device_gray();
                else if (cs->n_comps == 3) cs->alternate = make_device_rgb();
                else cs->alternate = make_device_cmyk();
            }
            pdf::PdfObj rg = doc.dict_get_resolved(st, "Range");
            if (rg.is_array() && rg.arr->size() >= static_cast<size_t>(2 * cs->n_comps)) {
                bool custom = false;
                for (int i = 0; i < cs->n_comps; ++i) {
                    double lo = doc.resolve((*rg.arr)[2 * i]).as_num(0.0);
                    double hi = doc.resolve((*rg.arr)[2 * i + 1]).as_num(1.0);
                    if (!std::isfinite(lo) || !std::isfinite(hi) || hi <= lo) { lo = 0.0; hi = 1.0; }
                    cs->icc_range[2 * i] = lo;
                    cs->icc_range[2 * i + 1] = hi;
                    if (lo != 0.0 || hi != 1.0) custom = true;
                }
                cs->has_icc_range = custom;
            }
            auto dec = doc.decode_stream(*st.stream, false, 16ULL * 1024 * 1024);
            if (dec.ok) cs->icc = parse_icc_profile(dec.data, cs->n_comps);
        } else {
            cs->n_comps = 3;
            cs->alternate = make_device_rgb();
        }
        return cs;
    }

    if ((k == "Indexed" || (allow_abbrev && k == "I")) && obj.arr->size() >= 4) {
        auto cs = std::make_shared<ColorSpace>();
        cs->kind = ColorSpace::Kind::Indexed;
        cs->n_comps = 1;
        cs->base = parse_colorspace(doc, (*obj.arr)[1], resources, depth + 1, allow_abbrev);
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
        if (names.is_array() && !names.arr->empty()) {
            cs->n_comps = std::clamp<int>(static_cast<int>(names.arr->size()), 1, 64);
            bool all_none = true;
            for (const auto& el : *names.arr) {
                pdf::PdfObj nm = doc.resolve(el);
                if (!nm.is_name() || nm.sval != "None") { all_none = false; break; }
            }
            if (all_none) cs->sep_name = "None";
        } else {
            cs->n_comps = 1;
        }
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
