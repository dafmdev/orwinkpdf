#include "render.hpp"
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <sys/mman.h>
#include <thread>

namespace orwink::render {

namespace {

struct PatternRef {
    std::string name;
    pdf::PdfObj resources; // Resources where this pattern name was bound
    bool active = false;
};

struct GState {
    Mat ctm = Mat::identity();
    comp::ClipState clip;

    std::shared_ptr<color::ColorSpace> fill_cs = color::make_device_gray();
    std::shared_ptr<color::ColorSpace> stroke_cs = color::make_device_gray();
    double fill_comps[16]{0.0};
    double stroke_comps[16]{0.0};
    PatternRef fill_pat;
    PatternRef stroke_pat;

    float fill_alpha = 1.0f;
    float stroke_alpha = 1.0f;
    comp::BlendMode blend_mode = comp::BlendMode::Normal;
    bool alpha_is_shape = false;
    std::shared_ptr<comp::SoftMask> smask;

    raster::StrokeStyle stroke;

    // Text state
    std::shared_ptr<font::Font> font;
    double font_size = 0.0;
    double char_space = 0.0;
    double word_space = 0.0;
    double horiz_scale = 100.0;
    double leading = 0.0;
    int text_render_mode = 0; // 0..7
    double text_rise = 0.0;

    RGBA current_fill_rgba() const noexcept {
        float r, g, b;
        if (fill_cs->kind == color::ColorSpace::Kind::Pattern && fill_cs->underlying) {
            fill_cs->underlying->to_rgb(fill_comps, r, g, b);
        } else {
            fill_cs->to_rgb(fill_comps, r, g, b);
        }
        return {r, g, b, fill_alpha};
    }
    RGBA current_stroke_rgba() const noexcept {
        float r, g, b;
        if (stroke_cs->kind == color::ColorSpace::Kind::Pattern && stroke_cs->underlying) {
            stroke_cs->underlying->to_rgb(stroke_comps, r, g, b);
        } else {
            stroke_cs->to_rgb(stroke_comps, r, g, b);
        }
        return {r, g, b, stroke_alpha};
    }
};

struct MipPyramid {
    int base_w = 0, base_h = 0;
    std::vector<int> w, h;
    std::vector<std::vector<PremulRGBA>> levels;

    void build(int bw, int bh, std::vector<PremulRGBA>&& base_px) {
        base_w = bw; base_h = bh;
        w.clear(); h.clear(); levels.clear();
        w.push_back(bw); h.push_back(bh);
        levels.push_back(std::move(base_px));
        int cw = bw, ch = bh;
        while (cw > 1 || ch > 1) {
            int nw = std::max(1, cw / 2);
            int nh = std::max(1, ch / 2);
            const auto& prev = levels.back();
            std::vector<PremulRGBA> next(static_cast<size_t>(nw) * nh);
            for (int y = 0; y < nh; ++y) {
                int y0 = std::min(ch - 1, y * 2);
                int y1 = std::min(ch - 1, y * 2 + 1);
                for (int x = 0; x < nw; ++x) {
                    int x0 = std::min(cw - 1, x * 2);
                    int x1 = std::min(cw - 1, x * 2 + 1);
                    const PremulRGBA& p00 = prev[static_cast<size_t>(y0) * cw + x0];
                    const PremulRGBA& p10 = prev[static_cast<size_t>(y0) * cw + x1];
                    const PremulRGBA& p01 = prev[static_cast<size_t>(y1) * cw + x0];
                    const PremulRGBA& p11 = prev[static_cast<size_t>(y1) * cw + x1];
                    next[static_cast<size_t>(y) * nw + x] = {
                        0.25f * (p00.r + p10.r + p01.r + p11.r),
                        0.25f * (p00.g + p10.g + p01.g + p11.g),
                        0.25f * (p00.b + p10.b + p01.b + p11.b),
                        0.25f * (p00.a + p10.a + p01.a + p11.a)
                    };
                }
            }
            w.push_back(nw); h.push_back(nh);
            levels.push_back(std::move(next));
            cw = nw; ch = nh;
        }
    }

    PremulRGBA sample_level(int lv, double u, double v, bool wrap) const noexcept {
        int lw = w[lv], lh = h[lv];
        const auto& px = levels[lv];
        if (wrap) {
            u -= std::floor(u);
            v -= std::floor(v);
        } else {
            if (u < 0.0 || u >= 1.0 || v < 0.0 || v >= 1.0) return PremulRGBA::clear();
        }
        double fx = u * lw - 0.5;
        double fy = v * lh - 0.5;
        int x0 = static_cast<int>(std::floor(fx));
        int y0 = static_cast<int>(std::floor(fy));
        float tx = static_cast<float>(fx - x0);
        float ty = static_cast<float>(fy - y0);
        int x1 = x0 + 1, y1 = y0 + 1;
        auto get = [&](int x, int y) noexcept -> PremulRGBA {
            if (wrap) {
                x = ((x % lw) + lw) % lw;
                y = ((y % lh) + lh) % lh;
                return px[static_cast<size_t>(y) * lw + x];
            }
            if (x < 0 || x >= lw || y < 0 || y >= lh) return PremulRGBA::clear();
            return px[static_cast<size_t>(y) * lw + x];
        };
        PremulRGBA p00 = get(x0, y0), p10 = get(x1, y0);
        PremulRGBA p01 = get(x0, y1), p11 = get(x1, y1);
        float w00 = (1.0f - tx) * (1.0f - ty);
        float w10 = tx * (1.0f - ty);
        float w01 = (1.0f - tx) * ty;
        float w11 = tx * ty;
        return {
            w00*p00.r + w10*p10.r + w01*p01.r + w11*p11.r,
            w00*p00.g + w10*p10.g + w01*p01.g + w11*p11.g,
            w00*p00.b + w10*p10.b + w01*p01.b + w11*p11.b,
            w00*p00.a + w10*p10.a + w01*p01.a + w11*p11.a
        };
    }

    PremulRGBA sample_trilinear(double u, double v, double foot, bool wrap) const noexcept {
        if (!wrap && (u < 0.0 || u >= 1.0 || v < 0.0 || v >= 1.0)) return PremulRGBA::clear();
        int max_lv = static_cast<int>(levels.size()) - 1;
        double lod = std::log2(std::max(1.0, foot * static_cast<double>(std::max(base_w, base_h))));
        int l0 = std::clamp(static_cast<int>(std::floor(lod)), 0, max_lv);
        int l1 = std::min(l0 + 1, max_lv);
        float frac = static_cast<float>(std::clamp(lod - l0, 0.0, 1.0));
        PremulRGBA c0 = sample_level(l0, u, v, wrap);
        if (l0 == l1 || frac < 1e-4f) return c0;
        PremulRGBA c1 = sample_level(l1, u, v, wrap);
        return {
            c0.r + (c1.r - c0.r) * frac,
            c0.g + (c1.g - c0.g) * frac,
            c0.b + (c1.b - c0.b) * frac,
            c0.a + (c1.a - c0.a) * frac
        };
    }
};

inline int next_pow2_clamped(int v, int lo, int hi) noexcept {
    int p = lo;
    while (p < v && p < hi) p <<= 1;
    return std::clamp(p, lo, hi);
}

inline uint32_t pack_rgba_u32(RGBA c) noexcept {
    return (static_cast<uint32_t>(quantize_u8(c.r)) << 24) |
           (static_cast<uint32_t>(quantize_u8(c.g)) << 16) |
           (static_cast<uint32_t>(quantize_u8(c.b)) << 8) |
           static_cast<uint32_t>(quantize_u8(c.a));
}

struct FormPyrEntry {
    Rect bbox;
    MipPyramid pyr;
};

struct PatTileEntry {
    double ax = 0, ay = 0;
    Rect bbox;
    MipPyramid pyr;
};

struct RenderCache {
    std::unordered_map<uintptr_t, std::shared_ptr<font::Font>> font_cache;
    std::unordered_map<uintptr_t, std::shared_ptr<color::ColorSpace>> cs_cache;
    std::unordered_map<std::string, std::shared_ptr<color::ColorSpace>> cs_name_cache;
    std::unordered_map<int, std::shared_ptr<shading::Shading>> shading_cache;
    std::unordered_map<int, std::shared_ptr<std::vector<uint8_t>>> form_stream_cache;
    std::unordered_map<int, std::shared_ptr<std::vector<uint8_t>>> pat_stream_cache;
    std::unordered_map<int, int> form_use_count;
    std::unordered_map<uint64_t, std::shared_ptr<FormPyrEntry>> form_pyramids;
    std::unordered_map<int, PremulRGBA> pat_avg_cache;
    std::unordered_map<int, std::shared_ptr<PatTileEntry>> pat_tile_cache;
};

class Interpreter {
public:
    Interpreter(pdf::Document& doc, comp::Surface& surf, const Mat& page_to_dev, Budget& budget,
                RenderCache* shared_cache = nullptr)
        : doc_(doc), surf_(&surf), page_to_dev_(page_to_dev), budget_(budget),
          cache_(shared_cache ? shared_cache : &owned_cache_) {
        gs_.ctm = page_to_dev;
        gs_.clip.bbox = {0.0, 0.0, static_cast<double>(surf.width), static_cast<double>(surf.height)};
        gs_.clip.empty = false;
    }

    void run_stream(std::span<const uint8_t> data, const pdf::PdfObj& resources, int depth = 0);
    void run_stream_inflate(std::span<const uint8_t> compressed, const pdf::PdfObj& resources, int depth = 0);
    void render_annotations(const pdf::PdfObj& page_obj);
    void flush_clip_chain();
    void flush_micro_dash();

    GState gs_;
    bool type3_colored_ = true; // Set by d0/d1 in Type 3 CharProcs
    bool in_type3_ = false;
    RGBA type3_color_{0, 0, 0, 1};

private:
    struct Operand {
        pdf::PdfObj obj;
    };

    struct ClipFillStep {
        struct Seg { float x0, y0, x1, y1; };
        std::vector<Seg> edges;
        Rect dev_bb = Rect::empty();
        raster::FillRule rule = raster::FillRule::NonZero;
        RGBA fill_color{};
        bool has_fill = false;
    };

    void exec_op(std::string_view op, std::vector<pdf::PdfObj>& ops, const pdf::PdfObj& resources,
                 const uint8_t* data, size_t size, size_t& pos, int depth);
    void paint_path(bool do_fill, raster::FillRule rule, bool do_stroke, const pdf::PdfObj& resources, int depth);
    bool try_draw_fast_dot();
    bool path_covers_clip_bbox() const noexcept;
    void flatten_path_to_segs(std::vector<ClipFillStep::Seg>& out, Rect& out_bb) const;
    void fill_coverage(const raster::CoverageMask& cov, bool is_stroke, float alpha_mul,
                       const pdf::PdfObj& resources, int depth);
    void paint_pattern(const PatternRef& pref, const raster::CoverageMask& cov,
                       const RGBA& uncolored_rgba, float alpha_mul, int depth);
    void apply_extgstate(const pdf::PdfObj& gs_dict, const pdf::PdfObj& resources, int depth);
    std::shared_ptr<comp::SoftMask> build_softmask(const pdf::PdfObj& sm_dict, int depth);
    void draw_form_xobject(const pdf::PdfObj& form_obj, const pdf::PdfObj& parent_res, int depth);
    void draw_image_xobject(const pdf::PdfObj& img_obj, const pdf::PdfObj& resources, bool is_inline = false,
                            std::span<const uint8_t> inline_raw = {});
    void draw_text_string(std::string_view s, const pdf::PdfObj& resources, int depth);
    std::shared_ptr<font::Font> get_font_cached(const pdf::PdfObj& font_ref);
    std::shared_ptr<color::ColorSpace> get_cs_cached(const pdf::PdfObj& cs_ref, const pdf::PdfObj& resources);

    static double op_num(const std::vector<pdf::PdfObj>& ops, size_t idx, double def = 0.0) noexcept {
        return idx < ops.size() ? ops[idx].as_num(def) : def;
    }

    pdf::Document& doc_;
    comp::Surface* surf_;
    Mat page_to_dev_;
    Budget& budget_;

    std::vector<GState> gstack_;
    raster::Path path_;
    Rect path_ubox_ = Rect::empty();
    Vec2 cur_pt_{0, 0};
    bool has_cur_pt_ = false;
    bool pending_clip_ = false;
    raster::FillRule pending_clip_rule_ = raster::FillRule::NonZero;
    std::vector<ClipFillStep> clip_chain_;
    int deferred_q_depth_ = 0;
    uint64_t local_ops_ = 0;

    // Unified non-conflating coverage accumulator for consecutive opaque same-color micro-dashed strokes (guiones!)
    struct MicroDashBatch {
        bool active = false;
        int q_depth = 0;
        RGBA color{};
        int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        std::vector<float> geom_cov;
        std::vector<float> ink_cov;
    } mdash_;

    // Cached fast-micro-stroke parameters (sub-pixel dots & micro-segments, helipuerto!)
    struct FastDotCache {
        bool ready = false;
        raster::LineCap cap = raster::LineCap::Butt;
        double r = 0.0;
        float dot_area = 0.0f;
        RGBA col{};
    } fast_dot_;
    bool prepare_fast_dot();
    inline bool draw_fast_micro_seg(double ux1, double uy1, double ux2, double uy2) noexcept;
    inline bool draw_fast_micro_rect(double rx, double ry, double rw, double rh, const RGBA& col) noexcept;

    // Text object state (BT..ET)
    bool in_text_ = false;
    Mat tm_ = Mat::identity();
    Mat tlm_ = Mat::identity();
    raster::Path text_clip_path_;
    bool has_text_clip_ = false;

    // Marked content & compatibility state
    std::vector<bool> oc_stack_;
    int oc_hidden_depth_ = 0;
    int bx_depth_ = 0;
    int smask_depth_ = 0;

    // Shared per-page caches (shared across all Form / Pattern / SMask sub-interpreters!)
    RenderCache owned_cache_;
    RenderCache* cache_ = nullptr;

    // Cycle guards for Form XObjects, Patterns, and Type 3 CharProcs
    std::unordered_set<int> active_forms_;
    std::unordered_set<int> active_patterns_;
    std::unordered_set<int> active_type3_;
};

std::shared_ptr<font::Font> Interpreter::get_font_cached(const pdf::PdfObj& font_ref) {
    uintptr_t key = font_ref.is_ref() ? static_cast<uintptr_t>(font_ref.refval.num)
                    : (font_ref.is_dict() ? reinterpret_cast<uintptr_t>(font_ref.dict.get()) : 0);
    if (key != 0) {
        if (auto it = cache_->font_cache.find(key); it != cache_->font_cache.end()) return it->second;
    }
    auto f = font::parse_font(doc_, font_ref);
    if (key != 0 && f) cache_->font_cache[key] = f;
    return f;
}

std::shared_ptr<color::ColorSpace> Interpreter::get_cs_cached(const pdf::PdfObj& cs_ref, const pdf::PdfObj& resources) {
    if (cs_ref.is_name()) {
        const std::string& nm = cs_ref.sval;
        if (nm == "DeviceGray" || nm == "G") return color::make_device_gray();
        if (nm == "DeviceRGB" || nm == "RGB") return color::make_device_rgb();
        if (nm == "DeviceCMYK" || nm == "CMYK") return color::make_device_cmyk();
        if (resources.is_dict()) {
            std::string ckey = std::to_string(reinterpret_cast<uintptr_t>(resources.dict.get())) + ":" + nm;
            if (auto it = cache_->cs_name_cache.find(ckey); it != cache_->cs_name_cache.end()) return it->second;
            auto cs = color::parse_colorspace(doc_, cs_ref, &resources);
            if (cs && cache_->cs_name_cache.size() < 4096) cache_->cs_name_cache[ckey] = cs;
            return cs;
        }
    }
    uintptr_t key = cs_ref.is_ref() ? static_cast<uintptr_t>(cs_ref.refval.num)
                    : (cs_ref.is_array() ? reinterpret_cast<uintptr_t>(cs_ref.arr.get()) : 0);
    if (key != 0) {
        if (auto it = cache_->cs_cache.find(key); it != cache_->cs_cache.end()) return it->second;
    }
    auto cs = color::parse_colorspace(doc_, cs_ref, &resources);
    if (key != 0 && cs) cache_->cs_cache[key] = cs;
    return cs;
}

void Interpreter::flush_micro_dash() {
    if (!mdash_.active) { mdash_.q_depth = 0; return; }
    mdash_.active = false;
    mdash_.q_depth = 0;
    const int W = surf_->width;
    const int x0 = mdash_.x0, y0 = mdash_.y0, x1 = mdash_.x1, y1 = mdash_.y1;
    if (x0 >= x1 || y0 >= y1) return;
    const float* clip_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
    const RGBA col = mdash_.color;
    for (int y = y0; y < y1; ++y) {
        size_t ro = static_cast<size_t>(y) * W;
        for (int x = x0; x < x1; ++x) {
            size_t idx = ro + x;
            float ic = mdash_.ink_cov[idx];
            mdash_.geom_cov[idx] = 0.0f;
            mdash_.ink_cov[idx] = 0.0f;
            if (ic <= 0.0f) continue;
            if (clip_m) { ic *= clip_m[idx]; if (ic <= 0.0f) continue; }
            float sa = clamp01(col.a * ic);
            float inv = 1.0f - sa;
            PremulRGBA& d = surf_->pixels[idx];
            d.r = col.r * sa + d.r * inv;
            d.g = col.g * sa + d.g * inv;
            d.b = col.b * sa + d.b * inv;
            d.a = sa + d.a * inv;
        }
    }
}

bool Interpreter::prepare_fast_dot() {
    fast_dot_.ready = false;
    if (!gs_.stroke.dash_array.empty()) return false;
    if (gs_.stroke_cs->kind == color::ColorSpace::Kind::Pattern) return false;
    if (gs_.stroke_cs->kind == color::ColorSpace::Kind::Separation && gs_.stroke_cs->sep_name == "None") return false;
    if (gs_.blend_mode != comp::BlendMode::Normal || gs_.smask || surf_->knockout || (in_type3_ && !type3_colored_)) return false;

    double sx2 = gs_.ctm.a * gs_.ctm.a + gs_.ctm.b * gs_.ctm.b;
    double sy2 = gs_.ctm.c * gs_.ctm.c + gs_.ctm.d * gs_.ctm.d;
    double dot_ab = gs_.ctm.a * gs_.ctm.c + gs_.ctm.b * gs_.ctm.d;
    if (std::abs(sx2 - sy2) > 1e-3 * std::max(sx2, sy2) || std::abs(dot_ab) > 1e-3 * sx2) return false;
    double scale = std::sqrt(sx2);
    if (!(scale > 0.0)) return false;
    double r = (gs_.stroke.width <= 0.0) ? 0.5 : (0.5 * gs_.stroke.width * scale);
    if (r > 0.5) return false;

    RGBA col = gs_.current_stroke_rgba();
    if (col.a <= 0.0f) return false;
    constexpr double PI = 3.14159265358979323846;
    fast_dot_.cap = gs_.stroke.cap;
    fast_dot_.r = r;
    fast_dot_.dot_area = static_cast<float>(PI * r * r);
    fast_dot_.col = col;
    fast_dot_.ready = true;
    return true;
}

inline bool Interpreter::draw_fast_micro_seg(double ux1, double uy1, double ux2, double uy2) noexcept {
    double px1 = gs_.ctm.a * ux1 + gs_.ctm.c * uy1 + gs_.ctm.e;
    double py1 = gs_.ctm.b * ux1 + gs_.ctm.d * uy1 + gs_.ctm.f;
    double px2 = gs_.ctm.a * ux2 + gs_.ctm.c * uy2 + gs_.ctm.e;
    double py2 = gs_.ctm.b * ux2 + gs_.ctm.d * uy2 + gs_.ctm.f;
    double dx = px2 - px1, dy = py2 - py1;
    double L2 = dx * dx + dy * dy;
    if (L2 > 0.25) return false; // > 0.5 px long -> use general rasterizer

    const double r = fast_dot_.r;
    double xlo = std::min(px1, px2) - r, xhi = std::max(px1, px2) + r;
    double ylo = std::min(py1, py2) - r, yhi = std::max(py1, py2) + r;
    const Rect& cb = gs_.clip.bbox;
    if (xhi <= cb.x0 || xlo >= cb.x1 || yhi <= cb.y0 || ylo >= cb.y1) return true;

    double area = 0.0;
    if (L2 <= 1e-20) {
        if (fast_dot_.cap == raster::LineCap::Round) area = fast_dot_.dot_area;
        else return true; // zero-length Butt/Square stroke produces no mark (ISO 32000!)
    } else {
        double L = std::sqrt(L2);
        if (fast_dot_.cap == raster::LineCap::Round) area = fast_dot_.dot_area + 2.0 * r * L;
        else if (fast_dot_.cap == raster::LineCap::Butt) area = 2.0 * r * L;
        else area = 2.0 * r * (L + 2.0 * r);
    }
    if (area <= 0.0) return true;
    if (area > 1.0) area = 1.0;

    const int W = surf_->width, H = surf_->height;
    const float* clip_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
    const RGBA col = fast_dot_.col;

    auto blend_px = [&](int px, int py, float cov) noexcept {
        if (static_cast<unsigned>(px) >= static_cast<unsigned>(W) ||
            static_cast<unsigned>(py) >= static_cast<unsigned>(H) || cov <= 0.0f) return;
        size_t idx = static_cast<size_t>(py) * W + px;
        if (clip_m) { cov *= clip_m[idx]; if (cov <= 0.0f) return; }
        float sa = col.a * cov;
        if (sa > 1.0f) sa = 1.0f;
        float inv = 1.0f - sa;
        PremulRGBA& d = surf_->pixels[idx];
        d.r = col.r * sa + d.r * inv;
        d.g = col.g * sa + d.g * inv;
        d.b = col.b * sa + d.b * inv;
        d.a = sa + d.a * inv;
    };

    int ix0 = static_cast<int>(std::floor(xlo));
    int iy0 = static_cast<int>(std::floor(ylo));
    int ix1 = static_cast<int>(std::floor(xhi));
    int iy1 = static_cast<int>(std::floor(yhi));
    if (ix0 == ix1 && iy0 == iy1) {
        blend_px(ix0, iy0, static_cast<float>(area));
    } else {
        double inv_bw = 1.0 / std::max(1e-12, xhi - xlo);
        double inv_bh = 1.0 / std::max(1e-12, yhi - ylo);
        for (int py = iy0; py <= iy1; ++py) {
            double oy = std::max(0.0, std::min(static_cast<double>(py + 1), yhi) - std::max(static_cast<double>(py), ylo)) * inv_bh;
            if (oy <= 0.0) continue;
            for (int px = ix0; px <= ix1; ++px) {
                double ox = std::max(0.0, std::min(static_cast<double>(px + 1), xhi) - std::max(static_cast<double>(px), xlo)) * inv_bw;
                if (ox > 0.0) blend_px(px, py, static_cast<float>(area * ox * oy));
            }
        }
    }
    return true;
}

inline bool Interpreter::draw_fast_micro_rect(double rx, double ry, double rw, double rh, const RGBA& col) noexcept {
    if (std::abs(gs_.ctm.b) > 1e-9 || std::abs(gs_.ctm.c) > 1e-9) return false;
    double x0 = gs_.ctm.a * rx + gs_.ctm.e;
    double x1 = gs_.ctm.a * (rx + rw) + gs_.ctm.e;
    if (x0 > x1) std::swap(x0, x1);
    double y0 = gs_.ctm.d * ry + gs_.ctm.f;
    double y1 = gs_.ctm.d * (ry + rh) + gs_.ctm.f;
    if (y0 > y1) std::swap(y0, y1);
    double dw = x1 - x0, dh = y1 - y0;
    if (dw > 2.0 || dh > 2.0) return false;

    const Rect& cb = gs_.clip.bbox;
    if (x1 <= cb.x0 || x0 >= cb.x1 || y1 <= cb.y0 || y0 >= cb.y1) return true;
    if (dw <= 0.0 || dh <= 0.0 || col.a <= 0.0f) return true;

    const int W = surf_->width, H = surf_->height;
    const float* clip_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;

    int ix0 = static_cast<int>(std::floor(x0));
    int iy0 = static_cast<int>(std::floor(y0));
    int ix1 = static_cast<int>(std::floor(x1));
    int iy1 = static_cast<int>(std::floor(y1));
    if (ix0 == ix1 && iy0 == iy1) {
        if (static_cast<unsigned>(ix0) < static_cast<unsigned>(W) &&
            static_cast<unsigned>(iy0) < static_cast<unsigned>(H)) {
            size_t idx = static_cast<size_t>(iy0) * W + ix0;
            float cov = static_cast<float>(dw * dh);
            if (clip_m) cov *= clip_m[idx];
            if (cov > 0.0f) {
                float sa = col.a * cov;
                if (sa > 1.0f) sa = 1.0f;
                float inv = 1.0f - sa;
                PremulRGBA& d = surf_->pixels[idx];
                d.r = col.r * sa + d.r * inv;
                d.g = col.g * sa + d.g * inv;
                d.b = col.b * sa + d.b * inv;
                d.a = sa + d.a * inv;
            }
        }
        return true;
    }
    for (int py = std::max(0, iy0); py <= std::min(H - 1, iy1); ++py) {
        double oy = std::min(static_cast<double>(py + 1), y1) - std::max(static_cast<double>(py), y0);
        if (oy <= 0.0) continue;
        size_t ro = static_cast<size_t>(py) * W;
        for (int px = std::max(0, ix0); px <= std::min(W - 1, ix1); ++px) {
            double ox = std::min(static_cast<double>(px + 1), x1) - std::max(static_cast<double>(px), x0);
            if (ox <= 0.0) continue;
            size_t idx = ro + px;
            float cov = static_cast<float>(ox * oy);
            if (clip_m) cov *= clip_m[idx];
            if (cov <= 0.0f) continue;
            float sa = col.a * cov;
            if (sa > 1.0f) sa = 1.0f;
            float inv = 1.0f - sa;
            PremulRGBA& d = surf_->pixels[idx];
            d.r = col.r * sa + d.r * inv;
            d.g = col.g * sa + d.g * inv;
            d.b = col.b * sa + d.b * inv;
            d.a = sa + d.a * inv;
        }
    }
    return true;
}

void Interpreter::fill_coverage(const raster::CoverageMask& cov, bool is_stroke, float alpha_mul,
                                const pdf::PdfObj& resources, int depth) {
    if (mdash_.active) flush_micro_dash();
    if (cov.empty() || gs_.clip.empty) return;
    const auto& cs = is_stroke ? gs_.stroke_cs : gs_.fill_cs;
    const auto& pref = is_stroke ? gs_.stroke_pat : gs_.fill_pat;

    if (in_type3_ && !type3_colored_) {
        RGBA c = type3_color_;
        c.a *= alpha_mul;
        comp::composite_solid(*surf_, cov, c, gs_.blend_mode, gs_.clip, gs_.smask.get());
        return;
    }

    if (cs->kind == color::ColorSpace::Kind::Separation && cs->sep_name == "None") {
        return; // ISO 32000 §8.6.6.4: /Separation /None produces no marks!
    }

    if (cs->kind == color::ColorSpace::Kind::Pattern && pref.active) {
        RGBA uc = is_stroke ? gs_.current_stroke_rgba() : gs_.current_fill_rgba();
        paint_pattern(pref, cov, uc, alpha_mul, depth);
        return;
    }

    RGBA c = is_stroke ? gs_.current_stroke_rgba() : gs_.current_fill_rgba();
    c.a *= alpha_mul;
    (void)resources;
    comp::composite_solid(*surf_, cov, c, gs_.blend_mode, gs_.clip, gs_.smask.get());
}

bool Interpreter::path_covers_clip_bbox() const noexcept {
    // Check if path_ is a single closed 4-vertex convex polygon (e.g. `re` or `m l l l h`)
    // whose interior strictly contains all 4 corners of gs_.clip.bbox!
    const auto& vs = path_.verbs;
    const auto& ps = path_.pts;
    if (ps.size() < 4 || ps.size() > 5 || vs.size() < 4 || vs.size() > 6) return false;
    if (vs[0] != raster::Path::Verb::MoveTo) return false;
    for (size_t i = 1; i < vs.size(); ++i) {
        if (vs[i] != raster::Path::Verb::LineTo && vs[i] != raster::Path::Verb::Close) return false;
    }
    Vec2 q[4] = {gs_.ctm.apply(ps[0]), gs_.ctm.apply(ps[1]), gs_.ctm.apply(ps[2]), gs_.ctm.apply(ps[3])};
    auto cross = [](Vec2 a, Vec2 b, Vec2 p) noexcept {
        return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    };
    // Verify convex quad orientation
    double c0 = cross(q[0], q[1], q[2]);
    double c1 = cross(q[1], q[2], q[3]);
    double c2 = cross(q[2], q[3], q[0]);
    double c3 = cross(q[3], q[0], q[1]);
    double sign = (c0 > 0 && c1 > 0 && c2 > 0 && c3 > 0) ? 1.0
                : ((c0 < 0 && c1 < 0 && c2 < 0 && c3 < 0) ? -1.0 : 0.0);
    if (sign == 0.0) return false;
    const Rect& cb = gs_.clip.bbox;
    Vec2 corners[4] = {{cb.x0, cb.y0}, {cb.x1, cb.y0}, {cb.x1, cb.y1}, {cb.x0, cb.y1}};
    for (int k = 0; k < 4; ++k) {
        for (int e = 0; e < 4; ++e) {
            if (sign * cross(q[e], q[(e + 1) & 3], corners[k]) < -1e-6) return false;
        }
    }
    return true;
}

void Interpreter::flatten_path_to_segs(std::vector<ClipFillStep::Seg>& out, Rect& out_bb) const {
    out.clear();
    out_bb = Rect::empty();
    auto push_seg = [&](Vec2 a, Vec2 b) {
        out_bb.include(a);
        out_bb.include(b);
        if (a.y == b.y) return;
        out.push_back({static_cast<float>(a.x), static_cast<float>(a.y),
                       static_cast<float>(b.x), static_cast<float>(b.y)});
    };
    auto flat_cubic = [&](auto& self, Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, int d) -> void {
        double dx = p3.x - p0.x, dy = p3.y - p0.y;
        double d2 = dx * dx + dy * dy;
        double err2 = 0.0;
        if (d2 > 1e-18) {
            double c1 = (p1.x - p0.x) * dy - (p1.y - p0.y) * dx;
            double c2 = (p2.x - p0.x) * dy - (p2.y - p0.y) * dx;
            err2 = std::max(c1 * c1, c2 * c2) / d2;
        } else {
            err2 = std::max((p1 - p0).len2(), (p2 - p0).len2());
        }
        if (err2 <= 0.25 * 0.25 || d >= 9) {
            push_seg(p0, p3);
            return;
        }
        Vec2 p01 = (p0 + p1) * 0.5, p12 = (p1 + p2) * 0.5, p23 = (p2 + p3) * 0.5;
        Vec2 p012 = (p01 + p12) * 0.5, p123 = (p12 + p23) * 0.5;
        Vec2 mid = (p012 + p123) * 0.5;
        self(self, p0, p01, p012, mid, d + 1);
        self(self, mid, p123, p23, p3, d + 1);
    };

    Vec2 sub_start{0, 0}, cur{0, 0};
    bool has_cur = false;
    size_t pi = 0;
    for (raster::Path::Verb v : path_.verbs) {
        switch (v) {
        case raster::Path::Verb::MoveTo:
            if (has_cur && (cur.x != sub_start.x || cur.y != sub_start.y)) push_seg(cur, sub_start);
            cur = gs_.ctm.apply(path_.pts[pi++]);
            sub_start = cur;
            has_cur = true;
            break;
        case raster::Path::Verb::LineTo: {
            Vec2 nxt = gs_.ctm.apply(path_.pts[pi++]);
            if (has_cur) push_seg(cur, nxt);
            cur = nxt;
            break;
        }
        case raster::Path::Verb::QuadTo: {
            Vec2 c = gs_.ctm.apply(path_.pts[pi++]);
            Vec2 p = gs_.ctm.apply(path_.pts[pi++]);
            if (has_cur) {
                Vec2 c1 = cur + (c - cur) * (2.0 / 3.0);
                Vec2 c2 = p + (c - p) * (2.0 / 3.0);
                flat_cubic(flat_cubic, cur, c1, c2, p, 0);
            }
            cur = p;
            break;
        }
        case raster::Path::Verb::CubicTo: {
            Vec2 c1 = gs_.ctm.apply(path_.pts[pi++]);
            Vec2 c2 = gs_.ctm.apply(path_.pts[pi++]);
            Vec2 p = gs_.ctm.apply(path_.pts[pi++]);
            if (has_cur) flat_cubic(flat_cubic, cur, c1, c2, p, 0);
            cur = p;
            break;
        }
        case raster::Path::Verb::Close:
            if (has_cur) { push_seg(cur, sub_start); cur = sub_start; }
            break;
        }
    }
    if (has_cur && (cur.x != sub_start.x || cur.y != sub_start.y)) push_seg(cur, sub_start);
}

void Interpreter::flush_clip_chain() {
    if (mdash_.active) flush_micro_dash();
    if (clip_chain_.empty()) {
        deferred_q_depth_ = 0;
        return;
    }
    const uint32_t K = static_cast<uint32_t>(clip_chain_.size());
    const int W = surf_->width, H = surf_->height;

    auto finish_chain = [&]() {
        if (deferred_q_depth_ > 0) {
            int n = std::min<int>(deferred_q_depth_, static_cast<int>(gstack_.size()));
            for (int k = 0; k < n; ++k) {
                gstack_[gstack_.size() - 1 - static_cast<size_t>(k)].clip = gs_.clip;
            }
            deferred_q_depth_ = 0;
        }
        clip_chain_.clear();
    };

    if (gs_.clip.empty || W <= 0 || H <= 0) {
        finish_chain();
        return;
    }

    // For short chains (< 4), run standard exact path
    if (K < 4) {
        for (const auto& step : clip_chain_) {
            raster::Path p;
            for (const auto& s : step.edges) { p.move_to(s.x0, s.y0); p.line_to(s.x1, s.y1); }
            // Re-use analytic rasterizer directly on flattened edges
            raster::CoverageMask cov;
            if (!step.edges.empty()) {
                int bx0 = std::clamp(static_cast<int>(std::floor(std::max(gs_.clip.bbox.x0, step.dev_bb.x0))), 0, W);
                int by0 = std::clamp(static_cast<int>(std::floor(std::max(gs_.clip.bbox.y0, step.dev_bb.y0))), 0, H);
                int bx1 = std::clamp(static_cast<int>(std::ceil(std::min(gs_.clip.bbox.x1, step.dev_bb.x1))), 0, W);
                int by1 = std::clamp(static_cast<int>(std::ceil(std::min(gs_.clip.bbox.y1, step.dev_bb.y1))), 0, H);
                if (bx0 < bx1 && by0 < by1) {
                    // Build closed subpaths from segments? Simpler: rasterize with 4x4 subpixel exact winding!
                    int bw = bx1 - bx0, bh = by1 - by0;
                    cov.x0 = bx0; cov.y0 = by0; cov.x1 = bx1; cov.y1 = by1;
                    cov.cov.assign(static_cast<size_t>(bw) * bh, 0.0f);
                    constexpr int SS = 4;
                    std::vector<int32_t> wind(static_cast<size_t>(bw * SS + 1), 0);
                    for (int y = by0; y < by1; ++y) {
                        float* dst = cov.cov.data() + static_cast<size_t>(y - by0) * bw;
                        for (int sy = 0; sy < SS; ++sy) {
                            double yy = static_cast<double>(y) + (sy + 0.5) / SS;
                            std::memset(wind.data(), 0, wind.size() * sizeof(int32_t));
                            for (const auto& e : step.edges) {
                                double x0 = e.x0, y0 = e.y0, x1 = e.x1, y1 = e.y1;
                                int32_t dir = 1;
                                if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); dir = -1; }
                                if (yy < y0 || yy >= y1) continue;
                                double xc = x0 + (yy - y0) * (x1 - x0) / (y1 - y0);
                                int sx = static_cast<int>(std::ceil((xc - bx0) * SS - 0.5));
                                if (sx < 0) sx = 0;
                                if (sx < bw * SS) wind[sx] += dir;
                            }
                            int32_t w = 0;
                            for (int x = 0; x < bw; ++x) {
                                int cnt = 0;
                                for (int k = 0; k < SS; ++k) {
                                    w += wind[x * SS + k];
                                    cnt += (step.rule == raster::FillRule::NonZero) ? (w != 0) : (w & 1);
                                }
                                dst[x] += static_cast<float>(cnt) * (1.0f / 16.0f);
                            }
                        }
                    }
                }
            }
            comp::clip_intersect(gs_.clip, cov, W, H);
            if (gs_.clip.empty) break;
            if (step.has_fill) {
                int x0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.x0)), 0, W);
                int y0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.y0)), 0, H);
                int x1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.x1)), 0, W);
                int y1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.y1)), 0, H);
                const float* cm = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
                for (int y = y0; y < y1; ++y) {
                    size_t row = static_cast<size_t>(y) * W;
                    for (int x = x0; x < x1; ++x) {
                        float c = cm ? cm[row + x] : 1.0f;
                        if (c > 0.0f) surf_->pixels[row + x] = comp::blend_pixel(surf_->pixels[row + x], step.fill_color, c, comp::BlendMode::Normal);
                    }
                }
            }
        }
        finish_chain();
        return;
    }

    // ============================================================
    // PARALLEL BITMASK 2x2 SUBPIXEL 8x8-TILE MONOTONE SHRINKING CLIP LATTICE
    // Handles 100,000+ chained clips + opaque fills (e.g. cebolla) in < 0.3s!
    // Each 8x8 tile holds 16 sub-rows x 16 sub-cols = uint16_t alive_sr[16] (32 bytes!).
    // Color accumulation only touches dying subpixels (<= 256 total times per tile!).
    // ============================================================
    constexpr int TS = 8;
    const int ntx = (W + TS - 1) / TS;
    const int nty = (H + TS - 1) / TS;
    const int ntiles = ntx * nty;

    std::vector<int32_t> last_fill_le(K, -1);
    int32_t lf_cur = -1;
    for (uint32_t j = 0; j < K; ++j) {
        if (clip_chain_[j].has_fill) lf_cur = static_cast<int32_t>(j);
        last_fill_le[j] = lf_cur;
    }

    // Step 1: Parallel coarse 8x8 tile classification across P chunks of [0, K)
    const int nchunks = std::min<int>(16, std::max<int>(1, static_cast<int>(K / 256)));
    std::vector<std::vector<uint32_t>> chunk_first_out(static_cast<size_t>(nchunks),
                                                       std::vector<uint32_t>(static_cast<size_t>(ntiles), K));
    std::vector<std::vector<std::vector<uint32_t>>> chunk_edges(
        static_cast<size_t>(nchunks), std::vector<std::vector<uint32_t>>(static_cast<size_t>(ntiles)));

    ThreadPool::global().parallel_for(static_cast<size_t>(nchunks), [&](size_t ci) {
        uint32_t j0 = static_cast<uint32_t>((static_cast<uint64_t>(ci) * K) / nchunks);
        uint32_t j1 = static_cast<uint32_t>((static_cast<uint64_t>(ci + 1) * K) / nchunks);
        auto& fout = chunk_first_out[ci];
        auto& elists = chunk_edges[ci];
        std::vector<uint8_t> tmark(static_cast<size_t>(ntiles), 0);
        std::vector<int32_t> row_wind(static_cast<size_t>(nty) * static_cast<size_t>(ntx + 1), 0);
        const int rstride = ntx + 1;
        constexpr float inv_ts = 1.0f / static_cast<float>(TS);
        constexpr float half_ts = static_cast<float>(TS) * 0.5f;

        for (uint32_t j = j0; j < j1; ++j) {
            const auto& st = clip_chain_[j];
            if (st.edges.empty()) {
                for (int t = 0; t < ntiles; ++t) if (j < fout[t]) fout[t] = j;
                break;
            }
            std::memset(tmark.data(), 0, static_cast<size_t>(ntiles));
            std::memset(row_wind.data(), 0, row_wind.size() * sizeof(int32_t));

            for (const auto& e : st.edges) {
                float x0 = e.x0, y0 = e.y0, x1 = e.x1, y1 = e.y1;
                int32_t dir = 1;
                if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); dir = -1; }
                if (y1 <= 0.0f || y0 >= static_cast<float>(H)) continue;

                float dx_dy = (x1 - x0) / (y1 - y0);
                int ty0 = std::clamp(static_cast<int>(std::floor(y0 * inv_ts)), 0, nty - 1);
                int ty1 = std::clamp(static_cast<int>(std::floor(y1 * inv_ts)), 0, nty - 1);
                for (int ty = ty0; ty <= ty1; ++ty) {
                    float ya = std::max(y0, static_cast<float>(ty * TS));
                    float yb = std::min(y1, static_cast<float>((ty + 1) * TS));
                    float xa = x0 + (ya - y0) * dx_dy;
                    float xb = x0 + (yb - y0) * dx_dy;
                    if (xa > xb) std::swap(xa, xb);
                    if (xb >= 0.0f && xa < static_cast<float>(W)) {
                        int tx0 = std::clamp(static_cast<int>(std::floor(xa * inv_ts)), 0, ntx - 1);
                        int tx1 = std::clamp(static_cast<int>(std::floor(xb * inv_ts)), 0, ntx - 1);
                        uint8_t* mr = tmark.data() + static_cast<size_t>(ty) * ntx;
                        for (int tx = tx0; tx <= tx1; ++tx) mr[tx] = 1;
                    }
                    float yc = static_cast<float>(ty * TS) + half_ts;
                    if (yc >= y0 && yc < y1) {
                        float xc = x0 + (yc - y0) * dx_dy;
                        int tx = static_cast<int>(std::ceil((xc - half_ts) * inv_ts));
                        if (tx < 0) tx = 0;
                        if (tx < ntx) row_wind[static_cast<size_t>(ty) * rstride + tx] += dir;
                    }
                }
            }

            const bool is_nz = (st.rule == raster::FillRule::NonZero);
            for (int ty = 0; ty < nty; ++ty) {
                const int32_t* rw = row_wind.data() + static_cast<size_t>(ty) * rstride;
                const uint8_t* mr = tmark.data() + static_cast<size_t>(ty) * ntx;
                int32_t w = 0;
                int base = ty * ntx;
                for (int tx = 0; tx < ntx; ++tx) {
                    w += rw[tx];
                    int t = base + tx;
                    if (j >= fout[t]) continue;
                    if (mr[tx]) {
                        elists[t].push_back(j);
                    } else {
                        bool inside = is_nz ? (w != 0) : ((w & 1) != 0);
                        if (!inside) fout[t] = j;
                    }
                }
            }
        }
    });

    std::vector<uint32_t> first_out(static_cast<size_t>(ntiles), K);
    for (int ci = 0; ci < nchunks; ++ci) {
        for (int t = 0; t < ntiles; ++t) {
            if (chunk_first_out[ci][t] < first_out[t]) first_out[t] = chunk_first_out[ci][t];
        }
    }

    if (!gs_.clip.has_mask || !gs_.clip.mask || gs_.clip.mask.use_count() > 1) {
        auto nm = std::make_shared<std::vector<float>>(static_cast<size_t>(W) * H, 0.0f);
        int cx0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.x0)), 0, W);
        int cy0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.y0)), 0, H);
        int cx1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.x1)), 0, W);
        int cy1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.y1)), 0, H);
        const float* old_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
        for (int y = cy0; y < cy1; ++y) {
            size_t ro = static_cast<size_t>(y) * W;
            for (int x = cx0; x < cx1; ++x) (*nm)[ro + x] = old_m ? old_m[ro + x] : 1.0f;
        }
        gs_.clip.mask = std::move(nm);
        gs_.clip.has_mask = true;
    }
    float* global_clip_m = gs_.clip.mask->data();

    // Step 2: Parallel 2x2 subpixel bitmask evaluation over 8x8 tiles!
    // Process by tile-row `ty` in parallel (126 rows -> great load balance, zero contention!).
    ThreadPool::global().parallel_for(static_cast<size_t>(nty), [&](size_t ty_sz) {
        int ty = static_cast<int>(ty_sz);
        int y0 = ty * TS;
        int y1 = std::min(H, y0 + TS);
        int th = y1 - y0;
        if (static_cast<double>(y1) <= gs_.clip.bbox.y0 || static_cast<double>(y0) >= gs_.clip.bbox.y1) return;
        const int srows = th * 2;
        const float fy0 = static_cast<float>(y0);

        std::vector<uint32_t> elist;
        for (int tx = 0; tx < ntx; ++tx) {
            int x0 = tx * TS;
            int x1 = std::min(W, x0 + TS);
            int tw = x1 - x0;
            if (static_cast<double>(x1) <= gs_.clip.bbox.x0 || static_cast<double>(x0) >= gs_.clip.bbox.x1) continue;

            int tidx = ty * ntx + tx;
            uint32_t end_j = first_out[tidx];
            elist.clear();
            for (int ci = 0; ci < nchunks; ++ci) {
                for (uint32_t j : chunk_edges[ci][tidx]) {
                    if (j >= end_j) break;
                    elist.push_back(j);
                }
            }

            if (elist.empty()) {
                if (end_j > 0 && last_fill_le[end_j - 1] >= 0) {
                    RGBA col = clip_chain_[last_fill_le[end_j - 1]].fill_color;
                    for (int y = y0; y < y1; ++y) {
                        size_t ro = static_cast<size_t>(y) * W;
                        for (int x = x0; x < x1; ++x) {
                            float cm = global_clip_m[ro + x];
                            if (cm > 0.0f) surf_->pixels[ro + x] = comp::blend_pixel(surf_->pixels[ro + x], col, cm, comp::BlendMode::Normal);
                        }
                    }
                }
                if (end_j < K) {
                    for (int y = y0; y < y1; ++y) {
                        std::memset(global_clip_m + static_cast<size_t>(y) * W + x0, 0, static_cast<size_t>(tw) * sizeof(float));
                    }
                }
                continue;
            }

            const int swidth = tw * 2;
            const uint16_t full_row_mask = static_cast<uint16_t>((1u << swidth) - 1u);
            uint16_t alive_sr[TS * 2];
            for (int sr = 0; sr < srows; ++sr) alive_sr[sr] = full_row_mask;
            int sr_lo = 0, sr_hi = srows;

            PremulRGBA acc[TS * TS]{};
            int8_t wind[TS * 2][TS * 2 + 1];
            int32_t left_w[TS * 2];
            uint16_t row_has_edge;
            const float fx0 = static_cast<float>(x0);
            const float fx1 = static_cast<float>(x1);

            for (size_t ei = 0; ei < elist.size() && sr_lo < sr_hi; ++ei) {
                uint32_t j = elist[ei];
                const auto& st = clip_chain_[j];
                float ay0 = fy0 + static_cast<float>(sr_lo) * 0.5f;
                float ay1 = fy0 + static_cast<float>(sr_hi) * 0.5f;

                std::memset(left_w + sr_lo, 0, static_cast<size_t>(sr_hi - sr_lo) * sizeof(int32_t));
                row_has_edge = 0;

                // Single pass over st.edges: track left_w for x<=fx0, wind[][] only for edges inside [fx0, fx1)
                for (const auto& e : st.edges) {
                    float ex0 = e.x0, ey0 = e.y0, ex1 = e.x1, ey1 = e.y1;
                    int32_t dir = 1;
                    if (ey0 > ey1) { std::swap(ex0, ex1); std::swap(ey0, ey1); dir = -1; }
                    if (ey1 <= ay0 || ey0 >= ay1) continue;
                    if (ex0 >= fx1 && ex1 >= fx1) continue; // Strictly right of tile!

                    int r0 = std::max(sr_lo, static_cast<int>(std::ceil((ey0 - fy0) * 2.0f - 0.5f)));
                    int r1 = std::min(sr_hi, static_cast<int>(std::ceil((ey1 - fy0) * 2.0f - 0.5f)));
                    if (r0 >= r1) continue;

                    if (ex0 <= fx0 && ex1 <= fx0) {
                        for (int sr = r0; sr < r1; ++sr) left_w[sr] += dir;
                        continue;
                    }

                    float dx_dy = (ex1 - ex0) / (ey1 - ey0);
                    float y_first = fy0 + (static_cast<float>(r0) + 0.5f) * 0.5f;
                    float x_cur = ex0 + (y_first - ey0) * dx_dy;
                    float x_step = dx_dy * 0.5f;
                    for (int sr = r0; sr < r1; ++sr) {
                        int sx = static_cast<int>(std::ceil((x_cur - fx0) * 2.0f - 0.5f));
                        if (sx <= 0) {
                            left_w[sr] += dir;
                        } else if (sx < swidth) {
                            uint16_t bit = static_cast<uint16_t>(1u << sr);
                            if (!(row_has_edge & bit)) {
                                std::memset(wind[sr], 0, static_cast<size_t>(swidth));
                                row_has_edge |= bit;
                            }
                            wind[sr][sx] = static_cast<int8_t>(wind[sr][sx] + dir);
                        }
                        x_cur += x_step;
                    }
                }

                const bool is_nz = (st.rule == raster::FillRule::NonZero);
                int32_t prev_fill_idx = -1;
                RGBA prev_col = RGBA::transparent();
                bool loaded_col = false;
                int next_lo = sr_hi, next_hi = sr_lo;

                for (int sr = sr_lo; sr < sr_hi; ++sr) {
                    uint16_t cur_a = alive_sr[sr];
                    if (!cur_a) continue;
                    uint16_t in_m = 0;
                    if (!(row_has_edge & static_cast<uint16_t>(1u << sr))) {
                        bool inside = is_nz ? (left_w[sr] != 0) : ((left_w[sr] & 1) != 0);
                        in_m = inside ? full_row_mask : 0u;
                    } else {
                        int32_t w = left_w[sr];
                        const int8_t* wr = wind[sr];
                        if (is_nz) {
                            for (int sx = 0; sx < swidth; ++sx) {
                                w += wr[sx];
                                if (w != 0) in_m |= static_cast<uint16_t>(1u << sx);
                            }
                        } else {
                            for (int sx = 0; sx < swidth; ++sx) {
                                w += wr[sx];
                                if (w & 1) in_m |= static_cast<uint16_t>(1u << sx);
                            }
                        }
                    }
                    uint16_t next_a = cur_a & in_m;
                    uint16_t died = cur_a & static_cast<uint16_t>(~in_m);
                    if (died) {
                        if (!loaded_col) {
                            prev_fill_idx = (j > 0) ? last_fill_le[j - 1] : -1;
                            if (prev_fill_idx >= 0) prev_col = clip_chain_[prev_fill_idx].fill_color;
                            loaded_col = true;
                        }
                        if (prev_fill_idx >= 0) {
                            int py_local = sr >> 1;
                            int row_base = py_local * tw;
                            while (died) {
                                int bit = __builtin_ctz(died);
                                died &= static_cast<uint16_t>(died - 1);
                                PremulRGBA& slot = acc[row_base + (bit >> 1)];
                                slot.r += prev_col.r * 0.25f;
                                slot.g += prev_col.g * 0.25f;
                                slot.b += prev_col.b * 0.25f;
                                slot.a += 0.25f;
                            }
                        }
                    }
                    alive_sr[sr] = next_a;
                    if (next_a) {
                        if (sr < next_lo) next_lo = sr;
                        if (sr + 1 > next_hi) next_hi = sr + 1;
                    }
                }
                sr_lo = next_lo;
                sr_hi = next_hi;
            }

            // Remaining alive subpixels survive through end_j - 1
            int32_t final_fill_idx = (end_j > 0) ? last_fill_le[end_j - 1] : -1;
            RGBA final_col = (final_fill_idx >= 0) ? clip_chain_[final_fill_idx].fill_color : RGBA::transparent();
            uint8_t rem_cnt[TS * TS]{};
            for (int sr = 0; sr < srows; ++sr) {
                uint16_t rem = alive_sr[sr];
                int row_base = (sr >> 1) * tw;
                while (rem) {
                    int bit = __builtin_ctz(rem);
                    rem &= static_cast<uint16_t>(rem - 1);
                    rem_cnt[row_base + (bit >> 1)]++;
                }
            }
            for (int r = 0; r < th; ++r) {
                int py = y0 + r;
                size_t ro = static_cast<size_t>(py) * W;
                int row_base = r * tw;
                for (int c = 0; c < tw; ++c) {
                    uint8_t rc = rem_cnt[row_base + c];
                    if (rc && final_fill_idx >= 0) {
                        float frac = static_cast<float>(rc) * 0.25f;
                        acc[row_base + c].r += final_col.r * frac;
                        acc[row_base + c].g += final_col.g * frac;
                        acc[row_base + c].b += final_col.b * frac;
                        acc[row_base + c].a += frac;
                    }
                    float pre_cm = global_clip_m[ro + x0 + c];
                    const PremulRGBA& sp = acc[row_base + c];
                    if (pre_cm > 0.0f && sp.a > 0.0f) {
                        float sa = clamp01(sp.a * pre_cm);
                        float inv = 1.0f - sa;
                        PremulRGBA& d = surf_->pixels[ro + x0 + c];
                        d.r = sp.r * pre_cm + d.r * inv;
                        d.g = sp.g * pre_cm + d.g * inv;
                        d.b = sp.b * pre_cm + d.b * inv;
                        d.a = sa + d.a * inv;
                    }
                    float end_cov = (end_j < K) ? 0.0f : (static_cast<float>(rc) * 0.25f);
                    global_clip_m[ro + x0 + c] = std::min(pre_cm, end_cov);
                }
            }
        }
    });

    // Recompute tight clip bbox
    int nx0 = W, ny0 = H, nx1 = 0, ny1 = 0;
    for (int y = 0; y < H; ++y) {
        const float* mr = global_clip_m + static_cast<size_t>(y) * W;
        for (int x = 0; x < W; ++x) {
            if (mr[x] > 0.0f) {
                if (x < nx0) nx0 = x;
                if (x + 1 > nx1) nx1 = x + 1;
                if (y < ny0) ny0 = y;
                if (y + 1 > ny1) ny1 = y + 1;
            }
        }
    }
    if (nx0 >= nx1 || ny0 >= ny1) {
        gs_.clip.empty = true;
        gs_.clip.bbox = Rect::empty();
        gs_.clip.has_mask = false;
        gs_.clip.mask.reset();
    } else {
        gs_.clip.bbox = {static_cast<double>(nx0), static_cast<double>(ny0),
                         static_cast<double>(nx1), static_cast<double>(ny1)};
    }
    finish_chain();
}

bool Interpreter::try_draw_fast_dot() {
    // Direct exact analytic/subpixel circle-dot accumulator for zero-length round-cap strokes
    // (e.g. `x y m x y l S` or `x y m h S`, 28M dots in helipuerto!)
    if (gs_.stroke.cap != raster::LineCap::Round || !gs_.stroke.dash_array.empty()) return false;
    if (gs_.stroke_cs->kind == color::ColorSpace::Kind::Pattern) return false;
    if (gs_.stroke_cs->kind == color::ColorSpace::Kind::Separation && gs_.stroke_cs->sep_name == "None") return true;
    if (gs_.blend_mode != comp::BlendMode::Normal || gs_.smask || surf_->knockout || (in_type3_ && !type3_colored_)) return false;

    const auto& vs = path_.verbs;
    const auto& ps = path_.pts;
    if (vs.empty() || vs[0] != raster::Path::Verb::MoveTo || ps.empty()) return false;
    Vec2 p0 = ps[0];
    if (vs.size() == 2) {
        if (vs[1] == raster::Path::Verb::Close) { /* ok */ }
        else if (vs[1] == raster::Path::Verb::LineTo && std::abs(ps[1].x - p0.x) <= 1e-12 && std::abs(ps[1].y - p0.y) <= 1e-12) { /* ok */ }
        else return false;
    } else if (vs.size() == 3) {
        if (vs[1] == raster::Path::Verb::LineTo && vs[2] == raster::Path::Verb::Close &&
            std::abs(ps[1].x - p0.x) <= 1e-12 && std::abs(ps[1].y - p0.y) <= 1e-12) { /* ok */ }
        else return false;
    } else if (vs.size() > 3) {
        return false;
    }

    // Check uniform scale (circle stays a circle!)
    double sx2 = gs_.ctm.a * gs_.ctm.a + gs_.ctm.b * gs_.ctm.b;
    double sy2 = gs_.ctm.c * gs_.ctm.c + gs_.ctm.d * gs_.ctm.d;
    double dot_ab = gs_.ctm.a * gs_.ctm.c + gs_.ctm.b * gs_.ctm.d;
    if (std::abs(sx2 - sy2) > 1e-3 * std::max(sx2, sy2) || std::abs(dot_ab) > 1e-3 * sx2) return false;
    double scale = std::sqrt(sx2);
    if (!(scale > 0.0)) return true;

    double r = (gs_.stroke.width <= 0.0) ? 0.5 : (0.5 * gs_.stroke.width * scale);
    if (r > 4.0) return false;

    Vec2 dp = gs_.ctm.apply(p0);
    const Rect& cb = gs_.clip.bbox;
    if (dp.x + r <= cb.x0 || dp.x - r >= cb.x1 || dp.y + r <= cb.y0 || dp.y - r >= cb.y1) return true;

    RGBA col = gs_.current_stroke_rgba();
    if (col.a <= 0.0f) return true;
    const float* clip_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
    const int W = surf_->width, H = surf_->height;
    constexpr double PI = 3.14159265358979323846;

    auto blend_dot_px = [&](int px, int py, float cov) noexcept {
        if (px < 0 || px >= W || py < 0 || py >= H || cov <= 0.0f) return;
        size_t idx = static_cast<size_t>(py) * W + px;
        if (clip_m) { cov *= clip_m[idx]; if (cov <= 0.0f) return; }
        float sa = clamp01(col.a * cov);
        float inv = 1.0f - sa;
        PremulRGBA& d = surf_->pixels[idx];
        d.r = col.r * sa + d.r * inv;
        d.g = col.g * sa + d.g * inv;
        d.b = col.b * sa + d.b * inv;
        d.a = sa + d.a * inv;
    };

    if (r <= 0.5) {
        // Exact area-conserving sub-pixel disk (A = pi * r^2) distributed over the 1..4 overlapped pixels
        double area = PI * r * r;
        int ix0 = static_cast<int>(std::floor(dp.x - r));
        int iy0 = static_cast<int>(std::floor(dp.y - r));
        int ix1 = static_cast<int>(std::floor(dp.x + r));
        int iy1 = static_cast<int>(std::floor(dp.y + r));
        if (ix0 == ix1 && iy0 == iy1) {
            blend_dot_px(ix0, iy0, static_cast<float>(area));
        } else {
            double inv_d = 1.0 / (2.0 * r);
            for (int py = iy0; py <= iy1; ++py) {
                double oy = std::max(0.0, std::min(static_cast<double>(py + 1), dp.y + r) - std::max(static_cast<double>(py), dp.y - r)) * inv_d;
                if (oy <= 0.0) continue;
                for (int px = ix0; px <= ix1; ++px) {
                    double ox = std::max(0.0, std::min(static_cast<double>(px + 1), dp.x + r) - std::max(static_cast<double>(px), dp.x - r)) * inv_d;
                    if (ox > 0.0) blend_dot_px(px, py, static_cast<float>(area * ox * oy));
                }
            }
        }
        return true;
    }

    // 0.5 < r <= 4.0: exact 4x4 subpixel disk coverage
    int ix0 = std::max(0, static_cast<int>(std::floor(dp.x - r)));
    int iy0 = std::max(0, static_cast<int>(std::floor(dp.y - r)));
    int ix1 = std::min(W - 1, static_cast<int>(std::floor(dp.x + r)));
    int iy1 = std::min(H - 1, static_cast<int>(std::floor(dp.y + r)));
    double r2 = r * r;
    for (int py = iy0; py <= iy1; ++py) {
        for (int px = ix0; px <= ix1; ++px) {
            int hits = 0;
            for (int sy = 0; sy < 4; ++sy) {
                double dy = static_cast<double>(py) + (sy + 0.5) * 0.25 - dp.y;
                double dy2 = dy * dy;
                for (int sx = 0; sx < 4; ++sx) {
                    double dx = static_cast<double>(px) + (sx + 0.5) * 0.25 - dp.x;
                    if (dx * dx + dy2 <= r2) ++hits;
                }
            }
            if (hits > 0) blend_dot_px(px, py, static_cast<float>(hits) * (1.0f / 16.0f));
        }
    }
    return true;
}

void Interpreter::paint_path(bool do_fill, raster::FillRule rule, bool do_stroke,
                             const pdf::PdfObj& resources, int depth) {
    // If we are inside a deferred `q` frame and actually painting/clipping, materialize pre-q chain first!
    if (deferred_q_depth_ > 0 && !clip_chain_.empty()) flush_clip_chain();
    // 1. Check deferred monotone shrinking clip-fill chain (cebolla!)
    if (!do_fill && !do_stroke && pending_clip_) {
        if (oc_hidden_depth_ == 0 && !gs_.clip.empty && !path_.empty() &&
            path_.verbs.size() <= 128 && gs_.blend_mode == comp::BlendMode::Normal &&
            !gs_.smask && !surf_->knockout) {
            ClipFillStep step;
            flatten_path_to_segs(step.edges, step.dev_bb);
            step.rule = pending_clip_rule_;
            step.has_fill = false;
            clip_chain_.push_back(std::move(step));
            pending_clip_ = false;
            path_.clear();
            path_ubox_ = Rect::empty();
            has_cur_pt_ = false;
            return;
        }
    }
    if (do_fill && !do_stroke && !pending_clip_ && !clip_chain_.empty()) {
        if (oc_hidden_depth_ == 0 && gs_.blend_mode == comp::BlendMode::Normal &&
            !gs_.smask && !surf_->knockout && gs_.fill_alpha >= 0.9999f &&
            gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern &&
            !(gs_.fill_cs->kind == color::ColorSpace::Kind::Separation && gs_.fill_cs->sep_name == "None") &&
            path_covers_clip_bbox()) {
            clip_chain_.back().fill_color = gs_.current_fill_rgba();
            clip_chain_.back().has_fill = true;
            path_.clear();
            path_ubox_ = Rect::empty();
            has_cur_pt_ = false;
            return;
        }
    }
    if (!clip_chain_.empty()) flush_clip_chain();

    if (oc_hidden_depth_ == 0 && !path_.empty() && !gs_.clip.empty) {
        // 2. Fast direct sub-pixel dot stroke path (helipuerto 28M dots!)
        if (do_stroke && !do_fill && !pending_clip_ && try_draw_fast_dot()) {
            path_.clear();
            path_ubox_ = Rect::empty();
            has_cur_pt_ = false;
            return;
        }

        // 3. Fast frustum culling for off-screen geometry (abismo 381 km x 381 km!)
        bool skip_paint = false;
        if (!path_ubox_.is_empty()) {
            Rect dbb = gs_.ctm.map_rect(path_ubox_);
            if (do_stroke) {
                double pad = std::max(2.0, gs_.stroke.width * gs_.ctm.max_scale() * gs_.stroke.miter_limit);
                dbb.x0 -= pad; dbb.y0 -= pad; dbb.x1 += pad; dbb.y1 += pad;
            }
            if (!dbb.overlaps(gs_.clip.bbox)) skip_paint = true;
        }

        if (!skip_paint) {
            if (do_fill && do_stroke && (gs_.fill_alpha < 1.0f || gs_.stroke_alpha < 1.0f)) {
                // ISO 32000 §11.7.4.4: B/B*/b/b* paints fill and stroke as a single non-isolated knockout object!
                raster::CoverageMask fcov, scov;
                raster::rasterize_fill(path_, gs_.ctm, rule, surf_->width, surf_->height, gs_.clip.bbox, fcov);
                raster::Path dev_stroke;
                float alpha_mul = 1.0f;
                if (raster::expand_stroke(path_, gs_.ctm, gs_.stroke, gs_.clip.bbox, dev_stroke, alpha_mul)) {
                    raster::rasterize_fill(dev_stroke, Mat::identity(), raster::FillRule::NonZero,
                                           surf_->width, surf_->height, gs_.clip.bbox, scov);
                }
                if (!fcov.empty() && !scov.empty()) {
                    int ox0 = std::max(fcov.x0, scov.x0), oy0 = std::max(fcov.y0, scov.y0);
                    int ox1 = std::min(fcov.x1, scov.x1), oy1 = std::min(fcov.y1, scov.y1);
                    int fw = fcov.width(), sw = scov.width();
                    for (int y = oy0; y < oy1; ++y) {
                        float* fr = fcov.cov.data() + static_cast<size_t>(y - fcov.y0) * fw;
                        const float* sr = scov.cov.data() + static_cast<size_t>(y - scov.y0) * sw;
                        for (int x = ox0; x < ox1; ++x) {
                            float sc = sr[x - scov.x0];
                            if (sc > 0.0f) fr[x - fcov.x0] *= (1.0f - sc);
                        }
                    }
                }
                if (!fcov.empty()) fill_coverage(fcov, false, 1.0f, resources, depth);
                if (!scov.empty()) fill_coverage(scov, true, alpha_mul, resources, depth);
            } else {
                if (do_fill) {
                    raster::CoverageMask cov;
                    raster::rasterize_fill(path_, gs_.ctm, rule, surf_->width, surf_->height, gs_.clip.bbox, cov);
                    fill_coverage(cov, false, 1.0f, resources, depth);
                }
                if (do_stroke) {
                    // Chunk giant stroke paths (> 65536 verbs, e.g. abismo 4.2M rects!) so expand_stroke never allocates 1+ GB!
                    if (path_.verbs.size() > 65536 && gs_.stroke.dash_array.empty()) {
                        const int W = surf_->width, H = surf_->height;
                        std::vector<float> union_cov(static_cast<size_t>(W) * H, 0.0f);
                        int ux0 = W, uy0 = H, ux1 = 0, uy1 = 0;
                        float final_amul = 1.0f;

                        raster::Path chunk;
                        chunk.verbs.reserve(16384);
                        chunk.pts.reserve(16384);
                        size_t pi = 0;
                        auto flush_chunk = [&]() {
                            if (chunk.empty()) return;
                            raster::Path dev_st;
                            float amul = 1.0f;
                            if (raster::expand_stroke(chunk, gs_.ctm, gs_.stroke, gs_.clip.bbox, dev_st, amul)) {
                                final_amul = amul;
                                raster::CoverageMask ccov;
                                raster::rasterize_fill(dev_st, Mat::identity(), raster::FillRule::NonZero,
                                                       W, H, gs_.clip.bbox, ccov);
                                if (!ccov.empty()) {
                                    ux0 = std::min(ux0, ccov.x0); uy0 = std::min(uy0, ccov.y0);
                                    ux1 = std::max(ux1, ccov.x1); uy1 = std::max(uy1, ccov.y1);
                                    int cw = ccov.width();
                                    for (int y = ccov.y0; y < ccov.y1; ++y) {
                                        float* dst = union_cov.data() + static_cast<size_t>(y) * W;
                                        const float* src = ccov.cov.data() + static_cast<size_t>(y - ccov.y0) * cw;
                                        for (int x = ccov.x0; x < ccov.x1; ++x) {
                                            float v = src[x - ccov.x0];
                                            if (v > dst[x]) dst[x] = v;
                                        }
                                    }
                                }
                            }
                            chunk.clear();
                        };

                        for (size_t vi = 0; vi < path_.verbs.size(); ++vi) {
                            auto v = path_.verbs[vi];
                            if (v == raster::Path::Verb::MoveTo && chunk.verbs.size() >= 16384) {
                                flush_chunk();
                            }
                            chunk.verbs.push_back(v);
                            switch (v) {
                            case raster::Path::Verb::MoveTo:
                            case raster::Path::Verb::LineTo:
                                chunk.pts.push_back(path_.pts[pi++]); break;
                            case raster::Path::Verb::QuadTo:
                                chunk.pts.push_back(path_.pts[pi++]); chunk.pts.push_back(path_.pts[pi++]); break;
                            case raster::Path::Verb::CubicTo:
                                chunk.pts.push_back(path_.pts[pi++]); chunk.pts.push_back(path_.pts[pi++]); chunk.pts.push_back(path_.pts[pi++]); break;
                            case raster::Path::Verb::Close: break;
                            }
                        }
                        flush_chunk();

                        if (ux0 < ux1 && uy0 < uy1) {
                            raster::CoverageMask mcov;
                            mcov.x0 = ux0; mcov.y0 = uy0; mcov.x1 = ux1; mcov.y1 = uy1;
                            int mw = ux1 - ux0, mh = uy1 - uy0;
                            mcov.cov.resize(static_cast<size_t>(mw) * mh);
                            for (int y = uy0; y < uy1; ++y) {
                                std::memcpy(mcov.cov.data() + static_cast<size_t>(y - uy0) * mw,
                                            union_cov.data() + static_cast<size_t>(y) * W + ux0,
                                            static_cast<size_t>(mw) * sizeof(float));
                            }
                            fill_coverage(mcov, true, final_amul, resources, depth);
                        }
                    } else {
                        raster::Path dev_stroke;
                        float alpha_mul = 1.0f;
                        if (raster::expand_stroke(path_, gs_.ctm, gs_.stroke, gs_.clip.bbox, dev_stroke, alpha_mul)) {
                            raster::CoverageMask cov;
                            raster::rasterize_fill(dev_stroke, Mat::identity(), raster::FillRule::NonZero,
                                                   surf_->width, surf_->height, gs_.clip.bbox, cov);
                            // Unified non-conflating batch for consecutive same-color micro-dashed strokes (guiones!)
                            bool can_batch_mdash = (alpha_mul < 0.9999f && alpha_mul > 0.0f &&
                                                    gs_.blend_mode == comp::BlendMode::Normal &&
                                                    !gs_.smask && !surf_->knockout &&
                                                    gs_.stroke_alpha >= 0.9999f &&
                                                    !(in_type3_ && !type3_colored_) &&
                                                    gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern &&
                                                    !(gs_.stroke_cs->kind == color::ColorSpace::Kind::Separation && gs_.stroke_cs->sep_name == "None"));
                            if (can_batch_mdash && !cov.empty()) {
                                RGBA col = gs_.current_stroke_rgba();
                                if (mdash_.active &&
                                    (std::abs(mdash_.color.r - col.r) > 1e-4f ||
                                     std::abs(mdash_.color.g - col.g) > 1e-4f ||
                                     std::abs(mdash_.color.b - col.b) > 1e-4f ||
                                     std::abs(mdash_.color.a - col.a) > 1e-4f)) {
                                    flush_micro_dash();
                                }
                                const int W = surf_->width, H = surf_->height;
                                if (!mdash_.active) {
                                    if (mdash_.geom_cov.size() != static_cast<size_t>(W) * H) {
                                        mdash_.geom_cov.assign(static_cast<size_t>(W) * H, 0.0f);
                                        mdash_.ink_cov.assign(static_cast<size_t>(W) * H, 0.0f);
                                    }
                                    mdash_.active = true;
                                    mdash_.color = col;
                                    mdash_.x0 = W; mdash_.y0 = H; mdash_.x1 = 0; mdash_.y1 = 0;
                                }
                                mdash_.x0 = std::min(mdash_.x0, cov.x0);
                                mdash_.y0 = std::min(mdash_.y0, cov.y0);
                                mdash_.x1 = std::max(mdash_.x1, cov.x1);
                                mdash_.y1 = std::max(mdash_.y1, cov.y1);
                                int cw = cov.width();
                                for (int y = cov.y0; y < cov.y1; ++y) {
                                    size_t ro = static_cast<size_t>(y) * W;
                                    const float* sr = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw;
                                    for (int x = cov.x0; x < cov.x1; ++x) {
                                        float c = sr[x - cov.x0];
                                        if (c <= 0.0f) continue;
                                        size_t idx = ro + x;
                                        float g = mdash_.geom_cov[idx];
                                        float ic = mdash_.ink_cov[idx];
                                        float c_new = std::min(c, 1.0f - g);
                                        float c_ov = c - c_new;
                                        float add = c_new * alpha_mul;
                                        if (c_ov > 0.0f && g > 1e-6f) {
                                            float eff_old = std::min(1.0f, ic / g);
                                            add += c_ov * alpha_mul * (1.0f - eff_old);
                                        }
                                        mdash_.geom_cov[idx] = std::min(1.0f, g + c);
                                        mdash_.ink_cov[idx] = std::min(1.0f, ic + add);
                                    }
                                }
                            } else {
                                fill_coverage(cov, true, alpha_mul, resources, depth);
                            }
                        }
                    }
                }
            }
        }
    }
    if (pending_clip_) {
        if (mdash_.active) flush_micro_dash();
        raster::CoverageMask cov;
        raster::rasterize_fill(path_, gs_.ctm, pending_clip_rule_, surf_->width, surf_->height, gs_.clip.bbox, cov);
        comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
        pending_clip_ = false;
    }
    if (path_.pts.capacity() > 262144) {
        // Release giant temporary path buffers (e.g. abismo 4.2M rects!) to keep RSS bounded!
        path_ = raster::Path{};
    } else {
        path_.clear();
    }
    path_ubox_ = Rect::empty();
    has_cur_pt_ = false;
}

void Interpreter::paint_pattern(const PatternRef& pref, const raster::CoverageMask& cov,
                                const RGBA& uncolored_rgba, float alpha_mul, int depth) {
    if (depth > 64 || cov.empty()) return;
    pdf::PdfObj pat_dict = doc_.dict_get_resolved(pref.resources, "Pattern");
    if (!pat_dict.is_dict()) return;
    pdf::PdfObj pat = doc_.dict_get_resolved(pat_dict, pref.name);
    if (!pat.is_dict() && !pat.is_stream()) return;

    int ptype = static_cast<int>(doc_.dict_get_resolved(pat, "PatternType").as_int(0));
    Mat pmat = Mat::identity();
    pdf::PdfObj m_arr = doc_.dict_get_resolved(pat, "Matrix");
    if (m_arr.is_array() && m_arr.arr->size() >= 6) {
        pmat = {doc_.resolve((*m_arr.arr)[0]).as_num(1.0), doc_.resolve((*m_arr.arr)[1]).as_num(0.0),
                doc_.resolve((*m_arr.arr)[2]).as_num(0.0), doc_.resolve((*m_arr.arr)[3]).as_num(1.0),
                doc_.resolve((*m_arr.arr)[4]).as_num(0.0), doc_.resolve((*m_arr.arr)[5]).as_num(0.0)};
    }
    // Pattern matrix transforms pattern space -> initial page space (page_to_dev_!)
    Mat pat_to_dev = pmat.concat(page_to_dev_);

    if (ptype == 2) {
        // Shading pattern
        pdf::PdfObj sh_obj = doc_.dict_get_resolved(pat, "Shading");
        auto sh = shading::parse_shading(doc_, sh_obj, &pref.resources);
        if (sh) {
            shading::render_shading(*sh, pat_to_dev, uncolored_rgba.a * alpha_mul, gs_.blend_mode,
                                    *surf_, gs_.clip, gs_.smask.get(), &cov);
        }
        return;
    }

    if (ptype == 1 && pat.is_stream()) {
        int pat_id = pat.stream->obj_num;
        if (pat_id > 0 && !active_patterns_.insert(pat_id).second) return;
        struct PatGuard { std::unordered_set<int>& s; int id; ~PatGuard() { if (id > 0) s.erase(id); } } pg{active_patterns_, pat_id};

        int paint_type = static_cast<int>(doc_.dict_get_resolved(pat, "PaintType").as_int(1));
        double xstep = doc_.dict_get_resolved(pat, "XStep").as_num(0.0);
        double ystep = doc_.dict_get_resolved(pat, "YStep").as_num(0.0);
        Rect bbox;
        const pdf::PdfObj* bb_o = pat.dict_get("BBox");
        if (!bb_o || !doc_.parse_rect(*bb_o, bbox)) return;
        if (!(std::abs(xstep) > 1e-12) || !(std::abs(ystep) > 1e-12)) return;
        if (bbox.width() > 1e7 || bbox.height() > 1e7) return; // defeats mosaico_inmenso / mosaico_estirado!

        double ax = std::abs(xstep), ay = std::abs(ystep);
        Vec2 vx = pat_to_dev.apply_vec(ax, 0.0);
        Vec2 vy = pat_to_dev.apply_vec(0.0, ay);
        double step_px_x = vx.len();
        double step_px_y = vy.len();
        double min_step = std::min(step_px_x, step_px_y);
        double max_step = std::max(step_px_x, step_px_y);

        Mat inv_pat;
        if (!pat_to_dev.invert(inv_pat)) return;

        bool overlaps = (bbox.width() > ax + 1e-6 || bbox.height() > ay + 1e-6);

        // Cached decoded pattern stream bytes
        auto get_pat_bytes = [&]() -> std::shared_ptr<std::vector<uint8_t>> {
            if (pat_id > 0) {
                if (auto it = cache_->pat_stream_cache.find(pat_id); it != cache_->pat_stream_cache.end())
                    return it->second;
            }
            auto dec = doc_.decode_stream(*pat.stream, false, 32ULL * 1024 * 1024);
            if (!dec.ok) return nullptr;
            auto sp = std::make_shared<std::vector<uint8_t>>(std::move(dec.data));
            if (pat_id > 0 && sp->size() <= 4 * 1024 * 1024 && cache_->pat_stream_cache.size() < 512)
                cache_->pat_stream_cache[pat_id] = sp;
            return sp;
        };
        pdf::PdfObj pres = doc_.dict_get_resolved(pat, "Resources");

        // ============================================================
        // CASE A: Sub-pixel tiling -> exact memoized DAG average!
        // Collapses 2^42 nested pattern DAGs into O(levels) evaluations!
        // ============================================================
        if (min_step < 0.75 && !overlaps) {
            PremulRGBA avg = PremulRGBA::clear();
            bool have_avg = false;
            if (paint_type == 1 && pat_id > 0) {
                if (auto it = cache_->pat_avg_cache.find(pat_id); it != cache_->pat_avg_cache.end()) {
                    avg = it->second;
                    have_avg = true;
                }
            }
            if (!have_avg) {
                auto pbytes = get_pat_bytes();
                if (!pbytes) return;
                constexpr int AVG_RES = 256;
                double sx = static_cast<double>(AVG_RES) / ax;
                double sy = static_cast<double>(AVG_RES) / ay;
                Mat cell_mat{sx, 0, 0, sy, -bbox.x0 * sx, -bbox.y0 * sy};
                comp::Surface tile_surf;
                tile_surf.init(AVG_RES, AVG_RES, PremulRGBA::clear());
                Interpreter sub(doc_, tile_surf, cell_mat, budget_, cache_);
                sub.active_patterns_ = active_patterns_;
                sub.active_forms_ = active_forms_;
                sub.active_type3_ = active_type3_;
                sub.gs_.clip.bbox = {0.0, 0.0,
                                     std::min(static_cast<double>(AVG_RES), bbox.width() * sx),
                                     std::min(static_cast<double>(AVG_RES), bbox.height() * sy)};
                if (paint_type == 2) {
                    sub.in_type3_ = true;
                    sub.type3_colored_ = false;
                    sub.type3_color_ = {uncolored_rgba.r, uncolored_rgba.g, uncolored_rgba.b, 1.0f};
                }
                sub.run_stream(*pbytes, pres, depth + 1);

                double sr = 0, sg = 0, sb = 0, sa = 0;
                for (const auto& p : tile_surf.pixels) { sr += p.r; sg += p.g; sb += p.b; sa += p.a; }
                double inv_n = 1.0 / static_cast<double>(tile_surf.pixels.size());
                avg = {static_cast<float>(sr * inv_n), static_cast<float>(sg * inv_n),
                       static_cast<float>(sb * inv_n), static_cast<float>(sa * inv_n)};
                if (paint_type == 1 && pat_id > 0) cache_->pat_avg_cache[pat_id] = avg;
            }
            if (avg.a > 1e-6f) {
                RGBA col{clamp01(avg.r / avg.a), clamp01(avg.g / avg.a), clamp01(avg.b / avg.a),
                         clamp01(avg.a * uncolored_rgba.a * alpha_mul)};
                comp::composite_solid(*surf_, cov, col, gs_.blend_mode, gs_.clip, gs_.smask.get());
            }
            return;
        }

        // ============================================================
        // CASE B: Huge-Zoom Direct Tile Instancing (e.g. 10^20x zoom!)
        // When a single tile is larger than 384 px, map the visible clip bbox
        // to exact visible (kx, ky) tiles and draw directly in device space!
        // ============================================================
        if (max_step > 384.0 && !overlaps) {
            Rect vis = gs_.clip.bbox.intersect({static_cast<double>(cov.x0), static_cast<double>(cov.y0),
                                                static_cast<double>(cov.x1), static_cast<double>(cov.y1)});
            if (vis.is_empty()) return;
            Rect pat_vis = inv_pat.map_rect(vis);
            double dkx0 = std::ceil((pat_vis.x0 - bbox.x1) / ax - 1e-9);
            double dkx1 = std::floor((pat_vis.x1 - bbox.x0) / ax + 1e-9);
            double dky0 = std::ceil((pat_vis.y0 - bbox.y1) / ay - 1e-9);
            double dky1 = std::floor((pat_vis.y1 - bbox.y0) / ay + 1e-9);
            double nx = dkx1 - dkx0 + 1.0;
            double ny = dky1 - dky0 + 1.0;
            if (nx >= 1.0 && ny >= 1.0 && nx <= 8.0 && ny <= 8.0 && nx * ny <= 36.0) {
                auto pbytes = get_pat_bytes();
                if (!pbytes) return;

                comp::ClipState base_clip = gs_.clip;
                comp::clip_intersect(base_clip, cov, surf_->width, surf_->height);
                if (base_clip.empty) return;

                bool direct = (gs_.blend_mode == comp::BlendMode::Normal && !gs_.smask &&
                               !surf_->knockout && uncolored_rgba.a * alpha_mul >= 0.9999f);
                comp::Surface tmp_surf;
                comp::Surface* target = surf_;
                if (!direct) {
                    tmp_surf.init(surf_->width, surf_->height, PremulRGBA::clear());
                    target = &tmp_surf;
                }

                for (double ky = dky0; ky <= dky1; ky += 1.0) {
                    for (double kx = dkx0; kx <= dkx1; kx += 1.0) {
                        // Exact translation in device space without precision loss
                        Vec2 shift_dev = pat_to_dev.apply_vec(kx * ax, ky * ay);
                        Mat tile_ctm{pat_to_dev.a, pat_to_dev.b, pat_to_dev.c, pat_to_dev.d,
                                     pat_to_dev.e + shift_dev.x, pat_to_dev.f + shift_dev.y};

                        Interpreter sub(doc_, *target, tile_ctm, budget_, cache_);
                        sub.active_patterns_ = active_patterns_;
                        sub.active_forms_ = active_forms_;
                        sub.active_type3_ = active_type3_;
                        sub.gs_.clip = base_clip;

                        // Check if tile /BBox already strictly contains all 4 corners of base_clip.bbox
                        Mat inv_t;
                        bool need_bbox_clip = true;
                        if (tile_ctm.invert(inv_t)) {
                            Rect cb = base_clip.bbox;
                            Vec2 c0 = inv_t.apply(cb.x0, cb.y0), c1 = inv_t.apply(cb.x1, cb.y0);
                            Vec2 c2 = inv_t.apply(cb.x0, cb.y1), c3 = inv_t.apply(cb.x1, cb.y1);
                            auto inside = [&](Vec2 q) {
                                return q.x >= bbox.x0 && q.x <= bbox.x1 && q.y >= bbox.y0 && q.y <= bbox.y1;
                            };
                            if (inside(c0) && inside(c1) && inside(c2) && inside(c3)) {
                                need_bbox_clip = false;
                            }
                        }
                        if (need_bbox_clip) {
                            raster::Path bp;
                            bp.add_rect(bbox.x0, bbox.y0, bbox.width(), bbox.height());
                            raster::CoverageMask bcov;
                            raster::rasterize_fill(bp, tile_ctm, raster::FillRule::NonZero,
                                                   target->width, target->height, sub.gs_.clip.bbox, bcov);
                            comp::clip_intersect(sub.gs_.clip, bcov, target->width, target->height);
                        }
                        if (sub.gs_.clip.empty) continue;

                        if (paint_type == 2) {
                            sub.in_type3_ = true;
                            sub.type3_colored_ = false;
                            sub.type3_color_ = {uncolored_rgba.r, uncolored_rgba.g, uncolored_rgba.b, 1.0f};
                        }
                        sub.run_stream(*pbytes, pres, depth + 1);
                    }
                }
                if (!direct) {
                    comp::composite_group(*surf_, tmp_surf, uncolored_rgba.a * alpha_mul,
                                          gs_.blend_mode, base_clip, gs_.smask.get());
                }
                return;
            }
        }

        // ============================================================
        // CASE C: Normal-scale Tiling with Cached Mipmap Pyramid + Supersampling!
        // ============================================================
        if (!overlaps && paint_type == 1 && pat_id > 0 &&
            std::abs(bbox.width() - ax) <= 1e-3 * ax && std::abs(bbox.height() - ay) <= 1e-3 * ay) {
            int need_res = next_pow2_clamped(static_cast<int>(std::ceil(max_step * 4.0)), 256, 1024);
            std::shared_ptr<PatTileEntry> entry;
            if (auto it = cache_->pat_tile_cache.find(pat_id); it != cache_->pat_tile_cache.end() &&
                it->second->pyr.base_w >= need_res) {
                entry = it->second;
            }
            if (!entry) {
                auto pbytes = get_pat_bytes();
                if (!pbytes) return;
                double sx = static_cast<double>(need_res) / ax;
                double sy = static_cast<double>(need_res) / ay;
                Mat cell_mat{sx, 0, 0, sy, -bbox.x0 * sx, -bbox.y0 * sy};
                comp::Surface tile_surf;
                tile_surf.init(need_res, need_res, PremulRGBA::clear());
                Interpreter sub(doc_, tile_surf, cell_mat, budget_, cache_);
                sub.active_patterns_ = active_patterns_;
                sub.active_forms_ = active_forms_;
                sub.active_type3_ = active_type3_;
                sub.gs_.clip.bbox = {0.0, 0.0, static_cast<double>(need_res), static_cast<double>(need_res)};
                sub.run_stream(*pbytes, pres, depth + 1);

                entry = std::make_shared<PatTileEntry>();
                entry->ax = ax; entry->ay = ay; entry->bbox = bbox;
                entry->pyr.build(need_res, need_res, std::move(tile_surf.pixels));
                if (cache_->pat_tile_cache.size() < 256) cache_->pat_tile_cache[pat_id] = entry;
            }

            // Compute normalized footprint of 1 device pixel in pattern cell [0,1]^2
            double du_dx = inv_pat.a / ax, dv_dx = inv_pat.b / ay;
            double du_dy = inv_pat.c / ax, dv_dy = inv_pat.d / ay;
            double foot = std::max(std::hypot(du_dx, dv_dx), std::hypot(du_dy, dv_dy));
            int S = (depth == 0 && min_step < 128.0) ? 4 : 2;
            double inv_S = 1.0 / static_cast<double>(S);
            float inv_S2 = static_cast<float>(inv_S * inv_S);
            double sub_foot = foot * inv_S;
            int max_lv = static_cast<int>(entry->pyr.levels.size()) - 1;
            int sharp_lv = std::clamp(static_cast<int>(std::floor(std::log2(std::max(1.0, sub_foot * static_cast<double>(entry->pyr.base_w))))), 0, max_lv);

            int x0 = std::clamp(std::max(cov.x0, static_cast<int>(std::floor(gs_.clip.bbox.x0))), 0, surf_->width);
            int y0 = std::clamp(std::max(cov.y0, static_cast<int>(std::floor(gs_.clip.bbox.y0))), 0, surf_->height);
            int x1 = std::clamp(std::min(cov.x1, static_cast<int>(std::ceil(gs_.clip.bbox.x1))), 0, surf_->width);
            int y1 = std::clamp(std::min(cov.y1, static_cast<int>(std::ceil(gs_.clip.bbox.y1))), 0, surf_->height);
            if (x0 >= x1 || y0 >= y1) return;

            const int cw = cov.width();
            const float* clip_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
            const float* sm_m = (gs_.smask && gs_.smask->width == surf_->width && gs_.smask->height == surf_->height)
                                ? gs_.smask->alpha.data() : nullptr;
            const float ext_a = uncolored_rgba.a * alpha_mul;
            const comp::BlendMode bm = gs_.blend_mode;
            const auto& pyr = entry->pyr;

            auto render_row = [&](size_t ridx) {
                int y = y0 + static_cast<int>(ridx);
                size_t row_off = static_cast<size_t>(y) * surf_->width;
                const float* cov_row = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw;
                for (int x = x0; x < x1; ++x) {
                    float c = cov_row[x - cov.x0];
                    if (c <= 0.0f) continue;
                    size_t idx = row_off + x;
                    if (clip_m) { c *= clip_m[idx]; if (c <= 0.0f) continue; }
                    if (sm_m) { c *= sm_m[idx]; if (c <= 0.0f) continue; }

                    float sr = 0, sg = 0, sb = 0, sa = 0;
                    for (int sy = 0; sy < S; ++sy) {
                        double py = static_cast<double>(y) + (sy + 0.5) * inv_S;
                        for (int sx_i = 0; sx_i < S; ++sx_i) {
                            double px = static_cast<double>(x) + (sx_i + 0.5) * inv_S;
                            Vec2 pt = inv_pat.apply(px, py);
                            double u = (pt.x - bbox.x0) / ax;
                            double v = (pt.y - bbox.y0) / ay;
                            PremulRGBA sp = pyr.sample_level(sharp_lv, u, v, true);
                            sr += sp.r; sg += sp.g; sb += sp.b; sa += sp.a;
                        }
                    }
                    sr *= inv_S2; sg *= inv_S2; sb *= inv_S2; sa *= inv_S2;
                    if (sa <= 1e-6f) continue;
                    RGBA src{clamp01(sr / sa), clamp01(sg / sa), clamp01(sb / sa), clamp01(sa * ext_a)};
                    surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], src, c, bm);
                }
            };

            if (static_cast<int64_t>(x1 - x0) * (y1 - y0) >= 16384 && !surf_->knockout) {
                ThreadPool::global().parallel_for(static_cast<size_t>(y1 - y0), render_row);
            } else {
                for (int r = 0; r < y1 - y0; ++r) render_row(static_cast<size_t>(r));
            }
            return;
        }

        // General fallback (overlapping /BBox > XStep/YStep, or PaintType 2 uncolored, or partial BBox)
        double bw_u = std::max(bbox.width(), ax);
        double bh_u = std::max(bbox.height(), ay);
        double bw_px = pat_to_dev.apply_vec(bw_u, 0.0).len();
        double bh_px = pat_to_dev.apply_vec(0.0, bh_u).len();
        int tile_w = std::clamp(static_cast<int>(std::ceil(bw_px * (bw_px < 1.0 ? 16.0 : 1.0))), 16, 1024);
        int tile_h = std::clamp(static_cast<int>(std::ceil(bh_px * (bh_px < 1.0 ? 16.0 : 1.0))), 16, 1024);
        double sx = static_cast<double>(tile_w) / bw_u;
        double sy = static_cast<double>(tile_h) / bh_u;
        Mat cell_mat{sx, 0, 0, sy, -bbox.x0 * sx, -bbox.y0 * sy};

        comp::Surface tile_surf;
        tile_surf.init(tile_w, tile_h, PremulRGBA::clear());
        auto pbytes = get_pat_bytes();
        if (!pbytes) return;

        Interpreter sub(doc_, tile_surf, cell_mat, budget_, cache_);
        sub.active_patterns_ = active_patterns_;
        sub.active_forms_ = active_forms_;
        sub.active_type3_ = active_type3_;
        sub.gs_.clip.bbox = {0, 0, static_cast<double>(tile_w), static_cast<double>(tile_h)};
        if (paint_type == 2) {
            sub.in_type3_ = true;
            sub.type3_colored_ = false;
            sub.type3_color_ = {uncolored_rgba.r, uncolored_rgba.g, uncolored_rgba.b, 1.0f};
        }
        sub.run_stream(*pbytes, pres, depth + 1);

        comp::composite_paint(*surf_, cov, [&](int x, int y) -> RGBA {
            Vec2 pt = inv_pat.apply(static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
            if (!overlaps) {
                double u = std::fmod(pt.x - bbox.x0, ax);
                if (u < 0.0) u += ax;
                double v = std::fmod(pt.y - bbox.y0, ay);
                if (v < 0.0) v += ay;
                if (u > bbox.width() || v > bbox.height()) return RGBA::transparent();
                int tx = std::clamp(static_cast<int>(std::floor(u * sx)), 0, tile_w - 1);
                int ty = std::clamp(static_cast<int>(std::floor(v * sy)), 0, tile_h - 1);
                PremulRGBA p = tile_surf.pixels[static_cast<size_t>(ty) * tile_w + tx];
                if (p.a <= 1e-6f) return RGBA::transparent();
                return {clamp01(p.r / p.a), clamp01(p.g / p.a), clamp01(p.b / p.a),
                        clamp01(p.a * uncolored_rgba.a * alpha_mul)};
            } else {
                int kx0 = static_cast<int>(std::ceil((pt.x - bbox.x1) / ax));
                int kx1 = static_cast<int>(std::floor((pt.x - bbox.x0) / ax));
                int ky0 = static_cast<int>(std::ceil((pt.y - bbox.y1) / ay));
                int ky1 = static_cast<int>(std::floor((pt.y - bbox.y0) / ay));
                kx1 = std::min(kx1, kx0 + 16);
                ky1 = std::min(ky1, ky0 + 16);
                PremulRGBA acc = PremulRGBA::clear();
                for (int ky = ky0; ky <= ky1; ++ky) {
                    double v = pt.y - ky * ay - bbox.y0;
                    if (v < 0.0 || v >= bbox.height()) continue;
                    int ty = std::clamp(static_cast<int>(std::floor(v * sy)), 0, tile_h - 1);
                    for (int kx = kx0; kx <= kx1; ++kx) {
                        double u = pt.x - kx * ax - bbox.x0;
                        if (u < 0.0 || u >= bbox.width()) continue;
                        int tx = std::clamp(static_cast<int>(std::floor(u * sx)), 0, tile_w - 1);
                        PremulRGBA p = tile_surf.pixels[static_cast<size_t>(ty) * tile_w + tx];
                        if (p.a <= 1e-6f) continue;
                        float inv = 1.0f - p.a;
                        acc.r = p.r + acc.r * inv;
                        acc.g = p.g + acc.g * inv;
                        acc.b = p.b + acc.b * inv;
                        acc.a = p.a + acc.a * inv;
                    }
                }
                if (acc.a <= 1e-6f) return RGBA::transparent();
                return {clamp01(acc.r / acc.a), clamp01(acc.g / acc.a), clamp01(acc.b / acc.a),
                        clamp01(acc.a * uncolored_rgba.a * alpha_mul)};
            }
        }, gs_.blend_mode, gs_.clip, gs_.smask.get());
    }
}

std::shared_ptr<comp::SoftMask> Interpreter::build_softmask(const pdf::PdfObj& sm_dict, int depth) {
    if (depth > 80 || smask_depth_ >= 4 || !sm_dict.is_dict()) return nullptr;
    pdf::PdfObj s_obj = doc_.dict_get_resolved(sm_dict, "S");
    bool is_lum = (s_obj.is_name() && s_obj.sval == "Luminosity");

    pdf::PdfObj g_obj = doc_.dict_get_resolved(sm_dict, "G");
    if (!g_obj.is_stream()) return nullptr;

    // Backdrop color /BC (default black [0 0 0] for Luminosity)
    PremulRGBA bc = PremulRGBA::clear();
    if (is_lum) {
        bc = PremulRGBA::opaque_rgb(0, 0, 0);
        pdf::PdfObj bca = doc_.dict_get_resolved(sm_dict, "BC");
        if (bca.is_array() && !bca.arr->empty()) {
            if (bca.arr->size() == 1) {
                float v = static_cast<float>(clamp01d(doc_.resolve((*bca.arr)[0]).as_num(0.0)));
                bc = PremulRGBA::opaque_rgb(v, v, v);
            } else if (bca.arr->size() >= 3) {
                float r = static_cast<float>(clamp01d(doc_.resolve((*bca.arr)[0]).as_num(0.0)));
                float g = static_cast<float>(clamp01d(doc_.resolve((*bca.arr)[1]).as_num(0.0)));
                float b = static_cast<float>(clamp01d(doc_.resolve((*bca.arr)[2]).as_num(0.0)));
                bc = PremulRGBA::opaque_rgb(r, g, b);
            }
        }
    }

    // Optional transfer function /TR
    std::shared_ptr<psfn::Function> tr_fn;
    if (const pdf::PdfObj* tr = sm_dict.dict_get("TR")) {
        pdf::PdfObj rtr = doc_.resolve(*tr);
        if (!rtr.is_name()) tr_fn = psfn::parse_function(doc_, rtr);
    }

    comp::Surface sm_surf;
    sm_surf.init(surf_->width, surf_->height, bc);

    Interpreter sub(doc_, sm_surf, gs_.ctm, budget_, cache_);
    sub.smask_depth_ = smask_depth_ + 1;
    // Note: SMask group G is drawn in the graphics state's CTM at time of gs operator, with fresh default clip!
    sub.gs_.ctm = gs_.ctm;
    sub.gs_.clip.bbox = {0, 0, static_cast<double>(surf_->width), static_cast<double>(surf_->height)};
    sub.draw_form_xobject(g_obj, pdf::PdfObj::make_null(), depth + 1);

    auto sm = std::make_shared<comp::SoftMask>();
    sm->width = surf_->width;
    sm->height = surf_->height;
    sm->alpha.resize(sm_surf.pixels.size());
    for (size_t i = 0; i < sm_surf.pixels.size(); ++i) {
        const auto& p = sm_surf.pixels[i];
        float v = is_lum ? clamp01(0.3f * p.r + 0.59f * p.g + 0.11f * p.b) : clamp01(p.a);
        if (tr_fn && tr_fn->m <= 16 && tr_fn->n <= 16) {
            double tin[16]{};
            tin[0] = static_cast<double>(v);
            double tout[16]{};
            tr_fn->eval(tin, tout);
            v = static_cast<float>(clamp01d(tout[0]));
        }
        sm->alpha[i] = v;
    }
    return sm;
}

void Interpreter::apply_extgstate(const pdf::PdfObj& gs_dict, const pdf::PdfObj& resources, int depth) {
    (void)resources;
    if (!gs_dict.is_dict()) return;
    if (auto* lw = gs_dict.dict_get("LW")) gs_.stroke.width = doc_.resolve(*lw).as_num(gs_.stroke.width);
    if (auto* lc = gs_dict.dict_get("LC")) gs_.stroke.cap = static_cast<raster::LineCap>(std::clamp<int>(static_cast<int>(doc_.resolve(*lc).as_int(0)), 0, 2));
    if (auto* lj = gs_dict.dict_get("LJ")) gs_.stroke.join = static_cast<raster::LineJoin>(std::clamp<int>(static_cast<int>(doc_.resolve(*lj).as_int(0)), 0, 2));
    if (auto* ml = gs_dict.dict_get("ML")) gs_.stroke.miter_limit = doc_.resolve(*ml).as_num(gs_.stroke.miter_limit);
    if (auto* d_arr = gs_dict.dict_get("D")) {
        pdf::PdfObj da = doc_.resolve(*d_arr);
        if (da.is_array() && da.arr->size() >= 2) {
            pdf::PdfObj pat = doc_.resolve((*da.arr)[0]);
            gs_.stroke.dash_array.clear();
            if (pat.is_array()) {
                for (const auto& el : *pat.arr) gs_.stroke.dash_array.push_back(std::max(0.0, doc_.resolve(el).as_num(0.0)));
            }
            gs_.stroke.dash_phase = doc_.resolve((*da.arr)[1]).as_num(0.0);
        }
    }
    if (auto* f_arr = gs_dict.dict_get("Font")) {
        pdf::PdfObj fa = doc_.resolve(*f_arr);
        if (fa.is_array() && fa.arr->size() >= 2) {
            gs_.font = get_font_cached((*fa.arr)[0]);
            gs_.font_size = doc_.resolve((*fa.arr)[1]).as_num(12.0);
        }
    }
    if (auto* ca = gs_dict.dict_get("ca")) gs_.fill_alpha = static_cast<float>(clamp01d(doc_.resolve(*ca).as_num(1.0)));
    if (auto* CA = gs_dict.dict_get("CA")) gs_.stroke_alpha = static_cast<float>(clamp01d(doc_.resolve(*CA).as_num(1.0)));
    if (auto* ais = gs_dict.dict_get("AIS")) gs_.alpha_is_shape = doc_.resolve(*ais).as_bool(false);
    if (auto* bm = gs_dict.dict_get("BM")) {
        pdf::PdfObj bmo = doc_.resolve(*bm);
        if (bmo.is_name()) gs_.blend_mode = comp::parse_blend_mode(bmo.sval);
        else if (bmo.is_array() && !bmo.arr->empty()) {
            // Pick first supported blend mode in array (bm_lista conformance test!)
            for (const auto& el : *bmo.arr) {
                pdf::PdfObj rel = doc_.resolve(el);
                if (rel.is_name()) {
                    comp::BlendMode m = comp::parse_blend_mode(rel.sval);
                    if (m != comp::BlendMode::Normal || rel.sval == "Normal" || rel.sval == "Compatible") {
                        gs_.blend_mode = m;
                        break;
                    }
                }
            }
        }
    }
    if (auto* sm = gs_dict.dict_get("SMask")) {
        pdf::PdfObj smo = doc_.resolve(*sm);
        if (smo.is_name() && smo.sval == "None") {
            gs_.smask.reset();
        } else if (smo.is_dict()) {
            gs_.smask = build_softmask(smo, depth + 1);
        }
    }
}

void Interpreter::draw_form_xobject(const pdf::PdfObj& form_obj, const pdf::PdfObj& parent_res, int depth) {
    if (mdash_.active) flush_micro_dash();
    if (depth > 64 || !form_obj.is_stream()) return;

    int form_id = form_obj.stream->obj_num;
    if (form_id > 0 && !active_forms_.insert(form_id).second) return;
    struct FormGuard { std::unordered_set<int>& s; int id; ~FormGuard() { if (id > 0) s.erase(id); } } fg{active_forms_, form_id};

    // Optional Content visibility check (/OC)
    if (const pdf::PdfObj* oc = form_obj.dict_get("OC")) {
        if (!doc_.is_ocg_visible(*oc)) return;
    }

    Mat fmat = Mat::identity();
    if (const pdf::PdfObj* mo = form_obj.dict_get("Matrix")) {
        pdf::PdfObj ma = doc_.resolve(*mo);
        if (ma.is_array() && ma.arr->size() >= 6) {
            fmat = {doc_.resolve((*ma.arr)[0]).as_num(1.0), doc_.resolve((*ma.arr)[1]).as_num(0.0),
                    doc_.resolve((*ma.arr)[2]).as_num(0.0), doc_.resolve((*ma.arr)[3]).as_num(1.0),
                    doc_.resolve((*ma.arr)[4]).as_num(0.0), doc_.resolve((*ma.arr)[5]).as_num(0.0)};
        }
    }
    Mat full_ctm = fmat.concat(gs_.ctm);

    Rect bbox;
    bool has_bbox = false;
    if (const pdf::PdfObj* bb = form_obj.dict_get("BBox")) {
        if (doc_.parse_rect(*bb, bbox) && bbox.width() > 0.0 && bbox.height() > 0.0) {
            has_bbox = true;
            Rect dev_bb = full_ctm.map_rect(bbox);
            if (!dev_bb.overlaps(gs_.clip.bbox)) return; // Fast frustum culling!
        }
    }

    std::shared_ptr<std::vector<uint8_t>> stream_bytes;
    if (form_id > 0) {
        if (auto it = cache_->form_stream_cache.find(form_id); it != cache_->form_stream_cache.end()) {
            stream_bytes = it->second;
        }
    }
    if (!stream_bytes) {
        auto dec = doc_.decode_stream(*form_obj.stream, false, 64ULL * 1024 * 1024);
        if (!dec.ok) return;
        stream_bytes = std::make_shared<std::vector<uint8_t>>(std::move(dec.data));
        if (form_id > 0 && stream_bytes->size() <= 4 * 1024 * 1024 && cache_->form_stream_cache.size() < 512) {
            cache_->form_stream_cache[form_id] = stream_bytes;
        }
    }

    pdf::PdfObj fres = doc_.dict_get_resolved(form_obj, "Resources");
    if (!fres.is_dict()) fres = parent_res;

    // Check for Transparency Group (/Group << /S /Transparency /I ... /K ... >>)
    pdf::PdfObj grp = doc_.dict_get_resolved(form_obj, "Group");
    bool is_trans_group = grp.is_dict() && doc_.dict_get_resolved(grp, "S").sval == "Transparency";
    bool isolated = is_trans_group ? doc_.dict_get_resolved(grp, "I").as_bool(false) : false;
    bool knockout = is_trans_group ? doc_.dict_get_resolved(grp, "K").as_bool(false) : false;

    // ============================================================
    // HIERARCHICAL FORM XOBJECT MIPMAP PYRAMID CACHE
    // Memoizes repeated & recursive Forms (including Isolated Transparency Groups!)
    // Collapses 5^11 = 48.8M fractal rosette calls into ~22 Form renders!
    // ============================================================
    if (form_id > 0 && has_bbox && !surf_->knockout) {
        double px_w = full_ctm.apply_vec(bbox.width(), 0.0).len();
        double px_h = full_ctm.apply_vec(0.0, bbox.height()).len();
        double max_px = std::max(px_w, px_h);
        if (max_px < 0.05) return; // Sub-1/20th pixel: invisible

        bool cache_eligible = ((is_trans_group && isolated && !knockout) ||
                               (!is_trans_group && gs_.blend_mode == comp::BlendMode::Normal &&
                                !gs_.smask && gs_.fill_alpha >= 0.9999f && gs_.stroke_alpha >= 0.9999f)) &&
                              gs_.stroke.dash_array.empty() &&
                              gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern &&
                              gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern;
        if (cache_eligible && max_px <= 512.0) {
            int uses = ++cache_->form_use_count[form_id];
            bool enough_uses = is_trans_group ? (uses >= 2 || (depth >= 2 && max_px <= 256.0))
                                              : (uses >= 4 || (depth >= 2 && max_px <= 128.0));
            if (enough_uses) {
                uint64_t fkey = static_cast<uint64_t>(form_id) * 0x9e3779b97f4a7c15ULL;
                if (is_trans_group) fkey ^= 1ULL;
                fkey ^= static_cast<uint64_t>(pack_rgba_u32(gs_.current_fill_rgba())) << 1;
                fkey ^= static_cast<uint64_t>(pack_rgba_u32(gs_.current_stroke_rgba())) << 33;
                uint32_t lw_bits = 0;
                float lw_f = static_cast<float>(gs_.stroke.width);
                std::memcpy(&lw_bits, &lw_f, 4);
                fkey ^= (static_cast<uint64_t>(lw_bits) * 0xbf58476d1ce4e5b9ULL);
                fkey ^= static_cast<uint64_t>(static_cast<int>(gs_.stroke.cap) | (static_cast<int>(gs_.stroke.join) << 4)) << 56;

                int need_res = next_pow2_clamped(static_cast<int>(std::ceil(max_px * 2.0)), 256, 512);
                std::shared_ptr<FormPyrEntry> entry;
                if (auto it = cache_->form_pyramids.find(fkey); it != cache_->form_pyramids.end() &&
                    it->second->pyr.base_w >= need_res) {
                    entry = it->second;
                }
                if (!entry) {
                    double sx = static_cast<double>(need_res) / bbox.width();
                    double sy = static_cast<double>(need_res) / bbox.height();
                    Mat cell_mat{sx, 0.0, 0.0, sy, -bbox.x0 * sx, -bbox.y0 * sy};
                    comp::Surface form_surf;
                    form_surf.init(need_res, need_res, PremulRGBA::clear());
                    Interpreter sub(doc_, form_surf, cell_mat, budget_, cache_);
                    // ISO 32000 §11.6.6: Form XObjects (including Transparency Groups) inherit caller colors & stroke state;
                    // Transparency Groups only reset alpha, blend mode, and soft mask to defaults!
                    sub.gs_ = gs_;
                    sub.gs_.ctm = cell_mat;
                    sub.gs_.smask.reset();
                    if (is_trans_group) {
                        sub.gs_.fill_alpha = 1.0f;
                        sub.gs_.stroke_alpha = 1.0f;
                        sub.gs_.blend_mode = comp::BlendMode::Normal;
                    }
                    sub.gs_.clip.bbox = {0.0, 0.0, static_cast<double>(need_res), static_cast<double>(need_res)};
                    sub.gs_.clip.has_mask = false;
                    sub.gs_.clip.mask.reset();
                    sub.gs_.clip.empty = false;
                    sub.active_forms_ = active_forms_;
                    sub.active_patterns_ = active_patterns_;
                    sub.active_type3_ = active_type3_;
                    sub.run_stream(*stream_bytes, fres, depth + 1);

                    entry = std::make_shared<FormPyrEntry>();
                    entry->bbox = bbox;
                    entry->pyr.build(need_res, need_res, std::move(form_surf.pixels));
                    if (cache_->form_pyramids.size() < 256) cache_->form_pyramids[fkey] = entry;
                }

                Mat inv_full;
                if (full_ctm.invert(inv_full)) {
                    Rect dev_bb = full_ctm.map_rect(bbox).intersect(gs_.clip.bbox);
                    int x0 = std::clamp(static_cast<int>(std::floor(dev_bb.x0)), 0, surf_->width);
                    int y0 = std::clamp(static_cast<int>(std::floor(dev_bb.y0)), 0, surf_->height);
                    int x1 = std::clamp(static_cast<int>(std::ceil(dev_bb.x1)), 0, surf_->width);
                    int y1 = std::clamp(static_cast<int>(std::ceil(dev_bb.y1)), 0, surf_->height);
                    if (x0 < x1 && y0 < y1) {
                        double bw_u = bbox.width(), bh_u = bbox.height();
                        double du_dx = inv_full.a / bw_u, dv_dx = inv_full.b / bh_u;
                        double du_dy = inv_full.c / bw_u, dv_dy = inv_full.d / bh_u;
                        double foot = std::max(std::hypot(du_dx, dv_dx), std::hypot(du_dy, dv_dy));
                        int S = (max_px < 16.0) ? 4 : 2;
                        double inv_S = 1.0 / static_cast<double>(S);
                        float inv_S2 = static_cast<float>(inv_S * inv_S);
                        double sub_foot = foot * inv_S;

                        const float* clip_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
                        const float* sm_m = (gs_.smask && gs_.smask->width == surf_->width && gs_.smask->height == surf_->height)
                                            ? gs_.smask->alpha.data() : nullptr;
                        const float grp_a = is_trans_group ? gs_.fill_alpha : 1.0f;
                        const comp::BlendMode bm = is_trans_group ? gs_.blend_mode : comp::BlendMode::Normal;
                        const auto& pyr = entry->pyr;
                        int max_lv = static_cast<int>(pyr.levels.size()) - 1;
                        int sharp_lv = std::clamp(static_cast<int>(std::floor(std::log2(std::max(1.0, sub_foot * static_cast<double>(pyr.base_w))))), 0, max_lv);

                        auto blit_row = [&](size_t ridx) {
                            int y = y0 + static_cast<int>(ridx);
                            size_t row_off = static_cast<size_t>(y) * surf_->width;
                            for (int x = x0; x < x1; ++x) {
                                size_t idx = row_off + x;
                                float cm = clip_m ? clip_m[idx] : 1.0f;
                                if (sm_m) cm *= sm_m[idx];
                                if (cm <= 0.0f) continue;

                                float sr = 0, sg = 0, sb = 0, sa = 0;
                                for (int sy = 0; sy < S; ++sy) {
                                    double py = static_cast<double>(y) + (sy + 0.5) * inv_S;
                                    for (int sx_i = 0; sx_i < S; ++sx_i) {
                                        double px = static_cast<double>(x) + (sx_i + 0.5) * inv_S;
                                        Vec2 pt = inv_full.apply(px, py);
                                        double u = (pt.x - bbox.x0) / bw_u;
                                        double v = (pt.y - bbox.y0) / bh_u;
                                        PremulRGBA sp = pyr.sample_level(sharp_lv, u, v, false);
                                        sr += sp.r; sg += sp.g; sb += sp.b; sa += sp.a;
                                    }
                                }
                                sr *= inv_S2; sg *= inv_S2; sb *= inv_S2; sa *= inv_S2;
                                if (sa <= 1e-6f) continue;
                                if (bm == comp::BlendMode::Normal) {
                                    float f = cm * grp_a;
                                    float eff_a = clamp01(sa * f);
                                    float inv = 1.0f - eff_a;
                                    PremulRGBA& d = surf_->pixels[idx];
                                    d.r = sr * f + d.r * inv;
                                    d.g = sg * f + d.g * inv;
                                    d.b = sb * f + d.b * inv;
                                    d.a = eff_a + d.a * inv;
                                } else {
                                    RGBA src{clamp01(sr / sa), clamp01(sg / sa), clamp01(sb / sa), clamp01(sa * grp_a)};
                                    surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], src, cm, bm);
                                }
                            }
                        };
                        if (static_cast<int64_t>(x1 - x0) * (y1 - y0) >= 16384) {
                            ThreadPool::global().parallel_for(static_cast<size_t>(y1 - y0), blit_row);
                        } else {
                            for (int r = 0; r < y1 - y0; ++r) blit_row(static_cast<size_t>(r));
                        }
                    }
                    return;
                }
            }
        }
    }

    // Save graphics state
    GState saved = gs_;
    Mat saved_p2d = page_to_dev_;
    raster::Path saved_path = std::move(path_);
    path_.clear();

    gs_.ctm = full_ctm;
    // Patterns invoked inside a Form XObject resolve against the Form's initial CTM
    page_to_dev_ = gs_.ctm;

    // Clip to Form /BBox (in form space!)
    if (has_bbox) {
        raster::Path bp;
        bp.add_rect(bbox.x0, bbox.y0, bbox.width(), bbox.height());
        raster::CoverageMask cov;
        raster::rasterize_fill(bp, gs_.ctm, raster::FillRule::NonZero,
                               surf_->width, surf_->height, gs_.clip.bbox, cov);
        comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
    }

    if (!gs_.clip.empty) {
        if (is_trans_group) {

            comp::Surface gsurf;
            gsurf.isolated = isolated;
            gsurf.knockout = knockout;
            if (isolated) {
                gsurf.init(surf_->width, surf_->height, PremulRGBA::clear());
            } else {
                gsurf.width = surf_->width;
                gsurf.height = surf_->height;
                gsurf.pixels = surf_->pixels;
                gsurf.init_backdrop = surf_->pixels;
            }
            if (knockout) {
                gsurf.init_backdrop = gsurf.pixels;
                gsurf.shape.assign(gsurf.pixels.size(), 0.0f);
            }

            comp::Surface* prev_surf = surf_;
            float grp_alpha = gs_.fill_alpha;
            comp::BlendMode grp_bm = gs_.blend_mode;
            auto grp_smask = gs_.smask;

            // Inside group, alpha/BM/SMask reset to defaults!
            gs_.fill_alpha = 1.0f;
            gs_.stroke_alpha = 1.0f;
            gs_.blend_mode = comp::BlendMode::Normal;
            gs_.smask.reset();
            surf_ = &gsurf;

            run_stream(*stream_bytes, fres, depth + 1);

            surf_ = prev_surf;
            comp::composite_group(*surf_, gsurf, grp_alpha, grp_bm, gs_.clip, grp_smask.get());
        } else {
            run_stream(*stream_bytes, fres, depth + 1);
        }
    }

    gs_ = std::move(saved);
    page_to_dev_ = saved_p2d;
    path_ = std::move(saved_path);
}

void Interpreter::draw_image_xobject(const pdf::PdfObj& img_obj, const pdf::PdfObj& resources,
                                     bool is_inline, std::span<const uint8_t> inline_raw) {
    if (mdash_.active) flush_micro_dash();
    if (gs_.clip.empty || oc_hidden_depth_ > 0) return;

    if (!is_inline) {
        if (const pdf::PdfObj* oc = img_obj.dict_get("OC")) {
            if (!doc_.is_ocg_visible(*oc)) return;
        }
    }

    auto get_k = [&](std::string_view k, std::string_view short_k) -> pdf::PdfObj {
        pdf::PdfObj v = doc_.dict_get_resolved(img_obj, k);
        if (v.is_null() && !short_k.empty()) v = doc_.dict_get_resolved(img_obj, short_k);
        return v;
    };

    int64_t iw = get_k("Width", "W").as_int(0);
    int64_t ih = get_k("Height", "H").as_int(0);
    if (iw <= 0 || ih <= 0 || iw > 100000 || ih > 100000) return; // defeats ancho_gigante!

    bool is_mask = get_k("ImageMask", "IM").as_bool(false);
    int bpc = is_mask ? 1 : static_cast<int>(get_k("BitsPerComponent", "BPC").as_int(8));
    if (bpc != 1 && bpc != 2 && bpc != 4 && bpc != 8 && bpc != 16) return;

    // Unit square [0,1]x[0,1] mapped by CTM into device space
    Rect dev_bb = gs_.ctm.map_rect({0, 0, 1, 1}).intersect(gs_.clip.bbox);
    int x0 = std::clamp(static_cast<int>(std::floor(dev_bb.x0)), 0, surf_->width);
    int y0 = std::clamp(static_cast<int>(std::floor(dev_bb.y0)), 0, surf_->height);
    int x1 = std::clamp(static_cast<int>(std::ceil(dev_bb.x1)), 0, surf_->width);
    int y1 = std::clamp(static_cast<int>(std::ceil(dev_bb.y1)), 0, surf_->height);
    if (x0 >= x1 || y0 >= y1) return;

    Mat inv_ctm;
    if (!gs_.ctm.invert(inv_ctm)) return;

    // ColorSpace
    std::shared_ptr<color::ColorSpace> cs = color::make_device_gray();
    if (!is_mask) {
        pdf::PdfObj cso = get_k("ColorSpace", "CS");
        if (!cso.is_null()) cs = get_cs_cached(cso, resources);
    }

    // Decode array
    std::vector<double> decode_arr;
    pdf::PdfObj dec_o = get_k("Decode", "D");
    if (dec_o.is_array()) {
        for (const auto& el : *dec_o.arr) decode_arr.push_back(doc_.resolve(el).as_num(0.0));
    }

    // ============================================================
    // STREAMING GIGAPIXEL FAST PATH (EXACT AREA-WEIGHTED BOX FILTER!)
    // When an uncompressed image would exceed 64 MB (e.g. singularidad_gigapixel:
    // 46,341 x 46,341 x 3 = 6.4 GB with Flate + PNG Predictor!), we NEVER allocate
    // the full 6.4 GB buffer — we stream row batches through InflateStream + PNG
    // unfilter directly into an exact area-weighted downsampled buffer!
    // ============================================================
    uint64_t raw_uncomp_bytes = (static_cast<uint64_t>(iw) * ih * cs->n_comps * bpc + 7) / 8;
    if (!is_inline && img_obj.is_stream() && raw_uncomp_bytes > 64ULL * 1024 * 1024) {
        pdf::PdfObj flt = doc_.dict_get_resolved(img_obj, "Filter");
        std::string fname;
        bool single_flt = true;
        if (flt.is_name()) {
            fname = flt.sval;
        } else if (flt.is_array()) {
            if (flt.arr->empty()) fname = "";
            else if (flt.arr->size() == 1) {
                pdf::PdfObj f0 = doc_.resolve((*flt.arr)[0]);
                if (f0.is_name()) fname = f0.sval;
                else single_flt = false;
            } else {
                single_flt = false;
            }
        }
        if (single_flt && (fname == "FlateDecode" || fname == "Fl" || fname.empty())) {
            filters::PredictorParams pp;
            pdf::PdfObj dp = doc_.dict_get_resolved(img_obj, "DecodeParms");
            if (dp.is_array() && !dp.arr->empty()) dp = doc_.resolve((*dp.arr)[0]);
            if (dp.is_dict()) {
                pp.predictor = static_cast<int>(doc_.dict_get_resolved(dp, "Predictor").as_int(1));
                pp.colors = static_cast<int>(doc_.dict_get_resolved(dp, "Colors").as_int(cs->n_comps));
                pp.bits_per_component = static_cast<int>(doc_.dict_get_resolved(dp, "BitsPerComponent").as_int(bpc));
                pp.columns = static_cast<int>(doc_.dict_get_resolved(dp, "Columns").as_int(iw));
            }
            int nc = cs->n_comps;
            size_t row_bytes = static_cast<size_t>((static_cast<uint64_t>(iw) * nc * bpc + 7) / 8);
            bool is_png_pred = (pp.predictor >= 10 && pp.predictor <= 15);
            int bpp = std::max(1, (nc * bpc + 7) / 8);

            // Downsample on-the-fly directly into exact visible device dimensions (ds_w x ds_h)
            // using exact fractional area-weighted box integration (zero division in inner loop!)
            int ds_w = std::clamp(x1 - x0, 1, 2048);
            int ds_h = std::clamp(y1 - y0, 1, 2048);
            std::vector<double> acc(static_cast<size_t>(ds_w) * ds_h * 4, 0.0); // R,G,B,weight

            // Check if CTM is upright axis-aligned (exact pixel-grid alignment & fractional edge coverage!)
            const bool exact_axis = (std::abs(gs_.ctm.b) < 1e-9 && std::abs(gs_.ctm.c) < 1e-9 &&
                                     gs_.ctm.a > 0.0 && gs_.ctm.d < 0.0 &&
                                     (x1 - x0) == ds_w && (y1 - y0) == ds_h);
            const double img_x0 = gs_.ctm.e, img_x1 = gs_.ctm.e + gs_.ctm.a;
            const double img_y0 = gs_.ctm.f + gs_.ctm.d, img_y1 = gs_.ctm.f; // y0=top (sy=0), y1=bot (sy=ih)
            const double img_dw = gs_.ctm.a, img_dh = -gs_.ctm.d;

            std::vector<float> cov_x(static_cast<size_t>(ds_w), 1.0f);
            std::vector<float> cov_y(static_cast<size_t>(ds_h), 1.0f);

            // Precompute exact horizontal bin spans [x_lo, x_hi) + edge weights for each dx in 0..ds_w-1
            struct SpanX { int i0; int i1; double w_left; int left_idx; double w_right; int right_idx; };
            std::vector<SpanX> spans_x(static_cast<size_t>(ds_w));
            for (int dx = 0; dx < ds_w; ++dx) {
                double u0, u1;
                if (exact_axis) {
                    double px0 = std::max(static_cast<double>(x0 + dx), img_x0);
                    double px1 = std::min(static_cast<double>(x0 + dx + 1), img_x1);
                    if (px1 <= px0) {
                        cov_x[static_cast<size_t>(dx)] = 0.0f;
                        spans_x[static_cast<size_t>(dx)] = {0, 0, 0.0, 0, 0.0, -1};
                        continue;
                    }
                    cov_x[static_cast<size_t>(dx)] = static_cast<float>(px1 - px0);
                    u0 = ((px0 - img_x0) / img_dw) * static_cast<double>(iw);
                    u1 = ((px1 - img_x0) / img_dw) * static_cast<double>(iw);
                } else {
                    u0 = static_cast<double>(dx) * static_cast<double>(iw) / static_cast<double>(ds_w);
                    u1 = static_cast<double>(dx + 1) * static_cast<double>(iw) / static_cast<double>(ds_w);
                }
                int c0 = std::clamp(static_cast<int>(std::floor(u0)), 0, static_cast<int>(iw - 1));
                int c1 = std::clamp(static_cast<int>(std::floor(u1)), 0, static_cast<int>(iw));
                SpanX sp{};
                if (c0 == c1) {
                    sp.left_idx = c0; sp.w_left = u1 - u0;
                    sp.i0 = 0; sp.i1 = 0;
                    sp.right_idx = -1; sp.w_right = 0.0;
                } else {
                    sp.left_idx = c0; sp.w_left = static_cast<double>(c0 + 1) - u0;
                    sp.i0 = c0 + 1; sp.i1 = c1;
                    if (c1 < iw && u1 > static_cast<double>(c1)) {
                        sp.right_idx = c1; sp.w_right = u1 - static_cast<double>(c1);
                    } else {
                        sp.right_idx = -1; sp.w_right = 0.0;
                    }
                }
                spans_x[static_cast<size_t>(dx)] = sp;
            }
            if (exact_axis) {
                for (int dy = 0; dy < ds_h; ++dy) {
                    double py0 = std::max(static_cast<double>(y0 + dy), img_y0);
                    double py1 = std::min(static_cast<double>(y0 + dy + 1), img_y1);
                    cov_y[static_cast<size_t>(dy)] = static_cast<float>(std::max(0.0, py1 - py0));
                }
            }

            std::vector<uint8_t> tmp_dec;
            auto raw_span = doc_.raw_stream_view(*img_obj.stream, tmp_dec);
            const size_t stride = row_bytes + (is_png_pred ? 1 : 0);
            constexpr int BATCH_ROWS = 32;
            const bool raw_is_mmap = tmp_dec.empty() && !raw_span.empty();

            // Double-buffered producer/consumer pipeline: overlaps InflateStream on dedicated thread
            // with PNG unfilter + parallel horizontal box-filter on main thread + ThreadPool!
            struct PipeSlot {
                std::vector<uint8_t> buf;
                int actual_rows = 0;
                int64_t sy_base = 0;
                bool ready = false;
                bool eof = false;
            };
            PipeSlot slots[2];
            slots[0].buf.resize(stride * BATCH_ROWS);
            slots[1].buf.resize(stride * BATCH_ROWS);
            std::mutex pipe_mtx;
            std::condition_variable pipe_cv;

            std::thread producer([&]() {
                filters::InflateStream inf;
                if (!fname.empty()) inf.reset(raw_span);
                size_t raw_pos = 0;
                size_t madv_done = 0;
                int cur = 0;
                for (int64_t sy_base = 0; sy_base < ih; sy_base += BATCH_ROWS) {
                    {
                        std::unique_lock<std::mutex> lk(pipe_mtx);
                        pipe_cv.wait(lk, [&]() { return !slots[cur].ready; });
                    }
                    int nrows = static_cast<int>(std::min<int64_t>(BATCH_ROWS, ih - sy_base));
                    size_t want_bytes = static_cast<size_t>(nrows) * stride;
                    size_t got = 0;
                    if (!fname.empty()) {
                        got = inf.read(slots[cur].buf.data(), want_bytes);
                        if (raw_is_mmap) {
                            size_t consumed = inf.bytes_consumed();
                            if (consumed >= madv_done + 16ULL * 1024 * 1024) {
                                static const uintptr_t pg_mask = []() noexcept -> uintptr_t {
                                    long ps = ::sysconf(_SC_PAGESIZE);
                                    return (ps > 0) ? static_cast<uintptr_t>(ps - 1) : 4095ULL;
                                }();
                                uintptr_t a0 = (reinterpret_cast<uintptr_t>(raw_span.data() + madv_done) + pg_mask) & ~pg_mask;
                                uintptr_t a1 = reinterpret_cast<uintptr_t>(raw_span.data() + consumed) & ~pg_mask;
                                if (a1 > a0) ::madvise(reinterpret_cast<void*>(a0), a1 - a0, MADV_DONTNEED);
                                madv_done = consumed;
                            }
                        }
                    } else {
                        size_t avail = raw_span.size() - raw_pos;
                        got = std::min(want_bytes, avail);
                        if (got > 0) std::memcpy(slots[cur].buf.data(), raw_span.data() + raw_pos, got);
                        raw_pos += got;
                    }
                    int act = static_cast<int>(got / stride);
                    {
                        std::lock_guard<std::mutex> lk(pipe_mtx);
                        slots[cur].actual_rows = act;
                        slots[cur].sy_base = sy_base;
                        slots[cur].eof = (act <= 0);
                        slots[cur].ready = true;
                    }
                    pipe_cv.notify_one();
                    if (act <= 0) return;
                    cur ^= 1;
                }
                {
                    std::unique_lock<std::mutex> lk(pipe_mtx);
                    pipe_cv.wait(lk, [&]() { return !slots[cur].ready; });
                    slots[cur].actual_rows = 0;
                    slots[cur].eof = true;
                    slots[cur].ready = true;
                }
                pipe_cv.notify_one();
            });

            std::vector<uint8_t> prev_row(row_bytes, 0);
            std::vector<double> row_hsum(static_cast<size_t>(BATCH_ROWS) * ds_w * 4);
            const double inv_ih_dsh = exact_axis ? (img_dh / static_cast<double>(ih))
                                                 : (static_cast<double>(ds_h) / static_cast<double>(ih));
            const double y_off_base = exact_axis ? (img_y0 - static_cast<double>(y0)) : 0.0;

            int cur = 0;
            while (true) {
                int actual_rows = 0;
                int64_t sy_base = 0;
                bool done = false;
                {
                    std::unique_lock<std::mutex> lk(pipe_mtx);
                    pipe_cv.wait(lk, [&]() { return slots[cur].ready; });
                    actual_rows = slots[cur].actual_rows;
                    sy_base = slots[cur].sy_base;
                    done = slots[cur].eof;
                }
                if (done || actual_rows <= 0) break;

                uint8_t* batch_ptr = slots[cur].buf.data();
                if (is_png_pred) {
                    const uint8_t* pr = prev_row.data();
                    for (int r = 0; r < actual_rows; ++r) {
                        uint8_t* rb = batch_ptr + static_cast<size_t>(r) * stride;
                        filters::unfilter_png_row(rb[0], rb + 1, pr, row_bytes, bpp);
                        pr = rb + 1;
                    }
                    std::memcpy(prev_row.data(), pr, row_bytes);
                }

                const size_t px_off = is_png_pred ? 1 : 0;
                ThreadPool::global().parallel_for(static_cast<size_t>(actual_rows), [&](size_t r) {
                    const uint8_t* p = batch_ptr + r * stride + px_off;
                    double* out_r = row_hsum.data() + r * static_cast<size_t>(ds_w) * 4;
                    if (bpc == 8 && nc == 3) {
                        for (int dx = 0; dx < ds_w; ++dx) {
                            const SpanX& sp = spans_x[static_cast<size_t>(dx)];
                            uint32_t sr = 0, sg = 0, sb = 0;
                            const uint8_t* q = p + static_cast<size_t>(sp.i0) * 3;
                            const uint8_t* qend = p + static_cast<size_t>(sp.i1) * 3;
                            while (q < qend) { sr += q[0]; sg += q[1]; sb += q[2]; q += 3; }
                            double r_acc = static_cast<double>(sr);
                            double g_acc = static_cast<double>(sg);
                            double b_acc = static_cast<double>(sb);
                            double w_acc = static_cast<double>(sp.i1 - sp.i0);
                            if (sp.w_left > 0.0) {
                                const uint8_t* ql = p + static_cast<size_t>(sp.left_idx) * 3;
                                r_acc += sp.w_left * ql[0]; g_acc += sp.w_left * ql[1]; b_acc += sp.w_left * ql[2];
                                w_acc += sp.w_left;
                            }
                            if (sp.right_idx >= 0) {
                                const uint8_t* qr = p + static_cast<size_t>(sp.right_idx) * 3;
                                r_acc += sp.w_right * qr[0]; g_acc += sp.w_right * qr[1]; b_acc += sp.w_right * qr[2];
                                w_acc += sp.w_right;
                            }
                            double* d = out_r + static_cast<size_t>(dx) * 4;
                            d[0] = r_acc; d[1] = g_acc; d[2] = b_acc; d[3] = w_acc;
                        }
                    } else if (bpc == 8 && nc == 1) {
                        for (int dx = 0; dx < ds_w; ++dx) {
                            const SpanX& sp = spans_x[static_cast<size_t>(dx)];
                            uint32_t sv = 0;
                            for (int sx = sp.i0; sx < sp.i1; ++sx) sv += p[sx];
                            double v_acc = static_cast<double>(sv);
                            double w_acc = static_cast<double>(sp.i1 - sp.i0);
                            if (sp.w_left > 0.0) { v_acc += sp.w_left * p[sp.left_idx]; w_acc += sp.w_left; }
                            if (sp.right_idx >= 0) { v_acc += sp.w_right * p[sp.right_idx]; w_acc += sp.w_right; }
                            double* d = out_r + static_cast<size_t>(dx) * 4;
                            d[0] = v_acc; d[1] = v_acc; d[2] = v_acc; d[3] = w_acc;
                        }
                    }
                });

                // Release slot immediately for producer to refill while we do vertical accumulation!
                {
                    std::lock_guard<std::mutex> lk(pipe_mtx);
                    slots[cur].ready = false;
                }
                pipe_cv.notify_one();

                // Exact vertical fractional area accumulation into acc[dy]
                for (int r = 0; r < actual_rows; ++r) {
                    int64_t sy = sy_base + r;
                    double v0 = y_off_base + static_cast<double>(sy) * inv_ih_dsh;
                    double v1 = y_off_base + static_cast<double>(sy + 1) * inv_ih_dsh;
                    if (v1 <= 0.0 || v0 >= static_cast<double>(ds_h)) continue;
                    int dy0 = static_cast<int>(std::floor(v0));
                    int dy1 = static_cast<int>(std::floor(v1));
                    const double* src_r = row_hsum.data() + static_cast<size_t>(r) * ds_w * 4;
                    if (dy0 == dy1) {
                        if (dy0 >= 0 && dy0 < ds_h) {
                            double* dst_r = acc.data() + static_cast<size_t>(dy0) * ds_w * 4;
                            for (int k = 0; k < ds_w * 4; ++k) dst_r[k] += src_r[k];
                        }
                    } else {
                        double split = static_cast<double>(dy0 + 1);
                        double wy0 = (split - v0) / (v1 - v0);
                        double wy1 = 1.0 - wy0;
                        if (dy0 >= 0 && dy0 < ds_h) {
                            double* dst0 = acc.data() + static_cast<size_t>(dy0) * ds_w * 4;
                            for (int k = 0; k < ds_w * 4; ++k) dst0[k] += src_r[k] * wy0;
                        }
                        if (dy1 >= 0 && dy1 < ds_h) {
                            double* dst1 = acc.data() + static_cast<size_t>(dy1) * ds_w * 4;
                            for (int k = 0; k < ds_w * 4; ++k) dst1[k] += src_r[k] * wy1;
                        }
                    }
                }
                cur ^= 1;
            }
            producer.join();

            // Composite downsampled buffer into surface
            const float* clip_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
            const float* sm_m = (gs_.smask && gs_.smask->width == surf_->width && gs_.smask->height == surf_->height)
                                ? gs_.smask->alpha.data() : nullptr;
            if (exact_axis) {
                for (int y = y0; y < y1; ++y) {
                    int dy = y - y0;
                    float cy = cov_y[static_cast<size_t>(dy)];
                    if (cy <= 0.0f) continue;
                    size_t row_off = static_cast<size_t>(y) * surf_->width;
                    const double* acc_row = acc.data() + static_cast<size_t>(dy) * ds_w * 4;
                    for (int x = x0; x < x1; ++x) {
                        int dx = x - x0;
                        float cov = cy * cov_x[static_cast<size_t>(dx)];
                        if (cov <= 0.0f) continue;
                        const double* slot = acc_row + static_cast<size_t>(dx) * 4;
                        if (slot[3] <= 0.0) continue;
                        double inv_c = 1.0 / (255.0 * slot[3]);
                        RGBA c{clamp01(static_cast<float>(slot[0] * inv_c)),
                               clamp01(static_cast<float>(slot[1] * inv_c)),
                               clamp01(static_cast<float>(slot[2] * inv_c)), gs_.fill_alpha};
                        size_t idx = row_off + x;
                        if (clip_m) cov *= clip_m[idx];
                        if (sm_m) cov *= sm_m[idx];
                        if (cov > 0.0f) surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], c, cov, gs_.blend_mode);
                    }
                }
            } else {
                for (int y = y0; y < y1; ++y) {
                    size_t row_off = static_cast<size_t>(y) * surf_->width;
                    for (int x = x0; x < x1; ++x) {
                        Vec2 uv = inv_ctm.apply(static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
                        if (uv.x < 0.0 || uv.x >= 1.0 || uv.y < 0.0 || uv.y >= 1.0) continue;
                        int tx = std::clamp(static_cast<int>(std::floor(uv.x * ds_w)), 0, ds_w - 1);
                        int ty = std::clamp(static_cast<int>(std::floor((1.0 - uv.y) * ds_h)), 0, ds_h - 1);
                        const double* slot = acc.data() + (static_cast<size_t>(ty) * ds_w + tx) * 4;
                        if (slot[3] <= 0.0) continue;
                        double inv_c = 1.0 / (255.0 * slot[3]);
                        RGBA c{clamp01(static_cast<float>(slot[0] * inv_c)),
                               clamp01(static_cast<float>(slot[1] * inv_c)),
                               clamp01(static_cast<float>(slot[2] * inv_c)), gs_.fill_alpha};
                        float cov = 1.0f;
                        size_t idx = row_off + x;
                        if (clip_m) cov *= clip_m[idx];
                        if (sm_m) cov *= sm_m[idx];
                        if (cov > 0.0f) surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], c, cov, gs_.blend_mode);
                    }
                }
            }
            return;
        }
    }

    // Standard image decode (stream or inline)
    pdf::DecodedStream dec;
    if (is_inline) {
        auto st = std::make_shared<pdf::PdfStream>();
        if (img_obj.is_dict()) st->dict = *img_obj.dict;
        st->has_owned = true;
        st->owned_data.assign(inline_raw.begin(), inline_raw.end());
        dec = doc_.decode_stream(*st, true, 64ULL * 1024 * 1024);
    } else if (img_obj.is_stream()) {
        dec = doc_.decode_stream(*img_obj.stream, true, 64ULL * 1024 * 1024);
    }
    if (!dec.ok) return;

    std::vector<uint8_t> pixels;
    int actual_nc = cs->n_comps;
    int actual_bpc = bpc;
    bool jpeg_cmyk_ycck = false;

    if (dec.terminal_codec == "DCTDecode") {
        int ct = -1;
        if (dec.terminal_parms.is_dict()) {
            pdf::PdfObj cto = doc_.dict_get_resolved(dec.terminal_parms, "ColorTransform");
            if (cto.is_int()) ct = static_cast<int>(cto.ival);
        }
        auto jimg = codecs::decode_jpeg(dec.data, ct);
        if (!jimg.ok) return;
        iw = jimg.width; ih = jimg.height;
        actual_nc = jimg.components;
        actual_bpc = 8;
        jpeg_cmyk_ycck = jimg.is_ycck;
        pixels = std::move(jimg.data);
    } else if (dec.terminal_codec == "CCITTFaxDecode") {
        codecs::CcittParams cp;
        cp.columns = static_cast<int>(iw);
        cp.rows = static_cast<int>(ih);
        if (dec.terminal_parms.is_dict()) {
            const auto& dp = dec.terminal_parms;
            cp.K = static_cast<int>(doc_.dict_get_resolved(dp, "K").as_int(0));
            cp.end_of_line = doc_.dict_get_resolved(dp, "EndOfLine").as_bool(false);
            cp.encoded_byte_align = doc_.dict_get_resolved(dp, "EncodedByteAlign").as_bool(false);
            cp.columns = static_cast<int>(doc_.dict_get_resolved(dp, "Columns").as_int(iw));
            cp.rows = static_cast<int>(doc_.dict_get_resolved(dp, "Rows").as_int(ih));
            cp.end_of_block = doc_.dict_get_resolved(dp, "EndOfBlock").as_bool(true);
            cp.black_is_1 = doc_.dict_get_resolved(dp, "BlackIs1").as_bool(false);
        }
        if (!codecs::decode_ccitt(dec.data, cp, pixels)) return;
        actual_nc = 1;
        actual_bpc = 1;
    } else if (dec.terminal_codec == "JBIG2Decode") {
        std::vector<uint8_t> globals;
        if (dec.terminal_parms.is_dict()) {
            pdf::PdfObj go = doc_.dict_get_resolved(dec.terminal_parms, "JBIG2Globals");
            if (go.is_stream()) {
                auto gd = doc_.decode_stream(*go.stream, false, 16ULL * 1024 * 1024);
                if (gd.ok) globals = std::move(gd.data);
            }
        }
        if (!codecs::decode_jbig2(dec.data, globals, static_cast<int>(iw), static_cast<int>(ih), pixels)) return;
        actual_nc = 1;
        actual_bpc = 1;
    } else if (dec.terminal_codec == "JPXDecode") {
        auto jpx = codecs::decode_jpx(dec.data);
        if (!jpx.ok) return;
        iw = jpx.width; ih = jpx.height;
        actual_nc = jpx.components;
        actual_bpc = 8;
        pixels = std::move(jpx.data);
    } else {
        pixels = std::move(dec.data);
    }

    // Optional image /SMask (supports Flate, DCT/JPEG, CCITT, JBIG2, JPX at SMask's own resolution!)
    std::vector<uint8_t> smask_px;
    int sm_w = 0, sm_h = 0, sm_bpc = 8;
    if (!is_inline && !is_mask) {
        pdf::PdfObj smo = doc_.dict_get_resolved(img_obj, "SMask");
        if (smo.is_stream()) {
            sm_w = static_cast<int>(doc_.dict_get_resolved(smo, "Width").as_int(0));
            sm_h = static_cast<int>(doc_.dict_get_resolved(smo, "Height").as_int(0));
            sm_bpc = static_cast<int>(doc_.dict_get_resolved(smo, "BitsPerComponent").as_int(8));
            if (sm_w > 0 && sm_h > 0 && sm_w <= 65536 && sm_h <= 65536) {
                auto smd = doc_.decode_stream(*smo.stream, true, 32ULL * 1024 * 1024);
                if (smd.ok) {
                    if (smd.terminal_codec == "DCTDecode") {
                        auto jsm = codecs::decode_jpeg(smd.data, -1);
                        if (jsm.ok && jsm.components >= 1) {
                            sm_w = jsm.width; sm_h = jsm.height; sm_bpc = 8;
                            if (jsm.components == 1) smask_px = std::move(jsm.data);
                            else {
                                smask_px.resize(static_cast<size_t>(sm_w) * sm_h);
                                for (size_t k = 0; k < smask_px.size(); ++k) smask_px[k] = jsm.data[k * jsm.components];
                            }
                        }
                    } else if (smd.terminal_codec == "CCITTFaxDecode") {
                        codecs::CcittParams cp;
                        cp.columns = sm_w; cp.rows = sm_h;
                        if (smd.terminal_parms.is_dict()) {
                            cp.K = static_cast<int>(doc_.dict_get_resolved(smd.terminal_parms, "K").as_int(0));
                            cp.black_is_1 = doc_.dict_get_resolved(smd.terminal_parms, "BlackIs1").as_bool(false);
                        }
                        if (codecs::decode_ccitt(smd.data, cp, smask_px)) sm_bpc = 1;
                    } else if (smd.terminal_codec == "JBIG2Decode") {
                        if (codecs::decode_jbig2(smd.data, {}, sm_w, sm_h, smask_px)) sm_bpc = 1;
                    } else if (smd.terminal_codec == "JPXDecode") {
                        auto jpx = codecs::decode_jpx(smd.data);
                        if (jpx.ok) { sm_w = jpx.width; sm_h = jpx.height; sm_bpc = 8; smask_px = std::move(jpx.data); }
                    } else {
                        smask_px = std::move(smd.data);
                    }
                }
            }
        }
    }

    // Optional /Mask (Color Key Mask array OR Explicit 1-bit Mask Image Stream!)
    std::vector<int> color_key_mask;
    std::vector<uint8_t> emask_px;
    int em_w = 0, em_h = 0;
    double em_dec0 = 0.0, em_dec1 = 1.0;
    if (!is_inline && !is_mask) {
        pdf::PdfObj mo = doc_.dict_get_resolved(img_obj, "Mask");
        if (mo.is_array() && mo.arr->size() >= static_cast<size_t>(2 * actual_nc)) {
            for (const auto& el : *mo.arr) color_key_mask.push_back(static_cast<int>(doc_.resolve(el).as_int(0)));
        } else if (mo.is_stream()) {
            em_w = static_cast<int>(doc_.dict_get_resolved(mo, "Width").as_int(0));
            em_h = static_cast<int>(doc_.dict_get_resolved(mo, "Height").as_int(0));
            pdf::PdfObj edec = doc_.dict_get_resolved(mo, "Decode");
            if (edec.is_array() && edec.arr->size() >= 2) {
                em_dec0 = doc_.resolve((*edec.arr)[0]).as_num(0.0);
                em_dec1 = doc_.resolve((*edec.arr)[1]).as_num(1.0);
            }
            if (em_w > 0 && em_h > 0 && em_w <= 65536 && em_h <= 65536) {
                auto emd = doc_.decode_stream(*mo.stream, true, 32ULL * 1024 * 1024);
                if (emd.ok) {
                    if (emd.terminal_codec == "CCITTFaxDecode") {
                        codecs::CcittParams cp;
                        cp.columns = em_w; cp.rows = em_h;
                        if (emd.terminal_parms.is_dict()) {
                            cp.K = static_cast<int>(doc_.dict_get_resolved(emd.terminal_parms, "K").as_int(0));
                            cp.black_is_1 = doc_.dict_get_resolved(emd.terminal_parms, "BlackIs1").as_bool(false);
                        }
                        codecs::decode_ccitt(emd.data, cp, emask_px);
                    } else {
                        emask_px = std::move(emd.data);
                    }
                }
            }
        }
    }

    // Default Decode array per ISO 32000 §8.9.5.2
    if (decode_arr.size() < static_cast<size_t>(2 * actual_nc)) {
        decode_arr.resize(static_cast<size_t>(2 * actual_nc));
        for (int c = 0; c < actual_nc; ++c) {
            if (cs->kind == color::ColorSpace::Kind::Indexed) {
                decode_arr[2 * c] = 0.0;
                decode_arr[2 * c + 1] = static_cast<double>((1 << actual_bpc) - 1);
            } else if (cs->kind == color::ColorSpace::Kind::Lab && c > 0) {
                decode_arr[2 * c] = (c == 1) ? cs->lab_range[0] : cs->lab_range[2];
                decode_arr[2 * c + 1] = (c == 1) ? cs->lab_range[1] : cs->lab_range[3];
            } else if (cs->kind == color::ColorSpace::Kind::Lab && c == 0) {
                decode_arr[2 * c] = 0.0; decode_arr[2 * c + 1] = 100.0;
            } else {
                decode_arr[2 * c] = 0.0; decode_arr[2 * c + 1] = 1.0;
            }
        }
    }
    (void)jpeg_cmyk_ycck;

    size_t row_bytes = static_cast<size_t>((static_cast<uint64_t>(iw) * actual_nc * actual_bpc + 7) / 8);
    auto read_sample = [&](const std::vector<uint8_t>& buf, size_t rbytes, int x, int y, int nc, int c, int bits) -> uint32_t {
        size_t bit_off = static_cast<size_t>(x * nc + c) * static_cast<size_t>(bits);
        size_t byte_off = static_cast<size_t>(y) * rbytes + (bit_off >> 3);
        if (byte_off >= buf.size()) return 0;
        if (bits == 8) return buf[byte_off];
        if (bits == 1) return (buf[byte_off] >> (7 - (bit_off & 7))) & 1u;
        if (bits == 2) return (buf[byte_off] >> (6 - (bit_off & 7))) & 3u;
        if (bits == 4) return (buf[byte_off] >> (4 - (bit_off & 7))) & 15u;
        if (bits == 16 && byte_off + 1 < buf.size()) return (static_cast<uint32_t>(buf[byte_off]) << 8) | buf[byte_off + 1];
        return 0;
    };

    const double max_raw = static_cast<double>((1ULL << actual_bpc) - 1ULL);
    const RGBA mask_color = gs_.current_fill_rgba();
    const float* clip_m = (gs_.clip.has_mask && gs_.clip.mask) ? gs_.clip.mask->data() : nullptr;
    const float* sm_m = (gs_.smask && gs_.smask->width == surf_->width && gs_.smask->height == surf_->height)
                        ? gs_.smask->alpha.data() : nullptr;
    size_t sm_rbytes = sm_w > 0 ? static_cast<size_t>((static_cast<uint64_t>(sm_w) * sm_bpc + 7) / 8) : 0;
    size_t em_rbytes = em_w > 0 ? static_cast<size_t>((static_cast<uint64_t>(em_w) + 7) / 8) : 0;

    for (int y = y0; y < y1; ++y) {
        size_t row_off = static_cast<size_t>(y) * surf_->width;
        for (int x = x0; x < x1; ++x) {
            Vec2 uv = inv_ctm.apply(static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
            if (uv.x < 0.0 || uv.x >= 1.0 || uv.y < 0.0 || uv.y >= 1.0) continue;

            int sx = std::clamp(static_cast<int>(std::floor(uv.x * static_cast<double>(iw))), 0, static_cast<int>(iw - 1));
            int sy = std::clamp(static_cast<int>(std::floor((1.0 - uv.y) * static_cast<double>(ih))), 0, static_cast<int>(ih - 1));

            float cov = 1.0f;
            size_t idx = row_off + x;
            if (clip_m) { cov *= clip_m[idx]; if (cov <= 0.0f) continue; }
            if (sm_m) { cov *= sm_m[idx]; if (cov <= 0.0f) continue; }

            if (is_mask) {
                uint32_t bit = read_sample(pixels, row_bytes, sx, sy, 1, 0, 1);
                double d = decode_arr[0] + static_cast<double>(bit) * (decode_arr[1] - decode_arr[0]);
                // ImageMask: 0 = paint, 1 = transparent!
                if (d >= 0.5) continue;
                surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], mask_color, cov, gs_.blend_mode);
            } else {
                uint32_t raws[16]{};
                double comps[16]{};
                for (int c = 0; c < actual_nc && c < 16; ++c) {
                    raws[c] = read_sample(pixels, row_bytes, sx, sy, actual_nc, c, actual_bpc);
                    comps[c] = decode_arr[2 * c] + (static_cast<double>(raws[c]) / max_raw) * (decode_arr[2 * c + 1] - decode_arr[2 * c]);
                }
                if (!color_key_mask.empty()) {
                    bool masked = true;
                    for (int c = 0; c < actual_nc; ++c) {
                        int rv = static_cast<int>(raws[c]);
                        if (rv < color_key_mask[2 * c] || rv > color_key_mask[2 * c + 1]) { masked = false; break; }
                    }
                    if (masked) continue;
                }

                if (!emask_px.empty() && em_w > 0 && em_h > 0) {
                    int mex = std::clamp(static_cast<int>(std::floor(uv.x * static_cast<double>(em_w))), 0, em_w - 1);
                    int mey = std::clamp(static_cast<int>(std::floor((1.0 - uv.y) * static_cast<double>(em_h))), 0, em_h - 1);
                    uint32_t eb = read_sample(emask_px, em_rbytes, mex, mey, 1, 0, 1);
                    double ed = em_dec0 + static_cast<double>(eb) * (em_dec1 - em_dec0);
                    if (ed >= 0.5) continue;
                }

                float a = gs_.fill_alpha;
                if (!smask_px.empty() && sm_w > 0 && sm_h > 0) {
                    int msx = std::clamp(static_cast<int>(std::floor(uv.x * static_cast<double>(sm_w))), 0, sm_w - 1);
                    int msy = std::clamp(static_cast<int>(std::floor((1.0 - uv.y) * static_cast<double>(sm_h))), 0, sm_h - 1);
                    uint32_t ms = read_sample(smask_px, sm_rbytes, msx, msy, 1, 0, sm_bpc);
                    a *= static_cast<float>(ms) / static_cast<float>((1ULL << sm_bpc) - 1ULL);
                }
                if (a <= 0.0f) continue;

                float r, g, b;
                cs->to_rgb(comps, r, g, b);
                surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], {r, g, b, a}, cov, gs_.blend_mode);
            }
        }
    }
}

void Interpreter::draw_text_string(std::string_view s, const pdf::PdfObj& resources, int depth) {
    if (!gs_.font || gs_.font_size == 0.0 || s.empty()) return;
    if (mdash_.active) flush_micro_dash();
    if (!clip_chain_.empty()) flush_clip_chain();
    const auto& f = *gs_.font;

    double th = gs_.horiz_scale / 100.0;
    double fs = gs_.font_size;

    // Fast text-run frustum + sub-0.08px culling (vital for abismo's millions of microscopic map labels!)
    if (gs_.text_render_mode < 4 && !f.vertical && f.kind != font::Font::Kind::Type3) {
        Mat trm{fs * th, 0.0, 0.0, fs, 0.0, gs_.text_rise};
        Mat run_to_dev = trm.concat(tm_).concat(gs_.ctm);
        double glyph_px = std::max(std::hypot(run_to_dev.a, run_to_dev.b), std::hypot(run_to_dev.c, run_to_dev.d));
        double max_adv = static_cast<double>(s.size()) * 1.6 + 2.0;
        Rect run_bb = run_to_dev.map_rect({-0.5, -0.6, max_adv, 1.6});
        if (glyph_px < 0.08 || !run_bb.overlaps(gs_.clip.bbox)) {
            // Still advance tm_ accurately in case another Tj follows on the same line
            auto chars = f.decode_string(s);
            double tot = 0.0;
            for (const auto& dc : chars) {
                double w = f.get_width(dc.code, dc.cid);
                tot += ((w / 1000.0) * fs + gs_.char_space + (dc.code == 32 ? gs_.word_space : 0.0)) * th;
            }
            tm_ = Mat::translate(tot, 0.0).concat(tm_);
            return;
        }
    }

    auto chars = f.decode_string(s);

    for (const auto& dc : chars) {
        Mat trm{fs * th, 0.0, 0.0, fs, 0.0, gs_.text_rise};
        Mat glyph_to_dev = trm.concat(tm_).concat(gs_.ctm);

        double adv_x = 0.0, adv_y = 0.0;
        if (f.vertical) {
            auto vm = f.get_vmetric(dc.cid);
            // Vertical glyph origin shift (-vx, -vy) in 1/1000 em
            Mat vshift = Mat::translate(-vm.vx / 1000.0, -vm.vy / 1000.0);
            glyph_to_dev = vshift.concat(glyph_to_dev);
            adv_y = (vm.w1y / 1000.0) * fs + gs_.char_space + (dc.code == 32 ? gs_.word_space : 0.0);
        } else {
            double w = f.get_width(dc.code, dc.cid);
            adv_x = ((w / 1000.0) * fs + gs_.char_space + (dc.code == 32 ? gs_.word_space : 0.0)) * th;
        }

        if (oc_hidden_depth_ == 0 && gs_.text_render_mode != 3) {
            if (f.kind == font::Font::Kind::Type3 && f.char_procs.is_dict()) {
                std::string gname = (dc.code < 256) ? f.code_to_name[dc.code] : std::string();
                if (!gname.empty()) {
                    pdf::PdfObj proc = doc_.dict_get_resolved(f.char_procs, gname);
                    if (proc.is_stream()) {
                        int t3_id = proc.stream->obj_num;
                        if (t3_id > 0 && !active_type3_.insert(t3_id).second) continue;
                        struct T3Guard { std::unordered_set<int>& s; int id; ~T3Guard() { if (id > 0) s.erase(id); } } t3g{active_type3_, t3_id};
                        auto dec = doc_.decode_stream(*proc.stream, false, 4ULL * 1024 * 1024);
                        if (dec.ok) {
                            GState saved = gs_;
                            bool prev_t3 = in_type3_;
                            bool prev_col = type3_colored_;
                            RGBA prev_c = type3_color_;
                            in_type3_ = true;
                            type3_colored_ = true;
                            type3_color_ = gs_.current_fill_rgba();
                            gs_.ctm = f.font_matrix.concat(glyph_to_dev);
                            run_stream(dec.data, f.resources.is_dict() ? f.resources : resources, depth + 1);
                            in_type3_ = prev_t3;
                            type3_colored_ = prev_col;
                            type3_color_ = prev_c;
                            gs_ = std::move(saved);
                        }
                    }
                }
            } else {
                auto go = f.get_glyph(dc.code, dc.cid);
                if (!go.path.empty()) {
                    Mat gscale = Mat::scale(0.001, 0.001).concat(glyph_to_dev);
                    int mode = gs_.text_render_mode;
                    bool do_fill = (mode == 0 || mode == 2 || mode == 4 || mode == 6);
                    bool do_stroke = (mode == 1 || mode == 2 || mode == 5 || mode == 6);
                    bool do_clip = (mode >= 4 && mode <= 7);

                    if (do_fill) {
                        raster::CoverageMask cov;
                        raster::rasterize_fill(go.path, gscale, raster::FillRule::NonZero,
                                               surf_->width, surf_->height, gs_.clip.bbox, cov);
                        fill_coverage(cov, false, 1.0f, resources, depth);
                    }
                    if (do_stroke) {
                        // ISO 32000 §9.3.6: text stroke width `w` is in user (CTM) space, not 1000-unit glyph space!
                        Mat glyph_to_user = Mat::scale(0.001, 0.001).concat(trm).concat(tm_);
                        if (f.vertical) {
                            auto vm = f.get_vmetric(dc.cid);
                            glyph_to_user = Mat::scale(0.001, 0.001).concat(Mat::translate(-vm.vx / 1000.0, -vm.vy / 1000.0)).concat(trm).concat(tm_);
                        }
                        raster::Path user_glyph;
                        user_glyph.append(go.path, glyph_to_user);
                        raster::Path dev_st;
                        float amul = 1.0f;
                        if (raster::expand_stroke(user_glyph, gs_.ctm, gs_.stroke, gs_.clip.bbox, dev_st, amul)) {
                            raster::CoverageMask cov;
                            raster::rasterize_fill(dev_st, Mat::identity(), raster::FillRule::NonZero,
                                                   surf_->width, surf_->height, gs_.clip.bbox, cov);
                            fill_coverage(cov, true, amul, resources, depth);
                        }
                    }
                    if (do_clip) {
                        text_clip_path_.append(go.path, gscale);
                        has_text_clip_ = true;
                    }
                }
            }
        }

        tm_ = Mat::translate(adv_x, adv_y).concat(tm_);
    }
}

void Interpreter::exec_op(std::string_view op, std::vector<pdf::PdfObj>& ops,
                          const pdf::PdfObj& resources,
                          const uint8_t* data, size_t size, size_t& pos, int depth) {
    // Flush deferred clip-fill chain only before ops that read/modify the clip stack or paint outside the chain
    if (!clip_chain_.empty()) {
        bool safe_in_chain = (op == "q" || op == "Q" ||
                              op == "m" || op == "l" || op == "c" || op == "v" || op == "y" ||
                              op == "h" || op == "re" || op == "W" || op == "W*" || op == "n" ||
                              op == "f" || op == "F" || op == "f*" ||
                              op == "cm" || op == "w" || op == "J" || op == "j" || op == "M" ||
                              op == "d" || op == "ri" || op == "i" ||
                              op == "rg" || op == "RG" || op == "g" || op == "G" ||
                              op == "k" || op == "K" || op == "cs" || op == "CS" ||
                              op == "sc" || op == "SC" || op == "scn" || op == "SCN" ||
                              op == "BMC" || op == "BDC" || op == "EMC" || op == "MP" || op == "DP");
        if (!safe_in_chain) flush_clip_chain();
    }
    // Graphics state
    if (op == "q") {
        if (gstack_.size() < 256) {
            gstack_.push_back(gs_);
            if (!clip_chain_.empty()) ++deferred_q_depth_;
            if (mdash_.active) ++mdash_.q_depth;
        }
    } else if (op == "Q") {
        if (mdash_.active) {
            if (mdash_.q_depth > 0) --mdash_.q_depth;
            else flush_micro_dash();
        }
        if (deferred_q_depth_ > 0) {
            --deferred_q_depth_;
        } else if (!clip_chain_.empty()) {
            flush_clip_chain();
        }
        if (!gstack_.empty()) {
            gs_ = std::move(gstack_.back());
            gstack_.pop_back();
        }
    } else if (op == "cm" && ops.size() >= 6) {
        Mat m{op_num(ops,0,1), op_num(ops,1,0), op_num(ops,2,0), op_num(ops,3,1), op_num(ops,4,0), op_num(ops,5,0)};
        if (m.is_finite()) gs_.ctm = m.concat(gs_.ctm);
    } else if (op == "w" && !ops.empty()) {
        gs_.stroke.width = std::max(0.0, op_num(ops, 0, 1.0));
    } else if (op == "J" && !ops.empty()) {
        gs_.stroke.cap = static_cast<raster::LineCap>(std::clamp<int>(static_cast<int>(ops[0].as_int(0)), 0, 2));
    } else if (op == "j" && !ops.empty()) {
        gs_.stroke.join = static_cast<raster::LineJoin>(std::clamp<int>(static_cast<int>(ops[0].as_int(0)), 0, 2));
    } else if (op == "M" && !ops.empty()) {
        gs_.stroke.miter_limit = std::max(1.0, op_num(ops, 0, 10.0));
    } else if (op == "d" && ops.size() >= 2) {
        gs_.stroke.dash_array.clear();
        if (ops[0].is_array()) {
            for (const auto& el : *ops[0].arr) gs_.stroke.dash_array.push_back(std::max(0.0, el.as_num(0.0)));
        }
        gs_.stroke.dash_phase = op_num(ops, 1, 0.0);
    } else if (op == "gs" && !ops.empty() && ops[0].is_name()) {
        pdf::PdfObj gsd = doc_.dict_get_resolved(resources, "ExtGState");
        if (gsd.is_dict()) {
            apply_extgstate(doc_.dict_get_resolved(gsd, ops[0].sval), resources, depth);
        }
    }
    // Path construction
    else if (op == "m" && ops.size() >= 2) {
        cur_pt_ = {op_num(ops, 0), op_num(ops, 1)};
        path_.move_to(cur_pt_.x, cur_pt_.y);
        path_ubox_.include(cur_pt_);
        has_cur_pt_ = true;
    } else if (op == "l" && ops.size() >= 2) {
        cur_pt_ = {op_num(ops, 0), op_num(ops, 1)};
        path_.line_to(cur_pt_.x, cur_pt_.y);
        path_ubox_.include(cur_pt_);
        has_cur_pt_ = true;
    } else if (op == "c" && ops.size() >= 6) {
        Vec2 p1{op_num(ops, 0), op_num(ops, 1)}, p2{op_num(ops, 2), op_num(ops, 3)};
        cur_pt_ = {op_num(ops, 4), op_num(ops, 5)};
        path_.cubic_to(p1.x, p1.y, p2.x, p2.y, cur_pt_.x, cur_pt_.y);
        path_ubox_.include(p1); path_ubox_.include(p2); path_ubox_.include(cur_pt_);
        has_cur_pt_ = true;
    } else if (op == "v" && ops.size() >= 4) {
        Vec2 p0 = has_cur_pt_ ? cur_pt_ : Vec2{0, 0};
        Vec2 p2{op_num(ops, 0), op_num(ops, 1)};
        cur_pt_ = {op_num(ops, 2), op_num(ops, 3)};
        path_.cubic_to(p0.x, p0.y, p2.x, p2.y, cur_pt_.x, cur_pt_.y);
        path_ubox_.include(p0); path_ubox_.include(p2); path_ubox_.include(cur_pt_);
        has_cur_pt_ = true;
    } else if (op == "y" && ops.size() >= 4) {
        Vec2 p1{op_num(ops, 0), op_num(ops, 1)};
        cur_pt_ = {op_num(ops, 2), op_num(ops, 3)};
        path_.cubic_to(p1.x, p1.y, cur_pt_.x, cur_pt_.y, cur_pt_.x, cur_pt_.y);
        path_ubox_.include(p1); path_ubox_.include(cur_pt_);
        has_cur_pt_ = true;
    } else if (op == "h") {
        path_.close();
    } else if (op == "re" && ops.size() >= 4) {
        double x = op_num(ops, 0), y = op_num(ops, 1), w = op_num(ops, 2), h = op_num(ops, 3);
        path_.add_rect(x, y, w, h);
        path_ubox_.include(x, y); path_ubox_.include(x + w, y + h);
        cur_pt_ = {x, y};
        has_cur_pt_ = true;
    }
    // Path painting
    else if (op == "S") { paint_path(false, raster::FillRule::NonZero, true, resources, depth); }
    else if (op == "s") { path_.close(); paint_path(false, raster::FillRule::NonZero, true, resources, depth); }
    else if (op == "f" || op == "F") { paint_path(true, raster::FillRule::NonZero, false, resources, depth); }
    else if (op == "f*") { paint_path(true, raster::FillRule::EvenOdd, false, resources, depth); }
    else if (op == "B") { paint_path(true, raster::FillRule::NonZero, true, resources, depth); }
    else if (op == "B*") { paint_path(true, raster::FillRule::EvenOdd, true, resources, depth); }
    else if (op == "b") { path_.close(); paint_path(true, raster::FillRule::NonZero, true, resources, depth); }
    else if (op == "b*") { path_.close(); paint_path(true, raster::FillRule::EvenOdd, true, resources, depth); }
    else if (op == "n") { paint_path(false, raster::FillRule::NonZero, false, resources, depth); }
    // Clipping
    else if (op == "W") { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::NonZero; }
    else if (op == "W*") { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::EvenOdd; }
    // Color operators
    else if (op == "g" && !ops.empty()) {
        gs_.fill_cs = color::make_device_gray();
        gs_.fill_comps[0] = op_num(ops, 0);
        gs_.fill_pat.active = false;
    } else if (op == "G" && !ops.empty()) {
        gs_.stroke_cs = color::make_device_gray();
        gs_.stroke_comps[0] = op_num(ops, 0);
        gs_.stroke_pat.active = false;
    } else if (op == "rg" && ops.size() >= 3) {
        gs_.fill_cs = color::make_device_rgb();
        gs_.fill_comps[0] = op_num(ops, 0); gs_.fill_comps[1] = op_num(ops, 1); gs_.fill_comps[2] = op_num(ops, 2);
        gs_.fill_pat.active = false;
    } else if (op == "RG" && ops.size() >= 3) {
        gs_.stroke_cs = color::make_device_rgb();
        gs_.stroke_comps[0] = op_num(ops, 0); gs_.stroke_comps[1] = op_num(ops, 1); gs_.stroke_comps[2] = op_num(ops, 2);
        gs_.stroke_pat.active = false;
    } else if (op == "k" && ops.size() >= 4) {
        gs_.fill_cs = color::make_device_cmyk();
        for (int i = 0; i < 4; ++i) gs_.fill_comps[i] = op_num(ops, i);
        gs_.fill_pat.active = false;
    } else if (op == "K" && ops.size() >= 4) {
        gs_.stroke_cs = color::make_device_cmyk();
        for (int i = 0; i < 4; ++i) gs_.stroke_comps[i] = op_num(ops, i);
        gs_.stroke_pat.active = false;
    } else if (op == "cs" && !ops.empty()) {
        gs_.fill_cs = get_cs_cached(ops[0], resources);
        gs_.fill_cs->default_color(gs_.fill_comps);
        gs_.fill_pat.active = false;
    } else if (op == "CS" && !ops.empty()) {
        gs_.stroke_cs = get_cs_cached(ops[0], resources);
        gs_.stroke_cs->default_color(gs_.stroke_comps);
        gs_.stroke_pat.active = false;
    } else if (op == "sc" || op == "scn") {
        if (!ops.empty() && ops.back().is_name() && gs_.fill_cs->kind == color::ColorSpace::Kind::Pattern) {
            gs_.fill_pat = {ops.back().sval, resources, true};
            for (size_t i = 0; i + 1 < ops.size() && i < 16; ++i) gs_.fill_comps[i] = op_num(ops, i);
        } else {
            gs_.fill_pat.active = false;
            for (size_t i = 0; i < ops.size() && i < 16; ++i) gs_.fill_comps[i] = op_num(ops, i);
        }
    } else if (op == "SC" || op == "SCN") {
        if (!ops.empty() && ops.back().is_name() && gs_.stroke_cs->kind == color::ColorSpace::Kind::Pattern) {
            gs_.stroke_pat = {ops.back().sval, resources, true};
            for (size_t i = 0; i + 1 < ops.size() && i < 16; ++i) gs_.stroke_comps[i] = op_num(ops, i);
        } else {
            gs_.stroke_pat.active = false;
            for (size_t i = 0; i < ops.size() && i < 16; ++i) gs_.stroke_comps[i] = op_num(ops, i);
        }
    }
    // Shading operator
    else if (op == "sh" && !ops.empty() && ops[0].is_name()) {
        if (oc_hidden_depth_ == 0 && !gs_.clip.empty) {
            pdf::PdfObj shd = doc_.dict_get_resolved(resources, "Shading");
            if (shd.is_dict()) {
                if (const pdf::PdfObj* sref = shd.dict_get(ops[0].sval)) {
                    std::shared_ptr<shading::Shading> sh;
                    int id = sref->is_ref() ? sref->refval.num : 0;
                    if (id > 0 && cache_->shading_cache.contains(id)) sh = cache_->shading_cache[id];
                    else {
                        sh = shading::parse_shading(doc_, *sref, &resources);
                        if (id > 0 && sh) cache_->shading_cache[id] = sh;
                    }
                    if (sh) {
                        shading::render_shading(*sh, gs_.ctm, gs_.fill_alpha, gs_.blend_mode,
                                                *surf_, gs_.clip, gs_.smask.get(), nullptr);
                    }
                }
            }
        }
    }
    // XObject (Image or Form)
    else if (op == "Do" && !ops.empty() && ops[0].is_name()) {
        if (oc_hidden_depth_ == 0 && !gs_.clip.empty) {
            pdf::PdfObj xod = doc_.dict_get_resolved(resources, "XObject");
            if (xod.is_dict()) {
                pdf::PdfObj xo = doc_.dict_get_resolved(xod, ops[0].sval);
                if (xo.is_stream()) {
                    pdf::PdfObj sub = doc_.dict_get_resolved(xo, "Subtype");
                    if (sub.is_name() && sub.sval == "Form") {
                        draw_form_xobject(xo, resources, depth + 1);
                    } else if (sub.is_name() && sub.sval == "Image") {
                        draw_image_xobject(xo, resources);
                    }
                }
            }
        }
    }
    // Inline image: BI <dict pairs> ID <bytes> EI
    else if (op == "BI") {
        pdf::Parser p(data, size, pos);
        pdf::PdfDict idict;
        while (!p.eof()) {
            p.skip_ws();
            if (p.match_keyword("ID")) break;
            pdf::PdfObj k, v;
            if (!p.parse_obj(k) || !k.is_name()) break;
            if (!p.parse_obj(v)) break;
            idict.emplace_back(std::move(k.sval), std::move(v));
        }
        size_t img_start = p.pos();
        if (img_start < size && (data[img_start] == ' ' || data[img_start] == '\n' || data[img_start] == '\r')) {
            ++img_start;
        }
        // Scan for EI preceded by whitespace and followed by whitespace/EOF
        size_t img_end = img_start;
        for (size_t i = img_start; i + 2 <= size; ++i) {
            if (data[i] == 'E' && data[i + 1] == 'I' &&
                (i == img_start || data[i - 1] <= ' ') &&
                (i + 2 == size || data[i + 2] <= ' ')) {
                img_end = (i > img_start && data[i - 1] <= ' ') ? i - 1 : i;
                pos = i + 2;
                break;
            }
        }
        if (img_end > img_start) {
            pdf::PdfObj io = pdf::PdfObj::make_dict(std::move(idict));
            draw_image_xobject(io, resources, true, std::span<const uint8_t>(data + img_start, img_end - img_start));
        }
    }
    // Text object operators
    else if (op == "BT") {
        in_text_ = true;
        tm_ = Mat::identity();
        tlm_ = Mat::identity();
        text_clip_path_.clear();
        has_text_clip_ = false;
    } else if (op == "ET") {
        if (has_text_clip_) {
            raster::CoverageMask cov;
            raster::rasterize_fill(text_clip_path_, Mat::identity(), raster::FillRule::NonZero,
                                   surf_->width, surf_->height, gs_.clip.bbox, cov);
            comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
            text_clip_path_.clear();
            has_text_clip_ = false;
        }
        in_text_ = false;
    } else if (op == "Tf" && ops.size() >= 2 && ops[0].is_name()) {
        gs_.font_size = op_num(ops, 1, 12.0);
        pdf::PdfObj fd = doc_.dict_get_resolved(resources, "Font");
        if (fd.is_dict()) {
            if (const pdf::PdfObj* fref = fd.dict_get(ops[0].sval)) {
                gs_.font = get_font_cached(*fref);
            }
        }
    } else if (op == "Tc" && !ops.empty()) { gs_.char_space = op_num(ops, 0, 0.0); }
    else if (op == "Tw" && !ops.empty()) { gs_.word_space = op_num(ops, 0, 0.0); }
    else if (op == "Tz" && !ops.empty()) { gs_.horiz_scale = op_num(ops, 0, 100.0); }
    else if (op == "TL" && !ops.empty()) { gs_.leading = op_num(ops, 0, 0.0); }
    else if (op == "Tr" && !ops.empty()) { gs_.text_render_mode = std::clamp<int>(static_cast<int>(ops[0].as_int(0)), 0, 7); }
    else if (op == "Ts" && !ops.empty()) { gs_.text_rise = op_num(ops, 0, 0.0); }
    else if (op == "Td" && ops.size() >= 2) {
        tlm_ = Mat::translate(op_num(ops, 0), op_num(ops, 1)).concat(tlm_);
        tm_ = tlm_;
    } else if (op == "TD" && ops.size() >= 2) {
        double tx = op_num(ops, 0), ty = op_num(ops, 1);
        gs_.leading = -ty;
        tlm_ = Mat::translate(tx, ty).concat(tlm_);
        tm_ = tlm_;
    } else if (op == "Tm" && ops.size() >= 6) {
        tlm_ = {op_num(ops,0,1), op_num(ops,1,0), op_num(ops,2,0), op_num(ops,3,1), op_num(ops,4,0), op_num(ops,5,0)};
        tm_ = tlm_;
    } else if (op == "T*") {
        tlm_ = Mat::translate(0.0, -gs_.leading).concat(tlm_);
        tm_ = tlm_;
    } else if (op == "Tj" && !ops.empty() && ops[0].is_string()) {
        draw_text_string(ops[0].sval, resources, depth);
    } else if (op == "'" && !ops.empty() && ops[0].is_string()) {
        tlm_ = Mat::translate(0.0, -gs_.leading).concat(tlm_);
        tm_ = tlm_;
        draw_text_string(ops[0].sval, resources, depth);
    } else if (op == "\"" && ops.size() >= 3 && ops[2].is_string()) {
        gs_.word_space = op_num(ops, 0);
        gs_.char_space = op_num(ops, 1);
        tlm_ = Mat::translate(0.0, -gs_.leading).concat(tlm_);
        tm_ = tlm_;
        draw_text_string(ops[2].sval, resources, depth);
    } else if (op == "TJ" && !ops.empty() && ops[0].is_array()) {
        double th = gs_.horiz_scale / 100.0;
        bool vert = gs_.font && gs_.font->vertical;
        for (const auto& el : *ops[0].arr) {
            if (el.is_string()) {
                draw_text_string(el.sval, resources, depth);
            } else if (el.is_num()) {
                double adj = -(el.as_num(0.0) / 1000.0) * gs_.font_size;
                if (vert) tm_ = Mat::translate(0.0, adj).concat(tm_);
                else tm_ = Mat::translate(adj * th, 0.0).concat(tm_);
            }
        }
    }
    // Type 3 font glyph metrics
    else if (op == "d0") { type3_colored_ = true; }
    else if (op == "d1") { type3_colored_ = false; }
    // Marked Content & Optional Content (bounded against marcas_abiertas!)
    else if (op == "BMC") {
        if (oc_stack_.size() < 65536) oc_stack_.push_back(true);
    } else if (op == "BDC") {
        bool vis = true;
        if (ops.size() >= 2 && ops[0].is_name() && ops[0].sval == "OC") {
            if (ops[1].is_name()) {
                pdf::PdfObj props = doc_.dict_get_resolved(resources, "Properties");
                if (props.is_dict()) {
                    if (const pdf::PdfObj* oc_ref = props.dict_get(ops[1].sval)) {
                        vis = doc_.is_ocg_visible(*oc_ref);
                    }
                }
            } else if (ops[1].is_dict()) {
                vis = doc_.is_ocg_visible(ops[1]);
            }
        }
        if (oc_stack_.size() < 65536) oc_stack_.push_back(vis);
        if (!vis) ++oc_hidden_depth_;
    } else if (op == "EMC") {
        if (!oc_stack_.empty()) {
            if (!oc_stack_.back() && oc_hidden_depth_ > 0) --oc_hidden_depth_;
            oc_stack_.pop_back();
        }
    } else if (op == "BX") { ++bx_depth_; }
    else if (op == "EX") { if (bx_depth_ > 0) --bx_depth_; }
}

namespace {

inline bool is_pdf_delim_fast(uint8_t c) noexcept {
    return c <= ' ' || c == '(' || c == ')' || c == '<' || c == '>' ||
           c == '[' || c == ']' || c == '{' || c == '}' || c == '/' || c == '%';
}

// Fast locale-independent ASCII float parser (handles PDF ints & decimals without strtod overhead!)
inline bool fast_parse_number(const uint8_t* data, size_t size, size_t& pos, double& out) noexcept {
    size_t i = pos;
    if (i >= size) return false;
    bool neg = false;
    if (data[i] == '-') { neg = true; ++i; }
    else if (data[i] == '+') { ++i; }
    if (i >= size) return false;

    uint64_t int_part = 0;
    int digits = 0;
    bool overflow = false;
    while (i < size && data[i] >= '0' && data[i] <= '9') {
        if (digits < 18) int_part = int_part * 10 + static_cast<uint64_t>(data[i] - '0');
        else overflow = true;
        ++digits; ++i;
    }
    double val = static_cast<double>(int_part);
    if (i < size && data[i] == '.') {
        ++i;
        uint64_t frac = 0;
        int fdigits = 0;
        while (i < size && data[i] >= '0' && data[i] <= '9') {
            if (fdigits < 18) { frac = frac * 10 + static_cast<uint64_t>(data[i] - '0'); ++fdigits; }
            ++digits; ++i;
        }
        static constexpr double POW10_INV[19] = {
            1.0, 1e-1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-9,
            1e-10, 1e-11, 1e-12, 1e-13, 1e-14, 1e-15, 1e-16, 1e-17, 1e-18
        };
        if (fdigits > 0) val += static_cast<double>(frac) * POW10_INV[fdigits];
    }
    if (digits == 0) return false;
    if (overflow || (i < size && !is_pdf_delim_fast(data[i]))) {
        // Fallback for scientific notation / huge numbers
        size_t start = pos;
        while (i < size && !is_pdf_delim_fast(data[i])) ++i;
        char tmp[64];
        size_t len = std::min(i - start, sizeof(tmp) - 1);
        std::memcpy(tmp, data + start, len);
        tmp[len] = '\0';
        char* ep = nullptr;
        out = std::strtod(tmp, &ep);
        if (ep == tmp) return false;
        pos = start + static_cast<size_t>(ep - tmp);
        return true;
    }
    out = neg ? -val : val;
    pos = i;
    return true;
}

} // namespace

// Fast zero-alloc content stream loop (handles numeric & path/color/state ops on stack without PdfObj heap allocs!)
void Interpreter::run_stream(std::span<const uint8_t> data, const pdf::PdfObj& resources, int depth) {
    if (depth > 128 || data.empty()) return;
    const uint8_t* ptr = data.data();
    const size_t size = data.size();
    size_t pos = 0;

    // Fast stack operand buffer for pure-numeric hot paths (m, l, c, v, y, re, cm, rg, RG, g, G, k, K, w, J, j, M, Td, Tm, sc, scn, SC, SCN)
    double fnums[16];
    int n_fnums = 0;
    std::vector<pdf::PdfObj> ops;
    ops.reserve(16);

    auto spill_fnums = [&]() {
        for (int k = 0; k < n_fnums; ++k) {
            if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_real(fnums[k]));
        }
        n_fnums = 0;
    };

    while (pos < size) {
        if ((++local_ops_ & 4095ULL) == 0ULL) {
            if (!budget_.charge_ops(4096)) break;
        }
        // Inline skip whitespace & comments
        while (pos < size) {
            uint8_t ch = ptr[pos];
            if (ch <= ' ') { ++pos; continue; }
            if (ch == '%') {
                while (pos < size && ptr[pos] != '\n' && ptr[pos] != '\r') ++pos;
                continue;
            }
            break;
        }
        if (pos >= size) break;

        uint8_t c = ptr[pos];
        // Fast numeric operand (90% of all tokens in helipuerto, abismo, ovillo, cebolla!)
        if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
            double v = 0.0;
            size_t saved_p = pos;
            if (fast_parse_number(ptr, size, pos, v)) {
                if (ops.empty() && n_fnums < 16) {
                    fnums[n_fnums++] = v;
                } else {
                    spill_fnums();
                    if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_real(v));
                }
                continue;
            }
            pos = saved_p;
        }

        if (c == '/' || c == '(' || c == '<' || c == '[') {
            spill_fnums();
            pdf::Parser p(ptr, size, pos);
            pdf::PdfObj o;
            if (p.parse_obj(o)) {
                if (ops.size() < 64) ops.push_back(std::move(o));
                pos = p.pos();
            } else {
                ++pos;
            }
            continue;
        }

        // Parse operator token as zero-alloc string_view
        size_t tstart = pos;
        while (pos < size && !is_pdf_delim_fast(ptr[pos])) ++pos;
        if (pos == tstart) { ++pos; continue; }
        std::string_view op(reinterpret_cast<const char*>(ptr + tstart), pos - tstart);

        // Hot zero-alloc operator dispatch when all operands are in fnums[]!
        if (ops.empty()) {
            if (op.size() == 1) {
                char o0 = op[0];
                if (o0 == 'm' && n_fnums >= 2) {
                    cur_pt_ = {fnums[0], fnums[1]};
                    path_.move_to(cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'l' && n_fnums >= 2) {
                    cur_pt_ = {fnums[0], fnums[1]};
                    path_.line_to(cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'c' && n_fnums >= 6) {
                    Vec2 p1{fnums[0], fnums[1]}, p2{fnums[2], fnums[3]};
                    cur_pt_ = {fnums[4], fnums[5]};
                    path_.cubic_to(p1.x, p1.y, p2.x, p2.y, cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(p1); path_ubox_.include(p2); path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'v' && n_fnums >= 4) {
                    Vec2 p0 = has_cur_pt_ ? cur_pt_ : Vec2{0, 0};
                    Vec2 p2{fnums[0], fnums[1]};
                    cur_pt_ = {fnums[2], fnums[3]};
                    path_.cubic_to(p0.x, p0.y, p2.x, p2.y, cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(p0); path_ubox_.include(p2); path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'y' && n_fnums >= 4) {
                    Vec2 p1{fnums[0], fnums[1]};
                    cur_pt_ = {fnums[2], fnums[3]};
                    path_.cubic_to(p1.x, p1.y, cur_pt_.x, cur_pt_.y, cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(p1); path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'h') { path_.close(); n_fnums = 0; continue; }
                if (o0 == 'S') {
                    bool was_seg = (!pending_clip_ && oc_hidden_depth_ == 0 && !gs_.clip.empty &&
                                    path_.verbs.size() == 2 && path_.verbs[0] == raster::Path::Verb::MoveTo &&
                                    path_.verbs[1] == raster::Path::Verb::LineTo &&
                                    clip_chain_.empty() && !mdash_.active);
                    if (was_seg && prepare_fast_dot() &&
                        draw_fast_micro_seg(path_.pts[0].x, path_.pts[0].y, path_.pts[1].x, path_.pts[1].y)) {
                        path_.clear();
                        path_ubox_ = Rect::empty();
                        has_cur_pt_ = false;
                        n_fnums = 0;
                        uint64_t burst = 0;
                        while (pos < size) {
                            size_t save = pos;
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (pos >= size) break;
                            double x1, y1, x2, y2;
                            if (!fast_parse_number(ptr, size, pos, x1)) { pos = save; break; }
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (!fast_parse_number(ptr, size, pos, y1)) { pos = save; break; }
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (pos >= size || ptr[pos] != 'm' || (pos + 1 < size && !is_pdf_delim_fast(ptr[pos + 1]))) { pos = save; break; }
                            ++pos;
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (!fast_parse_number(ptr, size, pos, x2)) { pos = save; break; }
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (!fast_parse_number(ptr, size, pos, y2)) { pos = save; break; }
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (pos >= size || ptr[pos] != 'l' || (pos + 1 < size && !is_pdf_delim_fast(ptr[pos + 1]))) { pos = save; break; }
                            ++pos;
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (pos >= size || ptr[pos] != 'S' || (pos + 1 < size && !is_pdf_delim_fast(ptr[pos + 1]))) { pos = save; break; }
                            ++pos;
                            if (!draw_fast_micro_seg(x1, y1, x2, y2)) { pos = save; break; }
                            if ((++burst & 4095ULL) == 0ULL) {
                                if (!budget_.charge_ops(4096 * 3)) break;
                            }
                        }
                        continue;
                    }
                    paint_path(false, raster::FillRule::NonZero, true, resources, depth);
                    n_fnums = 0; continue;
                }
                if (o0 == 's') { path_.close(); paint_path(false, raster::FillRule::NonZero, true, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'f' || o0 == 'F') { paint_path(true, raster::FillRule::NonZero, false, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'n') { paint_path(false, raster::FillRule::NonZero, false, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'W') { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::NonZero; n_fnums = 0; continue; }
                if (o0 == 'q') {
                    if (gstack_.size() < 256) {
                        gstack_.push_back(gs_);
                        if (!clip_chain_.empty()) ++deferred_q_depth_;
                        if (mdash_.active) ++mdash_.q_depth;
                    }
                    n_fnums = 0; continue;
                }
                if (o0 == 'Q') {
                    if (mdash_.active) {
                        if (mdash_.q_depth > 0) --mdash_.q_depth;
                        else flush_micro_dash();
                    }
                    if (deferred_q_depth_ > 0) {
                        --deferred_q_depth_;
                    } else if (!clip_chain_.empty()) {
                        flush_clip_chain();
                    }
                    if (!gstack_.empty()) { gs_ = std::move(gstack_.back()); gstack_.pop_back(); }
                    n_fnums = 0; continue;
                }
                if (o0 == 'w' && n_fnums >= 1) {
                    gs_.stroke.width = std::max(0.0, fnums[0]);
                    n_fnums = 0; continue;
                }
                if (o0 == 'J' && n_fnums >= 1) {
                    gs_.stroke.cap = static_cast<raster::LineCap>(std::clamp<int>(static_cast<int>(fnums[0]), 0, 2));
                    n_fnums = 0; continue;
                }
                if (o0 == 'j' && n_fnums >= 1) {
                    gs_.stroke.join = static_cast<raster::LineJoin>(std::clamp<int>(static_cast<int>(fnums[0]), 0, 2));
                    n_fnums = 0; continue;
                }
                if (o0 == 'g' && n_fnums >= 1) {
                    gs_.fill_cs = color::make_device_gray();
                    gs_.fill_comps[0] = fnums[0];
                    gs_.fill_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (o0 == 'G' && n_fnums >= 1) {
                    gs_.stroke_cs = color::make_device_gray();
                    gs_.stroke_comps[0] = fnums[0];
                    gs_.stroke_pat.active = false;
                    n_fnums = 0; continue;
                }
            } else if (op.size() == 2) {
                if (op == "re" && n_fnums >= 4) {
                    double x = fnums[0], y = fnums[1], w = fnums[2], h = fnums[3];
                    path_.add_rect(x, y, w, h);
                    path_ubox_.include(x, y); path_ubox_.include(x + w, y + h);
                    cur_pt_ = {x, y};
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (op == "f*") { paint_path(true, raster::FillRule::EvenOdd, false, resources, depth); n_fnums = 0; continue; }
                if (op == "W*") { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::EvenOdd; n_fnums = 0; continue; }
                if (op == "rg" && n_fnums >= 3) {
                    gs_.fill_cs = color::make_device_rgb();
                    gs_.fill_comps[0] = fnums[0]; gs_.fill_comps[1] = fnums[1]; gs_.fill_comps[2] = fnums[2];
                    gs_.fill_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (op == "RG" && n_fnums >= 3) {
                    gs_.stroke_cs = color::make_device_rgb();
                    gs_.stroke_comps[0] = fnums[0]; gs_.stroke_comps[1] = fnums[1]; gs_.stroke_comps[2] = fnums[2];
                    gs_.stroke_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (op == "cm" && n_fnums >= 6) {
                    Mat m{fnums[0], fnums[1], fnums[2], fnums[3], fnums[4], fnums[5]};
                    if (m.is_finite()) gs_.ctm = m.concat(gs_.ctm);
                    n_fnums = 0; continue;
                }
                if (op == "BT") {
                    if (!clip_chain_.empty()) flush_clip_chain();
                    in_text_ = true; tm_ = Mat::identity(); tlm_ = Mat::identity();
                    text_clip_path_.clear(); has_text_clip_ = false;
                    n_fnums = 0; continue;
                }
                if (op == "ET") {
                    if (has_text_clip_) {
                        raster::CoverageMask cov;
                        raster::rasterize_fill(text_clip_path_, Mat::identity(), raster::FillRule::NonZero,
                                               surf_->width, surf_->height, gs_.clip.bbox, cov);
                        comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
                        text_clip_path_.clear(); has_text_clip_ = false;
                    }
                    in_text_ = false; n_fnums = 0; continue;
                }
                if (op == "Td" && n_fnums >= 2) {
                    tlm_ = Mat::translate(fnums[0], fnums[1]).concat(tlm_);
                    tm_ = tlm_; n_fnums = 0; continue;
                }
                if (op == "Tm" && n_fnums >= 6) {
                    tlm_ = {fnums[0], fnums[1], fnums[2], fnums[3], fnums[4], fnums[5]};
                    tm_ = tlm_; n_fnums = 0; continue;
                }
                if (op == "sc" && n_fnums >= 1 && gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern) {
                    gs_.fill_pat.active = false;
                    for (int k = 0; k < n_fnums; ++k) gs_.fill_comps[k] = fnums[k];
                    n_fnums = 0; continue;
                }
                if (op == "SC" && n_fnums >= 1 && gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern) {
                    gs_.stroke_pat.active = false;
                    for (int k = 0; k < n_fnums; ++k) gs_.stroke_comps[k] = fnums[k];
                    n_fnums = 0; continue;
                }
            } else if (op == "scn" && n_fnums >= 1 && gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern) {
                gs_.fill_pat.active = false;
                for (int k = 0; k < n_fnums; ++k) gs_.fill_comps[k] = fnums[k];
                n_fnums = 0; continue;
            } else if (op == "SCN" && n_fnums >= 1 && gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern) {
                gs_.stroke_pat.active = false;
                for (int k = 0; k < n_fnums; ++k) gs_.stroke_comps[k] = fnums[k];
                n_fnums = 0; continue;
            }
        }

        if (op == "true") { spill_fnums(); if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_bool(true)); continue; }
        if (op == "false") { spill_fnums(); if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_bool(false)); continue; }
        if (op == "null") { spill_fnums(); if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_null()); continue; }

        spill_fnums();
        exec_op(op, ops, resources, ptr, size, pos, depth);
        ops.clear();
    }
    if (depth > 0) {
        if (!clip_chain_.empty()) flush_clip_chain();
        if (mdash_.active) flush_micro_dash();
    }
}

// Streaming Flate content-stream executor with double-buffered producer thread + tight zero-length dot burst scanner!
// Processes arbitrarily large content streams (helipuerto 933 MB, abismo 536 MB) with < 2 MB RAM and overlapped inflate!
void Interpreter::run_stream_inflate(std::span<const uint8_t> compressed, const pdf::PdfObj& resources, int depth) {
    if (depth > 128 || compressed.empty()) return;

    constexpr size_t CHUNK_SZ = 512 * 1024;
    constexpr size_t LOW_WATER = 64 * 1024;
    constexpr size_t BUF_CAP = CHUNK_SZ + LOW_WATER;

    // 2-slot double buffer fed by dedicated InflateStream producer thread
    struct InfChunk {
        std::vector<uint8_t> data;
        size_t len = 0;
        bool ready = false;
        bool eof = false;
    };
    InfChunk chunks[2];
    chunks[0].data.resize(CHUNK_SZ);
    chunks[1].data.resize(CHUNK_SZ);
    std::mutex qmtx;
    std::condition_variable qcv;
    bool stop_prod = false;

    std::thread prod([&]() {
        filters::InflateStream inf;
        inf.reset(compressed);
        int slot = 0;
        while (true) {
            {
                std::unique_lock<std::mutex> lk(qmtx);
                qcv.wait(lk, [&]() { return !chunks[slot].ready || stop_prod; });
                if (stop_prod) return;
            }
            size_t got = inf.read(chunks[slot].data.data(), CHUNK_SZ);
            bool is_eof = (got == 0 || inf.eof() || inf.error());
            {
                std::lock_guard<std::mutex> lk(qmtx);
                chunks[slot].len = got;
                chunks[slot].eof = is_eof;
                chunks[slot].ready = true;
            }
            qcv.notify_one();
            if (is_eof) return;
            slot ^= 1;
        }
    });
    struct ProdJoin {
        std::mutex& m; std::condition_variable& cv; bool& stop; std::thread& t;
        ~ProdJoin() {
            { std::lock_guard<std::mutex> lk(m); stop = true; }
            cv.notify_one();
            if (t.joinable()) t.join();
        }
    } pguard{qmtx, qcv, stop_prod, prod};

    std::vector<uint8_t> buf(BUF_CAP);
    size_t fill = 0, pos = 0;
    bool eof_inf = false;
    int cur_slot = 0;

    auto ensure_bytes = [&]() {
        if (eof_inf) return;
        size_t rem = fill - pos;
        if (rem >= LOW_WATER) return;
        if (rem > 0 && pos > 0) std::memmove(buf.data(), buf.data() + pos, rem);
        pos = 0;
        fill = rem;
        while (!eof_inf && fill + CHUNK_SZ <= BUF_CAP) {
            size_t clen = 0;
            bool ceof = false;
            {
                std::unique_lock<std::mutex> lk(qmtx);
                qcv.wait(lk, [&]() { return chunks[cur_slot].ready; });
                clen = chunks[cur_slot].len;
                ceof = chunks[cur_slot].eof;
            }
            if (clen > 0) {
                std::memcpy(buf.data() + fill, chunks[cur_slot].data.data(), clen);
                fill += clen;
            }
            {
                std::lock_guard<std::mutex> lk(qmtx);
                chunks[cur_slot].ready = false;
            }
            qcv.notify_one();
            cur_slot ^= 1;
            if (ceof) { eof_inf = true; break; }
            if (fill >= LOW_WATER) break;
        }
    };
    ensure_bytes();

    double fnums[16];
    int n_fnums = 0;
    std::vector<pdf::PdfObj> ops;
    ops.reserve(16);
    auto spill_fnums = [&]() {
        for (int k = 0; k < n_fnums; ++k) {
            if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_real(fnums[k]));
        }
        n_fnums = 0;
    };

    while (true) {
        if (!eof_inf && pos + LOW_WATER > fill) ensure_bytes();
        if (pos >= fill) break;
        if ((++local_ops_ & 4095ULL) == 0ULL) {
            if (!budget_.charge_ops(4096)) break;
        }

        while (pos < fill) {
            uint8_t ch = buf[pos];
            if (ch <= ' ') { ++pos; continue; }
            if (ch == '%') {
                while (pos < fill && buf[pos] != '\n' && buf[pos] != '\r') ++pos;
                if (pos >= fill && !eof_inf) { ensure_bytes(); continue; }
                continue;
            }
            break;
        }
        if (pos >= fill) {
            if (eof_inf) break;
            continue;
        }

        uint8_t c = buf[pos];
        if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
            double v = 0.0;
            size_t saved_p = pos;
            if (fast_parse_number(buf.data(), fill, pos, v)) {
                if (ops.empty() && n_fnums < 16) {
                    fnums[n_fnums++] = v;
                } else {
                    spill_fnums();
                    if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_real(v));
                }
                continue;
            }
            pos = saved_p;
        }

        if (c == '/' || c == '(' || c == '<' || c == '[') {
            spill_fnums();
            pdf::Parser p(buf.data(), fill, pos);
            pdf::PdfObj o;
            if (p.parse_obj(o)) {
                if (ops.size() < 64) ops.push_back(std::move(o));
                pos = p.pos();
            } else {
                ++pos;
            }
            continue;
        }

        size_t tstart = pos;
        while (pos < fill && !is_pdf_delim_fast(buf[pos])) ++pos;
        if (pos == tstart) { ++pos; continue; }
        std::string_view op(reinterpret_cast<const char*>(buf.data() + tstart), pos - tstart);

        if (ops.empty()) {
            if (op.size() == 1) {
                char o0 = op[0];
                if (o0 == 'm' && n_fnums >= 2) {
                    cur_pt_ = {fnums[0], fnums[1]};
                    path_.move_to(cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'l' && n_fnums >= 2) {
                    cur_pt_ = {fnums[0], fnums[1]};
                    path_.line_to(cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'c' && n_fnums >= 6) {
                    Vec2 p1{fnums[0], fnums[1]}, p2{fnums[2], fnums[3]};
                    cur_pt_ = {fnums[4], fnums[5]};
                    path_.cubic_to(p1.x, p1.y, p2.x, p2.y, cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(p1); path_ubox_.include(p2); path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'v' && n_fnums >= 4) {
                    Vec2 p0 = has_cur_pt_ ? cur_pt_ : Vec2{0, 0};
                    Vec2 p2{fnums[0], fnums[1]};
                    cur_pt_ = {fnums[2], fnums[3]};
                    path_.cubic_to(p0.x, p0.y, p2.x, p2.y, cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(p0); path_ubox_.include(p2); path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'y' && n_fnums >= 4) {
                    Vec2 p1{fnums[0], fnums[1]};
                    cur_pt_ = {fnums[2], fnums[3]};
                    path_.cubic_to(p1.x, p1.y, cur_pt_.x, cur_pt_.y, cur_pt_.x, cur_pt_.y);
                    path_ubox_.include(p1); path_ubox_.include(cur_pt_);
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (o0 == 'h') { path_.close(); n_fnums = 0; continue; }
                if (o0 == 'S') {
                    // Tight sub-pixel micro-stroke burst scanner (helipuerto 28M `x1 y1 m x2 y2 l S`!)
                    bool was_seg = (!pending_clip_ && oc_hidden_depth_ == 0 && !gs_.clip.empty &&
                                    path_.verbs.size() == 2 && path_.verbs[0] == raster::Path::Verb::MoveTo &&
                                    path_.verbs[1] == raster::Path::Verb::LineTo &&
                                    clip_chain_.empty() && !mdash_.active);
                    if (was_seg && prepare_fast_dot() &&
                        draw_fast_micro_seg(path_.pts[0].x, path_.pts[0].y, path_.pts[1].x, path_.pts[1].y)) {
                        path_.clear();
                        path_ubox_ = Rect::empty();
                        has_cur_pt_ = false;
                        n_fnums = 0;
                        const uint8_t* bd = buf.data();
                        uint64_t burst = 0;
                        while (true) {
                            if (!eof_inf && pos + 256 > fill) { ensure_bytes(); bd = buf.data(); }
                            size_t save = pos;
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (pos >= fill) break;
                            double x1, y1, x2, y2;
                            if (!fast_parse_number(bd, fill, pos, x1)) { pos = save; break; }
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (!fast_parse_number(bd, fill, pos, y1)) { pos = save; break; }
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (pos >= fill || bd[pos] != 'm' || (pos + 1 < fill && !is_pdf_delim_fast(bd[pos + 1]))) { pos = save; break; }
                            ++pos;
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (!fast_parse_number(bd, fill, pos, x2)) { pos = save; break; }
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (!fast_parse_number(bd, fill, pos, y2)) { pos = save; break; }
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (pos >= fill || bd[pos] != 'l' || (pos + 1 < fill && !is_pdf_delim_fast(bd[pos + 1]))) { pos = save; break; }
                            ++pos;
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (pos >= fill || bd[pos] != 'S' || (pos + 1 < fill && !is_pdf_delim_fast(bd[pos + 1]))) { pos = save; break; }
                            ++pos;
                            if (!draw_fast_micro_seg(x1, y1, x2, y2)) { pos = save; break; }
                            if ((++burst & 4095ULL) == 0ULL) {
                                if (!budget_.charge_ops(4096 * 3)) break;
                            }
                        }
                        continue;
                    }
                    paint_path(false, raster::FillRule::NonZero, true, resources, depth);
                    n_fnums = 0; continue;
                }
                if (o0 == 's') { path_.close(); paint_path(false, raster::FillRule::NonZero, true, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'f' || o0 == 'F') {
                    // Tight sub-2px axis-aligned micro-rect burst scanner (helipuerto & abismo millions of `x y w h re f`!)
                    bool can_rect = (!pending_clip_ && oc_hidden_depth_ == 0 && !gs_.clip.empty &&
                                     clip_chain_.empty() && !mdash_.active &&
                                     gs_.blend_mode == comp::BlendMode::Normal && !gs_.smask && !surf_->knockout &&
                                     !(in_type3_ && !type3_colored_) &&
                                     gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern &&
                                     !(gs_.fill_cs->kind == color::ColorSpace::Kind::Separation && gs_.fill_cs->sep_name == "None") &&
                                     path_.verbs.size() == 5 && path_.pts.size() == 4 &&
                                     path_.verbs[0] == raster::Path::Verb::MoveTo &&
                                     path_.verbs[1] == raster::Path::Verb::LineTo &&
                                     path_.verbs[2] == raster::Path::Verb::LineTo &&
                                     path_.verbs[3] == raster::Path::Verb::LineTo &&
                                     path_.verbs[4] == raster::Path::Verb::Close &&
                                     path_.pts[0].y == path_.pts[1].y && path_.pts[1].x == path_.pts[2].x &&
                                     path_.pts[2].y == path_.pts[3].y && path_.pts[3].x == path_.pts[0].x);
                    if (can_rect) {
                        RGBA fcol = gs_.current_fill_rgba();
                        double rx = path_.pts[0].x, ry = path_.pts[0].y;
                        double rw = path_.pts[1].x - rx, rh = path_.pts[2].y - ry;
                        if (draw_fast_micro_rect(rx, ry, rw, rh, fcol)) {
                            path_.clear();
                            path_ubox_ = Rect::empty();
                            has_cur_pt_ = false;
                            n_fnums = 0;
                            const uint8_t* bd = buf.data();
                            uint64_t burst = 0;
                            while (true) {
                                if (!eof_inf && pos + 256 > fill) { ensure_bytes(); bd = buf.data(); }
                                size_t save = pos;
                                while (pos < fill && bd[pos] <= ' ') ++pos;
                                if (pos >= fill) break;
                                double x, y, w, h;
                                if (!fast_parse_number(bd, fill, pos, x)) { pos = save; break; }
                                while (pos < fill && bd[pos] <= ' ') ++pos;
                                if (!fast_parse_number(bd, fill, pos, y)) { pos = save; break; }
                                while (pos < fill && bd[pos] <= ' ') ++pos;
                                if (!fast_parse_number(bd, fill, pos, w)) { pos = save; break; }
                                while (pos < fill && bd[pos] <= ' ') ++pos;
                                if (!fast_parse_number(bd, fill, pos, h)) { pos = save; break; }
                                while (pos < fill && bd[pos] <= ' ') ++pos;
                                if (pos + 1 >= fill || bd[pos] != 'r' || bd[pos + 1] != 'e' ||
                                    (pos + 2 < fill && !is_pdf_delim_fast(bd[pos + 2]))) { pos = save; break; }
                                pos += 2;
                                while (pos < fill && bd[pos] <= ' ') ++pos;
                                if (pos >= fill || (bd[pos] != 'f' && bd[pos] != 'F')) { pos = save; break; }
                                ++pos;
                                if (pos < fill && bd[pos] == '*') ++pos;
                                if (pos < fill && !is_pdf_delim_fast(bd[pos])) { pos = save; break; }
                                if (!draw_fast_micro_rect(x, y, w, h, fcol)) { pos = save; break; }
                                if ((++burst & 4095ULL) == 0ULL) {
                                    if (!budget_.charge_ops(4096 * 2)) break;
                                }
                            }
                            continue;
                        }
                    }
                    paint_path(true, raster::FillRule::NonZero, false, resources, depth);
                    n_fnums = 0; continue;
                }
                if (o0 == 'n') { paint_path(false, raster::FillRule::NonZero, false, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'W') { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::NonZero; n_fnums = 0; continue; }
                if (o0 == 'q') {
                    if (gstack_.size() < 256) {
                        gstack_.push_back(gs_);
                        if (!clip_chain_.empty()) ++deferred_q_depth_;
                        if (mdash_.active) ++mdash_.q_depth;
                    }
                    n_fnums = 0; continue;
                }
                if (o0 == 'Q') {
                    if (mdash_.active) {
                        if (mdash_.q_depth > 0) --mdash_.q_depth;
                        else flush_micro_dash();
                    }
                    if (deferred_q_depth_ > 0) {
                        --deferred_q_depth_;
                    } else if (!clip_chain_.empty()) {
                        flush_clip_chain();
                    }
                    if (!gstack_.empty()) { gs_ = std::move(gstack_.back()); gstack_.pop_back(); }
                    n_fnums = 0; continue;
                }
                if (o0 == 'w' && n_fnums >= 1) {
                    gs_.stroke.width = std::max(0.0, fnums[0]);
                    n_fnums = 0; continue;
                }
                if (o0 == 'J' && n_fnums >= 1) {
                    gs_.stroke.cap = static_cast<raster::LineCap>(std::clamp<int>(static_cast<int>(fnums[0]), 0, 2));
                    n_fnums = 0; continue;
                }
                if (o0 == 'j' && n_fnums >= 1) {
                    gs_.stroke.join = static_cast<raster::LineJoin>(std::clamp<int>(static_cast<int>(fnums[0]), 0, 2));
                    n_fnums = 0; continue;
                }
                if (o0 == 'g' && n_fnums >= 1) {
                    gs_.fill_cs = color::make_device_gray();
                    gs_.fill_comps[0] = fnums[0];
                    gs_.fill_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (o0 == 'G' && n_fnums >= 1) {
                    gs_.stroke_cs = color::make_device_gray();
                    gs_.stroke_comps[0] = fnums[0];
                    gs_.stroke_pat.active = false;
                    n_fnums = 0; continue;
                }
            } else if (op.size() == 2) {
                if (op == "re" && n_fnums >= 4) {
                    double x = fnums[0], y = fnums[1], w = fnums[2], h = fnums[3];
                    path_.add_rect(x, y, w, h);
                    path_ubox_.include(x, y); path_ubox_.include(x + w, y + h);
                    cur_pt_ = {x, y};
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (op == "f*") { paint_path(true, raster::FillRule::EvenOdd, false, resources, depth); n_fnums = 0; continue; }
                if (op == "W*") { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::EvenOdd; n_fnums = 0; continue; }
                if (op == "rg" && n_fnums >= 3) {
                    gs_.fill_cs = color::make_device_rgb();
                    gs_.fill_comps[0] = fnums[0]; gs_.fill_comps[1] = fnums[1]; gs_.fill_comps[2] = fnums[2];
                    gs_.fill_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (op == "RG" && n_fnums >= 3) {
                    gs_.stroke_cs = color::make_device_rgb();
                    gs_.stroke_comps[0] = fnums[0]; gs_.stroke_comps[1] = fnums[1]; gs_.stroke_comps[2] = fnums[2];
                    gs_.stroke_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (op == "cm" && n_fnums >= 6) {
                    Mat m{fnums[0], fnums[1], fnums[2], fnums[3], fnums[4], fnums[5]};
                    if (m.is_finite()) gs_.ctm = m.concat(gs_.ctm);
                    n_fnums = 0; continue;
                }
                if (op == "BT") {
                    if (!clip_chain_.empty()) flush_clip_chain();
                    in_text_ = true; tm_ = Mat::identity(); tlm_ = Mat::identity();
                    text_clip_path_.clear(); has_text_clip_ = false;
                    n_fnums = 0; continue;
                }
                if (op == "ET") {
                    if (has_text_clip_) {
                        raster::CoverageMask cov;
                        raster::rasterize_fill(text_clip_path_, Mat::identity(), raster::FillRule::NonZero,
                                               surf_->width, surf_->height, gs_.clip.bbox, cov);
                        comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
                        text_clip_path_.clear(); has_text_clip_ = false;
                    }
                    in_text_ = false; n_fnums = 0; continue;
                }
                if (op == "Td" && n_fnums >= 2) {
                    tlm_ = Mat::translate(fnums[0], fnums[1]).concat(tlm_);
                    tm_ = tlm_; n_fnums = 0; continue;
                }
                if (op == "Tm" && n_fnums >= 6) {
                    tlm_ = {fnums[0], fnums[1], fnums[2], fnums[3], fnums[4], fnums[5]};
                    tm_ = tlm_; n_fnums = 0; continue;
                }
                if (op == "sc" && n_fnums >= 1 && gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern) {
                    gs_.fill_pat.active = false;
                    for (int k = 0; k < n_fnums; ++k) gs_.fill_comps[k] = fnums[k];
                    n_fnums = 0; continue;
                }
                if (op == "SC" && n_fnums >= 1 && gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern) {
                    gs_.stroke_pat.active = false;
                    for (int k = 0; k < n_fnums; ++k) gs_.stroke_comps[k] = fnums[k];
                    n_fnums = 0; continue;
                }
            } else if (op == "scn" && n_fnums >= 1 && gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern) {
                gs_.fill_pat.active = false;
                for (int k = 0; k < n_fnums; ++k) gs_.fill_comps[k] = fnums[k];
                n_fnums = 0; continue;
            } else if (op == "SCN" && n_fnums >= 1 && gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern) {
                gs_.stroke_pat.active = false;
                for (int k = 0; k < n_fnums; ++k) gs_.stroke_comps[k] = fnums[k];
                n_fnums = 0; continue;
            }
        }

        if (op == "true") { spill_fnums(); if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_bool(true)); continue; }
        if (op == "false") { spill_fnums(); if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_bool(false)); continue; }
        if (op == "null") { spill_fnums(); if (ops.size() < 64) ops.push_back(pdf::PdfObj::make_null()); continue; }

        spill_fnums();
        exec_op(op, ops, resources, buf.data(), fill, pos, depth);
        ops.clear();
    }
    if (depth > 0 && !clip_chain_.empty()) flush_clip_chain();
}

void Interpreter::render_annotations(const pdf::PdfObj& page_obj) {
    pdf::PdfObj annots = doc_.dict_get_resolved(page_obj, "Annots");
    if (!annots.is_array()) return;

    int limit = std::min<int>(static_cast<int>(annots.arr->size()), 2048);
    for (int i = 0; i < limit; ++i) {
        pdf::PdfObj an = doc_.resolve((*annots.arr)[i]);
        if (!an.is_dict()) continue;

        // Check /F flags: bit 2 = Hidden, bit 6 = NoView
        int flags = static_cast<int>(doc_.dict_get_resolved(an, "F").as_int(0));
        if ((flags & 2) || (flags & 32)) continue;

        pdf::PdfObj ap = doc_.dict_get_resolved(an, "AP");
        if (!ap.is_dict()) continue;
        pdf::PdfObj n_ap = doc_.dict_get_resolved(ap, "N");
        if (n_ap.is_dict()) {
            pdf::PdfObj as = doc_.dict_get_resolved(an, "AS");
            if (as.is_name()) n_ap = doc_.dict_get_resolved(n_ap, as.sval);
        }
        if (!n_ap.is_stream()) continue;

        Rect annot_rect;
        if (!an.dict_get("Rect") || !doc_.parse_rect(*an.dict_get("Rect"), annot_rect)) continue;

        Rect ap_bbox{0, 0, annot_rect.width(), annot_rect.height()};
        if (const pdf::PdfObj* bb = n_ap.dict_get("BBox")) doc_.parse_rect(*bb, ap_bbox);

        Mat ap_mat = Mat::identity();
        if (const pdf::PdfObj* mo = n_ap.dict_get("Matrix")) {
            pdf::PdfObj ma = doc_.resolve(*mo);
            if (ma.is_array() && ma.arr->size() >= 6) {
                ap_mat = {doc_.resolve((*ma.arr)[0]).as_num(1.0), doc_.resolve((*ma.arr)[1]).as_num(0.0),
                          doc_.resolve((*ma.arr)[2]).as_num(0.0), doc_.resolve((*ma.arr)[3]).as_num(1.0),
                          doc_.resolve((*ma.arr)[4]).as_num(0.0), doc_.resolve((*ma.arr)[5]).as_num(0.0)};
            }
        }
        Rect mapped_bb = ap_mat.map_rect(ap_bbox);
        double sx = mapped_bb.width() > 1e-9 ? (annot_rect.width() / mapped_bb.width()) : 1.0;
        double sy = mapped_bb.height() > 1e-9 ? (annot_rect.height() / mapped_bb.height()) : 1.0;
        Mat fit{sx, 0, 0, sy, annot_rect.x0 - mapped_bb.x0 * sx, annot_rect.y0 - mapped_bb.y0 * sy};

        GState saved = gs_;
        gs_.ctm = fit.concat(page_to_dev_);
        draw_form_xobject(n_ap, pdf::PdfObj::make_null(), 1);
        gs_ = std::move(saved);
    }
}

} // namespace

RenderResult render_page(pdf::Document& doc, int page_num_1based, int side_px) {
    RenderResult res;
    pdf::PageInfo pi;
    if (!doc.get_page(page_num_1based, pi, res.error)) return res;

    Rect box = pi.crop_box;
    double w_pt = box.width() * pi.user_unit;
    double h_pt = box.height() * pi.user_unit;
    if (pi.rotate == 90 || pi.rotate == 270) std::swap(w_pt, h_pt);
    if (!(w_pt > 0.0) || !(h_pt > 0.0)) {
        res.error = "empty page box";
        return res;
    }

    int wpx = 0, hpx = 0;
    fit_dimensions(w_pt, h_pt, side_px, wpx, hpx);
    if (static_cast<uint64_t>(wpx) * hpx > 64'000'000ULL) {
        res.error = "target image too large";
        return res;
    }

    // Build page user-space -> device pixel matrix (origin top-left, y down)
    double scale_x = static_cast<double>(wpx) / (w_pt / pi.user_unit);
    double scale_y = static_cast<double>(hpx) / (h_pt / pi.user_unit);
    Mat page_to_dev = Mat::identity();

    if (pi.rotate == 0) {
        page_to_dev = {scale_x, 0.0, 0.0, -scale_y, -box.x0 * scale_x, box.y1 * scale_y};
    } else if (pi.rotate == 90) {
        page_to_dev = {0.0, scale_y, scale_x, 0.0, -box.y0 * scale_x, -box.x0 * scale_y};
    } else if (pi.rotate == 180) {
        page_to_dev = {-scale_x, 0.0, 0.0, scale_y, box.x1 * scale_x, -box.y0 * scale_y};
    } else if (pi.rotate == 270) {
        page_to_dev = {0.0, -scale_y, -scale_x, 0.0, box.y1 * scale_x, box.x1 * scale_y};
    }

    comp::Surface surf;
    surf.init(wpx, hpx, PremulRGBA::clear());

    Budget budget;
    budget.deadline_sec = now_sec() + 80.0;

    // Helper: check if a stream is a pure single FlateDecode stream with no DecodeParms (eligible for zero-RAM streaming inflate!)
    auto is_pure_flate_stream = [&](const pdf::PdfObj& st_obj) -> bool {
        if (!st_obj.is_stream()) return false;
        pdf::PdfObj flt = doc.dict_get_resolved(st_obj, "Filter");
        pdf::PdfObj dp = doc.dict_get_resolved(st_obj, "DecodeParms");
        if (dp.is_dict() && !dp.dict->empty()) return false;
        if (dp.is_array() && !dp.arr->empty() && doc.resolve((*dp.arr)[0]).is_dict()) return false;
        if (flt.is_name()) return (flt.sval == "FlateDecode" || flt.sval == "Fl");
        if (flt.is_array() && flt.arr->size() == 1) {
            pdf::PdfObj f0 = doc.resolve((*flt.arr)[0]);
            return f0.is_name() && (f0.sval == "FlateDecode" || f0.sval == "Fl");
        }
        return false;
    };

    Interpreter interp(doc, surf, page_to_dev, budget);

    // Execute page content stream(s): stream large FlateDecode streams directly in 512 KB chunks (< 1 MB RAM!),
    // while preserving array concatenation & empty-stream deduplication (flujo_repetido).
    constexpr size_t MAX_CONTENT_BYTES = 160ULL * 1024 * 1024;
    if (const pdf::PdfObj* c_obj = pi.page_obj.dict_get("Contents")) {
        pdf::PdfObj rc = doc.resolve(*c_obj);
        if (rc.is_stream()) {
            if (is_pure_flate_stream(rc) && rc.stream->raw_length >= 512 * 1024) {
                std::vector<uint8_t> tmp_dec;
                auto raw = doc.raw_stream_view(*rc.stream, tmp_dec);
                interp.run_stream_inflate(raw, pi.resources, 0);
            } else {
                auto dec = doc.decode_stream(*rc.stream, false, MAX_CONTENT_BYTES);
                if (dec.ok && !dec.data.empty()) interp.run_stream(dec.data, pi.resources, 0);
            }
        } else if (rc.is_array()) {
            std::vector<uint8_t> content;
            std::unordered_map<int, bool> empty_stream_cache;
            for (const auto& el : *rc.arr) {
                int sid = el.is_ref() ? el.refval.num : 0;
                if (sid > 0 && empty_stream_cache.contains(sid) && empty_stream_cache[sid]) continue;
                pdf::PdfObj st = doc.resolve(el);
                if (st.is_stream()) {
                    if (is_pure_flate_stream(st) && st.stream->raw_length >= 4 * 1024 * 1024) {
                        // Flush any accumulated small prefix, then stream huge chunk directly!
                        if (!content.empty()) {
                            interp.run_stream(content, pi.resources, 0);
                            content.clear();
                        }
                        std::vector<uint8_t> tmp_dec;
                        auto raw = doc.raw_stream_view(*st.stream, tmp_dec);
                        interp.run_stream_inflate(raw, pi.resources, 0);
                        continue;
                    }
                    size_t rem = content.size() < MAX_CONTENT_BYTES ? (MAX_CONTENT_BYTES - content.size()) : 0;
                    if (rem == 0) break;
                    auto dec = doc.decode_stream(*st.stream, false, rem);
                    if (dec.ok) {
                        bool only_ws = true;
                        for (uint8_t b : dec.data) { if (b > ' ') { only_ws = false; break; } }
                        if (sid > 0) empty_stream_cache[sid] = only_ws;
                        if (!only_ws) {
                            if (!content.empty()) content.push_back('\n');
                            content.insert(content.end(), dec.data.begin(), dec.data.end());
                        }
                    }
                }
            }
            if (!content.empty()) interp.run_stream(content, pi.resources, 0);
        }
    }
    interp.flush_clip_chain();
    interp.flush_micro_dash();
    interp.render_annotations(pi.page_obj);

    res.width = wpx;
    res.height = hpx;
    res.w_pt = w_pt;
    res.h_pt = h_pt;
    res.rgb.resize(static_cast<size_t>(wpx) * hpx * 3);
    simd::resolve_over_white_rgb8(surf.pixels.data(), res.rgb.data(), wpx * hpx);
    res.ok = true;
    return res;
}

} // namespace orwink::render
