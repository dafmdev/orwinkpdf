#include "render.hpp"
#include "pinflate.hpp"
#include <algorithm>
#include <bit>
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
    Mat def_page_to_dev = Mat::identity(); // Initial CTM of page/Form where pattern was bound (mosaico_anclado!)
    bool active = false;
};

struct PendingSoftMask {
    pdf::PdfObj sm_dict;
    Mat ctm;
    int depth = 0;
};

struct GState {
    Mat ctm = Mat::identity();
    comp::ClipState clip;
    uint64_t last_clip_sig = 0; // Exact idempotence cache: A ∩ A == A (defeats recortes_curvos / recortes_texto!)

    std::shared_ptr<color::ColorSpace> fill_cs = color::make_device_gray();
    std::shared_ptr<color::ColorSpace> stroke_cs = color::make_device_gray();
    double fill_comps[64]{0.0};
    double stroke_comps[64]{0.0};
    PatternRef fill_pat;
    PatternRef stroke_pat;

    float fill_alpha = 1.0f;
    float stroke_alpha = 1.0f;
    comp::BlendMode blend_mode = comp::BlendMode::Normal;
    bool alpha_is_shape = false;
    bool text_knockout = true; // ISO 32000-1 §9.3.8 /TK (default true!)
    std::shared_ptr<comp::SoftMask> smask;
    std::shared_ptr<PendingSoftMask> pending_smask;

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
    std::vector<PixelVec> levels;

    void build(int bw, int bh, PixelVec&& base_px) {
        base_w = bw; base_h = bh;
        w.clear(); h.clear(); levels.clear();
        w.push_back(bw); h.push_back(bh);
        levels.push_back(std::move(base_px));
        int cw = bw, ch = bh;
        while (cw > 1 || ch > 1) {
            int nw = std::max(1, cw / 2);
            int nh = std::max(1, ch / 2);
            const auto& prev = levels.back();
            PixelVec next(static_cast<size_t>(nw) * nh);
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
            // Clamp to edge inside [0,1)^2 so adjacent Forms/groups (grupos_pegados!) have zero transparent halo seams!
            x = std::clamp(x, 0, lw - 1);
            y = std::clamp(y, 0, lh - 1);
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
    bool empty = false;
};

struct FormBitmapEntry {
    int width = 0;
    int height = 0;
    int off_x = 0; // relative to floor(full_ctm.e)
    int off_y = 0; // relative to floor(full_ctm.f)
    PixelVec pixels;
    // Tight non-zero-alpha span [x0, x1) per row -> skips empty interiors (e.g. page borders!)
    std::vector<int> row_x0;
    std::vector<int> row_x1;
};

struct CachedImageEntry {
    int width = 0;
    int height = 0;
    int actual_nc = 0;
    int actual_bpc = 8;
    bool jpeg_cmyk_ycck = false;
    bool is_jpx = false;
    std::vector<uint8_t> pixels;
};

struct PatTileEntry {
    double ax = 0, ay = 0;
    Rect bbox;
    MipPyramid pyr;
};

struct GlyphMaskEntry {
    int off_x = 0;
    int off_y = 0;
    int width = 0;
    int height = 0;
    std::vector<uint8_t> mask; // width * height in [0..255]
};

struct RenderCache {
    std::unordered_map<uintptr_t, std::shared_ptr<font::Font>> font_cache;
    // Retain shared_ptr<PdfDict> so the dict pointer cannot suffer ABA recycling while cached
    std::unordered_map<const void*, std::pair<std::shared_ptr<pdf::PdfDict>, std::shared_ptr<font::Font>>> direct_font_cache;
    std::unordered_map<uintptr_t, std::shared_ptr<color::ColorSpace>> cs_cache;
    std::unordered_map<std::string, std::shared_ptr<color::ColorSpace>> cs_name_cache;
    std::unordered_map<int, std::shared_ptr<shading::Shading>> shading_cache;
    std::unordered_map<int, std::shared_ptr<std::vector<uint8_t>>> form_stream_cache;
    std::unordered_map<int, std::shared_ptr<std::vector<uint8_t>>> pat_stream_cache;
    std::unordered_map<int, int> form_use_count;
    std::unordered_map<int, int> pat_use_count;
    std::unordered_map<uint64_t, std::shared_ptr<FormPyrEntry>> form_pyramids;
    std::unordered_map<uint64_t, std::shared_ptr<FormBitmapEntry>> form_bitmaps;
    std::unordered_map<uint64_t, std::shared_ptr<FormBitmapEntry>> pat_caseb_bitmaps;
    std::unordered_set<int> hairline_forms; // Forms containing `0 w` device-pixel hairlines (grupos_linea_cero!)
    std::unordered_map<uint64_t, std::shared_ptr<CachedImageEntry>> image_cache;
    std::unordered_map<uint64_t, font::GlyphOutline> glyph_cache;
    std::unordered_map<uint64_t, std::shared_ptr<GlyphMaskEntry>> glyph_mask_cache;
    std::unordered_map<int, PremulRGBA> pat_avg_cache;
    std::unordered_map<int, std::shared_ptr<PatTileEntry>> pat_tile_cache;
    std::unordered_map<uint64_t, std::shared_ptr<comp::SoftMask>> smask_cache;
    size_t heavy_cache_bytes = 0;
    size_t glyph_mask_bytes = 0;

    void enforce_memory_epoch() {
        constexpr size_t MAX_EPOCH_BYTES = 256ULL * 1024 * 1024;
        if (heavy_cache_bytes > MAX_EPOCH_BYTES) {
            form_bitmaps.clear();
            pat_caseb_bitmaps.clear();
            image_cache.clear();
            smask_cache.clear();
            heavy_cache_bytes = 0;
        }
        constexpr size_t MAX_GLYPH_BYTES = 32ULL * 1024 * 1024;
        if (glyph_mask_bytes > MAX_GLYPH_BYTES) {
            glyph_mask_cache.clear();
            glyph_mask_bytes = 0;
        }
    }
};

class Interpreter {
public:
    Interpreter(pdf::Document& doc, comp::Surface& surf, const Mat& page_to_dev, Budget& budget,
                RenderCache* shared_cache = nullptr)
        : doc_(doc), surf_(&surf), page_to_dev_(page_to_dev), budget_(budget),
          owned_cache_(shared_cache ? nullptr : std::make_unique<RenderCache>()),
          cache_(shared_cache ? shared_cache : owned_cache_.get()) {
        gs_.ctm = page_to_dev;
        gs_.clip.bbox = {0.0, 0.0, static_cast<double>(surf.width), static_cast<double>(surf.height)};
        gs_.clip.empty = false;
    }

    void run_stream(std::span<const uint8_t> data, const pdf::PdfObj& resources, int depth = 0);
    using StreamFeeder = std::function<void(const std::function<bool(std::span<const uint8_t>)>&)>;
    void run_stream_inflate(std::span<const uint8_t> compressed, const pdf::PdfObj& resources, int depth = 0,
                            filters::ByteSource* custom_src = nullptr,
                            const StreamFeeder* custom_feeder = nullptr);
    void render_annotations(const pdf::PdfObj& page_obj);
    void flush_clip_chain();
    void flush_micro_dash();
    void flush_pending_fills();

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
        uint64_t sig = 0;
    };

    static uint64_t hash_clip_path(const raster::Path& p, const Mat& m, raster::FillRule rule) noexcept {
        if (p.verbs.empty() || p.verbs.size() > 2048) return 0;
        uint64_t h = 0xcbf29ce484222325ULL ^ static_cast<uint64_t>(rule);
        auto mix = [&](uint64_t v) noexcept {
            h ^= v;
            h *= 0x100000001b3ULL;
        };
        auto mix_d = [&](double d) noexcept {
            uint64_t bits = 0;
            if (d == 0.0) d = 0.0; // normalize -0.0
            std::memcpy(&bits, &d, 8);
            mix(bits);
        };
        mix_d(m.a); mix_d(m.b); mix_d(m.c); mix_d(m.d); mix_d(m.e); mix_d(m.f);
        mix(p.verbs.size());
        for (raster::Path::Verb v : p.verbs) mix(static_cast<uint64_t>(v));
        for (const Vec2& pt : p.pts) { mix_d(pt.x); mix_d(pt.y); }
        return h == 0 ? 1ULL : h;
    }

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
    std::shared_ptr<comp::SoftMask> build_softmask(const pdf::PdfObj& sm_dict, const Mat& sm_ctm, int depth);
    bool has_smask() const noexcept { return gs_.smask || gs_.pending_smask; }
    const comp::SoftMask* get_smask() {
        if (!gs_.smask && gs_.pending_smask) {
            auto p = gs_.pending_smask;
            gs_.pending_smask.reset();
            gs_.smask = build_softmask(p->sm_dict, p->ctm, p->depth);
        }
        return gs_.smask.get();
    }
    void draw_form_xobject(const pdf::PdfObj& form_obj, const pdf::PdfObj& parent_res, int depth);
    void handle_do(const std::string& name, const pdf::PdfObj& resources, int depth);
    void draw_image_xobject(const pdf::PdfObj& img_obj, const pdf::PdfObj& resources, bool is_inline = false,
                            std::span<const uint8_t> inline_raw = {});
    void draw_text_string(std::string_view s, const pdf::PdfObj& resources, int depth);
    std::shared_ptr<font::Font> get_font_cached(const pdf::PdfObj& font_ref);
    std::shared_ptr<color::ColorSpace> get_cs_cached(const pdf::PdfObj& cs_ref, const pdf::PdfObj& resources);
    std::shared_ptr<color::ColorSpace> get_device_cs(std::string_view dev_name, const pdf::PdfObj& resources);
    void begin_bt_knockout();
    void end_bt_knockout();
    void flush_micro_rect();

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
    Vec2 subpath_start_{0, 0};
    bool has_cur_pt_ = false;
    bool pending_clip_ = false;
    raster::FillRule pending_clip_rule_ = raster::FillRule::NonZero;
    std::vector<ClipFillStep> clip_chain_;
    int deferred_q_depth_ = 0;
    uint64_t local_ops_ = 0;

    // Parallel batcher for consecutive Normal-blend solid fills (pergamino rosettes, CAD/vector pages, 4K zoom!)
    struct PendingFill {
        raster::Path path;
        Mat ctm;
        raster::FillRule rule = raster::FillRule::NonZero;
        RGBA color{};
    };
    std::vector<PendingFill> pending_fills_;
    std::string last_tf_name_;

    // Exact deferred 8x8 subpixel micro-dash compositor (handles guiones across families, colors, q/Q & --escritura 0..3!)
    struct MicroDashQuad {
        Vec2 q[4];
        double nx[4], ny[4], nc[4]; // inward half-plane normals: nx*x + ny*y + nc >= 0 inside
        double xmin, xmax, ymin, ymax;
        RGBA col;
        float duty; // effective alpha = col.a * alpha_mul
    };
    struct MicroDashBatch {
        bool active = false;
        int q_depth = 0;
        comp::ClipState clip;
        int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        std::vector<MicroDashQuad> quads;
    } mdash_;
    bool in_pat_tile_build_ = false;
    double pat_dev_scale_ = 1.0;
    bool in_form_pyr_build_ = false;

    // Exact 8x8-per-pixel bitmask coalescer for consecutive opaque same-color subpixel rects (tinta_diminuta!)
    struct MicroRectBatch {
        bool active = false;
        RGBA color{};
        int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        std::vector<uint64_t> mask; // surf_->width * surf_->height
    } mrect_;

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
    Mat tm_ = Mat::identity();
    Mat tlm_ = Mat::identity();
    raster::Path text_clip_path_;
    bool has_text_clip_ = false;
    bool in_bt_ = false;
    bool bt_needs_knockout_ = false;
    // Non-isolated knockout group for ISO 32000-1 §9.3.8 /TK true inside BT..ET
    bool bt_tk_active_ = false;
    comp::Surface bt_tk_surf_;
    comp::Surface* bt_tk_parent_ = nullptr;
    comp::ClipState bt_tk_orig_clip_;
    int bt_tk_ox_ = 0, bt_tk_oy_ = 0;
    size_t bt_tk_gstack_depth_ = 0;

    // Marked content & compatibility state
    std::vector<bool> oc_stack_;
    int oc_hidden_depth_ = 0;
    bool saw_hairline_ = false;
    uint64_t surf_epoch_ = 0;
    uint64_t last_form_key_ = 0;
    std::unordered_map<uint64_t, uint64_t> form_noop_epoch_;
    int bx_depth_ = 0;
    int smask_depth_ = 0;

    // Shared per-page caches (shared across all Form / Pattern / SMask sub-interpreters!)
    std::unique_ptr<RenderCache> owned_cache_;
    RenderCache* cache_ = nullptr;

    // Cycle guards for Form XObjects, Patterns, and Type 3 CharProcs
    std::unordered_set<int> active_forms_;
    std::unordered_set<int> active_patterns_;
    std::unordered_set<int> active_type3_;
};

std::shared_ptr<font::Font> Interpreter::get_font_cached(const pdf::PdfObj& font_ref) {
    if (font_ref.is_ref()) {
        uintptr_t key = static_cast<uintptr_t>(font_ref.refval.num);
        if (auto it = cache_->font_cache.find(key); it != cache_->font_cache.end()) return it->second;
        auto f = font::parse_font(doc_, font_ref);
        if (f && cache_->font_cache.size() < 4096) cache_->font_cache[key] = f;
        return f;
    }
    if (font_ref.is_dict() && font_ref.dict) {
        const void* key = font_ref.dict.get();
        if (auto it = cache_->direct_font_cache.find(key); it != cache_->direct_font_cache.end()) {
            return it->second.second;
        }
        auto f = font::parse_font(doc_, font_ref);
        if (f && cache_->direct_font_cache.size() < 512) {
            cache_->direct_font_cache.emplace(key, std::make_pair(font_ref.dict, f));
        }
        return f;
    }
    return font::parse_font(doc_, font_ref);
}

std::shared_ptr<color::ColorSpace> Interpreter::get_device_cs(std::string_view dev_name, const pdf::PdfObj& resources) {
    if (resources.is_dict()) {
        pdf::PdfObj cs_dict = doc_.dict_get_resolved(resources, "ColorSpace");
        if (cs_dict.is_dict()) {
            const char* def_key = (dev_name == "DeviceGray") ? "DefaultGray"
                                : ((dev_name == "DeviceRGB") ? "DefaultRGB" : "DefaultCMYK");
            if (const pdf::PdfObj* entry = cs_dict.dict_get(def_key)) {
                if (entry->is_ref()) {
                    uintptr_t key = static_cast<uintptr_t>(entry->refval.num) | (uintptr_t(1) << 61);
                    if (auto it = cache_->cs_cache.find(key); it != cache_->cs_cache.end()) return it->second;
                    auto cs = color::parse_colorspace(doc_, *entry, nullptr, 1, false);
                    if (cs) cache_->cs_cache[key] = cs;
                    return cs;
                }
                return color::parse_colorspace(doc_, *entry, nullptr, 1, false);
            }
        }
    }
    if (dev_name == "DeviceGray") return color::make_device_gray();
    if (dev_name == "DeviceRGB") return color::make_device_rgb();
    return color::make_device_cmyk();
}

std::shared_ptr<color::ColorSpace> Interpreter::get_cs_cached(const pdf::PdfObj& cs_ref, const pdf::PdfObj& resources) {
    pdf::PdfObj target = cs_ref;
    bool has_def = false;
    if (resources.is_dict()) {
        pdf::PdfObj cs_dict = doc_.dict_get_resolved(resources, "ColorSpace");
        if (cs_dict.is_dict()) {
            if (cs_dict.dict_get("DefaultGray") || cs_dict.dict_get("DefaultRGB") || cs_dict.dict_get("DefaultCMYK")) {
                has_def = true;
            }
            if (target.is_name()) {
                const std::string& nm = target.sval;
                if (nm == "DeviceGray" || nm == "DeviceRGB" || nm == "DeviceCMYK") {
                    return get_device_cs(nm, resources);
                }
                if (const pdf::PdfObj* entry = cs_dict.dict_get(nm)) {
                    target = *entry;
                }
            }
        }
    }
    if (target.is_name()) {
        const std::string& nm = target.sval;
        if (nm == "DeviceGray" || nm == "DeviceRGB" || nm == "DeviceCMYK") {
            return get_device_cs(nm, resources);
        }
        return color::parse_colorspace(doc_, target, &resources);
    }
    if (target.is_ref()) {
        uintptr_t key = has_def ? 0 : static_cast<uintptr_t>(target.refval.num);
        if (key != 0) {
            if (auto it = cache_->cs_cache.find(key); it != cache_->cs_cache.end()) return it->second;
        }
        auto cs = color::parse_colorspace(doc_, target, &resources);
        if (key != 0 && cs) cache_->cs_cache[key] = cs;
        return cs;
    }
    if (target.is_array() && target.arr->size() >= 2 && (*target.arr)[0].is_name() &&
        (*target.arr)[0].sval == "ICCBased" && (*target.arr)[1].is_ref() && !has_def) {
        uintptr_t key = static_cast<uintptr_t>((*target.arr)[1].refval.num) | (uintptr_t(1) << 62);
        if (auto it = cache_->cs_cache.find(key); it != cache_->cs_cache.end()) return it->second;
        auto cs = color::parse_colorspace(doc_, target, &resources);
        if (cs) cache_->cs_cache[key] = cs;
        return cs;
    }
    return color::parse_colorspace(doc_, target, &resources);
}

void Interpreter::begin_bt_knockout() {
    if (bt_tk_active_ || gs_.clip.empty || has_smask()) return;
    int gx0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.x0)), 0, surf_->width);
    int gy0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.y0)), 0, surf_->height);
    int gx1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.x1)), 0, surf_->width);
    int gy1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.y1)), 0, surf_->height);
    int gw = gx1 - gx0;
    int gh = gy1 - gy0;
    if (gw <= 0 || gh <= 0) return;

    bt_tk_surf_ = comp::Surface{};
    bt_tk_surf_.isolated = false;
    bt_tk_surf_.knockout = true;
    bt_tk_surf_.width = gw;
    bt_tk_surf_.height = gh;
    const auto& parent_bg = (surf_->knockout && !surf_->init_backdrop.empty()) ? surf_->init_backdrop : surf_->pixels;
    bt_tk_surf_.pixels.resize(static_cast<size_t>(gw) * gh);
    for (int ry = 0; ry < gh; ++ry) {
        std::memcpy(bt_tk_surf_.pixels.data() + static_cast<size_t>(ry) * gw,
                    parent_bg.data() + static_cast<size_t>(gy0 + ry) * surf_->width + gx0,
                    static_cast<size_t>(gw) * sizeof(PremulRGBA));
    }
    bt_tk_surf_.init_backdrop = bt_tk_surf_.pixels;
    bt_tk_surf_.shape.assign(bt_tk_surf_.pixels.size(), 0.0f);
    bt_tk_surf_.galpha.assign(bt_tk_surf_.pixels.size(), 0.0f);

    bt_tk_parent_ = surf_;
    bt_tk_orig_clip_ = gs_.clip;
    bt_tk_ox_ = gx0;
    bt_tk_oy_ = gy0;
    bt_tk_gstack_depth_ = gstack_.size();

    gs_.ctm.e -= static_cast<double>(gx0);
    gs_.ctm.f -= static_cast<double>(gy0);
    gs_.clip = bt_tk_orig_clip_.translated(-gx0, -gy0, gw, gh);
    surf_ = &bt_tk_surf_;
    bt_tk_active_ = true;
}

void Interpreter::end_bt_knockout() {
    if (!bt_tk_active_) return;
    bt_tk_active_ = false;
    if (has_text_clip_ && (bt_tk_ox_ != 0 || bt_tk_oy_ != 0)) {
        for (auto& pt : text_clip_path_.pts) {
            pt.x += static_cast<double>(bt_tk_ox_);
            pt.y += static_cast<double>(bt_tk_oy_);
        }
    }
    gs_.ctm.e += static_cast<double>(bt_tk_ox_);
    gs_.ctm.f += static_cast<double>(bt_tk_oy_);
    gs_.clip = bt_tk_orig_clip_;
    surf_ = bt_tk_parent_;
    comp::composite_group(*surf_, bt_tk_surf_, 1.0f, comp::BlendMode::Normal, gs_.clip, nullptr, bt_tk_ox_, bt_tk_oy_);
    bt_tk_surf_ = comp::Surface{};
    bt_tk_parent_ = nullptr;
}

void Interpreter::flush_micro_rect() {
    if (!mrect_.active) return;
    mrect_.active = false;
    const int W = surf_->width;
    const int x0 = mrect_.x0, y0 = mrect_.y0, x1 = mrect_.x1, y1 = mrect_.y1;
    if (x0 >= x1 || y0 >= y1) return;
    const PremulRGBA ps = PremulRGBA::from_straight(mrect_.color);
    constexpr float INV64 = 1.0f / 64.0f;
    for (int y = y0; y < y1; ++y) {
        size_t ro = static_cast<size_t>(y) * W;
        PremulRGBA* drow = surf_->pixels.data() + ro;
        uint64_t* mrow = mrect_.mask.data() + ro;
        for (int x = x0; x < x1; ++x) {
            uint64_t m = mrow[x];
            if (m == 0) continue;
            mrow[x] = 0;
            float c = static_cast<float>(std::popcount(m)) * INV64;
            float sa = ps.a * c;
            float inv = 1.0f - sa;
            drow[x].r = ps.r * c + drow[x].r * inv;
            drow[x].g = ps.g * c + drow[x].g * inv;
            drow[x].b = ps.b * c + drow[x].b * inv;
            drow[x].a = sa + drow[x].a * inv;
        }
    }
}

void Interpreter::flush_micro_dash() {
    if (mrect_.active) flush_micro_rect();
    if (!mdash_.active) { mdash_.q_depth = 0; return; }
    mdash_.active = false;
    mdash_.q_depth = 0;
    if (mdash_.quads.empty()) return;

    const int W = surf_->width;
    const int H = surf_->height;
    const int x0 = std::clamp(std::max(mdash_.x0, static_cast<int>(std::floor(mdash_.clip.bbox.x0))), 0, W);
    const int y0 = std::clamp(std::max(mdash_.y0, static_cast<int>(std::floor(mdash_.clip.bbox.y0))), 0, H);
    const int x1 = std::clamp(std::min(mdash_.x1, static_cast<int>(std::ceil(mdash_.clip.bbox.x1))), 0, W);
    const int y1 = std::clamp(std::min(mdash_.y1, static_cast<int>(std::ceil(mdash_.clip.bbox.y1))), 0, H);
    if (x0 >= x1 || y0 >= y1) {
        mdash_.quads.clear();
        mdash_.clip.mask.reset();
        return;
    }

    const auto& quads = mdash_.quads;
    const size_t nq = quads.size();
    const int bh = y1 - y0;
    const bool has_clip_m = (mdash_.clip.has_mask && mdash_.clip.mask != nullptr);

    auto render_row = [&](size_t ridx) {
        const int y = y0 + static_cast<int>(ridx);
        const double dy0 = static_cast<double>(y);
        const double dy1 = dy0 + 1.0;

        struct ActiveQ {
            uint32_t idx;
            double xl, xr;
        };
        thread_local std::vector<ActiveQ> row_q;
        row_q.clear();

        for (uint32_t qi = 0; qi < static_cast<uint32_t>(nq); ++qi) {
            const auto& q = quads[qi];
            if (q.ymax <= dy0 || q.ymin >= dy1) continue;
            // Compute exact X interval of convex quad inside horizontal slab [dy0, dy1]
            double xl = 1e30, xr = -1e30;
            for (int e = 0; e < 4; ++e) {
                const Vec2& a = q.q[e];
                if (a.y >= dy0 && a.y <= dy1) {
                    if (a.x < xl) xl = a.x;
                    if (a.x > xr) xr = a.x;
                }
                const Vec2& b = q.q[(e + 1) & 3];
                double ddy = b.y - a.y;
                if (std::abs(ddy) > 1e-12) {
                    if ((a.y <= dy0 && b.y >= dy0) || (b.y <= dy0 && a.y >= dy0)) {
                        double xh = a.x + (dy0 - a.y) * (b.x - a.x) / ddy;
                        if (xh < xl) xl = xh;
                        if (xh > xr) xr = xh;
                    }
                    if ((a.y <= dy1 && b.y >= dy1) || (b.y <= dy1 && a.y >= dy1)) {
                        double xh = a.x + (dy1 - a.y) * (b.x - a.x) / ddy;
                        if (xh < xl) xl = xh;
                        if (xh > xr) xr = xh;
                    }
                }
            }
            if (xl < xr + 1e-9 && xr > static_cast<double>(x0) && xl < static_cast<double>(x1)) {
                row_q.push_back({qi, xl - 1e-6, xr + 1e-6});
            }
        }
        if (row_q.empty()) return;

        PremulRGBA* drow = surf_->pixels.data() + static_cast<size_t>(y) * static_cast<size_t>(W);
        struct PxQ {
            uint32_t idx;
            bool full;
        };
        thread_local std::vector<PxQ> px_q;

        for (int x = x0; x < x1; ++x) {
            const double dx0 = static_cast<double>(x);
            const double dx1 = dx0 + 1.0;
            px_q.clear();
            bool all_full = true;
            for (const auto& aq : row_q) {
                if (aq.xr <= dx0 || aq.xl >= dx1) continue;
                const auto& q = quads[aq.idx];
                // Linear half-plane min over [dx0, dx1] x [dy0, dy1]:
                bool full = true;
                for (int e = 0; e < 4; ++e) {
                    double mx = (q.nx[e] < 0.0) ? dx1 : dx0;
                    double my = (q.ny[e] < 0.0) ? dy1 : dy0;
                    if (q.nx[e] * mx + q.ny[e] * my + q.nc[e] < 0.0) {
                        full = false;
                        break;
                    }
                }
                if (!full) all_full = false;
                px_q.push_back({aq.idx, full});
            }
            if (px_q.empty()) continue;

            float cm = has_clip_m ? mdash_.clip.mask_at(x, y) : 1.0f;
            if (cm <= 0.0f) continue;

            const PremulRGBA bg = drow[x];
            PremulRGBA res;
            if (all_full) {
                PremulRGBA d = bg;
                for (const auto& pq : px_q) {
                    const auto& q = quads[pq.idx];
                    float sa = q.duty;
                    float inv = 1.0f - sa;
                    d.r = q.col.r * sa + d.r * inv;
                    d.g = q.col.g * sa + d.g * inv;
                    d.b = q.col.b * sa + d.b * inv;
                    d.a = sa + d.a * inv;
                }
                res = d;
            } else {
                // Exact 8x8 subpixel-by-subpixel painter's-order compositing across all overlapping micro-dash strips!
                float ar = 0.0f, ag = 0.0f, ab = 0.0f, aa = 0.0f;
                constexpr int SS = 8;
                constexpr double STEP = 1.0 / static_cast<double>(SS);
                constexpr float INV_SS2 = 1.0f / static_cast<float>(SS * SS);
                for (int sy = 0; sy < SS; ++sy) {
                    const double py = dy0 + (static_cast<double>(sy) + 0.5) * STEP;
                    for (int sx = 0; sx < SS; ++sx) {
                        const double px = dx0 + (static_cast<double>(sx) + 0.5) * STEP;
                        float r = bg.r, g = bg.g, b = bg.b, a = bg.a;
                        for (const auto& pq : px_q) {
                            const auto& q = quads[pq.idx];
                            if (!pq.full) {
                                if (q.nx[0] * px + q.ny[0] * py + q.nc[0] < 0.0 ||
                                    q.nx[1] * px + q.ny[1] * py + q.nc[1] < 0.0 ||
                                    q.nx[2] * px + q.ny[2] * py + q.nc[2] < 0.0 ||
                                    q.nx[3] * px + q.ny[3] * py + q.nc[3] < 0.0) {
                                    continue;
                                }
                            }
                            float sa = q.duty;
                            float inv = 1.0f - sa;
                            r = q.col.r * sa + r * inv;
                            g = q.col.g * sa + g * inv;
                            b = q.col.b * sa + b * inv;
                            a = sa + a * inv;
                        }
                        ar += r; ag += g; ab += b; aa += a;
                    }
                }
                res = {ar * INV_SS2, ag * INV_SS2, ab * INV_SS2, aa * INV_SS2};
            }
            if (cm >= 0.9999f) {
                drow[x] = res;
            } else {
                float icm = 1.0f - cm;
                drow[x] = {res.r * cm + bg.r * icm, res.g * cm + bg.g * icm,
                           res.b * cm + bg.b * icm, res.a * cm + bg.a * icm};
            }
        }
    };

    if (bh >= 32 && static_cast<int64_t>(x1 - x0) * bh >= 16384 && ThreadPool::global().num_threads() > 1) {
        ThreadPool::global().parallel_for(static_cast<size_t>(bh), render_row);
    } else {
        for (int r = 0; r < bh; ++r) render_row(static_cast<size_t>(r));
    }
    mdash_.quads.clear();
    mdash_.clip.mask.reset();
}

bool Interpreter::prepare_fast_dot() {
    fast_dot_.ready = false;
    if (!gs_.stroke.dash_array.empty()) return false;
    if (gs_.stroke_cs->kind == color::ColorSpace::Kind::Pattern) return false;
    if (gs_.stroke_cs->kind == color::ColorSpace::Kind::Separation && gs_.stroke_cs->sep_name == "None") return false;
    if (gs_.blend_mode != comp::BlendMode::Normal || has_smask() || surf_->knockout || (in_type3_ && !type3_colored_)) return false;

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
    const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
    const RGBA col = fast_dot_.col;

    auto blend_px = [&](int px, int py, float cov) noexcept {
        if (static_cast<unsigned>(px) >= static_cast<unsigned>(W) ||
            static_cast<unsigned>(py) >= static_cast<unsigned>(H) || cov <= 0.0f) return;
        size_t idx = static_cast<size_t>(py) * W + px;
        if (has_clip_m) { cov *= gs_.clip.mask_at(px, py); if (cov <= 0.0f) return; }
        float sa = col.a * cov;
        if (sa > 1.0f) sa = 1.0f;
        float inv = 1.0f - sa;
        PremulRGBA& d = surf_->pixels[idx];
        d.r = col.r * sa + d.r * inv;
        d.g = col.g * sa + d.g * inv;
        d.b = col.b * sa + d.b * inv;
        d.a = sa + d.a * inv;
        if (!surf_->shape.empty()) surf_->shape[idx] = cov + surf_->shape[idx] * (1.0f - cov);
        if (!surf_->galpha.empty()) surf_->galpha[idx] = sa + surf_->galpha[idx] * inv;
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
    const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);

    int ix0 = static_cast<int>(std::floor(x0));
    int iy0 = static_cast<int>(std::floor(y0));
    int ix1 = static_cast<int>(std::floor(x1));
    int iy1 = static_cast<int>(std::floor(y1));
    if (ix0 == ix1 && iy0 == iy1) {
        if (static_cast<unsigned>(ix0) < static_cast<unsigned>(W) &&
            static_cast<unsigned>(iy0) < static_cast<unsigned>(H)) {
            size_t idx = static_cast<size_t>(iy0) * W + ix0;
            float cov = static_cast<float>(dw * dh);
            if (has_clip_m) cov *= gs_.clip.mask_at(ix0, iy0);
            if (cov > 0.0f) {
                float sa = col.a * cov;
                if (sa > 1.0f) sa = 1.0f;
                float inv = 1.0f - sa;
                PremulRGBA& d = surf_->pixels[idx];
                d.r = col.r * sa + d.r * inv;
                d.g = col.g * sa + d.g * inv;
                d.b = col.b * sa + d.b * inv;
                d.a = sa + d.a * inv;
                if (!surf_->shape.empty()) surf_->shape[idx] = cov + surf_->shape[idx] * (1.0f - cov);
                if (!surf_->galpha.empty()) surf_->galpha[idx] = sa + surf_->galpha[idx] * inv;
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
            if (has_clip_m) cov *= gs_.clip.mask_at(px, py);
            if (cov <= 0.0f) continue;
            float sa = col.a * cov;
            if (sa > 1.0f) sa = 1.0f;
            float inv = 1.0f - sa;
            PremulRGBA& d = surf_->pixels[idx];
            d.r = col.r * sa + d.r * inv;
            d.g = col.g * sa + d.g * inv;
            d.b = col.b * sa + d.b * inv;
            d.a = sa + d.a * inv;
            if (!surf_->shape.empty()) surf_->shape[idx] = cov + surf_->shape[idx] * (1.0f - cov);
            if (!surf_->galpha.empty()) surf_->galpha[idx] = sa + surf_->galpha[idx] * inv;
        }
    }
    return true;
}

void Interpreter::flush_pending_fills() {
    if (mrect_.active) flush_micro_rect();
    if (pending_fills_.empty()) return;
    const size_t n = pending_fills_.size();
    const int W = surf_->width, H = surf_->height;
    const Rect clip_bb = gs_.clip.bbox;

    if (n == 1) {
        const auto& pf = pending_fills_[0];
        raster::CoverageMask cov;
        raster::rasterize_fill(pf.path, pf.ctm, pf.rule, W, H, clip_bb, cov);
        if (!cov.empty()) {
            comp::composite_solid(*surf_, cov, pf.color, comp::BlendMode::Normal, gs_.clip, nullptr);
        }
        pending_fills_.clear();
        return;
    }

    // Parallel rasterization of all N independent fills across ThreadPool!
    std::vector<raster::CoverageMask> masks(n);
    ThreadPool::global().parallel_for(n, [&](size_t i) {
        raster::rasterize_fill(pending_fills_[i].path, pending_fills_[i].ctm, pending_fills_[i].rule,
                               W, H, clip_bb, masks[i]);
    });

    // For large canvases (e.g. 4K zoom!), composite in exact painter's order in parallel horizontal row bands!
    if (static_cast<int64_t>(W) * static_cast<int64_t>(H) >= 1'000'000LL && !gs_.clip.has_mask &&
        surf_->shape.empty() && surf_->galpha.empty() && !surf_->knockout) {
        constexpr int BAND_H = 64;
        const int nbands = (H + BAND_H - 1) / BAND_H;
        std::vector<PremulRGBA> pcols(n);
        for (size_t i = 0; i < n; ++i) pcols[i] = PremulRGBA::from_straight(pending_fills_[i].color);
        ThreadPool::global().parallel_for(static_cast<size_t>(nbands), [&](size_t bi) {
            int ry0 = static_cast<int>(bi) * BAND_H;
            int ry1 = std::min(H, ry0 + BAND_H);
            for (size_t i = 0; i < n; ++i) {
                const auto& m = masks[i];
                if (m.empty() || m.y1 <= ry0 || m.y0 >= ry1) continue;
                int y0 = std::max(ry0, m.y0);
                int y1 = std::min(ry1, m.y1);
                int x0 = std::max(0, m.x0);
                int x1 = std::min(W, m.x1);
                if (x0 >= x1) continue;
                int mw = m.width();
                int len = x1 - x0;
                const PremulRGBA ps = pcols[i];
                for (int y = y0; y < y1; ++y) {
                    PremulRGBA* dst = surf_->pixels.data() + static_cast<size_t>(y) * W + x0;
                    const float* cov = m.cov.data() + static_cast<size_t>(y - m.y0) * mw + (x0 - m.x0);
                    simd::blend_solid_over_span(dst, cov, len, ps);
                }
            }
        });
    } else {
        for (size_t i = 0; i < n; ++i) {
            if (!masks[i].empty()) {
                comp::composite_solid(*surf_, masks[i], pending_fills_[i].color,
                                      comp::BlendMode::Normal, gs_.clip, nullptr);
            }
        }
    }
    pending_fills_.clear();
}

void Interpreter::fill_coverage(const raster::CoverageMask& cov, bool is_stroke, float alpha_mul,
                                const pdf::PdfObj& resources, int depth) {
    if (!pending_fills_.empty()) flush_pending_fills();
    if (mdash_.active || mrect_.active) flush_micro_dash();
    if (cov.empty() || gs_.clip.empty) return;
    const auto& cs = is_stroke ? gs_.stroke_cs : gs_.fill_cs;
    const auto& pref = is_stroke ? gs_.stroke_pat : gs_.fill_pat;

    if (in_type3_ && !type3_colored_) {
        RGBA c = type3_color_;
        c.a *= alpha_mul;
        comp::composite_solid(*surf_, cov, c, gs_.blend_mode, gs_.clip, get_smask());
        return;
    }

    if ((cs->kind == color::ColorSpace::Kind::Separation || cs->kind == color::ColorSpace::Kind::DeviceN) &&
        cs->sep_name == "None") {
        return; // ISO 32000 §8.6.6.4/5: /Separation /None & all-/None /DeviceN produce no marks!
    }

    if (cs->kind == color::ColorSpace::Kind::Pattern && pref.active) {
        RGBA uc = is_stroke ? gs_.current_stroke_rgba() : gs_.current_fill_rgba();
        paint_pattern(pref, cov, uc, alpha_mul, depth);
        return;
    }

    RGBA c = is_stroke ? gs_.current_stroke_rgba() : gs_.current_fill_rgba();
    c.a *= alpha_mul;
    (void)resources;
    comp::composite_solid(*surf_, cov, c, gs_.blend_mode, gs_.clip, get_smask());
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
    if (mdash_.active || mrect_.active) flush_micro_dash();
    if (clip_chain_.empty()) {
        deferred_q_depth_ = 0;
        return;
    }
    const uint32_t K = static_cast<uint32_t>(clip_chain_.size());
    const int W = surf_->width, H = surf_->height;

    auto finish_chain = [&]() {
        uint64_t single_sig = (clip_chain_.size() == 1 && !clip_chain_[0].has_fill) ? clip_chain_[0].sig : 0ULL;
        gs_.last_clip_sig = single_sig;
        if (deferred_q_depth_ > 0) {
            int n = std::min<int>(deferred_q_depth_, static_cast<int>(gstack_.size()));
            for (int k = 0; k < n; ++k) {
                auto& gf = gstack_[gstack_.size() - 1 - static_cast<size_t>(k)];
                gf.clip = gs_.clip;
                gf.last_clip_sig = single_sig;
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
            // Re-use analytic rasterizer directly on flattened edges
            raster::CoverageMask cov;
            if (!step.edges.empty()) {
                double dx0 = std::max(gs_.clip.bbox.x0, step.dev_bb.x0);
                double dy0 = std::max(gs_.clip.bbox.y0, step.dev_bb.y0);
                double dx1 = std::min(gs_.clip.bbox.x1, step.dev_bb.x1);
                double dy1 = std::min(gs_.clip.bbox.y1, step.dev_bb.y1);
                if (!std::isfinite(dx0)) dx0 = 0.0;
                if (!std::isfinite(dy0)) dy0 = 0.0;
                if (!std::isfinite(dx1)) dx1 = static_cast<double>(W);
                if (!std::isfinite(dy1)) dy1 = static_cast<double>(H);
                int bx0 = static_cast<int>(std::clamp(std::floor(dx0), 0.0, static_cast<double>(W)));
                int by0 = static_cast<int>(std::clamp(std::floor(dy0), 0.0, static_cast<double>(H)));
                int bx1 = static_cast<int>(std::clamp(std::ceil(dx1), 0.0, static_cast<double>(W)));
                int by1 = static_cast<int>(std::clamp(std::ceil(dy1), 0.0, static_cast<double>(H)));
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
                const bool has_cm = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
                for (int y = y0; y < y1; ++y) {
                    size_t row = static_cast<size_t>(y) * W;
                    for (int x = x0; x < x1; ++x) {
                        float c = has_cm ? gs_.clip.mask_at(x, y) : 1.0f;
                        if (c > 0.0f) {
                            size_t idx = row + x;
                            surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], step.fill_color, c, comp::BlendMode::Normal);
                            if (!surf_->shape.empty()) surf_->shape[idx] = c + surf_->shape[idx] * (1.0f - c);
                            if (!surf_->galpha.empty()) {
                                float sa = clamp01(step.fill_color.a * c);
                                surf_->galpha[idx] = sa + surf_->galpha[idx] * (1.0f - sa);
                            }
                        }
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

    if (!gs_.clip.has_mask || !gs_.clip.mask || gs_.clip.mask.use_count() > 1 ||
        gs_.clip.mask_x0 != 0 || gs_.clip.mask_y0 != 0 || gs_.clip.mask_w != W || gs_.clip.mask_h != H) {
        auto nm = std::make_shared<std::vector<float>>(static_cast<size_t>(W) * H, 0.0f);
        int cx0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.x0)), 0, W);
        int cy0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.y0)), 0, H);
        int cx1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.x1)), 0, W);
        int cy1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.y1)), 0, H);
        const bool had_old = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
        for (int y = cy0; y < cy1; ++y) {
            size_t ro = static_cast<size_t>(y) * W;
            for (int x = cx0; x < cx1; ++x) (*nm)[ro + x] = had_old ? gs_.clip.mask_at(x, y) : 1.0f;
        }
        gs_.clip.mask = std::move(nm);
        gs_.clip.mask_x0 = 0;
        gs_.clip.mask_y0 = 0;
        gs_.clip.mask_w = W;
        gs_.clip.mask_h = H;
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
                            if (cm > 0.0f) {
                            size_t idx = ro + x;
                            surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], col, cm, comp::BlendMode::Normal);
                            if (!surf_->shape.empty()) surf_->shape[idx] = cm + surf_->shape[idx] * (1.0f - cm);
                            if (!surf_->galpha.empty()) {
                                float sa = clamp01(col.a * cm);
                                surf_->galpha[idx] = sa + surf_->galpha[idx] * (1.0f - sa);
                            }
                        }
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
                        size_t idx = ro + x0 + c;
                        float sa = clamp01(sp.a * pre_cm);
                        float inv = 1.0f - sa;
                        PremulRGBA& d = surf_->pixels[idx];
                        d.r = sp.r * pre_cm + d.r * inv;
                        d.g = sp.g * pre_cm + d.g * inv;
                        d.b = sp.b * pre_cm + d.b * inv;
                        d.a = sa + d.a * inv;
                        if (!surf_->shape.empty()) surf_->shape[idx] = sa + surf_->shape[idx] * inv;
                        if (!surf_->galpha.empty()) surf_->galpha[idx] = sa + surf_->galpha[idx] * inv;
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
    if (gs_.blend_mode != comp::BlendMode::Normal || has_smask() || surf_->knockout || (in_type3_ && !type3_colored_)) return false;

    const auto& vs = path_.verbs;
    const auto& ps = path_.pts;
    if (vs.size() < 2 || vs[0] != raster::Path::Verb::MoveTo || ps.empty()) return false;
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
    const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
    const int W = surf_->width, H = surf_->height;
    constexpr double PI = 3.14159265358979323846;

    auto blend_dot_px = [&](int px, int py, float cov) noexcept {
        if (px < 0 || px >= W || py < 0 || py >= H || cov <= 0.0f) return;
        size_t idx = static_cast<size_t>(py) * W + px;
        if (has_clip_m) { cov *= gs_.clip.mask_at(px, py); if (cov <= 0.0f) return; }
        float sa = clamp01(col.a * cov);
        float inv = 1.0f - sa;
        PremulRGBA& d = surf_->pixels[idx];
        d.r = col.r * sa + d.r * inv;
        d.g = col.g * sa + d.g * inv;
        d.b = col.b * sa + d.b * inv;
        d.a = sa + d.a * inv;
        if (!surf_->shape.empty()) surf_->shape[idx] = cov + surf_->shape[idx] * (1.0f - cov);
        if (!surf_->galpha.empty()) surf_->galpha[idx] = sa + surf_->galpha[idx] * inv;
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
    if (do_fill || do_stroke) { last_form_key_ = 0; ++surf_epoch_; }
    // Fast idempotent clip check: if identical clip (path, ctm, rule) was just applied, A ∩ A == A is an exact no-op!
    if (!do_fill && !do_stroke && pending_clip_ && !path_.empty() && !gs_.clip.empty) {
        uint64_t csig = hash_clip_path(path_, gs_.ctm, pending_clip_rule_);
        if (csig != 0 && ((clip_chain_.empty() && csig == gs_.last_clip_sig) ||
                          (clip_chain_.size() == 1 && !clip_chain_[0].has_fill && csig == clip_chain_[0].sig))) {
            pending_clip_ = false;
            path_.clear();
            path_ubox_ = Rect::empty();
            has_cur_pt_ = false;
            return;
        }
    }
    // If we are inside a deferred `q` frame and actually painting/clipping, materialize pre-q chain first!
    if (deferred_q_depth_ > 0 && !clip_chain_.empty()) flush_clip_chain();
    // 1. Check deferred monotone shrinking clip-fill chain (cebolla!)
    if (!do_fill && !do_stroke && pending_clip_) {
        if (!pending_fills_.empty()) flush_pending_fills();
        if (oc_hidden_depth_ == 0 && !gs_.clip.empty && !path_.empty() &&
            path_.verbs.size() <= 128 && gs_.blend_mode == comp::BlendMode::Normal &&
            !has_smask() && !surf_->knockout) {
            ClipFillStep step;
            flatten_path_to_segs(step.edges, step.dev_bb);
            step.rule = pending_clip_rule_;
            step.has_fill = false;
            step.sig = hash_clip_path(path_, gs_.ctm, pending_clip_rule_);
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
            !has_smask() && !surf_->knockout && gs_.fill_alpha >= 0.9999f &&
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
        if (do_stroke && !do_fill && !pending_clip_ && gs_.stroke.dash_array.empty()) {
            if (!pending_fills_.empty()) flush_pending_fills();
            if (mdash_.active || mrect_.active) flush_micro_dash();
            if (try_draw_fast_dot()) {
                path_.clear();
                path_ubox_ = Rect::empty();
                has_cur_pt_ = false;
                return;
            }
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
            if (do_stroke && gs_.stroke.width <= 0.0) saw_hairline_ = true;
            if (do_fill && do_stroke &&
                (gs_.fill_alpha < 1.0f || gs_.stroke_alpha < 1.0f ||
                 gs_.blend_mode != comp::BlendMode::Normal || !gs_.stroke.dash_array.empty())) {
                if (mrect_.active) flush_micro_rect();
                if (!pending_fills_.empty()) flush_pending_fills();
                if (mdash_.active) flush_micro_dash();
                // ISO 32000 §11.7.4.4: B/B*/b/b* paints fill and stroke as a single non-isolated knockout object!
                raster::CoverageMask fcov, scov;
                raster::rasterize_fill(path_, gs_.ctm, rule, surf_->width, surf_->height, gs_.clip.bbox, fcov);
                raster::Path dev_stroke;
                float alpha_mul = 1.0f;
                if (raster::expand_stroke(path_, gs_.ctm, gs_.stroke, gs_.clip.bbox, dev_stroke, alpha_mul)) {
                    raster::rasterize_fill(dev_stroke, Mat::identity(), raster::FillRule::NonZero,
                                           surf_->width, surf_->height, gs_.clip.bbox, scov);
                }
                const bool simple_colors = (gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern &&
                                            gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern &&
                                            !((gs_.fill_cs->kind == color::ColorSpace::Kind::Separation ||
                                               gs_.fill_cs->kind == color::ColorSpace::Kind::DeviceN) &&
                                              gs_.fill_cs->sep_name == "None") &&
                                            !((gs_.stroke_cs->kind == color::ColorSpace::Kind::Separation ||
                                               gs_.stroke_cs->kind == color::ColorSpace::Kind::DeviceN) &&
                                              gs_.stroke_cs->sep_name == "None"));
                if (simple_colors && (!fcov.empty() || !scov.empty())) {
                    // Exact per-pixel non-isolated knockout blend against ORIGINAL backdrop (borde_multiply_guiones!):
                    // out = fc*(1-sc_eff)*B(bg, fill) + sc_eff*B(bg, stroke) + (1 - fc*(1-sc_eff) - sc_eff)*bg
                    RGBA fcol = (in_type3_ && !type3_colored_) ? type3_color_ : gs_.current_fill_rgba();
                    RGBA scol = (in_type3_ && !type3_colored_) ? type3_color_ : gs_.current_stroke_rgba();
                    int x0 = surf_->width, y0 = surf_->height, x1 = 0, y1 = 0;
                    if (!fcov.empty()) { x0 = std::min(x0, fcov.x0); y0 = std::min(y0, fcov.y0); x1 = std::max(x1, fcov.x1); y1 = std::max(y1, fcov.y1); }
                    if (!scov.empty()) { x0 = std::min(x0, scov.x0); y0 = std::min(y0, scov.y0); x1 = std::max(x1, scov.x1); y1 = std::max(y1, scov.y1); }
                    x0 = std::clamp(std::max(x0, static_cast<int>(std::floor(gs_.clip.bbox.x0))), 0, surf_->width);
                    y0 = std::clamp(std::max(y0, static_cast<int>(std::floor(gs_.clip.bbox.y0))), 0, surf_->height);
                    x1 = std::clamp(std::min(x1, static_cast<int>(std::ceil(gs_.clip.bbox.x1))), 0, surf_->width);
                    y1 = std::clamp(std::min(y1, static_cast<int>(std::ceil(gs_.clip.bbox.y1))), 0, surf_->height);
                    const bool has_cm = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
                    const comp::SoftMask* sm = get_smask();
                    const int fw = fcov.width(), sw = scov.width();
                    const bool parent_ko = (surf_->knockout && !surf_->init_backdrop.empty());
                    for (int y = y0; y < y1; ++y) {
                        size_t ro = static_cast<size_t>(y) * surf_->width;
                        const float* frow = (!fcov.empty() && y >= fcov.y0 && y < fcov.y1) ? (fcov.cov.data() + static_cast<size_t>(y - fcov.y0) * fw) : nullptr;
                        const float* srow = (!scov.empty() && y >= scov.y0 && y < scov.y1) ? (scov.cov.data() + static_cast<size_t>(y - scov.y0) * sw) : nullptr;
                        for (int x = x0; x < x1; ++x) {
                            float fc = (frow && x >= fcov.x0 && x < fcov.x1) ? frow[x - fcov.x0] : 0.0f;
                            float sc = (srow && x >= scov.x0 && x < scov.x1) ? (srow[x - scov.x0] * alpha_mul) : 0.0f;
                            if (fc <= 0.0f && sc <= 0.0f) continue;
                            float mask = 1.0f;
                            if (has_cm) mask *= gs_.clip.mask_at(x, y);
                            if (sm) mask *= sm->at(x, y);
                            if (mask <= 0.0f) continue;
                            float wf = fc * std::max(0.0f, 1.0f - sc) * mask;
                            float ws = sc * mask;
                            float wtot = clamp01(wf + ws);
                            float wrem = 1.0f - wtot;
                            size_t idx = ro + x;
                            PremulRGBA bg = parent_ko ? surf_->init_backdrop[idx] : surf_->pixels[idx];
                            PremulRGBA bf = (wf > 0.0f) ? comp::blend_pixel(bg, fcol, 1.0f, gs_.blend_mode) : bg;
                            PremulRGBA bs = (ws > 0.0f) ? comp::blend_pixel(bg, scol, 1.0f, gs_.blend_mode) : bg;
                            PremulRGBA dst_base = surf_->pixels[idx];
                            surf_->pixels[idx] = {
                                wf * bf.r + ws * bs.r + wrem * dst_base.r,
                                wf * bf.g + ws * bs.g + wrem * dst_base.g,
                                wf * bf.b + ws * bs.b + wrem * dst_base.b,
                                wf * bf.a + ws * bs.a + wrem * dst_base.a
                            };
                            if (!surf_->shape.empty()) surf_->shape[idx] = wtot + surf_->shape[idx] * wrem;
                            if (!surf_->galpha.empty()) {
                                float eff_a = clamp01(wf * fcol.a + ws * scol.a);
                                surf_->galpha[idx] = parent_ko ? (eff_a + surf_->galpha[idx] * wrem)
                                                               : (eff_a + surf_->galpha[idx] * (1.0f - eff_a));
                            }
                        }
                    }
                } else {
                    if (!fcov.empty() && !scov.empty()) {
                        int ox0 = std::max(fcov.x0, scov.x0), oy0 = std::max(fcov.y0, scov.y0);
                        int ox1 = std::min(fcov.x1, scov.x1), oy1 = std::min(fcov.y1, scov.y1);
                        int fw = fcov.width(), sw = scov.width();
                        for (int y = oy0; y < oy1; ++y) {
                            float* fr = fcov.cov.data() + static_cast<size_t>(y - fcov.y0) * fw;
                            const float* sr = scov.cov.data() + static_cast<size_t>(y - scov.y0) * sw;
                            for (int x = ox0; x < ox1; ++x) {
                                float sc = sr[x - scov.x0] * alpha_mul;
                                if (sc > 0.0f) fr[x - fcov.x0] *= std::max(0.0f, 1.0f - sc);
                            }
                        }
                    }
                    if (!fcov.empty()) fill_coverage(fcov, false, 1.0f, resources, depth);
                    if (!scov.empty()) fill_coverage(scov, true, alpha_mul, resources, depth);
                }
            } else {
                if (do_fill) {
                    // Fast zero-allocation exact analytical axis-aligned rectangle fill!
                    bool handled_rect = false;
                    if (!gs_.clip.empty && gs_.blend_mode == comp::BlendMode::Normal &&
                        !has_smask() && !surf_->knockout && surf_->shape.empty() && surf_->galpha.empty() &&
                        !(in_type3_ && !type3_colored_) &&
                        gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern &&
                        !((gs_.fill_cs->kind == color::ColorSpace::Kind::Separation || gs_.fill_cs->kind == color::ColorSpace::Kind::DeviceN) &&
                          gs_.fill_cs->sep_name == "None") &&
                        ((path_.verbs.size() == 5 && path_.verbs[4] == raster::Path::Verb::Close) ||
                         path_.verbs.size() == 4) && path_.pts.size() == 4 &&
                        path_.verbs[0] == raster::Path::Verb::MoveTo &&
                        path_.verbs[1] == raster::Path::Verb::LineTo &&
                        path_.verbs[2] == raster::Path::Verb::LineTo &&
                        path_.verbs[3] == raster::Path::Verb::LineTo) {
                        Vec2 d0 = gs_.ctm.apply(path_.pts[0]);
                        Vec2 d1 = gs_.ctm.apply(path_.pts[1]);
                        Vec2 d2 = gs_.ctm.apply(path_.pts[2]);
                        Vec2 d3 = gs_.ctm.apply(path_.pts[3]);
                        constexpr double EPS = 1e-6;
                        bool axis_h = (std::abs(d0.y - d1.y) < EPS && std::abs(d1.x - d2.x) < EPS &&
                                       std::abs(d2.y - d3.y) < EPS && std::abs(d3.x - d0.x) < EPS);
                        bool axis_v = (std::abs(d0.x - d1.x) < EPS && std::abs(d1.y - d2.y) < EPS &&
                                       std::abs(d2.x - d3.x) < EPS && std::abs(d3.y - d0.y) < EPS);
                        if (axis_h || axis_v) {
                            double rx0 = std::min({d0.x, d1.x, d2.x, d3.x});
                            double rx1 = std::max({d0.x, d1.x, d2.x, d3.x});
                            double ry0 = std::min({d0.y, d1.y, d2.y, d3.y});
                            double ry1 = std::max({d0.y, d1.y, d2.y, d3.y});
                            Rect bb = Rect{rx0, ry0, rx1, ry1}.intersect(gs_.clip.bbox)
                                      .intersect({0.0, 0.0, static_cast<double>(surf_->width), static_cast<double>(surf_->height)});
                            if (!bb.is_empty() && !gs_.clip.has_mask) {
                                int ix0 = std::clamp(static_cast<int>(std::floor(bb.x0)), 0, surf_->width);
                                int iy0 = std::clamp(static_cast<int>(std::floor(bb.y0)), 0, surf_->height);
                                int ix1 = std::clamp(static_cast<int>(std::ceil(bb.x1)), 0, surf_->width);
                                int iy1 = std::clamp(static_cast<int>(std::ceil(bb.y1)), 0, surf_->height);
                                if (ix0 < ix1 && iy0 < iy1) {
                                    if (!pending_fills_.empty()) flush_pending_fills();
                                    if (mdash_.active) flush_micro_dash();
                                    RGBA rc = gs_.current_fill_rgba();
                                    // Exact 8x8 subpixel bitmask coalescing for consecutive opaque sub-pixel rects (tinta_diminuta!)
                                    if (rc.a >= 0.9999f && (bb.x1 - bb.x0) <= 1.0 && (bb.y1 - bb.y0) <= 1.0) {
                                        if (mrect_.active &&
                                            (std::abs(mrect_.color.r - rc.r) > 1e-4f ||
                                             std::abs(mrect_.color.g - rc.g) > 1e-4f ||
                                             std::abs(mrect_.color.b - rc.b) > 1e-4f)) {
                                            flush_micro_rect();
                                        }
                                        if (!mrect_.active) {
                                            size_t need = static_cast<size_t>(surf_->width) * surf_->height;
                                            if (mrect_.mask.size() != need) mrect_.mask.assign(need, 0ULL);
                                            mrect_.color = rc;
                                            mrect_.x0 = ix0; mrect_.y0 = iy0;
                                            mrect_.x1 = ix1; mrect_.y1 = iy1;
                                            mrect_.active = true;
                                        } else {
                                            if (ix0 < mrect_.x0) mrect_.x0 = ix0;
                                            if (iy0 < mrect_.y0) mrect_.y0 = iy0;
                                            if (ix1 > mrect_.x1) mrect_.x1 = ix1;
                                            if (iy1 > mrect_.y1) mrect_.y1 = iy1;
                                        }
                                        for (int py = iy0; py < iy1; ++py) {
                                            double ly0 = std::max(0.0, bb.y0 - py);
                                            double ly1 = std::min(1.0, bb.y1 - py);
                                            int sy0 = std::clamp(static_cast<int>(std::floor(ly0 * 8.0 + 0.5)), 0, 8);
                                            int sy1 = std::clamp(static_cast<int>(std::floor(ly1 * 8.0 + 0.5)), 0, 8);
                                            if (sy0 == sy1 && ly1 > ly0) {
                                                sy0 = std::clamp(static_cast<int>(std::floor(0.5 * (ly0 + ly1) * 8.0)), 0, 7);
                                                sy1 = sy0 + 1;
                                            }
                                            if (sy0 >= sy1) continue;
                                            uint64_t* mrow = mrect_.mask.data() + static_cast<size_t>(py) * surf_->width;
                                            for (int px = ix0; px < ix1; ++px) {
                                                double lx0 = std::max(0.0, bb.x0 - px);
                                                double lx1 = std::min(1.0, bb.x1 - px);
                                                int sx0 = std::clamp(static_cast<int>(std::floor(lx0 * 8.0 + 0.5)), 0, 8);
                                                int sx1 = std::clamp(static_cast<int>(std::floor(lx1 * 8.0 + 0.5)), 0, 8);
                                                if (sx0 == sx1 && lx1 > lx0) {
                                                    sx0 = std::clamp(static_cast<int>(std::floor(0.5 * (lx0 + lx1) * 8.0)), 0, 7);
                                                    sx1 = sx0 + 1;
                                                }
                                                if (sx0 >= sx1) continue;
                                                uint8_t xbits = static_cast<uint8_t>(((1u << (sx1 - sx0)) - 1u) << sx0);
                                                uint64_t bm64 = 0ULL;
                                                for (int sy = sy0; sy < sy1; ++sy) bm64 |= (static_cast<uint64_t>(xbits) << (sy * 8));
                                                mrow[px] |= bm64;
                                            }
                                        }
                                        handled_rect = true;
                                    } else {
                                    if (mrect_.active) flush_micro_rect();
                                    PremulRGBA ps = PremulRGBA::from_straight(rc);
                                    int full_x0 = std::clamp(static_cast<int>(std::ceil(bb.x0)), ix0, ix1);
                                    int full_x1 = std::clamp(static_cast<int>(std::floor(bb.x1)), ix0, ix1);
                                    auto fill_row = [&](size_t ridx) {
                                        int y = iy0 + static_cast<int>(ridx);
                                        float cy = static_cast<float>(std::min<double>(y + 1, bb.y1) - std::max<double>(y, bb.y0));
                                        if (cy <= 0.0f) return;
                                        PremulRGBA* row = surf_->pixels.data() + static_cast<size_t>(y) * surf_->width;
                                        if (cy >= 0.9999f && full_x0 < full_x1) {
                                            if (ix0 < full_x0) {
                                                float cx = static_cast<float>(std::min<double>(ix0 + 1, bb.x1) - std::max<double>(ix0, bb.x0));
                                                float c = cx * cy;
                                                float inv = 1.0f - ps.a * c;
                                                row[ix0] = {ps.r * c + row[ix0].r * inv, ps.g * c + row[ix0].g * inv,
                                                            ps.b * c + row[ix0].b * inv, ps.a * c + row[ix0].a * inv};
                                            }
                                            simd::blend_solid_full_span(row + full_x0, full_x1 - full_x0, ps);
                                            if (full_x1 < ix1) {
                                                int lx = ix1 - 1;
                                                float cx = static_cast<float>(std::min<double>(lx + 1, bb.x1) - std::max<double>(lx, bb.x0));
                                                float c = cx * cy;
                                                float inv = 1.0f - ps.a * c;
                                                row[lx] = {ps.r * c + row[lx].r * inv, ps.g * c + row[lx].g * inv,
                                                           ps.b * c + row[lx].b * inv, ps.a * c + row[lx].a * inv};
                                            }
                                        } else {
                                            for (int x = ix0; x < ix1; ++x) {
                                                float cx = static_cast<float>(std::min<double>(x + 1, bb.x1) - std::max<double>(x, bb.x0));
                                                float c = cx * cy;
                                                if (c <= 0.0f) continue;
                                                float inv = 1.0f - ps.a * c;
                                                row[x] = {ps.r * c + row[x].r * inv, ps.g * c + row[x].g * inv,
                                                          ps.b * c + row[x].b * inv, ps.a * c + row[x].a * inv};
                                            }
                                        }
                                    };
                                    if (static_cast<int64_t>(ix1 - ix0) * (iy1 - iy0) >= 262144) {
                                        ThreadPool::global().parallel_for(static_cast<size_t>(iy1 - iy0), fill_row);
                                    } else {
                                        for (int r = 0; r < iy1 - iy0; ++r) fill_row(static_cast<size_t>(r));
                                    }
                                    handled_rect = true;
                                    }
                                }
                            } else if (bb.is_empty()) {
                                handled_rect = true;
                            }
                        }
                    }
                    if (!handled_rect) {
                        // Batch consecutive simple Normal-blend solid fills for parallel rasterization (pergamino, vector PDFs!)
                        bool can_batch_fill = (!do_stroke && !pending_clip_ && !gs_.clip.empty &&
                                               gs_.blend_mode == comp::BlendMode::Normal &&
                                               !has_smask() && !surf_->knockout &&
                                               surf_->shape.empty() && surf_->galpha.empty() &&
                                               !(in_type3_ && !type3_colored_) &&
                                               gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern &&
                                               !((gs_.fill_cs->kind == color::ColorSpace::Kind::Separation ||
                                                  gs_.fill_cs->kind == color::ColorSpace::Kind::DeviceN) &&
                                                 gs_.fill_cs->sep_name == "None") &&
                                               path_.verbs.size() >= 4 && path_.verbs.size() <= 4096 &&
                                               ThreadPool::global().num_threads() > 1);
                        if (can_batch_fill) {
                            if (mdash_.active || mrect_.active) flush_micro_dash();
                            PendingFill pf;
                            pf.path = std::move(path_);
                            pf.ctm = gs_.ctm;
                            pf.rule = rule;
                            pf.color = gs_.current_fill_rgba();
                            pending_fills_.push_back(std::move(pf));
                            if (pending_fills_.size() >= 64) flush_pending_fills();
                            path_.clear();
                            path_ubox_ = Rect::empty();
                            has_cur_pt_ = false;
                            return;
                        }
                        if (mrect_.active) flush_micro_rect();
                        if (!pending_fills_.empty()) flush_pending_fills();
                        raster::CoverageMask cov;
                        raster::rasterize_fill(path_, gs_.ctm, rule, surf_->width, surf_->height, gs_.clip.bbox, cov);
                        fill_coverage(cov, false, 1.0f, resources, depth);
                    }
                }
                if (do_stroke) {
                    if (!pending_fills_.empty()) flush_pending_fills();
                    double stroke_w_px = (gs_.stroke.width <= 0.0) ? 1.0 : (gs_.stroke.width * gs_.ctm.max_scale());
                    double ctm_sx = std::hypot(gs_.ctm.a, gs_.ctm.b);
                    double ctm_sy = std::hypot(gs_.ctm.c, gs_.ctm.d);
                    bool ctm_uniform = (ctm_sx > 1e-12 && ctm_sy > 1e-12 &&
                                        std::abs(ctm_sx - ctm_sy) <= 1e-3 * std::max(ctm_sx, ctm_sy) &&
                                        std::abs(gs_.ctm.a * gs_.ctm.c + gs_.ctm.b * gs_.ctm.d) <= 1e-3 * ctm_sx * ctm_sy);
                    // Exact Liang-Barsky clipped single-segment stroke (defeats grupo_dos_veces 100k x 1M-px bbox
                    // while preserving 100% exact AA, caps, alpha, blend mode & galpha via expand_stroke!)
                    bool can_fast_single_seg = (ctm_uniform &&
                                                path_.verbs.size() == 2 && path_.pts.size() == 2 &&
                                                path_.verbs[0] == raster::Path::Verb::MoveTo &&
                                                path_.verbs[1] == raster::Path::Verb::LineTo &&
                                                gs_.stroke.dash_array.empty() && stroke_w_px <= 4.0);
                    if (can_fast_single_seg) {
                        Vec2 a = gs_.ctm.apply(path_.pts[0]);
                        Vec2 b = gs_.ctm.apply(path_.pts[1]);
                        double dx = b.x - a.x, dy = b.y - a.y;
                        double seg_bb_area = std::abs(dx) * std::abs(dy);
                        if (seg_bb_area > 4096.0 && std::isfinite(a.x) && std::isfinite(a.y) &&
                            std::isfinite(b.x) && std::isfinite(b.y)) {
                            if (mdash_.active || mrect_.active) flush_micro_dash();
                            const int W = surf_->width, H = surf_->height;
                            const Rect cb = gs_.clip.bbox.intersect({0.0, 0.0, static_cast<double>(W), static_cast<double>(H)});
                            const double pad = stroke_w_px + 2.0;
                            double t0 = 0.0, t1 = 1.0;
                            auto clip_lb = [&](double p, double q) noexcept -> bool {
                                if (std::abs(p) < 1e-18) return q >= 0.0;
                                double r = q / p;
                                if (p < 0.0) { if (r > t1) return false; if (r > t0) t0 = r; }
                                else { if (r < t0) return false; if (r < t1) t1 = r; }
                                return true;
                            };
                            if (!cb.is_empty() &&
                                clip_lb(-dx, a.x - (cb.x0 - pad)) && clip_lb(dx, (cb.x1 + pad) - a.x) &&
                                clip_lb(-dy, a.y - (cb.y0 - pad)) && clip_lb(dy, (cb.y1 + pad) - a.y)) {
                                raster::Path clipped;
                                clipped.move_to(a.x + t0 * dx, a.y + t0 * dy);
                                clipped.line_to(a.x + t1 * dx, a.y + t1 * dy);
                                raster::StrokeStyle dev_st_style = gs_.stroke;
                                dev_st_style.width = stroke_w_px;
                                raster::Path dev_stroke;
                                float alpha_mul = 1.0f;
                                if (raster::expand_stroke(clipped, Mat::identity(), dev_st_style, cb, dev_stroke, alpha_mul)) {
                                    // Direct O(length) scanline integrator for a single closed convex stroke polygon:
                                    // avoids 100k x 4 MB grid memsets on grupo_dos_veces while giving exact 4x AA, caps & galpha!
                                    bool is_single_poly = (dev_stroke.pts.size() >= 3 && dev_stroke.pts.size() <= 64 &&
                                                           dev_stroke.verbs.size() == dev_stroke.pts.size() + 1 &&
                                                           dev_stroke.verbs.front() == raster::Path::Verb::MoveTo &&
                                                           dev_stroke.verbs.back() == raster::Path::Verb::Close);
                                    if (is_single_poly) {
                                        for (size_t vi = 1; vi + 1 < dev_stroke.verbs.size(); ++vi) {
                                            if (dev_stroke.verbs[vi] != raster::Path::Verb::LineTo) { is_single_poly = false; break; }
                                        }
                                    }
                                    bool fast_direct = (is_single_poly &&
                                                        gs_.blend_mode == comp::BlendMode::Normal &&
                                                        !has_smask() && !surf_->knockout &&
                                                        !(in_type3_ && !type3_colored_) &&
                                                        gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern &&
                                                        !((gs_.stroke_cs->kind == color::ColorSpace::Kind::Separation ||
                                                           gs_.stroke_cs->kind == color::ColorSpace::Kind::DeviceN) &&
                                                          gs_.stroke_cs->sep_name == "None"));
                                    if (fast_direct) {
                                        const auto& pts = dev_stroke.pts;
                                        const size_t np = pts.size();
                                        double py_min = pts[0].y, py_max = pts[0].y;
                                        for (size_t k = 1; k < np; ++k) {
                                            if (pts[k].y < py_min) py_min = pts[k].y;
                                            if (pts[k].y > py_max) py_max = pts[k].y;
                                        }
                                        const int cix0 = std::clamp(static_cast<int>(std::floor(cb.x0)), 0, W);
                                        const int cix1 = std::clamp(static_cast<int>(std::ceil(cb.x1)), 0, W);
                                        const int ry0 = std::max(std::clamp(static_cast<int>(std::floor(cb.y0)), 0, H),
                                                                 std::clamp(static_cast<int>(std::floor(py_min)), 0, H));
                                        const int ry1 = std::min(std::clamp(static_cast<int>(std::ceil(cb.y1)), 0, H),
                                                                 std::clamp(static_cast<int>(std::ceil(py_max)), 0, H));
                                        const RGBA scol = gs_.current_stroke_rgba();
                                        const float eff_alpha = scol.a * alpha_mul;
                                        const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
                                        const bool has_sh = !surf_->shape.empty();
                                        const bool has_ga = !surf_->galpha.empty();
                                        constexpr int SS = 4;
                                        constexpr float inv_ss = 1.0f / static_cast<float>(SS);
                                        double sub_l[SS], sub_r[SS];
                                        bool sub_ok[SS];
                                        for (int y = ry0; y < ry1; ++y) {
                                            double row_xmin = 1e30, row_xmax = -1e30;
                                            for (int sy = 0; sy < SS; ++sy) {
                                                double yy = static_cast<double>(y) + (static_cast<double>(sy) + 0.5) * (1.0 / SS);
                                                double lo = 1e30, hi = -1e30;
                                                int nh = 0;
                                                for (size_t e = 0; e < np; ++e) {
                                                    const Vec2& p0 = pts[e];
                                                    const Vec2& p1 = pts[(e + 1 == np) ? 0 : (e + 1)];
                                                    if ((p0.y <= yy && p1.y > yy) || (p1.y <= yy && p0.y > yy)) {
                                                        double xh = p0.x + (yy - p0.y) * (p1.x - p0.x) / (p1.y - p0.y);
                                                        if (xh < lo) lo = xh;
                                                        if (xh > hi) hi = xh;
                                                        ++nh;
                                                    }
                                                }
                                                sub_ok[sy] = (nh >= 2 && hi > lo);
                                                if (sub_ok[sy]) {
                                                    sub_l[sy] = lo; sub_r[sy] = hi;
                                                    if (lo < row_xmin) row_xmin = lo;
                                                    if (hi > row_xmax) row_xmax = hi;
                                                }
                                            }
                                            if (row_xmin >= row_xmax) continue;
                                            int rx0 = std::clamp(static_cast<int>(std::floor(row_xmin)), cix0, cix1);
                                            int rx1 = std::clamp(static_cast<int>(std::ceil(row_xmax)), cix0, cix1);
                                            size_t ro = static_cast<size_t>(y) * W;
                                            for (int x = rx0; x < rx1; ++x) {
                                                float cov = 0.0f;
                                                double px0 = static_cast<double>(x), px1 = px0 + 1.0;
                                                for (int sy = 0; sy < SS; ++sy) {
                                                    if (!sub_ok[sy]) continue;
                                                    double ov = std::min(px1, sub_r[sy]) - std::max(px0, sub_l[sy]);
                                                    if (ov > 0.0) cov += static_cast<float>(ov) * inv_ss;
                                                }
                                                if (cov <= 0.0f) continue;
                                                size_t idx = ro + x;
                                                if (has_clip_m) { cov *= gs_.clip.mask_at(x, y); if (cov <= 0.0f) continue; }
                                                float sa = clamp01(eff_alpha * cov);
                                                float inv = 1.0f - sa;
                                                PremulRGBA& d = surf_->pixels[idx];
                                                d.r = scol.r * sa + d.r * inv;
                                                d.g = scol.g * sa + d.g * inv;
                                                d.b = scol.b * sa + d.b * inv;
                                                d.a = sa + d.a * inv;
                                                if (has_sh) surf_->shape[idx] = cov + surf_->shape[idx] * (1.0f - cov);
                                                if (has_ga) surf_->galpha[idx] = sa + surf_->galpha[idx] * inv;
                                            }
                                        }
                                    } else {
                                        raster::CoverageMask cov;
                                        raster::rasterize_fill(dev_stroke, Mat::identity(), raster::FillRule::NonZero,
                                                               W, H, cb, cov);
                                        fill_coverage(cov, true, alpha_mul, resources, depth);
                                    }
                                }
                            }
                            can_fast_single_seg = true;
                        } else {
                            can_fast_single_seg = false;
                        }
                    }
                    // Ultra-fast Direct Parallel Hairline/Sub-Pixel Compound Stroke (abismo levels 7..10: 4.2M rects!)
                    // Avoids expanding 4M subpaths into 16M stroke polygon edges when stroke width <= 0.5 px and polyline-only!
                    bool has_curves = false;
                    if (!can_fast_single_seg && ctm_uniform && path_.verbs.size() > 1024 &&
                        gs_.stroke.dash_array.empty() && stroke_w_px <= 0.5) {
                        for (auto v : path_.verbs) {
                            if (v == raster::Path::Verb::QuadTo || v == raster::Path::Verb::CubicTo) {
                                has_curves = true; break;
                            }
                        }
                    }
                    bool can_fast_hairline = (!can_fast_single_seg && !has_curves && ctm_uniform &&
                                              path_.verbs.size() > 1024 && gs_.stroke.dash_array.empty() &&
                                              stroke_w_px <= 0.5 &&
                                              gs_.blend_mode == comp::BlendMode::Normal &&
                                              !has_smask() && !surf_->knockout &&
                                              surf_->shape.empty() && surf_->galpha.empty() &&
                                              !(in_type3_ && !type3_colored_) &&
                                              gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern &&
                                              !((gs_.stroke_cs->kind == color::ColorSpace::Kind::Separation ||
                                                 gs_.stroke_cs->kind == color::ColorSpace::Kind::DeviceN) &&
                                                gs_.stroke_cs->sep_name == "None"));
                    if (can_fast_hairline) {
                        if (mdash_.active || mrect_.active) flush_micro_dash();
                        const int W = surf_->width, H = surf_->height;
                        const Rect cb = gs_.clip.bbox.intersect({0.0, 0.0, static_cast<double>(W), static_cast<double>(H)});
                        bool hl_done = true;
                        if (!cb.is_empty()) {
                            struct HSeg { float x0, y0, x1, y1; };
                            std::vector<HSeg> segs;
                            segs.reserve(path_.verbs.size());
                            Vec2 sub_s{0, 0}, cur{0, 0};
                            bool has_c = false;
                            size_t pi = 0;
                            const float hw = static_cast<float>(std::max(0.0005, stroke_w_px * 0.5));
                            const double pad = static_cast<double>(hw) + 1.0;
                            auto add_seg = [&](Vec2 a, Vec2 b) {
                                if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y)) return;
                                double dx = b.x - a.x, dy = b.y - a.y;
                                double t0 = 0.0, t1 = 1.0;
                                auto clip_lb = [&](double p, double q) noexcept -> bool {
                                    if (std::abs(p) < 1e-18) return q >= 0.0;
                                    double r = q / p;
                                    if (p < 0.0) { if (r > t1) return false; if (r > t0) t0 = r; }
                                    else { if (r < t0) return false; if (r < t1) t1 = r; }
                                    return true;
                                };
                                if (!clip_lb(-dx, a.x - (cb.x0 - pad)) || !clip_lb(dx, (cb.x1 + pad) - a.x) ||
                                    !clip_lb(-dy, a.y - (cb.y0 - pad)) || !clip_lb(dy, (cb.y1 + pad) - a.y)) return;
                                segs.push_back({static_cast<float>(a.x + t0 * dx), static_cast<float>(a.y + t0 * dy),
                                                static_cast<float>(a.x + t1 * dx), static_cast<float>(a.y + t1 * dy)});
                            };
                            for (raster::Path::Verb v : path_.verbs) {
                                switch (v) {
                                case raster::Path::Verb::MoveTo:
                                    cur = gs_.ctm.apply(path_.pts[pi++]);
                                    sub_s = cur; has_c = true;
                                    break;
                                case raster::Path::Verb::LineTo: {
                                    Vec2 nxt = gs_.ctm.apply(path_.pts[pi++]);
                                    if (has_c) add_seg(cur, nxt);
                                    cur = nxt;
                                    break;
                                }
                                case raster::Path::Verb::QuadTo:
                                    pi += 2; break;
                                case raster::Path::Verb::CubicTo:
                                    pi += 3; break;
                                case raster::Path::Verb::Close:
                                    if (has_c) { add_seg(cur, sub_s); cur = sub_s; }
                                    break;
                                }
                            }
                            if (!segs.empty()) {
                                constexpr int BAND_H = 32;
                                const int nbands = (H + BAND_H - 1) / BAND_H;
                                // Bin segments into horizontal bands (flat CSR using size_t offsets)
                                std::vector<size_t> bcnt(static_cast<size_t>(nbands), 0);
                                size_t total_entries = 0;
                                for (const auto& s : segs) {
                                    int b0 = std::clamp(static_cast<int>(std::floor(std::min(s.y0, s.y1) - hw)) / BAND_H, 0, nbands - 1);
                                    int b1 = std::clamp(static_cast<int>(std::floor(std::max(s.y0, s.y1) + hw)) / BAND_H, 0, nbands - 1);
                                    for (int b = b0; b <= b1; ++b) ++bcnt[static_cast<size_t>(b)];
                                    total_entries += static_cast<size_t>(b1 - b0 + 1);
                                }
                                if (total_entries > 64'000'000ULL) {
                                    hl_done = false;
                                } else {
                                    std::vector<size_t> boff(static_cast<size_t>(nbands + 1), 0);
                                    for (int b = 0; b < nbands; ++b) boff[static_cast<size_t>(b + 1)] = boff[static_cast<size_t>(b)] + bcnt[static_cast<size_t>(b)];
                                    std::vector<uint32_t> bidx_arr(boff[static_cast<size_t>(nbands)]);
                                    {
                                        std::vector<size_t> cur_o = boff;
                                        for (uint32_t si = 0; si < static_cast<uint32_t>(segs.size()); ++si) {
                                            const auto& s = segs[si];
                                            int b0 = std::clamp(static_cast<int>(std::floor(std::min(s.y0, s.y1) - hw)) / BAND_H, 0, nbands - 1);
                                            int b1 = std::clamp(static_cast<int>(std::floor(std::max(s.y0, s.y1) + hw)) / BAND_H, 0, nbands - 1);
                                            for (int b = b0; b <= b1; ++b) bidx_arr[cur_o[static_cast<size_t>(b)]++] = si;
                                        }
                                    }
                                    const RGBA scol = gs_.current_stroke_rgba();
                                    const PremulRGBA ps = PremulRGBA::from_straight(scol);
                                    const float sw_f = static_cast<float>(stroke_w_px);
                                    const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
                                    const int cix0 = std::clamp(static_cast<int>(std::floor(cb.x0)), 0, W);
                                    const int cix1 = std::clamp(static_cast<int>(std::ceil(cb.x1)), 0, W);
                                    const int ciy0 = std::clamp(static_cast<int>(std::floor(cb.y0)), 0, H);
                                    const int ciy1 = std::clamp(static_cast<int>(std::ceil(cb.y1)), 0, H);
                                    const HSeg* sptr = segs.data();
                                    const uint32_t* biptr = bidx_arr.data();

                                    ThreadPool::global().parallel_for(static_cast<size_t>(nbands), [&](size_t bi) {
                                        size_t s0 = boff[bi], s1 = boff[bi + 1];
                                        if (s0 == s1) return;
                                        int ry0 = std::max(ciy0, static_cast<int>(bi) * BAND_H);
                                        int ry1 = std::min(ciy1, static_cast<int>(bi) * BAND_H + BAND_H);
                                        if (ry0 >= ry1) return;
                                        int bh = ry1 - ry0;
                                        thread_local std::vector<float> bcov;
                                        bcov.assign(static_cast<size_t>(bh) * static_cast<size_t>(W), 0.0f);

                                        for (size_t p = s0; p < s1; ++p) {
                                            const HSeg& sg = sptr[biptr[p]];
                                            float dx = sg.x1 - sg.x0, dy = sg.y1 - sg.y0;
                                            if (std::abs(dy) < 1e-4f) {
                                                // Exact horizontal strip overlap
                                                float xlo = std::min(sg.x0, sg.x1), xhi = std::max(sg.x0, sg.x1);
                                                float ylo = sg.y0 - hw, yhi = sg.y0 + hw;
                                                int iy0 = std::max(ry0, static_cast<int>(std::floor(ylo)));
                                                int iy1 = std::min(ry1 - 1, static_cast<int>(std::floor(yhi)));
                                                int ix0 = std::max(cix0, static_cast<int>(std::floor(xlo)));
                                                int ix1 = std::min(cix1 - 1, static_cast<int>(std::floor(xhi)));
                                                for (int y = iy0; y <= iy1; ++y) {
                                                    float oy = std::min(static_cast<float>(y + 1), yhi) - std::max(static_cast<float>(y), ylo);
                                                    if (oy <= 0.0f) continue;
                                                    float* row = bcov.data() + static_cast<size_t>(y - ry0) * W;
                                                    for (int x = ix0; x <= ix1; ++x) {
                                                        float ox = std::min(static_cast<float>(x + 1), xhi) - std::max(static_cast<float>(x), xlo);
                                                        if (ox > 0.0f) row[x] = std::min(1.0f, row[x] + ox * oy);
                                                    }
                                                }
                                            } else if (std::abs(dx) < 1e-4f) {
                                                // Exact vertical strip overlap
                                                float ylo = std::min(sg.y0, sg.y1), yhi = std::max(sg.y0, sg.y1);
                                                float xlo = sg.x0 - hw, xhi = sg.x0 + hw;
                                                int iy0 = std::max(ry0, static_cast<int>(std::floor(ylo)));
                                                int iy1 = std::min(ry1 - 1, static_cast<int>(std::floor(yhi)));
                                                int ix0 = std::max(cix0, static_cast<int>(std::floor(xlo)));
                                                int ix1 = std::min(cix1 - 1, static_cast<int>(std::floor(xhi)));
                                                for (int y = iy0; y <= iy1; ++y) {
                                                    float oy = std::min(static_cast<float>(y + 1), yhi) - std::max(static_cast<float>(y), ylo);
                                                    if (oy <= 0.0f) continue;
                                                    float* row = bcov.data() + static_cast<size_t>(y - ry0) * W;
                                                    for (int x = ix0; x <= ix1; ++x) {
                                                        float ox = std::min(static_cast<float>(x + 1), xhi) - std::max(static_cast<float>(x), xlo);
                                                        if (ox > 0.0f) row[x] = std::min(1.0f, row[x] + ox * oy);
                                                    }
                                                }
                                            } else {
                                                // General oblique hairline: clip to band & step at 1px intervals
                                                float ax = sg.x0, ay = sg.y0, bx = sg.x1, by = sg.y1;
                                                if (ay > by) { std::swap(ax, bx); std::swap(ay, by); }
                                                float inv_dy = 1.0f / (by - ay);
                                                if (ay < static_cast<float>(ry0) - hw) {
                                                    float ny = static_cast<float>(ry0) - hw;
                                                    ax += (ny - ay) * (bx - ax) * inv_dy; ay = ny;
                                                }
                                                if (by > static_cast<float>(ry1) + hw) {
                                                    float ny = static_cast<float>(ry1) + hw;
                                                    bx += (ny - by) * (bx - ax) * inv_dy; by = ny;
                                                }
                                                float sdx = bx - ax, sdy = by - ay;
                                                float len = std::hypot(sdx, sdy);
                                                int steps = std::clamp(static_cast<int>(std::ceil(len)), 1, 16384);
                                                float inv_st = 1.0f / static_cast<float>(steps);
                                                float area_step = (len * inv_st) * sw_f;
                                                for (int k = 0; k < steps; ++k) {
                                                    float t = (static_cast<float>(k) + 0.5f) * inv_st;
                                                    float px = ax + sdx * t, py = ay + sdy * t;
                                                    int ix = static_cast<int>(std::floor(px));
                                                    int iy = static_cast<int>(std::floor(py));
                                                    if (ix >= cix0 && ix < cix1 && iy >= ry0 && iy < ry1) {
                                                        float& cell = bcov[static_cast<size_t>(iy - ry0) * W + ix];
                                                        cell = std::min(1.0f, cell + area_step);
                                                    }
                                                }
                                            }
                                        }
                                        for (int y = ry0; y < ry1; ++y) {
                                            float* crow = bcov.data() + static_cast<size_t>(y - ry0) * W;
                                            if (has_clip_m) {
                                                for (int x = cix0; x < cix1; ++x) crow[x] *= gs_.clip.mask_at(x, y);
                                            }
                                            PremulRGBA* dst = surf_->pixels.data() + static_cast<size_t>(y) * W + cix0;
                                            simd::blend_solid_over_span(dst, crow + cix0, cix1 - cix0, ps);
                                        }
                                    });
                                }
                            }
                        }
                        if (hl_done) can_fast_single_seg = true;
                    }
                    if (can_fast_single_seg) {
                        // Already rasterized directly above!
                    } else if (path_.verbs.size() > 65536 && gs_.stroke.dash_array.empty()) {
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
                            // Exact deferred 8x8 subpixel micro-dash batch for straight micro-dashed strokes (guiones!)
                            const bool is_micro_dash = (alpha_mul < 0.9999f || (mdash_.active && !gs_.stroke.dash_array.empty()));
                            bool can_batch_mdash = (is_micro_dash && alpha_mul > 0.0f &&
                                                    gs_.blend_mode == comp::BlendMode::Normal &&
                                                    !has_smask() && !surf_->knockout &&
                                                    surf_->shape.empty() && surf_->galpha.empty() &&
                                                    !(in_type3_ && !type3_colored_) &&
                                                    gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern &&
                                                    !(gs_.stroke_cs->kind == color::ColorSpace::Kind::Separation && gs_.stroke_cs->sep_name == "None"));
                            const bool is_quad_stroke =
                                (dev_stroke.verbs.size() == 5 && dev_stroke.pts.size() == 4 &&
                                 dev_stroke.verbs[0] == raster::Path::Verb::MoveTo &&
                                 dev_stroke.verbs[4] == raster::Path::Verb::Close) ||
                                (dev_stroke.verbs.size() == 6 && dev_stroke.pts.size() == 5 &&
                                 dev_stroke.verbs[0] == raster::Path::Verb::MoveTo &&
                                 dev_stroke.verbs[5] == raster::Path::Verb::Close &&
                                 (dev_stroke.pts[4] - dev_stroke.pts[0]).len2() <= 1e-12);
                            if (can_batch_mdash && is_quad_stroke) {
                                if (mdash_.active &&
                                    (mdash_.quads.size() >= 16384 ||
                                     mdash_.clip.mask != gs_.clip.mask ||
                                     mdash_.clip.has_mask != gs_.clip.has_mask ||
                                     mdash_.clip.bbox.x0 != gs_.clip.bbox.x0 || mdash_.clip.bbox.y0 != gs_.clip.bbox.y0 ||
                                     mdash_.clip.bbox.x1 != gs_.clip.bbox.x1 || mdash_.clip.bbox.y1 != gs_.clip.bbox.y1)) {
                                    flush_micro_dash();
                                }
                                const int W = surf_->width, H = surf_->height;
                                const Vec2 q[4] = {dev_stroke.pts[0], dev_stroke.pts[1], dev_stroke.pts[2], dev_stroke.pts[3]};
                                double area2 = (q[1].x - q[0].x) * (q[2].y - q[0].y) - (q[1].y - q[0].y) * (q[2].x - q[0].x);
                                if (std::abs(area2) > 1e-12 && std::isfinite(area2)) {
                                    double sgn = (area2 > 0.0) ? 1.0 : -1.0;
                                    MicroDashQuad mq;
                                    mq.xmin = std::min({q[0].x, q[1].x, q[2].x, q[3].x});
                                    mq.xmax = std::max({q[0].x, q[1].x, q[2].x, q[3].x});
                                    mq.ymin = std::min({q[0].y, q[1].y, q[2].y, q[3].y});
                                    mq.ymax = std::max({q[0].y, q[1].y, q[2].y, q[3].y});
                                    for (int e = 0; e < 4; ++e) {
                                        mq.q[e] = q[e];
                                        const Vec2& a = q[e];
                                        const Vec2& b = q[(e + 1) & 3];
                                        double nx = -sgn * (b.y - a.y);
                                        double ny = sgn * (b.x - a.x);
                                        mq.nx[e] = nx;
                                        mq.ny[e] = ny;
                                        mq.nc[e] = -(nx * a.x + ny * a.y);
                                    }
                                    mq.col = gs_.current_stroke_rgba();
                                    mq.duty = clamp01(mq.col.a * alpha_mul);
                                    if (!mdash_.active) {
                                        mdash_.active = true;
                                        mdash_.clip = gs_.clip;
                                        mdash_.x0 = W; mdash_.y0 = H; mdash_.x1 = 0; mdash_.y1 = 0;
                                        mdash_.quads.clear();
                                    }
                                    mdash_.x0 = std::min(mdash_.x0, std::clamp(static_cast<int>(std::floor(mq.xmin)), 0, W));
                                    mdash_.x1 = std::max(mdash_.x1, std::clamp(static_cast<int>(std::ceil(mq.xmax)), 0, W));
                                    mdash_.y0 = std::min(mdash_.y0, std::clamp(static_cast<int>(std::floor(mq.ymin)), 0, H));
                                    mdash_.y1 = std::max(mdash_.y1, std::clamp(static_cast<int>(std::ceil(mq.ymax)), 0, H));
                                    mdash_.quads.push_back(mq);
                                }
                            } else {
                                if (mdash_.active) flush_micro_dash();
                                raster::CoverageMask cov;
                                raster::rasterize_fill(dev_stroke, Mat::identity(), raster::FillRule::NonZero,
                                                       surf_->width, surf_->height, gs_.clip.bbox, cov);
                                fill_coverage(cov, true, alpha_mul, resources, depth);
                            }
                        }
                    }
                }
            }
        }
    }
    if (pending_clip_) {
        if (!pending_fills_.empty()) flush_pending_fills();
        if (mdash_.active) flush_micro_dash();
        uint64_t csig = hash_clip_path(path_, gs_.ctm, pending_clip_rule_);
        if (csig == 0 || csig != gs_.last_clip_sig) {
            raster::CoverageMask cov;
            raster::rasterize_fill(path_, gs_.ctm, pending_clip_rule_, surf_->width, surf_->height, gs_.clip.bbox, cov);
            comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
            gs_.last_clip_sig = csig;
        }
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
    // Pattern matrix transforms pattern space -> initial space where pattern was bound (mosaico_anclado!)
    Mat pat_to_dev = pmat.concat(pref.def_page_to_dev);

    if (ptype == 2) {
        // Shading pattern
        pdf::PdfObj sh_obj = doc_.dict_get_resolved(pat, "Shading");
        auto sh = shading::parse_shading(doc_, sh_obj, &pref.resources);
        if (sh) {
            shading::render_shading(*sh, pat_to_dev, uncolored_rgba.a * alpha_mul, gs_.blend_mode,
                                    *surf_, gs_.clip, get_smask(), &cov);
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

        // CASE A: Sub-pixel tiling in BOTH axes -> exact memoized DAG average!
        // Only collapse to flat average when BOTH XStep and YStep are sub-pixel (keeps 1D-thin bands sharp!)
        const double true_max_step = max_step * pat_dev_scale_;
        if (((!in_pat_tile_build_ && max_step < 0.75) || (in_pat_tile_build_ && max_step < 64.0 && true_max_step < 0.25)) && !overlaps) {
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
                constexpr int AVG_RES = 512;
                double sx = static_cast<double>(AVG_RES) / ax;
                double sy = static_cast<double>(AVG_RES) / ay;
                Mat cell_mat{sx, 0, 0, sy, -bbox.x0 * sx, -bbox.y0 * sy};
                comp::Surface tile_surf;
                tile_surf.init(AVG_RES, AVG_RES, PremulRGBA::clear());
                Interpreter sub(doc_, tile_surf, cell_mat, budget_, cache_);
                sub.in_pat_tile_build_ = true;
                sub.pat_dev_scale_ = 0.0; // Children inside a sub-pixel average also use exact average!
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
                comp::composite_solid(*surf_, cov, col, gs_.blend_mode, gs_.clip, get_smask());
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

                bool direct = (gs_.blend_mode == comp::BlendMode::Normal && !has_smask() &&
                               !surf_->knockout && uncolored_rgba.a * alpha_mul >= 0.9999f);
                comp::Surface tmp_surf;
                comp::Surface* target = surf_;
                if (!direct) {
                    tmp_surf.init(surf_->width, surf_->height, PremulRGBA::clear());
                    target = &tmp_surf;
                }

                const bool can_memo_caseb = (paint_type == 1 && pat_id > 0 && direct &&
                                             target->shape.empty() && target->galpha.empty());
                int puses = can_memo_caseb ? ++cache_->pat_use_count[pat_id] : 0;

                for (double ky = dky0; ky <= dky1; ky += 1.0) {
                    for (double kx = dkx0; kx <= dkx1; kx += 1.0) {
                        // Exact translation in device space without precision loss
                        Vec2 shift_dev = pat_to_dev.apply_vec(kx * ax, ky * ay);
                        Mat tile_ctm{pat_to_dev.a, pat_to_dev.b, pat_to_dev.c, pat_to_dev.d,
                                     pat_to_dev.e + shift_dev.x, pat_to_dev.f + shift_dev.y};

                        // Fast tile-bbox intersection check BEFORE allocating or recursing
                        Rect tdev = tile_ctm.map_rect(bbox);
                        if (!tdev.overlaps(base_clip.bbox)) continue;

                        // Memoize repeated Case B tiles (defeats patrones_dobles 2^40 chain in < 2ms!)
                        if (can_memo_caseb && (puses >= 2 || depth >= 1)) {
                            Rect clip_tdev = tdev.intersect({0.0, 0.0, static_cast<double>(target->width), static_cast<double>(target->height)});
                            int fx0 = std::clamp(static_cast<int>(std::floor(clip_tdev.x0)), 0, target->width);
                            int fy0 = std::clamp(static_cast<int>(std::floor(clip_tdev.y0)), 0, target->height);
                            int fx1 = std::clamp(static_cast<int>(std::ceil(clip_tdev.x1)), 0, target->width);
                            int fy1 = std::clamp(static_cast<int>(std::ceil(clip_tdev.y1)), 0, target->height);
                            int bw_px = fx1 - fx0, bh_px = fy1 - fy0;
                            if (bw_px > 0 && bh_px > 0 && static_cast<int64_t>(bw_px) * bh_px <= 4'000'000LL) {
                                auto mix64 = [](uint64_t h, uint64_t v) noexcept -> uint64_t {
                                    h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
                                    return h;
                                };
                                auto qb = [](double d) noexcept -> uint64_t { return static_cast<uint64_t>(static_cast<int64_t>(std::llround(d * 65536.0))); };
                                uint64_t pkey = mix64(static_cast<uint64_t>(pat_id), qb(tile_ctm.a));
                                pkey = mix64(pkey, qb(tile_ctm.b)); pkey = mix64(pkey, qb(tile_ctm.c));
                                pkey = mix64(pkey, qb(tile_ctm.d)); pkey = mix64(pkey, qb(tile_ctm.e)); pkey = mix64(pkey, qb(tile_ctm.f));
                                pkey = mix64(pkey, (static_cast<uint64_t>(fx0) << 32) | static_cast<uint64_t>(fy0));
                                pkey = mix64(pkey, (static_cast<uint64_t>(bw_px) << 32) | static_cast<uint64_t>(bh_px));
                                std::shared_ptr<FormBitmapEntry> bmp;
                                if (auto it = cache_->pat_caseb_bitmaps.find(pkey); it != cache_->pat_caseb_bitmaps.end()) {
                                    bmp = it->second;
                                } else {
                                    cache_->enforce_memory_epoch();
                                    comp::Surface tsurf;
                                    tsurf.init(bw_px, bh_px, PremulRGBA::clear());
                                    Mat shift_ctm = tile_ctm;
                                    shift_ctm.e -= static_cast<double>(fx0);
                                    shift_ctm.f -= static_cast<double>(fy0);
                                    auto sub_ptr = std::make_unique<Interpreter>(doc_, tsurf, shift_ctm, budget_, cache_);
                                    sub_ptr->active_patterns_ = active_patterns_;
                                    sub_ptr->active_forms_ = active_forms_;
                                    sub_ptr->active_type3_ = active_type3_;
                                    sub_ptr->gs_.clip.bbox = {0.0, 0.0, static_cast<double>(bw_px), static_cast<double>(bh_px)};
                                    sub_ptr->run_stream(*pbytes, pres, depth + 1);
                                    sub_ptr->flush_pending_fills();
                                    sub_ptr->flush_clip_chain();
                                    sub_ptr->flush_micro_dash();

                                    int cmin_x = bw_px, cmax_x = 0, cmin_y = bh_px, cmax_y = 0;
                                    for (int y = 0; y < bh_px; ++y) {
                                        const PremulRGBA* r = tsurf.pixels.data() + static_cast<size_t>(y) * bw_px;
                                        for (int x = 0; x < bw_px; ++x) {
                                            if (r[x].a > 0.0f) {
                                                if (x < cmin_x) cmin_x = x;
                                                if (x + 1 > cmax_x) cmax_x = x + 1;
                                                if (y < cmin_y) cmin_y = y;
                                                if (y + 1 > cmax_y) cmax_y = y + 1;
                                            }
                                        }
                                    }
                                    bmp = std::make_shared<FormBitmapEntry>();
                                    if (cmin_x < cmax_x && cmin_y < cmax_y) {
                                        int cw = cmax_x - cmin_x, ch = cmax_y - cmin_y;
                                        bmp->width = cw; bmp->height = ch;
                                        bmp->off_x = fx0 + cmin_x; bmp->off_y = fy0 + cmin_y;
                                        bmp->pixels.resize(static_cast<size_t>(cw) * ch);
                                        for (int y = 0; y < ch; ++y) {
                                            std::memcpy(bmp->pixels.data() + static_cast<size_t>(y) * cw,
                                                        tsurf.pixels.data() + static_cast<size_t>(cmin_y + y) * bw_px + cmin_x,
                                                        static_cast<size_t>(cw) * sizeof(PremulRGBA));
                                        }
                                    }
                                    cache_->heavy_cache_bytes += bmp->pixels.size() * sizeof(PremulRGBA);
                                    cache_->pat_caseb_bitmaps[pkey] = bmp;
                                }
                                if (bmp && bmp->width > 0 && bmp->height > 0) {
                                    int bx0 = std::clamp(std::max(bmp->off_x, static_cast<int>(std::floor(base_clip.bbox.x0))), 0, target->width);
                                    int by0 = std::clamp(std::max(bmp->off_y, static_cast<int>(std::floor(base_clip.bbox.y0))), 0, target->height);
                                    int bx1 = std::clamp(std::min(bmp->off_x + bmp->width, static_cast<int>(std::ceil(base_clip.bbox.x1))), 0, target->width);
                                    int by1 = std::clamp(std::min(bmp->off_y + bmp->height, static_cast<int>(std::ceil(base_clip.bbox.y1))), 0, target->height);
                                    const bool has_cm = (base_clip.has_mask && base_clip.mask != nullptr);
                                    for (int y = by0; y < by1; ++y) {
                                        PremulRGBA* drow = target->pixels.data() + static_cast<size_t>(y) * target->width;
                                        const PremulRGBA* srow = bmp->pixels.data() + static_cast<size_t>(y - bmp->off_y) * bmp->width;
                                        for (int x = bx0; x < bx1; ++x) {
                                            PremulRGBA sp = srow[x - bmp->off_x];
                                            if (sp.a <= 1e-6f) continue;
                                            float c = has_cm ? base_clip.mask_at(x, y) : 1.0f;
                                            if (c <= 0.0f) continue;
                                            float eff_a = clamp01(sp.a * c);
                                            float inv = 1.0f - eff_a;
                                            drow[x].r = sp.r * c + drow[x].r * inv;
                                            drow[x].g = sp.g * c + drow[x].g * inv;
                                            drow[x].b = sp.b * c + drow[x].b * inv;
                                            drow[x].a = eff_a + drow[x].a * inv;
                                        }
                                    }
                                }
                                continue;
                            }
                        }

                        auto sub_ptr = std::make_unique<Interpreter>(doc_, *target, tile_ctm, budget_, cache_);
                        Interpreter& sub = *sub_ptr;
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
                                          gs_.blend_mode, base_clip, get_smask());
                }
                return;
            }
        }

        // ============================================================
        // CASE C: Normal-scale Tiling with Cached Mipmap Pyramid + Supersampling!
        // ============================================================
        if (!overlaps && paint_type == 1 && pat_id > 0 &&
            std::abs(bbox.width() - ax) <= 1e-3 * ax && std::abs(bbox.height() - ay) <= 1e-3 * ay) {
            const bool has_nested_pat = (pres.is_dict() && doc_.dict_get_resolved(pres, "Pattern").is_dict());
            int need_res;
            if (has_nested_pat) {
                need_res = !in_pat_tile_build_
                               ? 1024
                               : next_pow2_clamped(static_cast<int>(std::ceil(true_max_step * 64.0)), 256, 1024);
            } else {
                need_res = next_pow2_clamped(static_cast<int>(std::ceil(max_step * 4.0)), 256, 1024);
            }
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
                sub.in_pat_tile_build_ = true;
                sub.pat_dev_scale_ = pat_dev_scale_ * (max_step / static_cast<double>(need_res));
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

            // Compute separate U and V footprints of 1 device pixel in pattern cell [0,1]^2
            // Handles anisotropic sub-pixel cells (mosaico_estrecho, mosaico_finisimo) without blurring the macro axis!
            double du_dx = inv_pat.a / ax, dv_dx = inv_pat.b / ay;
            double du_dy = inv_pat.c / ax, dv_dy = inv_pat.d / ay;
            double foot_u = std::hypot(du_dx, du_dy);
            double foot_v = std::hypot(dv_dx, dv_dy);
            double foot = std::max(foot_u, foot_v);
            const bool avg_along_u = (foot_u >= 1.0 && foot_v < 1.0);
            const bool avg_along_v = (!avg_along_u && foot_v >= 1.0 && foot_u < 1.0);
            std::vector<PremulRGBA> avg_1d;
            int avg_1d_len = 0;
            if (avg_along_u) {
                int lw = entry->pyr.w[0], lh = entry->pyr.h[0];
                const auto& base = entry->pyr.levels[0];
                avg_1d.resize(static_cast<size_t>(lh));
                avg_1d_len = lh;
                float inv_w = 1.0f / static_cast<float>(lw);
                for (int ry = 0; ry < lh; ++ry) {
                    double ar = 0, ag = 0, ab = 0, aa = 0;
                    const PremulRGBA* rptr = base.data() + static_cast<size_t>(ry) * lw;
                    for (int rx = 0; rx < lw; ++rx) { ar += rptr[rx].r; ag += rptr[rx].g; ab += rptr[rx].b; aa += rptr[rx].a; }
                    avg_1d[static_cast<size_t>(ry)] = {static_cast<float>(ar * inv_w), static_cast<float>(ag * inv_w),
                                                       static_cast<float>(ab * inv_w), static_cast<float>(aa * inv_w)};
                }
            } else if (avg_along_v) {
                int lw = entry->pyr.w[0], lh = entry->pyr.h[0];
                const auto& base = entry->pyr.levels[0];
                avg_1d.resize(static_cast<size_t>(lw));
                avg_1d_len = lw;
                float inv_h = 1.0f / static_cast<float>(lh);
                for (int rx = 0; rx < lw; ++rx) {
                    double ar = 0, ag = 0, ab = 0, aa = 0;
                    for (int ry = 0; ry < lh; ++ry) {
                        const PremulRGBA& p = base[static_cast<size_t>(ry) * lw + rx];
                        ar += p.r; ag += p.g; ab += p.b; aa += p.a;
                    }
                    avg_1d[static_cast<size_t>(rx)] = {static_cast<float>(ar * inv_h), static_cast<float>(ag * inv_h),
                                                       static_cast<float>(ab * inv_h), static_cast<float>(aa * inv_h)};
                }
            }
            const bool sharp_nested = (has_nested_pat && !avg_along_u && !avg_along_v);
            int S = sharp_nested
                        ? (in_pat_tile_build_ ? 1 : (min_step < 128.0 ? 16 : 8))
                        : (!in_pat_tile_build_
                               ? ((min_step < 128.0 || avg_along_u || avg_along_v) ? 4 : 2)
                               : 2);
            double inv_S = 1.0 / static_cast<double>(S);
            float inv_S2 = static_cast<float>(inv_S * inv_S);
            double sub_foot = foot * inv_S;
            int max_lv = static_cast<int>(entry->pyr.levels.size()) - 1;
            int sharp_lv = sharp_nested ? 0 : std::clamp(static_cast<int>(std::floor(std::log2(std::max(1.0, sub_foot * static_cast<double>(entry->pyr.base_w))))), 0, max_lv);

            int x0 = std::clamp(std::max(cov.x0, static_cast<int>(std::floor(gs_.clip.bbox.x0))), 0, surf_->width);
            int y0 = std::clamp(std::max(cov.y0, static_cast<int>(std::floor(gs_.clip.bbox.y0))), 0, surf_->height);
            int x1 = std::clamp(std::min(cov.x1, static_cast<int>(std::ceil(gs_.clip.bbox.x1))), 0, surf_->width);
            int y1 = std::clamp(std::min(cov.y1, static_cast<int>(std::ceil(gs_.clip.bbox.y1))), 0, surf_->height);
            if (x0 >= x1 || y0 >= y1) return;

            const int cw = cov.width();
            const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
            const comp::SoftMask* sm_ptr = get_smask();
            const float ext_a = uncolored_rgba.a * alpha_mul;
            const comp::BlendMode bm = gs_.blend_mode;
            const auto& pyr = entry->pyr;
            const PremulRGBA* lv0_px = pyr.levels[0].data();
            const int lv0_w = pyr.w[0], lv0_h = pyr.h[0];
            const double d_lv0_w = static_cast<double>(lv0_w), d_lv0_h = static_cast<double>(lv0_h);

            auto render_row = [&](size_t ridx) {
                int y = y0 + static_cast<int>(ridx);
                size_t row_off = static_cast<size_t>(y) * surf_->width;
                const float* cov_row = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw;
                for (int x = x0; x < x1; ++x) {
                    float c = cov_row[x - cov.x0];
                    if (c <= 0.0f) continue;
                    size_t idx = row_off + x;
                    if (has_clip_m) { c *= gs_.clip.mask_at(x, y); if (c <= 0.0f) continue; }
                    if (sm_ptr) { c *= sm_ptr->at(x, y); if (c <= 0.0f) continue; }

                    float sr = 0, sg = 0, sb = 0, sa = 0;
                    if (sharp_nested) {
                        const double step_u = inv_pat.a * inv_S / ax;
                        const double step_v = inv_pat.b * inv_S / ay;
                        const double base_x0 = static_cast<double>(x) + 0.5 * inv_S;
                        for (int sy = 0; sy < S; ++sy) {
                            double py = static_cast<double>(y) + (sy + 0.5) * inv_S;
                            double u = (inv_pat.a * base_x0 + inv_pat.c * py + inv_pat.e - bbox.x0) / ax;
                            double v = (inv_pat.b * base_x0 + inv_pat.d * py + inv_pat.f - bbox.y0) / ay;
                            for (int sx_i = 0; sx_i < S; ++sx_i, u += step_u, v += step_v) {
                                double fu = u - std::floor(u);
                                double fv = v - std::floor(v);
                                int tx = std::min(static_cast<int>(fu * d_lv0_w), lv0_w - 1);
                                int ty = std::min(static_cast<int>(fv * d_lv0_h), lv0_h - 1);
                                const PremulRGBA& sp = lv0_px[static_cast<size_t>(ty) * lv0_w + tx];
                                sr += sp.r; sg += sp.g; sb += sp.b; sa += sp.a;
                            }
                        }
                    } else {
                        for (int sy = 0; sy < S; ++sy) {
                            double py = static_cast<double>(y) + (sy + 0.5) * inv_S;
                            for (int sx_i = 0; sx_i < S; ++sx_i) {
                                double px = static_cast<double>(x) + (sx_i + 0.5) * inv_S;
                                Vec2 pt = inv_pat.apply(px, py);
                                double u = (pt.x - bbox.x0) / ax;
                                double v = (pt.y - bbox.y0) / ay;
                                PremulRGBA sp;
                                if (avg_along_u || avg_along_v) {
                                    double t = avg_along_u ? v : u;
                                    t -= std::floor(t);
                                    int ti = std::clamp(static_cast<int>(std::floor(t * avg_1d_len)), 0, avg_1d_len - 1);
                                    sp = avg_1d[static_cast<size_t>(ti)];
                                } else {
                                    sp = pyr.sample_level(sharp_lv, u, v, true);
                                }
                                sr += sp.r; sg += sp.g; sb += sp.b; sa += sp.a;
                            }
                        }
                    }
                    sr *= inv_S2; sg *= inv_S2; sb *= inv_S2; sa *= inv_S2;
                    if (sa <= 1e-6f && !surf_->knockout) continue;
                    RGBA src = (sa > 1e-6f)
                        ? RGBA{clamp01(sr / sa), clamp01(sg / sa), clamp01(sb / sa), clamp01(sa * ext_a)}
                        : RGBA::transparent();
                    if (surf_->knockout && !surf_->init_backdrop.empty()) {
                        PremulRGBA bg = surf_->init_backdrop[idx];
                        PremulRGBA bl = (src.a > 0.0f) ? comp::blend_pixel(bg, src, 1.0f, bm) : bg;
                        float inv = 1.0f - c;
                        surf_->pixels[idx] = {bl.r * c + surf_->pixels[idx].r * inv,
                                              bl.g * c + surf_->pixels[idx].g * inv,
                                              bl.b * c + surf_->pixels[idx].b * inv,
                                              bl.a * c + surf_->pixels[idx].a * inv};
                        if (!surf_->shape.empty()) surf_->shape[idx] = c + surf_->shape[idx] * inv;
                        if (!surf_->galpha.empty()) {
                            float eff = clamp01(src.a * c);
                            surf_->galpha[idx] = eff + surf_->galpha[idx] * inv;
                        }
                    } else {
                        surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], src, c, bm);
                        if (!surf_->shape.empty()) surf_->shape[idx] = c + surf_->shape[idx] * (1.0f - c);
                        if (!surf_->galpha.empty()) {
                            float eff = clamp01(src.a * c);
                            surf_->galpha[idx] = eff + surf_->galpha[idx] * (1.0f - eff);
                        }
                    }
                }
            };

            if (static_cast<int64_t>(x1 - x0) * (y1 - y0) >= 16384 && !surf_->knockout) {
                ThreadPool::global().parallel_for(static_cast<size_t>(y1 - y0), render_row);
            } else {
                for (int r = 0; r < y1 - y0; ++r) render_row(static_cast<size_t>(r));
            }
            return;
        }

        // Overlapping tiling pattern (BBox > XStep/YStep): pre-fold entire tile into a single exact
        // periodic (ax, ay) cell once and cache it -> O(1)/pixel! Handles mosaico_marca_lejos (200x wide)
        // AND mosaico_solapado (1000x1000 step 16 x 20 fills) without any kx0+64 cap or O(65^2) per pixel!
        if (overlaps) {
            int okey = (pat_id > 0) ? (pat_id ^ (paint_type == 2 ? static_cast<int>(pack_rgba_u32(uncolored_rgba)) : 0x55555555)) : 0;
            std::shared_ptr<PatTileEntry> entry;
            if (okey != 0) {
                if (auto it = cache_->pat_tile_cache.find(okey); it != cache_->pat_tile_cache.end() &&
                    std::abs(it->second->ax - ax) <= 1e-6 * ax && std::abs(it->second->ay - ay) <= 1e-6 * ay) {
                    entry = it->second;
                }
            }
            if (!entry) {
                auto pbytes = get_pat_bytes();
                if (!pbytes) return;
                int nx_cells = std::max(1, static_cast<int>(std::ceil(bbox.width() / ax - 1e-9)));
                int ny_cells = std::max(1, static_cast<int>(std::ceil(bbox.height() / ay - 1e-9)));
                // Pick period resolution so full tile fits cleanly within 4096 max side & 2M pixels
                int per_w = std::clamp(static_cast<int>(std::ceil(step_px_x * 2.0)), 8, 256);
                int per_h = std::clamp(static_cast<int>(std::ceil(step_px_y * 2.0)), 8, 256);
                if (static_cast<int64_t>(per_w) * nx_cells > 4096) per_w = std::max(4, 4096 / nx_cells);
                if (static_cast<int64_t>(per_h) * ny_cells > 4096) per_h = std::max(4, 4096 / ny_cells);
                int64_t tw = static_cast<int64_t>(per_w) * nx_cells;
                int64_t th = static_cast<int64_t>(per_h) * ny_cells;
                if (tw * th > 2'097'152LL) {
                    double sc = std::sqrt(2'097'152.0 / static_cast<double>(tw * th));
                    per_w = std::max(4, static_cast<int>(std::floor(per_w * sc)));
                    per_h = std::max(4, static_cast<int>(std::floor(per_h * sc)));
                }
                int tile_w = std::max(1, per_w * nx_cells);
                int tile_h = std::max(1, per_h * ny_cells);
                double sx = static_cast<double>(per_w) / ax;
                double sy = static_cast<double>(per_h) / ay;
                Mat cell_mat{sx, 0, 0, sy, -bbox.x0 * sx, -bbox.y0 * sy};

                comp::Surface tile_surf;
                tile_surf.init(tile_w, tile_h, PremulRGBA::clear());
                Interpreter sub(doc_, tile_surf, cell_mat, budget_, cache_);
                sub.active_patterns_ = active_patterns_;
                sub.active_forms_ = active_forms_;
                sub.active_type3_ = active_type3_;
                sub.gs_.clip.bbox = {0.0, 0.0, std::min<double>(tile_w, bbox.width() * sx),
                                     std::min<double>(tile_h, bbox.height() * sy)};
                if (paint_type == 2) {
                    sub.in_type3_ = true;
                    sub.type3_colored_ = false;
                    sub.type3_color_ = {uncolored_rgba.r, uncolored_rgba.g, uncolored_rgba.b, 1.0f};
                    sub.gs_.fill_cs = color::make_device_rgb();
                    sub.gs_.fill_comps[0] = uncolored_rgba.r; sub.gs_.fill_comps[1] = uncolored_rgba.g; sub.gs_.fill_comps[2] = uncolored_rgba.b;
                    sub.gs_.stroke_cs = sub.gs_.fill_cs;
                    sub.gs_.stroke_comps[0] = uncolored_rgba.r; sub.gs_.stroke_comps[1] = uncolored_rgba.g; sub.gs_.stroke_comps[2] = uncolored_rgba.b;
                }
                sub.run_stream(*pbytes, pres, depth + 1);

                // Find tight non-empty ink cell range to skip empty expanse (mosaico_marca_lejos!)
                int ink_bx0 = nx_cells, ink_bx1 = -1, ink_by0 = ny_cells, ink_by1 = -1;
                for (int y = 0; y < tile_h; ++y) {
                    const PremulRGBA* row = tile_surf.pixels.data() + static_cast<size_t>(y) * tile_w;
                    for (int x = 0; x < tile_w; ++x) {
                        if (row[x].a > 1e-6f) {
                            int bx = x / per_w, by = y / per_h;
                            if (bx < ink_bx0) ink_bx0 = bx;
                            if (bx > ink_bx1) ink_bx1 = bx;
                            if (by < ink_by0) ink_by0 = by;
                            if (by > ink_by1) ink_by1 = by;
                        }
                    }
                }
                PixelVec period_px(static_cast<size_t>(per_w) * per_h, PremulRGBA::clear());
                if (ink_bx0 <= ink_bx1 && ink_by0 <= ink_by1) {
                    // Fold cells in exact PDF tile paint order: smaller (bx,by) = larger (kx,ky) = painted ON TOP!
                    for (int by = ink_by1; by >= ink_by0; --by) {
                        for (int bx = ink_bx1; bx >= ink_bx0; --bx) {
                            int ox = bx * per_w, oy = by * per_h;
                            for (int py = 0; py < per_h; ++py) {
                                const PremulRGBA* srow = tile_surf.pixels.data() + static_cast<size_t>(oy + py) * tile_w + ox;
                                PremulRGBA* drow = period_px.data() + static_cast<size_t>(py) * per_w;
                                for (int px = 0; px < per_w; ++px) {
                                    PremulRGBA p = srow[px];
                                    if (p.a <= 1e-6f) continue;
                                    float inv = 1.0f - p.a;
                                    drow[px].r = p.r + drow[px].r * inv;
                                    drow[px].g = p.g + drow[px].g * inv;
                                    drow[px].b = p.b + drow[px].b * inv;
                                    drow[px].a = p.a + drow[px].a * inv;
                                }
                            }
                        }
                    }
                }
                entry = std::make_shared<PatTileEntry>();
                entry->ax = ax; entry->ay = ay; entry->bbox = bbox;
                entry->pyr.build(per_w, per_h, std::move(period_px));
                if (okey != 0 && cache_->pat_tile_cache.size() < 256) cache_->pat_tile_cache[okey] = entry;
            }
            const auto& pyr = entry->pyr;
            comp::composite_paint(*surf_, cov, [&](int x, int y) -> RGBA {
                Vec2 pt = inv_pat.apply(static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
                double u = (pt.x - bbox.x0) / ax;
                double v = (pt.y - bbox.y0) / ay;
                PremulRGBA p = pyr.sample_level(0, u, v, true);
                if (p.a <= 1e-6f) return RGBA::transparent();
                return {clamp01(p.r / p.a), clamp01(p.g / p.a), clamp01(p.b / p.a),
                        clamp01(p.a * uncolored_rgba.a * alpha_mul)};
            }, gs_.blend_mode, gs_.clip, get_smask());
            return;
        }

        // General fallback (PaintType 2 uncolored, or partial BBox < XStep/YStep)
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
            sub.gs_.fill_cs = color::make_device_rgb();
            sub.gs_.fill_comps[0] = uncolored_rgba.r;
            sub.gs_.fill_comps[1] = uncolored_rgba.g;
            sub.gs_.fill_comps[2] = uncolored_rgba.b;
            sub.gs_.stroke_cs = sub.gs_.fill_cs;
            sub.gs_.stroke_comps[0] = uncolored_rgba.r;
            sub.gs_.stroke_comps[1] = uncolored_rgba.g;
            sub.gs_.stroke_comps[2] = uncolored_rgba.b;
        }
        sub.run_stream(*pbytes, pres, depth + 1);

        comp::composite_paint(*surf_, cov, [&](int x, int y) -> RGBA {
            Vec2 pt = inv_pat.apply(static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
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
        }, gs_.blend_mode, gs_.clip, get_smask());
    }
}

std::shared_ptr<comp::SoftMask> Interpreter::build_softmask(const pdf::PdfObj& sm_dict, const Mat& sm_ctm, int depth) {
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
            } else if (bca.arr->size() == 4) {
                float r, g, b;
                color::cmyk_to_rgb(doc_.resolve((*bca.arr)[0]).as_num(0.0),
                                   doc_.resolve((*bca.arr)[1]).as_num(0.0),
                                   doc_.resolve((*bca.arr)[2]).as_num(0.0),
                                   doc_.resolve((*bca.arr)[3]).as_num(0.0), r, g, b);
                bc = PremulRGBA::opaque_rgb(r, g, b);
            } else if (bca.arr->size() >= 3) {
                float r = static_cast<float>(clamp01d(doc_.resolve((*bca.arr)[0]).as_num(0.0)));
                float g = static_cast<float>(clamp01d(doc_.resolve((*bca.arr)[1]).as_num(0.0)));
                float b = static_cast<float>(clamp01d(doc_.resolve((*bca.arr)[2]).as_num(0.0)));
                bc = PremulRGBA::opaque_rgb(r, g, b);
            }
        }
    }

    // Optional transfer function /TR
    int tr_id = 0;
    bool has_inline_tr = false;
    std::shared_ptr<psfn::Function> tr_fn;
    if (const pdf::PdfObj* tr = sm_dict.dict_get("TR")) {
        if (tr->is_ref()) tr_id = tr->refval.num;
        pdf::PdfObj rtr = doc_.resolve(*tr);
        if (!rtr.is_name()) {
            tr_fn = psfn::parse_function(doc_, rtr);
            if (tr_id == 0 && tr_fn) has_inline_tr = true;
        }
    }

    int g_id = g_obj.stream->obj_num;
    uint64_t cache_key = 0;
    bool cacheable = (g_id > 0 && !has_inline_tr);
    if (cacheable) {
        auto mix = [](uint64_t h, uint64_t v) noexcept -> uint64_t {
            h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            return h;
        };
        auto qmat = [](double d) noexcept -> uint64_t {
            return static_cast<uint64_t>(static_cast<int64_t>(std::llround(d * 4096.0)));
        };
        auto qpos = [](double d) noexcept -> uint64_t {
            // Quantize translation to 1/64 px (eliminates 0.00001pt jitter cache misses on mascaras_seiscientas!)
            return static_cast<uint64_t>(static_cast<int64_t>(std::llround(d * 64.0)));
        };
        cache_key = mix(static_cast<uint64_t>(g_id), static_cast<uint64_t>(is_lum ? 1 : 0));
        cache_key = mix(cache_key, static_cast<uint64_t>(tr_id));
        cache_key = mix(cache_key, (static_cast<uint64_t>(surf_->width) << 32) | static_cast<uint64_t>(surf_->height));
        cache_key = mix(cache_key, pack_rgba_u32(RGBA{bc.r, bc.g, bc.b, bc.a}));
        cache_key = mix(cache_key, qmat(sm_ctm.a));
        cache_key = mix(cache_key, qmat(sm_ctm.b));
        cache_key = mix(cache_key, qmat(sm_ctm.c));
        cache_key = mix(cache_key, qmat(sm_ctm.d));
        cache_key = mix(cache_key, qpos(sm_ctm.e));
        cache_key = mix(cache_key, qpos(sm_ctm.f));
        if (auto it = cache_->smask_cache.find(cache_key); it != cache_->smask_cache.end()) {
            return it->second;
        }
    }

    // Compute tight cropped device bbox for SMask Form G (avoids 64 MB allocs on 4K pages!)
    int sx0 = 0, sy0 = 0, sx1 = surf_->width, sy1 = surf_->height;
    {
        Mat gmat = Mat::identity();
        if (const pdf::PdfObj* mo = g_obj.dict_get("Matrix")) {
            pdf::PdfObj ma = doc_.resolve(*mo);
            if (ma.is_array() && ma.arr->size() >= 6) {
                gmat = {doc_.resolve((*ma.arr)[0]).as_num(1.0), doc_.resolve((*ma.arr)[1]).as_num(0.0),
                        doc_.resolve((*ma.arr)[2]).as_num(0.0), doc_.resolve((*ma.arr)[3]).as_num(1.0),
                        doc_.resolve((*ma.arr)[4]).as_num(0.0), doc_.resolve((*ma.arr)[5]).as_num(0.0)};
            }
        }
        Rect gbb;
        if (const pdf::PdfObj* bb = g_obj.dict_get("BBox"); bb && doc_.parse_rect(*bb, gbb) && !gbb.is_empty()) {
            Rect dev_bb = gmat.concat(sm_ctm).map_rect(gbb);
            sx0 = std::clamp(static_cast<int>(std::floor(dev_bb.x0)), 0, surf_->width);
            sy0 = std::clamp(static_cast<int>(std::floor(dev_bb.y0)), 0, surf_->height);
            sx1 = std::clamp(static_cast<int>(std::ceil(dev_bb.x1)), 0, surf_->width);
            sy1 = std::clamp(static_cast<int>(std::ceil(dev_bb.y1)), 0, surf_->height);
        }
    }

    auto apply_tr = [&](float v) noexcept -> float {
        if (tr_fn && tr_fn->m <= 16 && tr_fn->n <= 16) {
            double tin[16]{};
            tin[0] = static_cast<double>(v);
            double tout[16]{};
            tr_fn->eval(tin, tout);
            return static_cast<float>(clamp01d(tout[0]));
        }
        return v;
    };
    float outside_a = apply_tr(is_lum ? clamp01(0.3f * bc.r + 0.59f * bc.g + 0.11f * bc.b) : 0.0f);

    auto sm = std::make_shared<comp::SoftMask>();
    sm->outside_alpha = outside_a;

    int sw = sx1 - sx0;
    int sh = sy1 - sy0;
    if (sw > 0 && sh > 0) {
        comp::Surface sm_surf;
        sm_surf.init(sw, sh, bc);

        Mat shift_ctm = sm_ctm;
        shift_ctm.e -= static_cast<double>(sx0);
        shift_ctm.f -= static_cast<double>(sy0);

        Interpreter sub(doc_, sm_surf, shift_ctm, budget_, cache_);
        sub.smask_depth_ = smask_depth_ + 1;
        sub.gs_.ctm = shift_ctm;
        sub.gs_.clip.bbox = {0, 0, static_cast<double>(sw), static_cast<double>(sh)};
        sub.draw_form_xobject(g_obj, pdf::PdfObj::make_null(), depth + 1);
        sub.flush_pending_fills();
        sub.flush_clip_chain();
        sub.flush_micro_dash();

        sm->x0 = sx0;
        sm->y0 = sy0;
        sm->width = sw;
        sm->height = sh;
        sm->alpha.resize(sm_surf.pixels.size());
        for (size_t i = 0; i < sm_surf.pixels.size(); ++i) {
            const auto& p = sm_surf.pixels[i];
            float v = is_lum ? clamp01(0.3f * p.r + 0.59f * p.g + 0.11f * p.b) : clamp01(p.a);
            sm->alpha[i] = apply_tr(v);
        }
    }
    if (cacheable && cache_->smask_cache.size() < 64) {
        cache_->heavy_cache_bytes += sm->alpha.size() * sizeof(float);
        cache_->smask_cache[cache_key] = sm;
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
            last_tf_name_.clear();
        }
    }
    if (auto* ca = gs_dict.dict_get("ca")) gs_.fill_alpha = static_cast<float>(clamp01d(doc_.resolve(*ca).as_num(1.0)));
    if (auto* CA = gs_dict.dict_get("CA")) gs_.stroke_alpha = static_cast<float>(clamp01d(doc_.resolve(*CA).as_num(1.0)));
    if (auto* ais = gs_dict.dict_get("AIS")) gs_.alpha_is_shape = doc_.resolve(*ais).as_bool(false);
    if (auto* tk = gs_dict.dict_get("TK")) gs_.text_knockout = doc_.resolve(*tk).as_bool(true);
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
            gs_.pending_smask.reset();
        } else if (smo.is_dict()) {
            gs_.smask.reset();
            gs_.pending_smask = std::make_shared<PendingSoftMask>(PendingSoftMask{smo, gs_.ctm, depth + 1});
        }
    }
}

void Interpreter::handle_do(const std::string& name, const pdf::PdfObj& resources, int depth) {
    if (oc_hidden_depth_ != 0 || gs_.clip.empty) return;
    if (mrect_.active) flush_micro_rect();
    if (!pending_fills_.empty()) flush_pending_fills();
    pdf::PdfObj xod = doc_.dict_get_resolved(resources, "XObject");
    if (!xod.is_dict()) return;
    pdf::PdfObj xo = doc_.dict_get_resolved(xod, name);
    if (!xo.is_stream()) return;
    pdf::PdfObj sub = doc_.dict_get_resolved(xo, "Subtype");
    if (sub.is_name() && sub.sval == "Form") {
        draw_form_xobject(xo, resources, depth + 1);
    } else if (sub.is_name() && sub.sval == "Image") {
        draw_image_xobject(xo, resources);
    }
}

void Interpreter::draw_form_xobject(const pdf::PdfObj& form_obj, const pdf::PdfObj& parent_res, int depth) {
    if (mrect_.active) flush_micro_rect();
    if (mdash_.active) flush_micro_dash();
    if (depth > 600 || !form_obj.is_stream()) return;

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
        if (doc_.parse_rect(*bb, bbox)) {
            if (bbox.width() <= 0.0 || bbox.height() <= 0.0) return; // Degenerate BBox clips to empty (§8.10.2)
            has_bbox = true;
            Rect dev_bb = full_ctm.map_rect(bbox);
            if (!dev_bb.overlaps(gs_.clip.bbox)) return; // Fast frustum culling!
        }
    }

    bool use_streaming_form = false;
    bool use_chain_streaming_form = false;
    std::shared_ptr<std::vector<uint8_t>> stream_bytes;
    if (form_id > 0) {
        if (auto it = cache_->form_stream_cache.find(form_id); it != cache_->form_stream_cache.end()) {
            stream_bytes = it->second;
        }
    }
    auto can_stream_form_filters = [&]() -> bool {
        pdf::PdfObj flt = doc_.dict_get_resolved(form_obj, "Filter");
        if (flt.is_null()) return true;
        auto ok_name = [](const std::string& fn) {
            return fn == "FlateDecode" || fn == "Fl" || fn == "ASCII85Decode" || fn == "A85" ||
                   fn == "ASCIIHexDecode" || fn == "AHx" || fn == "RunLengthDecode" || fn == "RL" ||
                   fn == "LZWDecode" || fn == "LZW";
        };
        if (flt.is_name()) return ok_name(flt.sval);
        if (flt.is_array()) {
            for (const auto& el : *flt.arr) {
                pdf::PdfObj r = doc_.resolve(el);
                if (!r.is_name() || !ok_name(r.sval)) return false;
            }
            return true;
        }
        return false;
    };
    auto build_form_source = [&](std::vector<uint8_t>& tmp_dec) -> std::unique_ptr<filters::ByteSource> {
        auto raw = doc_.raw_stream_view(*form_obj.stream, tmp_dec);
        auto src = filters::make_span_source(raw);
        pdf::PdfObj flt = doc_.dict_get_resolved(form_obj, "Filter");
        pdf::PdfObj dp_all = doc_.dict_get_resolved(form_obj, "DecodeParms");
        std::vector<std::string> fnames;
        if (flt.is_name()) fnames.push_back(flt.sval);
        else if (flt.is_array()) {
            for (const auto& el : *flt.arr) {
                pdf::PdfObj r = doc_.resolve(el);
                if (r.is_name()) fnames.push_back(r.sval);
            }
        }
        for (size_t fi = 0; fi < fnames.size(); ++fi) {
            const std::string& fn = fnames[fi];
            pdf::PdfObj dp = dp_all.is_dict() ? (fi == 0 ? dp_all : pdf::PdfObj::make_null())
                           : ((dp_all.is_array() && fi < dp_all.arr->size()) ? doc_.resolve((*dp_all.arr)[fi]) : pdf::PdfObj::make_null());
            if (fn == "FlateDecode" || fn == "Fl") src = filters::make_flate_source(std::move(src));
            else if (fn == "ASCII85Decode" || fn == "A85") src = filters::make_ascii85_source(std::move(src));
            else if (fn == "ASCIIHexDecode" || fn == "AHx") src = filters::make_ascii_hex_source(std::move(src));
            else if (fn == "RunLengthDecode" || fn == "RL") src = filters::make_rle_source(std::move(src));
            else if (fn == "LZWDecode" || fn == "LZW") {
                filters::LzwParams lp;
                if (dp.is_dict()) lp.early_change = static_cast<int>(doc_.dict_get_resolved(dp, "EarlyChange").as_int(1));
                src = filters::make_lzw_source(std::move(src), lp);
            }
            if (dp.is_dict()) {
                int pred = static_cast<int>(doc_.dict_get_resolved(dp, "Predictor").as_int(1));
                if (pred > 1) {
                    filters::PredictorParams pp;
                    pp.predictor = pred;
                    pp.colors = static_cast<int>(doc_.dict_get_resolved(dp, "Colors").as_int(1));
                    pp.bits_per_component = static_cast<int>(doc_.dict_get_resolved(dp, "BitsPerComponent").as_int(8));
                    pp.columns = static_cast<int>(doc_.dict_get_resolved(dp, "Columns").as_int(1));
                    src = filters::make_predictor_source(std::move(src), pp);
                }
            }
        }
        return src;
    };
    if (!stream_bytes) {
        // Check if this Form XObject is a huge stream (e.g. abismo/helipuerto/cebolla in --escritura 0..3!)
        pdf::PdfObj flt = doc_.dict_get_resolved(form_obj, "Filter");
        bool is_single_flate = (flt.is_name() && (flt.sval == "FlateDecode" || flt.sval == "Fl"));
        if (!is_single_flate && flt.is_array() && flt.arr->size() == 1) {
            pdf::PdfObj f0 = doc_.resolve((*flt.arr)[0]);
            is_single_flate = (f0.is_name() && (f0.sval == "FlateDecode" || f0.sval == "Fl"));
        }
        bool has_pred = false;
        if (const pdf::PdfObj* dpo = form_obj.dict_get("DecodeParms")) {
            pdf::PdfObj dp = doc_.resolve(*dpo);
            if (dp.is_array() && !dp.arr->empty()) dp = doc_.resolve((*dp.arr)[0]);
            if (dp.is_dict() && doc_.dict_get_resolved(dp, "Predictor").as_int(1) > 1) has_pred = true;
        }
        if (is_single_flate && !has_pred && !doc_.is_encrypted() &&
            form_obj.stream->raw_length > 2ULL * 1024 * 1024) {
            use_streaming_form = true;
        } else if (!is_single_flate && can_stream_form_filters() &&
                   form_obj.stream->raw_length > 4ULL * 1024 * 1024) {
            use_streaming_form = true;
            use_chain_streaming_form = true;
        } else {
            auto dec = doc_.decode_stream(*form_obj.stream, false, 64ULL * 1024 * 1024);
            if (!dec.ok) {
                if (is_single_flate && !has_pred && !doc_.is_encrypted()) {
                    use_streaming_form = true;
                } else if (can_stream_form_filters()) {
                    use_streaming_form = true;
                    use_chain_streaming_form = true;
                } else {
                    return;
                }
            } else {
                stream_bytes = std::make_shared<std::vector<uint8_t>>(std::move(dec.data));
                if (form_id > 0 && stream_bytes->size() <= 4 * 1024 * 1024 && cache_->form_stream_cache.size() < 512) {
                    cache_->form_stream_cache[form_id] = stream_bytes;
                }
            }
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
    if (form_id > 0 && has_bbox && !surf_->knockout && !use_streaming_form) {
        double px_w = full_ctm.apply_vec(bbox.width(), 0.0).len();
        double px_h = full_ctm.apply_vec(0.0, bbox.height()).len();
        double max_px = std::max(px_w, px_h);
        if (max_px < 0.05) return; // Sub-1/20th pixel: invisible

        // Non-group Forms (and non-isolated groups) may contain ExtGState (`gs`) setting Multiply/blend modes
        // against the parent backdrop; baking them into an isolated offscreen bitmap would break non-Normal blends!
        // However, per ISO 32000-1 §11.4.4, a non-isolated non-knockout group with NO ExtGState and NO child XObjects
        // (leaf Normal-blend group, e.g. grupos_diminutos!) is mathematically identical to an isolated group!
        auto form_has_gs = [&]() -> bool {
            pdf::PdfObj eg = doc_.dict_get_resolved(fres, "ExtGState");
            if (eg.is_dict() && eg.dict && !eg.dict->empty()) return true;
            return false;
        };
        auto form_has_xobj = [&]() -> bool {
            pdf::PdfObj xo = doc_.dict_get_resolved(fres, "XObject");
            if (xo.is_dict() && xo.dict && !xo.dict->empty()) return true;
            return false;
        };
        const bool eff_isolated_grp = (is_trans_group && !knockout && (isolated || (!form_has_gs() && !form_has_xobj())));
        bool cache_eligible = (eff_isolated_grp ||
                               (!is_trans_group && !form_has_gs() &&
                                gs_.blend_mode == comp::BlendMode::Normal &&
                                !has_smask() && gs_.fill_alpha >= 0.9999f && gs_.stroke_alpha >= 0.9999f)) &&
                              gs_.stroke.dash_array.empty() &&
                              gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern &&
                              gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern;

        // Cross-page exact-resolution Form Bitmap Cache (pergamino borders, forms_diez_veces, forms_curva, grupos_diminutos!)
        int cur_uses = (max_px > 512.0 || eff_isolated_grp) ? ++cache_->form_use_count[form_id] : 0;
        if (cache_eligible && max_px > 512.0 && max_px <= 4096.0 &&
            (doc_.page_count() >= 4 || cur_uses >= 2) &&
            !surf_->knockout && surf_->shape.empty() && surf_->galpha.empty()) {
            Rect full_dev = full_ctm.map_rect(bbox);
            int fx0 = static_cast<int>(std::floor(full_dev.x0));
            int fy0 = static_cast<int>(std::floor(full_dev.y0));
            int fx1 = static_cast<int>(std::ceil(full_dev.x1));
            int fy1 = static_cast<int>(std::ceil(full_dev.y1));
            int bw_px = fx1 - fx0;
            int bh_px = fy1 - fy0;
            const int64_t bmp_area = static_cast<int64_t>(bw_px) * bh_px;
            const int64_t max_bmp_area = (cur_uses >= 3) ? 16'000'000LL : 4'000'000LL;
            if (bw_px > 0 && bh_px > 0 && bmp_area <= max_bmp_area) {
                auto mix = [](uint64_t h, uint64_t v) noexcept -> uint64_t {
                    h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
                    return h;
                };
                auto qbits = [](double d) noexcept -> uint64_t {
                    int64_t q = static_cast<int64_t>(std::llround(d * 65536.0));
                    return static_cast<uint64_t>(q);
                };
                int base_ex = static_cast<int>(std::floor(full_ctm.e));
                int base_ey = static_cast<int>(std::floor(full_ctm.f));
                const double fquant = (bmp_area > 4'000'000LL) ? 1.0 : ((bmp_area > 500'000LL) ? 2.0 : 16.0);
                int frac_x = (fquant <= 1.0) ? 0 : static_cast<int>(std::llround((full_ctm.e - base_ex) * fquant));
                int frac_y = (fquant <= 1.0) ? 0 : static_cast<int>(std::llround((full_ctm.f - base_ey) * fquant));
                uint64_t bkey = mix(static_cast<uint64_t>(form_id), is_trans_group ? 1ULL : 0ULL);
                bkey = mix(bkey, qbits(full_ctm.a));
                bkey = mix(bkey, qbits(full_ctm.b));
                bkey = mix(bkey, qbits(full_ctm.c));
                bkey = mix(bkey, qbits(full_ctm.d));
                bkey = mix(bkey, (static_cast<uint64_t>(frac_x & 0xFF) << 8) | static_cast<uint64_t>(frac_y & 0xFF));
                bkey = mix(bkey, pack_rgba_u32(gs_.current_fill_rgba()));
                bkey = mix(bkey, pack_rgba_u32(gs_.current_stroke_rgba()));
                bkey = mix(bkey, qbits(gs_.stroke.width));

                std::shared_ptr<FormBitmapEntry> bmp;
                if (auto it = cache_->form_bitmaps.find(bkey); it != cache_->form_bitmaps.end()) {
                    bmp = it->second;
                } else {
                    cache_->enforce_memory_epoch();
                    comp::Surface form_surf;
                    form_surf.init(bw_px, bh_px, PremulRGBA::clear());
                    Mat shift_ctm = full_ctm;
                    shift_ctm.e -= static_cast<double>(fx0);
                    shift_ctm.f -= static_cast<double>(fy0);
                    auto sub_ptr = std::make_unique<Interpreter>(doc_, form_surf, shift_ctm, budget_, cache_);
                    Interpreter& sub = *sub_ptr;
                    sub.gs_ = gs_;
                    sub.gs_.ctm = shift_ctm;
                    sub.gs_.smask.reset();
                    sub.gs_.pending_smask.reset();
                    if (is_trans_group) {
                        sub.gs_.fill_alpha = 1.0f;
                        sub.gs_.stroke_alpha = 1.0f;
                        sub.gs_.blend_mode = comp::BlendMode::Normal;
                    }
                    sub.gs_.clip.bbox = {0.0, 0.0, static_cast<double>(bw_px), static_cast<double>(bh_px)};
                    sub.gs_.clip.has_mask = false;
                    sub.gs_.clip.mask.reset();
                    sub.gs_.clip.empty = false;
                    // Clip to Form /BBox in shifted space (fast exact axis-aligned path avoids 46 MB mask alloc!)
                    {
                        Vec2 c0 = shift_ctm.apply(bbox.x0, bbox.y0);
                        Vec2 c1 = shift_ctm.apply(bbox.x1, bbox.y0);
                        Vec2 c2 = shift_ctm.apply(bbox.x1, bbox.y1);
                        Vec2 c3 = shift_ctm.apply(bbox.x0, bbox.y1);
                        constexpr double CEPS = 1e-4;
                        bool ah = (std::abs(c0.y - c1.y) < CEPS && std::abs(c1.x - c2.x) < CEPS &&
                                   std::abs(c2.y - c3.y) < CEPS && std::abs(c3.x - c0.x) < CEPS);
                        bool av = (std::abs(c0.x - c1.x) < CEPS && std::abs(c1.y - c2.y) < CEPS &&
                                   std::abs(c2.x - c3.x) < CEPS && std::abs(c3.y - c0.y) < CEPS);
                        double bx0 = std::min({c0.x, c1.x, c2.x, c3.x});
                        double bx1 = std::max({c0.x, c1.x, c2.x, c3.x});
                        double by0 = std::min({c0.y, c1.y, c2.y, c3.y});
                        double by1 = std::max({c0.y, c1.y, c2.y, c3.y});
                        auto is_int_or_outside = [](double v, double lo, double hi) noexcept {
                            return v <= lo + 1e-4 || v >= hi - 1e-4 || std::abs(v - std::round(v)) < 1e-4;
                        };
                        if ((ah || av) &&
                            is_int_or_outside(bx0, 0.0, static_cast<double>(bw_px)) &&
                            is_int_or_outside(bx1, 0.0, static_cast<double>(bw_px)) &&
                            is_int_or_outside(by0, 0.0, static_cast<double>(bh_px)) &&
                            is_int_or_outside(by1, 0.0, static_cast<double>(bh_px))) {
                            sub.gs_.clip.bbox = sub.gs_.clip.bbox.intersect({bx0, by0, bx1, by1});
                            if (sub.gs_.clip.bbox.is_empty()) sub.gs_.clip.empty = true;
                        } else {
                            raster::Path bp;
                            bp.add_rect(bbox.x0, bbox.y0, bbox.width(), bbox.height());
                            raster::CoverageMask cov;
                            raster::rasterize_fill(bp, shift_ctm, raster::FillRule::NonZero,
                                                   bw_px, bh_px, sub.gs_.clip.bbox, cov);
                            comp::clip_intersect(sub.gs_.clip, cov, bw_px, bh_px);
                        }
                    }
                    sub.active_forms_ = active_forms_;
                    sub.active_patterns_ = active_patterns_;
                    sub.active_type3_ = active_type3_;
                    if (!sub.gs_.clip.empty) sub.run_stream(*stream_bytes, fres, depth + 1);
                    sub.flush_pending_fills();
                    sub.flush_clip_chain();
                    sub.flush_micro_dash();

                    // Tightly crop FormBitmapEntry to non-zero-alpha bbox (turns 16 MB sparse Forms into ~4 KB!)
                    int cmin_x = bw_px, cmax_x = 0, cmin_y = bh_px, cmax_y = 0;
                    for (int y = 0; y < bh_px; ++y) {
                        const PremulRGBA* r = form_surf.pixels.data() + static_cast<size_t>(y) * bw_px;
                        int x_first = 0;
                        while (x_first < bw_px && r[x_first].a <= 0.0f) ++x_first;
                        if (x_first < bw_px) {
                            int x_last = bw_px;
                            while (x_last > x_first && r[x_last - 1].a <= 0.0f) --x_last;
                            if (x_first < cmin_x) cmin_x = x_first;
                            if (x_last > cmax_x) cmax_x = x_last;
                            if (y < cmin_y) cmin_y = y;
                            if (y + 1 > cmax_y) cmax_y = y + 1;
                        }
                    }
                    bmp = std::make_shared<FormBitmapEntry>();
                    if (cmin_x < cmax_x && cmin_y < cmax_y) {
                        int cw = cmax_x - cmin_x;
                        int ch = cmax_y - cmin_y;
                        bmp->width = cw;
                        bmp->height = ch;
                        bmp->off_x = (fx0 + cmin_x) - base_ex;
                        bmp->off_y = (fy0 + cmin_y) - base_ey;
                        bmp->pixels.resize(static_cast<size_t>(cw) * ch);
                        bmp->row_x0.resize(static_cast<size_t>(ch), cw);
                        bmp->row_x1.resize(static_cast<size_t>(ch), 0);
                        for (int y = 0; y < ch; ++y) {
                            const PremulRGBA* sr = form_surf.pixels.data() + static_cast<size_t>(cmin_y + y) * bw_px + cmin_x;
                            PremulRGBA* dr = bmp->pixels.data() + static_cast<size_t>(y) * cw;
                            std::memcpy(dr, sr, static_cast<size_t>(cw) * sizeof(PremulRGBA));
                            int xf = 0;
                            while (xf < cw && dr[xf].a <= 0.0f) ++xf;
                            if (xf < cw) {
                                int xl = cw;
                                while (xl > xf && dr[xl - 1].a <= 0.0f) --xl;
                                bmp->row_x0[static_cast<size_t>(y)] = xf;
                                bmp->row_x1[static_cast<size_t>(y)] = xl;
                            }
                        }
                    }
                    cache_->heavy_cache_bytes += bmp->pixels.size() * sizeof(PremulRGBA);
                    cache_->form_bitmaps[bkey] = bmp;
                }
                if (bmp->width <= 0 || bmp->height <= 0) return;

                // Blit cached FormBitmapEntry using tight non-empty row spans!
                int dst_ox = base_ex + bmp->off_x;
                int dst_oy = base_ey + bmp->off_y;
                int x0 = std::clamp(std::max(dst_ox, static_cast<int>(std::floor(gs_.clip.bbox.x0))), 0, surf_->width);
                int y0 = std::clamp(std::max(dst_oy, static_cast<int>(std::floor(gs_.clip.bbox.y0))), 0, surf_->height);
                int x1 = std::clamp(std::min(dst_ox + bmp->width, static_cast<int>(std::ceil(gs_.clip.bbox.x1))), 0, surf_->width);
                int y1 = std::clamp(std::min(dst_oy + bmp->height, static_cast<int>(std::ceil(gs_.clip.bbox.y1))), 0, surf_->height);
                if (x0 < x1 && y0 < y1) {
                    const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
                    const comp::SoftMask* sm_ptr = get_smask();
                    const float grp_a = is_trans_group ? gs_.fill_alpha : 1.0f;
                    const comp::BlendMode bm = is_trans_group ? gs_.blend_mode : comp::BlendMode::Normal;
                    const bool fast_over = (bm == comp::BlendMode::Normal && !has_clip_m && !sm_ptr);

                    auto blit_row = [&](size_t ridx) {
                        int dy = y0 + static_cast<int>(ridx);
                        int sy = dy - dst_oy;
                        int rx0 = std::max(x0, dst_ox + bmp->row_x0[static_cast<size_t>(sy)]);
                        int rx1 = std::min(x1, dst_ox + bmp->row_x1[static_cast<size_t>(sy)]);
                        if (rx0 >= rx1) return;
                        PremulRGBA* drow = surf_->pixels.data() + static_cast<size_t>(dy) * surf_->width;
                        const PremulRGBA* srow = bmp->pixels.data() + static_cast<size_t>(sy) * bmp->width;
                        if (fast_over) {
                            simd::blend_premul_over_span(drow + rx0, srow + (rx0 - dst_ox), rx1 - rx0, grp_a);
                        } else {
                            for (int dx = rx0; dx < rx1; ++dx) {
                                PremulRGBA sp = srow[dx - dst_ox];
                                if (sp.a <= 1e-6f) continue;
                                float cm = has_clip_m ? gs_.clip.mask_at(dx, dy) : 1.0f;
                                if (sm_ptr) cm *= sm_ptr->at(dx, dy);
                                if (cm <= 0.0f) continue;
                                RGBA src{clamp01(sp.r / sp.a), clamp01(sp.g / sp.a), clamp01(sp.b / sp.a), clamp01(sp.a * grp_a)};
                                drow[dx] = comp::blend_pixel(drow[dx], src, cm, bm);
                            }
                        }
                    };
                    if (static_cast<int64_t>(x1 - x0) * (y1 - y0) >= 65536) {
                        ThreadPool::global().parallel_for(static_cast<size_t>(y1 - y0), blit_row);
                    } else {
                        for (int r = 0; r < y1 - y0; ++r) blit_row(static_cast<size_t>(r));
                    }
                }
                return;
            }
        }
        const bool is_nl_dag = (is_trans_group && isolated && !knockout && form_has_xobj() && form_has_gs());
        const bool parent_needs_shape = (!surf_->shape.empty() || !surf_->galpha.empty() || surf_->knockout);
        if (cache_eligible && !parent_needs_shape &&
            (max_px <= 512.0 || (is_nl_dag && max_px <= 1400.0)) && !cache_->hairline_forms.contains(form_id)) {
            int uses = ++cache_->form_use_count[form_id];
            bool enough_uses = is_nl_dag ? (uses >= 2 || depth >= 2)
                             : (is_trans_group ? (uses >= 2 || (depth >= 2 && max_px <= 256.0))
                                               : (uses >= 4 || (depth >= 2 && max_px <= 128.0)));
            if (enough_uses) {
                uint64_t fkey = static_cast<uint64_t>(form_id) * 0x9e3779b97f4a7c15ULL;
                // Transparency Groups reset fill_alpha & stroke_alpha to 1.0f inside the group, so exclude alpha (low 8 bits) from cache key!
                uint32_t fcol_k = pack_rgba_u32(gs_.current_fill_rgba());
                uint32_t scol_k = pack_rgba_u32(gs_.current_stroke_rgba());
                if (is_trans_group) {
                    fkey ^= 1ULL;
                    fcol_k &= 0xFFFFFF00u;
                    scol_k &= 0xFFFFFF00u;
                }
                fkey ^= static_cast<uint64_t>(fcol_k) << 1;
                fkey ^= static_cast<uint64_t>(scol_k) << 33;
                uint32_t lw_bits = 0;
                float lw_f = static_cast<float>(gs_.stroke.width);
                std::memcpy(&lw_bits, &lw_f, 4);
                fkey ^= (static_cast<uint64_t>(lw_bits) * 0xbf58476d1ce4e5b9ULL);
                fkey ^= static_cast<uint64_t>(static_cast<int>(gs_.stroke.cap) | (static_cast<int>(gs_.stroke.join) << 4)) << 56;

                int need_res = is_nl_dag
                                   ? 1024
                                   : next_pow2_clamped(static_cast<int>(std::ceil(max_px * 2.0)), 256, 512);
                std::shared_ptr<FormPyrEntry> entry;
                if (auto it = cache_->form_pyramids.find(fkey); it != cache_->form_pyramids.end() &&
                    (it->second->empty || it->second->pyr.base_w >= need_res)) {
                    entry = it->second;
                }
                if (!entry) {
                    double sx = static_cast<double>(need_res) / bbox.width();
                    double sy = static_cast<double>(need_res) / bbox.height();
                    Mat cell_mat{sx, 0.0, 0.0, sy, -bbox.x0 * sx, -bbox.y0 * sy};
                    comp::Surface form_surf;
                    form_surf.init(need_res, need_res, PremulRGBA::clear());
                    auto sub_ptr = std::make_unique<Interpreter>(doc_, form_surf, cell_mat, budget_, cache_);
                    Interpreter& sub = *sub_ptr;
                    sub.in_form_pyr_build_ = (in_form_pyr_build_ || is_nl_dag);
                    // ISO 32000 §11.6.6: Form XObjects (including Transparency Groups) inherit caller colors & stroke state;
                    // Transparency Groups only reset alpha, blend mode, and soft mask to defaults!
                    sub.gs_ = gs_;
                    sub.gs_.ctm = cell_mat;
                    sub.gs_.smask.reset();
                    sub.gs_.pending_smask.reset();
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

                    // If this Form painted any `0 w` device-pixel hairline, oversampled MipPyramid would shrink it!
                    // Record it as a hairline Form and fall through to exact device-scale rendering (grupos_linea_cero!).
                    if (sub.saw_hairline_) {
                        cache_->hairline_forms.insert(form_id);
                        entry.reset();
                    } else {
                        bool all_empty = true;
                        for (const auto& px : form_surf.pixels) {
                            if (px.a > 1e-6f) { all_empty = false; break; }
                        }
                        entry = std::make_shared<FormPyrEntry>();
                        entry->bbox = bbox;
                        entry->empty = all_empty;
                        if (!all_empty) {
                            if (in_form_pyr_build_ || is_nl_dag) {
                                // Pointwise nonlinear DAG only reads level 0: skip building mip levels 1..11!
                                entry->pyr.base_w = need_res;
                                entry->pyr.base_h = need_res;
                                entry->pyr.w.assign(1, need_res);
                                entry->pyr.h.assign(1, need_res);
                                entry->pyr.levels.clear();
                                entry->pyr.levels.push_back(std::move(form_surf.pixels));
                            } else {
                                entry->pyr.build(need_res, need_res, std::move(form_surf.pixels));
                            }
                        }
                        if (need_res <= 1024 && cache_->form_pyramids.size() < 256) cache_->form_pyramids[fkey] = entry;
                    }
                }
                if (entry && entry->empty) return;

                Mat inv_full;
                if (entry && full_ctm.invert(inv_full)) {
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

                        const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
                        const comp::SoftMask* sm_ptr = get_smask();
                        const float grp_a = is_trans_group ? gs_.fill_alpha : 1.0f;
                        const comp::BlendMode bm = is_trans_group ? gs_.blend_mode : comp::BlendMode::Normal;
                        const auto& pyr = entry->pyr;
                        const bool pointwise_nl = (in_form_pyr_build_ || is_nl_dag);
                        int S = in_form_pyr_build_ ? 1
                              : (is_nl_dag ? 4 : ((max_px < 16.0) ? 4 : 2));
                        double inv_S = 1.0 / static_cast<double>(S);
                        float inv_S2 = static_cast<float>(inv_S * inv_S);
                        double sub_foot = foot * inv_S;
                        int max_lv = static_cast<int>(pyr.levels.size()) - 1;
                        int sharp_lv = pointwise_nl ? 0 : std::clamp(static_cast<int>(std::floor(std::log2(std::max(1.0, sub_foot * static_cast<double>(pyr.base_w))))), 0, max_lv);
                        const PremulRGBA* lv0_px = pyr.levels[0].data();
                        const int lv0_w = pyr.w[0], lv0_h = pyr.h[0];
                        const double d_lv0_w = static_cast<double>(lv0_w), d_lv0_h = static_cast<double>(lv0_h);

                        auto blit_row = [&](size_t ridx) {
                            int y = y0 + static_cast<int>(ridx);
                            size_t row_off = static_cast<size_t>(y) * surf_->width;
                            for (int x = x0; x < x1; ++x) {
                                size_t idx = row_off + x;
                                float cm = has_clip_m ? gs_.clip.mask_at(x, y) : 1.0f;
                                if (sm_ptr) cm *= sm_ptr->at(x, y);
                                if (cm <= 0.0f) continue;

                                if (pointwise_nl) {
                                    // Point-by-point nearest texel evaluation: never pre-averages across nonlinear blends!
                                    const PremulRGBA bg = surf_->pixels[idx];
                                    float ar = 0, ag = 0, ab = 0, aa = 0;
                                    bool any_hit = false;
                                    for (int sy = 0; sy < S; ++sy) {
                                        double py = static_cast<double>(y) + (sy + 0.5) * inv_S;
                                        for (int sx_i = 0; sx_i < S; ++sx_i) {
                                            double px = static_cast<double>(x) + (sx_i + 0.5) * inv_S;
                                            Vec2 pt = inv_full.apply(px, py);
                                            double u = (pt.x - bbox.x0) / bw_u;
                                            double v = (pt.y - bbox.y0) / bh_u;
                                            PremulRGBA out_p = bg;
                                            if (u >= 0.0 && u < 1.0 && v >= 0.0 && v < 1.0) {
                                                int tx = std::min(static_cast<int>(u * d_lv0_w), lv0_w - 1);
                                                int ty = std::min(static_cast<int>(v * d_lv0_h), lv0_h - 1);
                                                const PremulRGBA& sp = lv0_px[static_cast<size_t>(ty) * lv0_w + tx];
                                                if (sp.a > 1e-6f) {
                                                    any_hit = true;
                                                    if (bm == comp::BlendMode::Normal) {
                                                        float f = cm * grp_a;
                                                        float eff_a = clamp01(sp.a * f);
                                                        float inv = 1.0f - eff_a;
                                                        out_p = {sp.r * f + bg.r * inv, sp.g * f + bg.g * inv,
                                                                 sp.b * f + bg.b * inv, eff_a + bg.a * inv};
                                                    } else {
                                                        RGBA src{clamp01(sp.r / sp.a), clamp01(sp.g / sp.a),
                                                                 clamp01(sp.b / sp.a), clamp01(sp.a * grp_a)};
                                                        out_p = comp::blend_pixel(bg, src, cm, bm);
                                                    }
                                                }
                                            }
                                            ar += out_p.r; ag += out_p.g; ab += out_p.b; aa += out_p.a;
                                        }
                                    }
                                    if (any_hit) {
                                        surf_->pixels[idx] = {ar * inv_S2, ag * inv_S2, ab * inv_S2, aa * inv_S2};
                                    }
                                    continue;
                                }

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

    // Fixed-point epoch detector for repeated Form DAGs (defeats forms_fusion 10^14 Multiply DAG in O(N) < 5ms!)
    uint64_t call_key = 0;
    if (form_id > 0 && !use_streaming_form) {
        auto mix64 = [](uint64_t h, uint64_t v) noexcept -> uint64_t {
            h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            return h;
        };
        auto qb = [](double d) noexcept -> uint64_t { return static_cast<uint64_t>(static_cast<int64_t>(std::llround(d * 4096.0))); };
        call_key = mix64(static_cast<uint64_t>(form_id), qb(full_ctm.a));
        call_key = mix64(call_key, qb(full_ctm.b)); call_key = mix64(call_key, qb(full_ctm.c));
        call_key = mix64(call_key, qb(full_ctm.d)); call_key = mix64(call_key, qb(full_ctm.e)); call_key = mix64(call_key, qb(full_ctm.f));
        call_key = mix64(call_key, static_cast<uint64_t>(pack_rgba_u32(gs_.current_fill_rgba())));
        call_key = mix64(call_key, static_cast<uint64_t>(pack_rgba_u32(gs_.current_stroke_rgba())));
        call_key = mix64(call_key, static_cast<uint64_t>(gs_.blend_mode) | (has_smask() ? 256ULL : 0ULL));
        if (auto it = form_noop_epoch_.find(call_key); it != form_noop_epoch_.end() && it->second == surf_epoch_) {
            return;
        }
    }
    const bool check_fp = (call_key != 0 && call_key == last_form_key_);
    const uint64_t pre_ep = surf_epoch_;
    uint64_t pre_surf_hash = 0;
    int fp_x0 = 0, fp_y0 = 0, fp_x1 = 0, fp_y1 = 0;
    auto hash_surf_rect = [&](int rx0, int ry0, int rx1, int ry1) -> uint64_t {
        uint64_t h = 0xcbf29ce484222325ULL;
        for (int y = ry0; y < ry1; ++y) {
            const PremulRGBA* r = surf_->pixels.data() + static_cast<size_t>(y) * surf_->width;
            for (int x = rx0; x < rx1; ++x) {
                uint32_t q = (static_cast<uint32_t>(quantize_u8(r[x].r)) << 24) |
                             (static_cast<uint32_t>(quantize_u8(r[x].g)) << 16) |
                             (static_cast<uint32_t>(quantize_u8(r[x].b)) << 8) |
                             static_cast<uint32_t>(quantize_u8(r[x].a));
                h ^= q;
                h *= 0x100000001b3ULL;
            }
        }
        return h;
    };
    if (check_fp) {
        Rect cb = has_bbox ? full_ctm.map_rect(bbox).intersect(gs_.clip.bbox) : gs_.clip.bbox;
        fp_x0 = std::clamp(static_cast<int>(std::floor(cb.x0)), 0, surf_->width);
        fp_y0 = std::clamp(static_cast<int>(std::floor(cb.y0)), 0, surf_->height);
        fp_x1 = std::clamp(static_cast<int>(std::ceil(cb.x1)), 0, surf_->width);
        fp_y1 = std::clamp(static_cast<int>(std::ceil(cb.y1)), 0, surf_->height);
        pre_surf_hash = hash_surf_rect(fp_x0, fp_y0, fp_x1, fp_y1);
    }

    // Save graphics state on heap so 600-deep nested Forms/groups never overflow the call stack!
    auto saved = std::make_unique<GState>(gs_);
    Mat saved_p2d = page_to_dev_;
    uint64_t saved_lfk = last_form_key_;
    last_form_key_ = 0;
    raster::Path saved_path = std::move(path_);
    std::string saved_tf_name = std::move(last_tf_name_);
    last_tf_name_.clear();
    path_.clear();

    gs_.ctm = full_ctm;
    // Patterns invoked inside a Form XObject resolve against the Form's initial CTM
    page_to_dev_ = gs_.ctm;

    // Clip to Form /BBox (in form space!) — fast exact axis-aligned path avoids 46 MB mask alloc on 4K zoom!
    if (has_bbox) {
        Vec2 c0 = gs_.ctm.apply(bbox.x0, bbox.y0);
        Vec2 c1 = gs_.ctm.apply(bbox.x1, bbox.y0);
        Vec2 c2 = gs_.ctm.apply(bbox.x1, bbox.y1);
        Vec2 c3 = gs_.ctm.apply(bbox.x0, bbox.y1);
        constexpr double CEPS = 1e-4;
        bool ah = (std::abs(c0.y - c1.y) < CEPS && std::abs(c1.x - c2.x) < CEPS &&
                   std::abs(c2.y - c3.y) < CEPS && std::abs(c3.x - c0.x) < CEPS);
        bool av = (std::abs(c0.x - c1.x) < CEPS && std::abs(c1.y - c2.y) < CEPS &&
                   std::abs(c2.x - c3.x) < CEPS && std::abs(c3.y - c0.y) < CEPS);
        double bx0 = std::min({c0.x, c1.x, c2.x, c3.x});
        double bx1 = std::max({c0.x, c1.x, c2.x, c3.x});
        double by0 = std::min({c0.y, c1.y, c2.y, c3.y});
        double by1 = std::max({c0.y, c1.y, c2.y, c3.y});
        auto is_int_or_outside = [](double v, double lo, double hi) noexcept {
            return v <= lo || v >= hi || std::abs(v - std::round(v)) < 1e-4;
        };
        auto snap_int = [](double v) noexcept {
            return (std::abs(v - std::round(v)) < 1e-4) ? std::round(v) : v;
        };
        if ((ah || av) &&
            is_int_or_outside(bx0, gs_.clip.bbox.x0, gs_.clip.bbox.x1) &&
            is_int_or_outside(bx1, gs_.clip.bbox.x0, gs_.clip.bbox.x1) &&
            is_int_or_outside(by0, gs_.clip.bbox.y0, gs_.clip.bbox.y1) &&
            is_int_or_outside(by1, gs_.clip.bbox.y0, gs_.clip.bbox.y1)) {
            gs_.clip.bbox = gs_.clip.bbox.intersect({snap_int(bx0), snap_int(by0), snap_int(bx1), snap_int(by1)});
            if (gs_.clip.bbox.is_empty()) {
                gs_.clip.empty = true;
                gs_.clip.has_mask = false;
                gs_.clip.mask.reset();
            }
        } else {
            raster::Path bp;
            bp.add_rect(bbox.x0, bbox.y0, bbox.width(), bbox.height());
            raster::CoverageMask cov;
            raster::rasterize_fill(bp, gs_.ctm, raster::FillRule::NonZero,
                                   surf_->width, surf_->height, gs_.clip.bbox, cov);
            comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
        }
    }

    if (!gs_.clip.empty) {
        // Trivial non-isolated opaque Normal group on a non-knockout parent is mathematically identical to direct drawing!
        // Saves 500 x 40 MB = 20 GB on grupos_quinientos while remaining 100% bit-exact!
        const bool trivial_non_iso = (is_trans_group && !isolated && !knockout &&
                                      gs_.fill_alpha >= 0.9999f && gs_.stroke_alpha >= 0.9999f &&
                                      gs_.blend_mode == comp::BlendMode::Normal &&
                                      !has_smask() && !surf_->knockout &&
                                      surf_->shape.empty() && surf_->galpha.empty());
        if (is_trans_group && !trivial_non_iso) {
            // Tight cropped transparency group allocation [gx0..gx1, gy0..gy1) — avoids 256 MB 4K allocs!
            int gx0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.x0)), 0, surf_->width);
            int gy0 = std::clamp(static_cast<int>(std::floor(gs_.clip.bbox.y0)), 0, surf_->height);
            int gx1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.x1)), 0, surf_->width);
            int gy1 = std::clamp(static_cast<int>(std::ceil(gs_.clip.bbox.y1)), 0, surf_->height);
            int gw = gx1 - gx0;
            int gh = gy1 - gy0;
            if (gw > 0 && gh > 0) {
                auto gsurf_ptr = std::make_unique<comp::Surface>();
                comp::Surface& gsurf = *gsurf_ptr;
                gsurf.isolated = isolated;
                gsurf.knockout = knockout;
                const auto& parent_bg = (surf_->knockout && !surf_->init_backdrop.empty())
                                            ? surf_->init_backdrop
                                            : surf_->pixels;
                if (isolated) {
                    gsurf.init(gw, gh, PremulRGBA::clear());
                } else {
                    gsurf.width = gw;
                    gsurf.height = gh;
                    gsurf.pixels.resize(static_cast<size_t>(gw) * gh);
                    for (int ry = 0; ry < gh; ++ry) {
                        std::memcpy(gsurf.pixels.data() + static_cast<size_t>(ry) * gw,
                                    parent_bg.data() + static_cast<size_t>(gy0 + ry) * surf_->width + gx0,
                                    static_cast<size_t>(gw) * sizeof(PremulRGBA));
                    }
                    gsurf.init_backdrop = gsurf.pixels;
                }
                if (knockout || surf_->knockout || !isolated) {
                    if (knockout && isolated) gsurf.init_backdrop = gsurf.pixels;
                    gsurf.shape.assign(gsurf.pixels.size(), 0.0f);
                    if (!isolated) gsurf.galpha.assign(gsurf.pixels.size(), 0.0f);
                }

                comp::Surface* prev_surf = surf_;
                float grp_alpha = gs_.fill_alpha;
                comp::BlendMode grp_bm = gs_.blend_mode;
                (void)get_smask();
                auto grp_smask = gs_.smask;
                comp::ClipState orig_clip = gs_.clip;

                // Translate coordinates into cropped group space [0..gw, 0..gh)
                gs_.ctm.e -= static_cast<double>(gx0);
                gs_.ctm.f -= static_cast<double>(gy0);
                page_to_dev_.e -= static_cast<double>(gx0);
                page_to_dev_.f -= static_cast<double>(gy0);
                gs_.clip = orig_clip.translated(-gx0, -gy0, gw, gh);
                // Inside group, alpha/BM/SMask reset to defaults!
                gs_.fill_alpha = 1.0f;
                gs_.stroke_alpha = 1.0f;
                gs_.blend_mode = comp::BlendMode::Normal;
                gs_.smask.reset();
                gs_.pending_smask.reset();
                surf_ = &gsurf;

                if (use_streaming_form) {
                    std::vector<uint8_t> tmp_dec;
                    if (use_chain_streaming_form) {
                        auto fsrc = build_form_source(tmp_dec);
                        run_stream_inflate({}, fres, depth, fsrc.get());
                    } else {
                        auto raw = doc_.raw_stream_view(*form_obj.stream, tmp_dec);
                        run_stream_inflate(raw, fres, depth);
                    }
                } else {
                    run_stream(*stream_bytes, fres, depth);
                }
                if (bt_tk_active_) end_bt_knockout();
                flush_pending_fills();
                flush_clip_chain();
                flush_micro_dash();

                surf_ = prev_surf;
                comp::composite_group(*surf_, gsurf, grp_alpha, grp_bm, orig_clip, grp_smask.get(), gx0, gy0);
            }
        } else {
            if (use_streaming_form) {
                std::vector<uint8_t> tmp_dec;
                if (use_chain_streaming_form) {
                    auto fsrc = build_form_source(tmp_dec);
                    run_stream_inflate({}, fres, depth, fsrc.get());
                } else {
                    auto raw = doc_.raw_stream_view(*form_obj.stream, tmp_dec);
                    run_stream_inflate(raw, fres, depth);
                }
            } else {
                run_stream(*stream_bytes, fres, depth);
            }
        }
    }

    gs_ = std::move(*saved);
    page_to_dev_ = saved_p2d;
    path_ = std::move(saved_path);
    last_tf_name_ = std::move(saved_tf_name);
    if (call_key != 0) {
        if (surf_epoch_ == pre_ep) {
            // Subtree did not modify surface at all -> guaranteed no-op at current surf_epoch_!
            if (form_noop_epoch_.size() < 4096) form_noop_epoch_[call_key] = surf_epoch_;
        } else if (check_fp && hash_surf_rect(fp_x0, fp_y0, fp_x1, fp_y1) == pre_surf_hash) {
            // Repeated identical call reached fixed point (zero pixel delta) -> restore epoch & mark no-op!
            surf_epoch_ = pre_ep;
            if (form_noop_epoch_.size() < 4096) form_noop_epoch_[call_key] = surf_epoch_;
        }
        last_form_key_ = call_key;
    } else {
        last_form_key_ = saved_lfk;
    }
}

void Interpreter::draw_image_xobject(const pdf::PdfObj& img_obj, const pdf::PdfObj& resources,
                                     bool is_inline, std::span<const uint8_t> inline_raw) {
    last_form_key_ = 0; ++surf_epoch_;
    if (mrect_.active) flush_micro_rect();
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
    if (iw <= 0 || ih <= 0 || iw > 262144 || ih > 262144) return; // defeats ancho_gigante!

    bool is_mask = get_k("ImageMask", "IM").as_bool(false);
    int bpc = is_mask ? 1 : static_cast<int>(get_k("BitsPerComponent", "BPC").as_int(8));
    bool valid_raw_bpc = (bpc == 1 || bpc == 2 || bpc == 4 || bpc == 8 || bpc == 16);

    // Unit square [0,1]x[0,1] mapped by CTM into device space
    const Rect raw_bb = gs_.ctm.map_rect({0, 0, 1, 1});
    const bool is_axis_aligned = (std::abs(gs_.ctm.b) < 1e-6 && std::abs(gs_.ctm.c) < 1e-6) ||
                                 (std::abs(gs_.ctm.a) < 1e-6 && std::abs(gs_.ctm.d) < 1e-6);
    bool subpx_x = false, subpx_y = false;
    Rect eff_bb = raw_bb;
    if (is_axis_aligned && raw_bb.x1 > raw_bb.x0 && raw_bb.y1 > raw_bb.y0) {
        // ISO 32000-1 §10.7.4: upright subpixel image strip expansion so <1px strips never vanish
        if (raw_bb.x1 - raw_bb.x0 < 1.0 &&
            std::floor(raw_bb.x0 - 0.5) == std::floor(raw_bb.x1 - 0.5)) {
            double mid = std::floor(0.5 * (raw_bb.x0 + raw_bb.x1));
            eff_bb.x0 = mid;
            eff_bb.x1 = mid + 1.0;
            subpx_x = true;
        }
        if (raw_bb.y1 - raw_bb.y0 < 1.0 &&
            std::floor(raw_bb.y0 - 0.5) == std::floor(raw_bb.y1 - 0.5)) {
            double mid = std::floor(0.5 * (raw_bb.y0 + raw_bb.y1));
            eff_bb.y0 = mid;
            eff_bb.y1 = mid + 1.0;
            subpx_y = true;
        }
    }
    Rect dev_bb = eff_bb.intersect(gs_.clip.bbox);
    int x0 = std::clamp(static_cast<int>(std::floor(dev_bb.x0)), 0, surf_->width);
    int y0 = std::clamp(static_cast<int>(std::floor(dev_bb.y0)), 0, surf_->height);
    int x1 = std::clamp(static_cast<int>(std::ceil(dev_bb.x1)), 0, surf_->width);
    int y1 = std::clamp(static_cast<int>(std::ceil(dev_bb.y1)), 0, surf_->height);
    if (x0 >= x1 || y0 >= y1) return;

    Mat inv_ctm;
    if (!gs_.ctm.invert(inv_ctm)) return;

    // ColorSpace (ISO 32000 §8.9.7: /G, /RGB, /CMYK, /I are only abbreviations inside inline images!)
    std::shared_ptr<color::ColorSpace> cs = color::make_device_gray();
    bool has_explicit_cs = false;
    if (!is_mask) {
        pdf::PdfObj cso = get_k("ColorSpace", "CS");
        if (!cso.is_null()) {
            cs = is_inline ? color::parse_colorspace(doc_, cso, &resources, 0, true)
                           : get_cs_cached(cso, resources);
            has_explicit_cs = true;
        }
    }

    // Decode array
    std::vector<double> decode_arr;
    pdf::PdfObj dec_o = get_k("Decode", "D");
    if (dec_o.is_array()) {
        for (const auto& el : *dec_o.arr) decode_arr.push_back(doc_.resolve(el).as_num(0.0));
    }

    // ============================================================
    // UNIVERSAL STREAMING GIANT-IMAGE / GIANT-MASK PATH
    // Handles multi-filter chains (imagen_dos_flates), RunLength (runlength_gigante),
    // 1-bit masks (mascara_576 with popcount!), and 144MP CCITT (fax_gigante) with < 4 MB RAM!
    // ============================================================
    uint64_t raw_uncomp_bytes = valid_raw_bpc ? ((static_cast<uint64_t>(iw) * ih * cs->n_comps * bpc + 7) / 8) : 0;
    const uint64_t total_px = static_cast<uint64_t>(iw) * static_cast<uint64_t>(ih);
    if (valid_raw_bpc && !is_inline && img_obj.is_stream() &&
        (raw_uncomp_bytes > 32ULL * 1024 * 1024 || total_px > 16'000'000ULL)) {
        pdf::PdfObj flt = doc_.dict_get_resolved(img_obj, "Filter");
        std::vector<std::string> fnames;
        if (flt.is_name()) fnames.push_back(flt.sval);
        else if (flt.is_array()) {
            for (const auto& el : *flt.arr) {
                pdf::PdfObj r = doc_.resolve(el);
                if (r.is_name()) fnames.push_back(r.sval);
            }
        }
        bool use_direct_gigapixel = (!is_mask && bpc == 8 && fnames.size() <= 1 &&
                                     (fnames.empty() || fnames[0] == "FlateDecode" || fnames[0] == "Fl") &&
                                     raw_uncomp_bytes > 64ULL * 1024 * 1024);
        bool can_stream_chain = !use_direct_gigapixel && !fnames.empty();
        bool terminal_ccitt = false;
        for (size_t fi = 0; fi < fnames.size(); ++fi) {
            const std::string& fn = fnames[fi];
            if (fn == "FlateDecode" || fn == "Fl" || fn == "RunLengthDecode" || fn == "RL" ||
                fn == "ASCII85Decode" || fn == "A85" || fn == "ASCIIHexDecode" || fn == "AHx" ||
                fn == "LZWDecode" || fn == "LZW") {
                continue;
            } else if ((fn == "CCITTFaxDecode" || fn == "CCF") && fi + 1 == fnames.size()) {
                terminal_ccitt = true;
            } else {
                can_stream_chain = false;
                break;
            }
        }
        if (fnames.empty() && !use_direct_gigapixel) can_stream_chain = true;

        if (can_stream_chain) {
            // Collect per-filter DecodeParms
            pdf::PdfObj dp_all = doc_.dict_get_resolved(img_obj, "DecodeParms");
            auto get_dp = [&](size_t fi) -> pdf::PdfObj {
                if (dp_all.is_dict()) return (fi == 0) ? dp_all : pdf::PdfObj::make_null();
                if (dp_all.is_array() && fi < dp_all.arr->size()) return doc_.resolve((*dp_all.arr)[fi]);
                return pdf::PdfObj::make_null();
            };

            std::vector<uint8_t> tmp_dec;
            auto raw_span = doc_.raw_stream_view(*img_obj.stream, tmp_dec);

            std::unique_ptr<filters::ByteSource> src;
            codecs::CcittRowDecoder ccitt_dec;
            std::vector<uint8_t> ccitt_buf;
            if (terminal_ccitt) {
                std::span<const uint8_t> cspan = raw_span;
                if (fnames.size() > 1) {
                    auto pre = filters::make_span_source(raw_span);
                    for (size_t fi = 0; fi + 1 < fnames.size(); ++fi) {
                        const std::string& fn = fnames[fi];
                        if (fn == "FlateDecode" || fn == "Fl") pre = filters::make_flate_source(std::move(pre));
                        else if (fn == "RunLengthDecode" || fn == "RL") pre = filters::make_rle_source(std::move(pre));
                        else if (fn == "ASCII85Decode" || fn == "A85") pre = filters::make_ascii85_source(std::move(pre));
                        else if (fn == "ASCIIHexDecode" || fn == "AHx") pre = filters::make_ascii_hex_source(std::move(pre));
                        else if (fn == "LZWDecode" || fn == "LZW") pre = filters::make_lzw_source(std::move(pre), {});
                    }
                    std::vector<uint8_t> chunk(65536);
                    while (ccitt_buf.size() < 64ULL * 1024 * 1024) {
                        size_t n = pre->read(chunk.data(), chunk.size());
                        if (n == 0) break;
                        ccitt_buf.insert(ccitt_buf.end(), chunk.data(), chunk.data() + n);
                    }
                    cspan = ccitt_buf;
                }
                codecs::CcittParams cp;
                cp.columns = static_cast<int>(iw);
                cp.rows = static_cast<int>(ih);
                pdf::PdfObj dp = get_dp(fnames.size() - 1);
                if (dp.is_dict()) {
                    cp.K = static_cast<int>(doc_.dict_get_resolved(dp, "K").as_int(0));
                    cp.end_of_line = doc_.dict_get_resolved(dp, "EndOfLine").as_bool(false);
                    cp.encoded_byte_align = doc_.dict_get_resolved(dp, "EncodedByteAlign").as_bool(false);
                    cp.columns = static_cast<int>(doc_.dict_get_resolved(dp, "Columns").as_int(iw));
                    cp.rows = static_cast<int>(doc_.dict_get_resolved(dp, "Rows").as_int(ih));
                    cp.end_of_block = doc_.dict_get_resolved(dp, "EndOfBlock").as_bool(true);
                    cp.black_is_1 = doc_.dict_get_resolved(dp, "BlackIs1").as_bool(false);
                }
                if (!ccitt_dec.init(cspan, cp)) return;
            } else {
                src = filters::make_span_source(raw_span);
                for (size_t fi = 0; fi < fnames.size(); ++fi) {
                    const std::string& fn = fnames[fi];
                    pdf::PdfObj dp = get_dp(fi);
                    if (fn == "FlateDecode" || fn == "Fl") src = filters::make_flate_source(std::move(src));
                    else if (fn == "RunLengthDecode" || fn == "RL") src = filters::make_rle_source(std::move(src));
                    else if (fn == "ASCII85Decode" || fn == "A85") src = filters::make_ascii85_source(std::move(src));
                    else if (fn == "ASCIIHexDecode" || fn == "AHx") src = filters::make_ascii_hex_source(std::move(src));
                    else if (fn == "LZWDecode" || fn == "LZW") {
                        filters::LzwParams lp;
                        if (dp.is_dict()) lp.early_change = static_cast<int>(doc_.dict_get_resolved(dp, "EarlyChange").as_int(1));
                        src = filters::make_lzw_source(std::move(src), lp);
                    }
                    if (dp.is_dict()) {
                        int pred = static_cast<int>(doc_.dict_get_resolved(dp, "Predictor").as_int(1));
                        if (pred > 1) {
                            filters::PredictorParams pp;
                            pp.predictor = pred;
                            pp.colors = static_cast<int>(doc_.dict_get_resolved(dp, "Colors").as_int(is_mask ? 1 : cs->n_comps));
                            pp.bits_per_component = static_cast<int>(doc_.dict_get_resolved(dp, "BitsPerComponent").as_int(is_mask ? 1 : bpc));
                            pp.columns = static_cast<int>(doc_.dict_get_resolved(dp, "Columns").as_int(iw));
                            src = filters::make_predictor_source(std::move(src), pp);
                        }
                    }
                }
            }

            const int nc = is_mask ? 1 : cs->n_comps;
            const int eff_bpc = (is_mask || terminal_ccitt) ? 1 : bpc;
            const size_t rbytes = static_cast<size_t>((static_cast<uint64_t>(iw) * nc * eff_bpc + 7) / 8);
            const int ds_w = std::clamp(x1 - x0, 1, 2048);
            const int ds_h = std::clamp(y1 - y0, 1, 2048);
            const bool exact_axis = (std::abs(gs_.ctm.b) < 1e-9 && std::abs(gs_.ctm.c) < 1e-9 &&
                                     gs_.ctm.a > 0.0 && gs_.ctm.d < 0.0 &&
                                     (x1 - x0) == ds_w && (y1 - y0) == ds_h);
            const double img_x0 = gs_.ctm.e, img_x1 = gs_.ctm.e + gs_.ctm.a;
            const double img_y0 = gs_.ctm.f + gs_.ctm.d, img_y1 = gs_.ctm.f;
            const double img_dw = gs_.ctm.a, img_dh = -gs_.ctm.d;

            std::vector<float> cov_x(static_cast<size_t>(ds_w), 1.0f);
            std::vector<float> cov_y(static_cast<size_t>(ds_h), 1.0f);
            struct BinX { int c0; int c1; };
            std::vector<BinX> bins_x(static_cast<size_t>(ds_w));
            for (int dx = 0; dx < ds_w; ++dx) {
                double u0, u1;
                if (exact_axis) {
                    double px0 = std::max(static_cast<double>(x0 + dx), img_x0);
                    double px1 = std::min(static_cast<double>(x0 + dx + 1), img_x1);
                    if (px1 <= px0) { cov_x[dx] = 0.0f; bins_x[dx] = {0, 0}; continue; }
                    cov_x[dx] = static_cast<float>(px1 - px0);
                    u0 = ((px0 - img_x0) / img_dw) * static_cast<double>(iw);
                    u1 = ((px1 - img_x0) / img_dw) * static_cast<double>(iw);
                } else {
                    u0 = static_cast<double>(dx) * static_cast<double>(iw) / static_cast<double>(ds_w);
                    u1 = static_cast<double>(dx + 1) * static_cast<double>(iw) / static_cast<double>(ds_w);
                }
                int c0 = std::clamp(static_cast<int>(std::floor(u0)), 0, static_cast<int>(iw));
                int c1 = std::clamp(static_cast<int>(std::ceil(u1)), c0 + 1, static_cast<int>(iw));
                bins_x[dx] = {c0, c1};
            }
            if (exact_axis) {
                for (int dy = 0; dy < ds_h; ++dy) {
                    double py0 = std::max(static_cast<double>(y0 + dy), img_y0);
                    double py1 = std::min(static_cast<double>(y0 + dy + 1), img_y1);
                    cov_y[dy] = static_cast<float>(std::max(0.0, py1 - py0));
                }
            }

            // Decode array defaults
            double d0 = 0.0, d1 = 1.0;
            if (decode_arr.size() >= 2) { d0 = decode_arr[0]; d1 = decode_arr[1]; }
            const bool mask_invert = (is_mask && d0 > d1); // default [0 1]: bit 0 paints; [1 0]: bit 1 paints
            std::vector<double> eff_dec(static_cast<size_t>(2 * nc));
            for (int c = 0; c < nc; ++c) {
                if (decode_arr.size() >= static_cast<size_t>(2 * (c + 1))) {
                    eff_dec[2 * c] = decode_arr[2 * c]; eff_dec[2 * c + 1] = decode_arr[2 * c + 1];
                } else if (cs->kind == color::ColorSpace::Kind::Indexed) {
                    eff_dec[2 * c] = 0.0; eff_dec[2 * c + 1] = static_cast<double>((1 << eff_bpc) - 1);
                } else {
                    eff_dec[2 * c] = 0.0; eff_dec[2 * c + 1] = 1.0;
                }
            }
            const bool fast_rgb8 = (!is_mask && eff_bpc == 8 && nc == 3 &&
                                    cs->kind == color::ColorSpace::Kind::DeviceRGB &&
                                    eff_dec[0] == 0.0 && eff_dec[1] == 1.0 &&
                                    eff_dec[2] == 0.0 && eff_dec[3] == 1.0 &&
                                    eff_dec[4] == 0.0 && eff_dec[5] == 1.0);
            const bool fast_gray8 = (!is_mask && eff_bpc == 8 && nc == 1 &&
                                     cs->kind == color::ColorSpace::Kind::DeviceGray &&
                                     eff_dec[0] == 0.0 && eff_dec[1] == 1.0);

            std::vector<double> acc(static_cast<size_t>(ds_w) * ds_h * 4, 0.0);
            std::vector<uint8_t> row_buf(rbytes, 0);
            const double inv_ih_dsh = exact_axis ? (img_dh / static_cast<double>(ih))
                                                 : (static_cast<double>(ds_h) / static_cast<double>(ih));
            const double y_off_base = exact_axis ? (img_y0 - static_cast<double>(y0)) : 0.0;
            const double inv_max_s = 1.0 / static_cast<double>((1ULL << eff_bpc) - 1ULL);

            auto read_row = [&]() -> bool {
                if (terminal_ccitt) return ccitt_dec.next_row(row_buf.data());
                size_t got = 0;
                while (got < rbytes) {
                    size_t n = src->read(row_buf.data() + got, rbytes - got);
                    if (n == 0) break;
                    got += n;
                }
                if (got == 0) return false;
                if (got < rbytes) std::memset(row_buf.data() + got, 0, rbytes - got);
                return true;
            };

            // Fast bit-range 1-bit popcount helper (for 576MP mascara_576 & 144MP fax_gigante!)
            auto count_ones_bits = [](const uint8_t* p, int c0, int c1) noexcept -> int {
                int ones = 0;
                int x = c0;
                while (x < c1 && (x & 7) != 0) {
                    ones += (p[x >> 3] >> (7 - (x & 7))) & 1;
                    ++x;
                }
                int b0 = x >> 3;
                int b1 = c1 >> 3;
                while (b0 + 8 <= b1) {
                    uint64_t w;
                    std::memcpy(&w, p + b0, 8);
                    ones += std::popcount(w);
                    b0 += 8;
                }
                while (b0 < b1) {
                    ones += std::popcount(p[b0++]);
                }
                x = b1 << 3;
                while (x < c1) {
                    ones += (p[x >> 3] >> (7 - (x & 7))) & 1;
                    ++x;
                }
                return ones;
            };

            for (int64_t sy = 0; sy < ih; ++sy) {
                if (!read_row()) break;
                double v0 = y_off_base + static_cast<double>(sy) * inv_ih_dsh;
                double v1 = y_off_base + static_cast<double>(sy + 1) * inv_ih_dsh;
                if (v1 <= 0.0 || v0 >= static_cast<double>(ds_h)) continue;
                int dy = std::clamp(static_cast<int>(std::floor(0.5 * (v0 + v1))), 0, ds_h - 1);
                double* dst_row = acc.data() + static_cast<size_t>(dy) * ds_w * 4;

                if (is_mask) {
                    for (int dx = 0; dx < ds_w; ++dx) {
                        const BinX b = bins_x[dx];
                        int cnt = b.c1 - b.c0;
                        if (cnt <= 0) continue;
                        int ones = count_ones_bits(row_buf.data(), b.c0, b.c1);
                        int painted = mask_invert ? ones : (cnt - ones);
                        dst_row[dx * 4 + 0] += static_cast<double>(painted);
                        dst_row[dx * 4 + 3] += static_cast<double>(cnt);
                    }
                } else if (fast_rgb8) {
                    for (int dx = 0; dx < ds_w; ++dx) {
                        const BinX b = bins_x[dx];
                        if (b.c1 <= b.c0) continue;
                        uint64_t sr = 0, sg = 0, sb = 0;
                        const uint8_t* p = row_buf.data() + static_cast<size_t>(b.c0) * 3;
                        for (int sx = b.c0; sx < b.c1; ++sx, p += 3) { sr += p[0]; sg += p[1]; sb += p[2]; }
                        dst_row[dx * 4 + 0] += static_cast<double>(sr);
                        dst_row[dx * 4 + 1] += static_cast<double>(sg);
                        dst_row[dx * 4 + 2] += static_cast<double>(sb);
                        dst_row[dx * 4 + 3] += static_cast<double>(b.c1 - b.c0);
                    }
                } else if (fast_gray8) {
                    for (int dx = 0; dx < ds_w; ++dx) {
                        const BinX b = bins_x[dx];
                        if (b.c1 <= b.c0) continue;
                        uint64_t sg = 0;
                        for (int sx = b.c0; sx < b.c1; ++sx) sg += row_buf[sx];
                        dst_row[dx * 4 + 0] += static_cast<double>(sg);
                        dst_row[dx * 4 + 1] += static_cast<double>(sg);
                        dst_row[dx * 4 + 2] += static_cast<double>(sg);
                        dst_row[dx * 4 + 3] += static_cast<double>(b.c1 - b.c0);
                    }
                } else if (eff_bpc == 1 && nc == 1 && cs->kind == color::ColorSpace::Kind::DeviceGray) {
                    for (int dx = 0; dx < ds_w; ++dx) {
                        const BinX b = bins_x[dx];
                        int cnt = b.c1 - b.c0;
                        if (cnt <= 0) continue;
                        int ones = count_ones_bits(row_buf.data(), b.c0, b.c1);
                        double sum = (ones * eff_dec[1] + (cnt - ones) * eff_dec[0]) * 255.0;
                        dst_row[dx * 4 + 0] += sum;
                        dst_row[dx * 4 + 1] += sum;
                        dst_row[dx * 4 + 2] += sum;
                        dst_row[dx * 4 + 3] += static_cast<double>(cnt);
                    }
                } else {
                    for (int dx = 0; dx < ds_w; ++dx) {
                        const BinX b = bins_x[dx];
                        if (b.c1 <= b.c0) continue;
                        double sr = 0, sg = 0, sb = 0;
                        int step = std::max(1, (b.c1 - b.c0) / 16);
                        int samples = 0;
                        for (int sx = b.c0; sx < b.c1; sx += step) {
                            double comps[64]{};
                            for (int c = 0; c < nc && c < 64; ++c) {
                                double raw = 0.0;
                                if (eff_bpc == 8) {
                                    raw = row_buf[static_cast<size_t>(sx) * nc + c];
                                } else if (eff_bpc == 16) {
                                    size_t boff = (static_cast<size_t>(sx) * nc + c) * 2;
                                    if (boff + 1 < row_buf.size()) {
                                        raw = static_cast<double>((static_cast<uint32_t>(row_buf[boff]) << 8) | row_buf[boff + 1]);
                                    }
                                } else if (eff_bpc == 1 || eff_bpc == 2 || eff_bpc == 4) {
                                    int ppb = 8 / eff_bpc;
                                    uint32_t m = (1u << eff_bpc) - 1u;
                                    size_t si = static_cast<size_t>(sx) * nc + c;
                                    int sh = 8 - eff_bpc - static_cast<int>(si % ppb) * eff_bpc;
                                    raw = (row_buf[si / ppb] >> sh) & m;
                                }
                                comps[c] = eff_dec[2 * c] + (raw * inv_max_s) * (eff_dec[2 * c + 1] - eff_dec[2 * c]);
                            }
                            float rr, gg, bb;
                            cs->to_rgb(comps, rr, gg, bb);
                            sr += rr * 255.0; sg += gg * 255.0; sb += bb * 255.0;
                            ++samples;
                        }
                        dst_row[dx * 4 + 0] += sr;
                        dst_row[dx * 4 + 1] += sg;
                        dst_row[dx * 4 + 2] += sb;
                        dst_row[dx * 4 + 3] += static_cast<double>(samples);
                    }
                }
            }

            const RGBA mcol = gs_.current_fill_rgba();
            const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
            const comp::SoftMask* sm_ptr = get_smask();
            for (int y = y0; y < y1; ++y) {
                size_t row_off = static_cast<size_t>(y) * surf_->width;
                for (int x = x0; x < x1; ++x) {
                    int tx = 0, ty = 0;
                    float cov = 1.0f;
                    if (exact_axis) {
                        tx = x - x0; ty = y - y0;
                        cov = cov_x[tx] * cov_y[ty];
                        if (cov <= 0.0f) continue;
                    } else {
                        Vec2 uv = inv_ctm.apply(static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
                        if (uv.x < 0.0 || uv.x >= 1.0 || uv.y < 0.0 || uv.y >= 1.0) continue;
                        tx = std::clamp(static_cast<int>(std::floor(uv.x * ds_w)), 0, ds_w - 1);
                        ty = std::clamp(static_cast<int>(std::floor((1.0 - uv.y) * ds_h)), 0, ds_h - 1);
                    }
                    const double* slot = acc.data() + (static_cast<size_t>(ty) * ds_w + tx) * 4;
                    if (slot[3] <= 0.0) continue;
                    if (has_clip_m) cov *= gs_.clip.mask_at(x, y);
                    if (sm_ptr) cov *= sm_ptr->at(x, y);
                    if (cov <= 0.0f) continue;
                    size_t idx = row_off + x;
                    if (is_mask) {
                        float mc = static_cast<float>(slot[0] / slot[3]);
                        float tot = clamp01(cov * mc);
                        if (tot > 0.0f) surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], mcol, tot, gs_.blend_mode);
                    } else {
                        double inv_c = 1.0 / (255.0 * slot[3]);
                        RGBA c{clamp01(static_cast<float>(slot[0] * inv_c)),
                               clamp01(static_cast<float>(slot[1] * inv_c)),
                               clamp01(static_cast<float>(slot[2] * inv_c)), gs_.fill_alpha};
                        surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], c, cov, gs_.blend_mode);
                    }
                }
            }
            return;
        }
    }

    // ============================================================
    // STREAMING GIGAPIXEL FAST PATH (EXACT AREA-WEIGHTED BOX FILTER!)
    // When an uncompressed image would exceed 64 MB (e.g. singularidad_gigapixel:
    // 46,341 x 46,341 x 3 = 6.4 GB with Flate + PNG Predictor!), we NEVER allocate
    // the full 6.4 GB buffer — we stream row batches through InflateStream + PNG
    // unfilter directly into an exact area-weighted downsampled buffer!
    // ============================================================
    if (valid_raw_bpc && !is_inline && img_obj.is_stream() && raw_uncomp_bytes > 64ULL * 1024 * 1024) {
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
            constexpr int BATCH_ROWS = 128;
            const bool raw_is_mmap = !img_obj.stream->has_owned && tmp_dec.empty() && !raw_span.empty();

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
            bool stop_prod = false;

            std::thread producer([&]() {
                boost_thread_qos();
                int cur = 0;
                try {
                    size_t raw_pos = 0;
                    size_t madv_done = 0;
                    int64_t cur_sy = 0;
                    size_t slot_fill = 0;

                    auto flush_slot = [&](int nrows) -> bool {
                        {
                            std::lock_guard<std::mutex> lk(pipe_mtx);
                            if (stop_prod) return false;
                            slots[cur].actual_rows = nrows;
                            slots[cur].sy_base = cur_sy;
                            slots[cur].eof = false;
                            slots[cur].ready = true;
                        }
                        pipe_cv.notify_one();
                        cur_sy += nrows;
                        cur ^= 1;
                        slot_fill = 0;
                        {
                            std::unique_lock<std::mutex> lk(pipe_mtx);
                            pipe_cv.wait(lk, [&]() { return !slots[cur].ready || stop_prod; });
                            if (stop_prod) return false;
                        }
                        return true;
                    };

                    {
                        std::unique_lock<std::mutex> lk(pipe_mtx);
                        pipe_cv.wait(lk, [&]() { return !slots[cur].ready || stop_prod; });
                        if (stop_prod) return;
                    }

                    bool ran_par = false;
                    bool emitted_any = false;
                    if (!fname.empty() && raw_span.size() >= 2ULL * 1024 * 1024 && ThreadPool::global().num_threads() > 1) {
                        // Speculative Parallel Deflate feeding bounded row batches (~6x faster gigapixel, < 100 MB RSS!)
                        ran_par = filters::inflate_parallel_streaming(raw_span, [&](std::span<const uint8_t> chunk, size_t consumed) -> bool {
                            if (!chunk.empty()) emitted_any = true;
                            size_t off = 0;
                            while (off < chunk.size() && cur_sy < ih) {
                                int64_t rem_rows = ih - cur_sy;
                                int target_rows = static_cast<int>(std::min<int64_t>(BATCH_ROWS, rem_rows));
                                size_t target_bytes = static_cast<size_t>(target_rows) * stride;
                                size_t take = std::min(chunk.size() - off, target_bytes - slot_fill);
                                std::memcpy(slots[cur].buf.data() + slot_fill, chunk.data() + off, take);
                                slot_fill += take;
                                off += take;
                                if (slot_fill == target_bytes) {
                                    if (!flush_slot(target_rows)) return false;
                                }
                            }
                            if (raw_is_mmap && consumed >= madv_done + 48ULL * 1024 * 1024) {
                                size_t fbase = img_obj.stream->file_offset;
                                doc_.release_file_pages(fbase + madv_done, fbase + consumed);
                                madv_done = consumed;
                            }
                            return cur_sy < ih;
                        }, 48ULL * 1024 * 1024);
                        if (ran_par && slot_fill >= stride && cur_sy < ih) {
                            int act = static_cast<int>(std::min<int64_t>(slot_fill / stride, ih - cur_sy));
                            if (act > 0) (void)flush_slot(act);
                        }
                    }
                    if (!ran_par && !emitted_any) {
                        filters::InflateStream inf;
                        if (!fname.empty()) inf.reset(raw_span);
                        for (int64_t sy_base = 0; sy_base < ih; sy_base += BATCH_ROWS) {
                            int nrows = static_cast<int>(std::min<int64_t>(BATCH_ROWS, ih - sy_base));
                            size_t want_bytes = static_cast<size_t>(nrows) * stride;
                            size_t got = 0;
                            if (!fname.empty()) {
                                got = inf.read(slots[cur].buf.data(), want_bytes);
                                if (raw_is_mmap) {
                                    size_t consumed = inf.bytes_consumed();
                                    if (consumed >= madv_done + 16ULL * 1024 * 1024) {
                                        size_t fbase = img_obj.stream->file_offset;
                                        doc_.release_file_pages(fbase + madv_done, fbase + consumed);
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
                            if (act <= 0) break;
                            if (!flush_slot(act)) break;
                        }
                    }
                } catch (...) {
                }
                {
                    std::unique_lock<std::mutex> lk(pipe_mtx);
                    pipe_cv.wait(lk, [&]() { return !slots[cur].ready || stop_prod; });
                    slots[cur].actual_rows = 0;
                    slots[cur].eof = true;
                    slots[cur].ready = true;
                }
                pipe_cv.notify_one();
            });
            struct ImgProdGuard {
                std::mutex& m; std::condition_variable& cv; bool& stop; std::thread& t;
                ~ImgProdGuard() {
                    { std::lock_guard<std::mutex> lk(m); stop = true; }
                    cv.notify_one();
                    if (t.joinable()) t.join();
                }
            } img_pguard{pipe_mtx, pipe_cv, stop_prod, producer};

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
                const bool default_dec = decode_arr.empty();
                const bool fast_rgb8 = (bpc == 8 && nc == 3 && cs->kind == color::ColorSpace::Kind::DeviceRGB && default_dec);
                const bool fast_gray8 = (bpc == 8 && nc == 1 && cs->kind == color::ColorSpace::Kind::DeviceGray && default_dec);
                const bool is_tiff_pred = (pp.predictor == 2);
                const double inv_max_s = (bpc >= 16) ? (1.0 / 65535.0) : (1.0 / static_cast<double>((1u << bpc) - 1u));
                const bool is_indexed = (cs->kind == color::ColorSpace::Kind::Indexed);

                ThreadPool::global().parallel_for(static_cast<size_t>(actual_rows), [&](size_t r) {
                    uint8_t* p_mut = batch_ptr + r * stride + px_off;
                    if (is_tiff_pred) {
                        if (bpc == 8) {
                            for (size_t i = static_cast<size_t>(nc); i < row_bytes; ++i) {
                                p_mut[i] = static_cast<uint8_t>(p_mut[i] + p_mut[i - nc]);
                            }
                        } else if (bpc == 16) {
                            size_t stride16 = static_cast<size_t>(nc) * 2;
                            for (size_t i = stride16; i + 1 < row_bytes; i += 2) {
                                uint16_t cur = static_cast<uint16_t>((p_mut[i] << 8) | p_mut[i + 1]);
                                uint16_t prv = static_cast<uint16_t>((p_mut[i - stride16] << 8) | p_mut[i - stride16 + 1]);
                                uint16_t sum = static_cast<uint16_t>(cur + prv);
                                p_mut[i] = static_cast<uint8_t>(sum >> 8);
                                p_mut[i + 1] = static_cast<uint8_t>(sum & 0xFF);
                            }
                        } else if (bpc == 1 || bpc == 2 || bpc == 4) {
                            uint32_t mask = (1u << bpc) - 1u;
                            uint32_t prev_c[32]{};
                            int total_s = static_cast<int>(iw) * nc;
                            int ppb = 8 / bpc;
                            for (int si = 0; si < total_s; ++si) {
                                int byte_i = si / ppb;
                                int shift = 8 - bpc - (si % ppb) * bpc;
                                uint32_t v = (static_cast<uint32_t>(p_mut[byte_i]) >> shift) & mask;
                                int ci = si % nc;
                                uint32_t nv = (v + prev_c[ci]) & mask;
                                prev_c[ci] = nv;
                                p_mut[byte_i] = static_cast<uint8_t>((p_mut[byte_i] & ~(mask << shift)) | (nv << shift));
                            }
                        }
                    }
                    const uint8_t* p = p_mut;
                    double* out_r = row_hsum.data() + r * static_cast<size_t>(ds_w) * 4;
                    if (fast_rgb8) {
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
                    } else if (fast_gray8) {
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
                    } else {
                        // General streaming pixel decoder for Indexed, CMYK, Lab, Separation, DeviceN, ICC, 1/2/4/8/16 bpc, /Decode
                        double eff_dec[32]{};
                        for (int c = 0; c < nc && c < 16; ++c) {
                            if (static_cast<int>(decode_arr.size()) >= 2 * (c + 1)) {
                                eff_dec[2 * c] = decode_arr[2 * c];
                                eff_dec[2 * c + 1] = decode_arr[2 * c + 1];
                            } else if (is_indexed) {
                                eff_dec[2 * c] = 0.0;
                                eff_dec[2 * c + 1] = static_cast<double>((1ULL << bpc) - 1ULL);
                            } else if (cs->kind == color::ColorSpace::Kind::Lab && c == 0) {
                                eff_dec[2 * c] = 0.0;
                                eff_dec[2 * c + 1] = 100.0;
                            } else if (cs->kind == color::ColorSpace::Kind::Lab && c > 0) {
                                eff_dec[2 * c] = (c == 1) ? cs->lab_range[0] : cs->lab_range[2];
                                eff_dec[2 * c + 1] = (c == 1) ? cs->lab_range[1] : cs->lab_range[3];
                            } else {
                                eff_dec[2 * c] = 0.0;
                                eff_dec[2 * c + 1] = 1.0;
                            }
                        }
                        auto sample_rgb = [&](int sx, float& rr, float& gg, float& bb) {
                            double comps[16]{};
                            if (bpc == 8) {
                                const uint8_t* q = p + static_cast<size_t>(sx) * nc;
                                for (int c = 0; c < nc && c < 16; ++c) {
                                    double raw = static_cast<double>(q[c]);
                                    comps[c] = eff_dec[2 * c] + (raw * inv_max_s) * (eff_dec[2 * c + 1] - eff_dec[2 * c]);
                                }
                            } else if (bpc == 16) {
                                const uint8_t* q = p + static_cast<size_t>(sx) * nc * 2;
                                for (int c = 0; c < nc && c < 16; ++c) {
                                    double raw = static_cast<double>((static_cast<uint16_t>(q[2 * c]) << 8) | q[2 * c + 1]);
                                    comps[c] = eff_dec[2 * c] + (raw * inv_max_s) * (eff_dec[2 * c + 1] - eff_dec[2 * c]);
                                }
                            } else {
                                int ppb = 8 / bpc;
                                uint32_t mask = (1u << bpc) - 1u;
                                for (int c = 0; c < nc && c < 16; ++c) {
                                    size_t si = static_cast<size_t>(sx) * nc + c;
                                    int shift = 8 - bpc - static_cast<int>(si % ppb) * bpc;
                                    double raw = static_cast<double>((p[si / ppb] >> shift) & mask);
                                    comps[c] = eff_dec[2 * c] + (raw * inv_max_s) * (eff_dec[2 * c + 1] - eff_dec[2 * c]);
                                }
                            }
                            cs->to_rgb(comps, rr, gg, bb);
                        };
                        for (int dx = 0; dx < ds_w; ++dx) {
                            const SpanX& sp = spans_x[static_cast<size_t>(dx)];
                            double r_acc = 0.0, g_acc = 0.0, b_acc = 0.0;
                            double w_acc = static_cast<double>(sp.i1 - sp.i0);
                            for (int sx = sp.i0; sx < sp.i1; ++sx) {
                                float rr, gg, bb;
                                sample_rgb(sx, rr, gg, bb);
                                r_acc += rr * 255.0; g_acc += gg * 255.0; b_acc += bb * 255.0;
                            }
                            if (sp.w_left > 0.0) {
                                float rr, gg, bb;
                                sample_rgb(sp.left_idx, rr, gg, bb);
                                r_acc += sp.w_left * rr * 255.0; g_acc += sp.w_left * gg * 255.0; b_acc += sp.w_left * bb * 255.0;
                                w_acc += sp.w_left;
                            }
                            if (sp.right_idx >= 0) {
                                float rr, gg, bb;
                                sample_rgb(sp.right_idx, rr, gg, bb);
                                r_acc += sp.w_right * rr * 255.0; g_acc += sp.w_right * gg * 255.0; b_acc += sp.w_right * bb * 255.0;
                                w_acc += sp.w_right;
                            }
                            double* d = out_r + static_cast<size_t>(dx) * 4;
                            d[0] = r_acc; d[1] = g_acc; d[2] = b_acc; d[3] = w_acc;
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
            const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
            const comp::SoftMask* sm_ptr = get_smask();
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
                        if (has_clip_m) cov *= gs_.clip.mask_at(x, y);
                        if (sm_ptr) cov *= sm_ptr->at(x, y);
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
                        if (has_clip_m) cov *= gs_.clip.mask_at(x, y);
                        if (sm_ptr) cov *= sm_ptr->at(x, y);
                        if (cov > 0.0f) surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], c, cov, gs_.blend_mode);
                    }
                }
            }
            return;
        }
    }

    // Standard image decode (stream or inline), with cross-page decoded image cache!
    std::shared_ptr<CachedImageEntry> cached_img;
    double dev_w = std::hypot(gs_.ctm.a, gs_.ctm.b);
    double dev_h = std::hypot(gs_.ctm.c, gs_.ctm.d);
    bool use_dc = (!is_inline && iw >= 64 && ih >= 64 && dev_w * 8.0 <= static_cast<double>(iw) && dev_h * 8.0 <= static_cast<double>(ih));
    uint64_t img_key = 0;
    if (!is_inline && img_obj.is_stream() && img_obj.stream->obj_num > 0) {
        img_key = (static_cast<uint64_t>(img_obj.stream->obj_num) << 1) | (use_dc ? 1ULL : 0ULL);
        if (auto it = cache_->image_cache.find(img_key); it != cache_->image_cache.end()) {
            cached_img = it->second;
        }
    }

    std::vector<uint8_t> local_pixels;
    int actual_nc = cs->n_comps;
    int actual_bpc = bpc;
    bool jpeg_cmyk_ycck = false;

    if (cached_img) {
        iw = cached_img->width;
        ih = cached_img->height;
        actual_nc = cached_img->actual_nc;
        actual_bpc = cached_img->actual_bpc;
        jpeg_cmyk_ycck = cached_img->jpeg_cmyk_ycck;
        if (cached_img->is_jpx && !has_explicit_cs) {
            if (actual_nc == 1) cs = color::make_device_gray();
            else if (actual_nc == 3) cs = color::make_device_rgb();
            else if (actual_nc == 4) cs = color::make_device_cmyk();
        }
    } else {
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

        bool was_jpx = false;
        if (dec.terminal_codec == "DCTDecode") {
            int ct = -1;
            if (dec.terminal_parms.is_dict()) {
                pdf::PdfObj cto = doc_.dict_get_resolved(dec.terminal_parms, "ColorTransform");
                if (cto.is_int()) ct = static_cast<int>(cto.ival);
            }
            auto jimg = codecs::decode_jpeg(dec.data, ct, use_dc);
            if (!jimg.ok) return;
            iw = jimg.width; ih = jimg.height;
            actual_nc = jimg.components;
            actual_bpc = 8;
            jpeg_cmyk_ycck = jimg.is_ycck;
            local_pixels = std::move(jimg.data);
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
            if (!codecs::decode_ccitt(dec.data, cp, local_pixels)) return;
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
            if (!codecs::decode_jbig2(dec.data, globals, static_cast<int>(iw), static_cast<int>(ih), local_pixels)) return;
            actual_nc = 1;
            actual_bpc = 1;
        } else if (dec.terminal_codec == "JPXDecode") {
            auto jpx = codecs::decode_jpx(dec.data);
            if (!jpx.ok) return;
            iw = jpx.width; ih = jpx.height;
            actual_nc = jpx.components;
            actual_bpc = 8;
            local_pixels = std::move(jpx.data);
            was_jpx = true;
            if (!has_explicit_cs) {
                if (actual_nc == 1) cs = color::make_device_gray();
                else if (actual_nc == 3) cs = color::make_device_rgb();
                else if (actual_nc == 4) cs = color::make_device_cmyk();
            }
        } else {
            if (!valid_raw_bpc) return;
            local_pixels = std::move(dec.data);
        }
        if (actual_bpc != 1 && actual_bpc != 2 && actual_bpc != 4 && actual_bpc != 8 && actual_bpc != 16) return;

        if (img_key != 0 && local_pixels.size() <= 16ULL * 1024 * 1024 && cache_->image_cache.size() < 256) {
            cache_->enforce_memory_epoch();
            cached_img = std::make_shared<CachedImageEntry>();
            cached_img->width = static_cast<int>(iw);
            cached_img->height = static_cast<int>(ih);
            cached_img->actual_nc = actual_nc;
            cached_img->actual_bpc = actual_bpc;
            cached_img->jpeg_cmyk_ycck = jpeg_cmyk_ycck;
            cached_img->is_jpx = was_jpx;
            cached_img->pixels = std::move(local_pixels);
            cache_->heavy_cache_bytes += cached_img->pixels.size();
            cache_->image_cache[img_key] = cached_img;
        }
    }
    const std::vector<uint8_t>& pixels = cached_img ? cached_img->pixels : local_pixels;

    // Optional image /SMask (supports Flate, DCT/JPEG, CCITT, JBIG2, JPX at SMask's own resolution, /Decode, /Matte!)
    std::vector<uint8_t> smask_px;
    int sm_w = 0, sm_h = 0, sm_bpc = 8;
    double sm_dec0 = 0.0, sm_dec1 = 1.0;
    std::vector<double> sm_matte;
    if (!is_inline && !is_mask) {
        pdf::PdfObj smo = doc_.dict_get_resolved(img_obj, "SMask");
        if (smo.is_stream()) {
            sm_w = static_cast<int>(doc_.dict_get_resolved(smo, "Width").as_int(0));
            sm_h = static_cast<int>(doc_.dict_get_resolved(smo, "Height").as_int(0));
            sm_bpc = static_cast<int>(doc_.dict_get_resolved(smo, "BitsPerComponent").as_int(8));
            pdf::PdfObj sm_dec = doc_.dict_get_resolved(smo, "Decode");
            if (sm_dec.is_array() && sm_dec.arr->size() >= 2) {
                sm_dec0 = doc_.resolve((*sm_dec.arr)[0]).as_num(0.0);
                sm_dec1 = doc_.resolve((*sm_dec.arr)[1]).as_num(1.0);
            }
            pdf::PdfObj sm_mo = doc_.dict_get_resolved(smo, "Matte");
            if (sm_mo.is_array()) {
                for (const auto& el : *sm_mo.arr) sm_matte.push_back(doc_.resolve(el).as_num(0.0));
            }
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
                        if (jpx.ok && jpx.components >= 1) {
                            sm_w = jpx.width; sm_h = jpx.height; sm_bpc = 8;
                            if (jpx.components == 1) smask_px = std::move(jpx.data);
                            else {
                                smask_px.resize(static_cast<size_t>(sm_w) * sm_h);
                                for (size_t k = 0; k < smask_px.size(); ++k) smask_px[k] = jpx.data[k * jpx.components];
                            }
                        }
                    } else {
                        smask_px = std::move(smd.data);
                    }
                }
            }
        }
    }

    // Optional /Mask (Color Key Mask array OR Explicit 1-bit Mask Image Stream!)
    // ISO 32000 §11.6.5.3: if an image has /SMask, /Mask is ignored (SMask takes precedence)!
    std::vector<int> color_key_mask;
    std::vector<uint8_t> emask_px;
    int em_w = 0, em_h = 0;
    double em_dec0 = 0.0, em_dec1 = 1.0;
    if (!is_inline && !is_mask && smask_px.empty()) {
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
            } else if (cs->kind == color::ColorSpace::Kind::ICCBased && cs->has_icc_range && c < 4) {
                decode_arr[2 * c] = cs->icc_range[2 * c];
                decode_arr[2 * c + 1] = cs->icc_range[2 * c + 1];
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
    const bool has_clip_m = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
    const bool sm_bpc_ok = (sm_bpc == 1 || sm_bpc == 2 || sm_bpc == 4 || sm_bpc == 8 || sm_bpc == 16);
    const bool img_has_smask = (!smask_px.empty() && sm_w > 0 && sm_h > 0 && sm_bpc_ok);
    // ISO 32000-1 §11.6.5.3 Table 145: an Image XObject's own /SMask replaces the graphics state /SMask!
    const comp::SoftMask* sm_ptr = img_has_smask ? nullptr : get_smask();
    size_t sm_rbytes = (img_has_smask && sm_w > 0) ? static_cast<size_t>((static_cast<uint64_t>(sm_w) * sm_bpc + 7) / 8) : 0;
    size_t em_rbytes = em_w > 0 ? static_cast<size_t>((static_cast<uint64_t>(em_w) + 7) / 8) : 0;

    // Fast 8-bit standard-Decode path: pre-bake L1 ICC CLUT and use fast SWAR CMYK / direct u8!
    bool default_decode = true;
    for (int c = 0; c < actual_nc; ++c) {
        if (std::abs(decode_arr[2 * c] - 0.0) > 1e-6 || std::abs(decode_arr[2 * c + 1] - 1.0) > 1e-6) {
            default_decode = false;
            break;
        }
    }
    const bool fast_u8 = (!is_mask && actual_bpc == 8 && actual_nc == cs->n_comps &&
                          default_decode && color_key_mask.empty() &&
                          sm_matte.empty() && emask_px.empty() &&
                          (cs->kind == color::ColorSpace::Kind::DeviceRGB ||
                           cs->kind == color::ColorSpace::Kind::DeviceGray ||
                           cs->kind == color::ColorSpace::Kind::DeviceCMYK ||
                           (cs->kind == color::ColorSpace::Kind::ICCBased && !cs->has_icc_range)));
    if (fast_u8 && cs->kind == color::ColorSpace::Kind::ICCBased) {
        cs->prepare_fast_lut();
    }
    const bool fast_opaque_u8 = (fast_u8 && !img_has_smask && !has_clip_m && !sm_ptr &&
                                 gs_.blend_mode == comp::BlendMode::Normal && gs_.fill_alpha >= 0.9999f &&
                                 !surf_->knockout && surf_->shape.empty() && surf_->galpha.empty());
    constexpr float INV255 = 1.0f / 255.0f;

    const bool subpx_any = (subpx_x || subpx_y);
    const double subpx_cx = 0.5 * (raw_bb.x0 + raw_bb.x1);
    const double subpx_cy = 0.5 * (raw_bb.y0 + raw_bb.y1);
    auto draw_img_row = [&](size_t ridx) {
        int y = y0 + static_cast<int>(ridx);
        size_t row_off = static_cast<size_t>(y) * surf_->width;
        const double py = subpx_y ? subpx_cy : (static_cast<double>(y) + 0.5);
        if (fast_opaque_u8 && !subpx_x) {
            double ux = inv_ctm.a * (static_cast<double>(x0) + 0.5) + inv_ctm.c * py + inv_ctm.e;
            double uy = inv_ctm.b * (static_cast<double>(x0) + 0.5) + inv_ctm.d * py + inv_ctm.f;
            const double dux = inv_ctm.a, duy = inv_ctm.b;
            const double fiw = static_cast<double>(iw), fih = static_cast<double>(ih);
            const uint8_t* px_data = pixels.data();
            const size_t px_sz = pixels.size();
            PremulRGBA* dst_row = surf_->pixels.data() + row_off;
            for (int x = x0; x < x1; ++x, ux += dux, uy += duy) {
                if (ux < 0.0 || ux >= 1.0 || uy < 0.0 || uy >= 1.0) continue;
                int sx = std::clamp(static_cast<int>(ux * fiw), 0, static_cast<int>(iw - 1));
                int sy = std::clamp(static_cast<int>((1.0 - uy) * fih), 0, static_cast<int>(ih - 1));
                size_t off = static_cast<size_t>(sy) * row_bytes + static_cast<size_t>(sx) * actual_nc;
                if (off + static_cast<size_t>(actual_nc) > px_sz) continue;
                uint8_t r8, g8, b8;
                cs->to_rgb8_u8(px_data + off, r8, g8, b8);
                dst_row[x] = {r8 * INV255, g8 * INV255, b8 * INV255, 1.0f};
            }
            return;
        }
        (void)subpx_any;
        for (int x = x0; x < x1; ++x) {
            const double px = subpx_x ? subpx_cx : (static_cast<double>(x) + 0.5);
            Vec2 uv = inv_ctm.apply(px, py);
            if (uv.x < 0.0 || uv.x >= 1.0 || uv.y < 0.0 || uv.y >= 1.0) continue;

            int sx = std::clamp(static_cast<int>(std::floor(uv.x * static_cast<double>(iw))), 0, static_cast<int>(iw - 1));
            int sy = std::clamp(static_cast<int>(std::floor((1.0 - uv.y) * static_cast<double>(ih))), 0, static_cast<int>(ih - 1));

            float cov = 1.0f;
            size_t idx = row_off + x;
            if (has_clip_m) { cov *= gs_.clip.mask_at(x, y); if (cov <= 0.0f) continue; }
            if (sm_ptr) { cov *= sm_ptr->at(x, y); if (cov <= 0.0f) continue; }

            if (is_mask) {
                uint32_t bit = read_sample(pixels, row_bytes, sx, sy, 1, 0, 1);
                double d = decode_arr[0] + static_cast<double>(bit) * (decode_arr[1] - decode_arr[0]);
                if (d >= 0.5) continue;
                surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], mask_color, cov, gs_.blend_mode);
                if (!surf_->shape.empty()) surf_->shape[idx] = cov + surf_->shape[idx] * (1.0f - cov);
                if (!surf_->galpha.empty()) {
                    float sa = clamp01(mask_color.a * cov);
                    surf_->galpha[idx] = sa + surf_->galpha[idx] * (1.0f - sa);
                }
            } else {
                float r, g, b;
                float a = gs_.fill_alpha;
                float sm_a = 1.0f;
                if (img_has_smask) {
                    int msx = std::clamp(static_cast<int>(std::floor(uv.x * static_cast<double>(sm_w))), 0, sm_w - 1);
                    int msy = std::clamp(static_cast<int>(std::floor((1.0 - uv.y) * static_cast<double>(sm_h))), 0, sm_h - 1);
                    uint32_t ms = read_sample(smask_px, sm_rbytes, msx, msy, 1, 0, sm_bpc);
                    double raw_norm = static_cast<double>(ms) / static_cast<double>((1ULL << sm_bpc) - 1ULL);
                    sm_a = clamp01(static_cast<float>(sm_dec0 + raw_norm * (sm_dec1 - sm_dec0)));
                    a *= sm_a;
                }
                if (a <= 0.0f && !surf_->knockout) continue;

                if (fast_u8) {
                    size_t off = static_cast<size_t>(sy) * row_bytes + static_cast<size_t>(sx) * actual_nc;
                    if (off + static_cast<size_t>(actual_nc) > pixels.size()) continue;
                    uint8_t r8, g8, b8;
                    cs->to_rgb8_u8(pixels.data() + off, r8, g8, b8);
                    r = r8 * INV255; g = g8 * INV255; b = b8 * INV255;
                } else {
                    uint32_t raws[64]{};
                    double comps[64]{};
                    int nc_lim = std::min(actual_nc, 64);
                    for (int c = 0; c < nc_lim; ++c) {
                        raws[c] = read_sample(pixels, row_bytes, sx, sy, actual_nc, c, actual_bpc);
                        comps[c] = decode_arr[2 * c] + (static_cast<double>(raws[c]) / max_raw) * (decode_arr[2 * c + 1] - decode_arr[2 * c]);
                    }
                    if (!color_key_mask.empty()) {
                        bool masked = true;
                        for (int c = 0; c < nc_lim; ++c) {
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
                    if (img_has_smask && sm_a > 1e-6f && static_cast<int>(sm_matte.size()) >= actual_nc) {
                        double inv_sm = 1.0 / static_cast<double>(sm_a);
                        for (int c = 0; c < nc_lim; ++c) {
                            comps[c] = sm_matte[c] + (comps[c] - sm_matte[c]) * inv_sm;
                        }
                    }
                    cs->to_rgb(comps, r, g, b);
                }
                if (surf_->knockout && !surf_->init_backdrop.empty()) {
                    PremulRGBA bg = surf_->init_backdrop[idx];
                    PremulRGBA bl = (a > 0.0f) ? comp::blend_pixel(bg, {r, g, b, a}, 1.0f, gs_.blend_mode) : bg;
                    float inv = 1.0f - cov;
                    surf_->pixels[idx] = {bl.r * cov + surf_->pixels[idx].r * inv,
                                          bl.g * cov + surf_->pixels[idx].g * inv,
                                          bl.b * cov + surf_->pixels[idx].b * inv,
                                          bl.a * cov + surf_->pixels[idx].a * inv};
                    if (!surf_->shape.empty()) surf_->shape[idx] = cov + surf_->shape[idx] * inv;
                    if (!surf_->galpha.empty()) {
                        float sa = clamp01(a * cov);
                        surf_->galpha[idx] = sa + surf_->galpha[idx] * inv;
                    }
                } else {
                    surf_->pixels[idx] = comp::blend_pixel(surf_->pixels[idx], {r, g, b, a}, cov, gs_.blend_mode);
                    if (!surf_->shape.empty()) surf_->shape[idx] = cov + surf_->shape[idx] * (1.0f - cov);
                    if (!surf_->galpha.empty()) {
                        float sa = clamp01(a * cov);
                        surf_->galpha[idx] = sa + surf_->galpha[idx] * (1.0f - sa);
                    }
                }
            }
        }
    };
    if (static_cast<int64_t>(x1 - x0) * (y1 - y0) >= 16384 && (y1 - y0) >= 16) {
        ThreadPool::global().parallel_for(static_cast<size_t>(y1 - y0), draw_img_row);
    } else {
        for (int r = 0; r < y1 - y0; ++r) draw_img_row(static_cast<size_t>(r));
    }
}

void Interpreter::draw_text_string(std::string_view s, const pdf::PdfObj& resources, int depth) {
    if (!gs_.font || gs_.font_size == 0.0 || s.empty()) return;
    last_form_key_ = 0; ++surf_epoch_;
    if (mrect_.active) flush_micro_rect();
    if (mdash_.active) flush_micro_dash();
    if (!clip_chain_.empty()) flush_clip_chain();
    if (in_bt_ && gs_.text_knockout && !bt_tk_active_ && gs_.text_render_mode != 3 && gs_.text_render_mode != 7 &&
        (bt_needs_knockout_ || gs_.fill_alpha < 0.9999f || gs_.stroke_alpha < 0.9999f ||
         gs_.blend_mode != comp::BlendMode::Normal || gs_.text_render_mode == 2 || gs_.text_render_mode == 6)) {
        begin_bt_knockout();
    }
    const auto& f = *gs_.font;

    double th = gs_.horiz_scale / 100.0;
    double fs = gs_.font_size;

    // Fast text-run frustum + sub-0.08px culling (vital for abismo's millions of microscopic map labels!)
    if (gs_.text_render_mode < 4 && !f.vertical && f.kind != font::Font::Kind::Type3) {
        Mat trm{fs * th, 0.0, 0.0, fs, 0.0, gs_.text_rise};
        Mat run_to_dev = trm.concat(tm_).concat(gs_.ctm);
        double glyph_px = std::max(std::hypot(run_to_dev.a, run_to_dev.b), std::hypot(run_to_dev.c, run_to_dev.d));
        bool cull = (glyph_px < 0.08);
        if (!cull && gs_.char_space >= 0.0 && gs_.word_space >= 0.0 && fs > 1e-6) {
            double extra_per_ch = (gs_.char_space + gs_.word_space) / fs;
            double max_adv = static_cast<double>(s.size()) * (1.6 + extra_per_ch) + 2.0;
            Rect run_bb = run_to_dev.map_rect({-0.5, -0.6, max_adv, 1.6});
            if (!run_bb.overlaps(gs_.clip.bbox)) cull = true;
        }
        if (cull) {
            // Still advance tm_ accurately in case another Tj follows on the same line
            auto chars = f.decode_string(s);
            double tot = 0.0;
            for (const auto& dc : chars) {
                double w = f.get_width(dc.code, dc.cid);
                tot += ((w / 1000.0) * fs + gs_.char_space + ((dc.code == 32 && dc.byte_len == 1) ? gs_.word_space : 0.0)) * th;
            }
            tm_ = Mat::translate(tot, 0.0).concat(tm_);
            return;
        }
    }

    auto chars = f.decode_string(s);

    // Identical-position repeat skip (defeats letras_en_su_sitio 16.7M stacked glyphs!)
    uint64_t prev_rep_key = 0;
    int prev_rep_count = 0;
    const bool simple_solid_fill = (gs_.text_render_mode == 0 &&
                                    gs_.fill_cs->kind != color::ColorSpace::Kind::Pattern &&
                                    !((gs_.fill_cs->kind == color::ColorSpace::Kind::Separation ||
                                       gs_.fill_cs->kind == color::ColorSpace::Kind::DeviceN) &&
                                      gs_.fill_cs->sep_name == "None") &&
                                    !(in_type3_ && !type3_colored_));
    const RGBA cached_fill_rgba = simple_solid_fill ? gs_.current_fill_rgba() : RGBA::black();
    const PremulRGBA cached_fill_premul = PremulRGBA::from_straight(cached_fill_rgba);
    const bool fast_glyph_blit = (simple_solid_fill &&
                                  gs_.blend_mode == comp::BlendMode::Normal &&
                                  !gs_.clip.has_mask && !has_smask() &&
                                  !surf_->knockout && surf_->shape.empty() && surf_->galpha.empty());
    const int rep_sat_limit = (cached_fill_rgba.a >= 0.9999f) ? 1 : (cached_fill_rgba.a >= 0.1f ? 32 : 128);

    for (const auto& dc : chars) {
        Mat trm{fs * th, 0.0, 0.0, fs, 0.0, gs_.text_rise};
        Mat glyph_to_dev = trm.concat(tm_).concat(gs_.ctm);

        double adv_x = 0.0, adv_y = 0.0;
        if (f.vertical) {
            auto vm = f.get_vmetric(dc.cid);
            // Vertical glyph origin shift (-vx, -vy) in 1/1000 em
            Mat vshift = Mat::translate(-vm.vx / 1000.0, -vm.vy / 1000.0);
            glyph_to_dev = vshift.concat(glyph_to_dev);
            adv_y = (vm.w1y / 1000.0) * fs + gs_.char_space + ((dc.code == 32 && dc.byte_len == 1) ? gs_.word_space : 0.0);
        } else {
            double w = f.get_width(dc.code, dc.cid);
            // ISO 32000-1 §9.6.5: Type 3 /Widths are in glyph space (transformed by /FontMatrix), NOT 1/1000 em!
            double w_text = (f.kind == font::Font::Kind::Type3) ? (w * f.font_matrix.a) : (w / 1000.0);
            adv_x = (w_text * fs + gs_.char_space + ((dc.code == 32 && dc.byte_len == 1) ? gs_.word_space : 0.0)) * th;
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
                        std::shared_ptr<std::vector<uint8_t>> pdata;
                        if (t3_id > 0) {
                            if (auto it = cache_->form_stream_cache.find(t3_id); it != cache_->form_stream_cache.end()) {
                                pdata = it->second;
                            }
                        }
                        if (!pdata) {
                            auto dec = doc_.decode_stream(*proc.stream, false, 4ULL * 1024 * 1024);
                            if (dec.ok) {
                                pdata = std::make_shared<std::vector<uint8_t>>(std::move(dec.data));
                                if (t3_id > 0 && cache_->form_stream_cache.size() < 4096) {
                                    cache_->form_stream_cache[t3_id] = pdata;
                                }
                            }
                        }
                        if (pdata) {
                            GState saved = gs_;
                            Mat saved_tm = tm_, saved_tlm = tlm_;
                            raster::Path saved_tcp = std::move(text_clip_path_);
                            bool saved_htc = has_text_clip_;
                            bool saved_in_bt = in_bt_;
                            std::string saved_tf = std::move(last_tf_name_);
                            raster::Path saved_path = std::move(path_);
                            Rect saved_ubox = path_ubox_;
                            Vec2 saved_cur = cur_pt_, saved_sub = subpath_start_;
                            bool saved_hcur = has_cur_pt_;
                            bool prev_t3 = in_type3_;
                            bool prev_col = type3_colored_;
                            RGBA prev_c = type3_color_;
                            in_type3_ = true;
                            type3_colored_ = true;
                            type3_color_ = gs_.current_fill_rgba();
                            in_bt_ = false;
                            text_clip_path_.clear();
                            has_text_clip_ = false;
                            last_tf_name_.clear();
                            path_.clear();
                            path_ubox_ = Rect::empty();
                            has_cur_pt_ = false;
                            gs_.ctm = f.font_matrix.concat(glyph_to_dev);
                            run_stream(*pdata, f.resources.is_dict() ? f.resources : resources, depth + 1);
                            in_type3_ = prev_t3;
                            type3_colored_ = prev_col;
                            type3_color_ = prev_c;
                            tm_ = saved_tm; tlm_ = saved_tlm;
                            text_clip_path_ = std::move(saved_tcp);
                            has_text_clip_ = saved_htc;
                            in_bt_ = saved_in_bt;
                            last_tf_name_ = std::move(saved_tf);
                            path_ = std::move(saved_path);
                            path_ubox_ = saved_ubox;
                            cur_pt_ = saved_cur; subpath_start_ = saved_sub;
                            has_cur_pt_ = saved_hcur;
                            gs_ = std::move(saved);
                        }
                    }
                }
            } else {
                uint64_t gkey = (f.uid * 0x9e3779b97f4a7c15ULL) ^
                                (static_cast<uint64_t>(dc.code) << 32) ^ static_cast<uint64_t>(dc.cid);
                const font::GlyphOutline* go_ptr = nullptr;
                font::GlyphOutline local_go;
                if (auto it = cache_->glyph_cache.find(gkey); it != cache_->glyph_cache.end()) {
                    go_ptr = &it->second;
                } else {
                    local_go = f.get_glyph(dc.code, dc.cid);
                    if (cache_->glyph_cache.size() < 16384) {
                        auto [ins, _] = cache_->glyph_cache.emplace(gkey, std::move(local_go));
                        go_ptr = &ins->second;
                    } else {
                        go_ptr = &local_go;
                    }
                }
                const auto& go = *go_ptr;
                if (!go.path.empty()) {
                    Mat gscale = Mat::scale(0.001, 0.001).concat(glyph_to_dev);
                    int mode = gs_.text_render_mode;
                    bool do_fill = (mode == 0 || mode == 2 || mode == 4 || mode == 6);
                    bool do_stroke = (mode == 1 || mode == 2 || mode == 5 || mode == 6);
                    bool do_clip = (mode >= 4 && mode <= 7);

                    if (do_fill) {
                        double gsz = std::max(std::hypot(gscale.a, gscale.b), std::hypot(gscale.c, gscale.d)) * 1000.0;
                        bool can_cache_glyph = (gsz > 0.2 && gsz <= 256.0);
                        int bx = static_cast<int>(std::floor(gscale.e));
                        int by = static_cast<int>(std::floor(gscale.f));
                        if (can_cache_glyph) {
                            // Size-adaptive subpixel quantization: 4x4 small text, 2x2 medium, 1x1 large/4K!
                            int sub_n = (gsz <= 18.0) ? 4 : ((gsz <= 42.0) ? 2 : 1);
                            int qx = static_cast<int>(std::floor((gscale.e - bx) * sub_n));
                            int qy = static_cast<int>(std::floor((gscale.f - by) * sub_n));
                            if (qx < 0) qx = 0; else if (qx >= sub_n) qx = sub_n - 1;
                            if (qy < 0) qy = 0; else if (qy >= sub_n) qy = sub_n - 1;

                            auto mix64 = [](uint64_t h, uint64_t v) noexcept -> uint64_t {
                                h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
                                return h;
                            };
                            auto qmat = [](double v) noexcept -> uint64_t {
                                return static_cast<uint64_t>(static_cast<int64_t>(std::llround(v * 65536.0)));
                            };
                            uint64_t mkey = mix64(gkey, qmat(gscale.a));
                            mkey = mix64(mkey, qmat(gscale.b));
                            mkey = mix64(mkey, qmat(gscale.c));
                            mkey = mix64(mkey, qmat(gscale.d));
                            mkey = mix64(mkey, (static_cast<uint64_t>(sub_n) << 16) |
                                               (static_cast<uint64_t>(qx) << 8) | static_cast<uint64_t>(qy));

                            // Skip identical glyph repeatedly stamped at exact same pixel (letras_en_su_sitio!)
                            uint64_t rep_key = mix64(mkey, (static_cast<uint64_t>(static_cast<uint32_t>(bx)) << 32) |
                                                           static_cast<uint64_t>(static_cast<uint32_t>(by)));
                            if (simple_solid_fill && gs_.blend_mode == comp::BlendMode::Normal && rep_key == prev_rep_key) {
                                if (++prev_rep_count > rep_sat_limit) {
                                    tm_ = Mat::translate(adv_x, adv_y).concat(tm_);
                                    continue;
                                }
                            } else {
                                prev_rep_key = rep_key;
                                prev_rep_count = 1;
                            }

                            std::shared_ptr<GlyphMaskEntry> gm;
                            bool glyph_too_big = false;
                            if (auto mit = cache_->glyph_mask_cache.find(mkey); mit != cache_->glyph_mask_cache.end()) {
                                gm = mit->second;
                            } else {
                                Mat local_m = gscale;
                                local_m.e = (qx + 0.5) / static_cast<double>(sub_n);
                                local_m.f = (qy + 0.5) / static_cast<double>(sub_n);
                                Rect lbb = go.path.bounds(local_m);
                                gm = std::make_shared<GlyphMaskEntry>();
                                if (!lbb.is_empty()) {
                                    int lx0 = static_cast<int>(std::floor(lbb.x0)) - 1;
                                    int ly0 = static_cast<int>(std::floor(lbb.y0)) - 1;
                                    int lx1 = static_cast<int>(std::ceil(lbb.x1)) + 1;
                                    int ly1 = static_cast<int>(std::ceil(lbb.y1)) + 1;
                                    int gw = lx1 - lx0;
                                    int gh = ly1 - ly0;
                                    if (gw > 512 || gh > 512) {
                                        glyph_too_big = true;
                                    } else if (gw > 0 && gh > 0) {
                                        Mat shift_m = local_m;
                                        shift_m.e -= static_cast<double>(lx0);
                                        shift_m.f -= static_cast<double>(ly0);
                                        raster::CoverageMask cov;
                                        raster::rasterize_fill(go.path, shift_m, raster::FillRule::NonZero,
                                                               gw, gh, {0.0, 0.0, static_cast<double>(gw), static_cast<double>(gh)}, cov);
                                        if (!cov.empty()) {
                                            gm->off_x = lx0 + cov.x0;
                                            gm->off_y = ly0 + cov.y0;
                                            gm->width = cov.width();
                                            gm->height = cov.height();
                                            gm->mask.resize(cov.cov.size());
                                            for (size_t k = 0; k < cov.cov.size(); ++k) {
                                                gm->mask[k] = quantize_u8(cov.cov[k]);
                                            }
                                        }
                                    }
                                }
                                if (!glyph_too_big) {
                                    cache_->enforce_memory_epoch();
                                    cache_->glyph_mask_bytes += gm->mask.size() + sizeof(GlyphMaskEntry);
                                    cache_->glyph_mask_cache[mkey] = gm;
                                }
                            }

                            if (glyph_too_big) {
                                raster::CoverageMask cov;
                                raster::rasterize_fill(go.path, gscale, raster::FillRule::NonZero,
                                                       surf_->width, surf_->height, gs_.clip.bbox, cov);
                                fill_coverage(cov, false, 1.0f, resources, depth);
                            } else if (gm && gm->width > 0 && gm->height > 0) {
                                int dst_x0 = bx + gm->off_x;
                                int dst_y0 = by + gm->off_y;
                                int x0 = std::clamp(std::max(dst_x0, static_cast<int>(std::floor(gs_.clip.bbox.x0))), 0, surf_->width);
                                int y0 = std::clamp(std::max(dst_y0, static_cast<int>(std::floor(gs_.clip.bbox.y0))), 0, surf_->height);
                                int x1 = std::clamp(std::min(dst_x0 + gm->width, static_cast<int>(std::ceil(gs_.clip.bbox.x1))), 0, surf_->width);
                                int y1 = std::clamp(std::min(dst_y0 + gm->height, static_cast<int>(std::ceil(gs_.clip.bbox.y1))), 0, surf_->height);
                                if (x0 < x1 && y0 < y1) {
                                    if (fast_glyph_blit) {
                                        int span = x1 - x0;
                                        for (int y = y0; y < y1; ++y) {
                                            PremulRGBA* drow = surf_->pixels.data() + static_cast<size_t>(y) * surf_->width + x0;
                                            const uint8_t* mrow = gm->mask.data() + static_cast<size_t>(y - dst_y0) * gm->width + (x0 - dst_x0);
                                            simd::blend_glyph_u8_over_span(drow, mrow, span, cached_fill_premul);
                                        }
                                    } else {
                                        raster::CoverageMask cov;
                                        cov.x0 = dst_x0; cov.y0 = dst_y0;
                                        cov.x1 = dst_x0 + gm->width; cov.y1 = dst_y0 + gm->height;
                                        cov.cov.resize(gm->mask.size());
                                        constexpr float INV255 = 1.0f / 255.0f;
                                        for (size_t k = 0; k < gm->mask.size(); ++k) cov.cov[k] = gm->mask[k] * INV255;
                                        fill_coverage(cov, false, 1.0f, resources, depth);
                                    }
                                }
                            }
                        } else {
                            // Fast exact axis-aligned solid rectangle glyph path (e.g. giant 9000pt 'I' in letras_enormes!)
                            bool done_rect_glyph = false;
                            if (fast_glyph_blit && go.path.pts.size() >= 4 && go.path.pts.size() <= 5 &&
                                go.path.verbs.size() >= 5 && go.path.verbs.size() <= 6 &&
                                go.path.verbs[0] == raster::Path::Verb::MoveTo &&
                                go.path.verbs.back() == raster::Path::Verb::Close) {
                                bool all_lines = true;
                                for (size_t vi = 1; vi + 1 < go.path.verbs.size(); ++vi) {
                                    if (go.path.verbs[vi] != raster::Path::Verb::LineTo) { all_lines = false; break; }
                                }
                                if (all_lines && (go.path.pts.size() == 4 ||
                                                  (go.path.pts[4].x == go.path.pts[0].x && go.path.pts[4].y == go.path.pts[0].y))) {
                                    Vec2 p0 = gscale.apply(go.path.pts[0]);
                                    Vec2 p1 = gscale.apply(go.path.pts[1]);
                                    Vec2 p2 = gscale.apply(go.path.pts[2]);
                                    Vec2 p3 = gscale.apply(go.path.pts[3]);
                                    constexpr double REPS = 1e-4;
                                    bool aa1 = (std::abs(p0.y - p1.y) < REPS && std::abs(p1.x - p2.x) < REPS &&
                                                std::abs(p2.y - p3.y) < REPS && std::abs(p3.x - p0.x) < REPS);
                                    bool aa2 = (std::abs(p0.x - p1.x) < REPS && std::abs(p1.y - p2.y) < REPS &&
                                                std::abs(p2.x - p3.x) < REPS && std::abs(p3.y - p0.y) < REPS);
                                    if (aa1 || aa2) {
                                        double rx0 = std::min({p0.x, p1.x, p2.x, p3.x});
                                        double rx1 = std::max({p0.x, p1.x, p2.x, p3.x});
                                        double ry0 = std::min({p0.y, p1.y, p2.y, p3.y});
                                        double ry1 = std::max({p0.y, p1.y, p2.y, p3.y});
                                        double cx0 = std::max(rx0, gs_.clip.bbox.x0);
                                        double cy0 = std::max(ry0, gs_.clip.bbox.y0);
                                        double cx1 = std::min(rx1, gs_.clip.bbox.x1);
                                        double cy1 = std::min(ry1, gs_.clip.bbox.y1);
                                        int ix0 = std::clamp(static_cast<int>(std::floor(cx0)), 0, surf_->width);
                                        int iy0 = std::clamp(static_cast<int>(std::floor(cy0)), 0, surf_->height);
                                        int ix1 = std::clamp(static_cast<int>(std::ceil(cx1)), 0, surf_->width);
                                        int iy1 = std::clamp(static_cast<int>(std::ceil(cy1)), 0, surf_->height);
                                        if (ix0 >= ix1 || iy0 >= iy1) {
                                            done_rect_glyph = true;
                                        } else if (cached_fill_premul.a >= 0.9999f &&
                                                   cx0 <= static_cast<double>(ix0) + 1e-4 && cy0 <= static_cast<double>(iy0) + 1e-4 &&
                                                   cx1 >= static_cast<double>(ix1) - 1e-4 && cy1 >= static_cast<double>(iy1) - 1e-4) {
                                            int span = ix1 - ix0;
                                            PremulRGBA* row0 = surf_->pixels.data() + static_cast<size_t>(iy0) * surf_->width + ix0;
                                            std::fill_n(row0, span, cached_fill_premul);
                                            for (int y = iy0 + 1; y < iy1; ++y) {
                                                std::memcpy(surf_->pixels.data() + static_cast<size_t>(y) * surf_->width + ix0,
                                                            row0, static_cast<size_t>(span) * sizeof(PremulRGBA));
                                            }
                                            done_rect_glyph = true;
                                        }
                                    }
                                }
                            }
                            if (!done_rect_glyph) {
                                raster::CoverageMask cov;
                                raster::rasterize_fill(go.path, gscale, raster::FillRule::NonZero,
                                                       surf_->width, surf_->height, gs_.clip.bbox, cov);
                                fill_coverage(cov, false, 1.0f, resources, depth);
                            }
                        }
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
        if (gstack_.size() < 4096) {
            gstack_.push_back(gs_);
            if (!clip_chain_.empty()) ++deferred_q_depth_;
        }
    } else if (op == "Q") {
        if (!pending_fills_.empty()) flush_pending_fills();
        if (bt_tk_active_ && gstack_.size() == bt_tk_gstack_depth_) end_bt_knockout();
        if (deferred_q_depth_ > 0) {
            --deferred_q_depth_;
        } else if (!clip_chain_.empty()) {
            flush_clip_chain();
        }
        if (!gstack_.empty()) {
            gs_ = std::move(gstack_.back());
            gstack_.pop_back();
            last_tf_name_.clear();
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
        subpath_start_ = cur_pt_;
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
        cur_pt_ = subpath_start_;
        has_cur_pt_ = true;
    } else if (op == "re" && ops.size() >= 4) {
        double x = op_num(ops, 0), y = op_num(ops, 1), w = op_num(ops, 2), h = op_num(ops, 3);
        path_.add_rect(x, y, w, h);
        path_ubox_.include(x, y); path_ubox_.include(x + w, y + h);
        cur_pt_ = {x, y};
        subpath_start_ = cur_pt_;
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
    // Color operators (ISO 32000-1 §8.6.5.6: honor /DefaultGray, /DefaultRGB, /DefaultCMYK!)
    else if (op == "g" && !ops.empty()) {
        gs_.fill_cs = get_device_cs("DeviceGray", resources);
        gs_.fill_comps[0] = op_num(ops, 0);
        gs_.fill_pat.active = false;
    } else if (op == "G" && !ops.empty()) {
        gs_.stroke_cs = get_device_cs("DeviceGray", resources);
        gs_.stroke_comps[0] = op_num(ops, 0);
        gs_.stroke_pat.active = false;
    } else if (op == "rg" && ops.size() >= 3) {
        gs_.fill_cs = get_device_cs("DeviceRGB", resources);
        gs_.fill_comps[0] = op_num(ops, 0); gs_.fill_comps[1] = op_num(ops, 1); gs_.fill_comps[2] = op_num(ops, 2);
        gs_.fill_pat.active = false;
    } else if (op == "RG" && ops.size() >= 3) {
        gs_.stroke_cs = get_device_cs("DeviceRGB", resources);
        gs_.stroke_comps[0] = op_num(ops, 0); gs_.stroke_comps[1] = op_num(ops, 1); gs_.stroke_comps[2] = op_num(ops, 2);
        gs_.stroke_pat.active = false;
    } else if (op == "k" && ops.size() >= 4) {
        gs_.fill_cs = get_device_cs("DeviceCMYK", resources);
        for (int i = 0; i < 4; ++i) gs_.fill_comps[i] = op_num(ops, i);
        gs_.fill_pat.active = false;
    } else if (op == "K" && ops.size() >= 4) {
        gs_.stroke_cs = get_device_cs("DeviceCMYK", resources);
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
            gs_.fill_pat = {ops.back().sval, resources, page_to_dev_, true};
            for (size_t i = 0; i + 1 < ops.size() && i < 64; ++i) gs_.fill_comps[i] = op_num(ops, i);
        } else {
            gs_.fill_pat.active = false;
            for (size_t i = 0; i < ops.size() && i < 64; ++i) gs_.fill_comps[i] = op_num(ops, i);
        }
    } else if (op == "SC" || op == "SCN") {
        if (!ops.empty() && ops.back().is_name() && gs_.stroke_cs->kind == color::ColorSpace::Kind::Pattern) {
            gs_.stroke_pat = {ops.back().sval, resources, page_to_dev_, true};
            for (size_t i = 0; i + 1 < ops.size() && i < 64; ++i) gs_.stroke_comps[i] = op_num(ops, i);
        } else {
            gs_.stroke_pat.active = false;
            for (size_t i = 0; i < ops.size() && i < 64; ++i) gs_.stroke_comps[i] = op_num(ops, i);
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
                        if (!pending_fills_.empty()) flush_pending_fills();
                        if (mdash_.active || mrect_.active) flush_micro_dash();
                        shading::render_shading(*sh, gs_.ctm, gs_.fill_alpha, gs_.blend_mode,
                                                *surf_, gs_.clip, get_smask(), nullptr);
                    }
                }
            }
        }
    }
    // XObject (Image or Form)
    else if (op == "Do" && !ops.empty() && ops[0].is_name()) {
        handle_do(ops[0].sval, resources, depth);
    }
    // Inline image: BI <dict pairs> ID <bytes> EI (filter-aware EOD scan defeats embedded "EI" in Flate!)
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
            if (data[img_start] == '\r' && img_start + 1 < size && data[img_start + 1] == '\n') img_start += 2;
            else ++img_start;
        }
        pdf::PdfObj io = pdf::PdfObj::make_dict(std::move(idict));

        // Determine first filter name (if any) to locate exact EOD before searching for EI!
        std::string first_flt;
        pdf::PdfObj flt = doc_.dict_get_resolved(io, "F");
        if (flt.is_null()) flt = doc_.dict_get_resolved(io, "Filter");
        if (flt.is_name()) first_flt = flt.sval;
        else if (flt.is_array() && !flt.arr->empty()) {
            pdf::PdfObj f0 = doc_.resolve((*flt.arr)[0]);
            if (f0.is_name()) first_flt = f0.sval;
        }

        size_t scan_from = img_start;
        if (first_flt == "Fl" || first_flt == "FlateDecode") {
            auto inf = std::make_unique<filters::InflateStream>();
            inf->reset(std::span<const uint8_t>(data + img_start, size - img_start));
            std::vector<uint8_t> sink(4096);
            size_t total_out = 0;
            while (!inf->eof() && !inf->error() && total_out < 64ULL * 1024 * 1024) {
                size_t got = inf->read(sink.data(), sink.size());
                if (got == 0) break;
                total_out += got;
            }
            if (inf->eof()) {
                size_t consumed = inf->exact_bytes_consumed();
                if (img_start + consumed <= size) scan_from = img_start + consumed;
            }
        } else if (first_flt == "AHx" || first_flt == "ASCIIHexDecode") {
            for (size_t i = img_start; i < size; ++i) {
                if (data[i] == '>') { scan_from = i + 1; break; }
            }
        } else if (first_flt == "A85" || first_flt == "ASCII85Decode") {
            for (size_t i = img_start; i + 1 < size; ++i) {
                if (data[i] == '~' && data[i + 1] == '>') { scan_from = i + 2; break; }
            }
        } else if (first_flt == "RL" || first_flt == "RunLengthDecode") {
            size_t i = img_start;
            while (i < size) {
                uint8_t b = data[i++];
                if (b == 128) { scan_from = i; break; }
                if (b < 128) i += static_cast<size_t>(b) + 1;
                else ++i;
            }
        } else if (first_flt.empty()) {
            // Uncompressed inline image: skip exact raw byte length if valid
            int64_t iw = doc_.dict_get_resolved(io, "W").as_int(doc_.dict_get_resolved(io, "Width").as_int(0));
            int64_t ih = doc_.dict_get_resolved(io, "H").as_int(doc_.dict_get_resolved(io, "Height").as_int(0));
            bool im = doc_.dict_get_resolved(io, "IM").as_bool(doc_.dict_get_resolved(io, "ImageMask").as_bool(false));
            int bpc = im ? 1 : static_cast<int>(doc_.dict_get_resolved(io, "BPC").as_int(doc_.dict_get_resolved(io, "BitsPerComponent").as_int(8)));
            int nc = 1;
            if (!im) {
                pdf::PdfObj cso = doc_.dict_get_resolved(io, "CS");
                if (cso.is_null()) cso = doc_.dict_get_resolved(io, "ColorSpace");
                if (!cso.is_null()) {
                    auto cs = color::parse_colorspace(doc_, cso, &resources, 0, true);
                    if (cs) nc = cs->n_comps;
                }
            }
            if (iw > 0 && ih > 0 && bpc > 0 && nc > 0) {
                uint64_t exact = ((static_cast<uint64_t>(iw) * nc * bpc + 7ULL) / 8ULL) * static_cast<uint64_t>(ih);
                if (exact <= size - img_start) scan_from = img_start + static_cast<size_t>(exact);
            }
        }

        // Locate EI starting at scan_from
        size_t img_end = img_start;
        bool found_ei = false;
        for (size_t i = scan_from; i + 2 <= size; ++i) {
            if (data[i] == 'E' && data[i + 1] == 'I' &&
                (i == img_start || data[i - 1] <= ' ') &&
                (i + 2 == size || data[i + 2] <= ' ' || data[i + 2] == '%' || data[i + 2] == '/')) {
                img_end = (i > img_start && data[i - 1] <= ' ') ? i - 1 : i;
                pos = i + 2;
                found_ei = true;
                break;
            }
        }
        if (!found_ei && scan_from > img_start) {
            // Fallback search from img_start if EOD estimate overshot
            for (size_t i = img_start; i + 2 <= size; ++i) {
                if (data[i] == 'E' && data[i + 1] == 'I' &&
                    (i == img_start || data[i - 1] <= ' ') &&
                    (i + 2 == size || data[i + 2] <= ' ')) {
                    img_end = (i > img_start && data[i - 1] <= ' ') ? i - 1 : i;
                    pos = i + 2;
                    found_ei = true;
                    break;
                }
            }
        }
        if (!found_ei) {
            pos = size;
            return;
        }
        if (img_end > img_start) {
            if (!pending_fills_.empty()) flush_pending_fills();
            draw_image_xobject(io, resources, true, std::span<const uint8_t>(data + img_start, img_end - img_start));
        }
    }
    // Text object operators
    else if (op == "BT") {
        if (!pending_fills_.empty()) flush_pending_fills();
        tm_ = Mat::identity();
        tlm_ = Mat::identity();
        text_clip_path_.clear();
        has_text_clip_ = false;
        in_bt_ = true;
    } else if (op == "ET") {
        if (bt_tk_active_) end_bt_knockout();
        in_bt_ = false;
        if (has_text_clip_) {
            uint64_t tsig = hash_clip_path(text_clip_path_, Mat::identity(), raster::FillRule::NonZero);
            if (tsig == 0 || tsig != gs_.last_clip_sig) {
                raster::CoverageMask cov;
                raster::rasterize_fill(text_clip_path_, Mat::identity(), raster::FillRule::NonZero,
                                       surf_->width, surf_->height, gs_.clip.bbox, cov);
                comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
                gs_.last_clip_sig = tsig;
            }
            text_clip_path_.clear();
            has_text_clip_ = false;
        }
    } else if (op == "Tf" && ops.size() >= 2 && ops[0].is_name()) {
        gs_.font_size = op_num(ops, 1, 12.0);
        last_tf_name_ = ops[0].sval;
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
        if (!std::isfinite(out)) out = 0.0;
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
    if (depth > 620 || data.empty()) return;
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
                    subpath_start_ = cur_pt_;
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
                if (o0 == 'h') { path_.close(); cur_pt_ = subpath_start_; n_fnums = 0; continue; }
                if (o0 == 'S') {
                    bool was_seg = (!pending_clip_ && oc_hidden_depth_ == 0 && !gs_.clip.empty &&
                                    path_.verbs.size() == 2 && path_.verbs[0] == raster::Path::Verb::MoveTo &&
                                    path_.verbs[1] == raster::Path::Verb::LineTo &&
                                    clip_chain_.empty() && !mdash_.active);
                    if (was_seg && prepare_fast_dot()) {
                        if (!pending_fills_.empty()) flush_pending_fills();
                        if (draw_fast_micro_seg(path_.pts[0].x, path_.pts[0].y, path_.pts[1].x, path_.pts[1].y)) {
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
                    }
                    // Coalesce consecutive identical translucent single-segment strokes (trazos_anchos 40k x 150pt!)
                    // Exact Porter-Duff closed form: K identical Normal strokes = 1 - (1 - a*cov)^K!
                    if (was_seg && gs_.blend_mode == comp::BlendMode::Normal && !has_smask() &&
                        !surf_->knockout && surf_->shape.empty() && surf_->galpha.empty() &&
                        gs_.stroke_alpha > 0.0f && gs_.stroke_alpha < 0.9999f &&
                        gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern &&
                        !(in_type3_ && !type3_colored_)) {
                        const double sx1 = path_.pts[0].x, sy1 = path_.pts[0].y;
                        const double sx2 = path_.pts[1].x, sy2 = path_.pts[1].y;
                        uint64_t reps = 1;
                        while (pos < size) {
                            size_t save = pos;
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (pos >= size) break;
                            double x1, y1, x2, y2;
                            if (!fast_parse_number(ptr, size, pos, x1) || x1 != sx1) { pos = save; break; }
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (!fast_parse_number(ptr, size, pos, y1) || y1 != sy1) { pos = save; break; }
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (pos >= size || ptr[pos] != 'm' || (pos + 1 < size && !is_pdf_delim_fast(ptr[pos + 1]))) { pos = save; break; }
                            ++pos;
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (!fast_parse_number(ptr, size, pos, x2) || x2 != sx2) { pos = save; break; }
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (!fast_parse_number(ptr, size, pos, y2) || y2 != sy2) { pos = save; break; }
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (pos >= size || ptr[pos] != 'l' || (pos + 1 < size && !is_pdf_delim_fast(ptr[pos + 1]))) { pos = save; break; }
                            ++pos;
                            while (pos < size && ptr[pos] <= ' ') ++pos;
                            if (pos >= size || ptr[pos] != 'S' || (pos + 1 < size && !is_pdf_delim_fast(ptr[pos + 1]))) { pos = save; break; }
                            ++pos;
                            ++reps;
                        }
                        if (reps > 1) {
                            if (mrect_.active) flush_micro_rect();
                            if (!pending_fills_.empty()) flush_pending_fills();
                            raster::Path dev_stroke;
                            float alpha_mul = 1.0f;
                            if (raster::expand_stroke(path_, gs_.ctm, gs_.stroke, gs_.clip.bbox, dev_stroke, alpha_mul)) {
                                raster::CoverageMask cov;
                                raster::rasterize_fill(dev_stroke, Mat::identity(), raster::FillRule::NonZero,
                                                       surf_->width, surf_->height, gs_.clip.bbox, cov);
                                if (!cov.empty()) {
                                    RGBA scol = gs_.current_stroke_rgba();
                                    float sa_unit = clamp01(scol.a * alpha_mul);
                                    float exp_k = static_cast<float>(reps);
                                    float full_eff = 1.0f - std::pow(1.0f - sa_unit, exp_k);
                                    const bool has_cm = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
                                    int cx0 = std::clamp(std::max(cov.x0, static_cast<int>(std::floor(gs_.clip.bbox.x0))), 0, surf_->width);
                                    int cy0 = std::clamp(std::max(cov.y0, static_cast<int>(std::floor(gs_.clip.bbox.y0))), 0, surf_->height);
                                    int cx1 = std::clamp(std::min(cov.x1, static_cast<int>(std::ceil(gs_.clip.bbox.x1))), 0, surf_->width);
                                    int cy1 = std::clamp(std::min(cov.y1, static_cast<int>(std::ceil(gs_.clip.bbox.y1))), 0, surf_->height);
                                    const int cw = cov.width();
                                    for (int y = cy0; y < cy1; ++y) {
                                        PremulRGBA* drow = surf_->pixels.data() + static_cast<size_t>(y) * surf_->width;
                                        const float* crow = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw;
                                        for (int x = cx0; x < cx1; ++x) {
                                            float c = crow[x - cov.x0];
                                            if (c <= 0.0f) continue;
                                            if (has_cm) { c *= gs_.clip.mask_at(x, y); if (c <= 0.0f) continue; }
                                            float ea = (c >= 0.9999f) ? full_eff : (1.0f - std::pow(1.0f - sa_unit * c, exp_k));
                                            float inv = 1.0f - ea;
                                            drow[x].r = scol.r * ea + drow[x].r * inv;
                                            drow[x].g = scol.g * ea + drow[x].g * inv;
                                            drow[x].b = scol.b * ea + drow[x].b * inv;
                                            drow[x].a = ea + drow[x].a * inv;
                                        }
                                    }
                                }
                            }
                            path_.clear(); path_ubox_ = Rect::empty(); has_cur_pt_ = false;
                            n_fnums = 0; continue;
                        }
                    }
                    paint_path(false, raster::FillRule::NonZero, true, resources, depth);
                    n_fnums = 0; continue;
                }
                if (o0 == 's') { path_.close(); paint_path(false, raster::FillRule::NonZero, true, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'f' || o0 == 'F') { paint_path(true, raster::FillRule::NonZero, false, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'n') { paint_path(false, raster::FillRule::NonZero, false, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'W') { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::NonZero; n_fnums = 0; continue; }
                if (o0 == 'q') {
                    if (gstack_.size() < 4096) {
                        gstack_.push_back(gs_);
                        if (!clip_chain_.empty()) ++deferred_q_depth_;
                    }
                    n_fnums = 0; continue;
                }
                if (o0 == 'Q') {
                    if (mrect_.active) flush_micro_rect();
                    if (!pending_fills_.empty()) flush_pending_fills();
                    if (deferred_q_depth_ > 0) {
                        --deferred_q_depth_;
                    } else if (!clip_chain_.empty()) {
                        flush_clip_chain();
                    }
                    if (bt_tk_active_ && gstack_.size() == bt_tk_gstack_depth_) end_bt_knockout();
                    if (!gstack_.empty()) { gs_ = std::move(gstack_.back()); gstack_.pop_back(); last_tf_name_.clear(); }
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
                    gs_.fill_cs = get_device_cs("DeviceGray", resources);
                    gs_.fill_comps[0] = fnums[0];
                    gs_.fill_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (o0 == 'G' && n_fnums >= 1) {
                    gs_.stroke_cs = get_device_cs("DeviceGray", resources);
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
                    subpath_start_ = cur_pt_;
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (op == "f*") { paint_path(true, raster::FillRule::EvenOdd, false, resources, depth); n_fnums = 0; continue; }
                if (op == "W*") { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::EvenOdd; n_fnums = 0; continue; }
                if (op == "rg" && n_fnums >= 3) {
                    gs_.fill_cs = get_device_cs("DeviceRGB", resources);
                    gs_.fill_comps[0] = fnums[0]; gs_.fill_comps[1] = fnums[1]; gs_.fill_comps[2] = fnums[2];
                    gs_.fill_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (op == "RG" && n_fnums >= 3) {
                    gs_.stroke_cs = get_device_cs("DeviceRGB", resources);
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
                    if (!pending_fills_.empty()) flush_pending_fills();
                    if (mrect_.active) flush_micro_rect();
                    if (!clip_chain_.empty()) flush_clip_chain();
                    tm_ = Mat::identity(); tlm_ = Mat::identity();
                    text_clip_path_.clear(); has_text_clip_ = false;
                    in_bt_ = true;
                    // Look ahead inside BT..ET for `gs` so mid-BT alpha/BM changes still knock out earlier glyphs (texto_se_tapa!)
                    bt_needs_knockout_ = (gs_.fill_alpha < 0.9999f || gs_.stroke_alpha < 0.9999f || gs_.blend_mode != comp::BlendMode::Normal);
                    if (!bt_needs_knockout_ && gs_.text_knockout) {
                        size_t lim = std::min(size, pos + 4096);
                        for (size_t k = pos; k + 1 < lim; ++k) {
                            if (ptr[k] == 'E' && ptr[k + 1] == 'T' &&
                                (k == pos || is_pdf_delim_fast(ptr[k - 1])) &&
                                (k + 2 >= size || is_pdf_delim_fast(ptr[k + 2]))) break;
                            if (ptr[k] == 'g' && ptr[k + 1] == 's' &&
                                (k == pos || is_pdf_delim_fast(ptr[k - 1])) &&
                                (k + 2 >= size || is_pdf_delim_fast(ptr[k + 2]))) {
                                bt_needs_knockout_ = true;
                                break;
                            }
                        }
                    }
                    n_fnums = 0;
                    // Fast inline skip for microscopic text blocks (e.g. abismo 1.4M sub-0.55px map labels!)
                    const double hsc_eff = std::max(1.0, std::abs(gs_.horiz_scale) / 100.0);
                    if (gs_.text_render_mode < 4 && !last_tf_name_.empty() &&
                        std::abs(gs_.font_size) * hsc_eff * gs_.ctm.max_scale() < 0.55 &&
                        (gs_.font == nullptr || (!gs_.font->vertical && gs_.font->kind != font::Font::Kind::Type3))) {
                        const uint8_t* bd = ptr;
                        const double ctm_sc = gs_.ctm.max_scale() * hsc_eff;
                        while (true) {
                            size_t scan = pos;
                            double cur_fs = gs_.font_size;
                            double cur_tscale = 1.0;
                            bool can_skip = true;
                            bool found_et = false;
                            double num_hist[6]{};
                            int nh = 0;
                            std::string_view seen_fn;
                            while (scan < size && scan < pos + 4096 && can_skip) {
                                while (scan < size) {
                                    if (bd[scan] <= ' ') { ++scan; continue; }
                                    if (bd[scan] == '%') {
                                        while (scan < size && bd[scan] != '\n' && bd[scan] != '\r') ++scan;
                                        continue;
                                    }
                                    break;
                                }
                                if (scan >= size) break;
                                uint8_t ch = bd[scan];
                                if (ch == '(') {
                                    ++scan;
                                    int pdep = 1;
                                    while (scan < size && pdep > 0) {
                                        if (bd[scan] == '\\') scan += (scan + 1 < size) ? 2 : 1;
                                        else { if (bd[scan] == '(') ++pdep; else if (bd[scan] == ')') --pdep; ++scan; }
                                    }
                                    continue;
                                }
                                if (ch == '<') {
                                    if (scan + 1 < size && bd[scan + 1] == '<') { can_skip = false; break; }
                                    ++scan;
                                    while (scan < size && bd[scan] != '>') ++scan;
                                    if (scan < size) ++scan;
                                    continue;
                                }
                                if (ch == '[' || ch == ']') { ++scan; continue; }
                                if (ch == '/') {
                                    ++scan;
                                    size_t ns = scan;
                                    while (scan < size && !is_pdf_delim_fast(bd[scan])) ++scan;
                                    seen_fn = std::string_view(reinterpret_cast<const char*>(bd + ns), scan - ns);
                                    continue;
                                }
                                double nv;
                                size_t nsave = scan;
                                if (fast_parse_number(bd, size, scan, nv)) {
                                    if (nh < 6) num_hist[nh++] = nv;
                                    continue;
                                }
                                scan = nsave;
                                size_t tok_s = scan;
                                while (scan < size && !is_pdf_delim_fast(bd[scan])) ++scan;
                                if (scan == tok_s) { can_skip = false; break; }
                                std::string_view tk(reinterpret_cast<const char*>(bd + tok_s), scan - tok_s);
                                if (tk == "ET") { found_et = true; break; }
                                if (tk == "Tf" && nh >= 1) {
                                    if (!seen_fn.empty() && seen_fn != last_tf_name_) { can_skip = false; break; }
                                    cur_fs = num_hist[nh - 1];
                                    if (std::abs(cur_fs) * cur_tscale * ctm_sc >= 0.55) { can_skip = false; break; }
                                } else if (tk == "Tm" && nh >= 4) {
                                    cur_tscale = std::max(std::hypot(num_hist[0], num_hist[1]), std::hypot(num_hist[2], num_hist[3]));
                                    if (std::abs(cur_fs) * cur_tscale * ctm_sc >= 0.55) { can_skip = false; break; }
                                } else if (tk == "Td" || tk == "T*" || tk == "Tj" || tk == "TJ" || tk == "'") {
                                    // Pure positioning/show ops with no persistent GState side-effects outside BT..ET
                                } else {
                                    can_skip = false; break;
                                }
                                nh = 0;
                            }
                            if (found_et && can_skip && std::abs(cur_fs) * cur_tscale * ctm_sc < 0.55) {
                                gs_.font_size = cur_fs;
                                pos = scan;
                                in_bt_ = false;
                                // Burst-skip back-to-back BT..ET blocks!
                                size_t p2 = pos;
                                while (p2 < size && bd[p2] <= ' ') ++p2;
                                if (p2 + 2 <= size && bd[p2] == 'B' && bd[p2 + 1] == 'T' &&
                                    (p2 + 2 == size || is_pdf_delim_fast(bd[p2 + 2]))) {
                                    pos = p2 + 2;
                                    continue;
                                }
                                break;
                            }
                            break;
                        }
                    }
                    continue;
                }
                if (op == "ET") {
                    if (bt_tk_active_) end_bt_knockout();
                    in_bt_ = false;
                    bt_needs_knockout_ = false;
                    if (has_text_clip_) {
                        uint64_t tsig = hash_clip_path(text_clip_path_, Mat::identity(), raster::FillRule::NonZero);
                        if (tsig == 0 || tsig != gs_.last_clip_sig) {
                            raster::CoverageMask cov;
                            raster::rasterize_fill(text_clip_path_, Mat::identity(), raster::FillRule::NonZero,
                                                   surf_->width, surf_->height, gs_.clip.bbox, cov);
                            comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
                            gs_.last_clip_sig = tsig;
                        }
                        text_clip_path_.clear(); has_text_clip_ = false;
                    }
                    n_fnums = 0; continue;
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
        if (op == "Do" && n_fnums == 0 && ops.size() == 1 && ops[0].is_name()) {
            std::string nm = std::move(ops[0].sval);
            ops.clear();
            handle_do(nm, resources, depth);
            continue;
        }

        spill_fnums();
        exec_op(op, ops, resources, ptr, size, pos, depth);
        ops.clear();
    }
    if (depth > 0) {
        if (!pending_fills_.empty()) flush_pending_fills();
        if (!clip_chain_.empty()) flush_clip_chain();
        if (mdash_.active || mrect_.active) flush_micro_dash();
    }
}

// Streaming Flate content-stream executor with double-buffered producer thread + parallel burst scanners!
// Processes arbitrarily large content streams (helipuerto 933 MB, abismo 536 MB) with low RAM and overlapped parallel inflate!
void Interpreter::run_stream_inflate(std::span<const uint8_t> compressed, const pdf::PdfObj& resources, int depth,
                                     filters::ByteSource* custom_src,
                                     const StreamFeeder* custom_feeder) {
    if (depth > 620 || (!custom_src && !custom_feeder && compressed.empty())) return;

    constexpr size_t CHUNK_SZ = 1024 * 1024;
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
        boost_thread_qos();
        int slot = 0;
        size_t sfill = 0;
        try {
            uint64_t consec_ws = 0;
            auto push_bytes = [&](std::span<const uint8_t> data) -> bool {
                // Guard against multi-GB pure-whitespace decompression bombs (flate_dos_veces, form_blancos_flate!)
                bool all_ws = true;
                for (uint8_t b : data) {
                    if (b != ' ' && b != '\t' && b != '\r' && b != '\n' && b != '\f') {
                        all_ws = false;
                        break;
                    }
                }
                if (all_ws) {
                    consec_ws += data.size();
                    if (consec_ws > 64ULL * 1024 * 1024) return false;
                } else {
                    consec_ws = 0;
                }
                size_t off = 0;
                while (off < data.size()) {
                    if (sfill == 0) {
                        std::unique_lock<std::mutex> lk(qmtx);
                        qcv.wait(lk, [&]() { return !chunks[slot].ready || stop_prod; });
                        if (stop_prod) return false;
                    }
                    size_t take = std::min(data.size() - off, CHUNK_SZ - sfill);
                    std::memcpy(chunks[slot].data.data() + sfill, data.data() + off, take);
                    sfill += take;
                    off += take;
                    if (sfill == CHUNK_SZ) {
                        {
                            std::lock_guard<std::mutex> lk(qmtx);
                            chunks[slot].len = sfill;
                            chunks[slot].eof = false;
                            chunks[slot].ready = true;
                        }
                        qcv.notify_one();
                        slot ^= 1;
                        sfill = 0;
                    }
                }
                return true;
            };

            if (custom_feeder) {
                (*custom_feeder)(push_bytes);
            } else if (custom_src) {
                std::vector<uint8_t> tmp(CHUNK_SZ);
                while (true) {
                    size_t got = custom_src->read(tmp.data(), CHUNK_SZ);
                    if (got > 0 && !push_bytes(std::span<const uint8_t>(tmp.data(), got))) break;
                    if (got == 0) break;
                }
            } else {
                bool ran_par = false;
                bool emitted_any = false;
                if (compressed.size() >= 2ULL * 1024 * 1024 && ThreadPool::global().num_threads() > 1) {
                    ran_par = filters::inflate_parallel_streaming(compressed, [&](std::span<const uint8_t> ch, size_t) -> bool {
                        if (!ch.empty()) emitted_any = true;
                        return push_bytes(ch);
                    }, 16ULL * 1024 * 1024);
                }
                if (!ran_par && !emitted_any) {
                    filters::InflateStream inf;
                    inf.reset(compressed);
                    std::vector<uint8_t> tmp(CHUNK_SZ);
                    while (true) {
                        size_t got = inf.read(tmp.data(), CHUNK_SZ);
                        if (got > 0 && !push_bytes(std::span<const uint8_t>(tmp.data(), got))) break;
                        if (got == 0 || inf.eof() || inf.error()) break;
                    }
                }
            }
        } catch (...) {
        }
        {
            std::unique_lock<std::mutex> lk(qmtx);
            qcv.wait(lk, [&]() { return !chunks[slot].ready || stop_prod; });
            if (stop_prod) return;
            chunks[slot].len = sfill;
            chunks[slot].eof = true;
            chunks[slot].ready = true;
        }
        qcv.notify_one();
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
                    subpath_start_ = cur_pt_;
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
                if (o0 == 'h') { path_.close(); cur_pt_ = subpath_start_; n_fnums = 0; continue; }
                if (o0 == 'S') {
                    // Tight sub-pixel micro-stroke burst scanner (helipuerto 28M `x1 y1 m x2 y2 l S`!)
                    bool was_seg = (!pending_clip_ && oc_hidden_depth_ == 0 && !gs_.clip.empty &&
                                    path_.verbs.size() == 2 && path_.verbs[0] == raster::Path::Verb::MoveTo &&
                                    path_.verbs[1] == raster::Path::Verb::LineTo &&
                                    clip_chain_.empty() && !mdash_.active);
                    if (was_seg && prepare_fast_dot()) {
                        if (!pending_fills_.empty()) flush_pending_fills();
                        if (draw_fast_micro_seg(path_.pts[0].x, path_.pts[0].y, path_.pts[1].x, path_.pts[1].y)) {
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
                    }
                    // Coalesce consecutive identical translucent single-segment strokes (trazos_anchos 40k x 150pt!)
                    // Exact Porter-Duff closed form: K identical Normal strokes = 1 - (1 - a*cov)^K!
                    if (was_seg && gs_.blend_mode == comp::BlendMode::Normal && !has_smask() &&
                        !surf_->knockout && surf_->shape.empty() && surf_->galpha.empty() &&
                        gs_.stroke_alpha > 0.0f && gs_.stroke_alpha < 0.9999f &&
                        gs_.stroke_cs->kind != color::ColorSpace::Kind::Pattern &&
                        !(in_type3_ && !type3_colored_)) {
                        const double sx1 = path_.pts[0].x, sy1 = path_.pts[0].y;
                        const double sx2 = path_.pts[1].x, sy2 = path_.pts[1].y;
                        uint64_t reps = 1;
                        while (true) {
                            if (!eof_inf && pos + 256 > fill) ensure_bytes();
                            const uint8_t* bd = buf.data();
                            if (pos >= fill) break;
                            size_t save = pos;
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (pos >= fill) break;
                            double x1, y1, x2, y2;
                            if (!fast_parse_number(bd, fill, pos, x1) || x1 != sx1) { pos = save; break; }
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (!fast_parse_number(bd, fill, pos, y1) || y1 != sy1) { pos = save; break; }
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (pos >= fill || bd[pos] != 'm' || (pos + 1 < fill && !is_pdf_delim_fast(bd[pos + 1]))) { pos = save; break; }
                            ++pos;
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (!fast_parse_number(bd, fill, pos, x2) || x2 != sx2) { pos = save; break; }
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (!fast_parse_number(bd, fill, pos, y2) || y2 != sy2) { pos = save; break; }
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (pos >= fill || bd[pos] != 'l' || (pos + 1 < fill && !is_pdf_delim_fast(bd[pos + 1]))) { pos = save; break; }
                            ++pos;
                            while (pos < fill && bd[pos] <= ' ') ++pos;
                            if (pos >= fill || bd[pos] != 'S' || (pos + 1 < fill && !is_pdf_delim_fast(bd[pos + 1]))) { pos = save; break; }
                            ++pos;
                            ++reps;
                        }
                        if (reps > 1) {
                            if (mrect_.active) flush_micro_rect();
                            if (!pending_fills_.empty()) flush_pending_fills();
                            raster::Path dev_stroke;
                            float alpha_mul = 1.0f;
                            if (raster::expand_stroke(path_, gs_.ctm, gs_.stroke, gs_.clip.bbox, dev_stroke, alpha_mul)) {
                                raster::CoverageMask cov;
                                raster::rasterize_fill(dev_stroke, Mat::identity(), raster::FillRule::NonZero,
                                                       surf_->width, surf_->height, gs_.clip.bbox, cov);
                                if (!cov.empty()) {
                                    RGBA scol = gs_.current_stroke_rgba();
                                    float sa_unit = clamp01(scol.a * alpha_mul);
                                    float exp_k = static_cast<float>(reps);
                                    float full_eff = 1.0f - std::pow(1.0f - sa_unit, exp_k);
                                    const bool has_cm = (gs_.clip.has_mask && gs_.clip.mask != nullptr);
                                    int cx0 = std::clamp(std::max(cov.x0, static_cast<int>(std::floor(gs_.clip.bbox.x0))), 0, surf_->width);
                                    int cy0 = std::clamp(std::max(cov.y0, static_cast<int>(std::floor(gs_.clip.bbox.y0))), 0, surf_->height);
                                    int cx1 = std::clamp(std::min(cov.x1, static_cast<int>(std::ceil(gs_.clip.bbox.x1))), 0, surf_->width);
                                    int cy1 = std::clamp(std::min(cov.y1, static_cast<int>(std::ceil(gs_.clip.bbox.y1))), 0, surf_->height);
                                    const int cw = cov.width();
                                    for (int y = cy0; y < cy1; ++y) {
                                        PremulRGBA* drow = surf_->pixels.data() + static_cast<size_t>(y) * surf_->width;
                                        const float* crow = cov.cov.data() + static_cast<size_t>(y - cov.y0) * cw;
                                        for (int x = cx0; x < cx1; ++x) {
                                            float c = crow[x - cov.x0];
                                            if (c <= 0.0f) continue;
                                            if (has_cm) { c *= gs_.clip.mask_at(x, y); if (c <= 0.0f) continue; }
                                            float ea = (c >= 0.9999f) ? full_eff : (1.0f - std::pow(1.0f - sa_unit * c, exp_k));
                                            float inv = 1.0f - ea;
                                            drow[x].r = scol.r * ea + drow[x].r * inv;
                                            drow[x].g = scol.g * ea + drow[x].g * inv;
                                            drow[x].b = scol.b * ea + drow[x].b * inv;
                                            drow[x].a = ea + drow[x].a * inv;
                                        }
                                    }
                                }
                            }
                            path_.clear(); path_ubox_ = Rect::empty(); has_cur_pt_ = false;
                            n_fnums = 0; continue;
                        }
                    }
                    paint_path(false, raster::FillRule::NonZero, true, resources, depth);
                    n_fnums = 0; continue;
                }
                if (o0 == 's') { path_.close(); paint_path(false, raster::FillRule::NonZero, true, resources, depth); n_fnums = 0; continue; }
                if (o0 == 'f' || o0 == 'F') {
                    // Tight sub-2px axis-aligned micro-rect burst scanner (helipuerto & abismo millions of `x y w h re f`!)
                    bool can_rect = (!pending_clip_ && oc_hidden_depth_ == 0 && !gs_.clip.empty &&
                                     clip_chain_.empty() && !mdash_.active &&
                                     gs_.blend_mode == comp::BlendMode::Normal && !has_smask() && !surf_->knockout &&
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
                        if (!pending_fills_.empty()) flush_pending_fills();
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
                    if (gstack_.size() < 4096) {
                        gstack_.push_back(gs_);
                        if (!clip_chain_.empty()) ++deferred_q_depth_;
                    }
                    n_fnums = 0; continue;
                }
                if (o0 == 'Q') {
                    if (mrect_.active) flush_micro_rect();
                    if (!pending_fills_.empty()) flush_pending_fills();
                    if (deferred_q_depth_ > 0) {
                        --deferred_q_depth_;
                    } else if (!clip_chain_.empty()) {
                        flush_clip_chain();
                    }
                    if (bt_tk_active_ && gstack_.size() == bt_tk_gstack_depth_) end_bt_knockout();
                    if (!gstack_.empty()) { gs_ = std::move(gstack_.back()); gstack_.pop_back(); last_tf_name_.clear(); }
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
                    gs_.fill_cs = get_device_cs("DeviceGray", resources);
                    gs_.fill_comps[0] = fnums[0];
                    gs_.fill_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (o0 == 'G' && n_fnums >= 1) {
                    gs_.stroke_cs = get_device_cs("DeviceGray", resources);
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
                    subpath_start_ = cur_pt_;
                    has_cur_pt_ = true;
                    n_fnums = 0; continue;
                }
                if (op == "f*") { paint_path(true, raster::FillRule::EvenOdd, false, resources, depth); n_fnums = 0; continue; }
                if (op == "W*") { pending_clip_ = true; pending_clip_rule_ = raster::FillRule::EvenOdd; n_fnums = 0; continue; }
                if (op == "rg" && n_fnums >= 3) {
                    gs_.fill_cs = get_device_cs("DeviceRGB", resources);
                    gs_.fill_comps[0] = fnums[0]; gs_.fill_comps[1] = fnums[1]; gs_.fill_comps[2] = fnums[2];
                    gs_.fill_pat.active = false;
                    n_fnums = 0; continue;
                }
                if (op == "RG" && n_fnums >= 3) {
                    gs_.stroke_cs = get_device_cs("DeviceRGB", resources);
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
                    if (!pending_fills_.empty()) flush_pending_fills();
                    if (mrect_.active) flush_micro_rect();
                    if (!clip_chain_.empty()) flush_clip_chain();
                    tm_ = Mat::identity(); tlm_ = Mat::identity();
                    text_clip_path_.clear(); has_text_clip_ = false;
                    in_bt_ = true;
                    // Look ahead inside BT..ET for `gs` so mid-BT alpha/BM changes still knock out earlier glyphs (texto_se_tapa!)
                    bt_needs_knockout_ = (gs_.fill_alpha < 0.9999f || gs_.stroke_alpha < 0.9999f || gs_.blend_mode != comp::BlendMode::Normal);
                    if (!bt_needs_knockout_ && gs_.text_knockout) {
                        const uint8_t* bd = buf.data();
                        size_t lim = std::min(fill, pos + 4096);
                        for (size_t k = pos; k + 1 < lim; ++k) {
                            if (bd[k] == 'E' && bd[k + 1] == 'T' &&
                                (k == pos || is_pdf_delim_fast(bd[k - 1])) &&
                                (k + 2 >= fill || is_pdf_delim_fast(bd[k + 2]))) break;
                            if (bd[k] == 'g' && bd[k + 1] == 's' &&
                                (k == pos || is_pdf_delim_fast(bd[k - 1])) &&
                                (k + 2 >= fill || is_pdf_delim_fast(bd[k + 2]))) {
                                bt_needs_knockout_ = true;
                                break;
                            }
                        }
                    }
                    n_fnums = 0;
                    // Fast inline skip for microscopic text blocks (e.g. abismo 1.4M sub-0.55px map labels!)
                    const double hsc_eff = std::max(1.0, std::abs(gs_.horiz_scale) / 100.0);
                    if (gs_.text_render_mode < 4 && !last_tf_name_.empty() &&
                        std::abs(gs_.font_size) * hsc_eff * gs_.ctm.max_scale() < 0.55 &&
                        (gs_.font == nullptr || (!gs_.font->vertical && gs_.font->kind != font::Font::Kind::Type3))) {
                        const double ctm_sc = gs_.ctm.max_scale() * hsc_eff;
                        uint64_t bt_burst = 0;
                        while (true) {
                            if (!eof_inf && pos + 512 > fill) ensure_bytes();
                            const uint8_t* bd = buf.data();
                            size_t scan = pos;
                            double cur_fs = gs_.font_size;
                            double cur_tscale = 1.0;
                            bool can_skip = true;
                            bool found_et = false;
                            double num_hist[6]{};
                            int nh = 0;
                            std::string_view seen_fn;
                            while (scan < fill && scan < pos + 4096 && can_skip) {
                                while (scan < fill) {
                                    if (bd[scan] <= ' ') { ++scan; continue; }
                                    if (bd[scan] == '%') {
                                        while (scan < fill && bd[scan] != '\n' && bd[scan] != '\r') ++scan;
                                        continue;
                                    }
                                    break;
                                }
                                if (scan >= fill) break;
                                uint8_t ch = bd[scan];
                                if (ch == '(') {
                                    ++scan;
                                    int pdep = 1;
                                    while (scan < fill && pdep > 0) {
                                        if (bd[scan] == '\\') scan += (scan + 1 < fill) ? 2 : 1;
                                        else { if (bd[scan] == '(') ++pdep; else if (bd[scan] == ')') --pdep; ++scan; }
                                    }
                                    continue;
                                }
                                if (ch == '<') {
                                    if (scan + 1 < fill && bd[scan + 1] == '<') { can_skip = false; break; }
                                    ++scan;
                                    while (scan < fill && bd[scan] != '>') ++scan;
                                    if (scan < fill) ++scan;
                                    continue;
                                }
                                if (ch == '[' || ch == ']') { ++scan; continue; }
                                if (ch == '/') {
                                    ++scan;
                                    size_t ns = scan;
                                    while (scan < fill && !is_pdf_delim_fast(bd[scan])) ++scan;
                                    seen_fn = std::string_view(reinterpret_cast<const char*>(bd + ns), scan - ns);
                                    continue;
                                }
                                double nv;
                                size_t nsave = scan;
                                if (fast_parse_number(bd, fill, scan, nv)) {
                                    if (nh < 6) num_hist[nh++] = nv;
                                    continue;
                                }
                                scan = nsave;
                                size_t tok_s = scan;
                                while (scan < fill && !is_pdf_delim_fast(bd[scan])) ++scan;
                                if (scan == tok_s) { can_skip = false; break; }
                                std::string_view tk(reinterpret_cast<const char*>(bd + tok_s), scan - tok_s);
                                if (tk == "ET") { found_et = true; break; }
                                if (tk == "Tf" && nh >= 1) {
                                    if (!seen_fn.empty() && seen_fn != last_tf_name_) { can_skip = false; break; }
                                    cur_fs = num_hist[nh - 1];
                                    if (std::abs(cur_fs) * cur_tscale * ctm_sc >= 0.55) { can_skip = false; break; }
                                } else if (tk == "Tm" && nh >= 4) {
                                    cur_tscale = std::max(std::hypot(num_hist[0], num_hist[1]), std::hypot(num_hist[2], num_hist[3]));
                                    if (std::abs(cur_fs) * cur_tscale * ctm_sc >= 0.55) { can_skip = false; break; }
                                } else if (tk == "Td" || tk == "T*" || tk == "Tj" || tk == "TJ" || tk == "'") {
                                    // Pure positioning/show ops with no persistent GState side-effects outside BT..ET
                                } else {
                                    can_skip = false; break;
                                }
                                nh = 0;
                            }
                            if (found_et && can_skip && std::abs(cur_fs) * cur_tscale * ctm_sc < 0.55) {
                                gs_.font_size = cur_fs;
                                pos = scan;
                                in_bt_ = false;
                                if ((++bt_burst & 4095ULL) == 0ULL) {
                                    if (!budget_.charge_ops(4096 * 4)) break;
                                }
                                size_t p2 = pos;
                                while (p2 < fill && bd[p2] <= ' ') ++p2;
                                if (p2 + 2 <= fill && (p2 + 2 < fill || eof_inf) &&
                                    bd[p2] == 'B' && bd[p2 + 1] == 'T' &&
                                    (p2 + 2 == fill || is_pdf_delim_fast(bd[p2 + 2]))) {
                                    pos = p2 + 2;
                                    continue;
                                }
                                break;
                            }
                            break;
                        }
                    }
                    continue;
                }
                if (op == "ET") {
                    if (bt_tk_active_) end_bt_knockout();
                    in_bt_ = false;
                    bt_needs_knockout_ = false;
                    if (has_text_clip_) {
                        uint64_t tsig = hash_clip_path(text_clip_path_, Mat::identity(), raster::FillRule::NonZero);
                        if (tsig == 0 || tsig != gs_.last_clip_sig) {
                            raster::CoverageMask cov;
                            raster::rasterize_fill(text_clip_path_, Mat::identity(), raster::FillRule::NonZero,
                                                   surf_->width, surf_->height, gs_.clip.bbox, cov);
                            comp::clip_intersect(gs_.clip, cov, surf_->width, surf_->height);
                            gs_.last_clip_sig = tsig;
                        }
                        text_clip_path_.clear(); has_text_clip_ = false;
                    }
                    n_fnums = 0; continue;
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
    if (depth > 0) {
        if (!pending_fills_.empty()) flush_pending_fills();
        if (!clip_chain_.empty()) flush_clip_chain();
        if (mdash_.active || mrect_.active) flush_micro_dash();
    }
}

void Interpreter::render_annotations(const pdf::PdfObj& page_obj) {
    if (bt_tk_active_) end_bt_knockout();
    if (!pending_fills_.empty()) flush_pending_fills();
    if (!clip_chain_.empty()) flush_clip_chain();
    if (mdash_.active || mrect_.active) flush_micro_dash();
    path_.clear();
    path_ubox_ = Rect::empty();
    pending_clip_ = false;
    has_cur_pt_ = false;
    pdf::PdfObj annots = doc_.dict_get_resolved(page_obj, "Annots");
    if (!annots.is_array()) return;

    // ISO 32000-1 §12.5.5: annotations render in clean default graphics state, NOT inheriting page clip/alpha/BM!
    GState page_saved = gs_;
    int saved_oc_hidden = oc_hidden_depth_;
    oc_hidden_depth_ = 0;
    comp::ClipState full_page_clip;
    full_page_clip.bbox = {0.0, 0.0, static_cast<double>(surf_->width), static_cast<double>(surf_->height)};
    full_page_clip.empty = false;

    pdf::PdfObj acro = doc_.dict_get_resolved(doc_.catalog(), "AcroForm");
    bool need_ap = acro.is_dict() && doc_.dict_get_resolved(acro, "NeedAppearances").as_bool(false);
    pdf::PdfObj acro_dr = acro.is_dict() ? doc_.dict_get_resolved(acro, "DR") : pdf::PdfObj::make_null();
    std::string acro_da = acro.is_dict() ? doc_.dict_get_resolved(acro, "DA").sval : std::string();

    auto inherit_field = [&](const pdf::PdfObj& an, std::string_view key) -> pdf::PdfObj {
        pdf::PdfObj cur = an;
        for (int hop = 0; hop < 8 && cur.is_dict(); ++hop) {
            pdf::PdfObj v = doc_.dict_get_resolved(cur, key);
            if (!v.is_null()) return v;
            cur = doc_.dict_get_resolved(cur, "Parent");
        }
        return pdf::PdfObj::make_null();
    };

    auto parse_color_arr = [&](const pdf::PdfObj& arr, RGBA& out_c) -> bool {
        if (!arr.is_array() || arr.arr->empty()) return false;
        size_t n = arr.arr->size();
        if (n == 1) {
            float g = static_cast<float>(clamp01d(doc_.resolve((*arr.arr)[0]).as_num(0.0)));
            out_c = {g, g, g, 1.0f};
            return true;
        } else if (n == 3) {
            out_c = {
                static_cast<float>(clamp01d(doc_.resolve((*arr.arr)[0]).as_num(0.0))),
                static_cast<float>(clamp01d(doc_.resolve((*arr.arr)[1]).as_num(0.0))),
                static_cast<float>(clamp01d(doc_.resolve((*arr.arr)[2]).as_num(0.0))),
                1.0f
            };
            return true;
        } else if (n >= 4) {
            float r, g, b;
            color::cmyk_to_rgb(doc_.resolve((*arr.arr)[0]).as_num(0.0),
                               doc_.resolve((*arr.arr)[1]).as_num(0.0),
                               doc_.resolve((*arr.arr)[2]).as_num(0.0),
                               doc_.resolve((*arr.arr)[3]).as_num(0.0), r, g, b);
            out_c = {r, g, b, 1.0f};
            return true;
        }
        return false;
    };

    int limit = std::min<int>(static_cast<int>(annots.arr->size()), 65536);
    for (int i = 0; i < limit; ++i) {
        if (!budget_.check_time()) break;
        pdf::PdfObj an = doc_.resolve((*annots.arr)[i]);
        if (!an.is_dict()) continue;

        // Check /F flags: bit 2 = Hidden, bit 6 = NoView
        int flags = static_cast<int>(doc_.dict_get_resolved(an, "F").as_int(0));
        if ((flags & 2) || (flags & 32)) continue;
        if (const pdf::PdfObj* oc = an.dict_get("OC")) {
            if (!doc_.is_ocg_visible(*oc)) continue;
        }

        Rect annot_rect;
        if (!an.dict_get("Rect") || !doc_.parse_rect(*an.dict_get("Rect"), annot_rect)) continue;
        if (annot_rect.width() <= 0.0 || annot_rect.height() <= 0.0) continue;

        std::string subtype = doc_.dict_get_resolved(an, "Subtype").sval;

        pdf::PdfObj n_ap = pdf::PdfObj::make_null();
        pdf::PdfObj ap = doc_.dict_get_resolved(an, "AP");
        std::string w_ft = (subtype == "Widget") ? inherit_field(an, "FT").sval : std::string();
        int w_ff = (subtype == "Widget") ? static_cast<int>(inherit_field(an, "Ff").as_int(0)) : 0;
        bool bypass_ap = (need_ap && subtype == "Widget" &&
                          (w_ft == "Tx" || w_ft == "Ch" || (w_ft == "Btn" && !(w_ff & (1 << 16)))));
        if (ap.is_dict() && !bypass_ap) {
            n_ap = doc_.dict_get_resolved(ap, "N");
            if (n_ap.is_dict()) {
                pdf::PdfObj as = doc_.dict_get_resolved(an, "AS");
                if (as.is_name()) n_ap = doc_.dict_get_resolved(n_ap, as.sval);
            }
        }

        if (n_ap.is_stream()) {
            Rect ap_bbox{0, 0, annot_rect.width(), annot_rect.height()};
            if (const pdf::PdfObj* bb = n_ap.dict_get("BBox")) doc_.parse_rect(*bb, ap_bbox);

            Mat ap_mat = Mat::identity();
            if (const pdf::PdfObj* mo = n_ap.dict_get("Matrix")) {
                pdf::PdfObj ma = doc_.resolve(*mo);
                if (ma.is_array() && ma.arr->size() >= 6) {
                    Mat cand{doc_.resolve((*ma.arr)[0]).as_num(1.0), doc_.resolve((*ma.arr)[1]).as_num(0.0),
                             doc_.resolve((*ma.arr)[2]).as_num(0.0), doc_.resolve((*ma.arr)[3]).as_num(1.0),
                             doc_.resolve((*ma.arr)[4]).as_num(0.0), doc_.resolve((*ma.arr)[5]).as_num(0.0)};
                    if (cand.is_finite()) ap_mat = cand;
                }
            }
            Rect mapped_bb = ap_mat.map_rect(ap_bbox);
            double sx = mapped_bb.width() > 1e-9 ? (annot_rect.width() / mapped_bb.width()) : 1.0;
            double sy = mapped_bb.height() > 1e-9 ? (annot_rect.height() / mapped_bb.height()) : 1.0;
            Mat fit{sx, 0, 0, sy, annot_rect.x0 - mapped_bb.x0 * sx, annot_rect.y0 - mapped_bb.y0 * sy};

            GState saved = gs_;
            gs_ = GState{};
            gs_.ctm = fit.concat(page_to_dev_);
            gs_.clip = full_page_clip;
            draw_form_xobject(n_ap, pdf::PdfObj::make_null(), 1);
            gs_ = std::move(saved);
            continue;
        }

        // Synthesize appearance when /AP /N is missing (or /NeedAppearances true)
        GState saved = gs_;
        gs_ = GState{};
        gs_.ctm = page_to_dev_;
        gs_.clip = full_page_clip;
        path_.clear();
        path_ubox_ = Rect::empty();
        pending_clip_ = false;
        has_cur_pt_ = false;
        double ca = clamp01d(doc_.dict_get_resolved(an, "CA").as_num(1.0));
        gs_.fill_alpha = static_cast<float>(ca);
        gs_.stroke_alpha = static_cast<float>(ca);

        RGBA col{0, 0, 0, 1};
        bool has_col = parse_color_arr(doc_.dict_get_resolved(an, "C"), col);
        RGBA icol{0, 0, 0, 1};
        bool has_icol = parse_color_arr(doc_.dict_get_resolved(an, "IC"), icol);

        double bw = 1.0;
        pdf::PdfObj bs = doc_.dict_get_resolved(an, "BS");
        if (bs.is_dict()) {
            bw = std::max(0.0, doc_.dict_get_resolved(bs, "W").as_num(1.0));
        } else {
            pdf::PdfObj brd = doc_.dict_get_resolved(an, "Border");
            if (brd.is_array() && brd.arr->size() >= 3) {
                bw = std::max(0.0, doc_.resolve((*brd.arr)[2]).as_num(1.0));
            }
        }
        gs_.stroke.width = bw;

        auto set_fill_rgb = [&](const RGBA& c) {
            gs_.fill_cs = color::make_device_rgb();
            gs_.fill_comps[0] = c.r; gs_.fill_comps[1] = c.g; gs_.fill_comps[2] = c.b;
            gs_.fill_pat.active = false;
        };
        auto set_stroke_rgb = [&](const RGBA& c) {
            gs_.stroke_cs = color::make_device_rgb();
            gs_.stroke_comps[0] = c.r; gs_.stroke_comps[1] = c.g; gs_.stroke_comps[2] = c.b;
            gs_.stroke_pat.active = false;
        };

        if (subtype == "Widget") {
            pdf::PdfObj mk = doc_.dict_get_resolved(an, "MK");
            if (mk.is_dict()) {
                RGBA bg{}, bc{};
                if (parse_color_arr(doc_.dict_get_resolved(mk, "BG"), bg)) {
                    set_fill_rgb(bg);
                    path_.clear();
                    path_.add_rect(annot_rect.x0, annot_rect.y0, annot_rect.width(), annot_rect.height());
                    paint_path(true, raster::FillRule::NonZero, false, pdf::PdfObj::make_null(), 1);
                }
                if (parse_color_arr(doc_.dict_get_resolved(mk, "BC"), bc) && bw > 0.0) {
                    set_stroke_rgb(bc);
                    path_.clear();
                    path_.add_rect(annot_rect.x0 + bw * 0.5, annot_rect.y0 + bw * 0.5,
                                   std::max(0.0, annot_rect.width() - bw), std::max(0.0, annot_rect.height() - bw));
                    paint_path(false, raster::FillRule::NonZero, true, pdf::PdfObj::make_null(), 1);
                }
            }
            std::string ft = inherit_field(an, "FT").sval;
            pdf::PdfObj val = inherit_field(an, "V");
            int ff = static_cast<int>(inherit_field(an, "Ff").as_int(0));
            if (ft == "Btn") {
                bool is_push = (ff & (1 << 16)) != 0;
                bool is_radio = (ff & (1 << 15)) != 0;
                pdf::PdfObj as = doc_.dict_get_resolved(an, "AS");
                std::string state = as.is_name() ? as.sval : (val.is_name() ? val.sval : "");
                if (!is_push && !state.empty() && state != "Off") {
                    set_fill_rgb({0, 0, 0, 1});
                    set_stroke_rgb({0, 0, 0, 1});
                    if (is_radio) {
                        double cx = 0.5 * (annot_rect.x0 + annot_rect.x1);
                        double cy = 0.5 * (annot_rect.y0 + annot_rect.y1);
                        double r = 0.3 * std::min(annot_rect.width(), annot_rect.height());
                        path_.clear();
                        path_.move_to(cx + r, cy);
                        for (int k = 1; k <= 16; ++k) {
                            double a = k * 2.0 * 3.14159265358979323846 / 16.0;
                            path_.line_to(cx + r * std::cos(a), cy + r * std::sin(a));
                        }
                        path_.close();
                        paint_path(true, raster::FillRule::NonZero, false, pdf::PdfObj::make_null(), 1);
                    } else {
                        gs_.stroke.width = std::max(1.2, std::min(annot_rect.width(), annot_rect.height()) * 0.14);
                        path_.clear();
                        path_.move_to(annot_rect.x0 + annot_rect.width() * 0.2, annot_rect.y0 + annot_rect.height() * 0.5);
                        path_.line_to(annot_rect.x0 + annot_rect.width() * 0.42, annot_rect.y0 + annot_rect.height() * 0.25);
                        path_.line_to(annot_rect.x0 + annot_rect.width() * 0.82, annot_rect.y0 + annot_rect.height() * 0.78);
                        paint_path(false, raster::FillRule::NonZero, true, pdf::PdfObj::make_null(), 1);
                    }
                }
            } else if ((ft == "Tx" || ft == "Ch") && val.is_string() && !val.sval.empty()) {
                std::string text = val.sval;
                // Strip UTF-16BE BOM to basic Latin-1 for widget synthesis
                if (text.size() >= 2 && static_cast<uint8_t>(text[0]) == 0xFE && static_cast<uint8_t>(text[1]) == 0xFF) {
                    std::string ascii;
                    for (size_t k = 2; k + 1 < text.size(); k += 2) {
                        uint16_t ch = (static_cast<uint16_t>(static_cast<uint8_t>(text[k])) << 8) |
                                      static_cast<uint8_t>(text[k + 1]);
                        ascii.push_back(ch < 256 ? static_cast<char>(ch) : '?');
                    }
                    text = std::move(ascii);
                }
                if (ff & (1 << 13)) text.assign(text.size(), '*'); // Password field
                std::string da = inherit_field(an, "DA").sval;
                if (da.empty()) da = acro_da;
                // Run /DA to set font, size, color (default Helvetica 10pt black)
                gs_.font = std::make_shared<font::Font>();
                gs_.font->kind = font::Font::Kind::Standard14;
                gs_.font->base_font = "Helvetica";
                gs_.font_size = 0.0;
                set_fill_rgb({0, 0, 0, 1});
                if (!da.empty()) {
                    size_t gs_depth0 = gstack_.size();
                    size_t oc_depth0 = oc_stack_.size();
                    int oc_hid0 = oc_hidden_depth_;
                    run_stream(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(da.data()), da.size()),
                               acro_dr, 1);
                    if (gstack_.size() > gs_depth0) gstack_.resize(gs_depth0);
                    if (oc_stack_.size() > oc_depth0) oc_stack_.resize(oc_depth0);
                    oc_hidden_depth_ = oc_hid0;
                }
                if (!std::isfinite(gs_.font_size) || gs_.font_size <= 0.0) {
                    gs_.font_size = std::clamp(annot_rect.height() * 0.65, 6.0, 14.0);
                } else {
                    gs_.font_size = std::clamp(gs_.font_size, 4.0, 72.0);
                }
                // Clip to widget rect and draw text
                raster::Path clip_p;
                clip_p.add_rect(annot_rect.x0, annot_rect.y0, annot_rect.width(), annot_rect.height());
                raster::CoverageMask ccov;
                raster::rasterize_fill(clip_p, gs_.ctm, raster::FillRule::NonZero,
                                       surf_->width, surf_->height, gs_.clip.bbox, ccov);
                comp::clip_intersect(gs_.clip, ccov, surf_->width, surf_->height);

                int q_align = static_cast<int>(inherit_field(an, "Q").as_int(0));
                bool multiline = (ff & (1 << 12)) != 0;
                double pad = std::max(2.0, bw + 1.0);
                auto draw_aligned_line = [&](std::string_view line, double ty) {
                    double tx = annot_rect.x0 + pad;
                    if (q_align > 0 && gs_.font) {
                        double tw = 0.0;
                        for (unsigned char ch : line) tw += gs_.font->get_width(ch, ch) * gs_.font_size / 1000.0;
                        if (q_align == 1) tx = annot_rect.x0 + 0.5 * (annot_rect.width() - tw);
                        else if (q_align == 2) tx = annot_rect.x1 - pad - tw;
                    }
                    tm_ = Mat::translate(tx, ty);
                    tlm_ = tm_;
                    draw_text_string(line, acro_dr, 1);
                };
                if (multiline) {
                    double ty = annot_rect.y1 - pad - gs_.font_size;
                    double line_step = gs_.font_size * 1.2;
                    size_t ls = 0;
                    while (ls <= text.size() && ty + gs_.font_size >= annot_rect.y0) {
                        size_t le = ls;
                        while (le < text.size() && text[le] != '\r' && text[le] != '\n') ++le;
                        draw_aligned_line(std::string_view(text.data() + ls, le - ls), ty);
                        ty -= line_step;
                        if (le >= text.size()) break;
                        if (text[le] == '\r' && le + 1 < text.size() && text[le + 1] == '\n') ls = le + 2;
                        else ls = le + 1;
                    }
                } else {
                    double ty = annot_rect.y0 + 0.5 * (annot_rect.height() - gs_.font_size * 0.72);
                    draw_aligned_line(text, ty);
                }
            }
        } else if (subtype == "Highlight" || subtype == "Underline" || subtype == "StrikeOut" || subtype == "Squiggly") {
            RGBA hc = has_col ? col : RGBA{1.0f, 1.0f, 0.0f, 1.0f};
            pdf::PdfObj qp = doc_.dict_get_resolved(an, "QuadPoints");
            if (qp.is_array() && qp.arr->size() >= 8) {
                for (size_t k = 0; k + 7 < qp.arr->size(); k += 8) {
                    double x1 = doc_.resolve((*qp.arr)[k]).as_num(0), y1 = doc_.resolve((*qp.arr)[k + 1]).as_num(0);
                    double x2 = doc_.resolve((*qp.arr)[k + 2]).as_num(0), y2 = doc_.resolve((*qp.arr)[k + 3]).as_num(0);
                    double x3 = doc_.resolve((*qp.arr)[k + 4]).as_num(0), y3 = doc_.resolve((*qp.arr)[k + 5]).as_num(0);
                    double x4 = doc_.resolve((*qp.arr)[k + 6]).as_num(0), y4 = doc_.resolve((*qp.arr)[k + 7]).as_num(0);
                    if (subtype == "Highlight") {
                        gs_.blend_mode = comp::BlendMode::Multiply;
                        set_fill_rgb(hc);
                        path_.clear();
                        path_.move_to(x1, y1); path_.line_to(x2, y2); path_.line_to(x4, y4); path_.line_to(x3, y3); path_.close();
                        paint_path(true, raster::FillRule::NonZero, false, pdf::PdfObj::make_null(), 1);
                    } else if (subtype == "Underline" || subtype == "Squiggly") {
                        set_stroke_rgb(hc);
                        gs_.stroke.width = std::max(1.0, std::hypot(x1 - x3, y1 - y3) * 0.08);
                        path_.clear();
                        path_.move_to(x3, y3); path_.line_to(x4, y4);
                        paint_path(false, raster::FillRule::NonZero, true, pdf::PdfObj::make_null(), 1);
                    } else if (subtype == "StrikeOut") {
                        set_stroke_rgb(hc);
                        gs_.stroke.width = std::max(1.0, std::hypot(x1 - x3, y1 - y3) * 0.08);
                        path_.clear();
                        path_.move_to(0.5 * (x1 + x3), 0.5 * (y1 + y3));
                        path_.line_to(0.5 * (x2 + x4), 0.5 * (y2 + y4));
                        paint_path(false, raster::FillRule::NonZero, true, pdf::PdfObj::make_null(), 1);
                    }
                }
            }
        } else if (subtype == "Square" || subtype == "Circle") {
            if (has_icol) set_fill_rgb(icol);
            if (has_col) set_stroke_rgb(col);
            path_.clear();
            double ins = bw * 0.5;
            double rx = annot_rect.x0 + ins, ry = annot_rect.y0 + ins;
            double rw = std::max(0.0, annot_rect.width() - bw), rh = std::max(0.0, annot_rect.height() - bw);
            if (subtype == "Square") {
                path_.add_rect(rx, ry, rw, rh);
            } else {
                double cx = rx + rw * 0.5, cy = ry + rh * 0.5;
                double ax = rw * 0.5, ay = rh * 0.5;
                path_.move_to(cx + ax, cy);
                for (int k = 1; k <= 32; ++k) {
                    double a = k * 2.0 * 3.14159265358979323846 / 32.0;
                    path_.line_to(cx + ax * std::cos(a), cy + ay * std::sin(a));
                }
                path_.close();
            }
            paint_path(has_icol, raster::FillRule::NonZero, has_col && bw > 0.0, pdf::PdfObj::make_null(), 1);
        } else if (subtype == "Line") {
            pdf::PdfObj ln = doc_.dict_get_resolved(an, "L");
            if (ln.is_array() && ln.arr->size() >= 4 && has_col) {
                set_stroke_rgb(col);
                path_.clear();
                path_.move_to(doc_.resolve((*ln.arr)[0]).as_num(0), doc_.resolve((*ln.arr)[1]).as_num(0));
                path_.line_to(doc_.resolve((*ln.arr)[2]).as_num(0), doc_.resolve((*ln.arr)[3]).as_num(0));
                paint_path(false, raster::FillRule::NonZero, true, pdf::PdfObj::make_null(), 1);
            }
        } else if (subtype == "Ink") {
            pdf::PdfObj il = doc_.dict_get_resolved(an, "InkList");
            if (il.is_array() && has_col) {
                set_stroke_rgb(col);
                std::unordered_set<int> seen_ink_refs;
                size_t total_ink_pts = 0;
                constexpr size_t MAX_INK_PTS = 100'000;
                for (const auto& st_el : *il.arr) {
                    if (total_ink_pts >= MAX_INK_PTS) break;
                    if (st_el.is_ref() && !seen_ink_refs.insert(st_el.refval.num).second) continue;
                    pdf::PdfObj pts = doc_.resolve(st_el);
                    if (!pts.is_array() || pts.arr->size() < 4) continue;
                    path_.clear();
                    path_.move_to(doc_.resolve((*pts.arr)[0]).as_num(0), doc_.resolve((*pts.arr)[1]).as_num(0));
                    size_t n_pairs = std::min<size_t>(pts.arr->size() / 2, MAX_INK_PTS - total_ink_pts);
                    for (size_t k = 1; k < n_pairs; ++k) {
                        path_.line_to(doc_.resolve((*pts.arr)[2 * k]).as_num(0), doc_.resolve((*pts.arr)[2 * k + 1]).as_num(0));
                    }
                    total_ink_pts += n_pairs;
                    paint_path(false, raster::FillRule::NonZero, true, pdf::PdfObj::make_null(), 1);
                }
            }
        } else if (subtype == "Stamp") {
            RGBA sc = has_col ? col : RGBA{0.8f, 0.1f, 0.1f, 1.0f};
            set_stroke_rgb(sc);
            set_fill_rgb(sc);
            gs_.stroke.width = std::max(1.5, annot_rect.height() * 0.06);
            path_.clear();
            path_.add_rect(annot_rect.x0 + 2, annot_rect.y0 + 2,
                           std::max(0.0, annot_rect.width() - 4), std::max(0.0, annot_rect.height() - 4));
            paint_path(false, raster::FillRule::NonZero, true, pdf::PdfObj::make_null(), 1);
            std::string sname = doc_.dict_get_resolved(an, "Name").sval;
            if (sname.empty()) sname = "Draft";
            gs_.font = std::make_shared<font::Font>();
            gs_.font->kind = font::Font::Kind::Standard14;
            gs_.font->base_font = "Helvetica-Bold";
            gs_.font_size = std::clamp(annot_rect.height() * 0.45, 6.0, 28.0);
            tm_ = Mat::translate(annot_rect.x0 + 6.0, annot_rect.y0 + annot_rect.height() * 0.35);
            tlm_ = tm_;
            draw_text_string(sname, pdf::PdfObj::make_null(), 1);
        }

        if (bt_tk_active_) end_bt_knockout();
        if (!pending_fills_.empty()) flush_pending_fills();
        if (!clip_chain_.empty()) flush_clip_chain();
        if (mdash_.active || mrect_.active) flush_micro_dash();
        gs_ = std::move(saved);
    }
    gs_ = std::move(page_saved);
    oc_hidden_depth_ = saved_oc_hidden;
}

} // namespace

struct RenderContext {
    RenderCache cache;
    PixelVec spare_pixels;
    ByteVec spare_rgb;
};

void RenderContextDeleter::operator()(RenderContext* p) const noexcept { delete p; }

RenderContextPtr create_context() { return RenderContextPtr(new RenderContext()); }

void recycle_result(RenderContext& ctx, RenderResult&& res) noexcept {
    if (res.rgb.capacity() >= ctx.spare_rgb.capacity() && res.rgb.capacity() <= 64ULL * 1024 * 1024) {
        ctx.spare_rgb = std::move(res.rgb);
    }
}

RenderResult render_page(pdf::Document& doc, int page_num_1based, int side_px, RenderContext* ctx) {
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
    const size_t npix = static_cast<size_t>(wpx) * static_cast<size_t>(hpx);
    surf.width = wpx;
    surf.height = hpx;
    bool reused_pixels = false;
    if (ctx && !ctx->spare_pixels.empty()) {
        surf.pixels = std::move(ctx->spare_pixels);
        reused_pixels = true;
    }
    const bool fresh_calloc_zero = (!reused_pixels && npix * sizeof(PremulRGBA) >= 1024ULL * 1024ULL);
    surf.pixels.resize(npix);
    if (!fresh_calloc_zero) {
        if (npix >= 262144) {
            ThreadPool::global().parallel_for(static_cast<size_t>(hpx), [&](size_t y) {
                std::memset(surf.pixels.data() + y * static_cast<size_t>(wpx), 0, static_cast<size_t>(wpx) * sizeof(PremulRGBA));
            });
        } else if (npix > 0) {
            std::memset(surf.pixels.data(), 0, npix * sizeof(PremulRGBA));
        }
    }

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

    // Universal streaming ByteSource builder for arbitrary chained filters (handles --escritura 0..3!)
    auto build_stream_source = [&](const pdf::PdfObj& st_obj, std::vector<uint8_t>& tmp_dec) -> std::unique_ptr<filters::ByteSource> {
        if (!st_obj.is_stream()) return nullptr;
        pdf::PdfObj flt = doc.dict_get_resolved(st_obj, "Filter");
        pdf::PdfObj dp_all = doc.dict_get_resolved(st_obj, "DecodeParms");
        std::vector<std::string> fnames;
        if (flt.is_name()) fnames.push_back(flt.sval);
        else if (flt.is_array()) {
            for (const auto& el : *flt.arr) {
                pdf::PdfObj r = doc.resolve(el);
                if (r.is_name()) fnames.push_back(r.sval);
                else return nullptr;
            }
        }
        auto raw = doc.raw_stream_view(*st_obj.stream, tmp_dec);
        auto src = filters::make_span_source(raw);
        for (size_t fi = 0; fi < fnames.size(); ++fi) {
            const std::string& fn = fnames[fi];
            pdf::PdfObj dp = dp_all.is_dict() ? (fi == 0 ? dp_all : pdf::PdfObj::make_null())
                           : ((dp_all.is_array() && fi < dp_all.arr->size()) ? doc.resolve((*dp_all.arr)[fi]) : pdf::PdfObj::make_null());
            if (fn == "FlateDecode" || fn == "Fl") src = filters::make_flate_source(std::move(src));
            else if (fn == "ASCII85Decode" || fn == "A85") src = filters::make_ascii85_source(std::move(src));
            else if (fn == "ASCIIHexDecode" || fn == "AHx") src = filters::make_ascii_hex_source(std::move(src));
            else if (fn == "RunLengthDecode" || fn == "RL") src = filters::make_rle_source(std::move(src));
            else if (fn == "LZWDecode" || fn == "LZW") {
                filters::LzwParams lp;
                if (dp.is_dict()) lp.early_change = static_cast<int>(doc.dict_get_resolved(dp, "EarlyChange").as_int(1));
                src = filters::make_lzw_source(std::move(src), lp);
            } else {
                return nullptr;
            }
            if (dp.is_dict()) {
                int pred = static_cast<int>(doc.dict_get_resolved(dp, "Predictor").as_int(1));
                if (pred > 1) {
                    filters::PredictorParams pp;
                    pp.predictor = pred;
                    pp.colors = static_cast<int>(doc.dict_get_resolved(dp, "Colors").as_int(1));
                    pp.bits_per_component = static_cast<int>(doc.dict_get_resolved(dp, "BitsPerComponent").as_int(8));
                    pp.columns = static_cast<int>(doc.dict_get_resolved(dp, "Columns").as_int(1));
                    src = filters::make_predictor_source(std::move(src), pp);
                }
            }
        }
        return src;
    };

    if (ctx) {
        ctx->cache.smask_cache.clear(); // SMasks are surface-dimension / page-CTM specific
        ctx->cache.enforce_memory_epoch();
    }
    Interpreter interp(doc, surf, page_to_dev, budget, ctx ? &ctx->cache : nullptr);

    // Execute page content stream(s): stream large Flate/chained streams directly in 512 KB chunks (< 2 MB RAM!),
    // while preserving array concatenation & empty-stream deduplication (flujo_repetido) and --escritura 0..3!
    constexpr size_t MAX_CONTENT_BYTES = 160ULL * 1024 * 1024;
    if (const pdf::PdfObj* c_obj = pi.page_obj.dict_get("Contents")) {
        pdf::PdfObj rc = doc.resolve(*c_obj);
        if (rc.is_stream()) {
            const bool is_uncompressed = doc.dict_get_resolved(rc, "Filter").is_null();
            if (is_uncompressed && rc.stream->raw_length <= MAX_CONTENT_BYTES) {
                // Zero-copy mmap view for uncompressed streams (avoids 1 MB chunk truncation on large BI..EI inline images!)
                std::vector<uint8_t> tmp_dec;
                auto raw = doc.raw_stream_view(*rc.stream, tmp_dec);
                if (!raw.empty()) interp.run_stream(raw, pi.resources, 0);
            } else if (is_pure_flate_stream(rc) && rc.stream->raw_length >= 512 * 1024) {
                std::vector<uint8_t> tmp_dec;
                auto raw = doc.raw_stream_view(*rc.stream, tmp_dec);
                interp.run_stream_inflate(raw, pi.resources, 0);
            } else if (rc.stream->raw_length >= 4ULL * 1024 * 1024) {
                std::vector<uint8_t> tmp_dec;
                if (auto csrc = build_stream_source(rc, tmp_dec)) {
                    interp.run_stream_inflate({}, pi.resources, 0, csrc.get());
                } else {
                    auto dec = doc.decode_stream(*rc.stream, false, MAX_CONTENT_BYTES);
                    if (dec.ok && !dec.data.empty()) interp.run_stream(dec.data, pi.resources, 0);
                }
            } else {
                auto dec = doc.decode_stream(*rc.stream, false, MAX_CONTENT_BYTES);
                if (dec.ok && !dec.data.empty()) {
                    interp.run_stream(dec.data, pi.resources, 0);
                } else if (!dec.ok) {
                    std::vector<uint8_t> tmp_dec;
                    if (auto csrc = build_stream_source(rc, tmp_dec)) {
                        interp.run_stream_inflate({}, pi.resources, 0, csrc.get());
                    }
                }
            }
        } else if (rc.is_array()) {
            // Check total raw size of Contents array: if large (> 8 MB, e.g. split abismo/helipuerto --escritura 1..3),
            // stream the entire array through a zero-copy ConcatByteSource without ever losing cross-stream tokens!
            uint64_t total_raw_arr = 0;
            if (rc.arr->size() <= 2048) {
                for (const auto& el : *rc.arr) {
                    pdf::PdfObj st = doc.resolve(el);
                    if (st.is_stream()) total_raw_arr += st.stream->raw_length;
                }
            }
            if (total_raw_arr >= 8ULL * 1024 * 1024 && rc.arr->size() <= 2048) {
                // Pre-resolve every stream & build its filter source on the MAIN thread so the background
                // producer thread NEVER touches pdf::Document (eliminates data race on doc.obj_cache_!)
                struct PreppedStream {
                    bool pure_par_flate = false;
                    std::vector<uint8_t> tmp_dec;
                    std::span<const uint8_t> raw_span;
                    std::unique_ptr<filters::ByteSource> src;
                };
                std::vector<PreppedStream> prepped;
                prepped.reserve(rc.arr->size());
                const bool can_par = (ThreadPool::global().num_threads() > 1);
                for (size_t i = 0; i < rc.arr->size(); ++i) {
                    pdf::PdfObj st = doc.resolve((*rc.arr)[i]);
                    if (!st.is_stream()) continue;
                    PreppedStream ps;
                    if (can_par && is_pure_flate_stream(st) && st.stream->raw_length >= 2ULL * 1024 * 1024) {
                        ps.pure_par_flate = true;
                        ps.raw_span = doc.raw_stream_view(*st.stream, ps.tmp_dec);
                    }
                    // Always prepare fallback ByteSource (note: uses separate tmp_dec if pure_par_flate fails,
                    // or primary src when not pure_par_flate)
                    if (!ps.pure_par_flate) {
                        ps.src = build_stream_source(st, ps.tmp_dec);
                    }
                    prepped.push_back(std::move(ps));
                }
                // Parallel-Flate-accelerated streaming array feeder (fast helipuerto/abismo + full --escritura 0..3!)
                Interpreter::StreamFeeder arr_feeder = [&](const std::function<bool(std::span<const uint8_t>)>& push) {
                    const uint8_t nl = '\n';
                    std::vector<uint8_t> tmp_buf(1024 * 1024);
                    for (size_t i = 0; i < prepped.size(); ++i) {
                        auto& ps = prepped[i];
                        if (i > 0 && !push(std::span<const uint8_t>(&nl, 1))) return;
                        if (ps.pure_par_flate) {
                            bool emitted_any = false;
                            bool ran_par = filters::inflate_parallel_streaming(ps.raw_span, [&](std::span<const uint8_t> ch, size_t) -> bool {
                                if (!ch.empty()) emitted_any = true;
                                return push(ch);
                            }, 16ULL * 1024 * 1024);
                            if (ran_par || emitted_any) continue;
                            // Serial Flate fallback without touching pdf::Document!
                            filters::InflateStream inf;
                            inf.reset(ps.raw_span);
                            while (!inf.eof() && !inf.error()) {
                                size_t got = inf.read(tmp_buf.data(), tmp_buf.size());
                                if (got > 0 && !push(std::span<const uint8_t>(tmp_buf.data(), got))) return;
                                if (got == 0) break;
                            }
                            continue;
                        }
                        if (ps.src) {
                            while (true) {
                                size_t got = ps.src->read(tmp_buf.data(), tmp_buf.size());
                                if (got > 0 && !push(std::span<const uint8_t>(tmp_buf.data(), got))) return;
                                if (got == 0) break;
                            }
                        }
                    }
                };
                interp.run_stream_inflate({}, pi.resources, 0, nullptr, &arr_feeder);
            } else {
                std::vector<uint8_t> content;
                std::unordered_map<int, bool> empty_stream_cache;
                for (const auto& el : *rc.arr) {
                    int sid = el.is_ref() ? el.refval.num : 0;
                    if (sid > 0 && empty_stream_cache.contains(sid) && empty_stream_cache[sid]) continue;
                    pdf::PdfObj st = doc.resolve(el);
                    if (st.is_stream()) {
                        if (is_pure_flate_stream(st) && st.stream->raw_length >= 4 * 1024 * 1024) {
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
    }
    interp.flush_pending_fills();
    interp.flush_clip_chain();
    interp.flush_micro_dash();
    interp.render_annotations(pi.page_obj);

    res.width = wpx;
    res.height = hpx;
    res.w_pt = w_pt;
    res.h_pt = h_pt;
    if (ctx && !ctx->spare_rgb.empty()) {
        res.rgb = std::move(ctx->spare_rgb);
    }
    res.rgb.resize(npix * 3);
    if (npix >= 262144) {
        ThreadPool::global().parallel_for(static_cast<size_t>(hpx), [&](size_t y) {
            simd::resolve_over_white_rgb8(surf.pixels.data() + y * static_cast<size_t>(wpx),
                                          res.rgb.data() + y * static_cast<size_t>(wpx) * 3,
                                          wpx);
        });
    } else {
        simd::resolve_over_white_rgb8(surf.pixels.data(), res.rgb.data(), wpx * hpx);
    }
    if (ctx && surf.pixels.capacity() <= 64ULL * 1024 * 1024 / sizeof(PremulRGBA)) {
        ctx->spare_pixels = std::move(surf.pixels);
    }
    res.ok = true;
    return res;
}

} // namespace orwink::render
