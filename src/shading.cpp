#pragma STDC FP_CONTRACT OFF
#include "shading.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace orwink::shading {

namespace {

inline constexpr int MAX_SH_COMPS = 64;

inline void write_shading_pixel(comp::Surface& surf, size_t idx, RGBA src, float cov, comp::BlendMode bm) noexcept {
    if (surf.knockout && !surf.init_backdrop.empty()) {
        PremulRGBA bg = surf.init_backdrop[idx];
        PremulRGBA bl = (src.a > 0.0f) ? comp::blend_pixel(bg, src, 1.0f, bm) : bg;
        float inv = 1.0f - cov;
        surf.pixels[idx] = {
            bl.r * cov + surf.pixels[idx].r * inv,
            bl.g * cov + surf.pixels[idx].g * inv,
            bl.b * cov + surf.pixels[idx].b * inv,
            bl.a * cov + surf.pixels[idx].a * inv
        };
        if (!surf.shape.empty()) surf.shape[idx] = cov + surf.shape[idx] * inv;
        if (!surf.galpha.empty()) {
            float sa = clamp01(src.a * cov);
            surf.galpha[idx] = sa + surf.galpha[idx] * inv;
        }
    } else {
        surf.pixels[idx] = comp::blend_pixel(surf.pixels[idx], src, cov, bm);
        if (!surf.shape.empty()) surf.shape[idx] = cov + surf.shape[idx] * (1.0f - cov);
        if (!surf.galpha.empty()) {
            float sa = clamp01(src.a * cov);
            surf.galpha[idx] = sa + surf.galpha[idx] * (1.0f - sa);
        }
    }
}

inline void eval_shading_color(const Shading& sh, const double* in, int in_dim,
                               float& r, float& g, float& b) noexcept {
    double in_pad[MAX_SH_COMPS]{};
    for (int i = 0; i < in_dim && i < MAX_SH_COMPS; ++i) in_pad[i] = in[i];
    double comps[MAX_SH_COMPS]{};
    if (!sh.fns.empty()) {
        if (sh.fns.size() == 1) {
            if (sh.fns[0]->m <= MAX_SH_COMPS && sh.fns[0]->n <= MAX_SH_COMPS) {
                sh.fns[0]->eval(in_pad, comps);
            }
        } else {
            for (size_t i = 0; i < sh.fns.size() && i < MAX_SH_COMPS; ++i) {
                double tmp[MAX_SH_COMPS]{};
                if (sh.fns[i]->m <= MAX_SH_COMPS && sh.fns[i]->n <= MAX_SH_COMPS) {
                    sh.fns[i]->eval(in_pad, tmp);
                }
                comps[i] = tmp[0];
            }
        }
        sh.cs->to_rgb(comps, r, g, b);
    } else {
        for (int i = 0; i < in_dim && i < MAX_SH_COMPS; ++i) comps[i] = in[i];
        sh.cs->to_rgb(comps, r, g, b);
    }
}

struct BitReader {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t bit_pos = 0;

    bool has_bits(size_t n) const noexcept { return bit_pos + n <= size * 8; }

    uint32_t read(int bits) noexcept {
        if (bits <= 0 || !has_bits(static_cast<size_t>(bits))) return 0;
        uint32_t v = 0;
        for (int i = 0; i < bits; ++i) {
            size_t bp = bit_pos + i;
            v = (v << 1) | ((data[bp >> 3] >> (7 - (bp & 7))) & 1u);
        }
        bit_pos += bits;
        return v;
    }

    void align_byte() noexcept {
        size_t rem = bit_pos & 7;
        if (rem) bit_pos += (8 - rem);
    }
};

struct MeshVertex {
    double x = 0.0, y = 0.0;
    double c[MAX_SH_COMPS]{};
    int nc = 0;
};

inline double decode_val(uint32_t raw, int bits, double dmin, double dmax) noexcept {
    double denom = (bits >= 32) ? 4294967295.0 : static_cast<double>((1ULL << bits) - 1ULL);
    return dmin + (static_cast<double>(raw) / denom) * (dmax - dmin);
}

bool read_vertex(BitReader& br, const Shading& sh, int nc, MeshVertex& out) {
    if (nc <= 0 || nc > MAX_SH_COMPS) return false;
    if (!br.has_bits(static_cast<size_t>(2 * sh.bits_per_coord + nc * sh.bits_per_comp))) return false;
    uint32_t rx = br.read(sh.bits_per_coord);
    uint32_t ry = br.read(sh.bits_per_coord);
    out.x = decode_val(rx, sh.bits_per_coord, sh.decode[0], sh.decode[1]);
    out.y = decode_val(ry, sh.bits_per_coord, sh.decode[2], sh.decode[3]);
    out.nc = nc;
    for (int i = 0; i < nc; ++i) {
        uint32_t rc = br.read(sh.bits_per_comp);
        double cmin = (static_cast<size_t>(4 + 2 * i + 1) < sh.decode.size()) ? sh.decode[4 + 2 * i] : 0.0;
        double cmax = (static_cast<size_t>(4 + 2 * i + 1) < sh.decode.size()) ? sh.decode[4 + 2 * i + 1] : 1.0;
        out.c[i] = decode_val(rc, sh.bits_per_comp, cmin, cmax);
    }
    return true;
}

struct FastDevVtx {
    float x, y;
    float r, g, b;
};

// Reverse-order 64-bit-occlusion Gouraud triangle rasterizer (draws each pixel AT MOST ONCE!)
inline void raster_tri_rgb_occ(const FastDevVtx& v0, const FastDevVtx& v1, const FastDevVtx& v2,
                               float alpha, comp::BlendMode bm,
                               comp::Surface& surf, const comp::ClipState* clip, const comp::SoftMask* smask,
                               const raster::CoverageMask* mask_override,
                               int x0_lim, int y0_lim, int x1_lim, int y1_lim,
                               uint64_t* __restrict occ_rows, int occ_stride, int occ_y0, int& rem_px) noexcept {
    if (rem_px <= 0) return;
    float min_y = std::min({v0.y, v1.y, v2.y});
    float max_y = std::max({v0.y, v1.y, v2.y});
    int by0 = std::max(y0_lim, static_cast<int>(std::ceil(min_y - 0.5001f)));
    int by1 = std::min(y1_lim, static_cast<int>(std::floor(max_y - 0.4999f)) + 1);
    if (by0 >= by1) return;

    float min_x = std::min({v0.x, v1.x, v2.x});
    float max_x = std::max({v0.x, v1.x, v2.x});
    int bx0 = std::max(x0_lim, static_cast<int>(std::ceil(min_x - 0.5001f)));
    int bx1 = std::min(x1_lim, static_cast<int>(std::floor(max_x - 0.4999f)) + 1);
    if (bx0 >= bx1) return;

    int c0 = bx0 >> 6;
    int c1 = (bx1 - 1) >> 6;
    bool any_open = false;
    for (int y = by0; y < by1 && !any_open; ++y) {
        const uint64_t* orow = occ_rows + static_cast<size_t>(y - occ_y0) * occ_stride;
        for (int c = c0; c <= c1; ++c) {
            if (orow[c] != ~0ULL) { any_open = true; break; }
        }
    }
    if (!any_open) return;

    float area = (v1.x - v0.x) * (v2.y - v0.y) - (v2.x - v0.x) * (v1.y - v0.y);
    if (std::abs(area) < 1e-10f) return;
    float inv_area = 1.0f / area;

    float dw0_dx = (v1.y - v2.y) * inv_area;
    float dw1_dx = (v2.y - v0.y) * inv_area;
    const bool has_clip_m = (clip && clip->has_mask && clip->mask != nullptr);
    const bool fast_opaque = (bm == comp::BlendMode::Normal && alpha >= 0.9999f && !has_clip_m && !smask && !mask_override &&
                              !surf.knockout && surf.shape.empty() && surf.galpha.empty());
    const int W = surf.width;

    for (int y = by0; y < by1; ++y) {
        uint64_t* orow = occ_rows + static_cast<size_t>(y - occ_y0) * occ_stride;
        bool row_open = false;
        for (int c = c0; c <= c1; ++c) {
            if (orow[c] != ~0ULL) { row_open = true; break; }
        }
        if (!row_open) continue;

        float py = static_cast<float>(y) + 0.5f;
        float px0 = static_cast<float>(bx0) + 0.5f;
        float w0 = ((v1.x - px0) * (v2.y - py) - (v2.x - px0) * (v1.y - py)) * inv_area;
        float w1 = ((v2.x - px0) * (v0.y - py) - (v0.x - px0) * (v2.y - py)) * inv_area;
        size_t row_off = static_cast<size_t>(y) * W;

        for (int x = bx0; x < bx1; ++x, w0 += dw0_dx, w1 += dw1_dx) {
            uint64_t bit = 1ULL << (x & 63);
            uint64_t& slot = orow[x >> 6];
            if (slot & bit) continue;
            if (w0 < -1e-5f || w1 < -1e-5f) continue;
            float w2 = 1.0f - w0 - w1;
            if (w2 < -1e-5f) continue;

            slot |= bit;
            --rem_px;
            float r = clamp01(w0 * v0.r + w1 * v1.r + w2 * v2.r);
            float g = clamp01(w0 * v0.g + w1 * v1.g + w2 * v2.g);
            float b = clamp01(w0 * v0.b + w1 * v1.b + w2 * v2.b);
            size_t idx = row_off + x;
            if (fast_opaque) {
                surf.pixels[idx] = {r, g, b, 1.0f};
                continue;
            }
            float cov = 1.0f;
            if (mask_override) {
                if (x < mask_override->x0 || x >= mask_override->x1 ||
                    y < mask_override->y0 || y >= mask_override->y1) continue;
                cov = mask_override->cov[static_cast<size_t>(y - mask_override->y0) * mask_override->width() + (x - mask_override->x0)];
                if (cov <= 0.0f) continue;
            }
            if (has_clip_m) { cov *= clip->mask_at(x, y); if (cov <= 0.0f) continue; }
            if (smask) { cov *= smask->at(x, y); if (cov <= 0.0f) continue; }
            write_shading_pixel(surf, idx, {r, g, b, alpha}, cov, bm);
        }
    }
}

void raster_gouraud_triangle(const Shading& sh, const MeshVertex& v0, const MeshVertex& v1, const MeshVertex& v2,
                             const Mat& ctm, float alpha, comp::BlendMode bm,
                             comp::Surface& surf, const comp::ClipState& clip,
                             const comp::SoftMask* smask, const raster::CoverageMask* mask_override,
                             int x0_lim, int y0_lim, int x1_lim, int y1_lim) {
    Vec2 p0 = ctm.apply(v0.x, v0.y);
    Vec2 p1 = ctm.apply(v1.x, v1.y);
    Vec2 p2 = ctm.apply(v2.x, v2.y);

    double area = (p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y);
    if (std::abs(area) < 1e-12) return;
    double inv_area = 1.0 / area;

    int bx0 = std::max(x0_lim, static_cast<int>(std::floor(std::min({p0.x, p1.x, p2.x}))));
    int by0 = std::max(y0_lim, static_cast<int>(std::floor(std::min({p0.y, p1.y, p2.y}))));
    int bx1 = std::min(x1_lim, static_cast<int>(std::ceil(std::max({p0.x, p1.x, p2.x}))));
    int by1 = std::min(y1_lim, static_cast<int>(std::ceil(std::max({p0.y, p1.y, p2.y}))));
    if (bx0 >= bx1 || by0 >= by1) return;

    const bool has_clip_m = (clip.has_mask && clip.mask != nullptr);
    const int nc = std::min(v0.nc, MAX_SH_COMPS);

    for (int y = by0; y < by1; ++y) {
        double py = static_cast<double>(y) + 0.5;
        size_t row_off = static_cast<size_t>(y) * surf.width;
        for (int x = bx0; x < bx1; ++x) {
            double px = static_cast<double>(x) + 0.5;
            double w0 = ((p1.x - px) * (p2.y - py) - (p2.x - px) * (p1.y - py)) * inv_area;
            double w1 = ((p2.x - px) * (p0.y - py) - (p0.x - px) * (p2.y - py)) * inv_area;
            double w2 = 1.0 - w0 - w1;
            if (w0 < -1e-6 || w1 < -1e-6 || w2 < -1e-6) continue;

            if (sh.has_bbox) {
                double sx = w0 * v0.x + w1 * v1.x + w2 * v2.x;
                double sy = w0 * v0.y + w1 * v1.y + w2 * v2.y;
                if (sx < sh.bbox.x0 || sx > sh.bbox.x1 || sy < sh.bbox.y0 || sy > sh.bbox.y1) continue;
            }

            float cov = 1.0f;
            if (mask_override) {
                if (x < mask_override->x0 || x >= mask_override->x1 ||
                    y < mask_override->y0 || y >= mask_override->y1) continue;
                cov = mask_override->cov[static_cast<size_t>(y - mask_override->y0) * mask_override->width() + (x - mask_override->x0)];
                if (cov <= 0.0f) continue;
            }
            if (has_clip_m) { cov *= clip.mask_at(x, y); if (cov <= 0.0f) continue; }
            if (smask) { cov *= smask->at(x, y); if (cov <= 0.0f) continue; }

            double comps[MAX_SH_COMPS];
            for (int c = 0; c < nc; ++c) {
                comps[c] = w0 * v0.c[c] + w1 * v1.c[c] + w2 * v2.c[c];
            }
            float r, g, b;
            eval_shading_color(sh, comps, nc, r, g, b);
            write_shading_pixel(surf, row_off + x, {r, g, b, alpha}, cov, bm);
        }
    }
}

// Evaluate bicubic tensor-product patch (4x4 control points) at (u, v) in [0, 1]^2
inline Vec2 eval_tensor_pt(const Vec2 p[4][4], double u, double v) noexcept {
    auto b = [](double t, double out[4]) {
        double it = 1.0 - t;
        out[0] = it * it * it;
        out[1] = 3.0 * t * it * it;
        out[2] = 3.0 * t * t * it;
        out[3] = t * t * t;
    };
    double bu[4], bv[4];
    b(u, bu); b(v, bv);
    Vec2 res{0, 0};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            double w = bu[i] * bv[j];
            res.x += w * p[i][j].x;
            res.y += w * p[i][j].y;
        }
    }
    return res;
}

void raster_tensor_patch(const Shading& sh, const Vec2 p[4][4], const double c[4][MAX_SH_COMPS], int nc,
                         const Mat& ctm, float alpha, comp::BlendMode bm,
                         comp::Surface& surf, const comp::ClipState& clip,
                         const comp::SoftMask* smask, const raster::CoverageMask* mask_override,
                         int x0_lim, int y0_lim, int x1_lim, int y1_lim) {
    // Estimate device-space extent to pick subdivision grid N
    Rect rb = Rect::empty();
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            rb.include(ctm.apply(p[i][j]));
    double span = std::max(rb.width(), rb.height());
    int N = std::clamp(static_cast<int>(std::ceil(span / 4.0)), 4, 32);

    std::vector<MeshVertex> grid(static_cast<size_t>(N + 1) * (N + 1));
    for (int iv = 0; iv <= N; ++iv) {
        double v = static_cast<double>(iv) / static_cast<double>(N);
        for (int iu = 0; iu <= N; ++iu) {
            double u = static_cast<double>(iu) / static_cast<double>(N);
            MeshVertex& mv = grid[static_cast<size_t>(iv) * (N + 1) + iu];
            Vec2 pt = eval_tensor_pt(p, u, v);
            mv.x = pt.x; mv.y = pt.y;
            mv.nc = nc;
            // Bilinear color interpolation across the 4 corners: c[0]=(0,0), c[1]=(0,1), c[2]=(1,1), c[3]=(1,0)
            double w00 = (1.0 - u) * (1.0 - v);
            double w01 = (1.0 - u) * v;
            double w11 = u * v;
            double w10 = u * (1.0 - v);
            for (int k = 0; k < nc; ++k) {
                mv.c[k] = w00 * c[0][k] + w01 * c[1][k] + w11 * c[2][k] + w10 * c[3][k];
            }
        }
    }
    for (int iv = 0; iv < N; ++iv) {
        for (int iu = 0; iu < N; ++iu) {
            const auto& v00 = grid[static_cast<size_t>(iv) * (N + 1) + iu];
            const auto& v10 = grid[static_cast<size_t>(iv) * (N + 1) + iu + 1];
            const auto& v01 = grid[static_cast<size_t>(iv + 1) * (N + 1) + iu];
            const auto& v11 = grid[static_cast<size_t>(iv + 1) * (N + 1) + iu + 1];
            raster_gouraud_triangle(sh, v00, v10, v11, ctm, alpha, bm, surf, clip, smask, mask_override, x0_lim, y0_lim, x1_lim, y1_lim);
            raster_gouraud_triangle(sh, v00, v11, v01, ctm, alpha, bm, surf, clip, smask, mask_override, x0_lim, y0_lim, x1_lim, y1_lim);
        }
    }
}

} // namespace

std::shared_ptr<Shading> parse_shading(pdf::Document& doc, const pdf::PdfObj& sh_obj,
                                       const pdf::PdfObj* resources) {
    pdf::PdfObj obj = doc.resolve(sh_obj);
    if (!obj.is_dict() && !obj.is_stream()) return nullptr;

    auto sh = std::make_shared<Shading>();
    sh->type = static_cast<int>(doc.dict_get_resolved(obj, "ShadingType").as_int(0));
    if (sh->type < 1 || sh->type > 7) return nullptr;

    if (const pdf::PdfObj* cso = obj.dict_get("ColorSpace")) {
        sh->cs = color::parse_colorspace(doc, *cso, resources);
    } else {
        sh->cs = color::make_device_rgb();
    }

    if (const pdf::PdfObj* bg = obj.dict_get("Background")) {
        pdf::PdfObj bga = doc.resolve(*bg);
        if (bga.is_array() && static_cast<int>(bga.arr->size()) >= sh->cs->n_comps) {
            double c[MAX_SH_COMPS]{};
            for (int i = 0; i < sh->cs->n_comps && i < MAX_SH_COMPS; ++i) {
                c[i] = doc.resolve((*bga.arr)[i]).as_num(0.0);
            }
            float r, g, b;
            sh->cs->to_rgb(c, r, g, b);
            sh->background = {r, g, b, 1.0f};
            sh->has_background = true;
        }
    }

    if (const pdf::PdfObj* bb = obj.dict_get("BBox")) {
        if (doc.parse_rect(*bb, sh->bbox)) sh->has_bbox = true;
    }

    // Parse Function (single or array)
    if (const pdf::PdfObj* fn = obj.dict_get("Function")) {
        pdf::PdfObj rf = doc.resolve(*fn);
        if (rf.is_array()) {
            for (const auto& el : *rf.arr) {
                auto f = psfn::parse_function(doc, el);
                if (f) sh->fns.push_back(std::move(f));
            }
        } else {
            auto f = psfn::parse_function(doc, rf);
            if (f) sh->fns.push_back(std::move(f));
        }
    }

    if (sh->type == 1) {
        pdf::PdfObj dom = doc.dict_get_resolved(obj, "Domain");
        if (dom.is_array() && dom.arr->size() >= 4) {
            for (int i = 0; i < 4; ++i) sh->domain[i] = doc.resolve((*dom.arr)[i]).as_num(i & 1 ? 1.0 : 0.0);
        }
        pdf::PdfObj mat = doc.dict_get_resolved(obj, "Matrix");
        if (mat.is_array() && mat.arr->size() >= 6) {
            sh->fn_matrix = {
                doc.resolve((*mat.arr)[0]).as_num(1.0), doc.resolve((*mat.arr)[1]).as_num(0.0),
                doc.resolve((*mat.arr)[2]).as_num(0.0), doc.resolve((*mat.arr)[3]).as_num(1.0),
                doc.resolve((*mat.arr)[4]).as_num(0.0), doc.resolve((*mat.arr)[5]).as_num(0.0)
            };
        }
    } else if (sh->type == 2 || sh->type == 3) {
        pdf::PdfObj coords = doc.dict_get_resolved(obj, "Coords");
        size_t need = (sh->type == 2) ? 4 : 6;
        if (!coords.is_array() || coords.arr->size() < need) return nullptr;
        for (size_t i = 0; i < need; ++i) sh->coords[i] = doc.resolve((*coords.arr)[i]).as_num(0.0);

        pdf::PdfObj dom = doc.dict_get_resolved(obj, "Domain");
        if (dom.is_array() && dom.arr->size() >= 2) {
            sh->t_domain[0] = doc.resolve((*dom.arr)[0]).as_num(0.0);
            sh->t_domain[1] = doc.resolve((*dom.arr)[1]).as_num(1.0);
        }
        pdf::PdfObj ext = doc.dict_get_resolved(obj, "Extend");
        if (ext.is_array() && ext.arr->size() >= 2) {
            sh->extend[0] = doc.resolve((*ext.arr)[0]).as_bool(false);
            sh->extend[1] = doc.resolve((*ext.arr)[1]).as_bool(false);
        }
    } else if (sh->type >= 4 && sh->type <= 7) {
        if (!obj.is_stream()) return nullptr;
        sh->bits_per_coord = static_cast<int>(doc.dict_get_resolved(obj, "BitsPerCoordinate").as_int(0));
        sh->bits_per_comp = static_cast<int>(doc.dict_get_resolved(obj, "BitsPerComponent").as_int(0));
        sh->bits_per_flag = static_cast<int>(doc.dict_get_resolved(obj, "BitsPerFlag").as_int(0));
        if (sh->bits_per_coord <= 0 || sh->bits_per_coord > 32 ||
            sh->bits_per_comp <= 0 || sh->bits_per_comp > 32 ||
            (sh->type != 5 && (sh->bits_per_flag <= 0 || sh->bits_per_flag > 8))) {
            return nullptr;
        }
        sh->vertices_per_row = static_cast<int>(doc.dict_get_resolved(obj, "VerticesPerRow").as_int(0));
        pdf::PdfObj dec_arr = doc.dict_get_resolved(obj, "Decode");
        if (!dec_arr.is_array() || dec_arr.arr->size() < 6) return nullptr;
        for (const auto& el : *dec_arr.arr) sh->decode.push_back(doc.resolve(el).as_num(0.0));
        auto decoded = doc.decode_stream(*obj.stream, false, 256ULL * 1024 * 1024);
        if (!decoded.ok) return nullptr;
        sh->stream_data = std::move(decoded.data);
    }

    return sh;
}

void render_shading(const Shading& sh, const Mat& ctm, float alpha,
                    comp::BlendMode bm, comp::Surface& surf,
                    const comp::ClipState& clip, const comp::SoftMask* smask,
                    const raster::CoverageMask* mask_override) {
    if (clip.empty || alpha <= 0.0f) return;

    Rect bounds = clip.bbox;
    if (mask_override) {
        bounds = bounds.intersect({static_cast<double>(mask_override->x0), static_cast<double>(mask_override->y0),
                                   static_cast<double>(mask_override->x1), static_cast<double>(mask_override->y1)});
    }
    if (sh.has_bbox) {
        bounds = bounds.intersect(ctm.map_rect(sh.bbox));
    }
    int x0 = std::clamp(static_cast<int>(std::floor(bounds.x0)), 0, surf.width);
    int y0 = std::clamp(static_cast<int>(std::floor(bounds.y0)), 0, surf.height);
    int x1 = std::clamp(static_cast<int>(std::ceil(bounds.x1)), 0, surf.width);
    int y1 = std::clamp(static_cast<int>(std::ceil(bounds.y1)), 0, surf.height);
    if (x0 >= x1 || y0 >= y1) return;

    const bool has_clip_m = (clip.has_mask && clip.mask != nullptr);

    // Paint background if specified (and not inside `sh` operator? Note: ISO 32000 says Background is only
    // painted when shading is used as a Pattern, not by `sh` — mask_override != nullptr indicates Pattern!)
    if (sh.has_background && mask_override) {
        comp::composite_solid(surf, *mask_override, {sh.background.r, sh.background.g, sh.background.b, alpha}, bm, clip, smask);
    }

    // Parallel per-pixel shadings (Types 1, 2, 3)
    if (sh.type == 1 || sh.type == 2 || sh.type == 3) {
        Mat inv_ctm;
        if (!ctm.invert(inv_ctm)) return;
        Mat inv_fn_mat = Mat::identity();
        if (sh.type == 1) {
            if (!sh.fn_matrix.invert(inv_fn_mat)) return;
        }
        Mat dev_to_fn = inv_ctm.concat(inv_fn_mat);

        // Fast columnar batch path for Type 1 Function-based shading (oraculo, firmamento, enigma, fractal!)
        if (sh.type == 1 && !sh.fns.empty()) {
            int bh = y1 - y0;
            int bw = x1 - x0;
            // Use larger strips for straight-line U32 spans (amortize L3 bytecode traffic), smaller strips for branched fractals (load balance)
            bool big_u32 = (!sh.fns[0]->u32_spans.empty());
            int rows_per_task = big_u32 ? std::max(1, std::min(16, (bh + 15) / 16))
                                        : ((bw >= 512 && bh >= 64) ? 2 : std::max(1, 512 / std::max(1, bw)));
            size_t num_tasks = static_cast<size_t>((bh + rows_per_task - 1) / rows_per_task);
            // Two-step exact inverse: dev -> user (inv_ctm) -> fn domain (inv_fn_mat) preserves full f64 precision!
            const bool ctm_axis = (ctm.b == 0.0 && ctm.c == 0.0 && ctm.a != 0.0 && ctm.d != 0.0);
            const bool fn_axis = (sh.fn_matrix.b == 0.0 && sh.fn_matrix.c == 0.0 && sh.fn_matrix.a != 0.0 && sh.fn_matrix.d != 0.0);
            double fn_det = sh.fn_matrix.a * sh.fn_matrix.d - sh.fn_matrix.b * sh.fn_matrix.c;
            double inv_fdet = (std::abs(fn_det) > 1e-30) ? (1.0 / fn_det) : 0.0;
            double fm_ia = fn_axis ? (1.0 / sh.fn_matrix.a) : (sh.fn_matrix.d * inv_fdet);
            double fm_ib = fn_axis ? 0.0 : (-sh.fn_matrix.b * inv_fdet);
            double fm_ic = fn_axis ? 0.0 : (-sh.fn_matrix.c * inv_fdet);
            double fm_id = fn_axis ? (1.0 / sh.fn_matrix.d) : (sh.fn_matrix.a * inv_fdet);
            double fm_e = sh.fn_matrix.e, fm_f = sh.fn_matrix.f;

            // Continued-fraction rational recovery for axis-aligned CTM scales (eliminates 1-ULP page_to_dev drift on oraculo/firmamento!)
            auto recover_rational = [](double v, int64_t& out_n, int64_t& out_d) -> bool {
                double av = std::abs(v);
                if (!(av > 1e-9 && av < 1e9)) return false;
                double x = av;
                int64_t h0 = 0, h1 = 1, k0 = 1, k1 = 0;
                for (int it = 0; it < 24; ++it) {
                    int64_t a_i = static_cast<int64_t>(std::floor(x));
                    int64_t h2 = a_i * h1 + h0;
                    int64_t k2 = a_i * k1 + k0;
                    if (k2 > 16384 || h2 > 100000000LL) break;
                    h0 = h1; h1 = h2;
                    k0 = k1; k1 = k2;
                    double approx = static_cast<double>(h1) / static_cast<double>(k1);
                    if (std::abs(av - approx) <= 1e-13 * av) {
                        out_n = (v < 0.0) ? -h1 : h1;
                        out_d = k1;
                        return true;
                    }
                    double rem = x - static_cast<double>(a_i);
                    if (rem < 1e-13) break;
                    x = 1.0 / rem;
                }
                return false;
            };
            int64_t rat_an = 0, rat_ad = 1, rat_dn = 0, rat_dd = 1;
            const bool rat_a_ok = ctm_axis && recover_rational(ctm.a, rat_an, rat_ad);
            const bool rat_d_ok = ctm_axis && recover_rational(ctm.d, rat_dn, rat_dd);
            const double rat_e_page = rat_a_ok ? (ctm.e * static_cast<double>(rat_ad) / static_cast<double>(rat_an)) : 0.0;
            const double rat_f_page = rat_d_ok ? (ctm.f * static_cast<double>(rat_dd) / static_cast<double>(-rat_dn)) : 0.0;
            const bool rat_e_int = rat_a_ok && (std::abs(rat_e_page - std::round(rat_e_page)) < 1e-9);
            const bool rat_f_int = rat_d_ok && (rat_dn < 0) && (std::abs(rat_f_page - std::round(rat_f_page)) < 1e-9);
            const double rat_e_exact = std::round(rat_e_page);
            const double rat_f_exact = std::round(rat_f_page);

            ThreadPool::global().parallel_for(num_tasks, [&](size_t tidx) {
                int ry0 = y0 + static_cast<int>(tidx) * rows_per_task;
                int ry1 = std::min(y1, ry0 + rows_per_task);
                int max_px = (ry1 - ry0) * bw;
                thread_local std::vector<double> xs;
                thread_local std::vector<double> ys;
                thread_local std::vector<size_t> idxs;
                thread_local std::vector<float> covs;
                xs.clear(); ys.clear(); idxs.clear(); covs.clear();
                if (xs.capacity() < static_cast<size_t>(max_px)) {
                    xs.reserve(static_cast<size_t>(max_px));
                    ys.reserve(static_cast<size_t>(max_px));
                    idxs.reserve(static_cast<size_t>(max_px));
                    covs.reserve(static_cast<size_t>(max_px));
                }

                for (int y = ry0; y < ry1; ++y) {
                    double py = static_cast<double>(y) + 0.5;
                    double up_y_axis = 0.0;
                    if (ctm_axis) {
                        if (rat_f_int) up_y_axis = rat_f_exact - (py * static_cast<double>(rat_dd)) / static_cast<double>(-rat_dn);
                        else if (rat_d_ok) up_y_axis = ((py - ctm.f) * static_cast<double>(rat_dd)) / static_cast<double>(rat_dn);
                        else up_y_axis = (py - ctm.f) / ctm.d;
                    }
                    size_t row_off = static_cast<size_t>(y) * surf.width;
                    for (int x = x0; x < x1; ++x) {
                        float cov = 1.0f;
                        if (mask_override) {
                            cov = mask_override->cov[static_cast<size_t>(y - mask_override->y0) * mask_override->width() + (x - mask_override->x0)];
                            if (cov <= 0.0f) continue;
                        }
                        size_t idx = row_off + x;
                        if (has_clip_m) { cov *= clip.mask_at(x, y); if (cov <= 0.0f) continue; }
                        if (smask) { cov *= smask->at(x, y); if (cov <= 0.0f) continue; }
                        double px = static_cast<double>(x) + 0.5;
                        Vec2 up;
                        if (ctm_axis) {
                            double up_x = rat_e_int ? ((px * static_cast<double>(rat_ad)) / static_cast<double>(rat_an) - rat_e_exact)
                                        : (rat_a_ok ? (((px - ctm.e) * static_cast<double>(rat_ad)) / static_cast<double>(rat_an))
                                                    : ((px - ctm.e) / ctm.a));
                            up = {up_x, up_y_axis};
                        } else {
                            up = inv_ctm.apply(px, py);
                        }
                        if (sh.has_bbox && (up.x < sh.bbox.x0 || up.x > sh.bbox.x1 || up.y < sh.bbox.y0 || up.y > sh.bbox.y1)) continue;
                        double dx = up.x - fm_e, dy = up.y - fm_f;
                        Vec2 u{fm_ia * dx + fm_ic * dy, fm_ib * dx + fm_id * dy};
                        (void)fn_axis;
                        if (u.x < sh.domain[0] || u.x > sh.domain[1] ||
                            u.y < sh.domain[2] || u.y > sh.domain[3]) continue;
                        xs.push_back(u.x);
                        ys.push_back(u.y);
                        idxs.push_back(idx);
                        covs.push_back(cov);
                    }
                }
                int cnt = static_cast<int>(xs.size());
                if (cnt == 0) return;

                const bool fast_rgb_opaque = (sh.cs->kind == color::ColorSpace::Kind::DeviceRGB &&
                                              bm == comp::BlendMode::Normal && alpha >= 0.9999f &&
                                              !surf.knockout && surf.shape.empty() && surf.galpha.empty());
                if (sh.fns.size() == 1) {
                    int nout = sh.fns[0]->n;
                    if (nout <= 0 || nout > MAX_SH_COMPS) return;
                    thread_local std::vector<double> out_buf;
                    out_buf.resize(static_cast<size_t>(cnt) * static_cast<size_t>(nout));
                    sh.fns[0]->eval_batch_2d(xs.data(), ys.data(), cnt, out_buf.data());
                    for (int k = 0; k < cnt; ++k) {
                        const double* comps = out_buf.data() + static_cast<size_t>(k) * static_cast<size_t>(nout);
                        float r, g, b;
                        if (fast_rgb_opaque && nout >= 3) {
                            r = clamp01(static_cast<float>(comps[0]));
                            g = clamp01(static_cast<float>(comps[1]));
                            b = clamp01(static_cast<float>(comps[2]));
                            float c = covs[k];
                            if (c >= 0.9999f) {
                                surf.pixels[idxs[k]] = {r, g, b, 1.0f};
                            } else {
                                surf.pixels[idxs[k]] = comp::blend_pixel(surf.pixels[idxs[k]], {r, g, b, 1.0f}, c, bm);
                            }
                        } else {
                            double cpad[MAX_SH_COMPS]{};
                            for (int j = 0; j < nout; ++j) cpad[j] = comps[j];
                            sh.cs->to_rgb(cpad, r, g, b);
                            write_shading_pixel(surf, idxs[k], {r, g, b, alpha}, covs[k], bm);
                        }
                    }
                } else {
                    size_t nfns = std::min<size_t>(sh.fns.size(), MAX_SH_COMPS);
                    std::vector<double> out_buf(static_cast<size_t>(cnt) * MAX_SH_COMPS, 0.0);
                    for (size_t fi = 0; fi < nfns; ++fi) {
                        int fn_n = sh.fns[fi]->n;
                        if (fn_n <= 0 || fn_n > MAX_SH_COMPS) continue;
                        std::vector<double> tmp(static_cast<size_t>(cnt) * static_cast<size_t>(fn_n), 0.0);
                        sh.fns[fi]->eval_batch_2d(xs.data(), ys.data(), cnt, tmp.data());
                        for (int k = 0; k < cnt; ++k) {
                            out_buf[static_cast<size_t>(k) * MAX_SH_COMPS + fi] = tmp[static_cast<size_t>(k) * static_cast<size_t>(fn_n)];
                        }
                    }
                    for (int k = 0; k < cnt; ++k) {
                        float r, g, b;
                        sh.cs->to_rgb(out_buf.data() + static_cast<size_t>(k) * MAX_SH_COMPS, r, g, b);
                        write_shading_pixel(surf, idxs[k], {r, g, b, alpha}, covs[k], bm);
                    }
                }
            });
            return;
        }

        int bh = y1 - y0;
        ThreadPool::global().parallel_for(static_cast<size_t>(bh), [&](size_t row_idx) {
            int y = y0 + static_cast<int>(row_idx);
            double py = static_cast<double>(y) + 0.5;
            size_t row_off = static_cast<size_t>(y) * surf.width;

            for (int x = x0; x < x1; ++x) {
                float cov = 1.0f;
                if (mask_override) {
                    cov = mask_override->cov[static_cast<size_t>(y - mask_override->y0) * mask_override->width() + (x - mask_override->x0)];
                    if (cov <= 0.0f) continue;
                }
                size_t idx = row_off + x;
                if (has_clip_m) { cov *= clip.mask_at(x, y); if (cov <= 0.0f) continue; }
                if (smask) { cov *= smask->at(x, y); if (cov <= 0.0f) continue; }

                double px = static_cast<double>(x) + 0.5;
                Vec2 p = inv_ctm.apply(px, py);
                if (sh.has_bbox && (p.x < sh.bbox.x0 || p.x > sh.bbox.x1 || p.y < sh.bbox.y0 || p.y > sh.bbox.y1)) continue;

                if (sh.type == 1) {
                    Vec2 u = inv_fn_mat.apply(p.x, p.y);
                    if (u.x < sh.domain[0] || u.x > sh.domain[1] ||
                        u.y < sh.domain[2] || u.y > sh.domain[3]) continue;
                    double in[2] = {u.x, u.y};
                    float r, g, b;
                    eval_shading_color(sh, in, 2, r, g, b);
                    write_shading_pixel(surf, idx, {r, g, b, alpha}, cov, bm);
                } else if (sh.type == 2) {
                    double dx = sh.coords[2] - sh.coords[0];
                    double dy = sh.coords[3] - sh.coords[1];
                    double d2 = dx * dx + dy * dy;
                    if (d2 <= 1e-18) continue;
                    double s = ((p.x - sh.coords[0]) * dx + (p.y - sh.coords[1]) * dy) / d2;
                    if (s < 0.0) {
                        if (!sh.extend[0]) continue;
                        s = 0.0;
                    } else if (s > 1.0) {
                        if (!sh.extend[1]) continue;
                        s = 1.0;
                    }
                    double t = sh.t_domain[0] + s * (sh.t_domain[1] - sh.t_domain[0]);
                    float r, g, b;
                    eval_shading_color(sh, &t, 1, r, g, b);
                    write_shading_pixel(surf, idx, {r, g, b, alpha}, cov, bm);
                } else if (sh.type == 3) {
                    double cx0 = sh.coords[0], cy0 = sh.coords[1], r0 = sh.coords[2];
                    double cx1 = sh.coords[3], cy1 = sh.coords[4], r1 = sh.coords[5];
                    double dcx = cx1 - cx0, dcy = cy1 - cy0, dr = r1 - r0;
                    double px0 = p.x - cx0, py0 = p.y - cy0;
                    double A = dcx * dcx + dcy * dcy - dr * dr;
                    double B = -2.0 * (px0 * dcx + py0 * dcy + r0 * dr);
                    double C = px0 * px0 + py0 * py0 - r0 * r0;

                    double s_val = -1.0;
                    bool found = false;
                    auto accept = [&](double s) -> bool {
                        double rad = r0 + s * dr;
                        if (rad < 0.0) return false;
                        if (s < 0.0 && !sh.extend[0]) return false;
                        if (s > 1.0 && !sh.extend[1]) return false;
                        return true;
                    };

                    if (std::abs(A) < 1e-12) {
                        if (std::abs(B) > 1e-12) {
                            double s = -C / B;
                            if (accept(s)) { s_val = s; found = true; }
                        }
                    } else {
                        double disc = B * B - 4.0 * A * C;
                        if (disc >= 0.0) {
                            double sq = std::sqrt(disc);
                            double s1 = (-B + sq) / (2.0 * A);
                            double s2 = (-B - sq) / (2.0 * A);
                            if (s1 < s2) std::swap(s1, s2);
                            if (accept(s1)) { s_val = s1; found = true; }
                            else if (accept(s2)) { s_val = s2; found = true; }
                        }
                    }
                    if (!found) continue;
                    double s_clamped = clamp01d(s_val);
                    double t = sh.t_domain[0] + s_clamped * (sh.t_domain[1] - sh.t_domain[0]);
                    float r, g, b;
                    eval_shading_color(sh, &t, 1, r, g, b);
                    write_shading_pixel(surf, idx, {r, g, b, alpha}, cov, bm);
                }
            }
        });
        return;
    }

    // Mesh shadings (Types 4, 5, 6, 7)
    int nc = !sh.fns.empty() ? 1 : sh.cs->n_comps;
    BitReader br{sh.stream_data.data(), sh.stream_data.size(), 0};

    if (sh.type == 4) {
        auto read_t4_vtx = [&](uint32_t& flag_out, MeshVertex& vout) -> bool {
            if (!br.has_bits(static_cast<size_t>(sh.bits_per_flag))) return false;
            flag_out = br.read(sh.bits_per_flag) & 3u;
            if (!read_vertex(br, sh, nc, vout)) return false;
            // ISO 32000 §8.7.4.5.5: each Type 4 vertex record is padded to a byte boundary!
            br.bit_pos = (br.bit_pos + 7ULL) & ~7ULL;
            return true;
        };
        MeshVertex v[3];
        int count = 0;
        while (br.has_bits(static_cast<size_t>(sh.bits_per_flag))) {
            uint32_t flag = 0;
            MeshVertex nv;
            if (!read_t4_vtx(flag, nv)) break;
            if (flag == 0) {
                v[0] = nv;
                uint32_t f1 = 0, f2 = 0;
                if (!read_t4_vtx(f1, v[1])) break;
                if (!read_t4_vtx(f2, v[2])) break;
                count = 3;
            } else if (flag == 1 && count >= 3) {
                v[0] = v[1];
                v[1] = v[2];
                v[2] = nv;
            } else if (flag == 2 && count >= 3) {
                v[1] = v[2];
                v[2] = nv;
            } else {
                break;
            }
            if (count >= 3) {
                raster_gouraud_triangle(sh, v[0], v[1], v[2], ctm, alpha, bm, surf, clip, smask, mask_override, x0, y0, x1, y1);
            }
        }
    } else if (sh.type == 5) {
        int vpr = sh.vertices_per_row;
        if (vpr < 2) return;
        size_t vbits = static_cast<size_t>(2 * sh.bits_per_coord + nc * sh.bits_per_comp);
        size_t row_bits = static_cast<size_t>(vpr) * vbits;
        if (row_bits == 0) return;
        size_t num_rows = (sh.stream_data.size() * 8ULL) / row_bits;
        if (num_rows < 2) return;

        // Fast parallel banded path for DeviceRGB + no-function Type 5 meshes (e.g. malla 3000x3000!)
        // Zero global vertex buffer (O(vpr) per thread!), exact painter's order within each output band!
        const bool fast_rgb = (sh.fns.empty() && sh.cs->kind == color::ColorSpace::Kind::DeviceRGB &&
                               nc == 3 && sh.bits_per_coord <= 16 && !sh.has_bbox);
        const bool fast_16_8 = (fast_rgb && sh.bits_per_coord == 16 && sh.bits_per_comp == 8);

        if (fast_rgb && num_rows * static_cast<size_t>(vpr) >= 16384) {
            const double x_min = sh.decode[0], x_span = (sh.decode[1] - sh.decode[0]) /
                ((sh.bits_per_coord >= 32) ? 4294967295.0 : static_cast<double>((1ULL << sh.bits_per_coord) - 1ULL));
            const double y_min = sh.decode[2], y_span = (sh.decode[3] - sh.decode[2]) /
                ((sh.bits_per_coord >= 32) ? 4294967295.0 : static_cast<double>((1ULL << sh.bits_per_coord) - 1ULL));
            double c_min[3]{0, 0, 0}, c_span[3]{1, 1, 1};
            double c_denom = (sh.bits_per_comp >= 32) ? 4294967295.0 : static_cast<double>((1ULL << sh.bits_per_comp) - 1ULL);
            for (int k = 0; k < 3; ++k) {
                if (static_cast<size_t>(4 + 2 * k + 1) < sh.decode.size()) {
                    c_min[k] = sh.decode[4 + 2 * k];
                    c_span[k] = (sh.decode[4 + 2 * k + 1] - c_min[k]) / c_denom;
                } else {
                    c_span[k] = 1.0 / c_denom;
                }
            }
            const float ca = static_cast<float>(ctm.a), cb = static_cast<float>(ctm.b);
            const float cc = static_cast<float>(ctm.c), cd = static_cast<float>(ctm.d);
            const float ce = static_cast<float>(ctm.e), cf = static_cast<float>(ctm.f);
            const float fx_min = static_cast<float>(x_min), fx_span = static_cast<float>(x_span);
            const float fy_min = static_cast<float>(y_min), fy_span = static_cast<float>(y_span);
            const float fc0_min = static_cast<float>(c_min[0]), fc0_span = static_cast<float>(c_span[0]);
            const float fc1_min = static_cast<float>(c_min[1]), fc1_span = static_cast<float>(c_span[1]);
            const float fc2_min = static_cast<float>(c_min[2]), fc2_span = static_cast<float>(c_span[2]);

            auto decode_row = [&](size_t r, FastDevVtx* dst) {
                if (fast_16_8) {
                    const uint8_t* p = sh.stream_data.data() + r * static_cast<size_t>(vpr) * 7ULL;
                    for (int i = 0; i < vpr; ++i) {
                        uint16_t rx = static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
                        uint16_t ry = static_cast<uint16_t>((static_cast<uint16_t>(p[2]) << 8) | p[3]);
                        float ux = fx_min + static_cast<float>(rx) * fx_span;
                        float uy = fy_min + static_cast<float>(ry) * fy_span;
                        dst[i] = {
                            ca * ux + cc * uy + ce,
                            cb * ux + cd * uy + cf,
                            fc0_min + static_cast<float>(p[4]) * fc0_span,
                            fc1_min + static_cast<float>(p[5]) * fc1_span,
                            fc2_min + static_cast<float>(p[6]) * fc2_span
                        };
                        p += 7;
                    }
                } else {
                    BitReader rbr{sh.stream_data.data(), sh.stream_data.size(), r * row_bits};
                    for (int i = 0; i < vpr; ++i) {
                        uint32_t rx = rbr.read(sh.bits_per_coord);
                        uint32_t ry = rbr.read(sh.bits_per_coord);
                        uint32_t c0 = rbr.read(sh.bits_per_comp);
                        uint32_t c1 = rbr.read(sh.bits_per_comp);
                        uint32_t c2 = rbr.read(sh.bits_per_comp);
                        float ux = fx_min + static_cast<float>(rx) * fx_span;
                        float uy = fy_min + static_cast<float>(ry) * fy_span;
                        dst[i] = {
                            ca * ux + cc * uy + ce,
                            cb * ux + cd * uy + cf,
                            fc0_min + static_cast<float>(c0) * fc0_span,
                            fc1_min + static_cast<float>(c1) * fc1_span,
                            fc2_min + static_cast<float>(c2) * fc2_span
                        };
                    }
                }
            };

            // Pass 1: Parallel row y-bounds (only 24 KB for 3000 rows!)
            std::vector<float> row_ymin(num_rows, 1e30f);
            std::vector<float> row_ymax(num_rows, -1e30f);
            ThreadPool::global().parallel_for(num_rows, [&](size_t r) {
                float ylo = 1e30f, yhi = -1e30f;
                if (fast_16_8) {
                    const uint8_t* p = sh.stream_data.data() + r * static_cast<size_t>(vpr) * 7ULL;
                    for (int i = 0; i < vpr; ++i) {
                        uint16_t rx = static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
                        uint16_t ry = static_cast<uint16_t>((static_cast<uint16_t>(p[2]) << 8) | p[3]);
                        float ux = fx_min + static_cast<float>(rx) * fx_span;
                        float uy = fy_min + static_cast<float>(ry) * fy_span;
                        float dy = cb * ux + cd * uy + cf;
                        if (dy < ylo) ylo = dy;
                        if (dy > yhi) yhi = dy;
                        p += 7;
                    }
                } else {
                    BitReader rbr{sh.stream_data.data(), sh.stream_data.size(), r * row_bits};
                    for (int i = 0; i < vpr; ++i) {
                        uint32_t rx = rbr.read(sh.bits_per_coord);
                        uint32_t ry = rbr.read(sh.bits_per_coord);
                        rbr.bit_pos += static_cast<size_t>(3 * sh.bits_per_comp);
                        float ux = fx_min + static_cast<float>(rx) * fx_span;
                        float uy = fy_min + static_cast<float>(ry) * fy_span;
                        float dy = cb * ux + cd * uy + cf;
                        if (dy < ylo) ylo = dy;
                        if (dy > yhi) yhi = dy;
                    }
                }
                row_ymin[r] = ylo;
                row_ymax[r] = yhi;
            });

            // Pass 2: Parallel disjoint horizontal output bands with REVERSE-ORDER 64-BIT OCCLUSION!
            // ISO 32000 §8.7.4.3: a shading is a SINGLE graphic object — overlapping triangles inside the
            // mesh overwrite each other opaquely, so drawing back-to-front (last triangle first!) with a
            // per-64px occlusion bitmask writes each pixel AT MOST ONCE and terminates as soon as the band is full!
            int bh = y1 - y0;
            constexpr int BAND_H = 32;
            const int occ_stride = (surf.width + 63) >> 6;
            const bool need_band_comp = (bm != comp::BlendMode::Normal || alpha < 0.9999f || smask != nullptr ||
                                         surf.knockout || !surf.shape.empty() || !surf.galpha.empty());
            size_t nbands = static_cast<size_t>((bh + BAND_H - 1) / BAND_H);
            ThreadPool::global().parallel_for(nbands, [&](size_t bi) {
                int by0 = y0 + static_cast<int>(bi) * BAND_H;
                int by1 = std::min(y1, by0 + BAND_H);
                int cur_bh = by1 - by0;
                float fby0 = static_cast<float>(by0);
                float fby1 = static_cast<float>(by1);

                std::vector<uint64_t> occ_rows(static_cast<size_t>(cur_bh) * occ_stride, 0ULL);
                // Pre-mask bits outside [x0, x1) so chunk-full checks trigger cleanly on partial edges
                for (int ly = 0; ly < cur_bh; ++ly) {
                    uint64_t* orow = occ_rows.data() + static_cast<size_t>(ly) * occ_stride;
                    for (int x = 0; x < x0; ++x) orow[x >> 6] |= (1ULL << (x & 63));
                    for (int x = x1; x < occ_stride * 64; ++x) orow[x >> 6] |= (1ULL << (x & 63));
                }
                int rem_px = cur_bh * (x1 - x0);

                std::vector<FastDevVtx> row_a(static_cast<size_t>(vpr));
                std::vector<FastDevVtx> row_b(static_cast<size_t>(vpr));
                size_t loaded_b = SIZE_MAX;

                if (!need_band_comp) {
                    for (size_t r = num_rows - 1; r >= 1 && rem_px > 0; --r) {
                        float s_lo = std::min(row_ymin[r - 1], row_ymin[r]);
                        float s_hi = std::max(row_ymax[r - 1], row_ymax[r]);
                        if (s_hi < fby0 || s_lo > fby1) continue;

                        if (loaded_b != r) decode_row(r, row_b.data());
                        decode_row(r - 1, row_a.data());
                        loaded_b = r - 1;

                        const FastDevVtx* pa = row_a.data();
                        const FastDevVtx* pb = row_b.data();
                        for (int i = vpr - 2; i >= 0 && rem_px > 0; --i) {
                            raster_tri_rgb_occ(pa[i + 1], pb[i + 1], pb[i], alpha, bm, surf, &clip, smask, mask_override,
                                               x0, by0, x1, by1, occ_rows.data(), occ_stride, by0, rem_px);
                            raster_tri_rgb_occ(pa[i], pa[i + 1], pb[i], alpha, bm, surf, &clip, smask, mask_override,
                                               x0, by0, x1, by1, occ_rows.data(), occ_stride, by0, rem_px);
                        }
                        row_b.swap(row_a);
                    }
                } else {
                    comp::Surface band_surf;
                    band_surf.width = surf.width;
                    band_surf.height = cur_bh;
                    band_surf.pixels.assign(static_cast<size_t>(surf.width) * cur_bh, PremulRGBA::clear());
                    const float y_off = static_cast<float>(by0);

                    for (size_t r = num_rows - 1; r >= 1 && rem_px > 0; --r) {
                        float s_lo = std::min(row_ymin[r - 1], row_ymin[r]);
                        float s_hi = std::max(row_ymax[r - 1], row_ymax[r]);
                        if (s_hi < fby0 || s_lo > fby1) continue;

                        if (loaded_b != r) {
                            decode_row(r, row_b.data());
                            for (int i = 0; i < vpr; ++i) row_b[i].y -= y_off;
                        }
                        decode_row(r - 1, row_a.data());
                        for (int i = 0; i < vpr; ++i) row_a[i].y -= y_off;
                        loaded_b = r - 1;

                        const FastDevVtx* pa = row_a.data();
                        const FastDevVtx* pb = row_b.data();
                        for (int i = vpr - 2; i >= 0 && rem_px > 0; --i) {
                            raster_tri_rgb_occ(pa[i + 1], pb[i + 1], pb[i], 1.0f, comp::BlendMode::Normal, band_surf,
                                               nullptr, nullptr, nullptr, x0, 0, x1, cur_bh, occ_rows.data(), occ_stride, 0, rem_px);
                            raster_tri_rgb_occ(pa[i], pa[i + 1], pb[i], 1.0f, comp::BlendMode::Normal, band_surf,
                                               nullptr, nullptr, nullptr, x0, 0, x1, cur_bh, occ_rows.data(), occ_stride, 0, rem_px);
                        }
                        row_b.swap(row_a);
                    }

                    // Composite finished band ONCE onto surf with BlendMode, alpha, clip, smask, mask_override!
                    for (int ly = 0; ly < cur_bh; ++ly) {
                        int y = by0 + ly;
                        size_t dst_row = static_cast<size_t>(y) * surf.width;
                        size_t src_row = static_cast<size_t>(ly) * surf.width;
                        for (int x = x0; x < x1; ++x) {
                            const PremulRGBA sp = band_surf.pixels[src_row + x];
                            if (sp.a <= 0.0f) continue;
                            float cov = 1.0f;
                            if (mask_override) {
                                cov = mask_override->cov[static_cast<size_t>(y - mask_override->y0) * mask_override->width() + (x - mask_override->x0)];
                                if (cov <= 0.0f) continue;
                            }
                            size_t idx = dst_row + x;
                            if (has_clip_m) { cov *= clip.mask_at(x, y); if (cov <= 0.0f) continue; }
                            if (smask) { cov *= smask->at(x, y); if (cov <= 0.0f) continue; }
                            float inv_a = 1.0f / sp.a;
                            RGBA src{clamp01(sp.r * inv_a), clamp01(sp.g * inv_a), clamp01(sp.b * inv_a), clamp01(sp.a * alpha)};
                            write_shading_pixel(surf, idx, src, cov, bm);
                        }
                    }
                }
            });
            return;
        }

        std::vector<MeshVertex> prev_row, cur_row(static_cast<size_t>(vpr));
        while (true) {
            bool ok = true;
            for (int i = 0; i < vpr; ++i) {
                if (!read_vertex(br, sh, nc, cur_row[i])) { ok = false; break; }
            }
            if (!ok) break;
            if (!prev_row.empty()) {
                for (int i = 0; i + 1 < vpr; ++i) {
                    raster_gouraud_triangle(sh, prev_row[i], prev_row[i + 1], cur_row[i], ctm, alpha, bm, surf, clip, smask, mask_override, x0, y0, x1, y1);
                    raster_gouraud_triangle(sh, prev_row[i + 1], cur_row[i + 1], cur_row[i], ctm, alpha, bm, surf, clip, smask, mask_override, x0, y0, x1, y1);
                }
            }
            prev_row = cur_row;
        }
    } else if (sh.type == 6 || sh.type == 7) {
        // Coons (Type 6: 12 pts) & Tensor-Product (Type 7: 16 pts)
        auto read_pt = [&]() -> Vec2 {
            uint32_t rx = br.read(sh.bits_per_coord);
            uint32_t ry = br.read(sh.bits_per_coord);
            return {decode_val(rx, sh.bits_per_coord, sh.decode[0], sh.decode[1]),
                    decode_val(ry, sh.bits_per_coord, sh.decode[2], sh.decode[3])};
        };
        auto read_col = [&](double out_c[MAX_SH_COMPS]) {
            for (int i = 0; i < nc && i < MAX_SH_COMPS; ++i) {
                uint32_t rc = br.read(sh.bits_per_comp);
                double cmin = (static_cast<size_t>(4 + 2 * i + 1) < sh.decode.size()) ? sh.decode[4 + 2 * i] : 0.0;
                double cmax = (static_cast<size_t>(4 + 2 * i + 1) < sh.decode.size()) ? sh.decode[4 + 2 * i + 1] : 1.0;
                out_c[i] = decode_val(rc, sh.bits_per_comp, cmin, cmax);
            }
        };

        Vec2 prev_p[4][4]{};
        double prev_c[4][MAX_SH_COMPS]{};
        bool has_prev = false;

        while (br.has_bits(static_cast<size_t>(sh.bits_per_flag))) {
            uint32_t flag = br.read(sh.bits_per_flag) & 3u;
            Vec2 p[4][4]{};
            double c[4][MAX_SH_COMPS]{};

            if (flag == 0) {
                if (sh.type == 6) {
                    if (!br.has_bits(static_cast<size_t>(12 * 2 * sh.bits_per_coord + 4 * nc * sh.bits_per_comp))) break;
                    // Boundary order: p00,p01,p02,p03, p13,p23,p33, p32,p31,p30, p20,p10
                    p[0][0] = read_pt(); p[0][1] = read_pt(); p[0][2] = read_pt(); p[0][3] = read_pt();
                    p[1][3] = read_pt(); p[2][3] = read_pt(); p[3][3] = read_pt();
                    p[3][2] = read_pt(); p[3][1] = read_pt(); p[3][0] = read_pt();
                    p[2][0] = read_pt(); p[1][0] = read_pt();
                    // Compute 4 interior Coons points (ISO 32000 §8.7.4.5.7)
                    auto coons = [&](int i, int j) -> Vec2 {
                        double u = i / 3.0, v = j / 3.0;
                        Vec2 s1 = p[0][j] * (1.0 - u) + p[3][j] * u;
                        Vec2 s2 = p[i][0] * (1.0 - v) + p[i][3] * v;
                        Vec2 b = (p[0][0] * (1.0 - u) + p[3][0] * u) * (1.0 - v) +
                                 (p[0][3] * (1.0 - u) + p[3][3] * u) * v;
                        return s1 + s2 - b;
                    };
                    p[1][1] = coons(1, 1); p[1][2] = coons(1, 2);
                    p[2][1] = coons(2, 1); p[2][2] = coons(2, 2);
                } else {
                    if (!br.has_bits(static_cast<size_t>(16 * 2 * sh.bits_per_coord + 4 * nc * sh.bits_per_comp))) break;
                    p[0][0] = read_pt(); p[0][1] = read_pt(); p[0][2] = read_pt(); p[0][3] = read_pt();
                    p[1][3] = read_pt(); p[2][3] = read_pt(); p[3][3] = read_pt();
                    p[3][2] = read_pt(); p[3][1] = read_pt(); p[3][0] = read_pt();
                    p[2][0] = read_pt(); p[1][0] = read_pt();
                    p[1][1] = read_pt(); p[1][2] = read_pt(); p[2][2] = read_pt(); p[2][1] = read_pt();
                }
                for (int k = 0; k < 4; ++k) read_col(c[k]);
            } else if (has_prev && flag <= 3) {
                int npts = (sh.type == 6) ? 8 : 12;
                if (!br.has_bits(static_cast<size_t>(npts * 2 * sh.bits_per_coord + 2 * nc * sh.bits_per_comp))) break;
                if (flag == 1) {
                    p[0][0] = prev_p[0][3]; p[0][1] = prev_p[1][3]; p[0][2] = prev_p[2][3]; p[0][3] = prev_p[3][3];
                    std::memcpy(c[0], prev_c[1], sizeof(c[0])); std::memcpy(c[1], prev_c[2], sizeof(c[1]));
                } else if (flag == 2) {
                    p[0][0] = prev_p[3][3]; p[0][1] = prev_p[3][2]; p[0][2] = prev_p[3][1]; p[0][3] = prev_p[3][0];
                    std::memcpy(c[0], prev_c[2], sizeof(c[0])); std::memcpy(c[1], prev_c[3], sizeof(c[1]));
                } else {
                    p[0][0] = prev_p[3][0]; p[0][1] = prev_p[2][0]; p[0][2] = prev_p[1][0]; p[0][3] = prev_p[0][0];
                    std::memcpy(c[0], prev_c[3], sizeof(c[0])); std::memcpy(c[1], prev_c[0], sizeof(c[1]));
                }
                p[1][3] = read_pt(); p[2][3] = read_pt(); p[3][3] = read_pt();
                p[3][2] = read_pt(); p[3][1] = read_pt(); p[3][0] = read_pt();
                p[2][0] = read_pt(); p[1][0] = read_pt();
                if (sh.type == 6) {
                    auto coons = [&](int i, int j) -> Vec2 {
                        double u = i / 3.0, v = j / 3.0;
                        Vec2 s1 = p[0][j] * (1.0 - u) + p[3][j] * u;
                        Vec2 s2 = p[i][0] * (1.0 - v) + p[i][3] * v;
                        Vec2 b = (p[0][0] * (1.0 - u) + p[3][0] * u) * (1.0 - v) +
                                 (p[0][3] * (1.0 - u) + p[3][3] * u) * v;
                        return s1 + s2 - b;
                    };
                    p[1][1] = coons(1, 1); p[1][2] = coons(1, 2);
                    p[2][1] = coons(2, 1); p[2][2] = coons(2, 2);
                } else {
                    p[1][1] = read_pt(); p[1][2] = read_pt(); p[2][2] = read_pt(); p[2][1] = read_pt();
                }
                read_col(c[2]); read_col(c[3]);
            } else {
                break;
            }
            std::memcpy(prev_p, p, sizeof(p));
            std::memcpy(prev_c, c, sizeof(c));
            has_prev = true;
            raster_tensor_patch(sh, p, c, nc, ctm, alpha, bm, surf, clip, smask, mask_override, x0, y0, x1, y1);
        }
    }
}

} // namespace orwink::shading
