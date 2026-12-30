#include "raster.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace orwink::raster {

namespace {

constexpr double PI = 3.14159265358979323846;

struct EdgeSeg {
    double x0, y0, x1, y1;
};

// Flatten cubic Bézier recursively with tight flatness tolerance (0.15 px)
void flatten_cubic(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, double tol2,
                   std::vector<Vec2>& out, int depth = 0) {
    // Check flatness using perpendicular distance of control points to chord p0->p3
    double dx = p3.x - p0.x;
    double dy = p3.y - p0.y;
    double d2 = dx * dx + dy * dy;
    double err2 = 0.0;
    if (d2 > 1e-18) {
        double c1 = (p1.x - p0.x) * dy - (p1.y - p0.y) * dx;
        double c2 = (p2.x - p0.x) * dy - (p2.y - p0.y) * dx;
        double m = std::max(c1 * c1, c2 * c2);
        err2 = m / d2;
    } else {
        double d1 = (p1 - p0).len2();
        double d2p = (p2 - p0).len2();
        err2 = std::max(d1, d2p);
    }

    if (err2 <= tol2 || depth >= 12) {
        out.push_back(p3);
        return;
    }

    Vec2 p01 = (p0 + p1) * 0.5;
    Vec2 p12 = (p1 + p2) * 0.5;
    Vec2 p23 = (p2 + p3) * 0.5;
    Vec2 p012 = (p01 + p12) * 0.5;
    Vec2 p123 = (p12 + p23) * 0.5;
    Vec2 mid = (p012 + p123) * 0.5;

    flatten_cubic(p0, p01, p012, mid, tol2, out, depth + 1);
    flatten_cubic(mid, p123, p23, p3, tol2, out, depth + 1);
}

void flatten_quad(Vec2 p0, Vec2 p1, Vec2 p2, double tol2, std::vector<Vec2>& out, int depth = 0) {
    Vec2 c1 = p0 + (p1 - p0) * (2.0 / 3.0);
    Vec2 c2 = p2 + (p1 - p2) * (2.0 / 3.0);
    flatten_cubic(p0, c1, c2, p2, tol2, out, depth);
}

// Rasterize a single line segment (x0,y0)->(x1,y1) into analytic area + cover deltas
// For each row y, cover[x] is winding delta, area[x] is signed un-covered area in cell (x,y).
// Exact integration (equivalent to FreeType ftgrays / Vello analytic AA):
// A segment crossing pixel (ix, iy) from (fx0, fy0) to (fx1, fy1) with dy = fy1 - fy0:
//   cover[ix] += dy
//   area[ix]  += dy * (1 - 0.5 * (fx0 + fx1))
// Then left-to-right accumulation:
//   winding += cover[x]
//   pixel_winding = winding - cover[x] + area[x]
// Wait: let's verify the sign!
// Suppose a vertical down-going edge at x = 0.25 from y=0 to y=1 (dy = +1):
// The region to the RIGHT of x=0.25 (i.e. x in [0.25, 1.0]) is inside!
// Area inside cell ix=0 is (1.0 - 0.25) * 1.0 = 0.75.
// At x=0: pixel_winding = prev_winding (0) + dy * (1 - 0.25) = 0.75!
// Then running_winding becomes 0 + dy = +1.0 for x=1, 2, ...!
// Let's check horizontal edge: dy = 0 -> contributes 0 to both cover and area.
// Let's check diagonal edge from (0, 0) to (1, 1) (dy = +1):
// Area to the right of the diagonal in [0,1]x[0,1] is 0.5!
// Formula gives dy * (1 - 0.5*(0+1)) = 1 * 0.5 = 0.5, and running_winding after cell = +1!
// IT IS EXACT FOR EVERY LINE SEGMENT!
inline void raster_segment_analytic(double x0, double y0, double x1, double y1,
                                    int bx0, int by0, int bw, int bh,
                                    bool is_eo,
                                    float* __restrict row_cover,
                                    float* __restrict row_area,
                                    uint8_t* __restrict row_hits,
                                    uint8_t* __restrict row_conflict,
                                    bool& any_conflict) noexcept {
    if (y0 == y1) return;
    double dir = 1.0;
    if (y0 > y1) {
        std::swap(x0, x1);
        std::swap(y0, y1);
        dir = -1.0;
    }

    // Clip vertically to [by0, by0 + bh]
    double min_y = static_cast<double>(by0);
    double max_y = static_cast<double>(by0 + bh);
    if (y1 <= min_y || y0 >= max_y) return;

    double dx_dy = (x1 - x0) / (y1 - y0);
    if (y0 < min_y) {
        x0 += (min_y - y0) * dx_dy;
        y0 = min_y;
    }
    if (y1 > max_y) {
        x1 += (max_y - y1) * dx_dy;
        y1 = max_y;
    }

    int iy_start = std::max(by0, static_cast<int>(std::floor(y0)));
    int iy_end = std::min(by0 + bh - 1, static_cast<int>(std::floor(y1 - 1e-12)));
    if (iy_end < iy_start) return;

    double cur_y = y0;
    double cur_x = x0;

    for (int iy = iy_start; iy <= iy_end; ++iy) {
        double next_y = std::min(y1, static_cast<double>(iy + 1));
        double dy = next_y - cur_y;
        if (dy <= 0.0) { cur_y = next_y; continue; }
        double next_x = (next_y == y1) ? x1 : (cur_x + dy * dx_dy);

        const size_t ridx = static_cast<size_t>(iy - by0);
        const size_t roff = ridx * static_cast<size_t>(bw + 1);
        float* cov_row = row_cover + roff;
        float* area_row = row_area + roff;
        uint8_t* hit_row = row_hits + roff;
        const uint8_t sbit = (dir > 0.0) ? 1u : 2u;
        auto mark_hit = [&](int rx) noexcept {
            uint8_t prev = hit_row[rx];
            uint8_t next = static_cast<uint8_t>(prev | sbit);
            hit_row[rx] = next;
            if (prev != 0u) {
                if ((next == 3u) || is_eo || std::abs(cov_row[rx]) > 1.0005f) {
                    row_conflict[ridx] = 1u;
                    any_conflict = true;
                }
            }
        };

        // Segment piece inside scanline row iy: (cur_x, cur_y) -> (next_x, next_y)
        double sx0 = cur_x, sx1 = next_x;
        double sy0 = cur_y, sy1 = next_y;
        double x_lo = std::min(sx0, sx1);
        double x_hi = std::max(sx0, sx1);

        // If completely left of bx0: contributes full dir*dy to winding entering bx0
        // (never crosses inside pixel 0, so it cannot cause an intra-pixel conflict!)
        const double d_bx0 = static_cast<double>(bx0);
        const double d_bx1 = static_cast<double>(bx0 + bw);
        if (x_hi <= d_bx0) {
            cov_row[0] += static_cast<float>(dir * dy);
            area_row[0] += static_cast<float>(dir * dy);
            if (is_eo && dy < 0.9995) {
                row_conflict[ridx] = 1u;
                any_conflict = true;
            }
        } else if (x_lo >= d_bx1) {
            // Completely right of bbox: no effect
        } else {
            // Clip horizontally to [d_bx0, d_bx1] in double BEFORE casting to int (safe for 1e20 coords!)
            if (x_lo < d_bx0 || x_hi > d_bx1) {
                double inv_dx = 1.0 / (sx1 - sx0);
                if (sx0 < d_bx0) {
                    double y_cut = sy0 + (d_bx0 - sx0) * (sy1 - sy0) * inv_dx;
                    double ldy = dir * (y_cut - sy0);
                    cov_row[0] += static_cast<float>(ldy);
                    area_row[0] += static_cast<float>(ldy);
                    if (is_eo && std::abs(ldy) < 0.9995) { row_conflict[ridx] = 1u; any_conflict = true; }
                    sx0 = d_bx0; sy0 = y_cut;
                } else if (sx1 < d_bx0) {
                    double y_cut = sy0 + (d_bx0 - sx0) * (sy1 - sy0) * inv_dx;
                    double ldy = dir * (sy1 - y_cut);
                    cov_row[0] += static_cast<float>(ldy);
                    area_row[0] += static_cast<float>(ldy);
                    if (is_eo && std::abs(ldy) < 0.9995) { row_conflict[ridx] = 1u; any_conflict = true; }
                    sx1 = d_bx0; sy1 = y_cut;
                }
                if (sx0 > d_bx1) {
                    double y_cut = sy0 + (d_bx1 - sx0) * (sy1 - sy0) * inv_dx;
                    sx0 = d_bx1; sy0 = y_cut;
                } else if (sx1 > d_bx1) {
                    double y_cut = sy0 + (d_bx1 - sx0) * (sy1 - sy0) * inv_dx;
                    sx1 = d_bx1; sy1 = y_cut;
                }
                dy = sy1 - sy0;
                if (dy <= 0.0) { cur_y = next_y; cur_x = next_x; continue; }
            }
            // Walk horizontal pixel cells crossed by (sx0, sy0) -> (sx1, sy1)
            if (!std::isfinite(sx0) || !std::isfinite(sx1) || !std::isfinite(dy)) {
                cur_y = next_y; cur_x = next_x; continue;
            }
            sx0 = std::clamp(sx0, d_bx0, d_bx1);
            sx1 = std::clamp(sx1, d_bx0, d_bx1);
            int ix0 = std::clamp(static_cast<int>(std::floor(sx0)), bx0, bx0 + bw - 1);
            int ix1 = std::clamp(static_cast<int>(std::floor(sx1)), bx0, bx0 + bw - 1);
            if (ix0 == ix1) {
                int rx = ix0 - bx0;
                double sdy = dir * dy;
                double fx_mid = std::clamp(0.5 * (sx0 + sx1) - static_cast<double>(ix0), 0.0, 1.0);
                cov_row[rx] += static_cast<float>(sdy);
                area_row[rx] += static_cast<float>(sdy * (1.0 - fx_mid));
                mark_hit(rx);
            } else {
                // Multi-cell crossing within one scanline
                double inv_dx = 1.0 / (sx1 - sx0);
                double p_x = sx0, p_y = sy0;
                int step = (sx1 > sx0) ? 1 : -1;
                int ix = ix0;
                while (true) {
                    double cell_exit_x = (step > 0) ? static_cast<double>(ix + 1) : static_cast<double>(ix);
                    bool last = (step > 0) ? (cell_exit_x >= sx1) : (cell_exit_x <= sx1);
                    double q_x = last ? sx1 : cell_exit_x;
                    double q_y = last ? sy1 : (sy0 + (q_x - sx0) * (sy1 - sy0) * inv_dx);
                    double sub_dy = dir * (q_y - p_y);

                    int rx = ix - bx0;
                    if (rx >= 0 && rx < bw) {
                        double fx_mid = std::clamp(0.5 * (p_x + q_x) - static_cast<double>(ix), 0.0, 1.0);
                        cov_row[rx] += static_cast<float>(sub_dy);
                        area_row[rx] += static_cast<float>(sub_dy * (1.0 - fx_mid));
                        mark_hit(rx);
                    }
                    if (last) break;
                    p_x = q_x;
                    p_y = q_y;
                    ix += step;
                }
            }
        }
        cur_y = next_y;
        cur_x = next_x;
    }
}

void add_arc(Path& out, Vec2 center, double radius, double a0, double a1, bool ccw) {
    if (!std::isfinite(radius) || !std::isfinite(a0) || !std::isfinite(a1) ||
        !std::isfinite(center.x) || !std::isfinite(center.y)) return;
    double da = a1 - a0;
    if (ccw) {
        while (da < 0.0) da += 2.0 * PI;
    } else {
        while (da > 0.0) da -= 2.0 * PI;
    }
    double est = std::ceil(std::abs(da) * std::max(radius, 1.0) * 0.5);
    int steps = (!std::isfinite(est) || est >= 64.0) ? 64 : std::max(2, static_cast<int>(est));
    for (int i = 1; i <= steps; ++i) {
        double a = a0 + da * (static_cast<double>(i) / static_cast<double>(steps));
        out.line_to(center.x + radius * std::cos(a), center.y + radius * std::sin(a));
    }
}

void add_circle_disk(Path& out, Vec2 center, double radius) {
    if (!std::isfinite(radius) || radius < 0.0 ||
        !std::isfinite(center.x) || !std::isfinite(center.y)) return;
    // Clockwise orientation to match open stroke contour winding (so overlapping dots & strokes never cancel!)
    double est = std::ceil(2.0 * PI * std::sqrt(std::max(radius, 1.0)) * 1.5);
    int steps = (!std::isfinite(est) || est >= 96.0) ? 96 : std::max(12, static_cast<int>(est));
    out.move_to(center.x + radius, center.y);
    for (int i = 1; i < steps; ++i) {
        double a = -2.0 * PI * static_cast<double>(i) / static_cast<double>(steps);
        out.line_to(center.x + radius * std::cos(a), center.y + radius * std::sin(a));
    }
    out.close();
}

} // namespace

void Path::append(const Path& other, const Mat& m) {
    size_t pi = 0;
    for (Verb v : other.verbs) {
        switch (v) {
        case Verb::MoveTo:
            move_to(m.apply(other.pts[pi]).x, m.apply(other.pts[pi]).y);
            pi += 1;
            break;
        case Verb::LineTo:
            line_to(m.apply(other.pts[pi]).x, m.apply(other.pts[pi]).y);
            pi += 1;
            break;
        case Verb::QuadTo: {
            Vec2 p1 = m.apply(other.pts[pi]);
            Vec2 p2 = m.apply(other.pts[pi + 1]);
            quad_to(p1.x, p1.y, p2.x, p2.y);
            pi += 2;
            break;
        }
        case Verb::CubicTo: {
            Vec2 p1 = m.apply(other.pts[pi]);
            Vec2 p2 = m.apply(other.pts[pi + 1]);
            Vec2 p3 = m.apply(other.pts[pi + 2]);
            cubic_to(p1.x, p1.y, p2.x, p2.y, p3.x, p3.y);
            pi += 3;
            break;
        }
        case Verb::Close:
            close();
            break;
        }
    }
}

Rect Path::bounds(const Mat& m) const noexcept {
    Rect r = Rect::empty();
    for (const Vec2& p : pts) r.include(m.apply(p));
    return r;
}

void rasterize_fill(const Path& path, const Mat& ctm, FillRule rule,
                    int dev_w, int dev_h, const Rect& clip_bounds,
                    CoverageMask& out) {
    out.x0 = out.y0 = out.x1 = out.y1 = 0;
    out.cov.clear();
    if (path.empty() || dev_w <= 0 || dev_h <= 0) return;

    // Flatten path into device space edges and compute tight bbox
    Rect dev_clip = Rect{0.0, 0.0, static_cast<double>(dev_w), static_cast<double>(dev_h)}.intersect(clip_bounds);
    if (dev_clip.is_empty()) return;

    Rect pb = path.bounds(ctm).intersect(dev_clip);
    if (pb.is_empty()) return;

    int bx0 = std::clamp(static_cast<int>(std::floor(pb.x0)), 0, dev_w);
    int by0 = std::clamp(static_cast<int>(std::floor(pb.y0)), 0, dev_h);
    int bx1 = std::clamp(static_cast<int>(std::ceil(pb.x1)), 0, dev_w);
    int by1 = std::clamp(static_cast<int>(std::ceil(pb.y1)), 0, dev_h);
    if (bx0 >= bx1 || by0 >= by1) return;

    int bw = bx1 - bx0;
    int bh = by1 - by0;

    // ============================================================
    // PARALLEL CONTINUOUS-X EXACT INTERVAL RASTERIZER (SS_Y=2, O(M) BUCKETED)
    // For massive/dense paths (> 8192 verbs, e.g. ovillo 1M edges):
    // Exact continuous-X integration catches sub-0.01px needles without
    // float drift or O(M log M) full-scanline sorting!
    // ============================================================
    if (path.verbs.size() > 8192) {
        // Pre-oriented edge with precomputed dx_dy (zero division in inner scanline loop!)
        struct PreEdge { double x0, y0, y1, dx_dy; int32_t dir; };
        std::vector<PreEdge> edges;
        edges.reserve(path.verbs.size());
        std::vector<Vec2> flat_pts;
        flat_pts.reserve(64);
        constexpr double TOL2 = 0.12 * 0.12;
        Vec2 sub_start{0, 0}, cur{0, 0};
        bool has_cur = false;
        size_t pi = 0;
        const double clip_y0 = static_cast<double>(by0);
        const double clip_y1 = static_cast<double>(by1);

        auto push_e = [&](Vec2 a, Vec2 b) {
            if (a.y == b.y) return;
            int32_t dir = 1;
            if (a.y > b.y) { std::swap(a, b); dir = -1; }
            if (b.y <= clip_y0 || a.y >= clip_y1) return;
            double dx_dy = (b.x - a.x) / (b.y - a.y);
            if (a.y < clip_y0) { a.x += (clip_y0 - a.y) * dx_dy; a.y = clip_y0; }
            if (b.y > clip_y1) { b.x += (clip_y1 - b.y) * dx_dy; b.y = clip_y1; }
            if (b.y <= a.y || !std::isfinite(a.x) || !std::isfinite(dx_dy)) return;
            edges.push_back({a.x, a.y, b.y, dx_dy, dir});
        };
        for (Path::Verb v : path.verbs) {
            switch (v) {
            case Path::Verb::MoveTo:
                if (has_cur && (cur.x != sub_start.x || cur.y != sub_start.y)) push_e(cur, sub_start);
                cur = ctm.apply(path.pts[pi++]);
                sub_start = cur;
                has_cur = true;
                break;
            case Path::Verb::LineTo: {
                Vec2 nxt = ctm.apply(path.pts[pi++]);
                if (has_cur) push_e(cur, nxt);
                cur = nxt;
                break;
            }
            case Path::Verb::QuadTo: {
                Vec2 c = ctm.apply(path.pts[pi++]);
                Vec2 p = ctm.apply(path.pts[pi++]);
                if (has_cur) {
                    flat_pts.clear();
                    flatten_quad(cur, c, p, TOL2, flat_pts);
                    Vec2 prev = cur;
                    for (const Vec2& q : flat_pts) { push_e(prev, q); prev = q; }
                }
                cur = p;
                break;
            }
            case Path::Verb::CubicTo: {
                Vec2 c1 = ctm.apply(path.pts[pi++]);
                Vec2 c2 = ctm.apply(path.pts[pi++]);
                Vec2 p = ctm.apply(path.pts[pi++]);
                if (has_cur) {
                    flat_pts.clear();
                    flatten_cubic(cur, c1, c2, p, TOL2, flat_pts);
                    Vec2 prev = cur;
                    for (const Vec2& q : flat_pts) { push_e(prev, q); prev = q; }
                }
                cur = p;
                break;
            }
            case Path::Verb::Close:
                if (has_cur) { push_e(cur, sub_start); cur = sub_start; }
                break;
            }
        }
        if (has_cur && (cur.x != sub_start.x || cur.y != sub_start.y)) push_e(cur, sub_start);

        out.x0 = bx0; out.y0 = by0; out.x1 = bx1; out.y1 = by1;
        out.cov.assign(static_cast<size_t>(bw) * static_cast<size_t>(bh), 0.0f);
        if (edges.empty()) return;

        constexpr int SS_Y = 2;
        constexpr int BAND_H = 16;
        int num_bands = (bh + BAND_H - 1) / BAND_H;
        const double d_bx0 = static_cast<double>(bx0);
        const double d_by0 = static_cast<double>(by0);
        const float f_bw = static_cast<float>(bw);

        // Compact 20-byte float edges (relative to bx0/by0) for 2x cache bandwidth in massive paths (ovillo!)
        // Gate on bw <= 65535 and float32-safe magnitudes; otherwise fall back to double-precision band scan!
        bool compact_ok = (bw <= 65535);
        struct CompactEdge { float rx0, ry0, ry1, dx_dy; int32_t dir; };
        std::vector<CompactEdge> cedges;
        if (compact_ok) {
            cedges.reserve(edges.size());
            for (const auto& e : edges) {
                double rx0 = e.x0 - d_bx0;
                double ry0 = e.y0 - d_by0;
                double ry1 = e.y1 - d_by0;
                float fdx = static_cast<float>(e.dx_dy);
                if (std::abs(rx0) > 1e7 || std::abs(ry1) > 1e7 || !std::isfinite(fdx)) {
                    compact_ok = false;
                    break;
                }
                cedges.push_back({static_cast<float>(rx0), static_cast<float>(ry0),
                                  static_cast<float>(ry1), fdx, e.dir});
            }
        }
        if (!compact_ok) {
            cedges.clear();
            cedges.shrink_to_fit();
            std::vector<uint32_t> b_cnt(static_cast<size_t>(num_bands), 0);
            for (const auto& e : edges) {
                int b0 = std::clamp(static_cast<int>(std::floor(e.y0 - clip_y0)) / BAND_H, 0, num_bands - 1);
                int b1 = std::clamp(static_cast<int>(std::floor(e.y1 - clip_y0)) / BAND_H, 0, num_bands - 1);
                for (int b = b0; b <= b1; ++b) ++b_cnt[static_cast<size_t>(b)];
            }
            std::vector<uint32_t> b_off(static_cast<size_t>(num_bands + 1), 0);
            for (int b = 0; b < num_bands; ++b) b_off[static_cast<size_t>(b + 1)] = b_off[static_cast<size_t>(b)] + b_cnt[static_cast<size_t>(b)];
            std::vector<uint32_t> b_edges(b_off[static_cast<size_t>(num_bands)]);
            {
                std::vector<uint32_t> cur_off = b_off;
                for (uint32_t ei = 0; ei < static_cast<uint32_t>(edges.size()); ++ei) {
                    const auto& e = edges[ei];
                    int b0 = std::clamp(static_cast<int>(std::floor(e.y0 - clip_y0)) / BAND_H, 0, num_bands - 1);
                    int b1 = std::clamp(static_cast<int>(std::floor(e.y1 - clip_y0)) / BAND_H, 0, num_bands - 1);
                    for (int b = b0; b <= b1; ++b) b_edges[cur_off[static_cast<size_t>(b)]++] = ei;
                }
            }
            const bool is_nz = (rule == FillRule::NonZero);
            constexpr float inv_ss = 1.0f / static_cast<float>(SS_Y);
            ThreadPool::global().parallel_for(static_cast<size_t>(num_bands), [&](size_t bidx) {
                uint32_t es = b_off[bidx], ee = b_off[bidx + 1];
                if (es == ee) return;
                int ry0 = static_cast<int>(bidx) * BAND_H;
                int ry1 = std::min(bh, ry0 + BAND_H);
                thread_local std::vector<std::pair<double, int32_t>> xhits;
                for (int r = ry0; r < ry1; ++r) {
                    float* dst = out.cov.data() + static_cast<size_t>(r) * static_cast<size_t>(bw);
                    for (int sy = 0; sy < SS_Y; ++sy) {
                        double yy = static_cast<double>(by0 + r) + (static_cast<double>(sy) + 0.5) * inv_ss;
                        xhits.clear();
                        int32_t w = 0;
                        for (uint32_t p = es; p < ee; ++p) {
                            const auto& e = edges[b_edges[p]];
                            if (yy < e.y0 || yy >= e.y1) continue;
                            double rx = (e.x0 + (yy - e.y0) * e.dx_dy) - d_bx0;
                            if (rx <= 0.0) w += e.dir;
                            else if (rx < static_cast<double>(bw)) xhits.push_back({rx, e.dir});
                        }
                        if (xhits.empty()) {
                            if (is_nz ? (w != 0) : ((w & 1) != 0)) for (int x = 0; x < bw; ++x) dst[x] += inv_ss;
                            continue;
                        }
                        std::sort(xhits.begin(), xhits.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
                        double cur_x = 0.0;
                        for (const auto& h : xhits) {
                            if (is_nz ? (w != 0) : ((w & 1) != 0)) {
                                int x0_i = std::clamp(static_cast<int>(std::floor(cur_x)), 0, bw);
                                int x1_i = std::clamp(static_cast<int>(std::floor(h.first)), 0, bw - 1);
                                for (int x = x0_i; x <= x1_i; ++x) {
                                    double ov = std::min<double>(x + 1, h.first) - std::max<double>(x, cur_x);
                                    if (ov > 0.0) dst[x] += static_cast<float>(ov) * inv_ss;
                                }
                            }
                            w += h.second;
                            cur_x = h.first;
                        }
                        if (is_nz ? (w != 0) : ((w & 1) != 0)) {
                            int x0_i = std::clamp(static_cast<int>(std::floor(cur_x)), 0, bw);
                            for (int x = x0_i; x < bw; ++x) {
                                double ov = static_cast<double>(x + 1) - std::max<double>(x, cur_x);
                                if (ov > 0.0) dst[x] += static_cast<float>(ov) * inv_ss;
                            }
                        }
                    }
                }
            });
            return;
        }

        // Pre-bin edge indices into horizontal bands (flat CSR: zero nested vector overhead!)
        std::vector<uint32_t> b_cnt(static_cast<size_t>(num_bands), 0);
        for (const auto& e : cedges) {
            int b0 = std::clamp(static_cast<int>(std::floor(e.ry0)) / BAND_H, 0, num_bands - 1);
            int b1 = std::clamp(static_cast<int>(std::floor(e.ry1)) / BAND_H, 0, num_bands - 1);
            for (int b = b0; b <= b1; ++b) ++b_cnt[static_cast<size_t>(b)];
        }
        std::vector<uint32_t> b_off(static_cast<size_t>(num_bands + 1), 0);
        for (int b = 0; b < num_bands; ++b) b_off[static_cast<size_t>(b + 1)] = b_off[static_cast<size_t>(b)] + b_cnt[static_cast<size_t>(b)];
        std::vector<uint32_t> b_edges(b_off[static_cast<size_t>(num_bands)]);
        {
            std::vector<uint32_t> cur_off = b_off;
            for (uint32_t ei = 0; ei < static_cast<uint32_t>(cedges.size()); ++ei) {
                const auto& e = cedges[ei];
                int b0 = std::clamp(static_cast<int>(std::floor(e.ry0)) / BAND_H, 0, num_bands - 1);
                int b1 = std::clamp(static_cast<int>(std::floor(e.ry1)) / BAND_H, 0, num_bands - 1);
                for (int b = b0; b <= b1; ++b) b_edges[cur_off[static_cast<size_t>(b)]++] = ei;
            }
        }

        // Direct zero-copy band scan with packed 32-bit (fx_u16 | dir) hits!
        ThreadPool::global().parallel_for(static_cast<size_t>(num_bands), [&](size_t bidx) {
            uint32_t es = b_off[bidx], ee = b_off[bidx + 1];
            if (es == ee) return;
            int ry0 = static_cast<int>(bidx) * BAND_H;
            int ry1 = std::min(bh, ry0 + BAND_H);
            int rows = ry1 - ry0;

            struct SubHit { uint16_t px; uint16_t fx_dir; };
            thread_local std::vector<SubHit> hits;
            thread_local std::vector<uint32_t> cnt;
            thread_local std::vector<uint32_t> off;
            thread_local std::vector<uint32_t> buckets; // packed: (fx_u16 << 1) | (dir > 0 ? 1 : 0)
            if (cnt.size() < static_cast<size_t>(bw)) cnt.resize(static_cast<size_t>(bw));
            if (off.size() < static_cast<size_t>(bw + 1)) off.resize(static_cast<size_t>(bw + 1));

            constexpr float inv_ss = 1.0f / static_cast<float>(SS_Y);
            const bool is_nz = (rule == FillRule::NonZero);
            const CompactEdge* eptr = cedges.data();
            const uint32_t* bptr = b_edges.data();

            for (int r = 0; r < rows; ++r) {
                float* dst = out.cov.data() + static_cast<size_t>(ry0 + r) * static_cast<size_t>(bw);
                for (int sy = 0; sy < SS_Y; ++sy) {
                    float yy = static_cast<float>(ry0 + r) + (static_cast<float>(sy) + 0.5f) * inv_ss;
                    hits.clear();
                    int32_t w = 0;
                    for (uint32_t p = es; p < ee; ++p) {
                        const CompactEdge& e = eptr[bptr[p]];
                        if (yy < e.ry0 || yy >= e.ry1) continue;
                        float rx = e.rx0 + (yy - e.ry0) * e.dx_dy;
                        if (rx <= 0.0f) {
                            w += e.dir;
                        } else if (rx < f_bw) {
                            int px = static_cast<int>(rx);
                            if (px >= bw) px = bw - 1;
                            uint32_t fx15 = static_cast<uint32_t>((rx - static_cast<float>(px)) * 32767.0f + 0.5f);
                            if (fx15 > 32767u) fx15 = 32767u;
                            uint16_t packed = static_cast<uint16_t>((fx15 << 1) | (e.dir > 0 ? 1u : 0u));
                            hits.push_back({static_cast<uint16_t>(px), packed});
                        }
                    }
                    if (hits.empty()) {
                        if (is_nz ? (w != 0) : ((w & 1) != 0)) {
                            for (int x = 0; x < bw; ++x) dst[x] += inv_ss;
                        }
                        continue;
                    }
                    std::memset(cnt.data(), 0, static_cast<size_t>(bw) * sizeof(uint32_t));
                    for (const auto& h : hits) cnt[h.px]++;
                    uint32_t sum = 0;
                    for (int x = 0; x < bw; ++x) { off[x] = sum; sum += cnt[x]; }
                    off[bw] = sum;
                    buckets.resize(sum);
                    for (const auto& h : hits) buckets[off[h.px]++] = h.fx_dir;

                    constexpr float inv_32767 = 1.0f / 32767.0f;
                    for (int x = 0; x < bw; ++x) {
                        uint32_t c = cnt[x];
                        if (c == 0) {
                            if (is_nz ? (w != 0) : ((w & 1) != 0)) dst[x] += inv_ss;
                            continue;
                        }
                        uint32_t* b = buckets.data() + (off[x] - c);
                        if (c == 1) {
                            uint32_t v0 = b[0];
                            float fx = static_cast<float>(v0 >> 1) * inv_32767;
                            int32_t d0 = (v0 & 1u) ? 1 : -1;
                            float cov = 0.0f;
                            if (is_nz ? (w != 0) : ((w & 1) != 0)) cov += fx;
                            w += d0;
                            if (is_nz ? (w != 0) : ((w & 1) != 0)) cov += (1.0f - fx);
                            dst[x] += cov * inv_ss;
                            continue;
                        }
                        if (c <= 24) {
                            for (uint32_t i = 1; i < c; ++i) {
                                uint32_t key = b[i];
                                int32_t j = static_cast<int32_t>(i) - 1;
                                while (j >= 0 && b[j] > key) { b[j + 1] = b[j]; --j; }
                                b[j + 1] = key;
                            }
                        } else {
                            std::sort(b, b + c);
                        }
                        float prev_x = 0.0f;
                        float cov = 0.0f;
                        for (uint32_t i = 0; i < c; ++i) {
                            uint32_t vi = b[i];
                            float fx = static_cast<float>(vi >> 1) * inv_32767;
                            if (is_nz ? (w != 0) : ((w & 1) != 0)) cov += (fx - prev_x);
                            w += (vi & 1u) ? 1 : -1;
                            prev_x = fx;
                        }
                        if (is_nz ? (w != 0) : ((w & 1) != 0)) cov += (1.0f - prev_x);
                        dst[x] += cov * inv_ss;
                    }
                }
            }
        });
        return;
    }

    size_t grid_stride = static_cast<size_t>(bw + 1);
    size_t grid_size = grid_stride * static_cast<size_t>(bh);
    // Thread-local scratch avoids repeated kernel mmap/munmap page faults on large bounding boxes (e.g. guiones!)
    thread_local std::vector<float> tl_cover;
    thread_local std::vector<float> tl_area;
    thread_local std::vector<uint8_t> tl_sign;
    thread_local std::vector<uint8_t> tl_row_conflict;
    if (tl_cover.size() < grid_size) {
        tl_cover.resize(grid_size);
        tl_area.resize(grid_size);
        tl_sign.resize(grid_size);
    }
    if (tl_row_conflict.size() < static_cast<size_t>(bh)) {
        tl_row_conflict.resize(static_cast<size_t>(bh));
    }
    std::memset(tl_cover.data(), 0, grid_size * sizeof(float));
    std::memset(tl_area.data(), 0, grid_size * sizeof(float));
    std::memset(tl_sign.data(), 0, grid_size * sizeof(uint8_t));
    std::memset(tl_row_conflict.data(), 0, static_cast<size_t>(bh) * sizeof(uint8_t));
    float* cover_ptr = tl_cover.data();
    float* area_ptr = tl_area.data();
    uint8_t* sign_ptr = tl_sign.data();
    uint8_t* row_conflict_ptr = tl_row_conflict.data();
    bool any_conflict = false;

    struct ReplayEdge { double x0, y0, y1, dx_dy; int32_t dir; };
    thread_local std::vector<ReplayEdge> tl_edges;
    tl_edges.clear();
    const double clip_y0 = static_cast<double>(by0);
    const double clip_y1 = static_cast<double>(by1);

    std::vector<Vec2> flat_pts;
    flat_pts.reserve(64);
    constexpr double TOL2 = 0.12 * 0.12;

    Vec2 sub_start{0, 0};
    Vec2 cur{0, 0};
    bool has_cur = false;
    size_t pi = 0;

    const bool is_eo = (rule == FillRule::EvenOdd);
    auto emit_edge = [&](Vec2 a, Vec2 b) {
        if (a.y == b.y) return;
        raster_segment_analytic(a.x, a.y, b.x, b.y, bx0, by0, bw, bh, is_eo, cover_ptr, area_ptr,
                                sign_ptr, row_conflict_ptr, any_conflict);
        int32_t dir = 1;
        if (a.y > b.y) { std::swap(a, b); dir = -1; }
        if (b.y > clip_y0 && a.y < clip_y1) {
            double dx_dy = (b.x - a.x) / (b.y - a.y);
            if (a.y < clip_y0) { a.x += (clip_y0 - a.y) * dx_dy; a.y = clip_y0; }
            if (b.y > clip_y1) { b.x += (clip_y1 - b.y) * dx_dy; b.y = clip_y1; }
            if (b.y > a.y && std::isfinite(a.x) && std::isfinite(dx_dy)) {
                tl_edges.push_back({a.x, a.y, b.y, dx_dy, dir});
            }
        }
    };

    for (Path::Verb v : path.verbs) {
        switch (v) {
        case Path::Verb::MoveTo:
            if (has_cur && (cur.x != sub_start.x || cur.y != sub_start.y)) {
                emit_edge(cur, sub_start);
            }
            cur = ctm.apply(path.pts[pi++]);
            sub_start = cur;
            has_cur = true;
            break;
        case Path::Verb::LineTo: {
            Vec2 nxt = ctm.apply(path.pts[pi++]);
            if (has_cur) emit_edge(cur, nxt);
            cur = nxt;
            break;
        }
        case Path::Verb::QuadTo: {
            Vec2 c = ctm.apply(path.pts[pi++]);
            Vec2 p = ctm.apply(path.pts[pi++]);
            if (has_cur) {
                flat_pts.clear();
                flatten_quad(cur, c, p, TOL2, flat_pts);
                Vec2 prev = cur;
                for (const Vec2& q : flat_pts) { emit_edge(prev, q); prev = q; }
            }
            cur = p;
            break;
        }
        case Path::Verb::CubicTo: {
            Vec2 c1 = ctm.apply(path.pts[pi++]);
            Vec2 c2 = ctm.apply(path.pts[pi++]);
            Vec2 p = ctm.apply(path.pts[pi++]);
            if (has_cur) {
                flat_pts.clear();
                flatten_cubic(cur, c1, c2, p, TOL2, flat_pts);
                Vec2 prev = cur;
                for (const Vec2& q : flat_pts) { emit_edge(prev, q); prev = q; }
            }
            cur = p;
            break;
        }
        case Path::Verb::Close:
            if (has_cur) {
                emit_edge(cur, sub_start);
                cur = sub_start;
            }
            break;
        }
    }
    if (has_cur && (cur.x != sub_start.x || cur.y != sub_start.y)) {
        emit_edge(cur, sub_start);
    }

    // Prefix-sum scanlines into final coverage [0, 1]
    out.x0 = bx0; out.y0 = by0; out.x1 = bx1; out.y1 = by1;
    out.cov.resize(static_cast<size_t>(bw) * static_cast<size_t>(bh));

    auto prefix_row = [&](size_t y_idx) {
        int y = static_cast<int>(y_idx);
        if (any_conflict && row_conflict_ptr[y]) return;
        const float* cr = cover_ptr + static_cast<size_t>(y) * grid_stride;
        const float* ar = area_ptr + static_cast<size_t>(y) * grid_stride;
        float* dst = out.cov.data() + static_cast<size_t>(y) * static_cast<size_t>(bw);

        float winding = 0.0f;
        if (rule == FillRule::NonZero) {
            for (int x = 0; x < bw; ++x) {
                float w_cell = winding + ar[x];
                winding += cr[x];
                float c = std::abs(w_cell);
                dst[x] = c >= 1.0f ? 1.0f : c;
            }
        } else {
            for (int x = 0; x < bw; ++x) {
                float w_cell = winding + ar[x];
                winding += cr[x];
                float m = std::fmod(std::abs(w_cell), 2.0f);
                if (m > 1.0f) m = 2.0f - m;
                dst[x] = m;
            }
        }
    };
    if (bh >= 128 && static_cast<int64_t>(bw) * bh >= 65536) {
        ThreadPool::global().parallel_for(static_cast<size_t>(bh), prefix_row);
    } else {
        for (int y = 0; y < bh; ++y) prefix_row(static_cast<size_t>(y));
    }

    // Selective exact continuous-X winding replay ONLY on rows where >=2 edges collided in a cell!
    // Parallelized for large bboxes (e.g. 4K zoom!) with zero cost on clean rows.
    if (any_conflict && !tl_edges.empty()) {
        constexpr int SS_Y = 4;
        constexpr float inv_ss = 1.0f / static_cast<float>(SS_Y);
        const bool is_nz = (rule == FillRule::NonZero);
        const double d_bx0 = static_cast<double>(bx0);
        const double d_bx1 = static_cast<double>(bx1);

        // Bin edges to conflicted rows only via zero-alloc flat CSR!
        thread_local std::vector<int> tl_crows;
        thread_local std::vector<uint32_t> tl_rcnt;
        thread_local std::vector<uint32_t> tl_roff;
        thread_local std::vector<uint32_t> tl_rcur;
        thread_local std::vector<uint32_t> tl_redges;
        tl_crows.clear();
        for (int y = 0; y < bh; ++y) if (row_conflict_ptr[y]) tl_crows.push_back(y);

        tl_rcnt.assign(static_cast<size_t>(bh), 0);
        for (uint32_t ei = 0; ei < static_cast<uint32_t>(tl_edges.size()); ++ei) {
            const auto& e = tl_edges[ei];
            int r0 = std::clamp(static_cast<int>(std::floor(e.y0 - clip_y0)), 0, bh - 1);
            int r1 = std::clamp(static_cast<int>(std::floor(e.y1 - clip_y0)), 0, bh - 1);
            for (int r = r0; r <= r1; ++r) {
                if (row_conflict_ptr[r]) ++tl_rcnt[static_cast<size_t>(r)];
            }
        }
        tl_roff.resize(static_cast<size_t>(bh + 1));
        uint32_t tot_re = 0;
        for (int y = 0; y < bh; ++y) { tl_roff[static_cast<size_t>(y)] = tot_re; tot_re += tl_rcnt[static_cast<size_t>(y)]; }
        tl_roff[static_cast<size_t>(bh)] = tot_re;
        tl_redges.resize(tot_re);
        tl_rcur.assign(tl_roff.begin(), tl_roff.end());
        for (uint32_t ei = 0; ei < static_cast<uint32_t>(tl_edges.size()); ++ei) {
            const auto& e = tl_edges[ei];
            int r0 = std::clamp(static_cast<int>(std::floor(e.y0 - clip_y0)), 0, bh - 1);
            int r1 = std::clamp(static_cast<int>(std::floor(e.y1 - clip_y0)), 0, bh - 1);
            for (int r = r0; r <= r1; ++r) {
                if (row_conflict_ptr[r]) tl_redges[tl_rcur[static_cast<size_t>(r)]++] = ei;
            }
        }

        const ReplayEdge* edges_ptr = tl_edges.data();
        const int* crows_ptr = tl_crows.data();
        const uint32_t* roff_ptr = tl_roff.data();
        const uint32_t* redges_ptr = tl_redges.data();
        const size_t ncrows = tl_crows.size();
        auto replay_one_row = [&](size_t cidx) {
            int y = crows_ptr[cidx];
            float* dst = out.cov.data() + static_cast<size_t>(y) * static_cast<size_t>(bw);
            std::memset(dst, 0, static_cast<size_t>(bw) * sizeof(float));
            uint32_t rs = roff_ptr[static_cast<size_t>(y)];
            uint32_t re = roff_ptr[static_cast<size_t>(y + 1)];
            if (rs == re) return;

            struct SubHit { uint32_t px; float fx; int32_t dir; };
            struct PixHit { float fx; int32_t dir; };
            thread_local std::vector<SubHit> hits;
            thread_local std::vector<uint32_t> cnt;
            thread_local std::vector<uint32_t> off;
            thread_local std::vector<PixHit> buckets;
            if (cnt.size() < static_cast<size_t>(bw)) cnt.resize(static_cast<size_t>(bw));
            if (off.size() < static_cast<size_t>(bw + 1)) off.resize(static_cast<size_t>(bw + 1));

            for (int sy = 0; sy < SS_Y; ++sy) {
                double yy = static_cast<double>(by0 + y) + (static_cast<double>(sy) + 0.5) * (1.0 / static_cast<double>(SS_Y));
                hits.clear();
                int32_t w = 0;
                for (uint32_t p = rs; p < re; ++p) {
                    const auto& e = edges_ptr[redges_ptr[p]];
                    if (yy < e.y0 || yy >= e.y1) continue;
                    double x_cur = e.x0 + (yy - e.y0) * e.dx_dy;
                    if (x_cur <= d_bx0) {
                        w += e.dir;
                    } else if (x_cur < d_bx1) {
                        double rx = x_cur - d_bx0;
                        int px = static_cast<int>(rx);
                        if (px >= bw) px = bw - 1;
                        hits.push_back({static_cast<uint32_t>(px), static_cast<float>(rx - static_cast<double>(px)), e.dir});
                    }
                }
                if (hits.empty()) {
                    if (is_nz ? (w != 0) : ((w & 1) != 0)) {
                        for (int x = 0; x < bw; ++x) dst[x] += inv_ss;
                    }
                    continue;
                }
                std::memset(cnt.data(), 0, static_cast<size_t>(bw) * sizeof(uint32_t));
                for (const auto& h : hits) cnt[h.px]++;
                uint32_t sum = 0;
                for (int x = 0; x < bw; ++x) { off[x] = sum; sum += cnt[x]; }
                off[bw] = sum;
                buckets.resize(sum);
                for (const auto& h : hits) buckets[off[h.px]++] = {h.fx, h.dir};
                for (int x = 0; x < bw; ++x) {
                    uint32_t c = cnt[x];
                    if (c == 0) {
                        if (is_nz ? (w != 0) : ((w & 1) != 0)) dst[x] += inv_ss;
                        continue;
                    }
                    PixHit* b = buckets.data() + (off[x] - c);
                    if (c == 1) {
                        float fx = b[0].fx;
                        float cov = 0.0f;
                        if (is_nz ? (w != 0) : ((w & 1) != 0)) cov += fx;
                        w += b[0].dir;
                        if (is_nz ? (w != 0) : ((w & 1) != 0)) cov += (1.0f - fx);
                        dst[x] += cov * inv_ss;
                        continue;
                    }
                    if (c <= 24) {
                        for (uint32_t i = 1; i < c; ++i) {
                            PixHit key = b[i];
                            int32_t j = static_cast<int32_t>(i) - 1;
                            while (j >= 0 && b[j].fx > key.fx) { b[j + 1] = b[j]; --j; }
                            b[j + 1] = key;
                        }
                    } else {
                        std::sort(b, b + c, [](const PixHit& a, const PixHit& b2) { return a.fx < b2.fx; });
                    }
                    float prev_x = 0.0f;
                    float cov = 0.0f;
                    for (uint32_t i = 0; i < c; ++i) {
                        float fx = b[i].fx;
                        if (is_nz ? (w != 0) : ((w & 1) != 0)) cov += (fx - prev_x);
                        w += b[i].dir;
                        prev_x = fx;
                    }
                    if (is_nz ? (w != 0) : ((w & 1) != 0)) cov += (1.0f - prev_x);
                    dst[x] += cov * inv_ss;
                }
            }
        };
        if (ncrows >= 64 && static_cast<int64_t>(bw) * static_cast<int64_t>(ncrows) >= 32768) {
            ThreadPool::global().parallel_for(ncrows, replay_one_row);
        } else {
            for (size_t c = 0; c < ncrows; ++c) replay_one_row(c);
        }
    }
}

bool expand_stroke(const Path& path, const Mat& ctm, const StrokeStyle& style,
                   const Rect& clip_bounds, Path& out_dev_path, float& out_alpha_scale) {
    out_dev_path.clear();
    out_alpha_scale = 1.0f;
    if (path.empty()) return false;

    double ctm_scale = ctm.max_scale();
    if (!(ctm_scale > 0.0) || !std::isfinite(ctm_scale)) return false;

    // Expand in user space if non-uniform scaling is present, then transform to device space!
    // Check if stroke width is 0 (PDF spec: 0 = thinnest possible device line, 1 device pixel)
    double user_lw = style.width;
    bool is_hairline_zero = (user_lw <= 0.0);
    double half_w = is_hairline_zero ? (0.5 / ctm_scale) : (0.5 * user_lw);
    double flat_tol_user = 0.15 / ctm_scale;
    double flat_tol2 = flat_tol_user * flat_tol_user;

    // 1. Flatten all subpaths in user space
    struct Subpath {
        std::vector<Vec2> pts;
        bool closed = false;
    };
    std::vector<Subpath> subs;
    size_t pi = 0;
    for (Path::Verb v : path.verbs) {
        switch (v) {
        case Path::Verb::MoveTo:
            subs.push_back({});
            subs.back().pts.push_back(path.pts[pi++]);
            break;
        case Path::Verb::LineTo:
            if (!subs.empty()) subs.back().pts.push_back(path.pts[pi++]);
            else ++pi;
            break;
        case Path::Verb::QuadTo: {
            Vec2 c = path.pts[pi++];
            Vec2 p = path.pts[pi++];
            if (!subs.empty() && !subs.back().pts.empty()) {
                flatten_quad(subs.back().pts.back(), c, p, flat_tol2, subs.back().pts);
            }
            break;
        }
        case Path::Verb::CubicTo: {
            Vec2 c1 = path.pts[pi++];
            Vec2 c2 = path.pts[pi++];
            Vec2 p = path.pts[pi++];
            if (!subs.empty() && !subs.back().pts.empty()) {
                flatten_cubic(subs.back().pts.back(), c1, c2, p, flat_tol2, subs.back().pts);
            }
            break;
        }
        case Path::Verb::Close:
            if (!subs.empty()) subs.back().closed = true;
            break;
        }
    }
    if (subs.empty()) return false;

    // 2. Apply dashing (with exact analytical micro-dash density for sub-pixel periods!)
    std::vector<Subpath> dashed;
    if (!style.dash_array.empty()) {
        std::vector<double> darr = style.dash_array;
        if (darr.size() & 1) {
            size_t n = darr.size();
            darr.reserve(n * 2);
            for (size_t i = 0; i < n; ++i) darr.push_back(darr[i]);
        }
        double period = 0.0;
        double on_len = 0.0;
        double max_gap = 0.0;
        for (size_t i = 0; i < darr.size(); ++i) {
            double d = std::max(0.0, darr[i]);
            period += d;
            if ((i & 1) == 0) on_len += d;
            else if (d > max_gap) max_gap = d;
        }
        if (period <= 0.0) {
            dashed = std::move(subs);
        } else if (period * ctm_scale < 0.25) {
            // Micro-dash regime: if round/square caps bridge every gap (gap <= line_width), coverage is 100%!
            if (style.cap != LineCap::Butt && max_gap <= 2.0 * half_w) {
                out_alpha_scale = 1.0f;
            } else {
                out_alpha_scale = static_cast<float>(on_len / period);
                if (out_alpha_scale <= 0.0f) return false;
            }
            dashed = std::move(subs);
        } else {
            double phase = std::fmod(style.dash_phase, period);
            if (phase < 0.0) phase += period;

            for (const auto& sp : subs) {
                if (sp.pts.empty()) continue;
                std::vector<Vec2> pts = sp.pts;
                if (sp.closed && pts.size() >= 2 &&
                    (pts.front().x != pts.back().x || pts.front().y != pts.back().y)) {
                    pts.push_back(pts.front());
                }
                if (pts.size() < 2) {
                    dashed.push_back(sp);
                    continue;
                }
                // Find initial dash state (do NOT skip zero-length dash when phase == 0!)
                size_t di = 0;
                double rem = phase;
                while (di < darr.size() && ((rem > darr[di]) || (rem == darr[di] && darr[di] > 0.0))) {
                    rem -= darr[di];
                    di = (di + 1) % darr.size();
                }
                double seg_left = darr[di] - rem;
                bool drawing = ((di & 1) == 0);

                Subpath cur_sp;
                if (drawing) cur_sp.pts.push_back(pts[0]);

                for (size_t i = 0; i + 1 < pts.size(); ++i) {
                    Vec2 a = pts[i], b = pts[i + 1];
                    double seg_len = (b - a).len();
                    if (seg_len <= 1e-12) continue;
                    double t = 0.0;
                    int guard = 0;
                    while (t < seg_len && guard++ < 200000) {
                        double step = std::min(seg_left, seg_len - t);
                        t += step;
                        seg_left -= step;
                        Vec2 pos = a + (b - a) * (t / seg_len);
                        if (drawing) cur_sp.pts.push_back(pos);
                        if (seg_left <= 1e-12) {
                            if (drawing && !cur_sp.pts.empty()) {
                                dashed.push_back(std::move(cur_sp));
                                cur_sp = Subpath{};
                            }
                            di = (di + 1) % darr.size();
                            seg_left = darr[di];
                            drawing = ((di & 1) == 0);
                            if (drawing) cur_sp.pts.push_back(pos);
                        }
                    }
                }
                if (drawing && !cur_sp.pts.empty()) {
                    dashed.push_back(std::move(cur_sp));
                }
            }
        }
    } else {
        dashed = std::move(subs);
    }

    // 3. Expand each stroked subpath into closed polygon contours in user space, then map by CTM
    Path user_out;
    Rect expanded_clip = clip_bounds;
    (void)expanded_clip;

    auto add_cap = [&](Vec2 pt, Vec2 dir, bool is_start) {
        Vec2 n{-dir.y * half_w, dir.x * half_w};
        Vec2 d{dir.x * half_w, dir.y * half_w};
        if (style.cap == LineCap::Butt) {
            if (!is_start) {
                user_out.line_to(pt.x - n.x, pt.y - n.y);
            }
        } else if (style.cap == LineCap::Square) {
            if (is_start) {
                user_out.line_to(pt.x - n.x - d.x, pt.y - n.y - d.y);
                user_out.line_to(pt.x + n.x - d.x, pt.y + n.y - d.y);
            } else {
                user_out.line_to(pt.x + n.x + d.x, pt.y + n.y + d.y);
                user_out.line_to(pt.x - n.x + d.x, pt.y - n.y + d.y);
            }
        } else if (style.cap == LineCap::Round) {
            double base_a = std::atan2(n.y, n.x);
            if (is_start) {
                add_arc(user_out, pt, half_w, base_a + PI, base_a, false);
            } else {
                add_arc(user_out, pt, half_w, base_a, base_a - PI, false);
            }
        }
    };

    auto add_join = [&](Vec2 pt, Vec2 d_in, Vec2 d_out, bool left_side) {
        // Normal on the side being built: left = (-dy, dx), right = (dy, -dx)
        Vec2 n1 = left_side ? Vec2{-d_in.y, d_in.x} : Vec2{d_in.y, -d_in.x};
        Vec2 n2 = left_side ? Vec2{-d_out.y, d_out.x} : Vec2{d_out.y, -d_out.x};
        double cross = d_in.cross(d_out);
        bool outer = left_side ? (cross < -1e-9) : (cross > 1e-9);

        Vec2 p2 = pt + n2 * half_w;
        if (style.join == LineJoin::Round && d_in.dot(d_out) < -0.999999) {
            // 180-degree hairpin reversal with round join
            double a1 = std::atan2(n1.y, n1.x);
            add_arc(user_out, pt, half_w, a1, a1 - PI, !left_side);
            return;
        }
        if (!outer) {
            // Inner corner: bevel to next offset point (or miter intersection)
            user_out.line_to(p2.x, p2.y);
            return;
        }

        if (style.join == LineJoin::Bevel) {
            user_out.line_to(p2.x, p2.y);
        } else if (style.join == LineJoin::Miter) {
            double dot = std::clamp(n1.dot(n2), -1.0, 1.0);
            double sin_half = std::sqrt(std::max(0.0, 0.5 * (1.0 + dot)));
            // Miter ratio = 1 / sin(theta/2) where theta is interior angle => 1 / cos(turn/2) = 1 / sin_half
            if (sin_half > 1e-9 && (1.0 / sin_half) <= style.miter_limit) {
                Vec2 bis = (n1 + n2);
                double bl = bis.len();
                if (bl > 1e-12) {
                    Vec2 miter_pt = pt + bis * (half_w / (bl * sin_half));
                    user_out.line_to(miter_pt.x, miter_pt.y);
                }
            }
            user_out.line_to(p2.x, p2.y);
        } else if (style.join == LineJoin::Round) {
            double a1 = std::atan2(n1.y, n1.x);
            double a2 = std::atan2(n2.y, n2.x);
            add_arc(user_out, pt, half_w, a1, a2, !left_side);
        }
    };

    for (const auto& sp : dashed) {
        // Deduplicate consecutive identical points
        std::vector<Vec2> pts;
        pts.reserve(sp.pts.size());
        for (const Vec2& p : sp.pts) {
            if (pts.empty() || (p - pts.back()).len2() > 1e-18) pts.push_back(p);
        }
        if (sp.closed && pts.size() >= 2 && (pts.front() - pts.back()).len2() <= 1e-18) {
            pts.pop_back();
        }
        if (pts.empty()) continue;

        // Zero-length subpath! (ISO 32000 §8.4.3.3 + punto_remate + puntos_nulos + helipuerto!)
        if (pts.size() == 1) {
            if (style.cap == LineCap::Round) {
                add_circle_disk(user_out, pts[0], half_w);
            }
            continue;
        }

        size_t n = pts.size();
        if (sp.closed && n >= 2) {
            // Closed loop: emit outer loop and inner loop
            std::vector<Vec2> dirs(n);
            for (size_t i = 0; i < n; ++i) {
                Vec2 d = pts[(i + 1) % n] - pts[i];
                double l = d.len();
                dirs[i] = l > 1e-12 ? (d * (1.0 / l)) : Vec2{1, 0};
            }
            // Left side (outer contour)
            Vec2 start_l = pts[0] + Vec2{-dirs[0].y, dirs[0].x} * half_w;
            user_out.move_to(start_l.x, start_l.y);
            for (size_t i = 0; i < n; ++i) {
                size_t ni = (i + 1) % n;
                Vec2 d = dirs[i];
                Vec2 p_end = pts[ni] + Vec2{-d.y, d.x} * half_w;
                user_out.line_to(p_end.x, p_end.y);
                add_join(pts[ni], d, dirs[ni], true);
            }
            user_out.close();

            // Right side (inner hole) — only for polygons with n >= 3 (2-point closed path has zero interior!)
            if (n >= 3) {
                Vec2 start_r = pts[0] + Vec2{dirs[n - 1].y, -dirs[n - 1].x} * half_w;
                user_out.move_to(start_r.x, start_r.y);
                for (size_t k = 0; k < n; ++k) {
                    size_t i = (n - 1 - k);
                    size_t prev_i = (i + n - 1) % n;
                    Vec2 d = dirs[i] * -1.0; // reversed direction
                    Vec2 p_end = pts[i] + Vec2{-d.y, d.x} * half_w;
                    user_out.line_to(p_end.x, p_end.y);
                    add_join(pts[i], d, dirs[prev_i] * -1.0, true);
                }
                user_out.close();
            }
        } else {
            // Open polyline
            std::vector<Vec2> dirs(n - 1);
            for (size_t i = 0; i + 1 < n; ++i) {
                Vec2 d = pts[i + 1] - pts[i];
                double l = d.len();
                dirs[i] = l > 1e-12 ? (d * (1.0 / l)) : Vec2{1, 0};
            }
            // Forward left side
            Vec2 p0 = pts[0] + Vec2{-dirs[0].y, dirs[0].x} * half_w;
            user_out.move_to(p0.x, p0.y);
            for (size_t i = 0; i + 1 < n; ++i) {
                Vec2 d = dirs[i];
                Vec2 pe = pts[i + 1] + Vec2{-d.y, d.x} * half_w;
                user_out.line_to(pe.x, pe.y);
                if (i + 2 < n) add_join(pts[i + 1], d, dirs[i + 1], true);
            }
            // End cap
            add_cap(pts[n - 1], dirs[n - 2], false);
            // Backward right side
            for (size_t k = 0; k + 1 < n; ++k) {
                size_t i = n - 2 - k;
                Vec2 d = dirs[i] * -1.0;
                Vec2 pe = pts[i] + Vec2{-d.y, d.x} * half_w;
                user_out.line_to(pe.x, pe.y);
                if (i > 0) add_join(pts[i], d, dirs[i - 1] * -1.0, true);
            }
            // Start cap
            add_cap(pts[0], dirs[0], true);
            user_out.close();
        }
    }

    if (user_out.empty()) return false;
    out_dev_path.append(user_out, ctm);
    return true;
}

} // namespace orwink::raster
