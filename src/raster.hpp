#pragma once

#include "base.hpp"
#include <cstdint>
#include <vector>

namespace orwink::raster {

enum class FillRule : uint8_t {
    NonZero = 0,
    EvenOdd = 1
};

enum class LineCap : uint8_t {
    Butt = 0,
    Round = 1,
    Square = 2
};

enum class LineJoin : uint8_t {
    Miter = 0,
    Round = 1,
    Bevel = 2
};

struct StrokeStyle {
    double width = 1.0;
    LineCap cap = LineCap::Butt;
    LineJoin join = LineJoin::Miter;
    double miter_limit = 10.0;
    std::vector<double> dash_array;
    double dash_phase = 0.0;
};

struct Path {
    enum class Verb : uint8_t { MoveTo, LineTo, QuadTo, CubicTo, Close };
    std::vector<Verb> verbs;
    std::vector<Vec2> pts;

    void clear() noexcept { verbs.clear(); pts.clear(); }
    bool empty() const noexcept { return verbs.empty(); }

    void move_to(double x, double y) {
        verbs.push_back(Verb::MoveTo);
        pts.push_back({x, y});
    }
    void line_to(double x, double y) {
        verbs.push_back(Verb::LineTo);
        pts.push_back({x, y});
    }
    void quad_to(double cx, double cy, double x, double y) {
        verbs.push_back(Verb::QuadTo);
        pts.push_back({cx, cy});
        pts.push_back({x, y});
    }
    void cubic_to(double c1x, double c1y, double c2x, double c2y, double x, double y) {
        verbs.push_back(Verb::CubicTo);
        pts.push_back({c1x, c1y});
        pts.push_back({c2x, c2y});
        pts.push_back({x, y});
    }
    void close() {
        verbs.push_back(Verb::Close);
    }
    void add_rect(double x, double y, double w, double h) {
        move_to(x, y);
        line_to(x + w, y);
        line_to(x + w, y + h);
        line_to(x, y + h);
        close();
    }
    void append(const Path& other, const Mat& m);
    Rect bounds(const Mat& m) const noexcept;
};

// Analytic coverage mask over a bounding box [x0, x1) x [y0, y1)
struct CoverageMask {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    std::vector<float> cov; // (x1 - x0) * (y1 - y0)

    int width() const noexcept { return x1 > x0 ? x1 - x0 : 0; }
    int height() const noexcept { return y1 > y0 ? y1 - y0 : 0; }
    bool empty() const noexcept { return x0 >= x1 || y0 >= y1 || cov.empty(); }
};

// Rasterize a filled path (transformed by `ctm` into device pixel space) clipped to [0, dev_w) x [0, dev_h)
// using exact analytic area coverage.
void rasterize_fill(const Path& path, const Mat& ctm, FillRule rule,
                    int dev_w, int dev_h, const Rect& clip_bounds,
                    CoverageMask& out);

// Expand a stroked path (in user space or device space) into a fillable path,
// plus optional analytical coverage multiplier (e.g. for micro-dashes < 0.25 px).
// Returns false if stroke produces no geometry.
bool expand_stroke(const Path& path, const Mat& ctm, const StrokeStyle& style,
                   const Rect& clip_bounds, Path& out_dev_path, float& out_alpha_scale);

} // namespace orwink::raster
