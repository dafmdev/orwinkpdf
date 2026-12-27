#pragma once

#include "base.hpp"
#include "color.hpp"
#include "comp.hpp"
#include "pdf.hpp"
#include "psfn.hpp"
#include <memory>
#include <vector>

namespace orwink::shading {

struct Shading {
    int type = 0; // 1..7
    std::shared_ptr<color::ColorSpace> cs;
    bool has_background = false;
    RGBA background{0, 0, 0, 1};
    bool has_bbox = false;
    Rect bbox{0, 0, 0, 0};

    // Common Function(s): either 1 function (1->n_comps) or n_comps functions (1->1)
    std::vector<std::shared_ptr<psfn::Function>> fns;

    // Type 1
    double domain[4] = {0, 1, 0, 1};
    Mat fn_matrix = Mat::identity();

    // Type 2 (Axial) & Type 3 (Radial)
    double coords[6] = {0, 0, 0, 0, 0, 0};
    double t_domain[2] = {0, 1};
    bool extend[2] = {false, false};

    // Type 4, 5, 6, 7 (Meshes)
    int bits_per_coord = 8;
    int bits_per_comp = 8;
    int bits_per_flag = 8;
    int vertices_per_row = 0;
    std::vector<double> decode; // [xmin xmax ymin ymax c0min c0max ...]
    std::vector<uint8_t> stream_data;
};

std::shared_ptr<Shading> parse_shading(pdf::Document& doc, const pdf::PdfObj& sh_obj,
                                       const pdf::PdfObj* resources);

// Render shading onto surface using CTM (shading space -> device pixels), alpha, blend mode, clip & smask
void render_shading(const Shading& sh, const Mat& ctm, float alpha,
                    comp::BlendMode bm, comp::Surface& surf,
                    const comp::ClipState& clip, const comp::SoftMask* smask,
                    const raster::CoverageMask* mask_override = nullptr);

} // namespace orwink::shading
