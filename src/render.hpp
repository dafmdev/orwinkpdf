#pragma once

#include "base.hpp"
#include "codecs.hpp"
#include "color.hpp"
#include "comp.hpp"
#include "font.hpp"
#include "pdf.hpp"
#include "raster.hpp"
#include "shading.hpp"
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace orwink::render {

struct RenderResult {
    int width = 0;
    int height = 0;
    double w_pt = 0.0;
    double h_pt = 0.0;
    ByteVec rgb; // width * height * 3
    bool ok = false;
    std::string error;
};

// Persistent cross-page cache & scratch buffer context (reused across pages of one Document!)
struct RenderContext;
struct RenderContextDeleter { void operator()(RenderContext* p) const noexcept; };
using RenderContextPtr = std::unique_ptr<RenderContext, RenderContextDeleter>;

RenderContextPtr create_context();
void recycle_result(RenderContext& ctx, RenderResult&& res) noexcept;

// Render a 1-based page of `doc` fitted so max(width, height) == side_px
RenderResult render_page(pdf::Document& doc, int page_num_1based, int side_px, RenderContext* ctx = nullptr);

} // namespace orwink::render
