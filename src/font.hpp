#pragma once

#include "base.hpp"
#include "cmap_tables.hpp"
#include "pdf.hpp"
#include "raster.hpp"
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace orwink::font {

struct GlyphOutline {
    raster::Path path; // in 1000-unit glyph space (or font units scaled to 1/1000 em)
    double advance_x = 500.0; // in 1/1000 em
    double advance_y = 0.0;
    double orig_x = 0.0;
    double orig_y = 0.0;
    bool valid = false;
};

struct Font {
    enum class Kind : uint8_t {
        Standard14,
        TrueType,
        CFF,
        Type1,
        Type3,
        Type0
    };

    uint64_t uid = 0;
    Font() noexcept {
        static std::atomic<uint64_t> next_uid{1};
        uid = next_uid.fetch_add(1, std::memory_order_relaxed);
    }

    Kind kind = Kind::Standard14;
    std::string base_font;
    bool vertical = false; // WMode == 1 (Identity-V, etc.)
    bool is_symbolic = false;
    bool has_pdf_encoding = false;

    // Type 3 specific
    Mat font_matrix{0.001, 0, 0, 0.001, 0, 0};
    pdf::PdfObj char_procs;
    pdf::PdfObj resources;

    // Encoding: code (0..255) -> glyph name
    std::string code_to_name[256];
    // Widths in 1/1000 em
    double default_width = 500.0;
    int first_char = 0;
    std::vector<double> widths;
    std::unordered_map<uint32_t, double> cid_widths;
    // Vertical metrics for WMode == 1: cid -> {w1y, vx, vy}
    double default_w1y = -1000.0;
    double default_vy = 880.0;
    struct VertMetric { double w1y; double vx; double vy; };
    std::unordered_map<uint32_t, VertMetric> cid_vmetrics;

    // CMap / ToUnicode / CIDToGIDMap
    bool identity_cmap = false;
    bool utf16_cmap = false;
    bool two_byte_codes = false;
    std::shared_ptr<const CMapTable> cmap;
    std::string cid_ordering; // e.g. "Adobe-Japan1", "Adobe-GB1", "Adobe-CNS1", "Adobe-Korea1"
    std::unordered_map<uint32_t, uint32_t> cmap_to_cid;
    std::unordered_map<uint32_t, uint32_t> tounicode;
    bool cid_to_gid_identity = true;
    std::vector<uint16_t> cid_to_gid;

    // Embedded TrueType binary
    std::vector<uint8_t> tt_data;
    int tt_units_per_em = 1000;
    uint32_t tt_glyf_off = 0, tt_glyf_len = 0;
    uint32_t tt_loca_off = 0, tt_loca_len = 0;
    uint32_t tt_hmtx_off = 0, tt_hmtx_len = 0;
    uint32_t tt_cmap_off = 0, tt_cmap_len = 0;
    uint32_t tt_post_off = 0, tt_post_len = 0;
    int tt_loca_fmt = 0;
    int tt_num_glyphs = 0;
    int tt_num_hmetrics = 0;
    std::unordered_map<uint32_t, uint16_t> tt_unicode_to_gid;
    std::unordered_map<uint16_t, uint16_t> tt_sym_to_gid; // platform 3/0
    std::unordered_map<uint16_t, uint16_t> tt_mac_to_gid; // platform 1/0
    std::unordered_map<std::string, uint16_t> tt_name_to_gid;

    // Embedded CFF binary
    std::vector<uint8_t> cff_data;
    struct CffInfo {
        bool parsed = false;
        bool is_cid = false;
        Mat font_matrix{0.001, 0, 0, 0.001, 0, 0};
        std::vector<std::pair<size_t, size_t>> charstrings;
        std::vector<std::pair<size_t, size_t>> gsubrs;
        std::vector<std::pair<size_t, size_t>> lsubrs;
        double default_width_x = 0.0;
        double nominal_width_x = 0.0;
        std::unordered_map<std::string, uint16_t> name_to_gid;
        std::unordered_map<uint16_t, uint16_t> cid_to_gid;
        std::string encoding[256];
        bool has_builtin_encoding = false;
        // Per-FD subrs & FontMatrix for CID-keyed CFF
        struct FdSub {
            Mat font_matrix{1.0, 0.0, 0.0, 1.0, 0.0, 0.0};
            std::vector<std::pair<size_t, size_t>> lsubrs;
            double default_width_x = 0.0;
            double nominal_width_x = 0.0;
        };
        std::vector<FdSub> fds;
        std::vector<uint8_t> fd_select;
    } cff;

    // Embedded Type 1 binary
    struct Type1Info {
        bool parsed = false;
        Mat font_matrix{0.001, 0, 0, 0.001, 0, 0};
        int len_iv = 4;
        std::vector<std::vector<uint8_t>> subrs;
        std::unordered_map<std::string, std::vector<uint8_t>> charstrings;
        std::string encoding[256];
    } t1;

    // Decode a PDF text string into sequence of (code, cid, byte_len) tuples
    struct DecodedChar {
        uint32_t code = 0;
        uint32_t cid = 0;
        uint8_t byte_len = 1;
    };
    std::vector<DecodedChar> decode_string(std::string_view s) const;

    // Lookup glyph outline (in 1000-unit PDF text space, ready to multiply by font_size/1000!)
    GlyphOutline get_glyph(uint32_t code, uint32_t cid) const;

    // Get horizontal or vertical advance in 1/1000 em
    double get_width(uint32_t code, uint32_t cid) const noexcept;
    VertMetric get_vmetric(uint32_t cid) const noexcept;
};

// Parse a PDF /Font dictionary into a Font object
std::shared_ptr<Font> parse_font(pdf::Document& doc, const pdf::PdfObj& font_obj);

// Built-in vector outline for Standard 14 fallback (zero external font files!)
GlyphOutline builtin_glyph_for_unicode(uint32_t cp, bool monospace, bool bold);
uint32_t glyph_name_to_unicode(std::string_view name) noexcept;

} // namespace orwink::font
