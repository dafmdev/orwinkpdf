#pragma once

#include "base.hpp"
#include "raster.hpp"
#include <cstdint>
#include <string>
#include <string_view>

namespace orwink::font {

// PDF Standard Encodings (ISO 32000-1 Annex D)
void init_standard_encoding(std::string enc[256]);
void init_macroman_encoding(std::string enc[256]);
void init_symbol_encoding(std::string enc[256]);
void init_zapfdingbats_encoding(std::string enc[256]);
std::string_view standard_encoding_name(uint8_t code) noexcept;

// Expanded Adobe Glyph List + ZapfDingbats + Symbol + TeX + uniXXXX/uXXXXX
uint32_t agl_name_to_unicode(std::string_view name) noexcept;

// Canonical Latin diacritic decomposition (e.g. U+00E9 -> 'e' + U+00B4) for synthetic accents
bool decompose_diacritic(uint32_t cp, uint32_t& base_cp, uint32_t& accent_cp, bool& below) noexcept;

// Standard-14 Adobe AFM metrics (widths in 1/1000 em)
bool is_standard14_name(std::string_view base_font) noexcept;
double standard14_width(std::string_view base_font, uint32_t code, std::string_view gname) noexcept;

// Lazy mmap System Font Engine (macOS & Linux: .ttf, .otf, .ttc + cmap-only Unicode fallback)
struct SysGlyphResult {
    raster::Path path; // in 1000-unit PDF glyph space (y up)
    double advance_x = 500.0;
    bool found = false;
};

SysGlyphResult lookup_system_glyph(std::string_view base_font, uint32_t cp, bool vertical = false);

} // namespace orwink::font
