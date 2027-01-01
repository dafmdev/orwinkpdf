#include "sysfont.hpp"
#include <algorithm>
#include <array>
#include <unordered_map>

namespace orwink::font {

namespace {

// Compact (code, name) overrides over ASCII 0x20..0x7E
struct CodeName { uint8_t code; const char* name; };

void fill_ascii_names(std::string enc[256]) {
    for (int i = 0; i < 256; ++i) enc[i].clear();
    static constexpr const char* ASCII_NAMES[95] = {
        "space", "exclam", "quotedbl", "numbersign", "dollar", "percent", "ampersand", "quotesingle",
        "parenleft", "parenright", "asterisk", "plus", "comma", "hyphen", "period", "slash",
        "zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine",
        "colon", "semicolon", "less", "equal", "greater", "question", "at",
        "A","B","C","D","E","F","G","H","I","J","K","L","M","N","O","P","Q","R","S","T","U","V","W","X","Y","Z",
        "bracketleft", "backslash", "bracketright", "asciicircum", "underscore", "grave",
        "a","b","c","d","e","f","g","h","i","j","k","l","m","n","o","p","q","r","s","t","u","v","w","x","y","z",
        "braceleft", "bar", "braceright", "asciitilde"
    };
    for (int i = 0; i < 95; ++i) enc[32 + i] = ASCII_NAMES[i];
}

static constexpr CodeName STD_OVERRIDES[] = {
    {0x27, "quoteright"}, {0x60, "quoteleft"},
    {0xA1, "exclamdown"}, {0xA2, "cent"}, {0xA3, "sterling"}, {0xA4, "fraction"},
    {0xA5, "yen"}, {0xA6, "florin"}, {0xA7, "section"}, {0xA8, "currency"},
    {0xA9, "quotesingle"}, {0xAA, "quotedblleft"}, {0xAB, "guillemotleft"}, {0xAC, "guilsinglleft"},
    {0xAD, "guilsinglright"}, {0xAE, "fi"}, {0xAF, "fl"}, {0xB1, "endash"},
    {0xB2, "dagger"}, {0xB3, "daggerdbl"}, {0xB4, "periodcentered"}, {0xB6, "paragraph"},
    {0xB7, "bullet"}, {0xB8, "quotesinglbase"}, {0xB9, "quotedblbase"}, {0xBA, "quotedblright"},
    {0xBB, "guillemotright"}, {0xBC, "ellipsis"}, {0xBD, "perthousand"}, {0xBF, "questiondown"},
    {0xC1, "grave"}, {0xC2, "acute"}, {0xC3, "circumflex"}, {0xC4, "tilde"},
    {0xC5, "macron"}, {0xC6, "breve"}, {0xC7, "dotaccent"}, {0xC8, "dieresis"},
    {0xCA, "ring"}, {0xCB, "cedilla"}, {0xCD, "hungarumlaut"}, {0xCE, "ogonek"},
    {0xCF, "caron"}, {0xD0, "emdash"}, {0xE1, "AE"}, {0xE3, "ordfeminine"},
    {0xE8, "Lslash"}, {0xE9, "Oslash"}, {0xEA, "OE"}, {0xEB, "ordmasculine"},
    {0xF1, "ae"}, {0xF5, "dotlessi"}, {0xF8, "lslash"}, {0xF9, "oslash"},
    {0xFA, "oe"}, {0xFB, "germandbls"}
};

static constexpr CodeName MAC_OVERRIDES[] = {
    {0x80, "Adieresis"}, {0x81, "Aring"}, {0x82, "Ccedilla"}, {0x83, "Eacute"},
    {0x84, "Ntilde"}, {0x85, "Odieresis"}, {0x86, "Udieresis"}, {0x87, "aacute"},
    {0x88, "agrave"}, {0x89, "acircumflex"}, {0x8A, "adieresis"}, {0x8B, "atilde"},
    {0x8C, "aring"}, {0x8D, "ccedilla"}, {0x8E, "eacute"}, {0x8F, "egrave"},
    {0x90, "ecircumflex"}, {0x91, "edieresis"}, {0x92, "iacute"}, {0x93, "igrave"},
    {0x94, "icircumflex"}, {0x95, "idieresis"}, {0x96, "ntilde"}, {0x97, "oacute"},
    {0x98, "ograve"}, {0x99, "ocircumflex"}, {0x9A, "odieresis"}, {0x9B, "otilde"},
    {0x9C, "uacute"}, {0x9D, "ugrave"}, {0x9E, "ucircumflex"}, {0x9F, "udieresis"},
    {0xA0, "dagger"}, {0xA1, "degree"}, {0xA2, "cent"}, {0xA3, "sterling"},
    {0xA4, "section"}, {0xA5, "bullet"}, {0xA6, "paragraph"}, {0xA7, "germandbls"},
    {0xA8, "registered"}, {0xA9, "copyright"}, {0xAA, "trademark"}, {0xAB, "acute"},
    {0xAC, "dieresis"}, {0xAD, "notequal"}, {0xAE, "AE"}, {0xAF, "Oslash"},
    {0xB0, "infinity"}, {0xB1, "plusminus"}, {0xB2, "lessequal"}, {0xB3, "greaterequal"},
    {0xB4, "yen"}, {0xB5, "mu"}, {0xB6, "partialdiff"}, {0xB7, "summation"},
    {0xB8, "product"}, {0xB9, "pi"}, {0xBA, "integral"}, {0xBB, "ordfeminine"},
    {0xBC, "ordmasculine"}, {0xBD, "Omega"}, {0xBE, "ae"}, {0xBF, "oslash"},
    {0xC0, "questiondown"}, {0xC1, "exclamdown"}, {0xC2, "logicalnot"}, {0xC3, "radical"},
    {0xC4, "florin"}, {0xC5, "approxequal"}, {0xC6, "Delta"}, {0xC7, "guillemotleft"},
    {0xC8, "guillemotright"}, {0xC9, "ellipsis"}, {0xCA, "space"}, {0xCB, "Agrave"},
    {0xCC, "Atilde"}, {0xCD, "Otilde"}, {0xCE, "OE"}, {0xCF, "oe"},
    {0xD0, "endash"}, {0xD1, "emdash"}, {0xD2, "quotedblleft"}, {0xD3, "quotedblright"},
    {0xD4, "quoteleft"}, {0xD5, "quoteright"}, {0xD6, "divide"}, {0xD7, "lozenge"},
    {0xD8, "ydieresis"}, {0xD9, "Ydieresis"}, {0xDA, "fraction"}, {0xDB, "Euro"},
    {0xDC, "guilsinglleft"}, {0xDD, "guilsinglright"}, {0xDE, "fi"}, {0xDF, "fl"},
    {0xE0, "daggerdbl"}, {0xE1, "periodcentered"}, {0xE2, "quotesinglbase"}, {0xE3, "quotedblbase"},
    {0xE4, "perthousand"}, {0xE5, "Acircumflex"}, {0xE6, "Ecircumflex"}, {0xE7, "Aacute"},
    {0xE8, "Edieresis"}, {0xE9, "Egrave"}, {0xEA, "Iacute"}, {0xEB, "Icircumflex"},
    {0xEC, "Idieresis"}, {0xED, "Igrave"}, {0xEE, "Oacute"}, {0xEF, "Ocircumflex"},
    {0xF1, "Ograve"}, {0xF2, "Uacute"}, {0xF3, "Ucircumflex"}, {0xF4, "Ugrave"},
    {0xF5, "dotlessi"}, {0xF6, "circumflex"}, {0xF7, "tilde"}, {0xF8, "macron"},
    {0xF9, "breve"}, {0xFA, "dotaccent"}, {0xFB, "ring"}, {0xFC, "cedilla"},
    {0xFD, "hungarumlaut"}, {0xFE, "ogonek"}, {0xFF, "caron"}
};

// Symbol encoding code (0x20..0xFE) -> Unicode codepoint
uint32_t symbol_code_to_unicode(uint8_t c) noexcept {
    if (c >= 0x30 && c <= 0x39) return c;
    switch (c) {
    case 0x20: return 0x0020; case 0x21: return 0x0021; case 0x22: return 0x2200; case 0x23: return 0x0023;
    case 0x24: return 0x2203; case 0x25: return 0x0025; case 0x26: return 0x0026; case 0x27: return 0x220B;
    case 0x28: return 0x0028; case 0x29: return 0x0029; case 0x2A: return 0x2217; case 0x2B: return 0x002B;
    case 0x2C: return 0x002C; case 0x2D: return 0x2212; case 0x2E: return 0x002E; case 0x2F: return 0x002F;
    case 0x3A: return 0x003A; case 0x3B: return 0x003B; case 0x3C: return 0x003C; case 0x3D: return 0x003D;
    case 0x3E: return 0x003E; case 0x3F: return 0x003F; case 0x40: return 0x2245;
    case 0x41: return 0x0391; case 0x42: return 0x0392; case 0x43: return 0x03A7; case 0x44: return 0x0394;
    case 0x45: return 0x0395; case 0x46: return 0x03A6; case 0x47: return 0x0393; case 0x48: return 0x0397;
    case 0x49: return 0x0399; case 0x4A: return 0x03D1; case 0x4B: return 0x039A; case 0x4C: return 0x039B;
    case 0x4D: return 0x039C; case 0x4E: return 0x039D; case 0x4F: return 0x039F; case 0x50: return 0x03A0;
    case 0x51: return 0x0398; case 0x52: return 0x03A1; case 0x53: return 0x03A3; case 0x54: return 0x03A4;
    case 0x55: return 0x03A5; case 0x56: return 0x03C2; case 0x57: return 0x03A9; case 0x58: return 0x039E;
    case 0x59: return 0x03A8; case 0x5A: return 0x0396;
    case 0x5B: return 0x005B; case 0x5C: return 0x2234; case 0x5D: return 0x005D; case 0x5E: return 0x22A5;
    case 0x5F: return 0x005F; case 0x60: return 0xF8E5;
    case 0x61: return 0x03B1; case 0x62: return 0x03B2; case 0x63: return 0x03C7; case 0x64: return 0x03B4;
    case 0x65: return 0x03B5; case 0x66: return 0x03C6; case 0x67: return 0x03B3; case 0x68: return 0x03B7;
    case 0x69: return 0x03B9; case 0x6A: return 0x03D5; case 0x6B: return 0x03BA; case 0x6C: return 0x03BB;
    case 0x6D: return 0x03BC; case 0x6E: return 0x03BD; case 0x6F: return 0x03BF; case 0x70: return 0x03C0;
    case 0x71: return 0x03B8; case 0x72: return 0x03C1; case 0x73: return 0x03C3; case 0x74: return 0x03C4;
    case 0x75: return 0x03C5; case 0x76: return 0x03D6; case 0x77: return 0x03C9; case 0x78: return 0x03BE;
    case 0x79: return 0x03C8; case 0x7A: return 0x03B6;
    case 0x7B: return 0x007B; case 0x7C: return 0x007C; case 0x7D: return 0x007D; case 0x7E: return 0x223C;
    case 0xA0: return 0x20AC; case 0xA1: return 0x03D2; case 0xA2: return 0x2032; case 0xA3: return 0x2264;
    case 0xA4: return 0x2044; case 0xA5: return 0x221E; case 0xA6: return 0x0192; case 0xA7: return 0x2663;
    case 0xA8: return 0x2666; case 0xA9: return 0x2665; case 0xAA: return 0x2660; case 0xAB: return 0x2194;
    case 0xAC: return 0x2190; case 0xAD: return 0x2191; case 0xAE: return 0x2192; case 0xAF: return 0x2193;
    case 0xB0: return 0x00B0; case 0xB1: return 0x00B1; case 0xB2: return 0x2033; case 0xB3: return 0x2265;
    case 0xB4: return 0x00D7; case 0xB5: return 0x221D; case 0xB6: return 0x2202; case 0xB7: return 0x2022;
    case 0xB8: return 0x00F7; case 0xB9: return 0x2260; case 0xBA: return 0x2261; case 0xBB: return 0x2248;
    case 0xBC: return 0x2026; case 0xBD: return 0x23D0; case 0xBE: return 0x23AF; case 0xBF: return 0x21B5;
    case 0xC0: return 0x2135; case 0xC1: return 0x2111; case 0xC2: return 0x211C; case 0xC3: return 0x2118;
    case 0xC4: return 0x2297; case 0xC5: return 0x2295; case 0xC6: return 0x2205; case 0xC7: return 0x2229;
    case 0xC8: return 0x222A; case 0xC9: return 0x2283; case 0xCA: return 0x2287; case 0xCB: return 0x2284;
    case 0xCC: return 0x2282; case 0xCD: return 0x2286; case 0xCE: return 0x2208; case 0xCF: return 0x2209;
    case 0xD0: return 0x2220; case 0xD1: return 0x2207; case 0xD2: return 0x00AE; case 0xD3: return 0x00A9;
    case 0xD4: return 0x2122; case 0xD5: return 0x220F; case 0xD6: return 0x221A; case 0xD7: return 0x22C5;
    case 0xD8: return 0x00AC; case 0xD9: return 0x2227; case 0xDA: return 0x2228; case 0xDB: return 0x21D4;
    case 0xDC: return 0x21D0; case 0xDD: return 0x21D1; case 0xDE: return 0x21D2; case 0xDF: return 0x21D3;
    case 0xE0: return 0x25CA; case 0xE1: return 0x2329; case 0xE5: return 0x2211;
    case 0xF1: return 0x232A; case 0xF2: return 0x222B; default: return 0;
    }
}

// ZapfDingbats encoding code (0x20..0xFE) -> Unicode Dingbats U+2700..U+27BF
uint32_t dingbats_code_to_unicode(uint8_t c) noexcept {
    if (c == 0x20) return 0x0020;
    if (c >= 0x21 && c <= 0x7E) return 0x2700u + (c - 0x20u);
    if (c >= 0xA1 && c <= 0xAE) {
        static constexpr uint16_t MAP[14] = {
            0x2761,0x2762,0x2763,0x2764,0x2765,0x2766,0x2767,0x2663,0x2666,0x2665,0x2660,0x2460,0x2461,0x2462
        };
        return MAP[c - 0xA1];
    }
    if (c >= 0xAF && c <= 0xB5) return 0x2463u + (c - 0xAFu);
    if (c >= 0xB6 && c <= 0xD3) return 0x2776u + (c - 0xB6u);
    if (c >= 0xD4 && c <= 0xFE) return 0x2794u + (c - 0xD4u);
    return 0;
}

std::string hex_u_name(uint32_t cp) {
    static constexpr char HEX[] = "0123456789ABCDEF";
    std::string s = "uni0000";
    s[3] = HEX[(cp >> 12) & 0xF];
    s[4] = HEX[(cp >> 8) & 0xF];
    s[5] = HEX[(cp >> 4) & 0xF];
    s[6] = HEX[cp & 0xF];
    return s;
}

uint32_t parse_hex_digits(std::string_view sv) noexcept {
    if (sv.empty() || sv.size() > 6) return 0;
    uint32_t v = 0;
    for (char c : sv) {
        uint32_t d;
        if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
        else if (c >= 'A' && c <= 'F') d = static_cast<uint32_t>(c - 'A' + 10);
        else if (c >= 'a' && c <= 'f') d = static_cast<uint32_t>(c - 'a' + 10);
        else return 0;
        v = (v << 4) | d;
    }
    return (v <= 0x10FFFFu) ? v : 0;
}

} // namespace

void init_standard_encoding(std::string enc[256]) {
    fill_ascii_names(enc);
    for (const auto& ov : STD_OVERRIDES) enc[ov.code] = ov.name;
}

void init_macroman_encoding(std::string enc[256]) {
    fill_ascii_names(enc);
    for (const auto& ov : MAC_OVERRIDES) enc[ov.code] = ov.name;
}

void init_symbol_encoding(std::string enc[256]) {
    for (int i = 0; i < 256; ++i) {
        uint32_t cp = symbol_code_to_unicode(static_cast<uint8_t>(i));
        enc[i] = cp ? hex_u_name(cp) : std::string();
    }
}

void init_zapfdingbats_encoding(std::string enc[256]) {
    for (int i = 0; i < 256; ++i) {
        uint32_t cp = dingbats_code_to_unicode(static_cast<uint8_t>(i));
        enc[i] = cp ? hex_u_name(cp) : std::string();
    }
}

std::string_view standard_encoding_name(uint8_t code) noexcept {
    static const std::array<std::string, 256> tbl = [] {
        std::array<std::string, 256> a;
        init_standard_encoding(a.data());
        return a;
    }();
    return tbl[code];
}

uint32_t agl_name_to_unicode(std::string_view name) noexcept {
    if (name.empty()) return 0;
    // Strip PostScript variant suffix after '.' (e.g. "A.sc", "zero.oldstyle")
    if (size_t dot = name.find('.'); dot != std::string_view::npos && dot > 0) {
        name = name.substr(0, dot);
    }
    if (name.size() == 1) return static_cast<uint8_t>(name[0]);

    // uniXXXX (4+ hex digits, take first scalar) or uXXXX..uXXXXXX
    if (name.size() >= 7 && name.starts_with("uni")) {
        uint32_t v = parse_hex_digits(name.substr(3, 4));
        if (v) return v;
    }
    if (name.size() >= 5 && name.size() <= 7 && name[0] == 'u') {
        uint32_t v = parse_hex_digits(name.substr(1));
        if (v >= 0x20u) return v;
    }
    // Adobe Cyrillic afii10017..afii10110 (Russian & Slavic Cyrillic)
    if (name.size() == 9 && name.starts_with("afii10")) {
        int num = 0;
        bool ok = true;
        for (size_t i = 4; i < 9; ++i) {
            if (name[i] < '0' || name[i] > '9') { ok = false; break; }
            num = num * 10 + (name[i] - '0');
        }
        if (ok) {
            if (num >= 10017 && num <= 10022) return 0x0410u + static_cast<uint32_t>(num - 10017);
            if (num == 10023) return 0x0401u; // Yo
            if (num >= 10024 && num <= 10049) return 0x0416u + static_cast<uint32_t>(num - 10024);
            if (num >= 10065 && num <= 10070) return 0x0430u + static_cast<uint32_t>(num - 10065);
            if (num == 10071) return 0x0451u; // yo
            if (num >= 10072 && num <= 10097) return 0x0436u + static_cast<uint32_t>(num - 10072);
        }
    }
    // ZapfDingbats names "a1".."a206"
    if (name.size() >= 2 && name.size() <= 4 && name[0] == 'a' && name[1] >= '1' && name[1] <= '9') {
        int num = 0;
        bool ok = true;
        for (size_t i = 1; i < name.size(); ++i) {
            if (name[i] < '0' || name[i] > '9') { ok = false; break; }
            num = num * 10 + (name[i] - '0');
        }
        if (ok && num >= 1 && num <= 206) {
            // Map common ZapfDingbats a-numbers to Unicode Dingbats
            if (num == 1) return 0x2701; if (num == 2) return 0x2702; if (num == 19) return 0x2713;
            if (num == 20) return 0x2714; if (num == 21) return 0x2715; if (num == 22) return 0x2716;
            if (num == 23) return 0x2717; if (num == 24) return 0x2718; if (num == 35) return 0x2605;
            if (num == 71) return 0x25CF; if (num == 72) return 0x274D; if (num == 73) return 0x25A0;
            if (num == 74) return 0x274F; if (num == 75) return 0x2750; if (num == 76) return 0x2751;
            if (num == 77) return 0x2752; if (num == 78) return 0x25B2; if (num == 79) return 0x25BC;
            if (num == 80) return 0x25C6; if (num == 81) return 0x2756; if (num == 82) return 0x25D7;
            if (num == 108) return 0x2764; if (num == 109) return 0x2663; if (num == 110) return 0x2666;
            if (num == 111) return 0x2665; if (num == 112) return 0x2660;
        }
    }

    static const std::unordered_map<std::string_view, uint32_t> MAP = {
        {"space", 0x0020}, {"exclam", 0x0021}, {"quotedbl", 0x0022}, {"numbersign", 0x0023},
        {"dollar", 0x0024}, {"percent", 0x0025}, {"ampersand", 0x0026}, {"quotesingle", 0x0027},
        {"parenleft", 0x0028}, {"parenright", 0x0029}, {"asterisk", 0x002A}, {"plus", 0x002B},
        {"comma", 0x002C}, {"hyphen", 0x002D}, {"minus", 0x2212}, {"period", 0x002E}, {"slash", 0x002F},
        {"zero", 0x0030}, {"one", 0x0031}, {"two", 0x0032}, {"three", 0x0033}, {"four", 0x0034},
        {"five", 0x0035}, {"six", 0x0036}, {"seven", 0x0037}, {"eight", 0x0038}, {"nine", 0x0039},
        {"colon", 0x003A}, {"semicolon", 0x003B}, {"less", 0x003C}, {"equal", 0x003D},
        {"greater", 0x003E}, {"question", 0x003F}, {"at", 0x0040},
        {"bracketleft", 0x005B}, {"backslash", 0x005C}, {"bracketright", 0x005D},
        {"asciicircum", 0x005E}, {"underscore", 0x005F}, {"grave", 0x0060},
        {"braceleft", 0x007B}, {"bar", 0x007C}, {"braceright", 0x007D}, {"asciitilde", 0x007E},
        // Latin-1 & Extended
        {"exclamdown", 0x00A1}, {"cent", 0x00A2}, {"sterling", 0x00A3}, {"currency", 0x00A4},
        {"yen", 0x00A5}, {"brokenbar", 0x00A6}, {"section", 0x00A7}, {"dieresis", 0x00A8},
        {"copyright", 0x00A9}, {"ordfeminine", 0x00AA}, {"guillemotleft", 0x00AB}, {"logicalnot", 0x00AC},
        {"registered", 0x00AE}, {"macron", 0x00AF}, {"degree", 0x00B0}, {"plusminus", 0x00B1},
        {"twosuperior", 0x00B2}, {"threesuperior", 0x00B3}, {"acute", 0x00B4}, {"mu", 0x00B5},
        {"paragraph", 0x00B6}, {"periodcentered", 0x00B7}, {"cedilla", 0x00B8}, {"onesuperior", 0x00B9},
        {"ordmasculine", 0x00BA}, {"guillemotright", 0x00BB}, {"onequarter", 0x00BC}, {"onehalf", 0x00BD},
        {"threequarters", 0x00BE}, {"questiondown", 0x00BF},
        {"Agrave", 0x00C0}, {"Aacute", 0x00C1}, {"Acircumflex", 0x00C2}, {"Atilde", 0x00C3},
        {"Adieresis", 0x00C4}, {"Aring", 0x00C5}, {"AE", 0x00C6}, {"Ccedilla", 0x00C7},
        {"Egrave", 0x00C8}, {"Eacute", 0x00C9}, {"Ecircumflex", 0x00CA}, {"Edieresis", 0x00CB},
        {"Igrave", 0x00CC}, {"Iacute", 0x00CD}, {"Icircumflex", 0x00CE}, {"Idieresis", 0x00CF},
        {"Eth", 0x00D0}, {"Ntilde", 0x00D1}, {"Ograve", 0x00D2}, {"Oacute", 0x00D3},
        {"Ocircumflex", 0x00D4}, {"Otilde", 0x00D5}, {"Odieresis", 0x00D6}, {"multiply", 0x00D7},
        {"Oslash", 0x00D8}, {"Ugrave", 0x00D9}, {"Uacute", 0x00DA}, {"Ucircumflex", 0x00DB},
        {"Udieresis", 0x00DC}, {"Yacute", 0x00DD}, {"Thorn", 0x00DE}, {"germandbls", 0x00DF},
        {"agrave", 0x00E0}, {"aacute", 0x00E1}, {"acircumflex", 0x00E2}, {"atilde", 0x00E3},
        {"adieresis", 0x00E4}, {"aring", 0x00E5}, {"ae", 0x00E6}, {"ccedilla", 0x00E7},
        {"egrave", 0x00E8}, {"eacute", 0x00E9}, {"ecircumflex", 0x00EA}, {"edieresis", 0x00EB},
        {"igrave", 0x00EC}, {"iacute", 0x00ED}, {"icircumflex", 0x00EE}, {"idieresis", 0x00EF},
        {"eth", 0x00F0}, {"ntilde", 0x00F1}, {"ograve", 0x00F2}, {"oacute", 0x00F3},
        {"ocircumflex", 0x00F4}, {"otilde", 0x00F5}, {"odieresis", 0x00F6}, {"divide", 0x00F7},
        {"oslash", 0x00F8}, {"ugrave", 0x00F9}, {"uacute", 0x00FA}, {"ucircumflex", 0x00FB},
        {"udieresis", 0x00FC}, {"yacute", 0x00FD}, {"thorn", 0x00FE}, {"ydieresis", 0x00FF},
        {"dotlessi", 0x0131}, {"Lslash", 0x0141}, {"lslash", 0x0142}, {"OE", 0x0152}, {"oe", 0x0153},
        {"Scaron", 0x0160}, {"scaron", 0x0161}, {"Ydieresis", 0x0178}, {"Zcaron", 0x017D}, {"zcaron", 0x017E},
        {"florin", 0x0192}, {"circumflex", 0x02C6}, {"caron", 0x02C7}, {"breve", 0x02D8},
        {"dotaccent", 0x02D9}, {"ring", 0x02DA}, {"ogonek", 0x02DB}, {"tilde", 0x02DC}, {"hungarumlaut", 0x02DD},
        // Punctuation, ligatures, currency, math
        {"endash", 0x2013}, {"emdash", 0x2014}, {"quoteleft", 0x2018}, {"quoteright", 0x2019},
        {"quotesinglbase", 0x201A}, {"quotedblleft", 0x201C}, {"quotedblright", 0x201D}, {"quotedblbase", 0x201E},
        {"dagger", 0x2020}, {"daggerdbl", 0x2021}, {"bullet", 0x2022}, {"ellipsis", 0x2026},
        {"perthousand", 0x2030}, {"guilsinglleft", 0x2039}, {"guilsinglright", 0x203A},
        {"fraction", 0x2044}, {"Euro", 0x20AC}, {"trademark", 0x2122},
        {"ff", 0xFB00}, {"fi", 0xFB01}, {"fl", 0xFB02}, {"ffi", 0xFB03}, {"ffl", 0xFB04},
        // Greek & TeX math
        {"Alpha", 0x0391}, {"Beta", 0x0392}, {"Gamma", 0x0393}, {"Delta", 0x0394}, {"Epsilon", 0x0395},
        {"Zeta", 0x0396}, {"Eta", 0x0397}, {"Theta", 0x0398}, {"Iota", 0x0399}, {"Kappa", 0x039A},
        {"Lambda", 0x039B}, {"Mu", 0x039C}, {"Nu", 0x039D}, {"Xi", 0x039E}, {"Omicron", 0x039F},
        {"Pi", 0x03A0}, {"Rho", 0x03A1}, {"Sigma", 0x03A3}, {"Tau", 0x03A4}, {"Upsilon", 0x03A5},
        {"Phi", 0x03A6}, {"Chi", 0x03A7}, {"Psi", 0x03A8}, {"Omega", 0x03A9},
        {"alpha", 0x03B1}, {"beta", 0x03B2}, {"gamma", 0x03B3}, {"delta", 0x03B4}, {"epsilon", 0x03B5},
        {"zeta", 0x03B6}, {"eta", 0x03B7}, {"theta", 0x03B8}, {"iota", 0x03B9}, {"kappa", 0x03BA},
        {"lambda", 0x03BB}, {"nu", 0x03BD}, {"xi", 0x03BE}, {"omicron", 0x03BF}, {"pi", 0x03C0},
        {"rho", 0x03C1}, {"sigma1", 0x03C2}, {"sigma", 0x03C3}, {"tau", 0x03C4}, {"upsilon", 0x03C5},
        {"phi", 0x03C6}, {"chi", 0x03C7}, {"psi", 0x03C8}, {"omega", 0x03C9},
        {"partialdiff", 0x2202}, {"summation", 0x2211}, {"product", 0x220F}, {"radical", 0x221A},
        {"infinity", 0x221E}, {"integral", 0x222B}, {"approxequal", 0x2248}, {"notequal", 0x2260},
        {"lessequal", 0x2264}, {"greaterequal", 0x2265}, {"lozenge", 0x25CA},
        // Symbol & Math operators
        {"universal", 0x2200}, {"existential", 0x2203}, {"emptyset", 0x2205}, {"element", 0x2208},
        {"notelement", 0x2209}, {"suchthat", 0x220B}, {"proportional", 0x221D}, {"angle", 0x2220},
        {"logicaland", 0x2227}, {"logicalor", 0x2228}, {"intersection", 0x2229}, {"union", 0x222A},
        {"therefore", 0x2234}, {"similar", 0x223C}, {"congruent", 0x2245}, {"equivalence", 0x2261},
        {"propersubset", 0x2282}, {"propersuperset", 0x2283}, {"notsubset", 0x2284},
        {"reflexsubset", 0x2286}, {"reflexsuperset", 0x2287}, {"circledplus", 0x2295},
        {"circledmultiply", 0x2297}, {"perpendicular", 0x22A5}, {"dotmath", 0x22C5},
        {"arrowleft", 0x2190}, {"arrowup", 0x2191}, {"arrowright", 0x2192}, {"arrowdown", 0x2193},
        {"arrowboth", 0x2194}, {"arrowdblleft", 0x21D0}, {"arrowdblup", 0x21D1},
        {"arrowdblright", 0x21D2}, {"arrowdbldown", 0x21D3}, {"arrowdblboth", 0x21D4},
        {"club", 0x2663}, {"diamond", 0x2666}, {"heart", 0x2665}, {"spade", 0x2660},
        {"minute", 0x2032}, {"second", 0x2033}, {"weierstrass", 0x2118}, {"Rfraktur", 0x211C},
        {"Ifraktur", 0x2111}, {"aleph", 0x2135},
        // Central/Eastern European Latin Extended-A
        {"Amacron", 0x0100}, {"amacron", 0x0101}, {"Abreve", 0x0102}, {"abreve", 0x0103},
        {"Aogonek", 0x0104}, {"aogonek", 0x0105}, {"Cacute", 0x0106}, {"cacute", 0x0107},
        {"Ccaron", 0x010C}, {"ccaron", 0x010D}, {"Dcaron", 0x010E}, {"dcaron", 0x010F},
        {"Dcroat", 0x0110}, {"dcroat", 0x0111}, {"Emacron", 0x0112}, {"emacron", 0x0113},
        {"Edotaccent", 0x0116}, {"edotaccent", 0x0117}, {"Eogonek", 0x0118}, {"eogonek", 0x0119},
        {"Ecaron", 0x011A}, {"ecaron", 0x011B}, {"Gbreve", 0x011E}, {"gbreve", 0x011F},
        {"Idotaccent", 0x0130}, {"Nacute", 0x0143}, {"nacute", 0x0144}, {"Ncaron", 0x0147},
        {"ncaron", 0x0148}, {"Ohungarumlaut", 0x0150}, {"ohungarumlaut", 0x0151},
        {"Racute", 0x0154}, {"racute", 0x0155}, {"Rcaron", 0x0158}, {"rcaron", 0x0159},
        {"Sacute", 0x015A}, {"sacute", 0x015B}, {"Scedilla", 0x015E}, {"scedilla", 0x015F},
        {"Tcaron", 0x0164}, {"tcaron", 0x0165}, {"Uring", 0x016E}, {"uring", 0x016F},
        {"Uhungarumlaut", 0x0170}, {"uhungarumlaut", 0x0171}, {"Zacute", 0x0179}, {"zacute", 0x017A},
        {"Zdotaccent", 0x017B}, {"zdotaccent", 0x017C}, {"nbspace", 0x00A0}, {"softhyphen", 0x00AD}
    };
    if (auto it = MAP.find(name); it != MAP.end()) return it->second;
    return 0;
}

bool decompose_diacritic(uint32_t cp, uint32_t& base_cp, uint32_t& accent_cp, bool& below) noexcept {
    below = false;
    switch (cp) {
    case 0x00C0: base_cp = 'A'; accent_cp = '`'; return true;
    case 0x00C1: base_cp = 'A'; accent_cp = 0x00B4; return true;
    case 0x00C2: base_cp = 'A'; accent_cp = 0x02C6; return true;
    case 0x00C3: base_cp = 'A'; accent_cp = 0x02DC; return true;
    case 0x00C4: base_cp = 'A'; accent_cp = 0x00A8; return true;
    case 0x00C5: base_cp = 'A'; accent_cp = 0x02DA; return true;
    case 0x00C7: base_cp = 'C'; accent_cp = 0x00B8; below = true; return true;
    case 0x00C8: base_cp = 'E'; accent_cp = '`'; return true;
    case 0x00C9: base_cp = 'E'; accent_cp = 0x00B4; return true;
    case 0x00CA: base_cp = 'E'; accent_cp = 0x02C6; return true;
    case 0x00CB: base_cp = 'E'; accent_cp = 0x00A8; return true;
    case 0x00CC: base_cp = 'I'; accent_cp = '`'; return true;
    case 0x00CD: base_cp = 'I'; accent_cp = 0x00B4; return true;
    case 0x00CE: base_cp = 'I'; accent_cp = 0x02C6; return true;
    case 0x00CF: base_cp = 'I'; accent_cp = 0x00A8; return true;
    case 0x00D1: base_cp = 'N'; accent_cp = 0x02DC; return true;
    case 0x00D2: base_cp = 'O'; accent_cp = '`'; return true;
    case 0x00D3: base_cp = 'O'; accent_cp = 0x00B4; return true;
    case 0x00D4: base_cp = 'O'; accent_cp = 0x02C6; return true;
    case 0x00D5: base_cp = 'O'; accent_cp = 0x02DC; return true;
    case 0x00D6: base_cp = 'O'; accent_cp = 0x00A8; return true;
    case 0x00D9: base_cp = 'U'; accent_cp = '`'; return true;
    case 0x00DA: base_cp = 'U'; accent_cp = 0x00B4; return true;
    case 0x00DB: base_cp = 'U'; accent_cp = 0x02C6; return true;
    case 0x00DC: base_cp = 'U'; accent_cp = 0x00A8; return true;
    case 0x00DD: base_cp = 'Y'; accent_cp = 0x00B4; return true;
    case 0x00E0: base_cp = 'a'; accent_cp = '`'; return true;
    case 0x00E1: base_cp = 'a'; accent_cp = 0x00B4; return true;
    case 0x00E2: base_cp = 'a'; accent_cp = 0x02C6; return true;
    case 0x00E3: base_cp = 'a'; accent_cp = 0x02DC; return true;
    case 0x00E4: base_cp = 'a'; accent_cp = 0x00A8; return true;
    case 0x00E5: base_cp = 'a'; accent_cp = 0x02DA; return true;
    case 0x00E7: base_cp = 'c'; accent_cp = 0x00B8; below = true; return true;
    case 0x00E8: base_cp = 'e'; accent_cp = '`'; return true;
    case 0x00E9: base_cp = 'e'; accent_cp = 0x00B4; return true;
    case 0x00EA: base_cp = 'e'; accent_cp = 0x02C6; return true;
    case 0x00EB: base_cp = 'e'; accent_cp = 0x00A8; return true;
    case 0x00EC: base_cp = 0x0131; accent_cp = '`'; return true;
    case 0x00ED: base_cp = 0x0131; accent_cp = 0x00B4; return true;
    case 0x00EE: base_cp = 0x0131; accent_cp = 0x02C6; return true;
    case 0x00EF: base_cp = 0x0131; accent_cp = 0x00A8; return true;
    case 0x00F1: base_cp = 'n'; accent_cp = 0x02DC; return true;
    case 0x00F2: base_cp = 'o'; accent_cp = '`'; return true;
    case 0x00F3: base_cp = 'o'; accent_cp = 0x00B4; return true;
    case 0x00F4: base_cp = 'o'; accent_cp = 0x02C6; return true;
    case 0x00F5: base_cp = 'o'; accent_cp = 0x02DC; return true;
    case 0x00F6: base_cp = 'o'; accent_cp = 0x00A8; return true;
    case 0x00F9: base_cp = 'u'; accent_cp = '`'; return true;
    case 0x00FA: base_cp = 'u'; accent_cp = 0x00B4; return true;
    case 0x00FB: base_cp = 'u'; accent_cp = 0x02C6; return true;
    case 0x00FC: base_cp = 'u'; accent_cp = 0x00A8; return true;
    case 0x00FD: base_cp = 'y'; accent_cp = 0x00B4; return true;
    case 0x00FF: base_cp = 'y'; accent_cp = 0x00A8; return true;
    default: return false;
    }
}

bool is_standard14_name(std::string_view bf) noexcept {
    if (bf.size() > 7 && bf[6] == '+') bf = bf.substr(7);
    return bf == "Helvetica" || bf == "Helvetica-Bold" || bf == "Helvetica-Oblique" || bf == "Helvetica-BoldOblique" ||
           bf == "Arial" || bf == "ArialMT" || bf == "Arial-Bold" || bf == "Arial-BoldMT" ||
           bf == "Arial-Italic" || bf == "Arial-ItalicMT" || bf == "Arial-BoldItalic" || bf == "Arial-BoldItalicMT" ||
           bf == "Times-Roman" || bf == "Times-Bold" || bf == "Times-Italic" || bf == "Times-BoldItalic" ||
           bf == "TimesNewRoman" || bf == "TimesNewRomanPSMT" || bf == "TimesNewRomanPS-BoldMT" ||
           bf == "TimesNewRomanPS-ItalicMT" || bf == "TimesNewRomanPS-BoldItalicMT" ||
           bf == "Courier" || bf == "Courier-Bold" || bf == "Courier-Oblique" || bf == "Courier-BoldOblique" ||
           bf == "CourierNew" || bf == "CourierNewPSMT" || bf == "CourierNewPS-BoldMT" ||
           bf == "CourierNewPS-ItalicMT" || bf == "CourierNewPS-BoldItalicMT" ||
           bf == "Symbol" || bf == "ZapfDingbats";
}

double standard14_width(std::string_view base_font, uint32_t code, std::string_view gname) noexcept {
    if (base_font.starts_with("Courier")) return 600.0;
    uint32_t cp = !gname.empty() ? agl_name_to_unicode(gname) : code;
    if (cp == 0) cp = code;

    // Official Adobe Symbol AFM widths (Greek + standard math symbols)
    if (base_font == "Symbol") {
        switch (cp) {
        case 0x0020: return 250.0; case 0x0021: return 333.0; case 0x2200: return 713.0;
        case 0x0023: return 500.0; case 0x2203: return 549.0; case 0x0025: return 833.0;
        case 0x0026: return 778.0; case 0x220B: return 439.0; case 0x0028: return 333.0;
        case 0x0029: return 333.0; case 0x2217: return 500.0; case 0x002B: return 549.0;
        case 0x002C: return 250.0; case 0x2212: return 549.0; case 0x002E: return 250.0;
        case 0x002F: return 278.0; case 0x003A: return 278.0; case 0x003B: return 278.0;
        case 0x003C: return 549.0; case 0x003D: return 549.0; case 0x003E: return 549.0;
        case 0x003F: return 444.0; case 0x2245: return 549.0;
        case 0x0391: return 722.0; case 0x0392: return 667.0; case 0x03A7: return 722.0;
        case 0x0394: return 612.0; case 0x2206: return 612.0; case 0x0395: return 611.0;
        case 0x03A6: return 763.0; case 0x0393: return 603.0; case 0x0397: return 722.0;
        case 0x0399: return 333.0; case 0x03D1: return 631.0; case 0x039A: return 722.0;
        case 0x039B: return 686.0; case 0x039C: return 889.0; case 0x039D: return 722.0;
        case 0x039F: return 722.0; case 0x03A0: return 768.0; case 0x0398: return 741.0;
        case 0x03A1: return 556.0; case 0x03A3: return 592.0; case 0x03A4: return 611.0;
        case 0x03A5: return 690.0; case 0x03C2: return 439.0; case 0x03A9: return 768.0;
        case 0x2126: return 768.0; case 0x039E: return 645.0; case 0x03A8: return 795.0;
        case 0x0396: return 611.0;
        case 0x03B1: return 631.0; case 0x03B2: return 549.0; case 0x03C7: return 549.0;
        case 0x03B4: return 494.0; case 0x03B5: return 439.0; case 0x03C6: return 521.0;
        case 0x03D5: return 521.0; case 0x03B3: return 411.0; case 0x03B7: return 603.0;
        case 0x03B9: return 329.0; case 0x03BA: return 549.0; case 0x03BB: return 549.0;
        case 0x03BC: return 576.0; case 0x00B5: return 576.0; case 0x03BD: return 521.0;
        case 0x03BF: return 549.0; case 0x03C0: return 549.0; case 0x03B8: return 521.0;
        case 0x03C1: return 549.0; case 0x03C3: return 603.0; case 0x03C4: return 439.0;
        case 0x03C5: return 576.0; case 0x03D6: return 713.0; case 0x03C9: return 686.0;
        case 0x03BE: return 493.0; case 0x03C8: return 686.0; case 0x03B6: return 494.0;
        case 0x2264: return 549.0; case 0x221E: return 713.0; case 0x00B1: return 549.0;
        case 0x2265: return 549.0; case 0x00D7: return 549.0; case 0x2202: return 494.0;
        case 0x2260: return 549.0; case 0x2261: return 549.0; case 0x2248: return 549.0;
        case 0x2211: return 713.0; case 0x222B: return 274.0; case 0x221A: return 549.0;
        default: break;
        }
        if (cp >= '0' && cp <= '9') return 500.0;
    }

    // Identify Helvetica/Arial vs Times family variant
    int fam = -1; // 0=Helv, 1=HelvB, 2=Times, 3=TimesB, 4=TimesI, 5=TimesBI
    if (base_font.starts_with("Helvetica-Bold")) fam = 1;
    else if (base_font.starts_with("Helvetica") || base_font.starts_with("Arial")) {
        fam = base_font.contains("Bold") ? 1 : 0;
    } else if (base_font.starts_with("Times")) {
        bool b = base_font.contains("Bold");
        bool it = base_font.contains("Italic") || base_font.contains("Oblique");
        fam = (b && it) ? 5 : (b ? 3 : (it ? 4 : 2));
    }

    if (fam >= 0) {
        // Official Adobe AFM widths for non-ASCII ligatures & special Latin-1 characters
        auto pick6 = [&](double h, double hb, double t, double tb, double ti, double tbi) -> double {
            static constexpr int idx_map[6] = {0, 1, 2, 3, 4, 5};
            (void)idx_map;
            switch (fam) {
            case 0: return h; case 1: return hb; case 2: return t;
            case 3: return tb; case 4: return ti; default: return tbi;
            }
        };
        uint32_t mapped_cp = cp;
        switch (cp) {
        case 0xFB01: return pick6(500, 611, 556, 556, 500, 556); // fi
        case 0xFB02: return pick6(500, 611, 556, 556, 500, 556); // fl
        case 0x00DF: return pick6(611, 611, 500, 556, 500, 500); // germandbls ß
        case 0x00E6: return pick6(889, 889, 667, 722, 667, 722); // ae æ
        case 0x00C6: return pick6(1000, 1000, 889, 1000, 889, 944); // AE Æ
        case 0x0153: return pick6(944, 944, 722, 722, 667, 722); // oe œ
        case 0x0152: return pick6(1000, 1000, 889, 1000, 944, 944); // OE Œ
        case 0x00F8: return pick6(611, 611, 500, 500, 500, 500); // oslash ø
        case 0x00D8: return pick6(778, 778, 722, 778, 722, 722); // Oslash Ø
        case 0x00C0: case 0x00C1: case 0x00C2: case 0x00C3: case 0x00C4: case 0x00C5: mapped_cp = 'A'; break;
        case 0x00C7: mapped_cp = 'C'; break;
        case 0x00C8: case 0x00C9: case 0x00CA: case 0x00CB: mapped_cp = 'E'; break;
        case 0x00CC: case 0x00CD: case 0x00CE: case 0x00CF: mapped_cp = 'I'; break;
        case 0x00D0: mapped_cp = 'D'; break;
        case 0x00D1: mapped_cp = 'N'; break;
        case 0x00D2: case 0x00D3: case 0x00D4: case 0x00D5: case 0x00D6: mapped_cp = 'O'; break;
        case 0x00D9: case 0x00DA: case 0x00DB: case 0x00DC: mapped_cp = 'U'; break;
        case 0x00DD: case 0x0178: mapped_cp = 'Y'; break;
        case 0x0160: mapped_cp = 'S'; break;
        case 0x017D: mapped_cp = 'Z'; break;
        case 0x00E0: case 0x00E1: case 0x00E2: case 0x00E3: case 0x00E4: case 0x00E5: mapped_cp = 'a'; break;
        case 0x00E7: mapped_cp = 'c'; break;
        case 0x00E8: case 0x00E9: case 0x00EA: case 0x00EB: mapped_cp = 'e'; break;
        case 0x00EC: case 0x00ED: case 0x00EE: case 0x00EF: mapped_cp = 'i'; break;
        case 0x00F1: mapped_cp = 'n'; break;
        case 0x00F2: case 0x00F3: case 0x00F4: case 0x00F5: case 0x00F6: mapped_cp = 'o'; break;
        case 0x00F9: case 0x00FA: case 0x00FB: case 0x00FC: mapped_cp = 'u'; break;
        case 0x00FD: case 0x00FF: mapped_cp = 'y'; break;
        case 0x0161: mapped_cp = 's'; break;
        case 0x017E: mapped_cp = 'z'; break;
        case 0x2013: return pick6(556, 556, 500, 500, 500, 500); // endash
        case 0x2014: return pick6(1000, 1000, 1000, 1000, 1000, 1000); // emdash
        case 0x2018: case 0x2019: return pick6(222, 278, 333, 333, 333, 333);
        case 0x201C: case 0x201D: return pick6(333, 500, 444, 500, 556, 556);
        case 0x2022: return pick6(350, 350, 350, 350, 350, 350); // bullet
        case 0x2026: return pick6(1000, 1000, 1000, 1000, 889, 1000); // ellipsis
        case 0x00A0: mapped_cp = ' '; break;
        default: break;
        }

        // Standard metric widths for ASCII 0x20..0x7E
        if (mapped_cp >= 0x20 && mapped_cp <= 0x7E) {
            static constexpr uint16_t HELV[95] = {
                278,278,355,556,556,889,667,191,333,333,389,584,278,333,278,278,
                556,556,556,556,556,556,556,556,556,556,278,278,584,584,584,556,
                1015,667,667,722,722,667,611,778,722,278,500,667,556,833,722,778,
                667,778,722,667,611,722,667,944,667,667,611,278,278,278,469,556,
                333,556,556,500,556,556,278,556,556,222,222,500,222,833,556,556,
                556,556,333,500,278,556,500,722,500,500,500,334,260,334,584
            };
            static constexpr uint16_t HELV_B[95] = {
                278,333,474,556,556,889,722,238,333,333,389,584,278,333,278,278,
                556,556,556,556,556,556,556,556,556,556,333,333,584,584,584,611,
                975,722,722,722,722,667,611,778,722,278,556,722,611,833,722,778,
                667,778,722,667,611,722,667,944,667,667,611,333,278,333,584,556,
                333,556,611,556,611,556,333,611,611,278,278,556,278,889,611,611,
                611,611,389,556,333,611,556,778,556,556,500,389,280,389,584
            };
            static constexpr uint16_t TIMES[95] = {
                250,333,408,500,500,833,778,180,333,333,500,564,250,333,250,278,
                500,500,500,500,500,500,500,500,500,500,278,278,564,564,564,444,
                921,722,667,667,722,611,556,722,722,333,389,722,611,889,722,722,
                556,722,667,556,611,722,722,944,722,722,611,333,278,333,469,500,
                333,444,500,444,500,444,333,500,500,278,278,500,278,778,500,500,
                500,500,333,389,278,500,500,722,500,500,444,480,200,480,541
            };
            static constexpr uint16_t TIMES_B[95] = {
                250,333,555,500,500,1000,833,278,333,333,500,570,250,333,250,278,
                500,500,500,500,500,500,500,500,500,500,333,333,570,570,570,500,
                930,722,667,722,722,667,611,778,778,389,500,778,667,944,722,778,
                611,778,722,556,667,722,722,1000,722,722,667,333,278,333,581,500,
                333,500,556,444,556,444,333,500,556,278,333,556,278,833,556,500,
                556,556,444,389,333,556,500,722,500,500,444,394,220,394,520
            };
            static constexpr uint16_t TIMES_I[95] = {
                250,333,420,500,500,833,778,214,333,333,500,675,250,333,250,278,
                500,500,500,500,500,500,500,500,500,500,333,333,675,675,675,500,
                920,611,611,667,722,611,611,722,722,333,444,667,556,833,667,722,
                611,722,611,500,556,722,611,833,611,556,556,389,278,389,422,500,
                333,500,500,444,500,444,278,500,500,278,278,444,278,722,500,500,
                500,500,389,389,278,500,444,667,444,444,389,400,275,400,541
            };
            static constexpr uint16_t TIMES_BI[95] = {
                250,389,555,500,500,833,778,278,333,333,500,570,250,333,250,278,
                500,500,500,500,500,500,500,500,500,500,333,333,570,570,570,500,
                832,667,667,667,722,667,667,722,778,389,500,667,611,889,722,722,
                611,722,667,556,611,722,667,889,667,611,611,333,278,333,570,500,
                333,500,500,444,500,444,333,500,556,278,278,500,278,778,556,500,
                500,500,389,389,278,556,444,667,500,444,389,348,220,348,570
            };
            size_t i = static_cast<size_t>(mapped_cp - 0x20);
            switch (fam) {
            case 0: return HELV[i];
            case 1: return HELV_B[i];
            case 2: return TIMES[i];
            case 3: return TIMES_B[i];
            case 4: return TIMES_I[i];
            default: return TIMES_BI[i];
            }
        }
    }

    auto sr = lookup_system_glyph(base_font, cp, false);
    if (sr.found) return sr.advance_x;
    return 556.0;
}

} // namespace orwink::font
