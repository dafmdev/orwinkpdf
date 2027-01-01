#include "font.hpp"
#include "sysfont.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace orwink::font {

namespace {

inline uint16_t u16be(const uint8_t* p) noexcept { return static_cast<uint16_t>((p[0] << 8) | p[1]); }
inline int16_t s16be(const uint8_t* p) noexcept { return static_cast<int16_t>(u16be(p)); }
inline uint32_t u32be(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}

// ============================================================
// Standard PDF Encodings & Adobe Glyph List essentials
// ============================================================
static const char* const MAC_GLYPH_NAMES[258] = {
    ".notdef",".null","nonmarkingreturn","space","exclam","quotedbl","numbersign","dollar",
    "percent","ampersand","quotesingle","parenleft","parenright","asterisk","plus","comma",
    "hyphen","period","slash","zero","one","two","three","four","five","six","seven","eight",
    "nine","colon","semicolon","less","equal","greater","question","at","A","B","C","D","E","F",
    "G","H","I","J","K","L","M","N","O","P","Q","R","S","T","U","V","W","X","Y","Z",
    "bracketleft","backslash","bracketright","asciicircum","underscore","grave","a","b","c","d",
    "e","f","g","h","i","j","k","l","m","n","o","p","q","r","s","t","u","v","w","x","y","z",
    "braceleft","bar","braceright","asciitilde","Adieresis","Aring","Ccedilla","Eacute","Ntilde",
    "Odieresis","Udieresis","aacute","agrave","acircumflex","adieresis","atilde","aring","ccedilla",
    "eacute","egrave","ecircumflex","edieresis","iacute","igrave","icircumflex","idieresis","ntilde",
    "oacute","ograve","ocircumflex","odieresis","otilde","uacute","ugrave","ucircumflex","udieresis",
    "dagger","degree","cent","sterling","section","bullet","paragraph","germandbls","registered",
    "copyright","trademark","acute","dieresis","notequal","AE","Oslash","infinity","plusminus",
    "lessequal","greaterequal","yen","mu","partialdiff","summation","product","pi","integral",
    "ordfeminine","ordmasculine","Omega","ae","oslash","questiondown","exclamdown","logicalnot",
    "radical","florin","approxequal","Delta","guillemotleft","guillemotright","ellipsis",
    "nonbreakingspace","Agrave","Atilde","Otilde","OE","oe","endash","emdash","quotedblleft",
    "quotedblright","quoteleft","quoteright","divide","lozenge","ydieresis","Ydieresis","fraction",
    "currency","guilsinglleft","guilsinglright","fi","fl","daggerdbl","periodcentered",
    "quotesinglbase","quotedblbase","perthousand","Acircumflex","Ecircumflex","Aacute","Edieresis",
    "Egrave","Iacute","Icircumflex","Idieresis","Igrave","Oacute","Ocircumflex","apple","Ograve",
    "Uacute","Ucircumflex","Ugrave","dotlessi","circumflex","tilde","macron","breve","dotaccent",
    "ring","cedilla","hungarumlaut","ogonek","caron","Lslash","lslash","Scaron","scaron","Zcaron",
    "zcaron","brokenbar","Eth","eth","Yacute","yacute","Thorn","thorn","minus","multiply",
    "onesuperior","twosuperior","threesuperior","onehalf","onequarter","threequarters","franc",
    "Gbreve","gbreve","Idotaccent","Scedilla","scedilla","Cacute","cacute","Ccaron","ccaron","dcroat"
};

static const char* const CFF_STD_STRINGS[391] = {
    ".notdef","space","exclam","quotedbl","numbersign","dollar","percent","ampersand","quoteright",
    "parenleft","parenright","asterisk","plus","comma","hyphen","period","slash","zero","one","two",
    "three","four","five","six","seven","eight","nine","colon","semicolon","less","equal","greater",
    "question","at","A","B","C","D","E","F","G","H","I","J","K","L","M","N","O","P","Q","R","S",
    "T","U","V","W","X","Y","Z","bracketleft","backslash","bracketright","asciicircum","underscore",
    "quoteleft","a","b","c","d","e","f","g","h","i","j","k","l","m","n","o","p","q","r","s","t",
    "u","v","w","x","y","z","braceleft","bar","braceright","asciitilde","exclamdown","cent","sterling",
    "fraction","yen","florin","section","currency","quotesingle","quotedblleft","guillemotleft",
    "guilsinglleft","guilsinglright","fi","fl","endash","dagger","daggerdbl","periodcentered",
    "paragraph","bullet","quotesinglbase","quotedblbase","quotedblright","guillemotright","ellipsis",
    "perthousand","questiondown","grave","acute","circumflex","tilde","macron","breve","dotaccent",
    "dieresis","ring","cedilla","hungarumlaut","ogonek","caron","emdash","AE","ordfeminine","Lslash",
    "Oslash","OE","ordmasculine","ae","dotlessi","lslash","oslash","oe","germandbls","onesuperior",
    "logicalnot","mu","trademark","Eth","onehalf","plusminus","Thorn","onequarter","divide",
    "brokenbar","degree","thorn","threequarters","twosuperior","registered","minus","eth","multiply",
    "threesuperior","copyright","Aacute","Acircumflex","Adieresis","Agrave","Aring","Atilde",
    "Ccedilla","Eacute","Ecircumflex","Edieresis","Egrave","Iacute","Icircumflex","Idieresis",
    "Igrave","Ntilde","Oacute","Ocircumflex","Odieresis","Ograve","Otilde","Scaron","Uacute",
    "Ucircumflex","Udieresis","Ugrave","Yacute","Ydieresis","Zcaron","aacute","acircumflex",
    "adieresis","agrave","aring","atilde","ccedilla","eacute","ecircumflex","edieresis","egrave",
    "iacute","icircumflex","idieresis","igrave","ntilde","oacute","ocircumflex","odieresis","ograve",
    "otilde","scaron","uacute","ucircumflex","udieresis","ugrave","yacute","ydieresis","zcaron",
    "exclamsmall","Hungarumlautsmall","dollaroldstyle","dollarsuperior","ampersandsmall",
    "Acutesmall","parenleftsuperior","parenrightsuperior","twodotenleader","onedotenleader",
    "zerooldstyle","oneoldstyle","twooldstyle","threeoldstyle","fouroldstyle","fiveoldstyle",
    "sixoldstyle","sevenoldstyle","eightoldstyle","nineoldstyle","commasuperior",
    "threequartersemdash","periodsuperior","questionsmall","asuperior","bsuperior","centsuperior",
    "dsuperior","esuperior","isuperior","lsuperior","msuperior","nsuperior","osuperior","rsuperior",
    "ssuperior","tsuperior","ff","ffi","ffl","parenleftinferior","parenrightinferior",
    "Circumflexsmall","hyphensuperior","Gravesmall","Asmall","Bsmall","Csmall","Dsmall","Esmall",
    "Fsmall","Gsmall","Hsmall","Ismall","Jsmall","Ksmall","Lsmall","Msmall","Nsmall","Osmall",
    "Psmall","Qsmall","Rsmall","Ssmall","Tsmall","Usmall","Vsmall","Wsmall","Xsmall","Ysmall",
    "Zsmall","colonmonetary","onefitted","rupiah","Tildesmall","exclamdownsmall","centoldstyle",
    "Lslashsmall","Scaronsmall","Zcaronsmall","Dieresissmall","Brevesmall","Caronsmall",
    "Dotaccentsmall","Macronsmall","figuredash","hypheninferior","Ogoneksmall","Ringsmall",
    "Cedillasmall","questiondownsmall","oneeighth","threeeighths","fiveeighths","seveneighths",
    "onethird","twothirds","zerosuperior","foursuperior","fivesuperior","sixsuperior",
    "sevensuperior","eightsuperior","ninesuperior","zeroinferior","oneinferior","twoinferior",
    "threeinferior","fourinferior","fiveinferior","sixinferior","seveninferior","eightinferior",
    "nineinferior","centinferior","dollarinferior","periodinferior","commainferior","Agravesmall",
    "Aacutesmall","Acircumflexsmall","Atildesmall","Adieresissmall","Aringsmall","AEsmall",
    "Ccedillasmall","Egravesmall","Eacutesmall","Ecircumflexsmall","Edieresissmall","Igravesmall",
    "Iacutesmall","Icircumflexsmall","Idieresissmall","Ethsmall","Ntildesmall","Ogravesmall",
    "Oacutesmall","Ocircumflexsmall","Otildesmall","Odieresissmall","OEsmall","Oslashsmall",
    "Ugravesmall","Uacutesmall","Ucircumflexsmall","Udieresissmall","Yacutesmall","Thornsmall",
    "Ydieresissmall","001.000","001.001","001.002","001.003","Black","Bold","Book","Light",
    "Medium","Regular","Roman","Semibold"
};

void init_winansi_encoding(std::string enc[256]) {
    for (int i = 0; i < 256; ++i) enc[i].clear();
    for (int i = 32; i < 127; ++i) {
        if (i - 32 + 3 < 258) enc[i] = MAC_GLYPH_NAMES[i - 32 + 3];
    }
    enc[0x27] = "quotesingle"; enc[0x60] = "grave";
    enc[0x80] = "Euro"; enc[0x82] = "quotesinglbase"; enc[0x83] = "florin";
    enc[0x84] = "quotedblbase"; enc[0x85] = "ellipsis"; enc[0x86] = "dagger";
    enc[0x87] = "daggerdbl"; enc[0x88] = "circumflex"; enc[0x89] = "perthousand";
    enc[0x8A] = "Scaron"; enc[0x8B] = "guilsinglleft"; enc[0x8C] = "OE";
    enc[0x8E] = "Zcaron"; enc[0x91] = "quoteleft"; enc[0x92] = "quoteright";
    enc[0x93] = "quotedblleft"; enc[0x94] = "quotedblright"; enc[0x95] = "bullet";
    enc[0x96] = "endash"; enc[0x97] = "emdash"; enc[0x98] = "tilde";
    enc[0x99] = "trademark"; enc[0x9A] = "scaron"; enc[0x9B] = "guilsinglright";
    enc[0x9C] = "oe"; enc[0x9E] = "zcaron"; enc[0x9F] = "Ydieresis";
    enc[0xA0] = "space"; enc[0xA1] = "exclamdown"; enc[0xA2] = "cent"; enc[0xA3] = "sterling";
    enc[0xA4] = "currency"; enc[0xA5] = "yen"; enc[0xA6] = "brokenbar"; enc[0xA7] = "section";
    enc[0xA8] = "dieresis"; enc[0xA9] = "copyright"; enc[0xAA] = "ordfeminine";
    enc[0xAB] = "guillemotleft"; enc[0xAC] = "logicalnot"; enc[0xAD] = "hyphen";
    enc[0xAE] = "registered"; enc[0xAF] = "macron"; enc[0xB0] = "degree";
    enc[0xB1] = "plusminus"; enc[0xB2] = "twosuperior"; enc[0xB3] = "threesuperior";
    enc[0xB4] = "acute"; enc[0xB5] = "mu"; enc[0xB6] = "paragraph"; enc[0xB7] = "periodcentered";
    enc[0xB8] = "cedilla"; enc[0xB9] = "onesuperior"; enc[0xBA] = "ordmasculine";
    enc[0xBB] = "guillemotright"; enc[0xBC] = "onequarter"; enc[0xBD] = "onehalf";
    enc[0xBE] = "threequarters"; enc[0xBF] = "questiondown";
    static const char* const latin1_hi[64] = {
        "Agrave","Aacute","Acircumflex","Atilde","Adieresis","Aring","AE","Ccedilla",
        "Egrave","Eacute","Ecircumflex","Edieresis","Igrave","Iacute","Icircumflex","Idieresis",
        "Eth","Ntilde","Ograve","Oacute","Ocircumflex","Otilde","Odieresis","multiply",
        "Oslash","Ugrave","Uacute","Ucircumflex","Udieresis","Yacute","Thorn","germandbls",
        "agrave","aacute","acircumflex","atilde","adieresis","aring","ae","ccedilla",
        "egrave","eacute","ecircumflex","edieresis","igrave","iacute","icircumflex","idieresis",
        "eth","ntilde","ograve","oacute","ocircumflex","otilde","odieresis","divide",
        "oslash","ugrave","uacute","ucircumflex","udieresis","yacute","thorn","ydieresis"
    };
    for (int i = 0; i < 64; ++i) enc[0xC0 + i] = latin1_hi[i];
}

// ============================================================
// TrueType Outline Parser
// ============================================================
bool parse_truetype_tables(Font& f) {
    const uint8_t* d = f.tt_data.data();
    size_t sz = f.tt_data.size();
    if (sz < 12) return false;
    uint16_t num_tables = u16be(d + 4);
    if (12 + static_cast<size_t>(num_tables) * 16 > sz) return false;

    uint32_t head_off = 0, maxp_off = 0, hhea_off = 0, cff_off = 0, cff_len = 0;
    for (int i = 0; i < num_tables; ++i) {
        const uint8_t* t = d + 12 + i * 16;
        uint32_t off = u32be(t + 8);
        uint32_t len = u32be(t + 12);
        if (static_cast<uint64_t>(off) + static_cast<uint64_t>(len) > sz) continue;
        if (std::memcmp(t, "head", 4) == 0) head_off = off;
        else if (std::memcmp(t, "maxp", 4) == 0) maxp_off = off;
        else if (std::memcmp(t, "hhea", 4) == 0) hhea_off = off;
        else if (std::memcmp(t, "hmtx", 4) == 0) { f.tt_hmtx_off = off; f.tt_hmtx_len = len; }
        else if (std::memcmp(t, "loca", 4) == 0) { f.tt_loca_off = off; f.tt_loca_len = len; }
        else if (std::memcmp(t, "glyf", 4) == 0) { f.tt_glyf_off = off; f.tt_glyf_len = len; }
        else if (std::memcmp(t, "cmap", 4) == 0) { f.tt_cmap_off = off; f.tt_cmap_len = len; }
        else if (std::memcmp(t, "post", 4) == 0) { f.tt_post_off = off; f.tt_post_len = len; }
        else if (std::memcmp(t, "CFF ", 4) == 0) { cff_off = off; cff_len = len; }
    }

    if (head_off && static_cast<uint64_t>(head_off) + 54ULL <= sz) {
        f.tt_units_per_em = u16be(d + head_off + 18);
        if (f.tt_units_per_em <= 0) f.tt_units_per_em = 1000;
        f.tt_loca_fmt = s16be(d + head_off + 50);
    }
    if (maxp_off && static_cast<uint64_t>(maxp_off) + 6ULL <= sz) {
        f.tt_num_glyphs = u16be(d + maxp_off + 4);
    }
    if (hhea_off && static_cast<uint64_t>(hhea_off) + 36ULL <= sz) {
        f.tt_num_hmetrics = u16be(d + hhea_off + 34);
    }

    // Parse cmap table (formats 0, 4, 6, 12)
    if (f.tt_cmap_off && f.tt_cmap_len >= 4 &&
        static_cast<uint64_t>(f.tt_cmap_off) + static_cast<uint64_t>(f.tt_cmap_len) <= sz) {
        const uint8_t* cm = d + f.tt_cmap_off;
        uint16_t nsub = u16be(cm + 2);
        for (int i = 0; i < nsub && static_cast<size_t>(4 + (i + 1) * 8) <= f.tt_cmap_len; ++i) {
            uint16_t plat = u16be(cm + 4 + i * 8);
            uint16_t enc = u16be(cm + 6 + i * 8);
            uint32_t soff = u32be(cm + 8 + i * 8);
            if (static_cast<uint64_t>(soff) + 6ULL > f.tt_cmap_len) continue;
            const uint8_t* sub = cm + soff;
            size_t srem = f.tt_cmap_len - soff;
            uint16_t fmt = u16be(sub);

            bool is_uni = (plat == 3 && (enc == 1 || enc == 10)) || plat == 0;
            bool is_sym = (plat == 3 && enc == 0);
            bool is_mac = (plat == 1 && enc == 0);

            if (fmt == 0 && srem >= 262) {
                for (uint16_t c = 0; c < 256; ++c) {
                    uint16_t g = sub[6 + c];
                    if (!g) continue;
                    if (is_sym) f.tt_sym_to_gid[c] = g;
                    else if (is_mac) f.tt_mac_to_gid[c] = g;
                    if (c < 0x80 && !f.tt_unicode_to_gid.contains(c)) f.tt_unicode_to_gid[c] = g;
                }
            } else if (fmt == 4 && srem >= 14) {
                uint16_t seg_x2 = u16be(sub + 6);
                int segs = seg_x2 / 2;
                if ((seg_x2 & 1) == 0 && static_cast<size_t>(16) + static_cast<size_t>(seg_x2) * 4 <= srem) {
                    const uint8_t* end_c = sub + 14;
                    const uint8_t* start_c = end_c + seg_x2 + 2;
                    const uint8_t* id_delta = start_c + seg_x2;
                    const uint8_t* id_range = id_delta + seg_x2;
                    size_t cmap_budget = 131072;
                    for (int s = 0; s < segs && cmap_budget > 0; ++s) {
                        uint16_t ec = u16be(end_c + s * 2);
                        uint16_t sc = u16be(start_c + s * 2);
                        int16_t delta = s16be(id_delta + s * 2);
                        uint16_t roff = u16be(id_range + s * 2);
                        if (sc == 0xFFFF && ec == 0xFFFF) break;
                        for (uint32_t c = sc; c <= ec && cmap_budget > 0; ++c, --cmap_budget) {
                            uint16_t g = 0;
                            if (roff == 0) {
                                g = static_cast<uint16_t>((c + delta) & 0xFFFF);
                            } else {
                                size_t gpos = (id_range - sub) + s * 2 + roff + (c - sc) * 2;
                                if (gpos + 2 <= srem) {
                                    g = u16be(sub + gpos);
                                    if (g != 0) g = static_cast<uint16_t>((g + delta) & 0xFFFF);
                                }
                            }
                            if (g != 0) {
                                if (is_uni) f.tt_unicode_to_gid[c] = g;
                                else if (is_sym) {
                                    f.tt_sym_to_gid[static_cast<uint16_t>(c & 0xFF)] = g;
                                    f.tt_sym_to_gid[static_cast<uint16_t>(c)] = g;
                                } else if (is_mac) {
                                    f.tt_mac_to_gid[static_cast<uint16_t>(c)] = g;
                                }
                            }
                        }
                    }
                }
            } else if (fmt == 6 && srem >= 10) {
                uint16_t first = u16be(sub + 6);
                uint16_t cnt = u16be(sub + 8);
                for (uint16_t k = 0; k < cnt && static_cast<size_t>(10 + (k + 1) * 2) <= srem; ++k) {
                    uint16_t g = u16be(sub + 10 + k * 2);
                    if (g) {
                        if (is_uni) f.tt_unicode_to_gid[first + k] = g;
                        else if (is_sym) f.tt_sym_to_gid[first + k] = g;
                        else if (is_mac) f.tt_mac_to_gid[first + k] = g;
                    }
                }
            } else if (fmt == 12 && srem >= 16) {
                uint32_t ngroups = u32be(sub + 12);
                size_t cmap_budget = 131072;
                for (uint32_t i_g = 0; i_g < ngroups && cmap_budget > 0 && static_cast<uint64_t>(16) + static_cast<uint64_t>(i_g + 1) * 12ULL <= srem; ++i_g) {
                    uint32_t sc = u32be(sub + 16 + i_g * 12);
                    uint32_t ec = u32be(sub + 20 + i_g * 12);
                    uint32_t sg = u32be(sub + 24 + i_g * 12);
                    if (ec < sc) continue;
                    uint64_t span = std::min<uint64_t>(static_cast<uint64_t>(ec) - static_cast<uint64_t>(sc), 65536ULL);
                    for (uint64_t step = 0; step <= span && cmap_budget > 0; ++step) {
                        uint32_t c = static_cast<uint32_t>(static_cast<uint64_t>(sc) + step);
                        f.tt_unicode_to_gid[c] = static_cast<uint16_t>(sg + step);
                        --cmap_budget;
                    }
                }
            }
        }
    }

    // Parse post table (format 2.0 glyph names — crucial for post_cambiada!)
    if (f.tt_post_off && f.tt_post_len >= 34) {
        const uint8_t* pt = d + f.tt_post_off;
        uint32_t ver = u32be(pt);
        if (ver == 0x00020000u) {
            uint16_t ng = u16be(pt + 32);
            if (static_cast<size_t>(34 + ng * 2) <= f.tt_post_len) {
                size_t str_pos = 34 + ng * 2;
                std::vector<std::string> extra_names;
                while (str_pos < f.tt_post_len) {
                    uint8_t sl = pt[str_pos++];
                    if (str_pos + sl > f.tt_post_len) break;
                    extra_names.emplace_back(reinterpret_cast<const char*>(pt + str_pos), sl);
                    str_pos += sl;
                }
                for (uint16_t gid = 0; gid < ng; ++gid) {
                    uint16_t nidx = u16be(pt + 34 + gid * 2);
                    if (nidx < 258) f.tt_name_to_gid[MAC_GLYPH_NAMES[nidx]] = gid;
                    else if (static_cast<size_t>(nidx - 258) < extra_names.size()) {
                        f.tt_name_to_gid[extra_names[nidx - 258]] = gid;
                    }
                }
            }
        }
    }

    // OpenType CFF inside sfnt wrapper!
    if (cff_off && cff_len > 0 && f.tt_glyf_len == 0) {
        f.cff_data.assign(d + cff_off, d + cff_off + cff_len);
    }

    return (f.tt_glyf_len > 0 && f.tt_loca_len > 0) || !f.cff_data.empty();
}

bool extract_tt_glyph(const Font& f, uint16_t gid, const Mat& xform, raster::Path& out,
                      int depth, int& contour_budget, std::unordered_set<uint16_t>& active_gids) {
    if (depth > 12 || contour_budget <= 0 || gid >= f.tt_num_glyphs) return false;
    if (!active_gids.insert(gid).second) return false;
    struct Guard {
        std::unordered_set<uint16_t>& s; uint16_t g;
        ~Guard() { s.erase(g); }
    } guard{active_gids, gid};
    if (f.tt_glyf_len == 0 || f.tt_loca_len == 0) return false;

    const uint8_t* d = f.tt_data.data();
    uint32_t g0 = 0, g1 = 0;
    if (f.tt_loca_fmt == 0) {
        if (static_cast<size_t>(gid + 2) * 2 > f.tt_loca_len) return false;
        g0 = static_cast<uint32_t>(u16be(d + f.tt_loca_off + gid * 2)) * 2u;
        g1 = static_cast<uint32_t>(u16be(d + f.tt_loca_off + (gid + 1) * 2)) * 2u;
    } else {
        if (static_cast<size_t>(gid + 2) * 4 > f.tt_loca_len) return false;
        g0 = u32be(d + f.tt_loca_off + gid * 4);
        g1 = u32be(d + f.tt_loca_off + (gid + 1) * 4);
    }
    if (g0 >= g1 || g1 > f.tt_glyf_len) return true; // Empty glyph (space)

    const uint8_t* gp = d + f.tt_glyf_off + g0;
    size_t glen = g1 - g0;
    if (glen < 10) return false;
    int16_t ncontours = s16be(gp);

    if (ncontours >= 0) {
        if (ncontours == 0) return true;
        if (ncontours > contour_budget) return false;
        contour_budget -= ncontours;
        size_t pos = 10;
        if (pos + static_cast<size_t>(ncontours) * 2 + 2 > glen) return false;
        std::vector<uint16_t> end_pts(static_cast<size_t>(ncontours));
        for (int i = 0; i < ncontours; ++i) {
            end_pts[i] = u16be(gp + pos);
            pos += 2;
        }
        int npts = end_pts.back() + 1;
        if (npts <= 0 || npts > 65536) return false;
        uint16_t ins_len = u16be(gp + pos);
        pos += 2 + ins_len;
        if (pos > glen) return false;

        std::vector<uint8_t> flags(static_cast<size_t>(npts));
        for (int i = 0; i < npts; ) {
            if (pos >= glen) return false;
            uint8_t fl = gp[pos++];
            flags[i++] = fl;
            if (fl & 8) {
                if (pos >= glen) return false;
                uint8_t rep = gp[pos++];
                for (int r = 0; r < rep && i < npts; ++r) flags[i++] = fl;
            }
        }
        std::vector<int32_t> xs(static_cast<size_t>(npts)), ys(static_cast<size_t>(npts));
        int32_t cx = 0;
        for (int i = 0; i < npts; ++i) {
            uint8_t fl = flags[i];
            if (fl & 2) {
                if (pos >= glen) return false;
                int32_t dx = gp[pos++];
                cx += (fl & 16) ? dx : -dx;
            } else if (!(fl & 16)) {
                if (pos + 2 > glen) return false;
                cx += s16be(gp + pos);
                pos += 2;
            }
            xs[i] = cx;
        }
        int32_t cy = 0;
        for (int i = 0; i < npts; ++i) {
            uint8_t fl = flags[i];
            if (fl & 4) {
                if (pos >= glen) return false;
                int32_t dy = gp[pos++];
                cy += (fl & 32) ? dy : -dy;
            } else if (!(fl & 32)) {
                if (pos + 2 > glen) return false;
                cy += s16be(gp + pos);
                pos += 2;
            }
            ys[i] = cy;
        }

        // Convert TrueType contours (on-curve / off-curve quadratic splines) to Path
        int start = 0;
        for (int c = 0; c < ncontours; ++c) {
            int end = end_pts[c];
            if (end >= npts || end < start) break;
            int cnt = end - start + 1;
            auto pt_at = [&](int idx) -> Vec2 {
                int p = start + (idx % cnt);
                return xform.apply(static_cast<double>(xs[p]), static_cast<double>(ys[p]));
            };
            auto on_at = [&](int idx) -> bool {
                int p = start + (idx % cnt);
                return (flags[p] & 1) != 0;
            };

            int first_on = -1;
            for (int i = 0; i < cnt; ++i) { if (on_at(i)) { first_on = i; break; } }

            Vec2 p_start;
            int idx_start;
            if (first_on >= 0) {
                p_start = pt_at(first_on);
                idx_start = first_on;
            } else {
                p_start = (pt_at(0) + pt_at(cnt - 1)) * 0.5;
                idx_start = -1;
            }
            out.move_to(p_start.x, p_start.y);

            if (idx_start >= 0) {
                int i = 1;
                while (i <= cnt) {
                    int ci = idx_start + i;
                    if (on_at(ci)) {
                        Vec2 p = pt_at(ci);
                        out.line_to(p.x, p.y);
                        ++i;
                    } else {
                        Vec2 ctrl = pt_at(ci);
                        if (i + 1 <= cnt && on_at(ci + 1)) {
                            Vec2 p = pt_at(ci + 1);
                            out.quad_to(ctrl.x, ctrl.y, p.x, p.y);
                            i += 2;
                        } else {
                            Vec2 mid = (ctrl + pt_at(ci + 1)) * 0.5;
                            out.quad_to(ctrl.x, ctrl.y, mid.x, mid.y);
                            ++i;
                        }
                    }
                }
            } else {
                for (int i = 0; i < cnt; ++i) {
                    Vec2 ctrl = pt_at(i);
                    Vec2 mid = (ctrl + pt_at(i + 1)) * 0.5;
                    out.quad_to(ctrl.x, ctrl.y, mid.x, mid.y);
                }
            }
            out.close();
            start = end + 1;
        }
        return true;
    } else {
        // Composite glyph (defeats glifos_cadena via depth & contour_budget!)
        size_t pos = 10;
        uint16_t flags = 0;
        int comp_guard = 0;
        do {
            if (pos + 4 > glen || comp_guard++ > 256 || contour_budget <= 0) break;
            flags = u16be(gp + pos); pos += 2;
            uint16_t sub_gid = u16be(gp + pos); pos += 2;
            double dx = 0.0, dy = 0.0;
            if (flags & 1) { // ARG_1_AND_2_ARE_WORDS
                if (pos + 4 > glen) break;
                dx = (flags & 2) ? static_cast<double>(s16be(gp + pos)) : 0.0;
                dy = (flags & 2) ? static_cast<double>(s16be(gp + pos + 2)) : 0.0;
                pos += 4;
            } else {
                if (pos + 2 > glen) break;
                dx = (flags & 2) ? static_cast<double>(static_cast<int8_t>(gp[pos])) : 0.0;
                dy = (flags & 2) ? static_cast<double>(static_cast<int8_t>(gp[pos + 1])) : 0.0;
                pos += 2;
            }
            Mat sub_m{1, 0, 0, 1, dx, dy};
            if (flags & 8) {
                if (pos + 2 > glen) break;
                double s = static_cast<double>(s16be(gp + pos)) / 16384.0; pos += 2;
                sub_m.a = sub_m.d = s;
            } else if (flags & 64) {
                if (pos + 4 > glen) break;
                sub_m.a = static_cast<double>(s16be(gp + pos)) / 16384.0;
                sub_m.d = static_cast<double>(s16be(gp + pos + 2)) / 16384.0;
                pos += 4;
            } else if (flags & 128) {
                if (pos + 8 > glen) break;
                sub_m.a = static_cast<double>(s16be(gp + pos)) / 16384.0;
                sub_m.b = static_cast<double>(s16be(gp + pos + 2)) / 16384.0;
                sub_m.c = static_cast<double>(s16be(gp + pos + 4)) / 16384.0;
                sub_m.d = static_cast<double>(s16be(gp + pos + 6)) / 16384.0;
                pos += 8;
            }
            extract_tt_glyph(f, sub_gid, sub_m.concat(xform), out, depth + 1, contour_budget, active_gids);
        } while (flags & 32); // MORE_COMPONENTS
        return true;
    }
}

// ============================================================
// CFF Parser & Type 2 Charstring Interpreter
// ============================================================
bool read_cff_index(const uint8_t* d, size_t sz, size_t& pos,
                    std::vector<std::pair<size_t, size_t>>& out) {
    out.clear();
    if (pos + 2 > sz) return false;
    uint16_t count = u16be(d + pos); pos += 2;
    if (count == 0) return true;
    if (pos >= sz) return false;
    uint8_t off_sz = d[pos++];
    if (off_sz < 1 || off_sz > 4) return false;
    size_t offs_bytes = static_cast<size_t>(count + 1) * off_sz;
    if (pos + offs_bytes > sz) return false;
    auto read_off = [&](size_t idx) -> size_t {
        size_t v = 0;
        for (int b = 0; b < off_sz; ++b) v = (v << 8) | d[pos + idx * off_sz + b];
        return v;
    };
    size_t data_base = pos + offs_bytes - 1;
    out.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
        size_t o0 = read_off(i), o1 = read_off(i + 1);
        if (o1 < o0 || data_base + o1 > sz) return false;
        out.emplace_back(data_base + o0, o1 - o0);
    }
    pos = data_base + read_off(count);
    return true;
}

struct CffDictEntry {
    int op = 0;
    std::vector<double> vals;
};

void parse_cff_dict(const uint8_t* d, size_t len, std::vector<CffDictEntry>& entries) {
    entries.clear();
    std::vector<double> vals;
    size_t i = 0;
    while (i < len) {
        uint8_t b = d[i++];
        if (b <= 21) {
            int op = b;
            if (b == 12 && i < len) op = 0x0C00 | d[i++];
            entries.push_back({op, vals});
            vals.clear();
        } else if (b == 28 && i + 2 <= len) {
            vals.push_back(static_cast<double>(s16be(d + i))); i += 2;
        } else if (b == 29 && i + 4 <= len) {
            vals.push_back(static_cast<double>(static_cast<int32_t>(u32be(d + i)))); i += 4;
        } else if (b == 30) {
            // BCD real
            std::string num;
            static constexpr const char* NIB[16] = {"0","1","2","3","4","5","6","7","8","9",".","E","E-","","-",""};
            bool done = false;
            while (i < len && !done) {
                uint8_t by = d[i++];
                int n0 = (by >> 4) & 0xF, n1 = by & 0xF;
                if (n0 == 0xF) done = true; else num += NIB[n0];
                if (!done) { if (n1 == 0xF) done = true; else num += NIB[n1]; }
            }
            vals.push_back(std::strtod(num.c_str(), nullptr));
        } else if (b >= 32 && b <= 246) {
            vals.push_back(static_cast<double>(static_cast<int>(b) - 139));
        } else if (b >= 247 && b <= 250 && i < len) {
            vals.push_back(static_cast<double>((static_cast<int>(b) - 247) * 256 + d[i++] + 108));
        } else if (b >= 251 && b <= 254 && i < len) {
            vals.push_back(static_cast<double>(-(static_cast<int>(b) - 251) * 256 - d[i++] - 108));
        }
    }
}

bool parse_cff_font(Font& f) {
    const uint8_t* d = f.cff_data.data();
    size_t sz = f.cff_data.size();
    if (sz < 4 || d[0] != 1) return false;
    size_t pos = d[2]; // hdrSize

    std::vector<std::pair<size_t, size_t>> name_idx, top_idx, str_idx;
    if (!read_cff_index(d, sz, pos, name_idx)) return false;
    if (!read_cff_index(d, sz, pos, top_idx) || top_idx.empty()) return false;
    if (!read_cff_index(d, sz, pos, str_idx)) return false;
    if (!read_cff_index(d, sz, pos, f.cff.gsubrs)) return false;

    auto get_sid = [&](uint16_t sid) -> std::string {
        if (sid < 391) return CFF_STD_STRINGS[sid];
        size_t idx = sid - 391;
        if (idx < str_idx.size()) {
            return std::string(reinterpret_cast<const char*>(d + str_idx[idx].first), str_idx[idx].second);
        }
        return ".notdef";
    };

    std::vector<CffDictEntry> top_dict;
    parse_cff_dict(d + top_idx[0].first, top_idx[0].second, top_dict);

    auto dict_size = [&](double v, size_t& out) -> bool {
        if (!std::isfinite(v) || v < 0.0 || v > static_cast<double>(sz)) return false;
        out = static_cast<size_t>(v);
        return true;
    };

    size_t cs_off = 0, charset_off = 0, enc_off = 0, priv_sz = 0, priv_off = 0, fdarr_off = 0, fdsel_off = 0;
    bool has_top_matrix = false;
    bool has_enc_op = false;
    for (const auto& e : top_dict) {
        if (e.op == 0x0C1E) f.cff.is_cid = true; // ROS
        else if (e.op == 0x0C07 && e.vals.size() >= 6) {
            f.cff.font_matrix = {e.vals[0], e.vals[1], e.vals[2], e.vals[3], e.vals[4], e.vals[5]};
            has_top_matrix = true;
        } else if (e.op == 15 && !e.vals.empty()) { (void)dict_size(e.vals[0], charset_off); }
        else if (e.op == 16 && !e.vals.empty()) { has_enc_op = true; (void)dict_size(e.vals[0], enc_off); }
        else if (e.op == 17 && !e.vals.empty()) { (void)dict_size(e.vals[0], cs_off); }
        else if (e.op == 18 && e.vals.size() >= 2) {
            if (!dict_size(e.vals[0], priv_sz) || !dict_size(e.vals[1], priv_off)) {
                priv_sz = 0; priv_off = 0;
            }
        } else if (e.op == 0x0C24 && !e.vals.empty()) { (void)dict_size(e.vals[0], fdarr_off); }
        else if (e.op == 0x0C25 && !e.vals.empty()) { (void)dict_size(e.vals[0], fdsel_off); }
    }
    if (cs_off == 0 || cs_off >= sz) return false;
    size_t cpos = cs_off;
    if (!read_cff_index(d, sz, cpos, f.cff.charstrings)) return false;
    size_t nglyphs = f.cff.charstrings.size();

    // Parse Private DICT for non-CID CFF
    if (priv_off > 0 && priv_off <= sz && priv_sz <= sz - priv_off) {
        std::vector<CffDictEntry> pd;
        parse_cff_dict(d + priv_off, priv_sz, pd);
        for (const auto& e : pd) {
            if (e.op == 19 && !e.vals.empty()) {
                size_t sub_rel = 0;
                if (dict_size(e.vals[0], sub_rel) && sub_rel < sz - priv_off) {
                    size_t sp = priv_off + sub_rel;
                    read_cff_index(d, sz, sp, f.cff.lsubrs);
                }
            } else if (e.op == 20 && !e.vals.empty()) f.cff.default_width_x = e.vals[0];
            else if (e.op == 21 && !e.vals.empty()) f.cff.nominal_width_x = e.vals[0];
        }
    }

    // Parse CID FDArray & FDSelect
    if (f.cff.is_cid && fdarr_off > 0 && fdarr_off < sz) {
        std::vector<std::pair<size_t, size_t>> fd_idx;
        size_t fp = fdarr_off;
        bool any_fd_matrix = false;
        if (read_cff_index(d, sz, fp, fd_idx)) {
            f.cff.fds.resize(fd_idx.size());
            for (size_t i = 0; i < fd_idx.size(); ++i) {
                std::vector<CffDictEntry> fd;
                parse_cff_dict(d + fd_idx[i].first, fd_idx[i].second, fd);
                for (const auto& e : fd) {
                    if (e.op == 0x0C07 && e.vals.size() >= 6) {
                        f.cff.fds[i].font_matrix = {e.vals[0], e.vals[1], e.vals[2], e.vals[3], e.vals[4], e.vals[5]};
                        any_fd_matrix = true;
                    } else if (e.op == 18 && e.vals.size() >= 2) {
                        size_t psz = 0, poff = 0;
                        if (dict_size(e.vals[0], psz) && dict_size(e.vals[1], poff) &&
                            poff <= sz && psz <= sz - poff) {
                            std::vector<CffDictEntry> pd;
                            parse_cff_dict(d + poff, psz, pd);
                            for (const auto& pe : pd) {
                                if (pe.op == 19 && !pe.vals.empty()) {
                                    size_t sub_rel = 0;
                                    if (dict_size(pe.vals[0], sub_rel) && sub_rel < sz - poff) {
                                        size_t sp = poff + sub_rel;
                                        read_cff_index(d, sz, sp, f.cff.fds[i].lsubrs);
                                    }
                                } else if (pe.op == 20 && !pe.vals.empty()) f.cff.fds[i].default_width_x = pe.vals[0];
                                else if (pe.op == 21 && !pe.vals.empty()) f.cff.fds[i].nominal_width_x = pe.vals[0];
                            }
                        }
                    }
                }
            }
        }
        // Per CFF spec §18: when CID Top DICT omits FontMatrix and FDs specify their own,
        // Top DICT matrix is identity so FD FontMatrix is not double-scaled by 0.001!
        if (!has_top_matrix && any_fd_matrix) {
            f.cff.font_matrix = Mat::identity();
        }
        if (fdsel_off > 0 && fdsel_off < sz) {
            uint8_t fmt = d[fdsel_off];
            f.cff.fd_select.assign(nglyphs, 0);
            if (fmt == 0 && fdsel_off + 1 + nglyphs <= sz) {
                std::memcpy(f.cff.fd_select.data(), d + fdsel_off + 1, nglyphs);
            } else if (fmt == 3 && fdsel_off + 3 <= sz) {
                uint16_t nr = u16be(d + fdsel_off + 1);
                size_t p = fdsel_off + 3;
                for (uint16_t r = 0; r < nr && p + 5 <= sz; ++r) {
                    uint16_t first = u16be(d + p);
                    uint8_t fd_i = d[p + 2];
                    uint16_t next = u16be(d + p + 3);
                    for (uint16_t g = first; g < next && g < nglyphs; ++g) f.cff.fd_select[g] = fd_i;
                    p += 3;
                }
            }
        }
    }

    // Parse charset (maps GID -> SID or CID) and retain gid -> name for CFF built-in Encoding!
    std::vector<std::string> gid_to_name(nglyphs);
    if (nglyphs > 0) gid_to_name[0] = ".notdef";
    if (charset_off >= 3 && charset_off < sz) {
        uint8_t fmt = d[charset_off];
        size_t p = charset_off + 1;
        size_t gid = 1;
        auto reg = [&](uint16_t sid) {
            if (f.cff.is_cid) {
                f.cff.cid_to_gid[sid] = static_cast<uint16_t>(gid);
            } else {
                std::string nm = get_sid(sid);
                f.cff.name_to_gid[nm] = static_cast<uint16_t>(gid);
                if (gid < nglyphs) gid_to_name[gid] = nm;
            }
            ++gid;
        };
        if (fmt == 0) {
            while (gid < nglyphs && p + 2 <= sz) { reg(u16be(d + p)); p += 2; }
        } else if (fmt == 1) {
            while (gid < nglyphs && p + 3 <= sz) {
                uint16_t first = u16be(d + p); uint8_t nleft = d[p + 2]; p += 3;
                for (int k = 0; k <= nleft && gid < nglyphs; ++k) reg(static_cast<uint16_t>(first + k));
            }
        } else if (fmt == 2) {
            while (gid < nglyphs && p + 4 <= sz) {
                uint16_t first = u16be(d + p); uint16_t nleft = u16be(d + p + 2); p += 4;
                for (int k = 0; k <= nleft && gid < nglyphs; ++k) reg(static_cast<uint16_t>(first + k));
            }
        }
    } else if (charset_off == 0) {
        for (size_t g = 1; g < nglyphs && g < 229; ++g) {
            std::string nm = get_sid(static_cast<uint16_t>(g));
            f.cff.name_to_gid[nm] = static_cast<uint16_t>(g);
            gid_to_name[g] = nm;
        }
    }

    // Parse CFF Top DICT op 16 built-in Encoding (CFF Spec §12: 0=Standard, 1=Expert, >=2=Format 0/1 + Supplement)
    if (!f.cff.is_cid) {
        if (!has_enc_op || enc_off == 0) {
            init_standard_encoding(f.cff.encoding);
            f.cff.has_builtin_encoding = true;
        } else if (enc_off >= 2 && enc_off < sz) {
            uint8_t fmt = d[enc_off];
            uint8_t base_fmt = fmt & 0x7Fu;
            size_t p = enc_off + 1;
            if (base_fmt == 0 && p < sz) {
                uint8_t ncodes = d[p++];
                for (uint8_t i = 0; i < ncodes && p < sz; ++i) {
                    uint8_t code = d[p++];
                    size_t gid = static_cast<size_t>(i) + 1;
                    if (gid < nglyphs && !gid_to_name[gid].empty()) {
                        f.cff.encoding[code] = gid_to_name[gid];
                    }
                }
                f.cff.has_builtin_encoding = true;
            } else if (base_fmt == 1 && p < sz) {
                uint8_t nranges = d[p++];
                size_t gid = 1;
                for (uint8_t r = 0; r < nranges && p + 2 <= sz; ++r) {
                    uint8_t first = d[p++];
                    uint8_t nleft = d[p++];
                    for (int k = 0; k <= nleft && gid < nglyphs; ++k, ++gid) {
                        int code = static_cast<int>(first) + k;
                        if (code < 256 && !gid_to_name[gid].empty()) {
                            f.cff.encoding[code] = gid_to_name[gid];
                        }
                    }
                }
                f.cff.has_builtin_encoding = true;
            }
            if ((fmt & 0x80u) && p < sz) {
                uint8_t nsups = d[p++];
                for (uint8_t s = 0; s < nsups && p + 3 <= sz; ++s) {
                    uint8_t code = d[p++];
                    uint16_t sid = u16be(d + p); p += 2;
                    f.cff.encoding[code] = get_sid(sid);
                }
            }
        }
    }

    f.cff.parsed = true;
    return true;
}

// Execute Type 2 Charstring (CFF)
void exec_type2_cs(const Font& f, uint16_t gid, raster::Path& out, int seac_depth = 0) {
    if (!f.cff.parsed || gid >= f.cff.charstrings.size()) return;
    const auto* lsubrs = &f.cff.lsubrs;
    Mat fm = f.cff.font_matrix;
    if (f.cff.is_cid && gid < f.cff.fd_select.size() && f.cff.fd_select[gid] < f.cff.fds.size()) {
        const auto& fd = f.cff.fds[f.cff.fd_select[gid]];
        lsubrs = &fd.lsubrs;
        fm = fd.font_matrix.concat(f.cff.font_matrix);
    }

    auto bias = [](size_t n) -> int { return n < 1240 ? 107 : (n < 33900 ? 1131 : 32768); };
    int gbias = bias(f.cff.gsubrs.size());
    int lbias = bias(lsubrs->size());

    double st[64];
    int sp = 0;
    double transient[32]{};
    uint32_t rng_state = 0x12345678u;
    double cx = 0.0, cy = 0.0;
    bool open = false;
    bool has_width = false;
    int nhints = 0;
    int op_budget = 50000;

    // Matrix maps CFF glyph units to 1000-unit PDF glyph space (multiply by 1000 * fm)
    Mat xm{fm.a * 1000.0, fm.b * 1000.0,
           fm.c * 1000.0, fm.d * 1000.0,
           fm.e * 1000.0, fm.f * 1000.0};

    auto move = [&](double dx, double dy) {
        if (open) out.close();
        cx += dx; cy += dy;
        Vec2 p = xm.apply(cx, cy);
        out.move_to(p.x, p.y);
        open = true;
    };
    auto line = [&](double dx, double dy) {
        cx += dx; cy += dy;
        Vec2 p = xm.apply(cx, cy);
        out.line_to(p.x, p.y);
    };
    auto curve = [&](double dx1, double dy1, double dx2, double dy2, double dx3, double dy3) {
        double x1 = cx + dx1, y1 = cy + dy1;
        double x2 = x1 + dx2, y2 = y1 + dy2;
        double x3 = x2 + dx3, y3 = y2 + dy3;
        cx = x3; cy = y3;
        Vec2 p1 = xm.apply(x1, y1), p2 = xm.apply(x2, y2), p3 = xm.apply(x3, y3);
        out.cubic_to(p1.x, p1.y, p2.x, p2.y, p3.x, p3.y);
    };
    auto strip_width = [&](int expected_parity) {
        if (!has_width && (sp % 2) == expected_parity && sp > 0) {
            std::memmove(st, st + 1, static_cast<size_t>(sp - 1) * sizeof(double));
            --sp;
        }
        has_width = true;
    };

    std::function<void(const uint8_t*, size_t, int)> run = [&](const uint8_t* p, size_t len, int depth) {
        if (depth > 10 || op_budget <= 0) return;
        size_t i = 0;
        while (i < len && op_budget-- > 0) {
            uint8_t b = p[i++];
            if (b >= 32) {
                double v = 0.0;
                if (b <= 246) v = static_cast<double>(static_cast<int>(b) - 139);
                else if (b <= 250 && i < len) v = static_cast<double>((static_cast<int>(b) - 247) * 256 + p[i++] + 108);
                else if (b <= 254 && i < len) v = static_cast<double>(-(static_cast<int>(b) - 251) * 256 - p[i++] - 108);
                else if (b == 255 && i + 4 <= len) {
                    v = static_cast<double>(static_cast<int32_t>(u32be(p + i))) / 65536.0; i += 4;
                }
                if (sp < 64) st[sp++] = v;
            } else if (b == 28 && i + 2 <= len) {
                if (sp < 64) st[sp++] = static_cast<double>(s16be(p + i));
                i += 2;
            } else if (b == 1 || b == 3 || b == 18 || b == 23) { // hstem, vstem, hstemhm, vstemhm
                strip_width(1);
                nhints += sp / 2;
                sp = 0;
            } else if (b == 19 || b == 20) { // hintmask, cntrmask
                strip_width(1);
                nhints += sp / 2;
                sp = 0;
                size_t mbytes = static_cast<size_t>((nhints + 7) / 8);
                i = std::min(len, i + mbytes);
            } else if (b == 4) { // vmoveto
                strip_width(0);
                if (sp >= 1) move(0.0, st[0]);
                sp = 0;
            } else if (b == 22) { // hmoveto
                strip_width(0);
                if (sp >= 1) move(st[0], 0.0);
                sp = 0;
            } else if (b == 21) { // rmoveto
                strip_width(1);
                if (sp >= 2) move(st[0], st[1]);
                sp = 0;
            } else if (b == 5) { // rlineto
                for (int k = 0; k + 1 < sp; k += 2) line(st[k], st[k + 1]);
                sp = 0;
            } else if (b == 6) { // hlineto
                for (int k = 0; k < sp; ++k) { if (k & 1) line(0.0, st[k]); else line(st[k], 0.0); }
                sp = 0;
            } else if (b == 7) { // vlineto
                for (int k = 0; k < sp; ++k) { if (k & 1) line(st[k], 0.0); else line(0.0, st[k]); }
                sp = 0;
            } else if (b == 8) { // rrcurveto
                for (int k = 0; k + 5 < sp; k += 6) curve(st[k], st[k+1], st[k+2], st[k+3], st[k+4], st[k+5]);
                sp = 0;
            } else if (b == 24) { // rcurveline
                int k = 0;
                for (; k + 7 < sp; k += 6) curve(st[k], st[k+1], st[k+2], st[k+3], st[k+4], st[k+5]);
                if (k + 1 < sp) line(st[k], st[k + 1]);
                sp = 0;
            } else if (b == 25) { // rlinecurve
                int k = 0;
                for (; k + 7 < sp; k += 2) line(st[k], st[k + 1]);
                if (k + 5 < sp) curve(st[k], st[k+1], st[k+2], st[k+3], st[k+4], st[k+5]);
                sp = 0;
            } else if (b == 26) { // vvcurveto
                int k = 0;
                double dx1 = (sp & 1) ? st[k++] : 0.0;
                for (; k + 3 < sp; k += 4) {
                    curve(dx1, st[k], st[k+1], st[k+2], 0.0, st[k+3]);
                    dx1 = 0.0;
                }
                sp = 0;
            } else if (b == 27) { // hhcurveto
                int k = 0;
                double dy1 = (sp & 1) ? st[k++] : 0.0;
                for (; k + 3 < sp; k += 4) {
                    curve(st[k], dy1, st[k+1], st[k+2], st[k+3], 0.0);
                    dy1 = 0.0;
                }
                sp = 0;
            } else if (b == 30) { // vhcurveto
                int k = 0;
                bool vert = true;
                while (k + 3 < sp) {
                    bool last = (k + 4 >= sp - 1);
                    double extra = (last && (sp - k) == 5) ? st[k + 4] : 0.0;
                    if (vert) curve(0.0, st[k], st[k+1], st[k+2], st[k+3], extra);
                    else curve(st[k], 0.0, st[k+1], st[k+2], extra, st[k+3]);
                    k += 4 + (extra != 0.0 ? 1 : 0);
                    vert = !vert;
                }
                sp = 0;
            } else if (b == 31) { // hvcurveto
                int k = 0;
                bool horiz = true;
                while (k + 3 < sp) {
                    bool last = (k + 4 >= sp - 1);
                    double extra = (last && (sp - k) == 5) ? st[k + 4] : 0.0;
                    if (horiz) curve(st[k], 0.0, st[k+1], st[k+2], extra, st[k+3]);
                    else curve(0.0, st[k], st[k+1], st[k+2], st[k+3], extra);
                    k += 4 + (extra != 0.0 ? 1 : 0);
                    horiz = !horiz;
                }
                sp = 0;
            } else if (b == 10 && sp >= 1) { // callsubr
                int idx = static_cast<int>(st[--sp]) + lbias;
                if (idx >= 0 && static_cast<size_t>(idx) < lsubrs->size()) {
                    auto [off, sl] = (*lsubrs)[idx];
                    run(f.cff_data.data() + off, sl, depth + 1);
                }
            } else if (b == 29 && sp >= 1) { // callgsubr
                int idx = static_cast<int>(st[--sp]) + gbias;
                if (idx >= 0 && static_cast<size_t>(idx) < f.cff.gsubrs.size()) {
                    auto [off, sl] = f.cff.gsubrs[idx];
                    run(f.cff_data.data() + off, sl, depth + 1);
                }
            } else if (b == 11) { // return
                return;
            } else if (b == 14) { // endchar (supports deprecated 4-arg seac form: [w] adx ady bchar achar endchar)
                if (sp >= 4 && depth == 0 && seac_depth == 0) {
                    int base_i = sp - 4;
                    double adx = st[base_i], ady = st[base_i + 1];
                    uint8_t bcode = static_cast<uint8_t>(std::clamp<int>(static_cast<int>(st[base_i + 2]), 0, 255));
                    uint8_t acode = static_cast<uint8_t>(std::clamp<int>(static_cast<int>(st[base_i + 3]), 0, 255));
                    std::string bname(standard_encoding_name(bcode));
                    std::string aname(standard_encoding_name(acode));
                    if (!bname.empty()) {
                        if (auto it = f.cff.name_to_gid.find(bname); it != f.cff.name_to_gid.end() && it->second != gid) {
                            exec_type2_cs(f, it->second, out, seac_depth + 1);
                        }
                    }
                    if (!aname.empty()) {
                        if (auto it = f.cff.name_to_gid.find(aname); it != f.cff.name_to_gid.end() && it->second != gid) {
                            raster::Path acc;
                            exec_type2_cs(f, it->second, acc, seac_depth + 1);
                            Vec2 sh = xm.apply_vec(adx, ady);
                            out.append(acc, Mat::translate(sh.x, sh.y));
                        }
                    }
                }
                if (open) out.close();
                return;
            } else if (b == 12 && i < len) {
                uint8_t op2 = p[i++];
                if (op2 == 3 && sp >= 2) { // and
                    double b_ = st[--sp], a_ = st[--sp];
                    st[sp++] = (a_ != 0.0 && b_ != 0.0) ? 1.0 : 0.0;
                } else if (op2 == 4 && sp >= 2) { // or
                    double b_ = st[--sp], a_ = st[--sp];
                    st[sp++] = (a_ != 0.0 || b_ != 0.0) ? 1.0 : 0.0;
                } else if (op2 == 5 && sp >= 1) { // not
                    st[sp - 1] = (st[sp - 1] == 0.0) ? 1.0 : 0.0;
                } else if (op2 == 9 && sp >= 1) { // abs
                    st[sp - 1] = std::abs(st[sp - 1]);
                } else if (op2 == 10 && sp >= 2) { // add
                    double b_ = st[--sp]; st[sp - 1] += b_;
                } else if (op2 == 11 && sp >= 2) { // sub
                    double b_ = st[--sp]; st[sp - 1] -= b_;
                } else if (op2 == 12 && sp >= 2) { // div
                    double b_ = st[--sp]; st[sp - 1] = (b_ != 0.0) ? (st[sp - 1] / b_) : 0.0;
                } else if (op2 == 14 && sp >= 1) { // neg
                    st[sp - 1] = -st[sp - 1];
                } else if (op2 == 15 && sp >= 2) { // eq
                    double b_ = st[--sp], a_ = st[--sp];
                    st[sp++] = (a_ == b_) ? 1.0 : 0.0;
                } else if (op2 == 18 && sp >= 1) { // drop
                    --sp;
                } else if (op2 == 20 && sp >= 2) { // put
                    int idx = static_cast<int>(st[--sp]);
                    double val = st[--sp];
                    if (idx >= 0 && idx < 32) transient[idx] = val;
                } else if (op2 == 21 && sp >= 1) { // get
                    int idx = static_cast<int>(st[--sp]);
                    st[sp++] = (idx >= 0 && idx < 32) ? transient[idx] : 0.0;
                } else if (op2 == 22 && sp >= 4) { // ifelse: s1 s2 v1 v2 -> (v1 <= v2 ? s1 : s2)
                    double v2 = st[--sp], v1 = st[--sp], s2 = st[--sp], s1 = st[--sp];
                    st[sp++] = (v1 <= v2) ? s1 : s2;
                } else if (op2 == 23) { // random (0, 1]
                    rng_state = rng_state * 1664525u + 1013904223u;
                    if (sp < 64) st[sp++] = static_cast<double>((rng_state >> 8) + 1u) / 16777216.0;
                } else if (op2 == 24 && sp >= 2) { // mul
                    double b_ = st[--sp]; st[sp - 1] *= b_;
                } else if (op2 == 26 && sp >= 1) { // sqrt
                    st[sp - 1] = (st[sp - 1] > 0.0) ? std::sqrt(st[sp - 1]) : 0.0;
                } else if (op2 == 27 && sp >= 1 && sp < 64) { // dup
                    st[sp] = st[sp - 1]; ++sp;
                } else if (op2 == 28 && sp >= 2) { // exch
                    std::swap(st[sp - 1], st[sp - 2]);
                } else if (op2 == 29 && sp >= 1) { // index
                    int idx = static_cast<int>(st[--sp]);
                    if (idx < 0) idx = 0;
                    if (sp > 0) {
                        int pick = sp - 1 - idx;
                        if (pick < 0) pick = 0;
                        st[sp++] = st[pick];
                    }
                } else if (op2 == 30 && sp >= 2) { // roll
                    int j = static_cast<int>(st[--sp]);
                    int n = static_cast<int>(st[--sp]);
                    if (n > 1 && n <= sp) {
                        j %= n;
                        if (j < 0) j += n;
                        if (j > 0) std::rotate(st + (sp - n), st + (sp - j), st + sp);
                    }
                } else if (op2 == 35 && sp >= 13) { // flex
                    curve(st[0], st[1], st[2], st[3], st[4], st[5]);
                    curve(st[6], st[7], st[8], st[9], st[10], st[11]);
                    sp = 0;
                } else if (op2 == 34 && sp >= 7) { // hflex
                    curve(st[0], 0.0, st[1], st[2], st[3], 0.0);
                    curve(st[4], 0.0, st[5], -st[2], st[6], 0.0);
                    sp = 0;
                } else if (op2 == 36 && sp >= 9) { // hflex1
                    curve(st[0], st[1], st[2], st[3], st[4], 0.0);
                    curve(st[5], 0.0, st[6], st[7], st[8], -(st[1] + st[3] + st[7]));
                    sp = 0;
                } else if (op2 == 37 && sp >= 11) { // flex1
                    double dx = st[0] + st[2] + st[4] + st[6] + st[8];
                    double dy = st[1] + st[3] + st[5] + st[7] + st[9];
                    double d6x = (std::abs(dx) > std::abs(dy)) ? st[10] : -dx;
                    double d6y = (std::abs(dx) > std::abs(dy)) ? -dy : st[10];
                    curve(st[0], st[1], st[2], st[3], st[4], st[5]);
                    curve(st[6], st[7], st[8], st[9], d6x, d6y);
                    sp = 0;
                } else {
                    sp = 0;
                }
            }
        }
    };

    auto [off, len] = f.cff.charstrings[gid];
    run(f.cff_data.data() + off, len, 0);
    if (open) out.close();
}

// ============================================================
// Type 1 Font Parser (eexec + Type 1 Charstrings)
// ============================================================
std::vector<uint8_t> t1_decrypt(std::span<const uint8_t> in, uint16_t key, int skip) {
    std::vector<uint8_t> out;
    out.reserve(in.size());
    uint16_t r = key;
    for (size_t i = 0; i < in.size(); ++i) {
        uint8_t cipher = in[i];
        uint8_t plain = static_cast<uint8_t>(cipher ^ (r >> 8));
        r = static_cast<uint16_t>((cipher + r) * 52845u + 22719u);
        if (static_cast<int>(i) >= skip) out.push_back(plain);
    }
    return out;
}

bool parse_type1_font(Font& f, std::span<const uint8_t> raw, int len1, int len2) {
    if (raw.empty()) return false;
    std::string_view ascii(reinterpret_cast<const char*>(raw.data()),
                           len1 > 0 && static_cast<size_t>(len1) <= raw.size() ? static_cast<size_t>(len1) : raw.size());

    // Parse /FontMatrix if present
    if (auto fm = ascii.find("/FontMatrix"); fm != std::string_view::npos) {
        auto lb = ascii.find('[', fm);
        auto rb = ascii.find(']', lb);
        if (lb != std::string_view::npos && rb != std::string_view::npos) {
            pdf::Parser p(reinterpret_cast<const uint8_t*>(ascii.data() + lb + 1), rb - lb - 1, 0);
            double v[6] = {0.001, 0, 0, 0.001, 0, 0};
            for (int k = 0; k < 6; ++k) { pdf::PdfObj o; if (p.parse_obj(o)) v[k] = o.as_num(v[k]); }
            f.t1.font_matrix = {v[0], v[1], v[2], v[3], v[4], v[5]};
        }
    }
    // Parse /Encoding dup <code> /<name> put
    if (auto ep = ascii.find("/Encoding"); ep != std::string_view::npos) {
        size_t pos = ep;
        while ((pos = ascii.find("dup ", pos)) != std::string_view::npos && pos < ascii.size()) {
            pos += 4;
            pdf::Parser p(reinterpret_cast<const uint8_t*>(ascii.data() + pos), ascii.size() - pos, 0);
            pdf::PdfObj c_o, n_o;
            if (p.parse_obj(c_o) && c_o.is_int() && c_o.ival >= 0 && c_o.ival < 256 &&
                p.parse_obj(n_o) && n_o.is_name()) {
                f.t1.encoding[c_o.ival] = n_o.sval;
            }
        }
    }

    // Locate eexec encrypted section
    size_t eexec_start = 0;
    size_t eexec_len = 0;
    if (len1 > 0 && len2 > 0 && static_cast<size_t>(len1) < raw.size()) {
        eexec_start = static_cast<size_t>(len1);
        eexec_len = std::min<size_t>(static_cast<size_t>(len2), raw.size() - eexec_start);
    } else if (auto ee = ascii.find("eexec"); ee != std::string_view::npos) {
        eexec_start = ee + 5;
        while (eexec_start < raw.size() && (raw[eexec_start] == ' ' || raw[eexec_start] == '\r' || raw[eexec_start] == '\n')) ++eexec_start;
        eexec_len = raw.size() - eexec_start;
    } else {
        return false;
    }

    // Check if ASCII hex encoded eexec
    std::vector<uint8_t> bin;
    bool is_hex = true;
    for (size_t i = 0; i < std::min<size_t>(8, eexec_len); ++i) {
        uint8_t c = raw[eexec_start + i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F') || c <= ' ')) {
            is_hex = false; break;
        }
    }
    std::span<const uint8_t> enc_span;
    if (is_hex) {
        filters::decode_ascii_hex(raw.subspan(eexec_start, eexec_len), bin, 16ULL * 1024 * 1024);
        enc_span = bin;
    } else {
        enc_span = raw.subspan(eexec_start, eexec_len);
    }

    auto dec = t1_decrypt(enc_span, 55665u, 4);
    std::string_view ds(reinterpret_cast<const char*>(dec.data()), dec.size());

    // Check /lenIV
    if (auto li = ds.find("/lenIV"); li != std::string_view::npos) {
        pdf::Parser p(dec.data() + li + 6, dec.size() - (li + 6), 0);
        pdf::PdfObj o;
        if (p.parse_obj(o) && o.is_int()) f.t1.len_iv = std::clamp<int>(static_cast<int>(o.ival), 0, 16);
    }

    // Parse /Subrs
    if (auto sp = ds.find("/Subrs"); sp != std::string_view::npos) {
        size_t pos = sp + 6;
        size_t end_subrs = ds.find("/CharStrings", pos);
        if (end_subrs == std::string_view::npos) end_subrs = dec.size();
        while (pos < end_subrs) {
            auto dp = ds.find("dup ", pos);
            if (dp == std::string_view::npos || dp >= end_subrs) break;
            pos = dp + 4;
            pdf::Parser p(dec.data(), end_subrs, pos);
            pdf::PdfObj idx_o, len_o;
            if (!p.parse_obj(idx_o) || !idx_o.is_int() || !p.parse_obj(len_o) || !len_o.is_int()) continue;
            std::string rd = p.parse_token(); // RD or -|
            size_t bstart = p.pos() + 1;
            int64_t blen = len_o.ival;
            if (idx_o.ival >= 0 && idx_o.ival < 16384 && blen > 0 && bstart + static_cast<size_t>(blen) <= end_subrs) {
                if (static_cast<size_t>(idx_o.ival) >= f.t1.subrs.size()) {
                    f.t1.subrs.resize(static_cast<size_t>(idx_o.ival) + 1);
                }
                f.t1.subrs[idx_o.ival] = t1_decrypt(std::span<const uint8_t>(dec.data() + bstart, static_cast<size_t>(blen)),
                                                    4330u, f.t1.len_iv);
                pos = bstart + static_cast<size_t>(blen);
            }
        }
    }

    // Parse /CharStrings
    if (auto cp = ds.find("/CharStrings"); cp != std::string_view::npos) {
        size_t pos = cp + 12;
        while (pos < dec.size()) {
            while (pos < dec.size() && dec[pos] != '/') ++pos;
            if (pos >= dec.size()) break;
            pdf::Parser p(dec.data(), dec.size(), pos);
            pdf::PdfObj name_o, len_o;
            if (!p.parse_obj(name_o) || !name_o.is_name()) { ++pos; continue; }
            if (!p.parse_obj(len_o) || !len_o.is_int()) { pos = p.pos(); continue; }
            std::string rd = p.parse_token(); // RD or -|
            size_t bstart = p.pos() + 1;
            int64_t blen = len_o.ival;
            if (blen > 0 && bstart + static_cast<size_t>(blen) <= dec.size()) {
                f.t1.charstrings[name_o.sval] = t1_decrypt(std::span<const uint8_t>(dec.data() + bstart, static_cast<size_t>(blen)),
                                                           4330u, f.t1.len_iv);
                pos = bstart + static_cast<size_t>(blen);
            } else {
                pos = p.pos();
            }
        }
    }

    f.t1.parsed = !f.t1.charstrings.empty();
    return f.t1.parsed;
}

void exec_type1_cs(const Font& f, const std::string& gname, raster::Path& out, int seac_depth = 0) {
    auto it = f.t1.charstrings.find(gname);
    if (it == f.t1.charstrings.end()) return;

    Mat xm{f.t1.font_matrix.a * 1000.0, f.t1.font_matrix.b * 1000.0,
           f.t1.font_matrix.c * 1000.0, f.t1.font_matrix.d * 1000.0,
           f.t1.font_matrix.e * 1000.0, f.t1.font_matrix.f * 1000.0};

    double st[64];
    int sp = 0;
    double ps_st[64];
    int ps_sp = 0;
    bool in_flex = false;
    Vec2 flex_pts[16]{};
    int flex_n = 0;
    double cx = 0.0, cy = 0.0;
    double sbx = 0.0;
    bool open = false;
    int op_budget = 25000; // Strictly defeats type1_subrs 10^9 call bomb!

    auto move = [&](double dx, double dy) {
        if (in_flex) {
            cx += dx; cy += dy;
            if (flex_n < 16) flex_pts[flex_n++] = {cx, cy};
            return;
        }
        if (open) out.close();
        cx += dx; cy += dy;
        Vec2 p = xm.apply(cx, cy);
        out.move_to(p.x, p.y);
        open = true;
    };
    auto line = [&](double dx, double dy) {
        cx += dx; cy += dy;
        Vec2 p = xm.apply(cx, cy);
        out.line_to(p.x, p.y);
    };
    auto curve = [&](double dx1, double dy1, double dx2, double dy2, double dx3, double dy3) {
        double x1 = cx + dx1, y1 = cy + dy1;
        double x2 = x1 + dx2, y2 = y1 + dy2;
        double x3 = x2 + dx3, y3 = y2 + dy3;
        cx = x3; cy = y3;
        Vec2 p1 = xm.apply(x1, y1), p2 = xm.apply(x2, y2), p3 = xm.apply(x3, y3);
        out.cubic_to(p1.x, p1.y, p2.x, p2.y, p3.x, p3.y);
    };

    std::function<void(const std::vector<uint8_t>&, int)> run = [&](const std::vector<uint8_t>& cs, int depth) {
        if (depth > 16 || op_budget <= 0) return;
        const uint8_t* p = cs.data();
        size_t len = cs.size();
        size_t i = 0;
        while (i < len && op_budget-- > 0) {
            uint8_t b = p[i++];
            if (b >= 32) {
                double v = 0.0;
                if (b <= 246) v = static_cast<double>(static_cast<int>(b) - 139);
                else if (b <= 250 && i < len) v = static_cast<double>((static_cast<int>(b) - 247) * 256 + p[i++] + 108);
                else if (b <= 254 && i < len) v = static_cast<double>(-(static_cast<int>(b) - 251) * 256 - p[i++] - 108);
                else if (b == 255 && i + 4 <= len) {
                    v = static_cast<double>(static_cast<int32_t>(u32be(p + i))); i += 4;
                }
                if (sp < 64) st[sp++] = v;
            } else if (b == 13) { // hsbw
                if (sp >= 2) { sbx = st[0]; cx = st[0]; cy = 0.0; }
                sp = 0;
            } else if (b == 4) { if (sp >= 1) move(0.0, st[0]); sp = 0; }
            else if (b == 22) { if (sp >= 1) move(st[0], 0.0); sp = 0; }
            else if (b == 21) { if (sp >= 2) move(st[0], st[1]); sp = 0; }
            else if (b == 5) { if (sp >= 2) line(st[0], st[1]); sp = 0; }
            else if (b == 6) { if (sp >= 1) line(st[0], 0.0); sp = 0; }
            else if (b == 7) { if (sp >= 1) line(0.0, st[0]); sp = 0; }
            else if (b == 8) { if (sp >= 6) curve(st[0], st[1], st[2], st[3], st[4], st[5]); sp = 0; }
            else if (b == 30) { if (sp >= 4) curve(0.0, st[0], st[1], st[2], st[3], 0.0); sp = 0; }
            else if (b == 31) { if (sp >= 4) curve(st[0], 0.0, st[1], st[2], 0.0, st[3]); sp = 0; }
            else if (b == 9) { if (open) { out.close(); open = false; } sp = 0; }
            else if (b == 10 && sp >= 1) {
                int idx = static_cast<int>(st[--sp]);
                if (idx >= 0 && static_cast<size_t>(idx) < f.t1.subrs.size()) run(f.t1.subrs[idx], depth + 1);
            } else if (b == 11) { return; }
            else if (b == 14) { if (open) out.close(); return; }
            else if (b == 12 && i < len) {
                uint8_t op2 = p[i++];
                if (op2 == 6 && sp >= 5 && seac_depth == 0) { // seac (allowed inside subrs too!): asb adx ady bchar achar
                    double asb = st[sp - 5], adx = st[sp - 4], ady = st[sp - 3];
                    uint8_t bcode = static_cast<uint8_t>(std::clamp<int>(static_cast<int>(st[sp - 2]), 0, 255));
                    uint8_t acode = static_cast<uint8_t>(std::clamp<int>(static_cast<int>(st[sp - 1]), 0, 255));
                    std::string bname(standard_encoding_name(bcode));
                    std::string aname(standard_encoding_name(acode));
                    if (!bname.empty() && bname != gname && f.t1.charstrings.contains(bname)) {
                        exec_type1_cs(f, bname, out, seac_depth + 1);
                    }
                    if (!aname.empty() && aname != gname && f.t1.charstrings.contains(aname)) {
                        raster::Path acc;
                        exec_type1_cs(f, aname, acc, seac_depth + 1);
                        Vec2 sh = xm.apply_vec(adx + sbx - asb, ady);
                        out.append(acc, Mat::translate(sh.x, sh.y));
                    }
                    return;
                } else if (op2 == 7 && sp >= 4) { sbx = st[0]; cx = st[0]; cy = st[1]; sp = 0; } // sbw
                else if (op2 == 12 && sp >= 2) { // div
                    double b_ = st[--sp], a_ = st[--sp];
                    st[sp++] = (b_ != 0.0) ? (a_ / b_) : 0.0;
                } else if (op2 == 16 && sp >= 2) { // callothersubr: arg1..argN N othersubr#
                    int osn = static_cast<int>(st[--sp]);
                    double dn = st[--sp];
                    int n = (std::isfinite(dn) && dn >= 0.0 && dn <= static_cast<double>(sp)) ? static_cast<int>(dn) : 0;
                    double args[32]{};
                    int take = std::min(n, 32);
                    for (int k = 0; k < n && sp > 0; ++k) {
                        double v = st[--sp];
                        if (k < take) args[k] = v;
                    }
                    if (osn == 1) {
                        in_flex = true;
                        flex_n = 0;
                    } else if (osn == 2) {
                        // Flex point marker
                    } else if (osn == 0) {
                        in_flex = false;
                        if (flex_n >= 7) {
                            Vec2 p1 = xm.apply(flex_pts[1].x, flex_pts[1].y);
                            Vec2 p2 = xm.apply(flex_pts[2].x, flex_pts[2].y);
                            Vec2 p3 = xm.apply(flex_pts[3].x, flex_pts[3].y);
                            Vec2 p4 = xm.apply(flex_pts[4].x, flex_pts[4].y);
                            Vec2 p5 = xm.apply(flex_pts[5].x, flex_pts[5].y);
                            Vec2 p6 = xm.apply(flex_pts[6].x, flex_pts[6].y);
                            out.cubic_to(p1.x, p1.y, p2.x, p2.y, p3.x, p3.y);
                            out.cubic_to(p4.x, p4.y, p5.x, p5.y, p6.x, p6.y);
                            cx = flex_pts[6].x;
                            cy = flex_pts[6].y;
                        }
                        if (take >= 2) {
                            if (ps_sp < 64) ps_st[ps_sp++] = args[0];
                            if (ps_sp < 64) ps_st[ps_sp++] = args[1];
                        }
                    } else if (osn == 3) {
                        if (take >= 1 && ps_sp < 64) ps_st[ps_sp++] = args[0];
                    } else {
                        for (int k = 0; k < take && ps_sp < 64; ++k) ps_st[ps_sp++] = args[k];
                    }
                } else if (op2 == 17) { // pop
                    if (ps_sp > 0 && sp < 64) st[sp++] = ps_st[--ps_sp];
                } else if (op2 == 33 && sp >= 2) { cx = st[0]; cy = st[1]; sp = 0; } // setcurrentpoint
                else sp = 0;
            } else {
                sp = 0;
            }
        }
    };

    run(it->second, 0);
    if (open) out.close();
}

// Parse full ISO 32000-1 §9.7.6 CMap stream into interval-native CMapTable (with codespace, notdef, usecmap!)
std::shared_ptr<CMapTable> parse_cmap_table(pdf::Document& doc, const pdf::PdfObj& cmap_stream_obj, int depth = 0) {
    if (depth > 8 || !cmap_stream_obj.is_stream()) return nullptr;
    auto dec = doc.decode_stream(*cmap_stream_obj.stream, false, 16ULL * 1024 * 1024);
    if (!dec.ok) return nullptr;

    auto tbl = std::make_shared<CMapTable>();

    if (const pdf::PdfObj* wm = cmap_stream_obj.dict_get("WMode")) {
        if (doc.resolve(*wm).as_int(0) == 1) tbl->vertical = true;
    }
    if (const pdf::PdfObj* uc = cmap_stream_obj.dict_get("UseCMap")) {
        pdf::PdfObj ruc = doc.resolve(*uc);
        if (ruc.is_name()) {
            tbl->parent = get_predefined_cmap(ruc.sval);
        } else if (ruc.is_stream()) {
            tbl->parent = parse_cmap_table(doc, ruc, depth + 1);
        }
    }

    auto hex_to_u32 = [](const std::string& s) -> uint32_t {
        uint32_t v = 0;
        for (unsigned char c : s) v = (v << 8) | c;
        return v;
    };

    pdf::Parser p(dec.data.data(), dec.data.size(), 0);
    std::string last_name;
    constexpr size_t MAX_RANGES = 262144;

    while (!p.eof()) {
        p.skip_ws();
        if (p.eof()) break;
        if (p.peek() == '/') {
            pdf::PdfObj nm;
            if (p.parse_obj(nm) && nm.is_name()) {
                last_name = nm.sval;
                if (last_name == "WMode") {
                    pdf::PdfObj wv;
                    if (p.parse_obj(wv) && wv.is_int() && wv.ival == 1) tbl->vertical = true;
                }
            }
            continue;
        }
        std::string tok = p.parse_token();
        if (tok.empty()) {
            pdf::PdfObj dummy;
            if (!p.parse_obj(dummy)) break;
            continue;
        }
        if (tok == "usecmap" && !last_name.empty()) {
            if (!tbl->parent) tbl->parent = get_predefined_cmap(last_name);
        } else if (tok == "begincodespacerange") {
            while (!p.eof()) {
                p.skip_ws();
                if (p.peek() == 'e') { p.parse_token(); break; }
                pdf::PdfObj lo, hi;
                if (!p.parse_obj(lo) || !p.parse_obj(hi)) break;
                if (lo.is_string() && hi.is_string() && !lo.sval.empty() && lo.sval.size() <= 4 && lo.sval.size() == hi.sval.size()) {
                    CodespaceRange r;
                    r.len = static_cast<uint8_t>(lo.sval.size());
                    for (uint8_t k = 0; k < r.len; ++k) {
                        r.lo[k] = static_cast<uint8_t>(lo.sval[k]);
                        r.hi[k] = static_cast<uint8_t>(hi.sval[k]);
                    }
                    if (tbl->codespaces.size() < 4096) tbl->codespaces.push_back(r);
                }
            }
        } else if (tok == "begincidchar") {
            while (!p.eof() && tbl->cid_ranges.size() < MAX_RANGES) {
                p.skip_ws();
                if (p.peek() == 'e') { p.parse_token(); break; }
                pdf::PdfObj src, val;
                if (!p.parse_obj(src) || !p.parse_obj(val)) break;
                if (src.is_string() && !src.sval.empty() && src.sval.size() <= 4) {
                    uint32_t sc = hex_to_u32(src.sval);
                    uint32_t cid = static_cast<uint32_t>(val.as_int(0));
                    tbl->cid_ranges.push_back({static_cast<uint8_t>(src.sval.size()), sc, sc, cid});
                }
            }
        } else if (tok == "begincidrange") {
            while (!p.eof() && tbl->cid_ranges.size() < MAX_RANGES) {
                p.skip_ws();
                if (p.peek() == 'e') { p.parse_token(); break; }
                pdf::PdfObj lo, hi, val;
                if (!p.parse_obj(lo) || !p.parse_obj(hi) || !p.parse_obj(val)) break;
                if (lo.is_string() && hi.is_string() && !lo.sval.empty() && lo.sval.size() <= 4 && lo.sval.size() == hi.sval.size()) {
                    uint32_t c0 = hex_to_u32(lo.sval);
                    uint32_t c1 = hex_to_u32(hi.sval);
                    if (c1 >= c0) {
                        uint32_t cid0 = static_cast<uint32_t>(val.as_int(0));
                        tbl->cid_ranges.push_back({static_cast<uint8_t>(lo.sval.size()), c0, c1, cid0});
                    }
                }
            }
        } else if (tok == "beginnotdefchar") {
            while (!p.eof() && tbl->notdef_ranges.size() < MAX_RANGES) {
                p.skip_ws();
                if (p.peek() == 'e') { p.parse_token(); break; }
                pdf::PdfObj src, val;
                if (!p.parse_obj(src) || !p.parse_obj(val)) break;
                if (src.is_string() && !src.sval.empty() && src.sval.size() <= 4) {
                    uint32_t sc = hex_to_u32(src.sval);
                    uint32_t cid = static_cast<uint32_t>(val.as_int(0));
                    tbl->notdef_ranges.push_back({static_cast<uint8_t>(src.sval.size()), sc, sc, cid});
                }
            }
        } else if (tok == "beginnotdefrange") {
            while (!p.eof() && tbl->notdef_ranges.size() < MAX_RANGES) {
                p.skip_ws();
                if (p.peek() == 'e') { p.parse_token(); break; }
                pdf::PdfObj lo, hi, val;
                if (!p.parse_obj(lo) || !p.parse_obj(hi) || !p.parse_obj(val)) break;
                if (lo.is_string() && hi.is_string() && !lo.sval.empty() && lo.sval.size() <= 4 && lo.sval.size() == hi.sval.size()) {
                    uint32_t c0 = hex_to_u32(lo.sval);
                    uint32_t c1 = hex_to_u32(hi.sval);
                    if (c1 >= c0) {
                        uint32_t cid = static_cast<uint32_t>(val.as_int(0));
                        tbl->notdef_ranges.push_back({static_cast<uint8_t>(lo.sval.size()), c0, c1, cid});
                    }
                }
            }
        }
    }
    if (!tbl->vertical && tbl->parent && tbl->parent->vertical) tbl->vertical = true;
    tbl->finalize();
    return tbl;
}

// Parse ToUnicode CMap stream (bounded against tounicode_rango 4.3B code bombs!)
void parse_cmap_stream(std::span<const uint8_t> data,
                       std::unordered_map<uint32_t, uint32_t>& dst,
                       bool& two_byte) {
    pdf::Parser p(data.data(), data.size(), 0);
    auto hex_to_u32 = [](const std::string& s) -> uint32_t {
        uint32_t v = 0;
        for (unsigned char c : s) v = (v << 8) | c;
        return v;
    };

    int total_entries = 0;
    constexpr int MAX_CMAP_ENTRIES = 131072;

    while (!p.eof() && total_entries < MAX_CMAP_ENTRIES) {
        std::string tok = p.parse_token();
        if (tok.empty()) {
            pdf::PdfObj dummy;
            if (!p.parse_obj(dummy)) break;
            continue;
        }
        if (tok == "begincodespacerange") {
            while (!p.eof()) {
                p.skip_ws();
                if (p.peek() == 'e') { p.parse_token(); break; }
                pdf::PdfObj lo, hi;
                if (!p.parse_obj(lo) || !p.parse_obj(hi)) break;
                if (lo.is_string() && lo.sval.size() >= 2) two_byte = true;
            }
        } else if (tok == "beginbfchar" || tok == "begincidchar") {
            while (!p.eof() && total_entries < MAX_CMAP_ENTRIES) {
                p.skip_ws();
                if (p.peek() == 'e') { p.parse_token(); break; }
                pdf::PdfObj src, val;
                if (!p.parse_obj(src) || !p.parse_obj(val)) break;
                if (src.is_string()) {
                    if (src.sval.size() >= 2) two_byte = true;
                    uint32_t sc = hex_to_u32(src.sval);
                    uint32_t dv = val.is_string() ? hex_to_u32(val.sval) : static_cast<uint32_t>(val.as_int(0));
                    dst[sc] = dv;
                    ++total_entries;
                }
            }
        } else if (tok == "beginbfrange" || tok == "begincidrange") {
            while (!p.eof() && total_entries < MAX_CMAP_ENTRIES) {
                p.skip_ws();
                if (p.peek() == 'e') { p.parse_token(); break; }
                pdf::PdfObj lo, hi, val;
                if (!p.parse_obj(lo) || !p.parse_obj(hi) || !p.parse_obj(val)) break;
                if (!lo.is_string() || !hi.is_string()) continue;
                if (lo.sval.size() >= 2) two_byte = true;
                uint32_t c0 = hex_to_u32(lo.sval);
                uint32_t c1 = hex_to_u32(hi.sval);
                if (c1 < c0) continue;
                // Strictly bound range span to defeat tounicode_rango!
                uint32_t span = std::min<uint32_t>(c1 - c0 + 1, 65536u);
                if (val.is_array()) {
                    for (uint32_t k = 0; k < span && k < val.arr->size() && total_entries < MAX_CMAP_ENTRIES; ++k) {
                        const auto& el = (*val.arr)[k];
                        dst[c0 + k] = el.is_string() ? hex_to_u32(el.sval) : static_cast<uint32_t>(el.as_int(0));
                        ++total_entries;
                    }
                } else {
                    uint32_t base = val.is_string() ? hex_to_u32(val.sval) : static_cast<uint32_t>(val.as_int(0));
                    for (uint32_t k = 0; k < span && total_entries < MAX_CMAP_ENTRIES; ++k) {
                        dst[c0 + k] = base + k;
                        ++total_entries;
                    }
                }
            }
        }
    }
}

// ============================================================
// Built-in Compact Vector Outline Font (for Standard 14 fallback)
// Clean stroked vector glyphs converted into filled paths in 1000-unit em space
// ============================================================
void add_stroke_seg(raster::Path& p, double x0, double y0, double x1, double y1, double half_w) {
    double dx = x1 - x0, dy = y1 - y0;
    double len = std::hypot(dx, dy);
    if (len < 1e-6) {
        p.add_rect(x0 - half_w, y0 - half_w, 2.0 * half_w, 2.0 * half_w);
        return;
    }
    double nx = -dy / len * half_w, ny = dx / len * half_w;
    double ex = dx / len * (half_w * 0.35), ey = dy / len * (half_w * 0.35);
    p.move_to(x0 - ex + nx, y0 - ey + ny);
    p.line_to(x1 + ex + nx, y1 + ey + ny);
    p.line_to(x1 + ex - nx, y1 + ey - ny);
    p.line_to(x0 - ex - nx, y0 - ey - ny);
    p.close();
}

} // namespace

uint32_t glyph_name_to_unicode(std::string_view name) noexcept {
    return agl_name_to_unicode(name);
}

GlyphOutline builtin_glyph_for_unicode(uint32_t cp, bool monospace, bool bold) {
    GlyphOutline g;
    g.valid = true;
    g.advance_x = monospace ? 600.0 : 556.0;
    if (cp == ' ' || cp == 0xA0) { g.advance_x = monospace ? 600.0 : 278.0; return g; }

    // Fold common accented Latin characters to base letter for crisp fallback
    uint32_t base = cp;
    if (cp >= 0xC0 && cp <= 0xC5) base = 'A';
    else if (cp >= 0xC8 && cp <= 0xCB) base = 'E';
    else if (cp >= 0xCC && cp <= 0xCF) base = 'I';
    else if (cp == 0xD1) base = 'N';
    else if (cp >= 0xD2 && cp <= 0xD6) base = 'O';
    else if (cp >= 0xD9 && cp <= 0xDC) base = 'U';
    else if (cp >= 0xE0 && cp <= 0xE5) base = 'a';
    else if (cp >= 0xE8 && cp <= 0xEB) base = 'e';
    else if (cp >= 0xEC && cp <= 0xEF) base = 'i';
    else if (cp == 0xF1) base = 'n';
    else if (cp >= 0xF2 && cp <= 0xF6) base = 'o';
    else if (cp >= 0xF9 && cp <= 0xFC) base = 'u';

    double hw = bold ? 70.0 : 40.0;
    auto S = [&](double x0, double y0, double x1, double y1) { add_stroke_seg(g.path, x0, y0, x1, y1, hw); };
    auto box = [&](double x0, double y0, double x1, double y1) {
        S(x0, y0, x1, y0); S(x1, y0, x1, y1); S(x1, y1, x0, y1); S(x0, y1, x0, y0);
    };

    switch (base) {
    case 'A': g.advance_x = 667; S(80,0, 333,718); S(333,718, 587,0); S(175,240, 492,240); break;
    case 'B': g.advance_x = 667; S(100,0, 100,718); S(100,718, 460,718); S(460,718, 540,620); S(540,620, 460,380); S(100,380, 460,380); S(460,380, 560,260); S(560,260, 480,0); S(100,0, 480,0); break;
    case 'C': g.advance_x = 722; S(600,600, 460,718); S(460,718, 240,718); S(240,718, 100,560); S(100,560, 100,160); S(100,160, 240,0); S(240,0, 460,0); S(460,0, 600,120); break;
    case 'D': g.advance_x = 722; S(100,0, 100,718); S(100,718, 420,718); S(420,718, 600,540); S(600,540, 600,180); S(600,180, 420,0); S(420,0, 100,0); break;
    case 'E': g.advance_x = 667; S(100,0, 100,718); S(100,718, 560,718); S(100,370, 490,370); S(100,0, 570,0); break;
    case 'F': g.advance_x = 611; S(100,0, 100,718); S(100,718, 540,718); S(100,370, 470,370); break;
    case 'G': g.advance_x = 778; S(620,600, 460,718); S(460,718, 240,718); S(240,718, 100,560); S(100,560, 100,160); S(100,160, 240,0); S(240,0, 560,0); S(560,0, 620,160); S(620,160, 620,340); S(620,340, 380,340); break;
    case 'H': g.advance_x = 722; S(100,0, 100,718); S(620,0, 620,718); S(100,370, 620,370); break;
    case 'I': g.advance_x = 278; S(139,0, 139,718); break;
    case 'J': g.advance_x = 500; S(380,718, 380,140); S(380,140, 260,0); S(260,0, 120,0); S(120,0, 80,120); break;
    case 'K': g.advance_x = 667; S(100,0, 100,718); S(580,718, 120,340); S(240,420, 590,0); break;
    case 'L': g.advance_x = 556; S(100,718, 100,0); S(100,0, 500,0); break;
    case 'M': g.advance_x = 833; S(90,0, 90,718); S(90,718, 416,120); S(416,120, 743,718); S(743,718, 743,0); break;
    case 'N': g.advance_x = 722; S(100,0, 100,718); S(100,718, 620,0); S(620,0, 620,718); break;
    case 'O': g.advance_x = 778; box(100, 0, 678, 718); break;
    case 'P': g.advance_x = 667; S(100,0, 100,718); S(100,718, 460,718); S(460,718, 560,600); S(560,600, 560,460); S(560,460, 460,350); S(460,350, 100,350); break;
    case 'Q': g.advance_x = 778; box(100, 0, 678, 718); S(460,180, 700,-60); break;
    case 'R': g.advance_x = 722; S(100,0, 100,718); S(100,718, 460,718); S(460,718, 560,600); S(560,600, 560,460); S(560,460, 460,360); S(460,360, 100,360); S(420,360, 600,0); break;
    case 'S': g.advance_x = 667; S(560,620, 440,718); S(440,718, 220,718); S(220,718, 100,600); S(100,600, 100,480); S(100,480, 220,390); S(220,390, 460,330); S(460,330, 580,220); S(580,220, 580,100); S(580,100, 440,0); S(440,0, 200,0); S(200,0, 90,100); break;
    case 'T': g.advance_x = 611; S(40,718, 571,718); S(305,718, 305,0); break;
    case 'U': g.advance_x = 722; S(100,718, 100,160); S(100,160, 240,0); S(240,0, 480,0); S(480,0, 620,160); S(620,160, 620,718); break;
    case 'V': g.advance_x = 667; S(70,718, 333,0); S(333,0, 597,718); break;
    case 'W': g.advance_x = 944; S(60,718, 240,0); S(240,0, 472,560); S(472,560, 704,0); S(704,0, 884,718); break;
    case 'X': g.advance_x = 667; S(80,718, 587,0); S(587,718, 80,0); break;
    case 'Y': g.advance_x = 667; S(80,718, 333,360); S(587,718, 333,360); S(333,360, 333,0); break;
    case 'Z': g.advance_x = 611; S(70,718, 541,718); S(541,718, 70,0); S(70,0, 541,0); break;
    case 'a': g.advance_x = 556; S(100,440, 220,523); S(220,523, 420,523); S(420,523, 460,420); S(460,420, 460,0); S(460,260, 160,260); S(160,260, 80,160); S(80,160, 140,0); S(140,0, 460,0); break;
    case 'b': g.advance_x = 556; S(90,718, 90,0); box(90, 0, 470, 523); break;
    case 'c': g.advance_x = 500; S(440,420, 340,523); S(340,523, 180,523); S(180,523, 80,400); S(80,400, 80,120); S(80,120, 180,0); S(180,0, 340,0); S(340,0, 440,100); break;
    case 'd': g.advance_x = 556; S(466,718, 466,0); box(86, 0, 466, 523); break;
    case 'e': g.advance_x = 556; S(80,260, 476,260); S(476,260, 476,400); S(476,400, 360,523); S(360,523, 180,523); S(180,523, 80,400); S(80,400, 80,120); S(80,120, 180,0); S(180,0, 440,0); break;
    case 'f': g.advance_x = 278; S(150,0, 150,640); S(150,640, 230,718); S(60,480, 240,480); break;
    case 'g': g.advance_x = 556; box(86, 80, 466, 523); S(466,523, 466,-160); S(466,-160, 340,-210); S(340,-210, 120,-210); break;
    case 'h': g.advance_x = 556; S(90,718, 90,0); S(90,420, 220,523); S(220,523, 400,523); S(400,523, 466,420); S(466,420, 466,0); break;
    case 'i': g.advance_x = 222; S(111,0, 111,500); S(111,640, 111,680); break;
    case 'j': g.advance_x = 222; S(130,500, 130,-160); S(130,-160, 50,-210); S(130,640, 130,680); break;
    case 'k': g.advance_x = 500; S(90,718, 90,0); S(440,523, 110,240); S(220,330, 450,0); break;
    case 'l': g.advance_x = 222; S(111,0, 111,718); break;
    case 'm': g.advance_x = 833; S(80,523, 80,0); S(80,440, 220,523); S(220,523, 380,523); S(380,523, 416,420); S(416,420, 416,0); S(416,440, 560,523); S(560,523, 710,523); S(710,523, 753,420); S(753,420, 753,0); break;
    case 'n': g.advance_x = 556; S(90,523, 90,0); S(90,420, 220,523); S(220,523, 400,523); S(400,523, 466,420); S(466,420, 466,0); break;
    case 'o': g.advance_x = 556; box(86, 0, 470, 523); break;
    case 'p': g.advance_x = 556; S(90,523, 90,-210); box(90, 0, 470, 523); break;
    case 'q': g.advance_x = 556; S(466,523, 466,-210); box(86, 0, 466, 523); break;
    case 'r': g.advance_x = 333; S(90,523, 90,0); S(90,400, 200,523); S(200,523, 290,523); break;
    case 's': g.advance_x = 500; S(430,440, 340,523); S(340,523, 160,523); S(160,523, 80,430); S(80,430, 80,340); S(80,340, 420,220); S(420,220, 420,100); S(420,100, 320,0); S(320,0, 140,0); S(140,0, 70,80); break;
    case 't': g.advance_x = 278; S(140,680, 140,60); S(140,60, 220,0); S(50,500, 240,500); break;
    case 'u': g.advance_x = 556; S(90,523, 90,100); S(90,100, 200,0); S(200,0, 380,0); S(380,0, 466,100); S(466,523, 466,0); break;
    case 'v': g.advance_x = 500; S(50,523, 250,0); S(250,0, 450,523); break;
    case 'w': g.advance_x = 722; S(50,523, 180,0); S(180,0, 361,420); S(361,420, 542,0); S(542,0, 672,523); break;
    case 'x': g.advance_x = 500; S(60,523, 440,0); S(440,523, 60,0); break;
    case 'y': g.advance_x = 500; S(50,523, 250,0); S(450,523, 160,-210); break;
    case 'z': g.advance_x = 500; S(70,523, 430,523); S(430,523, 70,0); S(70,0, 430,0); break;
    case '0': g.advance_x = 556; box(90, 0, 466, 718); S(110,120, 446,600); break;
    case '1': g.advance_x = 556; S(280,0, 280,718); S(280,718, 130,560); S(120,0, 440,0); break;
    case '2': g.advance_x = 556; S(90,560, 200,718); S(200,718, 380,718); S(380,718, 466,580); S(466,580, 466,440); S(466,440, 90,0); S(90,0, 466,0); break;
    case '3': g.advance_x = 556; S(90,620, 200,718); S(200,718, 380,718); S(380,718, 466,600); S(466,600, 466,440); S(466,440, 260,370); S(260,370, 466,280); S(466,280, 466,120); S(466,120, 360,0); S(360,0, 180,0); S(180,0, 80,100); break;
    case '4': g.advance_x = 556; S(390,0, 390,718); S(390,718, 70,220); S(70,220, 490,220); break;
    case '5': g.advance_x = 556; S(450,718, 120,718); S(120,718, 100,400); S(100,400, 380,440); S(380,440, 470,320); S(470,320, 470,120); S(470,120, 360,0); S(360,0, 160,0); S(160,0, 80,100); break;
    case '6': g.advance_x = 556; S(440,640, 340,718); S(340,718, 180,718); S(180,718, 90,560); S(90,560, 90,120); box(90, 0, 466, 380); break;
    case '7': g.advance_x = 556; S(80,718, 480,718); S(480,718, 220,0); break;
    case '8': g.advance_x = 556; box(110, 370, 446, 718); box(90, 0, 466, 370); break;
    case '9': g.advance_x = 556; box(90, 340, 466, 718); S(466,560, 466,120); S(466,120, 340,0); S(340,0, 140,0); break;
    case '.': g.advance_x = 278; S(139,0, 139,60); break;
    case ',': g.advance_x = 278; S(150,40, 100,-120); break;
    case ':': g.advance_x = 278; S(139,0, 139,60); S(139,380, 139,440); break;
    case ';': g.advance_x = 278; S(150,40, 100,-120); S(139,380, 139,440); break;
    case '-': case 0x2013: case 0x2014: case 0x2212: g.advance_x = 333; S(60,300, 273,300); break;
    case '+': g.advance_x = 584; S(90,300, 494,300); S(292,100, 292,500); break;
    case '=': g.advance_x = 584; S(90,400, 494,400); S(90,200, 494,200); break;
    case '/': g.advance_x = 278; S(40,0, 238,718); break;
    case '(': g.advance_x = 333; S(260,718, 120,460); S(120,460, 120,240); S(120,240, 260,-60); break;
    case ')': g.advance_x = 333; S(73,718, 213,460); S(213,460, 213,240); S(213,240, 73,-60); break;
    case '[': g.advance_x = 278; S(220,718, 90,718); S(90,718, 90,-60); S(90,-60, 220,-60); break;
    case ']': g.advance_x = 278; S(58,718, 188,718); S(188,718, 188,-60); S(188,-60, 58,-60); break;
    case '!': g.advance_x = 278; S(139,718, 139,200); S(139,0, 139,60); break;
    case '?': g.advance_x = 556; S(100,580, 200,718); S(200,718, 380,718); S(380,718, 460,580); S(460,580, 280,360); S(280,360, 280,220); S(280,0, 280,60); break;
    case '%': g.advance_x = 889; box(100,480, 260,680); box(620,20, 780,220); S(180,0, 700,718); break;
    case '_': g.advance_x = 556; S(20,-80, 536,-80); break;
    case '"': g.advance_x = 355; S(110,718, 110,500); S(245,718, 245,500); break;
    case '\'': case 0x2018: case 0x2019: g.advance_x = 191; S(95,718, 95,500); break;
    default: g.advance_x = 556; box(80, 40, 476, 680); break;
    }
    if (monospace) g.advance_x = 600.0;
    return g;
}

std::vector<Font::DecodedChar> Font::decode_string(std::string_view s) const {
    std::vector<DecodedChar> out;
    if (kind == Kind::Type0 && cmap) {
        const uint8_t* d = reinterpret_cast<const uint8_t*>(s.data());
        size_t pos = 0;
        while (pos < s.size()) {
            uint32_t code = 0, cid = 0;
            uint8_t blen = 1;
            if (!cmap->next_code(d, s.size(), pos, code, cid, blen)) break;
            out.push_back({code, cid, blen});
        }
        return out;
    }
    if (kind == Kind::Type0 && utf16_cmap) {
        for (size_t i = 0; i + 1 < s.size(); i += 2) {
            uint32_t u1 = (static_cast<uint32_t>(static_cast<uint8_t>(s[i])) << 8) |
                          static_cast<uint8_t>(s[i + 1]);
            uint32_t cp = u1;
            uint8_t blen = 2;
            if (u1 >= 0xD800u && u1 <= 0xDBFFu && i + 3 < s.size()) {
                uint32_t u2 = (static_cast<uint32_t>(static_cast<uint8_t>(s[i + 2])) << 8) |
                              static_cast<uint8_t>(s[i + 3]);
                if (u2 >= 0xDC00u && u2 <= 0xDFFFu) {
                    cp = 0x10000u + (((u1 - 0xD800u) << 10) | (u2 - 0xDC00u));
                    i += 2;
                    blen = 4;
                }
            }
            out.push_back({u1, cp, blen});
        }
    } else if (kind == Kind::Type0 && (identity_cmap || two_byte_codes)) {
        for (size_t i = 0; i + 1 < s.size(); i += 2) {
            uint32_t code = (static_cast<uint32_t>(static_cast<uint8_t>(s[i])) << 8) |
                            static_cast<uint8_t>(s[i + 1]);
            uint32_t cid = code;
            if (!identity_cmap) {
                if (auto it = cmap_to_cid.find(code); it != cmap_to_cid.end()) cid = it->second;
            }
            out.push_back({code, cid, 2});
        }
    } else if (kind == Kind::Type0 && !cmap_to_cid.empty()) {
        for (size_t i = 0; i < s.size(); ) {
            uint32_t c1 = static_cast<uint8_t>(s[i]);
            if (auto it = cmap_to_cid.find(c1); it != cmap_to_cid.end()) {
                out.push_back({c1, it->second, 1});
                ++i;
            } else if (i + 1 < s.size()) {
                uint32_t c2 = (c1 << 8) | static_cast<uint8_t>(s[i + 1]);
                auto it2 = cmap_to_cid.find(c2);
                out.push_back({c2, it2 != cmap_to_cid.end() ? it2->second : c2, 2});
                i += 2;
            } else {
                out.push_back({c1, c1, 1});
                ++i;
            }
        }
    } else {
        out.reserve(s.size());
        for (unsigned char c : s) out.push_back({c, c, 1});
    }
    return out;
}

double Font::get_width(uint32_t code, uint32_t cid) const noexcept {
    if (kind == Kind::Type0) {
        if (auto it = cid_widths.find(cid); it != cid_widths.end()) return it->second;
        return default_width;
    }
    int idx = static_cast<int>(code) - first_char;
    if (idx >= 0 && static_cast<size_t>(idx) < widths.size()) return widths[idx];
    if (kind == Kind::Standard14) {
        std::string gname = (code < 256) ? code_to_name[code] : std::string();
        return standard14_width(base_font, code, gname);
    }
    return default_width;
}

Font::VertMetric Font::get_vmetric(uint32_t cid) const noexcept {
    if (auto it = cid_vmetrics.find(cid); it != cid_vmetrics.end()) return it->second;
    return {default_w1y, get_width(cid, cid) * 0.5, default_vy};
}

GlyphOutline Font::get_glyph(uint32_t code, uint32_t cid) const {
    GlyphOutline out;
    out.advance_x = get_width(code, cid);

    std::string gname = (code < 256) ? code_to_name[code] : std::string();
    if (gname.empty() && t1.parsed && code < 256) gname = t1.encoding[code];

    // 0. Tricky CJK stroke-assembled TrueType fonts (MingLiU/DFKai-SB/PMingLiU/BiauKai):
    // Without TrueType bytecode hinting, raw glyf outlines have un-assembled overlapping strokes.
    // When we know the Unicode codepoint and an OS CJK font provides it, prefer the clean system glyph.
    if (!tt_data.empty() && tt_glyf_len > 0 && !base_font.empty()) {
        auto contains_ci = [](std::string_view hay, std::string_view needle) noexcept {
            if (needle.size() > hay.size()) return false;
            for (size_t i = 0; i + needle.size() <= hay.size(); ++i) {
                bool ok = true;
                for (size_t j = 0; j < needle.size(); ++j) {
                    char a = hay[i + j], b = needle[j];
                    if (a >= 'A' && a <= 'Z') a = static_cast<char>(a - 'A' + 'a');
                    if (b >= 'A' && b <= 'Z') b = static_cast<char>(b - 'A' + 'a');
                    if (a != b) { ok = false; break; }
                }
                if (ok) return true;
            }
            return false;
        };
        const bool tricky = (contains_ci(base_font, "mingliu") || contains_ci(base_font, "dfkai") ||
                             contains_ci(base_font, "biaukai") || contains_ci(base_font, "huatian") ||
                             contains_ci(base_font, "dlclishu") || contains_ci(base_font, "dlcyen") ||
                             contains_ci(base_font, "dlchay") || contains_ci(base_font, "kaiu"));
        if (tricky) {
            uint32_t tcp = 0;
            if (auto it = tounicode.find(code); it != tounicode.end()) tcp = it->second;
            else if (kind == Kind::Type0 && !cid_ordering.empty() && cid > 0) tcp = cjk_cid_to_unicode(cid_ordering, cid);
            else if (utf16_cmap) tcp = cid;
            if (tcp > 0x7Fu) {
                auto sr = lookup_system_glyph(base_font, tcp, vertical);
                if (sr.found) {
                    if (sr.advance_x > 1.0 && out.advance_x > 1.0 &&
                        std::abs(sr.advance_x - out.advance_x) > 0.04 * out.advance_x) {
                        double sx = std::clamp(out.advance_x / sr.advance_x, 0.5, 2.0);
                        out.path.append(sr.path, Mat::scale(sx, 1.0));
                    } else {
                        out.path = std::move(sr.path);
                    }
                    out.valid = true;
                    return out;
                }
            }
        }
    }

    // 1. Embedded TrueType
    if (!tt_data.empty() && tt_glyf_len > 0) {
        uint16_t gid = 0;
        if (kind == Kind::Type0) {
            if (cid_to_gid_identity) {
                if (utf16_cmap) {
                    if (auto it = tt_unicode_to_gid.find(cid); it != tt_unicode_to_gid.end()) gid = it->second;
                }
                if (gid == 0) gid = static_cast<uint16_t>(cid);
            } else if (cid < cid_to_gid.size()) {
                gid = cid_to_gid[cid];
            }
        } else if (is_symbolic && !has_pdf_encoding) {
            // ISO 32000 §9.6.6.4: symbolic TrueType without PDF /Encoding uses (3,0) or (1,0) cmap directly
            if (auto it = tt_sym_to_gid.find(static_cast<uint16_t>(code)); it != tt_sym_to_gid.end()) gid = it->second;
            else if (auto it2 = tt_sym_to_gid.find(static_cast<uint16_t>(0xF000 | code)); it2 != tt_sym_to_gid.end()) gid = it2->second;
            else if (auto it3 = tt_mac_to_gid.find(static_cast<uint16_t>(code)); it3 != tt_mac_to_gid.end()) gid = it3->second;
            else if (auto it4 = tt_unicode_to_gid.find(code); it4 != tt_unicode_to_gid.end()) gid = it4->second;
        } else {
            // ISO 32000 §9.6.6.4: for non-symbolic TrueType, cmap (3,1) Unicode takes priority over post names!
            if (!gname.empty()) {
                uint32_t u = glyph_name_to_unicode(gname);
                if (u) {
                    if (auto it = tt_unicode_to_gid.find(u); it != tt_unicode_to_gid.end()) gid = it->second;
                }
            }
            if (gid == 0 && !gname.empty()) {
                if (auto it = tt_name_to_gid.find(gname); it != tt_name_to_gid.end()) gid = it->second;
            }
            if (gid == 0) {
                if (auto it = tt_sym_to_gid.find(static_cast<uint16_t>(code)); it != tt_sym_to_gid.end()) gid = it->second;
                else if (auto it2 = tt_sym_to_gid.find(static_cast<uint16_t>(0xF000 | code)); it2 != tt_sym_to_gid.end()) gid = it2->second;
                else if (auto it3 = tt_unicode_to_gid.find(code); it3 != tt_unicode_to_gid.end()) gid = it3->second;
                else if (auto it4 = tt_mac_to_gid.find(static_cast<uint16_t>(code)); it4 != tt_mac_to_gid.end()) gid = it4->second;
            }
            if (gid == 0) {
                if (auto it = tounicode.find(code); it != tounicode.end()) {
                    if (auto it2 = tt_unicode_to_gid.find(it->second); it2 != tt_unicode_to_gid.end()) gid = it2->second;
                }
            }
        }
        if (tt_num_glyphs > 1 || gid == 0) {
            double s = 1000.0 / static_cast<double>(tt_units_per_em);
            int budget = 8192;
            std::unordered_set<uint16_t> active_gids;
            if ((tt_num_glyphs > 1 || (code == 0 && cid == 0)) &&
                extract_tt_glyph(*this, gid, Mat::scale(s, s), out.path, 0, budget, active_gids)) {
                out.valid = true;
                return out;
            }
        }
    }

    // 2. Embedded CFF
    if (cff.parsed && !cff.charstrings.empty()) {
        uint16_t gid = 0;
        if (kind == Kind::Type0 || cff.is_cid) {
            if (auto it = cff.cid_to_gid.find(static_cast<uint16_t>(cid)); it != cff.cid_to_gid.end()) gid = it->second;
            else if (cid < cff.charstrings.size()) gid = static_cast<uint16_t>(cid);
        } else {
            if (!gname.empty()) {
                if (auto it = cff.name_to_gid.find(gname); it != cff.name_to_gid.end()) gid = it->second;
            }
            if (gid == 0 && gname != "space" && gname != "nbspace" && code < cff.charstrings.size()) {
                gid = static_cast<uint16_t>(code);
            }
        }
        if (cff.charstrings.size() > 1 || (code == 0 && cid == 0)) {
            exec_type2_cs(*this, gid, out.path);
            out.valid = true;
            return out;
        }
    }

    // 3. Embedded Type 1
    if (t1.parsed) {
        if (!gname.empty() && t1.charstrings.contains(gname)) {
            exec_type1_cs(*this, gname, out.path);
            out.valid = true;
            return out;
        }
    }

    // 4. Lazy mmap System Font Engine (macOS & Linux .ttf/.ttc + cmap-only Unicode fallback + synthetic diacritics)
    uint32_t cp = 0;
    if (auto it = tounicode.find(code); it != tounicode.end() && it->second != 0) cp = it->second;
    if (cp == 0 && kind == Kind::Type0 && !cid_ordering.empty() && cid > 0) cp = cjk_cid_to_unicode(cid_ordering, cid);
    if (cp == 0 && utf16_cmap) cp = cid;
    if (cp == 0 && !gname.empty()) cp = glyph_name_to_unicode(gname);
    if (cp == 0) cp = (kind == Kind::Type0 && cid > 0x7Fu) ? cid : code;

    if (cp != 0) {
        auto sr = lookup_system_glyph(base_font, cp, vertical);
        if (sr.found) {
            if (widths.empty() && cid_widths.empty() && !is_standard14_name(base_font)) {
                out.advance_x = sr.advance_x;
                out.path = std::move(sr.path);
            } else if (sr.advance_x > 1.0 && out.advance_x > 1.0 &&
                       std::abs(sr.advance_x - out.advance_x) > 0.04 * out.advance_x) {
                // Fit substitute glyph horizontally to exact PDF/Standard-14 advance metric (clamped to avoid distortion)
                double sx = std::clamp(out.advance_x / sr.advance_x, 0.5, 2.0);
                out.path.append(sr.path, Mat::scale(sx, 1.0));
            } else {
                out.path = std::move(sr.path);
            }
            out.valid = true;
            return out;
        }
    }

    // 5. Built-in vector stick-figure fallback (only if system lacks all fonts for cp)
    bool mono = (base_font.contains("Courier"));
    bool bold = (base_font.contains("Bold"));
    auto bg = builtin_glyph_for_unicode(cp, mono, bold);
    if (!widths.empty() || !cid_widths.empty()) bg.advance_x = out.advance_x;
    return bg;
}

std::shared_ptr<Font> parse_font(pdf::Document& doc, const pdf::PdfObj& font_obj) {
    pdf::PdfObj obj = doc.resolve(font_obj);
    if (!obj.is_dict()) return nullptr;

    auto f = std::make_shared<Font>();
    pdf::PdfObj sub = doc.dict_get_resolved(obj, "Subtype");
    std::string subtype = sub.is_name() ? sub.sval : "";
    pdf::PdfObj bf = doc.dict_get_resolved(obj, "BaseFont");
    if (bf.is_name()) f->base_font = bf.sval;

    // Default built-in encoding per ISO 32000-1 §9.6.6
    if (f->base_font == "Symbol" || f->base_font.ends_with("+Symbol")) {
        init_symbol_encoding(f->code_to_name);
    } else if (f->base_font == "ZapfDingbats" || f->base_font.ends_with("+ZapfDingbats")) {
        init_zapfdingbats_encoding(f->code_to_name);
    } else if (subtype == "Type1" || subtype == "MMType1") {
        init_standard_encoding(f->code_to_name);
    } else {
        init_winansi_encoding(f->code_to_name);
    }

    auto apply_named_encoding = [&](std::string_view nm) {
        if (nm == "WinAnsiEncoding") init_winansi_encoding(f->code_to_name);
        else if (nm == "MacRomanEncoding") init_macroman_encoding(f->code_to_name);
        else if (nm == "StandardEncoding") init_standard_encoding(f->code_to_name);
        else if (nm == "Identity-H") {
            f->identity_cmap = true; f->two_byte_codes = true;
            f->cmap = get_predefined_cmap(nm);
        } else if (nm == "Identity-V") {
            f->identity_cmap = true; f->two_byte_codes = true; f->vertical = true;
            f->cmap = get_predefined_cmap(nm);
        } else if (auto pre = get_predefined_cmap(nm)) {
            f->cmap = std::move(pre);
            f->vertical = f->cmap->vertical;
        } else if (nm.contains("UTF16") || nm.contains("UCS2")) {
            f->utf16_cmap = true;
            f->two_byte_codes = true;
            if (nm.ends_with("-V")) f->vertical = true;
        } else if (nm.ends_with("-H") || nm.ends_with("-V")) {
            f->two_byte_codes = true;
            if (nm.ends_with("-V")) f->vertical = true;
        }
    };

    // Parse /Encoding (Name or Dict with /BaseEncoding and /Differences)
    pdf::PdfObj enc = doc.dict_get_resolved(obj, "Encoding");
    bool has_base_encoding = false;
    bool has_diff_slot[256]{};
    if (enc.is_name()) {
        f->has_pdf_encoding = true;
        has_base_encoding = true;
        apply_named_encoding(enc.sval);
    } else if (enc.is_dict()) {
        f->has_pdf_encoding = true;
        pdf::PdfObj base_enc = doc.dict_get_resolved(enc, "BaseEncoding");
        if (base_enc.is_name()) {
            has_base_encoding = true;
            apply_named_encoding(base_enc.sval);
        }
        pdf::PdfObj diffs = doc.dict_get_resolved(enc, "Differences");
        if (diffs.is_array()) {
            int cur_code = 0;
            for (const auto& el : *diffs.arr) {
                pdf::PdfObj rel = doc.resolve(el);
                if (rel.is_int()) cur_code = static_cast<int>(rel.ival);
                else if (rel.is_name() && cur_code >= 0 && cur_code < 256) {
                    has_diff_slot[cur_code] = true;
                    f->code_to_name[cur_code++] = rel.sval;
                }
            }
        }
    } else if (enc.is_stream()) {
        f->has_pdf_encoding = true;
        if (auto tbl = parse_cmap_table(doc, enc, 0)) {
            f->cmap = tbl;
            if (tbl->vertical) f->vertical = true;
        }
    }

    // Parse /ToUnicode
    if (const pdf::PdfObj* tu = obj.dict_get("ToUnicode")) {
        pdf::PdfObj tus = doc.resolve(*tu);
        if (tus.is_stream()) {
            auto dec = doc.decode_stream(*tus.stream, false, 16ULL * 1024 * 1024);
            bool dummy_tb = false;
            if (dec.ok) parse_cmap_stream(dec.data, f->tounicode, dummy_tb);
        }
    }

    // Type 3
    if (subtype == "Type3") {
        f->kind = Font::Kind::Type3;
        pdf::PdfObj fm = doc.dict_get_resolved(obj, "FontMatrix");
        if (fm.is_array() && fm.arr->size() >= 6) {
            f->font_matrix = {
                doc.resolve((*fm.arr)[0]).as_num(0.001), doc.resolve((*fm.arr)[1]).as_num(0.0),
                doc.resolve((*fm.arr)[2]).as_num(0.0),   doc.resolve((*fm.arr)[3]).as_num(0.001),
                doc.resolve((*fm.arr)[4]).as_num(0.0),   doc.resolve((*fm.arr)[5]).as_num(0.0)
            };
        }
        f->char_procs = doc.dict_get_resolved(obj, "CharProcs");
        f->resources = doc.dict_get_resolved(obj, "Resources");
    }

    // Simple widths (cap to 256 entries so cadena_repetida with 50,000 refs never explodes!)
    f->first_char = static_cast<int>(doc.dict_get_resolved(obj, "FirstChar").as_int(0));
    pdf::PdfObj wa = doc.dict_get_resolved(obj, "Widths");
    if (wa.is_array()) {
        size_t wlim = std::min<size_t>(wa.arr->size(), 256);
        f->widths.reserve(wlim);
        for (size_t i = 0; i < wlim; ++i) f->widths.push_back(doc.resolve((*wa.arr)[i]).as_num(500.0));
    }

    // Helper to load embedded font program from a /FontDescriptor
    auto load_descriptor = [&](const pdf::PdfObj& desc) {
        if (!desc.is_dict()) return;
        int64_t flags = doc.dict_get_resolved(desc, "Flags").as_int(0);
        if (flags & 4) f->is_symbolic = true;
        double mw = doc.dict_get_resolved(desc, "MissingWidth").as_num(0.0);
        if (mw > 0.0) f->default_width = mw;

        if (const pdf::PdfObj* ff2 = desc.dict_get("FontFile2")) {
            pdf::PdfObj st = doc.resolve(*ff2);
            if (st.is_stream()) {
                auto dec = doc.decode_stream(*st.stream, false, 64ULL * 1024 * 1024);
                if (dec.ok) {
                    f->tt_data = std::move(dec.data);
                    if (parse_truetype_tables(*f) && !f->cff_data.empty()) parse_cff_font(*f);
                }
            }
        } else if (const pdf::PdfObj* ff3 = desc.dict_get("FontFile3")) {
            pdf::PdfObj st = doc.resolve(*ff3);
            if (st.is_stream()) {
                auto dec = doc.decode_stream(*st.stream, false, 64ULL * 1024 * 1024);
                if (dec.ok) {
                    // Could be OpenType (OTTO / 0x00010000) or raw CFF
                    if (dec.data.size() >= 4 &&
                        (std::memcmp(dec.data.data(), "OTTO", 4) == 0 ||
                         (dec.data[0] == 0 && dec.data[1] == 1 && dec.data[2] == 0 && dec.data[3] == 0))) {
                        f->tt_data = std::move(dec.data);
                        if (parse_truetype_tables(*f) && !f->cff_data.empty()) parse_cff_font(*f);
                    } else {
                        f->cff_data = std::move(dec.data);
                        parse_cff_font(*f);
                    }
                }
            }
        } else if (const pdf::PdfObj* ff1 = desc.dict_get("FontFile")) {
            pdf::PdfObj st = doc.resolve(*ff1);
            if (st.is_stream()) {
                int l1 = static_cast<int>(doc.dict_get_resolved(st, "Length1").as_int(0));
                int l2 = static_cast<int>(doc.dict_get_resolved(st, "Length2").as_int(0));
                auto dec = doc.decode_stream(*st.stream, false, 32ULL * 1024 * 1024);
                if (dec.ok) parse_type1_font(*f, dec.data, l1, l2);
            }
        }
    };

    if (subtype == "Type0") {
        f->kind = Font::Kind::Type0;
        f->default_width = 1000.0;
        pdf::PdfObj df = doc.dict_get_resolved(obj, "DescendantFonts");
        if (df.is_array() && !df.arr->empty()) {
            pdf::PdfObj cidfont = doc.resolve((*df.arr)[0]);
            if (cidfont.is_dict()) {
                pdf::PdfObj csi = doc.dict_get_resolved(cidfont, "CIDSystemInfo");
                if (csi.is_dict()) {
                    pdf::PdfObj reg = doc.dict_get_resolved(csi, "Registry");
                    pdf::PdfObj ord = doc.dict_get_resolved(csi, "Ordering");
                    if (reg.is_string() && ord.is_string()) {
                        f->cid_ordering = reg.sval + "-" + ord.sval;
                    }
                }
                double dw = doc.dict_get_resolved(cidfont, "DW").as_num(1000.0);
                f->default_width = dw;

                // Parse /W array (bounded against huge ranges like tounicode_rango!)
                pdf::PdfObj w_arr = doc.dict_get_resolved(cidfont, "W");
                if (w_arr.is_array()) {
                    size_t i = 0;
                    int w_budget = 131072;
                    while (i + 1 < w_arr.arr->size() && w_budget > 0) {
                        int64_t c0 = doc.resolve((*w_arr.arr)[i++]).as_int(0);
                        pdf::PdfObj nxt = doc.resolve((*w_arr.arr)[i++]);
                        if (nxt.is_array()) {
                            for (size_t k = 0; k < nxt.arr->size() && w_budget-- > 0; ++k) {
                                f->cid_widths[static_cast<uint32_t>(c0 + k)] = doc.resolve((*nxt.arr)[k]).as_num(dw);
                            }
                        } else if (i < w_arr.arr->size()) {
                            int64_t c1 = nxt.as_int(c0);
                            double wv = doc.resolve((*w_arr.arr)[i++]).as_num(dw);
                            if (c1 >= c0) {
                                uint64_t span = static_cast<uint64_t>(c1) - static_cast<uint64_t>(c0);
                                if (span < 65536ULL) {
                                    for (uint64_t step = 0; step <= span && w_budget-- > 0; ++step) {
                                        f->cid_widths[static_cast<uint32_t>(static_cast<uint64_t>(c0) + step)] = wv;
                                    }
                                }
                            }
                        }
                    }
                }

                // Parse /DW2 & /W2 for vertical writing (Identity-V, vertical_tj!)
                pdf::PdfObj dw2 = doc.dict_get_resolved(cidfont, "DW2");
                if (dw2.is_array() && dw2.arr->size() >= 2) {
                    f->default_vy = doc.resolve((*dw2.arr)[0]).as_num(880.0);
                    f->default_w1y = doc.resolve((*dw2.arr)[1]).as_num(-1000.0);
                }
                pdf::PdfObj w2_arr = doc.dict_get_resolved(cidfont, "W2");
                if (w2_arr.is_array()) {
                    size_t i = 0;
                    int w2_budget = 131072;
                    while (i + 1 < w2_arr.arr->size() && w2_budget > 0) {
                        int64_t c0 = doc.resolve((*w2_arr.arr)[i++]).as_int(0);
                        pdf::PdfObj nxt = doc.resolve((*w2_arr.arr)[i++]);
                        if (nxt.is_array()) {
                            for (size_t k = 0; k + 2 < nxt.arr->size() && w2_budget-- > 0; k += 3) {
                                f->cid_vmetrics[static_cast<uint32_t>(c0 + k / 3)] = {
                                    doc.resolve((*nxt.arr)[k]).as_num(-1000.0),
                                    doc.resolve((*nxt.arr)[k + 1]).as_num(500.0),
                                    doc.resolve((*nxt.arr)[k + 2]).as_num(880.0)
                                };
                            }
                        } else if (i + 2 < w2_arr.arr->size()) {
                            int64_t c1 = nxt.as_int(c0);
                            double w1y = doc.resolve((*w2_arr.arr)[i++]).as_num(-1000.0);
                            double vx = doc.resolve((*w2_arr.arr)[i++]).as_num(500.0);
                            double vy = doc.resolve((*w2_arr.arr)[i++]).as_num(880.0);
                            if (c1 >= c0) {
                                uint64_t span = static_cast<uint64_t>(c1) - static_cast<uint64_t>(c0);
                                if (span < 65536ULL) {
                                    for (uint64_t step = 0; step <= span && w2_budget-- > 0; ++step) {
                                        f->cid_vmetrics[static_cast<uint32_t>(static_cast<uint64_t>(c0) + step)] = {w1y, vx, vy};
                                    }
                                }
                            }
                        }
                    }
                }

                // /CIDToGIDMap
                pdf::PdfObj c2g = doc.dict_get_resolved(cidfont, "CIDToGIDMap");
                if (c2g.is_stream()) {
                    auto dec = doc.decode_stream(*c2g.stream, false, 4ULL * 1024 * 1024);
                    if (dec.ok) {
                        f->cid_to_gid_identity = false;
                        f->cid_to_gid.resize(dec.data.size() / 2);
                        for (size_t k = 0; k < f->cid_to_gid.size(); ++k) {
                            f->cid_to_gid[k] = u16be(dec.data.data() + k * 2);
                        }
                    }
                }

                load_descriptor(doc.dict_get_resolved(cidfont, "FontDescriptor"));
            }
        }
    } else if (subtype != "Type3") {
        load_descriptor(doc.dict_get_resolved(obj, "FontDescriptor"));
        if (!f->tt_data.empty() && f->tt_glyf_len > 0) f->kind = Font::Kind::TrueType;
        else if (f->cff.parsed) {
            f->kind = Font::Kind::CFF;
            if (!has_base_encoding && f->cff.has_builtin_encoding) {
                for (int c = 0; c < 256; ++c) {
                    if (!has_diff_slot[c]) {
                        f->code_to_name[c] = f->cff.encoding[c];
                    }
                }
            }
        } else if (f->t1.parsed) {
            f->kind = Font::Kind::Type1;
            // ISO 32000 §9.6.6.2: when PDF has no /BaseEncoding, use the embedded Type 1
            // font program's built-in /Encoding (preserving any explicit /Differences on top).
            if (!has_base_encoding) {
                for (int c = 0; c < 256; ++c) {
                    if (!has_diff_slot[c] && !f->t1.encoding[c].empty()) {
                        f->code_to_name[c] = f->t1.encoding[c];
                    }
                }
            }
        } else f->kind = Font::Kind::Standard14;
    }

    return f;
}

} // namespace orwink::font
