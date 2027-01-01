#include "sysfont.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace orwink::font {

namespace {

inline uint16_t u16be(const uint8_t* p) noexcept {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}
inline int16_t s16be(const uint8_t* p) noexcept { return static_cast<int16_t>(u16be(p)); }
inline uint32_t u32be(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}

// One parsed TrueType face inside an mmap'd .ttf or .ttc file
struct SysFace {
    std::shared_ptr<MappedFile> file;
    const uint8_t* base = nullptr;
    size_t file_size = 0;

    int upem = 1000;
    int num_glyphs = 0;
    int num_hmetrics = 0;
    int loca_fmt = 0;
    uint32_t glyf_off = 0, glyf_len = 0;
    uint32_t loca_off = 0, loca_len = 0;
    uint32_t hmtx_off = 0, hmtx_len = 0;
    uint32_t cmap_off = 0, cmap_len = 0;
    uint32_t fmt4_off = 0;
    uint32_t fmt12_off = 0;
    uint32_t gsub_off = 0, gsub_len = 0;

    std::string ps_name;
    std::string family;
    bool is_bold = false;
    bool is_italic = false;
    bool is_mono = false;
    bool is_serif = false;
    bool valid = false;

    mutable bool vert_parsed = false;
    mutable std::unordered_map<uint16_t, uint16_t> vert_subst; // GSUB vert/vrt2 gid -> vgid (parsed lazily!)

    bool parse_at(uint32_t sfnt_off) {
        if (static_cast<uint64_t>(sfnt_off) + 12ULL > file_size) return false;
        uint32_t tag = u32be(base + sfnt_off);
        if (tag != 0x00010000u && tag != 0x74727565u) return false; // TrueType outlines only
        uint16_t num_tables = u16be(base + sfnt_off + 4);
        if (num_tables == 0 || static_cast<uint64_t>(sfnt_off) + 12ULL + static_cast<uint64_t>(num_tables) * 16ULL > file_size) {
            return false;
        }

        uint32_t head_off = 0, head_len = 0;
        uint32_t maxp_off = 0, maxp_len = 0;
        uint32_t hhea_off = 0, hhea_len = 0;
        uint32_t name_off = 0, name_len = 0;
        uint32_t os2_off = 0, os2_len = 0;
        uint32_t post_off = 0, post_len = 0;

        for (uint16_t i = 0; i < num_tables; ++i) {
            const uint8_t* rec = base + sfnt_off + 12 + static_cast<size_t>(i) * 16;
            uint32_t off = u32be(rec + 8);
            uint32_t len = u32be(rec + 12);
            if (static_cast<uint64_t>(off) + static_cast<uint64_t>(len) > file_size) continue;
            if (std::memcmp(rec, "head", 4) == 0) { head_off = off; head_len = len; }
            else if (std::memcmp(rec, "maxp", 4) == 0) { maxp_off = off; maxp_len = len; }
            else if (std::memcmp(rec, "hhea", 4) == 0) { hhea_off = off; hhea_len = len; }
            else if (std::memcmp(rec, "hmtx", 4) == 0) { hmtx_off = off; hmtx_len = len; }
            else if (std::memcmp(rec, "loca", 4) == 0) { loca_off = off; loca_len = len; }
            else if (std::memcmp(rec, "glyf", 4) == 0) { glyf_off = off; glyf_len = len; }
            else if (std::memcmp(rec, "cmap", 4) == 0) { cmap_off = off; cmap_len = len; }
            else if (std::memcmp(rec, "name", 4) == 0) { name_off = off; name_len = len; }
            else if (std::memcmp(rec, "OS/2", 4) == 0) { os2_off = off; os2_len = len; }
            else if (std::memcmp(rec, "post", 4) == 0) { post_off = off; post_len = len; }
            else if (std::memcmp(rec, "GSUB", 4) == 0) { gsub_off = off; gsub_len = len; }
        }
        if (head_len < 54 || maxp_len < 6 || glyf_len == 0 || loca_len == 0 || cmap_len < 4) return false;

        upem = u16be(base + head_off + 18);
        if (upem <= 0) upem = 1000;
        loca_fmt = s16be(base + head_off + 50);
        uint16_t mac_style = u16be(base + head_off + 44);
        is_bold = (mac_style & 1u) != 0;
        is_italic = (mac_style & 2u) != 0;

        num_glyphs = u16be(base + maxp_off + 4);
        if (hhea_len >= 36) num_hmetrics = u16be(base + hhea_off + 34);
        if (post_len >= 16 && u32be(base + post_off + 12) != 0) is_mono = true;
        if (os2_len >= 64) {
            uint16_t fs_sel = u16be(base + os2_off + 62);
            if (fs_sel & 0x20u) is_bold = true;
            if (fs_sel & 0x01u) is_italic = true;
            if (os2_len >= 42) {
                uint8_t panose_prop = base[os2_off + 32 + 3];
                if (panose_prop == 9) is_mono = true;
            }
        }

        // Parse PostScript name (nameID 6) & family (nameID 1)
        if (name_len >= 6) {
            uint16_t cnt = u16be(base + name_off + 2);
            uint16_t str_off = u16be(base + name_off + 4);
            for (uint16_t i = 0; i < cnt && 6ULL + (i + 1) * 12ULL <= name_len; ++i) {
                const uint8_t* nr = base + name_off + 6 + i * 12;
                uint16_t plat = u16be(nr);
                uint16_t nid = u16be(nr + 6);
                uint16_t slen = u16be(nr + 8);
                uint16_t soff = u16be(nr + 10);
                if (nid != 1 && nid != 6) continue;
                uint64_t abs_s = static_cast<uint64_t>(str_off) + soff;
                if (abs_s + slen > name_len) continue;
                std::string s;
                if (plat == 3 || plat == 0) {
                    for (uint16_t k = 0; k + 1 < slen; k += 2) {
                        uint16_t ch = u16be(base + name_off + abs_s + k);
                        if (ch >= 32 && ch < 127) s.push_back(static_cast<char>(ch));
                    }
                } else if (plat == 1) {
                    for (uint16_t k = 0; k < slen; ++k) {
                        uint8_t ch = base[name_off + abs_s + k];
                        if (ch >= 32 && ch < 127) s.push_back(static_cast<char>(ch));
                    }
                }
                if (nid == 6 && ps_name.empty() && !s.empty()) ps_name = s;
                if (nid == 1 && family.empty() && !s.empty()) family = s;
            }
        }

        // Index Unicode cmap subtable offsets (zero-alloc O(log N) lookup directly in mmap!)
        parse_cmap_offsets();
        valid = (fmt4_off > 0 || fmt12_off > 0);
        return valid;
    }

    void parse_cmap_offsets() {
        uint16_t nsub = u16be(base + cmap_off + 2);
        fmt4_off = 0;
        fmt12_off = 0;
        for (uint16_t i = 0; i < nsub && 4ULL + (i + 1) * 8ULL <= cmap_len; ++i) {
            const uint8_t* rec = base + cmap_off + 4 + i * 8;
            uint16_t plat = u16be(rec);
            uint16_t enc = u16be(rec + 2);
            uint32_t sub_off = u32be(rec + 4);
            if (static_cast<uint64_t>(sub_off) + 4ULL > cmap_len) continue;
            uint16_t fmt = u16be(base + cmap_off + sub_off);
            bool is_uni = (plat == 0) || (plat == 3 && (enc == 1 || enc == 10));
            if (!is_uni) continue;
            if (fmt == 12 && fmt12_off == 0) fmt12_off = sub_off;
            else if (fmt == 4 && fmt4_off == 0) fmt4_off = sub_off;
        }
    }

    uint16_t lookup_gid(uint32_t cp) const noexcept {
        // Format 12: binary search over sorted (startCharCode, endCharCode, startGlyphID) 12-byte groups
        if (fmt12_off > 0 && static_cast<uint64_t>(fmt12_off) + 16ULL <= cmap_len) {
            const uint8_t* p = base + cmap_off + fmt12_off;
            size_t avail = cmap_len - fmt12_off;
            uint32_t ngroups = u32be(p + 12);
            uint32_t max_g = static_cast<uint32_t>((avail - 16) / 12);
            if (ngroups > max_g) ngroups = max_g;
            uint32_t lo = 0, hi = ngroups;
            while (lo < hi) {
                uint32_t mid = lo + ((hi - lo) >> 1);
                const uint8_t* gr = p + 16 + static_cast<size_t>(mid) * 12;
                uint32_t ec = u32be(gr + 4);
                if (ec < cp) {
                    lo = mid + 1;
                } else {
                    uint32_t sc = u32be(gr);
                    if (cp < sc) {
                        hi = mid;
                    } else {
                        uint32_t gid = u32be(gr + 8) + (cp - sc);
                        return (gid > 0 && gid < static_cast<uint32_t>(num_glyphs)) ? static_cast<uint16_t>(gid) : 0;
                    }
                }
            }
        }
        // Format 4 (BMP): binary search over sorted endCode[segCount]
        if (cp <= 0xFFFFu && fmt4_off > 0 && static_cast<uint64_t>(fmt4_off) + 14ULL <= cmap_len) {
            const uint8_t* p = base + cmap_off + fmt4_off;
            size_t avail = cmap_len - fmt4_off;
            uint16_t seg_x2 = u16be(p + 6);
            uint16_t segs = seg_x2 / 2;
            size_t end_off = 14;
            size_t start_off = end_off + seg_x2 + 2;
            size_t delta_off = start_off + seg_x2;
            size_t range_off = delta_off + seg_x2;
            if (segs > 0 && range_off + seg_x2 <= avail) {
                uint16_t c16 = static_cast<uint16_t>(cp);
                uint32_t lo = 0, hi = segs;
                while (lo < hi) {
                    uint32_t mid = lo + ((hi - lo) >> 1);
                    uint16_t ec = u16be(p + end_off + mid * 2);
                    if (ec < c16) lo = mid + 1;
                    else hi = mid;
                }
                if (lo < segs) {
                    uint16_t sc = u16be(p + start_off + lo * 2);
                    uint16_t ec = u16be(p + end_off + lo * 2);
                    if (c16 >= sc && c16 <= ec && !(sc == 0xFFFFu && ec == 0xFFFFu)) {
                        int16_t delta = s16be(p + delta_off + lo * 2);
                        uint16_t ro = u16be(p + range_off + lo * 2);
                        uint16_t gid = 0;
                        if (ro == 0) {
                            gid = static_cast<uint16_t>((c16 + delta) & 0xFFFFu);
                        } else {
                            size_t goff = range_off + lo * 2 + ro + static_cast<size_t>(c16 - sc) * 2;
                            if (goff + 2 <= avail) {
                                gid = u16be(p + goff);
                                if (gid != 0) gid = static_cast<uint16_t>((gid + delta) & 0xFFFFu);
                            }
                        }
                        return (gid > 0 && gid < num_glyphs) ? gid : 0;
                    }
                }
            }
        }
        return 0;
    }

    // Parse OpenType GSUB vert/vrt2 single-substitution lookups lazily for vertical CJK punctuation
    void ensure_gsub_vert() const {
        if (vert_parsed) return;
        vert_parsed = true;
        if (gsub_len < 10) return;
        const uint8_t* g = base + gsub_off;
        uint16_t feat_off = u16be(g + 6);
        uint16_t lkp_off = u16be(g + 8);
        if (feat_off + 2u > gsub_len || lkp_off + 2u > gsub_len) return;

        std::vector<uint16_t> vert_lkps;
        uint16_t fcnt = u16be(g + feat_off);
        for (uint16_t i = 0; i < fcnt && feat_off + 2u + (i + 1) * 6u <= gsub_len; ++i) {
            const uint8_t* fr = g + feat_off + 2 + i * 6;
            if (std::memcmp(fr, "vert", 4) == 0 || std::memcmp(fr, "vrt2", 4) == 0) {
                uint32_t fo = feat_off + u16be(fr + 4);
                if (fo + 4 <= gsub_len) {
                    uint16_t lcnt = u16be(g + fo + 2);
                    for (uint16_t k = 0; k < lcnt && fo + 4u + (k + 1) * 2u <= gsub_len; ++k) {
                        vert_lkps.push_back(u16be(g + fo + 4 + k * 2));
                    }
                }
            }
        }
        if (vert_lkps.empty()) return;

        uint16_t lkp_cnt = u16be(g + lkp_off);
        for (uint16_t li : vert_lkps) {
            if (li >= lkp_cnt || lkp_off + 2u + (li + 1) * 2u > gsub_len) continue;
            uint32_t lo = lkp_off + u16be(g + lkp_off + 2 + li * 2);
            if (lo + 6 > gsub_len) continue;
            uint16_t ltype = u16be(g + lo);
            if (ltype != 1) continue; // SingleSubst only
            uint16_t scnt = u16be(g + lo + 4);
            for (uint16_t si = 0; si < scnt && lo + 6u + (si + 1) * 2u <= gsub_len; ++si) {
                uint32_t so = lo + u16be(g + lo + 6 + si * 2);
                if (so + 6 > gsub_len) continue;
                uint16_t fmt = u16be(g + so);
                uint32_t cov_off = so + u16be(g + so + 2);
                if (cov_off + 4 > gsub_len) continue;
                // Read coverage GIDs
                std::vector<uint16_t> cov_gids;
                uint16_t cfmt = u16be(g + cov_off);
                uint16_t ccnt = u16be(g + cov_off + 2);
                if (cfmt == 1) {
                    for (uint16_t k = 0; k < ccnt && cov_off + 4u + (k + 1) * 2u <= gsub_len; ++k) {
                        cov_gids.push_back(u16be(g + cov_off + 4 + k * 2));
                    }
                } else if (cfmt == 2) {
                    for (uint16_t k = 0; k < ccnt && cov_off + 4u + (k + 1) * 6u <= gsub_len; ++k) {
                        uint16_t sg = u16be(g + cov_off + 4 + k * 6);
                        uint16_t eg = u16be(g + cov_off + 6 + k * 6);
                        for (uint32_t gid = sg; gid <= eg && cov_gids.size() < 65536; ++gid) {
                            cov_gids.push_back(static_cast<uint16_t>(gid));
                        }
                    }
                }
                if (fmt == 1) {
                    int16_t delta = s16be(g + so + 4);
                    for (uint16_t gid : cov_gids) {
                        vert_subst.emplace(gid, static_cast<uint16_t>(gid + delta));
                    }
                } else if (fmt == 2) {
                    uint16_t gcnt = u16be(g + so + 4);
                    size_t n = std::min<size_t>(cov_gids.size(), gcnt);
                    for (size_t k = 0; k < n && so + 6u + (k + 1) * 2u <= gsub_len; ++k) {
                        vert_subst.emplace(cov_gids[k], u16be(g + so + 6 + k * 2));
                    }
                }
            }
        }
    }

    double get_advance_1000(uint16_t gid) const noexcept {
        if (hmtx_len < 4 || num_hmetrics <= 0) return 500.0;
        int idx = std::min<int>(gid, num_hmetrics - 1);
        uint64_t off = static_cast<uint64_t>(hmtx_off) + static_cast<uint64_t>(idx) * 4ULL;
        if (off + 2 > file_size) return 500.0;
        return static_cast<double>(u16be(base + off)) * 1000.0 / static_cast<double>(upem);
    }

    bool extract_glyph(uint16_t gid, const Mat& xform, raster::Path& out, int depth, int& budget) const {
        if (depth > 8 || budget <= 0 || gid >= num_glyphs) return false;
        uint32_t g0 = 0, g1 = 0;
        if (loca_fmt == 0) {
            uint64_t o = static_cast<uint64_t>(loca_off) + static_cast<uint64_t>(gid) * 2ULL;
            if (o + 4 > file_size) return false;
            g0 = static_cast<uint32_t>(u16be(base + o)) * 2u;
            g1 = static_cast<uint32_t>(u16be(base + o + 2)) * 2u;
        } else {
            uint64_t o = static_cast<uint64_t>(loca_off) + static_cast<uint64_t>(gid) * 4ULL;
            if (o + 8 > file_size) return false;
            g0 = u32be(base + o);
            g1 = u32be(base + o + 4);
        }
        if (g1 <= g0) return true; // Empty glyph (space)
        if (static_cast<uint64_t>(glyf_off) + g1 > file_size || g1 - g0 < 10) return false;

        const uint8_t* p = base + glyf_off + g0;
        const uint8_t* end = base + glyf_off + g1;
        int16_t n_contours = s16be(p);
        p += 10;

        if (n_contours >= 0) {
            if (p + static_cast<size_t>(n_contours) * 2 + 2 > end) return false;
            std::vector<uint16_t> end_pts(static_cast<size_t>(n_contours));
            for (int i = 0; i < n_contours; ++i) { end_pts[i] = u16be(p); p += 2; }
            int n_pts = n_contours > 0 ? (static_cast<int>(end_pts.back()) + 1) : 0;
            if (n_pts <= 0 || n_pts > 16384) return true;
            uint16_t ilen = u16be(p); p += 2;
            if (p + ilen > end) return false;
            p += ilen;

            std::vector<uint8_t> flags(static_cast<size_t>(n_pts));
            for (int i = 0; i < n_pts; ) {
                if (p >= end) return false;
                uint8_t fl = *p++;
                flags[i++] = fl;
                if (fl & 8u) {
                    if (p >= end) return false;
                    uint8_t rep = *p++;
                    for (int r = 0; r < rep && i < n_pts; ++r) flags[i++] = fl;
                }
            }
            std::vector<int32_t> xs(static_cast<size_t>(n_pts)), ys(static_cast<size_t>(n_pts));
            int32_t cx = 0;
            for (int i = 0; i < n_pts; ++i) {
                uint8_t fl = flags[i];
                if (fl & 2u) {
                    if (p >= end) return false;
                    int32_t dx = *p++;
                    cx += (fl & 16u) ? dx : -dx;
                } else if (!(fl & 16u)) {
                    if (p + 2 > end) return false;
                    cx += s16be(p); p += 2;
                }
                xs[i] = cx;
            }
            int32_t cy = 0;
            for (int i = 0; i < n_pts; ++i) {
                uint8_t fl = flags[i];
                if (fl & 4u) {
                    if (p >= end) return false;
                    int32_t dy = *p++;
                    cy += (fl & 32u) ? dy : -dy;
                } else if (!(fl & 32u)) {
                    if (p + 2 > end) return false;
                    cy += s16be(p); p += 2;
                }
                ys[i] = cy;
            }

            int start = 0;
            for (int c = 0; c < n_contours && budget > 0; ++c) {
                int stop = static_cast<int>(end_pts[c]);
                if (stop < start || stop >= n_pts) break;
                int cnt = stop - start + 1;
                if (cnt < 2) { start = stop + 1; continue; }
                budget -= cnt;

                auto pt = [&](int k) -> Vec2 {
                    int idx = start + (k % cnt);
                    return xform.apply(static_cast<double>(xs[idx]), static_cast<double>(ys[idx]));
                };
                auto on = [&](int k) -> bool { return (flags[start + (k % cnt)] & 1u) != 0; };

                Vec2 first;
                int idx0 = 0;
                if (on(0)) { first = pt(0); idx0 = 1; }
                else if (on(cnt - 1)) { first = pt(cnt - 1); idx0 = 0; }
                else { first = (pt(cnt - 1) + pt(0)) * 0.5; idx0 = 0; }
                out.move_to(first.x, first.y);

                int k = idx0;
                int steps = 0;
                while (steps < cnt) {
                    if (on(k)) {
                        Vec2 q = pt(k);
                        out.line_to(q.x, q.y);
                        ++k; ++steps;
                    } else {
                        Vec2 ctrl = pt(k);
                        if (steps + 1 < cnt && on(k + 1)) {
                            Vec2 q = pt(k + 1);
                            out.quad_to(ctrl.x, ctrl.y, q.x, q.y);
                            k += 2; steps += 2;
                        } else {
                            Vec2 mid = (ctrl + pt(k + 1)) * 0.5;
                            out.quad_to(ctrl.x, ctrl.y, mid.x, mid.y);
                            ++k; ++steps;
                        }
                    }
                }
                out.close();
                start = stop + 1;
            }
            return true;
        } else {
            // Composite glyph
            bool more = true;
            while (more && p + 4 <= end && budget-- > 0) {
                uint16_t fl = u16be(p); p += 2;
                uint16_t sub_gid = u16be(p); p += 2;
                double dx = 0.0, dy = 0.0;
                if (fl & 1u) {
                    if (p + 4 > end) break;
                    if (fl & 2u) { dx = s16be(p); dy = s16be(p + 2); }
                    p += 4;
                } else {
                    if (p + 2 > end) break;
                    if (fl & 2u) { dx = static_cast<int8_t>(p[0]); dy = static_cast<int8_t>(p[1]); }
                    p += 2;
                }
                double a = 1.0, b = 0.0, c_ = 0.0, d = 1.0;
                if (fl & 8u) {
                    if (p + 2 > end) break;
                    a = d = static_cast<double>(s16be(p)) / 16384.0; p += 2;
                } else if (fl & 64u) {
                    if (p + 4 > end) break;
                    a = static_cast<double>(s16be(p)) / 16384.0;
                    d = static_cast<double>(s16be(p + 2)) / 16384.0; p += 4;
                } else if (fl & 128u) {
                    if (p + 8 > end) break;
                    a = static_cast<double>(s16be(p)) / 16384.0;
                    b = static_cast<double>(s16be(p + 2)) / 16384.0;
                    c_ = static_cast<double>(s16be(p + 4)) / 16384.0;
                    d = static_cast<double>(s16be(p + 6)) / 16384.0; p += 8;
                }
                Mat cm{a, b, c_, d, dx, dy};
                extract_glyph(sub_gid, cm.concat(xform), out, depth + 1, budget);
                more = (fl & 32u) != 0;
            }
            return true;
        }
    }
};

enum class FontRole : uint8_t {
    Sans = 0, SansBold, SansItalic, SansBoldItalic,
    Serif, SerifBold, SerifItalic, SerifBoldItalic,
    Mono, MonoBold, MonoItalic, MonoBoldItalic,
    Symbol, Dingbats,
    CjkSC, CjkTC, CjkJP, CjkKR,
    FallbackUnicode,
    COUNT
};

struct SystemFontManager {
    std::mutex mtx;
    std::unordered_map<std::string, std::vector<std::shared_ptr<SysFace>>> file_cache;
    std::array<std::shared_ptr<SysFace>, static_cast<size_t>(FontRole::COUNT)> role_cache;
    std::array<bool, static_cast<size_t>(FontRole::COUNT)> role_tried{};
    std::vector<std::shared_ptr<SysFace>> fallback_list;
    bool fallbacks_loaded = false;

    std::vector<std::shared_ptr<SysFace>> load_file(const std::string& path) {
        if (auto it = file_cache.find(path); it != file_cache.end()) return it->second;
        std::vector<std::shared_ptr<SysFace>> faces;
        auto mf = std::make_shared<MappedFile>();
        std::string err;
        if (!mf->open(path.c_str(), err) || mf->size() < 12) {
            file_cache[path] = {};
            return {};
        }
        const uint8_t* d = mf->data();
        size_t sz = mf->size();
        if (std::memcmp(d, "ttcf", 4) == 0 && sz >= 16) {
            uint32_t nfaces = std::min<uint32_t>(u32be(d + 8), 32u);
            for (uint32_t i = 0; i < nfaces && 12ULL + (i + 1) * 4ULL <= sz; ++i) {
                uint32_t foff = u32be(d + 12 + i * 4);
                auto sf = std::make_shared<SysFace>();
                sf->file = mf; sf->base = d; sf->file_size = sz;
                if (sf->parse_at(foff)) faces.push_back(std::move(sf));
            }
        } else {
            auto sf = std::make_shared<SysFace>();
            sf->file = mf; sf->base = d; sf->file_size = sz;
            if (sf->parse_at(0)) faces.push_back(std::move(sf));
        }
        file_cache[path] = faces;
        return faces;
    }

    std::shared_ptr<SysFace> pick_face_from_paths(const std::vector<const char*>& paths,
                                                  bool want_bold, bool want_italic,
                                                  const char* prefer_sub = nullptr) {
        std::shared_ptr<SysFace> best;
        int best_score = -100;
        for (const char* p : paths) {
            auto faces = load_file(p);
            const int perfect = prefer_sub ? 11 : 8;
            for (const auto& f : faces) {
                int sc = 0;
                if (f->is_bold == want_bold) sc += 4;
                if (f->is_italic == want_italic) sc += 4;
                if (prefer_sub && (f->ps_name.contains(prefer_sub) || f->family.contains(prefer_sub))) sc += 3;
                if (sc > best_score) { best_score = sc; best = f; }
                if (sc >= perfect) return best;
            }
        }
        return best;
    }

    std::shared_ptr<SysFace> get_role(FontRole role) {
        size_t idx = static_cast<size_t>(role);
        if (role_tried[idx]) return role_cache[idx];
        role_tried[idx] = true;

        std::shared_ptr<SysFace> f;
        switch (role) {
        case FontRole::Sans:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Helvetica.ttc",
                "/System/Library/Fonts/Supplemental/Arial.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                "/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf"
            }, false, false);
            break;
        case FontRole::SansBold:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Helvetica.ttc",
                "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationSans-Bold.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
                "/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf"
            }, true, false);
            break;
        case FontRole::SansItalic:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Helvetica.ttc",
                "/System/Library/Fonts/Supplemental/Arial Italic.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationSans-Italic.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationSans-Italic.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans-Oblique.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
            }, false, true);
            break;
        case FontRole::SansBoldItalic:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Helvetica.ttc",
                "/System/Library/Fonts/Supplemental/Arial Bold Italic.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationSans-BoldItalic.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationSans-BoldItalic.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans-BoldOblique.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
            }, true, true);
            break;
        case FontRole::Serif:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Times.ttc",
                "/System/Library/Fonts/Supplemental/Times New Roman.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationSerif-Regular.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationSerif-Regular.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf"
            }, false, false);
            break;
        case FontRole::SerifBold:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Times.ttc",
                "/System/Library/Fonts/Supplemental/Times New Roman Bold.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationSerif-Bold.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationSerif-Bold.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSerif-Bold.ttf"
            }, true, false);
            break;
        case FontRole::SerifItalic:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Times.ttc",
                "/System/Library/Fonts/Supplemental/Times New Roman Italic.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationSerif-Italic.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationSerif-Italic.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSerif-Italic.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf"
            }, false, true);
            break;
        case FontRole::SerifBoldItalic:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Times.ttc",
                "/System/Library/Fonts/Supplemental/Times New Roman Bold Italic.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationSerif-BoldItalic.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationSerif-BoldItalic.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSerif-BoldItalic.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSerif-Bold.ttf"
            }, true, true);
            break;
        case FontRole::Mono:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Courier.ttc",
                "/System/Library/Fonts/Supplemental/Courier New.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationMono-Regular.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
                "/usr/share/fonts/truetype/ubuntu/UbuntuMono-R.ttf"
            }, false, false);
            break;
        case FontRole::MonoBold:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Courier.ttc",
                "/System/Library/Fonts/Supplemental/Courier New Bold.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationMono-Bold.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
                "/usr/share/fonts/truetype/ubuntu/UbuntuMono-B.ttf"
            }, true, false);
            break;
        case FontRole::MonoItalic:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Courier.ttc",
                "/System/Library/Fonts/Supplemental/Courier New Italic.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationMono-Italic.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationMono-Italic.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Oblique.ttf",
                "/usr/share/fonts/truetype/ubuntu/UbuntuMono-RI.ttf"
            }, false, true);
            break;
        case FontRole::MonoBoldItalic:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Courier.ttc",
                "/System/Library/Fonts/Supplemental/Courier New Bold Italic.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationMono-BoldItalic.ttf",
                "/usr/share/fonts/truetype/liberation2/LiberationMono-BoldItalic.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-BoldOblique.ttf",
                "/usr/share/fonts/truetype/ubuntu/UbuntuMono-BI.ttf"
            }, true, true);
            break;
        case FontRole::Symbol:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Symbol.ttf",
                "/System/Library/Fonts/Apple Symbols.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                "/usr/share/fonts/truetype/noto/NotoSansMath-Regular.ttf"
            }, false, false);
            break;
        case FontRole::Dingbats:
            f = pick_face_from_paths({
                "/System/Library/Fonts/ZapfDingbats.ttf",
                "/System/Library/Fonts/Apple Symbols.ttf",
                "/usr/share/fonts/truetype/noto/NotoSansSymbols2-Regular.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
            }, false, false);
            break;
        case FontRole::CjkSC:
            f = pick_face_from_paths({
                "/System/Library/Fonts/PingFang.ttc",
                "/System/Library/Fonts/STHeiti Light.ttc",
                "/System/Library/Fonts/Supplemental/Songti.ttc",
                "/System/Library/Fonts/Hiragino Sans GB.ttc",
                "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
                "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
            }, false, false, "SC");
            break;
        case FontRole::CjkTC:
            f = pick_face_from_paths({
                "/System/Library/Fonts/PingFang.ttc",
                "/System/Library/Fonts/Supplemental/Songti.ttc",
                "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
                "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
            }, false, false, "TC");
            break;
        case FontRole::CjkJP:
            f = pick_face_from_paths({
                "/System/Library/Fonts/ヒラギノ角ゴシック W3.ttc",
                "/System/Library/Fonts/Hiragino Sans GB.ttc",
                "/System/Library/Fonts/PingFang.ttc",
                "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
                "/System/Library/Fonts/AquaKana.ttc",
                "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
            }, false, false, "JP");
            break;
        case FontRole::CjkKR:
            f = pick_face_from_paths({
                "/System/Library/Fonts/AppleSDGothicNeo.ttc",
                "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
                "/System/Library/Fonts/PingFang.ttc",
                "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
            }, false, false, "KR");
            break;
        case FontRole::FallbackUnicode:
            f = pick_face_from_paths({
                "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
                "/Library/Fonts/Arial Unicode.ttf",
                "/System/Library/Fonts/PingFang.ttc",
                "/System/Library/Fonts/Supplemental/Songti.ttc",
                "/System/Library/Fonts/Hiragino Sans GB.ttc",
                "/System/Library/Fonts/AppleSDGothicNeo.ttc",
                "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
            }, false, false, "Regular");
            break;
        default: break;
        }
        role_cache[idx] = f;
        return f;
    }

    void ensure_fallbacks() {
        if (fallbacks_loaded) return;
        fallbacks_loaded = true;
        static constexpr const char* FALLBACK_PATHS[] = {
            "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
            "/Library/Fonts/Arial Unicode.ttf",
            "/System/Library/Fonts/Apple Symbols.ttf",
            "/System/Library/Fonts/PingFang.ttc",
            "/System/Library/Fonts/Hiragino Sans GB.ttc",
            "/System/Library/Fonts/AppleSDGothicNeo.ttc",
            "/System/Library/Fonts/GeezaPro.ttc",
            "/System/Library/Fonts/Kohinoor.ttc",
            "/System/Library/Fonts/Thonburi.ttc",
            "/System/Library/Fonts/LucidaGrande.ttc",
            "/System/Library/Fonts/ZapfDingbats.ttf",
            "/System/Library/Fonts/Symbol.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf",
            "/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf",
            "/usr/share/fonts/truetype/noto/NotoSansSymbols2-Regular.ttf",
            "/usr/share/fonts/truetype/noto/NotoSansMath-Regular.ttf"
        };
        for (const char* p : FALLBACK_PATHS) {
            auto faces = load_file(p);
            if (!faces.empty()) fallback_list.push_back(faces[0]);
        }
    }

    static FontRole classify_font_name(std::string_view name) noexcept {
        // Strip subset prefix "ABCDEF+"
        if (name.size() > 7 && name[6] == '+') name = name.substr(7);
        auto has = [&](std::string_view sub) {
            for (size_t i = 0; i + sub.size() <= name.size(); ++i) {
                bool ok = true;
                for (size_t j = 0; j < sub.size(); ++j) {
                    char a = name[i + j], b = sub[j];
                    if (a >= 'A' && a <= 'Z') a = static_cast<char>(a - 'A' + 'a');
                    if (b >= 'A' && b <= 'Z') b = static_cast<char>(b - 'A' + 'a');
                    if (a != b) { ok = false; break; }
                }
                if (ok) return true;
            }
            return false;
        };

        if (has("dingbat") || has("wingding") || has("webding")) return FontRole::Dingbats;
        if (has("symbol")) return FontRole::Symbol;
        if (has("batang") || has("gulim") || has("dotum") || has("malgun") || has("nanum") || has("gothicneo")) return FontRole::CjkKR;
        if (has("hiragino") || has("meiryo") || has("msmincho") || has("msgothic") || has("kozmin") || has("kozgop")) return FontRole::CjkJP;
        if (has("mingliu") || has("pmingliu") || has("dfkai") || has("biaukai") || has("huatian") ||
            has("dlclishu") || has("dlcyen") || has("dlchay") || has("kaiu") || has("pingfangtc")) return FontRole::CjkTC;
        if (has("song") || has("simsun") || has("simhei") || has("heiti") || has("kaiti") || has("yahei") ||
            has("pingfang") || has("sourcehan") || has("notosanscjk") || has("notoserifcjk")) return FontRole::CjkSC;

        bool bold = has("bold") || has("black") || has("heavy") || has("demi") || has("semibold") || has("-bd");
        bool ital = has("italic") || has("oblique") || has("slant") || has("-it") || has("-bi");

        if (has("courier") || has("mono") || has("consola") || has("menlo") || has("fixed") || has("typewriter")) {
            if (bold && ital) return FontRole::MonoBoldItalic;
            if (bold) return FontRole::MonoBold;
            if (ital) return FontRole::MonoItalic;
            return FontRole::Mono;
        }
        if (has("times") || has("serif") || has("georgia") || has("palatino") || has("garamond") ||
            has("cambria") || has("baskerville") || has("minion") || has("roman") || has("century") ||
            has("bookman") || has("charter") || has("cmr") || has("cmbx") || has("cmti")) {
            if (bold && ital) return FontRole::SerifBoldItalic;
            if (bold) return FontRole::SerifBold;
            if (ital) return FontRole::SerifItalic;
            return FontRole::Serif;
        }
        if (bold && ital) return FontRole::SansBoldItalic;
        if (bold) return FontRole::SansBold;
        if (ital) return FontRole::SansItalic;
        return FontRole::Sans;
    }

    SysGlyphResult render_from_face(const SysFace& sf, uint32_t cp, bool vertical, bool synth_italic = false) const {
        SysGlyphResult res;
        uint16_t gid = sf.lookup_gid(cp);
        if (gid == 0) return res;
        if (vertical) {
            sf.ensure_gsub_vert();
            if (auto vit = sf.vert_subst.find(gid); vit != sf.vert_subst.end()) gid = vit->second;
        }
        double s = 1000.0 / static_cast<double>(sf.upem);
        Mat m = Mat::scale(s, s);
        if (synth_italic) {
            // Synthetic 12-degree oblique shear when system lacks an italic/oblique face
            m = m.concat(Mat{1.0, 0.0, 0.21255656, 1.0, 0.0, 0.0});
        }
        int budget = 8192;
        if (sf.extract_glyph(gid, m, res.path, 0, budget)) {
            res.advance_x = sf.get_advance_1000(gid);
            res.found = true;
        }
        return res;
    }

    SysGlyphResult lookup(std::string_view base_font, uint32_t cp, bool vertical) {
        std::lock_guard<std::mutex> lk(mtx);
        FontRole role = classify_font_name(base_font);
        bool want_italic = (role == FontRole::SansItalic || role == FontRole::SansBoldItalic ||
                            role == FontRole::SerifItalic || role == FontRole::SerifBoldItalic ||
                            role == FontRole::MonoItalic || role == FontRole::MonoBoldItalic);
        if (auto primary = get_role(role)) {
            bool synth_it = (want_italic && !primary->is_italic);
            auto r = render_from_face(*primary, cp, vertical, synth_it);
            if (r.found) return r;
            // Synthetic diacritic composition if primary lacks precomposed glyph
            uint32_t bcp = 0, acp = 0;
            bool below = false;
            if (decompose_diacritic(cp, bcp, acp, below)) {
                auto rb = render_from_face(*primary, bcp, false, synth_it);
                auto ra = render_from_face(*primary, acp, false, synth_it);
                if (rb.found && ra.found) {
                    Rect bbb = rb.path.bounds(Mat::identity());
                    Rect abb = ra.path.bounds(Mat::identity());
                    double cx_b = bbb.is_empty() ? (rb.advance_x * 0.5) : (0.5 * (bbb.x0 + bbb.x1));
                    double cx_a = abb.is_empty() ? (ra.advance_x * 0.5) : (0.5 * (abb.x0 + abb.x1));
                    double dx = cx_b - cx_a;
                    double dy = 0.0;
                    if (!bbb.is_empty() && !abb.is_empty()) {
                        dy = below ? (bbb.y0 - abb.y1 - 40.0) : (bbb.y1 + 60.0 - abb.y0);
                    }
                    rb.path.append(ra.path, Mat::translate(dx, dy));
                    return rb;
                }
            }
        }
        // Sanguina-style cmap-only Unicode fallback scan across system fonts
        ensure_fallbacks();
        for (const auto& fb : fallback_list) {
            if (!fb) continue;
            auto r = render_from_face(*fb, cp, vertical, want_italic && !fb->is_italic);
            if (r.found) return r;
        }
        return {};
    }
};

SystemFontManager& sysfont_mgr() {
    static SystemFontManager mgr;
    return mgr;
}

} // namespace

SysGlyphResult lookup_system_glyph(std::string_view base_font, uint32_t cp, bool vertical) {
    return sysfont_mgr().lookup(base_font, cp, vertical);
}

} // namespace orwink::font
