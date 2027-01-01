#include "codecs.hpp"
#include "base.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace orwink::codecs {

namespace {

static constexpr uint8_t ZIGZAG[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63
};

struct JpegHuff {
    bool valid = false;
    uint8_t bits[17]{};
    uint8_t huffval[256]{};
    int32_t maxcode[18]{};
    int32_t valoffset[18]{};
    uint16_t fast[256]{}; // 8-bit fast table: high 8 = len, low 8 = sym

    void build() {
        std::memset(fast, 0, sizeof(fast));
        valid = false;
        int code = 0;
        int k = 0;
        for (int len = 1; len <= 16; ++len) {
            if (bits[len] > 0) {
                valoffset[len] = k - code;
                const int max_for_len = 1 << len;
                for (int j = 0; j < bits[len]; ++j) {
                    if (k >= 256 || code >= max_for_len) {
                        std::memset(fast, 0, sizeof(fast));
                        valid = false;
                        return;
                    }
                    uint8_t sym = huffval[k];
                    if (len <= 8) {
                        int fill = 1 << (8 - len);
                        int base = code << (8 - len);
                        if (base >= 0 && base + fill <= 256) {
                            for (int f = 0; f < fill; ++f) {
                                fast[base + f] = static_cast<uint16_t>((len << 8) | sym);
                            }
                        }
                    }
                    ++code;
                    ++k;
                }
                maxcode[len] = code - 1;
            } else {
                maxcode[len] = -1;
            }
            code <<= 1;
        }
        valid = true;
    }
};

struct JpegBitReader {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t pos = 0;
    uint32_t bitbuf = 0;
    int nbits = 0;
    bool hit_marker = false;
    uint8_t marker = 0;

    void reset_bits() noexcept {
        bitbuf = 0;
        nbits = 0;
        hit_marker = false;
        marker = 0;
    }

    inline void refill() noexcept {
        while (nbits <= 24 && pos < size && !hit_marker) {
            uint8_t b = data[pos++];
            if (b == 0xFF) {
                while (pos < size && data[pos] == 0xFF) ++pos;
                if (pos >= size) { hit_marker = true; break; }
                uint8_t next = data[pos++];
                if (next == 0x00) {
                    bitbuf = (bitbuf << 8) | 0xFF;
                    nbits += 8;
                } else {
                    hit_marker = true;
                    marker = next;
                    break;
                }
            } else {
                bitbuf = (bitbuf << 8) | b;
                nbits += 8;
            }
        }
    }

    inline int get_bits(int n) noexcept {
        if (n <= 0 || n > 16) return 0;
        if (nbits < n) refill();
        if (nbits < n) {
            int avail = nbits;
            int v = (avail > 0) ? static_cast<int>((bitbuf << (n - avail)) & ((1u << n) - 1u)) : 0;
            nbits = 0;
            return v;
        }
        nbits -= n;
        return static_cast<int>((bitbuf >> nbits) & ((1u << n) - 1u));
    }

    inline int decode_huff(const JpegHuff& h) noexcept {
        if (!h.valid) return -1;
        if (nbits < 8) refill();
        if (nbits >= 8) {
            uint8_t top = static_cast<uint8_t>((bitbuf >> (nbits - 8)) & 0xFF);
            uint16_t f = h.fast[top];
            if (f != 0) {
                nbits -= (f >> 8);
                return f & 0xFF;
            }
        }
        int code = 0;
        for (int len = 1; len <= 16; ++len) {
            if (nbits < 1) refill();
            if (nbits < 1) return -1;
            --nbits;
            code = (code << 1) | static_cast<int>((bitbuf >> nbits) & 1u);
            if (h.maxcode[len] >= 0 && code <= h.maxcode[len]) {
                int idx = h.valoffset[len] + code;
                if (idx >= 0 && idx < 256) return h.huffval[idx];
                return -1;
            }
        }
        return -1;
    }

    static inline int extend(int v, int t) noexcept {
        if (t <= 0 || t > 16) return 0;
        int vt = 1 << (t - 1);
        return (v < vt) ? (v + (-1 << t) + 1) : v;
    }
};

// Exact separable float IDCT (fast & crisp)
void idct_8x8(const int32_t coeff[64], const uint16_t qt[64], uint8_t out[64]) noexcept {
    static const float COS_TAB[8][8] = {
        { 0.35355339f,  0.35355339f,  0.35355339f,  0.35355339f,  0.35355339f,  0.35355339f,  0.35355339f,  0.35355339f},
        { 0.49039264f,  0.41573481f,  0.27778512f,  0.09754516f, -0.09754516f, -0.27778512f, -0.41573481f, -0.49039264f},
        { 0.46193977f,  0.19134172f, -0.19134172f, -0.46193977f, -0.46193977f, -0.19134172f,  0.19134172f,  0.46193977f},
        { 0.41573481f, -0.09754516f, -0.49039264f, -0.27778512f,  0.27778512f,  0.49039264f,  0.09754516f, -0.41573481f},
        { 0.35355339f, -0.35355339f, -0.35355339f,  0.35355339f,  0.35355339f, -0.35355339f, -0.35355339f,  0.35355339f},
        { 0.27778512f, -0.49039264f,  0.09754516f,  0.41573481f, -0.41573481f, -0.09754516f,  0.49039264f, -0.27778512f},
        { 0.19134172f, -0.46193977f,  0.46193977f, -0.19134172f, -0.19134172f,  0.46193977f, -0.46193977f,  0.19134172f},
        { 0.09754516f, -0.27778512f,  0.41573481f, -0.49039264f,  0.49039264f, -0.41573481f,  0.27778512f, -0.09754516f}
    };

    float deq[64];
    for (int i = 0; i < 64; ++i) deq[i] = static_cast<float>(coeff[i]) * static_cast<float>(qt[i]);

    float tmp[64];
    for (int r = 0; r < 8; ++r) {
        const float* row = deq + r * 8;
        for (int x = 0; x < 8; ++x) {
            float s = 0.0f;
            for (int u = 0; u < 8; ++u) s += row[u] * COS_TAB[u][x];
            tmp[r * 8 + x] = s;
        }
    }
    for (int x = 0; x < 8; ++x) {
        for (int y = 0; y < 8; ++y) {
            float s = 0.0f;
            for (int v = 0; v < 8; ++v) s += tmp[v * 8 + x] * COS_TAB[v][y];
            float sc = std::isfinite(s) ? std::clamp(s + 128.5f, 0.0f, 255.0f) : 0.0f;
            int val = static_cast<int>(std::floor(sc));
            out[y * 8 + x] = static_cast<uint8_t>(std::clamp(val, 0, 255));
        }
    }
}

inline uint8_t clamp_u8(int v) noexcept {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

} // namespace

DecodedImage decode_jpeg(std::span<const uint8_t> input, int pdf_color_transform, bool dc_only) {
    DecodedImage img;
    if (input.size() < 4) return img;

    // Locate SOI (0xFF 0xD8)
    size_t pos = 0;
    while (pos + 1 < input.size() && !(input[pos] == 0xFF && input[pos + 1] == 0xD8)) ++pos;
    if (pos + 1 >= input.size()) return img;
    pos += 2;

    uint16_t qtabs[4][64]{};
    JpegHuff dc_huff[4], ac_huff[4];
    int restart_interval = 0;
    bool progressive = false;
    int adobe_transform = -1; // 0=unknown/RGB/CMYK, 1=YCbCr, 2=YCCK
    bool has_jfif = false;

    struct Comp {
        int id = 0;
        int h = 1, v = 1;
        int qid = 0;
        int dc_id = 0, ac_id = 0;
        int dc_pred = 0;
        int blocks_w = 0, blocks_h = 0;
        std::vector<int32_t> coeffs; // blocks_w * blocks_h * 64
        std::vector<uint8_t> pixels; // (blocks_w*8) * (blocks_h*8)
    };
    std::vector<Comp> comps;
    int width = 0, height = 0, max_h = 1, max_v = 1;
    int mcu_w = 0, mcu_h = 0;
    bool has_decoded_scan = false;

    auto read_u16 = [&](size_t p) -> uint16_t {
        return static_cast<uint16_t>((input[p] << 8) | input[p + 1]);
    };

    while (pos + 1 < input.size()) {
        // Find next marker
        while (pos < input.size() && input[pos] != 0xFF) ++pos;
        while (pos < input.size() && input[pos] == 0xFF) ++pos;
        if (pos >= input.size()) break;
        uint8_t m = input[pos++];

        if (m == 0xD9) break; // EOI
        if (m == 0x00 || (m >= 0xD0 && m <= 0xD7) || m == 0x01) continue;

        if (pos + 2 > input.size()) break;
        uint16_t seg_len = read_u16(pos);
        if (seg_len < 2 || pos + seg_len > input.size()) break;
        size_t seg_start = pos + 2;
        size_t seg_end = pos + seg_len;
        pos = seg_end;

        if (m == 0xDB) { // DQT
            size_t p = seg_start;
            while (p < seg_end) {
                uint8_t pq_tq = input[p++];
                int prec = (pq_tq >> 4) & 0xF;
                int tq = pq_tq & 0xF;
                if (tq >= 4) break;
                if (prec == 0) {
                    if (p + 64 > seg_end) break;
                    for (int i = 0; i < 64; ++i) qtabs[tq][ZIGZAG[i]] = input[p++];
                } else {
                    if (p + 128 > seg_end) break;
                    for (int i = 0; i < 64; ++i) {
                        qtabs[tq][ZIGZAG[i]] = read_u16(p);
                        p += 2;
                    }
                }
            }
        } else if (m == 0xC4) { // DHT
            size_t p = seg_start;
            while (p < seg_end) {
                uint8_t tc_th = input[p++];
                int tc = (tc_th >> 4) & 0xF;
                int th = tc_th & 0xF;
                if (th >= 4 || p + 16 > seg_end) break;
                JpegHuff& h = (tc == 0) ? dc_huff[th] : ac_huff[th];
                int total = 0;
                for (int i = 1; i <= 16; ++i) { h.bits[i] = input[p++]; total += h.bits[i]; }
                if (total > 256 || p + static_cast<size_t>(total) > seg_end) break;
                for (int i = 0; i < total; ++i) h.huffval[i] = input[p++];
                h.build();
            }
        } else if (m == 0xDD) { // DRI
            if (seg_len >= 4) restart_interval = read_u16(seg_start);
        } else if (m == 0xE0) { // APP0 JFIF
            if (seg_end - seg_start >= 5 && std::memcmp(input.data() + seg_start, "JFIF\0", 5) == 0) {
                has_jfif = true;
            }
        } else if (m == 0xEE) { // APP14 Adobe
            if (seg_end - seg_start >= 12 && std::memcmp(input.data() + seg_start, "Adobe", 5) == 0) {
                adobe_transform = input[seg_start + 11];
            }
        } else if (m == 0xC0 || m == 0xC1 || m == 0xC2) { // SOF0, SOF1, SOF2
            progressive = (m == 0xC2);
            if (seg_end - seg_start < 6) return img;
            // int precision = input[seg_start];
            height = read_u16(seg_start + 1);
            width = read_u16(seg_start + 3);
            int ncomp = input[seg_start + 5];
            const uint64_t max_px = dc_only ? 1'000'000'000ULL : 200'000'000ULL;
            if (width <= 0 || height <= 0 || width > 65535 || height > 65535 ||
                static_cast<uint64_t>(width) * height > max_px ||
                (ncomp != 1 && ncomp != 3 && ncomp != 4) ||
                seg_start + 6 + static_cast<size_t>(ncomp) * 3 > seg_end) {
                return img;
            }
            comps.resize(static_cast<size_t>(ncomp));
            max_h = max_v = 1;
            for (int i = 0; i < ncomp; ++i) {
                size_t cp = seg_start + 6 + static_cast<size_t>(i) * 3;
                comps[i].id = input[cp];
                comps[i].h = std::clamp((input[cp + 1] >> 4) & 0xF, 1, 4);
                comps[i].v = std::clamp(input[cp + 1] & 0xF, 1, 4);
                comps[i].qid = std::clamp(input[cp + 2] & 0xF, 0, 3);
                max_h = std::max(max_h, comps[i].h);
                max_v = std::max(max_v, comps[i].v);
            }
            mcu_w = (width + max_h * 8 - 1) / (max_h * 8);
            mcu_h = (height + max_v * 8 - 1) / (max_v * 8);
            const size_t blk_stride = (dc_only && width >= 16 && height >= 16) ? 1 : 64;
            uint64_t total_coeffs = 0;
            for (const auto& c : comps) {
                total_coeffs += static_cast<uint64_t>(mcu_w * c.h) * static_cast<uint64_t>(mcu_h * c.v) * blk_stride;
            }
            // Cap total coefficient buffer at 256 MB (64M int32) before entropy decoding
            if (total_coeffs > 64'000'000ULL) return img;
            for (auto& c : comps) {
                c.blocks_w = mcu_w * c.h;
                c.blocks_h = mcu_h * c.v;
                c.coeffs.assign(static_cast<size_t>(c.blocks_w) * c.blocks_h * blk_stride, 0);
            }
        } else if (m == 0xDA) { // SOS
            if (comps.empty() || seg_end - seg_start < 4) { if (has_decoded_scan) break; return img; }
            int ns = input[seg_start];
            if (seg_start + 1 + static_cast<size_t>(ns) * 2 + 3 > seg_end) { if (has_decoded_scan) break; return img; }
            std::vector<int> scan_comps;
            bool bad_tbl = false;
            for (int i = 0; i < ns; ++i) {
                int cid = input[seg_start + 1 + i * 2];
                uint8_t td_ta = input[seg_start + 2 + i * 2];
                for (size_t k = 0; k < comps.size(); ++k) {
                    if (comps[k].id == cid) {
                        int td = (td_ta >> 4) & 0xF;
                        int ta = td_ta & 0xF;
                        if (td >= 4 || ta >= 4) { bad_tbl = true; break; }
                        comps[k].dc_id = td;
                        comps[k].ac_id = ta;
                        scan_comps.push_back(static_cast<int>(k));
                        break;
                    }
                }
                if (bad_tbl) break;
            }
            if (bad_tbl) { if (has_decoded_scan) break; return img; }
            size_t sp = seg_start + 1 + static_cast<size_t>(ns) * 2;
            int ss = input[sp];
            int se = input[sp + 1];
            int ah = (input[sp + 2] >> 4) & 0xF;
            int al = input[sp + 2] & 0xF;
            if (ss > 63 || se > 63 || ss > se || (progressive && ss == 0 && se != 0) ||
                (progressive && ss > 0 && scan_comps.size() != 1) || al > 13) {
                if (has_decoded_scan) break;
                return img;
            }

            // When dc_only is requested on a progressive JPEG, AC scans (ss > 0) do not affect DC!
            if (dc_only && progressive && ss > 0) {
                size_t scan_p = pos;
                while (scan_p + 1 < input.size()) {
                    if (input[scan_p] == 0xFF && input[scan_p + 1] != 0x00 &&
                        !(input[scan_p + 1] >= 0xD0 && input[scan_p + 1] <= 0xD7) &&
                        input[scan_p + 1] != 0xFF) {
                        break;
                    }
                    ++scan_p;
                }
                pos = scan_p;
                continue;
            }

            JpegBitReader br{input.data(), input.size(), pos};
            for (auto& c : comps) c.dc_pred = 0;
            int eobrun = 0;
            int mcu_done = 0;

            auto handle_restart = [&]() {
                if (restart_interval > 0 && mcu_done > 0 && (mcu_done % restart_interval) == 0) {
                    // Preserve prefetched non-RST markers (e.g. SOS/EOI) so outer loop can rewind cleanly
                    if (br.hit_marker && !(br.marker >= 0xD0 && br.marker <= 0xD7)) {
                        br.bitbuf = 0;
                        br.nbits = 0;
                        for (auto& c : comps) c.dc_pred = 0;
                        eobrun = 0;
                        return;
                    }
                    // Advance past RSTm marker
                    if (!br.hit_marker) {
                        while (br.pos + 1 < br.size && !(br.data[br.pos] == 0xFF && br.data[br.pos + 1] >= 0xD0 && br.data[br.pos + 1] <= 0xD7)) {
                            ++br.pos;
                        }
                        if (br.pos + 1 < br.size) br.pos += 2;
                    }
                    br.reset_bits();
                    for (auto& c : comps) c.dc_pred = 0;
                    eobrun = 0;
                }
            };

            const bool dc_compact = (dc_only && width >= 16 && height >= 16);
            const size_t blk_stride = dc_compact ? 1 : 64;
            auto decode_block = [&](Comp& c, int32_t* blk) {
                if (!progressive) {
                    // Baseline / Sequential
                    int t = br.decode_huff(dc_huff[c.dc_id]);
                    if (t < 0 || t > 15) return;
                    int diff = (t > 0) ? JpegBitReader::extend(br.get_bits(t), t) : 0;
                    c.dc_pred = static_cast<int>(std::clamp<int64_t>(static_cast<int64_t>(c.dc_pred) + diff, -32768, 32767));
                    blk[0] = c.dc_pred;
                    for (int k = 1; k < 64; ) {
                        int rs = br.decode_huff(ac_huff[c.ac_id]);
                        if (rs <= 0) break; // EOB or error
                        int run = (rs >> 4) & 0xF;
                        int sz = rs & 0xF;
                        if (sz == 0) {
                            if (run == 15) { k += 16; continue; }
                            break;
                        }
                        k += run;
                        if (k >= 64) break;
                        int32_t val = JpegBitReader::extend(br.get_bits(sz), sz);
                        if (!dc_compact) blk[ZIGZAG[k]] = val;
                        ++k;
                    }
                } else {
                    // Progressive JPEG!
                    if (ss == 0 && se == 0) {
                        if (ah == 0) {
                            int t = br.decode_huff(dc_huff[c.dc_id]);
                            if (t < 0 || t > 15) return;
                            int diff = (t > 0) ? JpegBitReader::extend(br.get_bits(t), t) : 0;
                            c.dc_pred = static_cast<int>(std::clamp<int64_t>(static_cast<int64_t>(c.dc_pred) + diff, -32768, 32767));
                            blk[0] = static_cast<int32_t>(static_cast<uint32_t>(c.dc_pred) << al);
                        } else {
                            if (br.get_bits(1)) blk[0] |= (1 << al);
                        }
                    } else if (ss > 0) {
                        if (ah == 0) {
                            if (eobrun > 0) { --eobrun; return; }
                            for (int k = ss; k <= se; ) {
                                int rs = br.decode_huff(ac_huff[c.ac_id]);
                                if (rs < 0) return;
                                int run = (rs >> 4) & 0xF;
                                int sz = rs & 0xF;
                                if (sz == 0) {
                                    if (run == 15) { k += 16; continue; }
                                    eobrun = (1 << run) + br.get_bits(run) - 1;
                                    break;
                                }
                                k += run;
                                if (k > se) break;
                                blk[ZIGZAG[k]] = JpegBitReader::extend(br.get_bits(sz), sz) << al;
                                ++k;
                            }
                        } else {
                            // Progressive AC refinement scan
                            int p1 = 1 << al;
                            int m1 = (-1) << al;
                            int k = ss;
                            if (eobrun == 0) {
                                for (; k <= se; ++k) {
                                    int rs = br.decode_huff(ac_huff[c.ac_id]);
                                    if (rs < 0) return;
                                    int run = (rs >> 4) & 0xF;
                                    int sz = rs & 0xF;
                                    int newval = 0;
                                    if (sz == 1) {
                                        newval = br.get_bits(1) ? p1 : m1;
                                    } else if (sz == 0) {
                                        if (run < 15) {
                                            eobrun = (1 << run) + br.get_bits(run);
                                            break;
                                        }
                                    } else {
                                        return;
                                    }
                                    // Skip `run` zero coefficients while refining non-zeros
                                    while (k <= se) {
                                        int32_t& coef = blk[ZIGZAG[k]];
                                        if (coef != 0) {
                                            if (br.get_bits(1)) {
                                                if ((coef & p1) == 0) coef += (coef > 0 ? p1 : m1);
                                            }
                                        } else {
                                            if (run == 0) { coef = newval; break; }
                                            --run;
                                        }
                                        ++k;
                                    }
                                }
                            }
                            if (eobrun > 0) {
                                for (; k <= se; ++k) {
                                    int32_t& coef = blk[ZIGZAG[k]];
                                    if (coef != 0) {
                                        if (br.get_bits(1)) {
                                            if ((coef & p1) == 0) coef += (coef > 0 ? p1 : m1);
                                        }
                                    }
                                }
                                --eobrun;
                            }
                        }
                    }
                }
            };

            if (scan_comps.size() == 1) {
                // Non-interleaved scan: iterate only over actual image blocks of this component
                Comp& c = comps[scan_comps[0]];
                int bw = (width * c.h + max_h * 8 - 1) / (max_h * 8);
                int bh = (height * c.v + max_v * 8 - 1) / (max_v * 8);
                bw = std::min(bw, c.blocks_w);
                bh = std::min(bh, c.blocks_h);
                for (int by = 0; by < bh; ++by) {
                    for (int bx = 0; bx < bw; ++bx) {
                        handle_restart();
                        decode_block(c, c.coeffs.data() + (static_cast<size_t>(by) * c.blocks_w + bx) * blk_stride);
                        ++mcu_done;
                    }
                }
            } else {
                // Interleaved MCU scan
                for (int my = 0; my < mcu_h; ++my) {
                    for (int mx = 0; mx < mcu_w; ++mx) {
                        handle_restart();
                        for (int ci : scan_comps) {
                            Comp& c = comps[ci];
                            for (int vy = 0; vy < c.v; ++vy) {
                                for (int hx = 0; hx < c.h; ++hx) {
                                    int bx = mx * c.h + hx;
                                    int by = my * c.v + vy;
                                    decode_block(c, c.coeffs.data() + (static_cast<size_t>(by) * c.blocks_w + bx) * blk_stride);
                                }
                            }
                        }
                        ++mcu_done;
                    }
                }
            }

            has_decoded_scan = true;
            // Rewind 2 bytes if reader stopped on a marker so outer loop sees it
            if (br.hit_marker && br.pos >= 2) pos = br.pos - 2;
            else pos = br.pos;
        }
    }

    if (comps.empty() || width <= 0 || height <= 0) return img;

    const bool use_dc = (dc_only && width >= 16 && height >= 16);
    const int out_w = use_dc ? std::max(1, (width + 7) / 8) : width;
    const int out_h = use_dc ? std::max(1, (height + 7) / 8) : height;

    // IDCT all blocks for each component (parallelized for large images, or 1/8 DC-only fast path!)
    for (auto& c : comps) {
        if (use_dc) {
            c.pixels.resize(static_cast<size_t>(c.blocks_w) * c.blocks_h);
            const float scale = static_cast<float>(qtabs[c.qid][0]) * 0.125f;
            auto do_dc_row = [&](size_t by) {
                const int32_t* row_c = c.coeffs.data() + by * static_cast<size_t>(c.blocks_w);
                uint8_t* dst = c.pixels.data() + by * static_cast<size_t>(c.blocks_w);
                for (int bx = 0; bx < c.blocks_w; ++bx) {
                    int val = static_cast<int>(std::floor(static_cast<float>(row_c[bx]) * scale + 128.5f));
                    dst[bx] = clamp_u8(val);
                }
            };
            if (static_cast<size_t>(c.blocks_w) * c.blocks_h >= 4096) {
                ThreadPool::global().parallel_for(static_cast<size_t>(c.blocks_h), do_dc_row);
            } else {
                for (int by = 0; by < c.blocks_h; ++by) do_dc_row(static_cast<size_t>(by));
            }
        } else {
            int pw = c.blocks_w * 8;
            int ph = c.blocks_h * 8;
            c.pixels.resize(static_cast<size_t>(pw) * ph);
            auto do_idct_row = [&](size_t by) {
                for (int bx = 0; bx < c.blocks_w; ++bx) {
                    uint8_t blk[64];
                    idct_8x8(c.coeffs.data() + (by * static_cast<size_t>(c.blocks_w) + bx) * 64, qtabs[c.qid], blk);
                    for (int r = 0; r < 8; ++r) {
                        std::memcpy(c.pixels.data() + static_cast<size_t>(by * 8 + r) * pw + bx * 8, blk + r * 8, 8);
                    }
                }
            };
            if (static_cast<size_t>(c.blocks_w) * c.blocks_h >= 512) {
                ThreadPool::global().parallel_for(static_cast<size_t>(c.blocks_h), do_idct_row);
            } else {
                for (int by = 0; by < c.blocks_h; ++by) do_idct_row(static_cast<size_t>(by));
            }
        }
    }

    int ncomp = static_cast<int>(comps.size());
    img.width = out_w;
    img.height = out_h;
    img.components = ncomp;
    img.bpc = 8;
    img.data.resize(static_cast<size_t>(out_w) * out_h * ncomp);

    // Determine color transform:
    // For 3 components: YCbCr unless Adobe APP14 transform == 0 or PDF ColorTransform == 0 or component IDs are 'R','G','B'
    bool do_ycbcr = false;
    bool do_ycck = false;
    if (ncomp == 3) {
        if (pdf_color_transform == 0) do_ycbcr = false;
        else if (pdf_color_transform == 1) do_ycbcr = true;
        else if (adobe_transform == 0) do_ycbcr = false;
        else if (adobe_transform == 1 || has_jfif) do_ycbcr = true;
        else if (comps[0].id == 'R' && comps[1].id == 'G' && comps[2].id == 'B') do_ycbcr = false;
        else do_ycbcr = true;
    } else if (ncomp == 4) {
        img.is_cmyk = true;
        if (pdf_color_transform == 1 || adobe_transform == 2) {
            do_ycck = true;
            img.is_ycck = true;
        }
    }

    auto sample_comp = [&](const Comp& c, int x, int y) -> uint8_t {
        int cw = use_dc ? c.blocks_w : (c.blocks_w * 8);
        int ch = use_dc ? c.blocks_h : (c.blocks_h * 8);
        int sx = std::min((x * c.h) / max_h, cw - 1);
        int sy = std::min((y * c.v) / max_v, ch - 1);
        return c.pixels[static_cast<size_t>(sy) * cw + sx];
    };

    auto conv_row = [&](size_t yi) {
        int y = static_cast<int>(yi);
        uint8_t* dst = img.data.data() + yi * static_cast<size_t>(out_w) * ncomp;
        for (int x = 0; x < out_w; ++x) {
            if (ncomp == 1) {
                dst[x] = sample_comp(comps[0], x, y);
            } else if (ncomp == 3) {
                int c0 = sample_comp(comps[0], x, y);
                int c1 = sample_comp(comps[1], x, y);
                int c2 = sample_comp(comps[2], x, y);
                if (do_ycbcr) {
                    float Y = static_cast<float>(c0);
                    float Cb = static_cast<float>(c1 - 128);
                    float Cr = static_cast<float>(c2 - 128);
                    dst[x * 3 + 0] = clamp_u8(static_cast<int>(std::floor(Y + 1.402f * Cr + 0.5f)));
                    dst[x * 3 + 1] = clamp_u8(static_cast<int>(std::floor(Y - 0.344136f * Cb - 0.714136f * Cr + 0.5f)));
                    dst[x * 3 + 2] = clamp_u8(static_cast<int>(std::floor(Y + 1.772f * Cb + 0.5f)));
                } else {
                    dst[x * 3 + 0] = static_cast<uint8_t>(c0);
                    dst[x * 3 + 1] = static_cast<uint8_t>(c1);
                    dst[x * 3 + 2] = static_cast<uint8_t>(c2);
                }
            } else if (ncomp == 4) {
                int c0 = sample_comp(comps[0], x, y);
                int c1 = sample_comp(comps[1], x, y);
                int c2 = sample_comp(comps[2], x, y);
                int c3 = sample_comp(comps[3], x, y);
                if (do_ycck) {
                    // YCCK -> inverted RGB (which equals CMY in Adobe convention) + K
                    float Y = static_cast<float>(c0);
                    float Cb = static_cast<float>(c1 - 128);
                    float Cr = static_cast<float>(c2 - 128);
                    int r = clamp_u8(static_cast<int>(std::floor(Y + 1.402f * Cr + 0.5f)));
                    int g = clamp_u8(static_cast<int>(std::floor(Y - 0.344136f * Cb - 0.714136f * Cr + 0.5f)));
                    int b = clamp_u8(static_cast<int>(std::floor(Y + 1.772f * Cb + 0.5f)));
                    dst[x * 4 + 0] = static_cast<uint8_t>(255 - r);
                    dst[x * 4 + 1] = static_cast<uint8_t>(255 - g);
                    dst[x * 4 + 2] = static_cast<uint8_t>(255 - b);
                    dst[x * 4 + 3] = static_cast<uint8_t>(c3);
                } else {
                    // Adobe CMYK JPEG stores inverted values (255 - C, etc.) when APP14 is present,
                    // whereas PDF raw DeviceCMYK DCT stores direct or inverted depending on Decode.
                    // In PDF ISO 32000 §7.4.8, when ColorTransform=0 or no Adobe transform, raw samples are passed as-is!
                    dst[x * 4 + 0] = static_cast<uint8_t>(c0);
                    dst[x * 4 + 1] = static_cast<uint8_t>(c1);
                    dst[x * 4 + 2] = static_cast<uint8_t>(c2);
                    dst[x * 4 + 3] = static_cast<uint8_t>(c3);
                }
            }
        }
    };
    if (static_cast<size_t>(out_w) * out_h >= 65536) {
        ThreadPool::global().parallel_for(static_cast<size_t>(out_h), conv_row);
    } else {
        for (int y = 0; y < out_h; ++y) conv_row(static_cast<size_t>(y));
    }

    img.ok = true;
    return img;
}

} // namespace orwink::codecs
