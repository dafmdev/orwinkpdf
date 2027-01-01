#include "codecs.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <unordered_map>

namespace orwink::codecs {

namespace {

// ITU-T T.88 MQ Arithmetic Decoder
struct MqState {
    uint16_t qe;
    uint8_t nmps;
    uint8_t nlps;
    uint8_t sw;
};

static constexpr MqState MQ_TABLE[47] = {
    {0x5601,1,1,1},{0x3401,2,6,0},{0x1801,3,9,0},{0x0AC1,4,12,0},{0x0521,5,29,0},{0x0221,38,33,0},
    {0x5601,7,6,1},{0x5401,8,14,0},{0x4801,9,14,0},{0x3801,10,14,0},{0x3001,11,17,0},{0x2401,12,18,0},
    {0x1C01,13,20,0},{0x1601,29,21,0},{0x5601,15,14,1},{0x5401,16,14,0},{0x5101,17,15,0},{0x4801,18,16,0},
    {0x3801,19,17,0},{0x3401,20,18,0},{0x3001,21,19,0},{0x2801,22,19,0},{0x2401,23,20,0},{0x2201,24,21,0},
    {0x1C01,25,22,0},{0x1801,26,23,0},{0x1601,27,24,0},{0x1401,28,25,0},{0x1201,29,26,0},{0x1101,30,27,0},
    {0x0AC1,31,28,0},{0x09C1,32,29,0},{0x08A1,33,30,0},{0x0521,34,31,0},{0x0441,35,32,0},{0x02A1,36,33,0},
    {0x0221,37,34,0},{0x0141,38,35,0},{0x0111,39,36,0},{0x0085,40,37,0},{0x0049,41,38,0},{0x0025,42,39,0},
    {0x0015,43,40,0},{0x0009,44,41,0},{0x0005,45,42,0},{0x0001,45,43,0},{0x5601,46,46,0}
};

struct MqDecoder {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t pos = 0;
    uint32_t C = 0;
    uint32_t A = 0x8000;
    int CT = 0;

    void init(const uint8_t* d, size_t sz) noexcept {
        data = d; size = sz; pos = 0;
        C = (sz > 0 ? static_cast<uint32_t>(d[0]) : 0xFFu) << 16;
        byte_in();
        C <<= 7;
        CT -= 7;
        A = 0x8000;
    }

    uint8_t cur_byte() const noexcept { return pos < size ? data[pos] : 0xFF; }
    uint8_t next_byte() const noexcept { return (pos + 1) < size ? data[pos + 1] : 0xFF; }
    size_t overrun = 0;

    void byte_in() noexcept {
        if (pos >= size) {
            ++overrun;
            C += 0xFF00;
            CT = 8;
            return;
        }
        if (cur_byte() == 0xFF) {
            uint8_t b1 = next_byte();
            if (b1 > 0x8F) {
                C += 0xFF00;
                CT = 8;
            } else {
                ++pos;
                C += static_cast<uint32_t>(b1) << 9;
                CT = 7;
            }
        } else {
            ++pos;
            C += static_cast<uint32_t>(cur_byte()) << 8;
            CT = 8;
        }
    }

    int decode(uint8_t& cx) noexcept {
        if (overrun > 64) return 0;
        uint8_t idx = cx >> 1;
        uint8_t mps = cx & 1;
        const MqState& st = MQ_TABLE[idx];
        A -= st.qe;
        int d;
        if ((C >> 16) < st.qe) {
            // LPS exchange
            if (A < st.qe) {
                d = mps;
                cx = static_cast<uint8_t>((st.nmps << 1) | mps);
            } else {
                d = mps ^ 1;
                uint8_t nm = st.sw ? (mps ^ 1) : mps;
                cx = static_cast<uint8_t>((st.nlps << 1) | nm);
            }
            A = st.qe;
            do {
                if (CT == 0) byte_in();
                A <<= 1; C <<= 1; --CT;
            } while ((A & 0x8000) == 0);
        } else {
            C -= static_cast<uint32_t>(st.qe) << 16;
            if ((A & 0x8000) == 0) {
                if (A < st.qe) {
                    d = mps ^ 1;
                    uint8_t nm = st.sw ? (mps ^ 1) : mps;
                    cx = static_cast<uint8_t>((st.nlps << 1) | nm);
                } else {
                    d = mps;
                    cx = static_cast<uint8_t>((st.nmps << 1) | mps);
                }
                do {
                    if (CT == 0) byte_in();
                    A <<= 1; C <<= 1; --CT;
                } while ((A & 0x8000) == 0);
            } else {
                d = mps;
            }
        }
        return d;
    }

    // Annex A integer decoder (returns false on OOB)
    bool decode_int(uint8_t ctx[512], int32_t& out) noexcept {
        int prev = 1;
        auto bit = [&]() -> int {
            int d = decode(ctx[prev]);
            if (prev < 256) prev = (prev << 1) | d;
            else prev = (((prev << 1) | d) & 511) | 256;
            return d;
        };
        int s = bit();
        int64_t v = 0;
        if (bit() == 0) {
            for (int i = 0; i < 2; ++i) v = (v << 1) | bit();
        } else if (bit() == 0) {
            for (int i = 0; i < 4; ++i) v = (v << 1) | bit();
            v += 4;
        } else if (bit() == 0) {
            for (int i = 0; i < 6; ++i) v = (v << 1) | bit();
            v += 20;
        } else if (bit() == 0) {
            for (int i = 0; i < 8; ++i) v = (v << 1) | bit();
            v += 84;
        } else if (bit() == 0) {
            for (int i = 0; i < 12; ++i) v = (v << 1) | bit();
            v += 340;
        } else {
            for (int i = 0; i < 32; ++i) v = (v << 1) | bit();
            v += 4436;
        }
        if (s == 1 && v == 0) return false; // OOB
        out = static_cast<int32_t>(s ? -v : v);
        return true;
    }

    uint32_t decode_iaid(std::vector<uint8_t>& ctx, int code_len) noexcept {
        int prev = 1;
        for (int i = 0; i < code_len; ++i) {
            int d = decode(ctx[prev]);
            prev = (prev << 1) | d;
        }
        return static_cast<uint32_t>(prev - (1 << code_len));
    }
};

struct Bitmap {
    int w = 0, h = 0;
    std::vector<uint8_t> px; // 0 or 1 per pixel

    void alloc(int width, int height, uint8_t fill = 0) {
        w = width; h = height;
        px.assign(static_cast<size_t>(w) * static_cast<size_t>(h), fill);
    }

    inline uint8_t get(int x, int y) const noexcept {
        if (x < 0 || y < 0 || x >= w || y >= h) return 0;
        return px[static_cast<size_t>(y) * w + x];
    }

    inline void set(int x, int y, uint8_t v) noexcept {
        if (x >= 0 && y >= 0 && x < w && y < h) {
            px[static_cast<size_t>(y) * w + x] = v;
        }
    }

    void composite(const Bitmap& src, int64_t dx, int64_t dy, int op) {
        if (src.w <= 0 || src.h <= 0 || w <= 0 || h <= 0) return;
        int64_t x0 = std::max<int64_t>(0, dx);
        int64_t y0 = std::max<int64_t>(0, dy);
        int64_t x1 = std::min<int64_t>(w, dx + src.w);
        int64_t y1 = std::min<int64_t>(h, dy + src.h);
        if (x0 >= x1 || y0 >= y1) return;

        for (int64_t y = y0; y < y1; ++y) {
            uint8_t* drow = px.data() + static_cast<size_t>(y) * w;
            const uint8_t* srow = src.px.data() + static_cast<size_t>(y - dy) * src.w;
            for (int64_t x = x0; x < x1; ++x) {
                uint8_t s = srow[x - dx];
                uint8_t d = drow[x];
                switch (op) {
                case 0: drow[x] = d | s; break;          // OR
                case 1: drow[x] = d & s; break;          // AND
                case 2: drow[x] = d ^ s; break;          // XOR
                case 3: drow[x] = (d ^ s) ^ 1; break;    // XNOR
                case 4: drow[x] = s; break;              // REPLACE
                default: drow[x] = d | s; break;
                }
            }
        }
    }
};

// Generic Region MQ decoder (templates 0..3, AT pixels, TPGDON, optional skip bitmap)
void decode_generic_mq(MqDecoder& mq, Bitmap& bm, int tmpl, bool tpgdon, const int8_t at[8],
                       std::vector<uint8_t>& gb_ctx, const std::vector<uint8_t>* skip_mask = nullptr) {
    int ltp = 0;
    for (int y = 0; y < bm.h; ++y) {
        if (tpgdon) {
            int sltp_ctx = (tmpl == 0) ? 0x9B25 : (tmpl == 1 ? 0x0795 : (tmpl == 2 ? 0x00E5 : 0x0195));
            ltp ^= mq.decode(gb_ctx[sltp_ctx]);
            if (ltp) {
                if (y > 0) {
                    std::memcpy(bm.px.data() + static_cast<size_t>(y) * bm.w,
                                bm.px.data() + static_cast<size_t>(y - 1) * bm.w,
                                static_cast<size_t>(bm.w));
                }
                continue;
            }
        }
        for (int x = 0; x < bm.w; ++x) {
            if (skip_mask && (*skip_mask)[static_cast<size_t>(y) * bm.w + x]) {
                bm.set(x, y, 0);
                continue;
            }
            uint32_t cx = 0;
            if (tmpl == 0) {
                // ITU-T T.88 Figure 3 (exact bit positions matching SLTP 0x9B25)
                cx = (bm.get(x + at[6], y + at[7]) << 15) |
                     (bm.get(x - 1, y - 2) << 14) | (bm.get(x, y - 2) << 13) | (bm.get(x + 1, y - 2) << 12) |
                     (bm.get(x + at[4], y + at[5]) << 11) |
                     (bm.get(x + at[2], y + at[3]) << 10) |
                     (bm.get(x - 2, y - 1) << 9) | (bm.get(x - 1, y - 1) << 8) | (bm.get(x, y - 1) << 7) |
                     (bm.get(x + 1, y - 1) << 6) | (bm.get(x + 2, y - 1) << 5) |
                     (bm.get(x + at[0], y + at[1]) << 4) |
                     (bm.get(x - 4, y) << 3) | (bm.get(x - 3, y) << 2) |
                     (bm.get(x - 2, y) << 1) | bm.get(x - 1, y);
            } else if (tmpl == 1) {
                cx = (bm.get(x - 1, y - 2) << 12) | (bm.get(x, y - 2) << 11) |
                     (bm.get(x + 1, y - 2) << 10) | (bm.get(x + 2, y - 2) << 9) |
                     (bm.get(x - 2, y - 1) << 8) | (bm.get(x - 1, y - 1) << 7) |
                     (bm.get(x, y - 1) << 6) | (bm.get(x + 1, y - 1) << 5) |
                     (bm.get(x + 2, y - 1) << 4) | (bm.get(x + at[0], y + at[1]) << 3) |
                     (bm.get(x - 3, y) << 2) | (bm.get(x - 2, y) << 1) | bm.get(x - 1, y);
            } else if (tmpl == 2) {
                cx = (bm.get(x - 1, y - 2) << 9) | (bm.get(x, y - 2) << 8) |
                     (bm.get(x + 1, y - 2) << 7) | (bm.get(x - 2, y - 1) << 6) |
                     (bm.get(x - 1, y - 1) << 5) | (bm.get(x, y - 1) << 4) |
                     (bm.get(x + 1, y - 1) << 3) | (bm.get(x + at[0], y + at[1]) << 2) |
                     (bm.get(x - 2, y) << 1) | bm.get(x - 1, y);
            } else {
                // ITU-T T.88 Figure 6 (exact bit positions matching SLTP 0x0195)
                cx = (bm.get(x - 3, y - 1) << 9) | (bm.get(x - 2, y - 1) << 8) |
                     (bm.get(x - 1, y - 1) << 7) | (bm.get(x, y - 1) << 6) |
                     (bm.get(x + 1, y - 1) << 5) | (bm.get(x + at[0], y + at[1]) << 4) |
                     (bm.get(x - 4, y) << 3) | (bm.get(x - 3, y) << 2) |
                     (bm.get(x - 2, y) << 1) | bm.get(x - 1, y);
            }
            bm.set(x, y, static_cast<uint8_t>(mq.decode(gb_ctx[cx])));
        }
    }
}

void decode_refinement_mq(MqDecoder& mq, Bitmap& bm, const Bitmap& ref,
                          int dx, int dy, int gr_tmpl, bool tpgron, const int8_t at[4],
                          std::vector<uint8_t>& gr_ctx) {
    int ltp = 0;
    for (int y = 0; y < bm.h; ++y) {
        if (tpgron) {
            int sltp_ctx = (gr_tmpl == 0) ? 0x0010 : 0x0008;
            ltp ^= mq.decode(gr_ctx[sltp_ctx]);
        }
        for (int x = 0; x < bm.w; ++x) {
            int rx = x - dx;
            int ry = y - dy;
            if (ltp) {
                uint8_t r0 = ref.get(rx, ry);
                bool same = true;
                for (int oy = -1; oy <= 1 && same; ++oy)
                    for (int ox = -1; ox <= 1; ++ox)
                        if (ref.get(rx + ox, ry + oy) != r0) { same = false; break; }
                if (same) { bm.set(x, y, r0); continue; }
            }
            uint32_t cx = 0;
            if (gr_tmpl == 0) {
                cx = (bm.get(x + at[0], y + at[1]) << 12) |
                     (bm.get(x, y - 1) << 11) | (bm.get(x + 1, y - 1) << 10) |
                     (bm.get(x - 1, y) << 9) |
                     (ref.get(rx + at[2], ry + at[3]) << 8) |
                     (ref.get(rx, ry - 1) << 7) | (ref.get(rx + 1, ry - 1) << 6) |
                     (ref.get(rx - 1, ry) << 5) | (ref.get(rx, ry) << 4) | (ref.get(rx + 1, ry) << 3) |
                     (ref.get(rx - 1, ry + 1) << 2) | (ref.get(rx, ry + 1) << 1) | ref.get(rx + 1, ry + 1);
            } else {
                cx = (bm.get(x - 1, y - 1) << 9) | (bm.get(x, y - 1) << 8) |
                     (bm.get(x + 1, y - 1) << 7) | (bm.get(x - 1, y) << 6) |
                     (ref.get(rx, ry - 1) << 5) | (ref.get(rx - 1, ry) << 4) |
                     (ref.get(rx, ry) << 3) | (ref.get(rx + 1, ry) << 2) |
                     (ref.get(rx, ry + 1) << 1) | ref.get(rx + 1, ry + 1);
            }
            bm.set(x, y, static_cast<uint8_t>(mq.decode(gr_ctx[cx])));
        }
    }
}

// ============================================================
// JBIG2 Standard Huffman Tables (B.1 - B.15)
// ============================================================
struct JbHuffLine {
    int32_t range_low;
    int preflen;
    int rangelen;
    bool is_lower = false;
    bool is_oob = false;
};

struct JbHuffTable {
    struct Entry {
        uint32_t code;
        int preflen;
        int rangelen;
        int32_t range_low;
        bool is_lower;
        bool is_oob;
    };
    std::vector<Entry> entries;
    int max_len = 0;
    // Fast O(1) lookup indexed by (preflen, code) for any table size (handles 262,144-symbol tables!)
    std::unordered_map<uint64_t, uint32_t> fast_map;

    void build(const std::vector<JbHuffLine>& lines) {
        entries.clear();
        fast_map.clear();
        max_len = 0;
        for (const auto& l : lines) max_len = std::max(max_len, l.preflen);
        std::vector<int> lencount(static_cast<size_t>(max_len + 1), 0);
        for (const auto& l : lines) if (l.preflen > 0) lencount[l.preflen]++;
        std::vector<uint32_t> firstcode(static_cast<size_t>(max_len + 1), 0);
        uint32_t code = 0;
        for (int len = 1; len <= max_len; ++len) {
            firstcode[len] = code;
            code = (code + static_cast<uint32_t>(lencount[len])) << 1;
        }
        std::vector<uint32_t> nextcode = firstcode;
        entries.reserve(lines.size());
        fast_map.reserve(lines.size() * 2);
        for (const auto& l : lines) {
            if (l.preflen > 0) {
                uint32_t c = nextcode[l.preflen]++;
                uint32_t idx = static_cast<uint32_t>(entries.size());
                entries.push_back({c, l.preflen, l.rangelen, l.range_low, l.is_lower, l.is_oob});
                fast_map[(static_cast<uint64_t>(l.preflen) << 32) | c] = idx;
            }
        }
    }
};

struct JbBitReader {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t bit_pos = 0;

    bool eof() const noexcept { return bit_pos >= size * 8; }
    uint32_t read_bits(int n) noexcept {
        uint32_t v = 0;
        for (int i = 0; i < n; ++i) {
            size_t bp = bit_pos + i;
            uint32_t b = (bp < size * 8) ? ((data[bp >> 3] >> (7 - (bp & 7))) & 1u) : 0u;
            v = (v << 1) | b;
        }
        bit_pos += n;
        return v;
    }
    void align_byte() noexcept {
        size_t rem = bit_pos & 7;
        if (rem) bit_pos += (8 - rem);
    }

    // Returns false on OOB or error (O(1) per bit via fast_map!)
    bool decode_huff(const JbHuffTable& t, int32_t& out) noexcept {
        uint32_t code = 0;
        for (int len = 1; len <= t.max_len; ++len) {
            if (eof()) return false;
            code = (code << 1) | read_bits(1);
            auto it = t.fast_map.find((static_cast<uint64_t>(len) << 32) | code);
            if (it != t.fast_map.end()) {
                const auto& e = t.entries[it->second];
                if (e.is_oob) return false;
                uint32_t extra = e.rangelen > 0 ? read_bits(e.rangelen) : 0;
                out = e.is_lower ? (e.range_low - static_cast<int32_t>(extra))
                                 : (e.range_low + static_cast<int32_t>(extra));
                return true;
            }
        }
        return false;
    }
};

JbHuffTable make_std_huff(int id) {
    std::vector<JbHuffLine> L;
    switch (id) {
    case 1: // B.1
        L = {{0,1,4},{16,2,8},{272,3,16},{65808,3,32}}; break;
    case 2: // B.2
        L = {{0,1,0},{1,2,0},{2,3,0},{3,4,3},{11,5,6},{75,6,32},{0,6,0,false,true}}; break;
    case 3: // B.3
        L = {{-256,8,8},{-257,8,32,true},{0,1,0},{1,2,0},{2,3,0},{3,4,3},{11,5,6},{75,7,32},{0,6,0,false,true}}; break;
    case 4: // B.4
        L = {{1,1,0},{2,2,0},{3,3,0},{4,4,3},{12,5,6},{76,5,32}}; break;
    case 5: // B.5
        L = {{-255,7,8},{-256,7,32,true},{1,1,0},{2,2,0},{3,3,0},{4,4,3},{12,5,6},{76,6,32}}; break;
    case 6: // B.6
        L = {{-2048,5,10},{-1024,4,9},{-512,4,8},{-256,4,7},{-128,5,6},{-64,5,5},{-32,4,5},
             {0,2,7},{128,3,7},{256,3,8},{512,4,9},{1024,4,10},{-2049,6,32,true},{2048,6,32}}; break;
    case 7: // B.7
        L = {{-1024,4,9},{-512,3,8},{-256,4,7},{-128,5,6},{-64,5,5},{-32,4,5},
             {0,4,5},{32,5,5},{64,5,6},{128,4,7},{256,3,8},{512,3,9},{1024,3,10},{-1025,5,32,true},{2048,5,32}}; break;
    case 8: // B.8
        L = {{-15,8,3},{-7,9,1},{-5,8,1},{-3,9,0},{-2,7,0},{-1,4,0},{0,2,1},{2,5,0},{3,6,0},
             {4,3,4},{20,6,1},{22,4,4},{38,4,5},{70,5,6},{134,5,7},{262,6,7},{390,7,8},{646,6,10},
             {-16,9,32,true},{1670,9,32},{0,2,0,false,true}}; break;
    case 9: // B.9
        L = {{-31,8,4},{-15,9,2},{-11,8,2},{-7,9,1},{-5,7,1},{-3,4,1},{-1,3,1},{1,3,1},
             {3,5,1},{5,6,1},{7,3,5},{39,6,2},{43,4,5},{75,4,6},{139,5,7},{267,5,8},{523,6,8},
             {779,7,9},{1291,6,11},{-32,9,32,true},{3339,9,32},{0,2,0,false,true}}; break;
    case 10: // B.10
        L = {{-21,7,4},{-5,8,0},{-4,7,0},{-3,5,0},{-2,2,2},{2,5,0},{3,6,0},{4,7,0},{5,8,0},
             {6,2,6},{70,5,5},{102,6,5},{134,6,6},{198,6,7},{326,6,8},{582,6,9},{1094,6,10},
             {2118,7,11},{-22,8,32,true},{4166,8,32},{0,2,0,false,true}}; break;
    case 11: // B.11
        L = {{1,1,0},{2,2,1},{4,4,0},{5,4,1},{7,5,1},{9,5,2},{13,6,2},{17,7,2},{21,7,3},{29,7,4},{45,7,5},{77,7,6},{141,7,32}}; break;
    case 12: // B.12
        L = {{1,1,0},{2,2,0},{3,3,1},{5,5,0},{6,5,1},{8,6,1},{10,7,0},{11,7,1},{13,7,2},{17,7,3},{25,7,4},{41,8,5},{73,8,32}}; break;
    case 13: // B.13
        L = {{1,1,0},{2,3,0},{3,4,0},{4,5,0},{5,4,1},{7,3,3},{15,6,1},{17,6,2},{21,6,3},{29,6,4},{45,6,5},{77,7,6},{141,7,32}}; break;
    case 14: // B.14
        L = {{-2,3,0},{-1,3,0},{0,1,0},{1,3,0},{2,3,0}}; break;
    case 15: // B.15
        L = {{-24,7,4},{-8,6,2},{-4,5,1},{-2,4,0},{-1,3,0},{0,1,0},{1,3,0},{2,4,0},{3,5,1},{5,6,2},{9,7,4},{-25,7,32,true},{25,7,32}}; break;
    default: break;
    }
    JbHuffTable t;
    t.build(L);
    return t;
}

JbHuffTable parse_custom_huff(std::span<const uint8_t> seg) {
    JbHuffTable t;
    if (seg.size() < 9) return t;
    uint8_t flags = seg[0];
    bool has_oob = (flags & 1) != 0;
    int htps = ((flags >> 1) & 7) + 1;
    int htrs = ((flags >> 4) & 7) + 1;
    auto r32 = [&](size_t o) -> int32_t {
        return static_cast<int32_t>((static_cast<uint32_t>(seg[o]) << 24) |
                                    (static_cast<uint32_t>(seg[o + 1]) << 16) |
                                    (static_cast<uint32_t>(seg[o + 2]) << 8) | seg[o + 3]);
    };
    int32_t htlow = r32(1);
    int32_t hthigh = r32(5);
    JbBitReader br{seg.data() + 9, seg.size() - 9, 0};
    std::vector<JbHuffLine> lines;
    int32_t cur = htlow;
    int guard = 0;
    while (cur < hthigh && !br.eof() && guard++ < 4096) {
        int pl = static_cast<int>(br.read_bits(htps));
        int rl = static_cast<int>(br.read_bits(htrs));
        lines.push_back({cur, pl, rl, false, false});
        cur += (rl < 31) ? (1 << rl) : (1 << 30);
    }
    int low_pl = static_cast<int>(br.read_bits(htps));
    lines.push_back({htlow - 1, low_pl, 32, true, false});
    int hi_pl = static_cast<int>(br.read_bits(htps));
    lines.push_back({hthigh, hi_pl, 32, false, false});
    if (has_oob) {
        int oob_pl = static_cast<int>(br.read_bits(htps));
        lines.push_back({0, oob_pl, 0, false, true});
    }
    t.build(lines);
    return t;
}

struct Jbig2Context {
    Bitmap page;
    bool page_started = false;
    bool striped = false;
    int stripe_size = 0;
    int default_pixel = 0;
    int default_comb_op = 0;

    struct SavedSdCtx {
        std::vector<uint8_t> gb;
        std::vector<uint8_t> gr;
    };
    using SymPtr = std::shared_ptr<const Bitmap>;
    std::unordered_map<uint32_t, std::vector<SymPtr>> sym_dicts;
    std::unordered_map<uint32_t, SavedSdCtx> sym_dict_ctxs;
    std::unordered_map<uint32_t, std::vector<Bitmap>> pat_dicts;
    std::unordered_map<uint32_t, Bitmap> aux_regions;
    std::unordered_map<uint32_t, JbHuffTable> custom_tables;

    static uint32_t r32(const uint8_t* p) noexcept {
        return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
               (static_cast<uint32_t>(p[2]) << 8) | p[3];
    }
    static uint16_t r16(const uint8_t* p) noexcept {
        return static_cast<uint16_t>((p[0] << 8) | p[1]);
    }

    void ensure_page_height(int64_t need_h) {
        if (!page_started || page.w <= 0 || need_h <= page.h) return;
        if (need_h > 65536) return;
        size_t old_sz = page.px.size();
        page.h = static_cast<int>(need_h);
        page.px.resize(static_cast<size_t>(page.w) * page.h, static_cast<uint8_t>(default_pixel));
        (void)old_sz;
    }

    void process_stream(std::span<const uint8_t> data) {
        size_t pos = 0;
        int seg_guard = 0;
        while (pos + 11 <= data.size() && seg_guard++ < 10000) {
            uint32_t seg_num = r32(data.data() + pos); pos += 4;
            uint8_t flags = data[pos++];
            int seg_type = flags & 0x3F;
            bool page_assoc_4b = (flags & 0x40) != 0;

            uint8_t ref_byte = data[pos++];
            uint32_t ref_count = ref_byte >> 5;
            if (ref_count == 7) {
                if (pos + 3 > data.size()) break;
                ref_count = ((static_cast<uint32_t>(ref_byte & 0x1F) << 24) |
                             (static_cast<uint32_t>(data[pos]) << 16) |
                             (static_cast<uint32_t>(data[pos + 1]) << 8) | data[pos + 2]);
                pos += 3;
                size_t ret_bytes = (ref_count + 1 + 7) / 8;
                if (pos + ret_bytes > data.size()) break;
                pos += ret_bytes;
            }
            if (ref_count > 65536) break;
            int ref_sz = (seg_num <= 256) ? 1 : (seg_num <= 65536 ? 2 : 4);
            if (pos + static_cast<size_t>(ref_count) * ref_sz > data.size()) break;
            std::vector<uint32_t> refs;
            refs.reserve(ref_count);
            for (uint32_t i = 0; i < ref_count; ++i) {
                uint32_t r = 0;
                for (int b = 0; b < ref_sz; ++b) r = (r << 8) | data[pos++];
                refs.push_back(r);
            }

            if (pos + (page_assoc_4b ? 4 : 1) + 4 > data.size()) break;
            pos += page_assoc_4b ? 4 : 1; // page_assoc
            uint32_t seg_len = r32(data.data() + pos); pos += 4;
            size_t avail = data.size() - pos;
            size_t actual_len = (seg_len == 0xFFFFFFFFu) ? avail : std::min<size_t>(seg_len, avail);
            std::span<const uint8_t> body(data.data() + pos, actual_len);
            pos += actual_len;

            if (seg_type == 48 && body.size() >= 19) { // Page Info
                uint32_t pw = r32(body.data());
                uint32_t ph = r32(body.data() + 4);
                uint8_t pflags = body[16];
                default_pixel = (pflags & 4) ? 1 : 0;
                default_comb_op = (pflags >> 3) & 3;
                uint16_t str = r16(body.data() + 17);
                striped = (str & 0x8000) != 0;
                stripe_size = str & 0x7FFF;
                if (pw > 0 && pw <= 65536) {
                    uint32_t init_h_u = (ph == 0xFFFFFFFFu) ? 0u : std::min<uint32_t>(ph, 65536u);
                    if (static_cast<uint64_t>(pw) * init_h_u <= 64'000'000ULL) {
                        page.alloc(static_cast<int>(pw), static_cast<int>(init_h_u), static_cast<uint8_t>(default_pixel));
                        page_started = true;
                    }
                }
            } else if (seg_type == 50 && body.size() >= 4) { // End of Stripe
                uint32_t end_y = r32(body.data());
                ensure_page_height(static_cast<int64_t>(end_y) + 1);
            } else if (seg_type == 53) { // Custom Huffman table
                custom_tables[seg_num] = parse_custom_huff(body);
            } else if (seg_type == 38 || seg_type == 39) { // Immediate Generic Region
                handle_generic(seg_num, body, seg_type == 36, false);
            } else if (seg_type == 36) { // Intermediate Generic Region
                handle_generic(seg_num, body, true, false);
            } else if (seg_type == 40 || seg_type == 42 || seg_type == 43) { // Generic Refinement
                handle_refinement(seg_num, refs, body, seg_type == 40);
            } else if (seg_type == 0) { // Symbol Dictionary
                handle_symdict(seg_num, refs, body);
            } else if (seg_type == 4 || seg_type == 6 || seg_type == 7) { // Text Region
                handle_text(seg_num, refs, body, seg_type == 4);
            } else if (seg_type == 16) { // Pattern Dictionary
                handle_patdict(seg_num, body);
            } else if (seg_type == 20 || seg_type == 22 || seg_type == 23) { // Halftone Region
                handle_halftone(seg_num, refs, body, seg_type == 20);
            } else if (seg_type == 49 || seg_type == 51) { // End of Page / End of File
                break;
            }
        }
    }

    void handle_generic(uint32_t seg_num, std::span<const uint8_t> body, bool intermediate, bool) {
        if (body.size() < 18) return;
        uint32_t rw = r32(body.data());
        uint32_t rh = r32(body.data() + 4);
        int64_t rx = static_cast<int32_t>(r32(body.data() + 8));
        int64_t ry = static_cast<int32_t>(r32(body.data() + 12));
        uint8_t rflags = body[16];
        int comb_op = rflags & 7;
        uint8_t gflags = body[17];
        bool mmr = (gflags & 1) != 0;
        int tmpl = (gflags >> 1) & 3;
        bool tpgdon = (gflags & 8) != 0;

        if (rw == 0 || rh == 0 || rw > 32768 || rh > 32768 || static_cast<uint64_t>(rw) * rh > 64'000'000ULL) return;
        size_t hdr = 18;
        int8_t at[8]{};
        if (!mmr) {
            size_t at_bytes = (tmpl == 0) ? 8 : 2;
            if (body.size() < hdr + at_bytes) return;
            for (size_t i = 0; i < at_bytes; ++i) at[i] = static_cast<int8_t>(body[hdr + i]);
            hdr += at_bytes;
        }
        Bitmap bm;
        bm.alloc(static_cast<int>(rw), static_cast<int>(rh), 0);
        if (mmr) {
            CcittParams cp;
            cp.K = -1; cp.columns = static_cast<int>(rw); cp.rows = static_cast<int>(rh); cp.black_is_1 = true;
            std::vector<uint8_t> bits;
            if (decode_ccitt(body.subspan(hdr), cp, bits)) {
                size_t rbytes = (rw + 7) / 8;
                for (uint32_t y = 0; y < rh; ++y) {
                    for (uint32_t x = 0; x < rw; ++x) {
                        size_t off = y * rbytes + (x >> 3);
                        if (off < bits.size()) bm.set(static_cast<int>(x), static_cast<int>(y), (bits[off] >> (7 - (x & 7))) & 1);
                    }
                }
            }
        } else {
            MqDecoder mq;
            mq.init(body.data() + hdr, body.size() - hdr);
            std::vector<uint8_t> ctx(1 << 16, 0);
            decode_generic_mq(mq, bm, tmpl, tpgdon, at, ctx);
        }

        if (intermediate) {
            aux_regions[seg_num] = std::move(bm);
        } else {
            if (striped) ensure_page_height(ry + rh);
            page.composite(bm, rx, ry, comb_op);
        }
    }

    void handle_refinement(uint32_t seg_num, const std::vector<uint32_t>& refs,
                           std::span<const uint8_t> body, bool intermediate) {
        if (body.size() < 18) return;
        uint32_t rw = r32(body.data());
        uint32_t rh = r32(body.data() + 4);
        int64_t rx = static_cast<int32_t>(r32(body.data() + 8));
        int64_t ry = static_cast<int32_t>(r32(body.data() + 12));
        int comb_op = body[16] & 7;
        uint8_t grflags = body[17];
        int gr_tmpl = grflags & 1;
        bool tpgron = (grflags & 2) != 0;
        if (rw == 0 || rh == 0 || rw > 32768 || rh > 32768) return;
        size_t hdr = 18;
        int8_t at[4]{};
        if (gr_tmpl == 0) {
            if (body.size() < hdr + 4) return;
            for (int i = 0; i < 4; ++i) at[i] = static_cast<int8_t>(body[hdr + i]);
            hdr += 4;
        }
        const Bitmap* ref = &page;
        int dx = -static_cast<int>(rx), dy = -static_cast<int>(ry);
        for (uint32_t r : refs) {
            if (auto it = aux_regions.find(r); it != aux_regions.end()) {
                ref = &it->second; dx = 0; dy = 0; break;
            }
        }
        Bitmap bm;
        bm.alloc(static_cast<int>(rw), static_cast<int>(rh), 0);
        MqDecoder mq;
        mq.init(body.data() + hdr, body.size() - hdr);
        std::vector<uint8_t> ctx(1 << 13, 0);
        decode_refinement_mq(mq, bm, *ref, dx, dy, gr_tmpl, tpgron, at, ctx);
        if (intermediate) aux_regions[seg_num] = std::move(bm);
        else {
            if (striped) ensure_page_height(ry + rh);
            page.composite(bm, rx, ry, comb_op);
        }
    }

    void handle_symdict(uint32_t seg_num, const std::vector<uint32_t>& refs, std::span<const uint8_t> body) {
        if (body.size() < 10) return;
        uint16_t flags = r16(body.data());
        bool huff = (flags & 1) != 0;
        bool refagg = (flags & 2) != 0;
        int huff_dh = (flags >> 2) & 3;
        int huff_dw = (flags >> 4) & 3;
        int huff_bmsize = (flags >> 6) & 1;
        int huff_agginst = (flags >> 7) & 1;
        bool use_ctx = (flags & 0x0100) != 0;
        bool ret_ctx = (flags & 0x0200) != 0;
        int sd_tmpl = (flags >> 10) & 3;
        int sd_rtmpl = (flags >> 12) & 1;

        size_t pos = 2;
        int8_t at[8]{}, rat[4]{};
        if (!huff) {
            size_t at_b = (sd_tmpl == 0) ? 8 : 2;
            if (pos + at_b > body.size()) return;
            for (size_t i = 0; i < at_b; ++i) at[i] = static_cast<int8_t>(body[pos++]);
        }
        if (refagg && sd_rtmpl == 0) {
            if (pos + 4 > body.size()) return;
            for (int i = 0; i < 4; ++i) rat[i] = static_cast<int8_t>(body[pos++]);
        }
        if (pos + 8 > body.size()) return;
        uint32_t num_ex_syms = r32(body.data() + pos); pos += 4;
        uint32_t num_new_syms = r32(body.data() + pos); pos += 4;
        if (num_new_syms > 500000 || num_ex_syms > 500000) return;

        // Collect input symbols and custom Huffman tables from referenced segments (capped to defeat 2^30 jbig2_dobles!)
        constexpr size_t MAX_JBIG2_SYMS = 500000;
        std::vector<SymPtr> in_syms;
        std::vector<const JbHuffTable*> cust_list;
        for (uint32_t r : refs) {
            if (auto it = sym_dicts.find(r); it != sym_dicts.end()) {
                if (in_syms.size() + it->second.size() > MAX_JBIG2_SYMS) return;
                in_syms.insert(in_syms.end(), it->second.begin(), it->second.end());
            }
            if (auto it = custom_tables.find(r); it != custom_tables.end()) {
                cust_list.push_back(&it->second);
            }
        }
        if (in_syms.size() + num_new_syms > MAX_JBIG2_SYMS) return;
        size_t cust_idx = 0;
        auto pick_huff = [&](int sel, int t0, int t1) -> JbHuffTable {
            if (sel == 0) return make_std_huff(t0);
            if (sel == 1) return make_std_huff(t1);
            if (cust_idx < cust_list.size()) return *cust_list[cust_idx++];
            return make_std_huff(t0);
        };

        std::vector<SymPtr> new_syms;
        new_syms.reserve(num_new_syms);

        if (!huff) {
            MqDecoder mq;
            mq.init(body.data() + pos, body.size() - pos);
            std::vector<uint8_t> gb_ctx(1 << 16, 0), gr_ctx(1 << 13, 0);
            if (use_ctx) {
                for (auto it = refs.rbegin(); it != refs.rend(); ++it) {
                    if (auto cit = sym_dict_ctxs.find(*it); cit != sym_dict_ctxs.end()) {
                        gb_ctx = cit->second.gb;
                        gr_ctx = cit->second.gr;
                        break;
                    }
                }
            }
            uint8_t iadh[512]{}, iadw[512]{}, iaex[512]{}, iaai[512]{}, iardx[512]{}, iardy[512]{};
            uint8_t iadt[512]{}, iafs[512]{}, iads[512]{}, iait[512]{}, iari[512]{}, iardw[512]{}, iardh[512]{};
            size_t max_total = in_syms.size() + num_new_syms;
            int sd_id_bits = 0;
            while ((1u << sd_id_bits) < std::max<size_t>(1, max_total)) ++sd_id_bits;
            std::vector<uint8_t> sd_iaid(static_cast<size_t>(1) << (sd_id_bits + 1), 0);

            int32_t hcheight = 0;
            uint32_t decoded = 0;
            while (decoded < num_new_syms) {
                int32_t dh = 0;
                if (!mq.decode_int(iadh, dh)) break;
                hcheight += dh;
                if (hcheight <= 0 || hcheight > 16384) break;
                int32_t symwidth = 0;
                for (int wguard = 0; wguard < 500000; ++wguard) {
                    int32_t dw = 0;
                    if (!mq.decode_int(iadw, dw)) break; // OOB ALWAYS ends height class (even after num_new_syms!)
                    if (decoded >= num_new_syms) break;
                    symwidth += dw;
                    if (symwidth <= 0 || symwidth > 16384) { decoded = num_new_syms; break; }
                    Bitmap sym;
                    sym.alloc(symwidth, hcheight, 0);
                    if (!refagg) {
                        decode_generic_mq(mq, sym, sd_tmpl, false, at, gb_ctx);
                    } else {
                        int32_t ref_inst = 0;
                        if (!mq.decode_int(iaai, ref_inst)) break;
                        if (ref_inst == 1) {
                            uint32_t sid = mq.decode_iaid(sd_iaid, sd_id_bits);
                            int32_t rdx = 0, rdy = 0;
                            mq.decode_int(iardx, rdx);
                            mq.decode_int(iardy, rdy);
                            const Bitmap& ref_bm = (sid < in_syms.size()) ? *in_syms[sid]
                                : ((sid - in_syms.size() < new_syms.size()) ? *new_syms[sid - in_syms.size()] : sym);
                            decode_refinement_mq(mq, sym, ref_bm, rdx, rdy, sd_rtmpl, false, rat, gr_ctx);
                        } else if (ref_inst > 1 && ref_inst <= 4096) {
                            // Aggregate symbol: mini text region with ref_inst instances
                            int32_t strip_t = 0;
                            mq.decode_int(iadt, strip_t);
                            strip_t = -strip_t;
                            int32_t first_s = 0;
                            int32_t adone = 0;
                            while (adone < ref_inst) {
                                int32_t dt = 0;
                                if (!mq.decode_int(iadt, dt)) break;
                                strip_t += dt;
                                int32_t cur_s = 0;
                                bool first = true;
                                // Read inner strip loop until IADS OOB (T.88 §6.4.5 step 3.c)
                                for (int sguard = 0; sguard < 65536; ++sguard) {
                                    int32_t ds = 0;
                                    if (first) {
                                        if (!mq.decode_int(iafs, ds)) break;
                                        first_s += ds; cur_s = first_s; first = false;
                                    } else {
                                        if (!mq.decode_int(iads, ds)) break;
                                        cur_s += ds;
                                    }
                                    if (adone >= ref_inst) continue;
                                    uint32_t sid = mq.decode_iaid(sd_iaid, sd_id_bits);
                                    const Bitmap* g = (sid < in_syms.size()) ? in_syms[sid].get()
                                        : ((sid - in_syms.size() < new_syms.size()) ? new_syms[sid - in_syms.size()].get() : nullptr);
                                    int32_t ri = 0;
                                    mq.decode_int(iari, ri);
                                    Bitmap rbm;
                                    if (g && ri != 0) {
                                        int32_t rdw = 0, rdh = 0, rdx = 0, rdy = 0;
                                        mq.decode_int(iardw, rdw); mq.decode_int(iardh, rdh);
                                        mq.decode_int(iardx, rdx); mq.decode_int(iardy, rdy);
                                        if (g->w + rdw > 0 && g->h + rdh > 0) {
                                            rbm.alloc(g->w + rdw, g->h + rdh, 0);
                                            decode_refinement_mq(mq, rbm, *g, (rdw >> 1) + rdx, (rdh >> 1) + rdy, sd_rtmpl, false, rat, gr_ctx);
                                            g = &rbm;
                                        }
                                    }
                                    if (g) {
                                        // T.88 §6.5.8.2.1 Table 17: REFCORNER = TOPLEFT (1)!
                                        sym.composite(*g, cur_s, strip_t, 0);
                                        cur_s += g->w - 1;
                                    }
                                    ++adone;
                                }
                            }
                            (void)iait;
                        }
                    }
                    new_syms.push_back(std::make_shared<Bitmap>(std::move(sym)));
                    ++decoded;
                }
            }
            // Export flags
            std::vector<SymPtr> exported;
            size_t total_syms = in_syms.size() + new_syms.size();
            size_t idx = 0;
            bool ex_flag = false;
            int ex_guard = 0;
            while (idx < total_syms && ex_guard++ < 1000000) {
                int32_t run = 0;
                if (!mq.decode_int(iaex, run) || run < 0) break;
                if (run == 0 && ex_guard > static_cast<int>(total_syms) + 64) break; // defeats jbig2_exporta_nada!
                for (int32_t k = 0; k < run && idx < total_syms; ++k, ++idx) {
                    if (ex_flag && exported.size() < MAX_JBIG2_SYMS) {
                        exported.push_back(idx < in_syms.size() ? in_syms[idx] : new_syms[idx - in_syms.size()]);
                    }
                }
                ex_flag = !ex_flag;
            }
            if (ret_ctx) sym_dict_ctxs[seg_num] = {std::move(gb_ctx), std::move(gr_ctx)};
            sym_dicts[seg_num] = std::move(exported);
        } else {
            // Huffman Symbol Dictionary
            JbHuffTable t_dh = pick_huff(huff_dh, 4, 5);
            JbHuffTable t_dw = pick_huff(huff_dw, 2, 3);
            JbHuffTable t_bmsz = (huff_bmsize == 0) ? make_std_huff(1)
                                                    : (cust_idx < cust_list.size() ? *cust_list[cust_idx++] : make_std_huff(1));
            JbHuffTable t_agg = (huff_agginst == 0) ? make_std_huff(1)
                                                    : (cust_idx < cust_list.size() ? *cust_list[cust_idx++] : make_std_huff(1));
            JbHuffTable t_rdx = make_std_huff(15);
            JbHuffTable t_rdy = make_std_huff(15);
            JbHuffTable t_rsize = make_std_huff(1);
            std::vector<uint8_t> h_gr_ctx(1 << 13, 0);
            if (use_ctx) {
                for (auto it = refs.rbegin(); it != refs.rend(); ++it) {
                    if (auto cit = sym_dict_ctxs.find(*it); cit != sym_dict_ctxs.end() && !cit->second.gr.empty()) {
                        h_gr_ctx = cit->second.gr;
                        break;
                    }
                }
            }
            JbBitReader br{body.data() + pos, body.size() - pos, 0};

            int32_t hcheight = 0;
            uint32_t decoded = 0;
            while (decoded < num_new_syms && !br.eof()) {
                int32_t dh = 0;
                if (!br.decode_huff(t_dh, dh)) break;
                hcheight += dh;
                if (hcheight <= 0 || hcheight > 16384) break;
                int32_t symwidth = 0;
                int32_t totwidth = 0;
                std::vector<int> widths;
                for (int wguard = 0; wguard < 500000 && !br.eof(); ++wguard) {
                    int32_t dw = 0;
                    if (!br.decode_huff(t_dw, dw)) break; // OOB ALWAYS ends height class!
                    if (decoded + widths.size() >= num_new_syms) continue;
                    symwidth += dw;
                    if (symwidth <= 0 || symwidth > 16384) break;
                    if (refagg) {
                        int32_t ref_inst = 0;
                        if (!br.decode_huff(t_agg, ref_inst)) break;
                        Bitmap sym;
                        sym.alloc(symwidth, hcheight, 0);
                        if (ref_inst == 1) {
                            size_t total_avail = in_syms.size() + num_new_syms;
                            int id_bits = 1;
                            while ((1u << id_bits) < std::max<size_t>(2, total_avail)) ++id_bits;
                            uint32_t sid = br.read_bits(id_bits);
                            int32_t rdx = 0, rdy = 0, rsz = 0;
                            br.decode_huff(t_rdx, rdx);
                            br.decode_huff(t_rdy, rdy);
                            br.decode_huff(t_rsize, rsz);
                            br.align_byte();
                            size_t boff = br.bit_pos / 8;
                            if (rsz > 0 && boff + static_cast<size_t>(rsz) <= body.size() - pos) {
                                const Bitmap& ref_bm = (sid < in_syms.size()) ? *in_syms[sid]
                                    : ((sid - in_syms.size() < new_syms.size()) ? *new_syms[sid - in_syms.size()] : sym);
                                MqDecoder rmq;
                                rmq.init(body.data() + pos + boff, static_cast<size_t>(rsz));
                                decode_refinement_mq(rmq, sym, ref_bm, rdx, rdy, sd_rtmpl, false, rat, h_gr_ctx);
                                br.bit_pos = (boff + static_cast<size_t>(rsz)) * 8;
                            }
                        } else if (ref_inst > 1 && ref_inst <= 4096) {
                            // Huffman aggregate symbol (T.88 §6.5.8.2.1): fixed-length id_bits (NO runcodes), REFCORNER=BL!
                            size_t total_avail = in_syms.size() + num_new_syms;
                            int id_bits = 1;
                            while ((1u << id_bits) < std::max<size_t>(2, total_avail)) ++id_bits;
                            JbHuffTable t_fs = make_std_huff(6), t_ds = make_std_huff(8), t_dt = make_std_huff(11);
                            JbHuffTable t_rdw = make_std_huff(15), t_rdh = make_std_huff(15);
                            int32_t strip_t = 0;
                            br.decode_huff(t_dt, strip_t);
                            strip_t = -strip_t;
                            int32_t first_s = 0;
                            int32_t adone = 0;
                            while (adone < ref_inst && !br.eof()) {
                                int32_t dt = 0;
                                if (!br.decode_huff(t_dt, dt)) break;
                                strip_t += dt;
                                int32_t cur_s = 0;
                                bool first = true;
                                for (int sguard = 0; sguard < 65536 && !br.eof(); ++sguard) {
                                    int32_t ds = 0;
                                    if (first) { if (!br.decode_huff(t_fs, ds)) break; first_s += ds; cur_s = first_s; first = false; }
                                    else { if (!br.decode_huff(t_ds, ds)) break; cur_s += ds; }
                                    if (adone >= ref_inst) continue;
                                    uint32_t sid = br.read_bits(id_bits);
                                    const Bitmap* g = (static_cast<size_t>(sid) < in_syms.size()) ? in_syms[sid].get()
                                        : ((static_cast<size_t>(sid) - in_syms.size() < new_syms.size()) ? new_syms[static_cast<size_t>(sid) - in_syms.size()].get() : nullptr);
                                    uint32_t ri = br.read_bits(1);
                                    Bitmap rbm;
                                    if (g && ri) {
                                        int32_t rdw = 0, rdh = 0, rdx = 0, rdy = 0, rsz = 0;
                                        br.decode_huff(t_rdw, rdw); br.decode_huff(t_rdh, rdh);
                                        br.decode_huff(t_rdx, rdx); br.decode_huff(t_rdy, rdy);
                                        br.decode_huff(t_rsize, rsz);
                                        br.align_byte();
                                        size_t boff = br.bit_pos / 8;
                                        int64_t nw64 = static_cast<int64_t>(g->w) + rdw;
                                        int64_t nh64 = static_cast<int64_t>(g->h) + rdh;
                                        if (rsz > 0 && boff + static_cast<size_t>(rsz) <= body.size() - pos &&
                                            nw64 > 0 && nh64 > 0 && nw64 <= 16384 && nh64 <= 16384 &&
                                            nw64 * nh64 <= 16'000'000LL) {
                                            rbm.alloc(static_cast<int>(nw64), static_cast<int>(nh64), 0);
                                            MqDecoder rmq;
                                            rmq.init(body.data() + pos + boff, static_cast<size_t>(rsz));
                                            decode_refinement_mq(rmq, rbm, *g, (rdw >> 1) + rdx, (rdh >> 1) + rdy, sd_rtmpl, false, rat, h_gr_ctx);
                                            g = &rbm;
                                            br.bit_pos = (boff + static_cast<size_t>(rsz)) * 8;
                                        }
                                    }
                                    if (g) { sym.composite(*g, cur_s, strip_t, 0); cur_s += g->w - 1; }
                                    ++adone;
                                }
                            }
                        }
                        new_syms.push_back(std::make_shared<Bitmap>(std::move(sym)));
                        ++decoded;
                    } else {
                        if (symwidth < 0 || static_cast<int64_t>(totwidth) + symwidth > 16'000'000LL) break;
                        widths.push_back(symwidth);
                        totwidth += symwidth;
                    }
                }
                if (refagg || widths.empty() || totwidth <= 0 || static_cast<uint64_t>(totwidth) * static_cast<uint64_t>(hcheight) > 128'000'000ULL) continue;
                int32_t bmsize = 0;
                if (!br.decode_huff(t_bmsz, bmsize)) break;
                br.align_byte();
                size_t byte_off = br.bit_pos / 8;
                Bitmap collective;
                collective.alloc(totwidth, hcheight, 0);
                if (bmsize == 0) {
                    size_t rbytes = static_cast<size_t>((totwidth + 7) / 8);
                    for (int y = 0; y < hcheight; ++y) {
                        for (int x = 0; x < totwidth; ++x) {
                            size_t o = byte_off + y * rbytes + (x >> 3);
                            if (o < body.size() - pos) {
                                collective.set(x, y, (body[pos + o] >> (7 - (x & 7))) & 1);
                            }
                        }
                    }
                    br.bit_pos = (byte_off + rbytes * hcheight) * 8;
                } else if (bmsize > 0 && byte_off + static_cast<size_t>(bmsize) <= body.size() - pos) {
                    CcittParams cp;
                    cp.K = -1; cp.columns = totwidth; cp.rows = hcheight; cp.black_is_1 = true;
                    std::vector<uint8_t> bits;
                    if (decode_ccitt(body.subspan(pos + byte_off, static_cast<size_t>(bmsize)), cp, bits)) {
                        size_t rbytes = static_cast<size_t>((totwidth + 7) / 8);
                        for (int y = 0; y < hcheight; ++y) {
                            for (int x = 0; x < totwidth; ++x) {
                                size_t o = y * rbytes + (x >> 3);
                                if (o < bits.size()) collective.set(x, y, (bits[o] >> (7 - (x & 7))) & 1);
                            }
                        }
                    }
                    br.bit_pos = (byte_off + static_cast<size_t>(bmsize)) * 8;
                }
                int cx = 0;
                for (int w : widths) {
                    Bitmap s;
                    s.alloc(w, hcheight, 0);
                    for (int y = 0; y < hcheight; ++y)
                        for (int x = 0; x < w; ++x) s.set(x, y, collective.get(cx + x, y));
                    cx += w;
                    new_syms.push_back(std::make_shared<Bitmap>(std::move(s)));
                    ++decoded;
                }
            }

            // Export flags (Table B.1)
            JbHuffTable t_ex = make_std_huff(1);
            std::vector<SymPtr> exported;
            size_t total_syms = in_syms.size() + new_syms.size();
            size_t idx = 0;
            bool ex_flag = false;
            int ex_guard = 0;
            while (idx < total_syms && !br.eof() && ex_guard++ < 1000000) {
                int32_t run = 0;
                if (!br.decode_huff(t_ex, run) || run < 0) break;
                if (run == 0 && ex_guard > static_cast<int>(total_syms) + 64) break;
                for (int32_t k = 0; k < run && idx < total_syms; ++k, ++idx) {
                    if (ex_flag && exported.size() < MAX_JBIG2_SYMS) {
                        exported.push_back(idx < in_syms.size() ? in_syms[idx] : new_syms[idx - in_syms.size()]);
                    }
                }
                ex_flag = !ex_flag;
            }
            if (ret_ctx) sym_dict_ctxs[seg_num] = {{}, std::move(h_gr_ctx)};
            sym_dicts[seg_num] = std::move(exported);
        }
    }

    void handle_text(uint32_t seg_num, const std::vector<uint32_t>& refs,
                     std::span<const uint8_t> body, bool intermediate) {
        if (body.size() < 23) return;
        uint32_t rw = r32(body.data());
        uint32_t rh = r32(body.data() + 4);
        int64_t rx = static_cast<int32_t>(r32(body.data() + 8));
        int64_t ry = static_cast<int32_t>(r32(body.data() + 12));
        int comb_op = body[16] & 7;
        uint16_t tflags = r16(body.data() + 17);
        bool huff = (tflags & 1) != 0;
        bool refine = (tflags & 2) != 0;
        int log_strips = (tflags >> 2) & 3;
        int strips = 1 << log_strips;
        int refcorner = (tflags >> 4) & 3; // 0=BL, 1=TL, 2=BR, 3=TR
        bool transposed = (tflags & 0x40) != 0;
        int sb_comb_op = (tflags >> 7) & 3;
        uint8_t def_px = (tflags & 0x200) ? 1 : 0;
        int ds_off = static_cast<int>(static_cast<int8_t>((tflags >> 10) << 3)) >> 3; // 5-bit signed
        int sbr_tmpl = (tflags >> 15) & 1;

        if (rw == 0 || rh == 0 || rw > 32768 || rh > 32768) return;
        size_t pos = 19;
        uint16_t hflags = 0;
        if (huff) {
            if (pos + 2 > body.size()) return;
            hflags = r16(body.data() + pos); pos += 2;
        }
        int8_t rat[4]{};
        if (refine && sbr_tmpl == 0) {
            if (pos + 4 > body.size()) return;
            for (int i = 0; i < 4; ++i) rat[i] = static_cast<int8_t>(body[pos++]);
        }
        if (pos + 4 > body.size()) return;
        uint32_t n_inst = r32(body.data() + pos); pos += 4;
        if (n_inst > 200000) return;

        std::vector<const Bitmap*> syms;
        std::vector<const JbHuffTable*> cust_list;
        constexpr size_t MAX_TEXT_SYMS = 500000;
        for (uint32_t r : refs) {
            if (auto it = sym_dicts.find(r); it != sym_dicts.end()) {
                for (const auto& s : it->second) {
                    if (syms.size() >= MAX_TEXT_SYMS) break;
                    syms.push_back(s.get());
                }
            }
            if (auto it = custom_tables.find(r); it != custom_tables.end()) {
                cust_list.push_back(&it->second);
            }
        }
        if (syms.empty() || static_cast<uint64_t>(rw) * static_cast<uint64_t>(rh) > 64'000'000ULL) return;

        Bitmap bm;
        bm.alloc(static_cast<int>(rw), static_cast<int>(rh), def_px);

        auto place_glyph = [&](const Bitmap& g, int32_t& cur_s, int32_t cur_t) {
            int adv = transposed ? g.h : g.w;
            bool pre_inc = (!transposed && (refcorner == 2 || refcorner == 3)) ||
                           (transposed && (refcorner == 0 || refcorner == 2));
            if (pre_inc) cur_s += adv - 1;

            int64_t gx = 0, gy = 0;
            if (!transposed) {
                if (refcorner == 0) { gx = cur_s; gy = cur_t - g.h + 1; }
                else if (refcorner == 1) { gx = cur_s; gy = cur_t; }
                else if (refcorner == 2) { gx = cur_s - g.w + 1; gy = cur_t - g.h + 1; }
                else { gx = cur_s - g.w + 1; gy = cur_t; }
            } else {
                if (refcorner == 0) { gx = cur_t; gy = cur_s - g.h + 1; }
                else if (refcorner == 1) { gx = cur_t; gy = cur_s; }
                else if (refcorner == 2) { gx = cur_t - g.w + 1; gy = cur_s - g.h + 1; }
                else { gx = cur_t - g.w + 1; gy = cur_s; }
            }
            bm.composite(g, gx, gy, sb_comb_op);
            if (!pre_inc) cur_s += adv - 1;
        };

        if (!huff) {
            MqDecoder mq;
            mq.init(body.data() + pos, body.size() - pos);
            uint8_t iadt[512]{}, iafs[512]{}, iads[512]{}, iait[512]{}, iari[512]{};
            uint8_t iardw[512]{}, iardh[512]{}, iardx[512]{}, iardy[512]{};
            std::vector<uint8_t> gr_ctx(1 << 13, 0);
            int id_bits = 0;
            while (id_bits < 24 && (1u << id_bits) < syms.size()) ++id_bits;
            std::vector<uint8_t> iaid(static_cast<size_t>(1) << (id_bits + 1), 0);

            int32_t strip_t = 0;
            mq.decode_int(iadt, strip_t);
            strip_t = static_cast<int32_t>(std::clamp<int64_t>(-static_cast<int64_t>(strip_t) * strips, -1'000'000'000LL, 1'000'000'000LL));
            int32_t first_s = 0;
            uint32_t done = 0;

            while (done < n_inst) {
                int32_t dt = 0;
                if (!mq.decode_int(iadt, dt)) break;
                strip_t += dt * strips;
                int32_t cur_s = 0;
                bool first = true;
                while (done < n_inst) {
                    int32_t ds = 0;
                    if (first) {
                        if (!mq.decode_int(iafs, ds)) break;
                        first_s += ds;
                        cur_s = first_s;
                        first = false;
                    } else {
                        if (!mq.decode_int(iads, ds)) break; // OOB ends strip
                        cur_s += ds + ds_off;
                    }
                    int32_t cur_t = strip_t;
                    if (strips > 1) {
                        int32_t it = 0;
                        mq.decode_int(iait, it);
                        cur_t += it;
                    }
                    uint32_t sid = mq.decode_iaid(iaid, id_bits);
                    if (sid >= syms.size()) { ++done; continue; }
                    const Bitmap* g = syms[sid];
                    Bitmap refined;
                    if (refine) {
                        int32_t ri = 0;
                        mq.decode_int(iari, ri);
                        if (ri != 0) {
                            int32_t rdw = 0, rdh = 0, rdx = 0, rdy = 0;
                            mq.decode_int(iardw, rdw); mq.decode_int(iardh, rdh);
                            mq.decode_int(iardx, rdx); mq.decode_int(iardy, rdy);
                            int nw = g->w + rdw, nh = g->h + rdh;
                            if (nw > 0 && nh > 0 && nw <= 4096 && nh <= 4096) {
                                refined.alloc(nw, nh, 0);
                                decode_refinement_mq(mq, refined, *g, (rdw >> 1) + rdx, (rdh >> 1) + rdy, sbr_tmpl, false, rat, gr_ctx);
                                g = &refined;
                            }
                        }
                    }
                    place_glyph(*g, cur_s, cur_t);
                    ++done;
                }
            }
        } else {
            // Huffman Text Region
            JbBitReader br{body.data() + pos, body.size() - pos, 0};
            // Decode symbol ID Huffman table from runcode lengths
            uint8_t runcode_lens[35];
            for (int i = 0; i < 35; ++i) runcode_lens[i] = static_cast<uint8_t>(br.read_bits(4));
            std::vector<JbHuffLine> rl;
            for (int i = 0; i < 35; ++i) rl.push_back({i, runcode_lens[i], 0, false, false});
            JbHuffTable t_rc; t_rc.build(rl);

            std::vector<JbHuffLine> sid_lines;
            sid_lines.reserve(syms.size());
            size_t si = 0;
            while (si < syms.size() && !br.eof()) {
                int32_t rc = 0;
                if (!br.decode_huff(t_rc, rc)) break;
                if (rc < 32) {
                    sid_lines.push_back({static_cast<int32_t>(si++), rc, 0, false, false});
                } else if (rc == 32 && si > 0) {
                    int rep = static_cast<int>(br.read_bits(2)) + 3;
                    int prev_pl = sid_lines.back().preflen;
                    for (int k = 0; k < rep && si < syms.size(); ++k)
                        sid_lines.push_back({static_cast<int32_t>(si++), prev_pl, 0, false, false});
                } else if (rc == 33) {
                    int rep = static_cast<int>(br.read_bits(3)) + 3;
                    for (int k = 0; k < rep && si < syms.size(); ++k)
                        sid_lines.push_back({static_cast<int32_t>(si++), 0, 0, false, false});
                } else if (rc == 34) {
                    int rep = static_cast<int>(br.read_bits(7)) + 11;
                    for (int k = 0; k < rep && si < syms.size(); ++k)
                        sid_lines.push_back({static_cast<int32_t>(si++), 0, 0, false, false});
                }
            }
            br.align_byte();
            JbHuffTable t_sid; t_sid.build(sid_lines);

            size_t cidx = 0;
            auto get_t = [&](int sel, int a, int b, int c) -> JbHuffTable {
                if (sel == 0) return make_std_huff(a);
                if (sel == 1) return make_std_huff(b);
                if (sel == 2 && c > 0) return make_std_huff(c);
                if (cidx < cust_list.size()) return *cust_list[cidx++];
                return make_std_huff(a);
            };
            JbHuffTable t_fs = get_t(hflags & 3, 6, 7, 0);
            JbHuffTable t_ds = get_t((hflags >> 2) & 3, 8, 9, 10);
            JbHuffTable t_dt = get_t((hflags >> 4) & 3, 11, 12, 13);
            JbHuffTable t_rdw = get_t((hflags >> 6) & 3, 14, 15, 0);
            JbHuffTable t_rdh = get_t((hflags >> 8) & 3, 14, 15, 0);
            JbHuffTable t_rdx = get_t((hflags >> 10) & 3, 14, 15, 0);
            JbHuffTable t_rdy = get_t((hflags >> 12) & 3, 14, 15, 0);
            JbHuffTable t_rsz = ((hflags >> 14) & 1) == 0 ? make_std_huff(1)
                                : (cidx < cust_list.size() ? *cust_list[cidx++] : make_std_huff(1));

            int32_t strip_t = 0;
            br.decode_huff(t_dt, strip_t);
            strip_t = -strip_t * strips;
            int32_t first_s = 0;
            uint32_t done = 0;

            while (done < n_inst && !br.eof()) {
                int32_t dt = 0;
                if (!br.decode_huff(t_dt, dt)) break;
                strip_t += dt * strips;
                int32_t cur_s = 0;
                bool first = true;
                while (done < n_inst && !br.eof()) {
                    int32_t ds = 0;
                    if (first) {
                        if (!br.decode_huff(t_fs, ds)) break;
                        first_s += ds; cur_s = first_s; first = false;
                    } else {
                        if (!br.decode_huff(t_ds, ds)) break;
                        cur_s += ds + ds_off;
                    }
                    int32_t cur_t = strip_t;
                    if (strips > 1) cur_t += static_cast<int32_t>(br.read_bits(log_strips));
                    int32_t sid = 0;
                    if (!br.decode_huff(t_sid, sid) || sid < 0 || static_cast<size_t>(sid) >= syms.size()) {
                        ++done; continue;
                    }
                    const Bitmap* g = syms[sid];
                    Bitmap refined;
                    if (refine) {
                        uint32_t ri = br.read_bits(1);
                        if (ri) {
                            int32_t rdw = 0, rdh = 0, rdx = 0, rdy = 0, rsz = 0;
                            br.decode_huff(t_rdw, rdw); br.decode_huff(t_rdh, rdh);
                            br.decode_huff(t_rdx, rdx); br.decode_huff(t_rdy, rdy);
                            br.decode_huff(t_rsz, rsz);
                            br.align_byte();
                            size_t boff = br.bit_pos / 8;
                            int nw = g->w + rdw, nh = g->h + rdh;
                            if (rsz > 0 && boff + static_cast<size_t>(rsz) <= body.size() - pos &&
                                nw > 0 && nh > 0 && nw <= 4096 && nh <= 4096) {
                                refined.alloc(nw, nh, 0);
                                MqDecoder rmq;
                                rmq.init(body.data() + pos + boff, static_cast<size_t>(rsz));
                                std::vector<uint8_t> gr_ctx(1 << 13, 0);
                                decode_refinement_mq(rmq, refined, *g, (rdw >> 1) + rdx, (rdh >> 1) + rdy, sbr_tmpl, false, rat, gr_ctx);
                                g = &refined;
                                br.bit_pos = (boff + static_cast<size_t>(rsz)) * 8;
                            }
                        }
                    }
                    place_glyph(*g, cur_s, cur_t);
                    ++done;
                }
            }
        }

        if (intermediate) aux_regions[seg_num] = std::move(bm);
        else {
            if (striped) ensure_page_height(ry + rh);
            page.composite(bm, rx, ry, comb_op);
        }
    }

    void handle_patdict(uint32_t seg_num, std::span<const uint8_t> body) {
        if (body.size() < 7) return;
        uint8_t flags = body[0];
        bool mmr = (flags & 1) != 0;
        int tmpl = (flags >> 1) & 3;
        int hdpw = body[1], hdph = body[2];
        uint32_t gray_max = r32(body.data() + 3);
        if (hdpw == 0 || hdph == 0 || gray_max > 65535) return;
        uint32_t npats = gray_max + 1;
        uint32_t coll_w = npats * static_cast<uint32_t>(hdpw);
        if (coll_w > 65536) return;

        Bitmap coll;
        coll.alloc(static_cast<int>(coll_w), hdph, 0);
        if (mmr) {
            CcittParams cp;
            cp.K = -1; cp.columns = static_cast<int>(coll_w); cp.rows = hdph; cp.black_is_1 = true;
            std::vector<uint8_t> bits;
            if (decode_ccitt(body.subspan(7), cp, bits)) {
                size_t rbytes = (coll_w + 7) / 8;
                for (int y = 0; y < hdph; ++y)
                    for (uint32_t x = 0; x < coll_w; ++x)
                        if (y * rbytes + (x >> 3) < bits.size())
                            coll.set(static_cast<int>(x), y, (bits[y * rbytes + (x >> 3)] >> (7 - (x & 7))) & 1);
            }
        } else {
            int8_t at[8] = {static_cast<int8_t>(-hdpw), 0, -3, -1, 2, -2, -2, -2};
            MqDecoder mq;
            mq.init(body.data() + 7, body.size() - 7);
            std::vector<uint8_t> ctx(1 << 16, 0);
            decode_generic_mq(mq, coll, tmpl, false, at, ctx);
        }

        std::vector<Bitmap> pats;
        pats.reserve(npats);
        for (uint32_t i = 0; i < npats; ++i) {
            Bitmap p;
            p.alloc(hdpw, hdph, 0);
            for (int y = 0; y < hdph; ++y)
                for (int x = 0; x < hdpw; ++x)
                    p.set(x, y, coll.get(static_cast<int>(i) * hdpw + x, y));
            pats.push_back(std::move(p));
        }
        pat_dicts[seg_num] = std::move(pats);
    }

    void handle_halftone(uint32_t seg_num, const std::vector<uint32_t>& refs,
                         std::span<const uint8_t> body, bool intermediate) {
        if (body.size() < 38) return;
        uint32_t rw = r32(body.data());
        uint32_t rh = r32(body.data() + 4);
        int64_t rx = static_cast<int32_t>(r32(body.data() + 8));
        int64_t ry = static_cast<int32_t>(r32(body.data() + 12));
        int comb_op = body[16] & 7;
        uint8_t hflags = body[17];
        bool mmr = (hflags & 1) != 0;
        int tmpl = (hflags >> 1) & 3;
        bool en_skip = (hflags & 8) != 0;
        int hcomb = (hflags >> 4) & 7;
        uint8_t def_px = (hflags & 0x80) ? 1 : 0;
        uint32_t hgw = r32(body.data() + 18);
        uint32_t hgh = r32(body.data() + 22);
        int32_t hgx = static_cast<int32_t>(r32(body.data() + 26));
        int32_t hgy = static_cast<int32_t>(r32(body.data() + 30));
        uint16_t hrx = r16(body.data() + 34);
        uint16_t hry = r16(body.data() + 36);
        (void)en_skip;

        if (rw == 0 || rh == 0 || rw > 32768 || rh > 32768 || hgw == 0 || hgh == 0 || hgw > 16384 || hgh > 16384) return;
        const std::vector<Bitmap>* pats = nullptr;
        for (uint32_t r : refs) {
            if (auto it = pat_dicts.find(r); it != pat_dicts.end()) { pats = &it->second; break; }
        }
        if (!pats || pats->empty()) return;

        int bpp = 0;
        while ((1u << bpp) < pats->size()) ++bpp;
        bpp = std::max(1, bpp);

        std::vector<uint32_t> gray(static_cast<size_t>(hgw) * hgh, 0);
        std::vector<uint8_t> prev_plane(static_cast<size_t>(hgw) * hgh, 0);
        int8_t at[8] = {static_cast<int8_t>(tmpl <= 1 ? 3 : 2), -1, -3, -1, 2, -2, -2, -2};
        MqDecoder mq;
        if (!mmr) mq.init(body.data() + 38, body.size() - 38);
        std::vector<uint8_t> ctx(1 << 16, 0);
        size_t mmr_off = 38;

        std::vector<uint8_t> skip_mask;
        if (en_skip && !pats->empty()) {
            int pw = (*pats)[0].w, ph = (*pats)[0].h;
            skip_mask.assign(static_cast<size_t>(hgw) * hgh, 0);
            for (uint32_t mg = 0; mg < hgh; ++mg) {
                for (uint32_t ng = 0; ng < hgw; ++ng) {
                    int64_t x = (static_cast<int64_t>(hgx) + static_cast<int64_t>(mg) * hry + static_cast<int64_t>(ng) * hrx) >> 8;
                    int64_t y = (static_cast<int64_t>(hgy) + static_cast<int64_t>(mg) * hrx - static_cast<int64_t>(ng) * hry) >> 8;
                    if (x + pw <= 0 || x >= static_cast<int64_t>(rw) || y + ph <= 0 || y >= static_cast<int64_t>(rh)) {
                        skip_mask[static_cast<size_t>(mg) * hgw + ng] = 1;
                    }
                }
            }
        }

        for (int b = bpp - 1; b >= 0; --b) {
            Bitmap plane;
            plane.alloc(static_cast<int>(hgw), static_cast<int>(hgh), 0);
            if (mmr) {
                CcittParams cp;
                cp.K = -1; cp.columns = static_cast<int>(hgw); cp.rows = static_cast<int>(hgh); cp.black_is_1 = true;
                std::vector<uint8_t> bits;
                if (mmr_off < body.size()) {
                    size_t consumed = 0;
                    if (decode_ccitt(body.subspan(mmr_off), cp, bits, &consumed)) {
                        mmr_off += consumed;
                        size_t rbytes = (hgw + 7) / 8;
                        for (uint32_t y = 0; y < hgh; ++y)
                            for (uint32_t x = 0; x < hgw; ++x)
                                if (y * rbytes + (x >> 3) < bits.size())
                                    plane.set(static_cast<int>(x), static_cast<int>(y), (bits[y * rbytes + (x >> 3)] >> (7 - (x & 7))) & 1);
                    }
                }
            } else {
                decode_generic_mq(mq, plane, tmpl, false, at, ctx, skip_mask.empty() ? nullptr : &skip_mask);
            }
            // Gray code decode (MSB to LSB)
            for (size_t i = 0; i < gray.size(); ++i) {
                uint8_t bit = plane.px[i] ^ ((b == bpp - 1) ? 0 : prev_plane[i]);
                prev_plane[i] = bit;
                gray[i] |= static_cast<uint32_t>(bit) << b;
            }
        }

        Bitmap bm;
        bm.alloc(static_cast<int>(rw), static_cast<int>(rh), def_px);
        for (uint32_t mg = 0; mg < hgh; ++mg) {
            for (uint32_t ng = 0; ng < hgw; ++ng) {
                uint32_t gi = gray[static_cast<size_t>(mg) * hgw + ng];
                if (gi >= pats->size()) gi = static_cast<uint32_t>(pats->size() - 1);
                int64_t x = (static_cast<int64_t>(hgx) + static_cast<int64_t>(mg) * hry + static_cast<int64_t>(ng) * hrx) >> 8;
                int64_t y = (static_cast<int64_t>(hgy) + static_cast<int64_t>(mg) * hrx - static_cast<int64_t>(ng) * hry) >> 8;
                bm.composite((*pats)[gi], x, y, hcomb);
            }
        }

        if (intermediate) aux_regions[seg_num] = std::move(bm);
        else {
            if (striped) ensure_page_height(ry + rh);
            page.composite(bm, rx, ry, comb_op);
        }
    }
};

} // namespace

bool decode_jbig2(std::span<const uint8_t> input, std::span<const uint8_t> globals,
                  int expected_w, int expected_h, std::vector<uint8_t>& out_bits) {
    out_bits.clear();
    Jbig2Context ctx;
    if (!globals.empty()) ctx.process_stream(globals);
    ctx.process_stream(input);

    if (ctx.page.w <= 0 || ctx.page.h <= 0) {
        if (expected_w > 0 && expected_h > 0 && expected_w <= 32768 && expected_h <= 32768) {
            ctx.page.alloc(expected_w, expected_h, 0);
        } else {
            return false;
        }
    }

    int w = ctx.page.w;
    int h = ctx.page.h;
    size_t row_bytes = static_cast<size_t>((w + 7) / 8);
    out_bits.assign(row_bytes * static_cast<size_t>(h), 0);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            // PDF JBIG2 convention: JBIG2 1=black, 0=white; PDF 1bpc Image/DeviceGray 0=black, 1=white!
            uint8_t pdf_bit = ctx.page.get(x, y) ^ 1;
            if (pdf_bit) out_bits[static_cast<size_t>(y) * row_bytes + (x >> 3)] |= static_cast<uint8_t>(0x80u >> (x & 7));
        }
    }
    return true;
}

} // namespace orwink::codecs
