#include "codecs.hpp"
#include "base.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>

namespace orwink::codecs {

namespace {

inline uint16_t r16(const uint8_t* p) noexcept {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}
inline uint32_t r32(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}
inline int32_t ceil_div(int64_t a, int64_t b) noexcept {
    return static_cast<int32_t>((a + b - 1) / b);
}
inline int32_t ceil_div_pow2(int64_t a, int shift) noexcept {
    if (shift <= 0) return static_cast<int32_t>(a);
    return static_cast<int32_t>((a + (1LL << shift) - 1) >> shift);
}

// ============================================================
// JP2 Container Metadata (iterative, bounded box parser)
// ============================================================
struct Jp2Info {
    bool is_jp2 = false;
    uint32_t enum_cs = 0; // 16=sRGB, 17=Gray, 18=sYCC, 12=CMYK
    bool has_enum_cs = false;

    // Palette (pclr) & Component Mapping (cmap)
    bool has_pclr = false;
    int pclr_ne = 0;
    int pclr_npc = 0;
    std::vector<uint8_t> pclr_bpc;
    std::vector<uint8_t> pclr_table; // ne * npc (scaled to 8-bit)

    struct CmapEntry {
        uint16_t cmp = 0;
        uint8_t mtyp = 0; // 0=direct, 1=palette
        uint8_t pcol = 0;
    };
    std::vector<CmapEntry> cmap;

    struct CdefEntry {
        uint16_t cn = 0;
        uint16_t typ = 0;  // 0=color, 1=opacity, 2=premul opacity
        uint16_t asoc = 0; // 1-based color channel index, 0=whole image
    };
    std::vector<CdefEntry> cdef;

    std::span<const uint8_t> codestream;
};

Jp2Info unwrap_jp2(std::span<const uint8_t> in) {
    Jp2Info info;
    if (in.size() >= 2 && in[0] == 0xFF && in[1] == 0x4F) {
        info.codestream = in;
        return info;
    }

    struct BoxRange { size_t start; size_t end; int depth; };
    std::vector<BoxRange> stack;
    stack.push_back({0, in.size(), 0});
    int boxes_visited = 0;
    constexpr int MAX_BOXES = 65536;
    constexpr int MAX_DEPTH = 32;

    while (!stack.empty() && boxes_visited < MAX_BOXES) {
        BoxRange cur = stack.back();
        stack.pop_back();
        size_t pos = cur.start;
        while (pos + 8 <= cur.end && boxes_visited < MAX_BOXES) {
            ++boxes_visited;
            uint64_t lbox = r32(in.data() + pos);
            uint32_t tbox = r32(in.data() + pos + 4);
            size_t hdr = 8;
            if (lbox == 1) {
                if (pos + 16 > cur.end) break;
                lbox = (static_cast<uint64_t>(r32(in.data() + pos + 8)) << 32) | r32(in.data() + pos + 12);
                hdr = 16;
            } else if (lbox == 0) {
                lbox = cur.end - pos;
            }
            if (lbox < hdr || lbox > static_cast<uint64_t>(cur.end - pos)) break;
            const uint8_t* body = in.data() + pos + hdr;
            size_t blen = static_cast<size_t>(lbox - hdr);

            if (tbox == 0x6A502020u) { // 'jP  '
                info.is_jp2 = true;
            } else if (tbox == 0x6A703268u) { // 'jp2h' superbox
                info.is_jp2 = true;
                if (cur.depth < MAX_DEPTH) {
                    stack.push_back({pos + hdr, pos + static_cast<size_t>(lbox), cur.depth + 1});
                }
            } else if (tbox == 0x636F6C72u && blen >= 3) { // 'colr'
                uint8_t meth = body[0];
                if (meth == 1 && blen >= 7) {
                    info.enum_cs = r32(body + 3);
                    info.has_enum_cs = true;
                }
            } else if (tbox == 0x70636C72u && blen >= 3) { // 'pclr'
                uint16_t ne = r16(body);
                uint8_t npc = body[2];
                if (ne > 0 && ne <= 1024 && npc > 0 && npc <= 4 && blen >= 3u + npc) {
                    info.pclr_ne = ne;
                    info.pclr_npc = npc;
                    info.pclr_bpc.resize(npc);
                    size_t row_b = 0;
                    bool ok_p = true;
                    for (int c = 0; c < npc; ++c) {
                        uint8_t b = static_cast<uint8_t>((body[3 + c] & 0x7F) + 1);
                        info.pclr_bpc[c] = b;
                        if (b != 8 && b != 16) ok_p = false;
                        row_b += (b == 16) ? 2 : 1;
                    }
                    if (ok_p && blen >= 3u + npc + static_cast<size_t>(ne) * row_b) {
                        info.pclr_table.resize(static_cast<size_t>(ne) * npc);
                        size_t p = 3u + npc;
                        for (int e = 0; e < ne; ++e) {
                            for (int c = 0; c < npc; ++c) {
                                uint8_t v = body[p];
                                p += (info.pclr_bpc[c] == 16) ? 2 : 1;
                                info.pclr_table[static_cast<size_t>(e) * npc + c] = v;
                            }
                        }
                        info.has_pclr = true;
                    }
                }
            } else if (tbox == 0x636D6170u && blen >= 4) { // 'cmap'
                size_t cnt = blen / 4;
                if (cnt <= 16) {
                    info.cmap.clear();
                    for (size_t i = 0; i < cnt; ++i) {
                        info.cmap.push_back({r16(body + i * 4), body[i * 4 + 2], body[i * 4 + 3]});
                    }
                }
            } else if (tbox == 0x63646566u && blen >= 2) { // 'cdef'
                uint16_t n = r16(body);
                if (n <= 16 && blen >= 2u + static_cast<size_t>(n) * 6u) {
                    info.cdef.clear();
                    for (uint16_t i = 0; i < n; ++i) {
                        info.cdef.push_back({r16(body + 2 + i * 6), r16(body + 4 + i * 6), r16(body + 6 + i * 6)});
                    }
                }
            } else if (tbox == 0x6A703263u) { // 'jp2c'
                if (info.codestream.empty()) {
                    info.codestream = in.subspan(pos + hdr, blen);
                }
            }
            pos += static_cast<size_t>(lbox);
        }
    }
    return info;
}

// ============================================================
// ISO 15444-1 MQ Arithmetic Coder (Table C.2)
// ============================================================
struct MqState {
    uint16_t qe;
    uint8_t nmps;
    uint8_t nlps;
    uint8_t sw;
};

static constexpr MqState MQ_TABLE[47] = {
    {0x5601, 1,  1, 1}, {0x3401, 2,  6, 0}, {0x1801, 3,  9, 0}, {0x0AC1, 4, 12, 0},
    {0x0521, 5, 29, 0}, {0x0221,38, 33, 0}, {0x5601, 7,  6, 1}, {0x5401, 8, 14, 0},
    {0x4801, 9, 14, 0}, {0x3801,10, 14, 0}, {0x3001,11, 17, 0}, {0x2401,12, 18, 0},
    {0x1C01,13, 20, 0}, {0x1601,29, 21, 0}, {0x5601,15, 14, 1}, {0x5401,16, 14, 0},
    {0x5101,17, 15, 0}, {0x4801,18, 16, 0}, {0x3801,19, 17, 0}, {0x3401,20, 18, 0},
    {0x3001,21, 19, 0}, {0x2801,22, 19, 0}, {0x2401,23, 20, 0}, {0x2201,24, 21, 0},
    {0x1C01,25, 22, 0}, {0x1801,26, 23, 0}, {0x1601,27, 24, 0}, {0x1401,28, 25, 0},
    {0x1201,29, 26, 0}, {0x1101,30, 27, 0}, {0x0AC1,31, 28, 0}, {0x09C1,32, 29, 0},
    {0x08A1,33, 30, 0}, {0x0521,34, 31, 0}, {0x0441,35, 32, 0}, {0x02A1,36, 33, 0},
    {0x0221,37, 34, 0}, {0x0141,38, 35, 0}, {0x0111,39, 36, 0}, {0x0085,40, 37, 0},
    {0x0049,41, 38, 0}, {0x0025,42, 39, 0}, {0x0015,43, 40, 0}, {0x0009,44, 41, 0},
    {0x0005,45, 42, 0}, {0x0001,45, 43, 0}, {0x5601,46, 46, 0}
};

struct MqDecoder {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t pos = 0;
    uint32_t c = 0;
    uint32_t a = 0x8000;
    uint32_t ct = 0;

    void bytein() noexcept {
        if (pos >= size) {
            c += 0xFF00u;
            ct = 8;
            return;
        }
        if (data[pos] == 0xFF) {
            uint8_t b1 = (pos + 1 < size) ? data[pos + 1] : 0xFFu;
            if (b1 > 0x8F) {
                // Marker or EOF reached: feed 0xFF forever without advancing past marker
                c += 0xFF00u;
                ct = 8;
            } else {
                ++pos;
                c += static_cast<uint32_t>(b1) << 9;
                ct = 7;
            }
        } else {
            ++pos;
            uint32_t b = (pos < size) ? data[pos] : 0xFFu;
            c += (b << 8);
            ct = 8;
        }
    }

    void init(const uint8_t* ptr, size_t len) noexcept {
        data = ptr;
        size = len;
        pos = 0;
        uint32_t b0 = (len > 0) ? ptr[0] : 0xFFu;
        c = b0 << 16;
        bytein();
        c <<= 7;
        ct -= 7;
        a = 0x8000;
    }

    inline uint8_t decode(uint8_t& ctx) noexcept {
        uint8_t idx = ctx & 0x7Fu;
        uint8_t mps = ctx >> 7;
        const MqState& st = MQ_TABLE[idx];
        a -= st.qe;
        uint8_t d;
        if ((c >> 16) < st.qe) {
            // LPS exchange
            if (a < st.qe) {
                d = mps;
                ctx = static_cast<uint8_t>((mps << 7) | st.nmps);
            } else {
                d = mps ^ 1u;
                if (st.sw) mps ^= 1u;
                ctx = static_cast<uint8_t>((mps << 7) | st.nlps);
            }
            a = st.qe;
            do {
                if (ct == 0) bytein();
                a <<= 1;
                c <<= 1;
                --ct;
            } while ((a & 0x8000u) == 0);
        } else {
            c -= static_cast<uint32_t>(st.qe) << 16;
            if ((a & 0x8000u) == 0) {
                // MPS exchange
                if (a < st.qe) {
                    d = mps ^ 1u;
                    if (st.sw) mps ^= 1u;
                    ctx = static_cast<uint8_t>((mps << 7) | st.nlps);
                } else {
                    d = mps;
                    ctx = static_cast<uint8_t>((mps << 7) | st.nmps);
                }
                do {
                    if (ct == 0) bytein();
                    a <<= 1;
                    c <<= 1;
                    --ct;
                } while ((a & 0x8000u) == 0);
            } else {
                d = mps;
            }
        }
        return d;
    }
};

struct RawBitDecoder {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t pos = 0;
    uint32_t buf = 0;
    int bits = 0;
    bool prev_ff = false;

    void init(const uint8_t* ptr, size_t len) noexcept {
        data = ptr; size = len; pos = 0; buf = 0; bits = 0; prev_ff = false;
    }

    inline uint8_t get_bit() noexcept {
        if (bits == 0) {
            uint8_t b = (pos < size) ? data[pos++] : 0xFFu;
            if (prev_ff) {
                buf = b & 0x7Fu;
                bits = 7;
            } else {
                buf = b;
                bits = 8;
            }
            prev_ff = (b == 0xFF);
        }
        --bits;
        return static_cast<uint8_t>((buf >> bits) & 1u);
    }
};

// ============================================================
// Tier-2 Packet Header Bit Reader (bit-unstuffing after 0xFF)
// ============================================================
struct PktBitReader {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t pos = 0;
    uint32_t cur = 0;
    int bits = 0;
    bool prev_ff = false;

    void init(const uint8_t* d, size_t s, size_t p) noexcept {
        data = d; size = s; pos = p; cur = 0; bits = 0; prev_ff = false;
    }

    inline int get_bit() noexcept {
        if (bits == 0) {
            if (pos >= size) return -1;
            uint8_t b = data[pos++];
            if (prev_ff) {
                cur = b & 0x7Fu;
                bits = 7;
            } else {
                cur = b;
                bits = 8;
            }
            prev_ff = (b == 0xFF);
        }
        --bits;
        return static_cast<int>((cur >> bits) & 1u);
    }

    inline uint32_t get_bits(int n) noexcept {
        uint32_t v = 0;
        for (int i = 0; i < n; ++i) {
            int b = get_bit();
            if (b < 0) return v;
            v = (v << 1) | static_cast<uint32_t>(b);
        }
        return v;
    }

    void align_byte() noexcept {
        if (prev_ff && bits == 0 && pos < size) {
            // Stuffed zero bit in next byte must be skipped!
            ++pos;
        }
        bits = 0;
        prev_ff = false;
    }
};

// ============================================================
// Tag Tree (ISO 15444-1 B.10.2)
// ============================================================
struct TagTree {
    struct Node {
        int parent = -1;
        int value = 0;
        int low = 0;
        bool known = false;
    };
    std::vector<Node> nodes;
    int w = 0, h = 0;

    void init(int width, int height) {
        w = width; h = height;
        nodes.clear();
        if (w <= 0 || h <= 0) return;
        std::vector<int> level_offsets;
        std::vector<std::pair<int, int>> dims;
        int cw = w, ch = h;
        int total = 0;
        while (true) {
            level_offsets.push_back(total);
            dims.push_back({cw, ch});
            total += cw * ch;
            if (cw == 1 && ch == 1) break;
            cw = (cw + 1) >> 1;
            ch = (ch + 1) >> 1;
        }
        nodes.resize(static_cast<size_t>(total));
        for (size_t lv = 0; lv + 1 < dims.size(); ++lv) {
            int off0 = level_offsets[lv];
            int off1 = level_offsets[lv + 1];
            int w0 = dims[lv].first, h0 = dims[lv].second;
            int w1 = dims[lv + 1].first;
            for (int y = 0; y < h0; ++y) {
                for (int x = 0; x < w0; ++x) {
                    nodes[off0 + y * w0 + x].parent = off1 + (y >> 1) * w1 + (x >> 1);
                }
            }
        }
    }

    // Decode tag tree value for leaf (x, y) up to threshold (exclusive if not reached)
    int decode(PktBitReader& br, int x, int y, int threshold) {
        if (nodes.empty() || x < 0 || x >= w || y < 0 || y >= h) return threshold;
        int stk[32];
        int sp = 0;
        int idx = y * w + x;
        while (idx >= 0 && sp < 32) {
            stk[sp++] = idx;
            idx = nodes[idx].parent;
        }
        int low = 0;
        for (int i = sp - 1; i >= 0; --i) {
            Node& nd = nodes[stk[i]];
            if (nd.low < low) nd.low = low;
            while (!nd.known && nd.low < threshold) {
                int bit = br.get_bit();
                if (bit < 0) return threshold;
                if (bit == 1) {
                    nd.value = nd.low;
                    nd.known = true;
                } else {
                    ++nd.low;
                }
            }
            low = nd.known ? nd.value : nd.low;
        }
        const Node& leaf = nodes[y * w + x];
        return leaf.known ? leaf.value : leaf.low;
    }
};

// ============================================================
// EBCOT Tier-1 Context Lookup Tables (ISO 15444-1 Table D.1 - D.3)
// ============================================================
// Flag bit layout per sample (with 1-px border around cblk):
// Bit 0: SIG (significant)
// Bit 1: SIGN (1 = negative, 0 = positive)
// Bit 2: VISITED (coded in current bitplane SPP)
// Bit 3: REFINED (already had first MRP)
static constexpr uint8_t F_SIG     = 1u << 0;
static constexpr uint8_t F_SIGN    = 1u << 1;
static constexpr uint8_t F_VISITED = 1u << 2;
static constexpr uint8_t F_REFINED = 1u << 3;

// Subband type: 0 = LL/LH, 1 = HL, 2 = HH
inline uint8_t zc_ctx(int subband_type, int h, int v, int d) noexcept {
    if (subband_type == 1) std::swap(h, v); // HL swaps H and V vs LL/LH
    if (subband_type != 2) {
        if (h == 2) return 8;
        if (h == 1) {
            if (v >= 1) return 7;
            if (d >= 1) return 6;
            return 5;
        }
        if (v == 2) return 4;
        if (v == 1) return 3;
        if (d >= 2) return 2;
        if (d == 1) return 1;
        return 0;
    } else {
        int hv = h + v;
        if (d >= 3) return 8;
        if (d == 2) return (hv >= 1) ? 7 : 6;
        if (d == 1) return (hv >= 2) ? 5 : ((hv == 1) ? 4 : 3);
        return (hv >= 2) ? 2 : ((hv == 1) ? 1 : 0);
    }
}

// Sign coding context & XOR prediction bit (returns (ctx, pred_sign))
// Table D.2: H/V contributions in {-1, 0, +1}
inline std::pair<uint8_t, uint8_t> sc_ctx(int h_contrib, int v_contrib) noexcept {
    uint8_t xor_bit = 0;
    if (h_contrib < 0) {
        h_contrib = -h_contrib;
        v_contrib = -v_contrib;
        xor_bit = 1;
    } else if (h_contrib == 0 && v_contrib < 0) {
        v_contrib = -v_contrib;
        xor_bit = 1;
    }
    uint8_t ctx;
    if (h_contrib == 1) {
        if (v_contrib == 1) ctx = 13;
        else if (v_contrib == 0) ctx = 12;
        else ctx = 11;
    } else { // h_contrib == 0
        ctx = (v_contrib == 1) ? 10 : 9;
    }
    return {ctx, xor_bit};
}

inline void reset_mq_contexts(uint8_t ctx[19]) noexcept {
    std::memset(ctx, 0, 19);
    ctx[0] = 4;  // ZC0 starts at state 4
    ctx[17] = 3; // RLC (AGG) starts at state 3
    ctx[18] = 46; // UNI fixed 0.5 probability (state 46)
}

struct CblkSegment {
    std::vector<uint8_t> data;
    int passes = 0;
    bool raw = false;
};

struct CodeBlock {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    int zero_bps = 0;
    int lblock = 3;
    int total_passes = 0;
    bool included = false;
    std::vector<CblkSegment> segments;
};

void decode_codeblock(const CodeBlock& cb, int subband_type, int num_bps, uint8_t cblk_style,
                      int roi_shift, int32_t* out_coeffs, int out_stride) {
    int w = cb.x1 - cb.x0;
    int h = cb.y1 - cb.y0;
    if (w <= 0 || h <= 0 || cb.total_passes <= 0 || cb.segments.empty()) return;

    const int fstride = w + 2;
    std::vector<uint8_t> flags(static_cast<size_t>(h + 2) * fstride, 0);
    std::vector<int32_t> mag(static_cast<size_t>(w) * h, 0);

    const bool bypass  = (cblk_style & 0x01) != 0;
    const bool reset_p = (cblk_style & 0x02) != 0;
    const bool termall = (cblk_style & 0x04) != 0;
    const bool vsc     = (cblk_style & 0x08) != 0;
    const bool segmark = (cblk_style & 0x20) != 0;

    uint8_t ctx[19];
    reset_mq_contexts(ctx);

    auto get_neighbors = [&](int x, int y, int& hn, int& vn, int& dn) noexcept {
        const uint8_t* row_c = flags.data() + static_cast<size_t>(y + 1) * fstride + (x + 1);
        const uint8_t* row_u = row_c - fstride;
        const uint8_t* row_d = row_c + fstride;
        bool mask_down = vsc && ((y & 3) == 3);
        uint8_t u  = row_u[0] & F_SIG;
        uint8_t d  = mask_down ? 0u : (row_d[0] & F_SIG);
        uint8_t l  = row_c[-1] & F_SIG;
        uint8_t r  = row_c[1] & F_SIG;
        uint8_t ul = row_u[-1] & F_SIG;
        uint8_t ur = row_u[1] & F_SIG;
        uint8_t dl = mask_down ? 0u : (row_d[-1] & F_SIG);
        uint8_t dr = mask_down ? 0u : (row_d[1] & F_SIG);
        hn = (l != 0) + (r != 0);
        vn = (u != 0) + (d != 0);
        dn = (ul != 0) + (ur != 0) + (dl != 0) + (dr != 0);
    };

    auto get_sign_contrib = [&](int x, int y, int& hc, int& vc) noexcept {
        const uint8_t* row_c = flags.data() + static_cast<size_t>(y + 1) * fstride + (x + 1);
        const uint8_t* row_u = row_c - fstride;
        const uint8_t* row_d = row_c + fstride;
        bool mask_down = vsc && ((y & 3) == 3);
        auto sgn = [](uint8_t f) noexcept -> int {
            if (!(f & F_SIG)) return 0;
            return (f & F_SIGN) ? -1 : 1;
        };
        hc = std::clamp(sgn(row_c[-1]) + sgn(row_c[1]), -1, 1);
        vc = std::clamp(sgn(row_u[0]) + (mask_down ? 0 : sgn(row_d[0])), -1, 1);
    };

    MqDecoder mq;
    RawBitDecoder raw;
    size_t seg_idx = 0;
    int seg_passes_left = 0;
    bool cur_raw = false;

    auto ensure_segment = [&](bool is_raw_pass) {
        if (seg_passes_left <= 0) {
            if (seg_idx < cb.segments.size()) {
                const auto& sg = cb.segments[seg_idx++];
                seg_passes_left = std::max(1, sg.passes);
                cur_raw = sg.raw || is_raw_pass;
                if (cur_raw) raw.init(sg.data.data(), sg.data.size());
                else mq.init(sg.data.data(), sg.data.size());
            } else {
                seg_passes_left = 1;
                cur_raw = is_raw_pass;
                if (cur_raw) raw.init(nullptr, 0);
                else mq.init(nullptr, 0);
            }
        }
    };

    int bp = num_bps - 1 - cb.zero_bps;
    int pass_type = 2; // First pass is ALWAYS Cleanup (2), then SPP (0), MRP (1), CUP (2)...

    for (int p = 0; p < cb.total_passes && bp >= 0; ++p) {
        // Bypass mode: starting after 10 passes (4 bitplanes: 1 CUP + 3*(SPP+MRP+CUP)), SPP & MRP are raw!
        bool want_raw = bypass && (p >= 10) && (pass_type == 0 || pass_type == 1);
        ensure_segment(want_raw);
        const int32_t one = 1 << bp;
        const int32_t half = one >> 1;

        if (pass_type == 0) {
            // Significance Propagation Pass (SPP)
            for (int y0 = 0; y0 < h; y0 += 4) {
                int y1 = std::min(h, y0 + 4);
                for (int x = 0; x < w; ++x) {
                    for (int y = y0; y < y1; ++y) {
                        uint8_t& fl = flags[static_cast<size_t>(y + 1) * fstride + (x + 1)];
                        if (fl & F_SIG) continue;
                        int hn, vn, dn;
                        get_neighbors(x, y, hn, vn, dn);
                        if (hn + vn + dn == 0) continue;
                        uint8_t bit = cur_raw ? raw.get_bit() : mq.decode(ctx[zc_ctx(subband_type, hn, vn, dn)]);
                        fl |= F_VISITED;
                        if (bit) {
                            uint8_t sign;
                            if (cur_raw) {
                                sign = raw.get_bit();
                            } else {
                                int hc, vc;
                                get_sign_contrib(x, y, hc, vc);
                                auto [sctx, xbit] = sc_ctx(hc, vc);
                                sign = mq.decode(ctx[sctx]) ^ xbit;
                            }
                            fl |= F_SIG | (sign ? F_SIGN : 0u);
                            mag[static_cast<size_t>(y) * w + x] = one | half;
                        }
                    }
                }
            }
        } else if (pass_type == 1) {
            // Magnitude Refinement Pass (MRP)
            for (int y0 = 0; y0 < h; y0 += 4) {
                int y1 = std::min(h, y0 + 4);
                for (int x = 0; x < w; ++x) {
                    for (int y = y0; y < y1; ++y) {
                        uint8_t& fl = flags[static_cast<size_t>(y + 1) * fstride + (x + 1)];
                        if (!(fl & F_SIG) || (fl & F_VISITED)) continue;
                        uint8_t bit;
                        if (cur_raw) {
                            bit = raw.get_bit();
                        } else {
                            uint8_t mctx;
                            if (fl & F_REFINED) {
                                mctx = 16;
                            } else {
                                int hn, vn, dn;
                                get_neighbors(x, y, hn, vn, dn);
                                mctx = (hn + vn + dn > 0) ? 15 : 14;
                            }
                            bit = mq.decode(ctx[mctx]);
                        }
                        fl |= F_REFINED;
                        int32_t& m = mag[static_cast<size_t>(y) * w + x];
                        m = (m & ~one) | (bit ? one : 0) | half;
                    }
                }
            }
        } else {
            // Cleanup Pass (CUP)
            for (int y0 = 0; y0 < h; y0 += 4) {
                int y1 = std::min(h, y0 + 4);
                bool full_stripe = (y1 - y0 == 4);
                for (int x = 0; x < w; ++x) {
                    int y = y0;
                    if (full_stripe) {
                        // Check RLC eligibility: all 4 samples in stripe insignificant, unvisited, and 0 significant neighbors
                        bool rlc_ok = true;
                        for (int dy = 0; dy < 4; ++dy) {
                            uint8_t fl = flags[static_cast<size_t>(y0 + dy + 1) * fstride + (x + 1)];
                            if (fl & (F_SIG | F_VISITED)) { rlc_ok = false; break; }
                            int hn, vn, dn;
                            get_neighbors(x, y0 + dy, hn, vn, dn);
                            if (hn + vn + dn != 0) { rlc_ok = false; break; }
                        }
                        if (rlc_ok) {
                            if (mq.decode(ctx[17]) == 0) {
                                // All 4 samples are 0!
                                continue;
                            }
                            int run = (mq.decode(ctx[18]) << 1) | mq.decode(ctx[18]);
                            y = y0 + run;
                            uint8_t& fl = flags[static_cast<size_t>(y + 1) * fstride + (x + 1)];
                            int hc, vc;
                            get_sign_contrib(x, y, hc, vc);
                            auto [sctx, xbit] = sc_ctx(hc, vc);
                            uint8_t sign = mq.decode(ctx[sctx]) ^ xbit;
                            fl |= F_SIG | (sign ? F_SIGN : 0u);
                            mag[static_cast<size_t>(y) * w + x] = one | half;
                            ++y;
                        }
                    }
                    for (; y < y1; ++y) {
                        uint8_t& fl = flags[static_cast<size_t>(y + 1) * fstride + (x + 1)];
                        if (fl & (F_SIG | F_VISITED)) {
                            fl &= static_cast<uint8_t>(~F_VISITED);
                            continue;
                        }
                        int hn, vn, dn;
                        get_neighbors(x, y, hn, vn, dn);
                        if (mq.decode(ctx[zc_ctx(subband_type, hn, vn, dn)])) {
                            int hc, vc;
                            get_sign_contrib(x, y, hc, vc);
                            auto [sctx, xbit] = sc_ctx(hc, vc);
                            uint8_t sign = mq.decode(ctx[sctx]) ^ xbit;
                            fl |= F_SIG | (sign ? F_SIGN : 0u);
                            mag[static_cast<size_t>(y) * w + x] = one | half;
                        }
                    }
                }
            }
            if (segmark) {
                for (int k = 0; k < 4; ++k) (void)mq.decode(ctx[18]);
            }
            // Clear any remaining F_VISITED flags for next bitplane
            for (int y = 0; y < h; ++y) {
                uint8_t* frow = flags.data() + static_cast<size_t>(y + 1) * fstride + 1;
                for (int x = 0; x < w; ++x) frow[x] &= static_cast<uint8_t>(~F_VISITED);
            }
            --bp;
        }

        if (reset_p) reset_mq_contexts(ctx);
        --seg_passes_left;
        if (termall) seg_passes_left = 0;
        pass_type = (pass_type + 1) % 3;
    }

    // Write signed coefficients (with optional ROI max-shift de-shifting)
    for (int y = 0; y < h; ++y) {
        int32_t* dst = out_coeffs + static_cast<size_t>(cb.y0 + y) * out_stride + cb.x0;
        const uint8_t* frow = flags.data() + static_cast<size_t>(y + 1) * fstride + 1;
        const int32_t* mrow = mag.data() + static_cast<size_t>(y) * w;
        for (int x = 0; x < w; ++x) {
            int32_t v = mrow[x];
            if (roi_shift > 0 && roi_shift < 31 && v >= (1 << roi_shift)) {
                v >>= roi_shift;
            }
            dst[x] = (frow[x] & F_SIGN) ? -v : v;
        }
    }
}

// ============================================================
// Inverse 1D & 2D DWT (ISO 15444-1 Annex F)
// ============================================================
void idwt_1d_53(int32_t* out, const int32_t* low, int n_low, const int32_t* high, int n_high, int cas) noexcept {
    int n = n_low + n_high;
    if (n <= 0) return;
    if (n == 1) {
        out[0] = (cas == 0) ? low[0] : (high[0] >> 1);
        return;
    }
    // Interleave: even indices (relative to origin) get low, odd get high
    // If cas == 0: out[0]=low[0], out[1]=high[0], out[2]=low[1]...
    // If cas == 1: out[0]=high[0], out[1]=low[0], out[2]=high[1]...
    for (int i = 0; i < n_low; ++i) out[2 * i + cas] = low[i];
    for (int i = 0; i < n_high; ++i) out[2 * i + (1 - cas)] = high[i];

    auto at = [&](int idx) noexcept -> int32_t {
        if (idx < 0) idx = -idx;
        if (idx >= n) idx = 2 * n - 2 - idx;
        if (idx < 0) idx = 0;
        if (idx >= n) idx = n - 1;
        return out[idx];
    };

    // Step 1: update even samples (i = cas, cas+2, ...)
    for (int i = cas; i < n; i += 2) {
        int64_t d = (static_cast<int64_t>(at(i - 1)) + static_cast<int64_t>(at(i + 1)) + 2) >> 2;
        out[i] = static_cast<int32_t>(static_cast<int64_t>(out[i]) - d);
    }
    // Step 2: predict odd samples (i = 1-cas, 3-cas, ...)
    for (int i = 1 - cas; i < n; i += 2) {
        int64_t d = (static_cast<int64_t>(at(i - 1)) + static_cast<int64_t>(at(i + 1))) >> 1;
        out[i] = static_cast<int32_t>(static_cast<int64_t>(out[i]) + d);
    }
}

void idwt_1d_97(float* out, const float* low, int n_low, const float* high, int n_high, int cas) noexcept {
    int n = n_low + n_high;
    if (n <= 0) return;
    if (n == 1) {
        out[0] = (cas == 0) ? low[0] : (high[0] * 0.5f);
        return;
    }
    static constexpr float ALPHA = -1.586134342059924f;
    static constexpr float BETA  = -0.052980118572961f;
    static constexpr float GAMMA =  0.882911075530934f;
    static constexpr float DELTA =  0.443506852043971f;
    static constexpr float K     =  1.230174104914001f;
    static constexpr float INV_K =  1.0f / K;

    for (int i = 0; i < n_low; ++i) out[2 * i + cas] = low[i] * K;
    for (int i = 0; i < n_high; ++i) out[2 * i + (1 - cas)] = high[i] * INV_K;

    auto at = [&](int idx) noexcept -> float {
        if (idx < 0) idx = -idx;
        if (idx >= n) idx = 2 * n - 2 - idx;
        if (idx < 0) idx = 0;
        if (idx >= n) idx = n - 1;
        return out[idx];
    };

    // Inverse lifting steps (reverse order of forward 9/7)
    for (int i = cas; i < n; i += 2) out[i] -= DELTA * (at(i - 1) + at(i + 1));
    for (int i = 1 - cas; i < n; i += 2) out[i] -= GAMMA * (at(i - 1) + at(i + 1));
    for (int i = cas; i < n; i += 2) out[i] -= BETA * (at(i - 1) + at(i + 1));
    for (int i = 1 - cas; i < n; i += 2) out[i] -= ALPHA * (at(i - 1) + at(i + 1));
}

// ============================================================
// J2K Codestream Structures
// ============================================================
struct CodingStyle {
    int decomp_levels = 0;
    int cblk_w_exp = 4; // actual = 1 << (exp + 2)
    int cblk_h_exp = 4;
    uint8_t cblk_style = 0;
    uint8_t transform = 0; // 0 = 9/7 irrev, 1 = 5/3 rev
    uint8_t scod = 0;
    uint8_t prog_order = 0;
    uint16_t num_layers = 1;
    uint8_t mct = 0;
    std::vector<std::pair<uint8_t, uint8_t>> prec_exp; // (ppx, ppy) per resolution
};

struct QuantStyle {
    uint8_t style = 0; // 0=none (rev), 1=scalar derived, 2=scalar expounded
    uint8_t guard_bits = 1;
    std::vector<uint8_t> exp;
    std::vector<uint16_t> mant;
};

struct PocEntry {
    uint8_t r_start = 0, r_end = 0;
    uint16_t l_end = 0;
    uint16_t c_start = 0, c_end = 0;
    uint8_t prog = 0;
};

struct Precinct {
    int cbx0 = 0, cby0 = 0, cbx1 = 0, cby1 = 0;
    TagTree incl_tt;
    TagTree zbp_tt;
};

struct Subband {
    int type = 0; // 0=LL/LH, 1=HL, 2=HH
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    int num_bps = 8;
    float step_size = 1.0f;
    int cbx_n = 0, cby_n = 0;
    std::vector<CodeBlock> cblks;
    std::vector<Precinct> precincts;
    int px_n = 0, py_n = 0;
};

struct Resolution {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    int px_n = 0, py_n = 0;
    int ppx = 15, ppy = 15;
    std::vector<Subband> bands; // 1 for res 0 (LL), 3 for res > 0 (HL, LH, HH)
};

// Decode number of coding passes (ISO 15444-1 Table B.4)
int read_num_passes(PktBitReader& br) noexcept {
    if (br.get_bit() == 0) return 1;
    if (br.get_bit() == 0) return 2;
    uint32_t v = br.get_bits(2);
    if (v != 3) return static_cast<int>(3 + v);
    v = br.get_bits(5);
    if (v != 31) return static_cast<int>(6 + v);
    v = br.get_bits(7);
    return static_cast<int>(37 + v);
}

int floor_log2_u32(uint32_t v) noexcept {
    int r = 0;
    while (v >>= 1) ++r;
    return r;
}

} // namespace

// Full ITU-T T.800 (JPEG 2000 Part 1) + JP2 Decoder
DecodedImage decode_jpx(std::span<const uint8_t> input) {
    DecodedImage img;
    Jp2Info jp2 = unwrap_jp2(input);
    auto cs = jp2.codestream;
    if (cs.size() < 4 || cs[0] != 0xFF || cs[1] != 0x4F) return img;

    // Image & SIZ parameters
    uint32_t xsiz = 0, ysiz = 0, xosiz = 0, yosiz = 0;
    uint32_t xtsiz = 0, ytsiz = 0, xtosiz = 0, ytosiz = 0;
    int ncomp = 0;
    struct CompSiz { uint8_t prec = 8; bool is_signed = false; uint8_t xrsiz = 1; uint8_t yrsiz = 1; };
    std::vector<CompSiz> comps;

    CodingStyle main_cod;
    bool has_main_cod = false;
    std::vector<std::pair<bool, CodingStyle>> main_coc;
    QuantStyle main_qcd;
    bool has_main_qcd = false;
    std::vector<std::pair<bool, QuantStyle>> main_qcc;
    std::vector<int> main_roi;
    std::vector<PocEntry> main_poc;
    std::vector<uint8_t> ppm_data;

    auto parse_cod = [](const uint8_t* seg, size_t slen, CodingStyle& c) -> bool {
        if (slen < 10) return false;
        c.scod = seg[0];
        c.prog_order = seg[1];
        c.num_layers = r16(seg + 2);
        if (c.num_layers == 0 || c.num_layers > 4096) return false;
        c.mct = seg[4];
        c.decomp_levels = seg[5];
        if (c.decomp_levels > 16) return false;
        c.cblk_w_exp = (seg[6] & 0x0F);
        c.cblk_h_exp = (seg[7] & 0x0F);
        if (c.cblk_w_exp > 8 || c.cblk_h_exp > 8 || c.cblk_w_exp + c.cblk_h_exp > 8) return false;
        c.cblk_style = seg[8];
        c.transform = seg[9];
        c.prec_exp.clear();
        if (c.scod & 0x01) {
            for (int r = 0; r <= c.decomp_levels && 10 + static_cast<size_t>(r) < slen; ++r) {
                uint8_t pp = seg[10 + r];
                c.prec_exp.push_back({static_cast<uint8_t>(pp & 0x0F), static_cast<uint8_t>((pp >> 4) & 0x0F)});
            }
        }
        return true;
    };

    auto parse_coc = [](const uint8_t* seg, size_t slen, int nc, int& out_c, CodingStyle& c) -> bool {
        size_t off = (nc < 257) ? 1 : 2;
        if (slen < off + 6) return false;
        out_c = (nc < 257) ? seg[0] : r16(seg);
        if (out_c < 0 || out_c >= nc) return false;
        uint8_t scoc = seg[off];
        c.scod = static_cast<uint8_t>((c.scod & ~1u) | (scoc & 1u));
        c.decomp_levels = seg[off + 1];
        if (c.decomp_levels > 16) return false;
        c.cblk_w_exp = seg[off + 2] & 0x0F;
        c.cblk_h_exp = seg[off + 3] & 0x0F;
        if (c.cblk_w_exp > 8 || c.cblk_h_exp > 8 || c.cblk_w_exp + c.cblk_h_exp > 8) return false;
        c.cblk_style = seg[off + 4];
        c.transform = seg[off + 5];
        c.prec_exp.clear();
        if (scoc & 0x01) {
            for (int r = 0; r <= c.decomp_levels && off + 6 + static_cast<size_t>(r) < slen; ++r) {
                uint8_t pp = seg[off + 6 + r];
                c.prec_exp.push_back({static_cast<uint8_t>(pp & 0x0F), static_cast<uint8_t>((pp >> 4) & 0x0F)});
            }
        }
        return true;
    };

    auto parse_qcd = [](const uint8_t* seg, size_t slen, QuantStyle& q) -> bool {
        if (slen < 1) return false;
        q.style = seg[0] & 0x1F;
        q.guard_bits = (seg[0] >> 5) & 0x07;
        q.exp.clear();
        q.mant.clear();
        if (q.style == 0) {
            for (size_t i = 1; i < slen; ++i) {
                q.exp.push_back(static_cast<uint8_t>(seg[i] >> 3));
                q.mant.push_back(0);
            }
        } else if (q.style == 1 || q.style == 2) {
            for (size_t i = 1; i + 1 < slen; i += 2) {
                uint16_t v = r16(seg + i);
                q.exp.push_back(static_cast<uint8_t>(v >> 11));
                q.mant.push_back(static_cast<uint16_t>(v & 0x7FFu));
            }
        } else {
            return false;
        }
        return true;
    };

    struct TilePart {
        int tile_idx = 0;
        std::vector<uint8_t> data;
        bool has_cod = false;
        CodingStyle cod;
        std::vector<std::pair<int, CodingStyle>> cocs;
        bool has_qcd = false;
        QuantStyle qcd;
        std::vector<std::pair<int, QuantStyle>> qccs;
        std::vector<std::pair<int, int>> rois;
        std::vector<PocEntry> pocs;
        std::vector<uint8_t> ppt;
    };

    // Parse Main Header (up to first SOT)
    size_t pos = 2;
    bool has_siz = false;
    while (pos + 2 <= cs.size()) {
        if (cs[pos] != 0xFF) { ++pos; continue; }
        uint8_t m = cs[pos + 1];
        if (m == 0x90 || m == 0xD9) break; // SOT or EOC
        pos += 2;
        if (m == 0x4F || m == 0x92 || m == 0x93) continue; // marker without length
        if (pos + 2 > cs.size()) break;
        uint16_t len = r16(cs.data() + pos);
        if (len < 2 || pos + len > cs.size()) break;
        const uint8_t* seg = cs.data() + pos + 2;
        size_t slen = len - 2;

        if (m == 0x51 && slen >= 36) { // SIZ
            xsiz = r32(seg + 2);
            ysiz = r32(seg + 6);
            xosiz = r32(seg + 10);
            yosiz = r32(seg + 14);
            xtsiz = r32(seg + 18);
            ytsiz = r32(seg + 22);
            xtosiz = r32(seg + 26);
            ytosiz = r32(seg + 30);
            uint16_t csiz = r16(seg + 34);
            if (xsiz <= xosiz || ysiz <= yosiz || csiz == 0 || csiz > 16) return img;
            if (xsiz > 0x3FFFFFFFu || ysiz > 0x3FFFFFFFu) return img;
            if (xtsiz == 0 || ytsiz == 0 || xtosiz > xosiz || ytosiz > yosiz) return img;
            if (static_cast<uint64_t>(xtosiz) + xtsiz <= xosiz ||
                static_cast<uint64_t>(ytosiz) + ytsiz <= yosiz) return img;
            uint64_t w = xsiz - xosiz;
            uint64_t h = ysiz - yosiz;
            if (w > 32768 || h > 32768 || w * h * csiz > 128'000'000ULL) return img;
            uint64_t ntx = (static_cast<uint64_t>(xsiz) - xtosiz + xtsiz - 1) / xtsiz;
            uint64_t nty = (static_cast<uint64_t>(ysiz) - ytosiz + ytsiz - 1) / ytsiz;
            if (ntx == 0 || nty == 0 || ntx * nty > 4096) return img;
            if (slen < 36u + static_cast<size_t>(csiz) * 3u) return img;
            ncomp = csiz;
            comps.resize(ncomp);
            for (int c = 0; c < ncomp; ++c) {
                uint8_t ssiz = seg[36 + c * 3];
                uint8_t xr = seg[36 + c * 3 + 1];
                uint8_t yr = seg[36 + c * 3 + 2];
                if (xr == 0 || yr == 0 || xr > 16 || yr > 16) return img;
                uint8_t prec = static_cast<uint8_t>((ssiz & 0x7F) + 1);
                if (prec == 0 || prec > 24) return img;
                comps[c] = {prec, (ssiz & 0x80) != 0, xr, yr};
                // Check non-empty component (defeats jpx_componente_vacio!)
                int64_t cx0 = ceil_div(xosiz, xr), cx1 = ceil_div(xsiz, xr);
                int64_t cy0 = ceil_div(yosiz, yr), cy1 = ceil_div(ysiz, yr);
                if (cx1 <= cx0 || cy1 <= cy0) return img;
            }
            main_coc.assign(ncomp, {false, CodingStyle{}});
            main_qcc.assign(ncomp, {false, QuantStyle{}});
            main_roi.assign(ncomp, 0);
            has_siz = true;
        } else if (m == 0x52) { // COD
            if (!parse_cod(seg, slen, main_cod)) return img;
            has_main_cod = true;
        } else if (m == 0x53 && has_siz) { // COC
            int ci = 0;
            CodingStyle cc = main_cod;
            if (parse_coc(seg, slen, ncomp, ci, cc)) {
                main_coc[ci] = {true, std::move(cc)};
            }
        } else if (m == 0x5C) { // QCD
            if (!parse_qcd(seg, slen, main_qcd)) return img;
            has_main_qcd = true;
        } else if (m == 0x5D && has_siz) { // QCC
            size_t off = (ncomp < 257) ? 1 : 2;
            if (slen > off) {
                int ci = (ncomp < 257) ? seg[0] : r16(seg);
                QuantStyle q;
                if (ci >= 0 && ci < ncomp && parse_qcd(seg + off, slen - off, q)) {
                    main_qcc[ci] = {true, std::move(q)};
                }
            }
        } else if (m == 0x5E && has_siz) { // RGN
            size_t off = (ncomp < 257) ? 1 : 2;
            if (slen >= off + 2) {
                int ci = (ncomp < 257) ? seg[0] : r16(seg);
                if (ci >= 0 && ci < ncomp && seg[off] == 0 && seg[off + 1] <= 30) main_roi[ci] = seg[off + 1];
            }
        } else if (m == 0x5F && has_siz) { // POC
            size_t esz = (ncomp < 257) ? 7 : 9;
            for (size_t off = 0; off + esz <= slen && main_poc.size() < 64; off += esz) {
                PocEntry pe;
                pe.r_start = seg[off];
                pe.c_start = (ncomp < 257) ? seg[off + 1] : r16(seg + off + 1);
                size_t o2 = (ncomp < 257) ? 2 : 3;
                pe.l_end = r16(seg + off + o2);
                pe.r_end = seg[off + o2 + 2];
                pe.c_end = (ncomp < 257) ? seg[off + o2 + 3] : r16(seg + off + o2 + 3);
                pe.prog = seg[off + esz - 1];
                main_poc.push_back(pe);
            }
        } else if (m == 0x60 && slen > 1) { // PPM
            if (ppm_data.size() + slen - 1 <= 16ULL * 1024 * 1024) {
                ppm_data.insert(ppm_data.end(), seg + 1, seg + slen);
            }
        }
        pos += len;
    }

    if (!has_siz || !has_main_cod || !has_main_qcd) return img;

    const int img_w = static_cast<int>(xsiz - xosiz);
    const int img_h = static_cast<int>(ysiz - yosiz);
    const int ntx = static_cast<int>((static_cast<uint64_t>(xsiz) - xtosiz + xtsiz - 1) / xtsiz);
    const int nty = static_cast<int>((static_cast<uint64_t>(ysiz) - ytosiz + ytsiz - 1) / ytsiz);
    const int num_tiles = ntx * nty;

    // Collect all tile-parts
    std::vector<TilePart> tiles(static_cast<size_t>(num_tiles));
    for (int t = 0; t < num_tiles; ++t) tiles[t].tile_idx = t;

    while (pos + 2 <= cs.size()) {
        if (cs[pos] != 0xFF) { ++pos; continue; }
        uint8_t m = cs[pos + 1];
        if (m == 0xD9) break; // EOC
        if (m != 0x90) { ++pos; continue; } // Wait for SOT
        size_t sot_start = pos;
        pos += 2;
        if (pos + 10 > cs.size()) break;
        uint16_t lsot = r16(cs.data() + pos);
        if (lsot < 10 || pos + lsot > cs.size()) break;
        uint16_t isot = r16(cs.data() + pos + 2);
        uint32_t psot = r32(cs.data() + pos + 4);
        pos += lsot;

        size_t tp_end = (psot == 0) ? cs.size() : std::min(cs.size(), sot_start + static_cast<size_t>(psot));
        if (tp_end < pos) tp_end = cs.size();

        TilePart* tp = (isot < num_tiles) ? &tiles[isot] : nullptr;

        // Parse tile-part header markers until SOD (0xFF93)
        bool found_sod = false;
        while (pos + 2 <= tp_end) {
            if (cs[pos] != 0xFF) break;
            uint8_t tm = cs[pos + 1];
            pos += 2;
            if (tm == 0x93) { found_sod = true; break; }
            if (tm == 0xD9) break;
            if (pos + 2 > tp_end) break;
            uint16_t tlen = r16(cs.data() + pos);
            if (tlen < 2 || pos + tlen > tp_end) break;
            const uint8_t* tseg = cs.data() + pos + 2;
            size_t tslen = tlen - 2;

            if (tp) {
                if (tm == 0x52) {
                    if (parse_cod(tseg, tslen, tp->cod)) tp->has_cod = true;
                } else if (tm == 0x53) {
                    int ci = 0;
                    CodingStyle cc = tp->has_cod ? tp->cod : main_cod;
                    if (parse_coc(tseg, tslen, ncomp, ci, cc)) tp->cocs.push_back({ci, std::move(cc)});
                } else if (tm == 0x5C) {
                    if (parse_qcd(tseg, tslen, tp->qcd)) tp->has_qcd = true;
                } else if (tm == 0x5D) {
                    size_t off = (ncomp < 257) ? 1 : 2;
                    if (tslen > off) {
                        int ci = (ncomp < 257) ? tseg[0] : r16(tseg);
                        QuantStyle q;
                        if (ci >= 0 && ci < ncomp && parse_qcd(tseg + off, tslen - off, q)) {
                            tp->qccs.push_back({ci, std::move(q)});
                        }
                    }
                } else if (tm == 0x5E) {
                    size_t off = (ncomp < 257) ? 1 : 2;
                    if (tslen >= off + 2) {
                        int ci = (ncomp < 257) ? tseg[0] : r16(tseg);
                        if (ci >= 0 && ci < ncomp && tseg[off] == 0 && tseg[off + 1] <= 30) tp->rois.push_back({ci, tseg[off + 1]});
                    }
                } else if (tm == 0x5F) {
                    size_t esz = (ncomp < 257) ? 7 : 9;
                    for (size_t off = 0; off + esz <= tslen && tp->pocs.size() < 64; off += esz) {
                        PocEntry pe;
                        pe.r_start = tseg[off];
                        pe.c_start = (ncomp < 257) ? tseg[off + 1] : r16(tseg + off + 1);
                        size_t o2 = (ncomp < 257) ? 2 : 3;
                        pe.l_end = r16(tseg + off + o2);
                        pe.r_end = tseg[off + o2 + 2];
                        pe.c_end = (ncomp < 257) ? tseg[off + o2 + 3] : r16(tseg + off + o2 + 3);
                        pe.prog = tseg[off + esz - 1];
                        tp->pocs.push_back(pe);
                    }
                } else if (tm == 0x61 && tslen > 1) { // PPT
                    if (tp->ppt.size() + tslen - 1 <= 16ULL * 1024 * 1024) {
                        tp->ppt.insert(tp->ppt.end(), tseg + 1, tseg + tslen);
                    }
                }
            }
            pos += tlen;
        }

        if (found_sod && tp && pos < tp_end) {
            size_t dlen = tp_end - pos;
            if (psot == 0 && dlen >= 2 && cs[tp_end - 2] == 0xFF && cs[tp_end - 1] == 0xD9) {
                dlen -= 2;
            }
            if (tp->data.size() + dlen <= 64ULL * 1024 * 1024) {
                tp->data.insert(tp->data.end(), cs.data() + pos, cs.data() + pos + dlen);
            }
        }
        pos = tp_end;
    }

    // Prepare output per-component float/int planes at full image resolution
    std::vector<std::vector<float>> comp_planes(static_cast<size_t>(ncomp));
    for (int c = 0; c < ncomp; ++c) {
        comp_planes[c].assign(static_cast<size_t>(img_w) * img_h, 0.0f);
    }

    // Decode each tile
    size_t ppm_pos = 0;
    for (int t = 0; t < num_tiles; ++t) {
        const TilePart& tp = tiles[t];
        if (tp.data.empty()) continue;

        int tx = t % ntx;
        int ty = t / ntx;
        int64_t tx0 = std::max<int64_t>(xosiz, static_cast<int64_t>(xtosiz) + static_cast<int64_t>(tx) * xtsiz);
        int64_t ty0 = std::max<int64_t>(yosiz, static_cast<int64_t>(ytosiz) + static_cast<int64_t>(ty) * ytsiz);
        int64_t tx1 = std::min<int64_t>(xsiz,  static_cast<int64_t>(xtosiz) + static_cast<int64_t>(tx + 1) * xtsiz);
        int64_t ty1 = std::min<int64_t>(ysiz,  static_cast<int64_t>(ytosiz) + static_cast<int64_t>(ty + 1) * ytsiz);
        if (tx1 <= tx0 || ty1 <= ty0) continue;

        CodingStyle base_cod = tp.has_cod ? tp.cod : main_cod;
        QuantStyle base_qcd = tp.has_qcd ? tp.qcd : main_qcd;

        std::vector<CodingStyle> ccod(static_cast<size_t>(ncomp), base_cod);
        std::vector<QuantStyle> cqcd(static_cast<size_t>(ncomp), base_qcd);
        std::vector<int> croi = main_roi;
        for (int c = 0; c < ncomp; ++c) {
            if (!tp.has_cod && main_coc[c].first) {
                CodingStyle cc = main_coc[c].second;
                cc.prog_order = base_cod.prog_order;
                cc.num_layers = base_cod.num_layers;
                cc.mct = base_cod.mct;
                cc.scod = static_cast<uint8_t>((base_cod.scod & ~1u) | (cc.scod & 1u));
                ccod[c] = std::move(cc);
            }
            if (!tp.has_qcd && main_qcc[c].first) cqcd[c] = main_qcc[c].second;
        }
        for (const auto& [ci, cc] : tp.cocs) {
            CodingStyle tmp = cc;
            tmp.prog_order = base_cod.prog_order;
            tmp.num_layers = base_cod.num_layers;
            tmp.mct = base_cod.mct;
            tmp.scod = static_cast<uint8_t>((base_cod.scod & ~1u) | (tmp.scod & 1u));
            ccod[ci] = std::move(tmp);
        }
        for (const auto& [ci, qq] : tp.qccs) cqcd[ci] = qq;
        for (const auto& [ci, rv] : tp.rois) croi[ci] = rv;

        // Build tile-component resolutions, subbands, precincts, and codeblocks
        struct TileComp {
            int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
            std::vector<Resolution> res;
        };
        std::vector<TileComp> tcs(static_cast<size_t>(ncomp));
        int max_res = 0;
        int max_prec = 0;

        for (int c = 0; c < ncomp; ++c) {
            TileComp& tc = tcs[c];
            tc.x0 = ceil_div(tx0, comps[c].xrsiz);
            tc.y0 = ceil_div(ty0, comps[c].yrsiz);
            tc.x1 = ceil_div(tx1, comps[c].xrsiz);
            tc.y1 = ceil_div(ty1, comps[c].yrsiz);
            const auto& cod = ccod[c];
            const auto& qcd = cqcd[c];
            int nl = cod.decomp_levels;
            int nres = nl + 1;
            max_res = std::max(max_res, nres);
            tc.res.resize(static_cast<size_t>(nres));

            int cblk_w_max = 1 << (cod.cblk_w_exp + 2);
            int cblk_h_max = 1 << (cod.cblk_h_exp + 2);

            for (int r = 0; r < nres; ++r) {
                Resolution& rs = tc.res[r];
                int shift = nl - r;
                rs.x0 = ceil_div_pow2(tc.x0, shift);
                rs.y0 = ceil_div_pow2(tc.y0, shift);
                rs.x1 = ceil_div_pow2(tc.x1, shift);
                rs.y1 = ceil_div_pow2(tc.y1, shift);

                rs.ppx = (r < static_cast<int>(cod.prec_exp.size())) ? cod.prec_exp[r].first : 15;
                rs.ppy = (r < static_cast<int>(cod.prec_exp.size())) ? cod.prec_exp[r].second : 15;
                if (rs.x1 > rs.x0 && rs.y1 > rs.y0) {
                    int px0 = rs.x0 >> rs.ppx;
                    int px1 = ceil_div_pow2(rs.x1, rs.ppx);
                    int py0 = rs.y0 >> rs.ppy;
                    int py1 = ceil_div_pow2(rs.y1, rs.ppy);
                    rs.px_n = std::max(0, px1 - px0);
                    rs.py_n = std::max(0, py1 - py0);
                    if (static_cast<uint64_t>(rs.px_n) * static_cast<uint64_t>(rs.py_n) > 65536ULL) return img;
                }
                max_prec = std::max(max_prec, rs.px_n * rs.py_n);

                int nbands = (r == 0) ? 1 : 3;
                rs.bands.resize(static_cast<size_t>(nbands));
                for (int b = 0; b < nbands; ++b) {
                    Subband& sb = rs.bands[b];
                    int xob = (r == 0) ? 0 : ((b == 0 || b == 2) ? 1 : 0); // HL:1, LH:0, HH:1
                    int yob = (r == 0) ? 0 : ((b == 1 || b == 2) ? 1 : 0); // HL:0, LH:1, HH:1
                    sb.type = (r == 0) ? 0 : ((b == 0) ? 1 : ((b == 1) ? 0 : 2));
                    int nb_decomp = (r == 0) ? nl : (nl - r + 1);
                    int64_t half_s = (nb_decomp > 0) ? (1LL << (nb_decomp - 1)) : 0;
                    sb.x0 = ceil_div_pow2(static_cast<int64_t>(tc.x0) - xob * half_s, nb_decomp);
                    sb.y0 = ceil_div_pow2(static_cast<int64_t>(tc.y0) - yob * half_s, nb_decomp);
                    sb.x1 = ceil_div_pow2(static_cast<int64_t>(tc.x1) - xob * half_s, nb_decomp);
                    sb.y1 = ceil_div_pow2(static_cast<int64_t>(tc.y1) - yob * half_s, nb_decomp);

                    // Quantization parameters for this subband
                    int qidx = (r == 0) ? 0 : (1 + (r - 1) * 3 + b);
                    int gain = (r == 0) ? 0 : ((b == 2) ? 2 : 1);
                    uint8_t exp_b = 8;
                    uint16_t mant_b = 0;
                    if (qcd.style == 1 && !qcd.exp.empty()) {
                        // Scalar derived from LL0 (ISO 15444-1 Eq. E-5: exp_b = exp_0 - N_L + n_b)
                        int e = static_cast<int>(qcd.exp[0]) - nl + nb_decomp;
                        exp_b = static_cast<uint8_t>(std::max(0, e));
                        mant_b = qcd.mant[0];
                    } else if (qidx < static_cast<int>(qcd.exp.size())) {
                        exp_b = qcd.exp[qidx];
                        mant_b = qcd.mant[qidx];
                    } else if (!qcd.exp.empty()) {
                        exp_b = qcd.exp.back();
                        mant_b = qcd.mant.back();
                    }
                    sb.num_bps = std::clamp<int>(static_cast<int>(qcd.guard_bits) + static_cast<int>(exp_b) - 1, 1, 31);
                    int rb = comps[c].prec + gain;
                    sb.step_size = (1.0f + static_cast<float>(mant_b) / 2048.0f) *
                                   std::ldexp(1.0f, rb - static_cast<int>(exp_b));

                    int ppx_b = (r == 0) ? rs.ppx : std::max(0, rs.ppx - 1);
                    int ppy_b = (r == 0) ? rs.ppy : std::max(0, rs.ppy - 1);
                    int cbw = std::min(cblk_w_max, 1 << std::min(15, ppx_b));
                    int cbh = std::min(cblk_h_max, 1 << std::min(15, ppy_b));
                    int cbw_e = floor_log2_u32(static_cast<uint32_t>(cbw));
                    int cbh_e = floor_log2_u32(static_cast<uint32_t>(cbh));

                    if (sb.x1 > sb.x0 && sb.y1 > sb.y0) {
                        int cbx0_g = sb.x0 >> cbw_e;
                        int cby0_g = sb.y0 >> cbh_e;
                        int cbx1_g = ceil_div_pow2(sb.x1, cbw_e);
                        int cby1_g = ceil_div_pow2(sb.y1, cbh_e);
                        sb.cbx_n = cbx1_g - cbx0_g;
                        sb.cby_n = cby1_g - cby0_g;
                        if (static_cast<int64_t>(sb.cbx_n) * sb.cby_n > 262144) return img;
                        sb.cblks.resize(static_cast<size_t>(sb.cbx_n) * sb.cby_n);
                        for (int cy = 0; cy < sb.cby_n; ++cy) {
                            for (int cx = 0; cx < sb.cbx_n; ++cx) {
                                CodeBlock& cb = sb.cblks[static_cast<size_t>(cy) * sb.cbx_n + cx];
                                cb.x0 = std::max(sb.x0, (cbx0_g + cx) << cbw_e) - sb.x0;
                                cb.y0 = std::max(sb.y0, (cby0_g + cy) << cbh_e) - sb.y0;
                                cb.x1 = std::min(sb.x1, (cbx0_g + cx + 1) << cbw_e) - sb.x0;
                                cb.y1 = std::min(sb.y1, (cby0_g + cy + 1) << cbh_e) - sb.y0;
                            }
                        }

                        sb.px_n = rs.px_n;
                        sb.py_n = rs.py_n;
                        sb.precincts.resize(static_cast<size_t>(sb.px_n) * sb.py_n);
                        int p0x = rs.x0 >> rs.ppx;
                        int p0y = rs.y0 >> rs.ppy;
                        for (int py = 0; py < sb.py_n; ++py) {
                            for (int px = 0; px < sb.px_n; ++px) {
                                Precinct& pr = sb.precincts[static_cast<size_t>(py) * sb.px_n + px];
                                int rx0_p = (p0x + px) << ppx_b;
                                int ry0_p = (p0y + py) << ppy_b;
                                int rx1_p = (p0x + px + 1) << ppx_b;
                                int ry1_p = (p0y + py + 1) << ppy_b;
                                int bx0 = std::max(sb.x0, rx0_p);
                                int by0 = std::max(sb.y0, ry0_p);
                                int bx1 = std::min(sb.x1, rx1_p);
                                int by1 = std::min(sb.y1, ry1_p);
                                if (bx1 > bx0 && by1 > by0) {
                                    pr.cbx0 = (bx0 >> cbw_e) - cbx0_g;
                                    pr.cby0 = (by0 >> cbh_e) - cby0_g;
                                    pr.cbx1 = ceil_div_pow2(bx1, cbw_e) - cbx0_g;
                                    pr.cby1 = ceil_div_pow2(by1, cbh_e) - cby0_g;
                                    pr.incl_tt.init(pr.cbx1 - pr.cbx0, pr.cby1 - pr.cby0);
                                    pr.zbp_tt.init(pr.cbx1 - pr.cbx0, pr.cby1 - pr.cby0);
                                }
                            }
                        }
                    }
                }
            }
        }

        // Parse Tier-2 packets
        const uint8_t* pkt_data = tp.data.data();
        size_t pkt_size = tp.data.size();
        size_t pkt_pos = 0;

        const bool use_ppt = !tp.ppt.empty();
        const bool use_ppm = !use_ppt && !ppm_data.empty();
        const uint8_t* hdr_data = use_ppt ? tp.ppt.data() : (use_ppm ? ppm_data.data() : pkt_data);
        size_t hdr_size = use_ppt ? tp.ppt.size() : (use_ppm ? ppm_data.size() : pkt_size);
        size_t hdr_pos = use_ppt ? 0 : (use_ppm ? ppm_pos : 0);
        size_t ppm_tile_end = hdr_size;
        if (use_ppm && hdr_pos + 4 <= hdr_size) {
            uint32_t nppm = r32(hdr_data + hdr_pos);
            hdr_pos += 4;
            ppm_tile_end = std::min(hdr_size, hdr_pos + nppm);
            hdr_size = ppm_tile_end;
        }

        auto parse_packet = [&](int layer, int r, int c, int p) {
            if (r >= static_cast<int>(tcs[c].res.size())) return;
            Resolution& rs = tcs[c].res[r];
            if (p >= rs.px_n * rs.py_n) return;

            size_t& hp = (use_ppt || use_ppm) ? hdr_pos : pkt_pos;
            if (hp >= hdr_size) return;

            // Optional SOP marker (0xFF91, 6 bytes)
            if (!use_ppt && !use_ppm && (base_cod.scod & 0x02)) {
                if (pkt_pos + 6 <= pkt_size && pkt_data[pkt_pos] == 0xFF && pkt_data[pkt_pos + 1] == 0x91) {
                    pkt_pos += 6;
                }
            }
            if (hp >= hdr_size) return;

            PktBitReader br;
            br.init(hdr_data, hdr_size, hp);
            int non_empty = br.get_bit();
            if (non_empty <= 0) {
                br.align_byte();
                hp = br.pos;
                if ((base_cod.scod & 0x04) && hp + 2 <= hdr_size && hdr_data[hp] == 0xFF && hdr_data[hp + 1] == 0x92) {
                    hp += 2;
                }
                return;
            }

            struct PendingRead {
                CodeBlock* cb;
                int passes;
                std::vector<std::pair<int, uint32_t>> seg_lens; // (passes_in_seg, bytes)
            };
            std::vector<PendingRead> reads;
            const uint8_t cstyle = ccod[c].cblk_style;
            const bool bypass = (cstyle & 0x01) != 0;
            const bool termall = (cstyle & 0x04) != 0;

            for (auto& sb : rs.bands) {
                if (p >= static_cast<int>(sb.precincts.size())) continue;
                Precinct& pr = sb.precincts[p];
                for (int cy = pr.cby0; cy < pr.cby1; ++cy) {
                    for (int cx = pr.cbx0; cx < pr.cbx1; ++cx) {
                        CodeBlock& cb = sb.cblks[static_cast<size_t>(cy) * sb.cbx_n + cx];
                        bool inc = false;
                        if (!cb.included) {
                            int v = pr.incl_tt.decode(br, cx - pr.cbx0, cy - pr.cby0, layer + 1);
                            if (v <= layer) {
                                inc = true;
                                cb.included = true;
                                cb.zero_bps = pr.zbp_tt.decode(br, cx - pr.cbx0, cy - pr.cby0, 256);
                            }
                        } else {
                            inc = (br.get_bit() == 1);
                        }
                        if (!inc) continue;

                        int np = read_num_passes(br);
                        while (br.get_bit() == 1) ++cb.lblock;

                        // Determine segment breakdown for this packet contribution
                        PendingRead prd{&cb, np, {}};
                        int rem = np;
                        int p_idx = cb.total_passes;
                        while (rem > 0) {
                            int seg_p = rem;
                            if (termall) {
                                seg_p = 1;
                            } else if (bypass) {
                                // Segment boundaries in BYPASS mode:
                                // passes 0..9 (10 passes MQ), then alternating 2 raw (SPP+MRP) and 1 MQ (CUP)
                                if (p_idx < 10) seg_p = std::min(rem, 10 - p_idx);
                                else {
                                    int phase = (p_idx - 10) % 3;
                                    if (phase == 0) seg_p = std::min(rem, 2);
                                    else seg_p = 1;
                                }
                            }
                            int bits_len = cb.lblock + floor_log2_u32(static_cast<uint32_t>(seg_p));
                            uint32_t blen = br.get_bits(std::min(bits_len, 24));
                            prd.seg_lens.push_back({seg_p, blen});
                            p_idx += seg_p;
                            rem -= seg_p;
                        }
                        reads.push_back(std::move(prd));
                    }
                }
            }

            br.align_byte();
            hp = br.pos;
            if ((base_cod.scod & 0x04) && hp + 2 <= hdr_size && hdr_data[hp] == 0xFF && hdr_data[hp + 1] == 0x92) {
                hp += 2;
            }

            // Read codeblock segment payloads from packet body
            for (auto& prd : reads) {
                CodeBlock& cb = *prd.cb;
                for (auto [sp, blen] : prd.seg_lens) {
                    bool is_raw = bypass && (cb.total_passes >= 10) && (((cb.total_passes - 10) % 3) != 2);
                    size_t avail = (pkt_pos < pkt_size) ? std::min<size_t>(blen, pkt_size - pkt_pos) : 0;
                    bool merge = (!termall && !bypass && !cb.segments.empty());
                    if (merge) {
                        auto& prev = cb.segments.back();
                        prev.data.insert(prev.data.end(), pkt_data + pkt_pos, pkt_data + pkt_pos + avail);
                        prev.passes += sp;
                    } else {
                        CblkSegment seg;
                        seg.data.assign(pkt_data + pkt_pos, pkt_data + pkt_pos + avail);
                        seg.passes = sp;
                        seg.raw = is_raw;
                        cb.segments.push_back(std::move(seg));
                    }
                    cb.total_passes += sp;
                    pkt_pos += avail;
                }
            }
        };

        // Execute progression orders (POC list or default COD progression)
        std::vector<PocEntry> pocs = !tp.pocs.empty() ? tp.pocs : main_poc;
        if (pocs.empty()) {
            pocs.push_back({0, static_cast<uint8_t>(max_res), base_cod.num_layers, 0, static_cast<uint16_t>(ncomp), base_cod.prog_order});
        }
        std::vector<uint8_t> pkt_seen;
        auto mark_seen = [&](int l, int r, int c, int p) -> bool {
            uint64_t idx64 = (((static_cast<uint64_t>(l) * max_res + r) * ncomp + c) * std::max(1, max_prec)) + p;
            if (idx64 >= 4'000'000ULL) return false;
            size_t idx = static_cast<size_t>(idx64);
            if (idx >= pkt_seen.size()) pkt_seen.resize(idx + 1, 0);
            if (pkt_seen[idx]) return false;
            pkt_seen[idx] = 1;
            return true;
        };

        for (const auto& po : pocs) {
            int l_end = std::min<int>(po.l_end, base_cod.num_layers);
            int r_s = po.r_start, r_e = std::min<int>(po.r_end, max_res);
            int c_s = po.c_start, c_e = std::min<int>(po.c_end, ncomp);
            if (po.prog == 0) { // LRCP
                for (int l = 0; l < l_end; ++l)
                    for (int r = r_s; r < r_e; ++r)
                        for (int c = c_s; c < c_e; ++c) {
                            if (r >= static_cast<int>(tcs[c].res.size())) continue;
                            int np = tcs[c].res[r].px_n * tcs[c].res[r].py_n;
                            for (int p = 0; p < np; ++p)
                                if (mark_seen(l, r, c, p)) parse_packet(l, r, c, p);
                        }
            } else if (po.prog == 1) { // RLCP
                for (int r = r_s; r < r_e; ++r)
                    for (int l = 0; l < l_end; ++l)
                        for (int c = c_s; c < c_e; ++c) {
                            if (r >= static_cast<int>(tcs[c].res.size())) continue;
                            int np = tcs[c].res[r].px_n * tcs[c].res[r].py_n;
                            for (int p = 0; p < np; ++p)
                                if (mark_seen(l, r, c, p)) parse_packet(l, r, c, p);
                        }
            } else if (po.prog == 2 || po.prog == 3) { // RPCL / PCRL
                // Position-ordered: iterate precincts in spatial order
                if (po.prog == 2) {
                    for (int r = r_s; r < r_e; ++r)
                        for (int p = 0; p < max_prec; ++p)
                            for (int c = c_s; c < c_e; ++c) {
                                if (r >= static_cast<int>(tcs[c].res.size())) continue;
                                if (p >= tcs[c].res[r].px_n * tcs[c].res[r].py_n) continue;
                                for (int l = 0; l < l_end; ++l)
                                    if (mark_seen(l, r, c, p)) parse_packet(l, r, c, p);
                            }
                } else {
                    for (int p = 0; p < max_prec; ++p)
                        for (int c = c_s; c < c_e; ++c)
                            for (int r = r_s; r < r_e; ++r) {
                                if (r >= static_cast<int>(tcs[c].res.size())) continue;
                                if (p >= tcs[c].res[r].px_n * tcs[c].res[r].py_n) continue;
                                for (int l = 0; l < l_end; ++l)
                                    if (mark_seen(l, r, c, p)) parse_packet(l, r, c, p);
                            }
                }
            } else { // CPRL (4)
                for (int c = c_s; c < c_e; ++c)
                    for (int p = 0; p < max_prec; ++p)
                        for (int r = r_s; r < r_e; ++r) {
                            if (r >= static_cast<int>(tcs[c].res.size())) continue;
                            if (p >= tcs[c].res[r].px_n * tcs[c].res[r].py_n) continue;
                            for (int l = 0; l < l_end; ++l)
                                if (mark_seen(l, r, c, p)) parse_packet(l, r, c, p);
                        }
            }
        }
        if (use_ppm) ppm_pos = ppm_tile_end;

        // Tier-1 EBCOT + Dequantization + Inverse DWT per component
        std::vector<std::vector<float>> tile_planes(static_cast<size_t>(ncomp));
        std::vector<int> tc_w(static_cast<size_t>(ncomp), 0), tc_h(static_cast<size_t>(ncomp), 0);

        for (int c = 0; c < ncomp; ++c) {
            const TileComp& tc = tcs[c];
            int cw = tc.x1 - tc.x0;
            int ch = tc.y1 - tc.y0;
            tc_w[c] = cw;
            tc_h[c] = ch;
            if (cw <= 0 || ch <= 0) continue;

            const auto& cod = ccod[c];
            bool rev = (cod.transform == 1);
            int nres = static_cast<int>(tc.res.size());

            // Collect all codeblocks in this component for parallel Tier-1 decode
            struct CbJob {
                const CodeBlock* cb;
                int subband_type;
                int num_bps;
                int32_t* dst;
                int stride;
            };
            std::vector<std::vector<int32_t>> band_bufs;
            std::vector<CbJob> jobs;

            // Allocate one buffer per subband
            int total_bands = 0;
            for (int r = 0; r < nres; ++r) total_bands += static_cast<int>(tc.res[r].bands.size());
            band_bufs.resize(static_cast<size_t>(total_bands));

            int bidx = 0;
            for (int r = 0; r < nres; ++r) {
                for (const auto& sb : tc.res[r].bands) {
                    int sw = sb.x1 - sb.x0;
                    int sh = sb.y1 - sb.y0;
                    auto& buf = band_bufs[bidx++];
                    if (sw > 0 && sh > 0) {
                        buf.assign(static_cast<size_t>(sw) * sh, 0);
                        for (const auto& cb : sb.cblks) {
                            if (cb.total_passes > 0) {
                                jobs.push_back({&cb, sb.type, sb.num_bps, buf.data(), sw});
                            }
                        }
                    }
                }
            }

            if (jobs.size() >= 16) {
                ThreadPool::global().parallel_for(jobs.size(), [&](size_t j) {
                    const auto& jb = jobs[j];
                    decode_codeblock(*jb.cb, jb.subband_type, jb.num_bps, cod.cblk_style, croi[c], jb.dst, jb.stride);
                });
            } else {
                for (const auto& jb : jobs) {
                    decode_codeblock(*jb.cb, jb.subband_type, jb.num_bps, cod.cblk_style, croi[c], jb.dst, jb.stride);
                }
            }

            // Reconstruct via Inverse 2D DWT from resolution 0 up to nres - 1
            if (rev) {
                std::vector<int32_t> cur = std::move(band_bufs[0]);
                int bi = 1;
                for (int r = 1; r < nres; ++r) {
                    const Resolution& prev_r = tc.res[r - 1];
                    const Resolution& cur_r = tc.res[r];
                    int rw = cur_r.x1 - cur_r.x0;
                    int rh = cur_r.y1 - cur_r.y0;
                    int ll_w = prev_r.x1 - prev_r.x0;
                    int ll_h = prev_r.y1 - prev_r.y0;
                    const Subband& sb_hl = cur_r.bands[0];
                    const Subband& sb_lh = cur_r.bands[1];
                    const Subband& sb_hh = cur_r.bands[2];
                    int hl_w = sb_hl.x1 - sb_hl.x0;
                    int lh_h = sb_lh.y1 - sb_lh.y0;
                    const auto& hl_buf = band_bufs[bi++];
                    const auto& lh_buf = band_bufs[bi++];
                    const auto& hh_buf = band_bufs[bi++];

                    int cas_x = cur_r.x0 & 1;
                    int cas_y = cur_r.y0 & 1;

                    // Horizontal IDWT on top (LL + HL -> ll_h rows of width rw) and bottom (LH + HH -> lh_h rows of width rw)
                    std::vector<int32_t> top_h(static_cast<size_t>(ll_h) * rw, 0);
                    std::vector<int32_t> bot_h(static_cast<size_t>(lh_h) * rw, 0);
                    for (int y = 0; y < ll_h; ++y) {
                        const int32_t* lp = (ll_w > 0) ? (cur.data() + static_cast<size_t>(y) * ll_w) : nullptr;
                        const int32_t* hp = (hl_w > 0) ? (hl_buf.data() + static_cast<size_t>(y) * hl_w) : nullptr;
                        idwt_1d_53(top_h.data() + static_cast<size_t>(y) * rw, lp, ll_w, hp, hl_w, cas_x);
                    }
                    for (int y = 0; y < lh_h; ++y) {
                        const int32_t* lp = (ll_w > 0) ? (lh_buf.data() + static_cast<size_t>(y) * ll_w) : nullptr;
                        const int32_t* hp = (hl_w > 0) ? (hh_buf.data() + static_cast<size_t>(y) * hl_w) : nullptr;
                        idwt_1d_53(bot_h.data() + static_cast<size_t>(y) * rw, lp, ll_w, hp, hl_w, cas_x);
                    }

                    // Vertical IDWT
                    std::vector<int32_t> next(static_cast<size_t>(rh) * rw, 0);
                    std::vector<int32_t> col_l(static_cast<size_t>(std::max(1, ll_h)));
                    std::vector<int32_t> col_h(static_cast<size_t>(std::max(1, lh_h)));
                    std::vector<int32_t> col_o(static_cast<size_t>(std::max(1, rh)));
                    for (int x = 0; x < rw; ++x) {
                        for (int y = 0; y < ll_h; ++y) col_l[y] = top_h[static_cast<size_t>(y) * rw + x];
                        for (int y = 0; y < lh_h; ++y) col_h[y] = bot_h[static_cast<size_t>(y) * rw + x];
                        idwt_1d_53(col_o.data(), col_l.data(), ll_h, col_h.data(), lh_h, cas_y);
                        for (int y = 0; y < rh; ++y) next[static_cast<size_t>(y) * rw + x] = col_o[y];
                    }
                    cur = std::move(next);
                }
                tile_planes[c].resize(cur.size());
                for (size_t i = 0; i < cur.size(); ++i) tile_planes[c][i] = static_cast<float>(cur[i]);
            } else {
                // Irreversible 9/7: dequantize each subband first
                auto dequant = [](const std::vector<int32_t>& src, float step) {
                    std::vector<float> dst(src.size());
                    for (size_t i = 0; i < src.size(); ++i) dst[i] = static_cast<float>(src[i]) * step;
                    return dst;
                };
                std::vector<float> cur = dequant(band_bufs[0], tc.res[0].bands[0].step_size);
                int bi = 1;
                for (int r = 1; r < nres; ++r) {
                    const Resolution& prev_r = tc.res[r - 1];
                    const Resolution& cur_r = tc.res[r];
                    int rw = cur_r.x1 - cur_r.x0;
                    int rh = cur_r.y1 - cur_r.y0;
                    int ll_w = prev_r.x1 - prev_r.x0;
                    int ll_h = prev_r.y1 - prev_r.y0;
                    const Subband& sb_hl = cur_r.bands[0];
                    const Subband& sb_lh = cur_r.bands[1];
                    const Subband& sb_hh = cur_r.bands[2];
                    int hl_w = sb_hl.x1 - sb_hl.x0;
                    int lh_h = sb_lh.y1 - sb_lh.y0;
                    auto hl_buf = dequant(band_bufs[bi++], sb_hl.step_size);
                    auto lh_buf = dequant(band_bufs[bi++], sb_lh.step_size);
                    auto hh_buf = dequant(band_bufs[bi++], sb_hh.step_size);

                    int cas_x = cur_r.x0 & 1;
                    int cas_y = cur_r.y0 & 1;

                    std::vector<float> top_h(static_cast<size_t>(ll_h) * rw, 0.0f);
                    std::vector<float> bot_h(static_cast<size_t>(lh_h) * rw, 0.0f);
                    for (int y = 0; y < ll_h; ++y) {
                        const float* lp = (ll_w > 0) ? (cur.data() + static_cast<size_t>(y) * ll_w) : nullptr;
                        const float* hp = (hl_w > 0) ? (hl_buf.data() + static_cast<size_t>(y) * hl_w) : nullptr;
                        idwt_1d_97(top_h.data() + static_cast<size_t>(y) * rw, lp, ll_w, hp, hl_w, cas_x);
                    }
                    for (int y = 0; y < lh_h; ++y) {
                        const float* lp = (ll_w > 0) ? (lh_buf.data() + static_cast<size_t>(y) * ll_w) : nullptr;
                        const float* hp = (hl_w > 0) ? (hh_buf.data() + static_cast<size_t>(y) * hl_w) : nullptr;
                        idwt_1d_97(bot_h.data() + static_cast<size_t>(y) * rw, lp, ll_w, hp, hl_w, cas_x);
                    }

                    std::vector<float> next(static_cast<size_t>(rh) * rw, 0.0f);
                    std::vector<float> col_l(static_cast<size_t>(std::max(1, ll_h)));
                    std::vector<float> col_h(static_cast<size_t>(std::max(1, lh_h)));
                    std::vector<float> col_o(static_cast<size_t>(std::max(1, rh)));
                    for (int x = 0; x < rw; ++x) {
                        for (int y = 0; y < ll_h; ++y) col_l[y] = top_h[static_cast<size_t>(y) * rw + x];
                        for (int y = 0; y < lh_h; ++y) col_h[y] = bot_h[static_cast<size_t>(y) * rw + x];
                        idwt_1d_97(col_o.data(), col_l.data(), ll_h, col_h.data(), lh_h, cas_y);
                        for (int y = 0; y < rh; ++y) next[static_cast<size_t>(y) * rw + x] = col_o[y];
                    }
                    cur = std::move(next);
                }
                tile_planes[c] = std::move(cur);
            }
        }

        // Inverse Multi-Component Transform (RCT or ICT) if enabled and first 3 components match dimensions
        if (base_cod.mct && ncomp >= 3 &&
            tc_w[0] == tc_w[1] && tc_w[0] == tc_w[2] &&
            tc_h[0] == tc_h[1] && tc_h[0] == tc_h[2]) {
            size_t cnt = tile_planes[0].size();
            bool rev = (ccod[0].transform == 1);
            if (rev) {
                for (size_t i = 0; i < cnt; ++i) {
                    int64_t y  = static_cast<int64_t>(std::llrintf(tile_planes[0][i]));
                    int64_t cb = static_cast<int64_t>(std::llrintf(tile_planes[1][i]));
                    int64_t cr = static_cast<int64_t>(std::llrintf(tile_planes[2][i]));
                    int64_t g = y - ((cb + cr) >> 2);
                    int64_t r = cr + g;
                    int64_t b = cb + g;
                    tile_planes[0][i] = static_cast<float>(r);
                    tile_planes[1][i] = static_cast<float>(g);
                    tile_planes[2][i] = static_cast<float>(b);
                }
            } else {
                for (size_t i = 0; i < cnt; ++i) {
                    float y  = tile_planes[0][i];
                    float cb = tile_planes[1][i];
                    float cr = tile_planes[2][i];
                    tile_planes[0][i] = y + 1.402f * cr;
                    tile_planes[1][i] = y - 0.344136f * cb - 0.714136f * cr;
                    tile_planes[2][i] = y + 1.772f * cb;
                }
            }
        }

        // Copy tile into full-image planes with DC level shift & upsampling (XRsiz/YRsiz)
        for (int c = 0; c < ncomp; ++c) {
            int cw = tc_w[c], ch = tc_h[c];
            if (cw <= 0 || ch <= 0) continue;
            // Unsigned components had 2^(B-1) subtracted before DWT; signed components are
            // already in [-2^(B-1), 2^(B-1)-1]. Both map into unsigned [0, 2^B-1] via +2^(B-1).
            float shift = static_cast<float>(1 << (comps[c].prec - 1));
            float maxv = static_cast<float>((1 << comps[c].prec) - 1);
            float scale = 255.0f / std::max(1.0f, maxv);
            int xr = comps[c].xrsiz, yr = comps[c].yrsiz;
            int ox = tcs[c].x0, oy = tcs[c].y0;
            const auto& src = tile_planes[c];
            auto& dst = comp_planes[c];

            for (int64_t y = ty0; y < ty1; ++y) {
                int sy = std::clamp(static_cast<int>(y / yr) - oy, 0, ch - 1);
                float* drow = dst.data() + static_cast<size_t>(y - yosiz) * img_w;
                const float* srow = src.data() + static_cast<size_t>(sy) * cw;
                for (int64_t x = tx0; x < tx1; ++x) {
                    int sx = std::clamp(static_cast<int>(x / xr) - ox, 0, cw - 1);
                    float v = (srow[sx] + shift) * scale;
                    drow[x - xosiz] = std::clamp(v, 0.0f, 255.0f);
                }
            }
        }
    }

    // Apply JP2 palette (pclr/cmap), sYCC conversion, and channel definition (cdef)
    const size_t npix = static_cast<size_t>(img_w) * img_h;
    if (jp2.has_pclr && !jp2.cmap.empty()) {
        int out_nc = static_cast<int>(jp2.cmap.size());
        if (out_nc <= 0 || out_nc > 16 || static_cast<uint64_t>(npix) * static_cast<uint64_t>(out_nc) > 128'000'000ULL) {
            return img;
        }
        std::vector<std::vector<float>> mapped(static_cast<size_t>(out_nc), std::vector<float>(npix, 0.0f));
        for (int oc = 0; oc < out_nc; ++oc) {
            const auto& me = jp2.cmap[oc];
            if (me.cmp >= ncomp) continue;
            if (me.mtyp == 0) {
                mapped[oc] = comp_planes[me.cmp];
            } else if (me.mtyp == 1 && me.pcol < jp2.pclr_npc) {
                float idx_scale = static_cast<float>((1 << comps[me.cmp].prec) - 1) / 255.0f;
                for (size_t i = 0; i < npix; ++i) {
                    int idx = std::clamp(static_cast<int>(std::lrintf(comp_planes[me.cmp][i] * idx_scale)), 0, jp2.pclr_ne - 1);
                    mapped[oc][i] = static_cast<float>(jp2.pclr_table[static_cast<size_t>(idx) * jp2.pclr_npc + me.pcol]);
                }
            }
        }
        comp_planes = std::move(mapped);
        ncomp = out_nc;
    }

    // JP2 sYCC (enum_cs == 18) -> sRGB
    if (jp2.has_enum_cs && jp2.enum_cs == 18 && ncomp >= 3) {
        for (size_t i = 0; i < npix; ++i) {
            float y = comp_planes[0][i];
            float cb = comp_planes[1][i] - 128.0f;
            float cr = comp_planes[2][i] - 128.0f;
            comp_planes[0][i] = std::clamp(y + 1.402f * cr, 0.0f, 255.0f);
            comp_planes[1][i] = std::clamp(y - 0.344136f * cb - 0.714136f * cr, 0.0f, 255.0f);
            comp_planes[2][i] = std::clamp(y + 1.772f * cb, 0.0f, 255.0f);
        }
    }

    // Channel reordering / alpha handling from cdef (if present)
    int out_comps = ncomp;
    int chan_order[4] = {0, 1, 2, 3};
    int alpha_chan = -1;
    bool alpha_premul = false;
    if (!jp2.cdef.empty()) {
        int color_cnt = 0;
        for (const auto& cd : jp2.cdef) {
            if (cd.cn >= ncomp) continue;
            if (cd.typ == 0 && cd.asoc >= 1 && cd.asoc <= 4) {
                chan_order[cd.asoc - 1] = cd.cn;
                color_cnt = std::max<int>(color_cnt, cd.asoc);
            } else if (cd.typ == 1 || cd.typ == 2) {
                alpha_chan = cd.cn;
                alpha_premul = (cd.typ == 2);
            }
        }
        if (color_cnt == 1 || color_cnt == 3 || color_cnt == 4) out_comps = color_cnt;
    }
    if (out_comps != 1 && out_comps != 3 && out_comps != 4) {
        out_comps = (ncomp >= 4) ? 4 : ((ncomp >= 3) ? 3 : 1);
    }

    img.width = img_w;
    img.height = img_h;
    img.components = out_comps;
    img.bpc = 8;
    img.is_cmyk = (out_comps == 4 && (!jp2.has_enum_cs || jp2.enum_cs == 12));
    img.data.resize(npix * static_cast<size_t>(out_comps));

    for (size_t i = 0; i < npix; ++i) {
        uint8_t* dst = img.data.data() + i * static_cast<size_t>(out_comps);
        float a = (alpha_chan >= 0 && alpha_chan < ncomp) ? (comp_planes[alpha_chan][i] / 255.0f) : 1.0f;
        for (int c = 0; c < out_comps; ++c) {
            int sc = (chan_order[c] < ncomp) ? chan_order[c] : c;
            float v = comp_planes[sc][i];
            if (alpha_chan >= 0 && a < 1.0f) {
                // Blend JP2 embedded opacity against white if caller doesn't consume separate alpha
                v = alpha_premul ? (v + 255.0f * (1.0f - a)) : (v * a + 255.0f * (1.0f - a));
            }
            dst[c] = static_cast<uint8_t>(std::clamp(static_cast<int>(std::lrintf(v)), 0, 255));
        }
    }
    img.ok = true;
    return img;
}

} // namespace orwink::codecs
