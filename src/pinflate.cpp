#include "pinflate.hpp"
#include "base.hpp"
#include "filters.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>

namespace orwink::filters {

namespace {

static constexpr uint16_t P_LEN_BASE[29] = {
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
    35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
};
static constexpr uint8_t P_LEN_EXTRA[29] = {
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
    3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
};
static constexpr uint16_t P_DIST_BASE[30] = {
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
    257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577
};
static constexpr uint8_t P_DIST_EXTRA[30] = {
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
    7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
};
static constexpr uint8_t P_CLEN_ORDER[19] = {
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
};

static constexpr int P_FAST_BITS = 11;
static constexpr uint32_t P_FAST_MASK = (1u << P_FAST_BITS) - 1u;

struct FastHuff {
    uint16_t fast[1 << P_FAST_BITS]{}; // (len << 11) | sym
    int count[16]{};
    int first_code[16]{};
    int first_sym[16]{};
    uint16_t syms[320]{};
    int max_bits = 0;

    bool build(const uint8_t* lengths, int num_syms, bool allow_single = false) noexcept {
        std::memset(count, 0, sizeof(count));
        max_bits = 0;
        int nonzero = 0;
        uint32_t kraft = 0;
        for (int i = 0; i < num_syms; ++i) {
            uint8_t l = lengths[i];
            if (l > 15) return false;
            if (l > 0) {
                ++count[l];
                ++nonzero;
                if (l > max_bits) max_bits = l;
                kraft += (32768u >> l);
            }
        }
        std::memset(fast, 0, sizeof(fast));
        if (nonzero == 0) return allow_single;
        if (kraft > 32768u) return false;
        if (kraft != 32768u && !(allow_single && nonzero == 1 && kraft == 16384u)) {
            return false;
        }

        int code = 0;
        int offs[16]{};
        int sym_idx = 0;
        for (int b = 1; b <= 15; ++b) {
            first_code[b] = code;
            first_sym[b] = sym_idx;
            offs[b] = sym_idx;
            sym_idx += count[b];
            code = (code + count[b]) << 1;
        }
        for (int s = 0; s < num_syms; ++s) {
            uint8_t l = lengths[s];
            if (l > 0) syms[offs[l]++] = static_cast<uint16_t>(s);
        }

        for (int b = 1; b <= P_FAST_BITS && b <= max_bits; ++b) {
            int c = first_code[b];
            int si = first_sym[b];
            int n = count[b];
            for (int k = 0; k < n; ++k, ++c, ++si) {
                // Bit-reverse c of length b
                uint32_t rev = 0;
                uint32_t t = static_cast<uint32_t>(c);
                for (int j = 0; j < b; ++j) { rev = (rev << 1) | (t & 1u); t >>= 1; }
                uint16_t val = static_cast<uint16_t>((b << 11) | syms[si]);
                uint32_t step = 1u << b;
                for (uint32_t idx = rev; idx < (1u << P_FAST_BITS); idx += step) {
                    fast[idx] = val;
                }
            }
        }
        return true;
    }
};

// Bit-exact random-access bit reader over compressed DEFLATE byte stream
struct BitCursor {
    const uint8_t* data = nullptr;
    size_t size = 0; // bytes
    size_t byte_pos = 0;
    uint64_t bitbuf = 0;
    int nbits = 0;

    void seek_bit(const uint8_t* d, size_t sz, size_t abs_bit) noexcept {
        data = d;
        size = sz;
        byte_pos = abs_bit >> 3;
        bitbuf = 0;
        nbits = 0;
        refill();
        int skip = static_cast<int>(abs_bit & 7);
        bitbuf >>= skip;
        nbits = std::max(0, nbits - skip);
    }

    size_t tell_bit() const noexcept {
        return byte_pos * 8ULL - static_cast<size_t>(nbits);
    }

    inline void refill() noexcept {
        if (byte_pos + 8 <= size) [[likely]] {
            uint64_t w;
            std::memcpy(&w, data + byte_pos, 8);
            bitbuf |= (w << nbits);
            int bytes_adv = (63 - nbits) >> 3;
            byte_pos += static_cast<size_t>(bytes_adv);
            nbits += bytes_adv * 8;
        } else {
            while (nbits <= 56 && byte_pos < size) {
                bitbuf |= static_cast<uint64_t>(data[byte_pos++]) << nbits;
                nbits += 8;
            }
        }
    }

    inline uint32_t peek_bits(int n) noexcept {
        if (nbits < n) refill();
        return static_cast<uint32_t>(bitbuf & ((1ULL << n) - 1ULL));
    }
    inline void drop_bits(int n) noexcept {
        bitbuf >>= n;
        nbits -= n;
    }
    inline uint32_t read_bits(int n) noexcept {
        if (nbits < n) refill();
        if (nbits < n) {
            uint32_t v = static_cast<uint32_t>(bitbuf);
            bitbuf = 0;
            nbits = 0;
            return v;
        }
        uint32_t v = static_cast<uint32_t>(bitbuf & ((1ULL << n) - 1ULL));
        bitbuf >>= n;
        nbits -= n;
        return v;
    }
    inline void align_byte() noexcept {
        int rem = nbits & 7;
        bitbuf >>= rem;
        nbits -= rem;
    }
    inline int decode_slow(const FastHuff& h) noexcept {
        if (nbits < 15) refill();
        int code = 0;
        for (int b = 1; b <= h.max_bits; ++b) {
            if (nbits < 1) return -1;
            code = (code << 1) | static_cast<int>(bitbuf & 1ULL);
            bitbuf >>= 1;
            --nbits;
            int idx = code - h.first_code[b];
            if (idx >= 0 && idx < h.count[b]) return h.syms[h.first_sym[b] + idx];
        }
        return -1;
    }
    inline int decode_sym(const FastHuff& h) noexcept {
        if (nbits < P_FAST_BITS) refill();
        uint16_t e = h.fast[bitbuf & P_FAST_MASK];
        if (e != 0) [[likely]] {
            int len = e >> 11;
            if (len <= nbits) [[likely]] {
                bitbuf >>= len;
                nbits -= len;
                return e & 0x7FF;
            }
        }
        return decode_slow(h);
    }
};

void build_fixed_tables(FastHuff& ll, FastHuff& dist) noexcept {
    uint8_t ll_l[288], d_l[32];
    for (int i = 0; i <= 143; ++i) ll_l[i] = 8;
    for (int i = 144; i <= 255; ++i) ll_l[i] = 9;
    for (int i = 256; i <= 279; ++i) ll_l[i] = 7;
    for (int i = 280; i <= 287; ++i) ll_l[i] = 8;
    for (int i = 0; i < 32; ++i) d_l[i] = 5;
    ll.build(ll_l, 288);
    dist.build(d_l, 32);
}

bool parse_dynamic_header(BitCursor& br, FastHuff& ll, FastHuff& dist) noexcept {
    if (br.nbits < 14) br.refill();
    if (br.nbits < 14) return false;
    int hlit = static_cast<int>(br.read_bits(5)) + 257;
    int hdist = static_cast<int>(br.read_bits(5)) + 1;
    int hclen = static_cast<int>(br.read_bits(4)) + 4;
    if (hlit > 286 || hdist > 30) return false;

    uint8_t cl_lens[19]{};
    uint32_t cl_kraft = 0;
    int cl_nz = 0;
    for (int i = 0; i < hclen; ++i) {
        if (br.nbits < 3) br.refill();
        if (br.nbits < 3) return false;
        uint8_t l = static_cast<uint8_t>(br.read_bits(3));
        cl_lens[P_CLEN_ORDER[i]] = l;
        if (l > 0) { cl_kraft += (128u >> l); ++cl_nz; }
    }
    if (cl_kraft != 128u && !(cl_nz == 1 && cl_kraft == 64u)) return false;

    // Tiny 7-bit CL lookup table on stack (128 entries)
    uint16_t cl_fast[128]{};
    int cl_cnt[8]{};
    for (int i = 0; i < 19; ++i) if (cl_lens[i] > 0) ++cl_cnt[cl_lens[i]];
    int cl_fc[8]{};
    int code = 0;
    for (int b = 1; b <= 7; ++b) { cl_fc[b] = code; code = (code + cl_cnt[b]) << 1; }
    int cl_next[8]{};
    for (int b = 1; b <= 7; ++b) cl_next[b] = cl_fc[b];
    for (int s = 0; s < 19; ++s) {
        int b = cl_lens[s];
        if (b == 0) continue;
        int c = cl_next[b]++;
        uint32_t rev = 0, t = static_cast<uint32_t>(c);
        for (int j = 0; j < b; ++j) { rev = (rev << 1) | (t & 1u); t >>= 1; }
        uint16_t val = static_cast<uint16_t>((b << 8) | s);
        for (uint32_t idx = rev; idx < 128u; idx += (1u << b)) cl_fast[idx] = val;
    }

    uint8_t lens[320]{};
    int total = hlit + hdist;
    int i = 0;
    while (i < total) {
        if (br.nbits < 14) br.refill();
        if (br.nbits < 1) return false;
        uint16_t e = cl_fast[br.bitbuf & 127u];
        int bl = e >> 8;
        if (bl == 0 || bl > br.nbits) return false;
        br.drop_bits(bl);
        int sym = e & 0xFF;
        if (sym < 16) {
            lens[i++] = static_cast<uint8_t>(sym);
        } else if (sym == 16) {
            if (i == 0 || br.nbits < 2) return false;
            int rep = static_cast<int>(br.read_bits(2)) + 3;
            if (i + rep > total) return false;
            uint8_t prev = lens[i - 1];
            for (int r = 0; r < rep; ++r) lens[i++] = prev;
        } else if (sym == 17) {
            if (br.nbits < 3) return false;
            int rep = static_cast<int>(br.read_bits(3)) + 3;
            if (i + rep > total) return false;
            for (int r = 0; r < rep; ++r) lens[i++] = 0;
        } else {
            if (br.nbits < 7) return false;
            int rep = static_cast<int>(br.read_bits(7)) + 11;
            if (i + rep > total) return false;
            for (int r = 0; r < rep; ++r) lens[i++] = 0;
        }
    }
    if (lens[256] == 0) return false; // EOB must be coded!
    if (!ll.build(lens, hlit, true)) return false;
    if (!dist.build(lens + hlit, hdist, true)) return false;
    return true;
}

// Fast speculative probe: scan forward from start_bit up to end_bit for a verified Dynamic DEFLATE block header!
size_t find_dynamic_block(const uint8_t* data, size_t size, size_t start_bit, size_t end_bit) noexcept {
    const size_t lim_bit = std::min<size_t>(end_bit, size > 6 ? (size - 6) * size_t(8) : size_t(0));
    FastHuff ll, dist;
    BitCursor br;

    for (size_t bit = start_bit; bit < lim_bit; ++bit) {
        size_t byte_i = bit >> 3;
        int sh = static_cast<int>(bit & 7);
        uint32_t hdr = 0;
        std::memcpy(&hdr, data + byte_i, 4);
        hdr >>= sh;
        // Fast prefilter: BFINAL==0, BTYPE==2 -> low 3 bits == 0b100 (4)
        if ((hdr & 7u) != 4u) continue;
        uint32_t hlit_r = (hdr >> 3) & 31u;
        uint32_t hdist_r = (hdr >> 8) & 31u;
        if (hlit_r > 29u || hdist_r > 29u) continue;

        br.seek_bit(data, size, bit + 3);
        if (!parse_dynamic_header(br, ll, dist)) continue;

        // Trial-decode up to 384 symbols to eliminate false positives (< 10^-9 false rate!)
        bool trial_ok = true;
        int syms_ok = 0;
        int blocks_ok = 0;
        for (int step = 0; step < 384; ++step) {
            int s = br.decode_sym(ll);
            if (s < 0 || s > 285) { trial_ok = false; break; }
            if (s == 256) {
                ++blocks_ok;
                // Verify next block header is plausible
                if (br.nbits < 3) br.refill();
                if (br.nbits < 3) break;
                uint32_t nb = br.read_bits(3);
                uint32_t bt = nb >> 1;
                if (bt == 3) { trial_ok = false; break; }
                if (bt == 0) {
                    br.align_byte();
                    if (br.nbits < 32) br.refill();
                    if (br.nbits < 32) { trial_ok = false; break; }
                    uint16_t l = static_cast<uint16_t>(br.read_bits(16));
                    uint16_t nl = static_cast<uint16_t>(br.read_bits(16));
                    if (static_cast<uint16_t>(l ^ 0xFFFFu) != nl) { trial_ok = false; break; }
                    break; // Stored block checksum verified!
                } else if (bt == 2) {
                    if (!parse_dynamic_header(br, ll, dist)) { trial_ok = false; break; }
                } else {
                    build_fixed_tables(ll, dist);
                }
                if (blocks_ok >= 2) break;
                continue;
            }
            if (s > 256) {
                int lex = P_LEN_EXTRA[s - 257];
                if (lex) {
                    if (br.nbits < lex) br.refill();
                    if (br.nbits < lex) { trial_ok = false; break; }
                    br.drop_bits(lex);
                }
                int ds = br.decode_sym(dist);
                if (ds < 0 || ds >= 30) { trial_ok = false; break; }
                int dex = P_DIST_EXTRA[ds];
                if (dex) {
                    if (br.nbits < dex) br.refill();
                    if (br.nbits < dex) { trial_ok = false; break; }
                    br.drop_bits(dex);
                }
            }
            ++syms_ok;
        }
        if (trial_ok && (syms_ok >= 128 || blocks_ok >= 1)) {
            return bit;
        }
    }
    return SIZE_MAX;
}

struct ChunkResult {
    size_t start_bit = 0;
    size_t end_bit = 0;
    bool reached_bfinal = false;
    bool ok = false;
    // Symbolic prefix (0..255 = literal byte; 0x8000 + (back - 1) = unresolved byte at prev_window[32768 - back])
    std::vector<uint16_t> sym_prefix;
    // Resolved body using NoInitAlloc ByteVec (eliminates multi-GB redundant zero-fill on reused windows!)
    ByteVec body;
};

// Decode from start_bit until block boundary >= stop_bit (or BFINAL).
// If `known_win != nullptr`, decodes directly into `res.body` with zero symbolic overhead!
// If `known_win == nullptr`, decodes symbolically into `res.sym_prefix` until 32768 consecutive resolved bytes,
// then switches to direct `res.body`!
void decode_chunk(const uint8_t* data, size_t size, size_t start_bit, size_t stop_bit,
                  const uint8_t* known_win, size_t max_bytes, ChunkResult& res) {
    res.start_bit = start_bit;
    res.end_bit = start_bit;
    res.reached_bfinal = false;
    res.ok = false;
    res.sym_prefix.clear();
    res.body.clear();

    const size_t est_out = std::min<size_t>(
        max_bytes,
        std::max<size_t>(262144, ((stop_bit > start_bit ? (stop_bit - start_bit) : 0) >> 3) * 3));
    try {
        if (res.body.capacity() < est_out) res.body.reserve(est_out);
    } catch (...) {
        return;
    }

    BitCursor br;
    br.seek_bit(data, size, start_bit);

    bool symbolic = (known_win == nullptr);
    size_t clean_run = 0; // consecutive resolved bytes in sym_prefix
    size_t total_out = 0;
    constexpr size_t MAX_SYM_PREFIX = 64ULL * 1024 * 1024; // Cap worst-case symbolic RSS per slice

    // Raw-pointer fast append into res.body (NoInitAlloc: resize(body_cap) does ZERO memset!)
    size_t body_len = 0;
    size_t body_cap = res.body.capacity();
    res.body.resize(body_cap);
    uint8_t* body_ptr = res.body.data();
    auto ensure_body = [&](size_t extra) -> bool {
        if (body_len + extra <= body_cap) [[likely]] return true;
        if (body_len + extra > max_bytes) return false;
        size_t ncap = std::max<size_t>(body_cap * 2, body_len + extra + 262144);
        if (ncap > max_bytes + 512) ncap = std::max<size_t>(body_len + extra, max_bytes);
        try {
            res.body.resize(ncap);
        } catch (...) {
            return false;
        }
        body_ptr = res.body.data();
        body_cap = ncap;
        return true;
    };
    auto finish_ok = [&](bool bfinal) {
        res.body.resize(body_len);
        res.end_bit = br.tell_bit();
        res.reached_bfinal = bfinal;
        res.ok = true;
    };

    // Fast path helper: switch from symbolic -> direct uint8_t body once 32 KB clean window exists!
    auto maybe_exit_symbolic = [&]() {
        if (symbolic && clean_run >= 32768) {
            symbolic = false;
        }
    };

    FastHuff ll, dist;
    while (true) {
        size_t cur_bit = br.tell_bit();
        if (cur_bit >= stop_bit && cur_bit > start_bit) {
            finish_ok(false);
            return;
        }
        if (br.nbits < 3) br.refill();
        if (br.nbits < 3) return;
        uint32_t hdr = br.read_bits(3);
        bool bfinal = (hdr & 1u) != 0;
        uint32_t btype = hdr >> 1;

        if (btype == 3) return;
        if (btype == 0) {
            br.align_byte();
            if (br.nbits < 32) br.refill();
            if (br.nbits < 32) return;
            uint16_t len = static_cast<uint16_t>(br.read_bits(16));
            uint16_t nlen = static_cast<uint16_t>(br.read_bits(16));
            if (static_cast<uint16_t>(len ^ 0xFFFFu) != nlen) return;
            size_t bpos = br.tell_bit() >> 3;
            if (bpos + len > size || total_out + len > max_bytes) return;
            if (symbolic) {
                size_t old = res.sym_prefix.size();
                res.sym_prefix.resize(old + len);
                for (uint16_t k = 0; k < len; ++k) res.sym_prefix[old + k] = data[bpos + k];
                clean_run += len;
                maybe_exit_symbolic();
            } else {
                if (!ensure_body(len)) return;
                std::memcpy(body_ptr + body_len, data + bpos, len);
                body_len += len;
            }
            total_out += len;
            br.seek_bit(data, size, (bpos + len) * 8ULL);
            if (bfinal) {
                finish_ok(true);
                return;
            }
            continue;
        }

        if (btype == 1) {
            build_fixed_tables(ll, dist);
        } else {
            if (!parse_dynamic_header(br, ll, dist)) return;
        }

        // Inner Huffman decode loop (fast raw-pointer output + multi-literal burst)
        const uint16_t* ll_fast = ll.fast;
        const uint16_t* d_fast = dist.fast;

        while (true) {
            if (total_out >= max_bytes) return;
            if (!symbolic && body_len + 280 > body_cap) [[unlikely]] {
                if (!ensure_body(280)) return;
            }
            if (br.nbits < 28) br.refill();
            uint16_t e = ll_fast[br.bitbuf & P_FAST_MASK];
            int sym;
            if (e != 0) [[likely]] {
                int l = e >> 11;
                if (l <= br.nbits) [[likely]] {
                    br.bitbuf >>= l;
                    br.nbits -= l;
                    sym = e & 0x7FF;
                } else {
                    sym = br.decode_slow(ll);
                }
            } else {
                sym = br.decode_slow(ll);
            }
            if (sym < 0 || sym > 285) return;

            if (sym < 256) {
                if (!symbolic) [[likely]] {
                    body_ptr[body_len++] = static_cast<uint8_t>(sym);
                    ++total_out;
                    // Fast literal burst with guaranteed headroom!
                    while (br.nbits >= 11 && body_len + 16 < body_cap && total_out + 1 < max_bytes) {
                        uint16_t e2 = ll_fast[br.bitbuf & P_FAST_MASK];
                        if (e2 == 0) break;
                        int s2 = e2 & 0x7FF;
                        if (s2 >= 256) break;
                        int l2 = e2 >> 11;
                        br.bitbuf >>= l2;
                        br.nbits -= l2;
                        body_ptr[body_len++] = static_cast<uint8_t>(s2);
                        ++total_out;
                    }
                } else {
                    res.sym_prefix.push_back(static_cast<uint16_t>(sym));
                    ++clean_run;
                    ++total_out;
                    maybe_exit_symbolic();
                }
                continue;
            }
            if (sym == 256) {
                if (bfinal) {
                    finish_ok(true);
                    return;
                }
                break;
            }

            int lidx = sym - 257;
            uint32_t mlen = P_LEN_BASE[lidx];
            int lex = P_LEN_EXTRA[lidx];
            if (lex) {
                if (br.nbits < lex) br.refill();
                if (br.nbits < lex) return;
                mlen += static_cast<uint32_t>(br.bitbuf & ((1ULL << lex) - 1ULL));
                br.bitbuf >>= lex;
                br.nbits -= lex;
            }

            if (br.nbits < 28) br.refill();
            uint16_t de = d_fast[br.bitbuf & P_FAST_MASK];
            int dsym;
            if (de != 0) [[likely]] {
                int dl = de >> 11;
                if (dl <= br.nbits) [[likely]] {
                    br.bitbuf >>= dl;
                    br.nbits -= dl;
                    dsym = de & 0x7FF;
                } else {
                    dsym = br.decode_slow(dist);
                }
            } else {
                dsym = br.decode_slow(dist);
            }
            if (dsym < 0 || dsym >= 30) return;
            uint32_t d = P_DIST_BASE[dsym];
            int dex = P_DIST_EXTRA[dsym];
            if (dex) {
                if (br.nbits < dex) br.refill();
                if (br.nbits < dex) return;
                d += static_cast<uint32_t>(br.bitbuf & ((1ULL << dex) - 1ULL));
                br.bitbuf >>= dex;
                br.nbits -= dex;
            }
            if (d == 0 || d > 32768 || total_out + mlen > max_bytes) return;

            if (!symbolic) [[likely]] {
                if (body_len + mlen > body_cap) [[unlikely]] {
                    if (!ensure_body(mlen)) return;
                }
                uint8_t* dst = body_ptr + body_len;
                if (d <= body_len) [[likely]] {
                    const uint8_t* src = dst - d;
                    if (d >= 8) {
                        size_t k = 0;
                        for (; k + 8 <= mlen; k += 8) std::memcpy(dst + k, src + k, 8);
                        for (; k < mlen; ++k) dst[k] = src[k];
                    } else if (d == 1) {
                        std::memset(dst, src[0], mlen);
                    } else if (d == 3) {
                        uint8_t b0 = src[0], b1 = src[1], b2 = src[2];
                        uint8_t pat[12] = {b0, b1, b2, b0, b1, b2, b0, b1, b2, b0, b1, b2};
                        size_t k = 0;
                        for (; k + 12 <= mlen; k += 12) std::memcpy(dst + k, pat, 12);
                        for (; k < mlen; ++k) dst[k] = pat[k % 3];
                    } else {
                        for (uint32_t k = 0; k < mlen; ++k) dst[k] = src[k];
                    }
                } else {
                    // References earlier bytes in sym_prefix (guaranteed resolved since clean_run >= 32768!) or known_win!
                    for (uint32_t k = 0; k < mlen; ++k) {
                        size_t pos_b = body_len + k;
                        if (d <= pos_b) {
                            dst[k] = body_ptr[pos_b - d];
                        } else {
                            size_t back = d - pos_b;
                            if (!res.sym_prefix.empty() && back <= res.sym_prefix.size()) {
                                dst[k] = static_cast<uint8_t>(res.sym_prefix[res.sym_prefix.size() - back]);
                            } else if (known_win && back <= 32768) {
                                dst[k] = known_win[32768 - back];
                            } else {
                                dst[k] = 0;
                            }
                        }
                    }
                }
                body_len += mlen;
            } else {
                size_t cur_sz = res.sym_prefix.size();
                if (cur_sz + mlen > MAX_SYM_PREFIX) return;
                res.sym_prefix.resize(cur_sz + mlen);
                uint16_t* dst = res.sym_prefix.data() + cur_sz;
                for (uint32_t k = 0; k < mlen; ++k) {
                    size_t pos_s = cur_sz + k;
                    uint16_t val;
                    if (d <= pos_s) {
                        val = res.sym_prefix[pos_s - d];
                    } else {
                        // Unresolved back-reference to previous chunk's window: back in [1..32768] -> 0x8000..0xFFFF!
                        size_t back = d - pos_s;
                        val = static_cast<uint16_t>(0x8000u + (back - 1u));
                    }
                    dst[k] = val;
                    if (val < 256u) ++clean_run;
                    else clean_run = 0;
                }
                maybe_exit_symbolic();
            }
            total_out += mlen;
        }
    }
}

inline void update_window(uint8_t win[32768], std::span<const uint8_t> bytes) noexcept {
    if (bytes.empty()) return;
    if (bytes.size() >= 32768) {
        std::memcpy(win, bytes.data() + (bytes.size() - 32768), 32768);
    } else {
        size_t keep = 32768 - bytes.size();
        std::memmove(win, win + bytes.size(), keep);
        std::memcpy(win + keep, bytes.data(), bytes.size());
    }
}

} // namespace

bool inflate_parallel_streaming(
    std::span<const uint8_t> in,
    const std::function<bool(std::span<const uint8_t> chunk, size_t comp_consumed)>& on_chunk,
    size_t window_comp_bytes,
    size_t max_total_out) {
    if (in.size() < 6) return false;

    // Parse 2-byte zlib header (or fall back to raw deflate)
    size_t start_byte = 0;
    if ((in[0] & 0x0F) == 8 && (in[0] >> 4) <= 7 && ((static_cast<uint16_t>(in[0]) << 8) | in[1]) % 31 == 0) {
        start_byte = 2;
        if (in[1] & 0x20) start_byte += 4; // FDICT
    }
    if (start_byte >= in.size()) return false;

    const size_t nthreads = std::clamp<size_t>(ThreadPool::global().num_threads(), 1, 16);
    if (nthreads <= 1 || in.size() < 1024 * 1024) {
        // Small stream or single-core: use serial InflateStream directly
        InflateStream inf;
        inf.reset(in);
        std::vector<uint8_t> buf(262144);
        while (!inf.eof() && !inf.error()) {
            size_t got = inf.read(buf.data(), buf.size());
            if (got > 0) {
                if (!on_chunk(std::span<const uint8_t>(buf.data(), got), inf.bytes_consumed())) return true;
            } else {
                break;
            }
        }
        return !inf.error();
    }

    uint8_t sliding_win[32768]{};
    size_t cur_bit = start_byte * 8ULL;
    const size_t total_bits = in.size() * 8ULL;
    std::vector<uint8_t> resolved_tmp;
    // Hoisted across windows to eliminate repeated mmap/munmap + zero-page faults on multi-GB streams (gigapixel!)
    std::vector<ChunkResult> results(nthreads);
    std::vector<size_t> found_bits(nthreads, SIZE_MAX);
    std::vector<size_t> splits;
    splits.reserve(nthreads + 1);

    while (cur_bit < total_bits) {
        size_t win_end_bit = std::min<size_t>(total_bits, cur_bit + window_comp_bytes * size_t(8));
        size_t win_bits = win_end_bit - cur_bit;

        // If remaining tail is small (< 512 KB compressed), decode serially in one shot
        if (win_bits < 512ULL * 1024 * 8) {
            decode_chunk(in.data(), in.size(), cur_bit, total_bits, sliding_win, 512ULL * 1024 * 1024, results[0]);
            if (!results[0].ok) return false;
            if (!results[0].body.empty()) {
                update_window(sliding_win, results[0].body);
                if (!on_chunk(results[0].body, results[0].end_bit >> 3)) return true;
            }
            if (results[0].reached_bfinal || results[0].end_bit <= cur_bit) return true;
            cur_bit = results[0].end_bit;
            continue;
        }

        // Step 1: Parallel speculative block-boundary discovery across `nthreads` slices!
        size_t nslices = std::min<size_t>(nthreads, std::max<size_t>(1, win_bits / (256ULL * 1024 * 8)));
        std::fill(found_bits.begin(), found_bits.begin() + static_cast<std::ptrdiff_t>(nslices), SIZE_MAX);
        found_bits[0] = cur_bit;

        if (nslices > 1) {
            ThreadPool::global().parallel_for(nslices - 1, [&](size_t idx) {
                size_t k = idx + 1;
                size_t probe_start = cur_bit + (win_bits * k) / nslices;
                size_t probe_end = std::min<size_t>(win_end_bit, probe_start + size_t(256) * 1024 * 8);
                found_bits[k] = find_dynamic_block(in.data(), in.size(), probe_start, probe_end);
            });
        }

        // Compact sorted strictly-increasing split points
        splits.clear();
        splits.push_back(cur_bit);
        for (size_t k = 1; k < nslices; ++k) {
            if (found_bits[k] != SIZE_MAX && found_bits[k] > splits.back() + 8192 && found_bits[k] < win_end_bit) {
                splits.push_back(found_bits[k]);
            }
        }
        splits.push_back(win_end_bit);
        const size_t nchunks = splits.size() - 1;

        // Step 2: Parallel speculative DEFLATE decode! (reuses results[s] capacity across windows!)
        const size_t max_chunk_out = std::min<size_t>(256ULL * 1024 * 1024, max_total_out);
        ThreadPool::global().parallel_for(nchunks, [&](size_t s) {
            const uint8_t* kw = (s == 0) ? sliding_win : nullptr;
            decode_chunk(in.data(), in.size(), splits[s], splits[s + 1], kw, max_chunk_out, results[s]);
        });

        // Step 3: Exact bit-verified stitching & window resolution!
        bool done = false;
        for (size_t s = 0; s < nchunks; ++s) {
            if (cur_bit == splits[s] && results[s].ok) {
                // Speculative HIT!
                if (!results[s].sym_prefix.empty()) {
                    const auto& sp = results[s].sym_prefix;
                    resolved_tmp.resize(sp.size());
                    for (size_t i = 0; i < sp.size(); ++i) {
                        uint16_t v = sp[i];
                        resolved_tmp[i] = (v < 256u) ? static_cast<uint8_t>(v)
                                                     : sliding_win[32767 - (v - 0x8000u)];
                    }
                    update_window(sliding_win, resolved_tmp);
                    if (!on_chunk(resolved_tmp, results[s].end_bit >> 3)) return true;
                }
                if (!results[s].body.empty()) {
                    update_window(sliding_win, results[s].body);
                    if (!on_chunk(results[s].body, results[s].end_bit >> 3)) return true;
                }
                cur_bit = results[s].end_bit;
                if (results[s].reached_bfinal) { done = true; break; }
            } else {
                // Speculative miss or overshoot: decode serially from cur_bit up to next split boundary!
                if (cur_bit >= splits[s + 1]) continue;
                ChunkResult fix;
                decode_chunk(in.data(), in.size(), cur_bit, splits[s + 1], sliding_win, max_chunk_out, fix);
                if (!fix.ok) return false;
                if (!fix.body.empty()) {
                    update_window(sliding_win, fix.body);
                    if (!on_chunk(fix.body, fix.end_bit >> 3)) return true;
                }
                cur_bit = fix.end_bit;
                if (fix.reached_bfinal) { done = true; break; }
            }
        }
        if (done) return true;
    }
    return true;
}

bool decode_flate_parallel(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out) {
    out.clear();
    if (in.size() < 2 * 1024 * 1024 || ThreadPool::global().num_threads() <= 1) {
        return decode_flate(in, out, max_out);
    }
    out.reserve(std::min(max_out, in.size() * 2));
    bool overflow = false;
    bool ok = inflate_parallel_streaming(in, [&](std::span<const uint8_t> chunk, size_t) -> bool {
        if (out.size() + chunk.size() > max_out) { overflow = true; return false; }
        out.insert(out.end(), chunk.begin(), chunk.end());
        return true;
    }, 16ULL * 1024 * 1024, max_out);
    if (overflow) return false;
    if (!ok) {
        // Safe serial fallback on unusual/truncated streams
        return decode_flate(in, out, max_out);
    }
    return true;
}

} // namespace orwink::filters
