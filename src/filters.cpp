#include "filters.hpp"
#include <algorithm>
#include <cstring>
#if defined(__SSE4_1__) || defined(__AVX2__)
#include <immintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace orwink::filters {

namespace {

inline int hex_val(uint8_t c) noexcept {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

inline uint8_t paeth_pred(int a, int b, int c) noexcept {
    int p = a + b - c;
    int pa = std::abs(p - a);
    int pb = std::abs(p - b);
    int pc = std::abs(p - c);
    if (pa <= pb && pa <= pc) return static_cast<uint8_t>(a);
    if (pb <= pc) return static_cast<uint8_t>(b);
    return static_cast<uint8_t>(c);
}

inline uint16_t bit_reverse(uint16_t code, int bits) noexcept {
    uint16_t r = 0;
    for (int i = 0; i < bits; ++i) {
        r = static_cast<uint16_t>((r << 1) | (code & 1));
        code >>= 1;
    }
    return r;
}

static constexpr uint16_t LEN_BASE[29] = {
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
    35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
};
static constexpr uint8_t LEN_EXTRA[29] = {
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
    3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
};
static constexpr uint16_t DIST_BASE[30] = {
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
    257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577
};
static constexpr uint8_t DIST_EXTRA[30] = {
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
    7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
};
static constexpr uint8_t CLEN_ORDER[19] = {
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
};

} // namespace

bool decode_ascii_hex(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out) {
    out.clear();
    out.reserve(std::min(max_out, in.size() / 2 + 1));
    int hi = -1;
    for (uint8_t c : in) {
        if (c == '>') break;
        int v = hex_val(c);
        if (v < 0) continue;
        if (hi < 0) {
            hi = v;
        } else {
            if (out.size() >= max_out) return false;
            out.push_back(static_cast<uint8_t>((hi << 4) | v));
            hi = -1;
        }
    }
    if (hi >= 0) {
        if (out.size() >= max_out) return false;
        out.push_back(static_cast<uint8_t>(hi << 4));
    }
    return true;
}

bool decode_ascii85(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out) {
    out.clear();
    out.reserve(std::min(max_out, in.size()));
    uint64_t tuple = 0;
    int count = 0;
    static constexpr uint64_t pow85[5] = {52200625ULL, 614125ULL, 7225ULL, 85ULL, 1ULL};

    for (size_t i = 0; i < in.size(); ++i) {
        uint8_t c = in[i];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\f' || c == '\0') continue;
        if (c == '~') break;
        if (c == 'z') {
            if (count != 0) return false;
            if (out.size() + 4 > max_out) return false;
            out.push_back(0); out.push_back(0); out.push_back(0); out.push_back(0);
            continue;
        }
        if (c < '!' || c > 'u') continue;
        tuple += static_cast<uint64_t>(c - '!') * pow85[count++];
        if (count == 5) {
            if (tuple > 0xFFFFFFFFULL) return false;
            if (out.size() + 4 > max_out) return false;
            out.push_back(static_cast<uint8_t>((tuple >> 24) & 0xFF));
            out.push_back(static_cast<uint8_t>((tuple >> 16) & 0xFF));
            out.push_back(static_cast<uint8_t>((tuple >> 8) & 0xFF));
            out.push_back(static_cast<uint8_t>(tuple & 0xFF));
            tuple = 0;
            count = 0;
        }
    }
    if (count > 0) {
        if (count == 1) return false;
        for (int k = count; k < 5; ++k) tuple += 84ULL * pow85[k];
        if (tuple > 0xFFFFFFFFULL) return false;
        int emit = count - 1;
        if (out.size() + static_cast<size_t>(emit) > max_out) return false;
        for (int k = 0; k < emit; ++k) {
            out.push_back(static_cast<uint8_t>((tuple >> (24 - 8 * k)) & 0xFF));
        }
    }
    return true;
}

bool decode_rle(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out) {
    out.clear();
    size_t i = 0;
    while (i < in.size()) {
        uint8_t len = in[i++];
        if (len == 128) break;
        if (len < 128) {
            size_t n = static_cast<size_t>(len) + 1;
            if (i + n > in.size()) n = in.size() - i;
            if (out.size() + n > max_out) return false;
            out.insert(out.end(), in.data() + i, in.data() + i + n);
            i += n;
        } else {
            if (i >= in.size()) break;
            size_t n = static_cast<size_t>(257 - len);
            uint8_t b = in[i++];
            if (out.size() + n > max_out) return false;
            out.insert(out.end(), n, b);
        }
    }
    return true;
}

bool decode_lzw(std::span<const uint8_t> in, std::vector<uint8_t>& out, const LzwParams& p, size_t max_out) {
    out.clear();
    constexpr int CLEAR_CODE = 256;
    constexpr int EOD_CODE = 257;
    constexpr int MAX_DICT = 4096;

    uint16_t prefix[MAX_DICT];
    uint8_t suffix[MAX_DICT];
    uint8_t stack[MAX_DICT];

    int next_code = 258;
    int code_bits = 9;
    int prev_code = -1;
    uint8_t first_char = 0;

    size_t bit_pos = 0;
    size_t total_bits = in.size() * 8;

    auto read_code = [&](int bits) -> int {
        if (bit_pos + static_cast<size_t>(bits) > total_bits) return -1;
        uint32_t acc = 0;
        for (int k = 0; k < bits; ++k) {
            size_t bp = bit_pos + static_cast<size_t>(k);
            acc = (acc << 1) | ((in[bp >> 3] >> (7 - (bp & 7))) & 1u);
        }
        bit_pos += static_cast<size_t>(bits);
        return static_cast<int>(acc);
    };

    int early = p.early_change ? 1 : 0;

    while (true) {
        int code = read_code(code_bits);
        if (code < 0 || code == EOD_CODE) break;
        if (code == CLEAR_CODE) {
            next_code = 258;
            code_bits = 9;
            prev_code = -1;
            continue;
        }
        int cur = code;
        int sp = 0;
        if (cur >= next_code) {
            if (cur > next_code || prev_code < 0) return false;
            stack[sp++] = first_char;
            cur = prev_code;
        }
        while (cur >= 256) {
            if (sp >= MAX_DICT) return false;
            stack[sp++] = suffix[cur];
            cur = prefix[cur];
        }
        first_char = static_cast<uint8_t>(cur);
        stack[sp++] = first_char;

        if (out.size() + static_cast<size_t>(sp) > max_out) return false;
        while (sp > 0) out.push_back(stack[--sp]);

        if (prev_code >= 0 && next_code < MAX_DICT) {
            prefix[next_code] = static_cast<uint16_t>(prev_code);
            suffix[next_code] = first_char;
            next_code++;
            if (next_code + early == (1 << code_bits) && code_bits < 12) {
                code_bits++;
            }
        }
        prev_code = code;
    }
    return true;
}

// ============================================================
// InflateStream (RFC 1950 + RFC 1951)
// ============================================================

bool InflateStream::HuffTable::build(const uint8_t* lengths, int num_syms) {
    std::memset(fast, 0, sizeof(fast));
    std::memset(count, 0, sizeof(count));
    max_bits = 0;
    for (int i = 0; i < num_syms; ++i) {
        int l = lengths[i];
        if (l > 15) return false;
        if (l > 0) {
            count[l]++;
            if (l > max_bits) max_bits = l;
        }
    }
    if (max_bits == 0) {
        // Empty table allowed for unused distance tree
        return true;
    }

    // Check over-subscribed tree
    int left = 1;
    for (int len = 1; len <= 15; ++len) {
        left = (left << 1) - count[len];
        if (left < 0) return false;
    }

    uint16_t offs[16];
    uint32_t code = 0;
    uint16_t sym_idx = 0;
    for (int len = 1; len <= 15; ++len) {
        first_code[len] = code;
        first_sym[len] = sym_idx;
        offs[len] = sym_idx;
        sym_idx = static_cast<uint16_t>(sym_idx + count[len]);
        code = (code + count[len]) << 1;
    }

    for (int s = 0; s < num_syms; ++s) {
        int len = lengths[s];
        if (len > 0) {
            uint16_t pos = offs[len]++;
            symbols[pos] = static_cast<uint16_t>(s);
            if (len <= HUFF_FAST_BITS) {
                uint16_t canonical = static_cast<uint16_t>(first_code[len] + (pos - first_sym[len]));
                uint16_t rev = bit_reverse(canonical, len);
                uint16_t entry = static_cast<uint16_t>((len << 11) | s);
                int step = 1 << len;
                for (int idx = rev; idx < HUFF_FAST_SIZE; idx += step) {
                    fast[idx] = entry;
                }
            }
        }
    }
    return true;
}

int InflateStream::decode_sym_slow(const HuffTable& t) noexcept {
    uint32_t code = 0;
    for (int len = 1; len <= t.max_bits; ++len) {
        if (nbits_ < 1) {
            refill();
            if (nbits_ < 1) return -1;
        }
        code = (code << 1) | static_cast<uint32_t>(bitbuf_ & 1ULL);
        bitbuf_ >>= 1;
        nbits_ -= 1;
        if (t.count[len] > 0 && code >= t.first_code[len] && code < t.first_code[len] + t.count[len]) {
            return t.symbols[t.first_sym[len] + (code - t.first_code[len])];
        }
    }
    return -1;
}

void InflateStream::init_fixed_tables() {
    uint8_t ll[288];
    for (int i = 0; i <= 143; ++i) ll[i] = 8;
    for (int i = 144; i <= 255; ++i) ll[i] = 9;
    for (int i = 256; i <= 279; ++i) ll[i] = 7;
    for (int i = 280; i <= 287; ++i) ll[i] = 8;
    litlen_tab_.build(ll, 288);

    uint8_t dl[32];
    for (int i = 0; i < 32; ++i) dl[i] = 5;
    dist_tab_.build(dl, 32);
}

void InflateStream::refill_upstream() noexcept {
    if (!upstream_) return;
    if (up_buf_.empty()) up_buf_.resize(65536);
    size_t rem = (in_pos_ < in_len_) ? (in_len_ - in_pos_) : 0;
    if (rem > 0 && in_data_ != nullptr) {
        std::memmove(up_buf_.data(), in_data_ + in_pos_, rem);
    }
    size_t got = upstream_->read(up_buf_.data() + rem, up_buf_.size() - rem);
    in_data_ = up_buf_.data();
    in_pos_ = 0;
    in_len_ = rem + got;
}

void InflateStream::reset(ByteSource* upstream) {
    upstream_ = upstream;
    if (up_buf_.empty()) up_buf_.resize(65536);
    in_data_ = up_buf_.data();
    in_pos_ = 0;
    in_len_ = 0;
    refill_upstream();
    bitbuf_ = 0;
    nbits_ = 0;
    win_pos_ = 0;
    bfinal_ = false;
    done_ = false;
    err_ = false;
    stored_rem_ = 0;
    match_len_ = 0;
    match_dist_ = 0;

    if (in_len_ - in_pos_ >= 2) {
        uint8_t cmf = in_data_[in_pos_];
        uint8_t flg = in_data_[in_pos_ + 1];
        if ((cmf & 0x0F) == 8 && (cmf >> 4) <= 7 && (((static_cast<uint32_t>(cmf) << 8) | flg) % 31) == 0) {
            in_pos_ += 2;
            if (flg & 0x20) {
                if (in_pos_ + 4 > in_len_) refill_upstream();
                if (in_pos_ + 4 > in_len_) { err_ = true; state_ = State::Error; return; }
                in_pos_ += 4;
            }
        }
    }
    state_ = State::BlockHeader;
}

void InflateStream::reset(std::span<const uint8_t> input) {
    upstream_ = nullptr;
    in_data_ = input.data();
    in_len_ = input.size();
    in_pos_ = 0;
    bitbuf_ = 0;
    nbits_ = 0;
    win_pos_ = 0;
    bfinal_ = false;
    done_ = false;
    err_ = false;
    stored_rem_ = 0;
    match_len_ = 0;
    match_dist_ = 0;

    // Skip leading whitespace that some broken PDFs put before zlib header
    while (in_pos_ < in_len_ && (in_data_[in_pos_] == ' ' || in_data_[in_pos_] == '\r' || in_data_[in_pos_] == '\n')) {
        if (in_pos_ + 2 <= in_len_) {
            uint8_t cmf = in_data_[in_pos_];
            uint8_t flg = in_data_[in_pos_ + 1];
            if ((cmf & 0x0F) == 8 && (cmf >> 4) <= 7 && (((cmf << 8) | flg) % 31) == 0) break;
        }
        break;
    }

    // Check for valid zlib header (RFC 1950); if valid, skip it. Otherwise assume raw deflate.
    if (in_len_ - in_pos_ >= 2) {
        uint8_t cmf = in_data_[in_pos_];
        uint8_t flg = in_data_[in_pos_ + 1];
        if ((cmf & 0x0F) == 8 && (cmf >> 4) <= 7 && (((static_cast<uint32_t>(cmf) << 8) | flg) % 31) == 0) {
            in_pos_ += 2;
            if (flg & 0x20) { // FDICT
                if (in_pos_ + 4 > in_len_) {
                    err_ = true;
                    state_ = State::Error;
                    return;
                }
                in_pos_ += 4;
            }
        }
    }
    state_ = State::BlockHeader;
}

bool InflateStream::start_block() {
    if (nbits_ < 3) refill();
    if (nbits_ < 3) {
        // Truncated stream: treat as clean EOF if we already produced data or hit end
        done_ = true;
        state_ = State::Done;
        return false;
    }
    bfinal_ = (read_bits(1) != 0);
    uint32_t btype = read_bits(2);
    if (btype == 0) {
        // Align to byte boundary
        int drop = nbits_ & 7;
        bitbuf_ >>= drop;
        nbits_ -= drop;
        // Read LEN and NLEN
        uint32_t len = read_bits(16);
        uint32_t nlen = read_bits(16);
        if ((len ^ 0xFFFFu) != nlen) {
            err_ = true;
            state_ = State::Error;
            return false;
        }
        stored_rem_ = len;
        state_ = State::StoredData;
        return true;
    } else if (btype == 1) {
        init_fixed_tables();
        state_ = State::HuffmanLoop;
        return true;
    } else if (btype == 2) {
        int hlit = static_cast<int>(read_bits(5)) + 257;
        int hdist = static_cast<int>(read_bits(5)) + 1;
        int hclen = static_cast<int>(read_bits(4)) + 4;
        if (hlit > 286 || hdist > 30) {
            err_ = true;
            state_ = State::Error;
            return false;
        }
        uint8_t clens[19]{};
        for (int i = 0; i < hclen; ++i) {
            clens[CLEN_ORDER[i]] = static_cast<uint8_t>(read_bits(3));
        }
        HuffTable clen_tab;
        if (!clen_tab.build(clens, 19)) {
            err_ = true;
            state_ = State::Error;
            return false;
        }
        uint8_t lengths[320]{};
        int total = hlit + hdist;
        int i = 0;
        while (i < total) {
            int sym = decode_sym(clen_tab);
            if (sym < 0) {
                err_ = true;
                state_ = State::Error;
                return false;
            }
            if (sym < 16) {
                lengths[i++] = static_cast<uint8_t>(sym);
            } else if (sym == 16) {
                if (i == 0) { err_ = true; state_ = State::Error; return false; }
                int rep = static_cast<int>(read_bits(2)) + 3;
                uint8_t prev = lengths[i - 1];
                while (rep-- > 0 && i < total) lengths[i++] = prev;
            } else if (sym == 17) {
                int rep = static_cast<int>(read_bits(3)) + 3;
                while (rep-- > 0 && i < total) lengths[i++] = 0;
            } else if (sym == 18) {
                int rep = static_cast<int>(read_bits(7)) + 11;
                while (rep-- > 0 && i < total) lengths[i++] = 0;
            } else {
                err_ = true;
                state_ = State::Error;
                return false;
            }
        }
        if (!litlen_tab_.build(lengths, hlit) || !dist_tab_.build(lengths + hlit, hdist)) {
            err_ = true;
            state_ = State::Error;
            return false;
        }
        state_ = State::HuffmanLoop;
        return true;
    } else {
        err_ = true;
        state_ = State::Error;
        return false;
    }
}

size_t InflateStream::read(uint8_t* dst, size_t want) {
    size_t produced = 0;

    auto commit_window = [&]() noexcept {
        if (produced == 0) return;
        size_t take = std::min(produced, WIN_SIZE);
        const uint8_t* src = dst + (produced - take);
        size_t start_pos = win_pos_ + (produced - take);
        size_t wp = start_pos & WIN_MASK;
        if (wp + take <= WIN_SIZE) {
            std::memcpy(window_ + wp, src, take);
        } else {
            size_t p1 = WIN_SIZE - wp;
            std::memcpy(window_ + wp, src, p1);
            std::memcpy(window_, src + p1, take - p1);
        }
        win_pos_ += produced;
    };

    auto copy_match_bytes = [&](size_t len, uint32_t dist) noexcept {
        if (dist <= produced) {
            uint8_t* outp = dst + produced;
            const uint8_t* srcp = outp - dist;
            if (dist == 1) {
                std::memset(outp, srcp[0], len);
            } else if (dist >= 8) {
                size_t k = 0;
                while (k + 8 <= len) {
                    std::memcpy(outp + k, srcp + k, 8);
                    k += 8;
                }
                while (k < len) { outp[k] = srcp[k]; ++k; }
            } else {
                for (size_t k = 0; k < len; ++k) outp[k] = srcp[k];
            }
        } else {
            size_t from_win = std::min(len, static_cast<size_t>(dist) - produced);
            size_t win_start = (win_pos_ + produced - dist) & WIN_MASK;
            uint8_t* outp = dst + produced;
            if (win_start + from_win <= WIN_SIZE) {
                std::memcpy(outp, window_ + win_start, from_win);
            } else {
                size_t p1 = WIN_SIZE - win_start;
                std::memcpy(outp, window_ + win_start, p1);
                std::memcpy(outp + p1, window_, from_win - p1);
            }
            for (size_t k = from_win; k < len; ++k) {
                outp[k] = dst[produced + k - dist];
            }
        }
        produced += len;
    };

    while (produced < want) {
        switch (state_) {
        case State::BlockHeader:
            if (!start_block()) { commit_window(); return produced; }
            break;

        case State::StoredData: {
            if (stored_rem_ == 0) {
                if (bfinal_) { done_ = true; state_ = State::Done; commit_window(); return produced; }
                state_ = State::BlockHeader;
                break;
            }
            // Drain any buffered whole bytes first
            while (stored_rem_ > 0 && produced < want && nbits_ >= 8) {
                uint8_t b = static_cast<uint8_t>(bitbuf_ & 0xFF);
                bitbuf_ >>= 8;
                nbits_ -= 8;
                dst[produced++] = b;
                stored_rem_--;
            }
            if (stored_rem_ > 0 && produced < want) {
                if (upstream_ && in_pos_ >= in_len_) refill_upstream();
                size_t avail = in_len_ - in_pos_;
                size_t n = std::min({static_cast<size_t>(stored_rem_), want - produced, avail});
                if (n == 0) {
                    done_ = true;
                    state_ = State::Done;
                    commit_window();
                    return produced;
                }
                std::memcpy(dst + produced, in_data_ + in_pos_, n);
                in_pos_ += n;
                produced += n;
                stored_rem_ -= static_cast<uint32_t>(n);
            }
            break;
        }

        case State::HuffmanLoop: {
            // Fast inner loop: 64-bit branchless refill, 11-bit Huffman lookup, 4x unrolled literals,
            // direct dst match copy with dist==1 / dist==3 (RGB!) / dist>=8 fast paths!
            const uint16_t* ll_fast = litlen_tab_.fast;
            const uint16_t* d_fast = dist_tab_.fast;
            constexpr uint32_t FAST_MASK = HUFF_FAST_SIZE - 1;

            while (produced + 266 <= want && in_pos_ + 16 <= in_len_) {
                if (nbits_ < 32) refill_fast();

                uint16_t entry = ll_fast[bitbuf_ & FAST_MASK];
                int sym;
                if (entry != 0) [[likely]] {
                    int len = entry >> 11;
                    bitbuf_ >>= len;
                    nbits_ -= len;
                    sym = entry & 0x7FF;
                } else {
                    if (nbits_ < 15) refill_fast();
                    sym = decode_sym_slow(litlen_tab_);
                    if (sym < 0) { err_ = true; state_ = State::Error; commit_window(); return produced; }
                }

                if (sym < 256) {
                    dst[produced++] = static_cast<uint8_t>(sym);
                    // Unrolled literal burst while we still have plenty of bits (saves 3x refill checks!)
                    while (nbits_ >= 11 && produced + 266 <= want) {
                        uint16_t e2 = ll_fast[bitbuf_ & FAST_MASK];
                        if (e2 == 0) break;
                        int s2 = e2 & 0x7FF;
                        if (s2 >= 256) break;
                        int l2 = e2 >> 11;
                        bitbuf_ >>= l2;
                        nbits_ -= l2;
                        dst[produced++] = static_cast<uint8_t>(s2);
                    }
                    continue;
                }
                if (sym == 256) {
                    if (bfinal_) { done_ = true; state_ = State::Done; commit_window(); return produced; }
                    state_ = State::BlockHeader;
                    goto next_state;
                }
                int lidx = sym - 257;
                if (lidx >= 29) { err_ = true; state_ = State::Error; commit_window(); return produced; }
                uint32_t mlen = LEN_BASE[lidx];
                int lex = LEN_EXTRA[lidx];
                if (lex) {
                    if (nbits_ < lex) refill_fast();
                    mlen += static_cast<uint32_t>(bitbuf_ & ((1ULL << lex) - 1ULL));
                    bitbuf_ >>= lex;
                    nbits_ -= lex;
                }

                if (nbits_ < 28) refill_fast();
                uint16_t de = d_fast[bitbuf_ & FAST_MASK];
                int dsym;
                if (de != 0) [[likely]] {
                    int dlen = de >> 11;
                    bitbuf_ >>= dlen;
                    nbits_ -= dlen;
                    dsym = de & 0x7FF;
                } else {
                    dsym = decode_sym_slow(dist_tab_);
                }
                if (dsym < 0 || dsym >= 30) { err_ = true; state_ = State::Error; commit_window(); return produced; }
                uint32_t dist = DIST_BASE[dsym];
                int dex = DIST_EXTRA[dsym];
                if (dex) {
                    dist += static_cast<uint32_t>(bitbuf_ & ((1ULL << dex) - 1ULL));
                    bitbuf_ >>= dex;
                    nbits_ -= dex;
                }
                if (dist == 0 || dist > WIN_SIZE) { err_ = true; state_ = State::Error; commit_window(); return produced; }

                // Inline ultra-fast copy directly inside dst (with 8-byte overwrite slack guaranteed by produced+266<=want)
                if (dist <= produced) [[likely]] {
                    uint8_t* outp = dst + produced;
                    const uint8_t* srcp = outp - dist;
                    if (dist >= 8) {
                        std::memcpy(outp, srcp, 8);
                        if (mlen > 8) {
                            uint8_t* p = outp + 8;
                            const uint8_t* s = srcp + 8;
                            uint8_t* endp = outp + mlen;
                            do {
                                std::memcpy(p, s, 8);
                                p += 8;
                                s += 8;
                            } while (p < endp);
                        }
                    } else if (dist == 1) {
                        std::memset(outp, srcp[0], mlen);
                    } else if (dist == 3) {
                        // Fast 24-bit RGB pixel repeat (very common in PNG-filtered RGB images!)
                        uint8_t b0 = srcp[0], b1 = srcp[1], b2 = srcp[2];
                        uint8_t pat[12] = {b0, b1, b2, b0, b1, b2, b0, b1, b2, b0, b1, b2};
                        uint32_t k = 0;
                        for (; k + 12 <= mlen; k += 12) std::memcpy(outp + k, pat, 12);
                        for (; k < mlen; ++k) outp[k] = pat[k % 3];
                    } else {
                        for (uint32_t k = 0; k < mlen; ++k) outp[k] = srcp[k];
                    }
                    produced += mlen;
                } else {
                    copy_match_bytes(mlen, dist);
                }
            }

            // Tail / near-EOF safe path
            while (produced < want) {
                int sym = decode_sym(litlen_tab_);
                if (sym < 0) {
                    err_ = true;
                    state_ = State::Error;
                    commit_window();
                    return produced;
                }
                if (sym < 256) {
                    dst[produced++] = static_cast<uint8_t>(sym);
                } else if (sym == 256) {
                    if (bfinal_) {
                        done_ = true;
                        state_ = State::Done;
                        commit_window();
                        return produced;
                    }
                    state_ = State::BlockHeader;
                    break;
                } else {
                    int lidx = sym - 257;
                    if (lidx >= 29) {
                        err_ = true;
                        state_ = State::Error;
                        commit_window();
                        return produced;
                    }
                    uint32_t len = LEN_BASE[lidx];
                    if (LEN_EXTRA[lidx]) len += read_bits(LEN_EXTRA[lidx]);
                    int dsym = decode_sym(dist_tab_);
                    if (dsym < 0 || dsym >= 30) {
                        err_ = true;
                        state_ = State::Error;
                        commit_window();
                        return produced;
                    }
                    uint32_t dist = DIST_BASE[dsym];
                    if (DIST_EXTRA[dsym]) dist += read_bits(DIST_EXTRA[dsym]);
                    if (dist == 0 || dist > WIN_SIZE) {
                        err_ = true;
                        state_ = State::Error;
                        commit_window();
                        return produced;
                    }
                    if (produced + len <= want) {
                        copy_match_bytes(len, dist);
                    } else {
                        size_t n = want - produced;
                        copy_match_bytes(n, dist);
                        match_len_ = len - static_cast<uint32_t>(n);
                        match_dist_ = dist;
                        state_ = State::CopyMatch;
                        break;
                    }
                }
            }
            next_state:;
            break;
        }

        case State::CopyMatch: {
            size_t n = std::min(static_cast<size_t>(match_len_), want - produced);
            copy_match_bytes(n, match_dist_);
            match_len_ -= static_cast<uint32_t>(n);
            if (match_len_ == 0) state_ = State::HuffmanLoop;
            break;
        }

        case State::Done:
        case State::Error:
            commit_window();
            return produced;
        }
    }
    commit_window();
    return produced;
}

bool decode_flate(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out) {
    out.clear();
    if (in.empty()) return true;
    InflateStream st;
    st.reset(in);
    // Stream directly into `out` in 256 KB chunks (zero extra memcpy + keeps InflateStream in fast loop!)
    constexpr size_t CHUNK = 262144;
    out.reserve(std::min(max_out, std::max<size_t>(in.size() * 2, 4096)));
    while (!st.eof() && !st.error()) {
        size_t cur = out.size();
        if (cur >= max_out) return false;
        size_t want = std::min(CHUNK, max_out - cur);
        out.resize(cur + want);
        size_t got = st.read(out.data() + cur, want);
        out.resize(cur + got);
        if (got == 0) break;
    }
    if (!st.eof() && !st.error() && out.size() >= max_out) {
        // Check if more data remains beyond max_out
        uint8_t probe;
        if (st.read(&probe, 1) > 0) return false;
    }
    return !st.error() || !out.empty();
}

void unfilter_png_row(uint8_t filter_type, uint8_t* row_cur, const uint8_t* row_prev,
                      size_t row_bytes, int bpp) noexcept {
    if (filter_type == 0) return;
    if (filter_type == 1) { // Sub
        if (bpp == 3) {
            uint8_t r = 0, g = 0, b = 0;
            size_t i = 0;
            for (; i + 3 <= row_bytes; i += 3) {
                r = static_cast<uint8_t>(r + row_cur[i]);
                g = static_cast<uint8_t>(g + row_cur[i + 1]);
                b = static_cast<uint8_t>(b + row_cur[i + 2]);
                row_cur[i] = r; row_cur[i + 1] = g; row_cur[i + 2] = b;
            }
            for (; i < row_bytes; ++i) {
                if (i >= 3) row_cur[i] = static_cast<uint8_t>(row_cur[i] + row_cur[i - 3]);
            }
            return;
        }
        for (size_t i = static_cast<size_t>(bpp); i < row_bytes; ++i) {
            row_cur[i] = static_cast<uint8_t>(row_cur[i] + row_cur[i - bpp]);
        }
    } else if (filter_type == 2) { // Up
        if (!row_prev) return;
        size_t i = 0;
#if defined(__AVX2__)
        for (; i + 32 <= row_bytes; i += 32) {
            __m256i vc = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(row_cur + i));
            __m256i vp = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(row_prev + i));
            _mm256_storeu_si256(reinterpret_cast<__m256i*>(row_cur + i), _mm256_add_epi8(vc, vp));
        }
#elif defined(__aarch64__)
        for (; i + 16 <= row_bytes; i += 16) {
            uint8x16_t vc = vld1q_u8(row_cur + i);
            uint8x16_t vp = vld1q_u8(row_prev + i);
            vst1q_u8(row_cur + i, vaddq_u8(vc, vp));
        }
#endif
        for (; i < row_bytes; ++i) {
            row_cur[i] = static_cast<uint8_t>(row_cur[i] + row_prev[i]);
        }
    } else if (filter_type == 3) { // Average
        if (bpp == 3 && row_prev) {
            uint8_t ar = 0, ag = 0, ab = 0;
            size_t i = 0;
            for (; i + 3 <= row_bytes; i += 3) {
                ar = static_cast<uint8_t>(row_cur[i] + ((static_cast<int>(ar) + row_prev[i]) >> 1));
                ag = static_cast<uint8_t>(row_cur[i + 1] + ((static_cast<int>(ag) + row_prev[i + 1]) >> 1));
                ab = static_cast<uint8_t>(row_cur[i + 2] + ((static_cast<int>(ab) + row_prev[i + 2]) >> 1));
                row_cur[i] = ar; row_cur[i + 1] = ag; row_cur[i + 2] = ab;
            }
            for (; i < row_bytes; ++i) {
                int a = (i >= 3) ? row_cur[i - 3] : 0;
                row_cur[i] = static_cast<uint8_t>(row_cur[i] + ((a + row_prev[i]) >> 1));
            }
            return;
        }
        for (size_t i = 0; i < row_bytes; ++i) {
            int a = (i >= static_cast<size_t>(bpp)) ? row_cur[i - bpp] : 0;
            int b = row_prev ? row_prev[i] : 0;
            row_cur[i] = static_cast<uint8_t>(row_cur[i] + ((a + b) >> 1));
        }
    } else if (filter_type == 4) { // Paeth
#ifdef __SSE4_1__
        if (bpp == 3 && row_prev && row_bytes >= 6) {
            __m128i va = _mm_setzero_si128();
            __m128i vc = _mm_setzero_si128();
            const __m128i vmask_ff = _mm_set1_epi16(0x00FF);
            size_t i = 0;
            for (; i + 4 <= row_bytes; i += 3) {
                uint32_t raw_b, raw_cur;
                std::memcpy(&raw_b, row_prev + i, 4);
                std::memcpy(&raw_cur, row_cur + i, 4);
                __m128i vb = _mm_cvtepu8_epi16(_mm_cvtsi32_si128(static_cast<int>(raw_b)));
                __m128i vcur_raw = _mm_cvtepu8_epi16(_mm_cvtsi32_si128(static_cast<int>(raw_cur)));

                __m128i pa = _mm_abs_epi16(_mm_sub_epi16(vb, vc));
                __m128i pb = _mm_abs_epi16(_mm_sub_epi16(va, vc));
                __m128i pc = _mm_abs_epi16(_mm_sub_epi16(_mm_add_epi16(va, vb), _mm_add_epi16(vc, vc)));
                __m128i min_all = _mm_min_epi16(_mm_min_epi16(pa, pb), pc);
                __m128i ma = _mm_cmpeq_epi16(pa, min_all);
                __m128i mb = _mm_andnot_si128(ma, _mm_cmpeq_epi16(pb, min_all));
                __m128i pred = _mm_blendv_epi8(_mm_blendv_epi8(vc, vb, mb), va, ma);

                __m128i vres = _mm_and_si128(_mm_add_epi16(vcur_raw, pred), vmask_ff);
                uint32_t packed = static_cast<uint32_t>(_mm_cvtsi128_si32(_mm_packus_epi16(vres, vres)));
                row_cur[i]     = static_cast<uint8_t>(packed);
                row_cur[i + 1] = static_cast<uint8_t>(packed >> 8);
                row_cur[i + 2] = static_cast<uint8_t>(packed >> 16);
                va = vres;
                vc = vb;
            }
            for (; i < row_bytes; ++i) {
                int a = (i >= 3) ? row_cur[i - 3] : 0;
                int b = row_prev[i];
                int c = (i >= 3) ? row_prev[i - 3] : 0;
                row_cur[i] = static_cast<uint8_t>(row_cur[i] + paeth_pred(a, b, c));
            }
            return;
        }
#elif defined(__aarch64__)
        if (bpp == 3 && row_prev && row_bytes >= 6) {
            // ARM64 NEON branchless Paeth predictor for 3-byte RGB pixels (zero abs!)
            int16x4_t va = vdup_n_s16(0);
            int16x4_t vc = vdup_n_s16(0);
            const int16x4_t vff = vdup_n_s16(0xFF);
            size_t i = 0;
            for (; i + 4 <= row_bytes; i += 3) {
                uint32_t raw_b, raw_cur;
                std::memcpy(&raw_b, row_prev + i, 4);
                std::memcpy(&raw_cur, row_cur + i, 4);
                uint8x8_t b8 = vreinterpret_u8_u32(vdup_n_u32(raw_b));
                uint8x8_t cur8 = vreinterpret_u8_u32(vdup_n_u32(raw_cur));
                int16x4_t vb = vreinterpret_s16_u16(vget_low_u16(vmovl_u8(b8)));
                int16x4_t vcur = vreinterpret_s16_u16(vget_low_u16(vmovl_u8(cur8)));

                int16x4_t pa = vabd_s16(vb, vc);
                int16x4_t pb = vabd_s16(va, vc);
                int16x4_t pc = vabd_s16(vadd_s16(va, vb), vadd_s16(vc, vc));
                int16x4_t m = vmin_s16(vmin_s16(pa, pb), pc);
                uint16x4_t ma = vceq_s16(pa, m);
                uint16x4_t mb = vbic_u16(vceq_s16(pb, m), ma);
                int16x4_t pred = vbsl_s16(ma, va, vbsl_s16(mb, vb, vc));

                int16x4_t vres = vand_s16(vadd_s16(vcur, pred), vff);
                uint8x8_t packed = vqmovun_s16(vcombine_s16(vres, vres));
                uint32_t out32 = vget_lane_u32(vreinterpret_u32_u8(packed), 0);
                row_cur[i]     = static_cast<uint8_t>(out32);
                row_cur[i + 1] = static_cast<uint8_t>(out32 >> 8);
                row_cur[i + 2] = static_cast<uint8_t>(out32 >> 16);
                va = vres;
                vc = vb;
            }
            for (; i < row_bytes; ++i) {
                int a = (i >= 3) ? row_cur[i - 3] : 0;
                int b = row_prev[i];
                int c = (i >= 3) ? row_prev[i - 3] : 0;
                row_cur[i] = static_cast<uint8_t>(row_cur[i] + paeth_pred(a, b, c));
            }
            return;
        }
#endif
        for (size_t i = 0; i < row_bytes; ++i) {
            int a = (i >= static_cast<size_t>(bpp)) ? row_cur[i - bpp] : 0;
            int b = row_prev ? row_prev[i] : 0;
            int c = (row_prev && i >= static_cast<size_t>(bpp)) ? row_prev[i - bpp] : 0;
            row_cur[i] = static_cast<uint8_t>(row_cur[i] + paeth_pred(a, b, c));
        }
    }
}

bool apply_predictor(std::span<const uint8_t> in, std::vector<uint8_t>& out,
                     const PredictorParams& p, size_t max_out) {
    if (p.predictor <= 1) {
        if (in.size() > max_out) return false;
        out.assign(in.begin(), in.end());
        return true;
    }
    int colors = std::max(1, p.colors);
    int bpc = p.bits_per_component > 0 ? p.bits_per_component : 8;
    int cols = std::max(1, p.columns);
    uint64_t row_bits = static_cast<uint64_t>(cols) * static_cast<uint64_t>(colors) * static_cast<uint64_t>(bpc);
    size_t row_bytes = static_cast<size_t>((row_bits + 7) / 8);
    if (row_bytes == 0 || row_bytes > max_out) return false;

    if (p.predictor >= 10 && p.predictor <= 15) {
        // PNG predictors: 1 filter byte + row_bytes per row
        size_t stride = row_bytes + 1;
        size_t num_rows = in.size() / stride;
        size_t rem = in.size() % stride;
        size_t total_out = num_rows * row_bytes + (rem > 1 ? rem - 1 : 0);
        if (total_out > max_out) return false;
        out.resize(total_out);
        int bpp = std::max(1, (colors * bpc + 7) / 8);
        std::vector<uint8_t> prev_row(row_bytes, 0);

        size_t in_off = 0, out_off = 0;
        for (size_t r = 0; r < num_rows; ++r) {
            uint8_t ftype = in[in_off];
            uint8_t* dst = out.data() + out_off;
            std::memcpy(dst, in.data() + in_off + 1, row_bytes);
            unfilter_png_row(ftype, dst, prev_row.data(), row_bytes, bpp);
            std::memcpy(prev_row.data(), dst, row_bytes);
            in_off += stride;
            out_off += row_bytes;
        }
        if (rem > 1) {
            uint8_t ftype = in[in_off];
            size_t part = rem - 1;
            uint8_t* dst = out.data() + out_off;
            std::memcpy(dst, in.data() + in_off + 1, part);
            unfilter_png_row(ftype, dst, prev_row.data(), part, bpp);
        }
        return true;
    } else if (p.predictor == 2) {
        // TIFF Predictor 2 (horizontal differencing)
        if (in.size() > max_out) return false;
        out.assign(in.begin(), in.end());
        size_t num_rows = out.size() / row_bytes;
        for (size_t r = 0; r < num_rows; ++r) {
            uint8_t* row = out.data() + r * row_bytes;
            if (bpc == 8) {
                for (size_t i = static_cast<size_t>(colors); i < row_bytes; ++i) {
                    row[i] = static_cast<uint8_t>(row[i] + row[i - colors]);
                }
            } else if (bpc == 16) {
                size_t samples = row_bytes / 2;
                for (size_t s = static_cast<size_t>(colors); s < samples; ++s) {
                    uint16_t prev = static_cast<uint16_t>((row[(s - colors) * 2] << 8) | row[(s - colors) * 2 + 1]);
                    uint16_t cur = static_cast<uint16_t>((row[s * 2] << 8) | row[s * 2 + 1]);
                    uint16_t sum = static_cast<uint16_t>(prev + cur);
                    row[s * 2] = static_cast<uint8_t>(sum >> 8);
                    row[s * 2 + 1] = static_cast<uint8_t>(sum & 0xFF);
                }
            } else if (bpc == 1 || bpc == 2 || bpc == 4) {
                std::vector<uint8_t> comp(static_cast<size_t>(colors), 0);
                const uint8_t mask = static_cast<uint8_t>((1u << bpc) - 1u);
                const int ppb = 8 / bpc;
                for (int x = 0; x < cols; ++x) {
                    for (int c = 0; c < colors; ++c) {
                        size_t idx = static_cast<size_t>(x) * static_cast<size_t>(colors) + static_cast<size_t>(c);
                        size_t byte_i = idx / static_cast<size_t>(ppb);
                        if (byte_i >= row_bytes) break;
                        int shift = 8 - bpc - static_cast<int>(idx % static_cast<size_t>(ppb)) * bpc;
                        uint8_t val = static_cast<uint8_t>((row[byte_i] >> shift) & mask);
                        comp[c] = static_cast<uint8_t>((comp[c] + val) & mask);
                        row[byte_i] = static_cast<uint8_t>((row[byte_i] & ~(mask << shift)) | (comp[c] << shift));
                    }
                }
            }
        }
        return true;
    }

    if (in.size() > max_out) return false;
    out.assign(in.begin(), in.end());
    return true;
}

// ============================================================
// Composable Streaming ByteSource Implementations (64 KB/stage)
// ============================================================

namespace {

class SpanSource final : public ByteSource {
    std::span<const uint8_t> data_;
    size_t pos_ = 0;
public:
    explicit SpanSource(std::span<const uint8_t> d) : data_(d) {}
    size_t read(uint8_t* dst, size_t want) override {
        size_t avail = data_.size() - pos_;
        size_t n = std::min(want, avail);
        if (n > 0) { std::memcpy(dst, data_.data() + pos_, n); pos_ += n; }
        return n;
    }
};

class AsciiHexSource final : public ByteSource {
    std::unique_ptr<ByteSource> up_;
    std::vector<uint8_t> buf_;
    size_t pos_ = 0, len_ = 0;
    int hi_ = -1;
    bool done_ = false;
public:
    explicit AsciiHexSource(std::unique_ptr<ByteSource> up) : up_(std::move(up)), buf_(65536) {}
    size_t read(uint8_t* dst, size_t want) override {
        size_t out = 0;
        while (out < want && !done_) {
            if (pos_ >= len_) {
                pos_ = 0; len_ = up_->read(buf_.data(), buf_.size());
                if (len_ == 0) {
                    if (hi_ >= 0) { dst[out++] = static_cast<uint8_t>(hi_ << 4); hi_ = -1; }
                    done_ = true; break;
                }
            }
            uint8_t c = buf_[pos_++];
            if (c == '>') {
                if (hi_ >= 0) { dst[out++] = static_cast<uint8_t>(hi_ << 4); hi_ = -1; }
                done_ = true; break;
            }
            int v = hex_val(c);
            if (v < 0) continue;
            if (hi_ < 0) hi_ = v;
            else { dst[out++] = static_cast<uint8_t>((hi_ << 4) | v); hi_ = -1; }
        }
        return out;
    }
};

class Ascii85Source final : public ByteSource {
    std::unique_ptr<ByteSource> up_;
    std::vector<uint8_t> buf_;
    size_t pos_ = 0, len_ = 0;
    uint64_t tuple_ = 0;
    int count_ = 0;
    uint8_t pending_[4]{};
    int pend_pos_ = 0, pend_len_ = 0;
    bool done_ = false;
    static constexpr uint64_t pow85[5] = {52200625ULL, 614125ULL, 7225ULL, 85ULL, 1ULL};
public:
    explicit Ascii85Source(std::unique_ptr<ByteSource> up) : up_(std::move(up)), buf_(65536) {}
    size_t read(uint8_t* dst, size_t want) override {
        size_t out = 0;
        while (out < want) {
            while (pend_pos_ < pend_len_ && out < want) dst[out++] = pending_[pend_pos_++];
            if (out >= want || done_) break;
            if (pos_ >= len_) {
                pos_ = 0; len_ = up_->read(buf_.data(), buf_.size());
                if (len_ == 0) {
                    if (count_ > 1) {
                        for (int k = count_; k < 5; ++k) tuple_ += 84ULL * pow85[k];
                        if (tuple_ <= 0xFFFFFFFFULL) {
                            pend_pos_ = 0; pend_len_ = count_ - 1;
                            for (int k = 0; k < pend_len_; ++k) pending_[k] = static_cast<uint8_t>((tuple_ >> (24 - 8 * k)) & 0xFF);
                        }
                    }
                    count_ = 0; done_ = true; continue;
                }
            }
            uint8_t c = buf_[pos_++];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\f' || c == '\0') continue;
            if (c == '~') {
                if (count_ > 1) {
                    for (int k = count_; k < 5; ++k) tuple_ += 84ULL * pow85[k];
                    if (tuple_ <= 0xFFFFFFFFULL) {
                        pend_pos_ = 0; pend_len_ = count_ - 1;
                        for (int k = 0; k < pend_len_; ++k) pending_[k] = static_cast<uint8_t>((tuple_ >> (24 - 8 * k)) & 0xFF);
                    }
                }
                count_ = 0; done_ = true; continue;
            }
            if (c == 'z') {
                if (count_ != 0) { done_ = true; break; }
                pend_pos_ = 0; pend_len_ = 4;
                pending_[0] = pending_[1] = pending_[2] = pending_[3] = 0;
                continue;
            }
            if (c < '!' || c > 'u') continue;
            tuple_ += static_cast<uint64_t>(c - '!') * pow85[count_++];
            if (count_ == 5) {
                if (tuple_ > 0xFFFFFFFFULL) { done_ = true; break; }
                pend_pos_ = 0; pend_len_ = 4;
                pending_[0] = static_cast<uint8_t>((tuple_ >> 24) & 0xFF);
                pending_[1] = static_cast<uint8_t>((tuple_ >> 16) & 0xFF);
                pending_[2] = static_cast<uint8_t>((tuple_ >> 8) & 0xFF);
                pending_[3] = static_cast<uint8_t>(tuple_ & 0xFF);
                tuple_ = 0; count_ = 0;
            }
        }
        return out;
    }
};

class RleSource final : public ByteSource {
    std::unique_ptr<ByteSource> up_;
    std::vector<uint8_t> buf_;
    size_t pos_ = 0, len_ = 0;
    size_t lit_rem_ = 0, rep_rem_ = 0;
    uint8_t rep_byte_ = 0;
    bool done_ = false;
    bool next_byte(uint8_t& b) {
        if (pos_ >= len_) {
            pos_ = 0; len_ = up_->read(buf_.data(), buf_.size());
            if (len_ == 0) return false;
        }
        b = buf_[pos_++];
        return true;
    }
public:
    explicit RleSource(std::unique_ptr<ByteSource> up) : up_(std::move(up)), buf_(65536) {}
    size_t read(uint8_t* dst, size_t want) override {
        size_t out = 0;
        while (out < want && !done_) {
            if (rep_rem_ > 0) {
                size_t n = std::min(want - out, rep_rem_);
                std::memset(dst + out, rep_byte_, n);
                out += n; rep_rem_ -= n;
                continue;
            }
            if (lit_rem_ > 0) {
                if (pos_ >= len_) {
                    pos_ = 0; len_ = up_->read(buf_.data(), buf_.size());
                    if (len_ == 0) { done_ = true; break; }
                }
                size_t n = std::min({want - out, lit_rem_, len_ - pos_});
                std::memcpy(dst + out, buf_.data() + pos_, n);
                out += n; pos_ += n; lit_rem_ -= n;
                continue;
            }
            uint8_t hdr = 0;
            if (!next_byte(hdr) || hdr == 128) { done_ = true; break; }
            if (hdr < 128) {
                lit_rem_ = static_cast<size_t>(hdr) + 1;
            } else {
                if (!next_byte(rep_byte_)) { done_ = true; break; }
                rep_rem_ = static_cast<size_t>(257 - hdr);
            }
        }
        return out;
    }
};

class FlateSource final : public ByteSource {
    std::unique_ptr<ByteSource> up_;
    InflateStream inf_;
public:
    explicit FlateSource(std::unique_ptr<ByteSource> up) : up_(std::move(up)) {
        inf_.reset(up_.get());
    }
    size_t read(uint8_t* dst, size_t want) override {
        if (inf_.eof() || inf_.error()) return 0;
        return inf_.read(dst, want);
    }
};

class LzwSource final : public ByteSource {
    static constexpr int CLEAR_CODE = 256;
    static constexpr int EOD_CODE = 257;
    static constexpr int MAX_DICT = 4096;
    std::unique_ptr<ByteSource> up_;
    std::vector<uint8_t> buf_;
    size_t pos_ = 0, len_ = 0;
    uint64_t bitbuf_ = 0;
    int nbits_ = 0;
    uint16_t prefix_[MAX_DICT]{};
    uint8_t suffix_[MAX_DICT]{};
    uint8_t stack_[MAX_DICT]{};
    int sp_ = 0;
    int next_code_ = 258;
    int code_bits_ = 9;
    int prev_code_ = -1;
    uint8_t first_char_ = 0;
    int early_ = 1;
    bool done_ = false;
    int read_code(int bits) {
        while (nbits_ < bits) {
            if (pos_ >= len_) {
                pos_ = 0; len_ = up_->read(buf_.data(), buf_.size());
                if (len_ == 0) return -1;
            }
            bitbuf_ = (bitbuf_ << 8) | buf_[pos_++];
            nbits_ += 8;
        }
        nbits_ -= bits;
        return static_cast<int>((bitbuf_ >> nbits_) & ((1u << bits) - 1u));
    }
public:
    LzwSource(std::unique_ptr<ByteSource> up, const LzwParams& p)
        : up_(std::move(up)), buf_(65536), early_(p.early_change ? 1 : 0) {}
    size_t read(uint8_t* dst, size_t want) override {
        size_t out = 0;
        while (out < want) {
            while (sp_ > 0 && out < want) dst[out++] = stack_[--sp_];
            if (out >= want || done_) break;
            int code = read_code(code_bits_);
            if (code < 0 || code == EOD_CODE) { done_ = true; break; }
            if (code == CLEAR_CODE) {
                next_code_ = 258; code_bits_ = 9; prev_code_ = -1;
                continue;
            }
            int cur = code;
            if (cur >= next_code_) {
                if (cur > next_code_ || prev_code_ < 0) { done_ = true; break; }
                stack_[sp_++] = first_char_;
                cur = prev_code_;
            }
            while (cur >= 256) {
                if (sp_ >= MAX_DICT) { done_ = true; break; }
                stack_[sp_++] = suffix_[cur];
                cur = prefix_[cur];
            }
            if (done_) break;
            first_char_ = static_cast<uint8_t>(cur);
            stack_[sp_++] = first_char_;
            if (prev_code_ >= 0 && next_code_ < MAX_DICT) {
                prefix_[next_code_] = static_cast<uint16_t>(prev_code_);
                suffix_[next_code_] = first_char_;
                ++next_code_;
                if (next_code_ == (1 << code_bits_) - early_ && code_bits_ < 12) ++code_bits_;
            }
            prev_code_ = code;
        }
        return out;
    }
};

class PredictorSource final : public ByteSource {
    std::unique_ptr<ByteSource> up_;
    PredictorParams p_;
    size_t row_bytes_ = 0;
    int bpp_ = 1;
    bool is_png_ = false;
    std::vector<uint8_t> prev_row_;
    std::vector<uint8_t> cur_row_;
    std::vector<uint8_t> raw_row_;
    size_t out_pos_ = 0, out_len_ = 0;
    bool done_ = false;
    size_t read_exact(uint8_t* dst, size_t n) {
        size_t got = 0;
        while (got < n) {
            size_t r = up_->read(dst + got, n - got);
            if (r == 0) break;
            got += r;
        }
        return got;
    }
public:
    PredictorSource(std::unique_ptr<ByteSource> up, const PredictorParams& p) : up_(std::move(up)), p_(p) {
        int colors = std::clamp(p.colors, 1, 64);
        int bpc = (p.bits_per_component == 1 || p.bits_per_component == 2 ||
                   p.bits_per_component == 4 || p.bits_per_component == 8 ||
                   p.bits_per_component == 16) ? p.bits_per_component : 8;
        int cols = std::clamp(p.columns, 1, 64'000'000);
        uint64_t row_bits = static_cast<uint64_t>(cols) * static_cast<uint64_t>(colors) * static_cast<uint64_t>(bpc);
        uint64_t rb64 = (row_bits + 7ULL) / 8ULL;
        if (rb64 == 0 || rb64 > 64ULL * 1024 * 1024) {
            row_bytes_ = 0;
            done_ = true;
            return;
        }
        row_bytes_ = static_cast<size_t>(rb64);
        bpp_ = std::max(1, (colors * bpc + 7) / 8);
        is_png_ = (p.predictor >= 10 && p.predictor <= 15);
        prev_row_.assign(row_bytes_, 0);
        cur_row_.resize(row_bytes_);
        raw_row_.resize(row_bytes_ + (is_png_ ? 1 : 0));
    }
    size_t read(uint8_t* dst, size_t want) override {
        if (p_.predictor <= 1 || row_bytes_ == 0) return up_->read(dst, want);
        size_t out = 0;
        while (out < want) {
            if (out_pos_ < out_len_) {
                size_t n = std::min(want - out, out_len_ - out_pos_);
                std::memcpy(dst + out, cur_row_.data() + out_pos_, n);
                out += n; out_pos_ += n;
                continue;
            }
            if (done_) break;
            if (is_png_) {
                size_t got = read_exact(raw_row_.data(), row_bytes_ + 1);
                if (got <= 1) { done_ = true; break; }
                size_t part = got - 1;
                std::memcpy(cur_row_.data(), raw_row_.data() + 1, part);
                unfilter_png_row(raw_row_[0], cur_row_.data(), prev_row_.data(), part, bpp_);
                if (part == row_bytes_) std::memcpy(prev_row_.data(), cur_row_.data(), row_bytes_);
                out_pos_ = 0; out_len_ = part;
            } else if (p_.predictor == 2) {
                size_t got = read_exact(cur_row_.data(), row_bytes_);
                if (got == 0) { done_ = true; break; }
                int colors = std::max(1, p_.colors);
                if (p_.bits_per_component == 8) {
                    for (size_t i = static_cast<size_t>(colors); i < got; ++i)
                        cur_row_[i] = static_cast<uint8_t>(cur_row_[i] + cur_row_[i - colors]);
                } else if (p_.bits_per_component == 16) {
                    size_t samples = got / 2;
                    for (size_t s = static_cast<size_t>(colors); s < samples; ++s) {
                        uint16_t prev = static_cast<uint16_t>((cur_row_[(s - colors) * 2] << 8) | cur_row_[(s - colors) * 2 + 1]);
                        uint16_t cur = static_cast<uint16_t>((cur_row_[s * 2] << 8) | cur_row_[s * 2 + 1]);
                        uint16_t sum = static_cast<uint16_t>(prev + cur);
                        cur_row_[s * 2] = static_cast<uint8_t>(sum >> 8);
                        cur_row_[s * 2 + 1] = static_cast<uint8_t>(sum & 0xFF);
                    }
                }
                out_pos_ = 0; out_len_ = got;
            } else {
                done_ = true; break;
            }
        }
        return out;
    }
};

} // namespace

std::unique_ptr<ByteSource> make_span_source(std::span<const uint8_t> data) {
    return std::make_unique<SpanSource>(data);
}
std::unique_ptr<ByteSource> make_ascii_hex_source(std::unique_ptr<ByteSource> up) {
    return std::make_unique<AsciiHexSource>(std::move(up));
}
std::unique_ptr<ByteSource> make_ascii85_source(std::unique_ptr<ByteSource> up) {
    return std::make_unique<Ascii85Source>(std::move(up));
}
std::unique_ptr<ByteSource> make_rle_source(std::unique_ptr<ByteSource> up) {
    return std::make_unique<RleSource>(std::move(up));
}
std::unique_ptr<ByteSource> make_flate_source(std::unique_ptr<ByteSource> up) {
    return std::make_unique<FlateSource>(std::move(up));
}
std::unique_ptr<ByteSource> make_lzw_source(std::unique_ptr<ByteSource> up, const LzwParams& p) {
    return std::make_unique<LzwSource>(std::move(up), p);
}
std::unique_ptr<ByteSource> make_predictor_source(std::unique_ptr<ByteSource> up, const PredictorParams& p) {
    return std::make_unique<PredictorSource>(std::move(up), p);
}

} // namespace orwink::filters
