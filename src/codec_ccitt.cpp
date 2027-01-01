#include "codecs.hpp"
#include <algorithm>
#include <cstring>

namespace orwink::codecs {

namespace {

struct FaxCode { uint16_t code; uint8_t bits; int16_t run; };

// ITU-T T.4 White Terminating (0..63) & Make-up (64..2560)
static constexpr FaxCode WHITE_CODES[] = {
    {0x35,8,0},{0x07,6,1},{0x07,4,2},{0x08,4,3},{0x0B,4,4},{0x0C,4,5},{0x0E,4,6},{0x0F,4,7},
    {0x13,5,8},{0x14,5,9},{0x07,5,10},{0x08,5,11},{0x08,6,12},{0x03,6,13},{0x34,6,14},{0x35,6,15},
    {0x2A,6,16},{0x2B,6,17},{0x27,7,18},{0x0C,7,19},{0x08,7,20},{0x17,7,21},{0x03,7,22},{0x04,7,23},
    {0x28,7,24},{0x2B,7,25},{0x13,7,26},{0x24,7,27},{0x18,7,28},{0x02,8,29},{0x03,8,30},{0x1A,8,31},
    {0x1B,8,32},{0x12,8,33},{0x13,8,34},{0x14,8,35},{0x15,8,36},{0x16,8,37},{0x17,8,38},{0x28,8,39},
    {0x29,8,40},{0x2A,8,41},{0x2B,8,42},{0x2C,8,43},{0x2D,8,44},{0x04,8,45},{0x05,8,46},{0x0A,8,47},
    {0x0B,8,48},{0x52,8,49},{0x53,8,50},{0x54,8,51},{0x55,8,52},{0x24,8,53},{0x25,8,54},{0x58,8,55},
    {0x59,8,56},{0x5A,8,57},{0x5B,8,58},{0x4A,8,59},{0x4B,8,60},{0x32,8,61},{0x33,8,62},{0x34,8,63},
    {0x1B,5,64},{0x12,5,128},{0x17,6,192},{0x37,7,256},{0x36,8,320},{0x37,8,384},{0x64,8,448},{0x65,8,512},
    {0x68,8,576},{0x67,8,640},{0xCC,9,704},{0xCD,9,768},{0xD2,9,832},{0xD3,9,896},{0xD4,9,960},{0xD5,9,1024},
    {0xD6,9,1088},{0xD7,9,1152},{0xD8,9,1216},{0xD9,9,1280},{0xDA,9,1344},{0xDB,9,1408},{0x98,9,1472},{0x99,9,1536},
    {0x9A,9,1600},{0x18,6,1664},{0x9B,9,1728},
    // Extended make-up (1792..2560)
    {0x08,11,1792},{0x0C,11,1856},{0x0D,11,1920},{0x12,12,1984},{0x13,12,2048},{0x14,12,2112},
    {0x15,12,2176},{0x16,12,2240},{0x17,12,2304},{0x1C,12,2368},{0x1D,12,2432},{0x1E,12,2496},{0x1F,12,2560},
    {0x01,12,-1} // EOL
};

// ITU-T T.4 Black Terminating (0..63) & Make-up (64..2560)
static constexpr FaxCode BLACK_CODES[] = {
    {0x37,10,0},{0x02,3,1},{0x03,2,2},{0x02,2,3},{0x03,3,4},{0x03,4,5},{0x02,4,6},{0x03,5,7},
    {0x05,6,8},{0x04,6,9},{0x04,7,10},{0x05,7,11},{0x07,7,12},{0x04,8,13},{0x07,8,14},{0x18,9,15},
    {0x17,10,16},{0x18,10,17},{0x08,10,18},{0x67,11,19},{0x68,11,20},{0x6C,11,21},{0x37,11,22},{0x28,11,23},
    {0x17,11,24},{0x18,11,25},{0xCA,12,26},{0xCB,12,27},{0xCC,12,28},{0xCD,12,29},{0x68,12,30},{0x69,12,31},
    {0x6A,12,32},{0x6B,12,33},{0xD2,12,34},{0xD3,12,35},{0xD4,12,36},{0xD5,12,37},{0xD6,12,38},{0xD7,12,39},
    {0x6C,12,40},{0x6D,12,41},{0xDA,12,42},{0xDB,12,43},{0x54,12,44},{0x55,12,45},{0x56,12,46},{0x57,12,47},
    {0x64,12,48},{0x65,12,49},{0x52,12,50},{0x53,12,51},{0x24,12,52},{0x37,12,53},{0x38,12,54},{0x27,12,55},
    {0x28,12,56},{0x58,12,57},{0x59,12,58},{0x2B,12,59},{0x2C,12,60},{0x5A,12,61},{0x66,12,62},{0x67,12,63},
    {0x0F,10,64},{0xC8,12,128},{0xC9,12,192},{0x5B,12,256},{0x33,12,320},{0x34,12,384},{0x35,12,448},{0x6C,13,512},
    {0x6D,13,576},{0x4A,13,640},{0x4B,13,704},{0x4C,13,768},{0x4D,13,832},{0x72,13,896},{0x73,13,960},{0x74,13,1024},
    {0x75,13,1088},{0x76,13,1152},{0x77,13,1216},{0x52,13,1280},{0x53,13,1344},{0x54,13,1408},{0x55,13,1472},{0x5A,13,1536},
    {0x5B,13,1600},{0x64,13,1664},{0x65,13,1728},
    {0x08,11,1792},{0x0C,11,1856},{0x0D,11,1920},{0x12,12,1984},{0x13,12,2048},{0x14,12,2112},
    {0x15,12,2176},{0x16,12,2240},{0x17,12,2304},{0x1C,12,2368},{0x1D,12,2432},{0x1E,12,2496},{0x1F,12,2560},
    {0x01,12,-1} // EOL
};

struct FaxBitReader {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t bit_pos = 0;

    bool eof() const noexcept { return bit_pos >= size * 8; }
    uint32_t peek(int n) const noexcept {
        uint32_t v = 0;
        for (int i = 0; i < n; ++i) {
            size_t bp = bit_pos + i;
            uint32_t b = (bp < size * 8) ? ((data[bp >> 3] >> (7 - (bp & 7))) & 1u) : 0u;
            v = (v << 1) | b;
        }
        return v;
    }
    void skip(int n) noexcept { bit_pos += n; }
    uint32_t read1() noexcept {
        if (bit_pos >= size * 8) return 0;
        uint32_t b = (data[bit_pos >> 3] >> (7 - (bit_pos & 7))) & 1u;
        ++bit_pos;
        return b;
    }
    void align_byte() noexcept {
        size_t rem = bit_pos & 7;
        if (rem) bit_pos += (8 - rem);
    }
};

struct FaxTree {
    struct Node { int16_t child[2] = {-1, -1}; int16_t val = -2; };
    std::vector<Node> nodes;

    void build(const FaxCode* codes, size_t n) {
        nodes.clear();
        nodes.push_back({});
        for (size_t i = 0; i < n; ++i) {
            int cur = 0;
            for (int b = codes[i].bits - 1; b >= 0; --b) {
                int bit = (codes[i].code >> b) & 1;
                if (nodes[cur].child[bit] < 0) {
                    nodes[cur].child[bit] = static_cast<int16_t>(nodes.size());
                    nodes.push_back({});
                }
                cur = nodes[cur].child[bit];
            }
            nodes[cur].val = codes[i].run;
        }
    }

    int decode(FaxBitReader& br) const noexcept {
        int cur = 0;
        while (cur >= 0) {
            if (nodes[cur].val != -2) return nodes[cur].val;
            if (br.eof()) return -2;
            cur = nodes[cur].child[br.read1()];
        }
        return -2;
    }
};

const FaxTree& white_tree() {
    static const FaxTree t = [] { FaxTree ft; ft.build(WHITE_CODES, sizeof(WHITE_CODES) / sizeof(WHITE_CODES[0])); return ft; }();
    return t;
}
const FaxTree& black_tree() {
    static const FaxTree t = [] { FaxTree ft; ft.build(BLACK_CODES, sizeof(BLACK_CODES) / sizeof(BLACK_CODES[0])); return ft; }();
    return t;
}

int read_run(FaxBitReader& br, bool is_black) noexcept {
    const FaxTree& tree = is_black ? black_tree() : white_tree();
    int total = 0;
    for (int guard = 0; guard < 1024; ++guard) {
        int r = tree.decode(br);
        if (r < 0) return r;
        total += r;
        if (r < 64) return total;
    }
    return -2;
}

// Find next changing element on reference line strictly > pos (or >=0 if pos < 0)
int find_b1(const std::vector<uint8_t>& ref, int cols, int a0, uint8_t a0_color) noexcept {
    int start = (a0 < 0) ? 0 : a0 + 1;
    // First, if a0 >= 0 and ref[a0] != a0_color, we need to skip past this same-color run to find a changing element
    // Actually per ITU-T T.4/T.6: b1 is the first changing element on ref to the right of a0 of opposite color to a0!
    // Changing element at x means ref[x] != (x == 0 ? 0 : ref[x-1]).
    for (int x = start; x < cols; ++x) {
        uint8_t prev = (x == 0) ? 0 : ref[x - 1];
        if (ref[x] != prev && ref[x] != a0_color) return x;
    }
    return cols;
}

int find_b2(const std::vector<uint8_t>& ref, int cols, int b1) noexcept {
    if (b1 >= cols) return cols;
    uint8_t c = ref[b1];
    for (int x = b1 + 1; x < cols; ++x) {
        if (ref[x] != c) return x;
    }
    return cols;
}

bool decode_2d_line(FaxBitReader& br, const std::vector<uint8_t>& ref, std::vector<uint8_t>& cur, int cols) {
    cur.assign(static_cast<size_t>(cols), 0);
    int a0 = -1;
    uint8_t color = 0; // 0 = white, 1 = black

    while (a0 < cols) {
        if (br.eof()) return false;
        // Check 2D mode code
        // 1 -> V(0)
        // 011 -> VR(1), 010 -> VL(1)
        // 001 -> H
        // 0001 -> P
        // 000011 -> VR(2), 000010 -> VL(2)
        // 0000011 -> VR(3), 0000010 -> VL(3)
        // 000000000001 -> EOFB/EOL
        if (br.peek(12) == 0x001) {
            br.skip(12);
            return false; // EOFB/EOL
        }
        int v_shift = 99;
        if (br.read1() == 1) {
            v_shift = 0;
        } else if (br.read1() == 1) {
            v_shift = br.read1() ? 1 : -1;
        } else if (br.read1() == 1) {
            // Horizontal mode: two runs (color, then !color)
            int r1 = read_run(br, color != 0);
            int r2 = read_run(br, color == 0);
            if (r1 < 0 || r2 < 0) return false;
            int start = (a0 < 0) ? 0 : a0;
            int e1 = std::min(cols, start + r1);
            for (int x = start; x < e1; ++x) cur[x] = color;
            int e2 = std::min(cols, e1 + r2);
            for (int x = e1; x < e2; ++x) cur[x] = color ^ 1;
            a0 = e2;
            continue;
        } else if (br.read1() == 1) {
            // Pass mode
            int b1 = find_b1(ref, cols, a0, color);
            int b2 = find_b2(ref, cols, b1);
            int start = (a0 < 0) ? 0 : a0;
            int end = std::min(cols, b2);
            for (int x = start; x < end; ++x) cur[x] = color;
            a0 = end;
            continue;
        } else if (br.read1() == 1) {
            v_shift = br.read1() ? 2 : -2;
        } else if (br.read1() == 1) {
            v_shift = br.read1() ? 3 : -3;
        } else {
            return false;
        }

        int b1 = find_b1(ref, cols, a0, color);
        int a1 = std::clamp(b1 + v_shift, (a0 < 0 ? 0 : a0), cols);
        int start = (a0 < 0) ? 0 : a0;
        for (int x = start; x < a1; ++x) cur[x] = color;
        a0 = a1;
        color ^= 1;
    }
    return true;
}

bool decode_1d_line(FaxBitReader& br, std::vector<uint8_t>& cur, int cols) {
    cur.assign(static_cast<size_t>(cols), 0);
    int x = 0;
    uint8_t color = 0;
    while (x < cols) {
        int run = read_run(br, color != 0);
        if (run < 0) return (x > 0);
        int end = std::min(cols, x + run);
        for (int i = x; i < end; ++i) cur[i] = color;
        x = end;
        color ^= 1;
    }
    return true;
}

bool skip_eol(FaxBitReader& br) {
    // Skip zero fill bits until 11+ zeros followed by 1
    int zeros = 0;
    while (!br.eof()) {
        if (br.read1() == 0) {
            ++zeros;
        } else {
            if (zeros >= 11) return true;
            zeros = 0;
        }
    }
    return false;
}

} // namespace

bool decode_ccitt(std::span<const uint8_t> input, const CcittParams& params,
                  std::vector<uint8_t>& out, size_t* out_consumed) {
    out.clear();
    int cols = params.columns;
    if (cols <= 0 || cols > 4'000'000) return false;
    int max_rows = (params.rows > 0) ? params.rows : 65536;
    if (max_rows > 65536) max_rows = 65536;
    if (static_cast<uint64_t>(cols) * static_cast<uint64_t>(max_rows) > 128'000'000ULL) return false;
    size_t row_bytes = static_cast<size_t>((cols + 7) / 8);

    FaxBitReader br{input.data(), input.size(), 0};
    std::vector<uint8_t> ref(static_cast<size_t>(cols), 0); // Initial all-white reference line
    std::vector<uint8_t> cur(static_cast<size_t>(cols), 0);

    auto emit_row = [&](const std::vector<uint8_t>& row) {
        size_t base = out.size();
        out.resize(base + row_bytes, 0);
        for (int x = 0; x < cols; ++x) {
            // In PDF, by default BlackIs1=false -> white=1, black=0!
            uint8_t bit = params.black_is_1 ? row[x] : (row[x] ^ 1);
            if (bit) out[base + (x >> 3)] |= static_cast<uint8_t>(0x80u >> (x & 7));
        }
    };

    if (params.K < 0) {
        // Group 4 (2D pure)
        for (int r = 0; r < max_rows && !br.eof(); ++r) {
            if (params.encoded_byte_align && r > 0) br.align_byte();
            if (br.peek(24) == 0x001001) { br.skip(24); break; } // EOFB
            if (!decode_2d_line(br, ref, cur, cols)) {
                if (params.rows > 0 && r < params.rows) { emit_row(cur); }
                break;
            }
            emit_row(cur);
            ref = cur;
        }
        if (br.peek(24) == 0x001001) br.skip(24);
    } else if (params.K == 0) {
        // Group 3 1D
        // Skip optional leading EOL
        if (params.end_of_line || br.peek(12) == 0x001) {
            skip_eol(br);
        }
        for (int r = 0; r < max_rows && !br.eof(); ++r) {
            if (params.encoded_byte_align && r > 0) br.align_byte();
            if (br.peek(12) == 0x001) {
                skip_eol(br);
                if (br.peek(12) == 0x001) break; // RTC
            }
            if (!decode_1d_line(br, cur, cols)) {
                if (params.rows > 0 && r < params.rows && br.eof()) emit_row(cur);
                break;
            }
            emit_row(cur);
            if (params.end_of_line || br.peek(12) == 0x001) skip_eol(br);
        }
    } else {
        // Group 3 2D (K > 0)
        if (params.end_of_line || br.peek(12) == 0x001) skip_eol(br);
        for (int r = 0; r < max_rows && !br.eof(); ++r) {
            if (params.encoded_byte_align && r > 0) br.align_byte();
            if (br.peek(12) == 0x001) {
                skip_eol(br);
                if (br.peek(12) == 0x001) break;
            }
            uint32_t tag = br.read1();
            bool ok = (tag == 1) ? decode_1d_line(br, cur, cols) : decode_2d_line(br, ref, cur, cols);
            if (!ok) {
                if (params.rows > 0 && r < params.rows && br.eof()) emit_row(cur);
                break;
            }
            emit_row(cur);
            ref = cur;
            if (params.end_of_line || br.peek(12) == 0x001) skip_eol(br);
        }
    }

    if (out_consumed) {
        br.align_byte();
        *out_consumed = std::min(input.size(), br.bit_pos / 8);
    }
    return !out.empty();
}

bool CcittRowDecoder::init(std::span<const uint8_t> input, const CcittParams& params) {
    data_ = input.data();
    size_ = input.size();
    bit_pos_ = 0;
    params_ = params;
    rows_done_ = 0;
    eof_ = false;
    if (params_.columns <= 0 || params_.columns > 4'000'000) return false;
    max_rows_ = (params_.rows > 0) ? params_.rows : 262144;
    row_bytes_ = static_cast<size_t>((params_.columns + 7) / 8);
    ref_.assign(static_cast<size_t>(params_.columns), 0);
    cur_.assign(static_cast<size_t>(params_.columns), 0);
    if (params_.K >= 0) {
        FaxBitReader br{data_, size_, bit_pos_};
        if (params_.end_of_line || br.peek(12) == 0x001) {
            skip_eol(br);
            bit_pos_ = br.bit_pos;
        }
    }
    return true;
}

bool CcittRowDecoder::next_row(uint8_t* out_row_bytes) {
    if (eof_ || rows_done_ >= max_rows_) return false;
    FaxBitReader br{data_, size_, bit_pos_};
    if (br.eof()) { eof_ = true; return false; }

    const int cols = params_.columns;
    bool ok = false;
    if (params_.K < 0) {
        if (params_.encoded_byte_align && rows_done_ > 0) br.align_byte();
        if (br.peek(24) == 0x001001) { br.skip(24); bit_pos_ = br.bit_pos; eof_ = true; return false; }
        ok = decode_2d_line(br, ref_, cur_, cols);
        if (ok) ref_.swap(cur_);
        // Note: swap puts decoded row into ref_, so pack from ref_ when ok!
    } else if (params_.K == 0) {
        if (params_.encoded_byte_align && rows_done_ > 0) br.align_byte();
        if (br.peek(12) == 0x001) {
            skip_eol(br);
            if (br.peek(12) == 0x001) { bit_pos_ = br.bit_pos; eof_ = true; return false; }
        }
        ok = decode_1d_line(br, cur_, cols);
        if (ok && (params_.end_of_line || br.peek(12) == 0x001)) skip_eol(br);
    } else {
        if (params_.encoded_byte_align && rows_done_ > 0) br.align_byte();
        if (br.peek(12) == 0x001) {
            skip_eol(br);
            if (br.peek(12) == 0x001) { bit_pos_ = br.bit_pos; eof_ = true; return false; }
        }
        uint32_t tag = br.read1();
        ok = (tag == 1) ? decode_1d_line(br, cur_, cols) : decode_2d_line(br, ref_, cur_, cols);
        if (ok) {
            ref_ = cur_;
            if (params_.end_of_line || br.peek(12) == 0x001) skip_eol(br);
        }
    }
    bit_pos_ = br.bit_pos;
    if (!ok) {
        eof_ = true;
        return false;
    }

    const std::vector<uint8_t>& src_row = (params_.K < 0) ? ref_ : cur_;
    std::memset(out_row_bytes, 0, row_bytes_);
    if (params_.black_is_1) {
        for (int x = 0; x < cols; ++x) {
            if (src_row[x]) out_row_bytes[x >> 3] |= static_cast<uint8_t>(0x80u >> (x & 7));
        }
    } else {
        for (int x = 0; x < cols; ++x) {
            if (!src_row[x]) out_row_bytes[x >> 3] |= static_cast<uint8_t>(0x80u >> (x & 7));
        }
    }
    ++rows_done_;
    return true;
}

} // namespace orwink::codecs
