#pragma once

#include "base.hpp"
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace orwink::filters {

struct PredictorParams {
    int predictor = 1;       // 1=none, 2=TIFF, 10..15=PNG
    int colors = 1;          // components per sample
    int bits_per_component = 8;
    int columns = 1;
};

struct LzwParams {
    int early_change = 1;    // 1 by default in PDF
};

// Decode helpers — all enforce max_out cap to defeat decompression bombs
bool decode_ascii_hex(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out);
bool decode_ascii85(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out);
bool decode_rle(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out);
bool decode_lzw(std::span<const uint8_t> in, std::vector<uint8_t>& out, const LzwParams& p, size_t max_out);
bool decode_flate(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out);

// Apply PDF Predictor (PNG or TIFF)
bool apply_predictor(std::span<const uint8_t> in, std::vector<uint8_t>& out,
                     const PredictorParams& p, size_t max_out);

// Single-row PNG unfilter (in-place on row_cur of length row_bytes, given row_prev)
void unfilter_png_row(uint8_t filter_type, uint8_t* row_cur, const uint8_t* row_prev,
                      size_t row_bytes, int bpp) noexcept;

// Composable streaming byte source for arbitrarily chained filters (bounded 64 KB/stage!)
class ByteSource {
public:
    virtual ~ByteSource() = default;
    // Pull up to `want` bytes into `dst`. Returns 0 only on EOF or error.
    virtual size_t read(uint8_t* dst, size_t want) = 0;
};

std::unique_ptr<ByteSource> make_span_source(std::span<const uint8_t> data);
std::unique_ptr<ByteSource> make_ascii_hex_source(std::unique_ptr<ByteSource> up);
std::unique_ptr<ByteSource> make_ascii85_source(std::unique_ptr<ByteSource> up);
std::unique_ptr<ByteSource> make_rle_source(std::unique_ptr<ByteSource> up);
std::unique_ptr<ByteSource> make_flate_source(std::unique_ptr<ByteSource> up);
std::unique_ptr<ByteSource> make_lzw_source(std::unique_ptr<ByteSource> up, const LzwParams& p);
std::unique_ptr<ByteSource> make_predictor_source(std::unique_ptr<ByteSource> up, const PredictorParams& p);

// Streaming Inflate decoder for huge streams (e.g., Gigapixel 6 GB images decoded row-by-row)
class InflateStream {
public:
    InflateStream() = default;
    void reset(std::span<const uint8_t> input);
    void reset(ByteSource* upstream);

    // Pull up to `want` decompressed bytes into `dst`. Returns bytes written (0 on EOF or error).
    size_t read(uint8_t* dst, size_t want);
    bool eof() const noexcept { return done_; }
    bool error() const noexcept { return err_; }
    size_t bytes_consumed() const noexcept { return in_pos_; }
    size_t exact_bytes_consumed() const noexcept {
        size_t buffered = (nbits_ > 0) ? static_cast<size_t>(nbits_ / 8) : 0;
        return (in_pos_ >= buffered) ? (in_pos_ - buffered) : 0;
    }

private:
    static constexpr int HUFF_FAST_BITS = 11;
    static constexpr int HUFF_FAST_SIZE = 1 << HUFF_FAST_BITS;

    struct HuffTable {
        uint16_t fast[HUFF_FAST_SIZE]; // low 11 bits: symbol, high 5 bits: bit length (0 = slow)
        uint16_t count[16];
        uint16_t symbols[320];
        uint32_t first_code[16];
        uint16_t first_sym[16];
        int max_bits = 0;

        bool build(const uint8_t* lengths, int num_syms);
    };

    inline void refill() noexcept {
        if (nbits_ <= 0) { bitbuf_ = 0; nbits_ = 0; }
        else if (nbits_ < 64) bitbuf_ &= (1ULL << nbits_) - 1ULL;
        if (upstream_ && in_pos_ + 8 > in_len_) refill_upstream();
        while (nbits_ <= 56 && in_pos_ < in_len_) {
            bitbuf_ |= static_cast<uint64_t>(in_data_[in_pos_++]) << nbits_;
            nbits_ += 8;
        }
    }

    // Branchless 64-bit refill when in_pos_ + 8 <= in_len_ and nbits_ <= 56
    inline void refill_fast() noexcept {
        uint64_t v;
        std::memcpy(&v, in_data_ + in_pos_, 8);
        bitbuf_ = (bitbuf_ & ((1ULL << nbits_) - 1ULL)) | (v << nbits_);
        in_pos_ += static_cast<size_t>((63 - nbits_) >> 3);
        nbits_ |= 56;
    }

    inline uint32_t peek_bits(int n) noexcept {
        if (nbits_ < n) refill();
        return static_cast<uint32_t>(bitbuf_ & ((1ULL << n) - 1ULL));
    }

    inline uint32_t read_bits(int n) noexcept {
        if (nbits_ < n) refill();
        if (nbits_ < n) {
            uint32_t v = static_cast<uint32_t>(bitbuf_ & ((1ULL << n) - 1ULL));
            bitbuf_ = 0;
            nbits_ = 0;
            return v;
        }
        uint32_t v = static_cast<uint32_t>(bitbuf_ & ((1ULL << n) - 1ULL));
        bitbuf_ >>= n;
        nbits_ -= n;
        return v;
    }

    inline int decode_sym(const HuffTable& t) noexcept {
        if (nbits_ < 15) refill();
        uint32_t idx = static_cast<uint32_t>(bitbuf_ & (HUFF_FAST_SIZE - 1));
        uint16_t entry = t.fast[idx];
        if (entry != 0) {
            int len = entry >> 11;
            if (len <= nbits_) {
                bitbuf_ >>= len;
                nbits_ -= len;
                return entry & 0x7FF;
            }
        }
        return decode_sym_slow(t);
    }

    int decode_sym_slow(const HuffTable& t) noexcept;
    void refill_upstream() noexcept;
    bool start_block();
    void init_fixed_tables();

    ByteSource* upstream_ = nullptr;
    std::vector<uint8_t> up_buf_;
    const uint8_t* in_data_ = nullptr;
    size_t in_len_ = 0;
    size_t in_pos_ = 0;
    uint64_t bitbuf_ = 0;
    int nbits_ = 0;

    // 32 KB sliding window
    static constexpr size_t WIN_SIZE = 32768;
    static constexpr size_t WIN_MASK = WIN_SIZE - 1;
    uint8_t window_[WIN_SIZE]{};
    size_t win_pos_ = 0;

    enum class State {
        BlockHeader,
        StoredData,
        HuffmanLoop,
        CopyMatch,
        Done,
        Error
    };

    State state_ = State::Done;
    bool bfinal_ = false;
    bool done_ = false;
    bool err_ = false;

    uint32_t stored_rem_ = 0;
    uint32_t match_len_ = 0;
    uint32_t match_dist_ = 0;

    HuffTable litlen_tab_;
    HuffTable dist_tab_;
};

} // namespace orwink::filters
