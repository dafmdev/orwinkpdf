#pragma once

#include <cstdint>
#include <span>
#include <vector>

namespace orwink::codecs {

struct DecodedImage {
    int width = 0;
    int height = 0;
    int components = 0; // 1 (Gray), 3 (RGB), 4 (CMYK)
    int bpc = 8;
    std::vector<uint8_t> data;
    bool is_ycck = false;
    bool is_cmyk = false;
    bool ok = false;
};

struct CcittParams {
    int K = 0;                  // <0: Group 4, 0: Group 3 1D, >0: Group 3 2D
    bool end_of_line = false;
    bool encoded_byte_align = false;
    int columns = 1728;
    int rows = 0;               // 0 = until EOB
    bool end_of_block = true;
    bool black_is_1 = false;
};

// Baseline, Extended Sequential, and Progressive JPEG (Gray, YCbCr, RGB, CMYK, YCCK)
DecodedImage decode_jpeg(std::span<const uint8_t> input, int pdf_color_transform = -1, bool dc_only = false);

// CCITT Group 3 (1D/2D) and Group 4 (optional out_consumed returns bytes read from input)
bool decode_ccitt(std::span<const uint8_t> input, const CcittParams& params,
                  std::vector<uint8_t>& out, size_t* out_consumed = nullptr);

// Streaming row-by-row CCITT decoder (handles 144MP+ fax_gigante with < 64 KB RAM!)
class CcittRowDecoder {
public:
    CcittRowDecoder() = default;
    bool init(std::span<const uint8_t> input, const CcittParams& params);
    bool next_row(uint8_t* out_row_bytes);
private:
    const uint8_t* data_ = nullptr;
    size_t size_ = 0;
    size_t bit_pos_ = 0;
    CcittParams params_{};
    int rows_done_ = 0;
    int max_rows_ = 0;
    size_t row_bytes_ = 0;
    bool eof_ = false;
    std::vector<uint8_t> ref_;
    std::vector<uint8_t> cur_;
};

// JBIG2 (with optional JBIG2Globals)
bool decode_jbig2(std::span<const uint8_t> input, std::span<const uint8_t> globals,
                  int expected_w, int expected_h, std::vector<uint8_t>& out_bits);

// JPEG 2000 (JP2 / J2K codestream)
DecodedImage decode_jpx(std::span<const uint8_t> input);

} // namespace orwink::codecs
