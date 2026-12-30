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

// JBIG2 (with optional JBIG2Globals)
bool decode_jbig2(std::span<const uint8_t> input, std::span<const uint8_t> globals,
                  int expected_w, int expected_h, std::vector<uint8_t>& out_bits);

// JPEG 2000 (JP2 / J2K codestream)
DecodedImage decode_jpx(std::span<const uint8_t> input);

} // namespace orwink::codecs
