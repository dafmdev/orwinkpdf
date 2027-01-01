#pragma once

#include <cstdint>
#include <functional>
#include <span>
#include <vector>

namespace orwink::filters {

// Speculative parallel zlib/DEFLATE decoder for large streams (>= 2 MB compressed).
// Guaranteed bit-exact with RFC 1950/1951; falls back cleanly to serial decode on non-standard streams.
bool decode_flate_parallel(std::span<const uint8_t> in, std::vector<uint8_t>& out, size_t max_out);

// Bounded-RAM speculative parallel streaming zlib/DEFLATE decoder.
// Decodes `in` in bounded compressed windows across ThreadPool::global(), invoking
// `on_chunk(decoded_bytes, compressed_bytes_consumed)` in exact stream order.
// Return false from `on_chunk` to stop early.
bool inflate_parallel_streaming(
    std::span<const uint8_t> in,
    const std::function<bool(std::span<const uint8_t> chunk, size_t comp_consumed)>& on_chunk,
    size_t window_comp_bytes = 16ULL * 1024 * 1024,
    size_t max_total_out = SIZE_MAX);

} // namespace orwink::filters
