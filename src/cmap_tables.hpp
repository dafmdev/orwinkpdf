#pragma once
#include <cstdint>
#include <memory>
#include <string_view>
#include <vector>

namespace orwink::font {

struct CodespaceRange {
    uint8_t len = 1;
    uint8_t lo[4]{};
    uint8_t hi[4]{};

    bool matches(const uint8_t* p) const noexcept {
        for (uint8_t i = 0; i < len; ++i) {
            if (p[i] < lo[i] || p[i] > hi[i]) return false;
        }
        return true;
    }
};

struct CidRange {
    uint8_t len = 1;
    uint32_t lo = 0;
    uint32_t hi = 0;
    uint32_t start_cid = 0;
};

struct NotdefRange {
    uint8_t len = 1;
    uint32_t lo = 0;
    uint32_t hi = 0;
    uint32_t cid = 0;
};

struct CMapTable {
    bool vertical = false;
    bool is_identity = false;
    bool has_overlapping_ranges = false;
    uint8_t unicode_mode = 0; // 0=normal, 1=UTF-8 -> Unicode->CID, 2=UTF-32BE -> Unicode->CID
    std::shared_ptr<const CMapTable> parent;
    std::vector<CodespaceRange> codespaces;
    std::vector<CidRange> cid_ranges; // sorted by (len, lo)
    std::vector<NotdefRange> notdef_ranges;

    void finalize() noexcept;
    bool lookup_cid(uint8_t len, uint32_t code, uint32_t& out_cid) const noexcept;
    bool lookup_notdef(uint8_t len, uint32_t code, uint32_t& out_cid) const noexcept;
    // Match next code in byte stream according to ISO 32000-1 §9.7.6.2
    bool next_code(const uint8_t* data, size_t size, size_t& pos,
                   uint32_t& out_code, uint32_t& out_cid, uint8_t& out_len) const noexcept;
};

// Retrieve a predefined ISO 32000-1 Adobe CMap (cached lazily on first request)
std::shared_ptr<const CMapTable> get_predefined_cmap(std::string_view name);

// Reverse CID -> Unicode lookup for non-embedded CJK CIDFonts (Adobe-GB1/CNS1/Korea1/Japan1)
uint32_t cjk_cid_to_unicode(std::string_view registry_ordering, uint32_t cid);

} // namespace orwink::font
