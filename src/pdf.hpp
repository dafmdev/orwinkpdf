#pragma once

#include "base.hpp"
#include "crypt.hpp"
#include "filters.hpp"
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace orwink::pdf {

struct PdfObj;
using PdfArray = std::vector<PdfObj>;
using PdfDict = std::vector<std::pair<std::string, PdfObj>>;

struct PdfRef {
    int num = 0;
    int gen = 0;
    bool operator==(const PdfRef& o) const noexcept { return num == o.num && gen == o.gen; }
};

struct PdfStream {
    PdfDict dict;
    bool dict_sorted = false;
    // Either slice into the mmap'd file (offset, length) or owned bytes
    size_t file_offset = 0;
    size_t raw_length = 0;
    bool has_owned = false;
    std::vector<uint8_t> owned_data;
    int obj_num = 0;
    int gen_num = 0;
};

struct PdfObj {
    enum class Kind : uint8_t {
        Null,
        Bool,
        Int,
        Real,
        Name,
        String,
        Array,
        Dict,
        Ref,
        Stream
    };

    Kind kind = Kind::Null;
    bool dict_sorted = false;
    union {
        bool bval;
        int64_t ival;
        double rval;
        PdfRef refval;
    };
    std::string sval; // Name or String
    std::shared_ptr<PdfArray> arr;
    std::shared_ptr<PdfDict> dict;
    std::shared_ptr<PdfStream> stream;

    PdfObj() noexcept : kind(Kind::Null), dict_sorted(false), ival(0) {}
    static PdfObj make_null() noexcept { return PdfObj(); }
    static PdfObj make_bool(bool b) noexcept { PdfObj o; o.kind = Kind::Bool; o.bval = b; return o; }
    static PdfObj make_int(int64_t v) noexcept { PdfObj o; o.kind = Kind::Int; o.ival = v; return o; }
    static PdfObj make_real(double v) noexcept { PdfObj o; o.kind = Kind::Real; o.rval = v; return o; }
    static PdfObj make_name(std::string s) { PdfObj o; o.kind = Kind::Name; o.sval = std::move(s); return o; }
    static PdfObj make_string(std::string s) { PdfObj o; o.kind = Kind::String; o.sval = std::move(s); return o; }
    static PdfObj make_ref(int num, int gen) noexcept {
        PdfObj o; o.kind = Kind::Ref; o.refval = {num, gen}; return o;
    }
    static PdfObj make_array(PdfArray a) {
        PdfObj o; o.kind = Kind::Array; o.arr = std::make_shared<PdfArray>(std::move(a)); return o;
    }
    static PdfObj make_dict(PdfDict d, bool sorted = false) {
        PdfObj o; o.kind = Kind::Dict; o.dict_sorted = sorted; o.dict = std::make_shared<PdfDict>(std::move(d)); return o;
    }
    static PdfObj make_stream(std::shared_ptr<PdfStream> st) {
        PdfObj o; o.kind = Kind::Stream; o.dict_sorted = st ? st->dict_sorted : false; o.stream = std::move(st); return o;
    }

    bool is_null() const noexcept { return kind == Kind::Null; }
    bool is_bool() const noexcept { return kind == Kind::Bool; }
    bool is_int() const noexcept { return kind == Kind::Int; }
    bool is_real() const noexcept { return kind == Kind::Real; }
    bool is_num() const noexcept { return kind == Kind::Int || kind == Kind::Real; }
    bool is_name() const noexcept { return kind == Kind::Name; }
    bool is_string() const noexcept { return kind == Kind::String; }
    bool is_array() const noexcept { return kind == Kind::Array && arr; }
    bool is_dict() const noexcept { return kind == Kind::Dict && dict; }
    bool is_ref() const noexcept { return kind == Kind::Ref; }
    bool is_stream() const noexcept { return kind == Kind::Stream && stream; }

    double as_num(double def = 0.0) const noexcept {
        if (kind == Kind::Int) return static_cast<double>(ival);
        if (kind == Kind::Real) return std::isfinite(rval) ? rval : def;
        return def;
    }
    int64_t as_int(int64_t def = 0) const noexcept {
        if (kind == Kind::Int) return ival;
        if (kind == Kind::Real && std::isfinite(rval)) {
            if (rval >= 9223372036854774784.0) return INT64_MAX;
            if (rval <= -9223372036854775808.0) return INT64_MIN;
            return static_cast<int64_t>(rval);
        }
        return def;
    }
    bool as_bool(bool def = false) const noexcept {
        return kind == Kind::Bool ? bval : def;
    }

    const PdfDict* get_dict() const noexcept {
        if (kind == Kind::Dict && dict) return dict.get();
        if (kind == Kind::Stream && stream) return &stream->dict;
        return nullptr;
    }

    const PdfObj* dict_get(std::string_view key) const noexcept {
        const PdfDict* d = get_dict();
        if (!d) return nullptr;
        bool is_sorted = (kind == Kind::Stream && stream) ? stream->dict_sorted : dict_sorted;
        if (is_sorted) {
            auto it = std::lower_bound(d->begin(), d->end(), key,
                [](const std::pair<std::string, PdfObj>& kv, std::string_view k) noexcept {
                    return std::string_view(kv.first) < k;
                });
            if (it != d->end() && it->first == key) return &it->second;
            return nullptr;
        }
        for (auto it = d->rbegin(); it != d->rend(); ++it) {
            if (it->first == key) return &it->second;
        }
        return nullptr;
    }
};

struct XRefEntry {
    uint64_t field1 = 0;
    uint32_t field2 = 0;
    uint8_t type = 255; // 255=absent, 0=free, 1=uncompressed (field1=offset), 2=compressed (field1=objstm_num, field2=index)
};

struct PageInfo {
    PdfObj page_obj;
    int obj_num = 0;
    Rect media_box{0, 0, 612, 792};
    Rect crop_box{0, 0, 612, 792};
    bool has_crop_box = false;
    int rotate = 0;
    double user_unit = 1.0;
    PdfObj resources; // Inherited or page-own /Resources
};

struct DecodedStream {
    std::vector<uint8_t> data;
    std::string terminal_codec; // "", "DCTDecode", "CCITTFaxDecode", "JBIG2Decode", "JPXDecode"
    PdfObj terminal_parms;
    bool ok = false;
};

class Document {
public:
    Document() = default;
    ~Document() = default;
    Document(const Document&) = delete;
    Document& operator=(const Document&) = delete;

    bool open(const char* path, std::string& err);
    int page_count() const noexcept { return page_count_; }

    // Fetch 1-based page info (iterative, cycle-safe, O(log N)/fast-skip)
    bool get_page(int page_num_1based, PageInfo& out, std::string& err);

    // Resolve indirect reference (cycle-safe)
    PdfObj resolve(const PdfObj& obj, int depth = 0);
    PdfObj get_object(int obj_num, int gen_num = 0);

    // Resolve dict entry directly
    PdfObj dict_get_resolved(const PdfObj& dict_obj, std::string_view key);

    // Decode a stream applying standard non-image filters.
    // If stop_at_image_codec is true, stops before DCT/CCITT/JBIG2/JPX and sets terminal_codec.
    DecodedStream decode_stream(const PdfStream& st, bool stop_at_image_codec = false,
                                size_t max_out = 512ULL * 1024 * 1024);

    // Raw stream bytes (after decryption if encrypted, or zero-copy span if unencrypted)
    std::span<const uint8_t> raw_stream_view(const PdfStream& st, std::vector<uint8_t>& temp_storage);

    const PdfObj& catalog() const noexcept { return catalog_; }
    const PdfObj& trailer() const noexcept { return trailer_; }
    const crypt::SecurityHandler& security() const noexcept { return sec_; }
    bool is_encrypted() const noexcept { return sec_.encrypted; }
    std::span<const uint8_t> file_bytes() const noexcept { return file_.span(); }
    void release_file_pages(size_t begin, size_t end) const noexcept { file_.release_pages(begin, end); }

    // Helper: parse a Rect [x0 y0 x1 y1] from a resolved array
    bool parse_rect(const PdfObj& arr_obj, Rect& out);

    // Optional content visibility check
    bool is_ocg_visible(const PdfObj& oc_obj);

private:
    struct CachedObjStm {
        int obj_num = 0;
        std::vector<uint8_t> data;
        size_t first = 0;
        // (obj_num, rel_offset)
        std::vector<std::pair<int, size_t>> index;
    };

    bool load_xrefs(std::string& err);
    bool parse_xref_at(size_t offset, PdfObj& first_trailer, std::unordered_set<size_t>& visited);
    bool parse_xref_table(size_t& pos, PdfObj& out_trailer, std::vector<int>* deferred_free = nullptr);
    bool parse_xref_stream(size_t offset, PdfObj& out_trailer);
    void repair_scan_xrefs();
    bool setup_encryption();
    void init_oc_properties();

    PdfObj parse_indirect_at(size_t offset, int expected_num, int expected_gen, bool decrypt_strings);
    std::shared_ptr<CachedObjStm> load_objstm(int objstm_num);
    void decrypt_obj_strings(PdfObj& obj, int obj_num, int gen_num);

    static constexpr int XREF_VEC_LIMIT = 16'000'000;
    const XRefEntry* xref_find(int num) const noexcept {
        if (num >= 0 && static_cast<size_t>(num) < xref_vec_.size()) {
            const XRefEntry& e = xref_vec_[static_cast<size_t>(num)];
            return (e.type != 255) ? &e : nullptr;
        }
        if (auto it = xref_overflow_.find(num); it != xref_overflow_.end()) return &it->second;
        return nullptr;
    }
    void xref_insert_if_absent(int num, const XRefEntry& e) {
        if (num < 0) return;
        if (num < XREF_VEC_LIMIT) {
            if (static_cast<size_t>(num) >= xref_vec_.size()) {
                xref_vec_.resize(static_cast<size_t>(num) + 1);
            }
            if (xref_vec_[static_cast<size_t>(num)].type == 255) {
                xref_vec_[static_cast<size_t>(num)] = e;
            }
        } else {
            xref_overflow_.emplace(num, e);
        }
    }
    void xref_set(int num, const XRefEntry& e) {
        if (num < 0) return;
        if (num < XREF_VEC_LIMIT) {
            if (static_cast<size_t>(num) >= xref_vec_.size()) {
                xref_vec_.resize(static_cast<size_t>(num) + 1);
            }
            xref_vec_[static_cast<size_t>(num)] = e;
        } else {
            xref_overflow_[num] = e;
        }
    }
    bool xref_empty() const noexcept { return xref_vec_.empty() && xref_overflow_.empty(); }

    struct FastPageNode {
        bool ok = false;
        bool is_page = false;
        bool has_inherited = false; // MediaBox, CropBox, Rotate, Resources present -> use full PdfObj!
        int64_t count = -1;
        std::vector<int> kids;
    };
    struct CompactPageEntry {
        int32_t count = -1; // -1=unknown/non-page, 0=leaf /Page, >0=/Pages count, -2=needs fallback
        int32_t kid0 = 0;
        int32_t kid1 = 0;
    };
    bool has_compact_page_index_ = false;
    std::vector<CompactPageEntry> compact_page_idx_;
    void build_compact_page_index();
    static bool parse_page_dict_bytes(const uint8_t* buf, size_t sz, size_t p, FastPageNode& out) noexcept;

    MappedFile file_;
    size_t pdf_start_ = 0; // Offset of %PDF- header if junk precedes it
    std::vector<XRefEntry> xref_vec_;
    std::unordered_map<int, XRefEntry> xref_overflow_;
    PdfObj trailer_;
    PdfObj catalog_;
    PdfObj pages_root_;
    int page_count_ = 0;
    crypt::SecurityHandler sec_;

    // Optional Content Groups default off set (by indirect object number)
    std::unordered_set<int> ocg_off_;
    std::unordered_map<uintptr_t, bool> ocg_vis_cache_;
    bool ocg_base_on_ = true;

    // Small LRU cache for decompressed Object Streams (vital for 1M-page Infinito!)
    std::unordered_map<int, std::shared_ptr<CachedObjStm>> objstm_cache_;
    std::deque<int> objstm_lru_;
    static constexpr size_t MAX_OBJSTM_CACHE = 16;

    // Cache of indirect objects (including stream metadata/dicts, excluding owned decoded payloads)
    std::unordered_map<int, PdfObj> obj_cache_;
    static constexpr size_t MAX_OBJ_CACHE = 8192;

    // Active resolution stack to catch circular references
    std::unordered_set<int> resolving_;
    int length_depth_ = 0;
};

// Standalone lexer for parsing PDF objects from any byte buffer (file, ObjStm, or content stream)
class Parser {
public:
    Parser(const uint8_t* data, size_t size, size_t pos = 0) noexcept
        : data_(data), size_(size), pos_(pos) {}

    void skip_ws() noexcept;
    bool eof() const noexcept { return pos_ >= size_; }
    size_t pos() const noexcept { return pos_; }
    void set_pos(size_t p) noexcept { pos_ = p < size_ ? p : size_; }
    uint8_t peek() const noexcept { return pos_ < size_ ? data_[pos_] : 0; }

    bool parse_obj(PdfObj& out, int depth = 0);
    std::string parse_token();
    bool match_keyword(std::string_view kw);

private:
    bool parse_name(PdfObj& out);
    bool parse_literal_string(PdfObj& out);
    bool parse_hex_string(PdfObj& out);
    bool parse_array(PdfObj& out, int depth);
    bool parse_dict(PdfObj& out, int depth);
    bool parse_number_or_ref(PdfObj& out);
    static bool is_ws(uint8_t c) noexcept;
    static bool is_delim(uint8_t c) noexcept;

    const uint8_t* data_ = nullptr;
    size_t size_ = 0;
    size_t pos_ = 0;
};

} // namespace orwink::pdf
