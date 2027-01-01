#include "pdf.hpp"
#include "pinflate.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace orwink::pdf {

// ============================================================
// Parser
// ============================================================

bool Parser::is_ws(uint8_t c) noexcept {
    return c == 0 || c == '\t' || c == '\n' || c == '\f' || c == '\r' || c == ' ';
}

bool Parser::is_delim(uint8_t c) noexcept {
    return c == '(' || c == ')' || c == '<' || c == '>' || c == '[' || c == ']' ||
           c == '{' || c == '}' || c == '/' || c == '%';
}

void Parser::skip_ws() noexcept {
    while (pos_ < size_) {
        uint8_t c = data_[pos_];
        if (is_ws(c)) {
            ++pos_;
        } else if (c == '%') {
            ++pos_;
            while (pos_ < size_ && data_[pos_] != '\n' && data_[pos_] != '\r') ++pos_;
        } else {
            break;
        }
    }
}

std::string Parser::parse_token() {
    skip_ws();
    size_t start = pos_;
    while (pos_ < size_ && !is_ws(data_[pos_]) && !is_delim(data_[pos_])) ++pos_;
    return std::string(reinterpret_cast<const char*>(data_ + start), pos_ - start);
}

bool Parser::match_keyword(std::string_view kw) {
    skip_ws();
    if (pos_ + kw.size() > size_) return false;
    if (std::memcmp(data_ + pos_, kw.data(), kw.size()) != 0) return false;
    if (pos_ + kw.size() < size_ && !is_ws(data_[pos_ + kw.size()]) && !is_delim(data_[pos_ + kw.size()])) {
        return false;
    }
    pos_ += kw.size();
    return true;
}

bool Parser::parse_name(PdfObj& out) {
    if (pos_ >= size_ || data_[pos_] != '/') return false;
    ++pos_;
    std::string s;
    constexpr size_t MAX_NAME_LEN = 4096;
    while (pos_ < size_ && !is_ws(data_[pos_]) && !is_delim(data_[pos_])) {
        uint8_t c = data_[pos_++];
        if (c == '#' && pos_ + 2 <= size_) {
            auto hv = [](uint8_t ch) -> int {
                if (ch >= '0' && ch <= '9') return ch - '0';
                if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
                if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
                return -1;
            };
            int h1 = hv(data_[pos_]), h2 = hv(data_[pos_ + 1]);
            if (h1 >= 0 && h2 >= 0) {
                if (s.size() < MAX_NAME_LEN) s.push_back(static_cast<char>((h1 << 4) | h2));
                pos_ += 2;
                continue;
            }
        }
        if (s.size() < MAX_NAME_LEN) s.push_back(static_cast<char>(c));
    }
    out = PdfObj::make_name(std::move(s));
    return true;
}

bool Parser::parse_literal_string(PdfObj& out) {
    if (pos_ >= size_ || data_[pos_] != '(') return false;
    ++pos_;
    std::string s;
    int parens = 1;
    constexpr size_t MAX_STR = 16 * 1024 * 1024;
    while (pos_ < size_ && parens > 0) {
        uint8_t c = data_[pos_++];
        if (c == '\\') {
            if (pos_ >= size_) break;
            uint8_t e = data_[pos_++];
            switch (e) {
            case 'n': if (s.size() < MAX_STR) s.push_back('\n'); break;
            case 'r': if (s.size() < MAX_STR) s.push_back('\r'); break;
            case 't': if (s.size() < MAX_STR) s.push_back('\t'); break;
            case 'b': if (s.size() < MAX_STR) s.push_back('\b'); break;
            case 'f': if (s.size() < MAX_STR) s.push_back('\f'); break;
            case '(': if (s.size() < MAX_STR) s.push_back('('); break;
            case ')': if (s.size() < MAX_STR) s.push_back(')'); break;
            case '\\': if (s.size() < MAX_STR) s.push_back('\\'); break;
            case '\r':
                if (pos_ < size_ && data_[pos_] == '\n') ++pos_;
                break;
            case '\n':
                break;
            default:
                if (e >= '0' && e <= '7') {
                    int val = e - '0';
                    for (int k = 0; k < 2 && pos_ < size_ && data_[pos_] >= '0' && data_[pos_] <= '7'; ++k) {
                        val = (val << 3) | (data_[pos_++] - '0');
                    }
                    if (s.size() < MAX_STR) s.push_back(static_cast<char>(val & 0xFF));
                } else {
                    if (s.size() < MAX_STR) s.push_back(static_cast<char>(e));
                }
                break;
            }
        } else if (c == '(') {
            ++parens;
            if (s.size() < MAX_STR) s.push_back('(');
        } else if (c == ')') {
            --parens;
            if (parens > 0 && s.size() < MAX_STR) s.push_back(')');
        } else if (c == '\r') {
            if (pos_ < size_ && data_[pos_] == '\n') ++pos_;
            if (s.size() < MAX_STR) s.push_back('\n');
        } else {
            if (s.size() < MAX_STR) s.push_back(static_cast<char>(c));
        }
    }
    out = PdfObj::make_string(std::move(s));
    return true;
}

bool Parser::parse_hex_string(PdfObj& out) {
    if (pos_ >= size_ || data_[pos_] != '<') return false;
    ++pos_;
    std::string s;
    int hi = -1;
    constexpr size_t MAX_STR = 16 * 1024 * 1024;
    while (pos_ < size_) {
        uint8_t c = data_[pos_++];
        if (c == '>') break;
        int v = -1;
        if (c >= '0' && c <= '9') v = c - '0';
        else if (c >= 'a' && c <= 'f') v = c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') v = c - 'A' + 10;
        if (v < 0) continue;
        if (hi < 0) hi = v;
        else {
            if (s.size() < MAX_STR) s.push_back(static_cast<char>((hi << 4) | v));
            hi = -1;
        }
    }
    if (hi >= 0 && s.size() < MAX_STR) s.push_back(static_cast<char>(hi << 4));
    out = PdfObj::make_string(std::move(s));
    return true;
}

bool Parser::parse_array(PdfObj& out, int depth) {
    if (depth > 64 || pos_ >= size_ || data_[pos_] != '[') return false;
    ++pos_;
    PdfArray arr;
    constexpr size_t MAX_ELEMS = 2'000'000;
    while (true) {
        skip_ws();
        if (pos_ >= size_) break;
        if (data_[pos_] == ']') { ++pos_; break; }
        PdfObj elem;
        if (!parse_obj(elem, depth + 1)) {
            // Skip bad token to avoid infinite loop
            if (pos_ < size_ && data_[pos_] != ']') ++pos_;
            else break;
            continue;
        }
        if (arr.size() < MAX_ELEMS) arr.push_back(std::move(elem));
    }
    out = PdfObj::make_array(std::move(arr));
    return true;
}

bool Parser::parse_dict(PdfObj& out, int depth) {
    if (depth > 64 || pos_ + 1 >= size_ || data_[pos_] != '<' || data_[pos_ + 1] != '<') return false;
    pos_ += 2;
    PdfDict dict;
    constexpr size_t MAX_ENTRIES = 500'000;
    while (true) {
        skip_ws();
        if (pos_ >= size_) break;
        if (pos_ + 1 < size_ && data_[pos_] == '>' && data_[pos_ + 1] == '>') {
            pos_ += 2;
            break;
        }
        PdfObj key;
        if (data_[pos_] != '/' || !parse_name(key)) {
            // Malformed dict key: skip until next '/' or '>>'
            ++pos_;
            continue;
        }
        skip_ws();
        if (pos_ + 1 < size_ && data_[pos_] == '>' && data_[pos_ + 1] == '>') {
            pos_ += 2;
            break;
        }
        PdfObj val;
        if (!parse_obj(val, depth + 1)) break;
        if (dict.size() < MAX_ENTRIES) {
            dict.emplace_back(std::move(key.sval), std::move(val));
        }
    }
    bool sorted = false;
    if (dict.size() > 32) {
        // Deduplicate (last value wins per ISO 32000-1 §7.3.7) and sort for O(log N) dict_get!
        std::vector<size_t> idx(dict.size());
        for (size_t i = 0; i < dict.size(); ++i) idx[i] = i;
        std::stable_sort(idx.begin(), idx.end(), [&](size_t a, size_t b) noexcept {
            return dict[a].first < dict[b].first;
        });
        PdfDict out_d;
        out_d.reserve(dict.size());
        for (size_t i = 0; i < idx.size(); ++i) {
            if (i + 1 < idx.size() && dict[idx[i]].first == dict[idx[i + 1]].first) continue;
            out_d.push_back(std::move(dict[idx[i]]));
        }
        dict = std::move(out_d);
        sorted = true;
    }
    out = PdfObj::make_dict(std::move(dict), sorted);
    return true;
}

bool Parser::parse_number_or_ref(PdfObj& out) {
    size_t start = pos_;
    bool is_real = false;
    if (pos_ < size_ && (data_[pos_] == '+' || data_[pos_] == '-')) ++pos_;
    size_t digits = 0;
    while (pos_ < size_ && data_[pos_] >= '0' && data_[pos_] <= '9') { ++pos_; ++digits; }
    if (pos_ < size_ && data_[pos_] == '.') {
        is_real = true;
        ++pos_;
        while (pos_ < size_ && data_[pos_] >= '0' && data_[pos_] <= '9') { ++pos_; ++digits; }
    }
    if (digits == 0) {
        pos_ = start;
        return false;
    }
    std::string_view sv(reinterpret_cast<const char*>(data_ + start), pos_ - start);

    if (!is_real) {
        // Parse int64 safely without UB
        int64_t ival = 0;
        auto [ptr, ec] = std::from_chars(sv.data(), sv.data() + sv.size(), ival);
        if (ec == std::errc()) {
            // Check if followed by "<gen> R" (indirect reference)
            if (ival > 0 && ival <= 20'000'000) {
                size_t saved = pos_;
                skip_ws();
                if (pos_ < size_ && data_[pos_] >= '0' && data_[pos_] <= '9') {
                    size_t gstart = pos_;
                    while (pos_ < size_ && data_[pos_] >= '0' && data_[pos_] <= '9') ++pos_;
                    int64_t gval = 0;
                    auto [gptr, gec] = std::from_chars(
                        reinterpret_cast<const char*>(data_ + gstart),
                        reinterpret_cast<const char*>(data_ + pos_), gval);
                    if (gec == std::errc() && gval >= 0 && gval <= 65535) {
                        skip_ws();
                        if (pos_ < size_ && data_[pos_] == 'R' &&
                            (pos_ + 1 >= size_ || is_ws(data_[pos_ + 1]) || is_delim(data_[pos_ + 1]))) {
                            ++pos_;
                            out = PdfObj::make_ref(static_cast<int>(ival), static_cast<int>(gval));
                            return true;
                        }
                    }
                }
                pos_ = saved;
            }
            out = PdfObj::make_int(ival);
            return true;
        }
        // Int overflow -> fallback to double
        is_real = true;
    }

    char tmp[128];
    size_t n = std::min(sv.size(), sizeof(tmp) - 1);
    std::memcpy(tmp, sv.data(), n);
    tmp[n] = '\0';
    char* endp = nullptr;
    double rval = std::strtod(tmp, &endp);
    if (!std::isfinite(rval)) rval = 0.0;
    out = PdfObj::make_real(rval);
    return true;
}

bool Parser::parse_obj(PdfObj& out, int depth) {
    if (depth > 64) return false;
    skip_ws();
    if (pos_ >= size_) return false;
    uint8_t c = data_[pos_];
    if (c == '/') return parse_name(out);
    if (c == '(') return parse_literal_string(out);
    if (c == '<') {
        if (pos_ + 1 < size_ && data_[pos_ + 1] == '<') return parse_dict(out, depth);
        return parse_hex_string(out);
    }
    if (c == '[') return parse_array(out, depth);
    if ((c >= '0' && c <= '9') || c == '+' || c == '-' || c == '.') {
        return parse_number_or_ref(out);
    }
    // Keywords: true, false, null
    size_t start = pos_;
    while (pos_ < size_ && !is_ws(data_[pos_]) && !is_delim(data_[pos_])) ++pos_;
    std::string_view kw(reinterpret_cast<const char*>(data_ + start), pos_ - start);
    if (kw == "true") { out = PdfObj::make_bool(true); return true; }
    if (kw == "false") { out = PdfObj::make_bool(false); return true; }
    if (kw == "null") { out = PdfObj::make_null(); return true; }
    pos_ = start;
    return false;
}

// ============================================================
// Document
// ============================================================

bool Document::open(const char* path, std::string& err) {
    if (!file_.open(path, err)) return false;
    if (file_.size() < 8) {
        err = "file too small to be a PDF";
        return false;
    }

    // Locate %PDF- header within first 1024 bytes
    const uint8_t* d = file_.data();
    size_t sz = file_.size();
    size_t search_lim = std::min<size_t>(sz, 1024);
    pdf_start_ = 0;
    bool found_hdr = false;
    for (size_t i = 0; i + 5 <= search_lim; ++i) {
        if (std::memcmp(d + i, "%PDF-", 5) == 0) {
            pdf_start_ = i;
            found_hdr = true;
            break;
        }
    }
    if (!found_hdr) {
        err = "missing %PDF- header";
        return false;
    }

    if (!load_xrefs(err)) {
        // Attempt repair scan
        repair_scan_xrefs();
        if (xref_empty()) {
            err = "failed to load xref table";
            return false;
        }
    }

    if (!setup_encryption()) {
        err = "failed to authenticate encrypted PDF";
        return false;
    }

    const PdfObj* root_ref = trailer_.dict_get("Root");
    if (!root_ref) {
        // Fallback: search for /Type /Catalog in xref
        auto check_catalog = [&](int num, const XRefEntry& ent) -> bool {
            if (ent.type == 1) {
                PdfObj o = get_object(num, 0);
                if (auto* t = o.dict_get("Type"); t && t->is_name() && t->sval == "Catalog") {
                    catalog_ = std::move(o);
                    return true;
                }
            }
            return false;
        };
        for (size_t num = 0; num < xref_vec_.size(); ++num) {
            if (xref_vec_[num].type == 1 && check_catalog(static_cast<int>(num), xref_vec_[num])) break;
        }
        if (!catalog_.is_dict()) {
            for (const auto& [num, ent] : xref_overflow_) {
                if (check_catalog(num, ent)) break;
            }
        }
    } else {
        catalog_ = resolve(*root_ref);
    }

    // If xref offsets were corrupt/shifted so /Root didn't resolve, fall back to full object scan!
    if (!catalog_.is_dict()) {
        obj_cache_.clear();
        repair_scan_xrefs();
        if (!sec_.encrypted) setup_encryption();
        const PdfObj* r2 = trailer_.dict_get("Root");
        if (r2) catalog_ = resolve(*r2);
        if (!catalog_.is_dict()) {
            for (size_t num = 0; num < xref_vec_.size(); ++num) {
                if (xref_vec_[num].type == 1 || xref_vec_[num].type == 2) {
                    PdfObj o = get_object(static_cast<int>(num), 0);
                    if (auto* t = o.dict_get("Type"); t && t->is_name() && t->sval == "Catalog") {
                        catalog_ = std::move(o);
                        break;
                    }
                }
            }
        }
    }

    if (!catalog_.is_dict()) {
        err = "missing or invalid /Root catalog";
        return false;
    }

    init_oc_properties();

    const PdfObj* pages_ref = catalog_.dict_get("Pages");
    if (!pages_ref) {
        err = "missing /Pages in catalog";
        return false;
    }
    pages_root_ = resolve(*pages_ref);
    if (!pages_root_.is_dict()) {
        err = "invalid /Pages root";
        return false;
    }

    // Read /Count directly for O(1) open even on 1,000,000-page trees!
    if (auto* cnt = pages_root_.dict_get("Count")) {
        PdfObj rc = resolve(*cnt);
        int64_t c = rc.as_int(0);
        if (c > 0 && c <= 10'000'000) {
            page_count_ = static_cast<int>(c);
        }
    }
    if (page_count_ <= 0) {
        // Fallback: count leaf pages iteratively (with cap)
        std::vector<PdfObj> stack;
        std::unordered_set<int> vis;
        stack.push_back(pages_root_);
        int count = 0;
        while (!stack.empty() && count < 100000) {
            PdfObj cur = std::move(stack.back());
            stack.pop_back();
            if (cur.is_ref()) {
                if (!vis.insert(cur.refval.num).second) continue;
                cur = resolve(cur);
            }
            if (!cur.is_dict()) continue;
            auto* typ = cur.dict_get("Type");
            if (typ && typ->is_name() && typ->sval == "Page") {
                ++count;
            } else if (auto* kids = cur.dict_get("Kids")) {
                PdfObj ka = resolve(*kids);
                if (ka.is_array()) {
                    for (auto it = ka.arr->rbegin(); it != ka.arr->rend(); ++it) {
                        stack.push_back(*it);
                    }
                }
            }
        }
        page_count_ = count;
    }
    if (page_count_ <= 0) {
        err = "document has 0 pages";
        return false;
    }
    return true;
}

bool Document::load_xrefs(std::string& err) {
    const uint8_t* d = file_.data();
    size_t sz = file_.size();
    size_t scan_start = sz > 65536 ? sz - 65536 : 0;

    // Find last occurrence of "startxref"
    size_t sxref_pos = std::string::npos;
    for (size_t i = sz; i >= scan_start + 9; --i) {
        if (std::memcmp(d + i - 9, "startxref", 9) == 0) {
            sxref_pos = i - 9;
            break;
        }
        if (i == scan_start + 9) break;
    }
    if (sxref_pos == std::string::npos) {
        err = "startxref not found";
        return false;
    }
    Parser p(d, sz, sxref_pos + 9);
    PdfObj off_obj;
    if (!p.parse_obj(off_obj) || !off_obj.is_int() || off_obj.ival < 0) {
        err = "invalid startxref offset";
        return false;
    }
    size_t offset = static_cast<size_t>(off_obj.ival) + pdf_start_;
    if (offset >= sz) {
        err = "startxref offset out of range";
        return false;
    }
    std::unordered_set<size_t> visited;
    return parse_xref_at(offset, trailer_, visited);
}

bool Document::parse_xref_at(size_t offset, PdfObj& out_trailer, std::unordered_set<size_t>& visited) {
    if (offset >= file_.size() || !visited.insert(offset).second) return false;
    if (visited.size() > 256) return false;

    const uint8_t* d = file_.data();
    size_t sz = file_.size();
    Parser p(d, sz, offset);
    p.skip_ws();
    if (p.eof()) return false;

    PdfObj tr;
    std::vector<int> deferred_free;
    if (p.pos() + 4 <= sz && std::memcmp(d + p.pos(), "xref", 4) == 0 &&
        (p.pos() + 4 == sz || d[p.pos() + 4] <= ' ')) {
        size_t pos = p.pos() + 4;
        if (!parse_xref_table(pos, tr, &deferred_free)) return false;
    } else {
        if (!parse_xref_stream(offset, tr)) return false;
    }

    if (tr.is_dict()) {
        if (out_trailer.is_null()) {
            out_trailer = tr;
        } else if (out_trailer.is_dict() && out_trailer.dict && tr.dict) {
            // Backfill essential keys (/Root, /Encrypt, /ID) from /Prev trailers if omitted in incremental updates
            for (const char* k : {"Root", "Encrypt", "ID"}) {
                if (!out_trailer.dict_get(k)) {
                    if (const PdfObj* v = tr.dict_get(k)) {
                        out_trailer.dict->emplace_back(k, *v);
                        out_trailer.dict_sorted = false;
                    }
                }
            }
        }
    }

    // Hybrid xref: /XRefStm (ISO 32000-1 §7.5.8.4: takes precedence over free 'f' entries in the same classical table!)
    if (auto* xstm = tr.dict_get("XRefStm"); xstm && xstm->is_int() && xstm->ival >= 0) {
        size_t xoff = static_cast<size_t>(xstm->ival) + pdf_start_;
        parse_xref_at(xoff, out_trailer, visited);
    }

    // Apply classical free ('f') entries now so they mask older /Prev revisions but not this revision's /XRefStm
    for (int fnum : deferred_free) {
        XRefEntry e;
        e.type = 0;
        xref_insert_if_absent(fnum, e);
    }

    // Incremental update chain: /Prev
    if (auto* prev = tr.dict_get("Prev"); prev && prev->is_int() && prev->ival >= 0) {
        size_t poff = static_cast<size_t>(prev->ival) + pdf_start_;
        parse_xref_at(poff, out_trailer, visited);
    }
    return true;
}

bool Document::parse_xref_table(size_t& pos, PdfObj& out_trailer, std::vector<int>* deferred_free) {
    const uint8_t* d = file_.data();
    size_t sz = file_.size();
    Parser p(d, sz, pos);

    while (true) {
        p.skip_ws();
        if (p.eof()) return false;
        if (p.match_keyword("trailer")) {
            return p.parse_obj(out_trailer);
        }
        PdfObj first_obj, count_obj;
        if (!p.parse_obj(first_obj) || !first_obj.is_int() ||
            !p.parse_obj(count_obj) || !count_obj.is_int()) {
            return false;
        }
        int64_t first = first_obj.ival;
        int64_t count = count_obj.ival;
        if (first < 0 || count < 0 || count > 20'000'000) return false;
        // Sanity check: each xref entry is ~20 bytes
        if (static_cast<uint64_t>(count) * 16ULL > sz) return false;

        if (first <= XREF_VEC_LIMIT && count <= XREF_VEC_LIMIT - first) {
            int64_t end_id = first + count;
            bool sparse_bomb = (end_id > 100'000 && static_cast<uint64_t>(end_id) > sz / 4ULL + 65536ULL);
            if (!sparse_bomb && end_id > 0 && static_cast<size_t>(end_id) > xref_vec_.size()) {
                xref_vec_.resize(static_cast<size_t>(end_id));
            }
        }

        size_t pos_cur = p.pos();
        for (int64_t i = 0; i < count; ++i) {
            while (pos_cur < sz && d[pos_cur] <= ' ') ++pos_cur;
            if (pos_cur + 18 > sz) return false;
            // Fast 20-byte fixed-width xref entry parser (zero heap allocs!)
            if (pos_cur + 18 <= sz && d[pos_cur + 10] == ' ' && d[pos_cur + 16] == ' ' &&
                (d[pos_cur + 17] == 'n' || d[pos_cur + 17] == 'f')) {
                uint64_t off_val = 0;
                uint32_t gen_val = 0;
                bool ok_digits = true;
                for (int k = 0; k < 10; ++k) {
                    uint8_t c = d[pos_cur + k];
                    if (c < '0' || c > '9') { ok_digits = false; break; }
                    off_val = off_val * 10 + static_cast<uint64_t>(c - '0');
                }
                if (ok_digits) {
                    for (int k = 11; k < 16; ++k) {
                        uint8_t c = d[pos_cur + k];
                        if (c < '0' || c > '9') { ok_digits = false; break; }
                        gen_val = gen_val * 10 + static_cast<uint32_t>(c - '0');
                    }
                }
                if (ok_digits) {
                    uint8_t flag_c = d[pos_cur + 17];
                    pos_cur += 18;
                    int obj_num = static_cast<int>(first + i);
                    if (flag_c == 'n' && off_val > 0) {
                        XRefEntry e;
                        e.type = 1;
                        e.field1 = off_val + pdf_start_;
                        e.field2 = gen_val;
                        xref_insert_if_absent(obj_num, e);
                    } else if (flag_c == 'f') {
                        if (deferred_free) deferred_free->push_back(obj_num);
                        else { XRefEntry e; e.type = 0; xref_insert_if_absent(obj_num, e); }
                    }
                    continue;
                }
            }
            // Fallback for non-standard spacing
            p.set_pos(pos_cur);
            p.skip_ws();
            if (p.pos() + 14 > sz) return false;
            PdfObj off_o, gen_o;
            if (!p.parse_obj(off_o) || !off_o.is_int() ||
                !p.parse_obj(gen_o) || !gen_o.is_int()) {
                return false;
            }
            std::string flag = p.parse_token();
            pos_cur = p.pos();
            int obj_num = static_cast<int>(first + i);
            if (flag == "n" && off_o.ival > 0) {
                XRefEntry e;
                e.type = 1;
                e.field1 = static_cast<uint64_t>(off_o.ival) + pdf_start_;
                e.field2 = static_cast<uint32_t>(gen_o.ival);
                xref_insert_if_absent(obj_num, e);
            } else if (flag == "f") {
                if (deferred_free) {
                    deferred_free->push_back(obj_num);
                } else {
                    XRefEntry e;
                    e.type = 0;
                    xref_insert_if_absent(obj_num, e);
                }
            }
        }
        p.set_pos(pos_cur);
    }
}

bool Document::parse_xref_stream(size_t offset, PdfObj& out_trailer) {
    PdfObj obj = parse_indirect_at(offset, -1, -1, false);
    if (!obj.is_stream()) return false;
    const PdfStream& st = *obj.stream;
    out_trailer = PdfObj::make_dict(st.dict, st.dict_sorted);

    auto* w_obj = out_trailer.dict_get("W");
    if (!w_obj || !w_obj->is_array() || w_obj->arr->size() != 3) return false;
    int w0 = static_cast<int>((*w_obj->arr)[0].as_int(0));
    int w1 = static_cast<int>((*w_obj->arr)[1].as_int(0));
    int w2 = static_cast<int>((*w_obj->arr)[2].as_int(0));
    if (w0 < 0 || w1 < 0 || w2 < 0 || w0 > 8 || w1 > 8 || w2 > 8) return false;
    size_t entry_size = static_cast<size_t>(w0 + w1 + w2);
    if (entry_size == 0) return false;

    auto dec = decode_stream(st, false, 128ULL * 1024 * 1024);
    if (!dec.ok) return false;

    int64_t size_val = 0;
    if (auto* sz_o = out_trailer.dict_get("Size")) size_val = sz_o->as_int(0);

    std::vector<std::pair<int64_t, int64_t>> ranges;
    if (auto* idx_o = out_trailer.dict_get("Index"); idx_o && idx_o->is_array()) {
        for (size_t i = 0; i + 1 < idx_o->arr->size(); i += 2) {
            int64_t start = (*idx_o->arr)[i].as_int(-1);
            int64_t cnt = (*idx_o->arr)[i + 1].as_int(-1);
            if (start < 0 || cnt < 0 || cnt > 20'000'000) return false;
            ranges.emplace_back(start, cnt);
        }
    } else if (size_val > 0 && size_val <= 20'000'000) {
        ranges.emplace_back(0, size_val);
    }

    auto read_be = [&](const uint8_t* ptr, int bytes) -> uint64_t {
        uint64_t v = 0;
        for (int b = 0; b < bytes; ++b) v = (v << 8) | ptr[b];
        return v;
    };

    // Pre-size flat xref_vec_ once to avoid repeated reallocations on 2M-object PDFs!
    int64_t max_obj = 0;
    for (auto [start, cnt] : ranges) {
        if (start >= 0 && cnt >= 0 && start <= XREF_VEC_LIMIT && cnt <= XREF_VEC_LIMIT - start) {
            int64_t end_id = start + cnt;
            if (end_id > max_obj) max_obj = end_id;
        }
    }
    bool sparse_bomb = (max_obj > 100'000 && static_cast<uint64_t>(max_obj) > file_.size() / 2ULL + 65536ULL);
    if (!sparse_bomb && max_obj > 0 && max_obj <= XREF_VEC_LIMIT && static_cast<size_t>(max_obj) > xref_vec_.size()) {
        xref_vec_.resize(static_cast<size_t>(max_obj));
    }

    size_t pos = 0;
    for (auto [start, cnt] : ranges) {
        // Guard against /Index claiming more entries than stream has
        size_t max_in_stream = (dec.data.size() - pos) / entry_size;
        int64_t actual = std::min<int64_t>(cnt, static_cast<int64_t>(max_in_stream));
        for (int64_t i = 0; i < actual; ++i) {
            const uint8_t* row = dec.data.data() + pos;
            pos += entry_size;
            uint64_t f0 = (w0 > 0) ? read_be(row, w0) : 1ULL;
            uint64_t f1 = (w1 > 0) ? read_be(row + w0, w1) : 0ULL;
            uint64_t f2 = (w2 > 0) ? read_be(row + w0 + w1, w2) : 0ULL;
            int obj_num = static_cast<int>(start + i);
            XRefEntry e;
            e.type = static_cast<uint8_t>(f0);
            e.field1 = (e.type == 1) ? (f1 + pdf_start_) : f1;
            e.field2 = static_cast<uint32_t>(f2);
            xref_insert_if_absent(obj_num, e);
        }
    }
    return true;
}

void Document::repair_scan_xrefs() {
    const uint8_t* d = file_.data();
    size_t sz = file_.size();
    // Bounded scan for "N G obj", classical "trailer", PDF 1.5+ /Type /XRef, and /Type /ObjStm!
    size_t scan_lim = std::min<size_t>(sz, 64ULL * 1024 * 1024);
    std::vector<int> found_objstms;
    auto merge_trailer_dict = [&](const PdfObj& tr) {
        if (!tr.is_dict() || !tr.dict) return;
        if (!trailer_.is_dict()) {
            trailer_ = tr;
            return;
        }
        for (const auto& [k, v] : *tr.dict) {
            bool replaced = false;
            for (auto& [ek, ev] : *trailer_.dict) {
                if (ek == k) { ev = v; replaced = true; break; }
            }
            if (!replaced) {
                trailer_.dict->emplace_back(k, v);
                trailer_.dict_sorted = false;
            }
        }
    };
    bool no_more_endstream = false;
    for (size_t i = pdf_start_; i + 6 < scan_lim; ++i) {
        if (i == pdf_start_ || d[i - 1] == '\n' || d[i - 1] == '\r' || d[i - 1] == ' ') {
            if (d[i] >= '1' && d[i] <= '9') {
                Parser p(d, sz, i);
                PdfObj n_o, g_o;
                if (p.parse_obj(n_o) && n_o.is_int() && n_o.ival > 0 && n_o.ival < 5'000'000 &&
                    p.parse_obj(g_o) && g_o.is_int() && g_o.ival >= 0 && g_o.ival < 65536 &&
                    p.match_keyword("obj")) {
                    int onum = static_cast<int>(n_o.ival);
                    XRefEntry e;
                    e.type = 1;
                    e.field1 = i;
                    e.field2 = static_cast<uint32_t>(g_o.ival);
                    xref_set(onum, e);
                    // Peek dict header for /Type /XRef, /Type /ObjStm, AND skip stream..endstream bodies!
                    p.skip_ws();
                    if (p.pos() + 1 < sz && d[p.pos()] == '<' && d[p.pos() + 1] == '<') {
                        PdfObj hdr;
                        if (p.parse_obj(hdr) && hdr.is_dict()) {
                            if (const PdfObj* tp = hdr.dict_get("Type"); tp && tp->is_name()) {
                                if (tp->sval == "XRef") {
                                    merge_trailer_dict(hdr);
                                } else if (tp->sval == "ObjStm" && found_objstms.size() < 4096) {
                                    found_objstms.push_back(onum);
                                }
                            }
                            if (p.match_keyword("stream")) {
                                size_t sp = p.pos();
                                if (sp < sz && d[sp] == '\r') { ++sp; if (sp < sz && d[sp] == '\n') ++sp; }
                                else if (sp < sz && d[sp] == '\n') { ++sp; }
                                bool jumped = false;
                                if (const PdfObj* lo = hdr.dict_get("Length"); lo && lo->is_int() && lo->ival >= 0) {
                                    size_t end_pos = sp + static_cast<size_t>(lo->ival);
                                    if (end_pos <= scan_lim) {
                                        // Verify endstream nearby
                                        size_t chk_lim = std::min(sz, end_pos + 32);
                                        for (size_t k = end_pos; k + 9 <= chk_lim; ++k) {
                                            if (std::memcmp(d + k, "endstream", 9) == 0) {
                                                i = k + 8;
                                                jumped = true;
                                                break;
                                            }
                                        }
                                    }
                                }
                                if (!jumped && !no_more_endstream) {
                                    // Linear scan to endstream (prevents false obj hits inside binary stream payloads!)
                                    for (size_t k = sp; k + 9 <= scan_lim; ++k) {
                                        if (d[k] == 'e' && std::memcmp(d + k, "endstream", 9) == 0) {
                                            i = k + 8;
                                            jumped = true;
                                            break;
                                        }
                                    }
                                    if (!jumped) no_more_endstream = true;
                                }
                            }
                        }
                    }
                }
            } else if (d[i] == 't' && i + 8 < scan_lim && std::memcmp(d + i, "trailer", 7) == 0 &&
                       (d[i + 7] <= ' ' || d[i + 7] == '<')) {
                Parser p(d, sz, i + 7);
                p.skip_ws();
                if (p.pos() + 1 < sz && d[p.pos()] == '<' && d[p.pos() + 1] == '<') {
                    PdfObj tr;
                    if (p.parse_obj(tr) && tr.is_dict()) merge_trailer_dict(tr);
                }
            }
        }
    }
    // Index compressed objects inside any recovered /ObjStm streams (without overwriting direct type-1 objects)
    for (int snum : found_objstms) {
        const XRefEntry* ep = xref_find(snum);
        if (!ep || ep->type != 1) continue;
        PdfObj stm_obj = parse_indirect_at(static_cast<size_t>(ep->field1), snum, 0, false);
        if (!stm_obj.is_stream()) continue;
        int64_t n = dict_get_resolved(stm_obj, "N").as_int(0);
        int64_t first = dict_get_resolved(stm_obj, "First").as_int(0);
        if (n <= 0 || n > 100'000 || first < 0) continue;
        auto dec = decode_stream(*stm_obj.stream, false, 16ULL * 1024 * 1024);
        if (!dec.ok || static_cast<size_t>(first) > dec.data.size()) continue;
        Parser hp(dec.data.data(), static_cast<size_t>(first), 0);
        for (int64_t idx = 0; idx < n; ++idx) {
            PdfObj num_o, off_o;
            if (!hp.parse_obj(num_o) || !num_o.is_int() || !hp.parse_obj(off_o) || !off_o.is_int()) break;
            if (num_o.ival > 0 && num_o.ival < 5'000'000) {
                XRefEntry ce;
                ce.type = 2;
                ce.field1 = static_cast<uint64_t>(snum);
                ce.field2 = static_cast<uint32_t>(idx);
                xref_insert_if_absent(static_cast<int>(num_o.ival), ce);
            }
        }
    }
}

bool Document::setup_encryption() {
    const PdfObj* enc_ref = trailer_.dict_get("Encrypt");
    if (!enc_ref || enc_ref->is_null()) return true;

    // Resolve encrypt dict WITHOUT decrypting it
    PdfObj enc = resolve(*enc_ref);
    if (!enc.is_dict()) return true;

    auto* flt = enc.dict_get("Filter");
    if (flt && flt->is_name() && flt->sval != "Standard") return false;

    sec_.encrypted = true;
    sec_.V = static_cast<int>(dict_get_resolved(enc, "V").as_int(0));
    sec_.R = static_cast<int>(dict_get_resolved(enc, "R").as_int(2));
    sec_.P = static_cast<int32_t>(dict_get_resolved(enc, "P").as_int(0));
    int length_bits = static_cast<int>(dict_get_resolved(enc, "Length").as_int(40));
    if (sec_.V == 1) length_bits = 40;
    else if (sec_.V == 5) length_bits = 256;
    sec_.key_len = std::clamp(length_bits / 8, 5, 32);

    if (auto* em = enc.dict_get("EncryptMetadata"); em && em->is_bool()) {
        sec_.encrypt_metadata = em->bval;
    }

    auto copy_str = [&](std::string_view k, std::vector<uint8_t>& dst) {
        PdfObj o = dict_get_resolved(enc, k);
        if (o.is_string()) dst.assign(o.sval.begin(), o.sval.end());
    };
    copy_str("O", sec_.O);
    copy_str("U", sec_.U);
    copy_str("OE", sec_.OE);
    copy_str("UE", sec_.UE);

    if (auto* id_obj = trailer_.dict_get("ID")) {
        PdfObj id_arr = resolve(*id_obj);
        if (id_arr.is_array() && !id_arr.arr->empty() && (*id_arr.arr)[0].is_string()) {
            const auto& s = (*id_arr.arr)[0].sval;
            sec_.file_id0.assign(s.begin(), s.end());
        }
    }

    auto resolve_cf = [&](std::string_view cf_name) -> crypt::CryptMethod {
        if (cf_name == "Identity") return crypt::CryptMethod::None;
        PdfObj cfs = dict_get_resolved(enc, "CF");
        if (cfs.is_dict()) {
            PdfObj cf = dict_get_resolved(cfs, cf_name);
            if (cf.is_dict()) {
                PdfObj cfm = dict_get_resolved(cf, "CFM");
                if (cfm.is_name()) {
                    if (cfm.sval == "None") return crypt::CryptMethod::None;
                    if (cfm.sval == "V2") return crypt::CryptMethod::RC4;
                    if (cfm.sval == "AESV2") return crypt::CryptMethod::AES128;
                    if (cfm.sval == "AESV3") return crypt::CryptMethod::AES256;
                }
            }
        }
        if (sec_.V == 5) return crypt::CryptMethod::AES256;
        if (sec_.V == 4) return crypt::CryptMethod::AES128;
        return crypt::CryptMethod::RC4;
    };

    if (sec_.V <= 3) {
        sec_.stm_method = crypt::CryptMethod::RC4;
        sec_.str_method = crypt::CryptMethod::RC4;
    } else {
        PdfObj stmf = dict_get_resolved(enc, "StmF");
        PdfObj strf = dict_get_resolved(enc, "StrF");
        sec_.stm_method = stmf.is_name() ? resolve_cf(stmf.sval) : crypt::CryptMethod::None;
        sec_.str_method = strf.is_name() ? resolve_cf(strf.sval) : crypt::CryptMethod::None;
    }

    // Clear object cache populated before encryption setup
    obj_cache_.clear();
    return sec_.authenticate("");
}

void Document::init_oc_properties() {
    PdfObj ocprops = dict_get_resolved(catalog_, "OCProperties");
    if (!ocprops.is_dict()) return;
    PdfObj d = dict_get_resolved(ocprops, "D");
    if (!d.is_dict()) return;

    PdfObj base = dict_get_resolved(d, "BaseState");
    if (base.is_name() && base.sval == "OFF") ocg_base_on_ = false;
    else ocg_base_on_ = true;

    std::unordered_set<int> on_set;
    if (auto* on_arr = d.dict_get("ON")) {
        PdfObj ra = resolve(*on_arr);
        if (ra.is_array()) {
            for (const auto& it : *ra.arr) {
                if (it.is_ref()) on_set.insert(it.refval.num);
            }
        }
    }
    if (!ocg_base_on_) {
        if (auto* all = ocprops.dict_get("OCGs")) {
            PdfObj ra = resolve(*all);
            if (ra.is_array()) {
                for (const auto& it : *ra.arr) {
                    if (it.is_ref() && !on_set.contains(it.refval.num)) ocg_off_.insert(it.refval.num);
                }
            }
        }
    }
    if (auto* off_arr = d.dict_get("OFF")) {
        PdfObj ra = resolve(*off_arr);
        if (ra.is_array()) {
            for (const auto& it : *ra.arr) {
                if (it.is_ref()) ocg_off_.insert(it.refval.num);
            }
        }
    }
}

bool Document::is_ocg_visible(const PdfObj& oc_obj) {
    if (oc_obj.is_null()) return true;
    int ref_num = oc_obj.is_ref() ? oc_obj.refval.num : -1;
    if (ref_num > 0) {
        uintptr_t rkey = (static_cast<uintptr_t>(ref_num) << 1) | 1ULL;
        if (auto it = ocg_vis_cache_.find(rkey); it != ocg_vis_cache_.end()) return it->second;
    }
    PdfObj resolved = resolve(oc_obj);
    if (!resolved.is_dict()) return true;
    uintptr_t ckey = (ref_num > 0)
        ? ((static_cast<uintptr_t>(ref_num) << 1) | 1ULL)
        : (reinterpret_cast<uintptr_t>(resolved.dict.get()) & ~uintptr_t(1));
    if (ckey != 0) {
        if (auto it = ocg_vis_cache_.find(ckey); it != ocg_vis_cache_.end()) return it->second;
    }
    auto store_ocg = [&](bool v) -> bool {
        if (ckey != 0 && ocg_vis_cache_.size() < 4096) ocg_vis_cache_[ckey] = v;
        return v;
    };

    PdfObj typ = dict_get_resolved(resolved, "Type");
    if (typ.is_name() && typ.sval == "OCMD") {
        // ISO 32000 §8.11.2.2: Visibility Expression (/VE) takes precedence over /OCGs and /P!
        if (const PdfObj* ve_raw = resolved.dict_get("VE")) {
            PdfObj ve = resolve(*ve_raw);
            if (ve.is_array() && !ve.arr->empty()) {
                int budget = 16384;
                std::function<std::optional<bool>(const PdfObj&, int)> eval_ve =
                    [&](const PdfObj& node, int d) -> std::optional<bool> {
                    if (d > 32 || --budget <= 0) return std::nullopt;
                    if (node.is_ref()) {
                        PdfObj r = resolve(node);
                        if (r.is_array()) return eval_ve(r, d + 1);
                        if (r.is_dict()) return !ocg_off_.contains(node.refval.num);
                        return std::nullopt;
                    }
                    if (!node.is_array() || node.arr->empty()) return std::nullopt;
                    PdfObj op = resolve((*node.arr)[0]);
                    if (!op.is_name()) return std::nullopt;
                    if (op.sval == "Not") {
                        if (node.arr->size() != 2) return std::nullopt;
                        auto v = eval_ve((*node.arr)[1], d + 1);
                        return v ? std::optional<bool>(!*v) : std::nullopt;
                    } else if (op.sval == "And") {
                        bool res = true;
                        for (size_t i = 1; i < node.arr->size(); ++i) {
                            auto v = eval_ve((*node.arr)[i], d + 1);
                            if (v && !*v) res = false;
                        }
                        return res;
                    } else if (op.sval == "Or") {
                        bool res = false;
                        bool any = false;
                        for (size_t i = 1; i < node.arr->size(); ++i) {
                            auto v = eval_ve((*node.arr)[i], d + 1);
                            if (v) { any = true; if (*v) res = true; }
                        }
                        return any ? std::optional<bool>(res) : std::nullopt;
                    }
                    return std::nullopt;
                };
                auto res = eval_ve(ve, 0);
                if (res.has_value()) return store_ocg(*res);
            }
        }
        // Optional Content Membership Dictionary
        PdfObj p_obj = dict_get_resolved(resolved, "P");
        std::string policy = p_obj.is_name() ? p_obj.sval : "AnyOn";
        const PdfObj* ocgs_raw = resolved.dict_get("OCGs");
        if (!ocgs_raw) return true;
        std::vector<bool> states;
        if (ocgs_raw->is_ref()) {
            PdfObj maybe_arr = resolve(*ocgs_raw);
            if (maybe_arr.is_array()) {
                for (const auto& it : *maybe_arr.arr) {
                    if (it.is_ref()) states.push_back(!ocg_off_.contains(it.refval.num));
                }
            } else {
                states.push_back(!ocg_off_.contains(ocgs_raw->refval.num));
            }
        } else if (ocgs_raw->is_array()) {
            for (const auto& it : *ocgs_raw->arr) {
                if (it.is_ref()) states.push_back(!ocg_off_.contains(it.refval.num));
            }
        }
        if (states.empty()) return true;
        if (policy == "AllOn") {
            for (bool s : states) if (!s) return false;
            return true;
        } else if (policy == "AnyOn") {
            for (bool s : states) if (s) return true;
            return false;
        } else if (policy == "AnyOff") {
            for (bool s : states) if (!s) return true;
            return false;
        } else if (policy == "AllOff") {
            for (bool s : states) if (s) return false;
            return true;
        }
        return true;
    }

    // Regular OCG
    if (ref_num >= 0) return !ocg_off_.contains(ref_num);
    return true;
}

void Document::decrypt_obj_strings(PdfObj& obj, int obj_num, int gen_num) {
    if (!sec_.encrypted || sec_.str_method == crypt::CryptMethod::None) return;
    if (obj.is_string()) {
        std::span<const uint8_t> sp(reinterpret_cast<const uint8_t*>(obj.sval.data()), obj.sval.size());
        auto dec = sec_.decrypt_bytes(sp, obj_num, gen_num, sec_.str_method);
        obj.sval.assign(reinterpret_cast<const char*>(dec.data()), dec.size());
    } else if (obj.is_array()) {
        for (auto& el : *obj.arr) decrypt_obj_strings(el, obj_num, gen_num);
    } else if (obj.is_dict()) {
        for (auto& kv : *obj.dict) decrypt_obj_strings(kv.second, obj_num, gen_num);
    }
}

PdfObj Document::parse_indirect_at(size_t offset, int expected_num, int expected_gen, bool decrypt_strings) {
    if (offset >= file_.size()) return PdfObj::make_null();
    const uint8_t* d = file_.data();
    size_t sz = file_.size();
    Parser p(d, sz, offset);

    PdfObj n_o, g_o;
    if (!p.parse_obj(n_o) || !n_o.is_int() || !p.parse_obj(g_o) || !g_o.is_int()) {
        return PdfObj::make_null();
    }
    if (!p.match_keyword("obj")) return PdfObj::make_null();

    int obj_num = static_cast<int>(n_o.ival);
    int gen_num = static_cast<int>(g_o.ival);
    if (expected_num > 0 && obj_num != expected_num) return PdfObj::make_null();
    (void)expected_gen;

    PdfObj val;
    if (!p.parse_obj(val)) return PdfObj::make_null();

    // Check if followed by "stream"
    if (val.is_dict() && p.match_keyword("stream")) {
        size_t pos = p.pos();
        // Skip single EOL (\r\n or \n)
        if (pos < sz && d[pos] == '\r') {
            ++pos;
            if (pos < sz && d[pos] == '\n') ++pos;
        } else if (pos < sz && d[pos] == '\n') {
            ++pos;
        }
        size_t stream_start = pos;
        size_t stream_len = 0;
        bool have_len = false;

        if (const PdfObj* len_o = val.dict_get("Length")) {
            PdfObj rlen;
            if (!len_o->is_ref()) {
                rlen = *len_o;
            } else if (length_depth_ < 2) {
                ++length_depth_;
                rlen = resolve(*len_o);
                --length_depth_;
            }
            if (rlen.is_int() && rlen.ival >= 0) {
                uint64_t lv = static_cast<uint64_t>(rlen.ival);
                if (stream_start + lv <= sz) {
                    stream_len = static_cast<size_t>(lv);
                    have_len = true;
                }
            }
        }
        if (!have_len) {
            // Search for "endstream" (bounded)
            size_t search_end = std::min<size_t>(sz, stream_start + 64ULL * 1024 * 1024);
            for (size_t i = stream_start; i + 9 <= search_end; ++i) {
                if (std::memcmp(d + i, "endstream", 9) == 0) {
                    size_t endp = i;
                    if (endp > stream_start && d[endp - 1] == '\n') --endp;
                    if (endp > stream_start && d[endp - 1] == '\r') --endp;
                    stream_len = endp - stream_start;
                    break;
                }
            }
        }

        auto st = std::make_shared<PdfStream>();
        st->dict = std::move(*val.dict);
        st->dict_sorted = val.dict_sorted;
        st->file_offset = stream_start;
        st->raw_length = stream_len;
        st->obj_num = obj_num;
        st->gen_num = gen_num;
        if (decrypt_strings) {
            for (auto& kv : st->dict) decrypt_obj_strings(kv.second, obj_num, gen_num);
        }
        return PdfObj::make_stream(std::move(st));
    }

    if (decrypt_strings) {
        decrypt_obj_strings(val, obj_num, gen_num);
    }
    return val;
}

std::shared_ptr<Document::CachedObjStm> Document::load_objstm(int objstm_num) {
    if (auto it = objstm_cache_.find(objstm_num); it != objstm_cache_.end()) {
        return it->second;
    }
    PdfObj stm_obj = get_object(objstm_num, 0);
    if (!stm_obj.is_stream()) return nullptr;
    const PdfStream& st = *stm_obj.stream;

    int64_t n = 0, first = 0;
    if (auto* no = stm_obj.dict_get("N")) n = resolve(*no).as_int(0);
    if (auto* fo = stm_obj.dict_get("First")) first = resolve(*fo).as_int(0);
    if (n <= 0 || n > 1'000'000 || first < 0) return nullptr;

    auto dec = decode_stream(st, false, 64ULL * 1024 * 1024);
    if (!dec.ok || static_cast<size_t>(first) > dec.data.size()) return nullptr;

    auto cached = std::make_shared<CachedObjStm>();
    cached->obj_num = objstm_num;
    cached->data = std::move(dec.data);
    cached->first = static_cast<size_t>(first);
    cached->index.reserve(static_cast<size_t>(n));

    // Fast ASCII integer-pair scanner for ObjStm header index (20x faster than Parser::parse_obj!)
    const uint8_t* hd = cached->data.data();
    size_t hlim = cached->first;
    size_t hp = 0;
    auto read_uint = [&](size_t& v) -> bool {
        while (hp < hlim && (hd[hp] <= ' ')) ++hp;
        if (hp >= hlim || hd[hp] < '0' || hd[hp] > '9') return false;
        size_t acc = 0;
        while (hp < hlim && hd[hp] >= '0' && hd[hp] <= '9') {
            acc = acc * 10 + static_cast<size_t>(hd[hp] - '0');
            ++hp;
        }
        v = acc;
        return true;
    };
    for (int64_t i = 0; i < n; ++i) {
        size_t onum = 0, rel = 0;
        if (!read_uint(onum) || !read_uint(rel)) break;
        cached->index.emplace_back(static_cast<int>(onum), rel);
    }

    if (objstm_cache_.size() >= MAX_OBJSTM_CACHE && !objstm_lru_.empty()) {
        int evict = objstm_lru_.front();
        objstm_lru_.pop_front();
        objstm_cache_.erase(evict);
    }
    objstm_cache_.emplace(objstm_num, cached);
    objstm_lru_.push_back(objstm_num);
    return cached;
}

PdfObj Document::get_object(int obj_num, int gen_num) {
    if (obj_num <= 0) return PdfObj::make_null();
    if (auto it = obj_cache_.find(obj_num); it != obj_cache_.end()) {
        return it->second;
    }
    if (!resolving_.insert(obj_num).second) {
        return PdfObj::make_null(); // Cycle detected!
    }

    PdfObj result = PdfObj::make_null();
    if (const XRefEntry* ep = xref_find(obj_num)) {
        const XRefEntry& e = *ep;
        if (e.type == 1) {
            result = parse_indirect_at(static_cast<size_t>(e.field1), obj_num, gen_num, sec_.encrypted);
        } else if (e.type == 2) {
            int objstm_num = static_cast<int>(e.field1);
            uint32_t idx = e.field2;
            auto stm = load_objstm(objstm_num);
            if (stm && idx < stm->index.size()) {
                size_t rel = stm->index[idx].second;
                if (stm->index[idx].first != obj_num) {
                    for (const auto& [on, ro] : stm->index) {
                        if (on == obj_num) { rel = ro; break; }
                    }
                }
                size_t abs_off = stm->first + rel;
                if (abs_off < stm->data.size()) {
                    Parser p(stm->data.data(), stm->data.size(), abs_off);
                    p.parse_obj(result);
                }
            }
        }
    }

    resolving_.erase(obj_num);

    // Cache resolved objects including stream metadata/dicts (zero-copy mmap offsets, fixing fuentes_miles!)
    if (!result.is_null() && (!result.is_stream() || !result.stream->has_owned)) {
        if (obj_cache_.size() >= MAX_OBJ_CACHE) {
            obj_cache_.clear();
        }
        obj_cache_.emplace(obj_num, result);
    }
    return result;
}

PdfObj Document::resolve(const PdfObj& obj, int depth) {
    if (depth > 32) return PdfObj::make_null();
    if (!obj.is_ref()) return obj;
    PdfObj next = get_object(obj.refval.num, obj.refval.gen);
    if (next.is_ref()) return resolve(next, depth + 1);
    return next;
}

PdfObj Document::dict_get_resolved(const PdfObj& dict_obj, std::string_view key) {
    const PdfObj* v = dict_obj.dict_get(key);
    if (!v) return PdfObj::make_null();
    return resolve(*v);
}

std::span<const uint8_t> Document::raw_stream_view(const PdfStream& st, std::vector<uint8_t>& temp_storage) {
    std::span<const uint8_t> raw;
    if (st.has_owned) {
        raw = st.owned_data;
    } else if (st.file_offset + st.raw_length <= file_.size()) {
        raw = std::span<const uint8_t>(file_.data() + st.file_offset, st.raw_length);
    } else {
        return {};
    }
    if (sec_.encrypted && sec_.stm_method != crypt::CryptMethod::None) {
        // Check if /Type /Metadata and !encrypt_metadata
        bool skip_crypt = false;
        for (const auto& kv : st.dict) {
            if (kv.first == "Type" && kv.second.is_name() && kv.second.sval == "Metadata" && !sec_.encrypt_metadata) {
                skip_crypt = true;
                break;
            }
        }
        if (!skip_crypt) {
            temp_storage = sec_.decrypt_bytes(raw, st.obj_num, st.gen_num, sec_.stm_method);
            return temp_storage;
        }
    }
    return raw;
}

DecodedStream Document::decode_stream(const PdfStream& st, bool stop_at_image_codec, size_t max_out) {
    DecodedStream res;
    std::vector<uint8_t> tmp;
    std::span<const uint8_t> raw = raw_stream_view(st, tmp);

    PdfObj dict_wrapper = PdfObj::make_dict(st.dict, st.dict_sorted);
    PdfObj flt = dict_get_resolved(dict_wrapper, "Filter");
    if (flt.is_null()) flt = dict_get_resolved(dict_wrapper, "F");
    PdfObj parms = dict_get_resolved(dict_wrapper, "DecodeParms");
    if (parms.is_null()) parms = dict_get_resolved(dict_wrapper, "DP");

    std::vector<std::string> flt_names;
    std::vector<PdfObj> flt_parms;

    if (flt.is_name()) {
        flt_names.push_back(flt.sval);
        flt_parms.push_back(parms);
    } else if (flt.is_array()) {
        size_t flim = std::min<size_t>(flt.arr->size(), 64);
        for (size_t i = 0; i < flim; ++i) {
            PdfObj fn = resolve((*flt.arr)[i]);
            if (fn.is_name()) {
                flt_names.push_back(fn.sval);
                if (parms.is_array() && i < parms.arr->size()) {
                    flt_parms.push_back(resolve((*parms.arr)[i]));
                } else {
                    flt_parms.push_back(PdfObj::make_null());
                }
            }
        }
    }

    auto canonical_filter = [](const std::string& s) -> std::string {
        if (s == "Fl" || s == "FlateDecode") return "FlateDecode";
        if (s == "AHx" || s == "ASCIIHexDecode") return "ASCIIHexDecode";
        if (s == "A85" || s == "ASCII85Decode") return "ASCII85Decode";
        if (s == "LZW" || s == "LZWDecode") return "LZWDecode";
        if (s == "RL" || s == "RunLengthDecode") return "RunLengthDecode";
        if (s == "DCT" || s == "DCTDecode") return "DCTDecode";
        if (s == "CCF" || s == "CCITTFaxDecode") return "CCITTFaxDecode";
        if (s == "JBIG2Decode") return "JBIG2Decode";
        if (s == "JPXDecode") return "JPXDecode";
        return s;
    };

    if (raw.size() > max_out && flt_names.empty()) {
        res.ok = false;
        return res;
    }

    std::vector<uint8_t> cur(raw.begin(), raw.end());
    std::vector<uint8_t> next;

    for (size_t i = 0; i < flt_names.size(); ++i) {
        std::string f = canonical_filter(flt_names[i]);
        const PdfObj& dp = flt_parms[i];

        if (f == "DCTDecode" || f == "CCITTFaxDecode" || f == "JBIG2Decode" || f == "JPXDecode") {
            if (stop_at_image_codec) {
                res.data = std::move(cur);
                res.terminal_codec = f;
                res.terminal_parms = dp;
                res.ok = true;
                return res;
            }
            // Non-image stream shouldn't have image filter; return raw
            break;
        }

        if (f == "Crypt") continue;

        filters::PredictorParams pp;
        if (dp.is_dict()) {
            pp.predictor = static_cast<int>(dict_get_resolved(dp, "Predictor").as_int(1));
            pp.colors = static_cast<int>(dict_get_resolved(dp, "Colors").as_int(1));
            pp.bits_per_component = static_cast<int>(dict_get_resolved(dp, "BitsPerComponent").as_int(8));
            pp.columns = static_cast<int>(dict_get_resolved(dp, "Columns").as_int(1));
        }

        bool ok = false;
        if (f == "FlateDecode") {
            ok = filters::decode_flate_parallel(cur, next, max_out);
            if (ok && pp.predictor > 1) {
                std::vector<uint8_t> unpred;
                ok = filters::apply_predictor(next, unpred, pp, max_out);
                next = std::move(unpred);
            }
        } else if (f == "LZWDecode") {
            filters::LzwParams lp;
            if (dp.is_dict()) {
                lp.early_change = static_cast<int>(dict_get_resolved(dp, "EarlyChange").as_int(1));
            }
            ok = filters::decode_lzw(cur, next, lp, max_out);
            if (ok && pp.predictor > 1) {
                std::vector<uint8_t> unpred;
                ok = filters::apply_predictor(next, unpred, pp, max_out);
                next = std::move(unpred);
            }
        } else if (f == "ASCIIHexDecode") {
            ok = filters::decode_ascii_hex(cur, next, max_out);
        } else if (f == "ASCII85Decode") {
            ok = filters::decode_ascii85(cur, next, max_out);
        } else if (f == "RunLengthDecode") {
            ok = filters::decode_rle(cur, next, max_out);
        } else {
            res.ok = false;
            return res;
        }

        if (!ok) {
            res.ok = false;
            return res;
        }
        cur = std::move(next);
    }

    res.data = std::move(cur);
    res.ok = true;
    return res;
}

bool Document::parse_rect(const PdfObj& arr_obj, Rect& out) {
    PdfObj r = resolve(arr_obj);
    if (!r.is_array() || r.arr->size() < 4) return false;
    double x0 = resolve((*r.arr)[0]).as_num(0.0);
    double y0 = resolve((*r.arr)[1]).as_num(0.0);
    double x1 = resolve((*r.arr)[2]).as_num(0.0);
    double y1 = resolve((*r.arr)[3]).as_num(0.0);
    out = Rect{x0, y0, x1, y1}.normalized();
    return !out.is_empty() && std::isfinite(out.x0) && std::isfinite(out.y0) &&
           std::isfinite(out.x1) && std::isfinite(out.y1);
}

bool Document::parse_page_dict_bytes(const uint8_t* buf, size_t sz, size_t p, FastPageNode& out) noexcept {
    out.ok = false;
    out.is_page = false;
    out.has_inherited = false;
    out.count = -1;
    out.kids.clear();

    auto skip_ws_c = [&]() noexcept {
        while (p < sz) {
            uint8_t c = buf[p];
            if (c <= ' ') { ++p; continue; }
            if (c == '%') { while (p < sz && buf[p] != '\n' && buf[p] != '\r') ++p; continue; }
            break;
        }
    };
    auto is_delim = [](uint8_t c) noexcept -> bool {
        return c <= ' ' || c == '/' || c == '<' || c == '>' || c == '[' || c == ']' ||
               c == '(' || c == ')' || c == '{' || c == '}' || c == '%';
    };
    auto read_int = [&](int64_t& val) noexcept -> bool {
        skip_ws_c();
        if (p >= sz) return false;
        bool neg = false;
        size_t s = p;
        if (buf[p] == '+' || buf[p] == '-') { neg = (buf[p] == '-'); ++p; }
        if (p >= sz || buf[p] < '0' || buf[p] > '9') { p = s; return false; }
        uint64_t acc = 0;
        while (p < sz && buf[p] >= '0' && buf[p] <= '9') {
            if (acc > static_cast<uint64_t>(INT64_MAX / 10)) { p = s; return false; }
            acc = acc * 10ULL + static_cast<uint64_t>(buf[p] - '0');
            ++p;
        }
        if (p < sz && !is_delim(buf[p])) { p = s; return false; }
        if (acc > static_cast<uint64_t>(INT64_MAX)) { p = s; return false; }
        val = neg ? -static_cast<int64_t>(acc) : static_cast<int64_t>(acc);
        return true;
    };
    auto read_name = [&]() noexcept -> std::string_view {
        skip_ws_c();
        if (p >= sz || buf[p] != '/') return {};
        ++p;
        size_t s = p;
        while (p < sz && !is_delim(buf[p])) {
            if (buf[p] == '#') return {};
            ++p;
        }
        return std::string_view(reinterpret_cast<const char*>(buf + s), p - s);
    };
    auto skip_value = [&](auto& self, int d) noexcept -> bool {
        if (d > 8) return false;
        skip_ws_c();
        if (p >= sz) return false;
        uint8_t c = buf[p];
        if (c == '<' && p + 1 < sz && buf[p + 1] == '<') {
            p += 2;
            while (true) {
                skip_ws_c();
                if (p + 1 < sz && buf[p] == '>' && buf[p + 1] == '>') { p += 2; return true; }
                if (p >= sz) return false;
                if (!self(self, d + 1)) return false;
            }
        }
        if (c == '<') {
            ++p;
            while (p < sz && buf[p] != '>') ++p;
            if (p >= sz) return false;
            ++p;
            return true;
        }
        if (c == '(') {
            ++p;
            int parens = 1;
            while (p < sz && parens > 0) {
                if (buf[p] == '\\') { p += 2; continue; }
                if (buf[p] == '(') ++parens;
                else if (buf[p] == ')') --parens;
                ++p;
            }
            return parens == 0;
        }
        if (c == '[') {
            ++p;
            while (true) {
                skip_ws_c();
                if (p >= sz) return false;
                if (buf[p] == ']') { ++p; return true; }
                if (!self(self, d + 1)) return false;
            }
        }
        if (c == '/') {
            ++p;
            while (p < sz && !is_delim(buf[p])) ++p;
            return true;
        }
        size_t s = p;
        while (p < sz && !is_delim(buf[p])) ++p;
        if (p == s) return false;
        size_t after1 = p;
        int64_t g = 0;
        if (read_int(g)) {
            skip_ws_c();
            if (p < sz && buf[p] == 'R' && (p + 1 >= sz || is_delim(buf[p + 1]))) {
                ++p;
                return true;
            }
        }
        p = after1;
        return true;
    };

    skip_ws_c();
    if (p + 1 >= sz || buf[p] != '<' || buf[p + 1] != '<') return false;
    p += 2;

    bool saw_type = false;
    while (true) {
        skip_ws_c();
        if (p + 1 < sz && buf[p] == '>' && buf[p + 1] == '>') { p += 2; break; }
        if (p >= sz || buf[p] != '/') return false;
        std::string_view key = read_name();
        if (key.empty()) return false;

        if (key == "Type") {
            std::string_view val = read_name();
            if (val == "Page") { out.is_page = true; saw_type = true; }
            else if (val == "Pages") { out.is_page = false; saw_type = true; }
            else return false;
        } else if (key == "Count") {
            int64_t cnt = 0;
            if (!read_int(cnt)) return false;
            size_t sv = p;
            int64_t g = 0;
            if (read_int(g)) {
                skip_ws_c();
                if (p < sz && buf[p] == 'R' && (p + 1 >= sz || is_delim(buf[p + 1]))) return false;
            }
            p = sv;
            out.count = cnt;
        } else if (key == "Kids") {
            skip_ws_c();
            if (p >= sz || buf[p] != '[') return false;
            ++p;
            while (true) {
                skip_ws_c();
                if (p >= sz) return false;
                if (buf[p] == ']') { ++p; break; }
                int64_t rn = 0, rg = 0;
                if (!read_int(rn) || !read_int(rg)) return false;
                skip_ws_c();
                if (p >= sz || buf[p] != 'R' || (p + 1 < sz && !is_delim(buf[p + 1]))) return false;
                ++p;
                out.kids.push_back(static_cast<int>(rn));
            }
        } else if (key == "MediaBox" || key == "CropBox" || key == "Rotate" || key == "Resources") {
            out.has_inherited = true;
            if (!skip_value(skip_value, 0)) return false;
        } else {
            if (!skip_value(skip_value, 0)) return false;
        }
    }
    out.ok = saw_type;
    return out.ok;
}

void Document::build_compact_page_index() {
    if (has_compact_page_index_ || sec_.encrypted || xref_vec_.empty()) return;
    has_compact_page_index_ = true;

    // Collect all distinct ObjStm object numbers referenced by type-2 xref entries
    std::vector<int> objstms;
    std::vector<uint8_t> seen((xref_vec_.size() + 7) / 8, 0);
    for (size_t i = 0; i < xref_vec_.size(); ++i) {
        if (xref_vec_[i].type == 2) {
            int snum = static_cast<int>(xref_vec_[i].field1);
            if (snum > 0 && static_cast<size_t>(snum) < xref_vec_.size()) {
                uint8_t m = static_cast<uint8_t>(1u << (snum & 7));
                if (!(seen[snum >> 3] & m)) {
                    seen[snum >> 3] |= m;
                    objstms.push_back(snum);
                }
            }
        }
    }
    if (objstms.empty()) return;

    // Pre-resolve ObjStm file offsets & raw lengths on main thread (fast: only ~1500 streams!)
    struct StmJob {
        int snum;
        size_t file_off;
        size_t raw_len;
        size_t first;
        int64_t n;
        bool is_flate;
    };
    std::vector<StmJob> jobs;
    jobs.reserve(objstms.size());
    for (int snum : objstms) {
        const XRefEntry* ep = xref_find(snum);
        if (!ep || ep->type != 1) continue;
        PdfObj stm_obj = parse_indirect_at(static_cast<size_t>(ep->field1), snum, 0, false);
        if (!stm_obj.is_stream()) continue;
        int64_t n = 0, first = 0;
        if (auto* no = stm_obj.dict_get("N")) n = resolve(*no).as_int(0);
        if (auto* fo = stm_obj.dict_get("First")) first = resolve(*fo).as_int(0);
        if (n <= 0 || n > 1'000'000 || first < 0) continue;
        pdf::PdfObj flt = dict_get_resolved(stm_obj, "Filter");
        bool is_flate = false;
        if (flt.is_null()) is_flate = false;
        else if (flt.is_name() && (flt.sval == "FlateDecode" || flt.sval == "Fl")) is_flate = true;
        else if (flt.is_array() && flt.arr->size() == 1) {
            PdfObj f0 = resolve((*flt.arr)[0]);
            if (f0.is_name() && (f0.sval == "FlateDecode" || f0.sval == "Fl")) is_flate = true;
            else continue;
        } else continue;
        if (stm_obj.dict_get("DecodeParms")) continue;
        jobs.push_back({snum, stm_obj.stream->file_offset, stm_obj.stream->raw_length, static_cast<size_t>(first), n, is_flate});
    }

    compact_page_idx_.assign(xref_vec_.size(), CompactPageEntry{});
    const uint8_t* fdata = file_.data();
    const size_t fsize = file_.size();

    // Decompress & scan all ObjStms in parallel across 16 threads, discarding raw text immediately!
    ThreadPool::global().parallel_for(jobs.size(), [&](size_t ji) {
        const StmJob& job = jobs[ji];
        if (job.file_off + job.raw_len > fsize) return;
        std::span<const uint8_t> raw(fdata + job.file_off, job.raw_len);
        std::vector<uint8_t> dec;
        const uint8_t* data = nullptr;
        size_t dsize = 0;
        if (job.is_flate) {
            if (!filters::decode_flate(raw, dec, 32ULL * 1024 * 1024)) return;
            data = dec.data();
            dsize = dec.size();
        } else {
            data = raw.data();
            dsize = raw.size();
        }
        if (job.first > dsize) return;

        // Fast reject ObjStms that contain zero /Page or /Pages objects (e.g. 1,000,000 /Outlines bookmarks!)
        {
            std::string_view body(reinterpret_cast<const char*>(data + job.first), dsize - job.first);
            if (!body.contains("/Page")) return;
        }

        // Parse (obj_num, rel_off) pairs and scan each object in-place
        size_t hp = 0, hlim = job.first;
        auto read_u = [&](size_t& v) noexcept -> bool {
            while (hp < hlim && data[hp] <= ' ') ++hp;
            if (hp >= hlim || data[hp] < '0' || data[hp] > '9') return false;
            size_t acc = 0;
            while (hp < hlim && data[hp] >= '0' && data[hp] <= '9') {
                acc = acc * 10 + static_cast<size_t>(data[hp] - '0');
                ++hp;
            }
            v = acc;
            return true;
        };

        FastPageNode fn;
        fn.kids.reserve(4);
        for (int64_t i = 0; i < job.n; ++i) {
            size_t onum = 0, rel = 0;
            if (!read_u(onum) || !read_u(rel)) break;
            if (onum == 0 || onum >= compact_page_idx_.size()) continue;
            // Disjoint ownership check: prevents data races & stale overwrites across incremental ObjStm updates!
            if (xref_vec_[onum].type != 2 || xref_vec_[onum].field1 != static_cast<uint64_t>(job.snum)) continue;
            size_t abs_off = job.first + rel;
            if (abs_off >= dsize) continue;
            if (parse_page_dict_bytes(data, dsize, abs_off, fn)) {
                CompactPageEntry ce;
                if (fn.is_page) {
                    // Leaf /Page ALWAYS counts as 1 page regardless of its own /MediaBox or /Resources
                    // (when target==0 we always load full PdfObj anyway!)
                    ce.count = 0;
                } else if (fn.has_inherited) {
                    ce.count = -2; // Intermediate /Pages with inherited attrs -> load full PdfObj
                } else if (fn.count > 0 && fn.count <= 10'000'000 && !fn.kids.empty() && fn.kids.size() <= 2) {
                    ce.count = static_cast<int32_t>(fn.count);
                    ce.kid0 = fn.kids[0];
                    ce.kid1 = (fn.kids.size() == 2) ? fn.kids[1] : 0;
                } else {
                    ce.count = -2;
                }
                compact_page_idx_[onum] = ce;
            }
        }
    });
}

bool Document::get_page(int page_num_1based, PageInfo& out, std::string& err) {
    if (page_num_1based < 1 || page_num_1based > page_count_) {
        err = "page number out of range";
        return false;
    }

    int target = page_num_1based - 1;
    PdfObj cur;
    int cur_obj_num = 0;
    if (auto* pr = catalog_.dict_get("Pages"); pr && pr->is_ref()) cur_obj_num = pr->refval.num;
    else cur = pages_root_;

    Rect inh_media{0, 0, 612, 792};
    Rect inh_crop{0, 0, 612, 792};
    bool has_inh_crop = false;
    int inh_rotate = 0;
    PdfObj inh_resources = PdfObj::make_null();

    std::vector<uint8_t> vis_bits((xref_vec_.size() + 7) / 8, 0);
    std::unordered_set<int> vis_overflow;
    auto mark_visited = [&](int num) -> bool {
        if (num <= 0) return true;
        size_t idx = static_cast<size_t>(num);
        if (idx < xref_vec_.size()) {
            uint8_t mask = static_cast<uint8_t>(1u << (idx & 7));
            if (vis_bits[idx >> 3] & mask) return false;
            vis_bits[idx >> 3] |= mask;
            return true;
        }
        return vis_overflow.insert(num).second;
    };

    int steps = 0;
    constexpr int MAX_STEPS = 2'000'000;

    while (steps++ < MAX_STEPS) {
        if (cur_obj_num > 0 && !mark_visited(cur_obj_num)) {
            err = "cycle detected in page tree";
            return false;
        }

        // Trigger parallel compact page-tree index if walking a deep ObjStm-backed tree (> 12 hops!)
        if (steps == 12 && !has_compact_page_index_ && !sec_.encrypted && objstm_cache_.size() >= 4) {
            build_compact_page_index();
        }

        // Ultra-fast O(1) compact-index descent (0 allocations, 0 ObjStm decompressions!)
        if (has_compact_page_index_ && cur.is_null() && cur_obj_num > 0 &&
            static_cast<size_t>(cur_obj_num) < compact_page_idx_.size()) {
            const CompactPageEntry& ce = compact_page_idx_[static_cast<size_t>(cur_obj_num)];
            if (ce.count > 0 && ce.kid0 > 0) {
                int kids[2] = {ce.kid0, ce.kid1};
                int nkids = (ce.kid1 > 0) ? 2 : 1;
                bool descended = false;
                bool ok_all = true;
                int trial_target = target;
                for (int ki = 0; ki < nkids; ++ki) {
                    int kn = kids[ki];
                    if (kn <= 0 || static_cast<size_t>(kn) >= compact_page_idx_.size()) { ok_all = false; break; }
                    const CompactPageEntry& ke = compact_page_idx_[static_cast<size_t>(kn)];
                    if (ke.count == 0) {
                        if (trial_target == 0) {
                            target = 0;
                            cur_obj_num = kn;
                            cur = get_object(kn, 0);
                            descended = true;
                            break;
                        }
                        --trial_target;
                    } else if (ke.count > 0) {
                        if (trial_target < ke.count) {
                            target = trial_target;
                            cur_obj_num = kn;
                            descended = true;
                            break;
                        }
                        trial_target -= ke.count;
                    } else {
                        ok_all = false;
                        break;
                    }
                }
                if (descended) continue;
                if (ok_all) {
                    err = "page not found in page tree";
                    return false;
                }
            }
        }

        if (cur.is_null() && cur_obj_num > 0) cur = get_object(cur_obj_num, 0);
        if (!cur.is_dict()) {
            err = "invalid page tree node";
            return false;
        }

        // Update inherited attributes
        if (const PdfObj* mb = cur.dict_get("MediaBox")) {
            Rect r;
            if (parse_rect(*mb, r)) inh_media = r;
        }
        if (const PdfObj* cb = cur.dict_get("CropBox")) {
            Rect r;
            if (parse_rect(*cb, r)) { inh_crop = r; has_inh_crop = true; }
        }
        if (const PdfObj* rot = cur.dict_get("Rotate")) {
            inh_rotate = static_cast<int>(resolve(*rot).as_int(0));
        }
        if (const PdfObj* res = cur.dict_get("Resources")) {
            inh_resources = *res;
        }

        PdfObj typ = dict_get_resolved(cur, "Type");
        if (typ.is_name() && typ.sval == "Page") {
            out.page_obj = std::move(cur);
            out.obj_num = cur_obj_num;
            out.media_box = inh_media;
            out.crop_box = has_inh_crop ? inh_crop.intersect(inh_media) : inh_media;
            out.has_crop_box = has_inh_crop;
            out.rotate = ((inh_rotate % 360) + 360) % 360;
            out.user_unit = 1.0;
            if (const PdfObj* uu = out.page_obj.dict_get("UserUnit")) {
                double u = resolve(*uu).as_num(1.0);
                if (u > 0.0 && std::isfinite(u)) out.user_unit = u;
            }
            out.resources = resolve(inh_resources);
            return true;
        }

        PdfObj kids = dict_get_resolved(cur, "Kids");
        if (!kids.is_array() || kids.arr->empty()) {
            err = "empty or missing /Kids in page tree";
            return false;
        }

        bool descended = false;
        for (const PdfObj& kid_ref : *kids.arr) {
            int kid_num = kid_ref.is_ref() ? kid_ref.refval.num : 0;
            if (has_compact_page_index_ && kid_num > 0 && static_cast<size_t>(kid_num) < compact_page_idx_.size()) {
                const CompactPageEntry& ke = compact_page_idx_[static_cast<size_t>(kid_num)];
                if (ke.count == 0) {
                    if (target == 0) {
                        cur = get_object(kid_num, 0);
                        cur_obj_num = kid_num;
                        descended = true;
                        break;
                    }
                    --target;
                    continue;
                } else if (ke.count > 0) {
                    if (target < ke.count) {
                        cur = PdfObj::make_null();
                        cur_obj_num = kid_num;
                        descended = true;
                        break;
                    }
                    target -= ke.count;
                    continue;
                }
            }

            PdfObj kid = resolve(kid_ref);
            if (!kid.is_dict()) continue;

            PdfObj ktyp = dict_get_resolved(kid, "Type");
            if (ktyp.is_name() && ktyp.sval == "Page") {
                if (target == 0) {
                    cur = std::move(kid);
                    cur_obj_num = kid_num;
                    descended = true;
                    break;
                }
                --target;
            } else {
                int64_t cnt = 0;
                if (auto* co = kid.dict_get("Count")) {
                    cnt = resolve(*co).as_int(0);
                }
                if (cnt > 0) {
                    if (target < cnt) {
                        cur = std::move(kid);
                        cur_obj_num = kid_num;
                        descended = true;
                        break;
                    }
                    target -= static_cast<int>(cnt);
                }
            }
        }
        if (!descended) {
            err = "page not found in page tree";
            return false;
        }
    }

    err = "page tree depth limit exceeded";
    return false;
}

} // namespace orwink::pdf
