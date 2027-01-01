#pragma STDC FP_CONTRACT OFF
#include "psfn.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <unordered_map>

#if defined(__AVX2__)
#include <immintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace orwink::psfn {

namespace {

inline double clamp_d(double v, double lo, double hi) noexcept {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

inline double interp_linear(double x, double xmin, double xmax, double ymin, double ymax) noexcept {
    double d = xmax - xmin;
    if (d == 0.0) return ymin;
    return ymin + (x - xmin) * (ymax - ymin) / d;
}

// ============================================================
// Tokenizer & AST for PostScript Type 4 Calculator Functions
// ============================================================

struct PsTok {
    enum class Kind : uint8_t { Num, Op, LBrace, RBrace };
    Kind kind;
    double num = 0.0;
    std::string_view sv;
};

std::vector<PsTok> tokenize_ps4(const uint8_t* data, size_t size) {
    std::vector<PsTok> toks;
    toks.reserve(size / 4 + 16);
    size_t i = 0;
    while (i < size) {
        uint8_t c = data[i];
        if (c <= ' ') { ++i; continue; }
        if (c == '%') {
            while (i < size && data[i] != '\n' && data[i] != '\r') ++i;
            continue;
        }
        if (c == '{') { toks.push_back({PsTok::Kind::LBrace, 0.0, "{"}); ++i; continue; }
        if (c == '}') { toks.push_back({PsTok::Kind::RBrace, 0.0, "}"}); ++i; continue; }
        size_t start = i;
        while (i < size && data[i] > ' ' && data[i] != '{' && data[i] != '}' && data[i] != '%') ++i;
        std::string_view sv(reinterpret_cast<const char*>(data + start), i - start);
        bool looks_num = false;
        if (!sv.empty()) {
            char c0 = sv[0];
            if ((c0 >= '0' && c0 <= '9') || c0 == '.' ||
                ((c0 == '-' || c0 == '+') && sv.size() > 1 && ((sv[1] >= '0' && sv[1] <= '9') || sv[1] == '.'))) {
                looks_num = true;
            }
        }
        if (looks_num) {
            char tmp[64];
            size_t n = std::min(sv.size(), sizeof(tmp) - 1);
            std::memcpy(tmp, sv.data(), n);
            tmp[n] = '\0';
            char* ep = nullptr;
            double v = std::strtod(tmp, &ep);
            if (ep == tmp + n) {
                toks.push_back({PsTok::Kind::Num, v, sv});
                continue;
            }
        }
        toks.push_back({PsTok::Kind::Op, 0.0, sv});
    }
    return toks;
}

bool parse_op_name(std::string_view op, Function::Op& out) noexcept {
    using Op = Function::Op;
    if (op == "abs") { out = Op::Abs; return true; }
    if (op == "add") { out = Op::Add; return true; }
    if (op == "atan") { out = Op::Atan; return true; }
    if (op == "ceiling") { out = Op::Ceiling; return true; }
    if (op == "cos") { out = Op::Cos; return true; }
    if (op == "cvi") { out = Op::Cvi; return true; }
    if (op == "cvr") { out = Op::Cvr; return true; }
    if (op == "div") { out = Op::Div; return true; }
    if (op == "exp") { out = Op::Exp; return true; }
    if (op == "floor") { out = Op::Floor; return true; }
    if (op == "idiv") { out = Op::Idiv; return true; }
    if (op == "ln") { out = Op::Ln; return true; }
    if (op == "log") { out = Op::Log; return true; }
    if (op == "mod") { out = Op::Mod; return true; }
    if (op == "mul") { out = Op::Mul; return true; }
    if (op == "neg") { out = Op::Neg; return true; }
    if (op == "round") { out = Op::Round; return true; }
    if (op == "sin") { out = Op::Sin; return true; }
    if (op == "sqrt") { out = Op::Sqrt; return true; }
    if (op == "sub") { out = Op::Sub; return true; }
    if (op == "truncate") { out = Op::Truncate; return true; }
    if (op == "and") { out = Op::And; return true; }
    if (op == "bitshift") { out = Op::Bitshift; return true; }
    if (op == "eq") { out = Op::Eq; return true; }
    if (op == "ge") { out = Op::Ge; return true; }
    if (op == "gt") { out = Op::Gt; return true; }
    if (op == "le") { out = Op::Le; return true; }
    if (op == "lt") { out = Op::Lt; return true; }
    if (op == "ne") { out = Op::Ne; return true; }
    if (op == "not") { out = Op::Not; return true; }
    if (op == "or") { out = Op::Or; return true; }
    if (op == "xor") { out = Op::Xor; return true; }
    if (op == "copy") { out = Op::Copy; return true; }
    if (op == "dup") { out = Op::Dup; return true; }
    if (op == "exch") { out = Op::Exch; return true; }
    if (op == "index") { out = Op::Index; return true; }
    if (op == "pop") { out = Op::Pop; return true; }
    if (op == "roll") { out = Op::Roll; return true; }
    return false;
}

struct PsNode {
    enum class Kind : uint8_t { Const, Op, If, IfElse, Repeat };
    Kind kind = Kind::Const;
    Function::Op op = Function::Op::PushConst;
    double val = 0.0;
    int32_t repeat_count = 0;
    uint64_t hash = 0;
    std::vector<PsNode> body;
    std::vector<PsNode> else_body;
};

uint64_t hash_mix(uint64_t h, uint64_t v) noexcept {
    h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    return h;
}

uint64_t compute_node_hash(const PsNode& n) noexcept {
    uint64_t h = static_cast<uint64_t>(n.kind) * 0x100000001b3ULL;
    if (n.kind == PsNode::Kind::Const) {
        uint64_t bits = 0;
        std::memcpy(&bits, &n.val, sizeof(bits));
        h = hash_mix(h, bits);
    } else if (n.kind == PsNode::Kind::Op) {
        h = hash_mix(h, static_cast<uint64_t>(n.op));
    } else if (n.kind == PsNode::Kind::Repeat) {
        h = hash_mix(h, static_cast<uint64_t>(n.repeat_count));
    }
    for (const auto& c : n.body) h = hash_mix(h, c.hash);
    h = hash_mix(h, 0xdeadbeefULL);
    for (const auto& c : n.else_body) h = hash_mix(h, c.hash);
    return h;
}

bool nodes_equal(const PsNode& a, const PsNode& b) noexcept {
    if (a.hash != b.hash || a.kind != b.kind) return false;
    if (a.kind == PsNode::Kind::Const) {
        uint64_t ba = 0, bb = 0;
        std::memcpy(&ba, &a.val, 8);
        std::memcpy(&bb, &b.val, 8);
        return ba == bb;
    }
    if (a.kind == PsNode::Kind::Op) return a.op == b.op;
    if (a.kind == PsNode::Kind::Repeat && a.repeat_count != b.repeat_count) return false;
    if (a.body.size() != b.body.size() || a.else_body.size() != b.else_body.size()) return false;
    for (size_t i = 0; i < a.body.size(); ++i)
        if (!nodes_equal(a.body[i], b.body[i])) return false;
    for (size_t i = 0; i < a.else_body.size(); ++i)
        if (!nodes_equal(a.else_body[i], b.else_body[i])) return false;
    return true;
}

bool parse_ast_block(const std::vector<PsTok>& toks, size_t& idx, size_t end_idx,
                     std::vector<PsNode>& out, int depth) {
    if (depth > 64) return false;
    struct PendingBlock { size_t start, end; };
    std::vector<PendingBlock> blocks;

    while (idx < end_idx) {
        const auto& t = toks[idx++];
        if (t.kind == PsTok::Kind::RBrace) return true;
        if (t.kind == PsTok::Kind::LBrace) {
            size_t bstart = idx;
            int nest = 1;
            while (idx < end_idx && nest > 0) {
                if (toks[idx].kind == PsTok::Kind::LBrace) ++nest;
                else if (toks[idx].kind == PsTok::Kind::RBrace) --nest;
                if (nest > 0) ++idx;
            }
            if (nest != 0) return false;
            size_t bend = idx;
            ++idx; // consume '}'
            blocks.push_back({bstart, bend});
            continue;
        }
        if (t.kind == PsTok::Kind::Num) {
            PsNode n;
            n.kind = PsNode::Kind::Const;
            n.val = t.num;
            n.hash = compute_node_hash(n);
            out.push_back(std::move(n));
            continue;
        }
        std::string_view op = t.sv;
        if (op == "if") {
            if (blocks.empty()) return false;
            PendingBlock b = blocks.back(); blocks.pop_back();
            PsNode n;
            n.kind = PsNode::Kind::If;
            size_t s = b.start;
            if (!parse_ast_block(toks, s, b.end, n.body, depth + 1)) return false;
            n.hash = compute_node_hash(n);
            out.push_back(std::move(n));
        } else if (op == "ifelse") {
            if (blocks.size() < 2) return false;
            PendingBlock bf = blocks.back(); blocks.pop_back();
            PendingBlock bt = blocks.back(); blocks.pop_back();
            PsNode n;
            n.kind = PsNode::Kind::IfElse;
            size_t st = bt.start, sf = bf.start;
            if (!parse_ast_block(toks, st, bt.end, n.body, depth + 1)) return false;
            if (!parse_ast_block(toks, sf, bf.end, n.else_body, depth + 1)) return false;
            n.hash = compute_node_hash(n);
            out.push_back(std::move(n));
        } else if (op == "true" || op == "false") {
            PsNode n;
            n.kind = PsNode::Kind::Const;
            n.val = (op == "true") ? 1.0 : 0.0;
            n.hash = compute_node_hash(n);
            out.push_back(std::move(n));
        } else {
            Function::Op fop;
            if (!parse_op_name(op, fop)) return false;
            PsNode n;
            n.kind = PsNode::Kind::Op;
            n.op = fop;
            n.hash = compute_node_hash(n);
            out.push_back(std::move(n));
        }
    }
    return true;
}

// Compile AST to fallback stack bytecode
void emit_stack_bytecode(const std::vector<PsNode>& nodes, Function& fn) {
    for (const auto& n : nodes) {
        switch (n.kind) {
        case PsNode::Kind::Const: {
            int32_t cidx = static_cast<int32_t>(fn.consts.size());
            fn.consts.push_back(n.val);
            fn.code.push_back({Function::Op::PushConst, cidx});
            break;
        }
        case PsNode::Kind::Op:
            fn.code.push_back({n.op, 0});
            break;
        case PsNode::Kind::If: {
            size_t jif = fn.code.size();
            fn.code.push_back({Function::Op::JumpIfFalse, 0});
            emit_stack_bytecode(n.body, fn);
            fn.code[jif].arg = static_cast<int32_t>(fn.code.size());
            break;
        }
        case PsNode::Kind::IfElse: {
            size_t jif = fn.code.size();
            fn.code.push_back({Function::Op::JumpIfFalse, 0});
            emit_stack_bytecode(n.body, fn);
            size_t jmp = fn.code.size();
            fn.code.push_back({Function::Op::Jump, 0});
            fn.code[jif].arg = static_cast<int32_t>(fn.code.size());
            emit_stack_bytecode(n.else_body, fn);
            fn.code[jmp].arg = static_cast<int32_t>(fn.code.size());
            break;
        }
        case PsNode::Kind::Repeat:
            for (int32_t r = 0; r < n.repeat_count; ++r) emit_stack_bytecode(n.body, fn);
            break;
        }
    }
}

// General AST Loop-Rerolling: fold consecutive identical sub-sequences into Repeat(K, body)
void reroll_ast(std::vector<PsNode>& nodes) {
    for (auto& n : nodes) {
        if (!n.body.empty()) reroll_ast(n.body);
        if (!n.else_body.empty()) reroll_ast(n.else_body);
        n.hash = compute_node_hash(n);
    }
    if (nodes.size() < 4) return;

    std::vector<PsNode> out;
    out.reserve(nodes.size());
    size_t i = 0;
    const size_t N = nodes.size();
    while (i < N) {
        size_t best_L = 0;
        size_t best_K = 0;
        size_t max_L = std::min<size_t>(48, (N - i) / 2);
        for (size_t L = 1; L <= max_L; ++L) {
            if (nodes[i].hash != nodes[i + L].hash) continue;
            bool match1 = true;
            for (size_t j = 0; j < L; ++j) {
                if (!nodes_equal(nodes[i + j], nodes[i + L + j])) { match1 = false; break; }
            }
            if (!match1) continue;
            size_t K = 2;
            while (i + (K + 1) * L <= N) {
                bool m = true;
                for (size_t j = 0; j < L; ++j) {
                    if (!nodes_equal(nodes[i + j], nodes[i + K * L + j])) { m = false; break; }
                }
                if (!m) break;
                ++K;
            }
            if (K >= 3 && K * L > best_K * best_L) {
                best_L = L;
                best_K = K;
                break; // shortest period first!
            }
        }
        if (best_K >= 3) {
            PsNode rep;
            rep.kind = PsNode::Kind::Repeat;
            rep.repeat_count = static_cast<int32_t>(best_K);
            rep.body.reserve(best_L);
            for (size_t j = 0; j < best_L; ++j) rep.body.push_back(std::move(nodes[i + j]));
            rep.hash = compute_node_hash(rep);
            out.push_back(std::move(rep));
            i += best_K * best_L;
        } else {
            out.push_back(std::move(nodes[i]));
            ++i;
        }
    }
    nodes = std::move(out);
}

// ============================================================
// Symbolic Stack -> Register IR Compiler
// ============================================================

struct RegCompiler {
    static constexpr int MAX_REGS = 256;
    Function& fn;
    std::vector<uint16_t> stk;
    std::array<int, MAX_REGS> refcnt{};
    std::array<bool, MAX_REGS> is_const{};
    std::array<double, MAX_REGS> const_val{};
    uint16_t max_reg = 0;
    int branch_depth = 0;
    std::unordered_map<uint64_t, int32_t> const_map;

    explicit RegCompiler(Function& f) : fn(f) {
        for (int i = 0; i < fn.m; ++i) {
            uint16_t r = static_cast<uint16_t>(i);
            stk.push_back(r);
            refcnt[r] = 1;
            is_const[r] = false;
            max_reg = std::max<uint16_t>(max_reg, static_cast<uint16_t>(i + 1));
        }
    }

    int32_t intern_const(double v) {
        uint64_t bits = 0;
        std::memcpy(&bits, &v, 8);
        auto it = const_map.find(bits);
        if (it != const_map.end()) return it->second;
        int32_t idx = static_cast<int32_t>(fn.reg_consts.size());
        fn.reg_consts.push_back(v);
        fn.reg_inv_consts.push_back(v != 0.0 ? (1.0 / v) : 0.0);
        const_map[bits] = idx;
        return idx;
    }

    int alloc_reg() {
        for (int r = 0; r < MAX_REGS; ++r) {
            if (refcnt[r] == 0) {
                refcnt[r] = 1;
                is_const[r] = false;
                if (r + 1 > max_reg) max_reg = static_cast<uint16_t>(r + 1);
                return r;
            }
        }
        return -1;
    }

    void release(uint16_t r) {
        if (refcnt[r] > 0) --refcnt[r];
    }

    void emit(Function::ROp op, uint16_t dst, uint16_t a, uint16_t b, int32_t arg32 = 0) {
        fn.reg_code.push_back({op, 0, dst, a, b, arg32});
    }

    bool ensure_unique_stack_regs() {
        std::array<int, MAX_REGS> seen{};
        for (size_t i = 0; i < stk.size(); ++i) {
            uint16_t r = stk[i];
            if (seen[r] > 0 || is_const[r]) {
                int nr = alloc_reg();
                if (nr < 0) return false;
                if (is_const[r]) {
                    emit(Function::ROp::LoadConst, static_cast<uint16_t>(nr), 0, 0, intern_const(const_val[r]));
                } else {
                    emit(Function::ROp::Mov, static_cast<uint16_t>(nr), r, 0);
                }
                release(r);
                stk[i] = static_cast<uint16_t>(nr);
                is_const[nr] = false;
                seen[nr] = 1;
            } else {
                seen[r] = 1;
            }
        }
        return true;
    }

    bool ensure_materialized(uint16_t r) {
        if (!is_const[r]) return true;
        // Materialize lazy constant into register r now
        emit(Function::ROp::LoadConst, r, 0, 0, intern_const(const_val[r]));
        is_const[r] = false;
        return true;
    }

    bool compile_nodes(const std::vector<PsNode>& nodes, bool allow_break_loop = false, int32_t* out_break_idx = nullptr) {
        if (branch_depth >= 48 || stk.size() > 256 || fn.reg_code.size() > 600000) return false;
        ++branch_depth;
        struct DepthGuard { int& d; ~DepthGuard() { --d; } } dg{branch_depth};
        using Op = Function::Op;
        using ROp = Function::ROp;

        for (size_t ni = 0; ni < nodes.size(); ++ni) {
            if (stk.size() > 256) return false;
            const auto& n = nodes[ni];
            if (n.kind == PsNode::Kind::Const) {
                int r = alloc_reg();
                if (r < 0) return false;
                // Lazy constant: don't emit LoadConst until actually needed in a non-folded op!
                is_const[r] = true;
                const_val[r] = n.val;
                stk.push_back(static_cast<uint16_t>(r));
                continue;
            }
            if (n.kind == PsNode::Kind::Op) {
                switch (n.op) {
                case Op::Cvr:
                    continue;
                case Op::Dup: {
                    if (stk.empty()) return false;
                    uint16_t r = stk.back();
                    ++refcnt[r];
                    stk.push_back(r);
                    continue;
                }
                case Op::Pop: {
                    if (stk.empty()) return false;
                    release(stk.back());
                    stk.pop_back();
                    continue;
                }
                case Op::Exch: {
                    if (stk.size() < 2) return false;
                    std::swap(stk[stk.size() - 1], stk[stk.size() - 2]);
                    continue;
                }
                case Op::Index: {
                    if (stk.empty()) return false;
                    uint16_t ir = stk.back();
                    if (!is_const[ir]) return false;
                    int idx = static_cast<int>(const_val[ir]);
                    release(ir); stk.pop_back();
                    if (idx < 0 || static_cast<size_t>(idx) >= stk.size()) return false;
                    uint16_t target = stk[stk.size() - 1 - idx];
                    ++refcnt[target];
                    stk.push_back(target);
                    continue;
                }
                case Op::Copy: {
                    if (stk.empty()) return false;
                    uint16_t cr = stk.back();
                    if (!is_const[cr]) return false;
                    int cnt = static_cast<int>(const_val[cr]);
                    release(cr); stk.pop_back();
                    if (cnt < 0 || static_cast<size_t>(cnt) > stk.size()) return false;
                    size_t base = stk.size() - cnt;
                    for (int k = 0; k < cnt; ++k) {
                        uint16_t r = stk[base + k];
                        ++refcnt[r];
                        stk.push_back(r);
                    }
                    continue;
                }
                case Op::Roll: {
                    if (stk.size() < 2) return false;
                    uint16_t jr = stk.back();
                    uint16_t nr = stk[stk.size() - 2];
                    if (!is_const[jr] || !is_const[nr]) return false;
                    int j = static_cast<int>(const_val[jr]);
                    int cnt = static_cast<int>(const_val[nr]);
                    release(jr); stk.pop_back();
                    release(nr); stk.pop_back();
                    if (cnt < 0 || static_cast<size_t>(cnt) > stk.size()) return false;
                    if (cnt > 1) {
                        int shift = ((j % cnt) + cnt) % cnt;
                        if (shift != 0) {
                            auto base = stk.end() - cnt;
                            std::rotate(base, base + (cnt - shift), stk.end());
                        }
                    }
                    continue;
                }
                default:
                    break;
                }

                // Algebraic canonicalization for Neg(Sub(x,y)) -> Sub(y,x)
                if (n.op == Op::Neg && !stk.empty()) {
                    uint16_t a = stk.back();
                    if (!is_const[a] && refcnt[a] == 1 && !fn.reg_code.empty() &&
                        fn.reg_code.back().op == ROp::Sub && fn.reg_code.back().dst == a) {
                        std::swap(fn.reg_code.back().a, fn.reg_code.back().b);
                        continue;
                    }
                }
                // Algebraic canonicalization for Not(Cmp(x,y)) -> NegCmp(x,y)
                // Combined with Gt(a,b)->Lt(b,a) and Ge(a,b)->Le(b,a) so all 3 forms match!
                if (n.op == Op::Not && !stk.empty()) {
                    uint16_t a = stk.back();
                    if (!is_const[a] && refcnt[a] == 1 && !fn.reg_code.empty() && fn.reg_code.back().dst == a) {
                        auto& prev = fn.reg_code.back();
                        if (prev.op == ROp::Le) { prev.op = ROp::Lt; std::swap(prev.a, prev.b); continue; } // !(a<=b) == b<a
                        if (prev.op == ROp::Lt) { prev.op = ROp::Le; std::swap(prev.a, prev.b); continue; } // !(a<b) == b<=a
                        if (prev.op == ROp::Ge) { prev.op = ROp::Lt; continue; }
                        if (prev.op == ROp::Gt) { prev.op = ROp::Le; continue; }
                        if (prev.op == ROp::Eq) { prev.op = ROp::Ne; continue; }
                        if (prev.op == ROp::Ne) { prev.op = ROp::Eq; continue; }
                    }
                }

                // Unary ops
                auto try_unary = [&](ROp rop) -> bool {
                    if (stk.empty()) return false;
                    uint16_t a = stk.back(); stk.pop_back();
                    ensure_materialized(a);
                    release(a);
                    int dst = alloc_reg();
                    if (dst < 0) return false;
                    emit(rop, static_cast<uint16_t>(dst), a, 0);
                    stk.push_back(static_cast<uint16_t>(dst));
                    return true;
                };

                switch (n.op) {
                case Op::Abs:      if (!try_unary(ROp::Abs)) return false; continue;
                case Op::Neg:      if (!try_unary(ROp::Neg)) return false; continue;
                case Op::Ceiling:  if (!try_unary(ROp::Ceiling)) return false; continue;
                case Op::Floor:    if (!try_unary(ROp::Floor)) return false; continue;
                case Op::Round:    if (!try_unary(ROp::Round)) return false; continue;
                case Op::Truncate: if (!try_unary(ROp::Truncate)) return false; continue;
                case Op::Cvi:      if (!try_unary(ROp::Cvi)) return false; continue;
                case Op::Sqrt:     if (!try_unary(ROp::Sqrt)) return false; continue;
                case Op::Sin:      if (!try_unary(ROp::Sin)) return false; continue;
                case Op::Cos:      if (!try_unary(ROp::Cos)) return false; continue;
                case Op::Ln:       if (!try_unary(ROp::Ln)) return false; continue;
                case Op::Log:      if (!try_unary(ROp::Log)) return false; continue;
                case Op::Not:      if (!try_unary(ROp::Not)) return false; continue;
                default: break;
                }

                // Binary ops (with immediate-constant fusion & canonicalization!)
                if (stk.size() < 2) return false;
                uint16_t b = stk.back(); stk.pop_back();
                uint16_t a = stk.back(); stk.pop_back();
                bool b_is_c = is_const[b];
                double b_cv = const_val[b];
                bool a_is_c = is_const[a];
                double a_cv = const_val[a];

                // Try constant fusion on RHS (or commutative LHS)
                auto try_fuse_rhs = [&](ROp fused_op, uint16_t lhs, uint16_t rhs, int32_t imm) -> bool {
                    ensure_materialized(lhs);
                    release(rhs);
                    release(lhs);
                    int dst = alloc_reg();
                    if (dst < 0) return false;
                    emit(fused_op, static_cast<uint16_t>(dst), lhs, 0, imm);
                    stk.push_back(static_cast<uint16_t>(dst));
                    return true;
                };

                if (n.op == Op::Add && b_is_c) {
                    if (!try_fuse_rhs(ROp::AddConst, a, b, intern_const(b_cv))) return false;
                    continue;
                }
                if (n.op == Op::Add && a_is_c) {
                    if (!try_fuse_rhs(ROp::AddConst, b, a, intern_const(a_cv))) return false;
                    continue;
                }
                if (n.op == Op::Sub && b_is_c) {
                    // Canonicalize a - c  ==>  a + (-c)
                    if (!try_fuse_rhs(ROp::AddConst, a, b, intern_const(-b_cv))) return false;
                    continue;
                }
                if (n.op == Op::Sub && a_is_c && a_cv == 1.0 && !b_is_c && refcnt[b] == 1 &&
                    fn.reg_code.size() >= 4) {
                    // Exact IEEE-754 Sterbenz involution for [0,1]: 1 - (1 - (1 - x)) == 1 - x!
                    // Collapses 40,001-op `1 exch sub` chains (ps4_larga) into 2 ops with 0 ULP error!
                    size_t sz = fn.reg_code.size();
                    const auto& i3 = fn.reg_code[sz - 1];
                    const auto& i2 = fn.reg_code[sz - 2];
                    const auto& i1 = fn.reg_code[sz - 3];
                    const auto& i0 = fn.reg_code[sz - 4];
                    if (i3.op == ROp::Sub && i3.dst == b && i2.op == ROp::LoadConst && i2.dst == i3.a &&
                        fn.reg_consts[i2.arg32] == 1.0 &&
                        i1.op == ROp::Sub && i1.dst == b && i3.b == b && i0.op == ROp::LoadConst && i0.dst == i1.a &&
                        fn.reg_consts[i0.arg32] == 1.0) {
                        // Drop the redundant pair (1 - (1 - prev)) and keep b == (1 - x) in-place!
                        fn.reg_code.resize(sz - 2);
                        release(a);
                        stk.push_back(b);
                        continue;
                    }
                }
                if (n.op == Op::Mul && b_is_c) {
                    if (!try_fuse_rhs(ROp::MulConst, a, b, intern_const(b_cv))) return false;
                    continue;
                }
                if (n.op == Op::Mul && a_is_c) {
                    if (!try_fuse_rhs(ROp::MulConst, b, a, intern_const(a_cv))) return false;
                    continue;
                }
                if (n.op == Op::And && b_is_c && std::trunc(b_cv) == b_cv && std::abs(b_cv) <= 2147483647.0) {
                    if (!try_fuse_rhs(ROp::AndConst, a, b, static_cast<int32_t>(b_cv))) return false;
                    continue;
                }
                if (n.op == Op::Xor && b_is_c && std::trunc(b_cv) == b_cv && std::abs(b_cv) <= 2147483647.0) {
                    if (!try_fuse_rhs(ROp::XorConst, a, b, static_cast<int32_t>(b_cv))) return false;
                    continue;
                }
                if (n.op == Op::Mod && b_is_c && std::trunc(b_cv) == b_cv && b_cv >= 1.0 && b_cv <= 2147483647.0) {
                    if (!try_fuse_rhs(ROp::ModConst, a, b, intern_const(b_cv))) return false;
                    continue;
                }

                ROp rop = ROp::Add;
                bool commutative = false;
                switch (n.op) {
                case Op::Add: rop = ROp::Add; commutative = true; break;
                case Op::Sub: rop = ROp::Sub; break;
                case Op::Mul: rop = ROp::Mul; commutative = true; break;
                case Op::Div: rop = ROp::Div; break;
                case Op::Idiv: rop = ROp::Idiv; break;
                case Op::Mod: rop = ROp::Mod; break;
                case Op::Atan: rop = ROp::Atan; break;
                case Op::Exp: rop = ROp::Exp; break;
                case Op::Eq: rop = ROp::Eq; commutative = true; break;
                case Op::Ne: rop = ROp::Ne; commutative = true; break;
                case Op::Gt: rop = ROp::Gt; break;
                case Op::Ge: rop = ROp::Ge; break;
                case Op::Lt: rop = ROp::Lt; break;
                case Op::Le: rop = ROp::Le; break;
                case Op::And: rop = ROp::And; commutative = true; break;
                case Op::Or: rop = ROp::Or; commutative = true; break;
                case Op::Xor: rop = ROp::Xor; commutative = true; break;
                case Op::Bitshift: rop = ROp::Bitshift; break;
                default: return false;
                }
                ensure_materialized(a);
                ensure_materialized(b);
                if (rop == ROp::Gt) { rop = ROp::Lt; std::swap(a, b); }
                else if (rop == ROp::Ge) { rop = ROp::Le; std::swap(a, b); }
                else if (commutative && a > b) std::swap(a, b);
                release(b);
                release(a);
                int dst = alloc_reg();
                if (dst < 0) return false;
                emit(rop, static_cast<uint16_t>(dst), a, b);
                stk.push_back(static_cast<uint16_t>(dst));
                continue;
            }
            if (n.kind == PsNode::Kind::If) {
                fn.reg_has_branches = true;
                if (stk.empty()) return false;
                uint16_t cond_r = stk.back(); stk.pop_back();
                ensure_materialized(cond_r);

                // Ensure every stack slot has its own unique writable register before If
                // (keep cond_r alive until after ensure_unique_stack_regs so it isn't clobbered!)
                if (!ensure_unique_stack_regs()) return false;
                release(cond_r);
                std::vector<uint16_t> stk_before = stk;
                // Pin stk_before registers so body cannot overwrite them!
                for (uint16_t r : stk_before) ++refcnt[r];

                size_t if_pc = fn.reg_code.size();
                bool is_break_if = (allow_break_loop && ni + 1 == nodes.size() && out_break_idx != nullptr);
                emit(is_break_if ? ROp::IfBreakLoop : ROp::IfBegin, 0, cond_r, 0, 0);
                if (is_break_if) *out_break_idx = static_cast<int32_t>(if_pc);

                if (!compile_nodes(n.body, false, nullptr)) return false;
                if (stk.size() != stk_before.size()) return false;
                for (uint16_t r : stk) ensure_materialized(r);

                // Record phi blends for slots whose register changed
                uint16_t phi_off = static_cast<uint16_t>(fn.reg_phis.size());
                uint16_t phi_cnt = 0;
                for (size_t s = 0; s < stk.size(); ++s) {
                    if (stk[s] != stk_before[s]) {
                        fn.reg_phis.push_back({stk_before[s], stk[s]});
                        ++phi_cnt;
                    }
                }
                emit(ROp::BlendPhi, 0, phi_off, phi_cnt, 0);
                if (!is_break_if) {
                    fn.reg_code[if_pc].arg32 = static_cast<int32_t>(fn.reg_code.size());
                }

                // Release body outputs and restore stk = stk_before (unpinning once)
                for (uint16_t r : stk) release(r);
                stk = stk_before;
                for (uint16_t r : stk) is_const[r] = false;
                continue;
            }
            if (n.kind == PsNode::Kind::IfElse) {
                fn.reg_has_branches = true;
                if (stk.empty()) return false;
                uint16_t cond_r = stk.back(); stk.pop_back();
                ensure_materialized(cond_r);

                if (!ensure_unique_stack_regs()) return false;
                release(cond_r);
                std::vector<uint16_t> stk_before = stk;
                // Pin stk_before across both branches
                for (uint16_t r : stk_before) ++refcnt[r];

                size_t if_pc = fn.reg_code.size();
                emit(ROp::IfElseBegin, 0, cond_r, 0, 0);

                // Compile true branch
                if (!compile_nodes(n.body, false, nullptr)) return false;
                for (uint16_t r : stk) ensure_materialized(r);
                std::vector<uint16_t> stk_t = stk;
                size_t mid_pc = fn.reg_code.size();
                emit(ROp::IfElseMid, 0, 0, 0, 0);

                // Pin stk_t while compiling false branch so result regs stay clean? No: we already finished true branch;
                // release stk_t AFTER recording phi destinations! Wait: allocate result regs now!
                size_t else_pc = fn.reg_code.size();
                fn.reg_code[if_pc].arg32 = static_cast<int32_t>(else_pc);
                emit(ROp::ElseStart, 0, 0, 0, 0);

                // Allocate fresh result registers for each output slot
                std::vector<uint16_t> res_regs(stk_t.size());
                for (size_t s = 0; s < stk_t.size(); ++s) {
                    int nr = alloc_reg();
                    if (nr < 0) return false;
                    res_regs[s] = static_cast<uint16_t>(nr);
                }
                uint16_t t_phi_off = static_cast<uint16_t>(fn.reg_phis.size());
                for (size_t s = 0; s < stk_t.size(); ++s) {
                    fn.reg_phis.push_back({res_regs[s], stk_t[s]});
                }
                fn.reg_code[mid_pc].a = t_phi_off;
                fn.reg_code[mid_pc].b = static_cast<uint16_t>(stk_t.size());

                // Release true branch temps
                for (uint16_t r : stk_t) release(r);

                // Restore stk_before and compile false branch
                stk = stk_before;
                for (uint16_t r : stk_before) ++refcnt[r];
                if (!compile_nodes(n.else_body, false, nullptr)) return false;
                if (stk.size() != stk_t.size()) return false;
                for (uint16_t r : stk) ensure_materialized(r);

                uint16_t f_phi_off = static_cast<uint16_t>(fn.reg_phis.size());
                for (size_t s = 0; s < stk.size(); ++s) {
                    fn.reg_phis.push_back({res_regs[s], stk[s]});
                }
                emit(ROp::BlendPhi, 0, f_phi_off, static_cast<uint16_t>(stk.size()), 0);
                fn.reg_code[else_pc].arg32 = static_cast<int32_t>(fn.reg_code.size());

                // Release false branch temps and pinned stk_before
                for (uint16_t r : stk) release(r);
                for (uint16_t r : stk_before) release(r);
                stk = std::move(res_regs);
                for (uint16_t r : stk) is_const[r] = false;
                continue;
            }
            if (n.kind == PsNode::Kind::Repeat) {
                fn.reg_has_branches = true;
                if (!ensure_unique_stack_regs()) return false;
                std::vector<uint16_t> stk_entry = stk;

                // Check if Repeat body has pure-cond + single trailing If shape (fixed-point early exit!)
                bool can_break = false;
                if (!n.body.empty() && n.body.back().kind == PsNode::Kind::If) {
                    can_break = true;
                    for (size_t k = 0; k + 1 < n.body.size(); ++k) {
                        if (n.body[k].kind != PsNode::Kind::Const && n.body[k].kind != PsNode::Kind::Op) {
                            can_break = false; break;
                        }
                    }
                }

                // Snapshot state to verify if skipping trailing If leaves stack == stk_entry
                size_t code_checkpoint = fn.reg_code.size();
                emit(ROp::LoopBegin, 0, 0, 0, n.repeat_count);
                int32_t body_start = static_cast<int32_t>(fn.reg_code.size());

                // Pin stk_entry while evaluating pure-cond? No, compile_nodes will check!
                // Actually: to check `can_break` strictly, verify stack right BEFORE trailing If equals stk_entry!
                int32_t break_pc = -1;
                if (can_break) {
                    // Compile prefix (all nodes before trailing If)
                    std::vector<PsNode> prefix(n.body.begin(), n.body.end() - 1);
                    // Pin stk_entry during prefix so prefix cannot overwrite stk_entry!
                    for (uint16_t r : stk_entry) ++refcnt[r];
                    if (!compile_nodes(prefix, false, nullptr)) return false;
                    // Verify stack right before If is [stk_entry..., cond_r]
                    bool prefix_pure = (stk.size() == stk_entry.size() + 1);
                    if (prefix_pure) {
                        for (size_t s = 0; s < stk_entry.size(); ++s) {
                            if (stk[s] != stk_entry[s]) { prefix_pure = false; break; }
                        }
                    }
                    for (uint16_t r : stk_entry) release(r);
                    if (prefix_pure) {
                        std::vector<PsNode> tail_if;
                        tail_if.push_back(n.body.back());
                        if (!compile_nodes(tail_if, true, &break_pc)) return false;
                    } else {
                        // Still valid! Compile trailing If normally (no break_loop)
                        std::vector<PsNode> tail_if;
                        tail_if.push_back(n.body.back());
                        if (!compile_nodes(tail_if, false, nullptr)) return false;
                    }
                } else {
                    if (!compile_nodes(n.body, false, nullptr)) return false;
                }

                if (stk.size() != stk_entry.size()) return false;
                uint16_t phi_off = static_cast<uint16_t>(fn.reg_phis.size());
                uint16_t phi_cnt = 0;
                for (size_t s = 0; s < stk.size(); ++s) {
                    if (stk[s] != stk_entry[s]) {
                        fn.reg_phis.push_back({stk_entry[s], stk[s]});
                        ++phi_cnt;
                    }
                }
                emit(ROp::LoopEnd, 0, phi_off, phi_cnt, body_start);
                int32_t loop_end_pc = static_cast<int32_t>(fn.reg_code.size());
                if (break_pc >= 0) {
                    fn.reg_code[break_pc].arg32 = loop_end_pc;
                }
                (void)code_checkpoint;

                // Release exit regs and restore stk = stk_entry
                for (uint16_t r : stk) release(r);
                for (uint16_t r : stk_entry) ++refcnt[r];
                stk = stk_entry;
                for (uint16_t r : stk) is_const[r] = false;
                continue;
            }
        }
        return true;
    }
};

// ============================================================
// Register-IR Loop Rerolling + Fixed-Point Early Exit
// ============================================================

void reroll_reg_ir(Function& fn) {
    using ROp = Function::ROp;
    const size_t N = fn.reg_code.size();
    if (N < 12 || !fn.reg_has_branches) return;

    auto is_jump = [](ROp op) noexcept {
        return op == ROp::IfBegin || op == ROp::IfBreakLoop ||
               op == ROp::IfElseBegin || op == ROp::ElseStart || op == ROp::LoopEnd;
    };
    auto is_phi = [](ROp op) noexcept {
        return op == ROp::BlendPhi || op == ROp::IfElseMid || op == ROp::LoopEnd;
    };

    // Compute nesting depth at each instruction so we only reroll complete top-level (depth 0) regions
    std::vector<int> depth(N, 0);
    int d = 0;
    for (size_t pc = 0; pc < N; ++pc) {
        ROp op = fn.reg_code[pc].op;
        if (op == ROp::ElseStart) {
            depth[pc] = d; // depth already decremented by IfElseMid
            ++d;
            continue;
        }
        if (op == ROp::BlendPhi || op == ROp::IfElseMid || op == ROp::LoopEnd) {
            if (d > 0) --d;
            depth[pc] = d;
            continue;
        }
        depth[pc] = d;
        if (op == ROp::IfBegin || op == ROp::IfBreakLoop || op == ROp::IfElseBegin || op == ROp::LoopBegin) {
            ++d;
        }
    }

    // Per-instruction structural hash (relative jumps + phi pair contents)
    std::vector<uint64_t> h(N, 0);
    for (size_t pc = 0; pc < N; ++pc) {
        const auto& ins = fn.reg_code[pc];
        uint64_t v = static_cast<uint64_t>(ins.op) * 0x100000001b3ULL;
        v = hash_mix(v, ins.dst);
        if (is_phi(ins.op)) {
            v = hash_mix(v, ins.b);
            for (uint16_t k = 0; k < ins.b; ++k) {
                const auto& p = fn.reg_phis[ins.a + k];
                v = hash_mix(v, (static_cast<uint64_t>(p.dst) << 16) | p.src);
            }
            if (ins.op == ROp::LoopEnd) v = hash_mix(v, static_cast<uint64_t>(static_cast<int64_t>(ins.arg32) - static_cast<int64_t>(pc)));
        } else {
            v = hash_mix(v, (static_cast<uint64_t>(ins.a) << 16) | ins.b);
            int32_t a32 = is_jump(ins.op) ? (ins.arg32 - static_cast<int32_t>(pc)) : ins.arg32;
            v = hash_mix(v, static_cast<uint32_t>(a32));
        }
        h[pc] = v;
    }

    auto instr_eq = [&](size_t p1, size_t p2) noexcept -> bool {
        if (h[p1] != h[p2]) return false;
        const auto& i1 = fn.reg_code[p1];
        const auto& i2 = fn.reg_code[p2];
        if (i1.op != i2.op || i1.dst != i2.dst) return false;
        if (is_phi(i1.op)) {
            if (i1.b != i2.b) return false;
            for (uint16_t k = 0; k < i1.b; ++k) {
                const auto& a = fn.reg_phis[i1.a + k];
                const auto& b = fn.reg_phis[i2.a + k];
                if (a.dst != b.dst || a.src != b.src) return false;
            }
            if (i1.op == ROp::LoopEnd && (i1.arg32 - static_cast<int32_t>(p1)) != (i2.arg32 - static_cast<int32_t>(p2))) return false;
            return true;
        }
        if (i1.a != i2.a || i1.b != i2.b) return false;
        if (is_jump(i1.op)) {
            return (i1.arg32 - static_cast<int32_t>(p1)) == (i2.arg32 - static_cast<int32_t>(p2));
        }
        return i1.arg32 == i2.arg32;
    };

    auto has_read_a = [](ROp op) noexcept {
        return op != ROp::LoadConst && op != ROp::LoopBegin && op != ROp::LoopEnd &&
               op != ROp::BlendPhi && op != ROp::IfElseMid && op != ROp::ElseStart && op != ROp::RunU32Span;
    };
    auto has_read_b = [](ROp op) noexcept {
        return op == ROp::Add || op == ROp::Sub || op == ROp::Mul || op == ROp::Div ||
               op == ROp::Idiv || op == ROp::Mod || op == ROp::Atan || op == ROp::Exp ||
               op == ROp::Eq || op == ROp::Ne || op == ROp::Gt || op == ROp::Ge ||
               op == ROp::Lt || op == ROp::Le || op == ROp::And || op == ROp::Or ||
               op == ROp::Xor || op == ROp::Bitshift;
    };
    auto has_write_dst = [](ROp op) noexcept {
        return op != ROp::LoopBegin && op != ROp::LoopEnd && op != ROp::IfBegin &&
               op != ROp::IfBreakLoop && op != ROp::BlendPhi && op != ROp::IfElseBegin &&
               op != ROp::IfElseMid && op != ROp::ElseStart && op != ROp::RunU32Span;
    };

    std::vector<Function::RegInstr> out;
    out.reserve(N);
    bool any_rerolled = false;

    size_t pc = 0;
    while (pc < N) {
        if (depth[pc] != 0) {
            // Inside a non-rerolled outer block: just copy and wait until depth returns to 0
            // Wait: if we copy an outer block whose start was already copied, its jump targets need delta adjustment!
            // Instead, copy entire depth-0 units atomically!
            out.push_back(fn.reg_code[pc++]);
            continue;
        }

        // Try to find a repeating depth-0 chunk starting at pc
        size_t best_L = 0, best_K = 0;
        size_t max_L = std::min<size_t>(128, (N - pc) / 2);
        for (size_t L = 2; L <= max_L; ++L) {
            if (pc + L >= N || depth[pc + L] != 0) continue;
            // Verify chunk [pc, pc+L) ends cleanly at depth 0 (last instr exits back to depth 0)
            if (h[pc] != h[pc + L]) continue;
            bool m1 = true;
            for (size_t j = 0; j < L; ++j) {
                if (!instr_eq(pc + j, pc + L + j)) { m1 = false; break; }
            }
            if (!m1) continue;
            // Check internal jumps stay inside [pc, pc+L]
            bool self_contained = true;
            for (size_t j = 0; j < L; ++j) {
                const auto& ins = fn.reg_code[pc + j];
                if (is_jump(ins.op)) {
                    int32_t t = ins.arg32;
                    if (t < static_cast<int32_t>(pc) || t > static_cast<int32_t>(pc + L)) {
                        self_contained = false; break;
                    }
                }
            }
            if (!self_contained) continue;

            size_t K = 2;
            while (pc + (K + 1) * L <= N && (pc + K * L == N || depth[pc + K * L] == 0)) {
                bool m = true;
                for (size_t j = 0; j < L; ++j) {
                    if (!instr_eq(pc + j, pc + K * L + j)) { m = false; break; }
                }
                if (!m) break;
                ++K;
            }
            if (K >= 3) {
                best_L = L;
                best_K = K;
                break;
            }
        }

        if (best_K >= 3) {
            any_rerolled = true;
            // Compute read-before-write regs across [pc, pc+L)
            std::vector<bool> written(fn.reg_count, false);
            std::vector<bool> rbw(fn.reg_count, false);
            auto check_r = [&](uint16_t r) { if (r < fn.reg_count && !written[r]) rbw[r] = true; };
            bool has_ifelse_or_loop = false;
            bool direct_writes_rbw = false;
            for (size_t q = 0; q < best_L; ++q) {
                const auto& ins = fn.reg_code[pc + q];
                if (ins.op == ROp::IfElseBegin || ins.op == ROp::LoopBegin) has_ifelse_or_loop = true;
                if (has_read_a(ins.op)) check_r(ins.a);
                if (has_read_b(ins.op)) check_r(ins.b);
                if (is_phi(ins.op)) {
                    for (uint16_t k = 0; k < ins.b; ++k) check_r(fn.reg_phis[ins.a + k].src);
                }
                if (has_write_dst(ins.op) && ins.dst < fn.reg_count) written[ins.dst] = true;
                if (is_phi(ins.op)) {
                    for (uint16_t k = 0; k < ins.b; ++k) {
                        uint16_t dr = fn.reg_phis[ins.a + k].dst;
                        if (dr < fn.reg_count) written[dr] = true;
                    }
                }
            }
            for (size_t q = 0; q < best_L; ++q) {
                const auto& ins = fn.reg_code[pc + q];
                if (has_write_dst(ins.op) && ins.dst < fn.reg_count && rbw[ins.dst]) {
                    direct_writes_rbw = true;
                    break;
                }
            }
            uint16_t fixed_pt_flag = (!has_ifelse_or_loop && !direct_writes_rbw) ? 1 : 0;

            // General Brent Cycle Fast-Forward analysis:
            // Partition rbw into invariant, pure-linear-accumulator (only updated by AddConst(r, c) -> BlendPhi(r, tmp)
            // and never read by any other op), and state regs. If all state regs are dead after the loop,
            // exact periodic-orbit fast-forwarding is 100% mathematically sound!
            uint16_t meta_arg = 0;
            if (!has_ifelse_or_loop && !direct_writes_rbw && best_K >= 64) {
                // Exact backward liveness from end of function back to end of loop!
                std::vector<bool> live_after(fn.reg_count, false);
                for (uint16_t r : fn.reg_outputs) if (r < fn.reg_count) live_after[r] = true;
                size_t loop_src_end = pc + best_K * best_L;
                for (size_t q = N; q-- > loop_src_end; ) {
                    const auto& ins = fn.reg_code[q];
                    // Dead top-level If-block elimination in liveness (e.g. trailing trap whose BlendPhi dst is dead!)
                    if (ins.op == ROp::BlendPhi && depth[q] == 0) {
                        bool any_live = false;
                        for (uint16_t k = 0; k < ins.b; ++k) {
                            uint16_t dr = fn.reg_phis[ins.a + k].dst;
                            if (dr < fn.reg_count && live_after[dr]) { any_live = true; break; }
                        }
                        size_t scan = q;
                        while (scan > loop_src_end && depth[scan - 1] > 0) --scan;
                        if (!any_live) {
                            if (scan > loop_src_end && fn.reg_code[scan - 1].op == ROp::IfBegin) {
                                q = scan - 1;
                                continue;
                            }
                        } else if (scan > loop_src_end && fn.reg_code[scan - 1].op == ROp::ElseStart) {
                            // Track Else-branch locally so else-local temps (r0/r1/r2/r7) don't leak backward!
                            std::vector<bool> else_live(fn.reg_count, false);
                            for (uint16_t k = 0; k < ins.b; ++k) {
                                uint16_t sr = fn.reg_phis[ins.a + k].src;
                                if (sr < fn.reg_count) else_live[sr] = true;
                            }
                            for (size_t e = q; e-- > scan; ) {
                                const auto& ei = fn.reg_code[e];
                                if (has_write_dst(ei.op) && ei.dst < fn.reg_count) {
                                    if (!else_live[ei.dst]) continue;
                                    else_live[ei.dst] = false;
                                }
                                if (has_read_a(ei.op) && ei.a < fn.reg_count) else_live[ei.a] = true;
                                if (has_read_b(ei.op) && ei.b < fn.reg_count) else_live[ei.b] = true;
                            }
                            for (uint16_t r = 0; r < fn.reg_count; ++r) {
                                if (else_live[r]) live_after[r] = true;
                            }
                            q = scan - 1; // jumps over ElseStart right to IfElseMid!
                            continue;
                        }
                    }
                    if (ins.op == ROp::IfElseMid) {
                        // Combined IfElse unconditionally defines all its res_regs; track then-branch locally
                        // so then-local temps (like LoadConst r0/r1/r2) don't leak backward as live!
                        std::vector<bool> then_live(fn.reg_count, false);
                        for (uint16_t k = 0; k < ins.b; ++k) {
                            uint16_t dr = fn.reg_phis[ins.a + k].dst;
                            if (dr < fn.reg_count) live_after[dr] = false;
                            uint16_t sr = fn.reg_phis[ins.a + k].src;
                            if (sr < fn.reg_count) then_live[sr] = true;
                        }
                        while (q > loop_src_end && fn.reg_code[q - 1].op != ROp::IfElseBegin) {
                            --q;
                            const auto& ti = fn.reg_code[q];
                            if (has_write_dst(ti.op) && ti.dst < fn.reg_count) {
                                if (!then_live[ti.dst]) continue;
                                then_live[ti.dst] = false;
                            }
                            if (has_read_a(ti.op) && ti.a < fn.reg_count) then_live[ti.a] = true;
                            if (has_read_b(ti.op) && ti.b < fn.reg_count) then_live[ti.b] = true;
                        }
                        if (q > loop_src_end && fn.reg_code[q - 1].op == ROp::IfElseBegin) {
                            --q;
                            uint16_t cr = fn.reg_code[q].a;
                            if (cr < fn.reg_count) then_live[cr] = true;
                        }
                        for (uint16_t r = 0; r < fn.reg_count; ++r) {
                            if (then_live[r]) live_after[r] = true;
                        }
                        continue;
                    }
                    if (has_write_dst(ins.op) && ins.dst < fn.reg_count && depth[q] == 0) {
                        if (!live_after[ins.dst]) continue; // dead instruction: does not make its inputs live!
                        live_after[ins.dst] = false;
                    }
                    if (has_read_a(ins.op) && ins.a < fn.reg_count) live_after[ins.a] = true;
                    if (has_read_b(ins.op) && ins.b < fn.reg_count) live_after[ins.b] = true;
                    if (is_phi(ins.op)) {
                        for (uint16_t k = 0; k < ins.b; ++k) {
                            uint16_t sr = fn.reg_phis[ins.a + k].src;
                            if (sr < fn.reg_count) live_after[sr] = true;
                        }
                    }
                }
                // Check which rbw regs are mutated by BlendPhi
                std::vector<bool> mutated(fn.reg_count, false);
                std::vector<int> phi_writes(fn.reg_count, 0);
                std::vector<uint16_t> phi_src(fn.reg_count, 0);
                for (size_t q = 0; q < best_L; ++q) {
                    const auto& ins = fn.reg_code[pc + q];
                    if (ins.op == ROp::BlendPhi) {
                        for (uint16_t k = 0; k < ins.b; ++k) {
                            uint16_t dr = fn.reg_phis[ins.a + k].dst;
                            if (dr < fn.reg_count && rbw[dr]) {
                                mutated[dr] = true;
                                ++phi_writes[dr];
                                phi_src[dr] = fn.reg_phis[ins.a + k].src;
                            }
                        }
                    }
                }
                // Identify pure linear accumulators among mutated rbw regs
                Function::LoopMeta lm{};
                bool ok_brent = true;
                for (uint16_t r = 0; r < fn.reg_count; ++r) {
                    if (!rbw[r] || !mutated[r]) continue;
                    // Check if r is ONLY read by one AddConst(tmp, r, c) feeding its single BlendPhi
                    int reads_total = 0;
                    bool only_addconst = (phi_writes[r] == 1);
                    double step_val = 0.0;
                    for (size_t q = 0; q < best_L; ++q) {
                        const auto& ins = fn.reg_code[pc + q];
                        if (has_read_a(ins.op) && ins.a == r) {
                            ++reads_total;
                            if (ins.op == ROp::AddConst && ins.dst == phi_src[r]) {
                                step_val = fn.reg_consts[ins.arg32];
                            } else {
                                only_addconst = false;
                            }
                        }
                        if (has_read_b(ins.op) && ins.b == r) { ++reads_total; only_addconst = false; }
                        if (ins.op == ROp::BlendPhi) {
                            for (uint16_t k = 0; k < ins.b; ++k) {
                                if (fn.reg_phis[ins.a + k].src == r) only_addconst = false;
                            }
                        }
                    }
                    if (only_addconst && reads_total == 1 && step_val != 0.0 && std::isfinite(step_val)) {
                        if (lm.n_acc < 2) {
                            lm.acc_regs[lm.n_acc] = r;
                            lm.acc_step[lm.n_acc] = step_val;
                            ++lm.n_acc;
                        } else { ok_brent = false; }
                    } else {
                        if (live_after[r]) { ok_brent = false; break; }
                        if (lm.n_state < 4) lm.state_regs[lm.n_state++] = r;
                        else ok_brent = false;
                    }
                }
                if (ok_brent && lm.n_state >= 1 && lm.n_acc >= 1) {
                    fn.loop_metas.push_back(lm);
                    meta_arg = static_cast<uint16_t>(fn.loop_metas.size()); // 1-based!
                }
            }

            out.push_back({ROp::LoopBegin, 0, 0, meta_arg, fixed_pt_flag, static_cast<int32_t>(best_K)});
            int32_t body_start = static_cast<int32_t>(out.size());
            int32_t delta = body_start - static_cast<int32_t>(pc);

            // Check Single-If Early Exit (even faster than fixed-point check when single top-level If covers whole body!)
            int32_t break_if_off = -1;
            if (fixed_pt_flag) {
                for (size_t j = 0; j < best_L; ++j) {
                    if (depth[pc + j] == 0 && fn.reg_code[pc + j].op == ROp::IfBegin &&
                        fn.reg_code[pc + j].arg32 == static_cast<int32_t>(pc + best_L)) {
                        bool pure_prefix = true;
                        for (size_t q = 0; q < j; ++q) {
                            if (is_jump(fn.reg_code[pc + q].op) || is_phi(fn.reg_code[pc + q].op)) {
                                pure_prefix = false; break;
                            }
                        }
                        if (pure_prefix) break_if_off = static_cast<int32_t>(j);
                        break;
                    }
                }
            }

            for (size_t j = 0; j < best_L; ++j) {
                auto ins = fn.reg_code[pc + j];
                if (is_jump(ins.op)) ins.arg32 += delta;
                out.push_back(ins);
            }
            out.push_back({ROp::LoopEnd, 0, 0, 0, 0, body_start});
            int32_t loop_end_pc = static_cast<int32_t>(out.size());
            if (break_if_off >= 0) {
                out[static_cast<size_t>(body_start + break_if_off)].op = ROp::IfBreakLoop;
                out[static_cast<size_t>(body_start + break_if_off)].arg32 = loop_end_pc;
                out[static_cast<size_t>(body_start - 1)].b = 0; // handled directly by IfBreakLoop
            }
            pc += best_K * best_L;
        } else {
            // Copy one atomic depth-0 unit (either single straight-line instr, or full top-level control block)
            size_t unit_end = pc + 1;
            const auto& first = fn.reg_code[pc];
            if (first.op == ROp::IfBegin || first.op == ROp::IfBreakLoop ||
                first.op == ROp::IfElseBegin || first.op == ROp::LoopBegin) {
                while (unit_end < N && depth[unit_end] > 0) ++unit_end;
                // Include closing BlendPhi / LoopEnd / ElseStart+else-branch
                if (first.op == ROp::IfElseBegin && unit_end < N && fn.reg_code[unit_end].op == ROp::IfElseMid) {
                    ++unit_end; // IfElseMid
                    if (unit_end < N && fn.reg_code[unit_end].op == ROp::ElseStart) {
                        ++unit_end;
                        while (unit_end < N && depth[unit_end] > 0) ++unit_end;
                        if (unit_end < N && fn.reg_code[unit_end].op == ROp::BlendPhi) ++unit_end;
                    }
                } else if (unit_end < N && (fn.reg_code[unit_end].op == ROp::BlendPhi || fn.reg_code[unit_end].op == ROp::LoopEnd)) {
                    ++unit_end;
                }
            }
            int32_t delta = static_cast<int32_t>(out.size()) - static_cast<int32_t>(pc);
            for (size_t j = pc; j < unit_end; ++j) {
                auto ins = fn.reg_code[j];
                if (is_jump(ins.op)) ins.arg32 += delta;
                out.push_back(ins);
            }
            pc = unit_end;
        }
    }
    if (any_rerolled) {
        fn.reg_code = std::move(out);
    }
}

// ============================================================
// Proven-Safe Unsigned 32-Bit Straight-Line Span Optimizer
// ============================================================

struct IntInterval {
    bool is_u32 = false;
    bool has_float_bounds = false;
    uint64_t lo = 0;
    uint64_t hi = 0;
    double flo = 0.0;
    double fhi = 0.0;
};

inline uint64_t next_pow2_mask(uint64_t v) noexcept {
    if (v == 0) return 0;
    uint64_t m = 1;
    while (m < v) m = (m << 1) | 1;
    return m;
}

void optimize_u32_spans(Function& fn) {
    using ROp = Function::ROp;
    using U32Op = Function::U32Op;

    const size_t N = fn.reg_code.size();
    if (N < 64) return;

    std::vector<IntInterval> iv(fn.reg_count);
    for (int i = 0; i < fn.m && i < fn.reg_count; ++i) {
        double d0 = fn.domain[2 * i], d1 = fn.domain[2 * i + 1];
        if (std::isfinite(d0) && std::isfinite(d1) && std::abs(d0) <= 1e7 && std::abs(d1) <= 1e7) {
            iv[i].has_float_bounds = true;
            iv[i].flo = std::min(d0, d1);
            iv[i].fhi = std::max(d0, d1);
        }
    }

    // Track per-instruction eligibility for U32 promotion
    std::vector<bool> ok_u32(N, false);
    for (size_t pc = 0; pc < N; ++pc) {
        const auto& ins = fn.reg_code[pc];
        auto invalidate_all = [&]() {
            for (auto& x : iv) x = {};
        };
        switch (ins.op) {
        case ROp::LoopBegin: case ROp::LoopEnd:
        case ROp::IfBegin: case ROp::IfBreakLoop: case ROp::BlendPhi:
        case ROp::IfElseBegin: case ROp::IfElseMid: case ROp::ElseStart:
        case ROp::RunU32Span:
            invalidate_all();
            break;
        case ROp::LoadConst: {
            double c = fn.reg_consts[ins.arg32];
            iv[ins.dst] = {};
            iv[ins.dst].has_float_bounds = std::isfinite(c);
            iv[ins.dst].flo = iv[ins.dst].fhi = c;
            if (std::isfinite(c) && std::trunc(c) == c && c >= 0.0 && c <= 4294967295.0) {
                iv[ins.dst].is_u32 = true;
                iv[ins.dst].lo = iv[ins.dst].hi = static_cast<uint64_t>(c);
                ok_u32[pc] = true;
            }
            break;
        }
        case ROp::Mov:
            iv[ins.dst] = iv[ins.a];
            ok_u32[pc] = iv[ins.a].is_u32;
            break;
        case ROp::Floor: case ROp::Truncate: case ROp::Cvi: case ROp::Ceiling: {
            auto src = iv[ins.a];
            iv[ins.dst] = {};
            if (src.is_u32) {
                iv[ins.dst] = src;
                ok_u32[pc] = true;
            } else if (src.has_float_bounds && src.flo >= 0.0 && src.fhi <= 4294967294.0) {
                iv[ins.dst].is_u32 = true;
                iv[ins.dst].lo = static_cast<uint64_t>(std::floor(src.flo));
                iv[ins.dst].hi = static_cast<uint64_t>(std::ceil(src.fhi));
                // This converts float -> u32, so it runs in f64 right BEFORE a U32 span!
                ok_u32[pc] = false;
            }
            break;
        }
        case ROp::Add: {
            auto A = iv[ins.a], B = iv[ins.b];
            iv[ins.dst] = {};
            if (A.is_u32 && B.is_u32 && A.hi + B.hi <= 0xFFFFFFFFULL) {
                iv[ins.dst] = {true, true, A.lo + B.lo, A.hi + B.hi, 0, 0};
                ok_u32[pc] = true;
            }
            break;
        }
        case ROp::Sub: {
            auto A = iv[ins.a], B = iv[ins.b];
            iv[ins.dst] = {};
            if (A.is_u32 && B.is_u32 && A.lo >= B.hi) {
                iv[ins.dst] = {true, true, A.lo - B.hi, A.hi - B.lo, 0, 0};
                ok_u32[pc] = true;
            }
            break;
        }
        case ROp::Mul: {
            auto A = iv[ins.a], B = iv[ins.b];
            iv[ins.dst] = {};
            if (A.is_u32 && B.is_u32 && A.hi * B.hi <= 0xFFFFFFFFULL) {
                iv[ins.dst] = {true, true, A.lo * B.lo, A.hi * B.hi, 0, 0};
                ok_u32[pc] = true;
            }
            break;
        }
        case ROp::AddConst: {
            auto A = iv[ins.a];
            double c = fn.reg_consts[ins.arg32];
            iv[ins.dst] = {};
            if (A.is_u32 && std::trunc(c) == c && c >= 0.0 && c <= 4294967295.0) {
                uint64_t cu = static_cast<uint64_t>(c);
                if (A.hi + cu <= 0xFFFFFFFFULL) {
                    iv[ins.dst] = {true, true, A.lo + cu, A.hi + cu, 0, 0};
                    ok_u32[pc] = true;
                }
            } else if (A.has_float_bounds && std::isfinite(c)) {
                iv[ins.dst].has_float_bounds = true;
                iv[ins.dst].flo = A.flo + c;
                iv[ins.dst].fhi = A.fhi + c;
            }
            break;
        }
        case ROp::MulConst: {
            auto A = iv[ins.a];
            double c = fn.reg_consts[ins.arg32];
            iv[ins.dst] = {};
            if (A.is_u32 && std::trunc(c) == c && c >= 0.0 && c <= 4294967295.0) {
                uint64_t cu = static_cast<uint64_t>(c);
                if (A.hi * cu <= 0xFFFFFFFFULL) {
                    iv[ins.dst] = {true, true, A.lo * cu, A.hi * cu, 0, 0};
                    ok_u32[pc] = true;
                }
            } else if (A.has_float_bounds && std::isfinite(c)) {
                double p0 = A.flo * c, p1 = A.fhi * c;
                iv[ins.dst].has_float_bounds = true;
                iv[ins.dst].flo = std::min(p0, p1);
                iv[ins.dst].fhi = std::max(p0, p1);
            }
            break;
        }
        case ROp::AndConst: {
            auto A = iv[ins.a];
            iv[ins.dst] = {};
            if (A.is_u32 && ins.arg32 >= 0) {
                uint64_t m = static_cast<uint64_t>(ins.arg32);
                iv[ins.dst] = {true, true, 0, std::min(A.hi, m), 0, 0};
                ok_u32[pc] = true;
            }
            break;
        }
        case ROp::XorConst: {
            auto A = iv[ins.a];
            iv[ins.dst] = {};
            if (A.is_u32 && A.hi <= 0x7FFFFFFFULL && ins.arg32 >= 0) {
                uint64_t m = next_pow2_mask(std::max<uint64_t>(A.hi, static_cast<uint64_t>(ins.arg32)));
                if (m <= 0x7FFFFFFFULL) {
                    iv[ins.dst] = {true, true, 0, m, 0, 0};
                    ok_u32[pc] = true;
                }
            }
            break;
        }
        case ROp::And: case ROp::Or: case ROp::Xor: {
            auto A = iv[ins.a], B = iv[ins.b];
            iv[ins.dst] = {};
            if (A.is_u32 && B.is_u32 && A.hi <= 0x7FFFFFFFULL && B.hi <= 0x7FFFFFFFULL) {
                uint64_t hi = (ins.op == ROp::And) ? std::min(A.hi, B.hi)
                                                   : next_pow2_mask(std::max(A.hi, B.hi));
                iv[ins.dst] = {true, true, 0, hi, 0, 0};
                ok_u32[pc] = true;
            }
            break;
        }
        case ROp::ModConst: {
            auto A = iv[ins.a];
            double p = fn.reg_consts[ins.arg32];
            iv[ins.dst] = {};
            if (A.is_u32 && p >= 2.0 && p <= 2147483647.0 && std::trunc(p) == p) {
                uint64_t pu = static_cast<uint64_t>(p);
                iv[ins.dst] = {true, true, 0, pu - 1, 0, 0};
                ok_u32[pc] = true;
            }
            break;
        }
        default:
            iv[ins.dst] = {};
            break;
        }
    }

    // Extract maximal contiguous spans of >= 64 U32 ops
    std::vector<Function::RegInstr> new_code;
    new_code.reserve(N);
    size_t pc = 0;
    while (pc < N) {
        if (!ok_u32[pc]) {
            new_code.push_back(fn.reg_code[pc++]);
            continue;
        }
        size_t end = pc;
        while (end < N && ok_u32[end]) ++end;
        if (end - pc < 64) {
            for (size_t k = pc; k < end; ++k) new_code.push_back(fn.reg_code[k]);
            pc = end;
            continue;
        }

        // Compute in_regs (read before written) and out_regs (written in span, and live after or conservative all written)
        Function::U32Span span;
        std::vector<bool> written(fn.reg_count, false);
        std::vector<bool> is_in(fn.reg_count, false);
        auto mark_read = [&](uint16_t r) {
            if (!written[r] && !is_in[r]) { is_in[r] = true; span.in_regs.push_back(r); }
        };
        // Convert to U32Instr with 2-op peephole fusion!
        std::vector<Function::U32Instr> raw;
        raw.reserve(end - pc);
        for (size_t k = pc; k < end; ++k) {
            const auto& ins = fn.reg_code[k];
            Function::U32Instr u{};
            u.dst = ins.dst;
            u.a = ins.a;
            u.b = ins.b;
            switch (ins.op) {
            case ROp::LoadConst:
                u.op = U32Op::LoadConst;
                u.arg32 = static_cast<uint32_t>(fn.reg_consts[ins.arg32]);
                break;
            case ROp::Mov:
            case ROp::Floor: case ROp::Truncate: case ROp::Cvi: case ROp::Ceiling:
                mark_read(ins.a);
                u.op = U32Op::Mov;
                break;
            case ROp::Add: mark_read(ins.a); mark_read(ins.b); u.op = U32Op::Add; break;
            case ROp::Sub: mark_read(ins.a); mark_read(ins.b); u.op = U32Op::Sub; break;
            case ROp::Mul: mark_read(ins.a); mark_read(ins.b); u.op = U32Op::Mul; break;
            case ROp::And: mark_read(ins.a); mark_read(ins.b); u.op = U32Op::And; break;
            case ROp::Or:  mark_read(ins.a); mark_read(ins.b); u.op = U32Op::Or;  break;
            case ROp::Xor: mark_read(ins.a); mark_read(ins.b); u.op = U32Op::Xor; break;
            case ROp::AddConst:
                mark_read(ins.a);
                u.op = U32Op::AddConst;
                u.arg32 = static_cast<uint32_t>(fn.reg_consts[ins.arg32]);
                break;
            case ROp::MulConst:
                mark_read(ins.a);
                u.op = U32Op::MulConst;
                u.arg32 = static_cast<uint32_t>(fn.reg_consts[ins.arg32]);
                break;
            case ROp::AndConst:
                mark_read(ins.a);
                u.op = U32Op::AndConst;
                u.arg32 = static_cast<uint32_t>(ins.arg32);
                break;
            case ROp::XorConst:
                mark_read(ins.a);
                u.op = U32Op::XorConst;
                u.arg32 = static_cast<uint32_t>(ins.arg32);
                break;
            case ROp::ModConst: {
                mark_read(ins.a);
                uint32_t P = static_cast<uint32_t>(fn.reg_consts[ins.arg32]);
                if (P > 0 && (P & (P - 1u)) == 0u) {
                    u.op = U32Op::AndConst;
                    u.arg32 = P - 1u;
                } else {
                    u.op = U32Op::ModConst;
                    u.arg32 = P;
                    u.imm2 = static_cast<uint32_t>((1ULL << 32) / static_cast<uint64_t>(P));
                }
                break;
            }
            default: break;
            }
            written[ins.dst] = true;
            raw.push_back(u);
        }

        // Compute liveness after span to only convert live out_regs back to f64
        std::vector<bool> live_after(fn.reg_count, false);
        for (uint16_t r : fn.reg_outputs) if (r < fn.reg_count) live_after[r] = true;
        bool has_later_loop = false;
        for (size_t k = end; k < N; ++k) {
            const auto& ins = fn.reg_code[k];
            if (ins.a < fn.reg_count) live_after[ins.a] = true;
            if (ins.b < fn.reg_count) live_after[ins.b] = true;
            if (ins.op == ROp::BlendPhi || ins.op == ROp::IfElseMid || ins.op == ROp::LoopEnd) {
                if (ins.op == ROp::LoopEnd) has_later_loop = true;
                size_t p_start = static_cast<size_t>(ins.a);
                size_t p_cnt = static_cast<size_t>(ins.b);
                for (size_t pi = 0; pi < p_cnt && p_start + pi < fn.reg_phis.size(); ++pi) {
                    const auto& ph = fn.reg_phis[p_start + pi];
                    if (ph.dst < fn.reg_count) live_after[ph.dst] = true;
                    if (ph.src < fn.reg_count) live_after[ph.src] = true;
                }
            }
        }
        for (uint16_t r = 0; r < fn.reg_count; ++r) {
            if (written[r] && (live_after[r] || has_later_loop)) span.out_regs.push_back(r);
        }

        // Peephole pass 1: fuse adjacent U32 pairs when intermediate dst is immediately overwritten!
        std::vector<Function::U32Instr> mid;
        mid.reserve(raw.size());
        for (size_t i = 0; i < raw.size(); ++i) {
            const auto& u0 = raw[i];
            if (i + 1 < raw.size()) {
                const auto& u1 = raw[i + 1];
                if (u0.op == U32Op::Mul && u0.a == u0.b && u1.op == U32Op::AddConst &&
                    u1.a == u0.dst && u1.dst == u0.dst) {
                    mid.push_back({U32Op::SqAddConst, 0, u1.dst, u0.a, 0, u1.arg32, 0, 0, 0});
                    ++i; continue;
                }
                if (u0.op == U32Op::MulConst && u1.op == U32Op::AddConst &&
                    u1.a == u0.dst && u1.dst == u0.dst) {
                    mid.push_back({U32Op::MulAddConst, 0, u1.dst, u0.a, 0, u1.arg32, u0.arg32, 0, 0});
                    ++i; continue;
                }
                if (u0.op == U32Op::Xor && u1.op == U32Op::AndConst &&
                    u1.a == u0.dst && u1.dst == u0.dst) {
                    mid.push_back({U32Op::XorAndConst, 0, u1.dst, u0.a, u0.b, u1.arg32, 0, 0, 0});
                    ++i; continue;
                }
                if (u0.op == U32Op::Add && u1.op == U32Op::AndConst &&
                    u1.a == u0.dst && u1.dst == u0.dst) {
                    mid.push_back({U32Op::AddAndConst, 0, u1.dst, u0.a, u0.b, u1.arg32, 0, 0, 0});
                    ++i; continue;
                }
                if (u0.op == U32Op::Xor && u1.op == U32Op::ModConst &&
                    u1.a == u0.dst && u1.dst == u0.dst) {
                    mid.push_back({U32Op::XorModConst, 0, u1.dst, u0.a, u0.b, u1.arg32, u1.imm2, 0, 0});
                    ++i; continue;
                }
                if (u0.op == U32Op::Add && u1.op == U32Op::ModConst &&
                    u1.a == u0.dst && u1.dst == u0.dst) {
                    mid.push_back({U32Op::AddModConst, 0, u1.dst, u0.a, u0.b, u1.arg32, u1.imm2, 0, 0});
                    ++i; continue;
                }
            }
            mid.push_back(u0);
        }

        // Peephole pass 2: fuse full Feistel rounds (SqAddConst/MulAddConst + Add/Xor + And/Mod)
        // when the temporary register u0.dst is dead immediately after u1!
        std::vector<uint8_t> dst_dead_after_next(mid.size(), 0);
        {
            std::vector<uint8_t> live(fn.reg_count, 0);
            for (uint16_t r : span.out_regs) if (r < fn.reg_count) live[r] = 1;
            for (size_t i = mid.size(); i-- > 0;) {
                const auto& u = mid[i];
                if (i > 0) {
                    uint16_t t = mid[i - 1].dst;
                    // If u overwrites t, or t is not live after u, then t is dead after u!
                    if (u.dst == t || (t < fn.reg_count && !live[t])) {
                        dst_dead_after_next[i - 1] = 1;
                    }
                }
                if (u.dst < fn.reg_count) live[u.dst] = 0;
                if (u.op != U32Op::LoadConst && u.a < fn.reg_count) live[u.a] = 1;
                if ((u.op == U32Op::Add || u.op == U32Op::Sub || u.op == U32Op::Mul ||
                     u.op == U32Op::And || u.op == U32Op::Or || u.op == U32Op::Xor ||
                     u.op == U32Op::XorAndConst || u.op == U32Op::AddAndConst ||
                     u.op == U32Op::XorModConst || u.op == U32Op::AddModConst) && u.b < fn.reg_count) {
                    live[u.b] = 1;
                }
            }
        }
        span.code.reserve(mid.size());
        for (size_t i = 0; i < mid.size(); ++i) {
            const auto& u0 = mid[i];
            if (i + 1 < mid.size() && dst_dead_after_next[i] &&
                (u0.op == U32Op::SqAddConst || u0.op == U32Op::MulAddConst)) {
                const auto& u1 = mid[i + 1];
                bool is_comb = (u1.op == U32Op::AddAndConst || u1.op == U32Op::XorAndConst ||
                                u1.op == U32Op::AddModConst || u1.op == U32Op::XorModConst);
                if (is_comb && (u1.a == u0.dst || u1.b == u0.dst) && !(u1.a == u0.dst && u1.b == u0.dst)) {
                    uint16_t other = (u1.a == u0.dst) ? u1.b : u1.a;
                    U32Op fop = U32Op::FeistelSqAddAnd;
                    if (u0.op == U32Op::SqAddConst) {
                        if (u1.op == U32Op::AddAndConst) fop = U32Op::FeistelSqAddAnd;
                        else if (u1.op == U32Op::XorAndConst) fop = U32Op::FeistelSqXorAnd;
                        else if (u1.op == U32Op::AddModConst) fop = U32Op::FeistelSqAddMod;
                        else fop = U32Op::FeistelSqXorMod;
                    } else {
                        if (u1.op == U32Op::AddAndConst) fop = U32Op::FeistelMulAddAnd;
                        else if (u1.op == U32Op::XorAndConst) fop = U32Op::FeistelMulXorAnd;
                        else if (u1.op == U32Op::AddModConst) fop = U32Op::FeistelMulAddMod;
                        else fop = U32Op::FeistelMulXorMod;
                    }
                    span.code.push_back({fop, 0, u1.dst, u0.a, other, u1.arg32, u1.imm2, u0.arg32, u0.imm2});
                    ++i; continue;
                }
            }
            span.code.push_back(u0);
        }

        int32_t span_idx = static_cast<int32_t>(fn.u32_spans.size());
        fn.u32_spans.push_back(std::move(span));
        new_code.push_back({ROp::RunU32Span, 0, 0, 0, 0, span_idx});
        pc = end;
    }
    fn.reg_code = std::move(new_code);
}

// ============================================================
// Columnar AVX2 Batch Executor
// ============================================================

#if defined(__AVX2__)

// Exact 4-wide AVX2 sin/cos in degrees (range-reduced by exact integer 90.0 -> [-45, 45] deg)
inline __m256d sin_cos_deg_avx2(__m256d deg, bool is_cos) noexcept {
    const __m256d vinv90 = _mm256_set1_pd(1.0 / 90.0);
    const __m256d v90 = _mm256_set1_pd(90.0);
    const __m256d vd2r = _mm256_set1_pd(3.14159265358979323846 / 180.0);
    const __m256d vone = _mm256_set1_pd(1.0);
    const __m256d vzero = _mm256_setzero_pd();
    const __m256d vsign = _mm256_set1_pd(-0.0);

    __m256d q = _mm256_round_pd(_mm256_mul_pd(deg, vinv90), _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
    __m256d rem = _mm256_sub_pd(deg, _mm256_mul_pd(q, v90));
    __m256d x = _mm256_mul_pd(rem, vd2r);
    __m256d x2 = _mm256_mul_pd(x, x);

    // Degree-13 Taylor for sin(x) and degree-12 Taylor for cos(x) on |x| <= pi/4 (< 1e-16 error)
    __m256d s = _mm256_set1_pd(1.0 / 6227020800.0);
    s = _mm256_add_pd(_mm256_mul_pd(s, x2), _mm256_set1_pd(-1.0 / 39916800.0));
    s = _mm256_add_pd(_mm256_mul_pd(s, x2), _mm256_set1_pd(1.0 / 362880.0));
    s = _mm256_add_pd(_mm256_mul_pd(s, x2), _mm256_set1_pd(-1.0 / 5040.0));
    s = _mm256_add_pd(_mm256_mul_pd(s, x2), _mm256_set1_pd(1.0 / 120.0));
    s = _mm256_add_pd(_mm256_mul_pd(s, x2), _mm256_set1_pd(-1.0 / 6.0));
    s = _mm256_add_pd(x, _mm256_mul_pd(_mm256_mul_pd(x, x2), s));

    __m256d c = _mm256_set1_pd(1.0 / 479001600.0);
    c = _mm256_add_pd(_mm256_mul_pd(c, x2), _mm256_set1_pd(-1.0 / 3628800.0));
    c = _mm256_add_pd(_mm256_mul_pd(c, x2), _mm256_set1_pd(1.0 / 40320.0));
    c = _mm256_add_pd(_mm256_mul_pd(c, x2), _mm256_set1_pd(-1.0 / 720.0));
    c = _mm256_add_pd(_mm256_mul_pd(c, x2), _mm256_set1_pd(1.0 / 24.0));
    c = _mm256_add_pd(_mm256_mul_pd(c, x2), _mm256_set1_pd(-0.5));
    c = _mm256_add_pd(vone, _mm256_mul_pd(x2, c));

    // Quadrant index qi = (q + (is_cos ? 1 : 0)) mod 4 in {0, 1, 2, 3}
    __m256d q_adj = is_cos ? _mm256_add_pd(q, vone) : q;
    __m256d q4 = _mm256_sub_pd(q_adj, _mm256_mul_pd(_mm256_floor_pd(_mm256_mul_pd(q_adj, _mm256_set1_pd(0.25))), _mm256_set1_pd(4.0)));
    // bit 0: q4 == 1 || q4 == 3 -> select cos; bit 1: q4 >= 2 -> negate
    __m256d use_cos = _mm256_or_pd(_mm256_cmp_pd(q4, vone, _CMP_EQ_OQ), _mm256_cmp_pd(q4, _mm256_set1_pd(3.0), _CMP_EQ_OQ));
    __m256d neg_m = _mm256_cmp_pd(q4, _mm256_set1_pd(1.5), _CMP_GT_OQ);
    __m256d res = _mm256_blendv_pd(s, c, use_cos);
    res = _mm256_xor_pd(res, _mm256_and_pd(neg_m, vsign));
    (void)vzero;
    return res;
}

inline __m256i barrett_mod_u32x8(__m256i a, __m256i vP, __m256i vM) noexcept {
    // q_even in lanes 0,2,4,6: mul_epu32(a, vM) >> 32
    __m256i pe = _mm256_srli_epi64(_mm256_mul_epu32(a, vM), 32);
    // q_odd in lanes 1,3,5,7: mul_epu32(a >> 32, vM) & 0xFFFFFFFF00000000
    __m256i po = _mm256_mul_epu32(_mm256_srli_epi64(a, 32), vM);
    __m256i q = _mm256_blend_epi32(pe, po, 0xAA);
    __m256i r = _mm256_sub_epi32(a, _mm256_mullo_epi32(q, vP));
    return _mm256_min_epu32(r, _mm256_sub_epi32(r, vP));
}

template <int MAX_NVEC>
void run_u32_span_avx2(const Function::U32Span& span, __m256d* regs_f64, int reg_stride,
                       int nvec_f64) {
    // Each 2 f64 vectors (8 pixels) pack into 1 __m256i (8 uint32 lanes)!
    constexpr int MAX_IVEC = (MAX_NVEC + 1) / 2;
    const int nivec = (nvec_f64 + 1) / 2;

    // Allocate compact L1-hot u32 register file in thread_local scratch (zero stack bloat!)
    uint16_t max_r = 0;
    for (uint16_t r : span.in_regs) max_r = std::max(max_r, r);
    for (uint16_t r : span.out_regs) max_r = std::max(max_r, r);
    for (const auto& u : span.code) {
        max_r = std::max({max_r, u.dst, u.a, u.b});
    }
    const int nregs = static_cast<int>(max_r) + 1;
    struct alignas(32) AlignedM256i { __m256i v; };
    thread_local std::vector<AlignedM256i> tl_iregs;
    const size_t need_iregs = static_cast<size_t>(nregs) * MAX_IVEC;
    if (tl_iregs.size() < need_iregs) tl_iregs.resize(need_iregs);
    __m256i* iregs = reinterpret_cast<__m256i*>(tl_iregs.data());

    // Pack f64 -> u32 across full [0, 2^32 - 1] range without signed 2^31 saturation
    const __m256d v2p31 = _mm256_set1_pd(2147483648.0);
    alignas(16) static constexpr int32_t SIGN_XOR_LUT[16][4] = {
        {0,0,0,0}, {INT32_MIN,0,0,0}, {0,INT32_MIN,0,0}, {INT32_MIN,INT32_MIN,0,0},
        {0,0,INT32_MIN,0}, {INT32_MIN,0,INT32_MIN,0}, {0,INT32_MIN,INT32_MIN,0}, {INT32_MIN,INT32_MIN,INT32_MIN,0},
        {0,0,0,INT32_MIN}, {INT32_MIN,0,0,INT32_MIN}, {0,INT32_MIN,0,INT32_MIN}, {INT32_MIN,INT32_MIN,0,INT32_MIN},
        {0,0,INT32_MIN,INT32_MIN}, {INT32_MIN,0,INT32_MIN,INT32_MIN}, {0,INT32_MIN,INT32_MIN,INT32_MIN}, {INT32_MIN,INT32_MIN,INT32_MIN,INT32_MIN}
    };
    auto cvt_pd_to_u32 = [&](__m256d d) noexcept -> __m128i {
        __m256d ge = _mm256_cmp_pd(d, v2p31, _CMP_GE_OQ);
        int mask = _mm256_movemask_pd(ge);
        if (mask == 0) return _mm256_cvttpd_epi32(d);
        __m256d adj = _mm256_sub_pd(d, _mm256_and_pd(ge, v2p31));
        __m128i sxor = _mm_load_si128(reinterpret_cast<const __m128i*>(SIGN_XOR_LUT[mask]));
        return _mm_xor_si128(_mm256_cvttpd_epi32(adj), sxor);
    };
    for (uint16_t r : span.in_regs) {
        const __m256d* src = regs_f64 + static_cast<size_t>(r) * reg_stride;
        __m256i* dst = iregs + static_cast<size_t>(r) * MAX_IVEC;
        for (int iv = 0; iv < nivec; ++iv) {
            __m128i lo = cvt_pd_to_u32(src[2 * iv]);
            __m128i hi = (2 * iv + 1 < nvec_f64) ? cvt_pd_to_u32(src[2 * iv + 1]) : _mm_setzero_si128();
            dst[iv] = _mm256_set_m128i(hi, lo);
        }
    }

    using U32Op = Function::U32Op;
    const auto* code = span.code.data();
    const size_t clen = span.code.size();

    auto is_feistel_op = [](U32Op op) noexcept -> bool {
        return op == U32Op::FeistelSqAddAnd || op == U32Op::FeistelSqXorAnd ||
               op == U32Op::FeistelSqAddMod || op == U32Op::FeistelSqXorMod ||
               op == U32Op::FeistelMulAddAnd || op == U32Op::FeistelMulXorAnd ||
               op == U32Op::FeistelMulAddMod || op == U32Op::FeistelMulXorMod;
    };

    for (size_t pc = 0; pc < clen; ++pc) {
        // Pinned-register 4x-interleaved AVX2 Feistel chain kernel (enigma: zero L1 traffic across 2000 rounds!)
        if (is_feistel_op(code[pc].op) && pc + 3 < clen) {
            uint16_t r0 = code[pc].a;
            uint16_t r1 = code[pc].b;
            if (r0 != r1 && (code[pc].dst == r0 || code[pc].dst == r1)) {
                size_t end_pc = pc + 1;
                while (end_pc < clen && is_feistel_op(code[end_pc].op)) {
                    const auto& u = code[end_pc];
                    if ((u.dst == r0 || u.dst == r1) && (u.a == r0 || u.a == r1) && (u.b == r0 || u.b == r1) && u.a != u.b) {
                        ++end_pc;
                    } else break;
                }
                if (end_pc - pc >= 4) {
                    __m256i* R0 = iregs + static_cast<size_t>(r0) * MAX_IVEC;
                    __m256i* R1 = iregs + static_cast<size_t>(r1) * MAX_IVEC;
                    auto run_one_round = [](__m256i& x0, __m256i& x1, const auto& u, uint16_t reg0) noexcept {
                        __m256i a = (u.a == reg0) ? x0 : x1;
                        __m256i b = (u.b == reg0) ? x0 : x1;
                        __m256i t;
                        if (u.op == U32Op::FeistelSqAddAnd || u.op == U32Op::FeistelSqXorAnd ||
                            u.op == U32Op::FeistelSqAddMod || u.op == U32Op::FeistelSqXorMod) {
                            t = _mm256_add_epi32(_mm256_mullo_epi32(a, a), _mm256_set1_epi32(static_cast<int32_t>(u.imm3)));
                        } else {
                            t = _mm256_add_epi32(_mm256_mullo_epi32(a, _mm256_set1_epi32(static_cast<int32_t>(u.imm4))),
                                                 _mm256_set1_epi32(static_cast<int32_t>(u.imm3)));
                        }
                        __m256i s = (u.op == U32Op::FeistelSqXorAnd || u.op == U32Op::FeistelSqXorMod ||
                                     u.op == U32Op::FeistelMulXorAnd || u.op == U32Op::FeistelMulXorMod)
                                    ? _mm256_xor_si256(t, b) : _mm256_add_epi32(t, b);
                        __m256i res;
                        if (u.op == U32Op::FeistelSqAddMod || u.op == U32Op::FeistelSqXorMod ||
                            u.op == U32Op::FeistelMulAddMod || u.op == U32Op::FeistelMulXorMod) {
                            res = barrett_mod_u32x8(s, _mm256_set1_epi32(static_cast<int32_t>(u.arg32)),
                                                       _mm256_set1_epi32(static_cast<int32_t>(u.imm2)));
                        } else {
                            res = _mm256_and_si256(s, _mm256_set1_epi32(static_cast<int32_t>(u.arg32)));
                        }
                        if (u.dst == reg0) x0 = res; else x1 = res;
                    };
                    int iv = 0;
                    for (; iv + 4 <= nivec; iv += 4) {
                        __m256i x0_0 = R0[iv], x0_1 = R0[iv + 1], x0_2 = R0[iv + 2], x0_3 = R0[iv + 3];
                        __m256i x1_0 = R1[iv], x1_1 = R1[iv + 1], x1_2 = R1[iv + 2], x1_3 = R1[iv + 3];
                        for (size_t k = pc; k < end_pc; ++k) {
                            const auto& u = code[k];
                            run_one_round(x0_0, x1_0, u, r0);
                            run_one_round(x0_1, x1_1, u, r0);
                            run_one_round(x0_2, x1_2, u, r0);
                            run_one_round(x0_3, x1_3, u, r0);
                        }
                        R0[iv] = x0_0; R0[iv + 1] = x0_1; R0[iv + 2] = x0_2; R0[iv + 3] = x0_3;
                        R1[iv] = x1_0; R1[iv + 1] = x1_1; R1[iv + 2] = x1_2; R1[iv + 3] = x1_3;
                    }
                    for (; iv < nivec; ++iv) {
                        __m256i x0 = R0[iv], x1 = R1[iv];
                        for (size_t k = pc; k < end_pc; ++k) run_one_round(x0, x1, code[k], r0);
                        R0[iv] = x0; R1[iv] = x1;
                    }
                    pc = end_pc - 1;
                    continue;
                }
            }
        }
        const auto ins = code[pc];
        __m256i* D = iregs + static_cast<size_t>(ins.dst) * MAX_IVEC;
        const __m256i* A = iregs + static_cast<size_t>(ins.a) * MAX_IVEC;
        const __m256i* B = iregs + static_cast<size_t>(ins.b) * MAX_IVEC;

        switch (ins.op) {
        case U32Op::LoadConst: {
            __m256i vc = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) D[i] = vc;
            break;
        }
        case U32Op::Mov:
            for (int i = 0; i < nivec; ++i) D[i] = A[i];
            break;
        case U32Op::Add:
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_add_epi32(A[i], B[i]);
            break;
        case U32Op::Sub:
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_sub_epi32(A[i], B[i]);
            break;
        case U32Op::Mul:
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_mullo_epi32(A[i], B[i]);
            break;
        case U32Op::And:
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_and_si256(A[i], B[i]);
            break;
        case U32Op::Or:
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_or_si256(A[i], B[i]);
            break;
        case U32Op::Xor:
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_xor_si256(A[i], B[i]);
            break;
        case U32Op::AddConst: {
            __m256i vc = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_add_epi32(A[i], vc);
            break;
        }
        case U32Op::MulConst: {
            __m256i vc = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_mullo_epi32(A[i], vc);
            break;
        }
        case U32Op::AndConst: {
            __m256i vm = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_and_si256(A[i], vm);
            break;
        }
        case U32Op::XorConst: {
            __m256i vm = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) D[i] = _mm256_xor_si256(A[i], vm);
            break;
        }
        case U32Op::ModConst: {
            __m256i vP = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            __m256i vM = _mm256_set1_epi32(static_cast<int32_t>(ins.imm2));
            for (int i = 0; i < nivec; ++i) D[i] = barrett_mod_u32x8(A[i], vP, vM);
            break;
        }
        case U32Op::SqAddConst: {
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) {
                __m256i a = A[i];
                D[i] = _mm256_add_epi32(_mm256_mullo_epi32(a, a), vk);
            }
            break;
        }
        case U32Op::MulAddConst: {
            __m256i vc = _mm256_set1_epi32(static_cast<int32_t>(ins.imm2));
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) {
                D[i] = _mm256_add_epi32(_mm256_mullo_epi32(A[i], vc), vk);
            }
            break;
        }
        case U32Op::XorAndConst: {
            __m256i vm = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) {
                D[i] = _mm256_and_si256(_mm256_xor_si256(A[i], B[i]), vm);
            }
            break;
        }
        case U32Op::AddAndConst: {
            __m256i vm = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) {
                D[i] = _mm256_and_si256(_mm256_add_epi32(A[i], B[i]), vm);
            }
            break;
        }
        case U32Op::XorModConst: {
            __m256i vP = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            __m256i vM = _mm256_set1_epi32(static_cast<int32_t>(ins.imm2));
            for (int i = 0; i < nivec; ++i) {
                D[i] = barrett_mod_u32x8(_mm256_xor_si256(A[i], B[i]), vP, vM);
            }
            break;
        }
        case U32Op::AddModConst: {
            __m256i vP = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            __m256i vM = _mm256_set1_epi32(static_cast<int32_t>(ins.imm2));
            for (int i = 0; i < nivec; ++i) {
                D[i] = barrett_mod_u32x8(_mm256_add_epi32(A[i], B[i]), vP, vM);
            }
            break;
        }
        case U32Op::FeistelSqAddAnd: {
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.imm3));
            __m256i vm = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) {
                __m256i a = A[i];
                __m256i t = _mm256_add_epi32(_mm256_mullo_epi32(a, a), vk);
                D[i] = _mm256_and_si256(_mm256_add_epi32(t, B[i]), vm);
            }
            break;
        }
        case U32Op::FeistelSqXorAnd: {
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.imm3));
            __m256i vm = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) {
                __m256i a = A[i];
                __m256i t = _mm256_add_epi32(_mm256_mullo_epi32(a, a), vk);
                D[i] = _mm256_and_si256(_mm256_xor_si256(t, B[i]), vm);
            }
            break;
        }
        case U32Op::FeistelSqAddMod: {
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.imm3));
            __m256i vP = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            __m256i vM = _mm256_set1_epi32(static_cast<int32_t>(ins.imm2));
            for (int i = 0; i < nivec; ++i) {
                __m256i a = A[i];
                __m256i t = _mm256_add_epi32(_mm256_mullo_epi32(a, a), vk);
                D[i] = barrett_mod_u32x8(_mm256_add_epi32(t, B[i]), vP, vM);
            }
            break;
        }
        case U32Op::FeistelSqXorMod: {
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.imm3));
            __m256i vP = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            __m256i vM = _mm256_set1_epi32(static_cast<int32_t>(ins.imm2));
            for (int i = 0; i < nivec; ++i) {
                __m256i a = A[i];
                __m256i t = _mm256_add_epi32(_mm256_mullo_epi32(a, a), vk);
                D[i] = barrett_mod_u32x8(_mm256_xor_si256(t, B[i]), vP, vM);
            }
            break;
        }
        case U32Op::FeistelMulAddAnd: {
            __m256i vc = _mm256_set1_epi32(static_cast<int32_t>(ins.imm4));
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.imm3));
            __m256i vm = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) {
                __m256i t = _mm256_add_epi32(_mm256_mullo_epi32(A[i], vc), vk);
                D[i] = _mm256_and_si256(_mm256_add_epi32(t, B[i]), vm);
            }
            break;
        }
        case U32Op::FeistelMulXorAnd: {
            __m256i vc = _mm256_set1_epi32(static_cast<int32_t>(ins.imm4));
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.imm3));
            __m256i vm = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            for (int i = 0; i < nivec; ++i) {
                __m256i t = _mm256_add_epi32(_mm256_mullo_epi32(A[i], vc), vk);
                D[i] = _mm256_and_si256(_mm256_xor_si256(t, B[i]), vm);
            }
            break;
        }
        case U32Op::FeistelMulAddMod: {
            __m256i vc = _mm256_set1_epi32(static_cast<int32_t>(ins.imm4));
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.imm3));
            __m256i vP = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            __m256i vM = _mm256_set1_epi32(static_cast<int32_t>(ins.imm2));
            for (int i = 0; i < nivec; ++i) {
                __m256i t = _mm256_add_epi32(_mm256_mullo_epi32(A[i], vc), vk);
                D[i] = barrett_mod_u32x8(_mm256_add_epi32(t, B[i]), vP, vM);
            }
            break;
        }
        case U32Op::FeistelMulXorMod: {
            __m256i vc = _mm256_set1_epi32(static_cast<int32_t>(ins.imm4));
            __m256i vk = _mm256_set1_epi32(static_cast<int32_t>(ins.imm3));
            __m256i vP = _mm256_set1_epi32(static_cast<int32_t>(ins.arg32));
            __m256i vM = _mm256_set1_epi32(static_cast<int32_t>(ins.imm2));
            for (int i = 0; i < nivec; ++i) {
                __m256i t = _mm256_add_epi32(_mm256_mullo_epi32(A[i], vc), vk);
                D[i] = barrett_mod_u32x8(_mm256_xor_si256(t, B[i]), vP, vM);
            }
            break;
        }
        }
    }

    // Unpack u32 -> f64 (handles full unsigned 32-bit range via sign-bit fixup!)
    const __m256d v2p32 = _mm256_set1_pd(4294967296.0);
    const __m256d vzero = _mm256_setzero_pd();
    auto cvt_u32_to_pd = [&](__m128i v) noexcept -> __m256d {
        __m256d d = _mm256_cvtepi32_pd(v);
        __m256d neg = _mm256_cmp_pd(d, vzero, _CMP_LT_OQ);
        return _mm256_add_pd(d, _mm256_and_pd(neg, v2p32));
    };
    for (uint16_t r : span.out_regs) {
        const __m256i* src = iregs + static_cast<size_t>(r) * MAX_IVEC;
        __m256d* dst = regs_f64 + static_cast<size_t>(r) * reg_stride;
        for (int iv = 0; iv < nivec; ++iv) {
            dst[2 * iv] = cvt_u32_to_pd(_mm256_castsi256_si128(src[iv]));
            if (2 * iv + 1 < nvec_f64) {
                dst[2 * iv + 1] = cvt_u32_to_pd(_mm256_extracti128_si256(src[iv], 1));
            }
        }
    }
}

template <int MAX_NVEC>
void eval_reg_ir_chunk_avx2(const Function& fn, const double* xs, const double* ys, int count,
                            double* out_interleaved) {
    constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;

    const int nvec = (count + 3) >> 2;
    const int nregs = std::max<int>(fn.reg_count, 2);

    struct alignas(32) AlignedM256d { __m256d v; };
    thread_local std::vector<AlignedM256d> tl_regs;
    const size_t need_regs = static_cast<size_t>(nregs) * MAX_NVEC;
    if (tl_regs.size() < need_regs) tl_regs.resize(need_regs);
    __m256d* regs = reinterpret_cast<__m256d*>(tl_regs.data());

    // Load & clamp 2D inputs into reg 0 and reg 1
    const __m256d d0_lo = _mm256_set1_pd(fn.domain[0]);
    const __m256d d0_hi = _mm256_set1_pd(fn.domain[1]);
    const __m256d d1_lo = _mm256_set1_pd(fn.m >= 2 ? fn.domain[2] : 0.0);
    const __m256d d1_hi = _mm256_set1_pd(fn.m >= 2 ? fn.domain[3] : 1.0);

    for (int v = 0; v < nvec; ++v) {
        alignas(32) double tx[4], ty[4];
        for (int k = 0; k < 4; ++k) {
            int idx = v * 4 + k;
            if (idx < count) { tx[k] = xs[idx]; ty[k] = ys[idx]; }
            else { tx[k] = xs[count - 1]; ty[k] = ys[count - 1]; }
        }
        __m256d vx = _mm256_load_pd(tx);
        __m256d vy = _mm256_load_pd(ty);
        regs[0 * MAX_NVEC + v] = _mm256_min_pd(_mm256_max_pd(vx, d0_lo), d0_hi);
        if (fn.m >= 2) {
            regs[1 * MAX_NVEC + v] = _mm256_min_pd(_mm256_max_pd(vy, d1_lo), d1_hi);
        }
    }

    const __m256d vzero = _mm256_setzero_pd();
    const __m256d vone = _mm256_set1_pd(1.0);
    const __m256d vhalf = _mm256_set1_pd(0.5);
    const __m256d vsign = _mm256_set1_pd(-0.0);
    const __m256d vall1 = _mm256_cmp_pd(vzero, vzero, _CMP_EQ_OQ);

    // Mask & Loop stacks (for MAX_NVEC <= 32, alive is a uint32_t bitmask!)
    constexpr bool USE_BITMASK = (MAX_NVEC <= 32);
    constexpr int MASK_LEN = USE_BITMASK ? MAX_NVEC : 1;
    uint32_t alive = (nvec >= 32) ? 0xFFFFFFFFu : ((1u << nvec) - 1u);

    struct MaskFrame {
        __m256d mask[MASK_LEN];
        uint32_t saved_alive;
    };
    struct LoopFrame {
        int32_t remaining;
        int32_t body_pc;
        uint32_t saved_alive;
        uint32_t loop_alive;
        uint32_t changed_vecs;
        int32_t meta_idx; // -1 if no Brent cycle detection
        uint32_t iter;
        uint32_t next_ckpt;
        uint32_t saved_iter;
        bool check_fixed_pt;
        __m256d saved_state[4][MASK_LEN];
        __m256d saved_acc[2][MASK_LEN];
    };
    struct ElseFrame {
        __m256d mask[MASK_LEN];
        uint32_t alive;
        uint32_t saved_alive;
    };

    thread_local MaskFrame mask_stk[64];
    int msp = 0;
    for (int v = 0; v < MASK_LEN; ++v) mask_stk[0].mask[v] = vall1;
    mask_stk[0].saved_alive = alive;

    thread_local LoopFrame loop_stk[48];
    int lsp = 0;

    thread_local ElseFrame else_stk[64];
    int esp = 0;

    using ROp = Function::ROp;
    const auto* code = fn.reg_code.data();
    const double* cpool = fn.reg_consts.data();
    const double* inv_cpool = fn.reg_inv_consts.data();
    const auto* phis = fn.reg_phis.data();
    const int32_t clen = static_cast<int32_t>(fn.reg_code.size());
    int32_t pc = 0;

    // Macro to iterate over active vectors cleanly (full loop when straight-line, bitscan when branched)
    #define FOR_ACTIVE(v_var) \
        for (uint32_t _am = USE_BITMASK ? alive : 0u, v_var = 0; \
             USE_BITMASK ? (_am != 0u) : (static_cast<int>(v_var) < nvec); \
             USE_BITMASK ? (void)(_am &= (_am - 1u)) : (void)(++v_var)) \
            if (USE_BITMASK ? ((v_var = static_cast<uint32_t>(__builtin_ctz(_am))), true) : true)

    while (pc < clen) {
        const auto ins = code[pc++];
        __m256d* D = regs + static_cast<size_t>(ins.dst) * MAX_NVEC;
        const __m256d* A = regs + static_cast<size_t>(ins.a) * MAX_NVEC;
        const __m256d* B = regs + static_cast<size_t>(ins.b) * MAX_NVEC;

        switch (ins.op) {
        case ROp::LoadConst: {
            __m256d vc = _mm256_set1_pd(cpool[ins.arg32]);
            FOR_ACTIVE(v) D[v] = vc;
            break;
        }
        case ROp::Mov:
            FOR_ACTIVE(v) D[v] = A[v];
            break;
        case ROp::Add:
            FOR_ACTIVE(v) D[v] = _mm256_add_pd(A[v], B[v]);
            break;
        case ROp::Sub:
            FOR_ACTIVE(v) D[v] = _mm256_sub_pd(A[v], B[v]);
            break;
        case ROp::Mul:
            FOR_ACTIVE(v) D[v] = _mm256_mul_pd(A[v], B[v]);
            break;
        case ROp::Div:
            FOR_ACTIVE(v) {
                __m256d nz = _mm256_cmp_pd(B[v], vzero, _CMP_NEQ_OQ);
                D[v] = _mm256_and_pd(nz, _mm256_div_pd(A[v], B[v]));
            }
            break;
        case ROp::Idiv:
            FOR_ACTIVE(v) {
                alignas(32) double aa[4], bb[4], dd[4];
                _mm256_store_pd(aa, A[v]); _mm256_store_pd(bb, B[v]);
                for (int k = 0; k < 4; ++k) {
                    int64_t ia = static_cast<int64_t>(aa[k]), ib = static_cast<int64_t>(bb[k]);
                    dd[k] = ib ? static_cast<double>(ia / ib) : 0.0;
                }
                D[v] = _mm256_load_pd(dd);
            }
            break;
        case ROp::Mod:
            FOR_ACTIVE(v) {
                alignas(32) double aa[4], bb[4], dd[4];
                _mm256_store_pd(aa, A[v]); _mm256_store_pd(bb, B[v]);
                for (int k = 0; k < 4; ++k) {
                    int64_t ia = static_cast<int64_t>(aa[k]), ib = static_cast<int64_t>(bb[k]);
                    dd[k] = ib ? static_cast<double>(ia % ib) : 0.0;
                }
                D[v] = _mm256_load_pd(dd);
            }
            break;
        case ROp::AddConst: {
            __m256d vc = _mm256_set1_pd(cpool[ins.arg32]);
            FOR_ACTIVE(v) D[v] = _mm256_add_pd(A[v], vc);
            break;
        }
        case ROp::SubConst: {
            __m256d vc = _mm256_set1_pd(cpool[ins.arg32]);
            FOR_ACTIVE(v) D[v] = _mm256_sub_pd(A[v], vc);
            break;
        }
        case ROp::MulConst: {
            __m256d vc = _mm256_set1_pd(cpool[ins.arg32]);
            FOR_ACTIVE(v) D[v] = _mm256_mul_pd(A[v], vc);
            break;
        }
        case ROp::AndConst: {
            __m128i vm = _mm_set1_epi32(ins.arg32);
            FOR_ACTIVE(v) D[v] = _mm256_cvtepi32_pd(_mm_and_si128(_mm256_cvttpd_epi32(A[v]), vm));
            break;
        }
        case ROp::XorConst: {
            __m128i vm = _mm_set1_epi32(ins.arg32);
            FOR_ACTIVE(v) D[v] = _mm256_cvtepi32_pd(_mm_xor_si128(_mm256_cvttpd_epi32(A[v]), vm));
            break;
        }
        case ROp::ModConst: {
            __m256d vp = _mm256_set1_pd(cpool[ins.arg32]);
            __m256d vnp = _mm256_set1_pd(-cpool[ins.arg32]);
            __m256d vinv = _mm256_set1_pd(inv_cpool[ins.arg32]);
            FOR_ACTIVE(v) {
                __m256d ta = _mm256_round_pd(A[v], _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC);
                __m256d q = _mm256_round_pd(_mm256_mul_pd(ta, vinv), _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC);
                __m256d r = _mm256_sub_pd(ta, _mm256_mul_pd(q, vp));
                __m256d pos = _mm256_cmp_pd(ta, vzero, _CMP_GE_OQ);
                __m256d hi = _mm256_or_pd(_mm256_and_pd(pos, _mm256_cmp_pd(r, vp, _CMP_GE_OQ)),
                                          _mm256_andnot_pd(pos, _mm256_cmp_pd(r, vzero, _CMP_GT_OQ)));
                __m256d lo = _mm256_or_pd(_mm256_and_pd(pos, _mm256_cmp_pd(r, vzero, _CMP_LT_OQ)),
                                          _mm256_andnot_pd(pos, _mm256_cmp_pd(r, vnp, _CMP_LE_OQ)));
                r = _mm256_sub_pd(r, _mm256_and_pd(hi, vp));
                D[v] = _mm256_add_pd(r, _mm256_and_pd(lo, vp));
            }
            break;
        }
        case ROp::Abs:
            FOR_ACTIVE(v) D[v] = _mm256_andnot_pd(vsign, A[v]);
            break;
        case ROp::Neg:
            FOR_ACTIVE(v) D[v] = _mm256_xor_pd(A[v], vsign);
            break;
        case ROp::Ceiling:
            FOR_ACTIVE(v) D[v] = _mm256_ceil_pd(A[v]);
            break;
        case ROp::Floor:
            FOR_ACTIVE(v) D[v] = _mm256_floor_pd(A[v]);
            break;
        case ROp::Round:
            FOR_ACTIVE(v) D[v] = _mm256_floor_pd(_mm256_add_pd(A[v], vhalf));
            break;
        case ROp::Truncate:
        case ROp::Cvi:
            FOR_ACTIVE(v) D[v] = _mm256_round_pd(A[v], _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC);
            break;
        case ROp::Sqrt:
            FOR_ACTIVE(v) D[v] = _mm256_sqrt_pd(_mm256_max_pd(A[v], vzero));
            break;
        case ROp::Sin:
            FOR_ACTIVE(v) D[v] = sin_cos_deg_avx2(A[v], false);
            break;
        case ROp::Cos:
            FOR_ACTIVE(v) D[v] = sin_cos_deg_avx2(A[v], true);
            break;
        case ROp::Atan:
            FOR_ACTIVE(v) {
                alignas(32) double aa[4], bb[4], dd[4];
                _mm256_store_pd(aa, A[v]); _mm256_store_pd(bb, B[v]);
                for (int k = 0; k < 4; ++k) {
                    double r = std::atan2(aa[k], bb[k]) * RAD2DEG;
                    if (r < 0.0) r += 360.0;
                    dd[k] = r;
                }
                D[v] = _mm256_load_pd(dd);
            }
            break;
        case ROp::Exp:
            FOR_ACTIVE(v) {
                alignas(32) double aa[4], bb[4], dd[4];
                _mm256_store_pd(aa, A[v]); _mm256_store_pd(bb, B[v]);
                for (int k = 0; k < 4; ++k) dd[k] = std::pow(aa[k], bb[k]);
                D[v] = _mm256_load_pd(dd);
            }
            break;
        case ROp::Ln:
            FOR_ACTIVE(v) {
                alignas(32) double aa[4], dd[4];
                _mm256_store_pd(aa, A[v]);
                for (int k = 0; k < 4; ++k) dd[k] = aa[k] > 0.0 ? std::log(aa[k]) : 0.0;
                D[v] = _mm256_load_pd(dd);
            }
            break;
        case ROp::Log:
            FOR_ACTIVE(v) {
                alignas(32) double aa[4], dd[4];
                _mm256_store_pd(aa, A[v]);
                for (int k = 0; k < 4; ++k) dd[k] = aa[k] > 0.0 ? std::log10(aa[k]) : 0.0;
                D[v] = _mm256_load_pd(dd);
            }
            break;
        case ROp::Eq: FOR_ACTIVE(v) D[v] = _mm256_and_pd(_mm256_cmp_pd(A[v], B[v], _CMP_EQ_OQ), vone); break;
        case ROp::Ne: FOR_ACTIVE(v) D[v] = _mm256_and_pd(_mm256_cmp_pd(A[v], B[v], _CMP_NEQ_OQ), vone); break;
        case ROp::Gt: FOR_ACTIVE(v) D[v] = _mm256_and_pd(_mm256_cmp_pd(A[v], B[v], _CMP_GT_OQ), vone); break;
        case ROp::Ge: FOR_ACTIVE(v) D[v] = _mm256_and_pd(_mm256_cmp_pd(A[v], B[v], _CMP_GE_OQ), vone); break;
        case ROp::Lt: FOR_ACTIVE(v) D[v] = _mm256_and_pd(_mm256_cmp_pd(A[v], B[v], _CMP_LT_OQ), vone); break;
        case ROp::Le: FOR_ACTIVE(v) D[v] = _mm256_and_pd(_mm256_cmp_pd(A[v], B[v], _CMP_LE_OQ), vone); break;
        case ROp::And:
            FOR_ACTIVE(v) D[v] = _mm256_cvtepi32_pd(_mm_and_si128(_mm256_cvttpd_epi32(A[v]), _mm256_cvttpd_epi32(B[v])));
            break;
        case ROp::Or:
            FOR_ACTIVE(v) D[v] = _mm256_cvtepi32_pd(_mm_or_si128(_mm256_cvttpd_epi32(A[v]), _mm256_cvttpd_epi32(B[v])));
            break;
        case ROp::Xor:
            FOR_ACTIVE(v) D[v] = _mm256_cvtepi32_pd(_mm_xor_si128(_mm256_cvttpd_epi32(A[v]), _mm256_cvttpd_epi32(B[v])));
            break;
        case ROp::Not:
            FOR_ACTIVE(v) {
                alignas(32) double aa[4], dd[4];
                _mm256_store_pd(aa, A[v]);
                for (int k = 0; k < 4; ++k) {
                    if (aa[k] == 0.0) dd[k] = 1.0;
                    else if (aa[k] == 1.0) dd[k] = 0.0;
                    else dd[k] = static_cast<double>(~static_cast<int32_t>(static_cast<int64_t>(aa[k])));
                }
                D[v] = _mm256_load_pd(dd);
            }
            break;
        case ROp::Bitshift:
            FOR_ACTIVE(v) {
                alignas(32) double aa[4], bb[4], dd[4];
                _mm256_store_pd(aa, A[v]); _mm256_store_pd(bb, B[v]);
                for (int k = 0; k < 4; ++k) {
                    uint32_t ua = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int64_t>(aa[k])));
                    int32_t sh = static_cast<int32_t>(static_cast<int64_t>(bb[k]));
                    uint32_t r = (sh >= 0 && sh < 32) ? (ua << sh) : ((sh < 0 && sh > -32) ? (ua >> (-sh)) : 0u);
                    dd[k] = static_cast<double>(static_cast<int32_t>(r));
                }
                D[v] = _mm256_load_pd(dd);
            }
            break;
        case ROp::LoopBegin: {
            if constexpr (USE_BITMASK) {
                int32_t midx = static_cast<int32_t>(ins.a) - 1;
                LoopFrame& lf = loop_stk[lsp++];
                lf.remaining = ins.arg32;
                lf.body_pc = pc;
                lf.saved_alive = alive;
                lf.loop_alive = alive;
                lf.changed_vecs = 0u;
                lf.meta_idx = midx;
                lf.iter = 0u;
                lf.next_ckpt = 16u;
                lf.saved_iter = 0u;
                lf.check_fixed_pt = (ins.b != 0);
                if (midx >= 0) {
                    MaskFrame& nf = mask_stk[msp + 1];
                    const MaskFrame& cf = mask_stk[msp];
                    for (int v = 0; v < nvec; ++v) nf.mask[v] = cf.mask[v];
                    nf.saved_alive = alive;
                    ++msp;
                }
            }
            break;
        }
        case ROp::IfBreakLoop: {
            if constexpr (USE_BITMASK) {
                uint32_t next_alive = 0;
                MaskFrame& nf = mask_stk[msp + 1];
                const MaskFrame& cf = mask_stk[msp];
                FOR_ACTIVE(v) {
                    __m256d m = _mm256_and_pd(cf.mask[v], _mm256_cmp_pd(A[v], vzero, _CMP_NEQ_OQ));
                    if (_mm256_movemask_pd(m) != 0) {
                        nf.mask[v] = m;
                        next_alive |= (1u << v);
                    }
                }
                loop_stk[lsp - 1].loop_alive = next_alive;
                if (next_alive == 0) {
                    LoopFrame& lf = loop_stk[--lsp];
                    if (lf.meta_idx >= 0) --msp;
                    alive = lf.saved_alive;
                    pc = ins.arg32;
                } else {
                    nf.saved_alive = next_alive;
                    ++msp;
                    alive = next_alive;
                }
            }
            break;
        }
        case ROp::IfBegin: {
            if constexpr (USE_BITMASK) {
                uint32_t next_alive = 0;
                MaskFrame& nf = mask_stk[msp + 1];
                const MaskFrame& cf = mask_stk[msp];
                FOR_ACTIVE(v) {
                    __m256d m = _mm256_and_pd(cf.mask[v], _mm256_cmp_pd(A[v], vzero, _CMP_NEQ_OQ));
                    if (_mm256_movemask_pd(m) != 0) {
                        nf.mask[v] = m;
                        next_alive |= (1u << v);
                    }
                }
                if (next_alive == 0) {
                    pc = ins.arg32;
                } else {
                    nf.saved_alive = alive;
                    ++msp;
                    alive = next_alive;
                }
            }
            break;
        }
        case ROp::BlendPhi: {
            if constexpr (USE_BITMASK) {
                const uint16_t poff = ins.a;
                const uint16_t pcnt = ins.b;
                const MaskFrame& cf = mask_stk[msp];
                const bool track_fp = (lsp > 0 && loop_stk[lsp - 1].check_fixed_pt);
                if (pcnt == 1) {
                    __m256d* __restrict PD = regs + static_cast<size_t>(phis[poff].dst) * MAX_NVEC;
                    const __m256d* __restrict PS = regs + static_cast<size_t>(phis[poff].src) * MAX_NVEC;
                    if (track_fp) {
                        uint32_t chg = 0;
                        FOR_ACTIVE(v) {
                            __m256d nv = _mm256_blendv_pd(PD[v], PS[v], cf.mask[v]);
                            if (_mm256_movemask_pd(_mm256_cmp_pd(nv, PD[v], _CMP_NEQ_OQ)) != 0) chg |= (1u << v);
                            PD[v] = nv;
                        }
                        loop_stk[lsp - 1].changed_vecs |= chg;
                    } else {
                        FOR_ACTIVE(v) PD[v] = _mm256_blendv_pd(PD[v], PS[v], cf.mask[v]);
                    }
                } else if (pcnt > 1) {
                    alignas(32) __m256d tmp[64];
                    if (track_fp) {
                        uint32_t chg = 0;
                        FOR_ACTIVE(v) {
                            __m256d m = cf.mask[v];
                            for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                                tmp[k] = regs[static_cast<size_t>(phis[poff + k].src) * MAX_NVEC + v];
                            }
                            __m256d diff = vzero;
                            for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                                __m256d& dr = regs[static_cast<size_t>(phis[poff + k].dst) * MAX_NVEC + v];
                                __m256d nv = _mm256_blendv_pd(dr, tmp[k], m);
                                diff = _mm256_or_pd(diff, _mm256_cmp_pd(nv, dr, _CMP_NEQ_OQ));
                                dr = nv;
                            }
                            if (_mm256_movemask_pd(diff) != 0) chg |= (1u << v);
                        }
                        loop_stk[lsp - 1].changed_vecs |= chg;
                    } else {
                        FOR_ACTIVE(v) {
                            __m256d m = cf.mask[v];
                            for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                                tmp[k] = regs[static_cast<size_t>(phis[poff + k].src) * MAX_NVEC + v];
                            }
                            for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                                __m256d& dr = regs[static_cast<size_t>(phis[poff + k].dst) * MAX_NVEC + v];
                                dr = _mm256_blendv_pd(dr, tmp[k], m);
                            }
                        }
                    }
                }
                alive = cf.saved_alive;
                --msp;
            }
            break;
        }
        case ROp::IfElseBegin: {
            if constexpr (USE_BITMASK) {
                uint32_t t_alive = 0, f_alive = 0;
                MaskFrame& tf = mask_stk[msp + 1];
                ElseFrame& ef = else_stk[esp];
                const MaskFrame& cf = mask_stk[msp];
                FOR_ACTIVE(v) {
                    __m256d mt = _mm256_and_pd(cf.mask[v], _mm256_cmp_pd(A[v], vzero, _CMP_NEQ_OQ));
                    __m256d mf = _mm256_andnot_pd(mt, cf.mask[v]);
                    if (_mm256_movemask_pd(mt) != 0) { tf.mask[v] = mt; t_alive |= (1u << v); }
                    if (_mm256_movemask_pd(mf) != 0) { ef.mask[v] = mf; f_alive |= (1u << v); }
                }
                ef.alive = f_alive;
                ef.saved_alive = alive;
                ++esp;
                if (t_alive == 0) {
                    pc = ins.arg32;
                } else {
                    tf.saved_alive = alive;
                    ++msp;
                    alive = t_alive;
                }
            }
            break;
        }
        case ROp::IfElseMid: {
            if constexpr (USE_BITMASK) {
                const uint16_t poff = ins.a;
                const uint16_t pcnt = ins.b;
                const MaskFrame& cf = mask_stk[msp];
                FOR_ACTIVE(v) {
                    __m256d m = cf.mask[v];
                    for (uint16_t k = 0; k < pcnt; ++k) {
                        __m256d& dr = regs[static_cast<size_t>(phis[poff + k].dst) * MAX_NVEC + v];
                        dr = _mm256_blendv_pd(dr, regs[static_cast<size_t>(phis[poff + k].src) * MAX_NVEC + v], m);
                    }
                }
                alive = cf.saved_alive;
                --msp;
            }
            break;
        }
        case ROp::ElseStart: {
            if constexpr (USE_BITMASK) {
                const ElseFrame& ef = else_stk[--esp];
                if (ef.alive == 0) {
                    alive = ef.saved_alive;
                    pc = ins.arg32;
                } else {
                    MaskFrame& nf = mask_stk[++msp];
                    nf.saved_alive = ef.saved_alive;
                    for (uint32_t am = ef.alive; am; am &= (am - 1u)) {
                        uint32_t v = static_cast<uint32_t>(__builtin_ctz(am));
                        nf.mask[v] = ef.mask[v];
                    }
                    alive = ef.alive;
                }
            }
            break;
        }
        case ROp::LoopEnd: {
            if constexpr (USE_BITMASK) {
                const uint16_t poff = ins.a;
                const uint16_t pcnt = ins.b;
                if (pcnt > 0) {
                    alignas(32) __m256d tmp[64];
                    FOR_ACTIVE(v) {
                        for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                            tmp[k] = regs[static_cast<size_t>(phis[poff + k].src) * MAX_NVEC + v];
                        }
                        for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                            regs[static_cast<size_t>(phis[poff + k].dst) * MAX_NVEC + v] = tmp[k];
                        }
                    }
                }
                LoopFrame& lf = loop_stk[lsp - 1];
                if (lf.check_fixed_pt) {
                    lf.loop_alive &= lf.changed_vecs;
                    lf.changed_vecs = 0u;
                }
                int32_t rem_after = lf.remaining - 1;
                if (lf.meta_idx >= 0 && rem_after > 0 && lf.loop_alive != 0) {
                    const auto& lm = fn.loop_metas[lf.meta_idx];
                    ++lf.iter;
                    if (lf.iter == lf.next_ckpt) {
                        for (uint32_t am = lf.loop_alive; am; am &= (am - 1u)) {
                            uint32_t v = static_cast<uint32_t>(__builtin_ctz(am));
                            for (uint8_t s = 0; s < lm.n_state; ++s)
                                lf.saved_state[s][v] = regs[static_cast<size_t>(lm.state_regs[s]) * MAX_NVEC + v];
                            for (uint8_t a = 0; a < lm.n_acc; ++a)
                                lf.saved_acc[a][v] = regs[static_cast<size_t>(lm.acc_regs[a]) * MAX_NVEC + v];
                        }
                        lf.saved_iter = lf.iter;
                        lf.next_ckpt <<= 1;
                    } else if (lf.saved_iter > 0) {
                        double p = static_cast<double>(lf.iter - lf.saved_iter);
                        double drem = static_cast<double>(rem_after);
                        MaskFrame& bf = mask_stk[msp];
                        uint32_t keep_alive = 0;
                        for (uint32_t am = lf.loop_alive; am; am &= (am - 1u)) {
                            uint32_t v = static_cast<uint32_t>(__builtin_ctz(am));
                            __m256d eq = bf.mask[v];
                            for (uint8_t s = 0; s < lm.n_state; ++s) {
                                __m256d cur = regs[static_cast<size_t>(lm.state_regs[s]) * MAX_NVEC + v];
                                eq = _mm256_and_pd(eq, _mm256_cmp_pd(cur, lf.saved_state[s][v], _CMP_EQ_OQ));
                            }
                            if (_mm256_movemask_pd(eq) != 0) {
                                // Verify every accumulator changed by either 0 or p * step on matching lanes
                                __m256d qual = eq;
                                __m256d full_flags[2];
                                for (uint8_t a = 0; a < lm.n_acc; ++a) {
                                    __m256d cur_a = regs[static_cast<size_t>(lm.acc_regs[a]) * MAX_NVEC + v];
                                    __m256d da = _mm256_sub_pd(cur_a, lf.saved_acc[a][v]);
                                    __m256d is_zero = _mm256_cmp_pd(da, vzero, _CMP_EQ_OQ);
                                    __m256d is_full = _mm256_cmp_pd(da, _mm256_set1_pd(p * lm.acc_step[a]), _CMP_EQ_OQ);
                                    full_flags[a] = is_full;
                                    qual = _mm256_and_pd(qual, _mm256_or_pd(is_zero, is_full));
                                }
                                if (_mm256_movemask_pd(qual) != 0) {
                                    for (uint8_t a = 0; a < lm.n_acc; ++a) {
                                        __m256d& acc_r = regs[static_cast<size_t>(lm.acc_regs[a]) * MAX_NVEC + v];
                                        __m256d add_m = _mm256_and_pd(qual, full_flags[a]);
                                        acc_r = _mm256_add_pd(acc_r, _mm256_and_pd(add_m, _mm256_set1_pd(drem * lm.acc_step[a])));
                                    }
                                    bf.mask[v] = _mm256_andnot_pd(qual, bf.mask[v]);
                                }
                            }
                            if (_mm256_movemask_pd(bf.mask[v]) != 0) keep_alive |= (1u << v);
                        }
                        lf.loop_alive = keep_alive;
                    }
                }
                if (--lf.remaining > 0 && lf.loop_alive != 0) {
                    alive = lf.loop_alive;
                    pc = lf.body_pc;
                } else {
                    if (lf.meta_idx >= 0) --msp;
                    alive = lf.saved_alive;
                    --lsp;
                }
            }
            break;
        }
        case ROp::RunU32Span:
            run_u32_span_avx2<MAX_NVEC>(fn.u32_spans[ins.arg32], regs, MAX_NVEC, nvec);
            break;
        }
    }
    #undef FOR_ACTIVE

    // Extract & clamp outputs
    const int nout = fn.n;
    const bool has_range = static_cast<int>(fn.range.size()) >= 2 * nout;
    alignas(32) double tmp_out[16][4];
    for (int v = 0; v < nvec; ++v) {
        for (int j = 0; j < nout && j < 16; ++j) {
            _mm256_store_pd(tmp_out[j], regs[static_cast<size_t>(fn.reg_outputs[j]) * MAX_NVEC + v]);
        }
        int base = v * 4;
        int lim = std::min(4, count - base);
        for (int k = 0; k < lim; ++k) {
            double* dst = out_interleaved + static_cast<size_t>(base + k) * static_cast<size_t>(nout);
            for (int j = 0; j < nout; ++j) {
                double val = std::isfinite(tmp_out[j][k]) ? tmp_out[j][k] : 0.0;
                if (has_range) val = clamp_d(val, fn.range[2 * j], fn.range[2 * j + 1]);
                dst[j] = val;
            }
        }
    }
}
#endif // __AVX2__

// Portable columnar Register-IR + U32Span evaluator (auto-vectorizes to ARM64 NEON / x86 SSE2 / AVX2!)
// Eliminates AVX2-only dependency and prevents eval() <-> eval_batch_2d() recursion on ARM64!
template <int MAX_N>
void run_u32_span_portable(const Function::U32Span& span, double* regs_f64, int reg_stride, int count) {
    uint16_t max_r = 0;
    for (uint16_t r : span.in_regs) max_r = std::max(max_r, r);
    for (uint16_t r : span.out_regs) max_r = std::max(max_r, r);
    for (const auto& u : span.code) max_r = std::max({max_r, u.dst, u.a, u.b});
    const int nregs = static_cast<int>(max_r) + 1;

    thread_local std::vector<uint32_t> tl_iregs;
    const size_t need_iregs = static_cast<size_t>(nregs) * MAX_N;
    if (tl_iregs.size() < need_iregs) tl_iregs.resize(need_iregs);
    uint32_t* iregs = tl_iregs.data();

    for (uint16_t r : span.in_regs) {
        const double* src = regs_f64 + static_cast<size_t>(r) * reg_stride;
        uint32_t* dst = iregs + static_cast<size_t>(r) * MAX_N;
        for (int i = 0; i < count; ++i) dst[i] = static_cast<uint32_t>(static_cast<int64_t>(src[i]));
    }

    using U32Op = Function::U32Op;
    const auto* code = span.code.data();
    const size_t clen = span.code.size();

#if defined(__aarch64__)
    auto barrett_neon = [](uint32x4_t a, uint32x4_t vP, uint32x2_t vM) noexcept -> uint32x4_t {
        uint64x2_t plo = vmull_u32(vget_low_u32(a), vM);
        uint64x2_t phi = vmull_high_u32(a, vcombine_u32(vM, vM));
        uint32x4_t q = vuzp2q_u32(vreinterpretq_u32_u64(plo), vreinterpretq_u32_u64(phi));
        uint32x4_t r = vmlsq_u32(a, q, vP);
        return vminq_u32(r, vsubq_u32(r, vP));
    };
    auto is_feistel_op = [](U32Op op) noexcept -> bool {
        return op == U32Op::FeistelSqAddAnd || op == U32Op::FeistelSqXorAnd ||
               op == U32Op::FeistelSqAddMod || op == U32Op::FeistelSqXorMod ||
               op == U32Op::FeistelMulAddAnd || op == U32Op::FeistelMulXorAnd ||
               op == U32Op::FeistelMulAddMod || op == U32Op::FeistelMulXorMod;
    };
#endif

    for (size_t pc = 0; pc < clen; ++pc) {
#if defined(__aarch64__)
        // Pinned-register 4x-interleaved ARM64 NEON Feistel chain kernel (16 pixels in 8 NEON regs, 6-instr Barrett!)
        if (is_feistel_op(code[pc].op) && pc + 3 < clen) {
            uint16_t r0 = code[pc].a;
            uint16_t r1 = code[pc].b;
            if (r0 != r1 && (code[pc].dst == r0 || code[pc].dst == r1)) {
                size_t end_pc = pc + 1;
                while (end_pc < clen && is_feistel_op(code[end_pc].op)) {
                    const auto& u = code[end_pc];
                    if ((u.dst == r0 || u.dst == r1) && (u.a == r0 || u.a == r1) && (u.b == r0 || u.b == r1) && u.a != u.b) {
                        ++end_pc;
                    } else break;
                }
                if (end_pc - pc >= 4) {
                    uint32_t* R0 = iregs + static_cast<size_t>(r0) * MAX_N;
                    uint32_t* R1 = iregs + static_cast<size_t>(r1) * MAX_N;
                    auto run_one_neon = [&](uint32x4_t& x0, uint32x4_t& x1, const auto& u) noexcept {
                        uint32x4_t a = (u.a == r0) ? x0 : x1;
                        uint32x4_t b = (u.b == r0) ? x0 : x1;
                        uint32x4_t t;
                        if (u.op == U32Op::FeistelSqAddAnd || u.op == U32Op::FeistelSqXorAnd ||
                            u.op == U32Op::FeistelSqAddMod || u.op == U32Op::FeistelSqXorMod) {
                            t = vmlaq_u32(vdupq_n_u32(u.imm3), a, a);
                        } else {
                            t = vmlaq_n_u32(vdupq_n_u32(u.imm3), a, u.imm4);
                        }
                        uint32x4_t s = (u.op == U32Op::FeistelSqXorAnd || u.op == U32Op::FeistelSqXorMod ||
                                        u.op == U32Op::FeistelMulXorAnd || u.op == U32Op::FeistelMulXorMod)
                                       ? veorq_u32(t, b) : vaddq_u32(t, b);
                        uint32x4_t res;
                        if (u.op == U32Op::FeistelSqAddMod || u.op == U32Op::FeistelSqXorMod ||
                            u.op == U32Op::FeistelMulAddMod || u.op == U32Op::FeistelMulXorMod) {
                            res = barrett_neon(s, vdupq_n_u32(u.arg32), vdup_n_u32(u.imm2));
                        } else {
                            res = vandq_u32(s, vdupq_n_u32(u.arg32));
                        }
                        if (u.dst == r0) x0 = res; else x1 = res;
                    };
                    int i = 0;
                    for (; i + 16 <= count; i += 16) {
                        uint32x4_t x0_0 = vld1q_u32(R0 + i),      x0_1 = vld1q_u32(R0 + i + 4),
                                   x0_2 = vld1q_u32(R0 + i + 8),  x0_3 = vld1q_u32(R0 + i + 12);
                        uint32x4_t x1_0 = vld1q_u32(R1 + i),      x1_1 = vld1q_u32(R1 + i + 4),
                                   x1_2 = vld1q_u32(R1 + i + 8),  x1_3 = vld1q_u32(R1 + i + 12);
                        for (size_t k = pc; k < end_pc; ++k) {
                            const auto& u = code[k];
                            run_one_neon(x0_0, x1_0, u);
                            run_one_neon(x0_1, x1_1, u);
                            run_one_neon(x0_2, x1_2, u);
                            run_one_neon(x0_3, x1_3, u);
                        }
                        vst1q_u32(R0 + i, x0_0);      vst1q_u32(R0 + i + 4, x0_1);
                        vst1q_u32(R0 + i + 8, x0_2);  vst1q_u32(R0 + i + 12, x0_3);
                        vst1q_u32(R1 + i, x1_0);      vst1q_u32(R1 + i + 4, x1_1);
                        vst1q_u32(R1 + i + 8, x1_2);  vst1q_u32(R1 + i + 12, x1_3);
                    }
                    for (; i + 4 <= count; i += 4) {
                        uint32x4_t x0 = vld1q_u32(R0 + i), x1 = vld1q_u32(R1 + i);
                        for (size_t k = pc; k < end_pc; ++k) run_one_neon(x0, x1, code[k]);
                        vst1q_u32(R0 + i, x0); vst1q_u32(R1 + i, x1);
                    }
                    for (; i < count; ++i) {
                        uint32_t x0 = R0[i], x1 = R1[i];
                        for (size_t k = pc; k < end_pc; ++k) {
                            const auto& u = code[k];
                            uint32_t a = (u.a == r0) ? x0 : x1;
                            uint32_t b = (u.b == r0) ? x0 : x1;
                            uint32_t t = (u.op == U32Op::FeistelSqAddAnd || u.op == U32Op::FeistelSqXorAnd ||
                                          u.op == U32Op::FeistelSqAddMod || u.op == U32Op::FeistelSqXorMod)
                                         ? (a * a + u.imm3) : (a * u.imm4 + u.imm3);
                            uint32_t s = (u.op == U32Op::FeistelSqXorAnd || u.op == U32Op::FeistelSqXorMod ||
                                          u.op == U32Op::FeistelMulXorAnd || u.op == U32Op::FeistelMulXorMod)
                                         ? (t ^ b) : (t + b);
                            uint32_t res;
                            if (u.op == U32Op::FeistelSqAddMod || u.op == U32Op::FeistelSqXorMod ||
                                u.op == U32Op::FeistelMulAddMod || u.op == U32Op::FeistelMulXorMod) {
                                uint32_t q = static_cast<uint32_t>((static_cast<uint64_t>(s) * u.imm2) >> 32);
                                uint32_t r = s - q * u.arg32;
                                res = (r >= u.arg32) ? (r - u.arg32) : r;
                            } else {
                                res = s & u.arg32;
                            }
                            if (u.dst == r0) x0 = res; else x1 = res;
                        }
                        R0[i] = x0; R1[i] = x1;
                    }
                    pc = end_pc - 1;
                    continue;
                }
            }
        }
#endif
        const auto ins = code[pc];
        uint32_t* D = iregs + static_cast<size_t>(ins.dst) * MAX_N;
        const uint32_t* A = iregs + static_cast<size_t>(ins.a) * MAX_N;
        const uint32_t* B = iregs + static_cast<size_t>(ins.b) * MAX_N;
        switch (ins.op) {
        case U32Op::LoadConst:
            for (int i = 0; i < count; ++i) D[i] = ins.arg32;
            break;
        case U32Op::Mov:
            for (int i = 0; i < count; ++i) D[i] = A[i];
            break;
        case U32Op::Add:
            for (int i = 0; i < count; ++i) D[i] = A[i] + B[i];
            break;
        case U32Op::Sub:
            for (int i = 0; i < count; ++i) D[i] = A[i] - B[i];
            break;
        case U32Op::Mul:
            for (int i = 0; i < count; ++i) D[i] = A[i] * B[i];
            break;
        case U32Op::And:
            for (int i = 0; i < count; ++i) D[i] = A[i] & B[i];
            break;
        case U32Op::Or:
            for (int i = 0; i < count; ++i) D[i] = A[i] | B[i];
            break;
        case U32Op::Xor:
            for (int i = 0; i < count; ++i) D[i] = A[i] ^ B[i];
            break;
        case U32Op::AddConst:
            for (int i = 0; i < count; ++i) D[i] = A[i] + ins.arg32;
            break;
        case U32Op::MulConst:
            for (int i = 0; i < count; ++i) D[i] = A[i] * ins.arg32;
            break;
        case U32Op::AndConst:
            for (int i = 0; i < count; ++i) D[i] = A[i] & ins.arg32;
            break;
        case U32Op::XorConst:
            for (int i = 0; i < count; ++i) D[i] = A[i] ^ ins.arg32;
            break;
        case U32Op::ModConst: {
            const uint32_t d = ins.arg32;
            const uint64_t mul = ins.imm2;
            for (int i = 0; i < count; ++i) {
                uint32_t s = A[i];
                uint32_t q = static_cast<uint32_t>((static_cast<uint64_t>(s) * mul) >> 32);
                uint32_t r = s - q * d;
                if (r >= d) r -= d;
                D[i] = r;
            }
            break;
        }
        case U32Op::SqAddConst:
            for (int i = 0; i < count; ++i) D[i] = A[i] * A[i] + ins.arg32;
            break;
        case U32Op::MulAddConst:
            for (int i = 0; i < count; ++i) D[i] = A[i] * ins.imm2 + ins.arg32;
            break;
        case U32Op::XorAndConst:
            for (int i = 0; i < count; ++i) D[i] = (A[i] ^ B[i]) & ins.arg32;
            break;
        case U32Op::AddAndConst:
            for (int i = 0; i < count; ++i) D[i] = (A[i] + B[i]) & ins.arg32;
            break;
        case U32Op::XorModConst: {
            const uint32_t d = ins.arg32;
            const uint64_t mul = ins.imm2;
            for (int i = 0; i < count; ++i) {
                uint32_t s = A[i] ^ B[i];
                uint32_t q = static_cast<uint32_t>((static_cast<uint64_t>(s) * mul) >> 32);
                uint32_t r = s - q * d;
                if (r >= d) r -= d;
                D[i] = r;
            }
            break;
        }
        case U32Op::AddModConst: {
            const uint32_t d = ins.arg32;
            const uint64_t mul = ins.imm2;
            for (int i = 0; i < count; ++i) {
                uint32_t s = A[i] + B[i];
                uint32_t q = static_cast<uint32_t>((static_cast<uint64_t>(s) * mul) >> 32);
                uint32_t r = s - q * d;
                if (r >= d) r -= d;
                D[i] = r;
            }
            break;
        }
        case U32Op::FeistelSqAddAnd: {
            const uint32_t k = ins.imm3, m = ins.arg32;
            for (int i = 0; i < count; ++i) D[i] = ((A[i] * A[i] + k) + B[i]) & m;
            break;
        }
        case U32Op::FeistelSqXorAnd: {
            const uint32_t k = ins.imm3, m = ins.arg32;
            for (int i = 0; i < count; ++i) D[i] = ((A[i] * A[i] + k) ^ B[i]) & m;
            break;
        }
        case U32Op::FeistelSqAddMod: {
            const uint32_t k = ins.imm3, d = ins.arg32;
            const uint64_t mul = ins.imm2;
            for (int i = 0; i < count; ++i) {
                uint32_t s = (A[i] * A[i] + k) + B[i];
                uint32_t q = static_cast<uint32_t>((static_cast<uint64_t>(s) * mul) >> 32);
                uint32_t r = s - q * d;
                if (r >= d) r -= d;
                D[i] = r;
            }
            break;
        }
        case U32Op::FeistelSqXorMod: {
            const uint32_t k = ins.imm3, d = ins.arg32;
            const uint64_t mul = ins.imm2;
            for (int i = 0; i < count; ++i) {
                uint32_t s = (A[i] * A[i] + k) ^ B[i];
                uint32_t q = static_cast<uint32_t>((static_cast<uint64_t>(s) * mul) >> 32);
                uint32_t r = s - q * d;
                if (r >= d) r -= d;
                D[i] = r;
            }
            break;
        }
        case U32Op::FeistelMulAddAnd: {
            const uint32_t c = ins.imm4, k = ins.imm3, m = ins.arg32;
            for (int i = 0; i < count; ++i) D[i] = ((A[i] * c + k) + B[i]) & m;
            break;
        }
        case U32Op::FeistelMulXorAnd: {
            const uint32_t c = ins.imm4, k = ins.imm3, m = ins.arg32;
            for (int i = 0; i < count; ++i) D[i] = ((A[i] * c + k) ^ B[i]) & m;
            break;
        }
        case U32Op::FeistelMulAddMod: {
            const uint32_t c = ins.imm4, k = ins.imm3, d = ins.arg32;
            const uint64_t mul = ins.imm2;
            for (int i = 0; i < count; ++i) {
                uint32_t s = (A[i] * c + k) + B[i];
                uint32_t q = static_cast<uint32_t>((static_cast<uint64_t>(s) * mul) >> 32);
                uint32_t r = s - q * d;
                if (r >= d) r -= d;
                D[i] = r;
            }
            break;
        }
        case U32Op::FeistelMulXorMod: {
            const uint32_t c = ins.imm4, k = ins.imm3, d = ins.arg32;
            const uint64_t mul = ins.imm2;
            for (int i = 0; i < count; ++i) {
                uint32_t s = (A[i] * c + k) ^ B[i];
                uint32_t q = static_cast<uint32_t>((static_cast<uint64_t>(s) * mul) >> 32);
                uint32_t r = s - q * d;
                if (r >= d) r -= d;
                D[i] = r;
            }
            break;
        }
        }
    }

    for (uint16_t r : span.out_regs) {
        const uint32_t* __restrict src = iregs + static_cast<size_t>(r) * MAX_N;
        double* __restrict dst = regs_f64 + static_cast<size_t>(r) * reg_stride;
        for (int i = 0; i < count; ++i) dst[i] = static_cast<double>(src[i]);
    }
}

template <int MAX_N>
void eval_reg_ir_chunk_portable(const Function& fn, const double* xs, const double* ys, int count,
                                double* out_interleaved) {
    constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
    constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;

    const int nregs = std::max<int>(fn.reg_count, 2);
    thread_local std::vector<double> tl_regs;
    const size_t need_regs = static_cast<size_t>(nregs) * MAX_N;
    if (tl_regs.size() < need_regs) tl_regs.resize(need_regs, 0.0);
    double* regs = tl_regs.data();

    const double d0_lo = fn.domain[0], d0_hi = fn.domain[1];
    const double d1_lo = fn.m >= 2 ? fn.domain[2] : 0.0;
    const double d1_hi = fn.m >= 2 ? fn.domain[3] : 1.0;
    for (int i = 0; i < count; ++i) {
        regs[0 * MAX_N + i] = clamp_d(xs[i], d0_lo, d0_hi);
        if (fn.m >= 2) regs[1 * MAX_N + i] = clamp_d(ys[i], d1_lo, d1_hi);
    }

    constexpr bool USE_MASK = (MAX_N <= 128);
    struct MaskFrame {
        uint8_t mask[USE_MASK ? MAX_N : 1];
        int saved_alive = 0;
    };
    struct ElseFrame {
        uint8_t mask[USE_MASK ? MAX_N : 1];
        int alive_cnt = 0;
        int saved_alive = 0;
    };
    struct LoopFrame {
        int32_t remaining = 0;
        int32_t body_pc = 0;
        int saved_alive = 0;
        int loop_alive = 0;
        uint8_t changed[USE_MASK ? MAX_N : 1];
        int32_t meta_idx = -1;
        uint32_t iter = 0;
        uint32_t next_ckpt = 16;
        uint32_t saved_iter = 0;
        double saved_state[4][USE_MASK ? MAX_N : 1];
        double saved_acc[2][USE_MASK ? MAX_N : 1];
        bool check_fixed_pt = false;
    };

    thread_local MaskFrame mask_stk[64];
    thread_local ElseFrame else_stk[64];
    thread_local LoopFrame loop_stk[48];
    int msp = 0, esp = 0, lsp = 0;
    int alive_cnt = count;
    if constexpr (USE_MASK) {
        for (int i = 0; i < count; ++i) mask_stk[0].mask[i] = 1;
        for (int i = count; i < MAX_N; ++i) mask_stk[0].mask[i] = 0;
        mask_stk[0].saved_alive = count;
    }

    const auto* code = fn.reg_code.data();
    const int32_t clen = static_cast<int32_t>(fn.reg_code.size());
    const double* cpool = fn.reg_consts.data();
    const double* invpool = fn.reg_inv_consts.data();
    const auto* phis = fn.reg_phis.data();
    using ROp = Function::ROp;

    for (int32_t pc = 0; pc < clen; ) {
        const auto ins = code[pc++];
        double* D = regs + static_cast<size_t>(ins.dst) * MAX_N;
        const double* A = regs + static_cast<size_t>(ins.a) * MAX_N;
        const double* B = regs + static_cast<size_t>(ins.b) * MAX_N;

        switch (ins.op) {
        case ROp::LoadConst: {
            const double c = cpool[ins.arg32];
            for (int i = 0; i < count; ++i) D[i] = c;
            break;
        }
        case ROp::Mov:
            for (int i = 0; i < count; ++i) D[i] = A[i];
            break;
        case ROp::Add:
            for (int i = 0; i < count; ++i) D[i] = A[i] + B[i];
            break;
        case ROp::Sub:
            for (int i = 0; i < count; ++i) D[i] = A[i] - B[i];
            break;
        case ROp::Mul:
            for (int i = 0; i < count; ++i) D[i] = A[i] * B[i];
            break;
        case ROp::Div:
            for (int i = 0; i < count; ++i) D[i] = (B[i] != 0.0) ? (A[i] / B[i]) : 0.0;
            break;
        case ROp::Idiv:
            for (int i = 0; i < count; ++i) {
                int64_t bv = static_cast<int64_t>(B[i]);
                D[i] = (bv != 0) ? static_cast<double>(static_cast<int64_t>(A[i]) / bv) : 0.0;
            }
            break;
        case ROp::Mod:
            for (int i = 0; i < count; ++i) {
                int64_t bv = static_cast<int64_t>(B[i]);
                D[i] = (bv != 0) ? static_cast<double>(static_cast<int64_t>(A[i]) % bv) : 0.0;
            }
            break;
        case ROp::AddConst: {
            const double c = cpool[ins.arg32];
            for (int i = 0; i < count; ++i) D[i] = A[i] + c;
            break;
        }
        case ROp::SubConst: {
            const double c = cpool[ins.arg32];
            for (int i = 0; i < count; ++i) D[i] = A[i] - c;
            break;
        }
        case ROp::MulConst: {
            const double c = cpool[ins.arg32];
            for (int i = 0; i < count; ++i) D[i] = A[i] * c;
            break;
        }
        case ROp::AndConst: {
            const int32_t m = ins.arg32;
            for (int i = 0; i < count; ++i) D[i] = static_cast<double>(static_cast<int32_t>(static_cast<int64_t>(A[i])) & m);
            break;
        }
        case ROp::XorConst: {
            const int32_t m = ins.arg32;
            for (int i = 0; i < count; ++i) D[i] = static_cast<double>(static_cast<int32_t>(static_cast<int64_t>(A[i])) ^ m);
            break;
        }
        case ROp::ModConst: {
            const double dv = cpool[ins.arg32];
            const double inv_dv = invpool[ins.arg32];
            for (int i = 0; i < count; ++i) {
                double av = std::trunc(A[i]);
                double q = std::trunc(av * inv_dv);
                double r = av - q * dv;
                if (dv > 0.0) {
                    if (av >= 0.0) {
                        if (r >= dv) r -= dv;
                        else if (r < 0.0) r += dv;
                    } else {
                        if (r <= -dv) r += dv;
                        else if (r > 0.0) r -= dv;
                    }
                }
                D[i] = r;
            }
            break;
        }
        case ROp::Abs:
            for (int i = 0; i < count; ++i) D[i] = std::abs(A[i]);
            break;
        case ROp::Neg:
            for (int i = 0; i < count; ++i) D[i] = -A[i];
            break;
        case ROp::Ceiling:
            for (int i = 0; i < count; ++i) D[i] = std::ceil(A[i]);
            break;
        case ROp::Floor:
            for (int i = 0; i < count; ++i) D[i] = std::floor(A[i]);
            break;
        case ROp::Round:
            for (int i = 0; i < count; ++i) D[i] = std::floor(A[i] + 0.5);
            break;
        case ROp::Truncate:
        case ROp::Cvi:
            for (int i = 0; i < count; ++i) D[i] = std::trunc(A[i]);
            break;
        case ROp::Sqrt:
            for (int i = 0; i < count; ++i) D[i] = (A[i] >= 0.0) ? std::sqrt(A[i]) : 0.0;
            break;
        case ROp::Sin:
            for (int i = 0; i < count; ++i) D[i] = std::sin(A[i] * DEG2RAD);
            break;
        case ROp::Cos:
            for (int i = 0; i < count; ++i) D[i] = std::cos(A[i] * DEG2RAD);
            break;
        case ROp::Atan:
            for (int i = 0; i < count; ++i) {
                double ang = std::atan2(A[i], B[i]) * RAD2DEG;
                if (ang < 0.0) ang += 360.0;
                D[i] = ang;
            }
            break;
        case ROp::Exp:
            for (int i = 0; i < count; ++i) D[i] = std::pow(A[i], B[i]);
            break;
        case ROp::Ln:
            for (int i = 0; i < count; ++i) D[i] = (A[i] > 0.0) ? std::log(A[i]) : 0.0;
            break;
        case ROp::Log:
            for (int i = 0; i < count; ++i) D[i] = (A[i] > 0.0) ? std::log10(A[i]) : 0.0;
            break;
        case ROp::Eq:
            for (int i = 0; i < count; ++i) D[i] = (A[i] == B[i]) ? 1.0 : 0.0;
            break;
        case ROp::Ne:
            for (int i = 0; i < count; ++i) D[i] = (A[i] != B[i]) ? 1.0 : 0.0;
            break;
        case ROp::Gt:
            for (int i = 0; i < count; ++i) D[i] = (A[i] > B[i]) ? 1.0 : 0.0;
            break;
        case ROp::Ge:
            for (int i = 0; i < count; ++i) D[i] = (A[i] >= B[i]) ? 1.0 : 0.0;
            break;
        case ROp::Lt:
            for (int i = 0; i < count; ++i) D[i] = (A[i] < B[i]) ? 1.0 : 0.0;
            break;
        case ROp::Le:
            for (int i = 0; i < count; ++i) D[i] = (A[i] <= B[i]) ? 1.0 : 0.0;
            break;
        case ROp::And:
            for (int i = 0; i < count; ++i) D[i] = static_cast<double>(static_cast<int32_t>(static_cast<int64_t>(A[i])) & static_cast<int32_t>(static_cast<int64_t>(B[i])));
            break;
        case ROp::Or:
            for (int i = 0; i < count; ++i) D[i] = static_cast<double>(static_cast<int32_t>(static_cast<int64_t>(A[i])) | static_cast<int32_t>(static_cast<int64_t>(B[i])));
            break;
        case ROp::Xor:
            for (int i = 0; i < count; ++i) D[i] = static_cast<double>(static_cast<int32_t>(static_cast<int64_t>(A[i])) ^ static_cast<int32_t>(static_cast<int64_t>(B[i])));
            break;
        case ROp::Not:
            for (int i = 0; i < count; ++i) {
                int64_t v = static_cast<int64_t>(A[i]);
                D[i] = (v == 0 || v == 1) ? static_cast<double>(1 - v) : static_cast<double>(~static_cast<int32_t>(v));
            }
            break;
        case ROp::Bitshift:
            for (int i = 0; i < count; ++i) {
                uint32_t ua = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int64_t>(A[i])));
                int32_t sh = static_cast<int32_t>(static_cast<int64_t>(B[i]));
                uint32_t r = (sh >= 0 && sh < 32) ? (ua << sh) : ((sh < 0 && sh > -32) ? (ua >> (-sh)) : 0u);
                D[i] = static_cast<double>(static_cast<int32_t>(r));
            }
            break;
        case ROp::LoopBegin: {
            if constexpr (USE_MASK) {
                int32_t midx = static_cast<int32_t>(ins.a) - 1;
                LoopFrame& lf = loop_stk[lsp++];
                lf.remaining = ins.arg32;
                lf.body_pc = pc;
                lf.saved_alive = alive_cnt;
                lf.loop_alive = alive_cnt;
                std::memset(lf.changed, 0, sizeof(lf.changed));
                lf.meta_idx = midx;
                lf.iter = 0;
                lf.next_ckpt = 16;
                lf.saved_iter = 0;
                lf.check_fixed_pt = (ins.b != 0);
                if (midx >= 0 || lf.check_fixed_pt) {
                    MaskFrame& nf = mask_stk[msp + 1];
                    const MaskFrame& cf = mask_stk[msp];
                    std::memcpy(nf.mask, cf.mask, static_cast<size_t>(count));
                    nf.saved_alive = alive_cnt;
                    ++msp;
                }
            }
            break;
        }
        case ROp::IfBreakLoop: {
            if constexpr (USE_MASK) {
                int next_alive = 0;
                MaskFrame& nf = mask_stk[msp + 1];
                const MaskFrame& cf = mask_stk[msp];
                for (int i = 0; i < count; ++i) {
                    uint8_t m = (cf.mask[i] && A[i] != 0.0) ? 1 : 0;
                    nf.mask[i] = m;
                    next_alive += m;
                }
                loop_stk[lsp - 1].loop_alive = next_alive;
                if (next_alive == 0) {
                    LoopFrame& lf = loop_stk[--lsp];
                    if (lf.meta_idx >= 0 || lf.check_fixed_pt) --msp;
                    alive_cnt = lf.saved_alive;
                    pc = ins.arg32;
                } else {
                    nf.saved_alive = next_alive;
                    ++msp;
                    alive_cnt = next_alive;
                }
            }
            break;
        }
        case ROp::IfBegin: {
            if constexpr (USE_MASK) {
                int next_alive = 0;
                MaskFrame& nf = mask_stk[msp + 1];
                const MaskFrame& cf = mask_stk[msp];
                for (int i = 0; i < count; ++i) {
                    uint8_t m = (cf.mask[i] && A[i] != 0.0) ? 1 : 0;
                    nf.mask[i] = m;
                    next_alive += m;
                }
                if (next_alive == 0) {
                    pc = ins.arg32;
                } else {
                    nf.saved_alive = alive_cnt;
                    ++msp;
                    alive_cnt = next_alive;
                }
            }
            break;
        }
        case ROp::BlendPhi: {
            if constexpr (USE_MASK) {
                const uint16_t poff = ins.a;
                const uint16_t pcnt = ins.b;
                const MaskFrame& cf = mask_stk[msp];
                const bool track_fp = (lsp > 0 && loop_stk[lsp - 1].check_fixed_pt);
                if (pcnt == 1) {
                    double* __restrict PD = regs + static_cast<size_t>(phis[poff].dst) * MAX_N;
                    const double* __restrict PS = regs + static_cast<size_t>(phis[poff].src) * MAX_N;
                    for (int i = 0; i < count; ++i) {
                        if (cf.mask[i]) {
                            if (track_fp && PS[i] != PD[i]) loop_stk[lsp - 1].changed[i] = 1;
                            PD[i] = PS[i];
                        }
                    }
                } else if (pcnt > 1) {
                    double tmp[64];
                    for (int i = 0; i < count; ++i) {
                        if (!cf.mask[i]) continue;
                        for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                            tmp[k] = regs[static_cast<size_t>(phis[poff + k].src) * MAX_N + i];
                        }
                        for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                            double& dr = regs[static_cast<size_t>(phis[poff + k].dst) * MAX_N + i];
                            if (track_fp && tmp[k] != dr) loop_stk[lsp - 1].changed[i] = 1;
                            dr = tmp[k];
                        }
                    }
                }
                alive_cnt = cf.saved_alive;
                --msp;
            }
            break;
        }
        case ROp::IfElseBegin: {
            if constexpr (USE_MASK) {
                int t_alive = 0, f_alive = 0;
                MaskFrame& tf = mask_stk[msp + 1];
                ElseFrame& ef = else_stk[esp];
                const MaskFrame& cf = mask_stk[msp];
                for (int i = 0; i < count; ++i) {
                    uint8_t mt = (cf.mask[i] && A[i] != 0.0) ? 1 : 0;
                    uint8_t mf = (cf.mask[i] && !mt) ? 1 : 0;
                    tf.mask[i] = mt;
                    ef.mask[i] = mf;
                    t_alive += mt;
                    f_alive += mf;
                }
                ef.alive_cnt = f_alive;
                ef.saved_alive = alive_cnt;
                ++esp;
                if (t_alive == 0) {
                    pc = ins.arg32;
                } else {
                    tf.saved_alive = alive_cnt;
                    ++msp;
                    alive_cnt = t_alive;
                }
            }
            break;
        }
        case ROp::IfElseMid: {
            if constexpr (USE_MASK) {
                const uint16_t poff = ins.a;
                const uint16_t pcnt = ins.b;
                const MaskFrame& cf = mask_stk[msp];
                for (int i = 0; i < count; ++i) {
                    if (!cf.mask[i]) continue;
                    for (uint16_t k = 0; k < pcnt; ++k) {
                        regs[static_cast<size_t>(phis[poff + k].dst) * MAX_N + i] =
                            regs[static_cast<size_t>(phis[poff + k].src) * MAX_N + i];
                    }
                }
                alive_cnt = cf.saved_alive;
                --msp;
            }
            break;
        }
        case ROp::ElseStart: {
            if constexpr (USE_MASK) {
                const ElseFrame& ef = else_stk[--esp];
                if (ef.alive_cnt == 0) {
                    alive_cnt = ef.saved_alive;
                    pc = ins.arg32;
                } else {
                    MaskFrame& nf = mask_stk[++msp];
                    nf.saved_alive = ef.saved_alive;
                    std::memcpy(nf.mask, ef.mask, static_cast<size_t>(count));
                    alive_cnt = ef.alive_cnt;
                }
            }
            break;
        }
        case ROp::LoopEnd: {
            if constexpr (USE_MASK) {
                const uint16_t poff = ins.a;
                const uint16_t pcnt = ins.b;
                if (pcnt > 0) {
                    double tmp[64];
                    for (int i = 0; i < count; ++i) {
                        for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                            tmp[k] = regs[static_cast<size_t>(phis[poff + k].src) * MAX_N + i];
                        }
                        for (uint16_t k = 0; k < pcnt && k < 64; ++k) {
                            regs[static_cast<size_t>(phis[poff + k].dst) * MAX_N + i] = tmp[k];
                        }
                    }
                }
                LoopFrame& lf = loop_stk[lsp - 1];
                if (lf.check_fixed_pt) {
                    int kept = 0;
                    MaskFrame& bf = mask_stk[msp];
                    for (int i = 0; i < count; ++i) {
                        bf.mask[i] = static_cast<uint8_t>(bf.mask[i] & lf.changed[i]);
                        kept += bf.mask[i];
                    }
                    lf.loop_alive = kept;
                    std::memset(lf.changed, 0, sizeof(lf.changed));
                }
                int32_t rem_after = lf.remaining - 1;
                if (lf.meta_idx >= 0 && rem_after > 0 && lf.loop_alive > 0) {
                    const auto& lm = fn.loop_metas[lf.meta_idx];
                    ++lf.iter;
                    MaskFrame& bf = mask_stk[msp];
                    if (lf.iter == lf.next_ckpt) {
                        for (int i = 0; i < count; ++i) {
                            if (!bf.mask[i]) continue;
                            for (uint8_t s = 0; s < lm.n_state; ++s)
                                lf.saved_state[s][i] = regs[static_cast<size_t>(lm.state_regs[s]) * MAX_N + i];
                            for (uint8_t a = 0; a < lm.n_acc; ++a)
                                lf.saved_acc[a][i] = regs[static_cast<size_t>(lm.acc_regs[a]) * MAX_N + i];
                        }
                        lf.saved_iter = lf.iter;
                        lf.next_ckpt <<= 1;
                    } else if (lf.saved_iter > 0) {
                        double p = static_cast<double>(lf.iter - lf.saved_iter);
                        double drem = static_cast<double>(rem_after);
                        int kept = 0;
                        for (int i = 0; i < count; ++i) {
                            if (!bf.mask[i]) continue;
                            bool eq = true;
                            for (uint8_t s = 0; s < lm.n_state; ++s) {
                                if (regs[static_cast<size_t>(lm.state_regs[s]) * MAX_N + i] != lf.saved_state[s][i]) {
                                    eq = false; break;
                                }
                            }
                            if (eq) {
                                bool qual = true;
                                bool full_flags[2]{false, false};
                                for (uint8_t a = 0; a < lm.n_acc; ++a) {
                                    double da = regs[static_cast<size_t>(lm.acc_regs[a]) * MAX_N + i] - lf.saved_acc[a][i];
                                    bool is_zero = (da == 0.0);
                                    bool is_full = (da == p * lm.acc_step[a]);
                                    full_flags[a] = is_full;
                                    if (!is_zero && !is_full) { qual = false; break; }
                                }
                                if (qual) {
                                    for (uint8_t a = 0; a < lm.n_acc; ++a) {
                                        if (full_flags[a]) {
                                            regs[static_cast<size_t>(lm.acc_regs[a]) * MAX_N + i] += drem * lm.acc_step[a];
                                        }
                                    }
                                    bf.mask[i] = 0;
                                    continue;
                                }
                            }
                            ++kept;
                        }
                        lf.loop_alive = kept;
                    }
                }
                if (--lf.remaining > 0 && lf.loop_alive > 0) {
                    alive_cnt = lf.loop_alive;
                    pc = lf.body_pc;
                } else {
                    if (lf.meta_idx >= 0 || lf.check_fixed_pt) --msp;
                    alive_cnt = lf.saved_alive;
                    --lsp;
                }
            }
            break;
        }
        case ROp::RunU32Span:
            run_u32_span_portable<MAX_N>(fn.u32_spans[ins.arg32], regs, MAX_N, count);
            break;
        }
    }

    const int nout = fn.n;
    const bool has_range = static_cast<int>(fn.range.size()) >= 2 * nout;
    for (int i = 0; i < count; ++i) {
        double* dst = out_interleaved + static_cast<size_t>(i) * static_cast<size_t>(nout);
        for (int j = 0; j < nout; ++j) {
            double val = regs[static_cast<size_t>(fn.reg_outputs[j]) * MAX_N + i];
            if (!std::isfinite(val)) val = 0.0;
            if (has_range) val = clamp_d(val, fn.range[2 * j], fn.range[2 * j + 1]);
            dst[j] = val;
        }
    }
}

} // namespace

void Function::eval(const double* in, double* out) const noexcept {
    constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
    constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;

    double clamped_in[64];
    int mc = std::min(m, 64);
    for (int i = 0; i < mc; ++i) {
        clamped_in[i] = clamp_d(in[i], domain[2 * i], domain[2 * i + 1]);
    }

    switch (type) {
    case Type::Exponential: {
        double x = clamped_in[0];
        double p = std::pow(x, exponent);
        if (!std::isfinite(p)) p = 0.0;
        for (int j = 0; j < n; ++j) {
            double v = c0[j] + p * (c1[j] - c0[j]);
            if (static_cast<int>(range.size()) >= 2 * (j + 1)) {
                v = clamp_d(v, range[2 * j], range[2 * j + 1]);
            }
            out[j] = v;
        }
        return;
    }

    case Type::Stitching: {
        double x = clamped_in[0];
        size_t k = subs.size();
        if (k == 0) {
            for (int j = 0; j < n; ++j) out[j] = 0.0;
            return;
        }
        size_t idx = 0;
        while (idx < bounds.size() && x >= bounds[idx]) ++idx;
        if (idx >= k) idx = k - 1;
        double d0 = (idx == 0) ? domain[0] : bounds[idx - 1];
        double d1 = (idx == k - 1) ? domain[1] : bounds[idx];
        double sx = interp_linear(x, d0, d1, st_encode[2 * idx], st_encode[2 * idx + 1]);
        double sub_in[64]{};
        sub_in[0] = sx;
        double sub_out[64]{};
        if (subs[idx]->m <= 64 && subs[idx]->n <= 64) {
            subs[idx]->eval(sub_in, sub_out);
        }
        int copy_n = std::min({n, subs[idx]->n, 64});
        for (int j = 0; j < copy_n; ++j) out[j] = sub_out[j];
        for (int j = copy_n; j < n; ++j) out[j] = 0.0;
        if (static_cast<int>(range.size()) >= 2 * n) {
            for (int j = 0; j < n; ++j) out[j] = clamp_d(out[j], range[2 * j], range[2 * j + 1]);
        }
        return;
    }

    case Type::Sampled: {
        if (samples.empty() || mc == 0) {
            for (int j = 0; j < n; ++j) out[j] = 0.0;
            return;
        }
        int i0[64], i1[64];
        double f[64];
        for (int i = 0; i < mc; ++i) {
            double ei = interp_linear(clamped_in[i], domain[2 * i], domain[2 * i + 1],
                                      encode[2 * i], encode[2 * i + 1]);
            ei = clamp_d(ei, 0.0, static_cast<double>(size[i] - 1));
            int lo = static_cast<int>(std::floor(ei));
            int hi = std::min(lo + 1, size[i] - 1);
            i0[i] = lo;
            i1[i] = hi;
            f[i] = ei - static_cast<double>(lo);
        }
        for (int j = 0; j < n; ++j) out[j] = 0.0;
        if (mc <= 8) {
            int corners = 1 << mc;
            for (int mask = 0; mask < corners; ++mask) {
                double w = 1.0;
                size_t flat = 0;
                size_t stride = 1;
                for (int i = 0; i < mc; ++i) {
                    int coord = (mask & (1 << i)) ? i1[i] : i0[i];
                    w *= (mask & (1 << i)) ? f[i] : (1.0 - f[i]);
                    flat += static_cast<size_t>(coord) * stride;
                    stride *= static_cast<size_t>(size[i]);
                }
                if (w == 0.0) continue;
                size_t base = flat * static_cast<size_t>(n);
                if (base + static_cast<size_t>(n) <= samples.size()) {
                    for (int j = 0; j < n; ++j) out[j] += w * samples[base + j];
                }
            }
        } else {
            // High-dimensional (mc > 8, e.g. 13-ink DeviceN): Kuhn simplex interpolation
            // Evaluates only mc + 1 vertices instead of 2^mc, exact for all affine/linear functions!
            size_t strides[64];
            size_t st = 1;
            size_t flat = 0;
            int order[64];
            for (int i = 0; i < mc; ++i) {
                strides[i] = st;
                flat += static_cast<size_t>(i0[i]) * st;
                st *= static_cast<size_t>(size[i]);
                order[i] = i;
            }
            // Sort dimensions by descending fractional coordinate f[i]
            for (int a = 1; a < mc; ++a) {
                int key = order[a];
                int b = a - 1;
                while (b >= 0 && f[order[b]] < f[key]) {
                    order[b + 1] = order[b];
                    --b;
                }
                order[b + 1] = key;
            }
            double prev_f = 1.0;
            for (int k = 0; k <= mc; ++k) {
                double cur_f = (k < mc) ? f[order[k]] : 0.0;
                double w = prev_f - cur_f;
                if (w > 0.0) {
                    size_t base = flat * static_cast<size_t>(n);
                    if (base + static_cast<size_t>(n) <= samples.size()) {
                        for (int j = 0; j < n; ++j) out[j] += w * samples[base + j];
                    }
                }
                if (k < mc) {
                    int d = order[k];
                    flat += static_cast<size_t>(i1[d] - i0[d]) * strides[d];
                }
                prev_f = cur_f;
            }
        }
        for (int j = 0; j < n; ++j) {
            double v = decode[2 * j] + out[j] * (decode[2 * j + 1] - decode[2 * j]);
            if (static_cast<int>(range.size()) >= 2 * (j + 1)) {
                v = clamp_d(v, range[2 * j], range[2 * j + 1]);
            }
            out[j] = v;
        }
        return;
    }

    case Type::PostScript: {
        if (code.empty() && has_reg_ir) {
            if (m == 1) {
                double dummy = 0.0;
                eval_reg_ir_chunk_portable<1>(*this, &clamped_in[0], &dummy, 1, out);
                return;
            }
            if (m == 2) {
                eval_batch_2d(&clamped_in[0], &clamped_in[1], 1, out);
                return;
            }
        }
        constexpr int STACK_CAP = 512;
        double st[STACK_CAP];
        int sp = 0;
        for (int i = 0; i < mc; ++i) st[sp++] = clamped_in[i];

        const Instr* prog = code.data();
        const double* cpool = consts.data();
        const int32_t plen = static_cast<int32_t>(code.size());
        int32_t pc = 0;

        while (pc < plen) {
            const Instr ins = prog[pc++];
            switch (ins.op) {
            case Op::PushConst:
                if (sp >= STACK_CAP) goto done_ps;
                st[sp++] = cpool[ins.arg];
                break;
            case Op::Add:
                if (sp < 2) goto done_ps;
                st[sp - 2] = st[sp - 2] + st[sp - 1]; --sp; break;
            case Op::Sub:
                if (sp < 2) goto done_ps;
                st[sp - 2] = st[sp - 2] - st[sp - 1]; --sp; break;
            case Op::Mul:
                if (sp < 2) goto done_ps;
                st[sp - 2] = st[sp - 2] * st[sp - 1]; --sp; break;
            case Op::Div:
                if (sp < 2) goto done_ps;
                st[sp - 2] = (st[sp - 1] != 0.0) ? (st[sp - 2] / st[sp - 1]) : 0.0; --sp; break;
            case Op::Idiv: {
                if (sp < 2) goto done_ps;
                int64_t a = static_cast<int64_t>(st[sp - 2]);
                int64_t b = static_cast<int64_t>(st[sp - 1]);
                st[sp - 2] = (b != 0) ? static_cast<double>(a / b) : 0.0;
                --sp; break;
            }
            case Op::Mod: {
                if (sp < 2) goto done_ps;
                int64_t a = static_cast<int64_t>(st[sp - 2]);
                int64_t b = static_cast<int64_t>(st[sp - 1]);
                st[sp - 2] = (b != 0) ? static_cast<double>(a % b) : 0.0;
                --sp; break;
            }
            case Op::Abs:
                if (sp < 1) goto done_ps;
                st[sp - 1] = std::abs(st[sp - 1]); break;
            case Op::Neg:
                if (sp < 1) goto done_ps;
                st[sp - 1] = -st[sp - 1]; break;
            case Op::Ceiling:
                if (sp < 1) goto done_ps;
                st[sp - 1] = std::ceil(st[sp - 1]); break;
            case Op::Floor:
                if (sp < 1) goto done_ps;
                st[sp - 1] = std::floor(st[sp - 1]); break;
            case Op::Round:
                if (sp < 1) goto done_ps;
                st[sp - 1] = std::floor(st[sp - 1] + 0.5); break;
            case Op::Truncate:
            case Op::Cvi:
                if (sp < 1) goto done_ps;
                st[sp - 1] = std::trunc(st[sp - 1]); break;
            case Op::Cvr:
                break;
            case Op::Sqrt:
                if (sp < 1) goto done_ps;
                st[sp - 1] = st[sp - 1] >= 0.0 ? std::sqrt(st[sp - 1]) : 0.0; break;
            case Op::Sin:
                if (sp < 1) goto done_ps;
                st[sp - 1] = std::sin(st[sp - 1] * DEG2RAD); break;
            case Op::Cos:
                if (sp < 1) goto done_ps;
                st[sp - 1] = std::cos(st[sp - 1] * DEG2RAD); break;
            case Op::Atan: {
                if (sp < 2) goto done_ps;
                double a = std::atan2(st[sp - 2], st[sp - 1]) * RAD2DEG;
                if (a < 0.0) a += 360.0;
                st[sp - 2] = a; --sp; break;
            }
            case Op::Exp:
                if (sp < 2) goto done_ps;
                st[sp - 2] = std::pow(st[sp - 2], st[sp - 1]); --sp; break;
            case Op::Ln:
                if (sp < 1) goto done_ps;
                st[sp - 1] = st[sp - 1] > 0.0 ? std::log(st[sp - 1]) : 0.0; break;
            case Op::Log:
                if (sp < 1) goto done_ps;
                st[sp - 1] = st[sp - 1] > 0.0 ? std::log10(st[sp - 1]) : 0.0; break;
            case Op::Eq:
                if (sp < 2) goto done_ps;
                st[sp - 2] = (st[sp - 2] == st[sp - 1]) ? 1.0 : 0.0; --sp; break;
            case Op::Ne:
                if (sp < 2) goto done_ps;
                st[sp - 2] = (st[sp - 2] != st[sp - 1]) ? 1.0 : 0.0; --sp; break;
            case Op::Gt:
                if (sp < 2) goto done_ps;
                st[sp - 2] = (st[sp - 2] > st[sp - 1]) ? 1.0 : 0.0; --sp; break;
            case Op::Ge:
                if (sp < 2) goto done_ps;
                st[sp - 2] = (st[sp - 2] >= st[sp - 1]) ? 1.0 : 0.0; --sp; break;
            case Op::Lt:
                if (sp < 2) goto done_ps;
                st[sp - 2] = (st[sp - 2] < st[sp - 1]) ? 1.0 : 0.0; --sp; break;
            case Op::Le:
                if (sp < 2) goto done_ps;
                st[sp - 2] = (st[sp - 2] <= st[sp - 1]) ? 1.0 : 0.0; --sp; break;
            case Op::And: {
                if (sp < 2) goto done_ps;
                int32_t a = static_cast<int32_t>(static_cast<int64_t>(st[sp - 2]));
                int32_t b = static_cast<int32_t>(static_cast<int64_t>(st[sp - 1]));
                st[sp - 2] = static_cast<double>(a & b); --sp; break;
            }
            case Op::Or: {
                if (sp < 2) goto done_ps;
                int32_t a = static_cast<int32_t>(static_cast<int64_t>(st[sp - 2]));
                int32_t b = static_cast<int32_t>(static_cast<int64_t>(st[sp - 1]));
                st[sp - 2] = static_cast<double>(a | b); --sp; break;
            }
            case Op::Xor: {
                if (sp < 2) goto done_ps;
                int32_t a = static_cast<int32_t>(static_cast<int64_t>(st[sp - 2]));
                int32_t b = static_cast<int32_t>(static_cast<int64_t>(st[sp - 1]));
                st[sp - 2] = static_cast<double>(a ^ b); --sp; break;
            }
            case Op::Not: {
                if (sp < 1) goto done_ps;
                double v = st[sp - 1];
                if (v == 0.0) st[sp - 1] = 1.0;
                else if (v == 1.0) st[sp - 1] = 0.0;
                else st[sp - 1] = static_cast<double>(~static_cast<int32_t>(static_cast<int64_t>(v)));
                break;
            }
            case Op::Bitshift: {
                if (sp < 2) goto done_ps;
                uint32_t a = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int64_t>(st[sp - 2])));
                int32_t sh = static_cast<int32_t>(static_cast<int64_t>(st[sp - 1]));
                uint32_t r = 0;
                if (sh >= 0 && sh < 32) r = a << sh;
                else if (sh < 0 && sh > -32) r = a >> (-sh);
                st[sp - 2] = static_cast<double>(static_cast<int32_t>(r));
                --sp; break;
            }
            case Op::Dup:
                if (sp < 1 || sp >= STACK_CAP) goto done_ps;
                st[sp] = st[sp - 1]; ++sp; break;
            case Op::Pop:
                if (sp < 1) goto done_ps;
                --sp; break;
            case Op::Exch:
                if (sp < 2) goto done_ps;
                std::swap(st[sp - 1], st[sp - 2]); break;
            case Op::Index: {
                if (sp < 1) goto done_ps;
                int idx = static_cast<int>(st[--sp]);
                if (idx < 0 || idx >= sp || sp >= STACK_CAP) goto done_ps;
                st[sp] = st[sp - 1 - idx]; ++sp; break;
            }
            case Op::Copy: {
                if (sp < 1) goto done_ps;
                int cnt = static_cast<int>(st[--sp]);
                if (cnt < 0 || cnt > sp || sp + cnt > STACK_CAP) goto done_ps;
                for (int k = 0; k < cnt; ++k) st[sp + k] = st[sp - cnt + k];
                sp += cnt; break;
            }
            case Op::Roll: {
                if (sp < 2) goto done_ps;
                int j = static_cast<int>(st[--sp]);
                int cnt = static_cast<int>(st[--sp]);
                if (cnt < 0 || cnt > sp) goto done_ps;
                if (cnt > 1) {
                    int shift = ((j % cnt) + cnt) % cnt;
                    if (shift != 0) {
                        double* base = st + (sp - cnt);
                        std::rotate(base, base + (cnt - shift), base + cnt);
                    }
                }
                break;
            }
            case Op::JumpIfFalse:
                if (sp < 1) goto done_ps;
                if (st[--sp] == 0.0) pc = ins.arg;
                break;
            case Op::Jump:
                pc = ins.arg;
                break;
            }
        }
    done_ps:
        int avail = std::min(sp, n);
        int start = sp - avail;
        for (int j = 0; j < n; ++j) {
            double v = (j < avail && std::isfinite(st[start + j])) ? st[start + j] : 0.0;
            if (static_cast<int>(range.size()) >= 2 * (j + 1)) {
                v = clamp_d(v, range[2 * j], range[2 * j + 1]);
            }
            out[j] = v;
        }
        return;
    }
    }
}

void Function::eval_batch_2d(const double* xs, const double* ys, int count, double* out_interleaved) const {
    if (count <= 0) return;
    if (type == Type::PostScript && has_reg_ir && m == 2 && n <= 16) {
#if defined(__AVX2__)
        if (!reg_has_branches && !u32_spans.empty()) {
            // Huge straight-line integer pipeline (e.g. Feistel / hashes): 2048-pixel L1 columnar chunks!
            constexpr int CHUNK = 2048;
            for (int off = 0; off < count; off += CHUNK) {
                int c = std::min(CHUNK, count - off);
                eval_reg_ir_chunk_avx2<512>(*this, xs + off, ys + off, c, out_interleaved + static_cast<size_t>(off) * n);
            }
            return;
        } else if (!reg_has_branches) {
            constexpr int CHUNK = 256;
            for (int off = 0; off < count; off += CHUNK) {
                int c = std::min(CHUNK, count - off);
                eval_reg_ir_chunk_avx2<64>(*this, xs + off, ys + off, c, out_interleaved + static_cast<size_t>(off) * n);
            }
            return;
        } else {
            // Branched / iterative PS4: 128-pixel (32 AVX2 vectors) chunks with per-vector alive_mask!
            constexpr int CHUNK = 128;
            for (int off = 0; off < count; off += CHUNK) {
                int c = std::min(CHUNK, count - off);
                eval_reg_ir_chunk_avx2<32>(*this, xs + off, ys + off, c, out_interleaved + static_cast<size_t>(off) * n);
            }
            return;
        }
#else
        if (!reg_has_branches && !u32_spans.empty()) {
            constexpr int CHUNK = 1024;
            for (int off = 0; off < count; off += CHUNK) {
                int c = std::min(CHUNK, count - off);
                eval_reg_ir_chunk_portable<1024>(*this, xs + off, ys + off, c, out_interleaved + static_cast<size_t>(off) * n);
            }
            return;
        } else if (!reg_has_branches) {
            constexpr int CHUNK = 256;
            for (int off = 0; off < count; off += CHUNK) {
                int c = std::min(CHUNK, count - off);
                eval_reg_ir_chunk_portable<256>(*this, xs + off, ys + off, c, out_interleaved + static_cast<size_t>(off) * n);
            }
            return;
        } else {
            constexpr int CHUNK = 128;
            for (int off = 0; off < count; off += CHUNK) {
                int c = std::min(CHUNK, count - off);
                eval_reg_ir_chunk_portable<128>(*this, xs + off, ys + off, c, out_interleaved + static_cast<size_t>(off) * n);
            }
            return;
        }
#endif
    }
    for (int i = 0; i < count; ++i) {
        double in[16]{};
        in[0] = xs[i];
        in[1] = ys[i];
        eval(in, out_interleaved + static_cast<size_t>(i) * static_cast<size_t>(n));
    }
}

static std::shared_ptr<Function> parse_function_memo(
    pdf::Document& doc, const pdf::PdfObj& fn_obj, int depth,
    std::unordered_map<int, std::shared_ptr<Function>>& memo) {
    if (depth > 32) return nullptr;
    int ref_id = fn_obj.is_ref() ? fn_obj.refval.num : 0;
    if (ref_id > 0) {
        if (auto it = memo.find(ref_id); it != memo.end()) return it->second;
    }
    pdf::PdfObj obj = doc.resolve(fn_obj);
    if (!obj.is_dict() && !obj.is_stream()) return nullptr;
    if (ref_id == 0 && obj.is_stream() && obj.stream->obj_num > 0) {
        ref_id = obj.stream->obj_num;
        if (auto it = memo.find(ref_id); it != memo.end()) return it->second;
    }

    int ftype = static_cast<int>(doc.dict_get_resolved(obj, "FunctionType").as_int(-1));
    auto fn = std::make_shared<Function>();

    auto read_doubles = [&](std::string_view key, std::vector<double>& dst) {
        pdf::PdfObj a = doc.dict_get_resolved(obj, key);
        if (!a.is_array()) return false;
        dst.clear();
        dst.reserve(a.arr->size());
        for (const auto& el : *a.arr) dst.push_back(doc.resolve(el).as_num(0.0));
        return true;
    };

    if (!read_doubles("Domain", fn->domain) || fn->domain.size() < 2 || (fn->domain.size() & 1)) {
        return nullptr;
    }
    fn->m = static_cast<int>(fn->domain.size() / 2);
    if (fn->m <= 0 || fn->m > 64) return nullptr;
    read_doubles("Range", fn->range);
    if (fn->range.size() >= 2 && !(fn->range.size() & 1)) {
        fn->n = static_cast<int>(fn->range.size() / 2);
        if (fn->n > 64) return nullptr;
    }

    if (ftype == 0) {
        if (!obj.is_stream()) return nullptr;
        fn->type = Function::Type::Sampled;
        pdf::PdfObj sz = doc.dict_get_resolved(obj, "Size");
        if (!sz.is_array() || static_cast<int>(sz.arr->size()) != fn->m) return nullptr;
        uint64_t total_samples = 1;
        for (const auto& el : *sz.arr) {
            int s = static_cast<int>(doc.resolve(el).as_int(0));
            if (s <= 0 || s > 4'000'000) return nullptr;
            fn->size.push_back(s);
            total_samples *= static_cast<uint64_t>(s);
            if (total_samples > 16'000'000ULL) return nullptr;
        }
        fn->bits_per_sample = static_cast<int>(doc.dict_get_resolved(obj, "BitsPerSample").as_int(8));
        if (fn->bits_per_sample != 1 && fn->bits_per_sample != 2 && fn->bits_per_sample != 4 &&
            fn->bits_per_sample != 8 && fn->bits_per_sample != 12 && fn->bits_per_sample != 16 &&
            fn->bits_per_sample != 24 && fn->bits_per_sample != 32) {
            return nullptr;
        }
        if (fn->range.size() < 2) return nullptr;
        fn->n = static_cast<int>(fn->range.size() / 2);
        if (fn->n <= 0 || fn->n > 64) return nullptr;

        if (!read_doubles("Encode", fn->encode) || static_cast<int>(fn->encode.size()) != 2 * fn->m) {
            fn->encode.resize(2 * fn->m);
            for (int i = 0; i < fn->m; ++i) {
                fn->encode[2 * i] = 0.0;
                fn->encode[2 * i + 1] = static_cast<double>(fn->size[i] - 1);
            }
        }
        if (!read_doubles("Decode", fn->decode) || static_cast<int>(fn->decode.size()) != 2 * fn->n) {
            fn->decode = fn->range;
        }

        auto dec = doc.decode_stream(*obj.stream, false, 64ULL * 1024 * 1024);
        if (!dec.ok) return nullptr;

        uint64_t num_vals = total_samples * static_cast<uint64_t>(fn->n);
        if (num_vals > 32'000'000ULL) return nullptr;
        fn->samples.resize(static_cast<size_t>(num_vals), 0.0);

        double denom = static_cast<double>((1ULL << fn->bits_per_sample) - 1ULL);
        size_t bit_pos = 0;
        size_t total_bits = dec.data.size() * 8;
        int bps = fn->bits_per_sample;
        for (size_t k = 0; k < num_vals && bit_pos + bps <= total_bits; ++k) {
            uint64_t val = 0;
            for (int b = 0; b < bps; ++b) {
                size_t bp = bit_pos + b;
                val = (val << 1) | ((dec.data[bp >> 3] >> (7 - (bp & 7))) & 1u);
            }
            bit_pos += bps;
            fn->samples[k] = static_cast<double>(val) / denom;
        }
        if (ref_id > 0) memo[ref_id] = fn;
        return fn;
    } else if (ftype == 2) {
        fn->type = Function::Type::Exponential;
        fn->exponent = doc.dict_get_resolved(obj, "N").as_num(1.0);
        if (!read_doubles("C0", fn->c0)) fn->c0 = {0.0};
        if (!read_doubles("C1", fn->c1)) fn->c1 = {1.0};
        fn->n = static_cast<int>(std::min(fn->c0.size(), fn->c1.size()));
        if (fn->n <= 0 || fn->n > 64) return nullptr;
        if (ref_id > 0) memo[ref_id] = fn;
        return fn;
    } else if (ftype == 3) {
        fn->type = Function::Type::Stitching;
        pdf::PdfObj fns = doc.dict_get_resolved(obj, "Functions");
        if (!fns.is_array() || fns.arr->empty()) return nullptr;
        for (const auto& f : *fns.arr) {
            auto sub = parse_function_memo(doc, f, depth + 1, memo);
            if (!sub) return nullptr;
            fn->subs.push_back(std::move(sub));
        }
        fn->n = fn->subs[0]->n;
        if (fn->n <= 0 || fn->n > 64) return nullptr;
        read_doubles("Bounds", fn->bounds);
        read_doubles("Encode", fn->st_encode);
        if (fn->st_encode.size() < 2 * fn->subs.size()) return nullptr;
        if (ref_id > 0) memo[ref_id] = fn;
        return fn;
    } else if (ftype == 4) {
        if (!obj.is_stream()) return nullptr;
        fn->type = Function::Type::PostScript;
        if (fn->range.size() < 2) return nullptr;
        fn->n = static_cast<int>(fn->range.size() / 2);
        if (fn->n <= 0 || fn->n > 64) return nullptr;

        auto dec = doc.decode_stream(*obj.stream, false, 64ULL * 1024 * 1024);
        if (!dec.ok) return nullptr;

        auto toks = tokenize_ps4(dec.data.data(), dec.data.size());
        if (toks.size() < 2 || toks.front().kind != PsTok::Kind::LBrace) return nullptr;

        std::vector<PsNode> ast;
        size_t idx = 1;
        if (!parse_ast_block(toks, idx, toks.size(), ast, 0)) return nullptr;

        // Always build stack bytecode as universal fallback (only if reasonable size)
        if (toks.size() <= 100'000) {
            emit_stack_bytecode(ast, *fn);
        }

        // General Register IR + Register-IR loop-rerolling + U32 span optimization!
        RegCompiler rc(*fn);
        bool reg_ok = rc.compile_nodes(ast) && static_cast<int>(rc.stk.size()) >= fn->n;
        if (reg_ok) {
            size_t start = rc.stk.size() - fn->n;
            for (int j = 0; j < fn->n; ++j) rc.ensure_materialized(rc.stk[start + j]);
            fn->reg_count = rc.max_reg;
            fn->reg_outputs.resize(fn->n);
            for (int j = 0; j < fn->n; ++j) fn->reg_outputs[j] = rc.stk[start + j];
            reroll_reg_ir(*fn);
            optimize_u32_spans(*fn);
            fn->has_reg_ir = true;
        } else if (fn->code.empty()) {
            emit_stack_bytecode(ast, *fn);
        }
        if (ref_id > 0) memo[ref_id] = fn;
        return fn;
    }

    return nullptr;
}

std::shared_ptr<Function> parse_function(pdf::Document& doc, const pdf::PdfObj& fn_obj, int depth) {
    std::unordered_map<int, std::shared_ptr<Function>> memo;
    return parse_function_memo(doc, fn_obj, depth, memo);
}

} // namespace orwink::psfn
