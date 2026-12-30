#pragma once

#include "base.hpp"
#include "pdf.hpp"
#include <cstdint>
#include <memory>
#include <vector>

namespace orwink::psfn {

// Compiled PDF Function (ISO 32000 §7.10): Type 0, 2, 3, 4
struct Function {
    enum class Type : uint8_t {
        Sampled = 0,
        Exponential = 2,
        Stitching = 3,
        PostScript = 4
    };

    Type type = Type::Exponential;
    int m = 1; // input dimension
    int n = 1; // output dimension
    std::vector<double> domain; // 2*m
    std::vector<double> range;  // 2*n (optional for type 2/3)

    // Type 0 (Sampled)
    std::vector<int> size;
    int bits_per_sample = 8;
    int order = 1;
    std::vector<double> encode;
    std::vector<double> decode;
    std::vector<double> samples;

    // Type 2 (Exponential)
    std::vector<double> c0;
    std::vector<double> c1;
    double exponent = 1.0;

    // Type 3 (Stitching)
    std::vector<std::shared_ptr<Function>> subs;
    std::vector<double> bounds;
    std::vector<double> st_encode;

    // Type 4 (PostScript Calculator) — compiled flat stack bytecode (universal fallback)
    enum class Op : uint8_t {
        PushConst,
        Abs, Add, Atan, Ceiling, Cos, Cvi, Cvr, Div, Exp, Floor, Idiv, Ln, Log, Mod, Mul, Neg, Round, Sin, Sqrt, Sub, Truncate,
        And, Bitshift, Eq, Ge, Gt, Le, Lt, Ne, Not, Or, Xor,
        Copy, Dup, Exch, Index, Pop, Roll,
        JumpIfFalse, // arg = target pc
        Jump         // arg = target pc
    };
    struct Instr {
        Op op = Op::PushConst;
        int32_t arg = 0;
    };
    std::vector<Instr> code;
    std::vector<double> consts;

    // Type 4 Register IR with Loop-Rerolling, Peephole Fusion & Columnar AVX2 Execution
    enum class ROp : uint8_t {
        LoadConst,      // dst = reg_consts[arg32]
        Mov,            // dst = a
        Add, Sub, Mul, Div, Idiv, Mod,
        AddConst,       // dst = a + reg_consts[arg32]
        SubConst,       // dst = a - reg_consts[arg32]
        MulConst,       // dst = a * reg_consts[arg32]
        AndConst,       // dst = int32(a) & arg32
        XorConst,       // dst = int32(a) ^ arg32
        ModConst,       // dst = a mod reg_consts[arg32] (using reg_inv_consts[arg32])
        Abs, Neg, Ceiling, Floor, Round, Truncate, Cvi,
        Sqrt, Sin, Cos, Atan, Exp, Ln, Log,
        Eq, Ne, Gt, Ge, Lt, Le,
        And, Or, Xor, Not, Bitshift,
        LoopBegin,      // arg32 = repeat count
        LoopEnd,        // a = phi_off, b = phi_cnt, arg32 = body_start_pc
        IfBegin,        // a = cond_r, arg32 = end_pc
        IfBreakLoop,    // a = cond_r, arg32 = loop_end_pc
        BlendPhi,       // a = phi_off, b = phi_cnt
        IfElseBegin,    // a = cond_r, arg32 = else_pc
        IfElseMid,      // a = phi_off, b = phi_cnt
        ElseStart,      // arg32 = end_pc
        RunU32Span      // arg32 = index into u32_spans (proven-safe unsigned 32-bit AVX2 block!)
    };
    struct RegInstr {
        ROp op = ROp::Mov;
        uint8_t pad = 0;
        uint16_t dst = 0;
        uint16_t a = 0;
        uint16_t b = 0;
        int32_t arg32 = 0;
    };
    struct PhiPair {
        uint16_t dst = 0;
        uint16_t src = 0;
    };

    // Proven-safe unsigned 32-bit straight-line AVX2 span (8 lanes/vector!)
    enum class U32Op : uint8_t {
        LoadConst, Mov,
        Add, Sub, Mul, And, Or, Xor,
        AddConst, MulConst, AndConst, XorConst, ModConst,
        // Fused 2-step & 3-step integer ops
        SqAddConst,     // dst = a*a + arg32
        MulAddConst,    // dst = a*imm2 + arg32
        XorAndConst,    // dst = (a ^ b) & arg32
        AddAndConst,    // dst = (a + b) & arg32
        XorModConst,    // dst = (a ^ b) % arg32
        AddModConst,    // dst = (a + b) % arg32
        // Fused full Feistel rounds (eliminates 50% of instruction stream & L1 temp write+reload on enigma!)
        FeistelSqAddAnd,  // dst = ((a*a + imm3) + b) & arg32
        FeistelSqXorAnd,  // dst = ((a*a + imm3) ^ b) & arg32
        FeistelSqAddMod,  // dst = ((a*a + imm3) + b) % arg32  (imm2 = Barrett M)
        FeistelSqXorMod,  // dst = ((a*a + imm3) ^ b) % arg32  (imm2 = Barrett M)
        FeistelMulAddAnd, // dst = ((a*imm4 + imm3) + b) & arg32
        FeistelMulXorAnd, // dst = ((a*imm4 + imm3) ^ b) & arg32
        FeistelMulAddMod, // dst = ((a*imm4 + imm3) + b) % arg32 (imm2 = Barrett M)
        FeistelMulXorMod  // dst = ((a*imm4 + imm3) ^ b) % arg32 (imm2 = Barrett M)
    };
    struct U32Instr {
        U32Op op = U32Op::Mov;
        uint8_t pad = 0;
        uint16_t dst = 0;
        uint16_t a = 0;
        uint16_t b = 0;
        uint32_t arg32 = 0;
        uint32_t imm2 = 0; // magic multiplier for ModConst, or c for MulAddConst
        uint32_t imm3 = 0; // k for Feistel ops
        uint32_t imm4 = 0; // c for FeistelMul ops
    };
    struct U32Span {
        std::vector<uint16_t> in_regs;
        std::vector<uint16_t> out_regs;
        std::vector<U32Instr> code;
    };
    struct LoopMeta {
        uint8_t n_state = 0;
        uint8_t n_acc = 0;
        uint16_t state_regs[4]{};
        uint16_t acc_regs[2]{};
        double acc_step[2]{};
    };

    bool has_reg_ir = false;
    bool reg_has_branches = false;
    uint16_t reg_count = 0;
    std::vector<RegInstr> reg_code;
    std::vector<double> reg_consts;
    std::vector<double> reg_inv_consts;
    std::vector<PhiPair> reg_phis;
    std::vector<uint16_t> reg_outputs;
    std::vector<U32Span> u32_spans;
    std::vector<LoopMeta> loop_metas;

    // Evaluate single input vector -> output vector (f64 exact)
    void eval(const double* in, double* out) const noexcept;

    // Evaluate a batch of 2D inputs (x[i], y[i]) -> n outputs per pixel (columnar AVX2 fast path!)
    void eval_batch_2d(const double* xs, const double* ys, int count, double* out_interleaved) const;
};

// Parse & compile a PDF function object (dict or stream). Returns nullptr on invalid function.
std::shared_ptr<Function> parse_function(pdf::Document& doc, const pdf::PdfObj& fn_obj, int depth = 0);

} // namespace orwink::psfn
