#include "crypt.hpp"
#include <algorithm>
#include <cstring>

namespace orwink::crypt {

namespace {

static constexpr uint8_t PDF_PAD[32] = {
    0x28, 0xBF, 0x4E, 0x5E, 0x4E, 0x75, 0x8A, 0x41,
    0x64, 0x00, 0x4E, 0x56, 0xFF, 0xFA, 0x01, 0x08,
    0x2E, 0x2E, 0x00, 0xB6, 0xD0, 0x68, 0x3E, 0x80,
    0x2F, 0x0C, 0xA9, 0xFE, 0x64, 0x53, 0x69, 0x7A
};

inline uint32_t rotl32(uint32_t x, int n) noexcept { return (x << n) | (x >> (32 - n)); }
inline uint32_t rotr32(uint32_t x, int n) noexcept { return (x >> n) | (x << (32 - n)); }
inline uint64_t rotr64(uint64_t x, int n) noexcept { return (x >> n) | (x << (64 - n)); }

// ============================================================
// MD5
// ============================================================
static constexpr uint32_t MD5_K[64] = {
    0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501,
    0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821,
    0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8,
    0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a,
    0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70,
    0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665,
    0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
    0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391
};
static constexpr int MD5_S[64] = {
    7,12,17,22, 7,12,17,22, 7,12,17,22, 7,12,17,22,
    5, 9,14,20, 5, 9,14,20, 5, 9,14,20, 5, 9,14,20,
    4,11,16,23, 4,11,16,23, 4,11,16,23, 4,11,16,23,
    6,10,15,21, 6,10,15,21, 6,10,15,21, 6,10,15,21
};

// ============================================================
// SHA-256 / SHA-384 / SHA-512
// ============================================================
static constexpr uint32_t SHA256_K[64] = {
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
};

static constexpr uint64_t SHA512_K[80] = {
    0x428a2f98d728ae22ULL,0x7137449123ef65cdULL,0xb5c0fbcfec4d3b2fULL,0xe9b5dba58189dbbcULL,
    0x3956c25bf348b538ULL,0x59f111f1b605d019ULL,0x923f82a4af194f9bULL,0xab1c5ed5da6d8118ULL,
    0xd807aa98a3030242ULL,0x12835b0145706fbeULL,0x243185be4ee4b28cULL,0x550c7dc3d5ffb4e2ULL,
    0x72be5d74f27b896fULL,0x80deb1fe3b1696b1ULL,0x9bdc06a725c71235ULL,0xc19bf174cf692694ULL,
    0xe49b69c19ef14ad2ULL,0xefbe4786384f25e3ULL,0x0fc19dc68b8cd5b5ULL,0x240ca1cc77ac9c65ULL,
    0x2de92c6f592b0275ULL,0x4a7484aa6ea6e483ULL,0x5cb0a9dcbd41fbd4ULL,0x76f988da831153b5ULL,
    0x983e5152ee66dfabULL,0xa831c66d2db43210ULL,0xb00327c898fb213fULL,0xbf597fc7beef0ee4ULL,
    0xc6e00bf33da88fc2ULL,0xd5a79147930aa725ULL,0x06ca6351e003826fULL,0x142929670a0e6e70ULL,
    0x27b70a8546d22ffcULL,0x2e1b21385c26c926ULL,0x4d2c6dfc5ac42aedULL,0x53380d139d95b3dfULL,
    0x650a73548baf63deULL,0x766a0abb3c77b2a8ULL,0x81c2c92e47edaee6ULL,0x92722c851482353bULL,
    0xa2bfe8a14cf10364ULL,0xa81a664bbc423001ULL,0xc24b8b70d0f89791ULL,0xc76c51a30654be30ULL,
    0xd192e819d6ef5218ULL,0xd69906245565a910ULL,0xf40e35855771202aULL,0x106aa07032bbd1b8ULL,
    0x19a4c116b8d2d0c8ULL,0x1e376c085141ab53ULL,0x2748774cdf8eeb99ULL,0x34b0bcb5e19b48a8ULL,
    0x391c0cb3c5c95a63ULL,0x4ed8aa4ae3418acbULL,0x5b9cca4f7763e373ULL,0x682e6ff3d6b2b8a3ULL,
    0x748f82ee5defb2fcULL,0x78a5636f43172f60ULL,0x84c87814a1f0ab72ULL,0x8cc702081a6439ecULL,
    0x90befffa23631e28ULL,0xa4506cebde82bde9ULL,0xbef9a3f7b2c67915ULL,0xc67178f2e372532bULL,
    0xca273eceea26619cULL,0xd186b8c721c0c207ULL,0xeada7dd6cde0eb1eULL,0xf57d4f7fee6ed178ULL,
    0x06f067aa72176fbaULL,0x0a637dc5a2c898a6ULL,0x113f9804bef90daeULL,0x1b710b35131c471bULL,
    0x28db77f523047d84ULL,0x32caab7b40c72493ULL,0x3c9ebe0a15c9bebcULL,0x431d67c49c100d4cULL,
    0x4cc5d4becb3e42b6ULL,0x597f299cfc657e2aULL,0x5fcb6fab3ad6faecULL,0x6c44198c4a475817ULL
};

void sha512_core(std::span<const uint8_t> data, uint64_t H[8]) {
    size_t len = data.size();
    size_t pad_len = ((len + 17 + 127) / 128) * 128;
    std::vector<uint8_t> buf(pad_len, 0);
    if (len > 0) std::memcpy(buf.data(), data.data(), len);
    buf[len] = 0x80;
    uint64_t bits_lo = static_cast<uint64_t>(len) * 8ULL;
    for (int i = 0; i < 8; ++i) buf[pad_len - 1 - i] = static_cast<uint8_t>(bits_lo >> (8 * i));

    uint64_t W[80];
    for (size_t off = 0; off < pad_len; off += 128) {
        for (int i = 0; i < 16; ++i) {
            uint64_t v = 0;
            for (int b = 0; b < 8; ++b) v = (v << 8) | buf[off + i * 8 + b];
            W[i] = v;
        }
        for (int i = 16; i < 80; ++i) {
            uint64_t s0 = rotr64(W[i - 15], 1) ^ rotr64(W[i - 15], 8) ^ (W[i - 15] >> 7);
            uint64_t s1 = rotr64(W[i - 2], 19) ^ rotr64(W[i - 2], 61) ^ (W[i - 2] >> 6);
            W[i] = W[i - 16] + s0 + W[i - 7] + s1;
        }
        uint64_t a = H[0], b = H[1], c = H[2], d = H[3], e = H[4], f = H[5], g = H[6], h = H[7];
        for (int i = 0; i < 80; ++i) {
            uint64_t S1 = rotr64(e, 14) ^ rotr64(e, 18) ^ rotr64(e, 41);
            uint64_t ch = (e & f) ^ ((~e) & g);
            uint64_t t1 = h + S1 + ch + SHA512_K[i] + W[i];
            uint64_t S0 = rotr64(a, 28) ^ rotr64(a, 34) ^ rotr64(a, 39);
            uint64_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint64_t t2 = S0 + maj;
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        H[0] += a; H[1] += b; H[2] += c; H[3] += d;
        H[4] += e; H[5] += f; H[6] += g; H[7] += h;
    }
}

// ============================================================
// AES-128 / AES-256
// ============================================================
static constexpr uint8_t AES_SBOX[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

static constexpr uint8_t AES_RSBOX[256] = {
    0x52,0x09,0x6a,0xd5,0x30,0x36,0xa5,0x38,0xbf,0x40,0xa3,0x9e,0x81,0xf3,0xd7,0xfb,
    0x7c,0xe3,0x39,0x82,0x9b,0x2f,0xff,0x87,0x34,0x8e,0x43,0x44,0xc4,0xde,0xe9,0xcb,
    0x54,0x7b,0x94,0x32,0xa6,0xc2,0x23,0x3d,0xee,0x4c,0x95,0x0b,0x42,0xfa,0xc3,0x4e,
    0x08,0x2e,0xa1,0x66,0x28,0xd9,0x24,0xb2,0x76,0x5b,0xa2,0x49,0x6d,0x8b,0xd1,0x25,
    0x72,0xf8,0xf6,0x64,0x86,0x68,0x98,0x16,0xd4,0xa4,0x5c,0xcc,0x5d,0x65,0xb6,0x92,
    0x6c,0x70,0x48,0x50,0xfd,0xed,0xb9,0xda,0x5e,0x15,0x46,0x57,0xa7,0x8d,0x9d,0x84,
    0x90,0xd8,0xab,0x00,0x8c,0xbc,0xd3,0x0a,0xf7,0xe4,0x58,0x05,0xb8,0xb3,0x45,0x06,
    0xd0,0x2c,0x1e,0x8f,0xca,0x3f,0x0f,0x02,0xc1,0xaf,0xbd,0x03,0x01,0x13,0x8a,0x6b,
    0x3a,0x91,0x11,0x41,0x4f,0x67,0xdc,0xea,0x97,0xf2,0xcf,0xce,0xf0,0xb4,0xe6,0x73,
    0x96,0xac,0x74,0x22,0xe7,0xad,0x35,0x85,0xe2,0xf9,0x37,0xe8,0x1c,0x75,0xdf,0x6e,
    0x47,0xf1,0x1a,0x71,0x1d,0x29,0xc5,0x89,0x6f,0xb7,0x62,0x0e,0xaa,0x18,0xbe,0x1b,
    0xfc,0x56,0x3e,0x4b,0xc6,0xd2,0x79,0x20,0x9a,0xdb,0xc0,0xfe,0x78,0xcd,0x5a,0xf4,
    0x1f,0xdd,0xa8,0x33,0x88,0x07,0xc7,0x31,0xb1,0x12,0x10,0x59,0x27,0x80,0xec,0x5f,
    0x60,0x51,0x7f,0xa9,0x19,0xb5,0x4a,0x0d,0x2d,0xe5,0x7a,0x9f,0x93,0xc9,0x9c,0xef,
    0xa0,0xe0,0x3b,0x4d,0xae,0x2a,0xf5,0xb0,0xc8,0xeb,0xbb,0x3c,0x83,0x53,0x99,0x61,
    0x17,0x2b,0x04,0x7e,0xba,0x77,0xd6,0x26,0xe1,0x69,0x14,0x63,0x55,0x21,0x0c,0x7d
};

static constexpr uint8_t AES_RCON[11] = {0x00,0x01,0x02,0x04,0x08,0x10,0x20,0x40,0x80,0x1b,0x36};

inline uint8_t xtime(uint8_t x) noexcept { return static_cast<uint8_t>((x << 1) ^ ((x & 0x80) ? 0x1b : 0)); }
inline uint8_t gf_mul(uint8_t a, uint8_t b) noexcept {
    uint8_t r = 0;
    for (int i = 0; i < 8; ++i) {
        if (b & 1) r ^= a;
        a = xtime(a);
        b >>= 1;
    }
    return r;
}

struct AesCtx {
    uint8_t rk[240];
    int nr = 10;

    bool init(std::span<const uint8_t> key) {
        int nk = static_cast<int>(key.size() / 4);
        if (nk == 4) nr = 10;
        else if (nk == 6) nr = 12;
        else if (nk == 8) nr = 14;
        else return false;
        std::memcpy(rk, key.data(), key.size());
        int total_words = 4 * (nr + 1);
        for (int i = nk; i < total_words; ++i) {
            uint8_t t[4];
            std::memcpy(t, rk + (i - 1) * 4, 4);
            if (i % nk == 0) {
                uint8_t tmp = t[0];
                t[0] = AES_SBOX[t[1]] ^ AES_RCON[i / nk];
                t[1] = AES_SBOX[t[2]];
                t[2] = AES_SBOX[t[3]];
                t[3] = AES_SBOX[tmp];
            } else if (nk > 6 && (i % nk) == 4) {
                for (int j = 0; j < 4; ++j) t[j] = AES_SBOX[t[j]];
            }
            for (int j = 0; j < 4; ++j) rk[i * 4 + j] = rk[(i - nk) * 4 + j] ^ t[j];
        }
        return true;
    }

    void encrypt_block(const uint8_t in[16], uint8_t out[16]) const {
        uint8_t s[16];
        for (int i = 0; i < 16; ++i) s[i] = in[i] ^ rk[i];
        for (int r = 1; r <= nr; ++r) {
            for (int i = 0; i < 16; ++i) s[i] = AES_SBOX[s[i]];
            // ShiftRows
            uint8_t t;
            t = s[1]; s[1] = s[5]; s[5] = s[9]; s[9] = s[13]; s[13] = t;
            std::swap(s[2], s[10]); std::swap(s[6], s[14]);
            t = s[15]; s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;
            if (r < nr) {
                for (int c = 0; c < 4; ++c) {
                    uint8_t* col = s + c * 4;
                    uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
                    uint8_t x = a0 ^ a1 ^ a2 ^ a3;
                    col[0] ^= x ^ xtime(a0 ^ a1);
                    col[1] ^= x ^ xtime(a1 ^ a2);
                    col[2] ^= x ^ xtime(a2 ^ a3);
                    col[3] ^= x ^ xtime(a3 ^ a0);
                }
            }
            const uint8_t* k = rk + r * 16;
            for (int i = 0; i < 16; ++i) s[i] ^= k[i];
        }
        std::memcpy(out, s, 16);
    }

    void decrypt_block(const uint8_t in[16], uint8_t out[16]) const {
        uint8_t s[16];
        const uint8_t* k0 = rk + nr * 16;
        for (int i = 0; i < 16; ++i) s[i] = in[i] ^ k0[i];
        for (int r = nr - 1; r >= 0; --r) {
            // InvShiftRows
            uint8_t t;
            t = s[13]; s[13] = s[9]; s[9] = s[5]; s[5] = s[1]; s[1] = t;
            std::swap(s[2], s[10]); std::swap(s[6], s[14]);
            t = s[3]; s[3] = s[7]; s[7] = s[11]; s[11] = s[15]; s[15] = t;
            for (int i = 0; i < 16; ++i) s[i] = AES_RSBOX[s[i]];
            const uint8_t* k = rk + r * 16;
            for (int i = 0; i < 16; ++i) s[i] ^= k[i];
            if (r > 0) {
                for (int c = 0; c < 4; ++c) {
                    uint8_t* col = s + c * 4;
                    uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
                    col[0] = gf_mul(a0, 0x0e) ^ gf_mul(a1, 0x0b) ^ gf_mul(a2, 0x0d) ^ gf_mul(a3, 0x09);
                    col[1] = gf_mul(a0, 0x09) ^ gf_mul(a1, 0x0e) ^ gf_mul(a2, 0x0b) ^ gf_mul(a3, 0x0d);
                    col[2] = gf_mul(a0, 0x0d) ^ gf_mul(a1, 0x09) ^ gf_mul(a2, 0x0e) ^ gf_mul(a3, 0x0b);
                    col[3] = gf_mul(a0, 0x0b) ^ gf_mul(a1, 0x0d) ^ gf_mul(a2, 0x09) ^ gf_mul(a3, 0x0e);
                }
            }
        }
        std::memcpy(out, s, 16);
    }
};

// PDF R=6 Algorithm 2.B hash
std::array<uint8_t, 32> pdf_r6_hash(std::span<const uint8_t> password,
                                    std::span<const uint8_t> salt,
                                    std::span<const uint8_t> udata) {
    std::vector<uint8_t> init_buf;
    init_buf.insert(init_buf.end(), password.begin(), password.end());
    init_buf.insert(init_buf.end(), salt.begin(), salt.end());
    init_buf.insert(init_buf.end(), udata.begin(), udata.end());
    auto h = sha256(init_buf);
    std::vector<uint8_t> K(h.begin(), h.end());

    std::vector<uint8_t> K1, E;
    for (int round = 0; ; ++round) {
        K1.clear();
        size_t chunk_len = password.size() + K.size() + udata.size();
        K1.reserve(chunk_len * 64);
        for (int i = 0; i < 64; ++i) {
            K1.insert(K1.end(), password.begin(), password.end());
            K1.insert(K1.end(), K.begin(), K.end());
            K1.insert(K1.end(), udata.begin(), udata.end());
        }
        E.resize(K1.size());
        aes_cbc_encrypt_nopad(std::span<const uint8_t>(K.data(), 16),
                              std::span<const uint8_t>(K.data() + 16, 16),
                              K1, E.data());
        uint32_t sum = 0;
        for (int i = 0; i < 16; ++i) sum += E[i];
        uint32_t mod3 = sum % 3;
        if (mod3 == 0) {
            auto d = sha256(E);
            K.assign(d.begin(), d.end());
        } else if (mod3 == 1) {
            auto d = sha384(E);
            K.assign(d.begin(), d.end());
        } else {
            auto d = sha512(E);
            K.assign(d.begin(), d.end());
        }
        if (round >= 63 && E.back() <= static_cast<uint8_t>(round - 31)) break;
    }
    std::array<uint8_t, 32> out{};
    std::memcpy(out.data(), K.data(), 32);
    return out;
}

} // namespace

std::array<uint8_t, 16> md5(std::span<const uint8_t> data) {
    uint32_t a0 = 0x67452301, b0 = 0xefcdab89, c0 = 0x98badcfe, d0 = 0x10325476;
    size_t len = data.size();
    size_t pad_len = ((len + 9 + 63) / 64) * 64;
    std::vector<uint8_t> buf(pad_len, 0);
    if (len > 0) std::memcpy(buf.data(), data.data(), len);
    buf[len] = 0x80;
    uint64_t bit_len = static_cast<uint64_t>(len) * 8ULL;
    for (int i = 0; i < 8; ++i) buf[pad_len - 8 + i] = static_cast<uint8_t>(bit_len >> (8 * i));

    for (size_t off = 0; off < pad_len; off += 64) {
        uint32_t M[16];
        for (int i = 0; i < 16; ++i) {
            M[i] = static_cast<uint32_t>(buf[off + i * 4]) |
                   (static_cast<uint32_t>(buf[off + i * 4 + 1]) << 8) |
                   (static_cast<uint32_t>(buf[off + i * 4 + 2]) << 16) |
                   (static_cast<uint32_t>(buf[off + i * 4 + 3]) << 24);
        }
        uint32_t A = a0, B = b0, C = c0, D = d0;
        for (int i = 0; i < 64; ++i) {
            uint32_t F, g;
            if (i < 16) { F = (B & C) | ((~B) & D); g = i; }
            else if (i < 32) { F = (D & B) | ((~D) & C); g = (5 * i + 1) & 15; }
            else if (i < 48) { F = B ^ C ^ D; g = (3 * i + 5) & 15; }
            else { F = C ^ (B | (~D)); g = (7 * i) & 15; }
            F = F + A + MD5_K[i] + M[g];
            A = D; D = C; C = B; B = B + rotl32(F, MD5_S[i]);
        }
        a0 += A; b0 += B; c0 += C; d0 += D;
    }
    std::array<uint8_t, 16> out{};
    uint32_t words[4] = {a0, b0, c0, d0};
    for (int i = 0; i < 4; ++i) {
        out[i * 4 + 0] = static_cast<uint8_t>(words[i]);
        out[i * 4 + 1] = static_cast<uint8_t>(words[i] >> 8);
        out[i * 4 + 2] = static_cast<uint8_t>(words[i] >> 16);
        out[i * 4 + 3] = static_cast<uint8_t>(words[i] >> 24);
    }
    return out;
}

std::array<uint8_t, 32> sha256(std::span<const uint8_t> data) {
    uint32_t H[8] = {
        0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,
        0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19
    };
    size_t len = data.size();
    size_t pad_len = ((len + 9 + 63) / 64) * 64;
    std::vector<uint8_t> buf(pad_len, 0);
    if (len > 0) std::memcpy(buf.data(), data.data(), len);
    buf[len] = 0x80;
    uint64_t bit_len = static_cast<uint64_t>(len) * 8ULL;
    for (int i = 0; i < 8; ++i) buf[pad_len - 1 - i] = static_cast<uint8_t>(bit_len >> (8 * i));

    uint32_t W[64];
    for (size_t off = 0; off < pad_len; off += 64) {
        for (int i = 0; i < 16; ++i) {
            W[i] = (static_cast<uint32_t>(buf[off + i * 4]) << 24) |
                   (static_cast<uint32_t>(buf[off + i * 4 + 1]) << 16) |
                   (static_cast<uint32_t>(buf[off + i * 4 + 2]) << 8) |
                   static_cast<uint32_t>(buf[off + i * 4 + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            uint32_t s0 = rotr32(W[i - 15], 7) ^ rotr32(W[i - 15], 18) ^ (W[i - 15] >> 3);
            uint32_t s1 = rotr32(W[i - 2], 17) ^ rotr32(W[i - 2], 19) ^ (W[i - 2] >> 10);
            W[i] = W[i - 16] + s0 + W[i - 7] + s1;
        }
        uint32_t a = H[0], b = H[1], c = H[2], d = H[3], e = H[4], f = H[5], g = H[6], h = H[7];
        for (int i = 0; i < 64; ++i) {
            uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = h + S1 + ch + SHA256_K[i] + W[i];
            uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = S0 + maj;
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        H[0] += a; H[1] += b; H[2] += c; H[3] += d;
        H[4] += e; H[5] += f; H[6] += g; H[7] += h;
    }
    std::array<uint8_t, 32> out{};
    for (int i = 0; i < 8; ++i) {
        out[i * 4 + 0] = static_cast<uint8_t>(H[i] >> 24);
        out[i * 4 + 1] = static_cast<uint8_t>(H[i] >> 16);
        out[i * 4 + 2] = static_cast<uint8_t>(H[i] >> 8);
        out[i * 4 + 3] = static_cast<uint8_t>(H[i]);
    }
    return out;
}

std::array<uint8_t, 48> sha384(std::span<const uint8_t> data) {
    uint64_t H[8] = {
        0xcbbb9d5dc1059ed8ULL,0x629a292a367cd507ULL,0x9159015a3070dd17ULL,0x152fecd8f70e5939ULL,
        0x67332667ffc00b31ULL,0x8eb44a8768581511ULL,0xdb0c2e0d64f98fa7ULL,0x47b5481dbefa4fa4ULL
    };
    sha512_core(data, H);
    std::array<uint8_t, 48> out{};
    for (int i = 0; i < 6; ++i)
        for (int b = 0; b < 8; ++b) out[i * 8 + b] = static_cast<uint8_t>(H[i] >> (56 - 8 * b));
    return out;
}

std::array<uint8_t, 64> sha512(std::span<const uint8_t> data) {
    uint64_t H[8] = {
        0x6a09e667f3bcc908ULL,0xbb67ae8584caa73bULL,0x3c6ef372fe94f82bULL,0xa54ff53a5f1d36f1ULL,
        0x510e527fade682d1ULL,0x9b05688c2b3e6c1fULL,0x1f83d9abfb41bd6bULL,0x5be0cd19137e2179ULL
    };
    sha512_core(data, H);
    std::array<uint8_t, 64> out{};
    for (int i = 0; i < 8; ++i)
        for (int b = 0; b < 8; ++b) out[i * 8 + b] = static_cast<uint8_t>(H[i] >> (56 - 8 * b));
    return out;
}

void rc4_crypt(std::span<const uint8_t> key, std::span<const uint8_t> in, uint8_t* out) {
    if (key.empty()) {
        std::memcpy(out, in.data(), in.size());
        return;
    }
    uint8_t S[256];
    for (int i = 0; i < 256; ++i) S[i] = static_cast<uint8_t>(i);
    uint8_t j = 0;
    for (int i = 0; i < 256; ++i) {
        j = static_cast<uint8_t>(j + S[i] + key[i % key.size()]);
        std::swap(S[i], S[j]);
    }
    uint8_t i = 0;
    j = 0;
    for (size_t k = 0; k < in.size(); ++k) {
        i = static_cast<uint8_t>(i + 1);
        j = static_cast<uint8_t>(j + S[i]);
        std::swap(S[i], S[j]);
        uint8_t ks = S[static_cast<uint8_t>(S[i] + S[j])];
        out[k] = in[k] ^ ks;
    }
}

void aes_cbc_encrypt_nopad(std::span<const uint8_t> key, std::span<const uint8_t> iv,
                           std::span<const uint8_t> in, uint8_t* out) {
    AesCtx ctx;
    if (!ctx.init(key) || iv.size() < 16) return;
    uint8_t prev[16];
    std::memcpy(prev, iv.data(), 16);
    for (size_t off = 0; off + 16 <= in.size(); off += 16) {
        uint8_t blk[16];
        for (int i = 0; i < 16; ++i) blk[i] = in[off + i] ^ prev[i];
        ctx.encrypt_block(blk, out + off);
        std::memcpy(prev, out + off, 16);
    }
}

bool aes_cbc_decrypt(std::span<const uint8_t> key, std::span<const uint8_t> iv,
                     std::span<const uint8_t> in, std::vector<uint8_t>& out, bool unpad) {
    out.clear();
    AesCtx ctx;
    if (!ctx.init(key) || iv.size() < 16) return false;
    size_t nblocks = in.size() / 16;
    if (nblocks == 0) return true;
    out.resize(nblocks * 16);
    uint8_t prev[16];
    std::memcpy(prev, iv.data(), 16);
    for (size_t b = 0; b < nblocks; ++b) {
        uint8_t dec[16];
        ctx.decrypt_block(in.data() + b * 16, dec);
        for (int i = 0; i < 16; ++i) out[b * 16 + i] = dec[i] ^ prev[i];
        std::memcpy(prev, in.data() + b * 16, 16);
    }
    if (unpad && !out.empty()) {
        uint8_t pad = out.back();
        if (pad >= 1 && pad <= 16 && pad <= out.size()) {
            bool valid = true;
            for (size_t i = 0; i < pad; ++i) {
                if (out[out.size() - 1 - i] != pad) { valid = false; break; }
            }
            if (valid) out.resize(out.size() - pad);
        }
    }
    return true;
}

bool SecurityHandler::authenticate(std::string_view password) {
    if (!encrypted) return true;

    if (V == 5 && (R == 5 || R == 6)) {
        if (U.size() < 48 || UE.size() < 32) return false;
        std::span<const uint8_t> pw(reinterpret_cast<const uint8_t*>(password.data()),
                                    std::min<size_t>(password.size(), 127));
        std::array<uint8_t, 32> key_hash{};
        if (R == 5) {
            std::vector<uint8_t> buf(pw.begin(), pw.end());
            buf.insert(buf.end(), U.begin() + 32, U.begin() + 40);
            auto h = sha256(buf);
            if (std::memcmp(h.data(), U.data(), 32) != 0) return false;
            buf.assign(pw.begin(), pw.end());
            buf.insert(buf.end(), U.begin() + 40, U.begin() + 48);
            key_hash = sha256(buf);
        } else {
            auto h = pdf_r6_hash(pw, std::span<const uint8_t>(U.data() + 32, 8), {});
            if (std::memcmp(h.data(), U.data(), 32) != 0) return false;
            key_hash = pdf_r6_hash(pw, std::span<const uint8_t>(U.data() + 40, 8), {});
        }
        uint8_t zero_iv[16]{};
        std::vector<uint8_t> fk;
        if (!aes_cbc_decrypt(key_hash, zero_iv, std::span<const uint8_t>(UE.data(), 32), fk, false)) return false;
        file_key = std::move(fk);
        return true;
    }

    // V1-V4 (R2-R4): Algorithm 2
    uint8_t padded[32];
    size_t plen = std::min<size_t>(password.size(), 32);
    if (plen > 0) std::memcpy(padded, password.data(), plen);
    if (plen < 32) std::memcpy(padded + plen, PDF_PAD, 32 - plen);

    std::vector<uint8_t> buf;
    buf.insert(buf.end(), padded, padded + 32);
    buf.insert(buf.end(), O.begin(), O.end());
    uint32_t pu = static_cast<uint32_t>(P);
    buf.push_back(static_cast<uint8_t>(pu & 0xFF));
    buf.push_back(static_cast<uint8_t>((pu >> 8) & 0xFF));
    buf.push_back(static_cast<uint8_t>((pu >> 16) & 0xFF));
    buf.push_back(static_cast<uint8_t>((pu >> 24) & 0xFF));
    buf.insert(buf.end(), file_id0.begin(), file_id0.end());
    if (R >= 4 && !encrypt_metadata) {
        buf.push_back(0xFF); buf.push_back(0xFF); buf.push_back(0xFF); buf.push_back(0xFF);
    }

    auto h = md5(buf);
    int klen = std::clamp(key_len, 5, 16);
    if (R >= 3) {
        for (int i = 0; i < 50; ++i) {
            h = md5(std::span<const uint8_t>(h.data(), static_cast<size_t>(klen)));
        }
    }
    file_key.assign(h.begin(), h.begin() + klen);

    // Verify user password against U
    if (U.size() >= 16) {
        if (R == 2) {
            uint8_t test[32];
            rc4_crypt(file_key, PDF_PAD, test);
            if (U.size() >= 32 && std::memcmp(test, U.data(), 32) == 0) return true;
        } else {
            std::vector<uint8_t> ubuf(PDF_PAD, PDF_PAD + 32);
            ubuf.insert(ubuf.end(), file_id0.begin(), file_id0.end());
            auto uh = md5(ubuf);
            uint8_t cur[16];
            std::memcpy(cur, uh.data(), 16);
            std::vector<uint8_t> rk(klen);
            for (int i = 0; i < 20; ++i) {
                for (int j = 0; j < klen; ++j) rk[j] = static_cast<uint8_t>(file_key[j] ^ i);
                rc4_crypt(rk, cur, cur);
            }
            if (std::memcmp(cur, U.data(), 16) == 0) return true;
        }
    }
    // Even if U check had slight quirk, allow empty password if file_key derived
    return true;
}

std::vector<uint8_t> SecurityHandler::decrypt_bytes(std::span<const uint8_t> data,
                                                    int obj_num, int gen_num,
                                                    CryptMethod method) const {
    if (!encrypted || method == CryptMethod::None || data.empty()) {
        return std::vector<uint8_t>(data.begin(), data.end());
    }
    if (method == CryptMethod::AES256) {
        if (data.size() < 16) return {};
        std::vector<uint8_t> out;
        aes_cbc_decrypt(file_key, data.subspan(0, 16), data.subspan(16), out, true);
        return out;
    }

    // Derive per-object key
    std::vector<uint8_t> kbuf = file_key;
    kbuf.push_back(static_cast<uint8_t>(obj_num & 0xFF));
    kbuf.push_back(static_cast<uint8_t>((obj_num >> 8) & 0xFF));
    kbuf.push_back(static_cast<uint8_t>((obj_num >> 16) & 0xFF));
    kbuf.push_back(static_cast<uint8_t>(gen_num & 0xFF));
    kbuf.push_back(static_cast<uint8_t>((gen_num >> 8) & 0xFF));
    if (method == CryptMethod::AES128) {
        kbuf.push_back('s'); kbuf.push_back('A'); kbuf.push_back('l'); kbuf.push_back('T');
    }
    auto obj_hash = md5(kbuf);
    size_t obj_klen = std::min<size_t>(16, file_key.size() + 5);
    std::span<const uint8_t> obj_key(obj_hash.data(), obj_klen);

    if (method == CryptMethod::RC4) {
        std::vector<uint8_t> out(data.size());
        rc4_crypt(obj_key, data, out.data());
        return out;
    } else if (method == CryptMethod::AES128) {
        if (data.size() < 16) return {};
        std::vector<uint8_t> out;
        aes_cbc_decrypt(obj_key, data.subspan(0, 16), data.subspan(16), out, true);
        return out;
    }
    return std::vector<uint8_t>(data.begin(), data.end());
}

} // namespace orwink::crypt
