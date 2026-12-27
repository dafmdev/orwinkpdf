#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace orwink::crypt {

enum class CryptMethod {
    None,
    RC4,
    AES128,
    AES256
};

struct SecurityHandler {
    bool encrypted = false;
    int V = 0;
    int R = 0;
    int key_len = 5; // bytes (5..32)
    int32_t P = 0;
    bool encrypt_metadata = true;
    CryptMethod stm_method = CryptMethod::None;
    CryptMethod str_method = CryptMethod::None;

    std::vector<uint8_t> O;
    std::vector<uint8_t> U;
    std::vector<uint8_t> OE;
    std::vector<uint8_t> UE;
    std::vector<uint8_t> file_id0;
    std::vector<uint8_t> file_key;

    // Authenticate with password (typically empty string "")
    bool authenticate(std::string_view password = "");

    // Decrypt string or stream for indirect object (obj_num, gen_num)
    std::vector<uint8_t> decrypt_bytes(std::span<const uint8_t> data,
                                       int obj_num, int gen_num,
                                       CryptMethod method) const;
};

// Low-level primitives
std::array<uint8_t, 16> md5(std::span<const uint8_t> data);
std::array<uint8_t, 32> sha256(std::span<const uint8_t> data);
std::array<uint8_t, 48> sha384(std::span<const uint8_t> data);
std::array<uint8_t, 64> sha512(std::span<const uint8_t> data);

void rc4_crypt(std::span<const uint8_t> key, std::span<const uint8_t> in, uint8_t* out);
bool aes_cbc_decrypt(std::span<const uint8_t> key, std::span<const uint8_t> iv,
                     std::span<const uint8_t> in, std::vector<uint8_t>& out, bool unpad = true);
void aes_cbc_encrypt_nopad(std::span<const uint8_t> key, std::span<const uint8_t> iv,
                           std::span<const uint8_t> in, uint8_t* out);

} // namespace orwink::crypt
