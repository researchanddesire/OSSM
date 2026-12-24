#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// SHA-256 (FIPS 180-4) under the names of mbedTLS.
struct mbedtls_sha256_context {
    std::uint32_t state[8];
    std::uint64_t size;
    unsigned char block[64];
};

inline void mbedtls_sha256_init(mbedtls_sha256_context *) {}
inline void mbedtls_sha256_free(mbedtls_sha256_context *) {}

inline int mbedtls_sha256_starts_ret(mbedtls_sha256_context *sha, int) {
    constexpr std::uint32_t START[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372,
                                        0xa54ff53a, 0x510e527f, 0x9b05688c,
                                        0x1f83d9ab, 0x5be0cd19};
    memcpy(sha->state, START, sizeof(START));
    sha->size = 0;
    return 0;
}

inline void sha256Block(mbedtls_sha256_context *sha) {
    constexpr std::uint32_t K[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
        0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
        0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
        0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    const auto turn = [](std::uint32_t x, int by) {
        return x >> by | x << (32 - by);
    };
    std::uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
        const unsigned char *b = sha->block + 4 * i;
        w[i] = std::uint32_t(b[0]) << 24 | b[1] << 16 | b[2] << 8 | b[3];
    }
    for (int i = 16; i < 64; ++i) {
        const std::uint32_t x = w[i - 15], y = w[i - 2];
        w[i] = w[i - 16] + (turn(x, 7) ^ turn(x, 18) ^ x >> 3) + w[i - 7] +
               (turn(y, 17) ^ turn(y, 19) ^ y >> 10);
    }
    std::uint32_t s[8];
    memcpy(s, sha->state, sizeof(s));
    for (int i = 0; i < 64; ++i) {
        const std::uint32_t one =
            s[7] + (turn(s[4], 6) ^ turn(s[4], 11) ^ turn(s[4], 25)) +
            ((s[4] & s[5]) ^ (~s[4] & s[6])) + K[i] + w[i];
        const std::uint32_t two =
            (turn(s[0], 2) ^ turn(s[0], 13) ^ turn(s[0], 22)) +
            ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));
        memmove(s + 1, s, 7 * sizeof(s[0]));
        s[4] += one;
        s[0] = one + two;
    }
    for (int i = 0; i < 8; ++i) sha->state[i] += s[i];
}

inline int mbedtls_sha256_update_ret(mbedtls_sha256_context *sha,
                                     const unsigned char *bytes,
                                     std::size_t size) {
    for (std::size_t i = 0; i < size; ++i) {
        sha->block[sha->size++ % 64] = bytes[i];
        if (sha->size % 64 == 0) sha256Block(sha);
    }
    return 0;
}

inline int mbedtls_sha256_finish_ret(mbedtls_sha256_context *sha,
                                     unsigned char *digest) {
    const std::uint64_t bits = sha->size * 8;
    unsigned char next = 0x80;
    do {
        mbedtls_sha256_update_ret(sha, &next, 1);
        next = 0;
    } while (sha->size % 64 != 56);
    for (int i = 7; i >= 0; --i) {
        next = bits >> 8 * i;
        mbedtls_sha256_update_ret(sha, &next, 1);
    }
    for (int i = 0; i < 32; ++i)
        digest[i] = sha->state[i / 4] >> 8 * (3 - i % 4);
    return 0;
}
