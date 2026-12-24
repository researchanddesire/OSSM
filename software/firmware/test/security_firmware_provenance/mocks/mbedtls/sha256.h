#pragma once
// mbedTLS SHA-256 over OpenSSL, with failures the fixture can switch on.
#include <openssl/evp.h>

#include <cstddef>

struct Sha256Failures {
    bool starts = false, update = false, finish = false;
};
inline Sha256Failures sha256Failures;

struct mbedtls_sha256_context {
    EVP_MD_CTX *context = nullptr;
};
inline void mbedtls_sha256_init(mbedtls_sha256_context *c) {
    c->context = EVP_MD_CTX_new();
}
inline void mbedtls_sha256_free(mbedtls_sha256_context *c) {
    EVP_MD_CTX_free(c->context);
    c->context = nullptr;
}
inline int mbedtls_sha256_starts_ret(mbedtls_sha256_context *c, int is224) {
    if (sha256Failures.starts || is224 || c->context == nullptr) return -1;
    return EVP_DigestInit_ex(c->context, EVP_sha256(), nullptr) == 1 ? 0 : -1;
}
inline int mbedtls_sha256_update_ret(mbedtls_sha256_context *c,
                                     const unsigned char *data, size_t size) {
    if (sha256Failures.update) return -1;
    return EVP_DigestUpdate(c->context, data, size) == 1 ? 0 : -1;
}
inline int mbedtls_sha256_finish_ret(mbedtls_sha256_context *c,
                                     unsigned char *digest) {
    if (sha256Failures.finish) return -1;
    return EVP_DigestFinal_ex(c->context, digest, nullptr) == 1 ? 0 : -1;
}
inline int mbedtls_sha256_ret(const unsigned char *data, size_t size,
                              unsigned char *digest, int is224) {
    if (is224) return -1;
    return EVP_Digest(data, size, digest, nullptr, EVP_sha256(), nullptr) == 1
               ? 0
               : -1;
}
