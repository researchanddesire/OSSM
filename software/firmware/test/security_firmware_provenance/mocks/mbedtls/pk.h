#pragma once
// mbedTLS public-key verification over OpenSSL: a real ES256 check of the
// DER signature against the SHA-256 digest the verifier computed.
#include <openssl/bio.h>
#include <openssl/evp.h>
#include <openssl/pem.h>

#include <cstddef>

constexpr int MBEDTLS_MD_SHA256 = 6;
struct mbedtls_pk_context {
    EVP_PKEY *key = nullptr;
};
inline void mbedtls_pk_init(mbedtls_pk_context *context) { context->key = nullptr; }
inline void mbedtls_pk_free(mbedtls_pk_context *context) {
    EVP_PKEY_free(context->key);
    context->key = nullptr;
}
inline int mbedtls_pk_parse_public_key(mbedtls_pk_context *context,
                                       const unsigned char *pem, size_t size) {
    // mbedTLS counts the terminating NUL of a PEM key; OpenSSL does not.
    if (size > 0 && pem[size - 1] == '\0') --size;
    BIO *bio = BIO_new_mem_buf(pem, static_cast<int>(size));
    if (bio == nullptr) return -1;
    context->key = PEM_read_bio_PUBKEY(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    return context->key == nullptr ? -1 : 0;
}
inline int mbedtls_pk_verify(mbedtls_pk_context *context, int algorithm,
                             const unsigned char *digest, size_t digestSize,
                             const unsigned char *signature,
                             size_t signatureSize) {
    if (algorithm != MBEDTLS_MD_SHA256 || digestSize != 32 ||
        context->key == nullptr) {
        return -1;
    }
    EVP_PKEY_CTX *verify = EVP_PKEY_CTX_new(context->key, nullptr);
    int result = -1;
    if (verify != nullptr && EVP_PKEY_verify_init(verify) == 1 &&
        EVP_PKEY_CTX_set_signature_md(verify, EVP_sha256()) == 1 &&
        EVP_PKEY_verify(verify, signature, signatureSize, digest, digestSize) == 1) {
        result = 0;
    }
    EVP_PKEY_CTX_free(verify);
    return result;
}
