/**
 * @file miot_port_esp32.c
 * @brief ESP32 (PSA Crypto / ESP-IDF v6.0+) 加密后端实现
 */
#include "miot_ble/miot_crypto.h"
#include "psa/crypto.h"
#include <string.h>

typedef struct {
    uint8_t priv[32];
    int ready;
} ecdh_ctx_t;

static ecdh_ctx_t s_ecdh;
static int s_psa_inited;

static int ensure_psa(void)
{
    if (!s_psa_inited) {
        if (psa_crypto_init() != PSA_SUCCESS) return -1;
        s_psa_inited = 1;
    }
    return 0;
}

static int esp_hmac_sha256(void *ctx, const uint8_t *key, size_t klen,
                           const uint8_t *data, size_t dlen, uint8_t out[32])
{
    (void)ctx;
    if (ensure_psa() != 0) return -1;
    static const uint8_t zero = 0;
    if (!key || klen == 0) { key = &zero; klen = 1; }
    if (!data) data = &zero;

    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_HMAC);
    psa_set_key_bits(&attr, klen * 8);
    psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attr, PSA_ALG_HMAC(PSA_ALG_SHA_256));

    mbedtls_svc_key_id_t kid = MBEDTLS_SVC_KEY_ID_INIT;
    if (psa_import_key(&attr, key, klen, &kid) != PSA_SUCCESS) {
        psa_reset_key_attributes(&attr);
        return -1;
    }
    psa_reset_key_attributes(&attr);

    size_t out_len = 0;
    psa_status_t st = psa_mac_compute(kid, PSA_ALG_HMAC(PSA_ALG_SHA_256),
                                      data, dlen, out, 32, &out_len);
    psa_destroy_key(kid);
    return (st == PSA_SUCCESS && out_len == 32) ? 0 : -1;
}

static int esp_aes_ccm(void *ctx, int enc, const uint8_t key[16], const uint8_t nonce[12],
                       const uint8_t *aad, size_t aad_len,
                       const uint8_t *in, size_t len, uint8_t *out, uint8_t tag[4])
{
    (void)ctx;
    if (ensure_psa() != 0 || len > 544) return -1;
    static const uint8_t zero = 0;
    const psa_algorithm_t alg = PSA_ALG_AEAD_WITH_SHORTENED_TAG(PSA_ALG_CCM, 4);

    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attr, 128);
    psa_set_key_usage_flags(&attr, enc ? PSA_KEY_USAGE_ENCRYPT : PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attr, alg);

    mbedtls_svc_key_id_t kid = MBEDTLS_SVC_KEY_ID_INIT;
    if (psa_import_key(&attr, key, 16, &kid) != PSA_SUCCESS) {
        psa_reset_key_attributes(&attr);
        return -1;
    }
    psa_reset_key_attributes(&attr);

    uint8_t tmp[544 + 4];
    uint8_t dummy = 0;
    size_t olen = 0;
    psa_status_t st;
    if (enc) {
        st = psa_aead_encrypt(kid, alg, nonce, 12,
                              aad ? aad : &zero, aad_len,
                              in ? in : &zero, len,
                              tmp, len + 4, &olen);
        if (st == PSA_SUCCESS && olen == len + 4) {
            if (len > 0) memcpy(out, tmp, len);
            memcpy(tag, tmp + len, 4);
        }
    } else {
        if (len > 0) memcpy(tmp, in, len);
        memcpy(tmp + len, tag, 4);
        st = psa_aead_decrypt(kid, alg, nonce, 12,
                              aad ? aad : &zero, aad_len,
                              tmp, len + 4,
                              out ? out : &dummy, len, &olen);
    }
    psa_destroy_key(kid);
    return (st == PSA_SUCCESS && olen == len) ? 0 : -1;
}

static int import_p256_priv(const uint8_t priv[32], psa_key_usage_t usage,
                            psa_algorithm_t alg, mbedtls_svc_key_id_t *kid)
{
    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
    psa_set_key_bits(&attr, 256);
    psa_set_key_usage_flags(&attr, usage);
    psa_set_key_algorithm(&attr, alg);
    psa_status_t st = psa_import_key(&attr, priv, 32, kid);
    psa_reset_key_attributes(&attr);
    return st == PSA_SUCCESS ? 0 : -1;
}

static int esp_ecdh_keygen(void *ctx, uint8_t pubkey64[64])
{
    ecdh_ctx_t *e = (ecdh_ctx_t *)ctx;
    if (ensure_psa() != 0) return -1;

    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
    psa_set_key_bits(&attr, 256);
    psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_DERIVE | PSA_KEY_USAGE_EXPORT | PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attr, PSA_ALG_ECDH);

    mbedtls_svc_key_id_t kid = MBEDTLS_SVC_KEY_ID_INIT;
    if (psa_generate_key(&attr, &kid) != PSA_SUCCESS) {
        psa_reset_key_attributes(&attr);
        return -1;
    }
    psa_reset_key_attributes(&attr);

    uint8_t pub65[65];
    size_t priv_len = 0, pub_len = 0;
    psa_status_t s1 = psa_export_key(kid, e->priv, sizeof(e->priv), &priv_len);
    psa_status_t s2 = psa_export_public_key(kid, pub65, sizeof(pub65), &pub_len);
    psa_destroy_key(kid);
    if (s1 != PSA_SUCCESS || s2 != PSA_SUCCESS || priv_len != 32 || pub_len != 65 || pub65[0] != 0x04) {
        return -1;
    }
    memcpy(pubkey64, pub65 + 1, 64);
    e->ready = 1;
    return 0;
}

static int esp_ecdh_shared(void *ctx, const uint8_t app_pubkey64[64], uint8_t secret[32])
{
    ecdh_ctx_t *e = (ecdh_ctx_t *)ctx;
    if (!e->ready || ensure_psa() != 0) return -1;

    mbedtls_svc_key_id_t kid = MBEDTLS_SVC_KEY_ID_INIT;
    if (import_p256_priv(e->priv, PSA_KEY_USAGE_DERIVE, PSA_ALG_ECDH, &kid) != 0) return -1;

    uint8_t pt65[65];
    pt65[0] = 0x04;
    memcpy(pt65 + 1, app_pubkey64, 64);
    size_t olen = 0;
    psa_status_t st = psa_raw_key_agreement(PSA_ALG_ECDH, kid, pt65, sizeof(pt65),
                                            secret, 32, &olen);
    psa_destroy_key(kid);
    return (st == PSA_SUCCESS && olen == 32) ? 0 : -1;
}

static int esp_ecdsa_sign(void *ctx, const uint8_t *msg, size_t len, uint8_t sig64[64])
{
    ecdh_ctx_t *e = (ecdh_ctx_t *)ctx;
    if (!e->ready || ensure_psa() != 0) return -1;
    static const uint8_t zero = 0;

    mbedtls_svc_key_id_t kid = MBEDTLS_SVC_KEY_ID_INIT;
    const psa_algorithm_t alg = PSA_ALG_ECDSA(PSA_ALG_SHA_256);
    if (import_p256_priv(e->priv, PSA_KEY_USAGE_SIGN_MESSAGE, alg, &kid) != 0) return -1;

    size_t olen = 0;
    psa_status_t st = psa_sign_message(kid, alg, msg ? msg : &zero, len,
                                       sig64, 64, &olen);
    psa_destroy_key(kid);
    return (st == PSA_SUCCESS && olen == 64) ? 0 : -1;
}

static const miot_crypto_ops_t s_esp_crypto = {
    .ctx          = &s_ecdh,
    .hmac_sha256  = esp_hmac_sha256,
    .aes_ccm      = esp_aes_ccm,
    .ecdh_keygen  = esp_ecdh_keygen,
    .ecdh_shared  = esp_ecdh_shared,
    .ecdsa_sign   = esp_ecdsa_sign,
};

void miot_port_esp32_crypto_init(void)
{
    ensure_psa();
    miot_crypto_set_ops(&s_esp_crypto);
}
