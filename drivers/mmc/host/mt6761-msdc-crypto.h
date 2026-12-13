/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2026 alltechdev
 * Native GP1 inline AES path derived from the committed MediaTek GPL register
 * ABI in ComboA/sw-cqhci-crypto.{c,h} (Copyright (C) 2019 MediaTek Inc.).
 * This is not CQHCI crypto. Keys are programmed for each serialized request;
 * no host software keyslot cache or wrapped-key support is claimed.
 */
#ifndef F21_MT6761_MSDC_CRYPTO_H
#define F21_MT6761_MSDC_CRYPTO_H

#include <linux/blk-crypto-profile.h>
#include <linux/blk-crypto.h>
#include <linux/overflow.h>
#include <linux/unaligned.h>

#define F21_AES_SWST 0x670
#define F21_AES_CONFIG 0x674
#define F21_AES_IV 0x680
#define F21_AES_COUNTER 0x690
#define F21_AES_KEY 0x6a0
#define F21_AES_TWEAK_KEY 0x6c0
#define F21_AES_START_ENCRYPT BIT(0)
#define F21_AES_START_DECRYPT BIT(1)
#define F21_AES_BYPASS BIT(2)
#define F21_AES_MODE_XTS 4U
#define F21_AES_KEY_SIZE_256 2U
#define F21_AES_TIMEOUT_US 3000000U

/* Call only after this request's DMA has stopped, before HSQ starts the next.
 */
static void f21_msdc_crypto_finish(struct msdc_host *host) {
  unsigned int i;

  if (!host->f21_crypto)
    return;
  writel(readl(host->base + F21_AES_SWST) | F21_AES_BYPASS,
         host->base + F21_AES_SWST);
  if (!host->f21_crypto_active)
    return;
  writel(0, host->base + F21_AES_CONFIG);
  for (i = 0; i < 8; i++) {
    writel(0, host->base + F21_AES_KEY + i * 4);
    writel(0, host->base + F21_AES_TWEAK_KEY + i * 4);
  }
  for (i = 0; i < 4; i++) {
    writel(0, host->base + F21_AES_IV + i * 4);
    writel(0, host->base + F21_AES_COUNTER + i * 4);
  }
  /* Flush the posted final erasure before completion/power gating. */
  readl(host->base + F21_AES_CONFIG);
  host->f21_crypto_active = false;
}

static int f21_msdc_crypto_prepare(struct msdc_host *host,
                                   struct mmc_request *mrq) {
  const struct bio_crypt_ctx *context = mrq->crypto_ctx;
  const struct blk_crypto_key *key;
  u64 units, bytes, last;
  u32 config, value, start;
  unsigned int i, size;
  int ret;

  if (!host->f21_crypto)
    return context ? -EOPNOTSUPP : 0;
  /* Permit status/flush commands without payload, even after engine failure. */
  if (!context && !mrq->data)
    return 0;
  /* Do not silently trust a failed/partially switched hardware engine. */
  if (host->f21_crypto_fault)
    return host->f21_crypto_fault;
  /* A preceding request must complete before reprogramming this single bank. */
  if (WARN_ON(host->f21_crypto_active))
    return -EBUSY;
  writel(readl(host->base + F21_AES_SWST) | F21_AES_BYPASS,
         host->base + F21_AES_SWST);
  if (!context)
    return 0;
  key = context->bc_key;
  if (!key || !mrq->data || key->size != 64 ||
      key->crypto_cfg.key_type != BLK_CRYPTO_KEY_TYPE_RAW ||
      key->crypto_cfg.crypto_mode != BLK_ENCRYPTION_MODE_AES_256_XTS)
    return -EINVAL;
  size = key->crypto_cfg.data_unit_size;
  if ((size != 512 && size != 4096) || !key->crypto_cfg.dun_bytes ||
      key->crypto_cfg.dun_bytes > 8)
    return -EINVAL;
  for (i = 1; i < BLK_CRYPTO_DUN_ARRAY_SIZE; i++)
    if (context->bc_dun[i])
      return -EOVERFLOW;
  bytes = (u64)mrq->data->blksz * mrq->data->blocks;
  if (!bytes || bytes % size)
    return -EINVAL;
  units = bytes / size;
  if (check_add_overflow(context->bc_dun[0], units - 1, &last))
    return -EOVERFLOW;
  config = size << 16 | F21_AES_KEY_SIZE_256 << 8 | F21_AES_MODE_XTS;
  writel(0, host->base + F21_AES_CONFIG);
  writel(config, host->base + F21_AES_CONFIG);
  for (i = 0; i < 4; i++)
    writel(0, host->base + F21_AES_IV + i * 4);
  for (i = 0; i < 8; i++) {
    writel(get_unaligned_le32(key->bytes + i * 4),
           host->base + F21_AES_KEY + i * 4);
    writel(get_unaligned_le32(key->bytes + 32 + i * 4),
           host->base + F21_AES_TWEAK_KEY + i * 4);
  }
  host->f21_crypto_active = true;
  if (readl(host->base + F21_AES_CONFIG) != config) {
    ret = -EIO;
    goto error;
  }
  writel(lower_32_bits(context->bc_dun[0]), host->base + F21_AES_COUNTER);
  writel(upper_32_bits(context->bc_dun[0]), host->base + F21_AES_COUNTER + 4);
  writel(0, host->base + F21_AES_COUNTER + 8);
  writel(0, host->base + F21_AES_COUNTER + 12);
  value = readl(host->base + F21_AES_SWST) & ~F21_AES_BYPASS;
  writel(value, host->base + F21_AES_SWST);
  start = mrq->data->flags & MMC_DATA_WRITE ? F21_AES_START_ENCRYPT
                                            : F21_AES_START_DECRYPT;
  writel(value | start, host->base + F21_AES_SWST);
  ret = readl_poll_timeout_atomic(host->base + F21_AES_SWST, value,
                                  !(value & start), 1, F21_AES_TIMEOUT_US);
  if (ret)
    goto error;
  return 0;
error:
  host->f21_crypto_fault = ret;
  f21_msdc_crypto_finish(host);
  return ret;
}

static int f21_msdc_crypto_init(struct msdc_host *host) {
  struct mmc_host *mmc = mmc_from_priv(host);
  struct blk_crypto_profile *profile = &mmc->crypto_profile;
  int ret;

  if (!host->f21_crypto)
    return 0;
  if (host->cqhci)
    return dev_err_probe(host->dev, -EINVAL,
                         "MT6761 GP1 engine is not CQHCI crypto\n");
  /* No hardware keyslots: the request's immutable raw key is loaded in GP1. */
  ret = devm_blk_crypto_profile_init(host->dev, profile, 0);
  if (ret)
    return ret;
  profile->max_dun_bytes_supported = 8;
  profile->key_types_supported = BLK_CRYPTO_KEY_TYPE_RAW;
  profile->modes_supported[BLK_ENCRYPTION_MODE_AES_256_XTS] = 512 | 4096;
  profile->dev = host->dev;
  mmc->caps2 |= MMC_CAP2_CRYPTO;
  return 0;
}
#endif
