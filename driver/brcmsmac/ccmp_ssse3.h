/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef CCMP_SSSE3_H
#define CCMP_SSSE3_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
#endif

/* Immutable after setkey. Explicitly erase the object when retiring the key. */
struct ccmp_ssse3_key {
	u8 round[11][16] __attribute__((__aligned__(16)));
	u8 last_raw[16];
	unsigned int ctr_delta[256];
};

/*
 * The caller must own the XMM state and have checked x86-64 SSSE3. Bind a
 * single key lifetime and unique transmit nonce to mac80211's existing PN
 * logic. AAD is supplied without the two-byte length encoding (0 to 30
 * bytes). The 13-byte nonce excludes CCM's flags and counter. Tag is eight
 * bytes, separate from the payload, and may immediately follow it.
 */
void ccmp_ssse3_setkey(struct ccmp_ssse3_key *key, const u8 raw[16]);
int ccmp_ssse3_encrypt(const struct ccmp_ssse3_key *key, const u8 nonce[13],
		       const u8 *aad, size_t alen, u8 *data, size_t len, u8 tag[8]);

/*
 * Payload must be a private, linear, writable buffer owned exclusively by
 * the caller until this returns. Only return 0 authenticates it. A failed
 * tag check returns -EBADMSG after zeroing the entire payload; the caller
 * must discard it. Public length errors return -EINVAL before any writes.
 */
int ccmp_ssse3_decrypt(const struct ccmp_ssse3_key *key, const u8 nonce[13],
		       const u8 *aad, size_t alen, u8 *data, size_t len,
		       const u8 tag[8]);

#endif
