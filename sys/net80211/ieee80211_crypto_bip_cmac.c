/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2002-2008 Sam Leffler, Errno Consulting
 * Copyright (c) 2024 Adrian Chadd <adrian@FreeBSD.org>.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <sys/cdefs.h>
/*
 * IEEE 802.11-2016 BIP CMAC crypto support.
 *
 * Part of this module is derived from similar code in the Host
 * AP driver. The code is used with the consent of the author and
 * it's license is included below.
 */
#include "opt_wlan.h"

#include <sys/param.h>
#include <sys/systm.h> 
#include <sys/mbuf.h>   
#include <sys/malloc.h>
#include <sys/kernel.h>
#include <sys/module.h>

#include <sys/socket.h>

#include <net/if.h>
#include <net/if_media.h>
#include <net/ethernet.h>

#include <net80211/ieee80211_var.h>

struct bip_cmac_ctx {
	struct ieee80211vap *cc_vap;	/* for diagnostics+statistics */
	struct ieee80211com *cc_ic;
};

static	void *bip_cmac_attach(struct ieee80211vap *, struct ieee80211_key *);
static	void bip_cmac_detach(struct ieee80211_key *);
static	int bip_cmac_setkey(struct ieee80211_key *);
static	void bip_cmac_setiv(struct ieee80211_key *, uint8_t *);
static	int bip_cmac_encap(struct ieee80211_key *,
	    const struct ieee80211_node *ni, struct mbuf *);
static	int bip_cmac_decap(struct ieee80211_key *,
	    const struct ieee80211_node *ni, struct mbuf *, int);
static	int bip_cmac_enmic(struct ieee80211_key *, struct mbuf *, int);
static	int bip_cmac_demic(struct ieee80211_key *, struct mbuf *, int);

static const struct ieee80211_cipher bip_cmac_128 = {
	.ic_name	= "BIP-CMAC-128",
	.ic_cipher	= IEEE80211_CIPHER_BIP_CMAC_128,

	/* TODO: these aren't relevant for BIP */
	.ic_header	= IEEE80211_WEP_IVLEN + IEEE80211_WEP_KIDLEN +
			  IEEE80211_WEP_EXTIVLEN,
	.ic_trailer	= IEEE80211_WEP_MICLEN,
	.ic_miclen	= 0,
	.ic_attach	= bip_cmac_attach,
	.ic_detach	= bip_cmac_detach,
	.ic_setkey	= bip_cmac_setkey,
	.ic_setiv	= bip_cmac_setiv,
	.ic_encap	= bip_cmac_encap,
	.ic_decap	= bip_cmac_decap,
	.ic_enmic	= bip_cmac_enmic,
	.ic_demic	= bip_cmac_demic,
};

/* number of references from net80211 layer */
static	int nrefs = 0;

static void *
bip_cmac_attach(struct ieee80211vap *vap, struct ieee80211_key *k)
{
	struct bip_cmac_ctx *ctx;

	ctx = (struct bip_cmac_ctx *) IEEE80211_MALLOC(sizeof(struct bip_cmac_ctx),
		M_80211_CRYPTO, IEEE80211_M_NOWAIT | IEEE80211_M_ZERO);
	if (ctx == NULL) {
		vap->iv_stats.is_crypto_nomem++;
		return NULL;
	}
	ctx->cc_vap = vap;
	ctx->cc_ic = vap->iv_ic;
	nrefs++;			/* NB: we assume caller locking */
	return ctx;
}

static void
bip_cmac_detach(struct ieee80211_key *k)
{
	struct bip_cmac_ctx *ctx = k->wk_private;

	IEEE80211_FREE(ctx, M_80211_CRYPTO);
	KASSERT(nrefs > 0, ("imbalanced attach/detach"));
	nrefs--;			/* NB: we assume caller locking */
}

static int
bip_cmac_setkey(struct ieee80211_key *k)
{
	struct bip_cmac_ctx *ctx = k->wk_private;

	if (k->wk_keylen != (128/NBBY)) {
		IEEE80211_DPRINTF(ctx->cc_vap, IEEE80211_MSG_CRYPTO,
			"%s: Invalid key length %u, expecting %u\n",
			__func__, k->wk_keylen, 128/NBBY);
		return 0;
	}

#if 0
	if (k->wk_flags & IEEE80211_KEY_SWENCRYPT)
		rijndael_set_key(&ctx->cc_aes, k->wk_key, k->wk_keylen*NBBY);
#endif

	return 1;
}

static void
bip_cmac_setiv(struct ieee80211_key *k, uint8_t *ivp)
{
#if 0
	struct bip_cmac_ctx *ctx = k->wk_private;
	struct ieee80211vap *vap = ctx->cc_vap;
	uint8_t keyid;

	keyid = ieee80211_crypto_get_keyid(vap, k) << 6;

	k->wk_keytsc++;
	ivp[0] = k->wk_keytsc >> 0;		/* PN0 */
	ivp[1] = k->wk_keytsc >> 8;		/* PN1 */
	ivp[2] = 0;				/* Reserved */
	ivp[3] = keyid | IEEE80211_WEP_EXTIV;	/* KeyID | ExtID */
	ivp[4] = k->wk_keytsc >> 16;		/* PN2 */
	ivp[5] = k->wk_keytsc >> 24;		/* PN3 */
	ivp[6] = k->wk_keytsc >> 32;		/* PN4 */
	ivp[7] = k->wk_keytsc >> 40;		/* PN5 */
#endif
}

/*
 * Add privacy headers appropriate for the specified key.
 *
 * Note: not appropriate (for now) for BIP.
 */
static int
bip_cmac_encap(struct ieee80211_key *k, const struct ieee80211_node *ni,
    struct mbuf *m)
{
	return 1;
}

/*
 * Add MIC to the frame as needed.
 *
 * Note: not appropriate (for now) for BIP.
 */
static int
bip_cmac_enmic(struct ieee80211_key *k, struct mbuf *m, int force)
{

	return 1;
}

/*
 * Validate and strip privacy headers (and trailer) for a
 * received frame. The specified key should be correct but
 * is also verified.
 *
 * Note: not appropriate (for now) for BIP.
 */
static int
bip_cmac_decap(struct ieee80211_key *k, const struct ieee80211_node *ni,
    struct mbuf *m, int hdrlen)
{
	return 1;
}

/*
 * Verify and strip MIC from the frame.
 */
static int
bip_cmac_demic(struct ieee80211_key *k, struct mbuf *m, int force)
{
	return 1;
}

/*
 * Module glue.
 */
IEEE80211_CRYPTO_MODULE(bip_cmac_128, 1);
