/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AFE_VOICE_H
#define MT6761_AFE_VOICE_H

#define MT6761_PCM2_INTF_CON	0x053c

struct mt6761_voice {
	/* Registered before either DAI can be opened, immutable thereafter. */
	struct wakeup_source *ws;
	/* open_lock serializes ADDA ownership against all memory interfaces. */
	unsigned int open;
	/* The stream lock protects the remaining fields while open. */
	unsigned int configured;
	unsigned int started;
	unsigned int mode;
	unsigned int owned;
	unsigned int saved;
};

struct mt6761_afe_pcm;

int mt6761_voice_recover(struct mt6761_afe_pcm *pcm);
extern const struct snd_soc_dai_ops mt6761_voice_ops;

#endif
