/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SAMSUNG_DC_VIBRATOR_H
#define _LINUX_SAMSUNG_DC_VIBRATOR_H

struct notifier_block;

/* Second argument of the callbacks, the first one is the new state */
struct vib_notifier_context {
	int index;	/* pattern, always 0: a plain motor has none */
	int timeout;	/* in ms */
};

int sec_vib_notifier_register(struct notifier_block *nb);
int sec_vib_notifier_unregister(struct notifier_block *nb);

#endif
