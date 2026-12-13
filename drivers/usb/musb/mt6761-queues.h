/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_MUSB_QUEUES_H
#define MT6761_MUSB_QUEUES_H

struct musb;
int mt6761_queues_attach(struct musb *m);
int mt6761_queues_release(struct musb *m);

#endif
