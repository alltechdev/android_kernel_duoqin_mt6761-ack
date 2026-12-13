/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev */
#ifndef MT6761_QMU_GADGET_H
#define MT6761_QMU_GADGET_H
#include <linux/gfp_types.h>
struct musb;
struct musb_ep;
struct musb_request;

bool musb_g_qmu_uses_ep(struct musb_ep *ep);
int musb_g_qmu_prepare(struct musb_request *request, gfp_t flags);
void musb_g_qmu_release(struct musb_request *request);
int musb_g_qmu_submit(struct musb_request *request);
int musb_g_qmu_cancel(struct musb_request *request, int status);
/* On failed stop, detach isolated originals; private hardware owners remain. */
int musb_g_qmu_quarantine(struct musb_ep *ep, int status);
/* All lifecycle operations below run with musb->lock and IRQs disabled. */
int musb_g_qmu_quiesce(struct musb *musb, int status);
int musb_g_qmu_recover(struct musb *musb);
#define MUSB_QMU_GADGET_RESET BIT(0)
#define MUSB_QMU_GADGET_DISCONNECT BIT(1)
#define MUSB_QMU_GADGET_STOP BIT(2)
#endif
