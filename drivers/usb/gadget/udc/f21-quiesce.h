/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev */
#ifndef F21_UDC_QUIESCE_H
#define F21_UDC_QUIESCE_H
struct usb_gadget;
/*
 * Register before publishing the gadget. The callback is process-context,
 * serialized, and may run under the UDC connect_lock: it must never recurse
 * into gadget connect/disconnect or wait for work needing that lock. It must
 * block new DMA admission and return zero only after all gadget DMA is idle or
 * independently isolated. Errors retain every driver/request/buffer lifetime.
 * Void teardown paths retry with sleeping backoff while autonomous recovery
 * proceeds. The callback must not unregister itself. Controller cleanup must
 * mask/stop new activity before unregister, which synchronizes active calls;
 * callback text/context must remain valid through unregister (including GOING).
 */
int usb_gadget_f21_register_gate(struct usb_gadget *gadget,
			       int (*quiesce)(struct usb_gadget *));
void usb_gadget_f21_unregister_gate(struct usb_gadget *gadget);
#endif
