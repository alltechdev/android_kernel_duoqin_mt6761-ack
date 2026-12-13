/* SPDX-License-Identifier: GPL-2.0-only */
/* Native host ISO owner lifetime. Copyright 2026 alltechdev */
#ifndef MT6761_HOST_QUEUE_H
#define MT6761_HOST_QUEUE_H

static int musb_init_qh(struct musb *, struct urb *, struct musb_qh *);
static int musb_schedule(struct musb *, struct musb_qh *, int);

/* Backend callbacks cannot drop the lock, free an owner or enter usbcore.
 * STOP and IRQ callers flush only after the backend has returned.
 */
static void mt6761_host_iso_done(struct mt6761_qmu_request *request, int status)
{
 struct mt6761_iso_transfer *t = request->context;

 if (WARN_ON_ONCE(t->completed))
  return;
 t->completed = true;
 t->completion_status = status;
 list_add_tail(&t->done_node, &t->musb->f21_host_done);
}

/* An accepted future owner may remain here without exposing any DMA to the
 * controller. This is separate from the timing decision to release it.
 */
static int mt6761_iso_hold(struct musb *musb, struct musb_qh *qh,
                           struct mt6761_iso_transfer *t, u32 skipped)
{
 int ret;

 if (t->accepted)
  return -EBUSY;
 t->accepted = true;
 list_add_tail(&t->owner_node, &qh->f21_owners);
 t->request.complete = mt6761_host_iso_done;
 t->musb = musb;
 t->qh = qh;
 ret = -EINVAL;
 if (qh->f21_iso_mode_valid && qh->f21_iso_timed != t->timed)
  goto fail; /* A live stream cannot mix scheduled and immediate owners. */
 ret = -ESTALE;
 if (t->timed && (t->planned_from.valid != qh->f21_iso_time.valid ||
     (t->planned_from.valid &&
      (t->planned_from.next != qh->f21_iso_time.next ||
       t->planned_from.period != qh->f21_iso_time.period))))
  goto fail;
 ret = mt6761_iso_begin(t, t->timed ? t->slots.skipped : skipped);
 if (ret)
  goto fail;
 qh->f21_iso_mode_valid = true;
 qh->f21_iso_timed = t->timed;
 if (t->timed) {
  mt6761_iso_time_commit(&qh->f21_iso_time, &t->slots);
  t->urb->start_frame = t->slots.start_frame;
  t->urb->interval = t->slots.interval;
 }
 return 0;
fail:
 mt6761_host_iso_done(&t->request, ret);
 return ret;
}

static void mt6761_iso_publish(struct musb *musb, struct musb_qh *qh,
                              struct mt6761_iso_transfer *t)
{
 struct mt6761_qmu_state state;
 struct musb_hw_ep *ep = qh->hw_ep;
 int ret;

 if (WARN_ON_ONCE(!t->accepted || t->published || t->completed))
  return;
 if ((t->timed && !t->classify) || (!t->timed && t->classify)) {
  ret = -EINVAL;
  goto fail;
 }
 if (!musb->f21_irq_live || !is_host_active(musb) || !musb->is_active ||
     qh->f21_disabling ||
     (musb->f21_session && musb->f21_session->faulted)) {
  ret = -ESHUTDOWN;
  goto fail;
 }
 ret = mt6761_qmu_get_state(musb->f21_qmu, ep->epnum, t->receive, &state);
 if (ret)
  goto fail;
 if (!state.enabled) {
  if (t->receive ? !!ep->rx_channel : !!ep->tx_channel) {
   ret = -EBUSY;
   goto fail;
  }
  mt6761_iso_route(musb, qh, t->receive);
  ret = mt6761_qmu_enable(musb->f21_qmu, ep->epnum, t->receive);
  if (ret)
   goto fail;
 }
 ret = mt6761_qmu_submit(musb->f21_qmu, ep->epnum, t->receive, &t->request);
 if (!ret) {
  t->published = true;
  return;
 }
fail:
 mt6761_host_iso_done(&t->request, ret);
}

static void mt6761_iso_start(struct musb *musb, struct musb_qh *qh,
                            struct mt6761_iso_transfer *t)
{
 if (!mt6761_iso_hold(musb, qh, t, 0) && !t->timed)
  mt6761_iso_publish(musb, qh, t);
}

/* Caller supplies a proved controller release opportunity, not just an
 * estimated current tick. Contiguous future owners may be published together;
 * a hole never becomes an unrequested ZLP or a forced one-URB queue policy.
 */
int musb_h_iso_release_slot(struct musb *musb, struct mt6761_iso_transfer *t,
                            u64 slot)
{
 struct musb_qh *qh = t->qh;
 struct mt6761_qmu_state state;
 struct mt6761_iso_transfer *previous;
 u64 skipped, delta, live;
 int ret;

 lockdep_assert_held(&musb->lock);
 if (!t->accepted || !t->timed || !t->classify ||
     t->completed || t->published || t->musb != musb)
  return -EINVAL;
 list_for_each_entry(previous, &qh->f21_owners, owner_node) {
  if (previous == t)
   break;
  if (!previous->published && !previous->completed)
   return -EAGAIN; /* Waiting owners retain the endpoint's acceptance order. */
 }
 ret = mt6761_qmu_get_state(musb->f21_qmu, qh->hw_ep->epnum,
                             t->receive, &state);
 if (ret || state.fault || state.stopping) {
  ret = ret ?: state.fault ?: -EBUSY;
  qh->f21_disabling = true;
  mt6761_session_qmu_fault(musb, qh->hw_ep->epnum, t->receive, ret);
  return ret;
 }
 if (state.pending_requests) {
  if (!qh->f21_iso_publish_valid || slot > t->slots.first_live ||
      t->slots.first_live != qh->f21_iso_publish_end)
   return -EAGAIN; /* A cancelled/missing owner's hole cannot be DMA-filled. */
 } else {
  skipped = t->slots.skipped;
  if (slot > t->slots.first) {
   delta = slot - t->slots.first;
   delta = delta / t->slots.period + !!(delta % t->slots.period);
   if (delta > skipped)
    skipped = delta;
  }
  if (skipped >= t->slots.packets) {
   mt6761_host_iso_done(&t->request, -EXDEV);
   return -EXDEV; /* Accepted while live, but all slots expired before release. */
  }
  live = t->slots.first + skipped * t->slots.period;
  if (live != slot)
   return -EAGAIN;
  ret = mt6761_iso_begin(t, (u32)skipped);
  if (ret)
   return ret;
  t->slots.skipped = (u32)skipped;
  t->slots.first_live = live;
 }
 mt6761_iso_publish(musb, qh, t);
 if (!t->published)
  return t->completion_status;
 qh->f21_iso_publish_end = t->slots.end;
 qh->f21_iso_publish_valid = true;
 return 0;
}

static void mt6761_host_pending_done(struct musb_qh *qh, int status)
{
 struct mt6761_iso_transfer *t;

 if (!qh || !qh->f21_qmu)
  return;
 list_for_each_entry(t, &qh->f21_owners, owner_node)
  if (!t->published && !t->completed)
   mt6761_host_iso_done(&t->request, status);
}

/* Concurrent ISO URBs remain on both usbcore's endpoint list and the qh
 * owner list until their own complete callback can safely enter usbcore.
 * Keep the last owner if STOP cannot prove the direction inactive.
 */
int musb_h_qmu_flush(struct musb *musb)
{
 int ret = 0;

 lockdep_assert_held(&musb->lock);
 if (musb->f21_host_completing)
  return 0;
 musb->f21_host_completing = true;
 while (!list_empty(&musb->f21_host_done)) {
  struct mt6761_iso_transfer *t = list_first_entry(&musb->f21_host_done,
                                      struct mt6761_iso_transfer, done_node);
  struct musb_qh *qh = t->qh;
  struct musb_hw_ep *ep = qh->hw_ep;
  struct urb *urb = t->urb;
  bool receive = t->receive;
  int status;
  struct mt6761_qmu_state state;

  ret = mt6761_qmu_get_state(musb->f21_qmu, ep->epnum, receive, &state);
  if (ret || state.fault || state.stopping) {
   ret = ret ?: state.fault ?: -EBUSY;
   qh->f21_disabling = true;
   mt6761_session_qmu_fault(musb, ep->epnum, receive, ret);
   break;
  }
  if (WARN_ON_ONCE(qh->hep->hcpriv != qh ||
                  musb_ep_get_qh(ep, receive) != qh)) {
   ret = -EIO;
   mt6761_session_qmu_fault(musb, ep->epnum, receive, ret);
   break;
  }
  if (list_is_singular(&qh->f21_owners)) {
   ret = mt6761_qmu_disable(musb->f21_qmu, ep->epnum, receive, -ESHUTDOWN);
   if (ret) {
    qh->f21_disabling = true;
    mt6761_session_qmu_fault(musb, ep->epnum, receive, ret);
    break;
   }
  }
  status = mt6761_iso_finish(t, t->completion_status);
  if (!status && urb->error_count)
   status = -EXDEV;
  list_del_init(&t->done_node);
  list_del_init(&t->owner_node);
  if (list_empty(&qh->f21_owners)) {
   u16 offset = receive ? MUSB_INTRRXE : MUSB_INTRTXE;

   /* STOP succeeded before changing FIFO/endpoint ownership. */
   musb_ep_set_qh(ep, receive, NULL);
   qh->hep->hcpriv = NULL;
   mt6761_fifo_host_disable(musb, ep->epnum, !receive);
   musb_writew(musb->mregs, offset,
               musb_readw(musb->mregs, offset) | BIT(ep->epnum));
   if (receive)
    ep->rx_reinit = 1;
   else
    ep->tx_reinit = 1;
   kfree(qh);
  }
  /* No owner/qh dereference after this reentrant native giveback. */
  musb_giveback(musb, urb, status);
 }
 musb->f21_host_completing = false;
 return ret;
}

static int mt6761_host_cancel(struct musb *musb, struct urb *urb, int status)
{
 struct mt6761_iso_transfer *t = urb->hcpriv;
 int ret;

 if (!t || t->urb != urb || t->qh != urb->ep->hcpriv)
  return -EINVAL;
 if (t->completed)
  return musb_h_qmu_flush(musb); /* unlink status is read at giveback. */
 if (!t->published) {
  mt6761_host_iso_done(&t->request, status < 0 ? status : -ECONNRESET);
  return musb_h_qmu_flush(musb); /* No STOP for unexposed future storage. */
 }
 ret = mt6761_qmu_cancel(musb->f21_qmu, t->qh->hw_ep->epnum,
                         t->receive, &t->request, status < 0 ? status : -ECONNRESET);
 /* Backend may have completed neighboring owners even on a failed stop. */
 if (!ret)
  ret = musb_h_qmu_flush(musb);
 else {
  t->qh->f21_disabling = true;
  mt6761_session_qmu_fault(musb, t->qh->hw_ep->epnum, t->receive, ret);
 }
 return ret;
}

int musb_h_qmu_quiesce(struct musb *musb, int status)
{
 unsigned int ep;
 int ret, flush;

 lockdep_assert_held(&musb->lock);
 /* Backend lists contain only published requests, not future owners. */
 for (ep = 1; ep < musb->nr_endpoints; ep++) {
  mt6761_host_pending_done(musb->endpoints[ep].in_qh, status);
  mt6761_host_pending_done(musb->endpoints[ep].out_qh, status);
 }
 ret = mt6761_qmu_quiesce(musb->f21_qmu, status);
 flush = musb_h_qmu_flush(musb);
 return ret ?: flush;
}

static int mt6761_host_enqueue(struct musb *musb, struct urb *urb, gfp_t flags)
{
 struct musb_qh *new, *qh;
 struct mt6761_iso_transfer *t = NULL;
 unsigned long irqflags;
 int ret;

 /* Allocate/validate before usbcore linkage; no exposed sleeping window. */
 new = kzalloc(sizeof(*new), flags);
 if (!new)
  return -ENOMEM;
 ret = musb_init_qh(musb, urb, new);
 if (ret)
  goto free;
 if (usb_pipeisoc(urb->pipe)) {
  t = mt6761_iso_prepare(urb, flags);
  if (IS_ERR(t)) {
   ret = PTR_ERR(t);
   t = NULL;
   goto free;
  }
  INIT_LIST_HEAD(&t->owner_node);
  INIT_LIST_HEAD(&t->done_node);
 }
 spin_lock_irqsave(&musb->lock, irqflags);
 if (!musb->f21_irq_live || !is_host_active(musb) || !musb->is_active ||
     (musb->f21_session && musb->f21_session->faulted)) {
  ret = -ESHUTDOWN;
  goto unlock;
 }
 qh = urb->ep->hcpriv;
 if (qh && t && qh->f21_iso_mode_valid && qh->f21_iso_timed != t->timed) {
  ret = -EINVAL;
  goto unlock;
 }
 if (qh && t && qh->f21_iso_interval != (unsigned int)urb->interval) {
  ret = -EINVAL; /* An active stream cannot change its hardware period. */
  goto unlock;
 }
 if (qh && qh->f21_disabling) {
  ret = -ESHUTDOWN;
  goto unlock;
 }
 ret = usb_hcd_link_urb_to_ep(musb->hcd, urb);
 if (ret)
  goto unlock;
 if (!qh)
  qh = new;
 urb->hcpriv = t ? (void *)t : qh;
 if (t) {
  t->musb = musb;
  t->qh = qh;
 }
 if (qh == new) {
  ret = musb_schedule(musb, qh, usb_pipein(urb->pipe));
  if (ret) {
   /* usbcore requires enqueue failure unlink under the same lock. */
   usb_hcd_unlink_urb_from_ep(musb->hcd, urb);
   urb->hcpriv = NULL;
   goto unlock;
  }
  new = NULL;
 } else if (qh->f21_qmu) {
  mt6761_iso_start(musb, qh, t);
 }
 t = NULL; /* Native completion now owns the prepared transfer. */
 musb_h_qmu_flush(musb);
unlock:
 spin_unlock_irqrestore(&musb->lock, irqflags);
free:
 kfree(t);
 kfree(new);
 return ret;
}
#endif
