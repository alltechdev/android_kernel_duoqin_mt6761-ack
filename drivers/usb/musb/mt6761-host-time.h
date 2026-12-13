/* SPDX-License-Identifier: GPL-2.0-only */
/* ACK ISO schedule arithmetic. Copyright 2026 alltechdev */
#ifndef MT6761_HOST_TIME_H
#define MT6761_HOST_TIME_H
#include <linux/types.h>
#include <linux/errno.h>

/* Internal time is extended bus microframes; public full-speed intervals
 * and start_frame values use frames. The hardware observer supplies now;
 * this arithmetic does not invent a microframe counter from MUSB_FRAME.
 */
struct mt6761_iso_timeline {
 u64 next;
 u32 period;
 bool valid;
};
struct mt6761_iso_slot_plan {
 u64 first, first_live, end;
 u32 skipped, packets, period, interval, start_frame;
 u8 interval_register;
};

/* Current ACK usbcore sets start_frame as an output. An active non-ASAP
 * stream retains its phase/tail even after underrun. Expired packets are
 * omitted; an entirely expired submission is rejected before linkage.
 * ASAP catches up without serializing queued owners or changing phase.
 * lead applies only to new/ASAP placement, as a caller-established safe
 * publication margin. No timeline mutation occurs until explicit commit.
 */
static inline int mt6761_iso_time_plan(const struct mt6761_iso_timeline *s,
 u64 now, u32 lead, u32 period, u32 packets, bool asap, bool high_speed,
 struct mt6761_iso_slot_plan *out)
{
 struct mt6761_iso_slot_plan p = { };
 u64 minimum, first, advance, delta, span, skipped;
 u32 value;

 if (!period || (period & (period - 1)) || period > 8192U ||
     !packets || packets > 65535U || (!high_speed && period < 8U))
  return -EINVAL;
 if (s->valid && s->period != period)
  return -EINVAL; /* Match the ACK EHCI fixed-period stream contract. */
 if (now > (u64)-1 - lead)
  return -EOVERFLOW;
 minimum = now + lead;
 first = s->valid ? s->next : 0;
 if (!s->valid || (asap && first < minimum)) {
  delta = minimum > first ? minimum - first : 0;
  advance = delta / period + !!(delta % period);
  if (advance > ((u64)-1 - first) / period)
   return -EOVERFLOW;
  first += advance * period;
 }
 span = (u64)packets * period;
 if (first > (u64)-1 - span)
  return -EOVERFLOW;
 skipped = 0;
 if (first < now) {
  delta = now - first;
  skipped = delta / period + !!(delta % period);
  if (skipped >= packets)
   return -EXDEV;
 }
 p.first = first;
 p.first_live = first + skipped * period;
 p.end = first + span;
 p.skipped = (u32)skipped;
 p.packets = packets;
 p.period = period;
 p.interval = high_speed ? period : period / 8U;
 p.start_frame = high_speed ? first & 0x3fffU : (first >> 3) & 0x7ffU;
 value = p.interval;
 p.interval_register = 1;
 while (value > 1) {
  p.interval_register++;
  value >>= 1;
 }
 *out = p;
 return 0;
}
static inline void mt6761_iso_time_commit(struct mt6761_iso_timeline *s,
 const struct mt6761_iso_slot_plan *p)
{
 s->next = p->end;
 s->period = p->period;
 s->valid = true;
}
#endif
