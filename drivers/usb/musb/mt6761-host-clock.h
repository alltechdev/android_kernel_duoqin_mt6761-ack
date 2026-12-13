/* SPDX-License-Identifier: GPL-2.0-only */
/* Hardware-frame observations with explicit uncertainty. Copyright 2026 alltechdev */
#ifndef MT6761_HOST_CLOCK_H
#define MT6761_HOST_CLOCK_H
#include <linux/types.h>
#include <linux/errno.h>

/* All three bounds need target qualification. period_ppm bounds USB frame
 * duration relative to the monotonic clock, not oscillator frequency itself.
 * Suspend, resume, reset, role change and counter reset invalidate the epoch.
 */
struct mt6761_iso_clock_policy {
 u32 period_ppm;
 u32 max_edge_width_ns;
 u32 max_sample_gap_ns;
};
struct mt6761_iso_clock {
 struct mt6761_iso_clock_policy policy;
 u64 frame, before_ns, after_ns;
 u64 edge_lo_ns, edge_hi_ns;
 u32 raw;
 bool valid, phase_valid;
};
struct mt6761_iso_clock_bounds { u64 first, last; };

static inline bool mt6761_iso_clock_same_policy(
 const struct mt6761_iso_clock_policy *a,
 const struct mt6761_iso_clock_policy *b)
{
 return a->period_ppm == b->period_ppm &&
        a->max_edge_width_ns == b->max_edge_width_ns &&
        a->max_sample_gap_ns == b->max_sample_gap_ns;
}

static inline void mt6761_iso_clock_invalidate(struct mt6761_iso_clock *c)
{
 c->valid = c->phase_valid = false;
}

/* The register read happens somewhere between before_ns and after_ns.
 * A tightly bracketed hardware FRAME change can bound a frame boundary.
 * Do not increment an inferred clock once per delivered/coalesced SOF IRQ.
 * Negative results invalidate the epoch; queued schedules must be quiesced
 * rather than reinterpreted against a new epoch.
 */
static inline int mt6761_iso_clock_observe(struct mt6761_iso_clock *c,
 const struct mt6761_iso_clock_policy *p, u32 raw, u64 before_ns, u64 after_ns)
{
 struct mt6761_iso_clock n = *c;
 u64 lo = 0, hi = 0, minimum, maximum, gap, elapsed, step;
 u32 delta;
 int error = -ESTALE;
 bool phase = false;

 if (raw > 2047U || before_ns > after_ns || !p->max_edge_width_ns ||
     p->max_edge_width_ns >= 125000U || p->period_ppm > 10000U ||
     p->max_sample_gap_ns < 2000000U ||
     p->max_sample_gap_ns > 1000000000U) {
  error = -EINVAL;
  goto bad;
 }
 if (after_ns - before_ns >= p->max_sample_gap_ns)
  goto bad;
 if (c->valid && !mt6761_iso_clock_same_policy(&c->policy, p)) {
  error = -EINVAL;
  goto bad;
 }
 if (!c->valid) {
  n.policy = *p;
  n.frame = raw;
  n.phase_valid = false;
  goto accept;
 }
 if (before_ns < c->after_ns)
  goto bad;
 gap = after_ns - c->before_ns;
 if (gap >= p->max_sample_gap_ns)
  goto bad; /* No wrap count is invented across an ambiguous long gap. */
 delta = (raw - c->raw) & 2047U;
 if (delta >= 1024U)
  goto bad;
 minimum = 1000000U - p->period_ppm;
 maximum = 1000000U + p->period_ppm;
 elapsed = before_ns - c->after_ns;
 /* Two observations separated by delta frame edges may be anywhere
  * within their respective frames; include both endpoint frame widths. */
 if ((delta && gap < (u64)(delta - 1U) * minimum) ||
     elapsed > (u64)(delta + 1U) * maximum)
  goto bad;
 if (c->frame > (u64)-1 - delta) {
  error = -EOVERFLOW;
  goto bad;
 }
 n.frame = c->frame + delta;
 if (c->phase_valid) {
  step = (u64)delta * minimum;
  if (c->edge_lo_ns > (u64)-1 - step) {
   error = -EOVERFLOW;
   goto bad;
  }
  lo = c->edge_lo_ns + step;
  step = (u64)delta * maximum;
  if (c->edge_hi_ns > (u64)-1 - step) {
   error = -EOVERFLOW;
   goto bad;
  }
  hi = c->edge_hi_ns + step;
  phase = true;
 }
 if (delta == 1U && gap <= p->max_edge_width_ns) {
  /* The old read preceded this boundary; the new read followed it. */
  if (phase) {
   if (lo < c->before_ns)
    lo = c->before_ns;
   if (hi > after_ns)
    hi = after_ns;
   if (lo > hi)
    goto bad; /* Clock bound or counter-continuity contract was broken. */
  } else {
   lo = c->before_ns;
   hi = after_ns;
   phase = true;
  }
 }
 n.phase_valid = phase && hi - lo <= p->max_edge_width_ns;
 if (n.phase_valid) {
  n.edge_lo_ns = lo;
  n.edge_hi_ns = hi;
 }
accept:
 n.raw = raw;
 n.before_ns = before_ns;
 n.after_ns = after_ns;
 n.valid = true;
 *c = n;
 return 0;
bad:
 mt6761_iso_clock_invalidate(c);
 return error;
}

/* The returned range contains the hardware microframe at the register read.
 * A caller may use an exact HS tick only on return0. EAGAIN returns a valid
 * multi-tick range; ENODATA leaves out unchanged because phase is unknown.
 * This is an observation, not permission to arm DMA: publication latency
 * and interval-counter restart phase require their own controller contract.
 */
static inline int mt6761_iso_clock_read(const struct mt6761_iso_clock *c,
 const struct mt6761_iso_clock_policy *p, bool high_speed,
 struct mt6761_iso_clock_bounds *out)
{
 struct mt6761_iso_clock_bounds b;
 u64 minimum, maximum, earliest, latest;

 if (!c->valid)
  return -ENODATA;
 if (!mt6761_iso_clock_same_policy(&c->policy, p))
  return -EINVAL;
 if (high_speed && !c->phase_valid)
  return -ENODATA;
 if (c->frame > ((u64)-1 - 7U) / 8U)
  return -EOVERFLOW;
 b.first = b.last = c->frame * 8U;
 if (high_speed) {
  minimum = (1000000U - p->period_ppm) / 8U;
  maximum = (1000000U + p->period_ppm + 7U) / 8U;
  earliest = c->before_ns > c->edge_hi_ns ?
             (c->before_ns - c->edge_hi_ns) / maximum : 0;
  if (c->after_ns < c->edge_lo_ns || earliest > 7U)
   return -ESTALE;
  latest = (c->after_ns - c->edge_lo_ns) / minimum;
  if (latest > 7U)
   latest = 7U; /* FRAME itself bounds the actual register read. */
  if (earliest > latest)
   return -ESTALE;
  b.first += earliest;
  b.last += latest;
 }
 *out = b;
 return b.first == b.last ? 0 : -EAGAIN;
}
#endif
