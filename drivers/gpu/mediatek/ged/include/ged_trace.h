/* SPDX-License-Identifier: GPL-2.0-only */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM ged

#if !defined(_GED_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define _GED_TRACE_H
#include <linux/tracepoint.h>

TRACE_EVENT(ged_marker,
	TP_PROTO(const char *marker),
	TP_ARGS(marker),
	TP_STRUCT__entry(__string(text, marker)),
	TP_fast_assign(__assign_str(text);),
	TP_printk("%s", __get_str(text))
);
#endif

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE ged_trace
#include <trace/define_trace.h>
