/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (C) 2019 MediaTek Inc. */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM met_touch

#if !defined(__TRACE_MET_FTRACE_TOUCH_H__) || defined(TRACE_HEADER_MULTI_READ)
#define __TRACE_MET_FTRACE_TOUCH_H__

#include <linux/tracepoint.h>

TRACE_EVENT(MET_touch,
	    TP_PROTO(char *touch_type, long tsec, long tusec, char *mode, int value),
	    TP_ARGS(touch_type, tsec, tusec, mode, value),
	    TP_STRUCT__entry(__array(char, _touch_type, 16)
			     __field(long, _tsec)
			     __field(long, _tusec)
			     __array(char, _mode, 16)
			     __field(int, _value)
	    ),
	    TP_fast_assign(memset(__entry->_touch_type, 0, sizeof(__entry->_touch_type));
			   strscpy(__entry->_touch_type, touch_type, sizeof(__entry->_touch_type));
			   __entry->_tsec = tsec;
			   __entry->_tusec = tusec;
			   memset(__entry->_mode, 0, sizeof(__entry->_mode));
			   strscpy(__entry->_mode, mode, sizeof(__entry->_mode));
			   __entry->_value = value;
	    ),
	    TP_printk("%s,%ld.%06ld,%s,%x", __entry->_touch_type, __entry->_tsec,
		      __entry->_tusec, __entry->_mode, __entry->_value)
);

#endif /* __TRACE_MET_FTRACE_TOUCH_H__ */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#define TRACE_INCLUDE_FILE met_ftrace_touch
#include <trace/define_trace.h>
