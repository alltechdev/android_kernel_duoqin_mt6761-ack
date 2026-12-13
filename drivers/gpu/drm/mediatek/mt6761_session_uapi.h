/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Joey Pan <joey.pan@mediatek.com>
 *
 * Fixed-width F21 session ABI from video/include/disp_session.h.
 * Both Android AAL libraries use the same layout. CREATE and GET_INFO
 * copy back to userspace even though the legacy requests use _IOW.
 */
#ifndef MT6761_SESSION_UAPI_H
#define MT6761_SESSION_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>

struct mt6761_session_config {
	__u32 type;
	__u32 device_id;
	__u32 mode;
	__u32 session_id;
	__u32 user;
	__u32 present_fence_idx;
	__u32 dc_type;
	__s32 need_merge;
	__u32 tigger_mode;
};

struct mt6761_session_info {
	__u32 session_id;
	__u32 maxLayerNum;
	__u32 isHwVsyncAvailable;
	__u32 displayType;
	__u32 displayWidth;
	__u32 displayHeight;
	__u32 displayFormat;
	__u32 displayMode;
	__u32 vsyncFPS;
	__u32 physicalWidth;
	__u32 physicalHeight;
	__u32 physicalWidthUm;
	__u32 physicalHeightUm;
	__u32 density;
	__u32 isConnected;
	__u32 isHDCPSupported;
	__u32 isOVLDisabled;
	__u32 is3DSupport;
	__u32 const_layer_num;
	__u32 updateFPS;
	__u32 is_updateFPS_stable;
};

#define MT6761_CREATE_SESSION	_IOW('O', 201, struct mt6761_session_config)
#define MT6761_DESTROY_SESSION	_IOW('O', 202, struct mt6761_session_config)
#define MT6761_GET_SESSION_INFO	_IOW('O', 208, struct mt6761_session_info)

#endif
