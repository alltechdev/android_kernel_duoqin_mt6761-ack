/* SPDX-License-Identifier: GPL-2.0-only OR BSD-3-Clause */
/******************************************************************************
 *
 * This file is provided under a dual license.  When you use or
 * distribute this software, you may choose to be licensed under
 * version 2 of the GNU General Public License ("GPLv2 License")
 * or BSD License.
 *
 * GPLv2 License
 *
 * Copyright(C) 2016 MediaTek Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of version 2 of the GNU General Public License as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See http://www.gnu.org/licenses/gpl-2.0.html for more details.
 *
 * BSD LICENSE
 *
 * Copyright(C) 2016 MediaTek Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 *  * Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *  * Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 *****************************************************************************/

/*
 * F21 2.4 GHz subset of gen4m/include/mgmt/rlm_txpwr_init.h from
 * kernel-f21 9e222acca6c03c28372ff303dbb2b50cb412dbe5. Power values
 * are in half dBm. Keep the nine legacy rate groups in firmware order.
 */
#ifndef MT6761_WIFI_POWER_H
#define MT6761_WIFI_POWER_H

struct mt6761_wifi_power_default {
	u8 country[2];
	u8 limit;
};

struct mt6761_wifi_power_override {
	u8 country[2];
	u8 channel;
	u8 limit[9];
};

static const struct mt6761_wifi_power_default mt6761_wifi_defaults[] = {
	{ { 'A', 'R' }, 60 },
	{ { 'A', 'U' }, 63 },
	{ { 'N', 'Z' }, 63 },
	{ { 'A', 'T' }, 40 },
	{ { 'B', 'E' }, 40 },
	{ { 'B', 'R' }, 63 },
	{ { 'B', 'G' }, 40 },
	{ { 'C', 'A' }, 60 },
	{ { 'C', 'L' }, 43 },
	{ { 'C', 'N' }, 40 },
	{ { 'H', 'R' }, 40 },
	{ { 'C', 'Z' }, 40 },
	{ { 'D', 'K' }, 40 },
	{ { 'D', 'M' }, 60 },
	{ { 'E', 'C' }, 60 },
	{ { 'E', 'G' }, 40 },
	{ { 'S', 'V' }, 60 },
	{ { 'F', 'I' }, 40 },
	{ { 'F', 'R' }, 40 },
	{ { 'G', 'R' }, 40 },
	{ { 'H', 'N' }, 60 },
	{ { 'H', 'K' }, 63 },
	{ { 'H', 'U' }, 40 },
	{ { 'I', 'S' }, 40 },
	{ { 'I', 'N' }, 63 },
	{ { 'I', 'D' }, 46 },
	{ { 'I', 'E' }, 40 },
	{ { 'I', 'L' }, 40 },
	{ { 'I', 'T' }, 40 },
	{ { 'J', 'P' }, 46 },
	{ { 'K', 'R' }, 46 },
	{ { 'L', 'U' }, 40 },
	{ { 'M', 'Y' }, 54 },
	{ { 'M', 'X' }, 60 },
	{ { 'N', 'L' }, 40 },
	{ { 'N', 'O' }, 40 },
	{ { 'O', 'M' }, 40 },
	{ { 'P', 'K' }, 40 },
	{ { 'P', 'Y' }, 60 },
	{ { 'P', 'E' }, 54 },
	{ { 'P', 'H' }, 48 },
	{ { 'P', 'L' }, 40 },
	{ { 'P', 'T' }, 40 },
	{ { 'Q', 'A' }, 40 },
	{ { 'R', 'O' }, 40 },
	{ { 'R', 'U' }, 48 },
	{ { 'S', 'A' }, 40 },
	{ { 'S', 'G' }, 46 },
	{ { 'S', 'K' }, 40 },
	{ { 'S', 'I' }, 40 },
	{ { 'Z', 'A' }, 40 },
	{ { 'E', 'S' }, 40 },
	{ { 'S', 'E' }, 40 },
	{ { 'C', 'H' }, 40 },
	{ { 'T', 'W' }, 60 },
	{ { 'T', 'H' }, 40 },
	{ { 'A', 'E' }, 40 },
	{ { 'G', 'B' }, 40 },
	{ { 'U', 'Y' }, 60 },
	{ { 'U', 'S' }, 60 },
	{ { 'V', 'E' }, 60 },
	{ { 'V', 'N' }, 40 },
	{ { 'A', 'O' }, 40 },
	{ { 'B', 'Z' }, 40 },
	{ { 'B', 'J' }, 40 },
	{ { 'B', 'T' }, 40 },
	{ { 'B', 'O' }, 40 },
	{ { 'B', 'I' }, 40 },
	{ { 'C', 'M' }, 40 },
	{ { 'C', 'F' }, 40 },
	{ { 'T', 'D' }, 40 },
	{ { 'K', 'M' }, 40 },
	{ { 'C', 'D' }, 40 },
	{ { 'C', 'G' }, 40 },
	{ { 'C', 'I' }, 40 },
	{ { 'D', 'J' }, 40 },
	{ { 'G', 'Q' }, 40 },
	{ { 'E', 'R' }, 40 },
	{ { 'F', 'J' }, 40 },
	{ { 'G', 'A' }, 40 },
	{ { 'G', 'M' }, 40 },
	{ { 'G', 'N' }, 40 },
	{ { 'G', 'W' }, 40 },
	{ { 'R', 'K' }, 40 },
	{ { 'K', 'G' }, 40 },
	{ { 'L', 'Y' }, 40 },
	{ { 'M', 'G' }, 40 },
	{ { 'M', 'L' }, 40 },
	{ { 'N', 'R' }, 40 },
	{ { 'N', 'C' }, 40 },
	{ { 'S', 'T' }, 40 },
	{ { 'S', 'C' }, 40 },
	{ { 'S', 'L' }, 40 },
	{ { 'S', 'B' }, 40 },
	{ { 'S', 'O' }, 40 },
	{ { 'S', 'R' }, 40 },
	{ { 'S', 'Z' }, 40 },
	{ { 'T', 'J' }, 40 },
	{ { 'T', 'G' }, 40 },
	{ { 'T', 'O' }, 40 },
	{ { 'T', 'M' }, 40 },
	{ { 'T', 'V' }, 40 },
	{ { 'V', 'U' }, 40 },
	{ { 'Y', 'E' }, 40 },
	{ { 'A', 'S' }, 60 },
	{ { 'A', 'I' }, 60 },
	{ { 'B', 'M' }, 60 },
	{ { 'K', 'Y' }, 60 },
	{ { 'G', 'U' }, 60 },
	{ { 'F', 'M' }, 60 },
	{ { 'P', 'R' }, 60 },
	{ { 'V', 'I' }, 60 },
	{ { 'A', 'Z' }, 40 },
	{ { 'B', 'W' }, 40 },
	{ { 'K', 'H' }, 40 },
	{ { 'C', 'X' }, 63 },
	{ { 'C', 'O' }, 60 },
	{ { 'C', 'R' }, 60 },
	{ { 'G', 'D' }, 40 },
	{ { 'G', 'T' }, 40 },
	{ { 'K', 'I' }, 63 },
	{ { 'L', 'B' }, 40 },
	{ { 'L', 'R' }, 60 },
	{ { 'M', 'N' }, 46 },
	{ { 'A', 'N' }, 60 },
	{ { 'N', 'I' }, 60 },
	{ { 'P', 'W' }, 60 },
	{ { 'W', 'S' }, 40 },
	{ { 'L', 'K' }, 46 },
	{ { 'T', 'T' }, 60 },
	{ { 'A', 'W' }, 60 },
	{ { 'L', 'A' }, 40 },
	{ { 'U', 'G' }, 40 },
	{ { 'M', 'M' }, 40 },
	{ { 'A', 'L' }, 40 },
	{ { 'D', 'Z' }, 40 },
	{ { 'A', 'D' }, 40 },
	{ { 'B', 'Y' }, 40 },
	{ { 'B', 'A' }, 40 },
	{ { 'V', 'G' }, 40 },
	{ { 'C', 'V' }, 40 },
	{ { 'C', 'Y' }, 40 },
	{ { 'E', 'E' }, 40 },
	{ { 'E', 'T' }, 40 },
	{ { 'G', 'F' }, 40 },
	{ { 'P', 'F' }, 40 },
	{ { 'T', 'F' }, 40 },
	{ { 'G', 'E' }, 40 },
	{ { 'D', 'E' }, 40 },
	{ { 'G', 'H' }, 40 },
	{ { 'G', 'P' }, 40 },
	{ { 'I', 'Q' }, 40 },
	{ { 'K', 'E' }, 40 },
	{ { 'L', 'V' }, 40 },
	{ { 'L', 'S' }, 40 },
	{ { 'L', 'I' }, 40 },
	{ { 'L', 'T' }, 40 },
	{ { 'M', 'K' }, 40 },
	{ { 'M', 'T' }, 40 },
	{ { 'M', 'Q' }, 40 },
	{ { 'M', 'R' }, 40 },
	{ { 'M', 'U' }, 40 },
	{ { 'Y', 'T' }, 40 },
	{ { 'M', 'D' }, 40 },
	{ { 'M', 'C' }, 40 },
	{ { 'M', 'E' }, 40 },
	{ { 'M', 'S' }, 40 },
	{ { 'R', 'E' }, 40 },
	{ { 'M', 'F' }, 40 },
	{ { 'S', 'M' }, 40 },
	{ { 'S', 'N' }, 40 },
	{ { 'R', 'S' }, 40 },
	{ { 'T', 'R' }, 40 },
	{ { 'T', 'C' }, 40 },
	{ { 'V', 'A' }, 40 },
	{ { 'A', 'M' }, 40 },
	{ { 'K', 'W' }, 40 },
	{ { 'M', 'A' }, 40 },
	{ { 'N', 'E' }, 40 },
	{ { 'T', 'N' }, 40 },
	{ { 'N', 'P' }, 60 },
	{ { 'A', 'F' }, 40 },
	{ { 'A', 'G' }, 40 },
	{ { 'B', 'S' }, 63 },
	{ { 'B', 'H' }, 40 },
	{ { 'B', 'B' }, 40 },
	{ { 'B', 'N' }, 46 },
	{ { 'M', 'V' }, 40 },
	{ { 'P', 'A' }, 60 },
	{ { 'Z', 'M' }, 60 },
	{ { 'J', 'O' }, 40 },
	{ { 'P', 'G' }, 40 },
	{ { 'B', 'F' }, 40 },
	{ { 'G', 'Y' }, 60 },
	{ { 'H', 'T' }, 40 },
	{ { 'J', 'M' }, 54 },
	{ { 'M', 'O' }, 40 },
	{ { 'M', 'W' }, 60 },
	{ { 'R', 'W' }, 40 },
	{ { 'K', 'N' }, 40 },
	{ { 'T', 'Z' }, 40 },
	{ { 'N', 'G' }, 40 },
	{ { 'B', 'D' }, 40 },
	{ { 'D', 'O' }, 63 },
	{ { 'F', 'K' }, 40 },
	{ { 'K', 'Z' }, 40 },
	{ { 'M', 'Z' }, 40 },
	{ { 'N', 'A' }, 40 },
	{ { 'L', 'C' }, 40 },
	{ { 'V', 'C' }, 40 },
	{ { 'U', 'A' }, 40 },
	{ { 'U', 'Z' }, 40 },
	{ { 'Z', 'W' }, 40 },
	{ { 'M', 'P' }, 60 },
	{ { 'C', 'K' }, 63 },
	{ { 'C', 'U' }, 63 },
	{ { 'T', 'L' }, 63 },
	{ { 'F', 'O' }, 63 },
	{ { 'G', 'I' }, 63 },
	{ { 'I', 'R' }, 63 },
	{ { 'I', 'M' }, 63 },
	{ { 'J', 'E' }, 63 },
	{ { 'K', 'P' }, 63 },
	{ { 'M', 'H' }, 63 },
	{ { 'N', 'U' }, 63 },
	{ { 'N', 'F' }, 63 },
	{ { 'P', 'S' }, 63 },
	{ { 'P', 'N' }, 63 },
	{ { 'P', 'M' }, 63 },
	{ { 'S', 'S' }, 63 },
	{ { 'S', 'D' }, 63 },
	{ { 'S', 'Y' }, 63 },
	{ { 'E', 'H' }, 40 },
	{ { 'G', 'G' }, 63 },
};

static const struct mt6761_wifi_power_override mt6761_wifi_overrides[] = {
	{ { 'U', 'S' }, 1, { 39, 34, 32, 60, 60, 60, 60, 60, 60 } },
	{ { 'U', 'S' }, 6, { 60, 60, 60, 60, 60, 60, 60, 60, 60 } },
	{ { 'U', 'S' }, 11, { 39, 33, 32, 60, 60, 60, 60, 60, 60 } },
	{ { 'U', 'S' }, 3, { 60, 60, 60, 31, 30, 60, 60, 60, 60 } },
	{ { 'U', 'S' }, 9, { 60, 60, 60, 31, 30, 60, 60, 60, 60 } },
	{ { 'T', 'W' }, 1, { 39, 34, 32, 60, 60, 60, 60, 60, 60 } },
	{ { 'T', 'W' }, 6, { 60, 60, 60, 60, 60, 60, 60, 60, 60 } },
	{ { 'T', 'W' }, 11, { 39, 33, 32, 60, 60, 60, 60, 60, 60 } },
	{ { 'T', 'W' }, 3, { 60, 60, 60, 31, 30, 60, 60, 60, 60 } },
	{ { 'T', 'W' }, 9, { 60, 60, 60, 31, 30, 60, 60, 60, 60 } },
};

#endif
