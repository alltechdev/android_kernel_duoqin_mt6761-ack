/* SPDX-License-Identifier: GPL-2.0 */
/* MediaTek touch diagnostics, Copyright (C) 2019 MediaTek Inc.
 * F21 lifecycle adaptation, Copyright 2026 alltechdev.
 */
#ifndef F21_GSL_DEBUG_H
#define F21_GSL_DEBUG_H

void tpd_debug_set_time(void);
void tpd_enable_em_log(int enable);
int tpd_log_init(void);
void tpd_log_exit(void);
/* Record formatting is a process-context engineering API. The selected GSL
 * thread only calls set_time; no unproven coordinate producer is installed.
 */
void tpd_em_log_output(int raw_x, int raw_y, int cal_x, int cal_y, int p, int down);
void tpd_em_log_store(int raw_x, int raw_y, int cal_x, int cal_y, int p, int down);
void tpd_em_log_release(void);
void MET_touch(int raw_x, int raw_y, int cal_x, int cal_y, int p, int down);

#endif
