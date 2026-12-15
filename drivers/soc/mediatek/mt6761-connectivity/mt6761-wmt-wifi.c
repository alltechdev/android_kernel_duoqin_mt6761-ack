// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 4.19 reference 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/connectivity/wmt/common_main/core/
 * {wmt_ic_soc,wmt_core,wmt_func,wmt_lib}.c, platform/mt6761.c,
 * and connectivity/wlan/gen4m/os/linux/hif/axi/axi.c.
 */
#ifdef __KERNEL__
#include <crypto/sha2.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#endif
#include "mt6761-wmt-wifi.h"

/* F21 USA 6.1.3 WMT_SOC.cfg: co_clock_flag=1, bt_tssi_from_wifi=3,
 * bt_tssi_target=3776. No wifi_config, ePA, eLNA gain or antenna swap.
 * MT6761's OPT_COEX_EXT_ELNA_GAIN_P1_SUPPORT skips coex_table when that
 * flag is absent. CONFIG_MTK_CONN_LTE_IDC_SUPPORT selects LTE table 3.
 * Reject an unknown board configuration before issuing RF commands.
 */
static int wifi_check_config(struct device *dev)
{
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0xd1, 0xcf, 0xe3, 0xee, 0x8e, 0xa3, 0xb6, 0x59,
		0xe7, 0xff, 0x92, 0xb9, 0x2c, 0x6e, 0xba, 0xbb,
		0x8c, 0xb0, 0xde, 0x93, 0x9c, 0xab, 0xfe, 0x7f,
		0xa3, 0x2d, 0x94, 0x43, 0xb9, 0xea, 0x17, 0x62,
	};
	u8 digest[SHA256_DIGEST_SIZE];
	const struct firmware *fw;
	int ret;

	ret = request_firmware_direct(&fw, "WMT_SOC.cfg", dev);
	if (ret)
		return ret;
	sha256(fw->data, fw->size, digest);
	release_firmware(fw);
	return memcmp(digest, expected, sizeof(digest)) ? -ENOEXEC : 0;
}

void mt6761_wmt_wifi_init(struct mt6761_wmt_wifi *w, struct mt6761_wmt_link *link)
{
	memset(w, 0, sizeof(*w));
	mutex_init(&w->lifecycle);
	mutex_init(&w->rx);
	init_completion(&w->reply);
	w->link = link;
}

void mt6761_wmt_wifi_fault(struct mt6761_wmt_wifi *w, int error)
{
	mutex_lock(&w->rx);
	if (!w->fault)
		w->fault = error < 0 ? error : -EIO;
	if (w->opcode) {
		w->opcode = 0;
		complete(&w->reply);
	}
	mutex_unlock(&w->rx);
}

bool mt6761_wmt_wifi_packet(struct mt6761_wmt_wifi *w, u8 channel,
			    const u8 *data, unsigned int len)
{
	bool consumed = false;

	if (channel != MT6761_STP_WMT || len < 2)
		return false;
	mutex_lock(&w->rx);
	if (w->opcode && w->opcode == data[1]) {
		if (len < 5 || len > sizeof(w->event) || data[0] != 2 ||
		    get_unaligned_le16(data + 2) != len - 4) {
#ifdef __KERNEL__
			dev_err_ratelimited(w->link->power.res.dev,
					    "WMT opcode %#x invalid reply length %u\n",
					    w->opcode, len);
#endif
			w->fault = -EPROTO;
		} else {
			memcpy(w->event, data, len);
			w->size = len;
		}
		w->opcode = 0;
		consumed = true;
		complete(&w->reply);
	}
	mutex_unlock(&w->rx);
	return consumed;
}

static int wifi_command(struct mt6761_wmt_wifi *w, const u8 *cmd, unsigned int len)
{
	int ret;

	mutex_lock(&w->rx);
	if (w->fault) {
		ret = w->fault;
		goto out;
	}
	reinit_completion(&w->reply);
	w->opcode = cmd[1];
	mutex_unlock(&w->rx);

	ret = mt6761_stp_transport_send(w->link->transport, MT6761_STP_WMT, cmd, len);
	if (ret >= 0 && (unsigned int)ret == len)
		ret = wait_for_completion_timeout(&w->reply, msecs_to_jiffies(2000)) ?
			0 : -ETIMEDOUT;
	else if (ret >= 0 || ret == -EREMOTEIO)
		/* Only a complete negative firmware reply may return -EREMOTEIO. */
		ret = -EIO;

	mutex_lock(&w->rx);
	w->opcode = 0;
	if (w->fault)
		ret = w->fault;
	if (!ret && w->event[4])
		ret = -EREMOTEIO;
out:
	mutex_unlock(&w->rx);
	return ret;
}

static int wifi_expect(struct mt6761_wmt_wifi *w, const u8 *cmd, unsigned int len,
		       int echo)
{
	int ret = wifi_command(w, cmd, len);

	if (ret)
		return ret;
	if (echo < 0 ? w->size == 5 : w->size == 6 && w->event[5] == echo)
		return 0;
#ifdef __KERNEL__
	dev_err(w->link->power.res.dev, "WMT opcode %#x reply size %u expected echo %d match %d\n",
		cmd[1], (unsigned int)w->size, echo,
		echo >= 0 && w->size > 5 && w->event[5] == echo);
#endif
	return -EPROTO;
}

/* 02 14 [X+14] 00 03 [X] [BT bytes] [8] [Wi-Fi EMI offset] [Wi-Fi length].
 * Validate both nested lengths and the complete reservation range before
 * mapping. The AXI client has not yet claimed the Wi-Fi memory.
 */
static int wifi_backup(struct mt6761_wmt_wifi *w)
{
	const struct mt6761_consys_resources *r = &w->link->power.res;
	void __iomem *src;
	u32 offset, size;
	u16 bt;
	u8 *buf;

	if (w->size < 18 || w->event[5] != 3)
		return -EPROTO;
	bt = get_unaligned_le16(w->event + 6);
	if (!bt || w->size != 18U + bt || get_unaligned_le16(w->event + 8 + bt) != 8)
		return -EPROTO;
	offset = get_unaligned_le32(w->event + 10 + bt);
	size = get_unaligned_le32(w->event + 14 + bt);
	if (!offset || !size || offset >= r->emi_size || size >= r->emi_size - offset)
		return -ERANGE;
	buf = kvmalloc((size_t)size + bt, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	src = ioremap(r->emi_base + offset, size);
	if (!src) {
		kvfree(buf);
		return -ENOMEM;
	}
	memcpy(buf, w->event + 8, bt);
	memcpy_fromio(buf + bt, src, size);
	iounmap(src);
	w->backup = buf;
	w->bt_size = bt;
	w->wifi_offset = offset;
	w->wifi_size = size;
	return 0;
}

static bool wifi_link_ready(struct mt6761_wmt_wifi *w)
{
	/* Pairs with the release after mt6761_wmt_session_bootstrap(). */
	return smp_load_acquire(&w->link->negotiated) && w->link->power.ready &&
	       w->link->transport;
}

int mt6761_wmt_wifi_calibrate(struct mt6761_wmt_wifi *w)
{
	static const u8 lte[] = { 1, 0x10, 2, 0, 0x15, 1 };
	static const u8 tssi[] = { 1, 2, 4, 0, 0x10, 3, 0xc0, 0x0e };
	static const u8 start[] = { 1, 0x14, 1, 0, 1 };
	static const u8 backup[] = { 1, 0x14, 1, 0, 3 };
	/* wmt_launcher loads WMT_FM_COMM=2 at 0x4638 from offset 0x14f8
	 * and packs it into hifconf[7:4] at 0x4db0.
	 */
	static const u8 strap[] = { 1, 5, 2, 0, 2, 2 };
	int ret;

	mutex_lock(&w->lifecycle);
	if (!wifi_link_ready(w)) {
		ret = -EHOSTDOWN;
		goto out;
	}
	if (w->started) {
		ret = -EALREADY;
		goto out;
	}
	ret = wifi_check_config(w->link->power.res.dev);
	if (ret)
		goto out;
	w->started = true;
	usleep_range(5000, 5500);
	ret = wifi_expect(w, lte, sizeof(lte), -1);
	if (ret)
		goto out;
	ret = wifi_expect(w, tssi, sizeof(tssi), -1);
	if (ret)
		goto out;
	/* Both MT6761 PALDO hooks are compiled out. The shared power owner
	 * already holds VCN33_BT. VCN33_WIFI also feeds the IR transmitter.
	 */
	/* F21 firmware also returns 448 bytes after the calibration echo.
	 * Stock wmt_core_init_script_retry reads the six-byte prefix and
	 * exempts opcode 0x14 from its fixed comparison. Keep validating
	 * the complete WMT envelope, status and subcommand here. Backup
	 * data is requested separately with subcommand 3.
	 */
	ret = wifi_command(w, start, sizeof(start));
	if (!ret && ((w->size != 6 && w->size != 454) || w->event[5] != 1))
		ret = -EPROTO;
	if (ret)
		goto out;
	ret = wifi_command(w, backup, sizeof(backup));
	if (ret && ret != -EREMOTEIO)
		goto out;
	/* A complete negative backup reply or unusable backup data does not
	 * invalidate the calibration. A failed transport cannot continue.
	 */
	w->backup_error = ret ?: wifi_backup(w);
	ret = mt6761_consys_calibrated(&w->link->power);
	if (ret)
		goto out;
	ret = wifi_expect(w, strap, sizeof(strap), 2);
	if (!ret)
		w->calibrated = true;
out:
	mutex_unlock(&w->lifecycle);
	return ret;
}

/* WMT coexistence command 0x10 acknowledges with 02 10 01 00 00. */
int mt6761_wmt_wifi_idc(struct mt6761_wmt_wifi *w, const u8 *cmd, unsigned int len)
{
	int ret;

	if (len < 5 || cmd[0] != 1 || cmd[1] != 0x10 ||
	    get_unaligned_le16(cmd + 2) != len - 4)
		return -EINVAL;
	mutex_lock(&w->lifecycle);
	if (w->calibrated && (w->active || w->bt_active || w->gps_active) &&
	    wifi_link_ready(w))
		ret = wifi_expect(w, cmd, len, -1);
	else
		ret = -EHOSTDOWN;
	/* The acknowledgement has no transaction ID. After a timeout a
	 * late response cannot safely be attributed to a later command.
	 */
	if (ret == -ETIMEDOUT || ret == -EPROTO || ret == -EIO)
		mt6761_wmt_wifi_fault(w, ret);
	mutex_unlock(&w->lifecycle);
	return ret;
}

/* MT6761 wmt_core_func_ctrl_cmd replies have neither a sequence number
 * nor a client ID. Serialize GPS and Bluetooth with calibration and IDC.
 */
static int wmt_function_set(struct mt6761_wmt_wifi *w, u8 function, bool *active, bool on)
{
	const u8 cmd[] = { 1, 6, 2, 0, function, on };
	int ret;

	mutex_lock(&w->lifecycle);
	if (!w->calibrated || !wifi_link_ready(w)) {
		ret = -EHOSTDOWN;
		goto out;
	}
	mutex_lock(&w->rx);
	ret = w->fault;
	mutex_unlock(&w->rx);
	if (ret || *active == on)
		goto out;
	ret = wifi_expect(w, cmd, sizeof(cmd), -1);
	if (ret == -EREMOTEIO && w->size != 5)
		ret = -EPROTO;
	if (!ret)
		*active = on;
	else if (ret != -EREMOTEIO && ret != -EAGAIN)
		mt6761_wmt_wifi_fault(w, ret);
out:
	mutex_unlock(&w->lifecycle);
	return ret;
}

int mt6761_wmt_bt_set(struct mt6761_wmt_wifi *w, bool on)
{
	return wmt_function_set(w, 0, &w->bt_active, on);
}

/* Function 2 is WMTDRV_TYPE_GPS in the MediaTek 4.19 wmt_exp.h.
 * The platform owner handles VCN28 and the external LNA separately.
 */
int mt6761_wmt_gps_set(struct mt6761_wmt_wifi *w, bool on)
{
	return wmt_function_set(w, 2, &w->gps_active, on);
}

/* On this SoC wmt_func_wifi_on/off invoke the registered AXI probe and
 * remove callbacks. No WMT function-control packet is sent for Wi-Fi.
 */
int mt6761_wmt_wifi_set(struct mt6761_wmt_wifi *w, bool on,
			 int (*transition)(void *context, bool on), void *context)
{
	int ret = 0;

	mutex_lock(&w->lifecycle);
	if (on) {
		mutex_lock(&w->rx);
		ret = w->fault;
		mutex_unlock(&w->rx);
		if (ret)
			goto out;
		if (!w->calibrated || !wifi_link_ready(w)) {
			ret = -EHOSTDOWN;
			goto out;
		}
	}
	if (w->active == on)
		goto out;
	if (!transition) {
		ret = -ENODEV;
		goto out;
	}
	ret = transition(context, on);
	if (!ret)
		w->active = on;
out:
	mutex_unlock(&w->lifecycle);
	return ret;
}

void mt6761_wmt_wifi_release(struct mt6761_wmt_wifi *w)
{
	if (w->backup)
		kvfree_sensitive(w->backup, (size_t)w->bt_size + w->wifi_size);
	w->backup = NULL;
	memzero_explicit(w->event, sizeof(w->event));
	w->calibrated = false;
	w->bt_active = false;
	w->gps_active = false;
}
