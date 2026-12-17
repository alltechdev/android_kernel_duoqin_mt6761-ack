// SPDX-License-Identifier: GPL-2.0-only
/* Qin F21 Pro dual camera capture over the shared MT6761 CAMSV0 receiver. */
#include <dt-bindings/memory/mt6761-larb-port.h>
#include <linux/cacheflush.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/irq.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "f21-camera-mux.h"
#include "f21-camera-sv.h"
#include "f21-camera-frame.h"
#include "f21-camera-raw10.h"
#include "f21-capture.h"
#include "f21-camera-seq.h"
#include "f21-camera-modes.h"

struct f21_port {
	struct i2c_client *client;
	struct clk *tg;
	struct pinctrl_state *active;
	struct gpio_desc *pdn;
	struct gpio_desc *reset;
	int id;
};

struct f21_frame_slot {
	struct sg_table *table;
	struct device *dma_dev;
	bool cpu;
	void *page;
	dma_addr_t dma;
	size_t size;
};

struct f21_video_route {
	struct f21_camera *cam;
	bool rear;
	bool qualified;
};

struct f21_frame_stream {
	/* Cleared private storage, owned only while the same sensor is retained. */
	void *snapshot;
	size_t snapshot_size;
	struct f21_video_route route[2];
	struct f21_capture *peer;
	int settings_error;
	bool reserved;
	u64 cold_sequence;
	struct f21_frame_slot slot[2];
	u64 completed;
	u64 sequence;
	u64 acquire;
	u64 next_sof_ns;
	u32 next_sof;
	u32 latched;
	u32 edge;
	bool active;
	bool fast;
	bool rear;
};

struct f21_camera {
	struct f21_frame_stream frames;
	struct f21_capture *video;
	bool removing;
	bool sleeping;
	struct delayed_work standby_expiry;
	struct clk *standby_parent;
	struct f21_port *standby_port;
	u64 standby_deadline;
	int standby_release_error;
	struct mutex lock;
	struct device *dev;
	struct regmap *ana;
	void __iomem *sv;
	int sv_irq;
	bool irq_seen;
	void __iomem *seninf;
	void __iomem *seninf4;
	void __iomem *csi0b;
	void __iomem *csi2;
	struct pinctrl *pctl;
	struct pinctrl_state *idle;
	struct regulator_bulk_data rails[3];
	struct clk *source;
	struct f21_port port[2];
	struct f21_port *selected;
	bool two_pixels;
	bool timing;
	bool select_module;
	bool viewfinder;
	bool late_vf;
	bool stock_clock;
	bool early_module;
	bool set_packing;
	bool targets;
	bool capture;
	bool baseline[2];
	bool exposed;
	bool hold_power;
	dma_addr_t retained_dma;
	void *retained;
	size_t retained_size;
	bool active_done;
	u32 events;
	struct f21_sv_dest dest;
	struct device *dest_larb;
	u32 dest_addr, dest_capacity;
	unsigned int samples, busy, pending, other_set, mirror;
	bool fault;
};

static int f21_set(void *ctx, enum f21_control control, bool enable)
{
	struct f21_camera *cam = ctx;
	struct f21_port *port = cam->selected;
	struct regulator *rail;
	int ret;

	if (control < F21_PDN) {
		rail = cam->rails[control].consumer;
		return enable ? regulator_enable(rail) : regulator_disable(rail);
	}

	if (control == F21_MCLK) {
		ret = pinctrl_select_state(cam->pctl, enable ? port->active : cam->idle);
		if (ret && enable)
			pinctrl_select_state(cam->pctl, cam->idle);
	} else {
		struct gpio_desc *pin = control == F21_PDN ? port->pdn : port->reset;

		ret = gpiod_set_value_cansleep(pin, !enable);
		if (ret && enable)
			gpiod_set_value_cansleep(pin, 1);
	}
	if (ret)
		cam->fault = true;
	return ret;
}

static int f21_read_id(void *ctx)
{
	struct f21_camera *cam = ctx;
	struct f21_port *port = cam->selected;
	int ret, hi, lo;

	/* Both sensors expose a big-endian chip ID on register page zero. */
	ret = i2c_smbus_write_byte_data(port->client, 0xfd, 0);
	if (ret < 0)
		return ret;
	hi = i2c_smbus_read_byte_data(port->client, 0x02);
	if (hi < 0)
		return hi;
	lo = i2c_smbus_read_byte_data(port->client, 0x03);
	if (lo < 0)
		return lo;
	port->id = hi << 8 | lo;
	return port->id;
}

/* Sample page one in standby, before any receiver or stream enable. */
static int f21_exposure_probe(struct i2c_client *client, bool front)
{
	const u8 regs[] = {
		front ? 0x0e : 0x03, front ? 0x0f : 0x04,
		front ? 0x22 : 0x24,
		front ? 0x14 : 0x0e, front ? 0x15 : 0x0f,
	};
	u8 data[ARRAY_SIZE(regs)];
	unsigned int i;
	int ret, restore;

	ret = i2c_smbus_write_byte_data(client, 0xfd, 1);
	for (i = 0; !ret && i < ARRAY_SIZE(regs); i++) {
		ret = i2c_smbus_read_byte_data(client, regs[i]);
		if (ret < 0)
			break;
		data[i] = ret;
		ret = 0;
	}
	if (front) {
		restore = i2c_smbus_write_byte_data(client, 0xfd, 3);
		if (restore < 0)
			return restore;
	}
	if (ret < 0)
		return ret;

	/* The last pair is front blanking or rear frame length. */
	dev_dbg(&client->dev, "standby-ae front=%u shutter=%02x%02x gain=%02x timing=%02x%02x\n",
		 front, data[0], data[1], data[2], data[3], data[4]);
	return 0;
}

static int f21_init_standby(struct f21_port *port)
{
	bool front = port->id == f21_front.id;
	const struct f21_reg *seq = front ? ov02b10_init : sp5508_init;
	unsigned int count = front ? ARRAY_SIZE(ov02b10_init) : ARRAY_SIZE(sp5508_init);
	struct i2c_client *client = port->client;
	int ret, stream, hi, lo;
	unsigned int i;

	for (i = 0; i < count; i++) {
		ret = i2c_smbus_write_byte_data(client, seq[i].addr, seq[i].value);
		if (ret < 0)
			return ret;
	}
	ret = f21_exposure_probe(client, front);
	if (ret < 0)
		return ret;
	stream = i2c_smbus_read_byte_data(client, front ? 0xc2 : 0xa0);
	if (stream < 0)
		return stream;
	if (stream & BIT(0))
		return -EBUSY;
	hi = i2c_smbus_read_byte_data(client, front ? 0x97 : 0x8e);
	if (hi < 0)
		return hi;
	lo = i2c_smbus_read_byte_data(client, front ? 0x98 : 0x8f);
	if (lo < 0)
		return lo;
	dev_dbg(&client->dev, "standby id=%04x writes=%u control=%02x pair=%02x%02x\n",
		 port->id, count, stream, hi, lo);
	return 0;
}

static int f21_standby_id(void *ctx)
{
	struct f21_camera *cam = ctx;
	struct f21_port *port = cam->selected;
	int id, ret;

	id = f21_read_id(cam);
	if (id < 0)
		return id;
	if (id != (port == &cam->port[0] ? f21_rear.id : f21_front.id))
		return -ENODEV;
	ret = f21_init_standby(port);
	return ret ?: id;
}

static void f21_delay(unsigned int ms)
{
	fsleep(ms * 1000);
}

static const struct f21_sensor_ops f21_ops = {
	.set = f21_set,
	.wait_ms = f21_delay,
	.read_id = f21_read_id,
};

static void __iomem *f21_rx_addr(struct f21_camera *cam, bool analog, u32 addr)
{
	u32 bank = addr >> 12;
	u32 reg = addr & 0xfff;

	if (addr & 3)
		return NULL;
	if (!analog) {
		if (!bank)
			return cam->seninf + reg;
		if (bank == 4)
			return cam->seninf4 + reg;
	} else {
		if (bank == 1)
			return cam->csi0b + reg;
		if (bank == 4 || bank == 5)
			return cam->csi2 + (addr - 0x4000);
	}
	return NULL;
}

static int f21_rx_read(void *ctx, u32 addr, u32 *value)
{
	struct f21_camera *cam = ctx;
	void __iomem *p;

	if (addr < 0x1000)
		return regmap_read(cam->ana, addr, value);
	p = f21_rx_addr(cam, true, addr);
	if (!p)
		return -EINVAL;
	*value = readl(p);
	return 0;
}

static int f21_rx_update(void *ctx, bool analog, u32 addr, u32 mask, u32 bits)
{
	struct f21_camera *cam = ctx;
	void __iomem *p;

	if (analog && addr < 0x1000)
		return regmap_write_bits(cam->ana, addr, mask, bits);
	p = f21_rx_addr(cam, analog, addr);
	if (!p)
		return -EINVAL;
	if (mask != U32_MAX)
		bits = (readl(p) & ~mask) | (bits & mask);
	writel(bits, p);
	return 0;
}

static void f21_rx_delay(unsigned int usec)
{
	fsleep(usec);
}

static int f21_rx_trim(struct device *dev, bool rear, u32 words[4])
{
	struct nvmem_cell *cell;
	__le32 *data;
	size_t len;

	cell = nvmem_cell_get(dev, rear ? "rear" : "front");
	if (IS_ERR(cell))
		return PTR_ERR(cell);
	data = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(data))
		return PTR_ERR(data);
	if (len == 8) {
		words[rear ? 2 : 0] = le32_to_cpu(data[0]);
		words[rear ? 3 : 1] = le32_to_cpu(data[1]);
	}
	kfree_sensitive(data);
	return len == 8 ? 0 : -EINVAL;
}

/* The F21 HAL checks 0xa1c for changes before and after clearing IRQ status at 0xa14. */
/*
 * MT6761 smi_reg.h and smi_conf_dbg.h list LARB_STAT and OSTD_MON_PORT.
 * Stock ISP_TOP_CTRL::_enable reads +0x20c alongside BASE. Observe it
 * without assuming whether it is an offset, shadow or high address.
 * These samples describe the output-disabled baseline, not DMA completion.
 */
static int f21_sv_observe(struct f21_camera *cam)
{
	struct regmap *map = dev_get_regmap(cam->dest_larb, NULL);
	unsigned int port = MTK_M4U_TO_PORT(M4U_PORT_CAM_IMGO_S);
	u32 busy, pending, other;
	int ret;

	if (!map)
		return -ENODEV;
	if (cam->samples >= 20)
		return -EOVERFLOW;
	ret = regmap_read(map, 0, &busy);
	if (ret)
		return ret;
	ret = regmap_read(map, 0x280 + 4 * port, &pending);
	if (ret)
		return ret;
	other = readl(cam->sv + 0x20c);
	if (busy == U32_MAX || pending == U32_MAX || other == U32_MAX)
		return -EIO;
	/* Bits 0-1 bracket programming. 2-15 cover timing and drain.
	 * Bits 16-19 bracket reset, disconnect and clock shutdown.
	 */
	if (busy)
		cam->busy |= BIT(cam->samples);
	if (pending)
		cam->pending |= BIT(cam->samples);
	if (other)
		cam->other_set |= BIT(cam->samples);
	if (other && other == cam->dest_addr)
		cam->mirror |= BIT(cam->samples);
	cam->samples++;
	/* No new activity once the checked reset has finished. */
	if (cam->exposed && cam->samples > 16 && (busy || pending || other))
		return -EIO;
	return 0;
}

/* No port activity, address change or pending request at either boundary. */
static int f21_sv_quiet(struct f21_camera *cam)
{
	struct regmap *map = dev_get_regmap(cam->dest_larb, NULL);
	unsigned int port = MTK_M4U_TO_PORT(M4U_PORT_CAM_IMGO_S);
	u32 active, pending;
	unsigned int i, consecutive = 0;
	int ret;

	if (!map)
		return -ENODEV;
	for (i = 0; i < 40; i++) {
		/* Keep four full 1 ms waits. After any activity retain
		 * the original retry cadence for the rest of this check.
		 */
		if (cam->frames.active && cam->frames.fast && i == consecutive)
			usleep_range(1000, 1050);
		else
			fsleep(1000);
		ret = regmap_read(map, 0, &active);
		if (!ret)
			ret = regmap_read(map, 0x280 + 4 * port, &pending);
		if (ret)
			return ret;
		if (active == U32_MAX || pending == U32_MAX ||
		    readl(cam->sv + 0x20c) || !f21_sv_matches(cam->sv, &cam->dest))
			return -EIO;
		if (cam->exposed && cam->samples >= 16 && (active || pending))
			return -EIO;
		if (active || pending)
			consecutive = 0;
		else if (++consecutive == 4)
			return 0;
	}
	return -EBUSY;
}

/* Never reread interrupt status or expose buffer addresses here. */
static void f21_sv_snapshot(struct f21_camera *cam, const char *step, int result)
{
	void __iomem *sv = cam->sv;

	if (!cam->set_packing || cam->two_pixels ||
	    (!cam->capture && cam->selected != &cam->port[1]))
		return;
	dev_dbg(cam->dev, "sv0-phase output=%u step=%s rc=%d en=%x irq=%x sw=%x vf=%x mode=%x fmt=%x clk=%x pak=%x tg=%x fbc=%x match=%u offset_set=%u\n",
		 cam->capture, step, result, readl(sv), readl(sv + 8), readl(sv + 0x10),
		 readl(sv + 0x414), readl(sv + 0x410), readl(sv + 4),
		 readl(sv + F21_SV_CLK_EN), readl(sv + F21_SV_PAK),
		 readl(sv + 0x44c), readl(sv + 0x1c),
		 f21_sv_matches(sv, &cam->dest), !!readl(sv + 0x20c));
}

/*
 * Compare packed input with and without IMGO. The MT6761 ISP
 * reports TG_INTER_ST[23:16] on SOF and DONE. Sample that field and
 * IMGO_S pending requests inside the existing stream interval. Neither
 * signal proves a full frame. Leave interrupt status to f21_rx_sample().
 */
static void f21_sv_stream_wait(struct f21_camera *cam, unsigned int index)
{
	unsigned int port = MTK_M4U_TO_PORT(M4U_PORT_CAM_IMGO_S);
	unsigned int n = 0, pending = 0, changes = 0, nonzero = 0;
	unsigned int first = 0, last = 0, edges = 0, prev = 0;
	u32 size_first = 0, size_last = 0, size_changes = 0, size_nonzero = 0;
	struct regmap *map;
	ktime_t deadline;
	s64 left;
	int err = 0;

	if (!cam->set_packing || cam->two_pixels ||
	    (!cam->capture && cam->selected != &cam->port[1])) {
		fsleep(37000);
		return;
	}

	deadline = ktime_add_us(ktime_get(), 37000);
	map = dev_get_regmap(cam->dest_larb, NULL);
	if (!map)
		err = -ENODEV;
	while (!err && n < 74 && ktime_before(ktime_get(), deadline)) {
		u32 state = readl(cam->sv + 0x44c);
		/* Stock TG2_FRMSIZE_ST is at +0xc48. SV0 TG is 0x800 lower. */
		u32 size = readl(cam->sv + 0x448);
		u32 frame = (state >> 16) & 0xff;
		u32 outstanding;

		err = regmap_read(map, 0x280 + 4 * port, &outstanding);
		if (err)
			break;
		if (state == U32_MAX || size == U32_MAX || outstanding == U32_MAX) {
			err = -EIO;
			break;
		}
		if (n) {
			changes += frame != last;
			size_changes += size != size_last;
			edges += !!((state ^ prev) & BIT(2));
		} else {
			first = frame;
			size_first = size;
		}
		size_last = size;
		size_nonzero += !!size;
		last = frame;
		prev = state;
		nonzero += !!frame;
		pending += !!outstanding;
		n++;
		fsleep(500);
	}
	left = ktime_us_delta(deadline, ktime_get());
	if (left > 0)
		fsleep(left);
	dev_dbg(cam->dev, "sv0-progress output=%u i=%u n=%u first=%u last=%u changes=%u "
		 "nonzero=%u bit2_edges=%u pending=%u err=%d "
		 "size_first=%08x size_last=%08x size_changes=%u size_nonzero=%u\n",
		 cam->capture, index, n, first, last, changes, nonzero, edges, pending, err,
		 size_first, size_last, size_changes, size_nonzero);
}

/*
 * Hold the dedicated SPI disabled while polling the peripheral status latch.
 * Only the sensor samples read INT, which the MT6761 ISP handler reads once.
 * Never access the gated CAM bank from an unexpected interrupt.
 */
static irqreturn_t f21_sv_unexpected_irq(int irq, void *data)
{
	struct f21_camera *cam = data;

	WRITE_ONCE(cam->irq_seen, true);
	disable_irq_nosync(irq);
	return IRQ_HANDLED;
}

static bool f21_sv_irq_isolated(struct f21_camera *cam)
{
	bool masked;

	return cam->sv_irq > 0 &&
	       !irq_get_irqchip_state(cam->sv_irq, IRQCHIP_STATE_MASKED, &masked) &&
	       masked && !READ_ONCE(cam->irq_seen);
}

static int f21_sv_events_start(struct f21_camera *cam, bool *armed)
{
	if (!cam->capture || !cam->exposed || !f21_sv_irq_isolated(cam) ||
	    readl(cam->sv + 8))
		return -EBUSY;
	*armed = true;
	writel(F21_SV_FRAME_EVENTS, cam->sv + 8);
	return readl(cam->sv + 8) == F21_SV_FRAME_EVENTS ? 0 : -EIO;
}

static int f21_sv_events_stop(struct f21_camera *cam)
{
	u32 enabled = readl(cam->sv + 8);

	/* Also restore the zero mask on failed enable or stream startup. */
	writel(0, cam->sv + 8);
	if (readl(cam->sv + 8) || enabled != F21_SV_FRAME_EVENTS ||
	    !f21_sv_irq_isolated(cam))
		return -EIO;
	return 0;
}

#include "f21-camera-fast.h"

static int f21_rx_sample(struct f21_camera *cam, void __iomem *base, unsigned int n,
			 struct f21_sv *recover)
{
	struct f21_port *port = cam->selected;

	dev_dbg(&port->client->dev,
		 "rx id=%04x n=%u ctrl=%08x a10=%08x a14=%08x packet=%08x muxirq=%08x size=%08x "
		 "debug=%08x debug2=%08x debug3=%08x\n",
		 port->id, n, readl(base + 0xa00), readl(base + 0xa10),
		 readl(base + 0xa14), readl(base + 0xa1c),
		 readl(cam->seninf + 0xd08), readl(cam->seninf + 0xd0c),
		 readl(cam->seninf + 0xd10), readl(cam->seninf + 0xd14),
		 readl(cam->seninf + 0xd18));
	if (!n || n == 7 || n == 9)
		f21_sv_snapshot(cam, !n ? "before" : n == 7 ? "stream" : "standby", 0);
	if (cam->timing) {
		/* MT6761 ISP_Irq_CAMSV reads INT once. Reject stale events. */
		u32 state = readl(cam->sv + 0x44c);
		u32 status = readl(cam->sv + 0xc);

		if (cam->capture) {
			if (cam->frames.fast && n >= 2 && n <= 7) {
				/* A newer event or TG transition cancels the handoff. */
				if (n == 4 && cam->frames.next_sof &&
				    (status || !f21_fast_same_start(cam, state)))
					cam->frames.next_sof = 0;
				status |= cam->frames.latched;
				cam->frames.latched = 0;
				if ((status & ~F21_SV_FRAME_EVENTS) || state == U32_MAX)
					return -EIO;
			}
			cam->events |= status;
			if ((status & 0xb0070) || (n < 2 && status) ||
			    readl(cam->sv + 8) != (n < 8 ? F21_SV_FRAME_EVENTS : 0))
				return -EIO;
		}

		dev_dbg(&port->client->dev, "rx-tg id=%04x n=%u state=%08x status=%08x\n",
			 port->id, n, state, status);
	}
	if (cam->early_module) {
		u32 packing = readl(cam->sv + F21_SV_PAK);

		dev_dbg(&port->client->dev, "rx-pak id=%04x n=%u value=%08x\n",
			 port->id, n, packing);
		if (cam->set_packing &&
		    (!f21_sv_matches(cam->sv, &cam->dest) || f21_sv_observe(cam)))
			return -EIO;
		if (packing != (cam->set_packing ? f21_sv_pak_value(cam->capture) : 0))
			return -EIO;
	}
	if (cam->stock_clock && readl(cam->sv + F21_SV_CLK_EN) != F21_SV_CLK_STOCK)
		return -EIO;
	if (cam->capture && n < 8) {
		if (readl(cam->sv) != F21_SV_PACKED_IMGO ||
		    readl(cam->sv + 0x414) != 0x1001 || readl(cam->sv + 0x20c))
			return -EIO;
		return 0;
	}
	if (recover)
		return f21_sv_capture_state(recover, &cam->dest, F21_SV_STOPPED) ? 0 : -EIO;
	if (cam->viewfinder && !f21_sv_output_off(cam->sv, cam->stock_clock ? n < 8 :
							!cam->late_vf || n > 2))
		return -EIO;
	return 0;
}

/* Restore IRQ configuration at 0xa10. Never replay W1C status at 0xa14. */
static const u16 f21_rx_regs[] = {
	0x200, 0x204, 0x824, 0xa0c, 0xa08, 0xa00, 0xa40,
	0xa74, 0xae8, 0xb20, 0xa20, 0xa18, 0xb10, 0xa10,
};

static int f21_rx_restore(void __iomem *base, void __iomem *top,
			  const u32 *saved, u32 original)
{
	unsigned int i;

	for (i = ARRAY_SIZE(f21_rx_regs); i; i--)
		writel(saved[i - 1], base + f21_rx_regs[i - 1]);
	writel(original, top);
	if (readl(top) != original)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(f21_rx_regs); i++)
		if (readl(base + f21_rx_regs[i]) != saved[i])
			return -EIO;
	return 0;
}

static int f21_sv_check_reset(struct device *dev, struct f21_sv *sv, int id, u32 state)
{
	u32 ack;
	int ret = f21_sv_reset_checked(sv, state, &ack);

	dev_dbg(dev, "rx-reset id=%04x before=%08x ack=%08x after=%08x ctl=%08x clk=%08x result=%d\n",
		 id, state, ack, readl(sv->regs + 0x44c), readl(sv->regs + 0x10),
		 readl(sv->regs + F21_SV_CLK_EN), ret);
	return ret;
}

static int f21_sv_translation(struct device *larb);

/* Called after two VF-off, mode-off and sensor standby samples each. */
static int f21_sv_recover(struct f21_camera *cam, struct f21_sv *sv)
{
	u32 ack = 0;
	int ret;

	if (cam->samples != 16 || cam->other_set ||
	    ((cam->busy | cam->pending) & GENMASK(15, 10)))
		ret = -EBUSY;
	else
		ret = f21_sv_quiet(cam);
	if (!ret)
		ret = f21_sv_translation(cam->dest_larb);
	if (!ret)
		ret = f21_sv_capture_reset(sv, &cam->dest, &ack);
	if (!ret)
		ret = f21_sv_quiet(cam);
	if (!ret)
		ret = f21_sv_translation(cam->dest_larb);
	if (!ret && !f21_sv_capture_state(sv, &cam->dest, F21_SV_RESET))
		ret = -EIO;
	dev_dbg(cam->dev, "sv0-reset ack=%x ctl=%x tg=%x result=%d\n",
		 ack, readl(cam->sv + 0x10), readl(cam->sv + 0x44c), ret);
	if (!ret)
		sv->imgo_attempted = false;
	return ret;
}

/* Page one is already selected. No page changes with the sensor streaming. */
static int f21_manual_verify(struct i2c_client *client, bool rear,
			     const struct f21_settings *settings)
{
	const u8 regs[] = {
		rear ? 0x03 : 0x0e, rear ? 0x04 : 0x0f, rear ? 0x24 : 0x22,
		rear ? 0x0e : 0x14, rear ? 0x0f : 0x15,
	};
	u8 data[ARRAY_SIZE(regs)];
	unsigned int lines, timing, i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = i2c_smbus_read_byte_data(client, regs[i]);
		if (ret < 0)
			return ret;
		data[i] = ret;
	}
	lines = data[0] << 8 | data[1];
	timing = data[3] << 8 | data[4];
	ret = lines == settings->lines && data[2] == settings->gain &&
	      timing == (rear ? 1994 : 1) ? 0 : -EIO;
	dev_dbg(&client->dev, "manual-ae rear=%u requested=%u/%u lines=%u gain=%u timing=%u result=%d\n",
		 rear, settings->lines, settings->gain, lines, data[2], timing, ret);
	return ret;
}

static int f21_front_latched(struct i2c_client *client, const struct f21_settings *settings)
{
	int ret, restore;

	/* OV02B10 reads the previous gain in standby before its first frame.
	 * Change pages only after confirmed stream-off and restore page three.
	 */
	ret = i2c_smbus_write_byte_data(client, 0xfd, 1);
	if (!ret)
		ret = f21_manual_verify(client, false, settings);
	restore = i2c_smbus_write_byte_data(client, 0xfd, 3);
	return restore ?: ret;
}

/*
 * Reapply the pinned 4.19 setter order after every power cycle. Preserve
 * OV02B10 preview blanking of one line. SP5508 requires explicit frame
 * length and may report stale shutter and timing until it streams.
 */
static int f21_manual_apply(struct i2c_client *client, bool rear,
			    const struct f21_settings *settings)
{
	const struct f21_reg latch = rear ? (struct f21_reg){ 0x01, 0x01 } :
					   (struct f21_reg){ 0xfe, 0x02 };
	const struct f21_reg seq[] = {
		{ 0xfd, 1 }, { 0x0e, 0x07 }, { 0x0f, 0xca },
		{ 0xfd, 1 }, { rear ? 0x03 : 0x0e, settings->lines >> 8 },
		{ rear ? 0x04 : 0x0f, settings->lines & 0xff }, latch,
		{ 0xfd, 1 }, { rear ? 0x24 : 0x22, settings->gain }, latch,
	};
	unsigned int i;
	int ret, restore;

	if ((settings->lines & 1) || settings->lines < (rear ? 8 : 4) ||
	    settings->lines > (rear ? 1982 : 1212) || settings->gain < 16 ||
	    settings->gain > (rear ? 248 : 240))
		return -ERANGE;
	for (i = rear ? 0 : 3; i < ARRAY_SIZE(seq); i++) {
		ret = i2c_smbus_write_byte_data(client, seq[i].addr, seq[i].value);
		if (ret)
			break;
	}
	if (!rear) {
		restore = i2c_smbus_write_byte_data(client, 0xfd, 3);
		if (restore)
			return restore;
	}
	if (ret)
		return ret;
	ret = i2c_smbus_read_byte_data(client, rear ? 0xa0 : 0xc2);
	return ret < 0 ? ret : (ret & 1) ? -EBUSY : 0;
}


/* All ownership transitions run under cam->lock. A parent pointer records
 * exactly one complete sensor power sequence and the matching TG vote.
 * The receiver and all its DMA state must still shut down every frame.
 */
#define F21_STANDBY_IDLE_MS 80U

static bool f21_standby_owner(struct f21_camera *cam, unsigned int index)
{
	struct f21_frame_stream *s = &cam->frames;
	struct f21_video_route *route = &s->route[index];

	return !cam->removing && !cam->sleeping && cam->video && s->peer &&
	       s->active && s->reserved && index == !s->rear && route->rear == s->rear &&
	       route->cam == cam && route->qualified && cam->baseline[index] &&
	       !cam->fault && !cam->hold_power && !cam->exposed && !cam->retained &&
	       !cam->dest.attempted && cam->capture && !cam->two_pixels && !cam->targets;
}

static int f21_standby_release(struct f21_camera *cam)
{
	struct f21_port *port = cam->standby_port;
	const struct f21_sensor *sensor = port == &cam->port[0] ? &f21_rear : &f21_front;
	struct clk *parent = cam->standby_parent;
	unsigned int i;
	int ret, err;

	kvfree(cam->frames.snapshot);
	cam->frames.snapshot = NULL;
	cam->frames.snapshot_size = 0;
	if (!parent)
		return cam->standby_release_error;
	cam->standby_parent = NULL;
	cam->standby_port = NULL;
	cam->standby_deadline = 0;
	cancel_delayed_work(&cam->standby_expiry);
	/* Never drop a vote on the peer pins, even on an ownership error. */
	cam->selected = port;
	ret = f21_release_steps(sensor, &f21_ops, cam, ARRAY_SIZE(sensor->steps));
	clk_disable_unprepare(port->tg);
	err = clk_set_parent(port->tg, parent);
	ret = ret ?: err;
	for (i = 0; i < ARRAY_SIZE(cam->rails); i++) {
		err = regulator_is_enabled(cam->rails[i].consumer);
		if (err && !ret)
			ret = err < 0 ? err : -EBUSY;
	}
	if (ret) {
		cam->fault = true;
		cam->standby_release_error = ret;
		dev_err(cam->dev, "sensor standby cleanup failed: %d\n", ret);
	}
	return ret;
}

static int f21_standby_ready(struct f21_camera *cam)
{
	bool rear = cam->frames.rear;
	struct f21_port *port = &cam->port[!rear];
	unsigned long rate;
	unsigned int i;

	if (!cam->standby_parent || cam->standby_port != port ||
	    !f21_standby_owner(cam, !rear) || cam->selected != port ||
	    port->id != (rear ? f21_rear.id : f21_front.id) ||
	    !clk_is_match(clk_get_parent(port->tg), cam->source))
		return -EIO;
	rate = clk_get_rate(port->tg);
	if (rate < 23997600 || rate > 24002400)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(cam->rails); i++)
		if (regulator_is_enabled(cam->rails[i].consumer) != 1)
			return -EIO;
	return i2c_smbus_read_byte_data(port->client, rear ? 0xa0 : 0xc2) ? -EIO : 0;
}

/* The ID read selects page zero. Always return to the selected stream page. */
static int f21_standby_restart_id(struct f21_camera *cam)
{
	bool rear = cam->frames.rear;
	struct i2c_client *client = cam->port[!rear].client;
	int id, restore;

	if (f21_standby_ready(cam))
		return -EIO;
	id = f21_read_id(cam);
	restore = i2c_smbus_write_byte_data(client, 0xfd, rear ? 1 : 3);
	if (restore)
		return restore;
	if (id != (rear ? f21_rear.id : f21_front.id))
		return id < 0 ? id : -ENODEV;
	if (i2c_smbus_read_byte_data(client, rear ? 0xa0 : 0xc2) ||
	    i2c_smbus_read_byte_data(client, rear ? 0x8e : 0x97) != (rear ? 0x0a : 0x6c) ||
	    i2c_smbus_read_byte_data(client, rear ? 0x8f : 0x98) != (rear ? 0x20 : 0x60))
		return -EIO;
	return id;
}

static void f21_standby_expire(struct work_struct *work)
{
	struct f21_camera *cam = container_of(to_delayed_work(work), struct f21_camera,
					      standby_expiry);

	guard(mutex)(&cam->lock);
	/* A previous timer may have waited on the mutex across a new hold. */
	if (cam->standby_parent && ktime_get_ns() >= cam->standby_deadline)
		f21_standby_release(cam);
}

static void f21_standby_arm(struct f21_camera *cam)
{
	cam->standby_deadline = ktime_get_ns() + F21_STANDBY_IDLE_MS * NSEC_PER_MSEC;
	mod_delayed_work(system_wq, &cam->standby_expiry,
			 msecs_to_jiffies(F21_STANDBY_IDLE_MS) + 1);
}

static int f21_receive_id(void *ctx)
{
	struct f21_camera *cam = ctx;
	struct f21_port *port = cam->selected;
	struct i2c_client *client = port->client;
	bool rear = port == &cam->port[0];
	void __iomem *base = rear ? cam->seninf4 : cam->seninf;
	void __iomem *top = cam->seninf + (rear ? 0x24 : 0x1c);
	u32 original, saved[ARRAY_SIZE(f21_rx_regs)];
	u32 sel, ctrl, ext;
	bool mux = false, stopped = false, stream_attempted = false;
	bool recover = false, events_armed = false;
	struct f21_sv sv = {
		.regs = cam->sv, .route = cam->seninf + 0x10, .power_on_pattern = true,
		.early_module = cam->early_module,
		.set_packing = cam->set_packing,
		.capture_raw10 = cam->capture,
		.warm = cam->frames.active && cam->frames.fast,
	};
	const struct f21_csi_io bus = {
		.ctx = cam, .update = f21_rx_update, .read = f21_rx_read, .wait = f21_rx_delay,
	};
	struct f21_phy_session session = { .bus = &bus };
	const struct f21_csi_io phy = {
		.ctx = &session, .update = f21_phy_save_update, .wait = f21_rx_delay,
	};
	u32 words[4] = {}, status;
	int ret, id, stop, off, down, restore, poll = -EAGAIN;
	u8 reg = rear ? 0xa0 : 0xc2;
	unsigned int i;

	struct f21_settings settings;
	bool manual = cam->video && cam->frames.active;

	id = cam->standby_parent ? f21_standby_restart_id(cam) : f21_standby_id(ctx);
	if (id < 0)
		return id;
	/* Do not change the output-off control pass or non-VB2 diagnostics. */
	if (manual) {
		struct f21_frame_stream *s = &cam->frames;
		struct f21_capture *video = rear && s->peer ? s->peer : cam->video;

		if (!cam->capture || s->rear != rear)
			return -EINVAL;
		ret = f21_capture_settings(video, rear, &settings);
		if (ret)
			return ret;
		ret = f21_manual_apply(client, rear, &settings);
		if (ret)
			return ret;
		s->settings_error = -ENODATA;
	}
	dev_dbg(&client->dev, "rx-idle id=%04x input=%08x lanes=%08x top=%08x\n",
		 id, readl(base + 0x200), readl(base + 0xa00), readl(top));
	if ((readl(base + 0x200) & 1) || (readl(base + 0xa00) & 0x1f))
		return -EBUSY;
	/* Common bias is shared. Check all wired banks, not just this pair. */
	for (i = 0; i < 4; i++) {
		ret = f21_rx_read(cam, (i < 2 ? i : i + 2) * 0x1000, &status);
		if (ret)
			return ret;
		if (status & 12) {
			dev_dbg(&client->dev, "rx-busy bank=%u active=%x\n", i, status & 12);
			return -EBUSY;
		}
	}
	sel = readl(cam->seninf + 8);
	ctrl = readl(cam->seninf + 0xd00);
	ext = readl(cam->seninf + 0xd3c);
	if (sel == U32_MAX || ext == U32_MAX || (ctrl & (BIT(31) | 3)))
		return -EBUSY;
	original = readl(top);
	if (original & BIT(31))
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(f21_rx_regs); i++)
		saved[i] = readl(base + f21_rx_regs[i]);
	ret = f21_rx_trim(cam->dev, rear, words);
	if (ret)
		return ret;
	ret = f21_seninf_input(&bus, rear, true);
	if (!ret)
		ret = f21_phy_start(&phy, rear, words);
	memzero_explicit(words, sizeof(words));
	if (!ret) {
		poll = f21_phy_poll(&bus, rear);
		ret = poll;
	}
	if (!ret)
		ret = f21_seninf_lanes(&bus, rear);
	if (!ret) {
		u32 expected = 0xa6df8000U | (cam->two_pixels ? BIT(8) : 0);

		mux = true;
		ret = f21_mux_raw(&bus, rear, cam->two_pixels);
		if (!ret && ((readl(cam->seninf + 8) & 15) != (rear ? 4 : 0) ||
			     (readl(cam->seninf + 0xd00) & 0xbffff703U) != expected ||
			     (readl(cam->seninf + 0xd3c) & 0x113) != 0x101))
			ret = -EIO;
	}
	if (!ret && cam->timing) {
		if (cam->stock_clock) {
			ret = f21_sv_clock_start(&sv);
			dev_dbg(&client->dev, "rx-clk id=%04x old=%08x clk=%08x pak=%08x result=%d\n",
				 id, sv.clock_saved, readl(cam->sv + F21_SV_CLK_EN), sv.packing, ret);
			if (!ret) {
				ret = f21_sv_check_reset(&client->dev, &sv, id, 0x102);
				if (ret)
					cam->fault = true;
			}
		}
		if (!ret && cam->set_packing) {
			if (!cam->dest_larb)
				ret = -EINVAL;
			else
				ret = f21_sv_translation(cam->dest_larb);
			if (!ret)
				ret = f21_sv_observe(cam);
			if (!ret)
				ret = f21_sv_program(&sv, &cam->dest, cam->dest_addr,
						     cam->dest_capacity, rear);
			if (!ret)
				ret = f21_sv_observe(cam);
			if (!ret && !f21_sv_matches(cam->sv, &cam->dest))
				ret = -EIO;
		}
		if (!ret)
			ret = f21_sv_begin(&sv, rear, cam->two_pixels);
		if (!ret && cam->select_module) {
			if (cam->early_module)
				dev_dbg(&client->dev, "rx-order id=%04x module-first=%u\n",
					 id, sv.module_attempted);
			else
				ret = f21_sv_select(&sv);
			dev_dbg(&client->dev, "rx-module id=%04x en=%08x result=%d\n",
				 id, readl(cam->sv), ret);
		}
		if (!ret && cam->capture) {
			if (cam->two_pixels || !cam->baseline[rear ? 0 : 1] ||
			    !f21_sv_irq_isolated(cam) ||
			    cam->samples != 2 ||
			    cam->busy || cam->pending || cam->other_set)
				ret = -EBUSY;
			if (!ret)
				ret = f21_sv_quiet(cam);
			if (!ret)
				ret = f21_sv_translation(cam->dest_larb);
			if (!ret)
				ret = f21_sv_imgo_start(&sv, &cam->dest);
			cam->exposed = sv.imgo_attempted;
			cam->hold_power = cam->exposed;
			dev_dbg(cam->dev, "sv0-start attempted=%u result=%d\n",
				 sv.imgo_attempted, ret);
		} else if (!ret && cam->viewfinder && !cam->late_vf) {
			ret = f21_sv_viewfinder(&sv);
			dev_dbg(&client->dev, "rx-vf id=%04x value=%08x result=%d\n",
				 id, readl(cam->sv + 0x414), ret);
		}
		if (ret)
			dev_dbg(&client->dev,
				 "rx-tg-begin id=%04x result=%d touched=%u fields=%u en=%08x irq=%08x mode=%08x vf=%08x\n",
				 id, ret, sv.touched, sv.attempted, readl(sv.regs),
				 readl(sv.regs + 8), readl(sv.regs + 0x410),
				 readl(sv.regs + 0x414));
	}
	if (!ret && cam->capture)
		ret = f21_sv_events_start(cam, &events_armed);
	if (!ret) {
		ret = f21_rx_sample(cam, base, 0, NULL);
		if (!ret) {
			if (cam->frames.fast)
				ret = f21_fast_armed(cam);
			else
				fsleep(50000);
			if (!ret)
				ret = f21_rx_sample(cam, base, 1, NULL);
			if (!ret && cam->frames.fast &&
			    (cam->busy || cam->pending || cam->other_set || cam->mirror))
				ret = -EIO;
		}
	}
	if (!ret) {
		writel(U32_MAX, base + 0xa14);
		stream_attempted = true;
		cam->dest.streaming = cam->capture;
		ret = i2c_smbus_write_byte_data(client, reg, 1);
		if (!ret) {
			for (i = 2; i <= 7; i++) {
				if (cam->frames.fast)
					ret = f21_fast_window(cam, i);
				else
					f21_sv_stream_wait(cam, i);
				if (!ret)
					ret = f21_rx_sample(cam, base, i, NULL);
				if (ret)
					break;
				/* Compare VF before stream-on with VF after one active sample. */
				if (i == 2 && cam->late_vf) {
					ret = f21_sv_viewfinder(&sv);
					dev_dbg(&client->dev, "rx-vf id=%04x value=%08x result=%d\n",
						 id, readl(cam->sv + 0x414), ret);
					if (ret)
						break;
				}
				/* Separate startup status from recurring IRQs. */
				if (i == 4) {
					writel(U32_MAX, base + 0xa14);
					dev_dbg(&client->dev, "rx-ack id=%04x a14=%08x\n",
						 id, readl(base + 0xa14));
				}
			}
		}
		if (!ret) {
			ret = i2c_smbus_read_byte_data(client, reg);
			if (ret >= 0)
				ret = ret == 1 ? 0 : -EIO;
		}
	}
	if (events_armed) {
		int err = f21_sv_events_stop(cam);

		ret = ret ?: err;
		/* Samples 0 and 1 rejected stale events. Exclude standby. */
		cam->active_done = !ret && (cam->events & 0x400);
	}
	/* Stop even on a failed VF write, failed sample or failed stream-on. */
	if (sv.imgo_attempted) {
		unsigned int retries = 0, tg201 = 0;
		int err, drain = 0;

		/*
		 * A rear fast capture crossed 207 -> 201 -> 207 at shutdown.
		 * Wait through 201 only after a clean rear event sequence.
		 * Only a fully checked 203 authorizes recovery. Reset the
		 * sample so a failed register check cannot reuse an old TG.
		 */
		if (!ret && stream_attempted && cam->samples == 10) {
			for (;;) {
				u32 tg;

				sv.stream_tg = 0;
				recover = f21_sv_capture_state(&sv, &cam->dest, F21_SV_STREAM);
				if (recover || retries == 40)
					break;
				tg = sv.stream_tg & ~0xff0000U;
				if (tg == 0x201 && sv.rear && cam->frames.active &&
				    cam->frames.fast && cam->active_done && cam->dest.streaming &&
				    cam->events == F21_SV_FRAME_EVENTS)
					tg201++;
				else if (tg != 0x207)
					break;
				retries++;
				fsleep(1000);
			}
		}
		dev_dbg(cam->dev, "sv0-boundary ret=%d stream=%u samples=%u tg=%x retries=%u recover=%u\n",
			 ret, stream_attempted, cam->samples, sv.stream_tg, retries, recover);
		err = f21_sv_imgo_vf_off(&sv);

		f21_sv_snapshot(cam, "vf", err);
		if (tg201)
			dev_dbg(cam->dev, "sv0-wait tg201=%u recover=%u\n", tg201, recover);
		if (err) {
			if (recover)
				drain = -EIO;
			err = f21_sv_imgo_vf_off(&sv);
			f21_sv_snapshot(cam, "vf-retry", err);
		}
		for (i = 0; !err && i < 2; i++) {
			/* Keep a full frame before the first drain observation. */
			if (i && recover && !drain && cam->active_done && sv.drain_tg)
				f21_sv_idle_dwell(&sv);
			else if (!i && sv.warm && recover && !drain && cam->active_done)
				usleep_range(50000, 50500);
			else
				fsleep(50000);
			if (!i && recover && cam->dest.streaming) {
				u32 fbc = readl(cam->sv + 0x1c);

				if ((fbc & ~0x0f000000U) != 0x00100000)
					drain = -EIO;
				else
					cam->dest.drain_fbc = fbc;
			}
			if (f21_sv_observe(cam) ||
			    !(recover ? f21_sv_capture_state(&sv, &cam->dest, F21_SV_DRAIN) :
			      f21_sv_imgo_active(&sv, &cam->dest, false)))
				drain = -EIO;
			/* First observed drained frame, before standby and CAM power-off. */
			if (!i && !drain && recover && cam->frames.active)
				cam->frames.completed = ktime_get_ns();
			f21_sv_snapshot(cam, i ? "drain2" : "drain1", drain);
		}
		if (!err) {
			err = recover ? f21_sv_imgo_disable(&sv) : f21_sv_imgo_stop(&sv);
			f21_sv_snapshot(cam, "output", err);
			if (err) {
				if (recover)
					drain = -EIO;
				err = recover ? f21_sv_imgo_disable(&sv) : f21_sv_imgo_stop(&sv);
				f21_sv_snapshot(cam, "output-retry", err);
			}
		}
		if (!err) {
			if (recover && (drain ||
			    !f21_sv_capture_state(&sv, &cam->dest, F21_SV_DISABLED)))
				err = -EIO;
			else
				err = f21_sv_quiet(cam);
			f21_sv_snapshot(cam, "quiet", err);
		}
		if (!err) {
			err = f21_sv_translation(cam->dest_larb);
			f21_sv_snapshot(cam, "translation", err);
		}
		if (!err) {
			if (!recover)
				err = f21_sv_mode_stop(&sv);
			else if (!f21_sv_capture_state(&sv, &cam->dest, F21_SV_DISABLED))
				err = -EIO;
			else
				err = f21_sv_update(cam->sv + 0x410, 1, 0);
			f21_sv_snapshot(cam, "mode", err);
		}
		for (i = 0; !err && i < 2; i++) {
			/* IMGO is disabled, with four quiet LARB samples. */
			if (recover && !drain && cam->active_done)
				f21_sv_idle_dwell(&sv);
			else
				fsleep(50000);
			if (f21_sv_observe(cam) ||
			    !(recover ? f21_sv_capture_state(&sv, &cam->dest, F21_SV_STOPPED) :
			      f21_sv_output_off(cam->sv, false)) ||
			    readl(cam->sv + 0x410) != 4)
				err = -EIO;
		}
		dev_dbg(cam->dev, "sv0-stop drain=%d result=%d\n", drain, err);
		if (err)
			cam->fault = true;
		ret = ret ?: err ?: drain;
	}
	if (stream_attempted) {
		/* Keep input timing present for two samples after clearing VF. */
		if (!cam->capture && cam->stock_clock && sv.vf_attempted) {
			int err = f21_sv_vf_stop(&sv);

			f21_sv_snapshot(cam, "vf", err);
			dev_dbg(&client->dev, "rx-drain id=%04x vf=%08x result=%d\n",
				 id, readl(cam->sv + 0x414), err);
			for (i = 0; !err && i < 2; i++) {
				fsleep(50000);
				if (!f21_sv_output_off(cam->sv, false) ||
				    (cam->set_packing && f21_sv_observe(cam)) ||
				    (cam->set_packing && !f21_sv_matches(cam->sv, &cam->dest)) ||
				    readl(cam->sv + F21_SV_CLK_EN) != F21_SV_CLK_STOCK)
					err = -EIO;
				f21_sv_snapshot(cam, i ? "drain2" : "drain1", err);
				dev_dbg(&client->dev,
					 "rx-drain-tg id=%04x n=%u state=%08x packet=%08x result=%d\n",
					 id, i, readl(cam->sv + 0x44c), readl(base + 0xa1c), err);
			}
			if (!err)
				err = f21_sv_mode_stop(&sv);
			for (i = 0; !err && i < 2; i++) {
				u32 mode;

				fsleep(50000);
				mode = readl(cam->sv + 0x410);
				if (mode != (cam->two_pixels ? 6 : 4) ||
				    !f21_sv_output_off(cam->sv, false) ||
				    (cam->set_packing && f21_sv_observe(cam)) ||
				    (cam->set_packing && !f21_sv_matches(cam->sv, &cam->dest)) ||
				    readl(cam->sv + F21_SV_CLK_EN) != F21_SV_CLK_STOCK)
					err = -EIO;
				dev_dbg(&client->dev,
					 "rx-mode-off id=%04x n=%u mode=%08x state=%08x packet=%08x result=%d\n",
					 id, i, mode, readl(cam->sv + 0x44c), readl(base + 0xa1c), err);
			}
			if (!ret)
				ret = err;
		}
		/* Read SP5508 after drain. A mismatch must not skip any cleanup. */
		if (!ret && manual && rear)
			cam->frames.settings_error = f21_manual_verify(client, true, &settings);
		stop = i2c_smbus_write_byte_data(client, reg, 0);
		/* Preserve the full standby interval without tick rounding. */
		if (!ret && !stop && sv.warm && recover && cam->active_done)
			usleep_range(50000, 50500);
		else
			fsleep(50000);
		off = i2c_smbus_read_byte_data(client, reg);
		stopped = !stop && !off;
		if (f21_rx_sample(cam, base, 8, recover ? &sv : NULL) && !ret)
			ret = -EIO;
		/* Sample 8 verified standby after the full sensor wait. */
		if (!ret && stopped && recover && cam->active_done)
			f21_sv_idle_dwell(&sv);
		else
			fsleep(50000);
		if (f21_rx_sample(cam, base, 9, recover ? &sv : NULL) && !ret)
			ret = -EIO;
		writel(U32_MAX, base + 0xa14);
		if (!ret)
			ret = stop ?: (off < 0 ? off : off ? -EIO : 0);
		if (!ret && stopped && manual && !rear)
			cam->frames.settings_error = f21_front_latched(client, &settings);
	}
	if (cam->exposed) {
		if (!ret && stopped && !cam->fault && recover)
			ret = f21_sv_recover(cam, &sv);
		if (ret || !recover || !stopped || sv.imgo_attempted)
			cam->fault = true;
	}
	if (cam->timing) {
		bool touched = sv.touched;
		int err = cam->capture && cam->fault ? -EIO : f21_sv_end(&sv);

		if (err && !cam->fault && !cam->exposed)
			err = f21_sv_end(&sv);
		if (touched && cam->viewfinder && !err &&
		    (f21_sv_idle(&sv) || readl(cam->sv + 0x410) || readl(cam->sv + 0x414)))
			err = -EIO;
		if (cam->early_module)
			dev_dbg(&client->dev, "rx-pak-end id=%04x value=%08x result=%d\n",
				 id, readl(cam->sv + F21_SV_PAK), err);
		if (!err && sv.clock_attempted) {
			dev_dbg(&client->dev, "rx-quiesce id=%04x state=%08x\n",
				 id, readl(cam->sv + 0x44c));
			/* A failed start can still leave the sensor streaming. */
			if (cam->dest.attempted && stream_attempted && !stopped)
				err = -EIO;
			if (cam->dest.attempted && touched &&
			    !f21_sv_matches(cam->sv, &cam->dest))
				err = -EIO;
			if (!err && cam->dest.attempted && f21_sv_observe(cam))
				ret = -EIO;
			if (cam->exposed && (ret || (recover && readl(cam->sv + 0x44c) != 0x102)))
				err = -EIO;
			if (!err && !recover && stopped && touched && cam->viewfinder &&
			    readl(cam->sv + 0x44c) == 0x202)
				err = f21_sv_check_reset(&client->dev, &sv, id, 0x202);
			if (!err && cam->exposed && cam->dest.attempted) {
				err = f21_sv_quiet(cam);
				if (!err)
					err = f21_sv_translation(cam->dest_larb);
			}
			if (!err && cam->dest.attempted) {
				if (f21_sv_observe(cam))
					ret = -EIO;
				/* Roll back partial programming even if timing never started. */
				if ((cam->exposed && ret) ||
				    (touched && !f21_sv_matches(cam->sv, &cam->dest)))
					err = -EIO;
				else
					err = f21_sv_disconnect(&sv, &cam->dest);
				if (!err && f21_sv_observe(cam))
					ret = -EIO;
			}
			if (cam->exposed && ret)
				err = -EIO;
			if (!err) {
				err = f21_sv_clock_stop(&sv);
				if (err && !cam->exposed)
					err = f21_sv_clock_stop(&sv);
			}
			dev_dbg(&client->dev, "rx-clk-end id=%04x clk=%08x result=%d\n",
				 id, readl(cam->sv + F21_SV_CLK_EN), err);
		}
		if (cam->exposed) {
			if (err || ret || cam->fault || sv.imgo_attempted || sv.vf_attempted ||
			    sv.touched || sv.clock_attempted || cam->dest.attempted ||
			    !cam->dest.released)
				err = err ?: -EIO;
			else
				cam->hold_power = false;
		}
		dev_dbg(&client->dev, "rx-tg-end id=%04x restore=%d\n", id, err);
		if (err) {
			cam->fault = true;
			ret = err;
		}
	}
	/* Let the sensor sequencer stop its source. Keep CAM and LARB voted. */
	if (cam->hold_power)
		return -EIO;
	if (mux) {
		int err = f21_mux_restore(&bus, sel, ctrl, ext);

		if (((readl(cam->seninf + 8) ^ sel) & 15) ||
		    readl(cam->seninf + 0xd00) != ctrl ||
		    readl(cam->seninf + 0xd3c) != ext)
			err = -EIO;
		dev_dbg(&client->dev, "rx-mux id=%04x pixels=%u restore=%d\n",
			 id, cam->two_pixels ? 2 : 1, err);
		if (err) {
			cam->fault = true;
			ret = err;
		}
	}
	down = f21_seninf_input(&bus, rear, false);
	stop = session.used ? f21_phy_stop(&bus, rear) : 0;
	restore = f21_phy_restore(&session);
	if (restore)
		restore = f21_phy_restore(&session);
	if (f21_rx_restore(base, top, saved, original))
		down = -EIO;
	if (down || stop || restore)
		cam->fault = true;
	dev_dbg(&client->dev, "rx-end id=%04x result=%d poll=%d down=%d stop=%d restore=%d\n",
		 id, ret, poll, down, stop, restore);
	return ret ?: down ?: stop ?: restore ?: id;
}

static int f21_check(struct f21_camera *cam, unsigned int index,
		     int (*read_id)(void *))
{
	struct f21_sensor_ops ops = f21_ops;
	static const int uv[] = { 1800000, 2800000, 1200000 };
	const struct f21_sensor *sensor = index ? &f21_front : &f21_rear;
	struct f21_port *port = &cam->port[index];
	struct clk *old;
	unsigned long rate;
	int ret, err, cleanup;
	unsigned int i;
	bool retain = read_id == f21_receive_id && cam->frames.fast &&
		      f21_standby_owner(cam, index);

	if (cam->standby_parent) {
		/* Keep only the sensor vote provisional until frame validation.
		 * Receiver shutdown and buffer verification still run every time.
		 */
		ret = retain && cam->standby_port == port ? read_id(cam) : -EIO;
		if (ret == sensor->id)
			return 0;
		f21_standby_release(cam);
		return ret < 0 ? ret : -ENODEV;
	}
	ops.read_id = read_id;
	port->id = -1;
	if (cam->fault || cam->retained)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(cam->rails); i++) {
		ret = regulator_is_enabled(cam->rails[i].consumer);
		if (ret)
			return ret < 0 ? ret : -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(cam->port); i++) {
		cam->selected = &cam->port[i];
		ret = f21_set(cam, F21_PDN, false);
		if (!ret)
			ret = f21_set(cam, F21_RESET, false);
		if (!ret)
			ret = f21_set(cam, F21_MCLK, false);
		if (ret)
			return ret;
	}

	for (i = 0; i < ARRAY_SIZE(uv); i++) {
		ret = regulator_set_voltage(cam->rails[i].consumer, uv[i], uv[i]);
		if (ret)
			return ret;
	}
	cam->selected = port;
	old = clk_get_parent(port->tg);
	if (!old)
		return -ENODEV;
	ret = clk_set_parent(port->tg, cam->source);
	if (ret)
		return ret;
	ret = clk_prepare_enable(port->tg);
	if (!ret) {
		/* Allow fractional PLL rounding within 100 ppm. */
		rate = clk_get_rate(port->tg);
		if (rate >= 23997600 && rate <= 24002400) {
			ret = f21_sequence(sensor, &ops, cam, &cleanup, retain);
			if (!ret && retain) {
				/* Provisional until full receiver teardown, double
				 * verification, scrub and userspace packing succeed.
				 */
				cam->standby_port = port;
				cam->standby_parent = old;
				return 0;
			}
			if (cleanup)
				cam->fault = true;
		} else {
			ret = -ERANGE;
		}
		clk_disable_unprepare(port->tg);
	}
	err = clk_set_parent(port->tg, old);
	if (err)
		cam->fault = true;
	return ret ?: err;
}

/* Read both always-on SPM acknowledgements. Never sample CAMSYS while off. */
static int f21_cam_state(struct regmap *spm, bool on)
{
	unsigned int mask = on ? BIT(25) | BIT(3) : BIT(25);
	unsigned int value, reg;
	int ret;

	for (reg = 0x180; reg <= 0x184; reg += 4) {
		ret = regmap_read(spm, reg, &value);
		if (ret)
			return ret;
		if ((value & mask) != (on ? mask : 0))
			return -EIO;
	}
	return 0;
}

/*
 * Only called while holding the CAM runtime PM vote. Gate status is
 * active-low. A zero from clk_is_enabled cannot distinguish a stopped
 * clock from a failed power-state check in the clock provider.
 */
static int f21_receiver_status(struct regmap *spm, struct regmap *camsys,
			       unsigned int *status)
{
	static const unsigned int controls[] = { 0x30c, 0x344 };
	unsigned int i, value;
	int ret;

	ret = f21_cam_state(spm, true);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(controls); i++) {
		ret = regmap_read(spm, controls[i], &value);
		if (ret)
			return ret;
		if ((value & GENMASK(4, 0)) != (BIT(0) | BIT(2) | BIT(3)))
			return -EHOSTDOWN;
	}
	ret = regmap_read(camsys, 0, &value);
	if (ret)
		return ret;
	if (value & (BIT(0) | BIT(6)))
		return -EIO;
	*status = (value >> 7) & 0xf;
	return 0;
}

/* Sample the CSI clock gates under CAM power. No PHY configuration or DMA. */
static int f21_csi_status(struct regmap *apmixed, struct regmap *ana, u32 *state)
{
	unsigned int value, csr;
	int ret;

	ret = regmap_read(apmixed, 0x14, &value);
	if (ret)
		return ret;
	ret = regmap_read(ana, 0x80, &csr);
	if (ret)
		return ret;
	*state = !!(value & BIT(6)) | (!!(value & BIT(11)) << 1) | (!!(csr & BIT(1)) << 2);
	return 0;
}

/* Read the powered LARB2 port, not just the firmware description. */
static int f21_sv_translation(struct device *larb)
{
	struct regmap *map = dev_get_regmap(larb, NULL);
	unsigned int port = MTK_M4U_TO_PORT(M4U_PORT_CAM_IMGO_S);
	unsigned int value;
	int ret;

	if (!map)
		return -ENODEV;
	ret = regmap_read(map, 0x380 + 4 * port, &value);
	if (ret)
		return ret;
	return value != U32_MAX && (value & BIT(0)) ? 0 : -EIO;
}

static int f21_target_detached(struct device *dev, struct device *larb)
{
	struct f21_camera *cam = dev_get_drvdata(dev);
	struct f21_sv sv = { .regs = cam->sv, .power_on_pattern = true };
	int ret = f21_sv_translation(larb);

	if (ret)
		return ret;
	if (!f21_sv_clock_idle(&sv) || readl(cam->sv + 0x44c) != 0x102 ||
	    readl(cam->sv + 0x1c) != 0x01100000 || readl(cam->sv + 0x210) ||
	    readl(cam->sv + 0x214) || readl(cam->sv + 0x218) ||
	    readl(cam->sv + 0x208))
		return -EIO;
	return 0;
}

/* Both RAW10 geometries are checked with sensor supplies and IMGO off. */
static int f21_sv_targets(struct device *dev, struct device *larb, u32 addr,
			  u32 capacity, bool *released)
{
	struct f21_camera *cam = dev_get_drvdata(dev);
	struct f21_sv sv = { .regs = cam->sv, .power_on_pattern = true };
	unsigned int i;
	int ret, stop;

	for (i = 0; i < ARRAY_SIZE(cam->rails); i++) {
		ret = regulator_is_enabled(cam->rails[i].consumer);
		if (ret)
			return ret < 0 ? ret : -EBUSY;
	}
	ret = f21_sv_clock_start(&sv);
	for (i = 0; !ret && i < 2; i++) {
		ret = f21_sv_translation(larb);
		if (!ret)
			ret = f21_sv_target(&sv, addr, capacity, !i, released);
	}
	if (!*released)
		return -EIO;
	stop = f21_sv_clock_stop(&sv);
	if (stop && f21_sv_clock_stop(&sv))
		cam->fault = true;
	return ret ?: stop;
}

/* A camera slot is pinned for the boot. Never unmap an exposed address. */
static bool f21_slot_clean(struct f21_frame_slot *slot)
{
	mb();
	return !slot->page || ((!slot->table || slot->cpu) &&
			       !f21_canary_changed(slot->page, slot->size));
}

static bool f21_slots_disjoint(struct f21_frame_slot *a, struct f21_frame_slot *b)
{
	u64 size = a->size;

	if (!b->page)
		return true;
	if (size != b->size || size < F21_FRONT_SPAN + 2 * PAGE_SIZE ||
	    size > U32_MAX || a->dma > U32_MAX - (size - 1) ||
	    b->dma > U32_MAX - (size - 1))
		return false;
	return a->dma + size <= b->dma || b->dma + size <= a->dma;
}

#include "f21-camera-cache.h"

/* Idle, writer off. Take a fresh view even for the peer slot. */
static bool f21_idle_slot(struct f21_frame_slot *s)
{
	if (!s->page)
		return !s->table && !s->cpu;
	return f21_cache_acquire(s) && f21_slot_clean(s) && f21_cache_release(s);
}

/* The caller verified CAM power-off and detached the LARB and destination. */
static bool f21_stopped_slot(struct f21_camera *cam)
{
	struct f21_frame_stream *s = &cam->frames;
	struct f21_frame_slot *slot = &s->slot[s->sequence & 1];

	if (!s->active || !cam->capture || !cam->exposed || !cam->active_done ||
	    !cam->retained || cam->fault || cam->hold_power || cam->dest.attempted ||
	    cam->samples != 20 || cam->other_set || cam->mirror ||
	    ((cam->busy | cam->pending) >> 10) || !f21_sv_irq_isolated(cam) ||
	    !(cam->events & 0x400) || (cam->events & 0xb0070) ||
	    slot->dma_dev != cam->dev || slot->page != cam->retained ||
	    slot->dma != cam->retained_dma || slot->size != cam->retained_size)
		return false;
	return f21_cache_acquire(slot);
}


/*
 * Both packed RAW10 routes reuse the same two slots. Size the cold
 * control mapping and both slots for the larger padded frame, including
 * when switching lenses. Keep one full guard page at each end.
 * Unreserved mappings still allow unpacked samples.
 */
static int f21_camera_mapping(struct device *dev, struct device *larb, int timing_port)
{
	struct f21_camera *cam = dev_get_drvdata(dev);
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	u32 mode, vf, fmt, grab_w, grab_h, state;
	dma_addr_t handle;
	const size_t span = cam->frames.reserved ? F21_REAR_SPAN : 2592U * 2 * 1944;
	const size_t size = PAGE_ALIGN(span) + 2 * PAGE_SIZE;
	struct f21_frame_slot *slot = NULL, *other = NULL;
	bool reused = false;
	u32 *page;
	size_t off;
	int ret = -EIO;

	if (!domain || !iommu_is_dma_domain(domain))
		return -ENODEV;
	mode = readl(cam->sv + 0x410);
	vf = readl(cam->sv + 0x414);
	if ((mode | vf) & BIT(0))
		return -EBUSY;
	fmt = readl(cam->sv + 4);
	grab_w = readl(cam->sv + 0x418);
	grab_h = readl(cam->sv + 0x41c);
	state = readl(cam->sv + 0x44c);
	if (cam->frames.active) {
		unsigned int n = cam->frames.sequence & 1;

		if (timing_port != !cam->frames.rear || !cam->capture || !cam->set_packing ||
		    cam->targets || cam->two_pixels)
			return -EINVAL;
		slot = &cam->frames.slot[n];
		other = &cam->frames.slot[n ^ 1];
	}
	if (slot) {
		reused = !!slot->page;
		if (!reused) {
			int status = f21_cache_alloc(dev, slot, size);

			if (status)
				return status;
			if (!f21_cache_acquire(slot))
				return -EIO;
		} else if (slot->size != size || slot->dma_dev != dev ||
			   !f21_cache_acquire(slot) || !f21_slot_clean(slot)) {
			return -EIO;
		}
		page = slot->page;
		handle = slot->dma;
	} else {
		page = dma_alloc_coherent(dev, size, &handle, GFP_KERNEL);
		if (!page)
			return -ENOMEM;
	}
	if (!IS_ALIGNED(handle, PAGE_SIZE) || handle > U32_MAX - (size - 1) ||
	    (slot && !f21_slots_disjoint(slot, other)))
		goto free;
	if (!slot && cam->frames.reserved) {
		/* A second cold control may run with both writer slots pinned. */
		struct f21_frame_slot control = { .page = page, .dma = handle, .size = size };

		if (!f21_slots_disjoint(&control, &cam->frames.slot[0]) ||
		    !f21_slots_disjoint(&control, &cam->frames.slot[1]))
			goto free;
	}
	for (off = 0; off < size; off += PAGE_SIZE) {
		u32 *words = page + off / sizeof(*page);
		u32 marker = 0x55aa00ff ^ (off / PAGE_SIZE);
		phys_addr_t phys = iommu_iova_to_phys(domain, handle + off);

		if (!phys || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    (slot && !f21_cache_match(slot, off, phys)))
			goto free;
		WRITE_ONCE(words[0], marker);
		WRITE_ONCE(words[PAGE_SIZE / sizeof(*words) - 1], ~marker);
	}
	/* Complete every write before looking for page aliases or corruption. */
	mb();
	if (slot && (!f21_cache_release(slot) || !f21_cache_acquire(slot)))
		goto free;
	for (off = 0; off < size; off += PAGE_SIZE) {
		u32 *words = page + off / sizeof(*page);
		u32 marker = 0x55aa00ff ^ (off / PAGE_SIZE);

		if (READ_ONCE(words[0]) != marker ||
		    READ_ONCE(words[PAGE_SIZE / sizeof(*words) - 1]) != ~marker)
			goto free;
	}
	/* A page alias into the idle slot must fail before any DMA starts. */
	if (other && !f21_idle_slot(other))
		goto free;
	ret = f21_sv_translation(larb);
	if (ret)
		goto free;
	if (cam->targets) {
		bool released = true;
		int changed;

		memset(page, 0xa5, size);
		mb();
		if (timing_port >= 0 || f21_canary_changed(page, size)) {
			ret = -EIO;
			goto free;
		}
		ret = f21_sv_targets(dev, larb, handle + PAGE_SIZE,
				     size - 2 * PAGE_SIZE, &released);
		if (!ret && released)
			ret = f21_target_detached(dev, larb);
		mb();
		changed = f21_canary_changed(page, size);
		if (changed || !released)
			ret = -EIO;
		dev_dbg(dev, "sv0-targets released=%u changed=%d result=%d\n",
			 released && !ret, changed, ret);
		/* Quarantine this one allocation until reboot on any uncertainty. */
		if (ret) {
			cam->fault = true;
			return ret;
		}
		goto free;
	}
	if (timing_port >= 0) {
		int changed;

		/* A reused slot passed a full canary scan before the alias test.
		 * Restore only the two overwritten words per page, then check
		 * every byte again after transferring cache ownership.
		 */
		if (reused) {
			for (off = 0; off < size; off += PAGE_SIZE) {
				u32 *words = page + off / sizeof(*page);

				WRITE_ONCE(words[0], 0xa5a5a5a5);
				WRITE_ONCE(words[PAGE_SIZE / sizeof(*words) - 1], 0xa5a5a5a5);
			}
		} else {
			memset(page, 0xa5, size);
		}
		/* Finish the fill before validating its initial contents. */
		mb();
		if (slot && (!f21_cache_release(slot) || !f21_cache_acquire(slot))) {
			ret = -EIO;
			goto free;
		}
		if (f21_canary_changed(page, size)) {
			ret = -EIO;
			goto free;
		}
		if (slot && !f21_cache_release(slot))
			return -EIO;
		if (cam->set_packing) {
			cam->dest = (struct f21_sv_dest){ .released = true };
			cam->samples = cam->busy = cam->pending = 0;
			cam->other_set = cam->mirror = 0;
			cam->dest_larb = larb;
			cam->dest_addr = handle + PAGE_SIZE;
			cam->dest_capacity = size - 2 * PAGE_SIZE;
		}
		ret = f21_check(cam, timing_port, f21_receive_id);
		if (cam->set_packing) {
			if (!ret && (f21_sv_observe(cam) || cam->samples != 20))
				ret = -EIO;
			dev_dbg(dev, "sv0-observe port=%d n=%u busy=%x pending=%x set=%x mirror=%x\n",
				 timing_port, cam->samples, cam->busy, cam->pending,
				 cam->other_set, cam->mirror);
			cam->dest_larb = NULL;
			cam->dest_addr = cam->dest_capacity = 0;
			if (!ret && (!cam->dest.released || cam->dest.attempted ||
				     !cam->dest.values[3] || f21_target_detached(dev, larb)))
				ret = -EIO;
			cam->dest = (struct f21_sv_dest){};
		}
		/* Keep every candidate IMGO mapping, even on error. */
		if (cam->capture) {
			if (cam->exposed && (ret || cam->fault))
				cam->hold_power = true;
			cam->retained_dma = handle;
			cam->retained = page;
			cam->retained_size = size;
			return ret ?: (cam->fault ? -EIO : 0);
		}
		/* Order the final memory scan after the receiver shutdown. */
		mb();
		changed = f21_canary_changed(page, size);
		dev_dbg(dev, "sv0-held port=%d bytes=%zu changed=%d result=%d\n",
			 timing_port, size, changed, ret);
		if (cam->set_packing) {
			dev_dbg(dev, "sv0-packed port=%d released=%u changed=%d result=%d\n",
				 timing_port, !changed && !ret, changed, ret);
			if (ret || changed) {
				cam->fault = true;
				return ret ?: -EIO;
			}
		}
		if (changed) {
			cam->fault = true;
			ret = -EIO;
		}
	}
free:
	if (!slot)
		dma_free_coherent(dev, size, page, handle);
	dev_dbg(dev, "sv0-buffer bytes=%zu checked=%zu result=%d\n",
		 size, ret ? 0UL : size / PAGE_SIZE, ret);
	dev_dbg(dev, "sv0 mode=%08x vf=%08x fmt=%08x w=%08x h=%08x state=%08x map=%d\n",
		 mode, vf, fmt, grab_w, grab_h, state, ret);
	return ret;
}

/*
 * MT6761 camera_isp.c reads FBC, base and geometry for IMGO_S.
 * Do not expose an address or program a destination.
 */
static int f21_sv_window(struct device *dev, struct device *larb, bool after, u32 *initial_base)
{
	struct f21_camera *cam = dev_get_drvdata(dev);
	struct f21_sv sv = { .regs = cam->sv, .power_on_pattern = true };
	u32 base, fbc, x, y, stride;
	int ret;

	if (!f21_sv_clock_idle(&sv) || readl(cam->sv + 0x44c) != 0x102)
		return -EBUSY;
	ret = f21_sv_translation(larb);
	fbc = readl(cam->sv + 0x1c);
	base = readl(cam->sv + 0x208);
	x = readl(cam->sv + 0x210);
	y = readl(cam->sv + 0x214);
	stride = readl(cam->sv + 0x218);
	if (base == U32_MAX || fbc == U32_MAX || x == U32_MAX ||
	    y == U32_MAX || stride == U32_MAX)
		return -EIO;
	if (!after)
		*initial_base = base;
	else if (*initial_base != base)
		return -EIO;
	dev_dbg(dev, "sv0-window after=%u mmu_result=%d base_set=%u fbc=%08x x=%08x y=%08x stride=%08x\n",
		 after, ret, !!base, fbc, x, y, stride);
	return ret;
}

static int f21_cycle_larb(struct device *dev, bool mapping, int timing_port)
{
	struct f21_camera *cam = dev_get_drvdata(dev);
	struct iommu_fwspec *spec = dev_iommu_fwspec_get(dev);
	u32 larb_id, initial_base = 0;
	struct platform_device *pdev;
	struct device_node *np;
	int ret = -ENODEV;

	np = of_parse_phandle(dev->of_node, "mediatek,larb", 0);
	if (!np)
		return -ENODEV;
	/* Check the active DMA client and its local arbiter before allocation. */
	if (mapping || timing_port >= 0) {
		if (!spec || spec->num_ids != 1 || spec->ids[0] != M4U_PORT_CAM_IMGO_S ||
		    of_property_read_u32(np, "mediatek,larb-id", &larb_id) ||
		    MTK_M4U_TO_LARB(spec->ids[0]) != larb_id) {
			of_node_put(np);
			return -ENODEV;
		}
		if (mapping)
			dev_dbg(dev, "sv0-client larb=%u port=%u\n",
				 larb_id, MTK_M4U_TO_PORT(spec->ids[0]));
	}
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -ENODEV;

	device_lock(&pdev->dev);
	if (device_is_bound(&pdev->dev) && pm_runtime_suspended(&pdev->dev)) {
		ret = pm_runtime_resume_and_get(&pdev->dev);
		if (!ret) {
			int result = 0;

			if (mapping || timing_port >= 0)
				result = f21_sv_window(dev, &pdev->dev, false, &initial_base);
			if (!result && (mapping || timing_port >= 0))
				result = f21_camera_mapping(dev, &pdev->dev, timing_port);
			if (!result && (mapping || timing_port >= 0))
				result = f21_sv_window(dev, &pdev->dev, true, &initial_base);

			if (!result && mapping) {
				struct f21_sv sv = { .regs = cam->sv, .power_on_pattern = true };

				dev_dbg(dev, "sv0-guard en=%08x irq=%08x ctl=%08x state=%08x clk=%08x pak=%08x\n",
					 readl(cam->sv), readl(cam->sv + 8),
					 readl(cam->sv + 0x10), readl(cam->sv + 0x44c),
					 readl(cam->sv + F21_SV_CLK_EN), readl(cam->sv + F21_SV_PAK));
				result = f21_sv_idle(&sv);
				if (!result && readl(cam->sv + 0x44c) != 0x102)
					result = -EBUSY;
				if (!result && !cam->targets && !cam->exposed && !initial_base)
					result = f21_cache_probe(dev);
			}
			if (cam->hold_power) {
				/* Keep this runtime reference and the mapping until reboot. */
				device_unlock(&pdev->dev);
				put_device(&pdev->dev);
				return -EIO;
			}
			ret = pm_runtime_put_sync_suspend(&pdev->dev);
			if (ret >= 0) {
				bool suspended = pm_runtime_suspended(&pdev->dev);

				ret = suspended ? result : -EBUSY;
			}
		}
	}
	device_unlock(&pdev->dev);
	put_device(&pdev->dev);
	return ret;
}

/*
 * F21 libcam.halsensor setSeninfTopMuxCtrl packs six four-bit selectors
 * into SENINF + 8. Only use selector zero with its datapath disabled.
 * Exercise both candidate inputs without touching CAMSV, PHY or DMA.
 */
static int f21_route_cycle(struct device *dev, struct f21_camera *cam)
{
	void __iomem *sel = cam->seninf + 0x08;
	void __iomem *ctl = cam->seninf + 0xd00;
	u32 original, control, first, second, restored;
	unsigned int i;
	int ret;

	/* Skip the selector self-test while a sensor is powered.
	 * The capture path still programs and verifies the selected mux.
	 */
	if (cam->standby_parent) {
		if (!cam->frames.fast || f21_standby_ready(cam) ||
		    (readl(ctl) & (BIT(31) | GENMASK(1, 0))) || readl(sel) == U32_MAX)
			return -EIO;
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(cam->rails); i++) {
		ret = regulator_is_enabled(cam->rails[i].consumer);
		if (ret)
			return ret < 0 ? ret : -EBUSY;
	}
	control = readl(ctl);
	if (control & (BIT(31) | GENMASK(1, 0)))
		return -EBUSY;
	original = readl(sel);
	if (original == U32_MAX)
		return -EIO;

	writel((original & ~0xfU) | 4, sel);
	first = readl(sel);
	second = U32_MAX;
	if (first == ((original & ~0xfU) | 4)) {
		writel(original & ~0xfU, sel);
		second = readl(sel);
	}
	for (i = 0; i < 3; i++) {
		writel(original, sel);
		restored = readl(sel);
		if (restored == original)
			break;
	}
	if (restored != original)
		dev_err(dev, "SENINF selector restore failed\n");
	dev_dbg(dev, "mux0 before=%08x a=%08x b=%08x restored=%08x ctl=%08x\n",
		 original, first, second, restored, control);
	if (restored != original || second != (original & ~0xfU) || readl(ctl) != control)
		return -EIO;
	return 0;
}

static int f21_receiver_cycle(struct device *dev, int port, bool capture)
{
	struct clk_bulk_data gates[] = {
		{ .id = "tg" }, { .id = "seninf" }, { .id = "sv0" }, { .id = "sv1" },
		{ .id = "mipic0" }, { .id = "mipic1" }, { .id = "csi0a" },
	};
	struct f21_camera *cam = dev_get_drvdata(dev);
	unsigned int enabled = 0xff, disabled = 0xff;
	struct device *pd;
	struct regmap *spm, *camsys, *apmixed, *ana;
	u32 initial = 8, active = 8, final = 8, users = 0;
	unsigned int i;
	int ret, put, off;

	if (cam->fault || cam->retained)
		return -EIO;
	if (capture && !cam->baseline[port])
		return -EBUSY;
	cam->capture = capture;
	cam->timing = true;
	cam->select_module = true;
	cam->set_packing = true;
	cam->early_module = true;
	cam->stock_clock = true;
	cam->viewfinder = true;
	if (!capture)
		cam->baseline[port] = false;
	spm = syscon_regmap_lookup_by_compatible("mediatek,mt6761-scpsys");
	if (IS_ERR(spm))
		return PTR_ERR(spm);
	camsys = syscon_regmap_lookup_by_compatible("mediatek,mt6761-camsys");
	if (IS_ERR(camsys))
		return PTR_ERR(camsys);
	apmixed = syscon_regmap_lookup_by_compatible("mediatek,mt6761-apmixedsys");
	if (IS_ERR(apmixed))
		return PTR_ERR(apmixed);
	ana = syscon_regmap_lookup_by_compatible("mediatek,mt6761-mipi0a");
	if (IS_ERR(ana))
		return PTR_ERR(ana);
	ret = f21_cam_state(spm, false);
	if (ret)
		return ret;
	ret = clk_bulk_get(dev, ARRAY_SIZE(gates), gates);
	if (ret)
		return ret;

	/* The CAM subdomain holds MM for the entire transfer. */
	pd = dev_pm_domain_attach_by_name(dev, "cam");
	if (IS_ERR_OR_NULL(pd)) {
		ret = pd ? PTR_ERR(pd) : -ENODEV;
		goto release;
	}
	ret = pm_runtime_resume_and_get(pd);
	if (ret < 0)
		goto detach;
	ret = f21_cam_state(spm, true);
	if (!ret)
		ret = f21_csi_status(apmixed, ana, &initial);
	/*
	 * clk_ignore_unused can leave the boot gates set without a Linux
	 * vote. Check each dedicated CSI leaf before taking our own votes.
	 * Only CCF releases them, so a concurrent user keeps its clock.
	 */
	if (!ret) {
		for (i = 0; i < 3; i++) {
			struct clk *clk = gates[ARRAY_SIZE(gates) - 3 + i].clk;

			if (__clk_get_enable_count(clk) || clk_hw_is_prepared(__clk_get_hw(clk)))
				users |= BIT(i);
		}
		if (users)
			ret = -EBUSY;
	}
	if (!ret)
		ret = clk_bulk_prepare_enable(ARRAY_SIZE(gates), gates);
	if (!ret) {
		int gate_ret, csi_ret;

		ret = f21_receiver_status(spm, camsys, &enabled);
		if (!ret)
			ret = f21_csi_status(apmixed, ana, &active);
		if (!ret && !enabled && active == 7)
			ret = f21_route_cycle(dev, cam);
		if (!ret && !enabled && active == 7)
			ret = f21_cycle_larb(dev, false, port);
		if (cam->hold_power) {
			/* Do not drop CAM, gate or LARB votes under a possible writer. */
			cam->fault = true;
			dev_err(dev, "IMGO shutdown uncertain, retaining resources until reboot\n");
			return -EIO;
		}
		clk_bulk_disable_unprepare(ARRAY_SIZE(gates), gates);
		/* Collect both shutdown readbacks even when admission failed. */
		gate_ret = f21_receiver_status(spm, camsys, &disabled);
		csi_ret = f21_csi_status(apmixed, ana, &final);
		if (!gate_ret && (enabled || disabled != 0xf || active != 7))
			gate_ret = -EIO;
		if (!csi_ret && final)
			csi_ret = -EBUSY;
		if (gate_ret || csi_ret)
			dev_err(dev, "clock shutdown CAM=%d CSI=%d test=%d\n",
				gate_ret, csi_ret, ret);
		ret = ret ?: gate_ret ?: csi_ret;
	}
	dev_dbg(dev, "CSI gates initial=%x active=%x final=%x users=%x\n",
		 initial, active, final, users);
	put = pm_runtime_put_sync_suspend(pd);
	if (put < 0) {
		dev_err(dev, "CAM runtime suspend failed: %d (test %d)\n", put, ret);
		if (!ret)
			ret = put;
	}
detach:
	off = f21_cam_state(spm, false);
	if (ret || off)
		cam->fault = true;
	dev_dbg(dev, "receiver on_cg=%x off_cg=%x result=%d off=%d\n",
		 enabled, disabled, ret, off);
	dev_pm_domain_detach(pd, true);
	ret = ret ?: off;
release:
	clk_bulk_put(ARRAY_SIZE(gates), gates);
	if (cam->set_packing && !cam->capture && !cam->two_pixels)
		cam->baseline[port] = !ret && !cam->fault && cam->samples == 20 &&
				      !cam->busy && !cam->pending && !cam->other_set;
	if (!ret && cam->capture && cam->retained && !cam->fault) {
		struct f21_frame_scan scan = {};
		int result;

		/* CAM power-off, detached destination and suspended LARB confirmed. */
		if (cam->frames.active && !f21_stopped_slot(cam)) {
			cam->fault = true;
			return -EIO;
		}
		mb();
		result = f21_frame_scan(cam->retained, cam->retained_size,
					PAGE_SIZE, port == 0, &scan);
		dev_dbg(dev, "sv0-frame events=%x rows=%u first=%u last=%u pad=%u head=%u tail=%u scan=%d "
			 "begin=%u end=%u runs=%u odd=%u\n",
			 cam->events, scan.rows_changed, scan.first_groups, scan.last_groups,
			 scan.padding_rows, scan.prefix_changed, scan.tail_changed, result,
			 scan.first_row, scan.end_row, scan.runs, scan.odd_rows);
		ret = result;
	}
	return ret;
}

/*
 * Each step performs the complete IMGO sequence through reset, disconnect,
 * LARB suspend and CAM power-off. Only then can a CPU snapshot be made.
 * The caller holds cam->lock and owns the sensitive copy on success.
 */
static int f21_frame_step(struct f21_camera *cam, void **copy, u64 *timestamp)
{
	struct f21_frame_stream *s = &cam->frames;
	unsigned int n = s->sequence & 1;
	unsigned int port = s->rear ? 0 : 1;
	int id = s->rear ? f21_rear.id : f21_front.id;
	size_t span = f21_frame_span(s->rear);
	struct f21_frame_slot *slot = &s->slot[n];
	struct f21_frame_scan scan;
	struct regmap *spm;
	u64 entered = ktime_get_ns(), started, off, copied, verified, finished;
	void *image;
	int ret;

	*copy = NULL;
	*timestamp = 0;
	if (!s->active || cam->fault || cam->hold_power || cam->retained ||
	    cam->exposed ||
	    !cam->baseline[!cam->frames.rear] || !f21_sv_irq_isolated(cam))
		return -EBUSY;
	spm = syscon_regmap_lookup_by_compatible("mediatek,mt6761-scpsys");
	if (IS_ERR(spm))
		return PTR_ERR(spm);
	ret = f21_cam_state(spm, false);
	if (ret)
		return ret;
	if (!!s->slot[0].page != (s->sequence != 0) ||
	    !!s->slot[1].page != (s->sequence >= 2) ||
	    !f21_idle_slot(&s->slot[0]) || !f21_idle_slot(&s->slot[1])) {
		cam->fault = true;
		return -EIO;
	}
	s->completed = 0;
	s->settings_error = 0;
	cam->events = 0;
	cam->active_done = false;
	started = ktime_get_ns();
	ret = f21_receiver_cycle(cam->dev, port, true);
	if (ret || cam->fault || cam->hold_power || !cam->exposed ||
	    !cam->capture || cam->selected != &cam->port[port] ||
	    cam->port[port].id != id || !cam->active_done ||
	    !(cam->events & 0x400) || (cam->events & 0xb0070) ||
	    cam->dest.attempted || cam->samples != 20 || cam->other_set ||
	    cam->mirror || ((cam->busy | cam->pending) >> 10) ||
	    !f21_sv_irq_isolated(cam) || s->completed <= started ||
	    !slot->cpu || !slot->page || slot->page != cam->retained ||
	    slot->dma != cam->retained_dma || slot->size != cam->retained_size) {
		cam->fault = true;
		return ret < 0 ? ret : -EIO;
	}

	mb();
	off = ktime_get_ns();
	/* Detach before copying so failure paths always own the live pixels. */
	image = s->snapshot;
	if (image) {
		if (s->snapshot_size != span || !s->fast || !cam->standby_parent) {
			cam->fault = true;
			return -EIO;
		}
		s->snapshot = NULL;
		s->snapshot_size = 0;
		memcpy(image, slot->page + PAGE_SIZE, span);
	} else {
		image = kvmemdup(slot->page + PAGE_SIZE, span, GFP_KERNEL);
	}
	if (!image) {
		cam->fault = true;
		return -ENOMEM;
	}
	copied = ktime_get_ns();
	/* Invalidate again after the late-write interval. */
	if (!f21_cache_release(slot))
		goto unstable;
	fsleep(5000);
	if (!f21_cache_acquire(slot))
		goto unstable;
	mb();
	if (f21_frame_scan(slot->page, slot->size, PAGE_SIZE, s->rear, &scan) ||
	    memcmp(image, slot->page + PAGE_SIZE, span) ||
	    !f21_idle_slot(&s->slot[n ^ 1]))
		goto unstable;
	verified = ktime_get_ns();
	/* Scrub the inactive image. Keep both full canaries between steps. */
	memset(slot->page, 0xa5, slot->size);
	if (!f21_cache_release(slot) || !f21_idle_slot(slot) || !f21_idle_slot(&s->slot[n ^ 1]))
		goto unstable;
	cam->retained = NULL;
	cam->retained_dma = 0;
	cam->retained_size = 0;
	cam->exposed = false;
	/* The image has not reached the mapped VB2 buffer. */
	if (s->settings_error)
		goto unstable;
	*timestamp = s->completed;
	*copy = image;
	s->sequence++;
	finished = ktime_get_ns();
	/* Include guard scans outside the historical cycle and separate the
	 * first verified drain from the complete, powered-off receiver step.
	 */
	dev_dbg(cam->dev, "sv0-cost seq=%llu pre=%llu drain=%llu off=%llu copy=%llu verify=%llu scrub=%llu\n",
		 s->sequence, started - entered, s->completed - started,
		 off - s->completed, copied - off, verified - copied, finished - verified);
	dev_dbg(cam->dev, "sv0-burst seq=%llu slot=%u stable=1 clean=1 eof=%llu cycle=%llu\n",
		 s->sequence, n, s->completed, finished - started);
	return 0;

unstable:
	cam->fault = true;
	kvfree_sensitive(image, f21_frame_span(cam->frames.rear));
	return -EIO;
}

#define F21_FRONT_PACKING F21_RAW10_LE
/* Require the SP5508 generator result before exposing rear pixel data. */
#define F21_REAR_PACKING F21_RAW10_LE

static void f21_video_stop(void *ctx)
{
	struct f21_video_route *route = ctx;
	struct f21_camera *cam = route->cam;

	guard(mutex)(&cam->lock);
	/* A stop on the other queue must never release the current owner. */
	if (cam->frames.rear == route->rear) {
		f21_standby_release(cam);
		cam->frames.active = false;
		cam->frames.reserved = false;
	}
}

static void f21_camera_remove(struct platform_device *pdev)
{
	struct f21_camera *cam = platform_get_drvdata(pdev);
	struct f21_capture *video, *peer;

	mutex_lock(&cam->lock);
	cam->removing = true;
	f21_standby_release(cam);
	video = cam->video;
	peer = cam->frames.peer;
	cam->video = NULL;
	cam->frames.peer = NULL;
	mutex_unlock(&cam->lock);
	cancel_delayed_work_sync(&cam->standby_expiry);
	/* STREAMOFF can be waiting for a worker that takes cam->lock. */
	if (peer)
		f21_capture_unregister(peer);
	if (video)
		f21_capture_unregister(video);
}

#include "f21-camera-boot.h"

static int f21_port_init(struct device *dev, struct f21_camera *cam, unsigned int index)
{
	struct f21_port *port = &cam->port[index];
	const char *name = index ? "front" : "rear";
	struct device_node *node;
	struct i2c_adapter *bus;

	port->pdn = devm_gpiod_get_index(dev, "powerdown", index, GPIOD_OUT_HIGH);
	if (IS_ERR(port->pdn))
		return PTR_ERR(port->pdn);
	port->reset = devm_gpiod_get_index(dev, "reset", index, GPIOD_OUT_HIGH);
	if (IS_ERR(port->reset))
		return PTR_ERR(port->reset);
	port->active = pinctrl_lookup_state(cam->pctl, name);
	if (IS_ERR(port->active))
		return PTR_ERR(port->active);
	port->tg = devm_clk_get(dev, name);
	if (IS_ERR(port->tg))
		return PTR_ERR(port->tg);

	/* LK clients at 0x1a/0x2d are placeholders, not transaction targets. */
	node = of_find_node_by_path(index ? "i2c4" : "i2c2");
	if (!node)
		return -ENODEV;
	bus = of_get_i2c_adapter_by_node(node);
	of_node_put(node);
	if (!bus)
		return -EPROBE_DEFER;
	port->client = devm_i2c_new_dummy_device(dev, bus, index ? 0x3d : 0x3c);
	i2c_put_adapter(bus);
	return PTR_ERR_OR_ZERO(port->client);
}

static int f21_camera_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct f21_camera *cam;
	struct irq_data *irq;
	struct device_node *np;
	struct resource res;
	void __iomem **maps[5];
	static const u32 starts[] = { 0x15040000, 0x15044000, 0x11c11000, 0x11c14000,
				      0x15050000 };
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("qin,f21-pro"))
		return -ENODEV;
	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	mutex_init(&cam->lock);
	INIT_DELAYED_WORK(&cam->standby_expiry, f21_standby_expire);
	/* Claim the F21 LK SENINF resource before exposing receiver controls. */
	np = of_find_node_by_path("/kd_camera_hw1@15040000");
	if (!np)
		return -ENODEV;
	cam->dev = dev;
	maps[0] = &cam->seninf;
	maps[1] = &cam->seninf4;
	maps[2] = &cam->csi0b;
	maps[3] = &cam->csi2;
	maps[4] = &cam->sv;
	for (i = 0; i < ARRAY_SIZE(maps); i++) {
		ret = of_address_to_resource(np, i, &res);
		if (ret || res.start != starts[i] ||
		    resource_size(&res) != (i == 3 ? 8192 : 4096)) {
			of_node_put(np);
			return -EINVAL;
		}
		*maps[i] = devm_ioremap_resource(dev, &res);
		if (IS_ERR(*maps[i])) {
			of_node_put(np);
			return PTR_ERR(*maps[i]);
		}
	}
	of_node_put(np);
	cam->ana = syscon_regmap_lookup_by_compatible("mediatek,mt6761-mipi0a");
	if (IS_ERR(cam->ana))
		return PTR_ERR(cam->ana);
	cam->pctl = devm_pinctrl_get(dev);
	if (IS_ERR(cam->pctl))
		return PTR_ERR(cam->pctl);
	cam->idle = pinctrl_lookup_state(cam->pctl, "idle");
	if (IS_ERR(cam->idle))
		return PTR_ERR(cam->idle);
	cam->source = devm_clk_get(dev, "source");
	if (IS_ERR(cam->source))
		return PTR_ERR(cam->source);
	cam->rails[F21_IO].supply = "dovdd";
	cam->rails[F21_ANALOG].supply = "avdd";
	cam->rails[F21_CORE].supply = "dvdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(cam->rails), cam->rails);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(cam->port); i++) {
		ret = f21_port_init(dev, cam, i);
		if (ret)
			return dev_err_probe(dev, ret, "camera port %u\n", i);
	}
	ret = platform_get_irq_byname(pdev, "camsv0");
	if (ret < 0)
		return ret;
	cam->sv_irq = ret;
	irq = irq_get_irq_data(cam->sv_irq);
	/* MT_SYSIRQ uses the SPI number as its hardware interrupt number. */
	if (!irq || irqd_to_hwirq(irq) != 186 ||
	    irq_get_trigger_type(cam->sv_irq) != IRQ_TYPE_LEVEL_LOW)
		return -EINVAL;
	ret = devm_request_irq(dev, cam->sv_irq, f21_sv_unexpected_irq,
			       IRQF_NO_AUTOEN, "f21-camsv0", cam);
	if (ret)
		return dev_err_probe(dev, ret, "CAMSV0 IRQ\n");
	platform_set_drvdata(pdev, cam);
	return f21_boot_register(cam);
}

static const struct of_device_id f21_camera_match[] = {
	{ .compatible = "qin,f21-pro-camera-control" },
	{}
};

static int f21_camera_suspend(struct device *dev)
{
	struct f21_camera *cam = dev_get_drvdata(dev);

	guard(mutex)(&cam->lock);
	/* An unresolved receiver shutdown still owns the power domain. */
	if (cam->hold_power)
		return -EBUSY;
	if (f21_standby_release(cam))
		return -EIO;
	cam->sleeping = true;
	return 0;
}

static int f21_camera_resume(struct device *dev)
{
	struct f21_camera *cam = dev_get_drvdata(dev);

	guard(mutex)(&cam->lock);
	cam->sleeping = false;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(f21_camera_pm, f21_camera_suspend, f21_camera_resume);

static void f21_camera_shutdown(struct platform_device *pdev)
{
	f21_camera_suspend(&pdev->dev);
}

static struct platform_driver f21_camera_driver = {
	.shutdown = f21_camera_shutdown,
	.probe = f21_camera_probe,
	.remove = f21_camera_remove,
	.driver = {
		.name = "f21-camera",
		.pm = pm_sleep_ptr(&f21_camera_pm),
		.suppress_bind_attrs = true,
		.of_match_table = f21_camera_match,
	},
};
builtin_platform_driver(f21_camera_driver);
