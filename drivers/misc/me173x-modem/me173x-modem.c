// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-modem - MediaTek MT6628 combo chip driver for ASUS ME173X.
 *
 * Clean mainline-style driver for the MT6628 connectivity combo
 * (WiFi / Bluetooth / FM / GPS behind one SDIO function).  No
 * Android vendor stack is used: the WMT/STP transport lives in
 * this module, WiFi will register with cfg80211, Bluetooth with
 * the HCI core, FM as a V4L2 radio and GPS as a tty.  Firmware
 * patches and FM coefficients are loaded with request_firmware()
 * from the separate linux-firmware-me173x package.
 *
 * SDIO register access goes through the me173x_sdio_* helpers
 * provided by the built-in me173x-msdc glue driver, which owns
 * the MSDC3 host and card enumeration.
 *
 * Phase 2 bring-up (this revision): wait for the card, enable
 * function 1, dump the function registers and the STP HIF
 * registers, and verify the firmware patch loads through the
 * firmware API.  STP traffic and patch download follow next.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/firmware.h>
#include <linux/kthread.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/soc/mediatek/me173x-sdio.h>

#define ME173X_MODEM_FW_PATCH	"mt6628/mt6628_patch_e2_hdr.bin"

/* STP HIF registers in function-1 space (32-bit, little endian). */
#define ME173X_HIF_CCIR		0x0000
#define ME173X_HIF_CHLPCR	0x0004
#define ME173X_HIF_CSDIOCSR	0x0008
#define ME173X_HIF_CHCR		0x000c
#define ME173X_HIF_CHISR	0x0010
#define ME173X_HIF_CHIER	0x0014
#define ME173X_HIF_CTFSR	0x0020
#define ME173X_HIF_CRPLR	0x0024
#define ME173X_HIF_CTDR		0x0018
#define ME173X_HIF_CRDR		0x001c

/* CHISR bits */
#define ME173X_CHISR_RX_DONE	BIT(1)
#define ME173X_CHISR_RX_LEN(reg)	((reg) >> 16)

/* STP task indices (match the vendor planning: BT/FM/GPS/WIFI/WMT) */
#define ME173X_STP_TYPE_WMT	4

/* CHLPCR bits */
#define ME173X_CHLPCR_FW_INT_EN	BIT(0)
/* CHIER bits (mirror the CHISR positions) */
#define ME173X_CHIER_INIT	(BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(7))

static struct completion me173x_modem_done;
static struct task_struct *me173x_modem_task;

static int me173x_sdio_readl(unsigned int fn, unsigned int addr, u32 *val)
{
	u8 b[4];
	int i, ret;

	for (i = 0; i < 4; i++) {
		ret = me173x_sdio_readb(fn, addr + i, &b[i]);
		if (ret)
			return ret;
	}
	*val = (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) |
	       ((u32)b[3] << 24);
	return 0;
}

static int me173x_sdio_writel(unsigned int fn, unsigned int addr, u32 val)
{
	u8 b[4];
	int i, ret;

	for (i = 0; i < 4; i++) {
		b[i] = val >> (8 * i);
		ret = me173x_sdio_writeb(fn, addr + i, b[i]);
		if (ret)
			return ret;
	}
	return 0;
}

/* Poll CHISR for RX_DONE; on completion read the packet from CRDR. */
static int me173x_hif_poll_rx(struct device *dev, const char *tag)
{
	u32 reg = 0, rx_len = 0;
	u8 *rxbuf;
	unsigned int j;
	int ret = -ETIMEDOUT;

	for (j = 0; j < 100; j++) {
		ret = me173x_sdio_readl(1, ME173X_HIF_CHISR, &reg);
		if (ret)
			break;
		if (reg & ME173X_CHISR_RX_DONE) {
			rx_len = ME173X_CHISR_RX_LEN(reg);
			ret = 0;
			break;
		}
		msleep(10);
	}
	dev_info(dev, "%s CHISR=0x%08x rx_len=%u poll_ret=%d\n",
		 tag, reg, rx_len, ret);
	if (ret || !rx_len || rx_len > 4096)
		return -ETIMEDOUT;

	rxbuf = kmalloc(rx_len, GFP_KERNEL);
	if (!rxbuf)
		return -ENOMEM;
	for (j = 0; j < rx_len; j++) {
		ret = me173x_sdio_readb(1, ME173X_HIF_CRDR, &rxbuf[j]);
		if (ret)
			break;
	}
	dev_info(dev, "%s RX %u bytes ret=%d head=%16ph\n",
		 tag, rx_len, ret, rxbuf);
	kfree(rxbuf);
	return ret ? ret : 0;
}

/* Send WMT_QUERY_STP with selectable HIF framing / write method,
 * then poll for the reply.
 */
static int me173x_stp_try_query(struct device *dev, const char *tag,
				int with_hif_hdr, int use_cmd53)
{
	static const u8 query[] = { 0x01, 0x04, 0x01, 0x00, 0x04 };
	u8 pkt[4 + 4 + sizeof(query) + 2];
	unsigned int stp_len = 4 + sizeof(query) + 2;
	unsigned int off = 0, total, j;
	u32 reg;
	int ret;

	if (with_hif_hdr) {
		pkt[off++] = stp_len & 0xff;
		pkt[off++] = (stp_len >> 8) & 0xff;
		pkt[off++] = 0;
		pkt[off++] = 0;
	}
	pkt[off++] = 0x80;
	pkt[off++] = (ME173X_STP_TYPE_WMT << 4) |
		     ((sizeof(query) >> 8) & 0x0f);
	pkt[off++] = sizeof(query) & 0xff;
	pkt[off++] = 0x00;
	memcpy(pkt + off, query, sizeof(query));
	off += sizeof(query);
	pkt[off++] = 0x00;
	pkt[off++] = 0x00;
	total = off;

	ret = me173x_sdio_readl(1, ME173X_HIF_CTFSR, &reg);
	dev_info(dev, "%s CTFSR before=0x%08x err=%d\n", tag, reg, ret);

	if (use_cmd53) {
		ret = me173x_sdio_write(1, ME173X_HIF_CTDR, pkt, total);
	} else {
		for (j = 0; j < total; j++) {
			ret = me173x_sdio_writeb(1, ME173X_HIF_CTDR, pkt[j]);
			if (ret)
				break;
		}
	}
	dev_info(dev, "%s TX %u bytes (hdr=%d cmd53=%d) ret=%d\n",
		 tag, total, with_hif_hdr, use_cmd53, ret);
	if (ret)
		return ret;

	ret = me173x_hif_poll_rx(dev, tag);
	me173x_sdio_readl(1, ME173X_HIF_CTFSR, &reg);
	dev_info(dev, "%s CTFSR after=0x%08x\n", tag, reg);
	return ret;
}

static int me173x_modem_work(void *data)
{
	static const struct {
		const char *name;
		unsigned int addr;
	} regs[] = {
		{ "CCIR", ME173X_HIF_CCIR },
		{ "CHLPCR", ME173X_HIF_CHLPCR },
		{ "CSDIOCSR", ME173X_HIF_CSDIOCSR },
		{ "CHCR", ME173X_HIF_CHCR },
		{ "CHISR", ME173X_HIF_CHISR },
		{ "CHIER", ME173X_HIF_CHIER },
		{ "CTFSR", ME173X_HIF_CTFSR },
		{ "CRPLR", ME173X_HIF_CRPLR },
	};
	struct device *dev = data;
	const struct firmware *fw;
	u8 v = 0;
	u32 reg;
	int i, ret;

	/* The glue enumerates the card from its init thread; poll
	 * briefly in case this module is loaded very early.
	 */
	for (i = 0; i < 100 && !me173x_sdio_ready(); i++)
		msleep(100);
	if (!me173x_sdio_ready()) {
		dev_err(dev, "MT6628 card not enumerated, giving up\n");
		goto out;
	}
	dev_info(dev, "MT6628 card present, enabling function 1\n");

	ret = me173x_sdio_enable_func1();
	dev_info(dev, "enable func1 ret=%d\n", ret);
	if (ret)
		goto out;

	/* Function-1 FBR block (vendor/device IDs live here). */
	for (i = 0; i < 0x10; i++) {
		ret = me173x_sdio_readb(1, 0x100 + i, &v);
		dev_info(dev, "FBR1[0x%02x]=0x%02x err=%d\n", i, v, ret);
		if (ret)
			break;
	}

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = me173x_sdio_readl(1, regs[i].addr, &reg);
		dev_info(dev, "HIF %s=0x%08x err=%d\n",
			 regs[i].name, reg, ret);
	}

	/* HIF interrupt-path bring-up: enable the status bits we poll
	 * (own-back, rx-done, tx-empty/threshold, fw-int indicator)
	 * and set the firmware-interrupt enable in CHLPCR.  STP packet
	 * traffic follows once this baseline is verified on chip.
	 */
	ret = me173x_sdio_readl(1, ME173X_HIF_CHIER, &reg);
	if (!ret) {
		reg |= ME173X_CHIER_INIT;
		ret = me173x_sdio_writel(1, ME173X_HIF_CHIER, reg);
	}
	dev_info(dev, "HIF CHIER init ret=%d\n", ret);

	ret = me173x_sdio_readl(1, ME173X_HIF_CHLPCR, &reg);
	if (!ret) {
		reg |= ME173X_CHLPCR_FW_INT_EN;
		reg &= ~BIT(8); /* no fw-own request: host owns the bus */
		ret = me173x_sdio_writel(1, ME173X_HIF_CHLPCR, reg);
	}
	dev_info(dev, "HIF CHLPCR init ret=%d\n", ret);

	msleep(1000);
	ret = me173x_sdio_readl(1, ME173X_HIF_CHIER, &reg);
	dev_info(dev, "HIF CHIER readback=0x%08x err=%d\n", reg, ret);
	ret = me173x_sdio_readl(1, ME173X_HIF_CHLPCR, &reg);
	dev_info(dev, "HIF CHLPCR readback=0x%08x err=%d\n", reg, ret);
	ret = me173x_sdio_readl(1, ME173X_HIF_CHISR, &reg);
	dev_info(dev, "HIF CHISR after init=0x%08x err=%d\n", reg, ret);

	/* STP parser resync, then try WMT_QUERY_STP framing variants
	 * until the chip answers.  The HIF FIFO window mechanics are
	 * not documented in the available sources, so each variant is
	 * attempted in turn with its own RX poll.
	 */
	{
		static const struct {
			const char *tag;
			int hdr;
			int cmd53;
		} attempts[] = {
			{ "cmd53+hif", 1, 1 },
			{ "cmd52+nohdr", 0, 0 },
			{ "cmd53+nohdr", 0, 1 },
		};
		unsigned int j, a;

		for (j = 0; j < 4; j++)
			me173x_sdio_writeb(1, ME173X_HIF_CTDR, 0x7f);
		msleep(100);
		dev_info(dev, "STP resync sent\n");
		me173x_hif_poll_rx(dev, "post-resync");

		for (a = 0; a < ARRAY_SIZE(attempts); a++) {
			ret = me173x_stp_try_query(dev, attempts[a].tag,
						   attempts[a].hdr,
						   attempts[a].cmd53);
			dev_info(dev, "attempt %s ret=%d\n",
				 attempts[a].tag, ret);
			if (!ret)
				break;
			msleep(100);
		}
	}

	ret = request_firmware(&fw, ME173X_MODEM_FW_PATCH, dev);
	if (ret) {
		dev_err(dev, "request_firmware(%s) failed %d\n",
			ME173X_MODEM_FW_PATCH, ret);
	} else {
		dev_info(dev, "firmware %s: %zu bytes, head %8ph\n",
			 ME173X_MODEM_FW_PATCH, fw->size, fw->data);
		release_firmware(fw);
	}

out:
	complete(&me173x_modem_done);
	return 0;
}

static int __init me173x_modem_init(void)
{
	init_completion(&me173x_modem_done);
	me173x_modem_task = kthread_run(me173x_modem_work, NULL,
					"me173x-modem");
	if (IS_ERR(me173x_modem_task))
		return PTR_ERR(me173x_modem_task);
	return 0;
}

static void __exit me173x_modem_exit(void)
{
	wait_for_completion(&me173x_modem_done);
}

module_init(me173x_modem_init);
module_exit(me173x_modem_exit);

MODULE_DESCRIPTION("MediaTek MT6628 combo chip (WiFi/BT/FM/GPS) driver for ASUS ME173X");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
