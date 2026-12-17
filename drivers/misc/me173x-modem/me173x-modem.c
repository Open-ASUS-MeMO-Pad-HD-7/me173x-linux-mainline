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
#define ME173X_CHISR_FW_OWN_BACK	BIT(0)
#define ME173X_CHISR_RX_DONE	BIT(1)
#define ME173X_CHISR_TX_EMPTY	BIT(2)
#define ME173X_CHISR_RX_LEN(reg)	((reg) >> 16)

/* STP-SDIO framing: 4-byte HIF header (LE16 length + reserved),
 * transfers are padded to a multiple of the 512-byte SDIO block.
 */
#define ME173X_STP_HIF_HDR_LEN	4
#define ME173X_STP_SDIO_BLK_SIZE	512

/* STP task indices (match the vendor planning: BT/FM/GPS/WIFI/WMT) */
#define ME173X_STP_TYPE_WMT	4

/* CHLPCR bits */
#define ME173X_CHLPCR_FW_INT_EN	BIT(0)
#define ME173X_CHLPCR_FW_OWN_REQ_SET	0x100
#define ME173X_CHLPCR_FW_OWN_REQ_CLR	0x200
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

	for (j = 0; j < 200; j++) {
		ret = me173x_sdio_readl(1, ME173X_HIF_CHISR, &reg);
		if (ret)
			break;
		if (reg & ME173X_CHISR_RX_DONE) {
			rx_len = ME173X_CHISR_RX_LEN(reg);
			ret = 0;
			break;
		}
		msleep(10); /* 200 iterations = 2 second RX window */
	}
	dev_info(dev, "%s CHISR=0x%08x rx_len=%u poll_ret=%d\n",
		 tag, reg, rx_len, ret);
	{
		u32 crplr = 0;

		me173x_sdio_readl(1, ME173X_HIF_CRPLR, &crplr);
		dev_info(dev, "%s CRPLR=0x%08x\n", tag, crplr);
	}
	if (ret || !rx_len || rx_len > 4096)
		return -ETIMEDOUT;

	rxbuf = kmalloc(rx_len, GFP_KERNEL);
	if (!rxbuf)
		return -ENOMEM;
	ret = me173x_sdio_read_fifo(1, ME173X_HIF_CRDR, rxbuf, rx_len);
	dev_info(dev, "%s RX %u bytes ret=%d head=%16ph\n",
		 tag, rx_len, ret, rxbuf);
	kfree(rxbuf);
	return ret ? ret : 0;
}

/* Blind-read 512 bytes from CRDR via CMD52 and report any nonzero
 * content: catches a reply even if RX_DONE/CRPLR semantics differ
 * from the header documentation.
 */
static void me173x_hif_blind_read(struct device *dev, const char *tag)
{
	u8 *buf;
	unsigned int j, nonzero = 0, first = 512;
	int ret = 0;

	buf = kmalloc(512, GFP_KERNEL);
	if (!buf)
		return;
	memset(buf, 0, 512);
	for (j = 0; j < 512; j++) {
		ret = me173x_sdio_readb(1, ME173X_HIF_CRDR, &buf[j]);
		if (ret)
			break;
		if (buf[j]) {
			nonzero++;
			if (first == 512)
				first = j;
		}
	}
	dev_info(dev, "%s blind CRDR ret=%d nonzero=%u first=%u head=%32ph\n",
		 tag, ret, nonzero, first, buf);
	kfree(buf);
}

static void me173x_hif_blind_read_at(struct device *dev, const char *tag,
				     unsigned int addr, unsigned int len)
{
	u8 *buf;
	unsigned int j, nonzero = 0, first = len;
	int ret = 0;

	buf = kmalloc(len, GFP_KERNEL);
	if (!buf)
		return;
	memset(buf, 0, len);
	for (j = 0; j < len; j++) {
		ret = me173x_sdio_readb(1, addr, &buf[j]);
		if (ret)
			break;
		if (buf[j]) {
			nonzero++;
			if (first == len)
				first = j;
		}
	}
	dev_info(dev, "%s blind@0x%02x ret=%d nonzero=%u first=%u head=%32ph\n",
		 tag, addr, ret, nonzero, first, buf);
	kfree(buf);
}

static int me173x_hif_own_acquire(struct device *dev);
static void me173x_hif_own_release(struct device *dev);

/* Poll for a reply while holding driver ownership, then read the
 * packet byte-wise from CRDR (CMD52 pops the FIFO one byte at a
 * time; the glue CMD53 byte-mode read path is unreliable).
 */
static int me173x_hif_poll_rx_owned(struct device *dev, const char *tag)
{
	u32 reg = 0, rx_len = 0;
	u8 *rxbuf;
	unsigned int j;
	int ret;

	ret = me173x_hif_own_acquire(dev);
	if (ret) {
		dev_info(dev, "%s owned-rx acquire ret=%d\n", tag, ret);
		return ret;
	}
	for (j = 0; j < 200 && !rx_len; j++) {
		u8 istat = 0;

		me173x_sdio_readb(0, 0x03, &istat);
		if (istat)
			dev_info(dev, "%s poll%u CCCR INT=0x%02x CHISRnext\n", tag, j, istat);
		ret = me173x_sdio_readl(1, ME173X_HIF_CHISR, &reg);
		if (ret)
			break;
		if (reg & ME173X_CHISR_RX_DONE)
			rx_len = ME173X_CHISR_RX_LEN(reg);
		else
			msleep(10);
	}
	dev_info(dev, "%s owned CHISR=0x%08x rx_len=%u ret=%d\n",
		 tag, reg, rx_len, ret);
	if (rx_len && rx_len <= 4096) {
		rxbuf = kmalloc(rx_len, GFP_KERNEL);
		if (rxbuf) {
			for (j = 0; j < rx_len; j++) {
				ret = me173x_sdio_readb(1, ME173X_HIF_CRDR,
							&rxbuf[j]);
				if (ret)
					break;
			}
			dev_info(dev, "%s RX %u bytes ret=%d head=%32ph\n",
				 tag, rx_len, ret, rxbuf);
			kfree(rxbuf);
		}
	}
	me173x_hif_own_release(dev);
	return rx_len ? 0 : -ETIMEDOUT;
}

/* Request HIF ownership from the firmware (CHLPCR FW_OWN_REQ_SET)
 * and wait for the hand-over (FW_OWN_BACK_INT in CHISR).  The vendor
 * STP-SDIO TX path always does this dance around the FIFO write;
 * without it the chip ignores CTDR traffic.
 */
/*
 * Ownership hand-shake, same protocol as the WLAN HIF on this chip
 * (nicpmSetDriverOwn/nicpmSetFirmOwn): to write the TX FIFO the host
 * needs driver ownership.  Writing FW_OWN_REQ_CLR asks the firmware
 * to hand the bus back; CHLPCR bit8 reads 1 (and CHISR raises
 * FW_OWN_BACK_INT) once ownership is transferred.  The CLR request
 * is re-issued periodically while waiting, like the vendor loop.
 * Release writes FW_OWN_REQ_SET and checks bit8 drops to 0.
 */
static int me173x_hif_own_acquire(struct device *dev)
{
	u32 chisr = 0, chlpcr = 0, ctfsr = 0;
	unsigned int j;
	bool found = false;
	int ret;

	ret = me173x_sdio_readl(1, ME173X_HIF_CHLPCR, &chlpcr);
	dev_info(dev, "own initial CHLPCR=0x%08x ret=%d\n", chlpcr, ret);
	if (ret)
		return ret;

	chlpcr |= ME173X_CHLPCR_FW_OWN_REQ_CLR;
	ret = me173x_sdio_writel(1, ME173X_HIF_CHLPCR, chlpcr);
	me173x_sdio_readl(1, ME173X_HIF_CHLPCR, &chlpcr);
	dev_info(dev, "own-clr write ret=%d CHLPCR=0x%08x\n", ret, chlpcr);

	for (j = 0; j < 200; j++) {
		ret = me173x_sdio_readl(1, ME173X_HIF_CHLPCR, &chlpcr);
		if (ret)
			break;
		ret = me173x_sdio_readl(1, ME173X_HIF_CHISR, &chisr);
		if (ret)
			break;
		{
			u8 istat = 0;

			me173x_sdio_readb(0, 0x03, &istat);
			if (istat)
				dev_info(dev, "own poll%u CCCR INT=0x%02x\n", j, istat);
		}
		if ((chlpcr & ME173X_CHLPCR_FW_OWN_REQ_SET) ||
		    (chisr & ME173X_CHISR_FW_OWN_BACK)) {
			found = true;
			break;
		}
		if (j % 50 == 49) {
			dev_info(dev, "own poll%u CHLPCR=0x%08x CHISR=0x%08x (re-clr)\n",
				 j, chlpcr, chisr);
			me173x_sdio_writel(1, ME173X_HIF_CHLPCR,
					   chlpcr | ME173X_CHLPCR_FW_OWN_REQ_CLR);
		}
		msleep(5);
	}
	dev_info(dev, "own-acquire found=%d CHLPCR=0x%08x CHISR=0x%08x polls=%u\n",
		 found, chlpcr, chisr, j);
	me173x_sdio_readl(1, ME173X_HIF_CTFSR, &ctfsr);
	dev_info(dev, "CTFSR after own-acquire=0x%08x\n", ctfsr);
	return found ? 0 : -ETIMEDOUT;
}

static void me173x_hif_own_release(struct device *dev)
{
	u32 reg = 0;
	int ret = me173x_sdio_readl(1, ME173X_HIF_CHLPCR, &reg);

	if (!ret) {
		reg |= ME173X_CHLPCR_FW_OWN_REQ_SET;
		ret = me173x_sdio_writel(1, ME173X_HIF_CHLPCR, reg);
	}
	me173x_sdio_readl(1, ME173X_HIF_CHLPCR, &reg);
	dev_info(dev, "own-release ret=%d CHLPCR=0x%08x\n", ret, reg);
}

/* Sample CHISR/CTFSR for a while, logging every change: shows
 * whether the firmware consumes the TX packet (TX_COMPLETE_COUNT,
 * TX_EMPTY, CTFSR returning towards 0) and when RX_DONE appears.
 */
static void me173x_hif_sample(struct device *dev, const char *tag,
			      int n, int ms)
{
	u32 chisr = 0xffffffff, ctfsr = 0xffffffff, nchisr, nctfsr;
	int i, ret;

	for (i = 0; i < n; i++) {
		ret = me173x_sdio_readl(1, ME173X_HIF_CHISR, &nchisr);
		if (ret)
			break;
		ret = me173x_sdio_readl(1, ME173X_HIF_CTFSR, &nctfsr);
		if (ret)
			break;
		if (nchisr != chisr || nctfsr != ctfsr) {
			chisr = nchisr;
			ctfsr = nctfsr;
			dev_info(dev, "%s sample%u CHISR=0x%08x CTFSR=0x%08x\n",
				 tag, i, chisr, ctfsr);
		}
		msleep(ms);
	}
}

/* CRC-16 (reflected poly 0x8005, init 0), as in the vendor
 * osal_crc16 used for STP packet trailers.
 */
static u16 me173x_stp_crc16(const u8 *data, unsigned int len)
{
	u16 crc = 0;
	unsigned int i;
	int bit;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
	}
	return crc;
}

/* Send a raw byte stream as one HIF packet (header + stream,
 * padded to 512), framed by the ownership dance.  Used for the
 * STP inband-reset sequence, which includes its own resync bytes.
 */
static int me173x_hif_send_raw(struct device *dev, const u8 *data,
			       unsigned int len)
{
	unsigned int padded = round_up(ME173X_STP_HIF_HDR_LEN + len,
				       ME173X_STP_SDIO_BLK_SIZE);
	u8 *pkt;
	unsigned int j;
	int ret;

	pkt = kzalloc(padded, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;
	pkt[0] = len & 0xff;
	pkt[1] = (len >> 8) & 0xff;
	memcpy(pkt + ME173X_STP_HIF_HDR_LEN, data, len);

	me173x_hif_own_acquire(dev);
	for (j = 0; j < padded; j++) {
		ret = me173x_sdio_writeb(1, ME173X_HIF_CTDR, pkt[j]);
		if (ret)
			break;
	}
	dev_info(dev, "RAW TX %u bytes (valid %u) ret=%d\n",
		 padded, ME173X_STP_HIF_HDR_LEN + len, ret);
	kfree(pkt);
	me173x_hif_own_release(dev);
	return ret;
}

/* Send one WMT payload as an STP packet (type WMT) over SDIO HIF:
 * own-acquire, HIF header + STP frame padded to 512 bytes written
 * byte-wise (CMD52) to CTDR, own-release.  CMD52 is used because
 * the glue CMD53 helper needs cur_blksize set (fixed separately).
 */
static int me173x_stp_send_wmt(struct device *dev, const u8 *payload,
			       unsigned int len, unsigned int pad_align,
			       bool acquire, bool hdr_len_includes_hdr,
			       bool use_cmd53)
{
	unsigned int stp_len = len + 6;
	unsigned int total = ME173X_STP_HIF_HDR_LEN + stp_len;
	unsigned int hif_len = hdr_len_includes_hdr ? total : stp_len;
	unsigned int padded = pad_align ? round_up(total, pad_align) : total;
	u8 *pkt;
	unsigned int j;
	u32 reg = 0;
	int ret;

	pkt = kzalloc(padded, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	pkt[0] = hif_len & 0xff;
	pkt[1] = (hif_len >> 8) & 0xff;
	pkt[4] = 0x80;
	pkt[5] = (ME173X_STP_TYPE_WMT << 4) | ((len >> 8) & 0x0f);
	pkt[6] = len & 0xff;
	/* pkt[7], the two trailing STP bytes and the padding stay 0. */
	memcpy(pkt + 8, payload, len);

	if (acquire)
		me173x_hif_own_acquire(dev);

	if (use_cmd53) {
		/* Byte-mode CMD53 in 256-byte chunks: the glue turns a
		 * single 512-byte write into block mode, which this
		 * HIF appears to ignore; the vendor helper uses
		 * sdio_writesb (byte mode) exclusively.
		 */
		for (j = 0; j < padded; j += 256) {
			unsigned int chunk = min(padded - j, 256U);

			ret = me173x_sdio_write_fifo(1, ME173X_HIF_CTDR,
						     pkt + j, chunk);
			if (ret)
				break;
		}
	} else {
		for (j = 0; j < padded; j++) {
			ret = me173x_sdio_writeb(1, ME173X_HIF_CTDR, pkt[j]);
			if (ret)
				break;
		}
	}
	if (ret)
		dev_err(dev, "CTDR write %u bytes failed %d\n", padded, ret);
	dev_info(dev, "STP TX %s %u bytes (valid %u) ret=%d\n",
		 use_cmd53 ? "fifo" : "bytes", padded, total, ret);
	kfree(pkt);
	if (ret) {
		if (acquire)
			me173x_hif_own_release(dev);
		return ret;
	}

	for (j = 0; j < 50; j++) {
		ret = me173x_sdio_readl(1, ME173X_HIF_CHISR, &reg);
		if (ret || (reg & ME173X_CHISR_FW_OWN_BACK))
			break;
		msleep(1);
	}
	dev_info(dev, "post-TX CHISR=0x%08x ret=%d\n", reg, ret);

	if (acquire)
		me173x_hif_own_release(dev);
	return 0;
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

	/* Programmatic HIF reset without a reboot: cycle func1 off
	 * and on through CCCR, then restore the 512-byte block size
	 * (function disable resets the HIF FSM and FIFO state).
	 */
	{
		u8 ioe = 0, ior = 0;
		unsigned int tries;

		ret = me173x_sdio_readb(0, 0x02, &ioe);
		if (!ret)
			ret = me173x_sdio_writeb(0, 0x02, ioe & ~BIT(1));
		dev_info(dev, "func1 disable ret=%d (ioe was 0x%02x)\n", ret, ioe);
		msleep(100);
		ret = me173x_sdio_writeb(0, 0x02, ioe | BIT(1));
		for (tries = 0; tries < 100; tries++) {
			me173x_sdio_readb(0, 0x03, &ior);
			if (ior & BIT(1))
				break;
			msleep(1);
		}
		dev_info(dev, "func1 re-enable ret=%d ior=0x%02x tries=%u\n",
			 ret, ior, tries);
		me173x_sdio_writeb(0, 0x110, 0x00);
		me173x_sdio_writeb(0, 0x111, 0x02);
		msleep(50);
	}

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

	/* Same dump via single CMD53 transactions: CTFSR/CRPLR read
	 * as 0 through byte assembly, check if word reads differ.
	 */
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u32 v53 = 0;

		ret = me173x_sdio_read(1, regs[i].addr, &v53, 4) ? -EIO : 0;
		dev_info(dev, "HIF53 %s=0x%08x err=%d\n",
			 regs[i].name, v53, ret);
	}

	/* Make sure a previous test did not leave func1 interrupts
	 * enabled in CCCR: with IEN set the chip holds the ownership
	 * transfer pending (bit8 never rises) because the host MSDC
	 * does not service in-band SDIO interrupts.
	 */
	{
		u8 ien = 0xff;

		ret = me173x_sdio_readb(0, 0x04, &ien);
		if (!ret)
			ret = me173x_sdio_writeb(0, 0x04, ien | BIT(1));
		dev_info(dev, "CCCR IEN set ret=%d (was 0x%02x)\n", ret, ien);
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

	/* Inband reset (raw, CMD52), then FRAG0 via CMD52 with
	 * CCCR func1 interrupt enabled and ack reads in the polls.
	 * With SDC_CFG_SDIOIDE on (glue enable_func1), the chip's
	 * in-band interrupt handshake should now complete.
	 */
	{
		static const u8 reset_payload[] = {
			0xC0, 0x01, 0xC0, 0xDE, 0x3E, 0xD1, 0xA7, 0xEF
		};
		u8 reset_pkt[8 + 4 + sizeof(reset_payload) + 2];
		const struct firmware *pfw = NULL;
		u8 *frag = NULL;
		u16 crc;
		int pfw_ret;

		memset(reset_pkt, 0x7f, 8);
		reset_pkt[8] = 0x80;
		reset_pkt[9] = (5 << 4) | ((sizeof(reset_payload) >> 8) & 0x0f);
		reset_pkt[10] = sizeof(reset_payload) & 0xff;
		reset_pkt[11] = (reset_pkt[8] + reset_pkt[9] + reset_pkt[10]) & 0xff;
		memcpy(reset_pkt + 12, reset_payload, sizeof(reset_payload));
		crc = me173x_stp_crc16(reset_payload, sizeof(reset_payload));
		reset_pkt[12 + sizeof(reset_payload)] = crc & 0xff;
		reset_pkt[12 + sizeof(reset_payload) + 1] = (crc >> 8) & 0xff;

		ret = me173x_hif_send_raw(dev, reset_pkt, sizeof(reset_pkt));
		dev_info(dev, "INBAND_RESET send ret=%d\n", ret);
		msleep(200);
		me173x_hif_blind_read(dev, "post-reset-ien");

		pfw_ret = request_firmware(&pfw, ME173X_MODEM_FW_PATCH, dev);
		if (pfw_ret || !pfw || pfw->size <= 28 + 1000) {
			dev_err(dev, "patch fw: ret=%d\n", pfw_ret);
			goto frag_out;
		}
		frag = kmalloc(5 + 1000, GFP_KERNEL);
		if (!frag)
			goto frag_out;
		{
			unsigned int cmdlen = 1 + 1000;

			frag[0] = 0x01;
			frag[1] = 0x01;
			frag[2] = cmdlen & 0xff;
			frag[3] = (cmdlen >> 8) & 0xff;
			frag[4] = 0x01; /* WMT_PATCH_FRAG_1ST */
			memcpy(frag + 5, pfw->data + 28, 1000);
		}
		ret = me173x_stp_send_wmt(dev, frag, 5 + 1000,
					  ME173X_STP_SDIO_BLK_SIZE,
					  true, false, false);
		dev_info(dev, "FRAG0-ien send ret=%d\n", ret);
		me173x_hif_sample(dev, "frag0-ien", 30, 100);
		ret = me173x_hif_poll_rx_owned(dev, "frag0-ien");
		dev_info(dev, "FRAG0-ien owned-rx ret=%d\n", ret);
		me173x_hif_blind_read(dev, "frag0-ien");
		kfree(frag);
frag_out:
		if (pfw)
			release_firmware(pfw);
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
