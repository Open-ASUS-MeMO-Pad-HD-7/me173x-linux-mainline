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
 * ME173X note: the MT6628 reports a single SDIO function in its
 * CMD5 OCR response, so the WMT/STP HIF is not reachable over SDIO
 * here.  The stock firmware runs STP over UART2 (ttyMT2 at 4 Mbaud,
 * mtk_stp_uart.ko + mtk_stp_wmt.ko) and uses SDIO function 1 only
 * for Wi-Fi.  This module currently drives the SDIO function 1
 * side; the UART/BGF side is a separate bring-up.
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
#include <linux/io.h>
#include <linux/firmware.h>
#include <linux/kthread.h>
#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/sched/signal.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/soc/mediatek/me173x-sdio.h>


#define ME173X_MODEM_FW_PATCH	"mt6628/mt6628_patch_e2_hdr.bin"

#define ME173X_SDIO_FN	1	/* MT6628 function 1 (role depends on card id) */
#define ME173X_SDIO_FN_BIT	BIT(ME173X_SDIO_FN)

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

static struct task_struct *me173x_modem_task;
static struct completion me173x_modem_done;
static DEFINE_MUTEX(me173x_modem_task_lock);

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
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHISR, &reg);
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

		me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CRPLR, &crplr);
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
		ret = me173x_sdio_readb(ME173X_SDIO_FN, ME173X_HIF_CRDR, &buf[j]);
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
		ret = me173x_sdio_readb(ME173X_SDIO_FN, addr, &buf[j]);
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
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHISR, &reg);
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
				ret = me173x_sdio_readb(ME173X_SDIO_FN, ME173X_HIF_CRDR,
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
	u32 chlpcr = 0;
	unsigned int j;
	bool found = false;
	int ret;

	ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHLPCR, &chlpcr);
	dev_info(dev, "own initial CHLPCR=0x%08x ret=%d\n", chlpcr, ret);
	if (ret)
		return ret;

	/* Vendor workaround: request driver ownership with a single CMD52
	 * write to the high byte of CHLPCR (FW_OWN_REQ_CLR is bit 9).
	 */
	ret = me173x_sdio_writeb(ME173X_SDIO_FN, ME173X_HIF_CHLPCR + 1,
				 ME173X_CHLPCR_FW_OWN_REQ_CLR >> 8);
	dev_info(dev, "own-clr write ret=%d\n", ret);
	if (ret)
		return ret;

	for (j = 0; j < 20000; j++) {
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHLPCR, &chlpcr);
		if (ret)
			break;
		if (chlpcr & ME173X_CHLPCR_FW_OWN_REQ_SET) {
			found = true;
			break;
		}
		if ((j % 200) == 199)
			me173x_sdio_writeb(ME173X_SDIO_FN, ME173X_HIF_CHLPCR + 1,
					   ME173X_CHLPCR_FW_OWN_REQ_CLR >> 8);
		udelay(500);
	}
	dev_info(dev, "own-acquire found=%d CHLPCR=0x%08x polls=%u\n",
		 found, chlpcr, j);
	return found ? 0 : -ETIMEDOUT;
}

static void me173x_hif_own_release(struct device *dev)
{
	u32 reg = 0;
	unsigned int j;
	int ret;

	ret = me173x_sdio_writeb(ME173X_SDIO_FN, ME173X_HIF_CHLPCR + 1,
				 ME173X_CHLPCR_FW_OWN_REQ_SET >> 8);
	for (j = 0; j < 10; j++) {
		if (me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHLPCR, &reg))
			break;
		if (!(reg & ME173X_CHLPCR_FW_OWN_REQ_SET))
			break;
		udelay(500);
	}
	dev_info(dev, "own-release ret=%d CHLPCR=0x%08x polls=%u\n",
		 ret, reg, j);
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
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHISR, &nchisr);
		if (ret)
			break;
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CTFSR, &nctfsr);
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
		ret = me173x_sdio_writeb(ME173X_SDIO_FN, ME173X_HIF_CTDR, pkt[j]);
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
			ret = me173x_sdio_writeb(ME173X_SDIO_FN, ME173X_HIF_CTDR, pkt[j]);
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
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHISR, &reg);
		if (ret || (reg & ME173X_CHISR_FW_OWN_BACK))
			break;
		msleep(1);
	}
	dev_info(dev, "post-TX CHISR=0x%08x ret=%d\n", reg, ret);

	if (acquire)
		me173x_hif_own_release(dev);
	return 0;
}

#define ME173X_GPIO_BASE	0x10005000
#define ME173X_GPIO_SIZE	0x1000

static void me173x_probe_pins(struct device *dev)
{
	void __iomem *gpio;
	u32 mode, dir, dout, din;

	gpio = ioremap(ME173X_GPIO_BASE, ME173X_GPIO_SIZE);
	if (!gpio) {
		dev_info(dev, "gpio ioremap failed\n");
		return;
	}
	/* MTK GPIO layout: MODE 4 bits/pin at 0x000, DIR/DOUT/DIN one
	 * bit per pin at 0x400/0x800/0xA00.  Pins 69/70 (UART2) share
	 * mode word 0x20 at shifts 20 and 24.
	 */
	mode = readl(gpio + 0x20);
	dir = readl(gpio + 0x400 + (69 / 32) * 4);
	dout = readl(gpio + 0x800 + (69 / 32) * 4);
	din = readl(gpio + 0xa00 + (69 / 32) * 4);
	dev_info(dev, "GPIO69/70: MODE_0x20=0x%08x (pin69=%u pin70=%u) DIR=0x%08x DOUT=0x%08x DIN=0x%08x\n",
		 mode, (mode >> 20) & 0xf, (mode >> 24) & 0xf,
		 dir, dout, din);
	iounmap(gpio);
}

static void me173x_uart_putc(void __iomem *uart, u8 c)
{
	int n;

	for (n = 0; n < 20000; n++) {
		if (readl(uart + 0x14) & 0x20) {	/* THRE */
			writel(c, uart + 0x00);
			return;
		}
		udelay(1);
	}
}

/* STP UART frame (vendor stp_core.c fullset mode):
 * [0x80 | seq<<3 | ack, type<<4 | len_hi, len_lo,
 *  sum of the first three] payload, crc16(payload) little endian.
 */
static void me173x_uart_send_stp(void __iomem *uart, const u8 *payload,
				 unsigned int len, u8 type, u8 seq, u8 ack,
				 int hdr3_zero)
{
	u8 hdr[4];
	u16 crc = me173x_stp_crc16(payload, len);
	unsigned int k;

	hdr[0] = 0x80 | (seq << 3) | ack;
	hdr[1] = (type << 4) | ((len >> 8) & 0x0f);
	hdr[2] = len & 0xff;
	hdr[3] = hdr3_zero ? 0 : (hdr[0] + hdr[1] + hdr[2]);
	for (k = 0; k < 4; k++)
		me173x_uart_putc(uart, hdr[k]);
	for (k = 0; k < len; k++)
		me173x_uart_putc(uart, payload[k]);
	me173x_uart_putc(uart, crc & 0xff);
	me173x_uart_putc(uart, crc >> 8);
	pr_info("me173x-modem: UART STP TX hdr=%*ph payload=%*ph crc=0x%04x\n",
		4, hdr, len, payload, crc);
}


/* ---- STP over UART with seq/ack (vendor stp_core fullset mode) ---- */
struct me173x_uart_stp {
	void __iomem *uart;
	u8 seq;
	u8 ack;
};

static void me173x_uart_stp_send(struct me173x_uart_stp *st,
				  const u8 *payload, unsigned int len)
{
	u8 hdr[4];
	u16 crc = me173x_stp_crc16(payload, len);
	unsigned int k;

	hdr[0] = 0x80 | (st->seq << 3) | st->ack;
	hdr[1] = (4 << 4) | ((len >> 8) & 0x0f);	/* type 4 = WMT */
	hdr[2] = len & 0xff;
	hdr[3] = hdr[0] + hdr[1] + hdr[2];
	for (k = 0; k < 4; k++)
		me173x_uart_putc(st->uart, hdr[k]);
	for (k = 0; k < len; k++)
		me173x_uart_putc(st->uart, payload[k]);
	me173x_uart_putc(st->uart, crc & 0xff);
	me173x_uart_putc(st->uart, crc >> 8);
	st->seq = (st->seq + 1) & 7;
}

static int me173x_uart_recv_byte(struct me173x_uart_stp *st,
				 unsigned long deadline)
{
	while (time_before(jiffies, deadline)) {
		if (readl(st->uart + 0x14) & 1)
			return readl(st->uart + 0x00) & 0xff;
		udelay(50);
	}
	return -ETIMEDOUT;
}

/* Receive one STP frame.  Returns payload length (>=0), or -ETIMEDOUT.
 * Ack-only frames (len 0) return 0.  CRC bytes are consumed but not
 * verified (the ROM sends zero CRC placeholders).
 */
static int me173x_uart_stp_recv(struct me173x_uart_stp *st, u8 *payload,
				unsigned int cap, u8 *type_out,
				unsigned int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	int b0, b1, b2, b3, len, i;

	do {
		b0 = me173x_uart_recv_byte(st, deadline);
		if (b0 < 0)
			return -ETIMEDOUT;
	} while (!(b0 & 0x80));

	b1 = me173x_uart_recv_byte(st, deadline);
	b2 = me173x_uart_recv_byte(st, deadline);
	b3 = me173x_uart_recv_byte(st, deadline);
	if (b1 < 0 || b2 < 0 || b3 < 0)
		return -ETIMEDOUT;
	(void)b3;

	*type_out = (b1 >> 4) & 0xf;
	st->ack = (b0 >> 3) & 7;
	len = ((b1 & 0xf) << 8) | b2;
	if (len > cap) {
		int k;

		pr_info("me173x-modem: STP oversized frame type %u len %d, draining\n",
			*type_out, len);
		for (k = 0; k < len + 2; k++) {
			if (me173x_uart_recv_byte(st, deadline) < 0)
				return -ETIMEDOUT;
		}
		return -EOVERFLOW;
	}
	for (i = 0; i < len; i++) {
		int c = me173x_uart_recv_byte(st, deadline);

		if (c < 0)
			return -ETIMEDOUT;
		payload[i] = c;
	}
	for (i = 0; i < 2; i++) {
		if (me173x_uart_recv_byte(st, deadline) < 0)
			return -ETIMEDOUT;
	}
	return len;
}

static int me173x_uart_wmt_xchg(struct device *dev,
				struct me173x_uart_stp *st,
				const u8 *cmd, unsigned int cmd_len,
				const u8 *evt_expect, unsigned int evt_len,
				unsigned int timeout_ms)
{
	u8 payload[1024];
	u8 type;
	int len, tries;

	me173x_uart_stp_send(st, cmd, cmd_len);
	for (tries = 0; tries < 64; tries++) {
		memset(payload, 0, sizeof(payload));
		len = me173x_uart_stp_recv(st, payload, sizeof(payload),
					   &type, timeout_ms);
		if (len == -EOVERFLOW)
			continue;
		if (len < 0) {
			dev_info(dev, "UART WMT xchg timeout (cmd %*ph)\n",
				 min_t(unsigned int, cmd_len, 10), cmd);
			return len;
		}
		if (len == 0)
			continue;	/* ack-only frame */
		if (type != 4) {
			dev_info(dev, "UART STP frame type %u len %d: %*ph\n",
				 type, len, (int)min_t(int, len, 320), payload);
			/* After the last patch fragment the chip sends
			 * STP info frames (a boot/exception dump) instead
			 * of the fragment EVT; treat them as segment
			 * completion, draining until the line is quiet.
			 */
			if (type == 5 && evt_len == 5 && evt_expect &&
			    evt_expect[0] == 0x02 && evt_expect[1] == 0x01) {
				for (;;) {
					int l2 = me173x_uart_stp_recv(st,
								      payload,
								      sizeof(payload),
								      &type, 700);

					if (l2 < 0)
						break;
					dev_info(dev, "UART STP drain type %u len %d: %*ph\n",
						 type, l2,
						 (int)min_t(int, l2, 320),
						 payload);
				}
				return len;
			}
			continue;
		}
		if (evt_expect) {
			if (len != (int)evt_len ||
			    memcmp(payload, evt_expect, evt_len)) {
				dev_info(dev,
					 "UART WMT evt mismatch got %d bytes %*ph expect %*ph\n",
					 len, (int)min_t(int, len, 64), payload,
					 (int)evt_len, evt_expect);
				return -EIO;
			}
		}
		if (!evt_expect || evt_len != 5)
			dev_info(dev, "UART WMT evt len=%d %*ph\n", len,
				 (int)min_t(int, len, 32), payload);
		return len;
	}
	dev_info(dev, "UART WMT xchg: no data frame\n");
	return -ETIMEDOUT;
}

static void me173x_uart_set_baud(void __iomem *uart, unsigned int baud)
{
	static const u16 fraction_L_mapping[] = {
		0, 1, 0x5, 0x15, 0x55, 0x57, 0x57, 0x77, 0x7F, 0xFF, 0xFF,
	};
	static const u16 fraction_M_mapping[] = {
		0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 3,
	};
	const unsigned int uartclk = 26000000;
	unsigned int quot, tmp, fraction;

	quot = DIV_ROUND_UP(uartclk, 256 * baud);
	if (!quot)
		quot = 1;
	tmp = (uartclk / (baud * quot)) - 1;
	fraction = ((uartclk * 100) / baud / quot) % 100;
	fraction = DIV_ROUND_CLOSEST(fraction, 10);

	writel(0x80, uart + 0x0c);
	writel(quot & 0xff, uart + 0x00);
	writel((quot >> 8) & 0xff, uart + 0x04);
	writel(0x03, uart + 0x0c);
	/* 8250_mtk highspeed mode (baud >= 115200): HS=3, sample
	 * count/point and fractional divisor registers.  Without
	 * FRACDIV the wire baud at 4000000 is off by ~8% and the
	 * chip cannot receive.
	 */
	writel(0x03, uart + 0x24);
	writel(tmp, uart + 0x28);
	writel((tmp >> 1) - 1, uart + 0x2c);
	writel(fraction_L_mapping[fraction], uart + 0x54);
	writel(fraction_M_mapping[fraction], uart + 0x58);
	writel(0x07, uart + 0x08);
}

/* Vendor mt6628_patch_dwn(): PATCH_ADDRESS, then per-patch
 * PATCH_P_ADDRESS (address = patchVer bytes at header offset 24),
 * then the body (file minus 28-byte header) in 1000-byte fragments.
 */
static const u8 me173x_patch_address_cmd[] = {
	0x01, 0x08, 0x10, 0x00, 0x01, 0x01, 0x00, 0x01,
	0xD4, 0x01, 0x09, 0xF0, 0x00, 0x00, 0x00, 0x00,
	0xff, 0xff, 0xff, 0xff,
};
static const u8 me173x_patch_p_address_cmd[] = {
	0x01, 0x08, 0x10, 0x00, 0x01, 0x01, 0x00, 0x01,
	0x48, 0x03, 0x09, 0xF0, 0x00, 0x00, 0x00, 0x00,
	0xff, 0xff, 0xff, 0xff,
};
static const u8 me173x_patch_address_evt[] = {
	0x02, 0x08, 0x04, 0x00, 0x00, 0x00, 0x00, 0x01,
};
static const u8 me173x_patch_frag_evt[] = { 0x02, 0x01, 0x01, 0x00, 0x00 };

static void me173x_combo_reset(struct device *dev);

static int me173x_uart_patch_download(struct device *dev,
				      void __iomem *uart)
{
	static const char *const patch_names[] = {
		"mt6628/mt6628_patch_e2_0_hdr.bin",
		"mt6628/mt6628_patch_e2_1_hdr.bin",
	};
	static const u8 query_baud_cmd[] = { 0x01, 0x04, 0x01, 0x00, 0x02 };
	static const u8 query_baud_evt_115200[] = {
		0x02, 0x04, 0x06, 0x00, 0x00, 0x02, 0x00, 0xC2, 0x01, 0x00,
	};
	static const u8 set_baud_cmd[] = {
		0x01, 0x04, 0x05, 0x00, 0x01, 0x00, 0x09, 0x3D, 0x00,
	};	/* 9 bytes: hdr + subtype + baud32 LE (MSB=flow off) */
	static const u8 set_baud_evt[] = { 0x02, 0x04, 0x02, 0x00, 0x00, 0x01 };
	static const u8 query_baud_evt_4m[] = {
		0x02, 0x04, 0x06, 0x00, 0x00, 0x02, 0x00, 0x09, 0x3D, 0x00,
	};
	static const u8 reset_cmd[] = { 0x01, 0x07, 0x01, 0x00, 0x04 };
	static const u8 reset_evt[] = { 0x02, 0x07, 0x01, 0x00, 0x00 };
	static const u8 set_stp_cmd[] = {
		0x01, 0x04, 0x05, 0x00, 0x03, 0xDF, 0x0E, 0x68, 0x01,
	};
	/* Observed on this firmware at 4 Mbaud (vendor header says
	 * opcode 0x04; chip replies 0x03 with subtype 03).
	 */
	static const u8 set_stp_evt[] = { 0x02, 0x03, 0x02, 0x00, 0x00, 0x03 };
	static const u8 query_stp_cmd[] = { 0x01, 0x04, 0x01, 0x00, 0x04 };
	static const u8 query_stp_evt_uart[] = {
		0x02, 0x04, 0x06, 0x00, 0x00, 0x04, 0xDF, 0x0E, 0x68, 0x01,
	};
	struct me173x_uart_stp st = { .uart = uart, .seq = 0, .ack = 0 };
	unsigned int pi;
	int ret;

	/* Reset the chip so its STP seq state and baud rate are
	 * deterministic (ROM: seq 0, 115200).  The ROM does not
	 * answer QUERY_BAUD/SET_BAUD (those are firmware commands);
	 * it accepts PATCH_ADDRESS directly, so download at 115200.
	 */
	me173x_combo_reset(dev);
	mdelay(200);
	me173x_uart_set_baud(uart, 115200);

	for (pi = 0; pi < ARRAY_SIZE(patch_names); pi++) {
		const struct firmware *fw;
		const u8 *body;
		unsigned int body_len, off, frag_no = 0, frag_total;
		u8 pcmd[20];

		ret = request_firmware(&fw, patch_names[pi], dev);
		if (ret) {
			dev_err(dev, "UART patch: request_firmware(%s) failed %d\n",
				patch_names[pi], ret);
			return ret;
		}
		if (fw->size < 28) {
			dev_err(dev, "UART patch: %s too small (%zu)\n",
				patch_names[pi], fw->size);
			release_firmware(fw);
			return -EINVAL;
		}
		body = fw->data + 28;
		body_len = fw->size - 28;

		ret = me173x_uart_wmt_xchg(dev, &st, me173x_patch_address_cmd,
					   sizeof(me173x_patch_address_cmd),
					   me173x_patch_address_evt,
					   sizeof(me173x_patch_address_evt),
					   2000);
		if (ret < 0)
			goto out_fw;

		memcpy(pcmd, me173x_patch_p_address_cmd, sizeof(pcmd));
		memcpy(pcmd + 12, fw->data + 24, 4);
		/* The launcher extracts the download seq from the low
		 * nibble of patchVer byte 0 and zeroes that byte before
		 * passing the remaining three as the load address
		 * (0x00085000 for both e2 segments).  Sending the raw
		 * odd address (0x85021) makes the chip abort on jump.
		 */
		pcmd[12] = 0;
		dev_info(dev, "UART patch %s: addr=%*ph body=%u\n",
			 patch_names[pi], 4, fw->data + 24, body_len);
		ret = me173x_uart_wmt_xchg(dev, &st, pcmd, sizeof(pcmd),
					   me173x_patch_address_evt,
					   sizeof(me173x_patch_address_evt),
					   2000);
		if (ret < 0)
			goto out_fw;

		frag_total = (body_len + 999) / 1000;
		for (off = 0; off < body_len; off += 1000) {
			unsigned int frag_len = min(body_len - off, 1000u);
			unsigned int len = 1 + frag_len;
			u8 *pkt = kmalloc(5 + frag_len, GFP_KERNEL);

			if (!pkt) {
				ret = -ENOMEM;
				goto out_fw;
			}
			pkt[0] = 0x01;
			pkt[1] = 0x01;
			pkt[2] = len & 0xff;
			pkt[3] = (len >> 8) & 0xff;
			pkt[4] = (off + frag_len >= body_len) ? 3 :
				 (frag_no == 0 ? 1 : 2);
			memcpy(pkt + 5, body + off, frag_len);
			ret = me173x_uart_wmt_xchg(dev, &st, pkt,
						   5 + frag_len,
						   me173x_patch_frag_evt,
						   sizeof(me173x_patch_frag_evt),
						   3000);
			kfree(pkt);
			if (ret < 0) {
				dev_err(dev, "UART patch %s frag %u/%u failed %d\n",
					patch_names[pi], frag_no,
					frag_total, ret);
				goto out_fw;
			}
			frag_no++;
		}
		dev_info(dev, "UART patch %s downloaded (%u frags)\n",
			 patch_names[pi], frag_no);
out_fw:
		release_firmware(fw);
		if (ret < 0)
			return ret;
	}

	ret = me173x_uart_wmt_xchg(dev, &st, reset_cmd, sizeof(reset_cmd),
				   reset_evt, sizeof(reset_evt), 2000);
	if (ret < 0)
		return ret;
	dev_info(dev, "UART patch: chip reset done, firmware running\n");

	/* Firmware STP state starts fresh after reset.  Confirm the
	 * 115200 link, switch to 4000000 baud, then set STP UART mode
	 * (vendor init_table_4/5).
	 */
	st.seq = 0;
	st.ack = 0;
	/* Drain whatever the chip emits while booting (up to 2s of
	 * quiet), then set STP mode before baud negotiation.
	 */
	{
		u8 payload[256];
		u8 type;
		int l2, n;

		for (n = 0; n < 32; n++) {
			memset(payload, 0, sizeof(payload));
			l2 = me173x_uart_stp_recv(&st, payload,
						  sizeof(payload),
						  &type, 700);
			if (l2 == -ETIMEDOUT)
				break;
			if (l2 == -EOVERFLOW)
				continue;
			if (l2 < 0)
				break;
			dev_info(dev, "UART post-reset frame type %u len %d: %*ph\n",
				 type, l2, (int)min_t(int, l2, 64), payload);
		}
	}
	ret = me173x_uart_wmt_xchg(dev, &st, set_baud_cmd,
				   sizeof(set_baud_cmd),
				   set_baud_evt, sizeof(set_baud_evt), 2000);
	if (ret < 0)
		return ret;
	me173x_uart_set_baud(uart, 4000000);
	mdelay(200);
	st.seq = 0;
	st.ack = 0;
	dev_info(dev, "UART patch: baud switched to 4000000\n");

	ret = me173x_uart_wmt_xchg(dev, &st, set_stp_cmd,
				   sizeof(set_stp_cmd),
				   set_stp_evt, sizeof(set_stp_evt), 2000);
	if (ret < 0)
		return ret;
	dev_info(dev, "UART patch: STP mode set\n");


	/* Accept either STP options report (default 0x11 or UART
	 * 0x01680EDF) and log it above via the evt dump.
	 */
	ret = me173x_uart_wmt_xchg(dev, &st, query_stp_cmd,
				   sizeof(query_stp_cmd),
				   NULL, 0, 2000);
	if (ret < 0)
		return ret;
	dev_info(dev, "UART patch: STP UART mode set, chip ready\n");
	return 0;
}

#define ME173X_PERI_BASE	0x10003000	/* MT8125 PERICFG phys;
					 * vendor 0xF0003000 is their
					 * static virt mapping */
#define ME173X_PERI_PDN0_CLR	0x0010
#define ME173X_PERI_PDN0_STA	0x0018
#define ME173X_UART2_BASE	0x11008000
#define ME173X_UART2_CLK_BIT	23	/* MT_CG_PERI0_UART1 */

/* Bring-up stages, gated by the stage_mask module parameter so a
 * wedging step can be isolated without recompiling.  -1 runs all.
 */
#define ME173X_STAGE_PERI	(1 << 0)
#define ME173X_STAGE_GPIO	(1 << 1)
#define ME173X_STAGE_UART	(1 << 2)
#define ME173X_STAGE_SDIO_DUMP	(1 << 3)
#define ME173X_STAGE_SDIO_EN	(1 << 4)
#define ME173X_STAGE_SDIO_XCH	(1 << 5)
#define ME173X_STAGE_UART_PATCH	(1 << 6)

static int stage_mask = -1;
module_param(stage_mask, int, 0644);
MODULE_PARM_DESC(stage_mask,
		 "Bitmask of bring-up stages to run: 1=PERI gate, 2=GPIO mux, 4=UART init/listen/sweep TX, 8=SDIO dump, 16=SDIO enable, 32=STP exchanges, 64=UART patch download (default -1 = all)");

static bool me173x_stage_on(int bit)
{
	return stage_mask < 0 || (stage_mask & bit);
}

static int combo_reset;
module_param(combo_reset, int, 0644);
MODULE_PARM_DESC(combo_reset, "Pulse the MT6628 reset GPIO before bring-up");
static int start_delay_ms = 3000;
module_param(start_delay_ms, int, 0644);
MODULE_PARM_DESC(start_delay_ms,
		 "Delay in ms before bring-up starts (avoids the boot IO storm)");

static int combo_pmu = -1;
module_param(combo_pmu, int, 0644);
MODULE_PARM_DESC(combo_pmu, "Drive the MT6628 PMU enable GPIO (176) to this level");

static void me173x_combo_reset(struct device *dev)
{
	void __iomem *gpio;

	gpio = ioremap(ME173X_GPIO_BASE, ME173X_GPIO_SIZE);
	if (!gpio) {
		dev_info(dev, "combo reset: gpio ioremap failed\n");
		return;
	}
#define CR_MODE_OFF(pin)	(0xC00 + ((pin) / 5) * 16)
#define CR_MODE_SHIFT(pin)	(((pin) % 5) * 3)
#define CR_WORD_OFF(pin)	(((pin) / 16) * 16)
#define CR_BIT(pin)		((pin) % 16)
#define CR_GPIO_OUT(pin)	do { \
		writew(7 << CR_MODE_SHIFT(pin), gpio + CR_MODE_OFF(pin) + 8); \
		writew(0, gpio + CR_MODE_OFF(pin) + 4); \
		writew(BIT(CR_BIT(pin)), gpio + CR_WORD_OFF(pin) + 4); \
	} while (0)
#define CR_SET(pin)	writew(BIT(CR_BIT(pin)), gpio + 0x800 + CR_WORD_OFF(pin) + 4)
#define CR_CLR(pin)	writew(BIT(CR_BIT(pin)), gpio + 0x800 + CR_WORD_OFF(pin) + 8)

	/* Vendor mtk_wcn_cmb_hw_rst(): PMU low + RST low (off time),
	 * PMU high (rst time), RST high (on time).  PMU_EN exists on
	 * both GPIO176 and GPIO174 on this board; drive both.
	 */
	CR_GPIO_OUT(225);
	CR_GPIO_OUT(176);
	CR_GPIO_OUT(174);
	dev_info(dev, "combo hw_rst: PMU176/174+RST225 low\n");
	CR_CLR(176);
	CR_CLR(174);
	CR_CLR(225);
	mdelay(20);
	CR_SET(176);
	CR_SET(174);
	mdelay(30);
	CR_SET(225);
	mdelay(50);
	dev_info(dev, "combo hw_rst done, RST dout=%u PMU176 dout=%u\n",
		 (readw(gpio + 0x800 + CR_WORD_OFF(225)) >> CR_BIT(225)) & 1,
		 (readw(gpio + 0x800 + CR_WORD_OFF(176)) >> CR_BIT(176)) & 1);
	if (combo_pmu >= 0) {
		if (combo_pmu)
			CR_SET(176);
		else
			CR_CLR(176);
		dev_info(dev, "combo PMU176 driven to %d\n", combo_pmu);
	}
	iounmap(gpio);
#undef CR_GPIO_OUT
#undef CR_SET
#undef CR_CLR
#undef CR_MODE_OFF
#undef CR_MODE_SHIFT
#undef CR_WORD_OFF
#undef CR_BIT
}

static void me173x_uart_probe(struct device *dev)
{
	void __iomem *peri, *gpio, *uart;
	u32 sta;
	int got;

	if (me173x_stage_on(ME173X_STAGE_PERI)) {
	peri = ioremap(ME173X_PERI_BASE, 0x100);
	if (!peri) {
		dev_info(dev, "peri ioremap failed\n");
		return;
	}
	sta = readl(peri + ME173X_PERI_PDN0_STA);
	writel(BIT(ME173X_UART2_CLK_BIT), peri + ME173X_PERI_PDN0_CLR);
	dev_info(dev, "UART2 clk: STA 0x%08x -> 0x%08x\n", sta,
		 readl(peri + ME173X_PERI_PDN0_STA));
	iounmap(peri);
	}

	if (me173x_stage_on(ME173X_STAGE_GPIO)) {
	gpio = ioremap(ME173X_GPIO_BASE, ME173X_GPIO_SIZE);
	if (!gpio) {
		dev_info(dev, "gpio ioremap failed\n");
		return;
	}
	/* MT6589 GPIO: MODE 3 bits/pin, 5 pins per VAL_REGS at 0x0C00;
	 * DIR/PULLEN/PULLSEL/IES/DOUT/DIN are 1 bit/pin, 16 pins per
	 * VAL_REGS at 0x0000/0x0200/0x0400/0x0100/0x0800/0x0A00.
	 * Each VAL_REGS has val at +0, set at +4, rst at +8.
	 * GPIO69 = URXD2, GPIO70 = UTXD2, both mode 1.
	 */
#define GP_MODE_OFF(pin)	(0xC00 + ((pin) / 5) * 16)
#define GP_MODE_SHIFT(pin)	(((pin) % 5) * 3)
#define GP_WORD_OFF(base, pin)	((base) + ((pin) / 16) * 16)
#define GP_BIT(pin)		((pin) % 16)
	writew(7 << GP_MODE_SHIFT(69), gpio + GP_MODE_OFF(69) + 8);
	writew(1 << GP_MODE_SHIFT(69), gpio + GP_MODE_OFF(69) + 4);
	writew(7 << GP_MODE_SHIFT(70), gpio + GP_MODE_OFF(70) + 8);
	writew(1 << GP_MODE_SHIFT(70), gpio + GP_MODE_OFF(70) + 4);
	/* RX: input, input-enable, pull-up.  TX: output, idle high. */
	writew(BIT(GP_BIT(69)), gpio + GP_WORD_OFF(0x000, 69) + 8);
	writew(BIT(GP_BIT(69)), gpio + GP_WORD_OFF(0x100, 69) + 4);
	writew(BIT(GP_BIT(69)), gpio + GP_WORD_OFF(0x200, 69) + 4);
	writew(BIT(GP_BIT(69)), gpio + GP_WORD_OFF(0x400, 69) + 4);
	writew(BIT(GP_BIT(70)), gpio + GP_WORD_OFF(0x000, 70) + 4);
	writew(BIT(GP_BIT(70)), gpio + GP_WORD_OFF(0x800, 70) + 4);
	dev_info(dev, "UART2 pins: mode69=%u mode70=%u dir=0x%04x dout=0x%04x\n",
		 (readw(gpio + GP_MODE_OFF(69)) >> GP_MODE_SHIFT(69)) & 7,
		 (readw(gpio + GP_MODE_OFF(70)) >> GP_MODE_SHIFT(70)) & 7,
		 readw(gpio + GP_WORD_OFF(0x000, 69)),
		 readw(gpio + GP_WORD_OFF(0x800, 69)));
	iounmap(gpio);
	}

	if (me173x_stage_on(ME173X_STAGE_UART)) {
	uart = ioremap(ME173X_UART2_BASE, 0x400);
	if (!uart) {
		dev_info(dev, "uart2 ioremap failed\n");
		return;
	}
	dev_info(dev, "UART2 idle: LSR=0x%02x IIR=0x%02x MCR=0x%02x SCR=0x%02x HS=0x%02x\n",
		 readl(uart + 0x14) & 0xff, readl(uart + 0x08) & 0xff,
		 readl(uart + 0x10) & 0xff, readl(uart + 0x1c) & 0xff,
		 readl(uart + 0x24) & 0xff);

	writel(0x07, uart + 0x08);
	writel(0, uart + 0x04);
	writel(0x03, uart + 0x10);

	if (me173x_stage_on(ME173X_STAGE_UART_PATCH)) {
		int pret = me173x_uart_patch_download(dev, uart);

		dev_info(dev, "UART patch download ret=%d\n", pret);
	} else
	/* Listen at 115200 (divisor 14 from 26 MHz), then at 4 Mbaud
	 * with the MTK highspeed register (quot 1, 6 samples).
	 */
	{
		static const unsigned int rates[] = {
			115200, 230400, 460800, 921600,
			1500000, 2000000, 3000000, 4000000,
		};
		static const u8 patch_addr_cmd[] = {
			0x01, 0x08, 0x10, 0x00,
			0x01, 0x01, 0x00, 0x01,
			0xD4, 0x01, 0x09, 0xF0,
			0x00, 0x00, 0x00, 0x00,
		};
		unsigned int r;
		int v;

		for (r = 0; r < ARRAY_SIZE(rates); r++) {
			unsigned int baud = rates[r];
			unsigned int quot, sc, frac, sp;
			int n;

			quot = DIV_ROUND_UP(26000000, 256 * baud);
			if (!quot)
				quot = 1;
			sc = 26000000 / (baud * quot) - 1;
			frac = ((26000000u * 100) / baud / quot) % 100;
			sp = sc * frac / 100;

			writel(0x80, uart + 0x0c);
			writel(quot & 0xff, uart + 0x00);
			writel((quot >> 8) & 0xff, uart + 0x04);
			writel(0x03, uart + 0x0c);
			writel(0x03, uart + 0x24);
			writel(sc, uart + 0x28);
			writel(sp, uart + 0x2c);
			writel(0x07, uart + 0x08);

			for (v = 0; v < 2 && !got; v++) {
				me173x_uart_send_stp(uart, patch_addr_cmd,
						     sizeof(patch_addr_cmd),
						     4, 0, 0, v);
				got = 0;
				for (n = 0; n < 700 && got < 32; n++) {
				if (readl(uart + 0x14) & 1) {
					u8 c = readl(uart + 0x00) & 0xff;

					dev_info(dev,
						 "UART2 RX@%u[%d]=0x%02x '%c'\n",
						 baud, got, c,
						 (c >= 32 && c < 127) ? c : '.');
					got++;
					} else {
						udelay(200);
					}
				}
			}
			dev_info(dev, "UART2 sweep@%u got=%d\n", baud, got);
			if (got)
				break;
		}
	}
}
	}

static void me173x_dump_card_ids(struct device *dev)
{
	u8 ptr[3] = { 0 }, code, len, v[8];
	unsigned int addr;
	int ret, n, k;

	ret = me173x_sdio_readb(0, 0x09, &ptr[0]);
	ret |= me173x_sdio_readb(0, 0x0a, &ptr[1]);
	ret |= me173x_sdio_readb(0, 0x0b, &ptr[2]);
	addr = ptr[0] | (ptr[1] << 8) | (ptr[2] << 16);
	dev_info(dev, "CIS ptr=0x%06x ret=%d\n", addr, ret);
	for (n = 0; n < 64 && addr < 0x2000; n++) {
		if (me173x_sdio_readb(0, addr, &code))
			break;
		if (code == 0xff) {
			dev_info(dev, "CIS end at 0x%x\n", addr);
			break;
		}
		if (me173x_sdio_readb(0, addr + 1, &len))
			break;
		memset(v, 0, sizeof(v));
		for (k = 0; k < min_t(int, len, 8); k++)
			me173x_sdio_readb(0, addr + 2 + k, &v[k]);
		dev_info(dev, "CIS tpl[%d] @0x%x code=0x%02x len=%u data=%*ph\n",
			 n, addr, code, len, min_t(int, len, 8), v);
		addr += 2 + len;
	}

	for (n = 0; n < 3; n++) {
		u8 id[4] = { 0 }, bs[2] = { 0 }, cp[3] = { 0 };

		for (k = 0; k < 4; k++)
			me173x_sdio_readb(0, 0x100 * n + k, &id[k]);
		me173x_sdio_readb(0, 0x100 * n + 0x10, &bs[0]);
		me173x_sdio_readb(0, 0x100 * n + 0x11, &bs[1]);
		for (k = 0; k < 3; k++)
			me173x_sdio_readb(0, 0x100 * n + 0x09 + k, &cp[k]);
		dev_info(dev, "FBR%u id vendor=0x%04x device=0x%04x blk=0x%04x cis=0x%06x\n",
			 n, id[0] | (id[1] << 8), id[2] | (id[3] << 8),
			 bs[0] | (bs[1] << 8),
			 cp[0] | (cp[1] << 8) | (cp[2] << 16));
		if (n) {
			unsigned int a = cp[0] | (cp[1] << 8) | (cp[2] << 16);
			int t;

			for (t = 0; t < 24 && a && a < 0x4000; t++) {
				u8 c2, l2, d2[8] = { 0 };

				if (me173x_sdio_readb(0, a, &c2))
					break;
				if (c2 == 0xff)
					break;
				if (me173x_sdio_readb(0, a + 1, &l2))
					break;
				for (k = 0; k < min_t(int, l2, 8); k++)
					me173x_sdio_readb(0, a + 2 + k, &d2[k]);
				dev_info(dev, "  fn%u CIS @0x%x code=0x%02x len=%u data=%*ph\n",
					 n, a, c2, l2, min_t(int, l2, 8), d2);
				a += 2 + l2;
			}
		}
	}
}

static int me173x_enable_func1_raw(struct device *dev)
{
	u8 ioe = 0, ior = 0;
	unsigned int tries;
	int ret;

	ret = me173x_sdio_readb(0, 0x02, &ioe);
	dev_info(dev, "raw func%u enable: CCCR IOEx=0x%02x err=%d\n",
		 ME173X_SDIO_FN, ioe, ret);
	if (ret)
		return ret;

	if (!(ioe & ME173X_SDIO_FN_BIT)) {
		ret = me173x_sdio_writeb(0, 0x02, ioe | ME173X_SDIO_FN_BIT);
		dev_info(dev, "raw func%u enable: write IOEx ret=%d\n",
			 ME173X_SDIO_FN, ret);
		if (ret)
			return ret;
	}

	{
		u8 ioe2 = 0;

		me173x_sdio_readb(0, 0x02, &ioe2);
		dev_info(dev, "raw func%u enable: IOEx readback=0x%02x\n",
			 ME173X_SDIO_FN, ioe2);
	}
	for (tries = 0; tries < 20; tries++) {
		ret = me173x_sdio_readb(0, 0x03, &ior);
		if (tries == 0)
			dev_info(dev, "raw func%u enable: IORx first read=0x%02x ret=%d\n",
				 ME173X_SDIO_FN, ior, ret);
		if (ret)
			return ret;
		if (ior & ME173X_SDIO_FN_BIT)
			break;
		msleep(1);
	}
	dev_info(dev, "raw func%u enable: IORx=0x%02x tries=%u\n",
		 ME173X_SDIO_FN, ior, tries);
	if (!(ior & ME173X_SDIO_FN_BIT))
		return -ETIMEDOUT;

	/* FBR block size 512 for the STP HIF window. */
	me173x_sdio_writeb(0, 0x100 * ME173X_SDIO_FN + 0x10, 0x00);
	me173x_sdio_writeb(0, 0x100 * ME173X_SDIO_FN + 0x11, 0x02);
	return 0;
}

static int me173x_dump_cccr(struct device *dev)
{
	u8 v = 0;
	int i, ret;

	for (i = 0; i < 0x10; i++) {
		ret = me173x_sdio_readb(0, i, &v);
		dev_info(dev, "CCCR[0x%02x]=0x%02x err=%d\n", i, v, ret);
		if (ret)
			return ret;
	}
	for (i = 0; i < 0x10; i++) {
		ret = me173x_sdio_readb(0, 0x100 * ME173X_SDIO_FN + i, &v);
		dev_info(dev, "FBR%u[0x%02x]=0x%02x err=%d\n",
			 ME173X_SDIO_FN, i, v, ret);
		if (ret)
			return ret;
	}
	return 0;
}

static int me173x_stp_exchange(struct device *dev, const char *tag,
			       const u8 *payload, unsigned int len)
{
	const unsigned int stp_len = 4 + len + 2;
	const unsigned int hif_len = 4 + stp_len;
	unsigned int xfer_len = round_up(hif_len, 4);
	unsigned int rx_len = 0, rx_xfer;
	u8 *pkt, *rxbuf;
	u32 chisr = 0, ctfsr = 0, crplr = 0, chlpcr = 0;
	unsigned int i;
	int ret;

	if (xfer_len > 512)
		xfer_len = round_up(xfer_len, 512);

	pkt = kzalloc(xfer_len, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	pkt[0] = hif_len & 0xff;
	pkt[1] = (hif_len >> 8) & 0xff;
	pkt[2] = 0;
	pkt[3] = 0;
	pkt[4] = 0x80;
	pkt[5] = (ME173X_STP_TYPE_WMT << 4) | ((len >> 8) & 0x0f);
	pkt[6] = len & 0xff;
	pkt[7] = 0;
	memcpy(pkt + 8, payload, len);

	ret = me173x_hif_own_acquire(dev);
	if (ret)
		goto out_free;

	me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHISR, &chisr);
	dev_info(dev, "%s pre-TX CHISR=0x%08x\n", tag, chisr);

	for (i = 0; i < xfer_len; i++) {
		ret = me173x_sdio_writeb(ME173X_SDIO_FN, ME173X_HIF_CTDR,
					 pkt[i]);
		if (ret)
			break;
	}
	dev_info(dev, "%s TX %u bytes (hif_len=%u, stp_len=%u, payload=%u) ret=%d\n",
		 tag, xfer_len, hif_len, stp_len, len, ret);
	if (ret)
		goto out_release;

	for (i = 0; i < 100; i++) {
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHISR, &chisr);
		if (ret)
			break;
		if (chisr)
			dev_info(dev, "%s poll%u CHISR=0x%08x\n", tag, i, chisr);
		if (chisr & ME173X_CHISR_RX_DONE) {
			rx_len = ME173X_CHISR_RX_LEN(chisr);
			break;
		}
		if (chisr & (ME173X_CHISR_TX_EMPTY | BIT(3)))
			msleep(2);
		else
			msleep(5);
	}
	me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CTFSR, &ctfsr);
	me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CRPLR, &crplr);
	me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHLPCR, &chlpcr);
	dev_info(dev, "%s result CHISR=0x%08x rx_len=%u CTFSR=0x%08x CRPLR=0x%08x CHLPCR=0x%08x\n",
		 tag, chisr, rx_len, ctfsr, crplr, chlpcr);

	if (rx_len > 0 && rx_len <= 4096 && !ret) {
		rx_xfer = round_up(rx_len, 4);
		if (rx_xfer > 512)
			rx_xfer = round_up(rx_xfer, 512);
		rxbuf = kzalloc(rx_xfer, GFP_KERNEL);
		if (rxbuf) {
			for (i = 0; i < rx_xfer; i++) {
				ret = me173x_sdio_readb(ME173X_SDIO_FN,
							ME173X_HIF_CRDR,
							&rxbuf[i]);
				if (ret)
					break;
			}
			dev_info(dev, "%s RX %u bytes ret=%d: %*ph\n",
				 tag, rx_len, ret,
				 (int)min_t(unsigned int, rx_len, 32), rxbuf);
			kfree(rxbuf);
		}
	}

out_release:
	me173x_hif_own_release(dev);
out_free:
	kfree(pkt);
	return ret;
}

static void me173x_dump_mem(struct device *dev, const char *tag, u32 addr, int len)
{
	u8 buf[64];
	int i, ret;

	if (len > sizeof(buf))
		len = sizeof(buf);
	for (i = 0; i < len; i++) {
		ret = me173x_sdio_readb(0, addr + i, &buf[i]);
		if (ret) {
			dev_info(dev, "%s read err at +0x%x: %d\n", tag, i, ret);
			len = i;
			break;
		}
	}
	dev_info(dev, "%s @0x%x len=%d: %*ph\n", tag, addr, len,
		 len, buf);
}

static int me173x_modem_work(void *data)
{
	static const u8 patch_addr_cmd[] = {
		0x01, 0x08, 0x10, 0x00, 0x01, 0x01, 0x00, 0x01,
		0xD4, 0x01, 0x09, 0xF0, 0x00, 0x00, 0x00, 0x00,
		0xff, 0xff, 0xff, 0xff,
	};
	struct device *dev = data;
	const struct firmware *fw;
	u32 reg = 0;
	int i, ret;

	{
		int slept = 0;

		while (slept < start_delay_ms && !kthread_should_stop()) {
			msleep(100);
			slept += 100;
		}
		if (kthread_should_stop())
			goto out;
	}

	if (combo_reset)
		me173x_combo_reset(dev);
	me173x_uart_probe(dev);

	for (i = 0; i < 100 && !me173x_sdio_ready(); i++)
		msleep(100);
	if (!me173x_sdio_ready()) {
		dev_err(dev, "MT6628 card not enumerated, giving up\n");
		goto out;
	}

	if (kthread_should_stop())
		goto out;

	if (me173x_stage_on(ME173X_STAGE_SDIO_DUMP)) {
		me173x_dump_card_ids(dev);
		me173x_probe_pins(dev);
	}

	if (!me173x_stage_on(ME173X_STAGE_SDIO_EN) &&
	    !me173x_stage_on(ME173X_STAGE_SDIO_XCH))
		goto out;
	ret = me173x_sdio_enable_func1();
	if (ret)
		ret = me173x_enable_func1_raw(dev);
	dev_info(dev, "enable fn%u ret=%d\n", ME173X_SDIO_FN, ret);
	if (ret)
		goto out;

	me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CCIR, &reg);
	dev_info(dev, "fn%u CCIR=0x%08x\n", ME173X_SDIO_FN, reg);

	if (kthread_should_stop())
		goto out;

	if (!me173x_stage_on(ME173X_STAGE_SDIO_XCH))
		goto out;

	ret = me173x_hif_own_acquire(dev);
	if (ret)
		goto out;

	if (kthread_should_stop())
		goto out;

	ret = me173x_sdio_writel(ME173X_SDIO_FN, ME173X_HIF_CHIER, 0xfffe);
	dev_info(dev, "CHIER write ret=%d\n", ret);

	if (kthread_should_stop())
		goto out;

	{
		static const u8 gen_hcr_read[] = {
			0x01, 0x08, 0x10, 0x00,
			0x02, 0x01, 0x00, 0x01,
			0x08, 0x00, 0x00, 0x80,
			0x00, 0x00, 0x00, 0x00,
			0xff, 0xff, 0xff, 0xff,
		};

		me173x_stp_exchange(dev, "gen_hcr", gen_hcr_read,
				   sizeof(gen_hcr_read));
	}

	me173x_stp_exchange(dev, "patch_addr", patch_addr_cmd,
			   sizeof(patch_addr_cmd));

	me173x_hif_own_release(dev);

	if (me173x_stage_on(ME173X_STAGE_SDIO_XCH)) {
	ret = request_firmware(&fw, ME173X_MODEM_FW_PATCH, dev);
	if (ret) {
		dev_err(dev, "request_firmware(%s) failed %d\n",
			ME173X_MODEM_FW_PATCH, ret);
	} else {
		dev_info(dev, "firmware %s: %zu bytes, head %8ph\n",
			 ME173X_MODEM_FW_PATCH, fw->size, fw->data);
		release_firmware(fw);
	}
	}

out:
	mutex_lock(&me173x_modem_task_lock);
	me173x_modem_task = NULL;
	mutex_unlock(&me173x_modem_task_lock);
	kthread_complete_and_exit(&me173x_modem_done, 0);
}

static int __init me173x_modem_init(void)
{
	init_completion(&me173x_modem_done);
	me173x_modem_task = kthread_run(me173x_modem_work, NULL,
					"me173x-modem");
	if (IS_ERR(me173x_modem_task)) {
		int err = PTR_ERR(me173x_modem_task);

		me173x_modem_task = NULL;
		return err;
	}
	return 0;
}

static void __exit me173x_modem_exit(void)
{
	struct task_struct *task;
	unsigned long timeout;

	/*
	 * Signal the worker (if it is still running) and wait for it
	 * with a timeout.  The worker NULLs me173x_modem_task under
	 * the mutex right before kthread_complete_and_exit(), so a
	 * non-NULL pointer here means the task is still valid to
	 * signal.  The bounded wait guarantees unload cannot wedge
	 * forever if the worker died without completing (the failure
	 * mode that previously hung rmmod in TASK_UNINTERRUPTIBLE).
	 * kthread_stop() is intentionally not used: the worker is
	 * one-shot and has normally already exited by unload time,
	 * and stopping an exited kthread dereferences its freed
	 * struct kthread.
	 */
	mutex_lock(&me173x_modem_task_lock);
	task = me173x_modem_task;
	if (task)
		send_sig(SIGTERM, task, 1);
	mutex_unlock(&me173x_modem_task_lock);

	timeout = wait_for_completion_timeout(&me173x_modem_done,
					      msecs_to_jiffies(10000));
	if (!timeout)
		pr_warn("me173x-modem: worker did not exit within 10s, unloading anyway\n");

	mutex_lock(&me173x_modem_task_lock);
	me173x_modem_task = NULL;
	mutex_unlock(&me173x_modem_task_lock);
}

module_init(me173x_modem_init);
module_exit(me173x_modem_exit);

MODULE_DESCRIPTION("MediaTek MT6628 combo chip (WiFi/BT/FM/GPS) driver for ASUS ME173X");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
