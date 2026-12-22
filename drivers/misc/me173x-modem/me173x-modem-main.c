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
#include "stp_exp.h"
#include "wmt_exp.h"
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
#include <linux/pci.h>
#include <linux/proc_fs.h>
#include <linux/vmalloc.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-fh.h>
#include <linux/uaccess.h>
#include <linux/kfifo.h>
#include <linux/tty.h>
#include <linux/tty_driver.h>
#include <linux/tty_flip.h>
#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>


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

/* ---- /proc/modem-log ----
 * Module-owned log ring: only the module writes, userspace has
 * read-only access (0444), and the entry disappears on unload.
 */
#define ME173X_LOG_SIZE	(64 * 1024)
static char g_modem_log[ME173X_LOG_SIZE];
static size_t g_modem_log_len;
static DEFINE_MUTEX(g_modem_log_lock);
static struct proc_dir_entry *g_modem_log_entry;

static void me173x_log(const char *fmt, ...)
{
	va_list ap;
	int n;

	mutex_lock(&g_modem_log_lock);
	if (g_modem_log_len > ME173X_LOG_SIZE - 512)
		g_modem_log_len = 0;	/* truncate oldest */
	va_start(ap, fmt);
	n = vsnprintf(g_modem_log + g_modem_log_len,
		      ME173X_LOG_SIZE - g_modem_log_len, fmt, ap);
	va_end(ap);
	if (n > 0)
		g_modem_log_len += min_t(size_t, n,
					 ME173X_LOG_SIZE - g_modem_log_len - 1);
	mutex_unlock(&g_modem_log_lock);
}

static ssize_t me173x_log_read(struct file *file, char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	ssize_t ret;

	mutex_lock(&g_modem_log_lock);
	ret = simple_read_from_buffer(ubuf, count, ppos, g_modem_log,
				      g_modem_log_len);
	mutex_unlock(&g_modem_log_lock);
	return ret;
}

static const struct proc_ops me173x_log_proc_ops = {
	.proc_read = me173x_log_read,
	.proc_lseek = default_llseek,
};

/* ---- /proc/nvram ----
 * Read-only view of the NVRAM partition (mmcblk0p3, backed by the
 * PMT __NODL_NVRAM area).  No mount: the 5 MiB image is loaded once
 * at module init and served with 0444 permissions.
 */
static u8 *g_nvram_buf;
static size_t g_nvram_len;
static struct proc_dir_entry *g_nvram_entry;
#define ME173X_NVRAM_WIFI_XTAL_OFF	0x06D

static int me173x_nvram_load(void)
{
	const size_t cap = 5 * 1024 * 1024;
	struct file *f;
	loff_t pos = 0;
	ssize_t n;

	f = filp_open("/dev/mmcblk0p3", O_RDONLY | O_LARGEFILE, 0);
	if (IS_ERR(f))
		return PTR_ERR(f);
	g_nvram_buf = vmalloc(cap);
	if (!g_nvram_buf) {
		filp_close(f, NULL);
		return -ENOMEM;
	}
	n = kernel_read(f, g_nvram_buf, cap, &pos);
	filp_close(f, NULL);
	if (n <= 0) {
		vfree(g_nvram_buf);
		g_nvram_buf = NULL;
		return n ? (int)n : -EIO;
	}
	g_nvram_len = n;
	return 0;
}

static ssize_t me173x_nvram_read(struct file *file, char __user *ubuf,
				size_t count, loff_t *ppos)
{
	if (!g_nvram_buf)
		return -EIO;
	return simple_read_from_buffer(ubuf, count, ppos, g_nvram_buf,
				       g_nvram_len);
}

static const struct proc_ops me173x_nvram_proc_ops = {
	.proc_read = me173x_nvram_read,
	.proc_lseek = default_llseek,
};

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
	me173x_log("%s CHISR=0x%08x rx_len=%u poll_ret=%d\n",
		 tag, reg, rx_len, ret);
	{
		u32 crplr = 0;

		me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CRPLR, &crplr);
		me173x_log("%s CRPLR=0x%08x\n", tag, crplr);
	}
	if (ret || !rx_len || rx_len > 4096)
		return -ETIMEDOUT;

	rxbuf = kmalloc(rx_len, GFP_KERNEL);
	if (!rxbuf)
		return -ENOMEM;
	ret = me173x_sdio_read_fifo(1, ME173X_HIF_CRDR, rxbuf, rx_len);
	me173x_log("%s RX %u bytes ret=%d head=%16ph\n",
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
	me173x_log("%s blind CRDR ret=%d nonzero=%u first=%u head=%32ph\n",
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
	me173x_log("%s blind@0x%02x ret=%d nonzero=%u first=%u head=%32ph\n",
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
		me173x_log("%s owned-rx acquire ret=%d\n", tag, ret);
		return ret;
	}
	for (j = 0; j < 200 && !rx_len; j++) {
		u8 istat = 0;

		me173x_sdio_readb(0, 0x03, &istat);
		if (istat)
			me173x_log("%s poll%u CCCR INT=0x%02x CHISRnext\n", tag, j, istat);
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHISR, &reg);
		if (ret)
			break;
		if (reg & ME173X_CHISR_RX_DONE)
			rx_len = ME173X_CHISR_RX_LEN(reg);
		else
			msleep(10);
	}
	me173x_log("%s owned CHISR=0x%08x rx_len=%u ret=%d\n",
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
			me173x_log("%s RX %u bytes ret=%d head=%32ph\n",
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
	me173x_log("own initial CHLPCR=0x%08x ret=%d\n", chlpcr, ret);
	if (ret)
		return ret;

	/* Vendor workaround: request driver ownership with a single CMD52
	 * write to the high byte of CHLPCR (FW_OWN_REQ_CLR is bit 9).
	 */
	ret = me173x_sdio_writeb(ME173X_SDIO_FN, ME173X_HIF_CHLPCR + 1,
				 ME173X_CHLPCR_FW_OWN_REQ_CLR >> 8);
	me173x_log("own-clr write ret=%d\n", ret);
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
	me173x_log("own-acquire found=%d CHLPCR=0x%08x polls=%u\n",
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
	me173x_log("own-release ret=%d CHLPCR=0x%08x polls=%u\n",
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
			me173x_log("%s sample%u CHISR=0x%08x CTFSR=0x%08x\n",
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
	me173x_log("RAW TX %u bytes (valid %u) ret=%d\n",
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
		me173x_log("CTDR write %u bytes failed %d\n", padded, ret);
	me173x_log("STP TX %s %u bytes (valid %u) ret=%d\n",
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
	me173x_log("post-TX CHISR=0x%08x ret=%d\n", reg, ret);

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
		me173x_log("gpio ioremap failed\n");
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
	me173x_log("GPIO69/70: MODE_0x20=0x%08x (pin69=%u pin70=%u) DIR=0x%08x DOUT=0x%08x DIN=0x%08x\n",
		 mode, (mode >> 20) & 0xf, (mode >> 24) & 0xf,
		 dir, dout, din);
	iounmap(gpio);
}

static unsigned int g_tx_pace_us;

static void me173x_uart_putc(void __iomem *uart, u8 c)
{
	int n;

	for (n = 0; n < 20000; n++) {
		if (readl(uart + 0x14) & 0x20) {	/* THRE */
			writel(c, uart + 0x00);
			if (g_tx_pace_us)
				udelay(g_tx_pace_us);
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
	me173x_log("me173x-modem: UART STP TX hdr=%*ph payload=%*ph crc=0x%04x\n",
		4, hdr, len, payload, crc);
}


/* ---- STP over UART: reliable layer (vendor stp_core fullset mode) ----
 *
 * Every data frame carries a 3-bit sequence number and an ack field.
 * The sender keeps up to ME173X_STP_WINSIZE frames in flight; the
 * receiver acknowledges each in-sequence frame with a bare 4-byte
 * header.  Unacknowledged frames are retransmitted after a timeout,
 * and host/firmware sequence state is resynchronised through the
 * inband-reset handshake.
 */

#define ME173X_STP_WINSIZE	7
#define ME173X_STP_RETRY_LIMIT	10
#define ME173X_STP_TX_TIMEOUT_MS	180

#define ME173X_STP_MAX_FRAME	2048
#define ME173X_STP_TYPE_BT	0
#define ME173X_STP_TYPE_FM	1
#define ME173X_STP_TYPE_GPS	2
#define ME173X_STP_TYPE_WIFI	3
#define ME173X_STP_TYPE_WMT	4
#define ME173X_STP_TYPE_STP	5	/* firmware control messages */
#define ME173X_STP_TYPE_INFO	6	/* firmware log */

struct me173x_stp_slot {
	u8 *buf;
	u16 len;
};

struct me173x_uart_stp {
	void __iomem *uart;
	/* Sequence state, protected by g_stp_state_lock. */
	u8 txseq;		/* next seq to send */
	u8 txack;		/* ack to piggyback = last accepted rx seq */
	u8 rxack;		/* last ack received from the chip */
	u8 winspace;		/* free slots in the chip's rx window */
	u8 expected_rxseq;	/* next rx seq we expect */
	u8 retry_times;
	u8 timeout_rxack;	/* rxack seen by the last timeout */
	u8 raw_rx_count;	/* chip txseq guess for raw frames */
	bool ack_auto_on;	/* patch download done, safe to ack */
	bool inband_rst_set;
	bool fullset;		/* reliable layer active (after SET_STP) */
	bool ack_pending;
	u8 ack_val;
	struct me173x_stp_slot slot[8];
	struct delayed_work tx_timeout;
	wait_queue_head_t tx_wait;
};

struct me173x_stp_frame {
	struct list_head list;
	u8 type;
	u16 len;
	u8 data[ME173X_STP_MAX_FRAME];
};

static struct me173x_uart_stp g_stp;
static DEFINE_SPINLOCK(g_stp_state_lock);
static DEFINE_MUTEX(g_stp_tx_lock);
static LIST_HEAD(g_wmt_rx_queue);
static DEFINE_SPINLOCK(g_wmt_rx_lock);
static struct task_struct *g_rx_task;
static struct completion g_rx_done;
static bool g_rx_stop;
static unsigned long g_stp_last_rx;
static atomic_t g_stp_info_frames = ATOMIC_INIT(0);
static atomic_t g_stp_other_frames = ATOMIC_INIT(0);
static struct hci_dev *g_hci_dev;
static struct tty_port g_gps_port;
static struct tty_struct *g_gps_tty_struct;
static atomic_t g_gps_frames = ATOMIC_INIT(0);
static DEFINE_KFIFO(g_fm_fifo, u8, 65536);

/* ---- vendor WMT/STP API used by the vendored FM stack ---- */
static int me173x_wmt_func_ctrl(u8 drv_type, bool on);
static int me173x_stp_send_frame(struct me173x_uart_stp *st, u8 type,
				 const u8 *payload, unsigned int len);

static MTK_WCN_STP_EVENT_CB g_fm_event_cb;
static WMT_MSG_CB g_wmt_msg_cb[WMTDRV_TYPE_MAX];

int mtk_wcn_stp_send_data(const u8 *buffer, u32 length, u8 type)
{
	int ret = me173x_stp_send_frame(&g_stp, type, buffer, length);

	return ret < 0 ? 0 : (int)length;
}

int mtk_wcn_stp_receive_data(u8 *buffer, u32 length, u8 type)
{
	if (type == ME173X_STP_TYPE_FM)
		return kfifo_out(&g_fm_fifo, buffer, length);
	return 0;
}

int mtk_wcn_stp_register_event_cb(int type, MTK_WCN_STP_EVENT_CB func)
{
	if (type == ME173X_STP_TYPE_FM)
		g_fm_event_cb = func;
	return 0;
}

MTK_WCN_BOOL mtk_wcn_wmt_func_on(ENUM_WMTDRV_TYPE_T type)
{
	return me173x_wmt_func_ctrl((u8)type, true) ? MTK_WCN_BOOL_FALSE :
						     MTK_WCN_BOOL_TRUE;
}

MTK_WCN_BOOL mtk_wcn_wmt_func_off(ENUM_WMTDRV_TYPE_T type)
{
	return me173x_wmt_func_ctrl((u8)type, false) ? MTK_WCN_BOOL_FALSE :
						      MTK_WCN_BOOL_TRUE;
}

MTK_WCN_BOOL mtk_wcn_wmt_dsns_ctrl(ENUM_WMTDSNS_TYPE_T type)
{
	return MTK_WCN_BOOL_TRUE;
}

int mtk_wcn_wmt_msgcb_reg(ENUM_WMTDRV_TYPE_T type, WMT_MSG_CB cb)
{
	if (type < WMTDRV_TYPE_MAX)
		g_wmt_msg_cb[type] = cb;
	return 0;
}

int mtk_wcn_wmt_hwver_get(void)
{
	return 1;	/* MT6628 E2 */
}

int mtk_wcn_wmt_chipid_query(void)
{
	return 0x6628;
}

static int stp_baud = 4000000;
module_param(stp_baud, int, 0644);
MODULE_PARM_DESC(stp_baud, "STP UART baud rate after the patch is running");

/* Ack raw chip frames with a running sequence guess (defined with its
 * module_param below).
 */
static int ack_auto;
static int ack_sweep;
static int force_seq = -1;

/* Vendor mand TX framing: header without seq/ack/checksum, zero CRC. */
static int stp_mand;

static int stp_debug;
module_param(stp_debug, int, 0644);
MODULE_PARM_DESC(stp_debug, "Log every STP frame with seq/ack");

static int rx_dump;
module_param(rx_dump, int, 0644);
MODULE_PARM_DESC(rx_dump, "Dump raw UART2 RX bytes in 16-byte lines");

static unsigned long g_rx_loops;
static int me173x_rx_status_get(char *buffer, const struct kernel_param *kp)
{
	u32 lsr = 0, iir = 0;

	if (g_stp.uart) {
		lsr = readl(g_stp.uart + 0x14);
		iir = readl(g_stp.uart + 0x08);
	}
	return sprintf(buffer, "loops=%lu last_rx=%lu lsr=0x%x iir=0x%x\n",
		       READ_ONCE(g_rx_loops), g_stp_last_rx, lsr, iir);
}
static const struct kernel_param_ops me173x_rx_status_ops = {
	.get = me173x_rx_status_get,
};
module_param_cb(rx_status, &me173x_rx_status_ops, NULL, 0444);
MODULE_PARM_DESC(rx_status, "RX thread heartbeat and UART status");

static void me173x_stp_inband_reset(void);

static void me173x_stp_write(void __iomem *uart, const u8 *buf,
			    unsigned int len)
{
	unsigned int k;

	for (k = 0; k < len; k++)
		me173x_uart_putc(uart, buf[k]);
}

/* Bare ACK frame: 4-byte header, seq 0, no payload and no CRC. */
static void me173x_stp_write_ack(void __iomem *uart, u8 ack)
{
	u8 h[4] = { 0x80 | ack, 0x00, 0x00, 0x00 };

	h[3] = (h[0] + h[1] + h[2]) & 0xff;
	me173x_stp_write(uart, h, sizeof(h));
}

/* Send a pending RX acknowledgement; caller holds g_stp_tx_lock. */
static void me173x_stp_flush_ack(struct me173x_uart_stp *st)
{
	unsigned long flags;
	bool pending;
	u8 val;

	spin_lock_irqsave(&g_stp_state_lock, flags);
	pending = st->ack_pending;
	val = st->ack_val;
	st->ack_pending = false;
	spin_unlock_irqrestore(&g_stp_state_lock, flags);
	if (pending && st->uart)
		me173x_stp_write_ack(st->uart, val);
}

/* Vendor stp_rest_ctx_state(): sequence state only. */
static void me173x_stp_reset_state_locked(struct me173x_uart_stp *st)
{
	st->txseq = 0;
	st->txack = 7;		/* 7 = nothing received yet */
	st->rxack = 7;
	st->winspace = ME173X_STP_WINSIZE;
	st->expected_rxseq = 0;
	st->retry_times = 0;
	st->timeout_rxack = 7;
	st->raw_rx_count = 0;
	st->ack_pending = false;
}

static void me173x_stp_reset_state(struct me173x_uart_stp *st)
{
	unsigned long flags;

	spin_lock_irqsave(&g_stp_state_lock, flags);
	me173x_stp_reset_state_locked(st);
	spin_unlock_irqrestore(&g_stp_state_lock, flags);
	wake_up_all(&st->tx_wait);
}

/* The ROM/firmware only speaks the reliable fullset protocol after the
 * SET_STP command; before that (patch download) it uses the raw "mand"
 * format: zero header checksum, no CRC, no sequence accounting.
 */
static void me173x_stp_set_fullset(bool on)
{
	WRITE_ONCE(g_stp.fullset, on);
	me173x_stp_reset_state(&g_stp);
	me173x_log("STP mode: %s\n", on ? "fullset" : "mand");
}

/* Vendor stp_process_rxack(): free the TX slots the chip has acked.
 * Returns true when the ack was new and valid.
 */
static bool me173x_stp_process_rxack_locked(struct me173x_uart_stp *st, u8 ack)
{
	u8 r;
	int freed = 0;

	if (st->rxack == ack)
		return false;
	r = (st->rxack + 1) & 7;
	while (r != st->txseq) {
		freed++;
		if (r == ack)
			break;
		r = (r + 1) & 7;
	}
	if (r != ack)
		return false;
	st->rxack = ack;
	st->winspace += freed;
	if (st->winspace > ME173X_STP_WINSIZE)
		st->winspace = ME173X_STP_WINSIZE;
	st->retry_times = 0;
	return true;
}

static void me173x_stp_timer_update(struct me173x_uart_stp *st)
{
	unsigned long flags;
	bool idle;

	spin_lock_irqsave(&g_stp_state_lock, flags);
	idle = st->winspace == ME173X_STP_WINSIZE;
	spin_unlock_irqrestore(&g_stp_state_lock, flags);
	if (idle)
		cancel_delayed_work(&st->tx_timeout);
	else
		mod_delayed_work(system_wq, &st->tx_timeout,
				 msecs_to_jiffies(ME173X_STP_TX_TIMEOUT_MS));
}

static bool me173x_stp_tx_avail(struct me173x_uart_stp *st)
{
	unsigned long flags;
	bool ok;

	spin_lock_irqsave(&g_stp_state_lock, flags);
	ok = st->winspace > 0;
	spin_unlock_irqrestore(&g_stp_state_lock, flags);
	return ok;
}

/* Refresh the ack field of a stored TX frame before (re)transmission. */
static void me173x_stp_update_slot_ack_locked(struct me173x_uart_stp *st,
					      u8 seq)
{
	struct me173x_stp_slot *s = &st->slot[seq];

	s->buf[0] = (s->buf[0] & 0xf8) | st->txack;
	s->buf[3] = (s->buf[0] + s->buf[1] + s->buf[2]) & 0xff;
}

static int me173x_stp_send_frame(struct me173x_uart_stp *st, u8 type,
				 const u8 *payload, unsigned int len)
{
	struct me173x_stp_slot *s;
	unsigned long flags;
	u16 crc;
	u8 seq;
	long left;

	if (!st->uart || !st->slot[0].buf)
		return -ENODEV;
	if (len > ME173X_STP_MAX_FRAME)
		return -EINVAL;
	if (stp_mand) {
		u8 h[4];

		h[0] = 0x80;			/* seq 0, ack 0 */
		h[1] = (type << 4) | ((len >> 8) & 0x0f);
		h[2] = len & 0xff;
		h[3] = 0;
		mutex_lock(&g_stp_tx_lock);
		me173x_stp_write(st->uart, h, sizeof(h));
		me173x_stp_write(st->uart, payload, len);
		me173x_uart_putc(st->uart, 0);
		me173x_uart_putc(st->uart, 0);
		mutex_unlock(&g_stp_tx_lock);
		return len;
	}
	left = wait_event_interruptible_timeout(st->tx_wait,
			me173x_stp_tx_avail(st), msecs_to_jiffies(1000));
	if (left <= 0) {
		/* The chip's raw frames never acknowledge our frames, so
		 * the window cannot close for good: keep the link alive.
		 */
		spin_lock_irqsave(&g_stp_state_lock, flags);
		st->winspace = ME173X_STP_WINSIZE;
		st->retry_times = 0;
		spin_unlock_irqrestore(&g_stp_state_lock, flags);
		me173x_log("STP TX: window stalled, forcing open (type %u)\n",
			   type);
	}

	crc = me173x_stp_crc16(payload, len);
	mutex_lock(&g_stp_tx_lock);
	spin_lock_irqsave(&g_stp_state_lock, flags);
	seq = (force_seq >= 0) ? force_seq : st->txseq;
	s = &st->slot[seq];
	s->buf[0] = 0x80 | (seq << 3) | st->txack;
	s->buf[1] = (type << 4) | ((len >> 8) & 0x0f);
	s->buf[2] = len & 0xff;
	s->buf[3] = (s->buf[0] + s->buf[1] + s->buf[2]) & 0xff;
	memcpy(s->buf + 4, payload, len);
	s->buf[4 + len] = crc & 0xff;
	s->buf[5 + len] = crc >> 8;
	s->len = 6 + len;
	if (force_seq < 0) {
		st->txseq = (seq + 1) & 7;
		if (st->fullset)
			st->winspace--;
	}
	spin_unlock_irqrestore(&g_stp_state_lock, flags);

	if (stp_debug)
		me173x_log("STP TX type %u seq %u ack %u len %u\n", type, seq,
			   s->buf[0] & 7, len);
	if (type == ME173X_STP_TYPE_GPS)
		me173x_log("GPS TX len %u seq %u\n", len, seq);
	me173x_stp_write(st->uart, s->buf, s->len);
	me173x_stp_flush_ack(st);
	mutex_unlock(&g_stp_tx_lock);

	if (st->fullset)
		me173x_stp_timer_update(st);
	return len;
}

static void me173x_stp_tx_timeout_work(struct work_struct *work)
{
	struct me173x_uart_stp *st = container_of(to_delayed_work(work),
						  struct me173x_uart_stp,
						  tx_timeout);
	unsigned long flags;
	u8 seq, txseq;
	u8 retry;
	bool resend;

	mutex_lock(&g_stp_tx_lock);
	spin_lock_irqsave(&g_stp_state_lock, flags);
	if (st->winspace == ME173X_STP_WINSIZE) {
		spin_unlock_irqrestore(&g_stp_state_lock, flags);
		mutex_unlock(&g_stp_tx_lock);
		return;
	}
	seq = (st->rxack + 1) & 7;
	txseq = st->txseq;
	/* Retransmitting without a real ack would duplicate commands the
	 * chip already executed, so only resend when the ack progressed.
	 */
	resend = seq != txseq && st->rxack != st->timeout_rxack;
	st->timeout_rxack = st->rxack;
	st->retry_times++;
	retry = st->retry_times;
	spin_unlock_irqrestore(&g_stp_state_lock, flags);

	if (retry > ME173X_STP_RETRY_LIMIT) {
		me173x_log("STP TX: no acks, forcing window open\n");
		spin_lock_irqsave(&g_stp_state_lock, flags);
		st->winspace = ME173X_STP_WINSIZE;
		st->retry_times = 0;
		spin_unlock_irqrestore(&g_stp_state_lock, flags);
		wake_up(&st->tx_wait);
		mutex_unlock(&g_stp_tx_lock);
		return;
	}
	me173x_log("STP TX timeout: resend %u..%u (retry %u)\n", seq,
		   (txseq + 7) & 7, retry);
	if (resend) {
		u8 k;

		for (k = 0; k < 4; k++)
			me173x_uart_putc(st->uart, 0x7f);
		while (seq != txseq) {
			spin_lock_irqsave(&g_stp_state_lock, flags);
			me173x_stp_update_slot_ack_locked(st, seq);
			spin_unlock_irqrestore(&g_stp_state_lock, flags);
			me173x_stp_write(st->uart, st->slot[seq].buf,
					 st->slot[seq].len);
			seq = (seq + 1) & 7;
		}
	}
	me173x_stp_flush_ack(st);
	mutex_unlock(&g_stp_tx_lock);

	me173x_stp_timer_update(st);
}

static void me173x_bt_fix_features(struct sk_buff *skb);

static void me173x_stp_dispatch(u8 type, const u8 *data, unsigned int len)
{
	g_stp_last_rx = jiffies;

	if (!len)
		return;

	switch (type) {
	case ME173X_STP_TYPE_WMT: {
		struct me173x_stp_frame *fr;
		unsigned long flags;

		fr = kmalloc(sizeof(*fr), GFP_KERNEL);
		if (!fr)
			return;
		fr->type = type;
		fr->len = len;
		memcpy(fr->data, data, len);
		spin_lock_irqsave(&g_wmt_rx_lock, flags);
		list_add_tail(&fr->list, &g_wmt_rx_queue);
		spin_unlock_irqrestore(&g_wmt_rx_lock, flags);
		break;
	}
	case ME173X_STP_TYPE_BT: {
		struct sk_buff *skb;

		if (!g_hci_dev || len < 1)
			return;
		if (data[0] < 0x01 || data[0] > 0x04)
			return;
		if (stp_debug)
			me173x_log("BT RX type %u len %u %*ph\n", data[0], len - 1,
				   (int)min_t(unsigned int, len - 1, 16),
				   data + 1);
		pr_debug("me173x-modem: BT RX type=%u len=%u %*ph\n", data[0],
			 len - 1, (int)min_t(unsigned int, len - 1, 32),
			 data + 1);
		skb = bt_skb_alloc(len - 1, GFP_ATOMIC);
		if (!skb)
			return;
		skb_put_data(skb, data + 1, len - 1);
		bt_cb(skb)->pkt_type = data[0];
		if (data[0] == HCI_EVENT_PKT)
			me173x_bt_fix_features(skb);
		hci_recv_frame(g_hci_dev, skb);	/* consumes skb */
		break;
	}
	case ME173X_STP_TYPE_GPS:
		if (atomic_inc_return(&g_gps_frames) <= 8)
			me173x_log("me173x-modem: GPS RX len %u: %*ph\n", len,
				   (int)min_t(unsigned int, len, 48), data);
		if (g_gps_tty_struct) {
			tty_insert_flip_string(&g_gps_port, data, len);
			tty_flip_buffer_push(&g_gps_port);
		}
		break;
	case ME173X_STP_TYPE_FM:
		kfifo_in(&g_fm_fifo, data, len);
		if (g_fm_event_cb)
			g_fm_event_cb();
		break;
	case ME173X_STP_TYPE_STP:
	case ME173X_STP_TYPE_INFO:
		atomic_inc(&g_stp_info_frames);
		me173x_log("me173x-modem: STP msg type %u len %u: %*ph\n",
			   type, len, (int)min_t(unsigned int, len, 64), data);
		break;
	default:
		atomic_inc(&g_stp_other_frames);
		break;
	}
}

/* Header-only frame: carries only an ack (or the firmware's answer to
 * an inband reset).  There is no payload and no CRC.
 */
static void me173x_stp_rx_ack(u8 type, u8 seq, u8 ack)
{
	unsigned long flags;
	bool acked = false, inband = false;

	if (!g_stp.fullset)
		return;
	if (stp_debug)
		me173x_log("STP RX hdr-only type %u seq %u ack %u inband %d\n",
			   type, seq, ack, g_stp.inband_rst_set);
	spin_lock_irqsave(&g_stp_state_lock, flags);
	if (g_stp.inband_rst_set && type == ME173X_STP_TYPE_STP &&
	    seq == 0 && ack == 0) {
		/* Firmware acknowledged the inband reset: both sides
		 * restart their sequence state from scratch.
		 */
		me173x_stp_reset_state_locked(&g_stp);
		g_stp.inband_rst_set = false;
		inband = true;
	} else if (!g_stp.inband_rst_set) {
		acked = me173x_stp_process_rxack_locked(&g_stp, ack);
	}
	spin_unlock_irqrestore(&g_stp_state_lock, flags);

	if (acked)
		wake_up(&g_stp.tx_wait);
	if (inband)
		me173x_log("STP inband reset acknowledged by firmware\n");
	me173x_stp_timer_update(&g_stp);
}

/* Complete data frame (header + payload + CRC).  "raw" frames come
 * from the chip's mand-style path (zero header checksum): they carry no
 * usable sequence/ack information and are delivered as-is.
 */
static void me173x_stp_rx_frame(u8 type, u8 seq, u8 ack, const u8 *payload,
			       unsigned int len, bool raw)
{
	unsigned long flags;
	bool accept = false, acked = false;

	g_stp_last_rx = jiffies;
	if (raw || type == ME173X_STP_TYPE_STP ||
	    type == ME173X_STP_TYPE_INFO) {
		if (stp_debug && raw)
			me173x_log("STP RX raw type %u seq %u ack %u len %u\n",
				   type, seq, ack, len);
		if (raw && ack_sweep && g_stp.ack_auto_on &&
		    type <= ME173X_STP_TYPE_WMT && mutex_trylock(&g_stp_tx_lock)) {
			u8 v;

			for (v = 0; v < 8; v++)
				me173x_stp_write_ack(g_stp.uart, v);
			mutex_unlock(&g_stp_tx_lock);
		}
		if (raw && ack_auto && g_stp.ack_auto_on &&
		    type <= ME173X_STP_TYPE_WMT) {
			spin_lock_irqsave(&g_stp_state_lock, flags);
			g_stp.ack_pending = true;
			g_stp.ack_val = g_stp.raw_rx_count;
			g_stp.raw_rx_count = (g_stp.raw_rx_count + 1) & 7;
			spin_unlock_irqrestore(&g_stp_state_lock, flags);
			if (mutex_trylock(&g_stp_tx_lock)) {
				me173x_stp_flush_ack(&g_stp);
				mutex_unlock(&g_stp_tx_lock);
			}
		}
		/* These carry no usable RX sequence, but their ack field
		 * may still release our TX slots.
		 */
		if (g_stp.fullset) {
			spin_lock_irqsave(&g_stp_state_lock, flags);
			if (!g_stp.inband_rst_set)
				acked = me173x_stp_process_rxack_locked(&g_stp,
									ack);
			spin_unlock_irqrestore(&g_stp_state_lock, flags);
			if (acked)
				wake_up(&g_stp.tx_wait);
		}
		me173x_stp_dispatch(type, payload, len);
		return;
	}
	if (!g_stp.fullset) {
		me173x_stp_dispatch(type, payload, len);
		return;
	}

	spin_lock_irqsave(&g_stp_state_lock, flags);
	if (stp_debug)
		me173x_log("STP RX type %u seq %u ack %u expected %u len %u\n",
			   type, seq, ack, g_stp.expected_rxseq, len);
	if (!g_stp.inband_rst_set) {
		acked = me173x_stp_process_rxack_locked(&g_stp, ack);
		if (seq == g_stp.expected_rxseq) {
			g_stp.txack = seq;
			g_stp.expected_rxseq = (seq + 1) & 7;
			g_stp.ack_pending = true;
			g_stp.ack_val = seq;
			accept = true;
		} else {
			/* Re-ack the last good seq so the chip retries. */
			me173x_log("STP RX out of order: seq %u expected %u\n",
				   seq, g_stp.expected_rxseq);
			g_stp.ack_pending = true;
			g_stp.ack_val = g_stp.txack;
		}
	}
	spin_unlock_irqrestore(&g_stp_state_lock, flags);

	if (accept)
		me173x_stp_dispatch(type, payload, len);
	if (acked)
		wake_up(&g_stp.tx_wait);
	me173x_stp_timer_update(&g_stp);
	if (mutex_trylock(&g_stp_tx_lock)) {
		me173x_stp_flush_ack(&g_stp);
		mutex_unlock(&g_stp_tx_lock);
	}
}

static int me173x_stp_rx_thread(void *data)
{
	enum { RX_SYNC, RX_HDR, RX_PAYLOAD, RX_CRC1, RX_CRC2, RX_RESYNC };
	static u8 framebuf[ME173X_STP_MAX_FRAME];
	u8 hdr[4];
	u8 dump[16];
	int dump_len = 0;
	unsigned int overruns = 0;
	int hidx = 0, idle = 0, resync = 0;
	unsigned int remaining = 0, payload_len = 0, frame_len = 0;
	u16 crc_rx = 0;
	u8 type = 0;
	bool raw_hdr = false;
	int state = RX_SYNC;
	bool oversized = false;

	while (!READ_ONCE(g_rx_stop)) {
		u32 lsr;

		WRITE_ONCE(g_rx_loops, READ_ONCE(g_rx_loops) + 1);
		lsr = readl(g_stp.uart + 0x14);

		if (lsr & 0x02) {	/* RX FIFO overrun */
			overruns++;
			if (overruns <= 8 || !(overruns % 16))
				me173x_log("UART RX overrun (%u)\n",
					   overruns);
		}
		if (!(lsr & 1)) {
			cpu_relax();
			if (++idle > 20000) {
				cond_resched();
				idle = 0;
			}
			continue;
		}
		idle = 0;
		{
			u8 byte = readl(g_stp.uart + 0x00) & 0xff;

			if (rx_dump && g_stp.fullset) {
				dump[dump_len++] = byte;
				if (dump_len == sizeof(dump)) {
					me173x_log("RXB %*ph\n", dump_len, dump);
					dump_len = 0;
				}
			}
			switch (state) {
			case RX_SYNC:
				if (byte == 0x7f) {
					resync = 1;
					state = RX_RESYNC;
				} else if (byte & 0x80) {
					hdr[0] = byte;
					hidx = 1;
					state = RX_HDR;
				}
				break;
			case RX_RESYNC:
				if (byte == 0x7f) {
					if (++resync >= 4) {
						resync = 0;
						state = RX_SYNC;
					}
				} else {
					/* Not 0x7f: the pattern ended here.
					 * Reprocess the byte: it may be the
					 * header start of the next frame.
					 */
					resync = 0;
					if (byte & 0x80) {
						hdr[0] = byte;
						hidx = 1;
						state = RX_HDR;
					} else {
						state = RX_SYNC;
					}
				}
				break;
			case RX_HDR:
				hdr[hidx++] = byte;
				if (hidx < 4)
					break;
				/* checksum 0 marks the chip's mand-style
				 * framing: no checksum, no CRC, no seq.
				 */
				raw_hdr = hdr[3] == 0;
				if (!raw_hdr &&
				    ((hdr[0] + hdr[1] + hdr[2]) & 0xff) !=
				    hdr[3]) {
					me173x_log("STP RX hdr checksum error %*ph\n",
						   4, hdr);
					state = RX_SYNC;
					break;
				}
				type = (hdr[1] >> 4) & 0x7;
				frame_len = ((hdr[1] & 0x0f) << 8) | hdr[2];
				if (!frame_len) {
					if (!raw_hdr)
						me173x_stp_rx_ack(type,
								 (hdr[0] >> 3) & 7,
								 hdr[0] & 7);
					state = RX_SYNC;
					break;
				}
				oversized = frame_len > ME173X_STP_MAX_FRAME;
				if (oversized)
					me173x_log("STP RX oversized frame type %u len %u, draining\n",
						   type, frame_len);
				remaining = frame_len;
				payload_len = 0;
				state = RX_PAYLOAD;
				break;
			case RX_PAYLOAD:
				if (!oversized)
					framebuf[payload_len++] = byte;
				if (--remaining == 0)
					state = RX_CRC1;
				break;
			case RX_CRC1:
				crc_rx = byte;
				state = RX_CRC2;
				break;
			case RX_CRC2:
				crc_rx |= byte << 8;
				if (!oversized) {
					if (raw_hdr || !crc_rx ||
					    type == ME173X_STP_TYPE_STP ||
					    type == ME173X_STP_TYPE_INFO ||
					    !g_stp.fullset ||
					    me173x_stp_crc16(framebuf,
							     payload_len) ==
					    crc_rx)
						me173x_stp_rx_frame(type,
								    (hdr[0] >> 3) & 7,
								    hdr[0] & 7,
								    framebuf,
								    payload_len,
								    raw_hdr);
					else
						me173x_log("STP RX CRC error type %u len %u\n",
							   type, payload_len);
				}
				state = RX_SYNC;
				break;
			}
		}
	}

	kthread_complete_and_exit(&g_rx_done, 0);
}

static int me173x_stp_rx_start(void __iomem *uart)
{
	struct me173x_stp_frame *fr, *tmp;
	unsigned long flags;
	int i;

	g_stp.uart = uart;
	for (i = 0; i < 8; i++) {
		if (!g_stp.slot[i].buf) {
			g_stp.slot[i].buf = kmalloc(ME173X_STP_MAX_FRAME + 6,
						    GFP_KERNEL);
			if (!g_stp.slot[i].buf)
				return -ENOMEM;
		}
		g_stp.slot[i].len = 0;
	}
	init_waitqueue_head(&g_stp.tx_wait);
	INIT_DELAYED_WORK(&g_stp.tx_timeout, me173x_stp_tx_timeout_work);
	WRITE_ONCE(g_stp.fullset, false);
	WRITE_ONCE(g_stp.ack_auto_on, false);
	me173x_stp_reset_state(&g_stp);
	g_rx_stop = false;
	g_stp_last_rx = jiffies;

	spin_lock_irqsave(&g_wmt_rx_lock, flags);
	list_for_each_entry_safe(fr, tmp, &g_wmt_rx_queue, list) {
		list_del(&fr->list);
		kfree(fr);
	}
	spin_unlock_irqrestore(&g_wmt_rx_lock, flags);

	init_completion(&g_rx_done);
	g_rx_task = kthread_run(me173x_stp_rx_thread, NULL, "me173x-stp-rx");
	if (IS_ERR(g_rx_task)) {
		int ret = PTR_ERR(g_rx_task);

		g_rx_task = NULL;
		return ret;
	}
	return 0;
}

static void me173x_stp_rx_stop(void)
{
	int i;

	if (g_rx_task) {
		WRITE_ONCE(g_rx_stop, true);
		wait_for_completion_timeout(&g_rx_done,
					    msecs_to_jiffies(3000));
		g_rx_task = NULL;
	}
	cancel_delayed_work_sync(&g_stp.tx_timeout);
	for (i = 0; i < 8; i++) {
		kfree(g_stp.slot[i].buf);
		g_stp.slot[i].buf = NULL;
	}
	g_stp.uart = NULL;
}

static void me173x_stp_wait_quiet(unsigned int quiet_ms,
				  unsigned int max_ms)
{
	unsigned long start = jiffies;
	unsigned long last = g_stp_last_rx;

	while (time_before(jiffies, start + msecs_to_jiffies(max_ms))) {
		msleep(20);
		if (g_stp_last_rx != last) {
			last = g_stp_last_rx;
			continue;
		}
		if (time_after(jiffies, last + msecs_to_jiffies(quiet_ms)))
			break;
	}
}

static u8 g_wmt_last_evt[64];
static int g_wmt_last_len;

static int use_inband_reset;
module_param(use_inband_reset, int, 0644);
MODULE_PARM_DESC(use_inband_reset, "Send the STP inband-resync packet after patch download");

/* Vendor mtk_wcn_stp_inband_reset(): 8 x 0x7f resync pattern followed
 * by an STP-task frame with a magic payload and its CRC16.  The
 * firmware answers with a header-only STP frame, at which point both
 * sides restart the sequence state.
 */
static void me173x_stp_inband_reset(void)
{
	static const u8 payload[] = {
		0xc0, 0x01, 0xc0, 0xde, 0x3e, 0xd1, 0xa7, 0xef,
	};
	u16 crc = me173x_stp_crc16(payload, sizeof(payload));
	unsigned long flags;
	unsigned long deadline = jiffies + msecs_to_jiffies(500);
	u8 hdr[4], seq, ack;
	unsigned int k;
	bool pending;

	if (!g_stp.uart)
		return;
	mutex_lock(&g_stp_tx_lock);
	spin_lock_irqsave(&g_stp_state_lock, flags);
	g_stp.inband_rst_set = true;
	seq = g_stp.txseq;
	ack = g_stp.txack;
	spin_unlock_irqrestore(&g_stp_state_lock, flags);

	hdr[0] = 0x80 | (seq << 3) | ack;
	hdr[1] = (ME173X_STP_TYPE_STP << 4) | ((sizeof(payload) >> 8) & 0x0f);
	hdr[2] = sizeof(payload) & 0xff;
	hdr[3] = (hdr[0] + hdr[1] + hdr[2]) & 0xff;
	for (k = 0; k < 8; k++)
		me173x_uart_putc(g_stp.uart, 0x7f);
	me173x_stp_write(g_stp.uart, hdr, sizeof(hdr));
	me173x_stp_write(g_stp.uart, payload, sizeof(payload));
	me173x_uart_putc(g_stp.uart, crc & 0xff);
	me173x_uart_putc(g_stp.uart, crc >> 8);
	mutex_unlock(&g_stp_tx_lock);

	while (time_before(jiffies, deadline)) {
		spin_lock_irqsave(&g_stp_state_lock, flags);
		pending = g_stp.inband_rst_set;
		spin_unlock_irqrestore(&g_stp_state_lock, flags);
		if (!pending)
			return;
		msleep(10);
	}
	/* No answer: resync locally so the next exchange starts from a
	 * known state instead of dropping every frame forever.
	 */
	me173x_stp_reset_state(&g_stp);
	spin_lock_irqsave(&g_stp_state_lock, flags);
	g_stp.inband_rst_set = false;
	spin_unlock_irqrestore(&g_stp_state_lock, flags);
	me173x_log("STP inband reset: no response from firmware\n");
}

module_param(ack_auto, int, 0644);
MODULE_PARM_DESC(ack_auto, "Ack raw chip frames with a running sequence guess");

module_param(stp_mand, int, 0644);
MODULE_PARM_DESC(stp_mand, "Send STP frames in the vendor mand framing (no seq/ack/checksum/CRC)");

module_param(ack_sweep, int, 0644);
MODULE_PARM_DESC(ack_sweep, "Ack raw chip frames with all 8 sequence values");

module_param(force_seq, int, 0644);
MODULE_PARM_DESC(force_seq, "Send the next frames with this STP seq (-1 = normal)");

static void me173x_uart_set_baud(void __iomem *uart, unsigned int baud);

static unsigned int tx_pace_us;
static int me173x_tx_pace_set(const char *val, const struct kernel_param *kp)
{
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	WRITE_ONCE(g_tx_pace_us, v);
	tx_pace_us = v;
	return 0;
}
static const struct kernel_param_ops me173x_tx_pace_ops = {
	.set = me173x_tx_pace_set,
	.get = param_get_uint,
};
module_param_cb(tx_pace_us, &me173x_tx_pace_ops, &tx_pace_us, 0644);
MODULE_PARM_DESC(tx_pace_us, "Microseconds between UART TX bytes");

static int uart_baud_now;
static int me173x_uart_baud_now_set(const char *val,
				   const struct kernel_param *kp)
{
	int ret = kstrtoint(val, 0, &uart_baud_now);

	if (ret)
		return ret;
	if (uart_baud_now > 0 && g_stp.uart) {
		me173x_uart_set_baud(g_stp.uart, uart_baud_now);
		me173x_log("UART2 baud set to %d from sysfs\n", uart_baud_now);
	}
	return 0;
}
static const struct kernel_param_ops me173x_uart_baud_now_ops = {
	.set = me173x_uart_baud_now_set,
	.get = param_get_int,
};
module_param_cb(uart_baud_now, &me173x_uart_baud_now_ops, &uart_baud_now, 0644);
MODULE_PARM_DESC(uart_baud_now, "Set the UART2 baud rate immediately");

static char hci_raw[128] = "";
static int me173x_hci_raw_set(const char *val, const struct kernel_param *kp)
{
	u8 buf[64];
	unsigned int len = 0;
	const char *p = val;
	u8 type = ME173X_STP_TYPE_BT;
	int ret;

	strscpy(hci_raw, val, sizeof(hci_raw));
	/* Optional "<type>:" prefix selects the STP task (default BT). */
	if (p[0] >= '0' && p[0] <= '7' && p[1] == ':') {
		type = p[0] - '0';
		p += 2;
	}
	while (p && *p && len < sizeof(buf)) {
		unsigned int v;

		ret = sscanf(p, "%x", &v);
		if (ret != 1)
			break;
		buf[len++] = v;
		p = strchr(p, ' ');
		if (p)
			p++;
	}
	if (!len)
		return -EINVAL;
	me173x_log("stp_raw TX type %u len %u %*ph\n", type, len, len, buf);
	me173x_stp_send_frame(&g_stp, type, buf, len);
	return 0;
}
static const struct kernel_param_ops me173x_hci_raw_ops = {
	.set = me173x_hci_raw_set,
	.get = param_get_charp,
};
module_param_cb(hci_raw, &me173x_hci_raw_ops, &hci_raw, 0644);
MODULE_PARM_DESC(hci_raw, "Send raw HCI bytes through STP, e.g. '01 10 00'");

static char uart_raw[128] = "";
static int me173x_uart_raw_set(const char *val, const struct kernel_param *kp)
{
	u8 buf[64];
	unsigned int len = 0;
	const char *p = val;

	strscpy(uart_raw, val, sizeof(uart_raw));
	while (p && *p && len < sizeof(buf)) {
		unsigned int v;

		if (sscanf(p, "%x", &v) != 1)
			break;
		buf[len++] = v;
		p = strchr(p, ' ');
		if (p)
			p++;
	}
	if (!len)
		return -EINVAL;
	mutex_lock(&g_stp_tx_lock);
	if (g_stp.uart) {
		me173x_log("uart_raw TX %*ph\n", len, buf);
		me173x_stp_write(g_stp.uart, buf, len);
	}
	mutex_unlock(&g_stp_tx_lock);
	return 0;
}
static const struct kernel_param_ops me173x_uart_raw_ops = {
	.set = me173x_uart_raw_set,
	.get = param_get_charp,
};
module_param_cb(uart_raw, &me173x_uart_raw_ops, &uart_raw, 0644);
MODULE_PARM_DESC(uart_raw, "Write raw bytes to the STP UART, e.g. 'ff'");

static int send_ack;
static int me173x_send_ack_set(const char *val, const struct kernel_param *kp)
{
	unsigned long flags;
	int ret = kstrtoint(val, 0, &send_ack);

	if (ret)
		return ret;
	if (send_ack < 0)
		return 0;
	mutex_lock(&g_stp_tx_lock);
	if (g_stp.uart) {
		me173x_log("sending bare ACK ack=%d\n", send_ack);
		me173x_stp_write_ack(g_stp.uart, send_ack & 7);
	}
	mutex_unlock(&g_stp_tx_lock);
	spin_lock_irqsave(&g_stp_state_lock, flags);
	g_stp.ack_pending = false;
	spin_unlock_irqrestore(&g_stp_state_lock, flags);
	return 0;
}
static const struct kernel_param_ops me173x_send_ack_ops = {
	.set = me173x_send_ack_set,
	.get = param_get_int,
};
module_param_cb(send_ack, &me173x_send_ack_ops, &send_ack, 0644);
MODULE_PARM_DESC(send_ack, "Write N to send a bare STP ACK with ack=N");

static int stp_resync;
static int me173x_stp_resync_set(const char *val,
				const struct kernel_param *kp)
{
	int ret = kstrtoint(val, 0, &stp_resync);

	if (ret)
		return ret;
	if (stp_resync) {
		me173x_stp_inband_reset();
		me173x_log("STP resync requested by user\n");
	}
	return 0;
}
static const struct kernel_param_ops me173x_stp_resync_ops = {
	.set = me173x_stp_resync_set,
	.get = param_get_int,
};
module_param_cb(stp_resync, &me173x_stp_resync_ops, &stp_resync, 0644);
MODULE_PARM_DESC(stp_resync, "Write 1 to send the STP inband resync packet");


static int me173x_nvram_find_block(unsigned int *block);
static int me173x_uart_wmt_xchg(struct device *dev,
			       struct me173x_uart_stp *st,
			       const u8 *cmd, unsigned int cmd_len,
			       const u8 *evt_expect, unsigned int evt_len,
			       unsigned int timeout_ms);

/* Vendor mt6628_crystal_triming_set(): the NVRAM WIFI block holds a
 * crystal-trim offset at 0x6D.  Bit 7 enables it, bit 6 means the
 * offset is negative (value + offset - 128), otherwise it is added to
 * the chip's current trim value.
 */
static int me173x_crystal_trim(struct device *dev)
{
	static const u8 get_cmd[] = { 0x01, 0x12, 0x02, 0x00, 0x00, 0x00 };
	u8 set_cmd[] = { 0x01, 0x12, 0x02, 0x00, 0x01, 0x00 };
	/* The chip does not echo the value it stored. */
	static const u8 set_evt[] = { 0x02, 0x12, 0x02, 0x00, 0x01, 0x00 };
	unsigned int block;
	u8 off, cur;
	int val, ret;

	if (!g_nvram_buf || me173x_nvram_find_block(&block) ||
	    block + ME173X_NVRAM_WIFI_XTAL_OFF >= g_nvram_len)
		return 0;
	off = g_nvram_buf[block + ME173X_NVRAM_WIFI_XTAL_OFF];
	if (!(off & 0x80)) {
		me173x_log("crystal trim: disabled in NVRAM\n");
		return 0;
	}
	off &= 0x7f;

	ret = me173x_uart_wmt_xchg(dev, &g_stp, get_cmd, sizeof(get_cmd),
				  NULL, 0, 2000);
	if (ret < 0)
		return ret;
	if (g_wmt_last_len < 6 || g_wmt_last_evt[0] != 0x02 ||
	    g_wmt_last_evt[1] != 0x12) {
		me173x_log("crystal trim: unexpected get reply %*ph\n",
			   g_wmt_last_len, g_wmt_last_evt);
		return -EIO;
	}
	cur = g_wmt_last_evt[5] & 0x7f;
	if (off & 0x40)
		val = cur + off - 128;
	else
		val = cur + off;
	val = clamp(val, 0, 0x7f);
	me173x_log("crystal trim: nvram off=%d current=0x%02x new=0x%02x\n",
		   (off & 0x40) ? (int)off - 128 : (int)off, cur, val);
	set_cmd[5] = val;
	return me173x_uart_wmt_xchg(dev, &g_stp, set_cmd, sizeof(set_cmd),
				   set_evt, sizeof(set_evt), 2000);
}

static int me173x_uart_wmt_xchg(struct device *dev,
				struct me173x_uart_stp *st,
				const u8 *cmd, unsigned int cmd_len,
				const u8 *evt_expect, unsigned int evt_len,
				unsigned int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	long info_before = atomic_read(&g_stp_info_frames);
	struct me173x_stp_frame *stale, *tmp;
	unsigned long flags;
	int ret;

	/* Drop responses left over from an earlier timed-out exchange so
	 * each command sees its own event.
	 */
	spin_lock_irqsave(&g_wmt_rx_lock, flags);
	list_for_each_entry_safe(stale, tmp, &g_wmt_rx_queue, list) {
		list_del(&stale->list);
		kfree(stale);
	}
	spin_unlock_irqrestore(&g_wmt_rx_lock, flags);

	ret = me173x_stp_send_frame(st, ME173X_STP_TYPE_WMT, cmd, cmd_len);
	if (ret < 0)
		return ret;
	while (time_before(jiffies, deadline)) {
		struct me173x_stp_frame *fr = NULL;

		spin_lock_irqsave(&g_wmt_rx_lock, flags);
		if (!list_empty(&g_wmt_rx_queue)) {
			fr = list_first_entry(&g_wmt_rx_queue,
					      struct me173x_stp_frame, list);
			list_del(&fr->list);
		}
		spin_unlock_irqrestore(&g_wmt_rx_lock, flags);

		if (!fr) {
			/* last-fragment completion arrives as STP
			 * info frames instead of a WMT EVT
			 */
			if (evt_expect && evt_len == 5 &&
			    evt_expect[0] == 0x02 && evt_expect[1] == 0x01 &&
			    atomic_read(&g_stp_info_frames) > info_before)
				return 1;
			msleep(2);
			continue;
		}

		g_wmt_last_len = fr->len;
		memcpy(g_wmt_last_evt, fr->data, min_t(unsigned int, fr->len, sizeof(g_wmt_last_evt)));
		if (!evt_expect) {
			if (fr->len != 5)
				me173x_log("UART WMT evt len=%d %*ph\n",
					 fr->len,
					 (int)min_t(unsigned int, fr->len, 32),
					 fr->data);
			kfree(fr);
			return 0;
		}
		if (fr->len == evt_len && evt_len == 5 &&
		    fr->data[0] == 0x02 && fr->data[1] == 0x06 &&
		    fr->data[4] <= 1) {
			/* func-ctrl status 0 (ok) or 1 (already on) */
			kfree(fr);
			return 0;
		}
		if (fr->len != evt_len || memcmp(fr->data, evt_expect, evt_len)) {
			me173x_log(
				 "UART WMT evt mismatch got %d bytes %*ph expect %*ph\n",
				 fr->len, (int)min_t(unsigned int, fr->len, 64),
				 fr->data, (int)evt_len, evt_expect);
			kfree(fr);
			return -EIO;
		}
		if (evt_len != 5)
			me173x_log("UART WMT evt len=%d %*ph\n", fr->len,
				 (int)min_t(unsigned int, fr->len, 32), fr->data);
		kfree(fr);
		return 0;
	}
	me173x_log("UART WMT xchg timeout (cmd %*ph)\n",
		 (int)min_t(unsigned int, cmd_len, 10), cmd);
	return -ETIMEDOUT;
}

/* Vendor wmt_core_reg_rw_raw() read path: WMT register access, used by
 * the stock driver to identify the chip (GEN_HVR/GEN_FVR/GEN_HCR).
 */
static int me173x_wmt_reg_read(struct device *dev,
			       struct me173x_uart_stp *st,
			       u32 offset, u32 *val)
{
	u8 cmd[20] = {
		0x01, 0x08, 0x10, 0x00, 0x02, 0x01, 0x00, 0x01,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0xff, 0xff, 0xff, 0xff,
	};
	int ret;

	cmd[8] = offset & 0xff;
	cmd[9] = (offset >> 8) & 0xff;
	cmd[10] = (offset >> 16) & 0xff;
	cmd[11] = (offset >> 24) & 0xff;
	ret = me173x_uart_wmt_xchg(dev, st, cmd, sizeof(cmd), NULL, 0, 2000);
	if (ret < 0)
		return ret;
	if (g_wmt_last_len < 16 || g_wmt_last_evt[0] != 0x02 ||
	    g_wmt_last_evt[1] != 0x08) {
		me173x_log("WMT reg read %#x: bad event %d %*ph\n", offset,
			   g_wmt_last_len,
			   (int)min_t(unsigned int, g_wmt_last_len, 16),
			   g_wmt_last_evt);
		return -EIO;
	}
	*val = g_wmt_last_evt[12] | (g_wmt_last_evt[13] << 8) |
	       (g_wmt_last_evt[14] << 16) | ((u32)g_wmt_last_evt[15] << 24);
	return 0;
}

/* Vendor wmt_core wakeup step: after the baud switch the host sends a
 * raw 0xFF byte (not an STP frame) and the chip answers with the WMT
 * wakeup event.  Without it a sleeping chip swallows the next command:
 * SET_STP was observed answered by the wakeup event itself, and the STP
 * options stayed at the default 0x11.
 */
static int me173x_wmt_wakeup(void)
{
	static const u8 wake_evt[] = { 0x02, 0x03, 0x02, 0x00, 0x00, 0x03 };
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	struct me173x_stp_frame *stale, *tmp, *fr;
	unsigned long flags;
	int ret = -ETIMEDOUT;

	if (!g_stp.uart)
		return -ENODEV;

	/* Drop events left over from earlier exchanges before sending,
	 * so the wakeup answer cannot be flushed by mistake.
	 */
	spin_lock_irqsave(&g_wmt_rx_lock, flags);
	list_for_each_entry_safe(stale, tmp, &g_wmt_rx_queue, list) {
		list_del(&stale->list);
		kfree(stale);
	}
	spin_unlock_irqrestore(&g_wmt_rx_lock, flags);

	mutex_lock(&g_stp_tx_lock);
	me173x_uart_putc(g_stp.uart, 0xff);
	mutex_unlock(&g_stp_tx_lock);

	while (time_before(jiffies, deadline)) {
		fr = NULL;
		spin_lock_irqsave(&g_wmt_rx_lock, flags);
		if (!list_empty(&g_wmt_rx_queue)) {
			fr = list_first_entry(&g_wmt_rx_queue,
					      struct me173x_stp_frame, list);
			list_del(&fr->list);
		}
		spin_unlock_irqrestore(&g_wmt_rx_lock, flags);
		if (!fr) {
			msleep(2);
			continue;
		}
		g_wmt_last_len = fr->len;
		memcpy(g_wmt_last_evt, fr->data,
		       min_t(unsigned int, fr->len,
			     sizeof(g_wmt_last_evt)));
		if (fr->len == sizeof(wake_evt) &&
		    !memcmp(fr->data, wake_evt, sizeof(wake_evt))) {
			ret = 0;
		} else {
			me173x_log("WMT wakeup: unexpected evt %d %*ph\n",
				   fr->len,
				   (int)min_t(unsigned int, fr->len, 32),
				   fr->data);
			ret = -EIO;
		}
		kfree(fr);
		break;
	}
	if (ret)
		me173x_log("WMT wakeup failed %d\n", ret);
	return ret;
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
/* Defined with their module_param below, needed earlier here. */
static int reset_per_seg;
static int do_set_stp;
static int tx_delay_ms;
static int broken_commands;

static int no_le;
module_param(no_le, int, 0644);
MODULE_PARM_DESC(no_le, "Hide LE support from the HCI core");

static int no_hci;
module_param(no_hci, int, 0644);
MODULE_PARM_DESC(no_hci, "Do not register the HCI device (manual bring-up)");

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
	u8 set_baud_cmd[] = {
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
	/* Vendor header: opcode 0x04, subtype 0x03.  Earlier observations
	 * of 0x02 0x03 ... were the wakeup event, which the chip sent
	 * because it was asleep when SET_STP arrived.
	 */
	static const u8 set_stp_evt[] = { 0x02, 0x04, 0x02, 0x00, 0x00, 0x03 };
	static const u8 query_stp_cmd[] = { 0x01, 0x04, 0x01, 0x00, 0x04 };
	static const u8 query_stp_evt_uart[] = {
		0x02, 0x04, 0x06, 0x00, 0x00, 0x04, 0xDF, 0x0E, 0x68, 0x01,
	};
	struct me173x_uart_stp *st = &g_stp;
	unsigned int pi;
	int ret;

	set_baud_cmd[5] = stp_baud & 0xff;
	set_baud_cmd[6] = (stp_baud >> 8) & 0xff;
	set_baud_cmd[7] = (stp_baud >> 16) & 0xff;
	set_baud_cmd[8] = (stp_baud >> 24) & 0xff;

	/* Reset the chip so its STP seq state and baud rate are
	 * deterministic (ROM: seq 0, 115200).  The ROM does not
	 * answer QUERY_BAUD/SET_BAUD (those are firmware commands);
	 * it accepts PATCH_ADDRESS directly, so download at 115200.
	 */
	/* RTC 32k to the combo is exported by the MSDC driver. */
	me173x_combo_reset(dev);
	mdelay(200);
	me173x_uart_set_baud(uart, 115200);
	ret = me173x_stp_rx_start(uart);
	if (ret)
		return ret;

	/* Stock wmt_core_init() reads the chip id and HW/FW version by
	 * WMT register access before selecting the patch.
	 */
	{
		u32 hw_ver = 0, fw_ver = 0, chip_id = 0;

		if (!me173x_wmt_reg_read(dev, st, 0x80000000, &hw_ver) &&
		    !me173x_wmt_reg_read(dev, st, 0x80000004, &fw_ver) &&
		    !me173x_wmt_reg_read(dev, st, 0x80000008, &chip_id))
			me173x_log("WMT chip: hw=0x%04x fw=0x%04x id=0x%04x\n",
				   hw_ver & 0xffff, fw_ver & 0xffff,
				   chip_id & 0xffff);
	}

	for (pi = 0; pi < ARRAY_SIZE(patch_names); pi++) {
		const struct firmware *fw;
		const u8 *body;
		unsigned int body_len, off, frag_no = 0, frag_total;
		u8 pcmd[20];

		ret = request_firmware(&fw, patch_names[pi], dev);
		if (ret) {
			me173x_log("UART patch: request_firmware(%s) failed %d\n",
				patch_names[pi], ret);
			return ret;
		}
		if (fw->size < 28) {
			me173x_log("UART patch: %s too small (%zu)\n",
				patch_names[pi], fw->size);
			release_firmware(fw);
			return -EINVAL;
		}
		body = fw->data + 28;
		body_len = fw->size - 28;

		ret = me173x_uart_wmt_xchg(dev, st, me173x_patch_address_cmd,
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
		me173x_log("UART patch %s: addr=%*ph body=%u\n",
			 patch_names[pi], 4, fw->data + 24, body_len);
		ret = me173x_uart_wmt_xchg(dev, st, pcmd, sizeof(pcmd),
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
			ret = me173x_uart_wmt_xchg(dev, st, pkt,
						   5 + frag_len,
						   me173x_patch_frag_evt,
						   sizeof(me173x_patch_frag_evt),
						   3000);
			kfree(pkt);
			if (ret < 0) {
				me173x_log("UART patch %s frag %u/%u failed %d\n",
					patch_names[pi], frag_no,
					frag_total, ret);
				goto out_fw;
			}
			frag_no++;
		}
		me173x_log("UART patch %s downloaded (%u frags)\n",
			 patch_names[pi], frag_no);
		if (reset_per_seg) {
			/* Vendor source resets after every segment, but
			 * on this chip that leaves the firmware aborting
			 * (ABT dump) and the BT core dead.
			 */
			ret = me173x_uart_wmt_xchg(dev, st, reset_cmd,
						   sizeof(reset_cmd),
						   reset_evt, sizeof(reset_evt),
						   2000);
			if (!ret) {
				me173x_log("UART patch: segment %u reset done\n",
					   pi);
				me173x_stp_wait_quiet(700, 3000);
			}
		}
out_fw:
		release_firmware(fw);
		if (ret < 0)
			return ret;
	}

	if (!reset_per_seg) {
		ret = me173x_uart_wmt_xchg(dev, st, reset_cmd, sizeof(reset_cmd),
					   reset_evt, sizeof(reset_evt), 2000);
		if (ret < 0)
			return ret;
		me173x_stp_wait_quiet(700, 3000);
	}
	me173x_log("UART patch: firmware running\n");

	/* Firmware STP state starts fresh after reset.  Confirm the
	 * 115200 link, switch to 4000000 baud, then set STP UART mode
	 * (vendor init_table_4/5).
	 */
	me173x_stp_reset_state(st);
	/* Drain whatever the chip emits while booting (up to 2s of
	 * quiet), then set STP mode before baud negotiation.
	 */
	me173x_stp_wait_quiet(700, 3000);
	/* Resync STP sequence state with the firmware before the baud
	 * switch; without it a single lost frame desyncs every later
	 * exchange (BT HCI commands then time out).
	 */
	if (use_inband_reset) {
		me173x_stp_inband_reset();
		mdelay(50);
		me173x_stp_wait_quiet(300, 1000);
	}
	ret = me173x_uart_wmt_xchg(dev, st, set_baud_cmd,
				   sizeof(set_baud_cmd),
				   set_baud_evt, sizeof(set_baud_evt), 2000);
	if (ret < 0)
		return ret;
	me173x_uart_set_baud(uart, stp_baud);
	mdelay(200);
	me173x_stp_reset_state(st);
	me173x_log("UART patch: baud switched to %d\n", stp_baud);

	/* Vendor wmt_core step 7: wake the chip with a raw 0xFF and read
	 * the wakeup event, then confirm the baud rate (test-only).
	 */
	ret = me173x_wmt_wakeup();
	if (ret < 0)
		me173x_log("WMT wakeup failed %d (continuing)\n", ret);
	me173x_uart_wmt_xchg(dev, st, query_baud_cmd,
			    sizeof(query_baud_cmd),
			    query_baud_evt_4m, sizeof(query_baud_evt_4m), 2000);

	/* Vendor wmt_stp_init_coex(): ant mode from mt6628_ant_m1.cfg
	 * (coex_wmt_ant_mode=1).
	 */
	{
		static const u8 coex_cmd[] = {
			0x01, 0x10, 0x02, 0x00, 0x01, 0x01,
		};
		static const u8 coex_evt[] = { 0x02, 0x10, 0x01, 0x00, 0x00 };

		ret = me173x_uart_wmt_xchg(dev, st, coex_cmd,
					   sizeof(coex_cmd), coex_evt,
					   sizeof(coex_evt), 2000);
		if (ret < 0)
			me173x_log("WMT coex failed %d (continuing)\n", ret);
	}

	/* Vendor order: crystal trim before the STP mode switch. */
	ret = me173x_crystal_trim(dev);
	if (ret < 0)
		me173x_log("crystal trim failed %d (continuing)\n", ret);

	if (do_set_stp) {
		ret = me173x_uart_wmt_xchg(dev, st, set_stp_cmd,
					   sizeof(set_stp_cmd),
					   set_stp_evt, sizeof(set_stp_evt),
					   2000);
		if (ret < 0)
			return ret;
		me173x_log("UART patch: STP mode set\n");
		me173x_stp_set_fullset(true);
		/* The chip needs a moment to switch its STP mechanism. */
		mdelay(30);
	}


	/* Accept either STP options report (default 0x11 or UART
	 * 0x01680EDF) and log it above via the evt dump.
	 */
	ret = me173x_uart_wmt_xchg(dev, st, query_stp_cmd,
				   sizeof(query_stp_cmd),
				   NULL, 0, 2000);
	if (ret < 0)
		return ret;
	me173x_log("UART patch: STP UART mode set, chip ready\n");
	WRITE_ONCE(g_stp.ack_auto_on, true);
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
#define ME173X_STAGE_BT		(1 << 7)
#define ME173X_STAGE_GPS	(1 << 8)
#define ME173X_STAGE_FM		(1 << 9)

static int stage_mask = -1;
module_param(stage_mask, int, 0644);
MODULE_PARM_DESC(stage_mask,
		 "Bitmask of bring-up stages to run: 1=PERI gate, 2=GPIO mux, 4=UART init/listen/sweep TX, 8=SDIO dump, 16=SDIO enable, 32=STP exchanges, 64=UART patch download, 128=PCI/BT (default -1 = all)");

static bool me173x_stage_on(int bit)
{
	return stage_mask < 0 || (stage_mask & bit);
}

static int do_set_stp;
module_param(do_set_stp, int, 0644);
MODULE_PARM_DESC(do_set_stp, "Send SET_STP and switch to fullset mode (kills the BT core on this firmware)");

static int reset_per_seg;
module_param(reset_per_seg, int, 0644);
MODULE_PARM_DESC(reset_per_seg, "WMT-reset the chip after each patch segment");

static int combo_reset;
module_param(combo_reset, int, 0644);
MODULE_PARM_DESC(combo_reset, "Pulse the MT6628 reset GPIO before bring-up");
static int start_delay_ms = 3000;
module_param(start_delay_ms, int, 0644);
MODULE_PARM_DESC(start_delay_ms,
		 "Delay in ms before bring-up starts (avoids the boot IO storm)");

static int combo_off_ms = 20;
module_param(combo_off_ms, int, 0644);
MODULE_PARM_DESC(combo_off_ms, "PMU/RST low time in ms during combo hw reset");
static int combo_pmu = -1;
module_param(combo_pmu, int, 0644);
MODULE_PARM_DESC(combo_pmu, "Drive the MT6628 PMU enable GPIO (176) to this level");

static bool g_wmt_func_state[4];	/* per WMTDRV_TYPE: last state sent */

static void me173x_combo_reset(struct device *dev)
{
	void __iomem *gpio;

	/* The chip loses all subsystem state on reset: forget what we
	 * have sent so the next func_on is not skipped.
	 */
	memset(g_wmt_func_state, 0, sizeof(g_wmt_func_state));
	gpio = ioremap(ME173X_GPIO_BASE, ME173X_GPIO_SIZE);
	if (!gpio) {
		me173x_log("combo reset: gpio ioremap failed\n");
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
	 * PMU high (rst time), RST high (on time).  The ME173X DCT
	 * assigns COMBO_PMU_EN to GPIO174 and COMBO_RST to GPIO225.
	 */
	CR_GPIO_OUT(225);
	CR_GPIO_OUT(174);
	me173x_log("combo hw_rst: PMU174+RST225 low\n");
	CR_CLR(174);
	CR_CLR(225);
	mdelay(combo_off_ms > 0 ? combo_off_ms : 20);
	CR_SET(174);
	mdelay(30);
	CR_SET(225);
	mdelay(50);
	me173x_log("combo hw_rst done, RST dout=%u PMU174 dout=%u\n",
		 (readw(gpio + 0x800 + CR_WORD_OFF(225)) >> CR_BIT(225)) & 1,
		 (readw(gpio + 0x800 + CR_WORD_OFF(174)) >> CR_BIT(174)) & 1);
	if (combo_pmu >= 0) {
		if (combo_pmu)
			CR_SET(174);
		else
			CR_CLR(174);
		me173x_log("combo PMU174 driven to %d\n", combo_pmu);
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
		me173x_log("peri ioremap failed\n");
		return;
	}
	sta = readl(peri + ME173X_PERI_PDN0_STA);
	writel(BIT(ME173X_UART2_CLK_BIT), peri + ME173X_PERI_PDN0_CLR);
	me173x_log("UART2 clk: STA 0x%08x -> 0x%08x\n", sta,
		 readl(peri + ME173X_PERI_PDN0_STA));
	iounmap(peri);
	}

	if (me173x_stage_on(ME173X_STAGE_GPIO)) {
	gpio = ioremap(ME173X_GPIO_BASE, ME173X_GPIO_SIZE);
	if (!gpio) {
		me173x_log("gpio ioremap failed\n");
		return;
	}
	/* MT6589 GPIO: MODE 3 bits/pin, 5 pins per VAL_REGS at 0x0C00;
	 * DIR/PULLEN/PULLSEL/IES/DOUT/DIN are 1 bit/pin, 16 pins per
	 * VAL_REGS at 0x0000/0x0200/0x0400/0x0100/0x0800/0x0A00.
	 * Each VAL_REGS has val at +0, set at +4, rst at +8.
	 * The MT6628 combo UART is UART3: GPIO219 = URXD3,
	 * GPIO220 = UTXD3, both mode 1 (per the stock DCT).
	 */
#define GP_MODE_OFF(pin)	(0xC00 + ((pin) / 5) * 16)
#define GP_MODE_SHIFT(pin)	(((pin) % 5) * 3)
#define GP_WORD_OFF(base, pin)	((base) + ((pin) / 16) * 16)
#define GP_BIT(pin)		((pin) % 16)
	writew(7 << GP_MODE_SHIFT(219), gpio + GP_MODE_OFF(219) + 8);
	writew(1 << GP_MODE_SHIFT(219), gpio + GP_MODE_OFF(219) + 4);
	writew(7 << GP_MODE_SHIFT(220), gpio + GP_MODE_OFF(220) + 8);
	writew(1 << GP_MODE_SHIFT(220), gpio + GP_MODE_OFF(220) + 4);
	/* RX: input, input-enable, pull-up.  TX: output, idle high. */
	writew(BIT(GP_BIT(219)), gpio + GP_WORD_OFF(0x000, 219) + 8);
	writew(BIT(GP_BIT(219)), gpio + GP_WORD_OFF(0x100, 219) + 4);
	writew(BIT(GP_BIT(219)), gpio + GP_WORD_OFF(0x200, 219) + 4);
	writew(BIT(GP_BIT(219)), gpio + GP_WORD_OFF(0x400, 219) + 4);
	writew(BIT(GP_BIT(220)), gpio + GP_WORD_OFF(0x000, 220) + 4);
	writew(BIT(GP_BIT(220)), gpio + GP_WORD_OFF(0x800, 220) + 4);
	me173x_log("UART3 pins: mode219=%u mode220=%u dir=0x%04x dout=0x%04x\n",
		 (readw(gpio + GP_MODE_OFF(219)) >> GP_MODE_SHIFT(219)) & 7,
		 (readw(gpio + GP_MODE_OFF(220)) >> GP_MODE_SHIFT(220)) & 7,
		 readw(gpio + GP_WORD_OFF(0x000, 219)),
		 readw(gpio + GP_WORD_OFF(0x800, 219)));
	iounmap(gpio);
	}

	if (me173x_stage_on(ME173X_STAGE_UART)) {
	uart = ioremap(ME173X_UART2_BASE, 0x400);
	if (!uart) {
		me173x_log("uart2 ioremap failed\n");
		return;
	}
	me173x_log("UART2 idle: LSR=0x%02x IIR=0x%02x MCR=0x%02x SCR=0x%02x HS=0x%02x\n",
		 readl(uart + 0x14) & 0xff, readl(uart + 0x08) & 0xff,
		 readl(uart + 0x10) & 0xff, readl(uart + 0x1c) & 0xff,
		 readl(uart + 0x24) & 0xff);

	writel(0x07, uart + 0x08);
	writel(0, uart + 0x04);
	writel(0x03, uart + 0x10);

	if (me173x_stage_on(ME173X_STAGE_UART_PATCH)) {
		int pret = me173x_uart_patch_download(dev, uart);

		me173x_log("UART patch download ret=%d\n", pret);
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

					me173x_log(
						 "UART2 RX@%u[%d]=0x%02x '%c'\n",
						 baud, got, c,
						 (c >= 32 && c < 127) ? c : '.');
					got++;
					} else {
						udelay(200);
					}
				}
			}
			me173x_log("UART2 sweep@%u got=%d\n", baud, got);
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
	me173x_log("CIS ptr=0x%06x ret=%d\n", addr, ret);
	for (n = 0; n < 64 && addr < 0x2000; n++) {
		if (me173x_sdio_readb(0, addr, &code))
			break;
		if (code == 0xff) {
			me173x_log("CIS end at 0x%x\n", addr);
			break;
		}
		if (me173x_sdio_readb(0, addr + 1, &len))
			break;
		memset(v, 0, sizeof(v));
		for (k = 0; k < min_t(int, len, 8); k++)
			me173x_sdio_readb(0, addr + 2 + k, &v[k]);
		me173x_log("CIS tpl[%d] @0x%x code=0x%02x len=%u data=%*ph\n",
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
		me173x_log("FBR%u id vendor=0x%04x device=0x%04x blk=0x%04x cis=0x%06x\n",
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
				me173x_log("  fn%u CIS @0x%x code=0x%02x len=%u data=%*ph\n",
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
	me173x_log("raw func%u enable: CCCR IOEx=0x%02x err=%d\n",
		 ME173X_SDIO_FN, ioe, ret);
	if (ret)
		return ret;

	if (!(ioe & ME173X_SDIO_FN_BIT)) {
		ret = me173x_sdio_writeb(0, 0x02, ioe | ME173X_SDIO_FN_BIT);
		me173x_log("raw func%u enable: write IOEx ret=%d\n",
			 ME173X_SDIO_FN, ret);
		if (ret)
			return ret;
	}

	{
		u8 ioe2 = 0;

		me173x_sdio_readb(0, 0x02, &ioe2);
		me173x_log("raw func%u enable: IOEx readback=0x%02x\n",
			 ME173X_SDIO_FN, ioe2);
	}
	for (tries = 0; tries < 20; tries++) {
		ret = me173x_sdio_readb(0, 0x03, &ior);
		if (tries == 0)
			me173x_log("raw func%u enable: IORx first read=0x%02x ret=%d\n",
				 ME173X_SDIO_FN, ior, ret);
		if (ret)
			return ret;
		if (ior & ME173X_SDIO_FN_BIT)
			break;
		msleep(1);
	}
	me173x_log("raw func%u enable: IORx=0x%02x tries=%u\n",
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
		me173x_log("CCCR[0x%02x]=0x%02x err=%d\n", i, v, ret);
		if (ret)
			return ret;
	}
	for (i = 0; i < 0x10; i++) {
		ret = me173x_sdio_readb(0, 0x100 * ME173X_SDIO_FN + i, &v);
		me173x_log("FBR%u[0x%02x]=0x%02x err=%d\n",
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
	me173x_log("%s pre-TX CHISR=0x%08x\n", tag, chisr);

	for (i = 0; i < xfer_len; i++) {
		ret = me173x_sdio_writeb(ME173X_SDIO_FN, ME173X_HIF_CTDR,
					 pkt[i]);
		if (ret)
			break;
	}
	me173x_log("%s TX %u bytes (hif_len=%u, stp_len=%u, payload=%u) ret=%d\n",
		 tag, xfer_len, hif_len, stp_len, len, ret);
	if (ret)
		goto out_release;

	for (i = 0; i < 100; i++) {
		ret = me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CHISR, &chisr);
		if (ret)
			break;
		if (chisr)
			me173x_log("%s poll%u CHISR=0x%08x\n", tag, i, chisr);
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
	me173x_log("%s result CHISR=0x%08x rx_len=%u CTFSR=0x%08x CRPLR=0x%08x CHLPCR=0x%08x\n",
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
			me173x_log("%s RX %u bytes ret=%d: %*ph\n",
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
			me173x_log("%s read err at +0x%x: %d\n", tag, i, ret);
			len = i;
			break;
		}
	}
	me173x_log("%s @0x%x len=%d: %*ph\n", tag, addr, len,
		 len, buf);
}


/* ---- Virtual PCI functions (see me173x-virt-pci-host) ----
 * 00:01.0 Wi-Fi        [0280] 4d45:0001
 * 00:02.0 Bluetooth    [0d11] 4d45:0002
 * 00:03.0 GPS          [0d02] 4d45:0003
 * 00:04.0 FM radio     [0d03] 4d45:0004
 * All four are backed by the MT6628 STP transport in this driver:
 * BT via HCI core, GPS via tty, FM via V4L2, WiFi via cfg80211.
 */
#define ME173X_WMT_DRV_BT	0
#define ME173X_WMT_DRV_FM	1
#define ME173X_WMT_DRV_GPS	2
#define ME173X_WMT_DRV_WIFI	3

static int me173x_wmt_func_ctrl(u8 drv_type, bool on)
{
	static const u8 evt[5] = { 0x02, 0x06, 0x01, 0x00, 0x00 };
	u8 cmd[6] = { 0x01, 0x06, 0x02, 0x00, drv_type, on ? 1 : 0 };
	int ret;

	/* Vendor wmt_lib keeps the per-subsystem state and does not
	 * resend func on/off for an unchanged state.  Sending BT func on
	 * twice makes this firmware raise an exception (itype/eva dump
	 * on the info channel), so mirror that behaviour.
	 */
	if (drv_type < ARRAY_SIZE(g_wmt_func_state) &&
	    g_wmt_func_state[drv_type] == on) {
		me173x_log("WMT func %u %s: already %s, skipped\n",
			   drv_type, on ? "on" : "off", on ? "on" : "off");
		return 0;
	}

	ret = me173x_uart_wmt_xchg(NULL, &g_stp, cmd, sizeof(cmd),
				  evt, sizeof(evt), 2000);
	if (!ret && drv_type < ARRAY_SIZE(g_wmt_func_state))
		g_wmt_func_state[drv_type] = on;
	return ret;
}

static int open_resync;
module_param(open_resync, int, 0644);
MODULE_PARM_DESC(open_resync, "Send the STP inband resync in hdev->open");

static int open_delay_ms;
module_param(open_delay_ms, int, 0644);
MODULE_PARM_DESC(open_delay_ms, "Delay in hdev->open before the HCI Reset");

static int me173x_bt_open(struct hci_dev *hdev)
{
	/* Vendor BT_open() enables the WMT function on every open and
	 * BT_close() disables it again: the cycle resets the BT core.
	 */
	int ret = me173x_wmt_func_ctrl(ME173X_WMT_DRV_BT, true);

	if (ret)
		me173x_log("BT open: WMT func on ret=%d\n", ret);
	if (open_delay_ms)
		msleep(open_delay_ms);
	if (open_resync) {
		me173x_stp_inband_reset();
		me173x_stp_wait_quiet(100, 600);
	}
	return 0;
}

static int me173x_bt_close(struct hci_dev *hdev)
{
	/* Vendor BT_close() turns the WMT function off. */
	me173x_wmt_func_ctrl(ME173X_WMT_DRV_BT, false);
	return 0;
}

static int me173x_bt_flush(struct hci_dev *hdev)
{
	return 0;
}

/* MTK vendor command to program the BT address (stock driver sends
 * {01 1a fc 06 <addr LSB first>}).
 */
#define ME173X_HCI_OP_MTK_SET_BDADDR	0xfc1a

static int me173x_bt_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	struct sk_buff *skb;

	u8 param[6];
	int i;

	/* Vendor command takes the address MSB first (stock sends
	 * {... 06 00 55 66 77 88 00} for 00:88:77:66:55:00).
	 */
	for (i = 0; i < 6; i++)
		param[i] = bdaddr->b[5 - i];
	skb = __hci_cmd_sync(hdev, ME173X_HCI_OP_MTK_SET_BDADDR, 6,
			     param, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		int ret = PTR_ERR(skb);

		bt_dev_err(hdev, "set bdaddr %pM failed (%d)", bdaddr, ret);
		return ret;
	}
	bt_dev_info(hdev, "bdaddr programmed to %pM", bdaddr);
	kfree_skb(skb);
	return 0;
}

static int me173x_bt_setup(struct hci_dev *hdev)
{
	/* BlueAngel starts with Read Local Version / Read Buffer Size
	 * instead of Reset.  Probe them first to see whether the core is
	 * alive before the Reset that the HCI core sends anyway.
	 */
	static const u16 probe_ops[] = { 0x1001, 0x1005 };
	struct sk_buff *skb;
	int ret;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(probe_ops); i++) {
		skb = __hci_cmd_sync(hdev, probe_ops[i], 0, NULL, 2000);
		if (IS_ERR(skb)) {
			ret = PTR_ERR(skb);
			bt_dev_err(hdev, "probe opcode %#06x failed (%d)",
				   probe_ops[i], ret);
			return ret;
		}
		bt_dev_info(hdev, "probe opcode %#06x ok len %u",
			    probe_ops[i], skb->len);
		kfree_skb(skb);
	}
	skb = __hci_cmd_sync(hdev, HCI_OP_RESET, 0, NULL, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		ret = PTR_ERR(skb);
		bt_dev_err(hdev, "HCI_Reset failed (%d)", ret);
		return ret;
	}
	bt_dev_info(hdev, "HCI_Reset ok");
	kfree_skb(skb);
	return 0;
}

/* The MT6628 BT firmware crashes on some HCI init commands (the LE
 * setup among them: the chip goes silent on Write LE Host Support).
 * Dropping the command and answering with a synthetic Command
 * Complete keeps the HCI core's init sequence going.
 */
static bool me173x_bt_cmd_blocked(u16 opcode)
{
	switch (opcode) {
	case 0x0c56:	/* Write LE Host Support */
		return true;
	default:
		return false;
	}
}

static void me173x_hci_cmd_complete(struct hci_dev *hdev, u16 opcode)
{
	struct sk_buff *skb = bt_skb_alloc(6, GFP_ATOMIC);
	u8 *p;

	if (!skb)
		return;
	p = skb_put(skb, 6);
	p[0] = 0x0e;		/* Command Complete */
	p[1] = 0x04;		/* plen: ncmd + opcode + status */
	p[2] = 0x01;		/* num_hci_cmd_packets */
	p[3] = opcode & 0xff;
	p[4] = opcode >> 8;
	p[5] = 0x00;		/* status: success */
	bt_cb(skb)->pkt_type = HCI_EVENT_PKT;
	hci_recv_frame(hdev, skb);
}

/* The firmware also crashes on LE controller commands (e.g. LE Set
 * Advertising Parameters during discovery), and the vendor Android
 * stack never used LE.  Clear the LE capability bit in the feature
 * responses so the HCI core does not enable LE at all.
 */
#define ME173X_LMP_LE 0x40	/* features[0] byte 4, bit 6 */

static void me173x_bt_fix_features(struct sk_buff *skb)
{
	u8 *p = skb->data;
	unsigned int len = skb->len;
	u16 opcode;

	if (len < 6 || p[0] != 0x0e)	/* HCI Command Complete */
		return;
	opcode = p[3] | (p[4] << 8);
	if (opcode == 0x1003 && len >= 14 && p[5] == 0) {
		/* status, features[8] */
		p[6 + 4] &= ~ME173X_LMP_LE;
		me173x_log("BT filter: LE bit cleared in local features\n");
	} else if (opcode == 0x1004 && len >= 16 && p[5] == 0 &&
		   p[6] == 0) {
		/* status, page, max_page, features[8] */
		p[8 + 4] &= ~ME173X_LMP_LE;
		me173x_log("BT filter: LE bit cleared in extended features p0\n");
	}
}

static int me173x_bt_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	u8 type = hci_skb_pkt_type(skb);
	u8 *payload;
	int ret = 0;

	if (type == HCI_COMMAND_PKT && skb->len >= 2) {
		u16 opcode = skb->data[0] | (skb->data[1] << 8);

		if (me173x_bt_cmd_blocked(opcode)) {
			me173x_log("BT filter: opcode %#06x dropped, ack synthesized\n",
				   opcode);
			me173x_hci_cmd_complete(hdev, opcode);
			kfree_skb(skb);
			return 0;
		}
		/* Inquiry with num_rsp=0 (unlimited) crashes this
		 * firmware; request a bounded number of responses.
		 */
		if (opcode == 0x0401 && skb->len >= 8 && skb->data[7] == 0) {
			me173x_log("BT filter: inquiry num_rsp 0 -> 8\n");
			skb->data[7] = 8;
		}
	}

	payload = kmalloc(skb->len + 1, GFP_KERNEL);

	if (!payload) {
		kfree_skb(skb);
		return -ENOMEM;
	}
	if (tx_delay_ms)
		msleep(tx_delay_ms);
	payload[0] = type;
	memcpy(payload + 1, skb->data, skb->len);
	if (stp_debug)
		me173x_log("BT TX type %u len %u %*ph\n", type, skb->len,
			   (int)min_t(unsigned int, skb->len, 16), skb->data);
	ret = me173x_stp_send_frame(&g_stp, ME173X_STP_TYPE_BT, payload,
				    skb->len + 1);
	kfree(payload);
	kfree_skb(skb);
	return ret < 0 ? ret : 0;
}


/* ---- GPS over tty (/dev/ttyME0), STP type 2 = NMEA ---- */
static struct tty_driver *g_gps_tty_driver;

static void me173x_gpio_mode_out(void __iomem *gpio, int pin, int mode,
				 int out_high)
{
	unsigned int mode_off = 0xC00 + (pin / 5) * 16;
	unsigned int shift = (pin % 5) * 3;
	unsigned int word_off = (pin / 16) * 16;
	unsigned int bit = pin % 16;

	writew(7 << shift, gpio + mode_off + 8);
	writew(mode << shift, gpio + mode_off + 4);
	writew(BIT(bit), gpio + word_off + 4);	/* DIR = out */
	if (out_high)
		writew(BIT(bit), gpio + 0x800 + word_off + 4);
	else
		writew(BIT(bit), gpio + 0x800 + word_off + 8);
}

static void me173x_gps_pins(bool on)
{
	void __iomem *gpio = ioremap(ME173X_GPIO_BASE, ME173X_GPIO_SIZE);

	if (!gpio)
		return;
	/* GPS_SYNC GPIO141: mode 4 = MD1_GPS_SYNC (DCT), mode 0 when off.
	 * GPS_LNA GPIO175: GPIO out, high when GPS is on.
	 */
	me173x_gpio_mode_out(gpio, 141, on ? 4 : 0, false);
	me173x_gpio_mode_out(gpio, 175, 0, on);
	iounmap(gpio);
	me173x_log("me173x-modem: GPS pins sync141=%s lna175=%s\n",
		 on ? "mux" : "gpio", on ? "high" : "low");
}

/* ---- NVRAM-provided device data ----
 * The MTK NVRAM container is parsed by the stock libnvram (MTD based);
 * until that format is decoded here, fall back to valid unicast
 * globally-administered placeholder addresses.
 */
static const u8 me173x_bt_mac_fallback[6] = { 0x00, 0x00, 0x46, 0xbb, 0xff, 0x01 };
static const u8 me173x_wifi_mac_fallback[6] = { 0x00, 0x00, 0x46, 0xee, 0xaa, 0x02 };
static u8 me173x_wifi_mac[6];

/* NVRAM item layout inside the data block (addresses verified against
 * the stock libnvram decode on the reference image):
 *
 *   block+0x000  WIFI          (514)   WiFi MAC at +4
 *   block+0x202  BT_Addr       (32)    BT MAC at +0
 *   block+0x222  WIFI_CUSTOM   (6)
 *   block+0x228  HWMON_ACC     (14)
 *   block+0x236  FILE_VER     (3256)   starts with "NVRAM_VER_INFO"
 *   block+0xEEE  AUXADC        (78)
 *   block+0xF3C  CAMERA_SHADING (1536000)
 *
 * The block start is derived from the FILE_VER anchor, so the values
 * are found by address rather than by scanning for MAC-like bytes.
 */
#define ME173X_NVRAM_FILEVER_OFF	0x236
#define ME173X_NVRAM_WIFI_MAC_OFF	0x004
#define ME173X_NVRAM_BT_MAC_OFF		0x202

static int me173x_nvram_find_block(unsigned int *block)
{
	static const char marker[] = "NVRAM_VER_INFO";
	unsigned int i, limit;

	if (!g_nvram_buf || g_nvram_len < sizeof(marker))
		return -ENODATA;
	limit = g_nvram_len - sizeof(marker);
	for (i = 0; i <= limit; i++) {
		if (memcmp(g_nvram_buf + i, marker, sizeof(marker) - 1))
			continue;
		if (i < ME173X_NVRAM_FILEVER_OFF)
			return -ENOENT;
		*block = i - ME173X_NVRAM_FILEVER_OFF;
		return 0;
	}
	return -ENOENT;
}

static int tx_delay_ms;
module_param(tx_delay_ms, int, 0644);
MODULE_PARM_DESC(tx_delay_ms, "Delay before each HCI frame sent to the chip");

static int broken_commands;
module_param(broken_commands, int, 0644);
MODULE_PARM_DESC(broken_commands, "Set HCI_QUIRK_BROKEN_LOCAL_COMMANDS");

static int broken_stored_key = 1;
module_param(broken_stored_key, int, 0644);
MODULE_PARM_DESC(broken_stored_key, "Set HCI_QUIRK_BROKEN_STORED_LINK_KEY");

static int bt_set_addr = 1;
module_param(bt_set_addr, int, 0644);
MODULE_PARM_DESC(bt_set_addr, "Program the NVRAM BT address into the controller");

static void me173x_nvram_get_mac(bool bt, u8 out[6])
{
	static const u8 zero[6], ff[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	unsigned int block, off = bt ? ME173X_NVRAM_BT_MAC_OFF :
				       ME173X_NVRAM_WIFI_MAC_OFF;
	u8 mac[6];

	if (!me173x_nvram_find_block(&block) &&
	    block + off + 6 <= g_nvram_len) {
		memcpy(mac, g_nvram_buf + block + off, 6);
		if (!(mac[0] & 1) && !(mac[0] == 0 && mac[1] == 0) &&
		    memcmp(mac, zero, 6) && memcmp(mac, ff, 6)) {
			memcpy(out, mac, 6);
			return;
		}
		me173x_log("NVRAM %s MAC invalid %pM, using fallback\n",
			   bt ? "BT" : "WiFi", mac);
	} else {
		me173x_log("NVRAM block not found for %s MAC, using fallback\n",
			   bt ? "BT" : "WiFi");
	}
	memcpy(out, bt ? me173x_bt_mac_fallback : me173x_wifi_mac_fallback,
	       sizeof(me173x_bt_mac_fallback));
}

static const struct tty_port_operations me173x_gps_port_ops = {
	/* No carrier or hardware handshake on the STP link. */
};

static int me173x_gps_tty_open(struct tty_struct *tty, struct file *filp)
{
	g_gps_tty_struct = tty;
	return tty_port_open(&g_gps_port, tty, filp);
}

static void me173x_gps_tty_close(struct tty_struct *tty, struct file *filp)
{
	g_gps_tty_struct = NULL;
	tty_port_close(&g_gps_port, tty, filp);
}

static ssize_t me173x_gps_tty_write(struct tty_struct *tty, const u8 *buf,
				    size_t count)
{
	/* tty core passes a kernel buffer here - no copy_from_user. */
	me173x_stp_send_frame(&g_stp, ME173X_STP_TYPE_GPS, buf, count);
	return count;
}

static void me173x_gps_tty_set_termios(struct tty_struct *tty,
				       const struct ktermios *old)
{
	/* No hardware termios: the STP link has its own framing. */
}

static unsigned int me173x_gps_tty_write_room(struct tty_struct *tty)
{
	return 4096;
}

static const struct tty_operations me173x_gps_tty_ops = {
	.open = me173x_gps_tty_open,
	.close = me173x_gps_tty_close,
	.write = me173x_gps_tty_write,
	.write_room = me173x_gps_tty_write_room,
	.set_termios = me173x_gps_tty_set_termios,
};

/* WMT SET_REG write (opcode 8, op=1 write, type=1 reg), 1 register. */
static int me173x_wmt_reg_write(u32 addr, u32 val, u32 mask)
{
	static const u8 evt[8] = { 0x02, 0x08, 0x04, 0x00, 0x00, 0x00, 0x00, 0x01 };
	u8 cmd[20] = {
		0x01, 0x08, 0x10, 0x00, 0x01, 0x01, 0x00, 0x01,
	};
	int ret;

	memcpy(cmd + 8, &addr, 4);
	memcpy(cmd + 12, &val, 4);
	memcpy(cmd + 16, &mask, 4);
	ret = me173x_uart_wmt_xchg(NULL, &g_stp, cmd, sizeof(cmd),
				   evt, sizeof(evt), 2000);
	if (ret)
		me173x_log("me173x-modem: WMT reg write 0x%08x val 0x%08x ret=%d\n",
			addr, val, ret);
	return ret;
}

/* ---- FM radio via V4L2 (/dev/radio0) ---- */
#define ME173X_FM_FREQ_MIN	1400000U	/* 87.5 MHz in 62.5 Hz units */
#define ME173X_FM_FREQ_MAX	1728000U	/* 108 MHz */

extern int me173x_fm_stack_init(void);
extern void me173x_fm_stack_exit(void);
extern int me173x_fm_powerup_tune(unsigned int freq100k);
extern int me173x_fm_powerdown_bridge(void);
extern int me173x_fm_rds_read(void __user *buf, unsigned int len);
extern int me173x_fm_seek(unsigned int freq100k);
extern int me173x_fm_set_mute(int mute);
extern int me173x_fm_set_mono(int mono);
extern int me173x_fm_get_mono(void);
extern int me173x_fm_reg_read(unsigned short addr, unsigned short *val);
extern int me173x_fm_reg_write(unsigned short addr, unsigned short val);

static int fm_reg;
static int me173x_fm_reg_set(const char *val, const struct kernel_param *kp)
{
	unsigned int addr, wval;
	unsigned short rd = 0;
	int ret;

	if (sscanf(val, "%x:%x", &addr, &wval) == 2) {
		ret = me173x_fm_reg_write(addr, wval);
		me173x_log("fm_reg write 0x%x=0x%x ret=%d\n", addr, wval, ret);
		return 0;
	}
	if (sscanf(val, "%x", &addr) != 1)
		return -EINVAL;
	ret = me173x_fm_reg_read(addr, &rd);
	me173x_log("fm_reg read 0x%x=0x%x ret=%d\n", addr, rd, ret);
	return 0;
}
static const struct kernel_param_ops me173x_fm_reg_ops = {
	.set = me173x_fm_reg_set,
	.get = param_get_int,
};
module_param_cb(fm_reg, &me173x_fm_reg_ops, &fm_reg, 0644);
MODULE_PARM_DESC(fm_reg, "Read (addr) or write (addr:value) an FM register");

extern int me173x_fm_force_patch;
static int fm_force_patch;
static int me173x_fm_force_patch_set(const char *val, const struct kernel_param *kp)
{
	int ret = kstrtoint(val, 0, &fm_force_patch);

	if (ret)
		return ret;
	me173x_fm_force_patch = fm_force_patch;
	me173x_log("fm force patch = %d\n", fm_force_patch);
	return 0;
}
static const struct kernel_param_ops me173x_fm_force_patch_ops = {
	.set = me173x_fm_force_patch_set,
	.get = param_get_int,
};
module_param_cb(fm_force_patch, &me173x_fm_force_patch_ops, &fm_force_patch, 0644);
MODULE_PARM_DESC(fm_force_patch, "Force FM patch/coeff version (0 = from ROM)");

static unsigned int fm_seek_freq;
static int me173x_fm_seek_set(const char *val, const struct kernel_param *kp)
{
	unsigned int f;
	int ret = kstrtouint(val, 0, &f);

	if (ret)
		return ret;
	fm_seek_freq = f;
	ret = me173x_fm_seek(f);
	me173x_log("fm_seek %u ret=%d\n", f, ret);
	return ret;
}
static const struct kernel_param_ops me173x_fm_seek_ops = {
	.set = me173x_fm_seek_set,
	.get = param_get_uint,
};
module_param_cb(fm_seek, &me173x_fm_seek_ops, &fm_seek_freq, 0644);
MODULE_PARM_DESC(fm_seek, "Seek FM upwards from this frequency (100 kHz units)");

static int fm_mute;
static int me173x_fm_mute_set(const char *val, const struct kernel_param *kp)
{
	int ret = kstrtoint(val, 0, &fm_mute);

	if (ret)
		return ret;
	ret = me173x_fm_set_mute(fm_mute);
	me173x_log("fm_mute %d ret=%d\n", fm_mute, ret);
	return ret;
}
static const struct kernel_param_ops me173x_fm_mute_ops = {
	.set = me173x_fm_mute_set,
	.get = param_get_int,
};
module_param_cb(fm_mute, &me173x_fm_mute_ops, &fm_mute, 0644);
MODULE_PARM_DESC(fm_mute, "Mute (1) or unmute (0) FM audio");

static int fm_mono;
static int me173x_fm_mono_set(const char *val, const struct kernel_param *kp)
{
	int ret = kstrtoint(val, 0, &fm_mono);

	if (ret)
		return ret;
	ret = me173x_fm_set_mono(fm_mono);
	me173x_log("fm_mono %d ret=%d\n", fm_mono, ret);
	return ret;
}
static const struct kernel_param_ops me173x_fm_mono_ops = {
	.set = me173x_fm_mono_set,
	.get = param_get_int,
};
module_param_cb(fm_mono, &me173x_fm_mono_ops, &fm_mono, 0644);
MODULE_PARM_DESC(fm_mono, "Force mono (1) or stereo (0) FM reception");

static unsigned int fm_tune_freq;
static int me173x_fm_tune_set(const char *val, const struct kernel_param *kp)
{
	unsigned int f;
	int ret;

	ret = kstrtouint(val, 0, &f);
	if (ret)
		return ret;
	if (f)
		ret = me173x_fm_powerup_tune(f);
	else
		ret = me173x_fm_powerdown_bridge();
	fm_tune_freq = f;
	me173x_log("fm_tune %u ret=%d\n", f, ret);
	return ret;
}
static const struct kernel_param_ops me173x_fm_tune_ops = {
	.set = me173x_fm_tune_set,
	.get = param_get_uint,
};
module_param_cb(fm_tune, &me173x_fm_tune_ops, &fm_tune_freq, 0644);
MODULE_PARM_DESC(fm_tune, "Tune FM to this frequency in 100 kHz units (0 = power down)");

static struct v4l2_device g_fm_v4l2_dev;
static struct video_device *g_fm_vdev;
static struct mutex g_fm_lock;
static unsigned int g_fm_freq = ME173X_FM_FREQ_MIN;
static unsigned int g_fm_audmode = V4L2_TUNER_MODE_STEREO;

static int me173x_fm_querycap(struct file *file, void *priv,
			      struct v4l2_capability *cap)
{
	strscpy(cap->driver, "me173x-fm", sizeof(cap->driver));
	strscpy(cap->card, "MT6628 FM Radio", sizeof(cap->card));
	cap->device_caps = V4L2_CAP_RADIO | V4L2_CAP_TUNER;
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;
	return 0;
}

static int me173x_fm_g_tuner(struct file *file, void *priv,
			    struct v4l2_tuner *t)
{
	if (t->index)
		return -EINVAL;
	strscpy(t->name, "FM", sizeof(t->name));
	t->type = V4L2_TUNER_RADIO;
	t->capability = V4L2_TUNER_CAP_LOW | V4L2_TUNER_CAP_STEREO |
			V4L2_TUNER_CAP_RDS | V4L2_TUNER_CAP_FREQ_BANDS;
	t->rangelow = ME173X_FM_FREQ_MIN;
	t->rangehigh = ME173X_FM_FREQ_MAX;
	t->rxsubchans = V4L2_TUNER_SUB_MONO | V4L2_TUNER_SUB_STEREO;
	t->audmode = g_fm_audmode;
	{
		int ms = me173x_fm_get_mono();

		if (ms >= 0)
			t->audmode = ms ? V4L2_TUNER_MODE_MONO :
					 V4L2_TUNER_MODE_STEREO;
	}
	t->signal = 0xffff;	/* TODO(fm): read RSSI from the chip */
	return 0;
}

static int me173x_fm_s_tuner(struct file *file, void *priv,
			    const struct v4l2_tuner *t)
{
	if (t->index)
		return -EINVAL;
	g_fm_audmode = t->audmode;
	me173x_fm_set_mono(t->audmode == V4L2_TUNER_MODE_MONO);
	return 0;
}

static int me173x_fm_g_frequency(struct file *file, void *priv,
				struct v4l2_frequency *f)
{
	f->type = V4L2_TUNER_RADIO;
	f->frequency = g_fm_freq;
	return 0;
}

static int me173x_fm_s_frequency(struct file *file, void *priv,
				const struct v4l2_frequency *f)
{
	if (f->type != V4L2_TUNER_RADIO)
		return -EINVAL;
	if (f->frequency < ME173X_FM_FREQ_MIN ||
	    f->frequency > ME173X_FM_FREQ_MAX)
		return -EINVAL;
	g_fm_freq = f->frequency;
	/* V4L2 radio frequencies are in 62.5 Hz units: 87.5 MHz =
	 * 1400000, i.e. 100 kHz = 1600 units.
	 */
	me173x_fm_powerup_tune(f->frequency / 1600);
	return 0;
}

static const struct v4l2_ioctl_ops me173x_fm_ioctl_ops = {
	.vidioc_querycap = me173x_fm_querycap,
	.vidioc_g_tuner = me173x_fm_g_tuner,
	.vidioc_s_tuner = me173x_fm_s_tuner,
	.vidioc_g_frequency = me173x_fm_g_frequency,
	.vidioc_s_frequency = me173x_fm_s_frequency,
};

static int me173x_fm_open(struct file *file)
{
	return v4l2_fh_open(file);
}

static int me173x_fm_release(struct file *file)
{
	return v4l2_fh_release(file);
}

static ssize_t me173x_fm_read(struct file *file, char __user *buf,
			      size_t count, loff_t *ppos)
{
	return me173x_fm_rds_read(buf, count);
}

static const struct v4l2_file_operations me173x_fm_fops = {
	.owner = THIS_MODULE,
	.open = me173x_fm_open,
	.release = me173x_fm_release,
	.read = me173x_fm_read,
	.unlocked_ioctl = video_ioctl2,
};

/* Stock mt_combo_audio_ctrl() routes the combo FM I2S to the codec via
 * the audio machine driver.  We only note the request for now.
 */
int mt_combo_audio_ctrl(int state)
{
	me173x_log("combo audio ctrl state=%d\n", state);
	return 0;
}

static int me173x_fm_probe_pci(struct pci_dev *pdev)
{
	int ret;

	mutex_init(&g_fm_lock);
	/* The FM core can stay unresponsive after the patch reset;
	 * cycle it off/on and retry before giving up.
	 */
	me173x_wmt_func_ctrl(ME173X_WMT_DRV_FM, false);
	mdelay(100);
	{
		int tries;

		for (tries = 0; tries < 3; tries++) {
			ret = me173x_wmt_func_ctrl(ME173X_WMT_DRV_FM, true);
			if (!ret)
				break;
			mdelay(200);
		}
	}
	if (ret) {
		me173x_log("FM func on failed %d\n", ret);
		return ret;
	}
	ret = me173x_fm_stack_init();
	if (ret) {
		me173x_log("FM stack init failed %d\n", ret);
		goto err_func;
	}
	ret = v4l2_device_register(&pdev->dev, &g_fm_v4l2_dev);
	if (ret)
		goto err_func;

	g_fm_vdev = video_device_alloc();
	if (!g_fm_vdev) {
		ret = -ENOMEM;
		goto err_v4l2;
	}
	strscpy(g_fm_vdev->name, "MT6628 FM radio", sizeof(g_fm_vdev->name));
	g_fm_vdev->v4l2_dev = &g_fm_v4l2_dev;
	g_fm_vdev->fops = &me173x_fm_fops;
	g_fm_vdev->ioctl_ops = &me173x_fm_ioctl_ops;
	g_fm_vdev->release = video_device_release;
	g_fm_vdev->lock = &g_fm_lock;
	g_fm_vdev->device_caps = V4L2_CAP_RADIO | V4L2_CAP_TUNER;

	ret = video_register_device(g_fm_vdev, VFL_TYPE_RADIO, -1);
	if (ret) {
		video_device_release(g_fm_vdev);
		g_fm_vdev = NULL;
		goto err_v4l2;
	}
	me173x_log("FM radio registered (/dev/radio0)\n");
	return 0;

err_v4l2:
	v4l2_device_unregister(&g_fm_v4l2_dev);
err_func:
	me173x_wmt_func_ctrl(ME173X_WMT_DRV_FM, false);
	return ret;
}

static void me173x_fm_remove_pci(struct pci_dev *pdev)
{
	me173x_fm_stack_exit();
	if (g_fm_vdev) {
		video_unregister_device(g_fm_vdev);
		g_fm_vdev = NULL;
	}
	v4l2_device_unregister(&g_fm_v4l2_dev);
	me173x_wmt_func_ctrl(ME173X_WMT_DRV_FM, false);
	me173x_log("FM radio removed\n");
}

static int me173x_gps_probe_pci(struct pci_dev *pdev)
{
	int ret;

	me173x_gps_pins(true);
	/* Chip-side GPS sync pin mux: 0x80050078 bits 30:28 = 1. */
	me173x_wmt_reg_write(0x80050078, 1u << 28, 7u << 28);
	me173x_wmt_func_ctrl(ME173X_WMT_DRV_GPS, false);
	mdelay(100);
	ret = me173x_wmt_func_ctrl(ME173X_WMT_DRV_GPS, true);
	if (ret) {
		me173x_log("GPS func on failed %d\n", ret);
		me173x_gps_pins(false);
		return ret;
	}
	/* Kick the GPS DSP with a hot start and let it talk; RX is
	 * logged in the proc log even before the tty is opened.
	 */
	{
		static const u8 hot[] = "$PMTK010,002*2D\r\n";

		me173x_stp_send_frame(&g_stp, ME173X_STP_TYPE_GPS,
				      hot, sizeof(hot) - 1);
		mdelay(300);
	}

	tty_port_init(&g_gps_port);
	g_gps_port.ops = &me173x_gps_port_ops;
	/* Standard serial name: ttyS0-4 are the dummy 8250 ports,
	 * this UART GPS is the next serial port, ttyS5.
	 */
	g_gps_tty_driver = tty_alloc_driver(6, TTY_DRIVER_DYNAMIC_DEV);
	if (IS_ERR(g_gps_tty_driver)) {
		ret = PTR_ERR(g_gps_tty_driver);
		g_gps_tty_driver = NULL;
		goto err_pins;
	}
	g_gps_tty_driver->driver_name = "me173x_gps";
	g_gps_tty_driver->name = "ttyS";
	g_gps_tty_driver->major = 0;
	g_gps_tty_driver->minor_start = 0;
	g_gps_tty_driver->type = TTY_DRIVER_TYPE_SERIAL;
	g_gps_tty_driver->subtype = SERIAL_TYPE_NORMAL;
	g_gps_tty_driver->init_termios = tty_std_termios;
	g_gps_tty_driver->init_termios.c_cflag =
		B9600 | CS8 | CREAD | HUPCL | CLOCAL;
	g_gps_tty_driver->flags |= TTY_DRIVER_REAL_RAW;
	g_gps_tty_driver->ops = &me173x_gps_tty_ops;

	ret = tty_register_driver(g_gps_tty_driver);
	if (ret)
		goto err_put;
	tty_port_register_device(&g_gps_port, g_gps_tty_driver, 5, NULL);
	me173x_log("GPS tty registered (/dev/ttyS5)\n");
	return 0;

err_put:
	tty_driver_kref_put(g_gps_tty_driver);
	g_gps_tty_driver = NULL;
err_pins:
	me173x_wmt_func_ctrl(ME173X_WMT_DRV_GPS, false);
	me173x_gps_pins(false);
	return ret;
}

static void me173x_gps_remove_pci(struct pci_dev *pdev)
{
	if (g_gps_tty_driver) {
		tty_unregister_device(g_gps_tty_driver, 5);
		tty_unregister_driver(g_gps_tty_driver);
		tty_driver_kref_put(g_gps_tty_driver);
		g_gps_tty_driver = NULL;
	}
	me173x_wmt_func_ctrl(ME173X_WMT_DRV_GPS, false);
	me173x_gps_pins(false);
	me173x_log("GPS removed\n");
}

static int me173x_bt_probe_pci(struct pci_dev *pdev)
{
	u8 bdaddr[6];
	struct hci_dev *hdev;
	int ret;

	if (!me173x_stage_on(ME173X_STAGE_BT)) {
		me173x_log("BT probe skipped by stage mask\n");
		return 0;
	}
	me173x_nvram_get_mac(true, bdaddr);

	me173x_log("BT probe start\n");
	ret = me173x_wmt_func_ctrl(ME173X_WMT_DRV_BT, true);
	me173x_log("BT func on ret=%d\n", ret);
	if (ret)
		return ret;
	if (no_hci) {
		me173x_log("HCI registration skipped (no_hci)\n");
		return 0;
	}

	hdev = hci_alloc_dev();
	if (!hdev) {
		me173x_log("hci_alloc_dev failed\n");
		return -ENOMEM;
	}
	/* Present the controller as the PCI Bluetooth function it is,
	 * so userspace sees it under the PCI device, not as a virtual
	 * controller "from nowhere".
	 */
	hdev->bus = HCI_PCI;
	SET_HCIDEV_DEV(hdev, &pdev->dev);
	hdev->open = me173x_bt_open;
	hdev->close = me173x_bt_close;
	hdev->flush = me173x_bt_flush;
	hdev->send = me173x_bt_send;
	hdev->setup = me173x_bt_setup;
	memcpy(hdev->public_addr.b, bdaddr, sizeof(bdaddr));
	me173x_log("BT MAC %pM (nvram or fallback)\n", bdaddr);
	/* The MT6628 boots with a default address; mark it invalid so
	 * the HCI core programs public_addr through set_bdaddr.
	 */
	if (bt_set_addr) {
		hci_set_quirk(hdev, HCI_QUIRK_INVALID_BDADDR);
		hdev->set_bdaddr = me173x_bt_set_bdaddr;
	}
	/* This firmware returns Unknown Command for Read Local
	 * Extended Features page >= 2; without the quirk the init
	 * stage fails and no mgmt index is ever created.
	 */
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LOCAL_EXT_FEATURES_PAGE_2);
	/* The firmware stops answering right after Delete Stored Link
	 * Key; the command is redundant, so skip it.
	 */
	if (broken_stored_key)
		hci_set_quirk(hdev, HCI_QUIRK_BROKEN_STORED_LINK_KEY);
	if (broken_commands)
		hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LOCAL_COMMANDS);
	if (no_le) {
		/* The MT6628's LE support is a bolt-on; the vendor
		 * Android stack never used it and the firmware halts
		 * during the LE init commands.
		 */
		hdev->features[0][4] &= ~LMP_LE;
		hdev->features[1][4] &= ~LMP_LE;
	}

	ret = hci_register_dev(hdev);
	me173x_log("hci_register_dev ret=%d\n", ret);
	if (ret) {
		hci_free_dev(hdev);
		return ret;
	}
	g_hci_dev = hdev;
	pci_set_drvdata(pdev, hdev);
	me173x_log("Bluetooth HCI registered\n");
	return 0;
}

static void me173x_bt_remove_pci(struct pci_dev *pdev)
{
	struct hci_dev *hdev = pci_get_drvdata(pdev);

	g_hci_dev = NULL;
	if (hdev) {
		hci_unregister_dev(hdev);
		hci_free_dev(hdev);
	}
	me173x_wmt_func_ctrl(ME173X_WMT_DRV_BT, false);
	me173x_log("Bluetooth removed\n");
}

static int me173x_pci_probe(struct pci_dev *pdev,
			    const struct pci_device_id *id)
{
	/* Bind functions one by one as they are implemented, in the
	 * order they come up in this driver; unimplemented functions
	 * stay unbound for now.
	 * TODO(nvram): BT address / WiFi MAC come from chip NVRAM.
	 */
	me173x_log("PCI probe device=0x%04x\n", id->device);
	switch (id->device) {
	case 0x0002:
		return me173x_bt_probe_pci(pdev);
	case 0x0001:
		me173x_log("Wi-Fi function present (cfg80211 TODO)\n");
		return -ENODEV;
	case 0x0003:
		if (!me173x_stage_on(ME173X_STAGE_GPS)) {
			me173x_log("GPS probe skipped by stage mask\n");
			return 0;
		}
		return me173x_gps_probe_pci(pdev);
	case 0x0004:
		if (!me173x_stage_on(ME173X_STAGE_FM)) {
			me173x_log("FM probe skipped by stage mask\n");
			return 0;
		}
		return me173x_fm_probe_pci(pdev);
	default:
		return -ENODEV;
	}
}

static void me173x_pci_remove(struct pci_dev *pdev)
{
	if (pdev->device == 0x0002)
		me173x_bt_remove_pci(pdev);
	else if (pdev->device == 0x0003)
		me173x_gps_remove_pci(pdev);
	else if (pdev->device == 0x0004)
		me173x_fm_remove_pci(pdev);
}

static const struct pci_device_id me173x_pci_ids[] = {
	{ PCI_DEVICE(0x4d45, 0x0001) },
	{ PCI_DEVICE(0x4d45, 0x0002) },
	{ PCI_DEVICE(0x4d45, 0x0003) },
	{ PCI_DEVICE(0x4d45, 0x0004) },
	{ 0 }
};

static struct pci_driver me173x_pci_driver = {
	.name = "me173x-modem",
	.id_table = me173x_pci_ids,
	.probe = me173x_pci_probe,
	.remove = me173x_pci_remove,
};

static bool g_pci_registered;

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

	{
		ret = pci_register_driver(&me173x_pci_driver);
		if (!ret) {
			g_pci_registered = true;
			/* Registration alone did not probe the already
			 * enumerated virtual devices on this kernel (a
			 * sysfs rescan does).  Rescan bus 0 explicitly.
			 */
			{
				struct pci_bus *bus = pci_find_bus(0, 0);

				if (bus)
					pci_rescan_bus(bus);
			}
		}
		me173x_log("PCI driver register ret=%d\n", ret);
	me173x_nvram_get_mac(false, me173x_wifi_mac);
	me173x_log("WiFi MAC %pM (nvram or fallback)\n", me173x_wifi_mac);

	}

	for (i = 0; i < 100 && !me173x_sdio_ready(); i++)
		msleep(100);
	if (!me173x_sdio_ready()) {
		me173x_log("MT6628 card not enumerated, giving up\n");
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
	me173x_log("enable fn%u ret=%d\n", ME173X_SDIO_FN, ret);
	if (ret)
		goto out;

	me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CCIR, &reg);
	me173x_log("fn%u CCIR=0x%08x\n", ME173X_SDIO_FN, reg);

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
	me173x_log("CHIER write ret=%d\n", ret);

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
		me173x_log("request_firmware(%s) failed %d\n",
			ME173X_MODEM_FW_PATCH, ret);
	} else {
		me173x_log("firmware %s: %zu bytes, head %8ph\n",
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
	g_modem_log_entry = proc_create("modem-log", 0444, NULL,
					&me173x_log_proc_ops);
	if (!g_modem_log_entry)
		return -ENOMEM;
	{
		int nv = me173x_nvram_load();

		me173x_log("NVRAM load ret=%d len=%zu\n", nv, g_nvram_len);
	}
	g_nvram_entry = proc_create("nvram", 0444, NULL,
				    &me173x_nvram_proc_ops);
	if (!g_nvram_entry) {
		proc_remove(g_modem_log_entry);
		return -ENOMEM;
	}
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
		me173x_log("me173x-modem: worker did not exit within 10s, unloading anyway\n");

	mutex_lock(&me173x_modem_task_lock);
	me173x_modem_task = NULL;
	mutex_unlock(&me173x_modem_task_lock);

	if (g_pci_registered) {
		pci_unregister_driver(&me173x_pci_driver);
		g_pci_registered = false;
	}
	me173x_stp_rx_stop();
	proc_remove(g_nvram_entry);
	g_nvram_entry = NULL;
	vfree(g_nvram_buf);
	g_nvram_buf = NULL;
	proc_remove(g_modem_log_entry);
	g_modem_log_entry = NULL;
}

module_init(me173x_modem_init);
module_exit(me173x_modem_exit);

MODULE_DESCRIPTION("MediaTek MT6628 combo chip (WiFi/BT/FM/GPS) driver for ASUS ME173X");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
