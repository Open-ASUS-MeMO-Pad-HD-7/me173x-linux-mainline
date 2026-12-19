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
#define FEATURE_MMC_SDIO
#include <platform/mmc_core.h>

static unsigned long card_fn_addr;
module_param(card_fn_addr, ulong, 0444);
MODULE_PARM_DESC(card_fn_addr, "address of me173x_mmc_get_card for current-boot CIS workaround");
static unsigned long kallsyms_addr;
module_param(kallsyms_addr, ulong, 0444);
MODULE_PARM_DESC(kallsyms_addr, "address of kallsyms_lookup_name for current-boot helper resolution");

#define ME173X_MODEM_FW_PATCH	"mt6628/mt6628_patch_e2_hdr.bin"

#define ME173X_SDIO_FN	1	/* MT6628 function 1 = only function visible on MSDC3 */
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

static struct mmc_card *me173x_card;
static struct sdio_func *me173x_fake_func;
static int (*me173x_msdc_cmd_fn)(struct mmc_host *, struct mmc_command *);
static int (*me173x_msdc_pio_write_fn)(struct mmc_host *, u32 *, u32);
static int (*me173x_msdc_pio_read_fn)(struct mmc_host *, u32 *, u32);
static void (*me173x_msdc_set_blknum_fn)(struct mmc_host *, u32);
static void (*me173x_msdc_set_blklen_fn)(struct mmc_host *, u32);
static void (*me173x_msdc_set_timeout_fn)(struct mmc_host *, u32, u32);

static unsigned long me173x_kresolve(const char *name)
{
	unsigned long (*lookup)(const char *) = (void *)(uintptr_t)kallsyms_addr;

	if (!kallsyms_addr)
		return 0;
	return lookup(name);
}

static int me173x_raw_iorw(int write, unsigned fn, unsigned addr,
			   int incr_addr, u8 *buf, unsigned blocks,
			   unsigned blksz)
{
	struct mmc_host *host;
	struct mmc_command cmd;
	unsigned host_blocks = blocks ? blocks : 1;
	unsigned total = host_blocks * blksz;
	int block_mode = blocks != 0;
	int err;
	u32 count;

	if (!me173x_card || !me173x_card->host ||
	    !me173x_msdc_cmd_fn || !me173x_msdc_pio_write_fn ||
	    !me173x_msdc_pio_read_fn || !me173x_msdc_set_blknum_fn ||
	    !me173x_msdc_set_blklen_fn || !me173x_msdc_set_timeout_fn)
		return -ENODEV;
	host = me173x_card->host;

	me173x_msdc_set_blknum_fn(host, host_blocks);
	me173x_msdc_set_blklen_fn(host, blksz);
	me173x_msdc_set_timeout_fn(host, 100000000, 0);

	memset(&cmd, 0, sizeof(cmd));
	cmd.opcode = SD_IO_RW_EXTENDED;
	cmd.rsptyp = RESP_R5;
	cmd.retries = 0;
	cmd.timeout = 100;

	if (block_mode) {
		count = blocks & 0x1ff;
	} else {
		count = (blksz == 512) ? 0 : (blksz & 0x1ff);
	}
	cmd.arg = (write ? (1u << 31) : 0) | ((u32)fn << 28) |
		  (block_mode ? (1u << 27) : 0) |
		  (incr_addr ? (1u << 26) : 0) |
		  ((addr & 0x1ffff) << 9) | count;

	err = me173x_msdc_cmd_fn(host, &cmd);
	if (err)
		return err;
	if (cmd.resp[0] & R5_ERROR)
		return MMC_ERR_FAILED;
	if (cmd.resp[0] & R5_FUNCTION_NUMBER)
		return MMC_ERR_INVALID;
	if (cmd.resp[0] & R5_OUT_OF_RANGE)
		return MMC_ERR_INVALID;

	if (write)
		return me173x_msdc_pio_write_fn(host, (u32 *)buf, total);
	return me173x_msdc_pio_read_fn(host, (u32 *)buf, total);
}

static int me173x_fifo_rw(int write, unsigned addr, void *buf, unsigned size)
{
	u8 *p = buf;
	unsigned rem = size;
	int ret;

	if (me173x_card && me173x_card->cccr.multi_block && size > 512) {
		while (rem >= 512) {
			unsigned blocks = min_t(unsigned, rem / 512, 511);

			ret = me173x_raw_iorw(write, ME173X_SDIO_FN, addr, 0, p, blocks, 512);
			if (ret)
				return ret;
			p += blocks * 512;
			rem -= blocks * 512;
		}
	}
	while (rem > 0) {
		unsigned n = min_t(unsigned, rem, 512);

		ret = me173x_raw_iorw(write, ME173X_SDIO_FN, addr, 0, p, 0, n);
		if (ret)
			return ret;
		p += n;
		rem -= n;
	}
	return 0;
}

static int me173x_sdio_readl(unsigned int fn, unsigned int addr, u32 *val)
{
	u32 v = 0;
	int ret;

	ret = me173x_raw_iorw(0, fn, addr, 1, (u8 *)&v, 0, 4);
	if (ret)
		return ret;
	*val = v;
	return 0;
}

static int me173x_sdio_writel(unsigned int fn, unsigned int addr, u32 val)
{
	return me173x_raw_iorw(1, fn, addr, 1, (u8 *)&val, 0, 4);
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

	for (j = 0; j < 1200; j++) {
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

	for (tries = 0; tries < 1000; tries++) {
		ret = me173x_sdio_readb(0, 0x03, &ior);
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
	me173x_sdio_writeb(0, SDIO_FBR_BASE(ME173X_SDIO_FN) + SDIO_FBR_BLKSIZE, 0x00);
	me173x_sdio_writeb(0, SDIO_FBR_BASE(ME173X_SDIO_FN) + SDIO_FBR_BLKSIZE + 1, 0x02);
	return 0;
}

static int me173x_attach_card_func(struct device *dev)
{
	struct mmc_card *(*get_card)(int) = NULL;
	struct mmc_card *card;
	struct sdio_func *func;

	if (kallsyms_addr) {
		get_card = (void *)me173x_kresolve("me173x_mmc_get_card");
		me173x_msdc_cmd_fn = (void *)me173x_kresolve("msdc_cmd");
		me173x_msdc_pio_write_fn = (void *)me173x_kresolve("msdc_pio_write");
		me173x_msdc_pio_read_fn = (void *)me173x_kresolve("msdc_pio_read");
		me173x_msdc_set_blknum_fn = (void *)me173x_kresolve("msdc_set_blknum");
		me173x_msdc_set_blklen_fn = (void *)me173x_kresolve("msdc_set_blklen");
		me173x_msdc_set_timeout_fn = (void *)me173x_kresolve("msdc_set_timeout");
	}
	if (!get_card && card_fn_addr)
		get_card = (void *)(uintptr_t)card_fn_addr;
	if (!get_card)
		return -ENODEV;
	card = get_card(3);
	if (!card)
		return -ENODEV;
	me173x_card = card;
	if (card->io_func[ME173X_SDIO_FN - 1])
		return 0;

	func = kzalloc(sizeof(*func), GFP_KERNEL);
	if (!func)
		return -ENOMEM;
	func->card = card;
	func->num = ME173X_SDIO_FN;
	func->max_blksize = 512;
	func->cur_blksize = 512;
	card->io_func[ME173X_SDIO_FN - 1] = func;
	me173x_fake_func = func;
	dev_info(dev, "attached fake sdio_func fn%u at %px for card %px\n",
		 ME173X_SDIO_FN, func, card);
	return 0;
}

static void me173x_set_fifo_block4(struct device *dev)
{
	int r0, r1;

	r0 = me173x_sdio_writeb(0, 0x110, 0x02);
	r1 = me173x_sdio_writeb(0, 0x111, 0x00);
	if (me173x_fake_func) {
		me173x_fake_func->cur_blksize = 2;
		me173x_fake_func->max_blksize = 3;
	}
	dev_info(dev, "FBR1 block size -> 2 ret=%d/%d\n", r0, r1);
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
		ret = me173x_sdio_readb(0, SDIO_FBR_BASE(ME173X_SDIO_FN) + i, &v);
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

	ret = me173x_fifo_rw(1, ME173X_HIF_CTDR, pkt, xfer_len);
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
			ret = me173x_fifo_rw(0, ME173X_HIF_CRDR, rxbuf, rx_xfer);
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

	for (i = 0; i < 100 && !me173x_sdio_ready(); i++)
		msleep(100);
	if (!me173x_sdio_ready()) {
		dev_err(dev, "MT6628 card not enumerated, giving up\n");
		goto out;
	}
	me173x_attach_card_func(dev);

	if (kthread_should_stop())
		goto out;

	ret = me173x_enable_func1_raw(dev);
	dev_info(dev, "enable fn%u ret=%d\n", ME173X_SDIO_FN, ret);
	if (ret)
		goto out;

	me173x_sdio_readl(ME173X_SDIO_FN, ME173X_HIF_CCIR, &reg);
	dev_info(dev, "fn%u CCIR=0x%08x\n", ME173X_SDIO_FN, reg);

	if (kthread_should_stop())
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

	me173x_stp_exchange(dev, "patch_addr", patch_addr_cmd,
			   sizeof(patch_addr_cmd));

	me173x_hif_own_release(dev);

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
	return 0;
}

static int __init me173x_modem_init(void)
{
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
	/*
	 * Stop the worker via kthread_stop(), never via a private
	 * completion: if the worker dies (e.g. an oops in a helper)
	 * the kernel still wakes kthread_stop() through the task
	 * exit completion, whereas a hand-rolled completion would
	 * wedge rmmod in TASK_UNINTERRUPTIBLE forever.
	 */
	if (me173x_modem_task) {
		kthread_stop(me173x_modem_task);
		me173x_modem_task = NULL;
	}
	if (me173x_fake_func) {
		struct mmc_card *card = me173x_fake_func->card;
		if (card && card->io_func[ME173X_SDIO_FN - 1] == me173x_fake_func)
			card->io_func[ME173X_SDIO_FN - 1] = NULL;
		kfree(me173x_fake_func);
		me173x_fake_func = NULL;
	}
}

module_init(me173x_modem_init);
module_exit(me173x_modem_exit);

MODULE_DESCRIPTION("MediaTek MT6628 combo chip (WiFi/BT/FM/GPS) driver for ASUS ME173X");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
