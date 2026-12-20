// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-msdc - MT8125 MSDC0 eMMC host driver for ASUS ME173X.
 *
 * Direct register-level MSDC host driver: register programming,
 * clock setup and card initialisation validated on hardware.
 * The host is exposed as a plain block device ("mmcblk0") covering
 * the PMT USRDATA partition, so the kernel's MBR partition scan
 * finds the FAT boot partition and the ext4 rootfs inside it.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/vmalloc.h>
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/hdreg.h>
#include <linux/kthread.h>
#include <linux/interrupt.h>
#include <linux/dma-mapping.h>
#include <linux/mutex.h>
#include <asm/cacheflush.h>
#include <linux/sched.h>
#include <linux/string.h>
#include <linux/stdarg.h>
#include <linux/soc/mediatek/me173x-pwrap.h>
#include <linux/soc/mediatek/me173x-sdio.h>

#include "kernel/event.h"
#include "mt_partition.h"

/*
 * MSDC stack headers.  These define their own struct mmc_host /
 * mmc_card / mmc_command types; do not include <linux/mmc/*.h> here.
 */
#include <platform/msdc.h>
#include <platform/mmc_core.h>

/* Stack environment functions (implemented below). */
void *malloc(UINTN Size);
void free(void *p);
int printf(const char *Fmt, ...);
void dprintf(int Level, const char *Fmt, ...);

/* ------------------------------------------------------------------ */
/* Stack environment layer                                                */
/* ------------------------------------------------------------------ */

void *malloc(UINTN Size)
{
	return kmalloc(Size, GFP_KERNEL);
}

unsigned long me173x_io_base_va;

static struct me173x_msdc_dev *me173x_dev_single;

int me173x_msdc_sdio_irq = -1; /* virq of the MSDC3 SDIO host */

void arch_clean_invalidate_cache_range(void *buf, unsigned long len)
{
	__cpuc_flush_dcache_area(buf, len);
}

unsigned long me173x_msdc_ioremap(unsigned long phys)
{
	void __iomem *va = ioremap(phys, 0x10000);

	return va ? (unsigned long)va : phys;
}

#undef udelay
#undef mdelay

void udelay(unsigned long us)
{
	u64 start = ktime_get_ns();

	while (ktime_get_ns() - start < (u64)us * 1000ULL)
		cpu_relax();
}

void mdelay(unsigned long ms)
{
	if (ms >= 10)
		msleep(ms);
	else
		udelay(ms * 1000);
}

void free(void *p)
{
	kfree(p);
}

static int me173x_vprintf(const char *Fmt, va_list Marker)
{
	char buf[1024];
	int len;

	len = vsnprintf(buf, sizeof(buf), Fmt, Marker);
	if (len > 0)
		printk(KERN_INFO "%s", buf);
	return len;
}

/*
 * 64-bit division helper for the MSDC stack code (kernel avoids __aeabi_uldivmod
 * in most code paths; provide it from div64 helpers).
 */
unsigned long long __aeabi_uldivmod(unsigned long long n,
				    unsigned long long d,
				    unsigned long long *r)
{
	u64 rem = 0;
	u64 q = div64_u64_rem(n, d, &rem);

	if (r)
		*r = rem;
	return q;
}

/* eMMC GP-partition address translation is unused (USER partition
 * only); returning error makes callers fall back to identity mapping.
 */
int virt_to_phys_addr(void *tbl, void *virt, void *phys)
{
	(void)tbl;
	(void)virt;
	(void)phys;
	return -1;
}

int printf(const char *Fmt, ...)
{
	va_list Marker;
	int Length;

	va_start(Marker, Fmt);
	Length = me173x_vprintf(Fmt, Marker);
	va_end(Marker);
	return Length;
}

int puts(const char *s)
{
	return printk(KERN_INFO "%s\n", s);
}

void dprintf(int Level, const char *Fmt, ...)
{
	va_list Marker;

	(void)Level;
	va_start(Marker, Fmt);
	me173x_vprintf(Fmt, Marker);
	va_end(Marker);
}

void event_init(event_t *Event, INT32 Signaled, UINT32 Flags)
{
	Event->Flags = Flags;
	Event->Signaled = Signaled;
	init_waitqueue_head(&Event->wq);
}

void event_wait(event_t *Event)
{
	/*
	 * Sleep instead of the old cpu_relax spin: on a weak ARMv7 a
	 * long spin here starves everything else.  The timeout keeps
	 * the call bounded even if a signal gets lost.
	 */
	wait_event_interruptible_timeout(Event->wq, Event->Signaled != 0,
					 msecs_to_jiffies(10));
	if (Event->Signaled && (Event->Flags & EVENT_FLAG_AUTOUNSIGNAL))
		Event->Signaled = 0;
}

void event_signal(event_t *Event, INT32 Reschedule)
{
	(void)Reschedule;
	Event->Signaled = 1;
	wake_up_interruptible(&Event->wq);
}

void mt_irq_set_sens(UINT32 Irq, UINT32 Sens)
{
	(void)Irq;
	(void)Sens;
}

void mt_irq_set_polarity(UINT32 Irq, UINT32 Polarity)
{
	(void)Irq;
	(void)Polarity;
}

void mt_irq_unmask(UINT32 Irq)
{
	(void)Irq;
}

void mt_irq_ack(UINT32 Irq)
{
	(void)Irq;
}

int mt_part_register_device(part_dev_t *Dev)
{
	(void)Dev;
	return 0;
}

/* ------------------------------------------------------------------ */
/* PMT parsing (same layout as Me173xMsdcDxe)                          */
/* ------------------------------------------------------------------ */

#define PMT_LBA_START   0x800U          /* 1 MiB */
#define PMT_ENTRY_SIZE  88U

struct pmt_entry {
	char name[32];
	u8 reserved[32];
	u64 size;
	u64 offset;
	u64 flags;
} __packed;

static int me173x_msdc_read_pmt(struct mmc_host *host, u32 *data_start,
				u32 *data_sectors, u32 *nvram_start,
				u32 *nvram_sectors)
{
	u8 *buf;
	u64 user_base;
	u64 actual;
	int i;
	bool found_magic = false;

	buf = kmalloc(0x10000, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (host->blk_read(host, buf, PMT_LBA_START, 0x80) != MMC_ERR_NONE) {
		pr_err("me173x-msdc: PMT read failed\n");
		kfree(buf);
		return -EIO;
	}

	/* PTv1 magic at the start of the PMT partition. */
	if (*(u32 *)buf == 0x50547631U)
		found_magic = true;
	if (!found_magic) {
		/* Fall back to scanning for entry block alignment. */
		pr_err("me173x-msdc: PMT magic not found (%02x %02x %02x %02x)\n",
		       buf[0], buf[1], buf[2], buf[3]);
		kfree(buf);
		return -EINVAL;
	}

	user_base = 0;
	for (i = 0; i < (0x10000 - 4) / (int)PMT_ENTRY_SIZE; i++) {
		struct pmt_entry *e;

		/* Belt-and-braces bounds check on top of the loop bound. */
		if (4 + (i + 1) * (int)PMT_ENTRY_SIZE > 0x10000)
			break;
		e = (struct pmt_entry *)(buf + 4 + i * PMT_ENTRY_SIZE);

		if (e->name[0] == '\0')
			break;
		if (!strncmp(e->name, "MBR", 3)) {
			user_base = e->offset;
			break;
		}
	}

	for (i = 0; i < (0x10000 - 4) / (int)PMT_ENTRY_SIZE; i++) {
		struct pmt_entry *e;

		if (4 + (i + 1) * (int)PMT_ENTRY_SIZE > 0x10000)
			break;
		e = (struct pmt_entry *)(buf + 4 + i * PMT_ENTRY_SIZE);

		if (e->name[0] == '\0')
			break;
		if (e->size == 0)
			continue;
		actual = (e->offset >= user_base) ? (e->offset - user_base)
						   : e->offset;
		pr_info("me173x-msdc: PMT %s start=%llu MiB size=%llu MiB\n",
			e->name,
			(unsigned long long)(actual >> 20),
			(unsigned long long)(e->size >> 20));
		if (!strncmp(e->name, "USRDATA", 7)) {
			*data_start = (u32)(actual / 512);
			*data_sectors = (u32)(e->size / 512);
		}
		if (!strncmp(e->name, "__NODL_NVRAM", 12)) {
			*nvram_start = (u32)(actual / 512);
			*nvram_sectors = (u32)(e->size / 512);
		}
	}
	kfree(buf);

	if (*data_start == 0) {
		pr_err("me173x-msdc: USRDATA entry not found\n");
		return -ENOENT;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* Block device glue                                                   */
/* ------------------------------------------------------------------ */

#define ME173X_MSDC_BOUNCE_SIZE	(64 * 1024)

extern void show_stack(struct task_struct *task, unsigned long *sp,
		       const char *loglvl);

struct me173x_msdc_dev {
	struct platform_device *pdev;
	struct task_struct *init_task;
	struct task_struct *watchdog_task;
	bool disk_registered;
	struct mmc_host *host;
	struct gendisk *disk;
	struct blk_mq_tag_set tag_set;
	u32 data_start;		/* first sector of PMT USRDATA on the card */
	u32 data_sectors;	/* USRDATA size in sectors */
	u32 nvram_start;	/* first sector of PMT NVRAM on the card */
	u32 nvram_sectors;	/* NVRAM size in sectors */
	u8 *bounce;
	dma_addr_t bounce_phys;
	struct mutex lock;	/* serialises host + bounce buffer access */
	bool is_sdio;		/* MSDC3 SDIO instance (MT6628 combo) */
	int host_id;		/* host index: 0=eMMC, 1=SDIO */
};

static blk_status_t me173x_msdc_queue_rq(struct blk_mq_hw_ctx *hctx,
					 const struct blk_mq_queue_data *bd)
{
	struct me173x_msdc_dev *dev = hctx->queue->queuedata;
	struct request *rq = bd->rq;
	struct bio *bio;
	blk_status_t status = BLK_STS_OK;

	blk_mq_start_request(rq);

	mutex_lock(&dev->lock);
	for (bio = rq->bio; bio; bio = bio->bi_next) {
		struct bio_vec bv;
		struct bvec_iter iter;
		sector_t sector = bio->bi_iter.bi_sector;

		bio_for_each_segment(bv, bio, iter) {
			u8 *kaddr = kmap_local_page(bv.bv_page) + bv.bv_offset;
			u8 *kaddr_base = kaddr;
			unsigned int len = bv.bv_len;

			while (len > 0) {
				unsigned int chunk = min_t(unsigned int, len,
							   ME173X_MSDC_BOUNCE_SIZE);
				u32 nblks = chunk / 512;
				u32 abs_sector;
				int err;

				if (!nblks)
					break;
				if (dev->nvram_sectors &&
				    sector < dev->data_sectors &&
				    sector + nblks > dev->data_sectors)
					nblks = dev->data_sectors - sector;
				if (sector >= dev->data_sectors) {
					u64 off = sector - dev->data_sectors;

					/* NVRAM window: read only.  A write
					 * here could destroy the factory
					 * calibration/MAC data.
					 */
					if (!dev->nvram_sectors ||
					    off >= dev->nvram_sectors ||
					    rq_data_dir(rq) == WRITE) {
						if (rq_data_dir(rq) == WRITE)
							pr_err("me173x-msdc: refusing NVRAM write at sector %llu\n",
							       (u64)sector);
						status = BLK_STS_IOERR;
						break;
					}
					abs_sector = dev->nvram_start + (u32)off;
				} else {
					/* blk_read/write take u32 sectors:
					 * never let data_start + sector
					 * wrap on huge cards.
					 */
					if ((u64)dev->data_start + sector > U32_MAX) {
						status = BLK_STS_IOERR;
						break;
					}
					abs_sector = dev->data_start + (u32)sector;
				}
				if (rq_data_dir(rq) == WRITE) {
					memcpy(dev->bounce, kaddr, nblks * 512);
					err = dev->host->blk_write(dev->host,
								   abs_sector,
								   dev->bounce, nblks);
				} else {
					err = dev->host->blk_read(dev->host,
								  dev->bounce,
								  abs_sector,
								  nblks);
					if (err == MMC_ERR_NONE)
						memcpy(kaddr, dev->bounce, nblks * 512);
				}
				if (err != MMC_ERR_NONE) {
					status = BLK_STS_IOERR;
					break;
				}
				if (sector == 0 && rq_data_dir(rq) == READ) {
					pr_err("me173x-msdc: sector0 magic=%02x%02x part1type=0x%02x part2type=0x%02x\n",
					       dev->bounce[510], dev->bounce[511],
					       dev->bounce[446 + 4],
					       dev->bounce[446 + 16 + 4]);
				}
				kaddr += nblks * 512;
				sector += nblks;
				len -= nblks * 512;
			}
			kunmap_local(kaddr_base);
			if (status != BLK_STS_OK)
				break;
		}
		if (status != BLK_STS_OK)
			break;
	}

	mutex_unlock(&dev->lock);
	blk_mq_end_request(rq, status);
	return status;
}

static const struct block_device_operations me173x_msdc_fops = {
	.owner = THIS_MODULE,
};

static const struct blk_mq_ops me173x_msdc_mq_ops = {
	.queue_rq = me173x_msdc_queue_rq,
};

/*
 * Host/card initialisation runs in its own thread: a fault there
 * (absolute-address port quirks) must not kill PID 1 during initcalls.
 * The thread failing merely leaves the disk unregistered (rootwait
 * keeps waiting, the USB logger keeps streaming the oops).
 */
static bool me173x_msdc_dump_dir(struct dir_context *ctx, const char *name,
				 int namlen, loff_t pos, u64 ino,
				 unsigned int d_type)
{
	(void)pos;
	(void)ino;
	(void)d_type;
	pr_err("me173x-msdc: /dev/%.*s\n", namlen, name);
	return false;
}

static int me173x_msdc_dump_one_dev(struct device *d, void *data)
{
	unsigned int *count = data;

	pr_err("me173x-msdc:   %s devt=%d:%d\n",
	       dev_name(d), MAJOR(d->devt), MINOR(d->devt));
	(*count)++;
	return 0;
}

/* ---- MT6589 GPIO register pokes for the combo chip (Phase 1 SDIO) ---- */
static void __iomem *me173x_gpio0_base;
static void __iomem *me173x_gpio1_base;
static void __iomem *me173x_peri_base;

static void __iomem *me173x_gpio_base_for_pin(int pin)
{
	if (pin >= 114 && pin <= 169)
		return me173x_gpio1_base;
	return me173x_gpio0_base;
}

static void me173x_gpio_set_mode(int pin, int mode)
{
	/*
	 * Vendor mt_set_gpio_mode_chip(): mode registers for all pins
	 * are in the GPIO0 block, 5 pins per register, 3 bits per pin
	 * (MAX_GPIO_MODE_PER_REG=5, GPIO_MODE_BITS=3).  Earlier code
		 * used /16 x 2-bit fields and wrote garbage into other pins'
		 * mode fields, leaving the host pads unmuxed.
	 */
	void __iomem *reg = me173x_gpio0_base + 0xC00 + (pin / 5) * 16;
	int bit = (pin % 5) * 3;
	u32 v = readl(reg);

	v &= ~(7u << bit);
	v |= (u32)mode << bit;
	writel(v, reg);
}

/*
 * Vendor mt_set_gpio_dir_chip()/mt_set_gpio_out_chip() always use
 * the GPIO0 block (gpio_obj) with 16 pins per register
 * (MAX_GPIO_REG_BITS=16); only the pull helpers select GPIO1 for
 * pins 114..169.  Earlier /32 indexing wrote to the wrong pins
 * (e.g. PMU176 dout never actually toggled).
 */
static void me173x_gpio_set_dir_out(int pin)
{
	int pos = pin / 16;
	int bit = pin % 16;

	writel(1u << bit, me173x_gpio0_base + pos * 16 + 4); /* DIR set */
}

static void me173x_gpio_set_out(int pin, int val)
{
	int pos = pin / 16;
	int bit = pin % 16;

	writel(1u << bit,
	       me173x_gpio0_base + 0x800 + pos * 16 + (val ? 4 : 8));
}

static void me173x_gpio_pull_disable(int pin)
{
	void __iomem *base = me173x_gpio_base_for_pin(pin);
	int pos = pin / 16;
	int bit = pin % 16;

	writel(1u << bit, base + 0x200 + pos * 16 + 8); /* PULLEN rst */
}

static void me173x_gpio_pull_enable(int pin, int up)
{
	void __iomem *base = me173x_gpio_base_for_pin(pin);
	int pos = pin / 16;
	int bit = pin % 16;

	/* PULLSEL: set = pull-up, rst = pull-down (vendor semantics). */
	writel(1u << bit, base + 0x400 + pos * 16 + (up ? 4 : 8));
	writel(1u << bit, base + 0x200 + pos * 16 + 4); /* PULLEN set */
}

static int me173x_combo_pins_setup(struct device *dev)
{
	int pin;

	me173x_gpio0_base = devm_ioremap(dev, 0x10005000, 0x1000);
	me173x_gpio1_base = devm_ioremap(dev, 0x1020c000, 0x1000);
	me173x_peri_base = devm_ioremap(dev, 0x10000000, 0x8000);
	if (!me173x_gpio0_base || !me173x_gpio1_base || !me173x_peri_base) {
		dev_err(dev, "combo gpio ioremap failed\n");
		return -ENOMEM;
	}

	/* The asus89 DCT assigns MSDC3 to GPIO226..231 in mode 1 with
	 * pull-ups. GPIO129 is the LCD backlight PWM and is never touched.
	 */
	for (pin = 226; pin <= 231; pin++) {
		me173x_gpio_set_mode(pin, 1);
		me173x_gpio_pull_enable(pin, 1);
	}

	/* Combo PMU_EN (GPIO174 per the lksrc-asus DCT; the
	 * asus89_tb_jb2 DCT's GPIO176 turned out to be the wrong pin —
	 * the chip only enumerates with 174 driven) and RST (GPIO225):
	 * GPIO out, driven low.
	 */
	me173x_gpio_set_mode(174, 0);
	me173x_gpio_pull_disable(174);
	me173x_gpio_set_dir_out(174);
	me173x_gpio_set_out(174, 0);
	me173x_gpio_set_mode(225, 0);
	me173x_gpio_pull_disable(225);
	me173x_gpio_set_dir_out(225);
	me173x_gpio_set_out(225, 0);

	/* Read back only the confirmed MSDC3 and combo control pins. */
	{
		unsigned int dout176, dout225;
		unsigned int i;

		for (i = 226; i <= 231; i++) {
			int p = i;
			void __iomem *reg = me173x_gpio0_base +
				0xC00 + (p / 5) * 16;
			unsigned int m = (readl(reg) >> ((p % 5) * 3)) & 7;

			pr_err("me173x-msdc-sdio: pin %d mode=%u\n", p, m);
		}
		dout176 = (readl(me173x_gpio0_base + 0x800 +
				 (176 / 16) * 16) >> (176 % 16)) & 1;
		dout225 = (readl(me173x_gpio0_base + 0x800 +
				 (225 / 16) * 16) >> (225 % 16)) & 1;
		pr_err("me173x-msdc-sdio: PMU176 dout=%u RST225 dout=%u\n",
		       dout176, dout225);
	}
	return 0;
}

static void me173x_combo_power_on(void)
{
	/*
	 * MT6628 power sequence (mtk_wcn_cmb_hw.c): the asus89 DCT
	 * defines no separate LDO_EN GPIO; sequence PMU low + RST low
	 * (already driven by pin setup), PMU high, then RST high.
	 */
	/* Re-entrant: always start from PMU low + RST low (vendor step 4). */
	me173x_gpio_set_out(174, 0);
	me173x_gpio_set_out(225, 0);
	msleep(100); /* DFT_LDO_STABLE_TIME */
	/* Mirror the vendor sequence and read back the PMIC rail-status
	 * registers through WACS2 while it is ready.  This is read-only;
	 * it will show whether the RF-related rails are enabled at boot.
	 */
	{
		int tries, ret = -ENODEV;
		u32 status0 = 0, status1 = 0, pgstatus = 0;
		u32 analog0 = 0, analog0_new = 0;

		for (tries = 0; tries < 40 && !me173x_pwrap_ready(); tries++)
			msleep(50);
		if (me173x_pwrap_ready()) {
			ret = me173x_pwrap_rtc_export_32k_gps();
			if (!me173x_pwrap_read(0x013e, &status0) &&
			    !me173x_pwrap_read(0x0140, &status1))
				me173x_pwrap_read(0x0142, &pgstatus);
			/* Test the VRF28 LDO hypothesis: ANALDO_CON0 (0x0400)
			 * bit12 is PMIC_RG_VRF28_EN (upmu_set_rg_vrf28_en).
			 * STATUS0 showed VRF28/VRF18 off at boot; enable
			 * VRF28 read-modify-write and re-read the status.
			 */
			if (!me173x_pwrap_read(0x0400, &analog0)) {
				analog0_new = analog0 | BIT(12);
				me173x_pwrap_write(0x0400, analog0_new);
				msleep(20);
				me173x_pwrap_read(0x013e, &status0);
				me173x_pwrap_read(0x0400, &analog0_new);
			}
		}
		pr_err("me173x-msdc-sdio: RTC 32K export ret=%d\n", ret);
		pr_err("me173x-msdc-sdio: PMIC STATUS0=0x%04x STATUS1=0x%04x PGSTATUS=0x%04x (VRF28/18, VTCXO, VIO18, VGPx, VIO28)\n",
		       status0, status1, pgstatus);
		pr_err("me173x-msdc-sdio: PMIC VRF28 enable ANALDO_CON0=0x%04x -> readback=0x%04x\n",
		       analog0, analog0_new);
	}
	msleep(100); /* DFT_RTC_STABLE_TIME */
	msleep(10); /* DFT_OFF_STABLE_TIME */
	me173x_gpio_set_out(174, 1); /* PMU high */
	msleep(30); /* DFT_RST_STABLE_TIME */
	me173x_gpio_set_out(225, 1); /* RST high */
	msleep(30); /* DFT_ON_STABLE_TIME */
	msleep(1000); /* ROM settle before SDIO enumeration */
	pr_err("me173x-msdc-sdio: PMU176 dout=%u PMU174 dout=%u RST225 dout=%u (after power on)\n",
	       (readl(me173x_gpio0_base + 0x800 +
		      (176 / 16) * 16) >> (176 % 16)) & 1,
	       (readl(me173x_gpio0_base + 0x800 +
		      (174 / 16) * 16) >> (174 % 16)) & 1,
	       (readl(me173x_gpio0_base + 0x800 +
		      (225 / 16) * 16) >> (225 % 16)) & 1);
	/* Read the confirmed MSDC3 DIN pins and host clock gate state. */
	{
		unsigned int din = 0;
		unsigned int i;

		for (i = 226; i <= 231; i++) {
			int p = i;

			if ((readl(me173x_gpio0_base + 0xA00 +
				   (p / 16) * 16) >> (p % 16)) & 1)
				din |= 1u << (i - 226);
		}
		pr_err("me173x-msdc-sdio: MSDC3 DIN[226..231]=0x%x PMU176 din=%u RST225 din=%u PERI_MSDC_SRCSEL=0x%x PERI_PDN0_STA=0x%x (MSDC3 gate open=%u)\n",
		       din,
		       (readl(me173x_gpio0_base + 0xA00 +
			      (176 / 16) * 16) >> (176 % 16)) & 1,
		       (readl(me173x_gpio0_base + 0xA00 +
			      (225 / 16) * 16) >> (225 % 16)) & 1,
		       readl(me173x_peri_base + 0xC),
		       readl(me173x_peri_base + 0x3018),
		       (readl(me173x_peri_base + 0x3018) >> 16) & 1);
		/* MSDC clock muxes live in TOPCK CLK_CFG registers:
		 * MSDC3 (combo) = CLK_CFG_2 bits[18:16] (+pdn bit23),
		 * MSDC0 (known good, eMMC works) = CLK_CFG_8 bits[10:8]
		 * (+pdn bit15).  Copy the working MSDC0 selection to
		 * MSDC3 if needed.
		 */
		{
			u32 cfg2 = readl(me173x_peri_base + 0x148);
			u32 cfg8 = readl(me173x_peri_base + 0x164);
			u32 sel3 = (cfg2 >> 16) & 0x7;
			u32 sel0 = (cfg8 >> 8) & 0x7;
			u32 pdn3 = (cfg2 >> 23) & 1;
			void __iomem *apmixed = ioremap(0x10209000, 0x1000);

			pr_err("me173x-msdc-sdio: CLK_CFG_2=0x%x MSDC3 sel=%u pdn=%u | CLK_CFG_8=0x%x MSDC0 sel=%u pdn=%u | MSDCPLL_CON0=0x%x PWR=0x%x\n",
			       cfg2, sel3, pdn3, cfg8, sel0,
			       (cfg8 >> 15) & 1,
			       apmixed ? readl(apmixed + 0x250) : 0,
			       apmixed ? readl(apmixed + 0x268) : 0);
			if (apmixed)
				iounmap(apmixed);
			if (sel3 != sel0 || pdn3) {
				cfg2 = (cfg2 & ~(0x7u << 16) & ~(1u << 23)) |
					(sel0 << 16);
				writel(cfg2, me173x_peri_base + 0x148);
				pr_err("me173x-msdc-sdio: MSDC3 mux fixed -> CLK_CFG_2=0x%x (sel=%u pdn=0)\n",
				       readl(me173x_peri_base + 0x148), sel0);
			}
		}
	}
}

extern unsigned int me173x_din_trans[240];
extern unsigned int me173x_din_trans_send[240];
extern unsigned long me173x_din_high[240];
extern unsigned long me173x_din_samples;

static int me173x_msdc_init_work_sdio(void *data)
{
	struct me173x_msdc_dev *dev = data;
	struct platform_device *pdev = dev->pdev;
	struct mmc_host *host;
	struct mmc_card *card;
	int err, i;

	host = mmc_get_host(3);
	card = me173x_mmc_get_card(3);
	if (!host || !card) {
		dev_err(&pdev->dev, "SDIO host/card not available\n");
		return -ENODEV;
	}
	dev->host = host;

	/* Stock order: the MSDC3 host is initialized at boot while the
	 * combo chip is still unpowered; WMT powers the chip afterwards
	 * and only then is the SDIO card enumerated.
	 */
	err = mmc_init_host(host, 3);
	if (err) {
		dev_err(&pdev->dev, "mmc_init_host(3) failed %d\n", err);
		return err;
	}
	pr_err("me173x-msdc-sdio: host3 init ok\n");

	me173x_combo_power_on();
	pr_err("me173x-msdc-sdio: combo power on done\n");

	memset(me173x_din_trans, 0, sizeof(me173x_din_trans));
	memset(me173x_din_trans_send, 0, sizeof(me173x_din_trans_send));
	memset(me173x_din_high, 0, sizeof(me173x_din_high));
	me173x_din_samples = 0;
	err = mmc_init_card(host, card);
	if (err) {
		pr_err("me173x-msdc-sdio: first enumeration failed %d, power-cycling combo and retrying\n",
		       err);
		me173x_combo_power_on();
		pr_err("me173x-msdc-sdio: combo power cycle done\n");
		memset(me173x_din_trans, 0, sizeof(me173x_din_trans));
		memset(me173x_din_trans_send, 0, sizeof(me173x_din_trans_send));
		memset(me173x_din_high, 0, sizeof(me173x_din_high));
		me173x_din_samples = 0;
		err = mmc_init_card(host, card);
	}
	{
		int b;

		pr_err("me173x-msdc-sdio: MSDC3 DIN samples=%lu\n",
		       me173x_din_samples);
		for (b = 226; b <= 231; b++)
			pr_err("me173x-msdc-sdio: pin %d trans_wait=%u trans_send=%u high=%lu\n",
			       b, me173x_din_trans[b],
			       me173x_din_trans_send[b],
			       me173x_din_high[b]);
	}
	if (err) {
		dev_err(&pdev->dev, "mmc_init_card(3) failed %d\n", err);
		return err;
	}

	pr_info("me173x-msdc-sdio: card present type=0x%x sdio_funcs=%u\n",
		card->type, card->sdio_funcs);
	for (i = 0; i < SDIO_MAX_FUNCS; i++) {
		struct sdio_func *f = card->io_func[i];

		if (f)
			pr_info("me173x-msdc-sdio: func %u vendor=0x%04x device=0x%04x class=0x%x\n",
				f->num, f->vendor, f->device, f->class);
	}
	/* Raw CCCR (fn0) and FBR (fn1) dump via CMD52: verifies data
	 * integrity at 4-bit/50MHz and gives the real vendor/device IDs
	 * (the CIS tuple parse above reported ASCII-looking values).
	 */
	{
		u8 v = 0;
		int a, e;

		for (a = 0; a < 0x10; a++) {
			e = me173x_mmc_io_rw_direct(card, 0, 0, a, 0, &v);
			pr_err("me173x-msdc-sdio: CCCR[%02x]=0x%02x err=%d\n",
			       a, v, e);
			if (e)
				break;
		}
		for (a = 0; a < 0x10; a++) {
			e = me173x_mmc_io_rw_direct(card, 0, 1,
						    SDIO_FBR_BASE(1) + a, 0, &v);
			pr_err("me173x-msdc-sdio: FBR1[%02x]=0x%02x err=%d\n",
			       a, v, e);
			if (e)
				break;
		}
	}
	/* SDIO combo is not a block disk; the modem core syncs with
	 * it over the SDIO bus in later phases.  Nothing to register.
	 */
	return 0;
}

/* ---- SDIO accessors for me173x-modem (see me173x-sdio.h) ---- */
extern int me173x_mmc_sdio_enable_func(struct sdio_func *func);
extern void msdc_intr_sdio(struct mmc_host *host, int enable);
extern int me173x_mmc_sdio_set_block_size(struct sdio_func *func,
					  unsigned int blksz);
extern int me173x_mmc_sdio_memcpy_fromio(struct sdio_func *func,
					void *dst, unsigned int addr,
					int count);
extern int me173x_mmc_sdio_memcpy_toio(struct sdio_func *func,
				       unsigned int addr, void *src,
				       int count);
extern int me173x_mmc_sdio_readsb(struct sdio_func *func, void *dst,
				  unsigned int addr, int count);
extern int me173x_mmc_sdio_writesb(struct sdio_func *func,
				   unsigned int addr, void *src, int count);

static struct mmc_card *me173x_sdio_card(void)
{
	return me173x_mmc_get_card(3);
}

int me173x_sdio_ready(void)
{
	struct mmc_card *card = me173x_sdio_card();

	return card && card->sdio_funcs > 0;
}
EXPORT_SYMBOL_GPL(me173x_sdio_ready);

int me173x_sdio_enable_func1(void)
{
	struct mmc_card *card = me173x_sdio_card();
	int ret;

	if (!card || !card->io_func[0])
		return -ENODEV;
	ret = me173x_mmc_sdio_enable_func(card->io_func[0]) ? -EIO : 0;
	if (ret)
		return ret;
	/* The CMD53 helper (me173x_mmc_sdio_io_rw_ext_helper) divides
	 * by func->cur_blksize; nothing set it during enumeration, so
	 * multi-byte transfers trapped on division by zero.  Set the
	 * standard 512-byte block size the STP HIF expects.
	 */
	ret = me173x_mmc_sdio_set_block_size(card->io_func[0], 512) ?
		-EIO : 0;
	pr_info("me173x-msdc-sdio: func1 block size set ret=%d\n", ret);
	if (ret)
		return ret;
	/* Enable in-band SDIO interrupts (SDC_CFG_SDIOIDE) like the
	 * vendor sdio_claim_irq() does; the modem acks pending
	 * interrupts by reading the CCCR interrupt status.
	 */
	msdc_intr_sdio(card->host, 1);
	pr_info("me173x-msdc-sdio: func1 SDIO interrupts enabled\n");
	return 0;
}
EXPORT_SYMBOL_GPL(me173x_sdio_enable_func1);

int me173x_sdio_readb(unsigned int fn, unsigned int addr, u8 *val)
{
	struct mmc_card *card = me173x_sdio_card();

	if (!card)
		return -ENODEV;
	return me173x_mmc_io_rw_direct(card, 0, fn, addr, 0, val) ?
		-EIO : 0;
}
EXPORT_SYMBOL_GPL(me173x_sdio_readb);

int me173x_sdio_writeb(unsigned int fn, unsigned int addr, u8 val)
{
	struct mmc_card *card = me173x_sdio_card();

	if (!card)
		return -ENODEV;
	return me173x_mmc_io_rw_direct(card, 1, fn, addr, val, NULL) ?
		-EIO : 0;
}
EXPORT_SYMBOL_GPL(me173x_sdio_writeb);

int me173x_sdio_read(unsigned int fn, unsigned int addr, void *buf,
		     int count)
{
	struct mmc_card *card = me173x_sdio_card();

	if (!card)
		return -ENODEV;
	if (fn == 0)
		return me173x_mmc_io_rw_extended(card, 0, 0, addr, 1,
						 buf, 1, count) ? -EIO : 0;
	if (fn > SDIO_MAX_FUNCS || !card->io_func[fn - 1])
		return -ENODEV;
	return me173x_mmc_sdio_memcpy_fromio(card->io_func[fn - 1],
					     buf, addr, count) ? -EIO : 0;
}
EXPORT_SYMBOL_GPL(me173x_sdio_read);

int me173x_sdio_write(unsigned int fn, unsigned int addr,
		      const void *buf, int count)
{
	struct mmc_card *card = me173x_sdio_card();

	if (!card)
		return -ENODEV;
	if (fn == 0)
		return me173x_mmc_io_rw_extended(card, 1, 0, addr, 1,
						 (void *)buf, 1,
						 count) ? -EIO : 0;
	if (fn > SDIO_MAX_FUNCS || !card->io_func[fn - 1])
		return -ENODEV;
	return me173x_mmc_sdio_memcpy_toio(card->io_func[fn - 1], addr,
					   (void *)buf, count) ? -EIO : 0;
}
EXPORT_SYMBOL_GPL(me173x_sdio_write);

int me173x_sdio_read_fifo(unsigned int fn, unsigned int addr, void *buf,
			  int count)
{
	struct mmc_card *card = me173x_sdio_card();

	if (!card)
		return -ENODEV;
	if (fn == 0 || fn > SDIO_MAX_FUNCS || !card->io_func[fn - 1])
		return -ENODEV;
	return me173x_mmc_sdio_readsb(card->io_func[fn - 1], buf, addr,
				      count) ? -EIO : 0;
}
EXPORT_SYMBOL_GPL(me173x_sdio_read_fifo);

int me173x_sdio_write_fifo(unsigned int fn, unsigned int addr,
			   const void *buf, int count)
{
	struct mmc_card *card = me173x_sdio_card();

	if (!card)
		return -ENODEV;
	if (fn == 0 || fn > SDIO_MAX_FUNCS || !card->io_func[fn - 1])
		return -ENODEV;
	return me173x_mmc_sdio_writesb(card->io_func[fn - 1], addr,
				       (void *)buf, count) ? -EIO : 0;
}
EXPORT_SYMBOL_GPL(me173x_sdio_write_fifo);

static int me173x_msdc_init_work(void *data)
{
	struct me173x_msdc_dev *dev = data;
	struct platform_device *pdev = dev->pdev;
	struct mmc_host *host;
	struct mmc_card *card;
	struct queue_limits lim = { };
	u32 data_start = 0;
	u32 data_sectors = 0;
	u32 nvram_start = 0;
	u32 nvram_sectors = 0;
	int err;

	host = mmc_get_host(0);
	card = me173x_mmc_get_card(0);
	if (!host || !card) {
		dev_err(&pdev->dev, "host/card not available\n");
		return -ENODEV;
	}
	dev->host = host;

	err = mmc_init_host(host, 0);
	if (err) {
		dev_err(&pdev->dev, "mmc_init_host failed %d\n", err);
		return -EIO;
	}

	err = mmc_init_card(host, card);
	if (err) {
		dev_err(&pdev->dev, "mmc_init_card failed %d\n", err);
		return -EIO;
	}
	dev_info(&pdev->dev, "eMMC card initialised\n");

	err = me173x_msdc_read_pmt(host, &data_start, &data_sectors,
				   &nvram_start, &nvram_sectors);
	if (err)
		return err;
	dev->data_start = data_start;
	dev->data_sectors = data_sectors;
	dev->nvram_start = nvram_start;
	dev->nvram_sectors = nvram_sectors;
	dev_info(&pdev->dev, "USRDATA at sector %u, %u sectors\n",
		 data_start, data_sectors);

	/* Coherent bounce buffer: DMA writes/reads it without any
	 * cache-maintenance races (the Android driver does the same
	 * for its descriptor pools and data buffers).
	 */
	dev->bounce = dmam_alloc_coherent(&pdev->dev,
					      ME173X_MSDC_BOUNCE_SIZE,
					      &dev->bounce_phys, GFP_KERNEL);
	if (!dev->bounce)
		return -ENOMEM;
	dev_err(&pdev->dev, "bounce va=%p phys=%pa virt_to_phys=%pa\n",
		dev->bounce, &dev->bounce_phys,
		&(dma_addr_t){ virt_to_phys(dev->bounce) });

	memset(&dev->tag_set, 0, sizeof(dev->tag_set));
	dev->tag_set.ops = &me173x_msdc_mq_ops;
	dev->tag_set.nr_hw_queues = 1;
	dev->tag_set.queue_depth = 32;
	dev->tag_set.numa_node = NUMA_NO_NODE;
	dev->tag_set.cmd_size = 0;
	dev->tag_set.flags = 0;
	dev->tag_set.driver_data = dev;

	err = blk_mq_alloc_tag_set(&dev->tag_set);
	if (err)
		return err;

	lim.max_hw_sectors = 1024;
	lim.logical_block_size = 512;
	lim.physical_block_size = 512;
	lim.max_segments = 256;
	lim.max_integrity_segments = 0;

	dev->disk = blk_mq_alloc_disk(&dev->tag_set, &lim, dev);
	if (IS_ERR(dev->disk)) {
		blk_mq_free_tag_set(&dev->tag_set);
		return PTR_ERR(dev->disk);
	}

	dev->disk->major = 0;
	dev->disk->first_minor = 0;
	/* minors must stay 0 for dynamic major allocation (genhd WARNs otherwise) */
	dev->disk->fops = &me173x_msdc_fops;
	dev->disk->private_data = dev;
	snprintf(dev->disk->disk_name, sizeof(dev->disk->disk_name), "mmcblk0");
	/* Disk window = USRDATA followed by the NVRAM tail; p3 is
	 * declared on the tail and queue_rq redirects it to the real
	 * NVRAM area (read-only).
	 */
	set_capacity(dev->disk, data_sectors + nvram_sectors);

	platform_set_drvdata(pdev, dev);

	err = add_disk(dev->disk);
	if (err) {
		put_disk(dev->disk);
		blk_mq_free_tag_set(&dev->tag_set);
		return err;
	}
	if (nvram_sectors) {
		extern int bdev_add_partition(struct gendisk *disk, int partno,
					      sector_t start, sector_t length);
		int pr = bdev_add_partition(dev->disk, 3, data_sectors,
					   nvram_sectors);

		pr_info("me173x-msdc: NVRAM tail p3 add ret=%d start=%u sectors=%u\n",
			pr, data_sectors, nvram_sectors);
	}

	dev->disk_registered = true;
	dev_info(&pdev->dev, "block device mmcblk0 registered\n");

	/* Debug dump: contents of /dev (after devtmpfs is mounted by
	 * prepare_namespace) so the boot log shows which device nodes
	 * exist, in particular whether mmcblk0p1/p2 were created.
	 */
	{
		struct file *f;
		struct dir_context ctx = { };

		msleep(2000);
		f = filp_open("/dev", O_RDONLY | O_DIRECTORY, 0);
		if (IS_ERR(f)) {
			pr_err("me173x-msdc: open /dev failed %ld\n",
			       PTR_ERR(f));
		} else {
			ctx.actor = me173x_msdc_dump_dir;
			iterate_dir(f, &ctx);
			filp_close(f, NULL);
		}
	}

	/* Debug: dump all block devices so the boot log shows whether
	 * mmcblk0p1/p2 were created by the partition scan.
	 */
	{
		unsigned int count = 0;

		pr_err("me173x-msdc: block devices after add_disk:\n");
		class_for_each_device(&block_class, NULL, &count,
				      me173x_msdc_dump_one_dev);
		pr_err("me173x-msdc: %u block devices total\n", count);
	}
	return 0;
}

static int me173x_msdc_watchdog(void *data)
{
	struct me173x_msdc_dev *dev = data;

	msleep(20000);
	if (!dev->disk_registered && dev->init_task) {
		pr_err("me173x-msdc: init thread still not registered after 20s, stack:\n");
		show_stack(dev->init_task, NULL, KERN_ERR);
		pr_err("me173x-msdc: end of init thread stack\n");
	}
	return 0;
}

unsigned long me173x_dma_phys(void *va)
{
	/* dma_alloc_coherent may return a vmalloc-backed VA for which
	 * virt_to_phys() is wrong; the bounce buffer's physical address
	 * was returned by the allocator, use it directly.
	 */
	if (me173x_dev_single && va == me173x_dev_single->bounce)
		return me173x_dev_single->bounce_phys;
	return virt_to_phys(va);
}

extern void me173x_msdc_irq_handler(unsigned int irq);

static irqreturn_t me173x_msdc_irq(int irq, void *data)
{
	me173x_msdc_irq_handler(irq);
	return IRQ_HANDLED;
}

static int me173x_msdc_probe(struct platform_device *pdev)
{
	struct me173x_msdc_dev *dev;
	struct task_struct *thread;
	void __iomem *peri;
	int err;

	dev = devm_kzalloc(&pdev->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;
	dev->pdev = pdev;
	dev->is_sdio = of_device_is_compatible(pdev->dev.of_node,
					       "asus,me173x-msdc-sdio");
	dev->host_id = dev->is_sdio ? 3 : 0;
	if (!dev->is_sdio)
		me173x_dev_single = dev;
	mutex_init(&dev->lock);

	/* MSDC clock gate lives in PERI_PDN0_CLR (write bit to ungate):
	 * MSDC0 bit 13, MSDC3 (combo SDIO) bit 16.
	 */
	peri = devm_ioremap(&pdev->dev, 0x10003000, 0x1000);
	if (peri)
		writel(BIT(dev->is_sdio ? 16 : 13), peri + 0x10);

	if (dev->is_sdio) {
		err = me173x_combo_pins_setup(&pdev->dev);
		if (err)
			return err;
	}

	/* Stack code accesses the 0x10000000 I/O window by absolute address;
	 * map it once and point IO_PHYS-based macros at the VA.
	 */
	/* Shared I/O window for both MSDC instances: mapped once for
	 * the driver lifetime on purpose (never unmapped; built-in
	 * driver, devices are never removed).
	 */
	if (!me173x_io_base_va) {
		me173x_io_base_va = (unsigned long)ioremap(0x10000000, 0x100000);
		if (!me173x_io_base_va) {
			dev_err(&pdev->dev, "ioremap of I/O window failed\n");
			return -ENOMEM;
		}
	}

	platform_set_drvdata(pdev, dev);

	/*
		 * Register the MSDC IRQ so completions are handled the
	 * Android way instead of leaving the line unhandled (spurious
	 * storms) while polling.  INTEN is fully masked by host init, so
	 * nothing fires until DMA transfers unmask their completion bits.
	 */
	{
		int irq = platform_get_irq(pdev, 0);

		if (irq < 0) {
			dev_err(&pdev->dev, "no MSDC IRQ in DT\n");
			return irq;
		}
		if (dev->is_sdio)
			me173x_msdc_sdio_irq = irq;
		err = devm_request_irq(&pdev->dev, irq, me173x_msdc_irq,
				       IRQF_TRIGGER_LOW, "me173x-msdc", dev);
		if (err) {
			dev_err(&pdev->dev, "request_irq failed %d\n", err);
			return err;
		}
	}

	thread = kthread_run(dev->is_sdio ? me173x_msdc_init_work_sdio :
					 me173x_msdc_init_work,
			     dev, "me173x-msdc-init");
	if (IS_ERR(thread)) {
		dev_err(&pdev->dev, "init kthread failed\n");
		return PTR_ERR(thread);
	}
	dev->init_task = thread;

	/*
	 * Watchdog: if registration has not completed in 20 s, dump the
	 * init thread's stack into the kernel log (visible via the USB
	 * logger without any userspace).
	 */
	if (!dev->is_sdio) {
		struct task_struct *wd;

		wd = kthread_run(me173x_msdc_watchdog, dev, "me173x-msdc-wd");
		if (!IS_ERR(wd))
			dev->watchdog_task = wd;
	}
	return 0;
}

static void me173x_msdc_remove(struct platform_device *pdev)
{
	struct me173x_msdc_dev *dev = platform_get_drvdata(pdev);

	if (dev && dev->disk) {
		del_gendisk(dev->disk);
		put_disk(dev->disk);
		blk_mq_free_tag_set(&dev->tag_set);
	}
}

static const struct of_device_id me173x_msdc_of_match[] = {
	{ .compatible = "asus,me173x-msdc" },
	{ .compatible = "asus,me173x-msdc-sdio" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_msdc_of_match);

static struct platform_driver me173x_msdc_driver = {
	.probe = me173x_msdc_probe,
	.remove = me173x_msdc_remove,
	.driver = {
		.name = "me173x-msdc",
		.of_match_table = me173x_msdc_of_match,
	},
};

static int __init me173x_msdc_driver_init(void)
{
	return platform_driver_register(&me173x_msdc_driver);
}
module_init(me173x_msdc_driver_init);

static void __exit me173x_msdc_driver_exit(void)
{
	platform_driver_unregister(&me173x_msdc_driver);
}
module_exit(me173x_msdc_driver_exit);

MODULE_DESCRIPTION("ME173X MSDC0 eMMC host driver");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
