// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-logger - early kernel log over USB for ASUS ME173X (MT8125).
 *
 * USB gadget built on direct MUSB register programming: PHY
 * sequences and CDC-ACM descriptors validated on this hardware,
 * so the host side sees a familiar log device.  A kthread polls
 * the gadget and streams printk records (replayed from the oldest
 * buffered record on every host open) into the bulk-IN endpoint.
 *
 * The mainline musb core is intentionally not used: MT8125 has no
 * mainline clock/PHY drivers, while these register sequences are
 * proven on this hardware.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/printk.h>
#include <linux/device.h>
#include <linux/namei.h>
#include <linux/string.h>
#include <linux/err.h>

#include "platform.h"
#include "usb_flags.h"

/* USB stack entry points (mt_usbtty.c / mt_usbd.c) */
extern int usbdl_init (void);
extern void usbdl_poll (void);
extern void mt_usbtty_putc (const char c, int flush);
extern void mt_usb_connect_internal (void);
extern void mt_usb_disconnect_internal (void);
extern int usb_configured;
extern int me173x_ecm_init(void);
extern void me173x_ecm_poll(void);
extern void me173x_ecm_exit(void);
extern int g_usb_port_state;

#define ME173X_MUSB_PHYS_BASE  0x11200000UL
#define ME173X_MUSB_PHYS_SIZE  0x00030000UL
#define ME173X_USBPHY          0x11220800UL

void __iomem *me173x_musb_io;

volatile u32 me173x_flag_magic;
volatile u32 me173x_flag_hw_ready;
volatile u32 me173x_flag_configured;
volatile u32 me173x_flag_replay;

#define PHY_REG(off)  (ME173X_USBPHY + (off))

/* MUSB PHY register sequences.
 * Address translation happens in the platform.h __raw_* shims.
 */
void mt_usb_phy_poweron (void)
{
	__raw_writeb (__raw_readb (PHY_REG (0x6b)) & ~0x04, PHY_REG (0x6b));
	__raw_writeb (__raw_readb (PHY_REG (0x6e)) & ~0x01, PHY_REG (0x6e));
	__raw_writeb (__raw_readb (PHY_REG (0x1c)) & ~0x80, PHY_REG (0x1c));
	__raw_writeb (__raw_readb (PHY_REG (0x6a)) & ~0x04, PHY_REG (0x6a));
	mdelay (1);
}

void mt_usb_phy_savecurrent (void)
{
}

void mt_usb_phy_recover (void)
{
	__raw_writeb (__raw_readb (PHY_REG (0x1d)) & ~0x10, PHY_REG (0x1d));
	__raw_writeb (__raw_readb (PHY_REG (0x6b)) & ~0x04, PHY_REG (0x6b));
	__raw_writeb (__raw_readb (PHY_REG (0x6e)) & ~0x01, PHY_REG (0x6e));
	__raw_writeb (__raw_readb (PHY_REG (0x6a)) & ~0x04, PHY_REG (0x6a));
	__raw_writeb (__raw_readb (PHY_REG (0x68)) & ~0xf4, PHY_REG (0x68));
	__raw_writeb (__raw_readb (PHY_REG (0x69)) & ~0x3c, PHY_REG (0x69));
	__raw_writeb (__raw_readb (PHY_REG (0x6a)) & ~0xba, PHY_REG (0x6a));
	__raw_writeb (__raw_readb (PHY_REG (0x1a)) & ~0x80, PHY_REG (0x1a));
	__raw_writeb (__raw_readb (PHY_REG (0x1a)) | 0x10, PHY_REG (0x1a));
	mdelay (1);
}

static struct task_struct *me173x_logger_thread;

/*
 * Direct access to the printk ring buffer.  Struct layouts mirror
 * kernel/printk/internal.h for this kernel (CONFIG_PRINTK=y,
 * CONFIG_PRINTK_EXECUTION_CTX=n, PRINTK_MESSAGE_MAX=2048,
 * PRINTKRB_RECORD_MAX=1024).  Reading the ring directly avoids any
 * dependency on /dev/kmsg existing (devtmpfs is only mounted in
 * prepare_namespace(), after initcalls).
 */
struct me173x_printk_buffers {
	char outbuf[2048];
	char scratchbuf[1024];
};

/*
 * Layout mirrors kernel/printk/internal.h struct printk_record at
 * kernel 7.3.8.  Re-verify on every version bump: a mismatch here
 * corrupts the log replay silently.
 */
struct me173x_printk_message {
	struct me173x_printk_buffers *pbufs;
	unsigned int outbuf_len;
	u64 seq;
	unsigned long dropped;
};

extern bool printk_get_next_message(struct me173x_printk_message *pmsg, u64 seq,
				    bool is_extended, bool may_suppress);

static struct me173x_printk_buffers me173x_pbufs;

static bool me173x_logger_dump_actor(struct dir_context *ctx, const char *name,
				     int namlen, loff_t pos, u64 ino,
				     unsigned int d_type)
{
	(void)pos;
	(void)ino;
	(void)d_type;
	pr_info("me173x-logger: /dev/%.*s\n", namlen, name);
	return false;
}

/* Dump /dev contents into the kernel log (streamed back over USB). */
static void me173x_logger_dump_dev(void)
{
	struct file *f;
	struct dir_context ctx = { };

	f = filp_open("/dev", O_RDONLY | O_DIRECTORY, 0);
	if (IS_ERR(f)) {
		pr_err("me173x-logger: open /dev failed %ld\n", PTR_ERR(f));
		return;
	}
	ctx.actor = me173x_logger_dump_actor;
	pr_info("me173x-logger: --- /dev contents ---\n");
	iterate_dir(f, &ctx);
	pr_info("me173x-logger: --- end /dev contents ---\n");
	filp_close(f, NULL);
}

static int me173x_logger_hw_init(void);

static int me173x_logger_thread_fn(void *data)
{
	struct me173x_printk_message pmsg = { .pbufs = &me173x_pbufs };
	bool dtr_prev = false;
	bool configured_reported = false;
	u64 seq = 0;
	unsigned int i;

	/* All hardware init happens here, in thread context: a wedge
	 * in PHY/USB bring-up can never block boot initcalls.
	 */
	if (me173x_logger_hw_init())
		return 0;

	while (!kthread_should_stop()) {
		usbdl_poll();

		if (!usb_configured) {
			/*
			 * Enumeration phase: poll tightly (HZ=100 makes
			 * msleep(1) ~10ms, too coarse for EP0 setup timing).
			 */
			udelay(200);
			cond_resched();
			continue;
		}

		if (!configured_reported) {
			configured_reported = true;
			pr_info("me173x-logger: host configured the gadget\n");
		}

		me173x_ecm_poll();

		/* Host opened the port: replay printk ring from the start. */
		if ((g_usb_port_state & 1) && !dtr_prev) {
			seq = 0;
			pr_info("me173x-logger: DTR rising, replaying printk ring\n");
			me173x_logger_dump_dev();
		}
		dtr_prev = (g_usb_port_state & 1) != 0;


		if (printk_get_next_message(&pmsg, seq, true, false)) {
			/* Queue without per-char polling (usbdl_poll at loop
			 * top services the endpoint); per-char flush made
			 * replay far too slow to catch up before a panic.
			 */
			for (i = 0; i < pmsg.outbuf_len; i++)
				mt_usbtty_putc(me173x_pbufs.outbuf[i], 0);
			seq = pmsg.seq + 1;
		} else {
			msleep(1);
		}
	}

	return 0;
}

static int me173x_logger_hw_init(void)
{
	int ret;

	pr_err("me173x-logger: hw init start\n");
	me173x_musb_io = ioremap(ME173X_MUSB_PHYS_BASE, ME173X_MUSB_PHYS_SIZE);
	if (!me173x_musb_io) {
		pr_err("me173x-logger: ioremap failed\n");
		return -ENOMEM;
	}

	me173x_flag_magic = 0x474C4F47U; /* USB_FLAG_MAGIC */
	me173x_flag_hw_ready = 0;
	me173x_flag_configured = 0;
	me173x_flag_replay = 0;

	mt_usb_phy_poweron();
	ret = usbdl_init();
	if (ret)
		pr_warn("me173x-logger: usbdl_init returned %d\n", ret);
	pr_err("me173x-logger: hw init usbdl done\n");

	/*
	 * The controller was already enumerated by UEFI and the firmware reset
	 * path keeps DISUSBRESET asserted, so the host never sees a bus
	 * reset and never re-enumerates (no SET_CONFIGURATION will ever
	 * arrive for our fresh EP0 state machine).  Drop the pullup
	 * briefly so the host disconnects and re-enumerates us.
	 */
	mt_usb_disconnect_internal();
	msleep(120);
	mt_usb_connect_internal();
	me173x_flag_hw_ready = 1;
	pr_info("me173x-logger: connected, waiting for host enumeration\n");

	ret = me173x_ecm_init();
	if (ret)
		pr_warn("me173x-logger: ecm init failed %d (log only)\n", ret);

	pr_info("me173x-logger: USB log gadget up (1d6b:0104)\n");
	return 0;
}

static int __init me173x_logger_init(void)
{
	me173x_logger_thread = kthread_run(me173x_logger_thread_fn, NULL,
					   "me173x-logger");
	if (IS_ERR(me173x_logger_thread)) {
		pr_err("me173x-logger: kthread failed\n");
		return PTR_ERR(me173x_logger_thread);
	}
	return 0;
}

/*
 * subsys_initcall on purpose, spawn-only: the initcall merely starts
 * the logger thread (which does all hardware init itself, see
 * me173x_logger_hw_init), so it comes up before clk/regulator/
 * cpufreq/SDIO probing and can never block boot initcalls.  If any
 * of that probing hangs, the USB log tail up to the hang point is
 * already being streamed and captured on the host.
 */
subsys_initcall(me173x_logger_init);

static void __exit me173x_logger_exit(void)
{
	if (me173x_logger_thread)
		kthread_stop(me173x_logger_thread);
	me173x_ecm_exit();
}
module_exit(me173x_logger_exit);

MODULE_DESCRIPTION("ME173X early USB kernel logger");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
