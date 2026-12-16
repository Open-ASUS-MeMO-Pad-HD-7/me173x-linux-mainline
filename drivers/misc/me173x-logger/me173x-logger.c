// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-logger - early kernel log over USB for ASUS ME173X (MT6589).
 *
 * This is a kernel port of the proven LK MUSB USB-log stack from
 * Me173xUsbLogLib (UEFI): same MUSB register programming, same PHY
 * sequences, same CDC-ACM descriptors (18d1:deed "USB LOG"), so the
 * host side sees exactly the device it already captures UEFI logs
 * from.  A kthread polls the LK stack and streams /dev/kmsg records
 * (replayed from the oldest buffered record on every host open)
 * into the gadget bulk-IN endpoint.
 *
 * The mainline musb core is intentionally not used: MT6589 has no
 * mainline clock/PHY drivers, while the LK sequences above are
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
#include <linux/tty.h>
#include <linux/tty_flip.h>
#include <linux/kfifo.h>
#include <linux/mutex.h>
#include <linux/atomic.h>

#include "platform.h"
#include "usb_flags.h"

/* LK stack entry points (mt_usbtty.c / mt_usbd.c) */
extern int usbdl_init (void);
extern void usbdl_poll (void);
extern void mt_usbtty_putc (const char c, int flush);
extern int mt_usbtty_read_nowait (char *buf, int max);
extern void mt_usb_connect_internal (void);
extern void mt_usb_disconnect_internal (void);
extern int usb_configured;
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

/* Register sequences ported from Me173xUsbLogLib (LkUsbLog.c).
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
struct lk_printk_buffers {
	char outbuf[2048];
	char scratchbuf[1024];
};

struct lk_printk_message {
	struct lk_printk_buffers *pbufs;
	unsigned int outbuf_len;
	u64 seq;
	unsigned long dropped;
};

extern bool printk_get_next_message(struct lk_printk_message *pmsg, u64 seq,
				    bool is_extended, bool may_suppress);

static struct lk_printk_buffers lk_pbufs;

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

/*
 * Bidirectional USB serial tty (/dev/ttyME173X) over the log CDC.
 * The LK stack already receives host bytes into its input ring
 * (ep_to_buf in usbdl_poll); this tty exposes both directions so a
 * getty can run on the same cable as the printk log.  The logger
 * thread is the single producer into the USB output ring: tty
 * writers queue into a kfifo, the thread drains it with putc.
 * While the tty is open, printk streaming is suspended so shell
 * traffic is not interleaved with log lines in the same stream.
 */
static struct tty_driver *me173x_tty_driver;
static struct tty_port me173x_tty_port;
static atomic_t me173x_tty_open_count = ATOMIC_INIT(0);

static bool me173x_tty_is_open(void)
{
	return atomic_read(&me173x_tty_open_count) > 0;
}
static DECLARE_KFIFO(me173x_tx_fifo, unsigned char, 4096);
static DEFINE_MUTEX(me173x_tx_lock);

static int me173x_tty_open(struct tty_struct *tty, struct file *filp)
{
	int ret = tty_port_open(&me173x_tty_port, tty, filp);

	if (!ret) {
		int c = atomic_inc_return(&me173x_tty_open_count);

		pr_info("me173x-tty: open count=%d\n", c);
	}
	return ret;
}

static void me173x_tty_close(struct tty_struct *tty, struct file *filp)
{
	tty_port_close(&me173x_tty_port, tty, filp);
	{
		int c = atomic_dec_return(&me173x_tty_open_count);

		if (c < 0)
			atomic_set(&me173x_tty_open_count, 0);
		pr_info("me173x-tty: close count=%d\n", c);
	}
}

static ssize_t me173x_tty_write(struct tty_struct *tty, const u8 *buf,
				size_t count)
{
	int written = 0;

	pr_info("me173x-tty: write %d bytes\n", count);

	while (written < count) {
		unsigned int n;

		mutex_lock(&me173x_tx_lock);
		n = kfifo_in(&me173x_tx_fifo, buf + written, count - written);
		mutex_unlock(&me173x_tx_lock);
		if (n) {
			written += n;
			continue;
		}
		if (signal_pending(current))
			break;
		msleep(1);
	}
	return written;
}

static unsigned int me173x_tty_write_room(struct tty_struct *tty)
{
	return kfifo_avail(&me173x_tx_fifo);
}

static unsigned int me173x_tty_chars_in_buffer(struct tty_struct *tty)
{
	return kfifo_len(&me173x_tx_fifo);
}

static void me173x_tty_set_termios(struct tty_struct *tty,
				   const struct ktermios *old)
{
	pr_info("me173x-tty: set_termios cflag=%x iflag=%x oflag=%x lflag=%x\n",
		tty->termios.c_cflag, tty->termios.c_iflag,
		tty->termios.c_oflag, tty->termios.c_lflag);
}

static int me173x_tty_tiocmget(struct tty_struct *tty)
{
	/* USB CDC: modem lines are virtual; report a connected cable
	 * or agetty exits immediately waiting for carrier.
	 */
	pr_info("me173x-tty: tiocmget\n");
	return TIOCM_DTR | TIOCM_RTS | TIOCM_DSR | TIOCM_CD;
}

static int me173x_tty_tiocmset(struct tty_struct *tty, unsigned int set,
			       unsigned int clear)
{
	pr_info("me173x-tty: tiocmset set=%x clear=%x\n", set, clear);
	return 0;
}

static void me173x_tty_hangup(struct tty_struct *tty)
{
	pr_info("me173x-tty: hangup\n");
	tty_port_hangup(&me173x_tty_port);
}

static const struct tty_operations me173x_tty_ops = {
	.open = me173x_tty_open,
	.close = me173x_tty_close,
	.write = me173x_tty_write,
	.write_room = me173x_tty_write_room,
	.chars_in_buffer = me173x_tty_chars_in_buffer,
	.set_termios = me173x_tty_set_termios,
	.tiocmget = me173x_tty_tiocmget,
	.tiocmset = me173x_tty_tiocmset,
	.hangup = me173x_tty_hangup,
};

/* tty_port_operations: tty_port_open() dereferences port->ops
 * (calling activate) — leaving it NULL crashes the opener (agetty).
 */
static int me173x_tty_port_activate(struct tty_port *port,
				    struct tty_struct *tty)
{
	return 0;
}

static void me173x_tty_port_shutdown(struct tty_port *port)
{
}

static bool me173x_tty_port_carrier_raised(struct tty_port *port)
{
	return true; /* USB CDC: carrier is the cable, always present */
}

static void me173x_tty_port_destruct(struct tty_port *port)
{
}

static const struct tty_port_operations me173x_tty_port_ops = {
	.activate = me173x_tty_port_activate,
	.shutdown = me173x_tty_port_shutdown,
	.carrier_raised = me173x_tty_port_carrier_raised,
	.destruct = me173x_tty_port_destruct,
};

static void me173x_tty_feed_rx(void)
{
	char buf[128];
	int n, i;

	n = mt_usbtty_read_nowait(buf, sizeof(buf));
	if (n <= 0)
		return;
	if (!me173x_tty_is_open()) {
		pr_info("me173x-tty: discard rx %d bytes (closed)\n", n);
		return;
	}
	for (i = 0; i < n; i++)
		tty_insert_flip_char(&me173x_tty_port, (u8)buf[i], TTY_NORMAL);
	tty_flip_buffer_push(&me173x_tty_port);
}

static void me173x_tty_drain_tx(void)
{
	unsigned char buf[128];
	unsigned int n;
	int i;

	mutex_lock(&me173x_tx_lock);
	while ((n = kfifo_out(&me173x_tx_fifo, buf, sizeof(buf))) > 0) {
		for (i = 0; i < n; i++)
			mt_usbtty_putc(buf[i], 0);
	}
	mutex_unlock(&me173x_tx_lock);
}

static int me173x_tty_register(void)
{
	struct tty_driver *drv;
	struct device *dev;
	int ret;

	tty_port_init(&me173x_tty_port);
	me173x_tty_port.ops = &me173x_tty_port_ops;

	drv = tty_alloc_driver(1, TTY_DRIVER_DYNAMIC_DEV);
	if (IS_ERR(drv))
		return PTR_ERR(drv);

	drv->driver_name = "me173x-tty";
	drv->name = "ttyME173X";
	drv->type = TTY_DRIVER_TYPE_SERIAL;
	drv->subtype = SERIAL_TYPE_NORMAL;
	drv->init_termios = tty_std_termios;
	drv->init_termios.c_cflag |= CLOCAL; /* USB cable: ignore carrier */
	tty_set_operations(drv, &me173x_tty_ops);

	ret = tty_register_driver(drv);
	if (ret) {
		tty_driver_kref_put(drv);
		tty_port_destroy(&me173x_tty_port);
		return ret;
	}

	dev = tty_port_register_device(&me173x_tty_port, drv, 0, NULL);
	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		tty_unregister_driver(drv);
		tty_driver_kref_put(drv);
		tty_port_destroy(&me173x_tty_port);
		return ret;
	}

	me173x_tty_driver = drv;
	pr_info("me173x-tty: registered %s\n", dev_name(dev));
	return 0;
}

static void me173x_tty_unregister(void)
{
	if (!me173x_tty_driver)
		return;
	tty_port_unregister_device(&me173x_tty_port, me173x_tty_driver, 0);
	tty_unregister_driver(me173x_tty_driver);
	tty_driver_kref_put(me173x_tty_driver);
	tty_port_destroy(&me173x_tty_port);
	me173x_tty_driver = NULL;
}

static int me173x_logger_thread_fn(void *data)
{
	struct lk_printk_message pmsg = { .pbufs = &lk_pbufs };
	bool dtr_prev = false;
	bool configured_reported = false;
	u64 seq = 0;
	unsigned int i;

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

		/* Shell tty traffic rides the same CDC endpoint pair. */
		me173x_tty_drain_tx();
		me173x_tty_feed_rx();

		/* Host opened the port: replay printk ring from the start. */
		if (!me173x_tty_is_open() && (g_usb_port_state & 1) && !dtr_prev) {
			seq = 0;
			pr_info("me173x-logger: DTR rising, replaying printk ring\n");
			me173x_logger_dump_dev();
		}
		dtr_prev = (g_usb_port_state & 1) != 0;


		if (!me173x_tty_is_open() &&
		    printk_get_next_message(&pmsg, seq, true, false)) {
			/* Queue without per-char polling (usbdl_poll at loop
			 * top services the endpoint); per-char flush made
			 * replay far too slow to catch up before a panic.
			 */
			for (i = 0; i < pmsg.outbuf_len; i++)
				mt_usbtty_putc(lk_pbufs.outbuf[i], 0);
			seq = pmsg.seq + 1;
		} else {
			msleep(1);
		}
	}

	return 0;
}

static int __init me173x_logger_init(void)
{
	int ret;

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

	/*
	 * The controller was already enumerated by UEFI and the LK reset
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

	ret = me173x_tty_register();
	if (ret)
		pr_warn("me173x-logger: tty register failed %d (log only)\n", ret);

	me173x_logger_thread = kthread_run(me173x_logger_thread_fn, NULL,
					   "me173x-logger");
	if (IS_ERR(me173x_logger_thread)) {
		pr_err("me173x-logger: kthread failed\n");
		return PTR_ERR(me173x_logger_thread);
	}

	pr_info("me173x-logger: USB log gadget up (1d6b:0104)\n");
	return 0;
}
module_init(me173x_logger_init);

static void __exit me173x_logger_exit(void)
{
	if (me173x_logger_thread)
		kthread_stop(me173x_logger_thread);
	me173x_tty_unregister();
}
module_exit(me173x_logger_exit);

MODULE_DESCRIPTION("ME173X early USB kernel logger (LK MUSB port)");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
