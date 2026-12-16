#ifndef ME173X_LK_PLATFORM_H
#define ME173X_LK_PLATFORM_H

/*
 * Kernel shim for the LK USB stack ported from Me173xUsbLogLib.
 * LK code calls __raw_readb/__raw_writeb with absolute register
 * addresses based at 0x11200000; translate them into the ioremap()ed
 * window in me173x_musb_io.  Plain volatile dereferences match the
 * LK/MMIO semantics the original stack was written against.
 */
#include <linux/types.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include "print.h"
#include "cust_usb.h"

extern void __iomem *me173x_musb_io;

#define USB_BASE             0x11200000UL
#define USB_SIF_BASE         0x11220000UL
#define USB20_PHY_BASE       (USB_SIF_BASE + 0x0800)
#define M_HW_RES3            0x10009170UL

#define CFG_FPGA_PLATFORM    0
#define CFG_USB_ENUM_TIMEOUT 8000
#define CFG_USB_HANDSHAKE_TIMEOUT 2500
#define CFG_USBIF_COMPLIANCE 0
#define CFG_LEGACY_USB_DOWNLOAD 0
#define CFG_DT_MD_DOWNLOAD 0

#define ASSERT(x) do { } while (0)

static inline ulong get_timer (ulong base) { (void)base; return 0; }
static inline void thread_sleep (unsigned int ms) { mdelay (ms); }

static inline u8 lk_readb (unsigned long a)
{
	return *(volatile u8 *)(me173x_musb_io + (a - 0x11200000UL));
}

static inline u16 lk_readw (unsigned long a)
{
	return *(volatile u16 *)(me173x_musb_io + (a - 0x11200000UL));
}

static inline u32 lk_readl (unsigned long a)
{
	return *(volatile u32 *)(me173x_musb_io + (a - 0x11200000UL));
}

static inline void lk_writeb (u8 v, unsigned long a)
{
	*(volatile u8 *)(me173x_musb_io + (a - 0x11200000UL)) = v;
}

static inline void lk_writew (u16 v, unsigned long a)
{
	*(volatile u16 *)(me173x_musb_io + (a - 0x11200000UL)) = v;
}

static inline void lk_writel (u32 v, unsigned long a)
{
	*(volatile u32 *)(me173x_musb_io + (a - 0x11200000UL)) = v;
}

#undef __raw_readb
#undef __raw_readw
#undef __raw_readl
#undef __raw_writeb
#undef __raw_writew
#undef __raw_writel

#define __raw_readb(a)   lk_readb ((unsigned long)(a))
#define __raw_readw(a)   lk_readw ((unsigned long)(a))
#define __raw_readl(a)   lk_readl ((unsigned long)(a))
#define __raw_writeb(v,a) lk_writeb ((u8)(v), (unsigned long)(a))
#define __raw_writew(v,a) lk_writew ((u16)(v), (unsigned long)(a))
#define __raw_writel(v,a) lk_writel ((u32)(v), (unsigned long)(a))

#define INREG16(a)  __raw_readw (a)
#define OUTREG16(a,v) __raw_writew (v, a)

void mt_usb_phy_poweron (void);
void mt_usb_phy_savecurrent (void);
void mt_usb_phy_recover (void);

#endif /* ME173X_LK_PLATFORM_H */
