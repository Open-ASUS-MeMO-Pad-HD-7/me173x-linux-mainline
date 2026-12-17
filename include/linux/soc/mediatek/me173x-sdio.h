/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_MEDIATEK_ME173X_SDIO_H
#define _LINUX_SOC_MEDIATEK_ME173X_SDIO_H

#include <linux/types.h>

/*
 * Minimal SDIO accessors for the MT6628 combo card on MSDC3,
 * implemented by the built-in me173x-msdc glue driver and used
 * by the me173x-modem module.  The glue owns the LK-derived MMC
 * stack and its private card types; these helpers keep that
 * private to the glue.
 */

/* 1 when the combo card has been enumerated on MSDC3, else 0. */
int me173x_sdio_ready(void);

/* Enable SDIO function 1 (the combo/WMT function). */
int me173x_sdio_enable_func1(void);

int me173x_sdio_readb(unsigned int fn, unsigned int addr, u8 *val);
int me173x_sdio_writeb(unsigned int fn, unsigned int addr, u8 val);
int me173x_sdio_read(unsigned int fn, unsigned int addr, void *buf,
		     int count);
int me173x_sdio_write(unsigned int fn, unsigned int addr,
		      const void *buf, int count);
/* FIFO-window transfers: address does not increment (each byte
 * pushes/pops the hardware FIFO at addr), as used by the STP HIF
 * CTDR/CRDR windows.  Implemented via CMD53 byte/block mode. */
int me173x_sdio_read_fifo(unsigned int fn, unsigned int addr, void *buf,
			  int count);
int me173x_sdio_write_fifo(unsigned int fn, unsigned int addr,
			   const void *buf, int count);

#endif /* _LINUX_SOC_MEDIATEK_ME173X_SDIO_H */
