// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-modem - MediaTek MT6628 combo chip driver for ASUS ME173X.
 *
 * Clean mainline-style driver for the MT6628 connectivity combo
 * (WiFi / Bluetooth / FM / GPS behind one SDIO device).  No Android
 * vendor stack is used: WiFi registers with cfg80211, Bluetooth with
 * the HCI core, FM as a V4L2 radio and GPS as a tty, all fed by a
 * small WMT/STP transport implemented in this module.  Firmware
 * patches and FM coefficients are loaded with request_firmware()
 * from the separate linux-firmware-me173x package.
 *
 * This is the initial skeleton: it binds to the MT6628 SDIO
 * function(s) and logs the enumeration result.  The MSDC1 SDIO host
 * support lands in the me173x-msdc driver; the WMT core and the
 * per-function drivers follow on top of this registration.
 */
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/mmc/sdio_func.h>
#include <linux/mmc/sdio_ids.h>

#ifndef SDIO_VENDOR_ID_MEDIATEK
#define SDIO_VENDOR_ID_MEDIATEK		0x037A
#endif
#ifndef SDIO_DEVICE_ID_MEDIATEK_MT6628
#define SDIO_DEVICE_ID_MEDIATEK_MT6628	0x6628
#endif

struct me173x_modem {
	struct sdio_func *func;
};

static int me173x_modem_probe(struct sdio_func *func,
			      const struct sdio_device_id *id)
{
	struct me173x_modem *modem;

	modem = devm_kzalloc(&func->dev, sizeof(*modem), GFP_KERNEL);
	if (!modem)
		return -ENOMEM;

	modem->func = func;
	sdio_set_drvdata(func, modem);

	sdio_claim_host(func);

	dev_info(&func->dev,
		 "MT6628 function %d: vendor 0x%04x device 0x%04x class 0x%x\n",
		 func->num, func->vendor, func->device, func->class);

	sdio_release_host(func);
	return 0;
}

static void me173x_modem_remove(struct sdio_func *func)
{
}

static const struct sdio_device_id me173x_modem_ids[] = {
	{ SDIO_DEVICE(SDIO_VENDOR_ID_MEDIATEK, SDIO_DEVICE_ID_MEDIATEK_MT6628) },
	{ }
};
MODULE_DEVICE_TABLE(sdio, me173x_modem_ids);

static struct sdio_driver me173x_modem_sdio_driver = {
	.name = "me173x-modem",
	.id_table = me173x_modem_ids,
	.probe = me173x_modem_probe,
	.remove = me173x_modem_remove,
};
module_sdio_driver(me173x_modem_sdio_driver);

MODULE_DESCRIPTION("MediaTek MT6628 combo chip (WiFi/BT/FM/GPS) driver for ASUS ME173X");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
