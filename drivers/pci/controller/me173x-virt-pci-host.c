// SPDX-License-Identifier: GPL-2.0
/*
 * me173x-virt-pci-host - virtual PCI host bridge for the ASUS ME173X.
 *
 * The tablet has no PCI bus, but its MT6628 combo chip functions are
 * modelled as ordinary PCI devices so they show up in lspci and can
 * bind normal PCI drivers:
 *
 *   00:00.0  ME173X Virtual PCI Host (this host bridge)
 *   00:01.0  ME173X Wi-Fi module
 *   00:02.0  ME173X Bluetooth module
 *   00:03.0  ME173X GPS module
 *   00:04.0  ME173X FM Radio module
 *
 * The bus is discovered entirely through config-space reads served
 * by the fake pci_ops below; the functions are driven by the
 * me173x-modem driver over the SDIO/WMT transport, not via BARs.
 * Device names in lspci come from vendor id 4d45 in pci.ids (see
 * the me173x-pci.ids snippet in the workspace tools directory).
 */
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/module.h>

#define ME173X_PCI_VENDOR_ID	0x4D45 /* "ME", unallocated in pci.ids */

struct me173x_pci_func {
	u16 device;
	u32 class; /* 24-bit base/subclass/programming-interface */
};

static const struct me173x_pci_func me173x_pci_funcs[] = {
	{ 0x0000, 0x060000 }, /* host bridge */
	{ 0x0001, 0x028000 }, /* network, other (Wi-Fi) */
	{ 0x0002, 0x0d1100 }, /* wireless, Bluetooth */
	{ 0x0003, 0x0d0200 }, /* wireless, GPS */
	{ 0x0004, 0x0d0300 }, /* wireless, FM radio */
};

static int me173x_pci_read(struct pci_bus *bus, unsigned int devfn,
			   int where, int size, u32 *val)
{
	unsigned int dev = PCI_SLOT(devfn);
	unsigned int fn = PCI_FUNC(devfn);
	u32 word = 0xffffffff;
	int shift;

	if (fn != 0 || dev >= ARRAY_SIZE(me173x_pci_funcs)) {
		*val = 0xffffffff;
		return PCIBIOS_DEVICE_NOT_FOUND;
	}

	switch (where & ~3) {
	case 0x00: /* vendor / device */
		word = ME173X_PCI_VENDOR_ID |
		       (me173x_pci_funcs[dev].device << 16);
		break;
	case 0x04: /* command / status */
		word = 0x00000000;
		break;
	case 0x08: /* revision / class */
		word = (me173x_pci_funcs[dev].class << 8) | 0x01;
		break;
	case 0x0c: /* cacheline / latency / header type / BIST */
		word = 0x00000000;
		break;
	case 0x2c: /* subsystem vendor / subsystem id */
	case 0x30:
		word = ME173X_PCI_VENDOR_ID |
		       (me173x_pci_funcs[dev].device << 16);
		break;
	default: /* BARs and everything else read as zero */
		word = 0x00000000;
		break;
	}

	shift = (where & 3) * 8;
	if (size == 1)
		*val = (word >> shift) & 0xff;
	else if (size == 2)
		*val = (word >> shift) & 0xffff;
	else
		*val = word;
	return PCIBIOS_SUCCESSFUL;
}

static int me173x_pci_write(struct pci_bus *bus, unsigned int devfn,
			    int where, int size, u32 val)
{
	/* No BARs or device state behind the fake config space; writes
	 * (e.g. PCI_COMMAND enable bits) are accepted and discarded.
	 * Function drivers use the SDIO transport, not config writes.
	 */
	return PCIBIOS_SUCCESSFUL;
}

static struct pci_ops me173x_pci_ops = {
	.read = me173x_pci_read,
	.write = me173x_pci_write,
};

/* PCI driver for the host bridge function itself (4d45:0000), so
 * lspci shows "Kernel driver in use: me173x-virt-pci-host" on
 * 00:00.0.  The bridge hardware is this platform device; the PCI
 * function is only a representation.
 */
static int me173x_virt_pci_bridge_probe(struct pci_dev *pdev,
					const struct pci_device_id *id)
{
	dev_info(&pdev->dev, "virtual host bridge function bound\n");
	return 0;
}

static void me173x_virt_pci_bridge_remove(struct pci_dev *pdev)
{
}

static const struct pci_device_id me173x_virt_pci_bridge_ids[] = {
	{ PCI_DEVICE(ME173X_PCI_VENDOR_ID, 0x0000) },
	{ }
};

static struct pci_driver me173x_virt_pci_bridge_driver = {
	.name = "me173x-virt-pci-host",
	.id_table = me173x_virt_pci_bridge_ids,
	.probe = me173x_virt_pci_bridge_probe,
	.remove = me173x_virt_pci_bridge_remove,
};

static int me173x_virt_pci_host_probe(struct platform_device *pdev)
{
	LIST_HEAD(resources);
	struct pci_bus *bus;

	pci_add_resource(&resources, &ioport_resource);
	pci_add_resource(&resources, &iomem_resource);
	/* No IORESOURCE_BUS entry: pci_scan_root_bus() inserts
	 * [bus 00-ff] itself in that case.
	 */

	/* Register the bridge driver before the bus exists so the
	 * 00:00.0 function matches at device_add time.
	 */
	{
		int pret = pci_register_driver(&me173x_virt_pci_bridge_driver);

		if (pret)
			dev_warn(&pdev->dev, "bridge pci driver register failed %d\n",
				 pret);
	}

	bus = pci_scan_root_bus(&pdev->dev, 0, &me173x_pci_ops, NULL,
				&resources);
	if (!bus) {
		pci_free_resource_list(&resources);
		return -ENOMEM;
	}

	platform_set_drvdata(pdev, bus);
	dev_info(&pdev->dev, "pci host init success\n");
	return 0;
}

static void me173x_virt_pci_host_remove(struct platform_device *pdev)
{
	struct pci_bus *bus = platform_get_drvdata(pdev);

	if (bus)
		pci_remove_bus(bus);
	pci_unregister_driver(&me173x_virt_pci_bridge_driver);
}

static const struct of_device_id me173x_virt_pci_host_of_match[] = {
	{ .compatible = "me173x,virt-pci-host" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_virt_pci_host_of_match);

static struct platform_driver me173x_virt_pci_host_driver = {
	.probe = me173x_virt_pci_host_probe,
	.remove = me173x_virt_pci_host_remove,
	.driver = {
		.name = "me173x-virt-pci-host",
		.of_match_table = me173x_virt_pci_host_of_match,
	},
};
module_platform_driver(me173x_virt_pci_host_driver);

MODULE_DESCRIPTION("Virtual PCI host bridge for ASUS ME173X (MT6628 combo functions)");
MODULE_AUTHOR("ME173X mainline");
MODULE_LICENSE("GPL");
