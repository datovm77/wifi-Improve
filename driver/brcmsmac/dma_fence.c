// SPDX-License-Identifier: ISC
#include <linux/bcma/bcma.h>
#include <linux/io.h>
#include <linux/pci.h>
#include "dma_fence.h"

/* This trial supports the actual BCM43224 rev1 / D11 rev23 PCIe bridge only.
 * Direct window programming uses checked config accesses, unlike BCMA's void
 * switch helper. ChipCommon/PCIe fixed-window accesses do not retarget it.
 * The caller serializes D11 users with wl->lock; no background callback here.
 */
/* The only dynamic window user on this admitted topology is this D11
 * driver. 6.12.111 CC/PMU/PCIe clients use fixed windows and have no agent
 * workers. Reject AOB PMU, extra cores/drivers and GPIO configurations. */
static int brcms_dma_topology(struct bcma_device *core)
{
 struct bcma_bus *bus = core->bus;
 struct bcma_device *member;
 unsigned int cc = 0, pcie = 0, d11 = 0, count = 0;
 if (IS_ENABLED(CONFIG_BCMA_DRIVER_GPIO) || !bus->drv_cc.core ||
     bus->drv_cc.pmu.core != bus->drv_cc.core || bus->drv_cc_b.core ||
     bus->drv_pci[0].hostmode || bus->drv_pci[1].core)
  return -EOPNOTSUPP;
 list_for_each_entry(member, &bus->cores, list) {
  count++;
  switch (member->id.id) {
  case BCMA_CORE_CHIPCOMMON:
   if (member != bus->drv_cc.core || member->dev.driver)
    return -EOPNOTSUPP;
   cc++;
   break;
  case BCMA_CORE_PCIE:
   if (member != bus->drv_pci[0].core || member->dev.driver)
    return -EOPNOTSUPP;
   pcie++;
   break;
  case BCMA_CORE_80211:
   if (member != core)
    return -EOPNOTSUPP;
   d11++;
   break;
  default:
   return -EOPNOTSUPP;
  }
 }
 return count == 3 && bus->nr_cores == 3 && cc == 1 && pcie == 1 && d11 == 1 ? 0 : -EOPNOTSUPP;
}

static int brcms_dma_pci_window(struct bcma_device *core, bool select)
{
	struct bcma_bus *bus;
	struct pci_dev *pdev;
	u32 id, win, agent;
	u16 command;
	int err;

	if (!core || !(bus = core->bus) || bus->hosttype != BCMA_HOSTTYPE_PCI ||
	    bus->host_is_pcie2 || bus->chipinfo.id != BCMA_CHIP_ID_BCM43224 ||
	    bus->chipinfo.rev != 1 || core->id.rev != 23 ||
	    core->id.id != BCMA_CORE_80211 || core->id.manuf != BCMA_MANUF_BCM || !bus->mmio || !(pdev = bus->host_pci))
		return -EOPNOTSUPP;
    err = brcms_dma_topology(core);
    if (err) {
        return err;
    }
	if (pci_channel_offline(pdev) || pdev->current_state != PCI_D0)
		return -ENODEV;
	err = pci_read_config_dword(pdev, PCI_VENDOR_ID, &id);
	if (err || id == U32_MAX || (id & 0xffff) != pdev->vendor ||
	    (id >> 16) != pdev->device)
		return -ENODEV;
	if (pci_read_config_word(pdev, PCI_COMMAND, &command) ||
	    !(command & PCI_COMMAND_MEMORY))
		return -EIO;
	if (select) {
		if (pci_write_config_dword(pdev, BCMA_PCI_BAR0_WIN, core->addr) ||
		    pci_write_config_dword(pdev, BCMA_PCI_BAR0_WIN2, core->wrap))
			return -EIO;
	}
	if (pci_read_config_dword(pdev, BCMA_PCI_BAR0_WIN, &win) ||
	    pci_read_config_dword(pdev, BCMA_PCI_BAR0_WIN2, &agent) ||
	    win != core->addr || agent != core->wrap)
		return -EIO;
	if (select)
		bus->mapped_core = core;
	else if (bus->mapped_core != core)
		return -EIO;
	return 0;
}

static int brcms_dma_access_checked(struct bcma_device *core, bool select)
{
	u32 ctl, reset, pending, iost;
	int err = brcms_dma_pci_window(core, select);

	if (err) {
		/* No new config/MMIO sample: the existing check rejected access. */
		if (core)
			dev_err(&core->dev, "DMA access reject phase=window select=%u error=%d\n",
				select, err);
		return err;
	}
	/* Access is not a backplane-idle proof. RESET_ST reports outstanding
	 * backplane operations; it may be nonzero while this running core does
	 * DMA. Do not require it to be idle for ordinary reads/publications.
	 * Keep invalid samples, asserted reset, bad clock and PCI checks fatal.
	 * Core disable below still requires RESET_ST clear after shutdown. */
	ctl = bcma_aread32(core, BCMA_IOCTL);
	reset = bcma_aread32(core, BCMA_RESET_CTL);
	pending = bcma_aread32(core, BCMA_RESET_ST);
	iost = bcma_aread32(core, BCMA_IOST);
	if (ctl == U32_MAX || reset == U32_MAX || pending == U32_MAX || iost == U32_MAX ||
	    !(ctl & BCMA_IOCTL_CLK) || (ctl & BCMA_IOCTL_FGC) ||
	    (reset & BCMA_RESET_CTL_RESET) || !(iost & BCMA_IOST_DMA64)) {
		dev_err(&core->dev, "DMA access reject phase=wrapper select=%u ctl=%08x reset=%08x pending=%08x iost=%08x\n",
			select, ctl, reset, pending, iost);
		return -EIO;
	}
	err = brcms_dma_pci_window(core, false);
	if (err)
		dev_err(&core->dev, "DMA access reject phase=window-post select=%u error=%d\n",
			select, err);
	return err;
}

int brcms_dma_target_check(struct bcma_device *core)
{
 return brcms_dma_pci_window(core, true);
}

int brcms_dma_access_begin(struct bcma_device *core)
{
	return brcms_dma_access_checked(core, true);
}

int brcms_dma_access_verify(struct bcma_device *core)
{
	return brcms_dma_access_checked(core, false);
}

/* Verify the native wrapper shutdown, independently of software clk/up flags.
 * The reset/clock samples prove the requested core state, not DMA drainage. */
int brcms_core_disable_checked(struct bcma_device *core)
{
	u32 reset, pending, ctl;
	int error = brcms_dma_access_verify(core);

	if (error)
		return error;
	bcma_core_disable(core, 0);
	error = brcms_dma_pci_window(core, false);
	if (error)
		return error;
	reset = bcma_aread32(core, BCMA_RESET_CTL);
	if (reset == U32_MAX)
		return -ENODEV;
	if (!(reset & BCMA_RESET_CTL_RESET))
		return -EIO;
	pending = bcma_aread32(core, BCMA_RESET_ST);
	if (pending == U32_MAX)
		return -ENODEV;
	if (pending)
		return -EBUSY;
	ctl = bcma_aread32(core, BCMA_IOCTL);
	if (ctl == U32_MAX)
		return -ENODEV;
	if (ctl & (BCMA_IOCTL_CLK | BCMA_IOCTL_FGC))
		return -EIO;
	return brcms_dma_pci_window(core, false);
}
