/* Q26 target access validation. Software state alone never permits DMA free. */
#ifndef BRCMS_DMA_FENCE_H
#define BRCMS_DMA_FENCE_H

#include <linux/types.h>

struct bcma_device;

enum brcms_dma_state {
	BRCMS_DMA_NEVER,
	BRCMS_DMA_RUNNING,
	BRCMS_DMA_STOPPING,
	BRCMS_DMA_STOPPED,
	BRCMS_DMA_UNKNOWN,
	BRCMS_DMA_GONE,
};

struct brcms_dma_direction {
	enum brcms_dma_state state;
	u64 exposure, permit;
	u32 status, control;
	u8 read_valid; /* bit0 raw status, bit1 raw control from this stop attempt */
	int error;
};

/* Called under the perimeter lock, only while the core clock should be on.
 * begin selects and checks PCI windows; verify checks without changing them.
 * Both validate the actual wrapper and PCI identity, never cached clk alone.
 * Neither proves an idle backplane or permits unmap/free; those require the
 * direction-local stop/epoch checks (and core-disable checks where needed). */
int brcms_dma_target_check(struct bcma_device *core);
int brcms_dma_access_begin(struct bcma_device *core);
int brcms_dma_access_verify(struct bcma_device *core);
/* Caller already owns valid stop permits. Does NOT issue or invalidate them. */
int brcms_core_disable_checked(struct bcma_device *core);

#endif
