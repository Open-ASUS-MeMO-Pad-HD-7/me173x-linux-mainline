#ifndef ME173X_LK_UEFI_SHIM_H
#define ME173X_LK_UEFI_SHIM_H

/*
 * Minimal EDK2-type shim so the LK MSDC sources (written against
 * <Uefi.h> in firmware) compile in the kernel.  Only the type and
 * macro surface those headers actually use is provided.
 */
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/preempt.h>
#include <asm/io.h>

/* LK cache maintenance entry point (implemented in glue). */
void arch_clean_invalidate_cache_range(void *buf, unsigned long len);

typedef u8 UINT8;
typedef u16 UINT16;
typedef u32 UINT32;
typedef u64 UINT64;
typedef s8 INT8;
typedef s16 INT16;
typedef s32 INT32;
typedef s64 INT64;
typedef u8 BOOLEAN;
typedef char CHAR8;
typedef u16 CHAR16;
typedef unsigned long UINTN;
typedef long INTN;
typedef unsigned long EFI_STATUS;

/* Kernel glue helpers for LK absolute-address register access. */
unsigned long me173x_msdc_ioremap(unsigned long phys);
unsigned long me173x_dma_phys(void *va);
extern unsigned long me173x_io_base_va;
typedef void VOID;
typedef void *PVOID;

#define IN
#define OUT
#define OPTIONAL

#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif

#endif /* ME173X_LK_UEFI_SHIM_H */
