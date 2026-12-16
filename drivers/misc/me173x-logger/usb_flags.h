#ifndef ME173X_USB_FLAGS_H
#define ME173X_USB_FLAGS_H

#include <linux/types.h>

/* Kernel-side replacements for the reserved-DRAM UEFI flag words. */
extern volatile u32 me173x_flag_magic;
extern volatile u32 me173x_flag_hw_ready;
extern volatile u32 me173x_flag_configured;
extern volatile u32 me173x_flag_replay;

#define USB_FLAG_MAGIC 0x474C4F47U

#define USB_FLAG_MAGIC_REG    me173x_flag_magic
#define USB_FLAG_HW_READY     me173x_flag_hw_ready
#define USB_FLAG_CONFIGURED   me173x_flag_configured
#define USB_FLAG_REPLAY       me173x_flag_replay

#endif /* ME173X_USB_FLAGS_H */
