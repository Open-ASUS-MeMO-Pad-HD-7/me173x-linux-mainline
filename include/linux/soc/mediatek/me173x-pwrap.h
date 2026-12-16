/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_MEDIATEK_ME173X_PWRAP_H
#define _LINUX_SOC_MEDIATEK_ME173X_PWRAP_H

#include <linux/types.h>

bool me173x_pwrap_ready(void);
int me173x_pwrap_read(u32 addr, u32 *data);
int me173x_pwrap_write(u32 addr, u32 data);
int me173x_pwrap_rtc_export_32k_gps(void);

#endif /* _LINUX_SOC_MEDIATEK_ME173X_PWRAP_H */
