/* SPDX-License-Identifier: GPL-2.0 */
/* STP task indices and API used by the vendored MediaTek FM stack. */
#ifndef _STP_EXP_H_
#define _STP_EXP_H_

#include <linux/types.h>

#define BT_TASK_INDX	0
#define FM_TASK_INDX	1
#define GPS_TASK_INDX	2
#define WIFI_TASK_INDX	3
#define WMT_TASK_INDX	4
#define STP_TASK_INDX	5
#define INFO_TASK_INDX	6

typedef void (*MTK_WCN_STP_EVENT_CB)(void);

int mtk_wcn_stp_send_data(const u8 *buffer, u32 length, u8 type);
int mtk_wcn_stp_receive_data(u8 *buffer, u32 length, u8 type);
int mtk_wcn_stp_register_event_cb(int type, MTK_WCN_STP_EVENT_CB func);

#endif /* _STP_EXP_H_ */
