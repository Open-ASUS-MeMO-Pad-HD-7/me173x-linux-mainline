/** @file
  Minimal IRQ compatibility for the ported MSDC stack (polling in UEFI).
**/

#ifndef _LK_COMPAT_MT_IRQ_H_
#define _LK_COMPAT_MT_IRQ_H_

#include <Uefi.h>

#define MT_MSDC0_IRQ_ID         0
#define MT65xx_LEVEL_SENSITIVE  0
#define MT65xx_POLARITY_LOW     0

void mt_irq_set_sens (UINT32 Irq, UINT32 Sens);
void mt_irq_set_polarity (UINT32 Irq, UINT32 Polarity);
void mt_irq_unmask (UINT32 Irq);
void mt_irq_ack (UINT32 Irq);

#endif
