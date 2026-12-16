/** @file
  Minimal LK event type.  The MSDC driver is serviced by polling in UEFI.
**/

#ifndef _LK_COMPAT_EVENT_H_
#define _LK_COMPAT_EVENT_H_

#include <Uefi.h>
#include <linux/wait.h>

#define EVENT_FLAG_AUTOUNSIGNAL  0x1

typedef struct {
  volatile INT32          Signaled;
  UINT32                  Flags;
  wait_queue_head_t       wq;
} event_t;

void event_init (event_t *Event, INT32 Signaled, UINT32 Flags);
void event_wait (event_t *Event);
void event_signal (event_t *Event, INT32 Reschedule);

#endif
