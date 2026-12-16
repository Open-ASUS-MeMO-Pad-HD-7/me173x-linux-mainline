/** @file
  Compatibility environment for the MT8125 MSDC stack.
  Kernel version: EDK2 library includes replaced by the Uefi.h shim;
  string/memory functions come from the kernel directly.
**/

#ifndef _LK_COMPAT_CONFIG_H_
#define _LK_COMPAT_CONFIG_H_

#include <Uefi.h>
#include <debug.h>

void *malloc (UINTN Size);
void free (void *Ptr);
void mdelay (unsigned long Ms);
void udelay (unsigned long Us);

#endif
