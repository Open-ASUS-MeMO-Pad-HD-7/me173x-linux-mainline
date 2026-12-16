/** @file
  Debug compatibility shims.
**/

#ifndef _LK_COMPAT_DEBUG_H_
#define _LK_COMPAT_DEBUG_H_

#include <Uefi.h>

#define CRITICAL  0
#define ALWAYS    1
#define INFO      2
#define SPEW      3

int printf (const char *Fmt, ...);
void dprintf (int Level, const char *Fmt, ...);

#endif
