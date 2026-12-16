/** @file
  Stack type compatibility mapped onto kernel types.

  UEFI already provides UINT8/UINT16/UINT32/INT8/.../VOID and TRUE/FALSE/NULL;
  only the legacy spellings are added here.
**/

#ifndef _LK_COMPAT_TYPEDEFS_H_
#define _LK_COMPAT_TYPEDEFS_H_

#include <Uefi.h>

typedef unsigned char       BOOL;
typedef signed int          DWORD;
typedef unsigned char       BYTE;
typedef float               FLOAT;
typedef unsigned short      USHORT;

typedef unsigned char       u_char;
typedef unsigned short      u_short;
typedef unsigned int        u_int;
typedef unsigned long       u_long;
typedef unsigned char       uchar;
typedef unsigned char       unchar;
typedef unsigned short      ushort;
typedef unsigned int        uint;
typedef unsigned long       ulong;

typedef unsigned long long  u64;
typedef unsigned int        u32;
typedef unsigned short      u16;
typedef unsigned char       u8;

typedef signed long long    s64;
typedef signed int          s32;
typedef signed short        s16;
typedef signed char         s8;

typedef unsigned long long  U64;
typedef unsigned int        U32;
typedef unsigned short      U16;
typedef unsigned char       U8;

typedef signed char         S8;
typedef signed short        S16;
typedef signed int          S32;
typedef signed long long    S64;

typedef UINT32              kal_uint32;
typedef UINT16              kal_uint16;
typedef UINT8               kal_uint8;
typedef INT32               kal_int32;
typedef INT16               kal_int16;
typedef INT8                kal_int8;

typedef enum {
  KAL_FALSE = 0,
  KAL_TRUE  = 1,
} kal_bool;

#define IMPORT  extern
#define EXTERN  extern
#define LOCAL   static
#define GLOBAL
#define EXPORT  GLOBAL

#define EQ        ==
#define NEQ       !=
#define AND       &&
#define OR        ||
#define XOR(A, B) ((!(A) AND (B)) OR ((A) AND !(B)))

#define MAXIMUM(A, B) (((A) > (B)) ? (A) : (B))
#define MINIMUM(A, B) (((A) < (B)) ? (A) : (B))

#define READ_REGISTER_UINT32(reg)  (*(volatile UINT32 * const)(reg))
#define WRITE_REGISTER_UINT32(reg, val)  (*(volatile UINT32 * const)(reg)) = (val)
#define READ_REGISTER_UINT16(reg)  (*(volatile UINT16 * const)(reg))
#define WRITE_REGISTER_UINT16(reg, val)  (*(volatile UINT16 * const)(reg)) = (val)
#define READ_REGISTER_UINT8(reg)   (*(volatile UINT8 * const)(reg))
#define WRITE_REGISTER_UINT8(reg, val)   (*(volatile UINT8 * const)(reg)) = (val)

#define INREG8(x)           READ_REGISTER_UINT8 ((UINT8 *)(x))
#define OUTREG8(x, y)       WRITE_REGISTER_UINT8 ((UINT8 *)(x), (UINT8)(y))
#define SETREG8(x, y)       OUTREG8 ((x), INREG8 (x) | (y))
#define CLRREG8(x, y)       OUTREG8 ((x), INREG8 (x) & ~(y))
#define MASKREG8(x, y, z)   OUTREG8 ((x), (INREG8 (x) & ~(y)) | (z))

#define INREG16(x)          READ_REGISTER_UINT16 ((UINT16 *)(x))
#define OUTREG16(x, y)      WRITE_REGISTER_UINT16 ((UINT16 *)(x), (UINT16)(y))
#define SETREG16(x, y)      OUTREG16 ((x), INREG16 (x) | (y))
#define CLRREG16(x, y)      OUTREG16 ((x), INREG16 (x) & ~(y))
#define MASKREG16(x, y, z)  OUTREG16 ((x), (INREG16 (x) & ~(y)) | (z))

#define INREG32(x)          READ_REGISTER_UINT32 ((UINT32 *)(x))
#define OUTREG32(x, y)      WRITE_REGISTER_UINT32 ((UINT32 *)(x), (UINT32)(y))
#define SETREG32(x, y)      OUTREG32 ((x), INREG32 (x) | (y))
#define CLRREG32(x, y)      OUTREG32 ((x), INREG32 (x) & ~(y))
#define MASKREG32(x, y, z)  OUTREG32 ((x), (INREG32 (x) & ~(y)) | (z))

#define DRV_Reg8(addr)              INREG8 (addr)
#define DRV_WriteReg8(addr, data)   OUTREG8 (addr, data)
#define DRV_SetReg8(addr, data)     SETREG8 (addr, data)
#define DRV_ClrReg8(addr, data)     CLRREG8 (addr, data)
#define DRV_Reg16(addr)             INREG16 (addr)
#define DRV_WriteReg16(addr, data)  OUTREG16 (addr, data)
#define DRV_SetReg16(addr, data)    SETREG16 (addr, data)
#define DRV_ClrReg16(addr, data)    CLRREG16 (addr, data)
#define DRV_Reg32(addr)             INREG32 (addr)
#define DRV_WriteReg32(addr, data)  OUTREG32 (addr, data)
#define DRV_SetReg32(addr, data)    SETREG32 (addr, data)
#define DRV_ClrReg32(addr, data)    CLRREG32 (addr, data)
#define DRV_Reg(addr)              DRV_Reg16 (addr)
#define DRV_WriteReg(addr, data)   DRV_WriteReg16 (addr, data)
#define DRV_SetReg(addr, data)     DRV_SetReg16 (addr, data)
#define DRV_ClrReg(addr, data)     DRV_ClrReg16 (addr, data)

#endif
