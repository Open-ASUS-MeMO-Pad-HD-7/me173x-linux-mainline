/** @file
  Minimal MTK partition/block-device definitions used by the ported MSDC stack.
**/

#ifndef _MT_PARTITION_H_
#define _MT_PARTITION_H_

#include <Uefi.h>

typedef unsigned long  lbaint_t;

typedef struct block_dev_desc {
  int              if_type;
  int              dev;
  unsigned char    part_type;
  unsigned char    target;
  unsigned char    lun;
  unsigned char    type;
  unsigned char    removable;
  lbaint_t         lba;
  unsigned long    blksz;
  char             vendor[41];
  char             product[21];
  char             revision[9];
  unsigned long    (*block_read)(int dev, unsigned long start, unsigned int blkcnt, unsigned long *buffer);
  unsigned long    (*block_write)(int dev, unsigned long start, unsigned int blkcnt, unsigned long *buffer);
  void             *priv;
} block_dev_desc_t;

#define IF_TYPE_UNKNOWN  0
#define IF_TYPE_IDE      1
#define IF_TYPE_SCSI     2
#define IF_TYPE_ATAPI    3
#define IF_TYPE_USB      4
#define IF_TYPE_DOC      5
#define IF_TYPE_MMC      6
#define IF_TYPE_SD       7
#define IF_TYPE_SATA     8

#define PART_TYPE_UNKNOWN  0x00
#define PART_TYPE_MAC      0x01
#define PART_TYPE_DOS      0x02

typedef struct part_dev {
  int    id;
  int    init;
  void   *blkdev;
} part_dev_t;

int mt_part_register_device (part_dev_t *Dev);

#endif
