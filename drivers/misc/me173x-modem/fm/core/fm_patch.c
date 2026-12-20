/* fm_patch.c
 *
 * (C) Copyright 2011
 * MediaTek <www.MediaTek.com>
 * Hongcheng <hongcheng.xia@MediaTek.com>
 *
 * FM Radio Driver -- patch functions
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */
#include <linux/fs.h>
#include <linux/uaccess.h>

#include "fm_typedef.h"
#include "fm_dbg.h"
#include "fm_err.h"

/*
 * fm_file_exist - test file
 * @filename - source file name
 * If exsit, return 0, else error code
 */
fm_s32 fm_file_exist(const fm_s8 *filename)
{
	struct file *fp;

	fp = filp_open(filename, O_RDONLY, 0);
	if (IS_ERR(fp)) {
		WCN_DBG(FM_ERR | CHIP, "open \"%s\" failed\n", filename);
		return -FM_EPATCH;
	}
	WCN_DBG(FM_NTC | CHIP, "open \"%s\" ok\n", filename);
	filp_close(fp, NULL);
	return 0;
}


/*
 * fm_file_read - read FM DSP patch/coeff/hwcoeff/rom binary file
 * @filename - source file name
 * @dst - target buffer
 * @len - desired read length
 * @position - the read position
 * If success, return read length in bytes, else error code
 */
fm_s32 fm_file_read(const fm_s8 *filename, fm_u8 *dst, fm_s32 len, fm_s32 position)
{
	fm_s32 ret;
	loff_t pos = position;
	struct file *fp;

	fp = filp_open(filename, O_RDONLY, 0);
	if (IS_ERR(fp)) {
		WCN_DBG(FM_ERR | CHIP, "open \"%s\" failed\n", filename);
		return -FM_EPATCH;
	}

	ret = kernel_read(fp, dst, len, &pos);
	if (ret < 0)
		WCN_DBG(FM_ERR | CHIP, "read \"%s\" failed\n", filename);
	else if (ret < len)
		WCN_DBG(FM_NTC | CHIP, "read \"%s\" part data\n", filename);
	else
		WCN_DBG(FM_NTC | CHIP, "read \"%s\" full data\n", filename);

	filp_close(fp, NULL);
	return ret;
}


fm_s32 fm_file_write(const fm_s8 *filename, fm_u8 *dst, fm_s32 len, fm_s32 *ppos)
{
	fm_s32 ret;
	loff_t pos = *ppos;
	struct file *fp;

	fp = filp_open(filename, O_CREAT | O_RDWR, 0);
	if (IS_ERR(fp)) {
		WCN_DBG(FM_ERR | CHIP, "open \"%s\" failed\n", filename);
		return -FM_EPATCH;
	}

	WCN_DBG(FM_NTC | CHIP, "\"%s\" old pos %d\n", filename, (int)pos);
	ret = kernel_write(fp, dst, len, &pos);
	WCN_DBG(FM_NTC | CHIP, "\"%s\" new pos %d\n", filename, (int)pos);
	*ppos = pos;
	if (ret < 0)
		WCN_DBG(FM_ERR | CHIP, "write \"%s\" failed\n", filename);
	else if (ret < len)
		WCN_DBG(FM_NTC | CHIP, "write \"%s\" data\n", filename);

	filp_close(fp, NULL);
	return ret;
}
