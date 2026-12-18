/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_MTD_ESP32_FLASHMAP_H
#define _UAPI_MTD_ESP32_FLASHMAP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define FLASHMAP_NAME	32
#define FLASHMAP_MAX	256

/* read only, and mappable for cramfs to run in place */
#define FLASHMAP_XIP	1

/*
 * An mtd made of erase blocks of another, in this order. With
 * FLASHMAP_XIP it can start offset bytes into the first block.
 */
struct flashmap_add {
	char name[FLASHMAP_NAME];
	__u32 parent;
	__u32 flags;
	__u32 offset;
	__u32 count;
	__u32 block[FLASHMAP_MAX];
};

#define FLASHMAP_ADD	_IOW('F', 1, struct flashmap_add)
#define FLASHMAP_DEL	_IOW('F', 2, char[FLASHMAP_NAME])

#endif
