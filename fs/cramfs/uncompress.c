// SPDX-License-Identifier: GPL-2.0
/*
 * uncompress.c
 *
 * (C) Copyright 1999 Linus Torvalds
 *
 * cramfs interfaces to the uncompression library. There's really just
 * three entrypoints:
 *
 *  - cramfs_uncompress_init() - called to initialize the thing.
 *  - cramfs_uncompress_exit() - tell me when you're done
 *  - cramfs_uncompress_block() - uncompress a block.
 *
 * NOTE NOTE NOTE! The uncompression is entirely single-threaded. We
 * only have one stream, and we'll initialize it only once even if it
 * then is used by multiple filesystems.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/vmalloc.h>
#include <linux/gfp.h>
#include <linux/zlib.h>
#include <linux/mutex.h>
#include "internal.h"

#define CRAMFS_ZLIB_SHARED (IS_BUILTIN(CONFIG_CRAMFS) && IS_BUILTIN(CONFIG_JFFS2_FS) && IS_ENABLED(CONFIG_JFFS2_ZLIB))

static z_stream stream;
static int initialized;
static DEFINE_MUTEX(zlib_mutex);

static void *workspace_alloc(void)
{
#ifdef CONFIG_MMU
	return vmalloc(zlib_inflate_workspacesize());
#else
	/* vmalloc is kmalloc here, 42 KB would take a 64 KB block */
	return alloc_pages_exact(zlib_inflate_workspacesize(), GFP_KERNEL);
#endif
}

#if CRAMFS_ZLIB_SHARED
/* jffs2 inflates in the same workspace: one 44 KB block instead of two */
void *cramfs_zlib_lock(void)
{
	mutex_lock(&zlib_mutex);
	if (!stream.workspace)
		stream.workspace = workspace_alloc();
	if (!stream.workspace)
		mutex_unlock(&zlib_mutex);
	return stream.workspace;
}

void cramfs_zlib_unlock(void)
{
	mutex_unlock(&zlib_mutex);
}
#endif

/* Returns length of decompressed data. */
int cramfs_uncompress_block(void *dst, int dstlen, void *src, int srclen)
{
	int err;

	stream.next_in = src;
	stream.avail_in = srclen;

	stream.next_out = dst;
	stream.avail_out = dstlen;

	mutex_lock(&zlib_mutex);
	err = zlib_inflateInit(&stream);
	if (err == Z_OK)
		err = zlib_inflate(&stream, Z_FINISH);
	mutex_unlock(&zlib_mutex);
	if (err != Z_STREAM_END)
		goto err;
	return stream.total_out;

err:
	pr_err("Error %d while decompressing!\n", err);
	pr_err("%p(%d)->%p(%d)\n", src, srclen, dst, dstlen);
	return -EIO;
}

int cramfs_uncompress_init(void)
{
	int err = 0;

	mutex_lock(&zlib_mutex);
	if (!initialized++ && !stream.workspace) {
		stream.workspace = workspace_alloc();
		if (!stream.workspace) {
			initialized = 0;
			err = -ENOMEM;
		}
	}
	mutex_unlock(&zlib_mutex);
	return err;
}

void cramfs_uncompress_exit(void)
{
	mutex_lock(&zlib_mutex);
	if (!--initialized && !CRAMFS_ZLIB_SHARED) {
#ifdef CONFIG_MMU
		vfree(stream.workspace);
#else
		free_pages_exact(stream.workspace, zlib_inflate_workspacesize());
#endif
		stream.workspace = NULL;
	}
	mutex_unlock(&zlib_mutex);
}
