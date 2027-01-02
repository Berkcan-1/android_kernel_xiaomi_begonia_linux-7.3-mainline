/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BG_ION_DRV_H__
#define __BG_ION_DRV_H__
#include <linux/err.h>
struct ion_device;
struct ion_client;
struct ion_handle;
extern struct ion_device *g_ion_device;
static inline struct ion_client *ion_client_create(struct ion_device *dev, const char *name)
{
	return NULL;
}
static inline void ion_client_destroy(struct ion_client *client) {}
static inline struct ion_handle *ion_import_dma_buf_fd(struct ion_client *client, int fd)
{
	return ERR_PTR(-ENODEV);
}
static inline void ion_free(struct ion_client *client, struct ion_handle *handle) {}
#endif
