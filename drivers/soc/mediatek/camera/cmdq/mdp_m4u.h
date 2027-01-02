/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MDP_M4U_H__
#define __MDP_M4U_H__

struct ion_handle;
static inline void mdp_ion_create(const char *name) {}
static inline void mdp_ion_destroy(void) {}
static inline int mdp_ion_get_mva(struct ion_handle *handle,
				  unsigned long *mva, unsigned long fixed_mva,
				  int port)
{
	if (mva)
		*mva = fixed_mva;
	return 0;
}
static inline struct ion_handle *mdp_ion_import_handle(int fd) { return NULL; }
static inline void mdp_ion_free_handle(struct ion_handle *handle) {}
static inline void mdp_ion_cache_flush(struct ion_handle *handle) {}

#endif
