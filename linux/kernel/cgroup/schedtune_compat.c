// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal legacy cgroup v1 'schedtune' compatibility controller for Android
 * vendor API level <= 29 (Redmi Note 8 Pro / begonia, LineageOS 23.2).
 *
 * libprocessgroup loads /system/etc/task_profiles/cgroups_28.json where
 * 'schedtune' is non-optional. Without it, SetupCgroups aborts before mounting
 * cgroup v2 (/sys/fs/cgroup), breaking ueventd and apexd-bootstrap.
 */
#include <linux/atomic.h>
#include <linux/cgroup.h>
#include <linux/slab.h>

struct schedtune_css {
	struct cgroup_subsys_state css;
	atomic_t boost;
	atomic_t prefer_idle;
};

static inline struct schedtune_css *css_st(struct cgroup_subsys_state *css)
{
	return container_of(css, struct schedtune_css, css);
}

static struct cgroup_subsys_state *
schedtune_css_alloc(struct cgroup_subsys_state *parent_css)
{
	struct schedtune_css *st;

	st = kzalloc(sizeof(*st), GFP_KERNEL);
	if (!st)
		return ERR_PTR(-ENOMEM);

	return &st->css;
}

static void schedtune_css_free(struct cgroup_subsys_state *css)
{
	kfree(css_st(css));
}

static s64 schedtune_boost_read(struct cgroup_subsys_state *css,
				struct cftype *cft)
{
	return atomic_read(&css_st(css)->boost);
}

static int schedtune_boost_write(struct cgroup_subsys_state *css,
				 struct cftype *cft, s64 boost)
{
	if (boost < -100 || boost > 100)
		return -EINVAL;

	atomic_set(&css_st(css)->boost, (int)boost);
	return 0;
}

static u64 schedtune_prefer_idle_read(struct cgroup_subsys_state *css,
				      struct cftype *cft)
{
	return atomic_read(&css_st(css)->prefer_idle);
}

static int schedtune_prefer_idle_write(struct cgroup_subsys_state *css,
				       struct cftype *cft, u64 val)
{
	if (val > 1)
		return -EINVAL;

	atomic_set(&css_st(css)->prefer_idle, (int)val);
	return 0;
}

static struct cftype schedtune_legacy_files[] = {
	{
		.name = "boost",
		.read_s64 = schedtune_boost_read,
		.write_s64 = schedtune_boost_write,
	},
	{
		.name = "prefer_idle",
		.read_u64 = schedtune_prefer_idle_read,
		.write_u64 = schedtune_prefer_idle_write,
	},
	{ } /* terminate */
};

struct cgroup_subsys schedtune_cgrp_subsys = {
	.css_alloc = schedtune_css_alloc,
	.css_free = schedtune_css_free,
	.legacy_cftypes = schedtune_legacy_files,
};
