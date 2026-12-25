/* SPDX-License-Identifier: GPL-2.0-only */
/* Conservative NetizenCore bench profile. Never request charging from off. */
static inline int allow_existing(int valid, int ext, int mv, int deci, int mc)
{
	return valid && ext == 1 && mv >= 3200 && mv < 4350 &&
	       deci >= 50 && deci < 430 && mc >= -20000 && mc < 70000;
}
static inline int too_hot(int mc, int deci)
{
	return mc >= 85000 || deci >= 500;
}
