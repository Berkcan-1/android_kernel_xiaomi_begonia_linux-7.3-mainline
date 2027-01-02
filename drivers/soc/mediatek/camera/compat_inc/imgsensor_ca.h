/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BG_IMGSENSOR_CA_H__
#define __BG_IMGSENSOR_CA_H__
static inline unsigned int imgsensor_ca_open(void) { return 0; }
static inline unsigned int imgsensor_ca_invoke_command(unsigned int idx, u32 cmd, void *arg, int *ret) { return 0; }
static inline void imgsensor_ca_close(void) {}
#endif
