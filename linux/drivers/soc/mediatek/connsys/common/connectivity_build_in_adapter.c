// SPDX-License-Identifier: GPL-2.0-only
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include "connectivity_build_in_adapter.h"

void connectivity_export_show_stack(struct task_struct *tsk, unsigned long *sp)
{
}
EXPORT_SYMBOL(connectivity_export_show_stack);

void connectivity_export_tracing_record_cmdline(struct task_struct *tsk)
{
}
EXPORT_SYMBOL(connectivity_export_tracing_record_cmdline);

void connectivity_export_dump_thread_state(const char *name) {}
EXPORT_SYMBOL(connectivity_export_dump_thread_state);

void connectivity_export_dump_gpio_info(int start, int end) {}
EXPORT_SYMBOL(connectivity_export_dump_gpio_info);

int connectivity_export_mmc_io_rw_direct(struct mmc_card *card, int write, unsigned fn,
					 unsigned addr, u8 in, u8 *out)
{
	return -ENODEV;
}
EXPORT_SYMBOL(connectivity_export_mmc_io_rw_direct);

extern unsigned int pmic_set_register_value(unsigned int flagname, unsigned int val);
void connectivity_export_pmic_set_register_value(int flagname, unsigned int val)
{
	pmic_set_register_value((unsigned int)flagname, val);
}
EXPORT_SYMBOL(connectivity_export_pmic_set_register_value);
