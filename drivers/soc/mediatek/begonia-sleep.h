/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef BEGONIA_SLEEP_H
#define BEGONIA_SLEEP_H

#include <linux/bits.h>

/* Sleep is guarded. All three drivers have to report ready. */
#define BG_SCREEN_ACTIVE BIT(0)
#define BG_POWER_UNSAFE  BIT(1)
#define BG_KEY_UNREADY   BIT(2)
#define BG_SCP_DFS      BIT(3)

void bg_sleep_block(unsigned int reason, bool block);
bool bg_fp_spi_idle(void);
bool bg_nfc_bus_idle(void);
int bg_audio_park(bool enter);
struct seq_file;
void bg_spm_stats(struct seq_file *m);
void bg_board_stats(struct seq_file *m);
void bg_bl_stats(struct seq_file *m);
int bg_usb_limit(bool voltage);
void bg_spm_init(void);
void bg_spm_idle_complete(void);
bool bg_spm_need_check(void);
bool bg_spm_allowed(void);
bool bg_refresh_safe(void);
void bg_fg_resume(void);
int bg_fg_diag_car(s64 *nah, bool fresh);
void bg_chrdet_event(void);
bool bg_key_irq_ready(void);
void bg_power_key_event(void);
bool bg_screen_is_on(void);
void bg_pwrap_power_changed(void);
int bg_fg_percent(void);
void bg_fg_sample(void);
void bg_sleep_charge(bool valid, s64 car_nah);
void begonia_cpufreq_set_screen(bool on);
void begonia_nvt_set_screen(bool on);
void begonia_disp_set_screen(bool on);

#endif
