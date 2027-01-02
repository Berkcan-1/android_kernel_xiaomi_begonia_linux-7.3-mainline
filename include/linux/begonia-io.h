/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef BEGONIA_IO_H
#define BEGONIA_IO_H
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>

/* Shared, always-on configuration banks. Peripheral MMIO itself must
 * be claimed separately by its owner. Reject unrelated boards/DTs.
 */
static inline void __iomem *bg_bank(const char *path, const char *compat, u32 addr)
{
	struct device_node *np;
	struct resource r;
	void __iomem *p = NULL;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return NULL;
	np = of_find_node_by_path(path);
	if (np && of_device_is_compatible(np, compat) &&
	    of_device_is_available(np) && !of_address_to_resource(np, 0, &r) &&
	    r.start == addr && resource_size(&r) == 4096)
		p = of_iomap(np, 0);
	of_node_put(np);
	return p;
}

static inline void __iomem *bg_infra(void)
{
	return bg_bank("/infracfg_ao@10001000", "mediatek,infracfg_ao", 0x10001000);
}
static inline void __iomem *bg_top(void)
{
	return bg_bank("/topckgen@10000000", "mediatek,topckgen", 0x10000000);
}
static inline void __iomem *bg_gpio(void)
{
	return bg_bank("/gpio@10005000", "mediatek,gpio", 0x10005000);
}

/* Write-one clear, never a read-modify-write of a shared gate bank.
 * Keep the requested clocks running during the short RAM session.
 */
static inline int bg_enable(void __iomem *infra, unsigned int reg, u32 mask)
{
	u32 s = readl(infra + reg);

	if (s == U32_MAX)
		return -EIO;
	if (s & mask)
		writel(s & mask, infra + (reg == 0x90 ? 0x84 : reg - 4));
	return readl_poll_timeout(infra + reg, s, !(s & mask), 2, 100);
}
bool bg_csot_ready(void);
bool bg_usb_ready(void);
bool bg_usb_confirm_detach(void);
int bg_usb_bc12(bool detect);
int bg_usb_info(int *softconn, int *active);
void bg_kick_wdt(void);
int bg_peak(int *temp);
int bg_battery(int *mv, int *deci, int *ext);
int bg_pmic_read(u16 addr);
int bg_pmic_update(u16 addr, u16 mask, u16 val);
int begonia_mfg_power_on(void);
void begonia_mfg_power_off(void);
void bg_diag_log(const char *fmt, ...);
#endif
