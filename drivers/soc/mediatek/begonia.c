// SPDX-License-Identifier: GPL-2.0-only
/* Begonia LK handoff for the MT6785 lab kernel. No display modesetting. */
#define pr_fmt(fmt) "begonia: " fmt
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_data/simplefb.h>
#include <linux/platform_device.h>
#include <linux/pstore_ram.h>
#include <linux/unaligned.h>

static bool __init lk_reserved(const char *compat, u64 base, u64 span)
{
	struct device_node *root = of_find_node_by_path("/reserved-memory");
	bool ok = false;

	if (!root)
		return false;
	for_each_available_child_of_node_scoped(root, np) {
		struct reserved_mem *r;
		struct resource res;

		if (!of_device_is_compatible(np, compat) ||
		    !of_property_present(np, "no-map") ||
		    of_address_to_resource(np, 0, &res))
			continue;
		r = of_reserved_mem_lookup(np);
		if (r && r->base == base && r->size == span &&
		    res.start == base && resource_size(&res) == span) {
			ok = true;
			break;
		}
	}
	of_node_put(root);
	return ok;
}

static void __init lk_console(void)
{
	/*
	 * Suzaku fs/pstore/ram.c reserves two console zones. Map only the
	 * first, leaving the backup, crash records, ftrace and pmsg alone.
	 * 0xe0000 - 2 * 0x40000 - 0x1000 - 0x10000 = 0x4f000.
	 */
	struct ramoops_platform_data pd = {
		.mem_address = 0x4d010000 + 0x4f000,
		.mem_size = 0x40000,
		.console_size = 0x40000,
	};
	struct platform_device *pdev;

	if (!lk_reserved("mediatek,pstore", 0x4d010000, 0xe0000)) {
		pr_warn("P00 no matching pstore reservation\n");
		return;
	}
	pdev = platform_device_register_data(NULL, "ramoops", PLATFORM_DEVID_NONE,
					     &pd, sizeof(pd));
	if (IS_ERR(pdev))
		pr_err("P00 ramoops registration %ld\n", PTR_ERR(pdev));
	else
		pr_info("P01 console window registered\n");
}

#include <linux/begonia-io.h>
static bool csot;
static void __iomem *wdt_base;
bool bg_csot_ready(void) { return csot; }
/* MTK TOPRGU WDT v2: only feed an already-armed watchdog, never reprogram it. */
void bg_kick_wdt(void)
{
	u32 mode;

	if (!wdt_base)
		return;
	mode = readl(wdt_base);
	if (mode != U32_MAX && (mode & 1))
		writel(0x1971, wdt_base + 8);
}
/* Clear OVL0 per-pixel alpha enable (AEN, bit 8) on the live LK framebuffer
 * layer so simplefb x8r8g8b8 pixels (alpha=0x00) render opaque instead of
 * invisible black. Never touch DSI, timing, or panel power.
 */
static void __init lk_ovl0_opaque(u64 fb_base, u32 fb_span)
{
	void __iomem *mm, *ovl, *mtx;
	u32 layers;

	mm = bg_bank("/mmsys_config@14000000", "mediatek,mmsys_config", 0x14000000);
	ovl = bg_bank("/disp_ovl0@14008000", "mediatek,disp_ovl0", 0x14008000);
	mtx = bg_bank("/mm_mutex@14016000", "mediatek,mm_mutex", 0x14016000);
	if (!mm || !ovl || !mtx) {
		pr_info("F04 skip map mm=%d ovl=%d mtx=%d\n", !!mm, !!ovl, !!mtx);
		goto out;
	}
	if ((readl(mm + 0x110) & 3) || (readl(mm + 0x100) & 0x900000)) {
		pr_info("F04 skip cg %#x/%#x\n", readl(mm + 0x100), readl(mm + 0x110));
		goto out;
	}
	if (!(readl(ovl + 0x0c) & 1) || readl(ovl + 0x20) != ((2340U << 16) | 1080U)) {
		pr_info("F04 skip ovl en=%#x roi=%#x\n", readl(ovl + 0x0c), readl(ovl + 0x20));
		goto out;
	}
	layers = readl(ovl + 0x2c) & 0xf;
	pr_info("F04 ovl layers=%#x L0=%#x/%#x L1=%#x/%#x\n",
		layers, readl(ovl + 0xf40), readl(ovl + 0x30),
		readl(ovl + 0xf60), readl(ovl + 0x50));
out:
	if (mtx)
		iounmap(mtx);
	if (ovl)
		iounmap(ovl);
	if (mm)
		iounmap(mm);
}

static void __init lk_display(void)
{
	static const char panel[] = "csot_fhd_nt36672a_dsi_vdo_lcm_drv";
	struct simplefb_platform_data pd = {
		.width = 1080, .height = 2340, .stride = 1088 * 4,
		.format = "x8r8g8b8",
	};
	struct platform_device *pdev;
	struct resource res = { .flags = IORESOURCE_MEM };
	const u8 *tag;
	int len;
	u64 base;
	u32 span;

	/* Split videolfb-* properties are defaults, not the live panel. */
	tag = of_get_property(of_chosen, "atag,videolfb", &len);
	if (!tag || len < 20 + (int)sizeof(panel) ||
	    get_unaligned_le32(tag + 8) != 1 ||
	    memcmp(tag + 20, panel, sizeof(panel))) {
		pr_warn("F00 unrecognised LK panel or uninitialised scanout\n");
		return;
	}
	base = get_unaligned_le64(tag);
	span = get_unaligned_le32(tag + 16);
	if (!IS_ALIGNED(base, PAGE_SIZE) || base < 0x40000000 ||
	    base >= BIT_ULL(32) || base + span > BIT_ULL(32) ||
	    span < pd.height * pd.stride ||
	    !lk_reserved("mediatek,framebuffer", base, span)) {
		pr_warn("F01 missing or mismatched framebuffer reservation\n");
		return;
	}
	res.start = base;
	res.end = base + pd.height * pd.stride - 1;
	pdev = platform_device_register_resndata(NULL, "simple-framebuffer",
			PLATFORM_DEVID_AUTO, &res, 1, &pd, sizeof(pd));
	if (IS_ERR(pdev))
		pr_err("F02 simplefb registration %ld\n", PTR_ERR(pdev));
	else {
		csot = true;
		lk_ovl0_opaque(base, span);
	}
	if (csot) pr_info("F03 LK CSOT 1080x2340 pitch 4352 registered\n");
}


static int __init begonia_handoff(void)
{
	if (!of_machine_is_compatible("mediatek,MT6785") || !of_chosen)
		return 0;
	wdt_base = bg_bank("/toprgu@10007000", "mediatek,toprgu", 0x10007000);
	bg_kick_wdt();
	lk_console();
	lk_display();
	return 0;
}
subsys_initcall(begonia_handoff);
