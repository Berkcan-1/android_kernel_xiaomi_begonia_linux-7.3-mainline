// SPDX-License-Identifier: GPL-2.0-only
/* MT6785 KP_MEM1, active low. Keep LK's matrix and pin state untouched. */
#include <linux/input.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/workqueue.h>

struct begonia_keys {
	void __iomem *base;
	u16 previous;
	u16 combo_ticks;
	bool shutting_down;
};

static void begonia_clean_off(struct work_struct *work)
{
	pr_notice("begonia: VolUp+VolDown held 2s -> clean power off (pstore preserved)\n");
	kernel_power_off();
}
static DECLARE_WORK(clean_off_work, begonia_clean_off);

static void begonia_poll(struct input_dev *input)
{
	struct begonia_keys *kp = input_get_drvdata(input);
	u16 now = readw(kp->base + 4);

	if (now && now == kp->previous) {
		bool up = !(now & BIT(0));
		bool dn = !(now & BIT(1));

		input_report_key(input, KEY_VOLUMEUP, up);
		input_report_key(input, KEY_VOLUMEDOWN, dn);
		input_sync(input);
		if (up && dn && !kp->shutting_down) {
			if (++kp->combo_ticks >= 40) {
				kp->shutting_down = true;
				schedule_work(&clean_off_work);
			}
		} else {
			kp->combo_ticks = 0;
		}
	}
	kp->previous = now;
}

static int begonia_keys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct input_dev *input;
	struct begonia_keys *kp;
	u32 codes[2];
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785") || !res ||
	    res->start != 0x10010000 || resource_size(res) != 0x1000 ||
	    of_property_read_u32_array(dev->of_node, "mediatek,kpd-hw-init-map",
				       codes, 2) ||
	    codes[0] != KEY_VOLUMEUP || codes[1] != KEY_VOLUMEDOWN)
		return -ENODEV;
	kp = devm_kzalloc(dev, sizeof(*kp), GFP_KERNEL);
	input = devm_input_allocate_device(dev);
	if (!kp || !input)
		return -ENOMEM;
	kp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(kp->base))
		return PTR_ERR(kp->base);
	input->name = "Begonia volume keys";
	input->id.bustype = BUS_HOST;
	input_set_drvdata(input, kp);
	input_set_capability(input, EV_KEY, KEY_VOLUMEUP);
	input_set_capability(input, EV_KEY, KEY_VOLUMEDOWN);
	ret = input_setup_polling(input, begonia_poll);
	if (ret)
		return ret;
	input_set_poll_interval(input, 50);
	return input_register_device(input);
}

static const struct of_device_id begonia_kp_match[] = {
	{ .compatible = "mediatek,kp" }, {}
};
static struct platform_driver begonia_kp_driver = {
	.probe = begonia_keys_probe,
	.driver = {
		.name = "begonia-kp",
		.of_match_table = begonia_kp_match,
	},
};
builtin_platform_driver(begonia_kp_driver);
