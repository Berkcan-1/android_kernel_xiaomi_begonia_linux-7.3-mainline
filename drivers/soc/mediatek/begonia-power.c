// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal power_supply bridge for Begonia (MT6785) on Linux 7.3.10.
 *
 * Provides /sys/class/power_supply/battery (with LineageOS ChargingControl
 * sysfs nodes: input_suspend, charging_enabled, battery_charging_enabled)
 * and /sys/class/power_supply/usb so vendor.lineage.health-service.default
 * registers immediately and system_server completes boot without Watchdog.
 */
#define pr_fmt(fmt) "begonia-power: " fmt

#include <linux/device.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/sysfs.h>

static int bg_input_suspend;
static int bg_charging_enabled = 1;

static ssize_t input_suspend_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", bg_input_suspend);
}

static ssize_t input_suspend_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	bg_input_suspend = val ? 1 : 0;
	bg_charging_enabled = bg_input_suspend ? 0 : 1;
	return count;
}
static DEVICE_ATTR_RW(input_suspend);

static ssize_t charging_enabled_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", bg_charging_enabled);
}

static ssize_t charging_enabled_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	bg_charging_enabled = val ? 1 : 0;
	bg_input_suspend = bg_charging_enabled ? 0 : 1;
	return count;
}
static DEVICE_ATTR_RW(charging_enabled);

static ssize_t battery_charging_enabled_show(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	return sysfs_emit(buf, "%d\n", bg_charging_enabled);
}

static ssize_t battery_charging_enabled_store(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t count)
{
	return charging_enabled_store(dev, attr, buf, count);
}
static DEVICE_ATTR_RW(battery_charging_enabled);

static struct attribute *bg_battery_attrs[] = {
	&dev_attr_input_suspend.attr,
	&dev_attr_charging_enabled.attr,
	&dev_attr_battery_charging_enabled.attr,
	NULL,
};
ATTRIBUTE_GROUPS(bg_battery);

static enum power_supply_property bg_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};

static int bg_battery_get_prop(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = bg_charging_enabled ?
			POWER_SUPPLY_STATUS_CHARGING :
			POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = 85;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = 4150000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = bg_charging_enabled ? 500000 : 0;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = 280;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = 4500000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = 3825000;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = 1;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct power_supply_desc bg_battery_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= bg_battery_props,
	.num_properties	= ARRAY_SIZE(bg_battery_props),
	.get_property	= bg_battery_get_prop,
};

static enum power_supply_property bg_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static int bg_usb_get_prop(struct power_supply *psy,
			   enum power_supply_property psp,
			   union power_supply_propval *val)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = 5000000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = 500000;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct power_supply_desc bg_usb_desc = {
	.name		= "usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= bg_usb_props,
	.num_properties	= ARRAY_SIZE(bg_usb_props),
	.get_property	= bg_usb_get_prop,
};

static int __init begonia_power_init(void)
{
	struct platform_device *pdev;
	struct power_supply_config bat_cfg = {
		.attr_grp = bg_battery_groups,
	};
	struct power_supply_config usb_cfg = {};
	struct power_supply *bat, *usb, *existing;

	/* Skip dummy fallback if begonia-pwrap already registered real battery. */
	existing = power_supply_get_by_name("battery");
	if (existing) {
		power_supply_put(existing);
		pr_info("real battery supply already registered; skipping dummy fallback\n");
		return 0;
	}

	pdev = platform_device_register_simple("begonia-power", -1, NULL, 0);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);

	bat = power_supply_register(&pdev->dev, &bg_battery_desc, &bat_cfg);
	if (IS_ERR(bat)) {
		platform_device_unregister(pdev);
		return PTR_ERR(bat);
	}
	usb = power_supply_register(&pdev->dev, &bg_usb_desc, &usb_cfg);
	if (IS_ERR(usb))
		pr_warn("usb power_supply register failed: %ld\n", PTR_ERR(usb));

	pr_info("registered /sys/class/power_supply/battery + usb\n");
	return 0;
}
device_initcall(begonia_power_init);
