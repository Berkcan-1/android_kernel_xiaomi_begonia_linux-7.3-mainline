#ifndef _COMPAT_OF_GPIO_H_
#define _COMPAT_OF_GPIO_H_
#include <linux/gpio.h>
#include <linux/of.h>
static inline int of_get_named_gpio(struct device_node *np, const char *propname, int index) { return -ENODEV; }
#endif
