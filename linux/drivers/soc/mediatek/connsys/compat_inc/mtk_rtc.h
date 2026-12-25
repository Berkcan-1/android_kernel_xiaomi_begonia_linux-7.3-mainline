#ifndef _MTK_RTC_H_
#define _MTK_RTC_H_
static inline int rtc_gpio_enable_32k(int user) { return 0; }
static inline int rtc_gpio_disable_32k(int user) { return 0; }
#define RTC_GPIO_USER_GPS 0
#define RTC_GPIO_USER_WIFI 1
#define RTC_GPIO_USER_BT 2
#endif
