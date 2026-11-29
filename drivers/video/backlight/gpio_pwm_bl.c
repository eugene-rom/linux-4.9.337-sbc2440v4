/*
 * gpio_pwm_bl.c - Software PWM (hrtimer) GPIO backlight driver
 *
 * Drives a backlight LED pin with software PWM via hrtimer on boards
 * without a hardware PWM output routed to a header pin.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/backlight.h>
#include <linux/err.h>
#include <linux/fb.h>
#include <linux/gpio.h>
#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

static int gpio = -1;
module_param(gpio, int, 0444);
MODULE_PARM_DESC(gpio, "GPIO number controlling the backlight (required)");

static bool active_low;
module_param(active_low, bool, 0444);
MODULE_PARM_DESC(active_low, "Backlight enable pin is active-low (default: false)");

static unsigned int freq = 200;

static unsigned int max_brightness = 100;
module_param(max_brightness, uint, 0444);
MODULE_PARM_DESC(max_brightness, "Maximum brightness level, 1..1000 (default: 100)");

static unsigned int brightness = 100;
module_param(brightness, uint, 0444);
MODULE_PARM_DESC(brightness, "Initial brightness level (default: 100)");

static char *name = "gpio-pwm-bl";
module_param(name, charp, 0444);
MODULE_PARM_DESC(name, "Backlight device name in /sys/class/backlight (default: gpio-pwm-bl)");

struct gpio_pwm_bl {
	struct backlight_device *bd;
	struct hrtimer timer;
	spinlock_t lock;

	int gpio;
	bool active_low;
	ktime_t next_expiry;
	u64 period_ns;
	u64 on_ns;
	u64 off_ns;
	bool pin_on;
	bool pwm_running;
};

static struct gpio_pwm_bl *gbl_dev;

static inline void gpio_pwm_bl_set_pin(struct gpio_pwm_bl *gbl, bool on)
{
	gbl->pin_on = on;
	gpio_set_value(gbl->gpio, on ^ gbl->active_low);
}

static enum hrtimer_restart gpio_pwm_bl_timer_fn(struct hrtimer *timer)
{
	struct gpio_pwm_bl *gbl = container_of(timer, struct gpio_pwm_bl, timer);
	unsigned long flags;
	ktime_t now;
	u64 next_ns;

	spin_lock_irqsave(&gbl->lock, flags);
	if (gbl->pwm_running) {
		gpio_pwm_bl_set_pin(gbl, !gbl->pin_on);
		next_ns = gbl->pin_on ? gbl->on_ns : gbl->off_ns;
		now = ktime_get();
		gbl->next_expiry = ktime_add_ns(gbl->next_expiry, next_ns);
		if (ktime_compare(gbl->next_expiry, now) <= 0)
			gbl->next_expiry = ktime_add_ns(now, next_ns);
		hrtimer_start(timer, gbl->next_expiry, HRTIMER_MODE_ABS);
	}
	spin_unlock_irqrestore(&gbl->lock, flags);

	return HRTIMER_NORESTART;
}

static int gpio_pwm_bl_update_status(struct backlight_device *bd)
{
	struct gpio_pwm_bl *gbl = bl_get_data(bd);
	unsigned int level = bd->props.brightness;
	unsigned int max_b = bd->props.max_brightness;
	unsigned long flags;
	u64 period_ns, on_ns, off_ns;

	if (bd->props.power != FB_BLANK_UNBLANK ||
	    bd->props.fb_blank != FB_BLANK_UNBLANK ||
	    bd->props.state & (BL_CORE_SUSPENDED | BL_CORE_FBBLANK))
		level = 0;

	if (level == 0 || level >= max_b) {
		bool on = (level >= max_b);

		spin_lock_irqsave(&gbl->lock, flags);
		gbl->pwm_running = false;
		spin_unlock_irqrestore(&gbl->lock, flags);

		hrtimer_cancel(&gbl->timer);

		spin_lock_irqsave(&gbl->lock, flags);
		gpio_pwm_bl_set_pin(gbl, on);
		spin_unlock_irqrestore(&gbl->lock, flags);
		return 0;
	}

	spin_lock_irqsave(&gbl->lock, flags);
	period_ns = gbl->period_ns;
	spin_unlock_irqrestore(&gbl->lock, flags);

	on_ns = div_u64(period_ns * level, max_b);
	if (on_ns < 1000)
		on_ns = 1000;
	if (on_ns >= period_ns - 1000)
		on_ns = period_ns - 1000;
	off_ns = period_ns - on_ns;

	spin_lock_irqsave(&gbl->lock, flags);
	gbl->on_ns = on_ns;
	gbl->off_ns = off_ns;
	if (!gbl->pwm_running) {
		gbl->pwm_running = true;
		gpio_pwm_bl_set_pin(gbl, true);
		gbl->next_expiry = ktime_add_ns(ktime_get(), on_ns);
		hrtimer_start(&gbl->timer, gbl->next_expiry, HRTIMER_MODE_ABS);
	}
	spin_unlock_irqrestore(&gbl->lock, flags);

	return 0;
}

static int gpio_pwm_bl_get_brightness(struct backlight_device *bd)
{
	return bd->props.brightness;
}

static int gpio_pwm_bl_set_freq(const char *val, const struct kernel_param *kp)
{
	struct gpio_pwm_bl *gbl = gbl_dev;
	unsigned int new_freq;
	int ret;

	ret = kstrtouint(val, 0, &new_freq);
	if (ret)
		return ret;

	if (new_freq < 50 || new_freq > 1000)
		return -EINVAL;

	freq = new_freq;

	if (gbl && gbl->bd) {
		unsigned long flags;

		spin_lock_irqsave(&gbl->lock, flags);
		gbl->period_ns = div_u64(NSEC_PER_SEC, new_freq);
		spin_unlock_irqrestore(&gbl->lock, flags);

		backlight_update_status(gbl->bd);
	}

	return 0;
}

static int gpio_pwm_bl_get_freq(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "%u\n", freq);
}

static const struct kernel_param_ops gpio_pwm_bl_freq_ops = {
	.set = gpio_pwm_bl_set_freq,
	.get = gpio_pwm_bl_get_freq,
};

module_param_cb(freq, &gpio_pwm_bl_freq_ops, &freq, 0644);
MODULE_PARM_DESC(freq, "PWM frequency in Hz, 50..1000 (default: 200)");

static const struct backlight_ops gpio_pwm_bl_ops = {
	.options	= BL_CORE_SUSPENDRESUME,
	.update_status	= gpio_pwm_bl_update_status,
	.get_brightness	= gpio_pwm_bl_get_brightness,
};

static int __init gpio_pwm_bl_init(void)
{
	struct backlight_properties props;
	struct gpio_pwm_bl *gbl;
	unsigned long gpio_flags;
	unsigned int init_brightness;
	bool init_on;
	int ret;

	if (!gpio_is_valid(gpio)) {
		pr_err("gpio_pwm_bl: valid 'gpio' parameter is required\n");
		return -EINVAL;
	}

	if (freq < 50 || freq > 1000) {
		pr_err("gpio_pwm_bl: freq=%u out of range (50..1000 Hz)\n", freq);
		return -EINVAL;
	}

	if (max_brightness < 1 || max_brightness > 1000) {
		pr_err("gpio_pwm_bl: max_brightness=%u out of range (1..1000)\n",
		       max_brightness);
		return -EINVAL;
	}

	gbl = kzalloc(sizeof(*gbl), GFP_KERNEL);
	if (!gbl)
		return -ENOMEM;

	spin_lock_init(&gbl->lock);
	gbl->gpio = gpio;
	gbl->active_low = active_low;
	gbl->period_ns = div_u64(NSEC_PER_SEC, freq);

	hrtimer_init(&gbl->timer, CLOCK_MONOTONIC, HRTIMER_MODE_ABS);
	gbl->timer.function = gpio_pwm_bl_timer_fn;

	init_brightness = min(brightness, max_brightness);
	init_on = (init_brightness > 0);
	gpio_flags = (init_on ^ active_low) ? GPIOF_OUT_INIT_HIGH :
					      GPIOF_OUT_INIT_LOW;

	ret = gpio_request_one(gbl->gpio, gpio_flags, name);
	if (ret) {
		pr_err("gpio_pwm_bl: failed to request gpio %d (%d)\n",
		       gbl->gpio, ret);
		kfree(gbl);
		return ret;
	}
	gbl->pin_on = init_on;

	memset(&props, 0, sizeof(props));
	props.type = BACKLIGHT_RAW;
	props.max_brightness = max_brightness;
	props.brightness = init_brightness;
	props.power = FB_BLANK_UNBLANK;

	gbl->bd = backlight_device_register(name, NULL, gbl,
					    &gpio_pwm_bl_ops, &props);
	if (IS_ERR(gbl->bd)) {
		ret = PTR_ERR(gbl->bd);
		pr_err("gpio_pwm_bl: failed to register backlight (%d)\n", ret);
		gpio_free(gbl->gpio);
		kfree(gbl);
		return ret;
	}

	backlight_update_status(gbl->bd);
	gbl_dev = gbl;

	pr_info("gpio_pwm_bl: registered '%s' on gpio %d (%u Hz, %s, brightness %u/%u)\n",
		name, gbl->gpio, freq, active_low ? "active-low" : "active-high",
		init_brightness, max_brightness);

	return 0;
}

static void __exit gpio_pwm_bl_exit(void)
{
	struct gpio_pwm_bl *gbl = gbl_dev;
	unsigned long flags;

	if (!gbl)
		return;

	backlight_device_unregister(gbl->bd);

	spin_lock_irqsave(&gbl->lock, flags);
	gbl->pwm_running = false;
	spin_unlock_irqrestore(&gbl->lock, flags);

	hrtimer_cancel(&gbl->timer);
	gpio_pwm_bl_set_pin(gbl, false);
	gpio_free(gbl->gpio);

	kfree(gbl);
	gbl_dev = NULL;
}

module_init(gpio_pwm_bl_init);
module_exit(gpio_pwm_bl_exit);

MODULE_DESCRIPTION("Software PWM (hrtimer) GPIO Backlight Driver");
MODULE_LICENSE("GPL v2");
