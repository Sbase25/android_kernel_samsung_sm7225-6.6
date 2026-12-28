// SPDX-License-Identifier: GPL-2.0-only
/*
 * Alarm that starts a Samsung phone that is switched off.
 *
 * Android writes the time to /dev/power_on_alarm. The clock of the power chip
 * gets it when the phone switches off, because its only alarm is in use for
 * waking up from sleep before that. A phone that is off and on a charger runs
 * in charger mode: the alarm cannot start it then, so user space watches
 * alarm_boot of the clock and restarts into Android.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/alarmtimer.h>
#include <linux/compat.h>
#include <linux/ctype.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/reboot.h>
#include <linux/rtc.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>

/* "1YYYYMMDDhhmm" in UTC, or "0" and anything else to switch it off */
struct power_on_alarm_time {
	char text[14];
};

#define ANDROID_ALARM_SET_ALARM_BOOT_NEW _IOW('a', 7, struct power_on_alarm_time)

/* how long after its time an alarm still counts */
#define ALARM_GRACE		(5 * 60)

static struct {
	struct rtc_device *rtc;
	struct alarm timer;	/* charger mode only */
	struct mutex lock;	/* time */
	time64_t time;		/* of the power chip's clock, 0 when off */
	bool fired;
} power_on;

static int power_on_alarm_now(time64_t *now)
{
	struct rtc_time tm;
	int ret;

	ret = rtc_read_time(power_on.rtc, &tm);
	if (!ret)
		*now = rtc_tm_to_time64(&tm);

	return ret;
}

static int power_on_alarm_parse(const char *text, time64_t *time)
{
	struct rtc_time tm = {};
	int i;

	*time = 0;
	if (text[0] != '1')
		return 0;

	for (i = 1; i < 13; i++)
		if (!isdigit(text[i]))
			return -EINVAL;
	if (sscanf(text + 1, "%4d%2d%2d%2d%2d", &tm.tm_year, &tm.tm_mon, &tm.tm_mday,
		   &tm.tm_hour, &tm.tm_min) != 5)
		return -EINVAL;
	tm.tm_year -= 1900;
	tm.tm_mon -= 1;
	if (rtc_valid_tm(&tm))
		return -EINVAL;
	*time = rtc_tm_to_time64(&tm);

	return 0;
}

static long power_on_alarm_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct power_on_alarm_time user;
	time64_t time, now;
	int ret;

	if (cmd != ANDROID_ALARM_SET_ALARM_BOOT_NEW)
		return -ENOTTY;
	if (copy_from_user(&user, (void __user *)arg, sizeof(user)))
		return -EFAULT;
	ret = power_on_alarm_parse(user.text, &time);
	if (ret)
		return ret;

	/* the clock of the power chip cannot be set, so it runs behind */
	if (time) {
		ret = power_on_alarm_now(&now);
		if (ret)
			return ret;
		time += now - ktime_get_real_seconds();
	}

	mutex_lock(&power_on.lock);
	power_on.time = time;
	mutex_unlock(&power_on.lock);

	return 0;
}

static const struct file_operations power_on_alarm_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = power_on_alarm_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice power_on_alarm_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "power_on_alarm",
	.fops = &power_on_alarm_fops,
};

static ssize_t alarm_boot_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", power_on.fired);
}
static DEVICE_ATTR_RO(alarm_boot);

static enum alarmtimer_restart power_on_alarm_fire(struct alarm *timer, ktime_t now)
{
	power_on.fired = true;
	/* user space looks every few seconds: do not fall asleep before that */
	pm_wakeup_event(power_on.rtc->dev.parent, 60 * MSEC_PER_SEC);

	return ALARMTIMER_NORESTART;
}

static int power_on_alarm_shutdown(struct notifier_block *nb, unsigned long action, void *data)
{
	struct rtc_wkalrm wkalrm = {};
	time64_t now;

	if (action != SYS_POWER_OFF && action != SYS_HALT)
		return NOTIFY_DONE;

	if (power_on.time && !power_on.fired && !power_on_alarm_now(&now) &&
	    now < power_on.time + ALARM_GRACE) {
		/* leave enough time to switch off */
		rtc_time64_to_tm(max(power_on.time, now + 30), &wkalrm.time);
		wkalrm.enabled = 1;
	}

	if (!wkalrm.enabled)
		rtc_alarm_irq_enable(power_on.rtc, 0);
	else if (rtc_set_alarm(power_on.rtc, &wkalrm))
		pr_err("the alarm will not start the phone\n");
	else
		pr_info("starting again at %ptR\n", &wkalrm.time);

	return NOTIFY_OK;
}

static struct notifier_block power_on_alarm_nb = {
	.notifier_call = power_on_alarm_shutdown,
};

static bool power_on_alarm_charger_mode(void)
{
	const char *args;

	if (of_property_read_string(of_chosen, "bootargs", &args))
		return false;

	return strstr(args, "androidboot.mode=charger");
}

static int __init power_on_alarm_init(void)
{
	struct rtc_wkalrm wkalrm;
	time64_t now;
	int ret;

	mutex_init(&power_on.lock);
	power_on.rtc = rtc_class_open("rtc0");
	if (!power_on.rtc)
		return -ENODEV;

	/* the power chip still knows the alarm that was set before switching off */
	alarm_init(&power_on.timer, ALARM_BOOTTIME, power_on_alarm_fire);
	if (power_on_alarm_charger_mode() && !rtc_read_alarm(power_on.rtc, &wkalrm) &&
	    wkalrm.enabled && !power_on_alarm_now(&now)) {
		power_on.time = rtc_tm_to_time64(&wkalrm.time);
		if (now < power_on.time + ALARM_GRACE)
			alarm_start_relative(&power_on.timer,
					     ktime_set(max(power_on.time - now, 1), 0));
		pr_info("charger mode, waiting for %ptR\n", &wkalrm.time);
	}

	ret = device_create_file(&power_on.rtc->dev, &dev_attr_alarm_boot);
	if (ret)
		goto err_timer;
	ret = misc_register(&power_on_alarm_misc);
	if (ret)
		goto err_file;
	ret = register_reboot_notifier(&power_on_alarm_nb);
	if (ret)
		goto err_misc;

	return 0;

err_misc:
	misc_deregister(&power_on_alarm_misc);
err_file:
	device_remove_file(&power_on.rtc->dev, &dev_attr_alarm_boot);
err_timer:
	alarm_cancel(&power_on.timer);
	rtc_class_close(power_on.rtc);

	return ret;
}
module_init(power_on_alarm_init);

static void __exit power_on_alarm_exit(void)
{
	unregister_reboot_notifier(&power_on_alarm_nb);
	misc_deregister(&power_on_alarm_misc);
	device_remove_file(&power_on.rtc->dev, &dev_attr_alarm_boot);
	alarm_cancel(&power_on.timer);
	rtc_class_close(power_on.rtc);
}
module_exit(power_on_alarm_exit);

MODULE_DESCRIPTION("Alarm that starts a Samsung phone that is switched off");
MODULE_LICENSE("GPL");
