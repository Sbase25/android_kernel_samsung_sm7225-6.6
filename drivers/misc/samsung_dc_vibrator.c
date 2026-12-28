// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vibration motor of Samsung phones that hangs on a GPIO.
 *
 * Android's vibrator service of Samsung devices writes a time in milliseconds
 * to /sys/class/timed_output/vibrator/enable.
 */

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/samsung_dc_vibrator.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define DC_VIB_MAX_MS	10000

struct dc_vib {
	struct device *dev;
	struct device *node;
	struct gpio_desc *enable;
	const char *motor_type;
	/* protects the state of the motor against the timer's work */
	struct mutex lock;
	struct hrtimer timer;
	struct work_struct off_work;
	struct wakeup_source *ws;
};

static struct class *timed_output;
static BLOCKING_NOTIFIER_HEAD(dc_vib_chain);

/* The motion sensors must know when it is the motor that shakes them */
int sec_vib_notifier_register(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&dc_vib_chain, nb);
}
EXPORT_SYMBOL_GPL(sec_vib_notifier_register);

int sec_vib_notifier_unregister(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&dc_vib_chain, nb);
}
EXPORT_SYMBOL_GPL(sec_vib_notifier_unregister);

static void dc_vib_off_work(struct work_struct *work)
{
	struct dc_vib *vib = container_of(work, struct dc_vib, off_work);

	mutex_lock(&vib->lock);
	/* a new vibration may have started since the timer ran out */
	if (!hrtimer_active(&vib->timer)) {
		gpiod_set_value_cansleep(vib->enable, 0);
		__pm_relax(vib->ws);
	}
	mutex_unlock(&vib->lock);
}

static enum hrtimer_restart dc_vib_timer(struct hrtimer *timer)
{
	struct dc_vib *vib = container_of(timer, struct dc_vib, timer);

	queue_work(system_highpri_wq, &vib->off_work);

	return HRTIMER_NORESTART;
}

static ssize_t enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct dc_vib *vib = dev_get_drvdata(dev);
	s64 left = 0;

	if (hrtimer_active(&vib->timer))
		left = max_t(s64, ktime_to_ms(hrtimer_get_remaining(&vib->timer)), 0);

	return sysfs_emit(buf, "%lld\n", left);
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct dc_vib *vib = dev_get_drvdata(dev);
	struct vib_notifier_context context = {};
	int ms, ret;

	ret = kstrtoint(buf, 0, &ms);
	if (ret)
		return ret;
	ms = clamp(ms, 0, DC_VIB_MAX_MS);

	mutex_lock(&vib->lock);
	hrtimer_cancel(&vib->timer);
	if (ms) {
		__pm_stay_awake(vib->ws);
		gpiod_set_value_cansleep(vib->enable, 1);
		hrtimer_start(&vib->timer, ms_to_ktime(ms), HRTIMER_MODE_REL);
	} else {
		gpiod_set_value_cansleep(vib->enable, 0);
		__pm_relax(vib->ws);
	}
	mutex_unlock(&vib->lock);

	context.timeout = ms;
	blocking_notifier_call_chain(&dc_vib_chain, !!ms, &context);

	return count;
}
static DEVICE_ATTR_RW(enable);

static ssize_t motor_type_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct dc_vib *vib = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", vib->motor_type);
}
static DEVICE_ATTR_RO(motor_type);

static struct attribute *dc_vib_attrs[] = {
	&dev_attr_enable.attr,
	&dev_attr_motor_type.attr,
	NULL
};
ATTRIBUTE_GROUPS(dc_vib);

static int dc_vib_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dc_vib *vib;

	vib = devm_kzalloc(dev, sizeof(*vib), GFP_KERNEL);
	if (!vib)
		return -ENOMEM;

	vib->dev = dev;
	vib->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(vib->enable))
		return dev_err_probe(dev, PTR_ERR(vib->enable), "no enable GPIO\n");
	if (of_property_read_string(dev->of_node, "samsung,motor-type", &vib->motor_type))
		vib->motor_type = "COINDC";

	mutex_init(&vib->lock);
	INIT_WORK(&vib->off_work, dc_vib_off_work);
	hrtimer_init(&vib->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	vib->timer.function = dc_vib_timer;
	vib->ws = wakeup_source_register(dev, "vibrator");
	platform_set_drvdata(pdev, vib);

	vib->node = device_create_with_groups(timed_output, dev, MKDEV(0, 0), vib,
					      dc_vib_groups, "vibrator");
	if (IS_ERR(vib->node)) {
		wakeup_source_unregister(vib->ws);
		return PTR_ERR(vib->node);
	}

	return 0;
}

static void dc_vib_remove(struct platform_device *pdev)
{
	struct dc_vib *vib = platform_get_drvdata(pdev);

	device_unregister(vib->node);
	hrtimer_cancel(&vib->timer);
	cancel_work_sync(&vib->off_work);
	gpiod_set_value_cansleep(vib->enable, 0);
	wakeup_source_unregister(vib->ws);
}

static void dc_vib_shutdown(struct platform_device *pdev)
{
	struct dc_vib *vib = platform_get_drvdata(pdev);

	hrtimer_cancel(&vib->timer);
	gpiod_set_value_cansleep(vib->enable, 0);
}

static const struct of_device_id dc_vib_of_match[] = {
	{ .compatible = "samsung,dc-vibrator" },
	{ }
};
MODULE_DEVICE_TABLE(of, dc_vib_of_match);

static struct platform_driver dc_vib_driver = {
	.probe = dc_vib_probe,
	.remove_new = dc_vib_remove,
	.shutdown = dc_vib_shutdown,
	.driver = {
		.name = "samsung-dc-vibrator",
		.of_match_table = dc_vib_of_match,
	},
};

static int __init dc_vib_init(void)
{
	int ret;

	timed_output = class_create("timed_output");
	if (IS_ERR(timed_output))
		return PTR_ERR(timed_output);

	ret = platform_driver_register(&dc_vib_driver);
	if (ret)
		class_destroy(timed_output);

	return ret;
}
module_init(dc_vib_init);

static void __exit dc_vib_exit(void)
{
	platform_driver_unregister(&dc_vib_driver);
	class_destroy(timed_output);
}
module_exit(dc_vib_exit);

MODULE_DESCRIPTION("Vibration motor on a GPIO for Samsung phones");
MODULE_LICENSE("GPL");
