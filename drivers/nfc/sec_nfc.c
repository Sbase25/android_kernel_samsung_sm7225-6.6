// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S.LSI NFC controller: character device for the vendor NFC HAL
 *
 * Based on the driver from the Samsung 4.19 kernel,
 * Copyright (C) 2013 Samsung Electronics Co.Ltd
 *   Author: Woonki Lee <woonki84.lee@samsung.com>
 *           Heejae Kim <heejae12.kim@samsung.com>
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>

#define SEC_NFC_MAGIC		'S'
#define SEC_NFC_SET_MODE	_IOW(SEC_NFC_MAGIC, 1, unsigned int)
#define SEC_NFC_SLEEP		_IOW(SEC_NFC_MAGIC, 2, unsigned int)
#define SEC_NFC_WAKEUP		_IOW(SEC_NFC_MAGIC, 3, unsigned int)
#define SEC_NFC_SET_NPT_MODE	_IOW(SEC_NFC_MAGIC, 4, unsigned int)
#define SEC_NFC_DEBUG		_IO(SEC_NFC_MAGIC, 99)

#define NPT_CMD_ON		0x7e
#define NPT_CMD_OFF		0x7f

#define MSG_MAX_SIZE		(256 + 4)
#define VEN_WAIT_MS		20

/* ven is low when the chip is on */
#define VEN_ON			0
#define VEN_OFF			1

enum nfc_mode { MODE_OFF, MODE_FIRMWARE, MODE_BOOTLOADER, MODE_COUNT };

/*
 * A message is read in two parts, first the header and then the rest. An
 * interrupt therefore stands for two reads.
 */
enum nfc_irq { IRQ_SKIP = -1, IRQ_NONE_LEFT, IRQ_ONE_LEFT, IRQ_READS };

struct sec_nfc {
	struct i2c_client *client;
	struct miscdevice misc;
	struct mutex lock;		/* mode and pins */
	struct mutex read_lock;		/* buf and reads */
	wait_queue_head_t wait;
	struct gpio_desc *ven;
	struct gpio_desc *firm;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *clk_req;
	struct regulator *pvdd;
	struct wakeup_source *ws;
	enum nfc_mode mode;
	int reads;
	bool irq_wake;
	u8 buf[MSG_MAX_SIZE];
};

static struct sec_nfc *to_nfc(struct file *file)
{
	return container_of(file->private_data, struct sec_nfc, misc);
}

static irqreturn_t sec_nfc_irq(int irq, void *data)
{
	struct sec_nfc *nfc = data;

	if (!gpiod_get_value_cansleep(nfc->irq_gpio))
		return IRQ_HANDLED;

	mutex_lock(&nfc->read_lock);
	/* the chip pulls the line while it starts, before the first command */
	if (nfc->reads == IRQ_SKIP) {
		mutex_unlock(&nfc->read_lock);
		return IRQ_HANDLED;
	}
	nfc->reads += IRQ_READS;
	mutex_unlock(&nfc->read_lock);

	wake_up_interruptible(&nfc->wait);
	__pm_wakeup_event(nfc->ws, 2000);

	return IRQ_HANDLED;
}

/* the chip needs the clock for a card or a reader in the field */
static irqreturn_t sec_nfc_clk_irq(int irq, void *data)
{
	struct sec_nfc *nfc = data;

	__pm_wakeup_event(nfc->ws, 2000);

	return IRQ_HANDLED;
}

static void sec_nfc_irq_wake(struct sec_nfc *nfc, bool on)
{
	if (on == nfc->irq_wake)
		return;
	if (on)
		enable_irq_wake(nfc->client->irq);
	else
		disable_irq_wake(nfc->client->irq);
	nfc->irq_wake = on;
}

static void sec_nfc_set_mode(struct sec_nfc *nfc, enum nfc_mode mode)
{
	if (nfc->mode == mode)
		return;
	nfc->mode = mode;

	mutex_lock(&nfc->read_lock);
	nfc->reads = IRQ_SKIP;
	mutex_unlock(&nfc->read_lock);

	gpiod_set_value_cansleep(nfc->ven, VEN_OFF);
	gpiod_set_value_cansleep(nfc->firm, mode == MODE_BOOTLOADER);
	if (mode != MODE_OFF) {
		msleep(VEN_WAIT_MS);
		gpiod_set_value_cansleep(nfc->ven, VEN_ON);
		msleep(VEN_WAIT_MS / 2);
	}
	sec_nfc_irq_wake(nfc, mode != MODE_OFF);
	__pm_relax(nfc->ws);
	dev_dbg(&nfc->client->dev, "mode %d\n", mode);
}

static ssize_t sec_nfc_read(struct file *file, char __user *buf, size_t count,
			    loff_t *ppos)
{
	struct sec_nfc *nfc = to_nfc(file);
	int ret;

	mutex_lock(&nfc->lock);
	if (nfc->mode == MODE_OFF) {
		ret = -ENODEV;
		goto out;
	}

	mutex_lock(&nfc->read_lock);
	if (!count) {
		if (nfc->reads >= IRQ_ONE_LEFT)
			nfc->reads--;
		ret = 0;
		goto out_read;
	}
	if (nfc->reads == IRQ_NONE_LEFT && (file->f_flags & O_NONBLOCK)) {
		ret = -EAGAIN;
		goto out_read;
	}
	if (count > MSG_MAX_SIZE) {
		ret = -EINVAL;
		goto out_read;
	}

	ret = i2c_master_recv(nfc->client, nfc->buf, count);
	if (ret != count) {
		dev_err(&nfc->client->dev, "read %zu: %d\n", count, ret);
		nfc->reads = IRQ_NONE_LEFT;
		if (ret >= 0)
			ret = -EIO;
		goto out_read;
	}
	if (nfc->reads >= IRQ_ONE_LEFT)
		nfc->reads--;
	if (nfc->reads == IRQ_READS)
		wake_up_interruptible(&nfc->wait);
	if (copy_to_user(buf, nfc->buf, count))
		ret = -EFAULT;
out_read:
	mutex_unlock(&nfc->read_lock);
out:
	mutex_unlock(&nfc->lock);

	return ret;
}

static ssize_t sec_nfc_write(struct file *file, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct sec_nfc *nfc = to_nfc(file);
	int ret;

	if (count > MSG_MAX_SIZE)
		return -EINVAL;

	mutex_lock(&nfc->lock);
	if (nfc->mode == MODE_OFF) {
		ret = -ENODEV;
		goto out;
	}

	mutex_lock(&nfc->read_lock);
	if (copy_from_user(nfc->buf, buf, count)) {
		ret = -EFAULT;
		goto out_read;
	}
	ret = i2c_master_send(nfc->client, nfc->buf, count);
	/* from the first command on an interrupt is an answer */
	if (nfc->reads == IRQ_SKIP)
		nfc->reads = IRQ_NONE_LEFT;
	if (ret != count) {
		dev_err(&nfc->client->dev, "write %zu: %d\n", count, ret);
		/* the HAL wakes the chip up and tries again */
		ret = ret < 0 ? ret : -EIO;
	}
out_read:
	mutex_unlock(&nfc->read_lock);
out:
	mutex_unlock(&nfc->lock);

	return ret;
}

static __poll_t sec_nfc_poll(struct file *file, poll_table *wait)
{
	struct sec_nfc *nfc = to_nfc(file);
	__poll_t ret = 0;

	poll_wait(file, &nfc->wait, wait);

	mutex_lock(&nfc->lock);
	if (nfc->mode == MODE_OFF) {
		ret = EPOLLERR;
		goto out;
	}
	mutex_lock(&nfc->read_lock);
	if (nfc->reads == IRQ_READS)
		ret = EPOLLIN | EPOLLRDNORM;
	mutex_unlock(&nfc->read_lock);
out:
	mutex_unlock(&nfc->lock);

	return ret;
}

static long sec_nfc_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct sec_nfc *nfc = to_nfc(file);
	unsigned int val = arg;
	int ret = 0;

	mutex_lock(&nfc->lock);
	switch (cmd) {
	case SEC_NFC_SET_MODE:
		if (val >= MODE_COUNT)
			ret = -EFAULT;
		else
			sec_nfc_set_mode(nfc, val);
		break;
	case SEC_NFC_SLEEP:
		if (nfc->mode == MODE_BOOTLOADER)
			break;
		__pm_relax(nfc->ws);
		gpiod_set_value_cansleep(nfc->firm, 0);
		break;
	case SEC_NFC_WAKEUP:
		if (nfc->mode == MODE_BOOTLOADER)
			break;
		gpiod_set_value_cansleep(nfc->firm, 1);
		__pm_stay_awake(nfc->ws);
		break;
	case SEC_NFC_SET_NPT_MODE:
		/* card emulation while the rest of NFC is off */
		if (val == NPT_CMD_ON) {
			nfc->mode = MODE_FIRMWARE;
			mutex_lock(&nfc->read_lock);
			nfc->reads = IRQ_SKIP;
			mutex_unlock(&nfc->read_lock);
			gpiod_set_value_cansleep(nfc->ven, VEN_ON);
			msleep(20);
			gpiod_set_value_cansleep(nfc->firm, 1);
			sec_nfc_irq_wake(nfc, true);
		} else if (val == NPT_CMD_OFF) {
			nfc->mode = MODE_OFF;
			gpiod_set_value_cansleep(nfc->firm, 0);
			gpiod_set_value_cansleep(nfc->ven, VEN_OFF);
			sec_nfc_irq_wake(nfc, false);
		}
		break;
	case SEC_NFC_DEBUG:
		dev_info(&nfc->client->dev, "mode %d ven %d firm %d irq %d\n",
			 nfc->mode, gpiod_get_value_cansleep(nfc->ven),
			 gpiod_get_value_cansleep(nfc->firm),
			 gpiod_get_value_cansleep(nfc->irq_gpio));
		break;
	default:
		ret = -ENOTTY;
	}
	mutex_unlock(&nfc->lock);

	return ret;
}

static int sec_nfc_open(struct inode *inode, struct file *file)
{
	struct sec_nfc *nfc = to_nfc(file);
	int ret;

	mutex_lock(&nfc->lock);
	ret = nfc->mode == MODE_OFF ? 0 : -EBUSY;
	mutex_unlock(&nfc->lock);

	return ret;
}

static int sec_nfc_release(struct inode *inode, struct file *file)
{
	struct sec_nfc *nfc = to_nfc(file);

	mutex_lock(&nfc->lock);
	sec_nfc_set_mode(nfc, MODE_OFF);
	mutex_unlock(&nfc->lock);

	return 0;
}

static const struct file_operations sec_nfc_fops = {
	.owner		= THIS_MODULE,
	.read		= sec_nfc_read,
	.write		= sec_nfc_write,
	.poll		= sec_nfc_poll,
	.open		= sec_nfc_open,
	.release	= sec_nfc_release,
	.unlocked_ioctl	= sec_nfc_ioctl,
	.compat_ioctl	= sec_nfc_ioctl,
	.llseek		= no_llseek,
};

static ssize_t nfc_support_show(const struct class *class,
				const struct class_attribute *attr, char *buf)
{
	return 0;
}
static CLASS_ATTR_RO(nfc_support);

static struct attribute *sec_nfc_class_attrs[] = {
	&class_attr_nfc_support.attr,
	NULL
};
ATTRIBUTE_GROUPS(sec_nfc_class);

/* the vendor software looks here to see that the phone has NFC */
static struct class sec_nfc_class = {
	.name = "nfc_sec",
	.class_groups = sec_nfc_class_groups,
};

static void sec_nfc_ws_unregister(void *ws)
{
	wakeup_source_unregister(ws);
}

static int sec_nfc_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sec_nfc *nfc;
	int ret;

	nfc = devm_kzalloc(dev, sizeof(*nfc), GFP_KERNEL);
	if (!nfc)
		return -ENOMEM;

	nfc->client = client;
	nfc->reads = IRQ_NONE_LEFT;
	mutex_init(&nfc->lock);
	mutex_init(&nfc->read_lock);
	init_waitqueue_head(&nfc->wait);
	i2c_set_clientdata(client, nfc);

	nfc->ven = devm_gpiod_get(dev, "sec-nfc,ven", GPIOD_OUT_HIGH);
	if (IS_ERR(nfc->ven))
		return dev_err_probe(dev, PTR_ERR(nfc->ven), "no ven\n");
	nfc->firm = devm_gpiod_get(dev, "sec-nfc,firm", GPIOD_OUT_LOW);
	if (IS_ERR(nfc->firm))
		return dev_err_probe(dev, PTR_ERR(nfc->firm), "no firm\n");
	nfc->irq_gpio = devm_gpiod_get(dev, "sec-nfc,irq", GPIOD_IN);
	if (IS_ERR(nfc->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(nfc->irq_gpio), "no irq\n");
	nfc->clk_req = devm_gpiod_get_optional(dev, "sec-nfc,clk_req", GPIOD_IN);
	if (IS_ERR(nfc->clk_req))
		return dev_err_probe(dev, PTR_ERR(nfc->clk_req), "no clk_req\n");

	ret = devm_regulator_get_enable(dev, "nfc_pvdd");
	if (ret)
		return dev_err_probe(dev, ret, "no power\n");
	usleep_range(1000, 1100);

	nfc->ws = wakeup_source_register(dev, "nfc_wake_lock");
	if (!nfc->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, sec_nfc_ws_unregister, nfc->ws);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, sec_nfc_irq,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"sec-nfc", nfc);
	if (ret)
		return dev_err_probe(dev, ret, "no interrupt\n");

	if (nfc->clk_req && of_property_read_bool(dev->of_node, "sec-nfc,clk_req_wake")) {
		int irq = gpiod_to_irq(nfc->clk_req);

		ret = devm_request_threaded_irq(dev, irq, NULL, sec_nfc_clk_irq,
						IRQF_TRIGGER_RISING | IRQF_ONESHOT,
						"sec-nfc_clk", nfc);
		if (ret)
			return dev_err_probe(dev, ret, "no clock interrupt\n");
		enable_irq_wake(irq);
	}

	nfc->misc.minor = MISC_DYNAMIC_MINOR;
	nfc->misc.name = "sec-nfc";
	nfc->misc.fops = &sec_nfc_fops;
	nfc->misc.parent = dev;

	return misc_register(&nfc->misc);
}

static void sec_nfc_remove(struct i2c_client *client)
{
	struct sec_nfc *nfc = i2c_get_clientdata(client);

	misc_deregister(&nfc->misc);
	mutex_lock(&nfc->lock);
	sec_nfc_set_mode(nfc, MODE_OFF);
	mutex_unlock(&nfc->lock);
}

static int sec_nfc_suspend(struct device *dev)
{
	struct sec_nfc *nfc = dev_get_drvdata(dev);

	/* a firmware update must not be cut short */
	return nfc->mode == MODE_BOOTLOADER ? -EBUSY : 0;
}
static DEFINE_SIMPLE_DEV_PM_OPS(sec_nfc_pm_ops, sec_nfc_suspend, NULL);

static const struct of_device_id sec_nfc_of_match[] = {
	{ .compatible = "sec-nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, sec_nfc_of_match);

static struct i2c_driver sec_nfc_driver = {
	.probe = sec_nfc_probe,
	.remove = sec_nfc_remove,
	.driver = {
		.name = "sec-nfc",
		.pm = pm_sleep_ptr(&sec_nfc_pm_ops),
		.of_match_table = sec_nfc_of_match,
	},
};

static int __init sec_nfc_init(void)
{
	int ret = class_register(&sec_nfc_class);

	if (ret)
		return ret;
	ret = i2c_add_driver(&sec_nfc_driver);
	if (ret)
		class_unregister(&sec_nfc_class);
	return ret;
}
module_init(sec_nfc_init);

static void __exit sec_nfc_exit(void)
{
	i2c_del_driver(&sec_nfc_driver);
	class_unregister(&sec_nfc_class);
}
module_exit(sec_nfc_exit);

MODULE_DESCRIPTION("Samsung S.LSI NFC controller");
MODULE_LICENSE("GPL");
