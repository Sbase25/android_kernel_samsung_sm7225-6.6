// SPDX-License-Identifier: GPL-2.0-only
/*
 * Processor speed for fast wifi on Samsung phones.
 *
 * Samsung's argosd measures the throughput of the network interfaces that the
 * device tree lists and writes it to /dev/network_throughput as one hexadecimal
 * number: megabits per second, followed by a digit for the interface. This
 * driver looks the speed up in the table of that interface and keeps the
 * processors at the frequency found there.
 */

#include <linux/bitfield.h>
#include <linux/cpufreq.h>
#include <linux/interconnect.h>
#include <linux/kstrtox.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/uaccess.h>

#define ARGOS_TYPE		GENMASK(3, 0)
#define ARGOS_SPEED		GENMASK(31, 4)
#define ARGOS_MAX_CLUSTERS	2
#define ARGOS_BUS_WIDTH		4

/* One line of net_boost,table: frequencies in kHz, the memory's in MHz */
struct argos_level {
	u32 speed;
	u32 big_min;
	u32 big_max;
	u32 little_min;
	u32 little_max;
	u32 memory;
	u32 reserved[4];
};

struct argos_interface {
	const char *label;
	struct argos_level *levels;
	int num_levels;
	int level;		/* -1 when the network is slow */
};

struct argos {
	struct device *dev;
	struct miscdevice misc;
	struct mutex lock;	/* the levels and the requests made for them */
	struct icc_path *memory;
	struct cpufreq_policy *policy[ARGOS_MAX_CLUSTERS];
	struct freq_qos_request min_freq[ARGOS_MAX_CLUSTERS];
	int num_clusters;
	int num_interfaces;
	struct argos_interface interfaces[];
};

static void argos_apply(struct argos *argos)
{
	u32 freq[ARGOS_MAX_CLUSTERS] = {}, memory = 0;
	int i;

	for (i = 0; i < argos->num_interfaces; i++) {
		struct argos_interface *intf = &argos->interfaces[i];
		struct argos_level *level;

		if (intf->level < 0)
			continue;
		level = &intf->levels[intf->level];
		freq[0] = max(freq[0], level->little_min);
		freq[1] = max(freq[1], level->big_min);
		memory = max(memory, level->memory);
	}

	for (i = 0; i < argos->num_clusters; i++)
		freq_qos_update_request(&argos->min_freq[i], freq[i]);
	icc_set_bw(argos->memory, 0, MBps_to_icc(memory * ARGOS_BUS_WIDTH));
}

static void argos_set_speed(struct argos *argos, struct argos_interface *intf, u32 speed)
{
	int level = -1;

	while (level + 1 < intf->num_levels && speed >= intf->levels[level + 1].speed)
		level++;

	mutex_lock(&argos->lock);
	if (level != intf->level) {
		dev_dbg(argos->dev, "%s: %u Mbit/s, level %d\n", intf->label, speed, level);
		intf->level = level;
		argos_apply(argos);
	}
	mutex_unlock(&argos->lock);
}

static ssize_t argos_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct argos *argos = container_of(file->private_data, struct argos, misc);
	u32 value, type;
	int ret;

	/* always text, also when it is as long as a number: "0x02" */
	ret = kstrtou32_from_user(buf, count, 16, &value);
	if (ret)
		return ret;

	/* the interfaces are counted from one */
	type = FIELD_GET(ARGOS_TYPE, value);
	if (!type || type > argos->num_interfaces)
		return -EINVAL;
	argos_set_speed(argos, &argos->interfaces[type - 1], FIELD_GET(ARGOS_SPEED, value));

	return count;
}

static const struct file_operations argos_fops = {
	.owner = THIS_MODULE,
	.write = argos_write,
	.llseek = noop_llseek,
};

static int argos_parse(struct argos *argos, struct argos_interface *intf, struct device_node *np)
{
	const int columns = sizeof(struct argos_level) / sizeof(u32);
	int ret, num;

	ret = of_property_read_string(np, "net_boost,label", &intf->label);
	if (ret)
		return ret;

	num = of_property_count_u32_elems(np, "net_boost,table");
	if (num <= 0 || num % columns)
		return -EINVAL;
	intf->levels = devm_kcalloc(argos->dev, num, sizeof(u32), GFP_KERNEL);
	if (!intf->levels)
		return -ENOMEM;
	ret = of_property_read_u32_array(np, "net_boost,table", (u32 *)intf->levels, num);
	if (ret)
		return ret;

	/* a table that starts at zero means that there is nothing to do */
	intf->num_levels = intf->levels[0].speed ? num / columns : 0;
	intf->level = -1;

	return 0;
}

static void argos_release_clusters(void *data)
{
	struct argos *argos = data;

	while (argos->num_clusters--) {
		freq_qos_remove_request(&argos->min_freq[argos->num_clusters]);
		cpufreq_cpu_put(argos->policy[argos->num_clusters]);
	}
}

static int argos_get_clusters(struct argos *argos)
{
	int cpu = 0, ret;

	ret = devm_add_action(argos->dev, argos_release_clusters, argos);
	if (ret)
		return ret;

	while (cpu < nr_cpu_ids && argos->num_clusters < ARGOS_MAX_CLUSTERS) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);

		if (!policy)
			return dev_err_probe(argos->dev, -EPROBE_DEFER,
					     "no frequencies for processor %d yet\n", cpu);

		ret = freq_qos_add_request(&policy->constraints,
					   &argos->min_freq[argos->num_clusters],
					   FREQ_QOS_MIN, FREQ_QOS_MIN_DEFAULT_VALUE);
		if (ret < 0) {
			cpufreq_cpu_put(policy);
			return ret;
		}
		cpu = cpumask_last(policy->related_cpus) + 1;
		argos->policy[argos->num_clusters++] = policy;
	}

	return 0;
}

static int argos_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *child;
	struct argos *argos;
	int ret;

	argos = devm_kzalloc(dev, struct_size(argos, interfaces, of_get_child_count(dev->of_node)),
			     GFP_KERNEL);
	if (!argos)
		return -ENOMEM;
	argos->dev = dev;
	mutex_init(&argos->lock);

	for_each_child_of_node(dev->of_node, child) {
		ret = argos_parse(argos, &argos->interfaces[argos->num_interfaces++], child);
		if (ret) {
			of_node_put(child);
			return dev_err_probe(dev, ret, "bad table\n");
		}
	}

	argos->memory = devm_of_icc_get(dev, NULL);
	if (IS_ERR(argos->memory))
		return dev_err_probe(dev, PTR_ERR(argos->memory), "no path to the memory\n");

	ret = argos_get_clusters(argos);
	if (ret)
		return ret;

	argos->misc.minor = MISC_DYNAMIC_MINOR;
	argos->misc.name = "network_throughput";
	argos->misc.fops = &argos_fops;
	argos->misc.parent = dev;
	platform_set_drvdata(pdev, argos);

	return misc_register(&argos->misc);
}

static void argos_remove(struct platform_device *pdev)
{
	struct argos *argos = platform_get_drvdata(pdev);

	misc_deregister(&argos->misc);
}

static const struct of_device_id argos_of_match[] = {
	{ .compatible = "samsung,argos" },
	{ }
};
MODULE_DEVICE_TABLE(of, argos_of_match);

static struct platform_driver argos_driver = {
	.probe = argos_probe,
	.remove_new = argos_remove,
	.driver = {
		.name = "sec-argos",
		.of_match_table = argos_of_match,
	},
};
module_platform_driver(argos_driver);

MODULE_DESCRIPTION("Processor speed for fast wifi on Samsung phones");
MODULE_LICENSE("GPL");
