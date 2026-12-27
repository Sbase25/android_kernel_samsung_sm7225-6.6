// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung phones keep the kernel log in a fixed piece of memory which survives
 * a reset and to which the bootloader adds its own log. The vendor kernel shows
 * it as /proc/last_kmsg. Write our console there as well.
 *
 * A second piece of memory tells whether the previous run of this kernel ended
 * without a regular restart.
 */
#include <linux/console.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <linux/soc/qcom/a52_lastkmsg.h>

#define SEC_LOG_MAGIC	0x4d474f4c	/* "LOGM" */
#define START_MARK	"=== a52 mainline kernel start ==="
#define REQUEST_MARK	"reboot, recovery66"
#define RUN_MAGIC	0xa52c66e5

struct sec_log_buf {
	u32 boot_cnt;
	u32 magic;
	u32 idx;
	u32 prev_idx;
	char buf[];
};

static struct sec_log_buf *slog;
static size_t slog_size;
static u32 *run_mark;
static size_t run_words;
static bool prev_boot_died;

bool a52_prev_boot_died(void)
{
	return prev_boot_died;
}

static void a52_slog_write(const char *s, size_t count)
{
	while (count) {
		size_t pos = slog->idx % slog_size;
		size_t n = min(count, slog_size - pos);

		memcpy(&slog->buf[pos], s, n);
		slog->idx += n;
		s += n;
		count -= n;
	}
	wmb(); /* write-combined memory: get it out before we may hang */
}

static void a52_console_write(struct console *con, const char *s, unsigned int count)
{
	a52_slog_write(s, count);
}

static struct console a52_console = {
	.name	= "a52log",
	.write	= a52_console_write,
	.flags	= CON_PRINTBUFFER | CON_ENABLED | CON_ANYTIME,
	.index	= -1,
};

/*
 * A page that says "this kernel is running". A regular restart clears it, a
 * watchdog bite does not. Some bits flip while the memory is not refreshed.
 */
static bool __init a52_mark_present(void)
{
	size_t i, good = 0;

	for (i = 0; i < run_words; i++)
		if (hweight32(run_mark[i] ^ RUN_MAGIC) <= 6)
			good++;

	return good > run_words * 3 / 4;
}

static void a52_mark_write(u32 val)
{
	size_t i;

	for (i = 0; i < run_words; i++)
		run_mark[i] = val;
	wmb(); /* write-combined memory: get it out before the reset */
}

static int a52_mark_clear(struct notifier_block *nb, unsigned long action, void *data)
{
	a52_mark_write(0);

	return NOTIFY_DONE;
}

static struct notifier_block a52_mark_nb = {
	.notifier_call = a52_mark_clear,
	.priority = 255,
};

static void __init a52_mark_init(struct device_node *np)
{
	struct resource res;

	if (of_address_to_resource(np, 1, &res))
		return;

	run_mark = memremap(res.start, resource_size(&res), MEMREMAP_WC);
	if (!run_mark)
		return;
	run_words = resource_size(&res) / sizeof(*run_mark);

	prev_boot_died = a52_mark_present();
	pr_info("a52log: run mark %s\n", prev_boot_died ? "set: previous run died" : "clear");
	a52_mark_write(RUN_MAGIC);
	register_restart_handler(&a52_mark_nb);
}

static long __init last_match(const char *hay, long len, const char *needle)
{
	long n = strlen(needle), i;

	for (i = len - n; i >= 0; i--)
		if (hay[i] == needle[0] && !memcmp(hay + i, needle, n))
			return i;

	return -1;
}

static void __init a52_check_previous(void)
{
	size_t head = 0, len = min_t(size_t, slog->idx, slog_size);
	long start, request;
	char *copy;

	copy = vmalloc(slog_size);
	if (!copy)
		return;

	if (slog->idx > slog_size)
		head = slog->idx % slog_size;
	memcpy(copy, &slog->buf[head], len - head);
	memcpy(copy + len - head, slog->buf, head);

	start = last_match(copy, len, START_MARK);
	request = last_match(copy, len, REQUEST_MARK);
	pr_info("a52log: %zu bytes of old log, start mark %ld, request %ld\n",
		len, start, request);
	vfree(copy);
}

static int __init a52_lastkmsg_init(void)
{
	struct device_node *np;
	struct resource res;

	np = of_find_compatible_node(NULL, NULL, "samsung,last-kmsg");
	if (!np)
		return 0;
	a52_mark_init(np);
	if (of_address_to_resource(np, 0, &res)) {
		of_node_put(np);
		return 0;
	}
	of_node_put(np);

	slog = memremap(res.start, resource_size(&res), MEMREMAP_WC);
	if (!slog)
		return 0;
	slog_size = resource_size(&res) - sizeof(*slog);

	if (slog->magic != SEC_LOG_MAGIC) {
		slog->magic = SEC_LOG_MAGIC;
		slog->idx = 0;
		slog->prev_idx = 0;
	}

	a52_check_previous();
	a52_slog_write("\n" START_MARK "\n", strlen(START_MARK) + 2);
	register_console(&a52_console);

	return 0;
}
console_initcall(a52_lastkmsg_init);
