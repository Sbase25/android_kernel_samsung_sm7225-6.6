// SPDX-License-Identifier: GPL-2.0-only
/*
 * STMicroelectronics FTS5CU56A touch controller, as used in the Samsung
 * Galaxy A52 5G.
 *
 * The protocol follows the GPL vendor driver that Samsung released for
 * SM-A526B (drivers/input/touchscreen/stm/fts5cu56a).
 */

#include <drm/drm_panel.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/sec_class.h>
#include <linux/timekeeping.h>

#define FTS5_MAX_FINGERS		10
#define FTS5_MAX_EVENTS			32
#define FTS5_EVENT_SIZE			16

#define FTS5_CMD_CALIBRATE		0x13
#define FTS5_CMD_READ_ID		0x22
#define FTS5_CMD_TOUCH_TYPE		0x30
#define FTS5_CMD_POWER_MODE		0x31
#define FTS5_CMD_WAKEUP_GESTURE		0x39
#define FTS5_CMD_SENSOR_MERGE		0x3b
#define FTS5_CMD_READ_ONE_EVENT		0x60
#define FTS5_CMD_READ_ALL_EVENTS	0x61
#define FTS5_CMD_CLEAR_EVENTS		0x62
#define FTS5_CMD_PANEL_SYNC		0x9b
#define FTS5_CMD_SCAN_MODE		0xa0
#define FTS5_CMD_SPONGE_WRITE		0xaa
#define FTS5_CMD_SPONGE_NOTIFY		0xc0
#define FTS5_CMD_FUNCTION		0xc1
#define FTS5_CMD_REGISTER		0xfa

#define FTS5_ID0			0x48
#define FTS5_ID1			0x36

/* Reports a finger, a palm and touches with a wet screen */
#define FTS5_TOUCH_TYPE_DEFAULT		(BIT(0) | BIT(5) | BIT(6))
#define FTS5_TOUCH_TYPE_GLOVE		BIT(3)

#define FTS5_FUNCTION_GAME_MODE		0x11

/* Memory of the gesture library ("sponge") that runs in the controller */
#define FTS5_SPONGE_GESTURES		0x00
#define FTS5_SPONGE_TIME		0x10
#define FTS5_SPONGE_FAST_PRESS		0x14
#define FTS5_SPONGE_SENSOR_AREA		0x4b

#define FTS5_GESTURE_AOD		BIT(2)
#define FTS5_GESTURE_SINGLE_TAP		BIT(3)
#define FTS5_GESTURE_SENSOR		BIT(4)
#define FTS5_GESTURE_DOUBLE_TAP		BIT(5)

/* Byte 0 of an event */
#define FTS5_EVENT_ID			GENMASK(1, 0)
#define FTS5_EVENT_COORDINATE		0
#define FTS5_EVENT_STATUS		1
#define FTS5_EVENT_GESTURE		2
#define FTS5_COORD_SLOT			GENMASK(5, 2)
#define FTS5_COORD_ACTION		GENMASK(7, 6)
#define FTS5_ACTION_PRESS		1
#define FTS5_ACTION_MOVE		2
#define FTS5_ACTION_RELEASE		3
#define FTS5_STATUS_TYPE		GENMASK(5, 2)
#define FTS5_STATUS_ERROR		1
#define FTS5_STATUS_INFO		2

/* Byte 1 of a status event */
#define FTS5_ERROR_QUEUE_FULL		1
#define FTS5_ERROR_ESD			2
#define FTS5_INFO_READY			0

/* Gesture events: type in byte 0, detail in byte 1, position in bytes 2 to 4 */
#define FTS5_GESTURE_TYPE		GENMASK(5, 2)
#define FTS5_GESTURE_FEATURE		GENMASK(7, 6)
#define FTS5_FEATURE_SAMSUNG		1
#define FTS5_GESTURE_TYPE_DOUBLE_TAP	1
#define FTS5_GESTURE_TYPE_PRESS		3
#define FTS5_GESTURE_TYPE_SINGLE_TAP	4
#define FTS5_DOUBLE_TAP_AOD		0
#define FTS5_DOUBLE_TAP_WAKEUP		1
#define FTS5_PRESS_LONG			0
#define FTS5_PRESS_NORMAL		1
#define FTS5_PRESS_RELEASE		2
#define FTS5_PRESS_OUT			3

/* What Android reads from scrub_pos, and the key that announces it */
#define FTS5_SCRUB_SINGLE_TAP		8
#define FTS5_SCRUB_AOD_DOUBLE_TAP	11
#define FTS5_SCRUB_SENSOR		15
#define FTS5_SCRUB_SENSOR_RELEASE	16
#define FTS5_SCRUB_SENSOR_OUT		17
#define FTS5_KEY_GESTURE		0x1c7

/* Whole byte 0 of the answers to a command */
#define FTS5_REPORT_ECHO		0x43
#define FTS5_REPORT_ERROR		0xf3

/* Bytes 6 and 7 */
#define FTS5_COORD_TYPE_HIGH		GENMASK(7, 6)
#define FTS5_COORD_TYPE_LOW		GENMASK(7, 6)
#define FTS5_EVENTS_LEFT		GENMASK(4, 0)

enum fts5_touch_type {
	FTS5_TYPE_NORMAL = 0,
	FTS5_TYPE_GLOVE = 3,
	FTS5_TYPE_PALM = 5,
	FTS5_TYPE_WET = 6,
};

struct fts5 {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator *avdd;
	struct regulator *dvdd;
	struct touchscreen_properties prop;
	struct drm_panel_follower follower;
	struct device *sec;
	struct mutex lock;		/* the state below and its commands */
	struct completion awake;	/* the bus works, no system sleep */
	bool running;
	bool dark;			/* running, but only for gestures */
	bool wake_armed, parked;	/* what suspend did with the interrupt */
	bool glove;
	bool game_mode;
	bool fast_press;
	u8 gestures;
	u16 sensor_area[4];
	int scrub[3];
	char result[48];
	const char *status;
	u8 events[FTS5_MAX_EVENTS * FTS5_EVENT_SIZE];
};

static int fts5_write(struct fts5 *ts, const u8 *buf, int len)
{
	int ret = i2c_master_send(ts->client, buf, len);

	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EIO;
}

static int fts5_read(struct fts5 *ts, u8 cmd, u8 *buf, int len)
{
	struct i2c_msg msgs[] = {
		{
			.addr = ts->client->addr,
			.len = 1,
			.buf = &cmd,
		}, {
			.addr = ts->client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret = i2c_transfer(ts->client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

/* Writes a command and waits until the controller repeats it */
static int fts5_command(struct fts5 *ts, const u8 *cmd, int len)
{
	u8 event[FTS5_EVENT_SIZE];
	int i, ret;

	ret = fts5_write(ts, cmd, len);
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = fts5_read(ts, FTS5_CMD_READ_ONE_EVENT, event, sizeof(event));
		if (ret)
			return ret;

		if (event[0] == FTS5_REPORT_ECHO && event[1] == 0x01 && event[2] == cmd[0])
			return 0;

		if (event[0] == FTS5_REPORT_ERROR)
			dev_warn(&ts->client->dev, "error %*ph after command %02x\n",
				 6, &event[1], cmd[0]);

		msleep(20);
	}

	return -ETIMEDOUT;
}

static int fts5_sponge_write(struct fts5 *ts, u16 addr, const void *data, int len)
{
	u8 cmd[3 + 8] = { FTS5_CMD_SPONGE_WRITE, addr >> 8, addr & 0xff };
	int ret;

	if (len > sizeof(cmd) - 3)
		return -EINVAL;

	memcpy(cmd + 3, data, len);
	ret = fts5_write(ts, cmd, 3 + len);
	if (ret)
		return ret;

	cmd[0] = FTS5_CMD_SPONGE_NOTIFY;

	return fts5_write(ts, cmd, 3);
}

static int fts5_set_touch_type(struct fts5 *ts)
{
	u8 cmd[] = { FTS5_CMD_TOUCH_TYPE, FTS5_TOUCH_TYPE_DEFAULT, 0x00 };

	if (ts->glove)
		cmd[1] |= FTS5_TOUCH_TYPE_GLOVE;

	return fts5_write(ts, cmd, sizeof(cmd));
}

/* Scans faster, Android calls it "high touch polling rate" */
static int fts5_set_game_mode(struct fts5 *ts)
{
	u8 cmd[] = { FTS5_CMD_FUNCTION, FTS5_FUNCTION_GAME_MODE, ts->game_mode };

	return fts5_write(ts, cmd, sizeof(cmd));
}

/* Tells the gesture library what to look for */
static int fts5_set_gestures(struct fts5 *ts)
{
	u8 merge[] = { FTS5_CMD_SENSOR_MERGE, !!(ts->gestures & FTS5_GESTURE_SENSOR) };
	u8 fast = ts->fast_press;
	__le16 area[4];
	int i, ret;

	ret = fts5_sponge_write(ts, FTS5_SPONGE_GESTURES, &ts->gestures, 1);
	if (ret)
		return ret;

	ret = fts5_sponge_write(ts, FTS5_SPONGE_FAST_PRESS, &fast, 1);
	if (ret)
		return ret;

	if (ts->sensor_area[2]) {
		for (i = 0; i < ARRAY_SIZE(area); i++)
			area[i] = cpu_to_le16(ts->sensor_area[i]);
		ret = fts5_sponge_write(ts, FTS5_SPONGE_SENSOR_AREA, area, sizeof(area));
		if (ret)
			return ret;
	}

	return fts5_write(ts, merge, sizeof(merge));
}

static int fts5_set_power_mode(struct fts5 *ts, bool dark)
{
	u8 mode[] = { FTS5_CMD_POWER_MODE, dark };
	u8 gesture[] = { FTS5_CMD_WAKEUP_GESTURE, 0x02 };
	u8 sync[] = { FTS5_CMD_PANEL_SYNC, 0x01 };
	__le32 now;
	int ret;

	ret = fts5_write(ts, mode, sizeof(mode));
	if (ret)
		return ret;
	usleep_range(5000, 6000);

	if (!dark)
		return fts5_write(ts, sync, sizeof(sync));

	ret = fts5_write(ts, gesture, sizeof(gesture));
	if (ret)
		return ret;

	now = cpu_to_le32(ktime_get_real_seconds());
	ret = fts5_sponge_write(ts, FTS5_SPONGE_TIME, &now, sizeof(now));
	if (ret)
		return ret;

	return fts5_sponge_write(ts, FTS5_SPONGE_GESTURES, &ts->gestures, 1);
}

static int fts5_reset(struct fts5 *ts)
{
	static const u8 reset[] = { FTS5_CMD_REGISTER, 0x20, 0x00, 0x00, 0x24, 0x81 };
	u8 event[FTS5_EVENT_SIZE];
	int i, ret;

	ret = fts5_write(ts, reset, sizeof(reset));
	if (ret)
		return ret;

	for (i = 0; i < 50; i++) {
		msleep(20);

		ret = fts5_read(ts, FTS5_CMD_READ_ONE_EVENT, event, sizeof(event));
		if (ret)
			continue;

		if (FIELD_GET(FTS5_EVENT_ID, event[0]) == FTS5_EVENT_STATUS &&
		    FIELD_GET(FTS5_STATUS_TYPE, event[0]) == FTS5_STATUS_INFO &&
		    event[1] == FTS5_INFO_READY)
			return 0;

		if (event[0] == FTS5_REPORT_ERROR)
			dev_warn(&ts->client->dev, "error %*ph after reset\n", 6, &event[1]);
	}

	return ret ?: -ETIMEDOUT;
}

static int fts5_start(struct fts5 *ts)
{
	static const u8 calibrate[] = { FTS5_CMD_CALIBRATE };
	static const u8 clear[] = { FTS5_CMD_CLEAR_EVENTS };
	static const u8 scan_on[] = { FTS5_CMD_SCAN_MODE, 0x00, 0x01 };
	struct device *dev = &ts->client->dev;
	u8 id[5];
	int ret;

	if (ts->running)
		return 0;

	ret = regulator_enable(ts->avdd);
	if (ret)
		return ret;
	usleep_range(1000, 1500);

	ret = regulator_enable(ts->dvdd);
	if (ret)
		goto err_avdd;
	msleep(25);

	ret = fts5_reset(ts);
	if (ret) {
		dev_err(dev, "no answer after reset: %d\n", ret);
		goto err_dvdd;
	}

	ret = fts5_read(ts, FTS5_CMD_READ_ID, id, sizeof(id));
	if (ret)
		goto err_dvdd;
	if (id[2] != FTS5_ID0 || id[3] != FTS5_ID1) {
		dev_err(dev, "unknown chip %*ph\n", (int)sizeof(id), id);
		ret = -ENODEV;
		goto err_dvdd;
	}

	ret = fts5_set_touch_type(ts);
	if (ret)
		goto err_dvdd;
	msleep(10);

	ret = fts5_command(ts, calibrate, sizeof(calibrate));
	if (ret)
		dev_warn(dev, "calibration failed: %d\n", ret);

	ret = fts5_command(ts, clear, sizeof(clear));
	if (ret)
		dev_warn(dev, "clearing the events failed: %d\n", ret);

	ret = fts5_command(ts, scan_on, sizeof(scan_on));
	if (ret) {
		dev_err(dev, "failed to start scanning: %d\n", ret);
		goto err_dvdd;
	}

	ret = fts5_set_gestures(ts);
	if (ret)
		dev_warn(dev, "failed to set the gestures: %d\n", ret);

	if (ts->game_mode) {
		ret = fts5_set_game_mode(ts);
		if (ret)
			dev_warn(dev, "failed to set the scan rate: %d\n", ret);
	}

	ts->running = true;
	ts->dark = false;
	enable_irq(ts->client->irq);

	return 0;

err_dvdd:
	regulator_disable(ts->dvdd);
err_avdd:
	regulator_disable(ts->avdd);
	return ret;
}

static void fts5_release_all(struct fts5 *ts)
{
	int i;

	for (i = 0; i < FTS5_MAX_FINGERS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void fts5_stop(struct fts5 *ts)
{
	if (!ts->running)
		return;

	disable_irq(ts->client->irq);
	ts->running = false;
	ts->dark = false;
	fts5_release_all(ts);

	regulator_disable(ts->dvdd);
	regulator_disable(ts->avdd);
}

static void fts5_handle_coordinate(struct fts5 *ts, const u8 *event)
{
	unsigned int slot = FIELD_GET(FTS5_COORD_SLOT, event[0]);
	unsigned int action = FIELD_GET(FTS5_COORD_ACTION, event[0]);
	unsigned int type = FIELD_GET(FTS5_COORD_TYPE_HIGH, event[6]) << 2 |
			    FIELD_GET(FTS5_COORD_TYPE_LOW, event[7]);

	if (slot >= FTS5_MAX_FINGERS)
		return;

	if (type != FTS5_TYPE_NORMAL && type != FTS5_TYPE_GLOVE &&
	    type != FTS5_TYPE_PALM && type != FTS5_TYPE_WET)
		return;

	input_mt_slot(ts->input, slot);

	switch (action) {
	case FTS5_ACTION_PRESS:
	case FTS5_ACTION_MOVE:
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop,
				       event[1] << 4 | event[3] >> 4,
				       event[2] << 4 | (event[3] & 0xf), true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, event[4]);
		input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, event[5]);
		break;
	case FTS5_ACTION_RELEASE:
		input_mt_report_slot_inactive(ts->input);
		break;
	}
}

static void fts5_handle_status(struct fts5 *ts, const u8 *event)
{
	if (FIELD_GET(FTS5_STATUS_TYPE, event[0]) != FTS5_STATUS_ERROR)
		return;

	switch (event[1]) {
	case FTS5_ERROR_QUEUE_FULL:
		dev_warn(&ts->client->dev, "event queue is full\n");
		fts5_release_all(ts);
		break;
	case FTS5_ERROR_ESD:
		dev_err(&ts->client->dev, "electrostatic discharge detected\n");
		break;
	}
}

static void fts5_report_key(struct fts5 *ts, unsigned int key)
{
	input_report_key(ts->input, key, 1);
	input_sync(ts->input);
	input_report_key(ts->input, key, 0);
	input_sync(ts->input);
}

static void fts5_handle_gesture(struct fts5 *ts, const u8 *event)
{
	int scrub = 0;

	if (FIELD_GET(FTS5_GESTURE_FEATURE, event[0]) != FTS5_FEATURE_SAMSUNG)
		return;

	switch (FIELD_GET(FTS5_GESTURE_TYPE, event[0])) {
	case FTS5_GESTURE_TYPE_DOUBLE_TAP:
		if (event[1] == FTS5_DOUBLE_TAP_WAKEUP)
			fts5_report_key(ts, KEY_WAKEUP);
		else if (event[1] == FTS5_DOUBLE_TAP_AOD)
			scrub = FTS5_SCRUB_AOD_DOUBLE_TAP;
		break;
	case FTS5_GESTURE_TYPE_SINGLE_TAP:
		scrub = FTS5_SCRUB_SINGLE_TAP;
		break;
	case FTS5_GESTURE_TYPE_PRESS:
		if (event[1] == FTS5_PRESS_LONG || event[1] == FTS5_PRESS_NORMAL)
			scrub = FTS5_SCRUB_SENSOR;
		else if (event[1] == FTS5_PRESS_RELEASE)
			scrub = FTS5_SCRUB_SENSOR_RELEASE;
		else if (event[1] == FTS5_PRESS_OUT)
			scrub = FTS5_SCRUB_SENSOR_OUT;
		break;
	}

	if (!scrub)
		return;

	ts->scrub[0] = scrub;
	ts->scrub[1] = event[2] << 4 | event[4] >> 4;
	ts->scrub[2] = event[3] << 4 | (event[4] & 0xf);
	fts5_report_key(ts, FTS5_KEY_GESTURE);
	if (ts->sec)
		sysfs_notify(&ts->sec->kobj, NULL, "scrub_pos");
}

static irqreturn_t fts5_irq(int irq, void *data)
{
	struct fts5 *ts = data;
	unsigned int i, left;

	/* A gesture that ends the system sleep arrives before the bus is back */
	if (!completion_done(&ts->awake)) {
		pm_wakeup_dev_event(&ts->client->dev, 500, true);
		if (!wait_for_completion_timeout(&ts->awake, msecs_to_jiffies(500)))
			return IRQ_HANDLED;
	}

	if (fts5_read(ts, FTS5_CMD_READ_ONE_EVENT, ts->events, FTS5_EVENT_SIZE))
		return IRQ_HANDLED;

	left = min_t(unsigned int, FIELD_GET(FTS5_EVENTS_LEFT, ts->events[7]),
		     FTS5_MAX_EVENTS - 1);
	if (left && fts5_read(ts, FTS5_CMD_READ_ALL_EVENTS,
			      ts->events + FTS5_EVENT_SIZE, left * FTS5_EVENT_SIZE))
		left = 0;

	for (i = 0; i <= left; i++) {
		const u8 *event = ts->events + i * FTS5_EVENT_SIZE;

		switch (FIELD_GET(FTS5_EVENT_ID, event[0])) {
		case FTS5_EVENT_COORDINATE:
			fts5_handle_coordinate(ts, event);
			break;
		case FTS5_EVENT_STATUS:
			fts5_handle_status(ts, event);
			break;
		case FTS5_EVENT_GESTURE:
			fts5_handle_gesture(ts, event);
			break;
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static int fts5_panel_prepared(struct drm_panel_follower *follower)
{
	struct fts5 *ts = container_of(follower, struct fts5, follower);
	int ret = 0;

	mutex_lock(&ts->lock);
	if (ts->dark) {
		ret = fts5_set_power_mode(ts, false);
		if (ret)
			fts5_stop(ts);
		ts->dark = false;
	}
	if (!ts->running)
		ret = fts5_start(ts);
	mutex_unlock(&ts->lock);

	return ret;
}

static int fts5_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct fts5 *ts = container_of(follower, struct fts5, follower);

	mutex_lock(&ts->lock);
	if (ts->running && ts->gestures && !fts5_set_power_mode(ts, true))
		ts->dark = true;
	else
		fts5_stop(ts);
	mutex_unlock(&ts->lock);

	if (ts->dark) {
		synchronize_irq(ts->client->irq);
		fts5_release_all(ts);
	}

	return 0;
}

static const struct drm_panel_follower_funcs fts5_follower_funcs = {
	.panel_prepared = fts5_panel_prepared,
	.panel_unpreparing = fts5_panel_unpreparing,
};

static void fts5_stop_action(void *data)
{
	fts5_stop(data);
}

/*
 * Samsung's command files. Android writes "name,number,..." to cmd and may
 * read the answer from cmd_result.
 */
static const char * const fts5_commands[] = {
	"aod_enable", "aot_enable", "fod_enable", "glove_mode", "set_fod_rect",
	"set_game_mode", "singletap_enable",
};

static ssize_t cmd_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct fts5 *ts = dev_get_drvdata(dev);
	int arg[4] = {}, i, n, ret = 0;
	char line[48], name[24];
	u8 bit = 0;

	if (count >= sizeof(line))
		return -EINVAL;
	strscpy(line, buf, sizeof(line));
	strim(line);

	n = sscanf(line, "%23[^,],%d,%d,%d,%d", name, &arg[0], &arg[1], &arg[2], &arg[3]);
	if (n < 1)
		return -EINVAL;
	i = match_string(fts5_commands, ARRAY_SIZE(fts5_commands), name);

	mutex_lock(&ts->lock);
	switch (i) {
	case 0:
		bit = FTS5_GESTURE_AOD;
		break;
	case 1:
		bit = FTS5_GESTURE_DOUBLE_TAP;
		break;
	case 2:
		bit = FTS5_GESTURE_SENSOR;
		ts->fast_press = arg[1];
		break;
	case 3:
		ts->glove = arg[0];
		if (ts->running)
			ret = fts5_set_touch_type(ts);
		break;
	case 4:
		for (n = 0; n < ARRAY_SIZE(arg); n++)
			ts->sensor_area[n] = clamp(arg[n], 0, 4095);
		break;
	case 5:
		ts->game_mode = arg[0];
		if (ts->running)
			ret = fts5_set_game_mode(ts);
		break;
	case 6:
		bit = FTS5_GESTURE_SINGLE_TAP;
		break;
	}

	if (arg[0])
		ts->gestures |= bit;
	else
		ts->gestures &= ~bit;
	if ((bit || i == 4) && ts->running)
		ret = fts5_set_gestures(ts);

	ts->status = i < 0 ? "NOT_APPLICABLE" : ret ? "FAIL" : "OK";
	snprintf(ts->result, sizeof(ts->result), "%.32s:%s", line,
		 i < 0 ? "NA" : ret ? "NG" : "OK");
	mutex_unlock(&ts->lock);

	return count;
}
static DEVICE_ATTR_WO(cmd);

static ssize_t cmd_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts5 *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", ts->status);
}
static DEVICE_ATTR_RO(cmd_status);

static ssize_t cmd_result_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts5 *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	ts->status = "WAITING";
	len = sysfs_emit(buf, "%s\n", ts->result);
	mutex_unlock(&ts->lock);

	return len;
}
static DEVICE_ATTR_RO(cmd_result);

static ssize_t cmd_list_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	ssize_t len = sysfs_emit(buf, "++factory command list++\n");
	int i;

	for (i = 0; i < ARRAY_SIZE(fts5_commands); i++)
		len += sysfs_emit_at(buf, len, "%s\n", fts5_commands[i]);

	return len;
}
static DEVICE_ATTR_RO(cmd_list);

static ssize_t scrub_pos_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts5 *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d %d %d", ts->scrub[0], ts->scrub[1], ts->scrub[2]);
}
static DEVICE_ATTR_RO(scrub_pos);

static struct attribute *fts5_sec_attrs[] = {
	&dev_attr_cmd.attr,
	&dev_attr_cmd_status.attr,
	&dev_attr_cmd_result.attr,
	&dev_attr_cmd_list.attr,
	&dev_attr_scrub_pos.attr,
	NULL
};
ATTRIBUTE_GROUPS(fts5_sec);

static void fts5_remove_sec(void *data)
{
	device_unregister(data);
}

static int fts5_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct fts5 *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	ts->status = "WAITING";
	mutex_init(&ts->lock);
	init_completion(&ts->awake);
	complete_all(&ts->awake);
	i2c_set_clientdata(client, ts);

	ts->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ts->avdd))
		return dev_err_probe(dev, PTR_ERR(ts->avdd), "failed to get avdd\n");

	ts->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(ts->dvdd))
		return dev_err_probe(dev, PTR_ERR(ts->dvdd), "failed to get dvdd\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	/* Android has a configuration file for a device of this name */
	ts->input->name = "sec_touchscreen";
	ts->input->phys = "input/ts";
	ts->input->id.bustype = BUS_I2C;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 4095, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 4095, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_capability(ts->input, EV_KEY, KEY_WAKEUP);
	input_set_capability(ts->input, EV_KEY, FTS5_KEY_GESTURE);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ret = input_mt_init_slots(ts->input, FTS5_MAX_FINGERS, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, fts5_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "fts5cu56a", ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	ret = devm_add_action_or_reset(dev, fts5_stop_action, ts);
	if (ret)
		return ret;

	ts->sec = sec_device_create(ts, "tsp", fts5_sec_groups);
	if (IS_ERR(ts->sec))
		return dev_err_probe(dev, PTR_ERR(ts->sec), "failed to add the command files\n");
	ret = devm_add_action_or_reset(dev, fts5_remove_sec, ts->sec);
	if (ret)
		return ret;

	device_init_wakeup(dev, true);

	if (drm_is_panel_follower(dev)) {
		ts->follower.funcs = &fts5_follower_funcs;
		return devm_drm_panel_add_follower(dev, &ts->follower);
	}

	return fts5_start(ts);
}

static int fts5_suspend(struct device *dev)
{
	struct fts5 *ts = dev_get_drvdata(dev);

	mutex_lock(&ts->lock);
	reinit_completion(&ts->awake);
	ts->wake_armed = ts->dark && device_may_wakeup(dev);
	ts->parked = ts->running && !ts->wake_armed;
	if (ts->wake_armed)
		enable_irq_wake(ts->client->irq);
	if (ts->parked)
		disable_irq(ts->client->irq);
	mutex_unlock(&ts->lock);

	return 0;
}

static int fts5_resume(struct device *dev)
{
	struct fts5 *ts = dev_get_drvdata(dev);

	complete_all(&ts->awake);
	mutex_lock(&ts->lock);
	if (ts->wake_armed)
		disable_irq_wake(ts->client->irq);
	if (ts->parked)
		enable_irq(ts->client->irq);
	ts->wake_armed = false;
	ts->parked = false;
	mutex_unlock(&ts->lock);

	return 0;
}
static DEFINE_SIMPLE_DEV_PM_OPS(fts5_pm_ops, fts5_suspend, fts5_resume);

static const struct of_device_id fts5_of_match[] = {
	{ .compatible = "st,fts5cu56a" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, fts5_of_match);

static struct i2c_driver fts5_driver = {
	.driver = {
		.name = "fts5cu56a",
		.of_match_table = fts5_of_match,
		.pm = pm_sleep_ptr(&fts5_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = fts5_probe,
};
module_i2c_driver(fts5_driver);

MODULE_DESCRIPTION("STMicroelectronics FTS5CU56A touch controller driver");
MODULE_LICENSE("GPL");
