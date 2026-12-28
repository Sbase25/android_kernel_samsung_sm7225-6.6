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
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#define FTS5_MAX_FINGERS		10
#define FTS5_MAX_EVENTS			32
#define FTS5_EVENT_SIZE			16

#define FTS5_CMD_CALIBRATE		0x13
#define FTS5_CMD_READ_ID		0x22
#define FTS5_CMD_TOUCH_TYPE		0x30
#define FTS5_CMD_READ_ONE_EVENT		0x60
#define FTS5_CMD_READ_ALL_EVENTS	0x61
#define FTS5_CMD_CLEAR_EVENTS		0x62
#define FTS5_CMD_SCAN_MODE		0xa0
#define FTS5_CMD_REGISTER		0xfa

#define FTS5_ID0			0x48
#define FTS5_ID1			0x36

/* Reports a finger, a palm and touches with a wet screen */
#define FTS5_TOUCH_TYPE_DEFAULT		(BIT(0) | BIT(5) | BIT(6))

/* Byte 0 of an event */
#define FTS5_EVENT_ID			GENMASK(1, 0)
#define FTS5_EVENT_COORDINATE		0
#define FTS5_EVENT_STATUS		1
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
	bool running;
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
	static const u8 touch_type[] = { FTS5_CMD_TOUCH_TYPE, FTS5_TOUCH_TYPE_DEFAULT, 0x00 };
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

	ret = fts5_write(ts, touch_type, sizeof(touch_type));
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

	ts->running = true;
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

static irqreturn_t fts5_irq(int irq, void *data)
{
	struct fts5 *ts = data;
	unsigned int i, left;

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
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static int fts5_panel_prepared(struct drm_panel_follower *follower)
{
	return fts5_start(container_of(follower, struct fts5, follower));
}

static int fts5_panel_unpreparing(struct drm_panel_follower *follower)
{
	fts5_stop(container_of(follower, struct fts5, follower));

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

static int fts5_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct fts5 *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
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

	if (drm_is_panel_follower(dev)) {
		ts->follower.funcs = &fts5_follower_funcs;
		return devm_drm_panel_add_follower(dev, &ts->follower);
	}

	return fts5_start(ts);
}

static const struct of_device_id fts5_of_match[] = {
	{ .compatible = "st,fts5cu56a" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, fts5_of_match);

static struct i2c_driver fts5_driver = {
	.driver = {
		.name = "fts5cu56a",
		.of_match_table = fts5_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = fts5_probe,
};
module_i2c_driver(fts5_driver);

MODULE_DESCRIPTION("STMicroelectronics FTS5CU56A touch controller driver");
MODULE_LICENSE("GPL");
