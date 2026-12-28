// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5714: battery charger, fuel gauge and charger detection
 *
 * The chip answers on three addresses of the same i2c bus: the charger at 0x49,
 * the fuel gauge at 0x71 and the detection of what is plugged in at 0x25.
 *
 * The boot loader leaves the charger in a safe state (500 mA, 4.38 V, stop when
 * full). This driver never goes beyond the limits the manufacturer gives for
 * the 4500 mAh battery of the Galaxy A52 5G, and uses the full current only
 * when the thermistor of the battery can be read.
 *
 * Register layout taken from the Samsung driver for Linux 4.19,
 * Copyright (C) 2017 Samsung Electronics Co. Ltd.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regulator/driver.h>
#include <linux/workqueue.h>

/* Charger */
#define CHG_INT_SOURCE		0x00
#define CHG_INT1		0x01	/* five registers, cleared by reading */
#define CHG_INTMSK1		0x07	/* five registers, 1 = masked */
#define CHG_NUM_INT		5
#define CHG_STATUS1		0x0d
#define   ST1_VBUSPOK		BIT(0)
#define   ST1_VBUSOVP		BIT(2)
#define CHG_STATUS2		0x0e
#define   ST2_NOBAT		BIT(2)
#define   ST2_CHGON		BIT(3)
#define   ST2_TOPOFF		BIT(5)
#define   ST2_DONE		BIT(6)
#define   ST2_WDTMROFF		BIT(7)
#define CHG_STATUS3		0x0f
#define   ST3_OTGFAIL		BIT(2)
#define CHG_CNTL1		0x13
#define   CNTL1_ENQ4FET		BIT(3)	/* let current into the battery */
#define   CNTL1_AICLEN		BIT(6)	/* lower the input current when VBUS drops */
#define CHG_CNTL2		0x14
#define   CNTL2_MODE		GENMASK(3, 0)
#define   MODE_CHARGE		5
#define   MODE_OTG		7	/* 5 V for an accessory */
#define CHG_VBUSCNTL		0x15	/* 100 mA + n * 25 mA */
#define CHG_CHGCNTL2		0x18	/* 109.375 mA + (n - 7) * 15.625 mA */
#define CHG_CHGCNTL4		0x1a	/* float voltage and automatic stop */
#define   CHGCNTL4_AUTOSTOP	BIT(6)
#define CHG_BSTCNTL1		0x23
#define   BST_5100MV		6
#define   BST_900MA		(1 << 6)
#define CHG_WDTCNTL		0x22
#define   WDT_EN		BIT(0)
#define   WDT_TIME_90S		(2 << 1)
#define   WDT_TIME_MASK		GENMASK(2, 1)
#define   WDT_KICK		BIT(3)
#define   WDT_CLEAR		BIT(6)

/* Fuel gauge, 16-bit registers */
#define FG_SYSTEM_STATUS	0x10
#define   FG_TABLE_LOADED	BIT(12)
#define FG_AUX_STAT		0x22
#define   AUX_CURRENT_X25	BIT(10)
#define FG_SRAM_RADDR		0x8c
#define FG_SRAM_RDATA		0x8d
#define SRAM_SOC		0x00
#define SRAM_VBAT		0x03
#define SRAM_CURRENT		0x05
#define SRAM_TEMPERATURE	0x07
#define SRAM_CURRENT_AVG	0x09
#define SRAM_AGING_RATE		0x46
#define SRAM_SOC_CYCLE		0x87

/* Detection of the plug */
#define MUIC_INT1		0x01	/* two registers, cleared by reading */
#define MUIC_INTMASK1		0x03	/* two registers, 1 = masked */
#define   MUIC_DCDTIMEOUT	BIT(0)
#define   MUIC_CHGTYPE		BIT(1)
#define   MUIC_DETACH		BIT(4)
#define MUIC_MANUAL_SW		0x06	/* 0 = by itself, once it knows the charger */
#define   MUIC_SW_MANUAL	BIT(7)
#define   MUIC_SW_USB		0x09	/* D- and D+ to the processor */
#define MUIC_DEVICETYPE1	0x07
#define   TYPE1_DCP		BIT(2)
#define   TYPE1_CDP		BIT(3)
#define   TYPE1_U200		BIT(4)
#define   TYPE1_AFC		BIT(5)
#define   TYPE1_QC20		BIT(6)

#define SAFE_CURRENT_MA		500
#define WARM_INPUT_MA		1200	/* while Android asks to stay cool */
#define WARM_CHARGE_MA		1000
#define HOT_CHARGER		550	/* next to the charger, in tenths of a degree */
#define HOT_CHARGER_OVER	480
#define HOT_INPUT_MA		1000
#define HOT_CHARGE_MA		1400
#define PD_INPUT_MA		1650	/* at 9 V */
#define PD_CHARGE_MA		2700
#define TYPEC_INPUT_MA		3000	/* at 5 V */
#define FLOAT_MAX_MV		4380
#define RECHARGE_UV		4310000
#define EMPTY_UV		3200000
#define DESIGN_UAH		4500000
#define TEMP_INVALID		INT_MIN

enum sm5714_plug { PLUG_NONE, PLUG_USB, PLUG_CDP, PLUG_ADAPTER };

/* What the battery may get, by its temperature in tenths of a degree */
static const struct sm5714_zone {
	int below, charge_ma, float_mv;
} zones[] = {
	{       0,    0, FLOAT_MAX_MV },	/* too cold */
	{      50,  437, FLOAT_MAX_MV },
	{     150, 1047, FLOAT_MAX_MV },
	{     420, 2700, FLOAT_MAX_MV },	/* normal */
	{     500, 1563, 4150 },
	{ INT_MAX,    0, 4150 },		/* too warm */
};
#define ZONE_NORMAL	3
#define ZONE_HYST	20

/* The highest voltage of the battery goes down as it gets older */
static const struct { int cycles, float_mv; } ageing[] = {
	{ 1000, 4270 }, { 700, 4320 }, { 400, 4340 }, { 300, 4360 },
};

struct sm5714 {
	struct device *dev;
	struct i2c_client *chg, *fg, *muic;
	struct iio_channel *bat_therm, *chg_therm;
	struct power_supply *battery, *usb, *ac;
	struct wakeup_source *ws;
	struct delayed_work work;
	struct mutex lock;		/* fuel gauge window and everything below */
	int irq;

	enum sm5714_plug plug;
	bool present, charging, restart;
	int zone, status, health;
	int input_ma, charge_ma;
	int soc;			/* tenths of a percent, as measured */
	int full_soc;			/* what was measured when last full */
	int capacity;			/* percent, as reported */
	int vbat_uv, temp, cycles;
	bool paused;			/* Android wants the phone to run on the plug */
	int cool_level;			/* 100 = no limit */
	bool hot;			/* the charger itself is too warm */

	struct power_supply *port;	/* what the Type-C driver knows */
	struct device_node *port_node;
	struct notifier_block port_nb;
	int port_mv, port_ma;
	struct regulator_dev *otg_rdev;
	bool otg;			/* VBUS is our own */
};

static int sm5714_sram(struct sm5714 *sm, u8 addr)
{
	int ret;

	lockdep_assert_held(&sm->lock);
	ret = i2c_smbus_write_word_data(sm->fg, FG_SRAM_RADDR, addr);
	return ret < 0 ? ret : i2c_smbus_read_word_data(sm->fg, FG_SRAM_RDATA);
}

static int sm5714_voltage(struct sm5714 *sm, int *uv)
{
	int raw = sm5714_sram(sm, SRAM_VBAT), v;

	if (raw < 0)
		return raw;
	v = (raw & 0x7fff) * 10000 / 109;
	*uv = 2700000 + (raw & 0x8000 ? -v : v);
	return 0;
}

static int sm5714_current(struct sm5714 *sm, u8 addr, int *ua)
{
	int raw = sm5714_sram(sm, addr), aux = i2c_smbus_read_word_data(sm->fg, FG_AUX_STAT);
	s64 c;

	if (raw < 0 || aux < 0)
		return raw < 0 ? raw : aux;
	c = div_s64((s64)(raw & 0x7fff) * 1000000, 2044);
	if (aux & AUX_CURRENT_X25)
		c = div_s64(c * 5, 2);
	*ua = raw & 0x8000 ? -c : c;
	return 0;
}

/* Temperature of the battery; false when only the estimate of the gauge is there */
static bool sm5714_temp(struct sm5714 *sm, int *temp)
{
	int val, raw;

	if (sm->bat_therm && iio_read_channel_processed(sm->bat_therm, &val) >= 0 &&
	    val > -40000 && val < 120000) {
		*temp = val / 100;
		return true;
	}

	raw = sm5714_sram(sm, SRAM_TEMPERATURE);
	*temp = raw < 0 ? TEMP_INVALID : ((raw & 0x7fff) * 29890) >> 19;
	return false;
}

static void sm5714_update(struct sm5714 *sm, u8 reg, u8 mask, u8 val)
{
	int old = i2c_smbus_read_byte_data(sm->chg, reg);

	if (old >= 0 && (old & mask) != val)
		i2c_smbus_write_byte_data(sm->chg, reg, (old & ~mask) | val);
}

static void sm5714_set_input(struct sm5714 *sm, int ma)
{
	sm5714_update(sm, CHG_VBUSCNTL, 0x7f, clamp((ma - 100) / 25, 0, 0x7f));
	sm->input_ma = ma;
}

static void sm5714_set_charge(struct sm5714 *sm, int ma)
{
	sm5714_update(sm, CHG_CHGCNTL2, 0xff, clamp(7 + (ma * 1000 - 109375) / 15625, 7, 0xe0));
	sm->charge_ma = ma;
}

/* 0x06 is 4.05 V, one step is 10 mV; lower voltages are not used here */
static void sm5714_set_float(struct sm5714 *sm, int mv)
{
	mv = clamp(mv, 4050, FLOAT_MAX_MV);
	sm5714_update(sm, CHG_CHGCNTL4, 0x3f | CHGCNTL4_AUTOSTOP,
		      ((mv - 4050) / 10 + 6) | CHGCNTL4_AUTOSTOP);
}

/* The charger stops by itself when the driver has been silent for 90 seconds */
static void sm5714_watchdog(struct sm5714 *sm, bool on, bool expired)
{
	int reg = i2c_smbus_read_byte_data(sm->chg, CHG_WDTCNTL);

	if (reg < 0)
		return;
	reg &= ~(WDT_EN | WDT_TIME_MASK | WDT_KICK | WDT_CLEAR);
	if (expired)
		i2c_smbus_write_byte_data(sm->chg, CHG_WDTCNTL, reg | WDT_TIME_90S | WDT_CLEAR);
	i2c_smbus_write_byte_data(sm->chg, CHG_WDTCNTL,
				  reg | WDT_TIME_90S | (on ? WDT_EN | WDT_KICK : 0));
}

static int sm5714_find_zone(int temp)
{
	int z = 0;

	while (temp >= zones[z].below)
		z++;
	return z;
}

/* Leave a restricted zone only when the temperature is well past its edge */
static int sm5714_next_zone(int old, int temp)
{
	int new = sm5714_find_zone(temp);

	if (abs(old - ZONE_NORMAL) > abs(new - ZONE_NORMAL) &&
	    (sm5714_find_zone(temp - ZONE_HYST) == old ||
	     sm5714_find_zone(temp + ZONE_HYST) == old))
		return old;
	return new;
}

static enum sm5714_plug sm5714_find_plug(struct sm5714 *sm, bool vbus)
{
	int type = i2c_smbus_read_byte_data(sm->muic, MUIC_DEVICETYPE1);

	if (!vbus)
		return PLUG_NONE;
	if (type < 0)
		return PLUG_USB;
	if (type & (TYPE1_DCP | TYPE1_U200 | TYPE1_AFC | TYPE1_QC20))
		return PLUG_ADAPTER;
	return type & TYPE1_CDP ? PLUG_CDP : PLUG_USB;
}

/* Voltage and current that the Type-C driver has agreed on with the plug */
static void sm5714_read_port(struct sm5714 *sm)
{
	union power_supply_propval online, mv, ma;

	sm->port_mv = 0;
	sm->port_ma = 0;
	if (!sm->port && sm->port_node) {
		struct power_supply *port;

		port = power_supply_get_by_phandle(sm->dev->of_node, "siliconmitus,type-c");
		if (!IS_ERR_OR_NULL(port))
			sm->port = port;
	}
	if (!sm->port ||
	    power_supply_get_property(sm->port, POWER_SUPPLY_PROP_ONLINE, &online) ||
	    power_supply_get_property(sm->port, POWER_SUPPLY_PROP_VOLTAGE_NOW, &mv) ||
	    power_supply_get_property(sm->port, POWER_SUPPLY_PROP_CURRENT_NOW, &ma) ||
	    !online.intval)
		return;

	sm->port_mv = mv.intval / 1000;
	sm->port_ma = ma.intval / 1000;
}

static int sm5714_port_changed(struct notifier_block *nb, unsigned long event, void *data)
{
	struct sm5714 *sm = container_of(nb, struct sm5714, port_nb);
	struct power_supply *psy = data;

	if (event == PSY_EVENT_PROP_CHANGED && psy->of_node == sm->port_node)
		mod_delayed_work(system_freezable_power_efficient_wq, &sm->work, 0);

	return NOTIFY_OK;
}

static void sm5714_control(struct sm5714 *sm, int st2, bool have_therm)
{
	static const struct { int input, charge; } limit[] = {
		[PLUG_NONE]    = {  500,  500 },
		[PLUG_USB]     = {  500,  500 },
		[PLUG_CDP]     = { 1500, 1500 },
		[PLUG_ADAPTER] = { 1800, 2100 },
	};
	int input = limit[sm->plug].input, charge = limit[sm->plug].charge;
	int float_mv = zones[sm->zone].float_mv, i;
	bool on = sm->plug != PLUG_NONE && sm->present && zones[sm->zone].charge_ma &&
		  !sm->paused;

	if (sm->port_mv > 8000) {
		input = min(sm->port_ma, PD_INPUT_MA);
		charge = PD_CHARGE_MA;
	} else if (sm->port_ma >= 1500) {
		input = clamp(sm->port_ma, input, TYPEC_INPUT_MA);
		charge = max(charge, min(sm->port_ma, PD_CHARGE_MA));
	}

	for (i = 0; i < ARRAY_SIZE(ageing); i++) {
		if (sm->cycles >= ageing[i].cycles) {
			float_mv = min(float_mv, ageing[i].float_mv);
			break;
		}
	}
	if (!have_therm) {
		input = min(input, SAFE_CURRENT_MA);
		charge = min(charge, SAFE_CURRENT_MA);
	} else if (sm->cool_level < 100) {
		input = min(input, WARM_INPUT_MA);
		charge = min(charge, WARM_CHARGE_MA);
	}
	if (sm->hot) {
		input = min(input, HOT_INPUT_MA);
		charge = min(charge, HOT_CHARGE_MA);
	}
	if (on)
		charge = min(charge, zones[sm->zone].charge_ma);

	/* A full battery is topped up again once it has lost some of its charge */
	if (on && sm->charging && (st2 & ST2_DONE) &&
	    (sm->vbat_uv < RECHARGE_UV || sm->soc < sm->full_soc - 20)) {
		sm5714_update(sm, CHG_CNTL1, CNTL1_ENQ4FET, 0);
		msleep(50);
		sm->charging = false;
	}

	sm5714_set_float(sm, float_mv);
	sm5714_set_charge(sm, charge);
	if (on != sm->charging) {
		sm5714_set_input(sm, SAFE_CURRENT_MA);
		sm5714_update(sm, CHG_CNTL1, CNTL1_ENQ4FET, on ? CNTL1_ENQ4FET : 0);
		if (on)
			usleep_range(5000, 6000);
		sm->charging = on;
	}
	sm5714_set_input(sm, input);
	sm5714_watchdog(sm, on, st2 & ST2_WDTMROFF);
}

static void sm5714_track_capacity(struct sm5714 *sm)
{
	int target;

	if (sm->status == POWER_SUPPLY_STATUS_FULL)
		sm->full_soc = clamp(sm->soc, 950, 1000);

	target = min(DIV_ROUND_CLOSEST(sm->soc * 100, sm->full_soc), 100);
	if (sm->status == POWER_SUPPLY_STATUS_FULL)
		target = 100;
	else if (target < 1 && sm->vbat_uv > EMPTY_UV + 100000)
		target = 1;
	else if (sm->vbat_uv < EMPTY_UV && sm->plug == PLUG_NONE)
		target = 0;

	/* No jumps while it is being watched, except for the first time */
	if (sm->capacity < 0)
		sm->capacity = target;
	else if (target > sm->capacity && sm->plug != PLUG_NONE)
		sm->capacity++;
	else if (target < sm->capacity)
		sm->capacity--;
}

static void sm5714_work(struct work_struct *work)
{
	struct sm5714 *sm = container_of(work, struct sm5714, work.work);
	int st1, st2, soc, cycles, old_temp, chg_temp;
	enum sm5714_plug old_plug;
	bool changed, have_therm;
	int old_status, old_health, old_capacity;

	mutex_lock(&sm->lock);
	st1 = i2c_smbus_read_byte_data(sm->chg, CHG_STATUS1);
	st2 = i2c_smbus_read_byte_data(sm->chg, CHG_STATUS2);
	soc = sm5714_sram(sm, SRAM_SOC);
	cycles = sm5714_sram(sm, SRAM_SOC_CYCLE);
	if (st1 < 0 || st2 < 0 || soc < 0 || sm5714_voltage(sm, &sm->vbat_uv)) {
		mutex_unlock(&sm->lock);
		dev_warn_ratelimited(sm->dev, "the chip does not answer\n");
		goto again;
	}

	old_plug = sm->plug;
	old_status = sm->status;
	old_health = sm->health;
	old_capacity = sm->capacity;
	old_temp = sm->temp;

	sm->soc = min(soc * 10 / 256, 1000);
	if (cycles >= 0)
		sm->cycles = cycles & 0xff;
	have_therm = sm5714_temp(sm, &sm->temp);
	sm->present = !(st2 & ST2_NOBAT);
	sm->plug = sm5714_find_plug(sm, (st1 & ST1_VBUSPOK) && !sm->otg);
	sm5714_read_port(sm);
	if (sm->chg_therm && iio_read_channel_processed(sm->chg_therm, &chg_temp) >= 0) {
		if (chg_temp / 100 >= HOT_CHARGER)
			sm->hot = true;
		else if (chg_temp / 100 < HOT_CHARGER_OVER)
			sm->hot = false;
	}
	if (sm->otg && i2c_smbus_read_byte_data(sm->chg, CHG_STATUS3) & ST3_OTGFAIL) {
		dev_warn(sm->dev, "the accessory takes too much current\n");
		sm5714_update(sm, CHG_CNTL2, CNTL2_MODE, MODE_CHARGE);
	}
	/* Without any temperature the battery is not charged */
	sm->zone = sm->temp == TEMP_INVALID ? 0 : sm5714_next_zone(sm->zone, sm->temp);

	sm5714_control(sm, st2, have_therm);

	if (sm->plug == PLUG_NONE)
		sm->status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (!sm->charging)
		sm->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else if ((st2 & ST2_DONE) || ((st2 & ST2_TOPOFF) && sm->soc >= 995))
		sm->status = POWER_SUPPLY_STATUS_FULL;
	else
		sm->status = POWER_SUPPLY_STATUS_CHARGING;

	if (!sm->present || sm->temp == TEMP_INVALID)
		sm->health = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
	else if (sm->zone == ARRAY_SIZE(zones) - 1)
		sm->health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (!sm->zone)
		sm->health = POWER_SUPPLY_HEALTH_COLD;
	else if (st1 & ST1_VBUSOVP)
		sm->health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else
		sm->health = POWER_SUPPLY_HEALTH_GOOD;

	sm5714_track_capacity(sm);

	/* Stay awake while charging, so that the temperature is watched */
	if (sm->plug != PLUG_NONE)
		__pm_stay_awake(sm->ws);
	else
		__pm_relax(sm->ws);

	changed = old_plug != sm->plug || old_status != sm->status || old_health != sm->health ||
		  old_capacity != sm->capacity || abs(old_temp - sm->temp) >= 5;
	if (old_plug != sm->plug || old_status != sm->status || old_health != sm->health)
		dev_info(sm->dev, "plug %d status %d health %d: %d.%d%%, %d mV, %d.%d C%s, in %d mA, charge %d mA\n",
			 sm->plug, sm->status, sm->health, sm->soc / 10, sm->soc % 10,
			 sm->vbat_uv / 1000, sm->temp / 10, abs(sm->temp % 10),
			 have_therm ? "" : " (gauge)", sm->input_ma, sm->charging ? sm->charge_ma : 0);
	mutex_unlock(&sm->lock);

	if (changed) {
		power_supply_changed(sm->battery);
		if (old_plug != sm->plug) {
			power_supply_changed(sm->usb);
			power_supply_changed(sm->ac);
		}
	}
again:
	mod_delayed_work(system_freezable_power_efficient_wq, &sm->work,
			 (sm->plug == PLUG_NONE ? 30 : 10) * HZ);
}

static irqreturn_t sm5714_irq(int irq, void *data)
{
	struct sm5714 *sm = data;
	int src = i2c_smbus_read_byte_data(sm->chg, CHG_INT_SOURCE);
	u8 buf[CHG_NUM_INT];

	/* Reading the interrupt registers releases the line */
	i2c_smbus_read_i2c_block_data(sm->chg, CHG_INT1, CHG_NUM_INT, buf);
	i2c_smbus_read_i2c_block_data(sm->muic, MUIC_INT1, 2, buf);
	if (src <= 0)
		return IRQ_NONE;

	pm_wakeup_dev_event(sm->dev, 1000, false);
	mod_delayed_work(system_freezable_power_efficient_wq, &sm->work, msecs_to_jiffies(50));
	return IRQ_HANDLED;
}

static enum power_supply_property sm5714_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_TEMP,
};

static int sm5714_battery_get(struct power_supply *psy, enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct sm5714 *sm = power_supply_get_drvdata(psy);
	int ret = 0, age;

	mutex_lock(&sm->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = sm->status;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = !sm->charging ? POWER_SUPPLY_CHARGE_TYPE_NONE :
			      sm->charge_ma > SAFE_CURRENT_MA ? POWER_SUPPLY_CHARGE_TYPE_FAST :
			      POWER_SUPPLY_CHARGE_TYPE_STANDARD;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = sm->health;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = sm->present;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = max(sm->capacity, 0);
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = sm->cycles;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sm5714_voltage(sm, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = FLOAT_MAX_MV * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sm5714_current(sm, SRAM_CURRENT, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		ret = sm5714_current(sm, SRAM_CURRENT_AVG, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		val->intval = sm->charging ? sm->charge_ma * 1000 : 0;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = DESIGN_UAH;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		age = sm5714_sram(sm, SRAM_AGING_RATE);
		if (age < 1024 || age > 2048)
			age = 2048;
		val->intval = DESIGN_UAH / 2048 * age;
		if (psp == POWER_SUPPLY_PROP_CHARGE_COUNTER)
			val->intval = val->intval / 1000 * sm->soc;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		if (sm->temp == TEMP_INVALID)
			ret = -ENODATA;
		else
			val->intval = sm->temp;
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&sm->lock);
	return ret;
}

static enum power_supply_property sm5714_plug_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static int sm5714_plug_get(struct power_supply *psy, enum power_supply_property psp,
			   union power_supply_propval *val)
{
	struct sm5714 *sm = power_supply_get_drvdata(psy);
	enum sm5714_plug plug = READ_ONCE(sm->plug);
	bool online = psy->desc->type == POWER_SUPPLY_TYPE_MAINS ?
		      plug == PLUG_ADAPTER : plug == PLUG_USB || plug == PLUG_CDP;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = online ? READ_ONCE(sm->input_ma) * 1000 : 0;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = online ? max(READ_ONCE(sm->port_mv), 5000) * 1000 : 0;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct power_supply_desc sm5714_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm5714_battery_props,
	.num_properties = ARRAY_SIZE(sm5714_battery_props),
	.get_property = sm5714_battery_get,
};

/* The names that Samsung's kernels and therefore Android's services use */
static ssize_t batt_slate_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sm5714 *sm = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n", sm->paused);
}

static ssize_t batt_slate_mode_store(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct sm5714 *sm = power_supply_get_drvdata(dev_get_drvdata(dev));
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;

	mutex_lock(&sm->lock);
	sm->paused = val;
	mutex_unlock(&sm->lock);
	mod_delayed_work(system_freezable_power_efficient_wq, &sm->work, 0);

	return count;
}
static DEVICE_ATTR_RW(batt_slate_mode);

static ssize_t siop_level_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sm5714 *sm = power_supply_get_drvdata(dev_get_drvdata(dev));

	return sysfs_emit(buf, "%d\n", sm->cool_level);
}

static ssize_t siop_level_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct sm5714 *sm = power_supply_get_drvdata(dev_get_drvdata(dev));
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;
	if (val > 100)
		return -EINVAL;

	mutex_lock(&sm->lock);
	sm->cool_level = val;
	mutex_unlock(&sm->lock);
	mod_delayed_work(system_freezable_power_efficient_wq, &sm->work, 0);

	return count;
}
static DEVICE_ATTR_RW(siop_level);

static ssize_t chg_temp_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sm5714 *sm = power_supply_get_drvdata(dev_get_drvdata(dev));
	int ret, val;

	if (!sm->chg_therm)
		return -ENODEV;

	ret = iio_read_channel_processed(sm->chg_therm, &val);
	if (ret < 0)
		return ret;

	return sysfs_emit(buf, "%d\n", val / 100);
}
static DEVICE_ATTR_RO(chg_temp);

static struct attribute *sm5714_battery_attrs[] = {
	&dev_attr_batt_slate_mode.attr,
	&dev_attr_siop_level.attr,
	&dev_attr_chg_temp.attr,
	NULL
};
ATTRIBUTE_GROUPS(sm5714_battery);

static const struct power_supply_desc sm5714_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm5714_plug_props,
	.num_properties = ARRAY_SIZE(sm5714_plug_props),
	.get_property = sm5714_plug_get,
};

static const struct power_supply_desc sm5714_ac_desc = {
	.name = "ac",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = sm5714_plug_props,
	.num_properties = ARRAY_SIZE(sm5714_plug_props),
	.get_property = sm5714_plug_get,
};

/* 5 V for what is plugged into the phone */
static int sm5714_otg_set(struct regulator_dev *rdev, bool on)
{
	struct sm5714 *sm = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&sm->lock);
	sm->otg = on;
	if (on)
		sm5714_update(sm, CHG_BSTCNTL1, 0xcf, BST_5100MV | BST_900MA);
	sm5714_update(sm, CHG_CNTL2, CNTL2_MODE, on ? MODE_OTG : MODE_CHARGE);
	/* nothing outside supplies VBUS now, so the data lines would stay open */
	i2c_smbus_write_byte_data(sm->muic, MUIC_MANUAL_SW,
				  on ? MUIC_SW_MANUAL | MUIC_SW_USB : 0);
	ret = i2c_smbus_read_byte_data(sm->chg, CHG_CNTL2);
	mutex_unlock(&sm->lock);

	return ret < 0 ? ret : 0;
}

static int sm5714_otg_enable(struct regulator_dev *rdev)
{
	return sm5714_otg_set(rdev, true);
}

static int sm5714_otg_disable(struct regulator_dev *rdev)
{
	return sm5714_otg_set(rdev, false);
}

static int sm5714_otg_is_enabled(struct regulator_dev *rdev)
{
	struct sm5714 *sm = rdev_get_drvdata(rdev);

	return READ_ONCE(sm->otg);
}

static const struct regulator_ops sm5714_otg_ops = {
	.enable = sm5714_otg_enable,
	.disable = sm5714_otg_disable,
	.is_enabled = sm5714_otg_is_enabled,
};

static const struct regulator_desc sm5714_otg_desc = {
	.name = "sm5714-otg",
	.of_match = "otg-vbus",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &sm5714_otg_ops,
	.fixed_uV = 5100000,
	.n_voltages = 1,
};

static void sm5714_quiet(struct sm5714 *sm)
{
	if (sm->irq > 0)
		disable_irq(sm->irq);
	cancel_delayed_work_sync(&sm->work);
	mutex_lock(&sm->lock);
	if (sm->otg)
		sm5714_update(sm, CHG_CNTL2, CNTL2_MODE, MODE_CHARGE);
	sm5714_set_input(sm, SAFE_CURRENT_MA);
	sm5714_set_charge(sm, SAFE_CURRENT_MA);
	sm5714_watchdog(sm, false, false);
	mutex_unlock(&sm->lock);
}

static void sm5714_remove(struct i2c_client *client)
{
	struct sm5714 *sm = i2c_get_clientdata(client);

	power_supply_unreg_notifier(&sm->port_nb);
	sm5714_quiet(sm);
	of_node_put(sm->port_node);
	wakeup_source_unregister(sm->ws);
}

static void sm5714_shutdown(struct i2c_client *client)
{
	sm5714_quiet(i2c_get_clientdata(client));
}

static int sm5714_probe(struct i2c_client *client)
{
	/* 1 = masked: only plug, end of charge and trouble are of interest */
	static const u8 chg_mask[CHG_NUM_INT] = { 0xf8, 0x13, 0xf9, 0xff, 0xff };
	struct device *dev = &client->dev;
	struct power_supply_config cfg = {
		.of_node = dev->of_node,
		.attr_grp = sm5714_battery_groups,
	};
	struct regulator_config reg_cfg = {};
	struct sm5714 *sm;
	int ret, i;

	sm = devm_kzalloc(dev, sizeof(*sm), GFP_KERNEL);
	if (!sm)
		return -ENOMEM;
	sm->dev = dev;
	sm->chg = client;
	mutex_init(&sm->lock);
	i2c_set_clientdata(client, sm);

	sm->fg = devm_i2c_new_dummy_device(dev, client->adapter, 0x71);
	if (IS_ERR(sm->fg))
		return dev_err_probe(dev, PTR_ERR(sm->fg), "no fuel gauge\n");
	sm->muic = devm_i2c_new_dummy_device(dev, client->adapter, 0x25);
	if (IS_ERR(sm->muic))
		return dev_err_probe(dev, PTR_ERR(sm->muic), "no plug detection\n");

	sm->bat_therm = devm_iio_channel_get(dev, "battery");
	if (IS_ERR(sm->bat_therm)) {
		if (PTR_ERR(sm->bat_therm) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "no thermistor, charging stays at %d mA\n", SAFE_CURRENT_MA);
		sm->bat_therm = NULL;
	}
	sm->chg_therm = devm_iio_channel_get(dev, "charger");
	if (IS_ERR(sm->chg_therm))
		sm->chg_therm = NULL;

	ret = i2c_smbus_read_word_data(sm->fg, FG_SYSTEM_STATUS);
	if (ret < 0)
		return dev_err_probe(dev, ret, "fuel gauge does not answer\n");
	if (!(ret & FG_TABLE_LOADED))
		dev_warn(dev, "fuel gauge lost its battery table (status %#x)\n", ret);

	ret = i2c_smbus_read_byte_data(client, CHG_CNTL1);
	if (ret < 0)
		return dev_err_probe(dev, ret, "charger does not answer\n");
	sm->charging = ret & CNTL1_ENQ4FET;
	sm5714_update(sm, CHG_CNTL1, CNTL1_AICLEN, CNTL1_AICLEN);
	sm->zone = ZONE_NORMAL;
	sm->capacity = -1;
	sm->full_soc = 1000;
	sm->cool_level = 100;
	sm->present = true;
	sm->status = POWER_SUPPLY_STATUS_UNKNOWN;
	sm->temp = 250;

	cfg.drv_data = sm;
	INIT_DELAYED_WORK(&sm->work, sm5714_work);
	sm->battery = devm_power_supply_register(dev, &sm5714_battery_desc, &cfg);
	if (IS_ERR(sm->battery))
		return dev_err_probe(dev, PTR_ERR(sm->battery), "cannot register the battery\n");
	cfg.attr_grp = NULL;
	sm->usb = devm_power_supply_register(dev, &sm5714_usb_desc, &cfg);
	if (IS_ERR(sm->usb))
		return PTR_ERR(sm->usb);
	sm->ac = devm_power_supply_register(dev, &sm5714_ac_desc, &cfg);
	if (IS_ERR(sm->ac))
		return PTR_ERR(sm->ac);

	reg_cfg.dev = dev;
	reg_cfg.driver_data = sm;
	sm->otg_rdev = devm_regulator_register(dev, &sm5714_otg_desc, &reg_cfg);
	if (IS_ERR(sm->otg_rdev))
		return dev_err_probe(dev, PTR_ERR(sm->otg_rdev), "cannot register the 5 V output\n");

	sm->ws = wakeup_source_register(dev, "sm5714-charging");
	if (!sm->ws)
		return -ENOMEM;

	if (client->irq > 0) {
		for (i = 0; i < CHG_NUM_INT; i++)
			i2c_smbus_write_byte_data(client, CHG_INTMSK1 + i, chg_mask[i]);
		i2c_smbus_write_byte_data(sm->muic, MUIC_INTMASK1,
					  (u8)~(MUIC_DCDTIMEOUT | MUIC_CHGTYPE | MUIC_DETACH));
		i2c_smbus_write_byte_data(sm->muic, MUIC_INTMASK1 + 1, 0xff);

		ret = devm_request_threaded_irq(dev, client->irq, NULL, sm5714_irq,
						IRQF_ONESHOT | IRQF_TRIGGER_LOW, "sm5714", sm);
		if (ret) {
			wakeup_source_unregister(sm->ws);
			return dev_err_probe(dev, ret, "no interrupt\n");
		}
		sm->irq = client->irq;
		device_init_wakeup(dev, true);
		dev_pm_set_wake_irq(dev, client->irq);
	}

	sm->port_node = of_parse_phandle(dev->of_node, "siliconmitus,type-c", 0);
	sm->port_nb.notifier_call = sm5714_port_changed;
	power_supply_reg_notifier(&sm->port_nb);

	mod_delayed_work(system_freezable_power_efficient_wq, &sm->work, 0);
	return 0;
}

static int sm5714_resume(struct device *dev)
{
	struct sm5714 *sm = dev_get_drvdata(dev);

	/* A lot may have happened: show the measured charge at once */
	mutex_lock(&sm->lock);
	sm->capacity = -1;
	mutex_unlock(&sm->lock);
	mod_delayed_work(system_freezable_power_efficient_wq, &sm->work, 0);
	return 0;
}
static DEFINE_SIMPLE_DEV_PM_OPS(sm5714_pm, NULL, sm5714_resume);

static const struct i2c_device_id sm5714_id[] = {
	{ "sm5714" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5714_id);

static const struct of_device_id sm5714_of_match[] = {
	{ .compatible = "siliconmitus,sm5714" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5714_of_match);

static struct i2c_driver sm5714_driver = {
	.driver = {
		.name = "sm5714",
		.of_match_table = sm5714_of_match,
		.pm = pm_sleep_ptr(&sm5714_pm),
	},
	.probe = sm5714_probe,
	.remove = sm5714_remove,
	.shutdown = sm5714_shutdown,
	.id_table = sm5714_id,
};
module_i2c_driver(sm5714_driver);

MODULE_DESCRIPTION("SM5714 battery charger, fuel gauge and charger detection");
MODULE_LICENSE("GPL");
