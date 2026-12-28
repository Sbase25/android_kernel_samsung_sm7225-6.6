// SPDX-License-Identifier: GPL-2.0-only
/*
 * USB Type-C and Power Delivery part of the Silicon Mitus SM5714, as used in
 * the Samsung Galaxy A52 5G.
 *
 * The chip looks for a plug by itself and only reports one after debouncing
 * it, so the port manager can leave the toggling to it. The registers follow
 * the GPL vendor driver that Samsung released for SM-A526B
 * (drivers/usb/typec/sm/sm5714).
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeirq.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/pd.h>
#include <linux/usb/tcpm.h>

#define REG_INT1		0x01	/* five registers, cleared by reading */
#define REG_INTMASK1		0x06	/* five registers, 1 = masked */
#define REG_NUM_INT		5
#define REG_STATUS1		0x0b
/* Bits of the first and second interrupt and status register */
#define   ST1_VBUSPOK		BIT(0)
#define   ST1_ATTACH		BIT(3)
#define   ST1_DETACH		BIT(4)
#define   ST2_RP_CHANGE		BIT(4)
#define   ST2_VBUS_0V		BIT(5)
/* Fourth */
#define   ST4_RX_DONE		BIT(0)
#define   ST4_TX_DONE		BIT(1)
#define   ST4_TX_FAILED		BIT(2)
#define   ST4_RESET_RECEIVED	BIT(5)
#define   ST4_RESET_SENT	BIT(6)
#define   ST4_TX_DISCARDED	BIT(7)

#define REG_SYS_CNTL		0x1b
#define   SYS_RESET		BIT(7)
#define REG_CORR_CNTL4		0x23
#define REG_CORR_CNTL5		0x24
#define REG_CC_STATUS		0x28
#define   CC_ATTACHED		GENMASK(2, 0)
#define   CC_ATTACHED_SOURCE	1	/* the other side gives power */
#define   CC_ATTACHED_SINK	2
#define   CC_ATTACHED_AUDIO	3
#define   CC_RP_LEVEL		GENMASK(4, 3)
#define   CC_FLIPPED		BIT(5)
#define   CC_POWERED_CABLE	GENMASK(7, 6)
#define REG_CC_CNTL1		0x29
#define   CC_DUAL_ROLE		0x41
#define   CC_SINK_ONLY		0x45
#define   CC_SOURCE_ONLY	0x49
#define   CC_OWN_RP		GENMASK(5, 4)
#define REG_CC_CNTL3		0x2b
#define   CC_ENABLE		BIT(7)
#define   CC_HOLD		BIT(4)	/* do not leave the attached state */
#define   CC_HOLD_MASK		GENMASK(5, 4)
#define   CC_TO_DISABLED	BIT(3)
#define   CC_TO_RECOVERY	BIT(2)
#define   CC_TO_SINK		BIT(1)
#define   CC_TO_SOURCE		BIT(0)
#define REG_CC_CNTL7		0x2f
#define   CC_SWAP_ROLE		BIT(0)	/* every change of this bit swaps */
#define   CC_SWAP_MASK		GENMASK(1, 0)

#define REG_PD_CNTL1		0x38
#define   PD_ENABLE		BIT(3)
#define REG_PD_CNTL2		0x39
#define   PD_ROLE_HOST		BIT(0)
#define   PD_ROLE_SOURCE	BIT(1)
#define   PD_ROLE_DEFAULT	BIT(2)
#define   PD_BIST_CARRIER	BIT(4)
#define REG_PD_CNTL4		0x3b
#define   PD_RESET_DONE		BIT(0)
#define   PD_SEND_HARD_RESET	BIT(2)
#define   PD_RESET_PROTOCOL	BIT(3)
#define REG_RX_SOURCE		0x41
#define   RX_SOP_TYPE		GENMASK(3, 0)
#define REG_RX_HEADER		0x42
#define REG_RX_PAYLOAD		0x44
#define REG_RX_BUF		0x5e
#define   RX_BUF_READ		BIT(7)
#define REG_RX_BUF_STATE	0x5f
#define   RX_BUF_FLUSH		BIT(4)
#define REG_TX_HEADER		0x60
#define REG_TX_PAYLOAD		0x62
#define REG_TX_REQUEST		0x7e
#define   TX_REQUEST		0x07
#define   TX_SOP_TYPE		GENMASK(5, 4)
#define REG_CC_STATE		0xd5
#define   CC_STATE		GENMASK(3, 0)
#define   CC_STATE_DISABLED	1
#define REG_PD_STATE		0xd8
#define   PD_WAITS_FOR_RESET	GENMASK(2, 1)

static const u8 sm5714_int_mask[REG_NUM_INT] = {
	(u8)~(ST1_VBUSPOK | ST1_ATTACH | ST1_DETACH),
	(u8)~(ST2_RP_CHANGE | ST2_VBUS_0V),
	0xff,
	(u8)~(ST4_RX_DONE | ST4_TX_DONE | ST4_TX_FAILED | ST4_RESET_RECEIVED |
	      ST4_RESET_SENT | ST4_TX_DISCARDED),
	0xff,
};

struct sm5714_typec {
	struct i2c_client *client;
	struct tcpc_dev tcpc;
	struct tcpm_port *port;
	struct regulator *vbus;
	struct mutex lock;	/* read-modify-write and the state below */
	bool sourcing;		/* the phone powers the other side */
	bool receiving;
};

static struct sm5714_typec *to_sm5714(struct tcpc_dev *tcpc)
{
	return container_of(tcpc, struct sm5714_typec, tcpc);
}

static int sm5714_read(struct sm5714_typec *sm, u8 reg)
{
	return i2c_smbus_read_byte_data(sm->client, reg);
}

static int sm5714_write(struct sm5714_typec *sm, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(sm->client, reg, val);
}

static int sm5714_update(struct sm5714_typec *sm, u8 reg, u8 mask, u8 val)
{
	int old = sm5714_read(sm, reg);

	if (old < 0)
		return old;

	return sm5714_write(sm, reg, (old & ~mask) | val);
}

static bool sm5714_is_attached(struct sm5714_typec *sm)
{
	int st = sm5714_read(sm, REG_STATUS1);

	return st >= 0 && (st & ST1_ATTACH);
}

static u8 sm5714_own_rp(enum typec_cc_status cc)
{
	switch (cc) {
	case TYPEC_CC_RP_1_5:
		return FIELD_PREP(CC_OWN_RP, 1);
	case TYPEC_CC_RP_3_0:
		return FIELD_PREP(CC_OWN_RP, 2);
	default:
		return 0;
	}
}

/*
 * While both sides swap roles or after a hard reset VBUS goes away for a
 * moment. The chip would take that for a pulled plug.
 */
static int sm5714_hold(struct sm5714_typec *sm, bool hold)
{
	return sm5714_update(sm, REG_CC_CNTL3, CC_HOLD_MASK, hold ? CC_HOLD : 0);
}

static int sm5714_init(struct tcpc_dev *tcpc)
{
	struct sm5714_typec *sm = to_sm5714(tcpc);
	int ret;

	/* No current into the SBU pins, no search for water */
	ret = sm5714_write(sm, REG_CORR_CNTL5, 0);
	if (ret)
		return ret;

	return sm5714_write(sm, REG_CORR_CNTL4, 0);
}

static int sm5714_get_vbus(struct tcpc_dev *tcpc)
{
	int ret = sm5714_read(to_sm5714(tcpc), REG_STATUS1);

	return ret < 0 ? ret : !!(ret & ST1_VBUSPOK);
}

static int sm5714_set_cc(struct tcpc_dev *tcpc, enum typec_cc_status cc)
{
	struct sm5714_typec *sm = to_sm5714(tcpc);
	bool sink = cc == TYPEC_CC_RD, was_sink;
	int ret, st;

	mutex_lock(&sm->lock);
	if (cc == TYPEC_CC_OPEN || cc == TYPEC_CC_RA) {
		ret = sm5714_write(sm, REG_CC_CNTL3, CC_ENABLE | CC_TO_DISABLED);
	} else if (sm5714_is_attached(sm)) {
		ret = sm5714_update(sm, REG_CC_CNTL1, CC_OWN_RP, sm5714_own_rp(cc));
		st = sm5714_read(sm, REG_CC_STATUS);
		if (!ret && st >= 0) {
			was_sink = FIELD_GET(CC_ATTACHED, st) == CC_ATTACHED_SOURCE;
			if (sink != was_sink) {
				st = sm5714_read(sm, REG_CC_CNTL7);
				if (st >= 0)
					ret = sm5714_write(sm, REG_CC_CNTL7, st ^ CC_SWAP_ROLE);
			}
		}
		if (st < 0)
			ret = st;
	} else {
		ret = sm5714_write(sm, REG_CC_CNTL1, sink ? CC_SINK_ONLY :
				   CC_SOURCE_ONLY | sm5714_own_rp(cc));
		if (!ret)
			ret = sm5714_write(sm, REG_CC_CNTL3,
					   CC_ENABLE | (sink ? CC_TO_SINK : CC_TO_SOURCE));
	}
	mutex_unlock(&sm->lock);

	return ret;
}

static int sm5714_get_cc(struct tcpc_dev *tcpc, enum typec_cc_status *cc1,
			 enum typec_cc_status *cc2)
{
	static const enum typec_cc_status rp[] = {
		TYPEC_CC_RP_DEF, TYPEC_CC_RP_1_5, TYPEC_CC_RP_3_0, TYPEC_CC_RP_3_0,
	};
	enum typec_cc_status plug = TYPEC_CC_OPEN, other = TYPEC_CC_OPEN;
	struct sm5714_typec *sm = to_sm5714(tcpc);
	int st = 0;

	if (sm5714_is_attached(sm)) {
		st = sm5714_read(sm, REG_CC_STATUS);
		if (st < 0)
			return st;

		switch (FIELD_GET(CC_ATTACHED, st)) {
		case CC_ATTACHED_SOURCE:
			plug = rp[FIELD_GET(CC_RP_LEVEL, st)];
			break;
		case CC_ATTACHED_SINK:
			plug = TYPEC_CC_RD;
			if (st & CC_POWERED_CABLE)
				other = TYPEC_CC_RA;
			break;
		case CC_ATTACHED_AUDIO:
			plug = TYPEC_CC_RA;
			other = TYPEC_CC_RA;
			break;
		}
	}

	*cc1 = st & CC_FLIPPED ? other : plug;
	*cc2 = st & CC_FLIPPED ? plug : other;

	return 0;
}

/* The chip follows the orientation of the plug by itself */
static int sm5714_set_polarity(struct tcpc_dev *tcpc, enum typec_cc_polarity polarity)
{
	return 0;
}

/* The A52 has no supply for the electronics in a cable */
static int sm5714_set_vconn(struct tcpc_dev *tcpc, bool on)
{
	return 0;
}

static int sm5714_set_vbus(struct tcpc_dev *tcpc, bool on, bool charge)
{
	struct sm5714_typec *sm = to_sm5714(tcpc);
	int ret = 0;

	mutex_lock(&sm->lock);
	if (sm5714_is_attached(sm))
		sm5714_hold(sm, !on && !charge);

	if (on != sm->sourcing) {
		ret = on ? regulator_enable(sm->vbus) : regulator_disable(sm->vbus);
		if (ret)
			dev_err(&sm->client->dev, "failed to turn VBUS %s: %d\n",
				on ? "on" : "off", ret);
		else
			sm->sourcing = on;
	}
	mutex_unlock(&sm->lock);

	return ret;
}

static int sm5714_reset_protocol(struct sm5714_typec *sm)
{
	int ret = sm5714_write(sm, REG_RX_BUF_STATE, RX_BUF_FLUSH);

	return ret ?: sm5714_write(sm, REG_PD_CNTL4, PD_RESET_PROTOCOL);
}

static int sm5714_set_pd_rx(struct tcpc_dev *tcpc, bool on)
{
	struct sm5714_typec *sm = to_sm5714(tcpc);
	int ret = 0;

	mutex_lock(&sm->lock);
	if (on && !sm->receiving) {
		ret = sm5714_read(sm, REG_PD_STATE);
		/* After a hard reset the chip waits until the power is back */
		if (ret >= 0 && (ret & PD_WAITS_FOR_RESET))
			ret = sm5714_write(sm, REG_PD_CNTL4, PD_RESET_DONE);
		else if (ret >= 0)
			ret = sm5714_reset_protocol(sm);
	}
	if (!ret)
		ret = sm5714_write(sm, REG_PD_CNTL1, on ? PD_ENABLE : 0);
	sm->receiving = on;
	mutex_unlock(&sm->lock);

	return ret;
}

static int sm5714_set_roles(struct tcpc_dev *tcpc, bool attached, enum typec_role role,
			    enum typec_data_role data)
{
	struct sm5714_typec *sm = to_sm5714(tcpc);
	int ret;

	mutex_lock(&sm->lock);
	ret = sm5714_update(sm, REG_PD_CNTL2, PD_ROLE_HOST | PD_ROLE_SOURCE,
			    (data == TYPEC_HOST ? PD_ROLE_HOST : 0) |
			    (role == TYPEC_SOURCE ? PD_ROLE_SOURCE : 0));
	mutex_unlock(&sm->lock);

	return ret;
}

static int sm5714_start_toggling(struct tcpc_dev *tcpc, enum typec_port_type port_type,
				 enum typec_cc_status cc)
{
	struct sm5714_typec *sm = to_sm5714(tcpc);
	u8 role = CC_DUAL_ROLE;
	int ret;

	if (port_type == TYPEC_PORT_SRC)
		role = CC_SOURCE_ONLY;
	else if (port_type == TYPEC_PORT_SNK)
		role = CC_SINK_ONLY;

	mutex_lock(&sm->lock);
	/* Forget the former connection */
	sm->receiving = false;
	sm5714_write(sm, REG_PD_CNTL1, 0);
	sm5714_write(sm, REG_PD_CNTL2, PD_ROLE_DEFAULT);
	ret = sm5714_read(sm, REG_PD_STATE);
	sm5714_write(sm, REG_PD_CNTL4,
		     ret >= 0 && (ret & PD_WAITS_FOR_RESET) ? PD_RESET_DONE : 0);
	sm5714_update(sm, REG_CC_CNTL7, CC_SWAP_MASK, 0);

	ret = sm5714_write(sm, REG_CC_CNTL1, role | sm5714_own_rp(cc));
	if (ret)
		goto out;
	ret = sm5714_read(sm, REG_CC_STATE);
	if (ret < 0)
		goto out;
	ret = sm5714_write(sm, REG_CC_CNTL3, CC_ENABLE |
			   (FIELD_GET(CC_STATE, ret) == CC_STATE_DISABLED ? CC_TO_SINK : 0));
out:
	mutex_unlock(&sm->lock);

	return ret;
}

static int sm5714_send(struct sm5714_typec *sm, unsigned int sop, const struct pd_message *msg)
{
	unsigned int count = pd_header_cnt_le(msg->header);
	int ret;

	/* A soft reset also starts the numbers of the messages from zero */
	if (!count && !sop && pd_header_type_le(msg->header) == PD_CTRL_SOFT_RESET)
		sm5714_reset_protocol(sm);

	ret = i2c_smbus_write_i2c_block_data(sm->client, REG_TX_HEADER, sizeof(msg->header),
					     (const u8 *)&msg->header);
	if (!ret && count)
		ret = i2c_smbus_write_i2c_block_data(sm->client, REG_TX_PAYLOAD, count * 4,
						     (const u8 *)msg->payload);

	return ret ?: sm5714_write(sm, REG_TX_REQUEST, TX_REQUEST | FIELD_PREP(TX_SOP_TYPE, sop));
}

static int sm5714_pd_transmit(struct tcpc_dev *tcpc, enum tcpm_transmit_type type,
			      const struct pd_message *msg, unsigned int negotiated_rev)
{
	struct sm5714_typec *sm = to_sm5714(tcpc);
	int ret;

	mutex_lock(&sm->lock);
	switch (type) {
	case TCPC_TX_SOP:
	case TCPC_TX_SOP_PRIME:
	case TCPC_TX_SOP_PRIME_PRIME:
		ret = sm5714_send(sm, type - TCPC_TX_SOP, msg);
		break;
	case TCPC_TX_HARD_RESET:
		ret = sm5714_update(sm, REG_PD_CNTL4, PD_SEND_HARD_RESET, PD_SEND_HARD_RESET);
		break;
	case TCPC_TX_BIST_MODE_2:
		ret = sm5714_update(sm, REG_PD_CNTL2, PD_BIST_CARRIER, PD_BIST_CARRIER);
		msleep(30);
		sm5714_update(sm, REG_PD_CNTL2, PD_BIST_CARRIER, 0);
		tcpm_pd_transmit_complete(sm->port, TCPC_TX_SUCCESS);
		break;
	default:
		ret = -EOPNOTSUPP;
		break;
	}
	mutex_unlock(&sm->lock);

	return ret;
}

static void sm5714_receive(struct sm5714_typec *sm)
{
	struct pd_message msg = {};
	unsigned int count;
	int ret, sop;

	mutex_lock(&sm->lock);
	ret = i2c_smbus_read_i2c_block_data(sm->client, REG_RX_HEADER, sizeof(msg.header),
					    (u8 *)&msg.header);
	count = pd_header_cnt_le(msg.header);
	if (ret == sizeof(msg.header) && count &&
	    i2c_smbus_read_i2c_block_data(sm->client, REG_RX_PAYLOAD, count * 4,
					  (u8 *)msg.payload) != count * 4)
		ret = -EIO;
	sop = sm5714_read(sm, REG_RX_SOURCE);
	sm5714_write(sm, REG_RX_BUF, RX_BUF_READ);
	mutex_unlock(&sm->lock);

	if (ret != sizeof(msg.header) || sop < 0) {
		dev_err(&sm->client->dev, "failed to read a message: %d\n", ret);
		return;
	}

	/* Only the port on the other side matters, not the cable */
	if (!FIELD_GET(RX_SOP_TYPE, sop))
		tcpm_pd_receive(sm->port, &msg);
}

static irqreturn_t sm5714_irq(int irq, void *data)
{
	struct sm5714_typec *sm = data;
	u8 ints[REG_NUM_INT];

	if (i2c_smbus_read_i2c_block_data(sm->client, REG_INT1, REG_NUM_INT, ints) != REG_NUM_INT)
		return IRQ_NONE;

	if (ints[0] & (ST1_ATTACH | ST1_DETACH))
		pm_wakeup_dev_event(&sm->client->dev, 1000, false);

	if (ints[3] & ST4_RESET_RECEIVED)
		tcpm_pd_hard_reset(sm->port);
	if ((ints[0] & (ST1_VBUSPOK | ST1_DETACH)) || (ints[1] & ST2_VBUS_0V))
		tcpm_vbus_change(sm->port);
	if ((ints[0] & (ST1_ATTACH | ST1_DETACH)) || (ints[1] & ST2_RP_CHANGE))
		tcpm_cc_change(sm->port);

	if (ints[3] & (ST4_TX_DONE | ST4_RESET_SENT))
		tcpm_pd_transmit_complete(sm->port, TCPC_TX_SUCCESS);
	else if (ints[3] & ST4_TX_DISCARDED)
		tcpm_pd_transmit_complete(sm->port, TCPC_TX_DISCARDED);
	else if (ints[3] & ST4_TX_FAILED)
		tcpm_pd_transmit_complete(sm->port, TCPC_TX_FAILED);

	if (ints[3] & ST4_RX_DONE)
		sm5714_receive(sm);

	return IRQ_HANDLED;
}

static void sm5714_unregister_port(void *data)
{
	struct sm5714_typec *sm = data;

	tcpm_unregister_port(sm->port);
	if (sm->sourcing)
		regulator_disable(sm->vbus);
}

static void sm5714_put_fwnode(void *data)
{
	fwnode_handle_put(data);
}

static int sm5714_probe(struct i2c_client *client)
{
	static const u8 all_masked[REG_NUM_INT] = { 0xff, 0xff, 0xff, 0xff, 0xff };
	struct device *dev = &client->dev;
	struct sm5714_typec *sm;
	int ret;

	sm = devm_kzalloc(dev, sizeof(*sm), GFP_KERNEL);
	if (!sm)
		return -ENOMEM;

	sm->client = client;
	mutex_init(&sm->lock);
	i2c_set_clientdata(client, sm);

	sm->vbus = devm_regulator_get(dev, "vbus");
	if (IS_ERR(sm->vbus))
		return dev_err_probe(dev, PTR_ERR(sm->vbus), "no supply for accessories\n");

	sm->tcpc.fwnode = device_get_named_child_node(dev, "connector");
	if (!sm->tcpc.fwnode)
		return dev_err_probe(dev, -ENODEV, "no connector\n");
	ret = devm_add_action_or_reset(dev, sm5714_put_fwnode, sm->tcpc.fwnode);
	if (ret)
		return ret;

	ret = i2c_smbus_write_i2c_block_data(client, REG_INTMASK1, REG_NUM_INT, all_masked);
	if (ret)
		return dev_err_probe(dev, ret, "the chip does not answer\n");

	sm->tcpc.init = sm5714_init;
	sm->tcpc.get_vbus = sm5714_get_vbus;
	sm->tcpc.set_cc = sm5714_set_cc;
	sm->tcpc.get_cc = sm5714_get_cc;
	sm->tcpc.set_polarity = sm5714_set_polarity;
	sm->tcpc.set_vconn = sm5714_set_vconn;
	sm->tcpc.set_vbus = sm5714_set_vbus;
	sm->tcpc.set_pd_rx = sm5714_set_pd_rx;
	sm->tcpc.set_roles = sm5714_set_roles;
	sm->tcpc.start_toggling = sm5714_start_toggling;
	sm->tcpc.pd_transmit = sm5714_pd_transmit;

	sm->port = tcpm_register_port(dev, &sm->tcpc);
	if (IS_ERR(sm->port))
		return dev_err_probe(dev, PTR_ERR(sm->port), "failed to add the port\n");
	ret = devm_add_action_or_reset(dev, sm5714_unregister_port, sm);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, sm5714_irq, IRQF_ONESHOT,
					"sm5714-typec", sm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	device_init_wakeup(dev, true);
	dev_pm_set_wake_irq(dev, client->irq);

	return i2c_smbus_write_i2c_block_data(client, REG_INTMASK1, REG_NUM_INT, sm5714_int_mask);
}

static void sm5714_remove(struct i2c_client *client)
{
	dev_pm_clear_wake_irq(&client->dev);
}

/* The next system expects 5 V and a chip that looks for a plug by itself */
static void sm5714_shutdown(struct i2c_client *client)
{
	struct sm5714_typec *sm = i2c_get_clientdata(client);

	disable_irq(client->irq);
	tcpm_unregister_port(sm->port);
	if (sm5714_is_attached(sm))
		sm5714_update(sm, REG_CC_CNTL3, CC_TO_RECOVERY, CC_TO_RECOVERY);
	sm5714_write(sm, REG_SYS_CNTL, SYS_RESET);
}

static const struct of_device_id sm5714_of_match[] = {
	{ .compatible = "siliconmitus,sm5714-typec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sm5714_of_match);

static struct i2c_driver sm5714_typec_driver = {
	.driver = {
		.name = "sm5714-typec",
		.of_match_table = sm5714_of_match,
	},
	.probe = sm5714_probe,
	.remove = sm5714_remove,
	.shutdown = sm5714_shutdown,
};
module_i2c_driver(sm5714_typec_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5714 USB Type-C driver");
MODULE_LICENSE("GPL");
