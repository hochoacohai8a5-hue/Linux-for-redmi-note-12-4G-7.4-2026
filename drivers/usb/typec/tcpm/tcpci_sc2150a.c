// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC2150A Type-C port controller.
 *
 * Register behaviour based on Xiaomi topaz-t-oss (tcpc_rt1711h.c and
 * tcpci_alert.c) and Motorola's separate type_sc2150.c implementation.
 * Use the Linux TCPM state machine for Type-C and USB PD policy.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/tcpci.h>

#include "tcpci_sc2150a.h"

#define SC2150A_PID			0x2150
#define SC2150A_DID			0x0000

#define SC2150A_ANA_CTRL1		0x90
#define SC2150A_VCONN_DISCHARGE		BIT(5)
#define SC2150A_ANA_STATUS		0x97
#define SC2150A_ANA_INT			0x98
#define SC2150A_ANA_MASK		0x99
#define SC2150A_VBUS_80			BIT(1)
#define SC2150A_ANA_CTRL2		0x9b
#define SC2150A_SHUTDOWN_OFF		BIT(5)
#define SC2150A_ANA_CTRL3		0x9e
#define SC2150A_I2C_RESET_EN		BIT(7)
#define SC2150A_SW_RESET		0xa0
#define SC2150A_DRP_CTRL		0xa2
#define SC2150A_DRP_DUTY		0xa3
#define SC2150A_VCONN_OV		BIT(0)
#define SC2150A_CRC_LEN			4

#define SC2150A_RX_ALERTS	(TCPC_ALERT_RX_STATUS | TCPC_ALERT_RX_BUF_OVF)
#define SC2150A_ALERTS		(TCPC_ALERT_CC_STATUS | TCPC_ALERT_POWER_STATUS | \
				 TCPC_ALERT_TX_SUCCESS | TCPC_ALERT_TX_DISCARDED | \
				 TCPC_ALERT_TX_FAILED | TCPC_ALERT_RX_HARD_RST | \
				 TCPC_ALERT_FAULT | SC2150A_RX_ALERTS)

struct sc2150a {
	struct tcpc_dev tcpc;
	struct tcpm_port *port;
	struct i2c_client *client;
	struct regmap *map;
	struct regulator *vbus;
	/* Serialize RX_DETECT changes with the threaded FIFO reader. */
	struct mutex rx_lock;
	u8 rx_detect;
	bool bist;
	bool sourcing;
};

static struct sc2150a *to_sc2150a(struct tcpc_dev *tcpc)
{
	return container_of(tcpc, struct sc2150a, tcpc);
}

static int sc2150a_read16(struct sc2150a *sc, u8 reg, u16 *val)
{
	__le16 raw;
	int ret;

	ret = regmap_raw_read(sc->map, reg, &raw, sizeof(raw));
	if (!ret)
		*val = le16_to_cpu(raw);
	return ret;
}

static int sc2150a_write16(struct sc2150a *sc, u8 reg, u16 val)
{
	__le16 raw = cpu_to_le16(val);

	return regmap_raw_write(sc->map, reg, &raw, sizeof(raw));
}

static int sc2150a_check_id(struct sc2150a *sc)
{
	__le16 id[3];
	int ret;

	ret = regmap_raw_read(sc->map, TCPC_VENDOR_ID, id, sizeof(id));
	if (ret)
		return ret;
	if (le16_to_cpu(id[0]) != SC2150A_VID || le16_to_cpu(id[1]) != SC2150A_PID ||
	    le16_to_cpu(id[2]) != SC2150A_DID)
		return dev_err_probe(&sc->client->dev, -ENODEV,
				     "Unsupported TCPC %04x:%04x rev %04x\n",
				     le16_to_cpu(id[0]), le16_to_cpu(id[1]), le16_to_cpu(id[2]));
	return 0;
}

static int sc2150a_ack_fault(struct sc2150a *sc)
{
	unsigned int fault;
	int ret;

	ret = regmap_read(sc->map, TCPC_FAULT_STATUS, &fault);
	if (ret || !fault)
		return ret;

	if (fault & SC2150A_VCONN_OV) {
		ret = regmap_update_bits(sc->map, SC2150A_ANA_CTRL1, SC2150A_VCONN_DISCHARGE, 0);
		if (ret)
			return ret;
	}

	if (fault & ~TCPC_FAULT_STATUS_ALL_REG_RST_TO_DEFAULT)
		dev_warn_ratelimited(&sc->client->dev, "FAULT_STATUS %#x\n", fault);

	return regmap_write(sc->map, TCPC_FAULT_STATUS, fault);
}

static int sc2150a_vsafe_irq(struct sc2150a *sc, bool enable)
{
	return regmap_update_bits(sc->map, SC2150A_ANA_MASK, SC2150A_VBUS_80,
				  enable ? SC2150A_VBUS_80 : 0);
}

static int sc2150a_configure(struct sc2150a *sc)
{
	static const struct reg_sequence init[] = {
		{ SC2150A_ANA_MASK, 0 },
		{ SC2150A_ANA_CTRL3, SC2150A_I2C_RESET_EN },
		{ TCPC_ROLE_CTRL, FIELD_PREP_CONST(TCPC_ROLE_CTRL_CC1, TCPC_ROLE_CTRL_CC_RD) |
				  FIELD_PREP_CONST(TCPC_ROLE_CTRL_CC2, TCPC_ROLE_CTRL_CC_RD) },
		{ TCPC_COMMAND, TCPC_CMD_ENABLE_VBUS_DETECT },
		{ SC2150A_DRP_CTRL, 4 }, /* 51.2 ms + 4 * 6.4 ms */
		{ TCPC_POWER_STATUS_MASK, TCPC_POWER_STATUS_VBUS_PRES },
		{ TCPC_FAULT_STATUS_MASK, SC2150A_VCONN_OV | TCPC_FAULT_STATUS_VCONN_OC },
		{ SC2150A_ANA_CTRL2, SC2150A_SHUTDOWN_OFF },
	};
	unsigned int status;
	int ret;

	ret = regmap_read_poll_timeout(sc->map, TCPC_POWER_STATUS, status,
				       !(status & TCPC_POWER_STATUS_UNINIT), 10000, 2000000);
	if (ret)
		return ret;

	ret = sc2150a_write16(sc, TCPC_ALERT_MASK, 0);
	if (ret)
		return ret;
	ret = regmap_multi_reg_write(sc->map, init, ARRAY_SIZE(init));
	if (ret)
		return ret;
	/* Source for 330/1024 of each DRP period. */
	ret = sc2150a_write16(sc, SC2150A_DRP_DUTY, 330);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = sc2150a_ack_fault(sc);
	if (ret)
		return ret;
	ret = sc2150a_write16(sc, TCPC_ALERT, 0xffff);
	if (ret)
		return ret;
	ret = regmap_write(sc->map, SC2150A_ANA_INT, 0xff);
	if (ret)
		return ret;
	return sc2150a_vsafe_irq(sc, true);
}

static int sc2150a_init(struct tcpc_dev *tcpc)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	int ret;

	/* Probe checked the initial setup before registering with TCPM. */
	if (!sc->port)
		return 0;

	ret = sc2150a_configure(sc);
	if (!ret)
		ret = sc2150a_write16(sc, TCPC_ALERT_MASK, SC2150A_ALERTS);
	if (ret)
		dev_err_ratelimited(&sc->client->dev, "TCPC reinitialization failed: %d\n", ret);
	return ret;
}

static int sc2150a_get_vbus(struct tcpc_dev *tcpc)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	unsigned int status;
	int ret;

	ret = regmap_read(sc->map, TCPC_POWER_STATUS, &status);
	return ret ? ret : !!(status & TCPC_POWER_STATUS_VBUS_PRES);
}

static bool sc2150a_is_vsafe0v(struct tcpc_dev *tcpc)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	unsigned int status;

	return !regmap_read(sc->map, SC2150A_ANA_STATUS, &status) && (status & SC2150A_VBUS_80);
}

static int sc2150a_set_vbus(struct tcpc_dev *tcpc, bool on, bool charge)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	int ret;

	if (on == sc->sourcing)
		return 0;
	ret = on ? regulator_enable(sc->vbus) : regulator_disable(sc->vbus);
	if (!ret)
		sc->sourcing = on;
	return ret;
}

static int sc2150a_set_vconn(struct tcpc_dev *tcpc, bool on)
{
	struct sc2150a *sc = to_sc2150a(tcpc);

	return regmap_update_bits(sc->map, TCPC_POWER_CTRL, TCPC_POWER_CTRL_VCONN_ENABLE,
				  on ? TCPC_POWER_CTRL_VCONN_ENABLE : 0);
}

static u8 sc2150a_rp(enum typec_cc_status cc)
{
	switch (cc) {
	case TYPEC_CC_RP_3_0:
		return TCPC_ROLE_CTRL_RP_VAL_3_0;
	case TYPEC_CC_RP_1_5:
		return TCPC_ROLE_CTRL_RP_VAL_1_5;
	default:
		return TCPC_ROLE_CTRL_RP_VAL_DEF;
	}
}

static int sc2150a_set_role_ctrl(struct sc2150a *sc, u8 role)
{
	int ret;

	/* Avoid rewriting an unchanged ROLE_CTRL, as in topaz-t-oss. */
	ret = regmap_update_bits(sc->map, TCPC_ROLE_CTRL, GENMASK(6, 0), role);
	if (ret)
		return ret;

	/* Suppress vSafe0V interrupts while searching for a partner. */
	return sc2150a_vsafe_irq(sc, !(role & TCPC_ROLE_CTRL_DRP));
}

static int sc2150a_set_cc(struct tcpc_dev *tcpc, enum typec_cc_status cc)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	unsigned int power, ctrl;
	u8 term, role;
	int ret;

	switch (cc) {
	case TYPEC_CC_OPEN:
		term = TCPC_ROLE_CTRL_CC_OPEN;
		break;
	case TYPEC_CC_RA:
		term = TCPC_ROLE_CTRL_CC_RA;
		break;
	case TYPEC_CC_RD:
		term = TCPC_ROLE_CTRL_CC_RD;
		break;
	case TYPEC_CC_RP_DEF:
	case TYPEC_CC_RP_1_5:
	case TYPEC_CC_RP_3_0:
		term = TCPC_ROLE_CTRL_CC_RP;
		break;
	default:
		return -EINVAL;
	}

	role = FIELD_PREP(TCPC_ROLE_CTRL_RP_VAL, sc2150a_rp(cc)) |
	       FIELD_PREP(TCPC_ROLE_CTRL_CC1, term) | FIELD_PREP(TCPC_ROLE_CTRL_CC2, term);
	ret = regmap_read(sc->map, TCPC_POWER_CTRL, &power);
	if (ret)
		return ret;
	if (power & TCPC_POWER_CTRL_VCONN_ENABLE) {
		ret = regmap_read(sc->map, TCPC_TCPC_CTRL, &ctrl);
		if (ret)
			return ret;
		role |= ctrl & TCPC_TCPC_CTRL_ORIENTATION ? TCPC_ROLE_CTRL_CC1 : TCPC_ROLE_CTRL_CC2;
	}

	return sc2150a_set_role_ctrl(sc, role);
}

static int sc2150a_start_toggling(struct tcpc_dev *tcpc, enum typec_port_type type,
				  enum typec_cc_status cc)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	u8 role;
	int ret;

	if (type != TYPEC_PORT_DRP)
		return -EOPNOTSUPP;

	role = TCPC_ROLE_CTRL_DRP | FIELD_PREP(TCPC_ROLE_CTRL_RP_VAL, sc2150a_rp(cc)) |
	       FIELD_PREP(TCPC_ROLE_CTRL_CC1, TCPC_ROLE_CTRL_CC_RD) |
	       FIELD_PREP(TCPC_ROLE_CTRL_CC2, TCPC_ROLE_CTRL_CC_RD);
	ret = sc2150a_set_role_ctrl(sc, role);
	if (ret)
		return ret;
	ret = regmap_write(sc->map, TCPC_COMMAND, TCPC_CMD_LOOK4CONNECTION);
	if (ret)
		sc2150a_vsafe_irq(sc, true);
	return ret;
}

static int sc2150a_get_cc(struct tcpc_dev *tcpc, enum typec_cc_status *cc1,
			  enum typec_cc_status *cc2)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	unsigned int status, role;
	bool drp_sink;
	u8 a, b;
	int ret;

	ret = regmap_read(sc->map, TCPC_CC_STATUS, &status);
	if (ret)
		return ret;
	if (status & TCPC_CC_STATUS_TOGGLING) {
		*cc1 = TYPEC_CC_OPEN;
		*cc2 = TYPEC_CC_OPEN;
		return 0;
	}
	/* TCPM needs vSafe0V events again before it can attach as source. */
	ret = sc2150a_vsafe_irq(sc, true);
	if (ret)
		return ret;
	ret = regmap_read(sc->map, TCPC_ROLE_CTRL, &role);
	if (ret)
		return ret;

	a = FIELD_GET(TCPC_CC_STATUS_CC1, status);
	b = FIELD_GET(TCPC_CC_STATUS_CC2, status);
	drp_sink = (role & TCPC_ROLE_CTRL_DRP) && (status & TCPC_CC_STATUS_TERM);
	/* Xiaomi's DRP sink workaround for a spurious weak second termination. */
	if (drp_sink && a + b > 2) {
		if (a == 1)
			a = 0;
		if (b == 1)
			b = 0;
	}

	*cc1 = tcpci_to_typec_cc(a, drp_sink || tcpc_presenting_rd(role, CC1));
	*cc2 = tcpci_to_typec_cc(b, drp_sink || tcpc_presenting_rd(role, CC2));
	return 0;
}

static int sc2150a_set_polarity(struct tcpc_dev *tcpc, enum typec_cc_polarity polarity)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	bool cc2 = polarity == TYPEC_POLARITY_CC2;
	unsigned int role, status;
	u8 term;
	int ret;

	ret = regmap_read(sc->map, TCPC_ROLE_CTRL, &role);
	if (ret)
		return ret;
	if (role & TCPC_ROLE_CTRL_DRP) {
		ret = regmap_read(sc->map, TCPC_CC_STATUS, &status);
		if (ret)
			return ret;
		term = status & TCPC_CC_STATUS_TERM ? TCPC_ROLE_CTRL_CC_RD : TCPC_ROLE_CTRL_CC_RP;
		role &= TCPC_ROLE_CTRL_RP_VAL;
		role |= FIELD_PREP(TCPC_ROLE_CTRL_CC1, term) | FIELD_PREP(TCPC_ROLE_CTRL_CC2, term);
	}
	/* Leave the unused pin open for VCONN. */
	role |= cc2 ? TCPC_ROLE_CTRL_CC1 : TCPC_ROLE_CTRL_CC2;
	ret = sc2150a_set_role_ctrl(sc, role);
	if (ret)
		return ret;
	return regmap_update_bits(sc->map, TCPC_TCPC_CTRL, TCPC_TCPC_CTRL_ORIENTATION,
				  cc2 ? TCPC_TCPC_CTRL_ORIENTATION : 0);
}

static int sc2150a_set_roles(struct tcpc_dev *tcpc, bool attached, enum typec_role role,
			     enum typec_data_role data)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	u8 header = FIELD_PREP(TCPC_MSG_HDR_INFO_REV, PD_REV20);

	if (role == TYPEC_SOURCE)
		header |= TCPC_MSG_HDR_INFO_PWR_ROLE;
	if (data == TYPEC_HOST)
		header |= TCPC_MSG_HDR_INFO_DATA_ROLE;

	return regmap_write(sc->map, TCPC_MSG_HDR_INFO, header);
}

static int sc2150a_set_pd_rx(struct tcpc_dev *tcpc, bool on)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	u8 detect = on ? TCPC_RX_DETECT_SOP | TCPC_RX_DETECT_HARD_RESET : 0;
	int ret;

	mutex_lock(&sc->rx_lock);
	ret = regmap_write(sc->map, TCPC_RX_DETECT, detect);
	if (!ret)
		sc->rx_detect = detect;
	mutex_unlock(&sc->rx_lock);
	return ret;
}

static int sc2150a_set_bist(struct tcpc_dev *tcpc, bool on)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	int ret;

	mutex_lock(&sc->rx_lock);
	ret = regmap_update_bits(sc->map, TCPC_TCPC_CTRL, TCPC_TCPC_CTRL_BIST_TM,
				 on ? TCPC_TCPC_CTRL_BIST_TM : 0);
	if (!ret)
		sc->bist = on;
	mutex_unlock(&sc->rx_lock);
	return ret;
}

static int sc2150a_transmit(struct tcpc_dev *tcpc, enum tcpm_transmit_type type,
			    const struct pd_message *msg, unsigned int negotiated_rev)
{
	struct sc2150a *sc = to_sc2150a(tcpc);
	u8 buf[2 + sizeof(msg->header) + sizeof(msg->payload) + SC2150A_CRC_LEN] = {};
	unsigned int retries = negotiated_rev > PD_REV20 ? 2 : 3;
	int ret, count;

	if (type < TCPC_TX_HARD_RESET) {
		if (!msg)
			return -EINVAL;
		count = sizeof(msg->header) + pd_header_cnt_le(msg->header) * sizeof(u32);
		/*
		 * Unlike TCPCI, the count includes space for the hardware CRC.
		 * Send the entire FIFO in one transfer, including four zeroed
		 * bytes even for a seven-object packet (36 bytes on the bus).
		 */
		buf[0] = TCPC_TX_BYTE_CNT;
		buf[1] = count + SC2150A_CRC_LEN;
		memcpy(buf + 2, msg, count);
		ret = i2c_master_send(sc->client, buf, buf[1] + 2);
		if (ret < 0)
			return ret;
		if (ret != buf[1] + 2)
			return -EIO;
	}

	return regmap_write(sc->map, TCPC_TRANSMIT, FIELD_PREP(TCPC_TRANSMIT_RETRY, retries) |
			    FIELD_PREP(TCPC_TRANSMIT_TYPE, type));
}

static int sc2150a_read_message(struct sc2150a *sc, struct pd_message *msg, bool *valid)
{
	u8 hdr[4];
	unsigned int len;
	int ret;

	ret = regmap_raw_read(sc->map, TCPC_RX_BYTE_CNT, hdr, sizeof(hdr));
	if (ret)
		return ret;

	memcpy(&msg->header, hdr + 2, sizeof(msg->header));
	len = pd_header_cnt_le(msg->header) * sizeof(u32);
	/* The RX count includes the frame type and header, but no CRC. */
	if (hdr[0] != len + 3 || len > sizeof(msg->payload) ||
	    (hdr[1] & TCPC_RX_BUF_FRAME_TYPE_MASK) != TCPC_RX_BUF_FRAME_TYPE_SOP)
		return 0;
	*valid = true;
	if (!len)
		return 0;

	return regmap_raw_read(sc->map, TCPC_RX_DATA, msg->payload, len);
}

static int sc2150a_receive(struct sc2150a *sc, u16 alert)
{
	struct pd_message msg = {};
	bool valid = false, deliver = false;
	bool hold;
	int ret;

	mutex_lock(&sc->rx_lock);
	/* Keep hard reset detection active while reading the single FIFO. */
	hold = sc->rx_detect && !sc->bist;
	if (hold) {
		ret = regmap_write(sc->map, TCPC_RX_DETECT, TCPC_RX_DETECT_HARD_RESET);
		if (ret)
			goto out;
	}

	ret = sc2150a_read_message(sc, &msg, &valid);
	if (hold) {
		int restore = regmap_write(sc->map, TCPC_RX_DETECT, sc->rx_detect);

		if (restore)
			ret = restore;
	}
	/* Leave the message pending on a bus error. Drain malformed packets. */
	if (ret)
		goto out;
	if (!valid)
		dev_warn_ratelimited(&sc->client->dev, "Invalid PD frame\n");
	deliver = valid && (sc->rx_detect & TCPC_RX_DETECT_SOP);
	ret = sc2150a_write16(sc, TCPC_ALERT, alert & SC2150A_RX_ALERTS);
out:
	mutex_unlock(&sc->rx_lock);
	if (!ret && deliver)
		tcpm_pd_receive(sc->port, &msg, TCPC_TX_SOP);
	return ret;
}

static irqreturn_t sc2150a_irq(int irq, void *data)
{
	struct sc2150a *sc = data;
	unsigned int ana = 0, mask;
	bool handled = false;
	u16 alert = 0, clear;
	int ret;

	/*
	 * Both latches drive the same active-low line. Read ANA_INT even
	 * when ALERT is zero. Take one snapshot per invocation so a stuck
	 * source cannot spin forever in the threaded handler.
	 */
	ret = sc2150a_read16(sc, TCPC_ALERT, &alert);
	if (ret)
		goto err;
	ret = regmap_read(sc->map, SC2150A_ANA_INT, &ana);
	if (ret)
		goto err;
	dev_dbg_ratelimited(&sc->client->dev, "IRQ %d ALERT %#x ANA_INT %#x\n",
			    irq, alert, ana);
	if (!alert && !ana) {
		dev_warn_ratelimited(&sc->client->dev, "IRQ %d with both latches empty\n", irq);
		return IRQ_NONE;
	}

	if (ana) {
		ret = regmap_write(sc->map, SC2150A_ANA_INT, ana);
		if (ret)
			goto err;
		if (ana & SC2150A_VBUS_80)
			tcpm_vbus_change(sc->port);
		handled = true;
	}
	if (alert & TCPC_ALERT_FAULT) {
		ret = sc2150a_ack_fault(sc);
		if (ret)
			goto err;
	}
	if (alert & TCPC_ALERT_POWER_STATUS) {
		ret = regmap_read(sc->map, TCPC_POWER_STATUS_MASK, &mask);
		if (ret)
			goto err;
		if (mask == 0xff) {
			tcpm_tcpc_reset(sc->port);
			return IRQ_HANDLED;
		}
	}

	clear = alert & ~SC2150A_RX_ALERTS;
	if (alert & TCPC_ALERT_RX_BUF_OVF) {
		dev_warn_ratelimited(&sc->client->dev, "RX buffer overflow\n");
		/* TCPCI 4.7.5 requires a combined W1C even on an empty FIFO. */
		if (!(alert & TCPC_ALERT_RX_STATUS))
			clear |= SC2150A_RX_ALERTS;
	}
	if (clear) {
		ret = sc2150a_write16(sc, TCPC_ALERT, clear);
		if (ret)
			goto err;
		handled = true;
	}

	if (alert & TCPC_ALERT_CC_STATUS)
		tcpm_cc_change(sc->port);
	if ((alert & TCPC_ALERT_POWER_STATUS) && !(ana & SC2150A_VBUS_80))
		tcpm_vbus_change(sc->port);
	if (alert & TCPC_ALERT_TX_SUCCESS)
		tcpm_pd_transmit_complete(sc->port, TCPC_TX_SUCCESS);
	else if (alert & TCPC_ALERT_TX_DISCARDED)
		tcpm_pd_transmit_complete(sc->port, TCPC_TX_DISCARDED);
	else if (alert & TCPC_ALERT_TX_FAILED)
		tcpm_pd_transmit_complete(sc->port, TCPC_TX_FAILED);

	if (alert & TCPC_ALERT_RX_HARD_RST)
		tcpm_pd_hard_reset(sc->port);
	if (alert & TCPC_ALERT_RX_STATUS) {
		ret = sc2150a_receive(sc, alert);
		if (ret)
			goto err;
		handled = true;
	}
	return IRQ_RETVAL(handled);

err:
	dev_err_ratelimited(&sc->client->dev, "IRQ %d ALERT %#x ANA_INT %#x: %d\n",
			    irq, alert, ana, ret);
	return IRQ_RETVAL(handled);
}

static void sc2150a_unregister(void *data)
{
	struct sc2150a *sc = data;

	sc2150a_write16(sc, TCPC_ALERT_MASK, 0);
	regmap_write(sc->map, SC2150A_ANA_MASK, 0);
	tcpm_unregister_port(sc->port);
	fwnode_handle_put(sc->tcpc.fwnode);
}

static void sc2150a_disable_wake(void *data)
{
	struct sc2150a *sc = data;

	disable_irq_wake(sc->client->irq);
}

int sc2150a_register_port(struct i2c_client *client, struct regmap *map)
{
	struct device *dev = &client->dev;
	struct sc2150a *sc;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -EOPNOTSUPP, "PD FIFO requires raw I2C\n");
	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "Missing TCPC IRQ\n");

	sc = devm_kzalloc_obj(dev, *sc);
	if (!sc)
		return -ENOMEM;
	sc->client = client;
	sc->map = map;
	mutex_init(&sc->rx_lock);

	ret = sc2150a_check_id(sc);
	if (ret)
		return ret;
	sc->vbus = devm_regulator_get(dev, "vbus");
	if (IS_ERR(sc->vbus))
		return dev_err_probe(dev, PTR_ERR(sc->vbus), "Failed to get VBUS supply\n");

	ret = regmap_write(map, SC2150A_SW_RESET, 1);
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	ret = sc2150a_configure(sc);
	if (ret)
		return dev_err_probe(dev, ret, "SC2150A setup failed\n");

	sc->tcpc.init = sc2150a_init;
	sc->tcpc.get_vbus = sc2150a_get_vbus;
	sc->tcpc.is_vbus_vsafe0v = sc2150a_is_vsafe0v;
	sc->tcpc.set_vbus = sc2150a_set_vbus;
	sc->tcpc.set_vconn = sc2150a_set_vconn;
	sc->tcpc.set_cc = sc2150a_set_cc;
	sc->tcpc.get_cc = sc2150a_get_cc;
	sc->tcpc.set_polarity = sc2150a_set_polarity;
	sc->tcpc.start_toggling = sc2150a_start_toggling;
	sc->tcpc.set_pd_rx = sc2150a_set_pd_rx;
	sc->tcpc.set_roles = sc2150a_set_roles;
	sc->tcpc.pd_transmit = sc2150a_transmit;
	sc->tcpc.set_bist_data = sc2150a_set_bist;
	sc->tcpc.fwnode = device_get_named_child_node(dev, "connector");
	if (!sc->tcpc.fwnode)
		return dev_err_probe(dev, -EINVAL, "Missing connector\n");

	sc->port = tcpm_register_port(dev, &sc->tcpc);
	if (IS_ERR(sc->port)) {
		fwnode_handle_put(sc->tcpc.fwnode);
		return dev_err_probe(dev, PTR_ERR(sc->port), "TCPM registration failed\n");
	}
	ret = devm_add_action_or_reset(dev, sc2150a_unregister, sc);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, client->irq, NULL, sc2150a_irq,
					IRQF_ONESHOT | IRQF_TRIGGER_LOW, dev_name(dev), sc);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request TCPC IRQ\n");
	ret = sc2150a_write16(sc, TCPC_ALERT_MASK, SC2150A_ALERTS);
	if (ret)
		return ret;
	ret = enable_irq_wake(client->irq);
	if (!ret) {
		ret = devm_add_action_or_reset(dev, sc2150a_disable_wake, sc);
		if (ret)
			return ret;
	} else {
		dev_warn(dev, "IRQ wake unavailable: %d\n", ret);
	}

	dev_info(dev, "Southchip SC2150A 311c:2150 rev 0000, IRQ %d\n", client->irq);
	return 0;
}
EXPORT_SYMBOL_GPL(sc2150a_register_port);

static int sc2150a_probe(struct i2c_client *client)
{
	static const struct regmap_config config = {
		.reg_bits = 8,
		.val_bits = 8,
		.max_register = 0xff,
	};
	struct regmap *map;

	map = devm_regmap_init_i2c(client, &config);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return sc2150a_register_port(client, map);
}

static const struct of_device_id sc2150a_of_match[] = {
	{ .compatible = "southchip,sc2150a" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2150a_of_match);

static const struct i2c_device_id sc2150a_ids[] = {
	{ .name = "sc2150a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc2150a_ids);

static struct i2c_driver sc2150a_driver = {
	.driver = {
		.name = "sc2150a",
		.of_match_table = sc2150a_of_match,
	},
	.probe = sc2150a_probe,
	.id_table = sc2150a_ids,
};
module_i2c_driver(sc2150a_driver);

MODULE_DESCRIPTION("Southchip SC2150A USB Type-C port controller");
MODULE_LICENSE("GPL");
