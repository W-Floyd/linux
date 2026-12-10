// SPDX-License-Identifier: GPL-2.0
/*
 * SiW (Silicon Works) SW17700 touchscreen controller, the touch of LG
 * Display's automotive panels (LA123WF7, LA103WF5) behind a display SerDes.
 *
 * Protocol from SiW's GPL driver (github.com/siw-touch/touch_auto): 32-bit
 * registers at word addresses, a 2-byte header naming the address, then a
 * repeated-start read or the data. Only finger reporting: no firmware
 * update, self-test, LPWG or the vendor's SerDes recovery.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/unaligned.h>

#define SW17700_CHIP_ID		0x100	/* "1770", ASCII from the MSB */
#define SW17700_TC_IC_STATUS	0x200	/* the report: three words, then fingers */
#define SW17700_TC_STS		0x201
#define SW17700_TC_VERSION	0x242
#define SW17700_TC_DEVICE_CTL	0xc00
#define SW17700_TC_INTR_CTL	0xc01
#define SW17700_TC_DRIVE_CTL	0xc03

/* U3 (display on) driving: SiW's DISP_U3 | MODE_6LHB | START, SW17700's U3 bit 7. */
#define SW17700_DRIVE_U3	0x85

#define SW17700_RD_LONG		0x20	/* header flag for reads over 4 bytes */
#define SW17700_WR		0x40

#define SW17700_HDR_SIZE	12
#define SW17700_PKT_SIZE	12
#define SW17700_MAX_FINGERS	10

/* ic_status bits SiW's driver treats as errors (status mask type 5). */
#define SW17700_IC_ERROR	(BIT(3) | BIT(1))

enum sw17700_event {
	SW17700_EV_IDLE,
	SW17700_EV_DOWN,
	SW17700_EV_MOVE,
	SW17700_EV_UP,
};

struct sw17700 {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset;
	u8 buf[SW17700_HDR_SIZE + SW17700_PKT_SIZE * SW17700_MAX_FINGERS];
};

static int sw17700_read(struct sw17700 *ts, u16 addr, void *data, u16 len)
{
	u8 hdr[2] = {
		(len > 4 ? SW17700_RD_LONG : 0) | ((addr >> 8) & 0x0f),
		addr & 0xff,
	};
	struct i2c_msg msgs[] = {
		{ .addr = ts->client->addr, .len = sizeof(hdr), .buf = hdr },
		{ .addr = ts->client->addr, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	int ret;

	ret = i2c_transfer(ts->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int sw17700_read_u32(struct sw17700 *ts, u16 addr, u32 *val)
{
	__le32 v;
	int ret;

	ret = sw17700_read(ts, addr, &v, sizeof(v));
	if (!ret)
		*val = le32_to_cpu(v);
	return ret;
}

static int sw17700_write_u32(struct sw17700 *ts, u16 addr, u32 val)
{
	u8 buf[6] = { SW17700_WR | ((addr >> 8) & 0x0f), addr & 0xff };
	int ret;

	put_unaligned_le32(val, &buf[2]);
	ret = i2c_master_send(ts->client, buf, sizeof(buf));
	if (ret < 0)
		return ret;
	return ret == sizeof(buf) ? 0 : -EIO;
}

/*
 * A Mobis unit drives the controller's CE from a GPIO of the display
 * deserializer (mobis,ce-des: its I2C address and the pin's GPIO_A register),
 * as the stock driver does: 0x90 raises it, 0x80 lowers it. Raised only from
 * exactly 0x80, the low the stock driver leaves at power-off, so a unit
 * whose deserializer pin is something else is left alone.
 */
static int sw17700_release_ce(struct sw17700 *ts)
{
	struct device *dev = &ts->client->dev;
	u32 des[2];
	u8 reg[2], val, wr[3];
	struct i2c_msg msgs[] = {
		{ .len = sizeof(reg), .buf = reg },
		{ .flags = I2C_M_RD, .len = 1, .buf = &val },
	};
	int ret;

	if (of_property_read_u32_array(dev->of_node, "mobis,ce-des", des, 2))
		return -ENODEV;

	put_unaligned_be16(des[1], reg);
	msgs[0].addr = msgs[1].addr = des[0];
	ret = i2c_transfer(ts->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs)) {
		dev_info(dev, "deserializer 0x%02x: no answer (%d)\n", des[0], ret);
		return ret < 0 ? ret : -EIO;
	}
	if (val != 0x80) {
		dev_info(dev, "CE pin 0x%04x is %02x: not raised\n", des[1], val);
		return -ENODEV;
	}

	wr[0] = reg[0];
	wr[1] = reg[1];
	wr[2] = 0x90;
	msgs[0].len = sizeof(wr);
	msgs[0].buf = wr;
	ret = i2c_transfer(ts->client->adapter, msgs, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;

	dev_info(dev, "CE raised on deserializer 0x%02x\n", des[0]);
	msleep(210);	/* SiW's hw_reset_delay */
	return 0;
}

static void sw17700_report(struct sw17700 *ts, const u8 *pkt, int count)
{
	int i;

	for (i = 0; i < count; i++, pkt += SW17700_PKT_SIZE) {
		unsigned int event = pkt[0] >> 4;
		unsigned int id = pkt[1];

		if (id >= SW17700_MAX_FINGERS)
			continue;
		if (event != SW17700_EV_DOWN && event != SW17700_EV_MOVE)
			continue;

		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop,
				       get_unaligned_le16(&pkt[2]),
				       get_unaligned_le16(&pkt[4]), true);
		input_report_abs(ts->input, ABS_MT_PRESSURE, pkt[6]);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
				 get_unaligned_le16(&pkt[8]));
		input_report_abs(ts->input, ABS_MT_TOUCH_MINOR,
				 get_unaligned_le16(&pkt[10]));
	}

	/* Fingers not reported this frame are lifted. */
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static irqreturn_t sw17700_irq(int irq, void *dev_id)
{
	struct sw17700 *ts = dev_id;
	struct device *dev = &ts->client->dev;
	u8 *buf = ts->buf;
	u32 ic_status;
	int count;
	int ret;

	/* The header and the first finger in one read, as SiW's flex report. */
	ret = sw17700_read(ts, SW17700_TC_IC_STATUS, buf,
			   SW17700_HDR_SIZE + SW17700_PKT_SIZE);
	if (ret) {
		dev_err_ratelimited(dev, "report read failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	ic_status = get_unaligned_le32(&buf[0]);
	if (ic_status & SW17700_IC_ERROR)
		dev_warn_ratelimited(dev, "ic_status %08x, tc_status %08x\n",
				     ic_status, get_unaligned_le32(&buf[4]));

	/* Word 2: wakeup type in bits 7:0 (0 is a touch report), count in 12:8. */
	if (buf[8] != 0)
		return IRQ_HANDLED;

	count = buf[9] & 0x1f;
	if (count > SW17700_MAX_FINGERS) {
		dev_warn_ratelimited(dev, "touch count %d\n", count);
		return IRQ_HANDLED;
	}

	if (count > 1) {
		ret = sw17700_read(ts,
				   SW17700_TC_IC_STATUS +
				   (SW17700_HDR_SIZE + SW17700_PKT_SIZE) / 4,
				   &buf[SW17700_HDR_SIZE + SW17700_PKT_SIZE],
				   SW17700_PKT_SIZE * (count - 1));
		if (ret) {
			dev_err_ratelimited(dev, "report read failed: %d\n", ret);
			return IRQ_HANDLED;
		}
	}

	sw17700_report(ts, &buf[SW17700_HDR_SIZE], count);

	return IRQ_HANDLED;
}

/*
 * Starts touch scanning unless the controller is already running, as the
 * stock system leaves it when its driver is unbound before kexec.
 */
static int sw17700_start(struct sw17700 *ts)
{
	struct device *dev = &ts->client->dev;
	u32 sts, running;
	int ret;

	ret = sw17700_read_u32(ts, SW17700_TC_STS, &sts);
	if (ret)
		return ret;

	/* SiW's running status: 0, 0x0f and 0x10 mean not driving. */
	running = sts & 0x1f;
	if (running && running != 0x0f && running != 0x10) {
		dev_info(dev, "already driving, tc_status %08x\n", sts);
		return 0;
	}

	ret = sw17700_write_u32(ts, SW17700_TC_DEVICE_CTL, 1);
	if (!ret)
		ret = sw17700_write_u32(ts, SW17700_TC_INTR_CTL, 1);
	if (!ret)
		ret = sw17700_write_u32(ts, SW17700_TC_DRIVE_CTL, SW17700_DRIVE_U3);
	if (ret)
		return ret;

	msleep(20);

	ret = sw17700_read_u32(ts, SW17700_TC_STS, &sts);
	if (ret)
		return ret;
	dev_info(dev, "driving started, tc_status %08x\n", sts);

	return 0;
}

static int sw17700_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sw17700 *ts;
	u32 id, version;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;

	/*
	 * Released if held, never pulsed: a reset makes the controller
	 * reload its configuration while the SerDes link is live.
	 */
	ts->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "reset gpio\n");
	if (ts->reset)
		msleep(210);	/* SiW's hw_reset_delay */

	ret = sw17700_read_u32(ts, SW17700_CHIP_ID, &id);
	if (ret && !sw17700_release_ce(ts))
		ret = sw17700_read_u32(ts, SW17700_CHIP_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "chip id read failed\n");
	if (id != 0x31373730)	/* "1770" */
		return dev_err_probe(dev, -ENODEV, "unknown chip id %08x\n", id);

	if (!sw17700_read_u32(ts, SW17700_TC_VERSION, &version))
		dev_info(dev, "SW17700, firmware %08x\n", version);

	ret = sw17700_start(ts);
	if (ret)
		return dev_err_probe(dev, ret, "start failed\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "SiW SW17700 Touchscreen";
	ts->input->id.bustype = BUS_I2C;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 1920 - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 720 - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 15, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 15, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ret = input_mt_init_slots(ts->input, SW17700_MAX_FINGERS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, client->irq, NULL, sw17700_irq,
					 IRQF_ONESHOT, client->name, ts);
}

static const struct of_device_id sw17700_of_match[] = {
	{ .compatible = "siw,sw17700" },
	{ }
};
MODULE_DEVICE_TABLE(of, sw17700_of_match);

static const struct i2c_device_id sw17700_id[] = {
	{ "sw17700" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sw17700_id);

static struct i2c_driver sw17700_driver = {
	.driver = {
		.name = "siw-sw17700",
		.of_match_table = sw17700_of_match,
	},
	.probe = sw17700_probe,
	.id_table = sw17700_id,
};
module_i2c_driver(sw17700_driver);

MODULE_DESCRIPTION("SiW SW17700 touchscreen driver");
MODULE_LICENSE("GPL");
