// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi SIM tray status
 *
 * The SIM tray carries a single detect line that the board wire-ORs into a
 * GPIO.  Nothing in the SoC needs it: the modem reports insertions over UIM
 * slot status indications of its own.  What the line adds is a state that is
 * available before the modem is up, which is the case the modem cannot cover,
 * because a card inserted while the modem is wedged never produces an
 * indication.
 *
 * The vendor exposes the raw level and reads it from userspace; keep that ABI
 * so the same tooling works, but also wake a poll() on every edge so a reader
 * does not have to spin.
 *
 * Forward-ported from the vendor tree; original author Tao Jun
 * <taojun@xiaomi.com>.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

struct simtray_data {
	struct gpio_desc *status_gpio;
};

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct simtray_data *data = dev_get_drvdata(dev);
	int status;

	/*
	 * The vendor sysfs ABI reports the electrical level, not the logical
	 * state after the device tree polarity is applied, so readers that were
	 * written against the vendor kernel keep seeing the same numbers.
	 */
	status = gpiod_get_raw_value_cansleep(data->status_gpio);
	if (status < 0)
		return status;

	return sysfs_emit(buf, "%d\n", status);
}
static DEVICE_ATTR_RO(status);

static struct attribute *simtray_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(simtray);

static irqreturn_t simtray_irq(int irq, void *data)
{
	struct device *dev = data;

	/*
	 * Both edges matter: the tray is either seated or it is not, and the
	 * line is the only thing that says which.  There is no state to keep,
	 * so a reader just needs to be told to look again.
	 */
	sysfs_notify(&dev->kobj, NULL, "status");

	return IRQ_HANDLED;
}

static int simtray_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct simtray_data *data;
	int irq, ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	/* The GPIO consumer also accepts the vendor's singular "status-gpio". */
	data->status_gpio = devm_gpiod_get(dev, "status", GPIOD_IN);
	if (IS_ERR(data->status_gpio))
		return dev_err_probe(dev, PTR_ERR(data->status_gpio),
				     "failed to acquire SIM tray status GPIO\n");

	platform_set_drvdata(pdev, data);

	/*
	 * The interrupt is a convenience, not a requirement: without it the
	 * attribute still reports the level correctly, a reader just has to
	 * poll.  Do not fail the probe over it.
	 */
	irq = gpiod_to_irq(data->status_gpio);
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL, simtray_irq,
						IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						"simtray-status", dev);
		if (ret)
			dev_warn(dev, "SIM tray GPIO cannot notify (%d), polling only\n",
				 ret);
	} else {
		dev_warn(dev, "SIM tray GPIO has no interrupt, polling only\n");
	}

	return 0;
}

static const struct of_device_id simtray_of_match[] = {
	{ .compatible = "xiaomi,simtray-status" },
	{ }
};
MODULE_DEVICE_TABLE(of, simtray_of_match);

static struct platform_driver simtray_driver = {
	.probe = simtray_probe,
	.driver = {
		.name = "simtray-status",
		.of_match_table = simtray_of_match,
		.dev_groups = simtray_groups,
	},
};
module_platform_driver(simtray_driver);

MODULE_AUTHOR("Tao Jun <taojun@xiaomi.com>");
MODULE_DESCRIPTION("Xiaomi SIM tray status");
MODULE_LICENSE("GPL");
