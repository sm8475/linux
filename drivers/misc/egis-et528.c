// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power and reset of the Egis ET528 optical fingerprint sensor
 *
 * The SPI bus of the sensor belongs to the secure world (QSEE): only the
 * trusted application of the sensor's vendor talks to it, and images never
 * reach Linux. What is left for Linux is one supply and the reset line.
 *
 * The character device has the name and the ioctls that the vendor's library
 * expects, as in Motorola's etxxx_fp driver (GPL-2.0). The library asks for
 * more there, such as wake locks and SPI clocks, which did nothing for this
 * sensor or which it does not need: a finger is reported by the touchscreen.
 * Those requests are answered with success and do nothing.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>

/* The numbers are plain, without direction or size. */
#define ET528_IOC_RESET			0x04
#define ET528_IOC_POWER			0x05
#define ET528_IOC_RESET_SET		0x07
#define ET528_IOC_FREE_RESOURCE		0x12

struct et528_ioc_arg {
	__u32 value;
	__u32 unused[3];
};

/* From Motorola's driver */
#define ET528_POWER_ON_MS		4
#define ET528_POWER_OFF_MS		50
#define ET528_RESET_MS			4
#define ET528_BOOT_MS			6

struct et528 {
	struct device *dev;
	struct miscdevice misc;
	struct regulator *vcc;
	struct gpio_desc *reset;
	struct mutex lock;	/* users and powered, and the order of changes */
	unsigned int users;
	bool powered;
};

static int et528_set_power(struct et528 *fp, bool on)
{
	int ret;

	lockdep_assert_held(&fp->lock);

	if (fp->powered == on)
		return 0;

	if (on) {
		ret = regulator_enable(fp->vcc);
		if (ret)
			return ret;
		fp->powered = true;
		msleep(ET528_POWER_ON_MS);
		return 0;
	}

	/* No voltage on the pin of an unpowered chip */
	gpiod_set_value_cansleep(fp->reset, 1);
	ret = regulator_disable(fp->vcc);
	if (ret)
		return ret;
	fp->powered = false;
	msleep(ET528_POWER_OFF_MS);
	return 0;
}

/* Take the chip out of reset only while it has power. */
static int et528_set_reset(struct et528 *fp, bool in_reset)
{
	lockdep_assert_held(&fp->lock);

	if (!in_reset && !fp->powered)
		return -EPERM;
	return gpiod_set_value_cansleep(fp->reset, in_reset);
}

static long et528_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct et528 *fp = container_of(file->private_data, struct et528, misc);
	struct et528_ioc_arg req = {};
	int ret;

	if ((cmd == ET528_IOC_POWER || cmd == ET528_IOC_RESET_SET) &&
	    copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	guard(mutex)(&fp->lock);

	switch (cmd) {
	case ET528_IOC_POWER:
		return et528_set_power(fp, req.value);
	case ET528_IOC_RESET_SET:
		/* The value is the level of the active-low line. */
		return et528_set_reset(fp, !req.value);
	case ET528_IOC_RESET:
		ret = et528_set_reset(fp, true);
		if (ret)
			return ret;
		msleep(ET528_RESET_MS);
		ret = et528_set_reset(fp, false);
		if (ret)
			return ret;
		msleep(ET528_BOOT_MS);
		return 0;
	case ET528_IOC_FREE_RESOURCE:
		return et528_set_power(fp, false);
	default:
		return 0;
	}
}

static int et528_open(struct inode *inode, struct file *file)
{
	struct et528 *fp = container_of(file->private_data, struct et528, misc);

	guard(mutex)(&fp->lock);
	fp->users++;
	return 0;
}

static int et528_release(struct inode *inode, struct file *file)
{
	struct et528 *fp = container_of(file->private_data, struct et528, misc);

	guard(mutex)(&fp->lock);
	if (!--fp->users && et528_set_power(fp, false))
		dev_err(fp->dev, "failed to turn the supply off\n");
	return 0;
}

static const struct file_operations et528_fops = {
	.owner = THIS_MODULE,
	.open = et528_open,
	.release = et528_release,
	.unlocked_ioctl = et528_ioctl,
};

static int et528_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct et528 *fp;
	int ret;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	fp->dev = dev;
	platform_set_drvdata(pdev, fp);
	ret = devm_mutex_init(dev, &fp->lock);
	if (ret)
		return ret;

	fp->vcc = devm_regulator_get(dev, "vcc");
	if (IS_ERR(fp->vcc))
		return dev_err_probe(dev, PTR_ERR(fp->vcc), "no supply\n");

	/* Motorola's device tree: 100 mA */
	ret = regulator_set_load(fp->vcc, 100000);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set the supply's load\n");

	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset), "no reset line\n");

	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.name = "esfp0";
	fp->misc.fops = &et528_fops;
	fp->misc.parent = dev;

	return misc_register(&fp->misc);
}

static void et528_remove(struct platform_device *pdev)
{
	struct et528 *fp = platform_get_drvdata(pdev);

	misc_deregister(&fp->misc);
}

static const struct of_device_id et528_of_match[] = {
	{ .compatible = "egistec,et528" },
	{ }
};
MODULE_DEVICE_TABLE(of, et528_of_match);

static struct platform_driver et528_driver = {
	.probe = et528_probe,
	.remove = et528_remove,
	.driver = {
		.name = "egis-et528",
		.of_match_table = et528_of_match,
		/* A device node can stay open after an unbind. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(et528_driver);

MODULE_DESCRIPTION("Power and reset of the Egis ET528 fingerprint sensor");
MODULE_LICENSE("GPL");
