// SPDX-License-Identifier: GPL-2.0
/*
 * ST54SPI GPIO driver (stm_st54se_gpio)
 * Copyright (C) 2022 STMicroelectronics S.A.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/ioctl.h>

#define DRIVER_VERSION "1.0"
#define ST54SPI_GPIO_DEV_NAME "st54spi_gpio"

#define ST54SPI_Magic 0xEB
#define ST54SPI_GET_PWR _IOW(ST54SPI_Magic, 0x01, unsigned int)
#define ST54SPI_SET_PWR _IOW(ST54SPI_Magic, 0x02, unsigned int)

struct st54spi_gpio_dev {
	dev_t devno;
	struct cdev cdev;
	struct class *class;
	struct device *dev;
	struct platform_device *pdev;
	int power_nreset_gpio;
};

static int st54spi_gpio_dev_open(struct inode *inode, struct file *filp)
{
	struct st54spi_gpio_dev *st54spi_gpio_dev =
		container_of(inode->i_cdev, struct st54spi_gpio_dev, cdev);

	pr_info("%s : Device File Opened\n", __func__);
	if (!st54spi_gpio_dev) {
		pr_err("%s ENODEV NULL\n", __func__);
		return -ENODEV;
	}
	filp->private_data = st54spi_gpio_dev;
	return 0;
}

static int st54spi_gpio_dev_release(struct inode *inode, struct file *filp)
{
	pr_info("%s: Device File Closed\n", __func__);
	filp->private_data = NULL;
	return 0;
}

static long st54spi_gpio_dev_ioctl(struct file *filp, unsigned int cmd,
				   unsigned long arg)
{
	struct st54spi_gpio_dev *st54spi_gpio_dev = filp->private_data;

	if (!st54spi_gpio_dev) {
		pr_err("%s ENODEV! st54spi_gpio_dev is NULL\n", __func__);
		return -ENODEV;
	}

	if (cmd == ST54SPI_SET_PWR) {
		if (arg > 1) {
			pr_err("%s bad arg %lu\n", __func__, arg);
			return -ENOIOCTLCMD;
		}
		gpiod_set_raw_value(gpio_to_desc(st54spi_gpio_dev->power_nreset_gpio),
				    (int)arg);
		if (arg == 0)
			usleep_range(3000, 3001);
		return 0;
	} else if (cmd == ST54SPI_GET_PWR) {
		return gpiod_get_raw_value(
			gpio_to_desc(st54spi_gpio_dev->power_nreset_gpio));
	}

	pr_err("%s Unsupported ioctl cmd 0x%x, arg %lu\n", __func__, cmd, arg);
	return -ENOIOCTLCMD;
}

static const struct file_operations st54spi_gpio_dev_fops = {
	.owner = THIS_MODULE,
	.open = st54spi_gpio_dev_open,
	.release = st54spi_gpio_dev_release,
	.unlocked_ioctl = st54spi_gpio_dev_ioctl,
	.compat_ioctl = st54spi_gpio_dev_ioctl,
};

static int st54spi_gpio_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct st54spi_gpio_dev *st54spi_gpio_dev;
	int ret;

	if (!np) {
		pr_err("%s : struct np is null\n", __func__);
		return -ENOMEM;
	}

	pr_info("%s : enter\n", __func__);
	st54spi_gpio_dev = devm_kzalloc(&pdev->dev, sizeof(*st54spi_gpio_dev),
					GFP_KERNEL);
	if (!st54spi_gpio_dev)
		return -ENOMEM;

	ret = alloc_chrdev_region(&st54spi_gpio_dev->devno, 0, 1,
				  ST54SPI_GPIO_DEV_NAME);
	if (ret < 0) {
		pr_err("%s: alloc_chrdev_region() failed\n", __func__);
		return ret;
	}

	st54spi_gpio_dev->class = class_create(ST54SPI_GPIO_DEV_NAME);
	if (IS_ERR(st54spi_gpio_dev->class)) {
		ret = PTR_ERR(st54spi_gpio_dev->class);
		pr_err("%s: Error creating st54spi_gpio_dev->class: %d\n",
		       __func__, ret);
		goto err_unreg_chrdev;
	}

	cdev_init(&st54spi_gpio_dev->cdev, &st54spi_gpio_dev_fops);
	ret = cdev_add(&st54spi_gpio_dev->cdev, st54spi_gpio_dev->devno, 1);
	if (ret) {
		pr_err("%s: Error calling cdev_add: %d\n", __func__, ret);
		goto err_destroy_class;
	}

	st54spi_gpio_dev->dev = device_create(st54spi_gpio_dev->class, NULL,
					      st54spi_gpio_dev->devno,
					      st54spi_gpio_dev,
					      ST54SPI_GPIO_DEV_NAME);
	if (IS_ERR(st54spi_gpio_dev->dev)) {
		ret = PTR_ERR(st54spi_gpio_dev->dev);
		pr_err("%s: device_create failed: %d\n", __func__, ret);
		goto err_del_cdev;
	}

	st54spi_gpio_dev->power_nreset_gpio =
		of_get_named_gpio(np, "gpio-power_nreset", 0);
	if (st54spi_gpio_dev->power_nreset_gpio < 0) {
		pr_err("%s : Unable to request gpio-power_nreset\n", __func__);
		ret = -EFAULT;
		goto err_destroy_device;
	}

	ret = gpio_request(st54spi_gpio_dev->power_nreset_gpio,
			   "gpio-power_nreset");
	if (ret < 0) {
		pr_err("%s: request gpio failed: %d\n", __func__, ret);
		ret = -EFAULT;
		goto err_destroy_device;
	}

	ret = gpiod_direction_output_raw(
		gpio_to_desc(st54spi_gpio_dev->power_nreset_gpio), 1);
	if (ret < 0) {
		pr_err("%s: gpio cannot set the output %d\n", __func__, ret);
		gpio_free(st54spi_gpio_dev->power_nreset_gpio);
		ret = -EFAULT;
		goto err_destroy_device;
	}

	platform_set_drvdata(pdev, st54spi_gpio_dev);
	return 0;

err_destroy_device:
	device_destroy(st54spi_gpio_dev->class, st54spi_gpio_dev->devno);
err_del_cdev:
	cdev_del(&st54spi_gpio_dev->cdev);
err_destroy_class:
	class_destroy(st54spi_gpio_dev->class);
err_unreg_chrdev:
	unregister_chrdev_region(st54spi_gpio_dev->devno, 1);
	devm_kfree(&pdev->dev, st54spi_gpio_dev);
	return ret;
}

static int st54spi_gpio_remove(struct platform_device *pdev)
{
	struct st54spi_gpio_dev *st54spi_gpio_dev = platform_get_drvdata(pdev);

	pr_info("%s : enter\n", __func__);
	if (!st54spi_gpio_dev)
		return 0;

	device_destroy(st54spi_gpio_dev->class, st54spi_gpio_dev->devno);
	unregister_chrdev_region(st54spi_gpio_dev->devno, 1);
	class_destroy(st54spi_gpio_dev->class);
	cdev_del(&st54spi_gpio_dev->cdev);
	if (st54spi_gpio_dev->power_nreset_gpio >= 0)
		gpio_free(st54spi_gpio_dev->power_nreset_gpio);
	devm_kfree(&pdev->dev, st54spi_gpio_dev);
	platform_set_drvdata(pdev, NULL);
	return 0;
}

static const struct of_device_id st54spi_gpio_of_match[] = {
	{ .compatible = "st,st54spi_gpio" },
	{}
};
MODULE_DEVICE_TABLE(of, st54spi_gpio_of_match);

static struct platform_driver st54spi_gpio_driver = {
	.probe = st54spi_gpio_probe,
	.remove = st54spi_gpio_remove,
	.driver = {
		.name = ST54SPI_GPIO_DEV_NAME,
		.owner = THIS_MODULE,
		.of_match_table = st54spi_gpio_of_match,
	},
};

static int __init st54spi_gpio_dev_init(void)
{
	pr_info("%s : Loading st54spi gpio_driver %s\n", __func__,
		DRIVER_VERSION);
	return platform_driver_register(&st54spi_gpio_driver);
}
module_init(st54spi_gpio_dev_init);

static void __exit st54spi_gpio_dev_exit(void)
{
	pr_info("%s : Unloading st54spi gpio_driver %s\n", __func__,
		DRIVER_VERSION);
	platform_driver_unregister(&st54spi_gpio_driver);
}
module_exit(st54spi_gpio_dev_exit);

MODULE_AUTHOR("STMicroelectronics");
MODULE_DESCRIPTION("ST54SPI GPIO driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("st54spi_gpio");
