// SPDX-License-Identifier: GPL-2.0
/*
 * ST21NFC I2C driver (stm_nfc_i2c)
 * Copyright (C) 2022 STMicroelectronics S.A.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/irq.h>
#include <linux/interrupt.h>
#include <linux/gpio/consumer.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/poll.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/pm_wakeup.h>
#include <linux/workqueue.h>
#include <linux/ktime.h>
#include <linux/clk.h>
#include <linux/pinctrl/qcom-pinctrl.h>

#define DRIVER_VERSION "2.2.0.19"
#define MAX_BUFFER_SIZE 260
#define HEADER_LENGTH 3
#define IDLE_CHARACTER 0x7e

#define ST21NFC_MAGIC 0xEA
#define ST21NFC_GET_WAKEUP _IOR(ST21NFC_MAGIC, 0x01, unsigned int)
#define ST21NFC_PULSE_RESET _IOR(ST21NFC_MAGIC, 0x02, unsigned int)
#define ST21NFC_SET_POLARITY_RISING _IOR(ST21NFC_MAGIC, 0x03, unsigned int)
#define ST21NFC_SET_POLARITY_HIGH _IOR(ST21NFC_MAGIC, 0x05, unsigned int)
#define ST21NFC_GET_POLARITY _IOR(ST21NFC_MAGIC, 0x07, unsigned int)
#define ST21NFC_RECOVERY _IOR(ST21NFC_MAGIC, 0x08, unsigned int)
#define ST21NFC_USE_ESE _IOW(ST21NFC_MAGIC, 0x09, unsigned int)

#define ST21NFC_LEGACY_GET_WAKEUP _IO(ST21NFC_MAGIC, 0x01)
#define ST21NFC_LEGACY_PULSE_RESET _IO(ST21NFC_MAGIC, 0x02)
#define ST21NFC_LEGACY_SET_POLARITY_RISING _IO(ST21NFC_MAGIC, 0x03)
#define ST21NFC_LEGACY_SET_POLARITY_HIGH _IO(ST21NFC_MAGIC, 0x05)
#define ST21NFC_LEGACY_GET_POLARITY _IO(ST21NFC_MAGIC, 0x07)
#define ST21NFC_LEGACY_RECOVERY _IO(ST21NFC_MAGIC, 0x08)

typedef void (*st21nfc_st54spi_cb_t)(int, void *);
static st21nfc_st54spi_cb_t st21nfc_st54spi_cb;
static void *st21nfc_st54spi_data;

void st21nfc_register_st54spi_cb(st21nfc_st54spi_cb_t cb, void *data)
{
	st21nfc_st54spi_cb = cb;
	st21nfc_st54spi_data = data;
}
EXPORT_SYMBOL(st21nfc_register_st54spi_cb);

void st21nfc_unregister_st54spi_cb(void)
{
	st21nfc_st54spi_cb = NULL;
	st21nfc_st54spi_data = NULL;
}
EXPORT_SYMBOL(st21nfc_unregister_st54spi_cb);

struct st21nfc_device {
	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	struct mutex pidle_mutex;
	struct mutex irq_dir_mutex;
	struct i2c_client *client;
	struct miscdevice st21nfc_device;
	uint8_t buffer[MAX_BUFFER_SIZE];
	bool irq_enabled;
	bool irq_wake_up;
	bool irq_is_attached;
	bool device_open;
	spinlock_t irq_enabled_lock;
	struct wakeup_source *ws;
	int polarity_mode;
	bool reset_is_active_high;
	struct gpio_desc *gpiod_irq;
	struct gpio_desc *gpiod_reset;
	struct gpio_desc *gpiod_clkreq;
	struct gpio_desc *gpiod_pidle;
};

static void st21nfc_disable_irq(struct st21nfc_device *st21nfc_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&st21nfc_dev->irq_enabled_lock, flags);
	if (st21nfc_dev->irq_enabled) {
		disable_irq_nosync(st21nfc_dev->client->irq);
		st21nfc_dev->irq_enabled = false;
	}
	spin_unlock_irqrestore(&st21nfc_dev->irq_enabled_lock, flags);
}

static irqreturn_t st21nfc_dev_irq_handler(int irq, void *dev_id)
{
	struct st21nfc_device *st21nfc_dev = dev_id;

	if (st21nfc_dev->ws)
		pm_wakeup_ws_event(st21nfc_dev->ws, 500, false);
	st21nfc_disable_irq(st21nfc_dev);
	wake_up(&st21nfc_dev->read_wq);
	return IRQ_HANDLED;
}

static int st21nfc_loc_set_polaritymode(struct st21nfc_device *st21nfc_dev,
					int mode)
{
	struct i2c_client *client = st21nfc_dev->client;
	unsigned int irq_type;
	int ret;

	st21nfc_dev->polarity_mode = mode;
	irq_type = (mode == IRQF_TRIGGER_HIGH) ?
		   (IRQF_TRIGGER_HIGH | IRQF_ONESHOT) :
		   IRQF_TRIGGER_RISING;

	if (st21nfc_dev->irq_is_attached) {
		devm_free_irq(&client->dev, client->irq, st21nfc_dev);
		st21nfc_dev->irq_is_attached = false;
	}

	ret = irq_set_irq_type(client->irq, irq_type);
	if (ret) {
		pr_err("%s : set_irq_type failed\n", __func__);
		return -ENODEV;
	}

	st21nfc_dev->irq_enabled = true;
	ret = devm_request_threaded_irq(&client->dev, client->irq,
					st21nfc_dev_irq_handler, NULL,
					st21nfc_dev->polarity_mode,
					client->name, st21nfc_dev);
	if (ret) {
		pr_err("%s : devm_request_irq failed\n", __func__);
		return -ENODEV;
	}
	st21nfc_dev->irq_is_attached = true;
	st21nfc_disable_irq(st21nfc_dev);
	return 0;
}

static ssize_t st21nfc_dev_read(struct file *filp, char __user *buf,
				size_t count, loff_t *offset)
{
	struct st21nfc_device *st21nfc_dev = container_of(
		filp->private_data, struct st21nfc_device, st21nfc_device);
	int ret;

	if (count == 0)
		return 0;
	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	if (gpiod_get_value(st21nfc_dev->gpiod_irq) == 0) {
		pr_info("%s : read called but no IRQ.\n", __func__);
		memset(st21nfc_dev->buffer, IDLE_CHARACTER, count);
		if (copy_to_user(buf, st21nfc_dev->buffer, count)) {
			pr_warn("%s : failed to copy to user space\n", __func__);
			return -EFAULT;
		}
		return count;
	}

	mutex_lock(&st21nfc_dev->read_mutex);
	ret = i2c_master_recv(st21nfc_dev->client, st21nfc_dev->buffer, count);
	mutex_unlock(&st21nfc_dev->read_mutex);

	if (ret < 0) {
		pr_err("%s: i2c_master_recv returned %d\n", __func__, ret);
		return ret;
	}
	if ((size_t)ret > count) {
		pr_err("%s: received too many bytes from i2c (%d)\n",
		       __func__, ret);
		return -EIO;
	}
	if (copy_to_user(buf, st21nfc_dev->buffer, ret)) {
		pr_warn("%s : failed to copy to user space\n", __func__);
		return -EFAULT;
	}
	return ret;
}

static ssize_t st21nfc_dev_write(struct file *filp, const char __user *buf,
				 size_t count, loff_t *offset)
{
	struct st21nfc_device *st21nfc_dev = container_of(
		filp->private_data, struct st21nfc_device, st21nfc_device);
	char *tmp;
	int ret = (int)count;

	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	tmp = memdup_user(buf, count);
	if (IS_ERR_OR_NULL(tmp)) {
		pr_err("%s : memdup_user failed\n", __func__);
		return -EFAULT;
	}

	ret = i2c_master_send(st21nfc_dev->client, tmp, count);
	if (ret != count) {
		pr_err("%s : i2c_master_send returned %d\n", __func__, ret);
		ret = -EIO;
	}
	kfree(tmp);
	return ret;
}

static int st21nfc_dev_open(struct inode *inode, struct file *filp)
{
	struct st21nfc_device *st21nfc_dev = container_of(
		filp->private_data, struct st21nfc_device, st21nfc_device);

	if (st21nfc_dev->device_open) {
		pr_err("%s : device already opened ret= %d\n", __func__, -EBUSY);
		return -EBUSY;
	}
	st21nfc_dev->device_open = true;
	return 0;
}

static int st21nfc_release(struct inode *inode, struct file *filp)
{
	struct st21nfc_device *st21nfc_dev = container_of(
		filp->private_data, struct st21nfc_device, st21nfc_device);

	if (st21nfc_dev->irq_is_attached) {
		st21nfc_disable_irq(st21nfc_dev);
		devm_free_irq(&st21nfc_dev->client->dev,
			      st21nfc_dev->client->irq, st21nfc_dev);
		st21nfc_dev->irq_is_attached = false;
	}
	st21nfc_dev->device_open = false;
	return 0;
}

static __poll_t st21nfc_poll(struct file *filp, poll_table *wait)
{
	struct st21nfc_device *st21nfc_dev = container_of(
		filp->private_data, struct st21nfc_device, st21nfc_device);
	__poll_t mask = 0;
	int pinlev;
	unsigned long flags;

	poll_wait(filp, &st21nfc_dev->read_wq, wait);
	pinlev = gpiod_get_value(st21nfc_dev->gpiod_irq);

	mutex_lock(&st21nfc_dev->irq_dir_mutex);
	spin_lock_irqsave(&st21nfc_dev->irq_enabled_lock, flags);
	if (pinlev != 0) {
		if (st21nfc_dev->irq_enabled) {
			disable_irq_nosync(st21nfc_dev->client->irq);
			st21nfc_dev->irq_enabled = false;
		}
		mask = EPOLLIN | EPOLLRDNORM;
	} else {
		if (!st21nfc_dev->irq_enabled) {
			st21nfc_dev->irq_enabled = true;
			enable_irq(st21nfc_dev->client->irq);
		}
	}
	spin_unlock_irqrestore(&st21nfc_dev->irq_enabled_lock, flags);
	mutex_unlock(&st21nfc_dev->irq_dir_mutex);

	return mask;
}

static long st21nfc_dev_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	struct st21nfc_device *st21nfc_dev = container_of(
		filp->private_data, struct st21nfc_device, st21nfc_device);
	int ret = 0;

	if (_IOC_TYPE(cmd) != ST21NFC_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case ST21NFC_SET_POLARITY_RISING:
	case ST21NFC_LEGACY_SET_POLARITY_RISING:
		pr_info(" ### ST21NFC_SET_POLARITY_RISING ###\n");
		ret = st21nfc_loc_set_polaritymode(st21nfc_dev,
						   IRQF_TRIGGER_RISING);
		break;

	case ST21NFC_SET_POLARITY_HIGH:
	case ST21NFC_LEGACY_SET_POLARITY_HIGH:
		pr_info(" ### ST21NFC_SET_POLARITY_HIGH ###\n");
		ret = st21nfc_loc_set_polaritymode(st21nfc_dev,
						   IRQF_TRIGGER_HIGH);
		break;

	case ST21NFC_PULSE_RESET:
	case ST21NFC_LEGACY_PULSE_RESET:
		pr_info("%s Double Pulse Request\n", __func__);
		if (!IS_ERR_OR_NULL(st21nfc_dev->gpiod_reset)) {
			if (st21nfc_st54spi_cb)
				st21nfc_st54spi_cb(1, st21nfc_st54spi_data);
			if (!st21nfc_dev->reset_is_active_high)
				gpiod_set_value(st21nfc_dev->gpiod_reset, 0);
			msleep(20);
			if (!st21nfc_dev->reset_is_active_high)
				gpiod_set_value(st21nfc_dev->gpiod_reset, 1);
			usleep_range(10000, 11000);
			if (!st21nfc_dev->reset_is_active_high)
				gpiod_set_value(st21nfc_dev->gpiod_reset, 0);
			msleep(20);
			if (!st21nfc_dev->reset_is_active_high)
				gpiod_set_value(st21nfc_dev->gpiod_reset, 1);
			pr_info("%s done Double Pulse Request\n", __func__);
			if (st21nfc_st54spi_cb)
				st21nfc_st54spi_cb(0, st21nfc_st54spi_data);
		}
		break;

	case ST21NFC_GET_WAKEUP:
	case ST21NFC_LEGACY_GET_WAKEUP:
		ret = (gpiod_get_value(st21nfc_dev->gpiod_irq) != 0);
		break;

	case ST21NFC_GET_POLARITY:
	case ST21NFC_LEGACY_GET_POLARITY:
		ret = st21nfc_dev->polarity_mode;
		break;

	case ST21NFC_RECOVERY:
	case ST21NFC_LEGACY_RECOVERY:
		pr_info("%s Recovery Request\n", __func__);
		mutex_lock(&st21nfc_dev->irq_dir_mutex);
		if (!IS_ERR_OR_NULL(st21nfc_dev->gpiod_reset)) {
			if (st21nfc_dev->irq_is_attached) {
				devm_free_irq(&st21nfc_dev->client->dev,
					      st21nfc_dev->client->irq,
					      st21nfc_dev);
				st21nfc_dev->irq_is_attached = false;
			}
			if (!st21nfc_dev->reset_is_active_high)
				gpiod_set_value(st21nfc_dev->gpiod_reset, 0);
			usleep_range(10000, 11000);
			ret = gpiod_direction_output(st21nfc_dev->gpiod_irq, 1);
			if (ret) {
				pr_err("%s : gpiod_direction_output failed\n",
				       __func__);
				mutex_unlock(&st21nfc_dev->irq_dir_mutex);
				return -ENODEV;
			}
			gpiod_set_value(st21nfc_dev->gpiod_irq, 1);
			usleep_range(10000, 11000);
			if (!st21nfc_dev->reset_is_active_high)
				gpiod_set_value(st21nfc_dev->gpiod_reset, 1);
			pr_info("%s done Pulse Request\n", __func__);
		}
		msleep(20);
		gpiod_set_value(st21nfc_dev->gpiod_irq, 0);
		msleep(20);
		gpiod_set_value(st21nfc_dev->gpiod_irq, 1);
		msleep(20);
		gpiod_set_value(st21nfc_dev->gpiod_irq, 0);
		msleep(20);
		pr_info("%s Recovery procedure finished\n", __func__);
		ret = gpiod_direction_input(st21nfc_dev->gpiod_irq);
		if (ret)
			pr_err("%s : gpiod_direction_input failed\n", __func__);
		st21nfc_dev->irq_enabled = true;
		ret = devm_request_threaded_irq(&st21nfc_dev->client->dev,
						st21nfc_dev->client->irq,
						st21nfc_dev_irq_handler, NULL,
						st21nfc_dev->polarity_mode,
						st21nfc_dev->client->name,
						st21nfc_dev);
		if (ret) {
			pr_err("%s : devm_request_irq failed\n", __func__);
			mutex_unlock(&st21nfc_dev->irq_dir_mutex);
			return -ENODEV;
		}
		st21nfc_dev->irq_is_attached = true;
		st21nfc_disable_irq(st21nfc_dev);
		mutex_unlock(&st21nfc_dev->irq_dir_mutex);
		break;

	case ST21NFC_USE_ESE: {
		int use_ese = 0;

		if (get_user(use_ese, (int __user *)arg))
			return -EFAULT;
		if (st21nfc_st54spi_cb)
			st21nfc_st54spi_cb(use_ese ? 3 : 2,
					   st21nfc_st54spi_data);
		break;
	}

	default:
		pr_err("%s bad ioctl %u\n", __func__, cmd);
		ret = -EINVAL;
		break;
	}

	return ret;
}

static const struct file_operations st21nfc_dev_fops = {
	.owner = THIS_MODULE,
	.llseek = no_llseek,
	.read = st21nfc_dev_read,
	.write = st21nfc_dev_write,
	.open = st21nfc_dev_open,
	.poll = st21nfc_poll,
	.release = st21nfc_release,
	.unlocked_ioctl = st21nfc_dev_ioctl,
	.compat_ioctl = st21nfc_dev_ioctl,
};

static ssize_t i2c_addr_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);

	if (!client)
		return -ENODEV;
	return scnprintf(buf, PAGE_SIZE, "0x%.2x\n", client->addr);
}

static ssize_t i2c_addr_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct st21nfc_device *data = dev_get_drvdata(dev);
	long new_addr = 0;

	if (!data || !data->client)
		return 0;
	if (kstrtol(buf, 10, &new_addr))
		return -EINVAL;
	mutex_lock(&data->read_mutex);
	data->client->addr = (unsigned short)new_addr;
	mutex_unlock(&data->read_mutex);
	return count;
}
static DEVICE_ATTR_RW(i2c_addr);

static ssize_t version_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%s\n", DRIVER_VERSION);
}
static DEVICE_ATTR_RO(version);

static struct attribute *st21nfc_attrs[] = {
	&dev_attr_i2c_addr.attr,
	&dev_attr_version.attr,
	NULL,
};

static const struct attribute_group st21nfc_attr_grp = {
	.attrs = st21nfc_attrs,
};

static int st21nfc_probe(struct i2c_client *client)
{
	int ret;
	uint32_t clkreq_gpio = 0;
	struct st21nfc_device *st21nfc_dev;
	struct device *dev = &client->dev;

	pr_info("%s: enter\n", __func__);
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		pr_err("%s : need I2C_FUNC_I2C\n", __func__);
		return -ENODEV;
	}

	st21nfc_dev = devm_kzalloc(dev, sizeof(*st21nfc_dev), GFP_KERNEL);
	if (!st21nfc_dev)
		return -ENOMEM;

	st21nfc_dev->client = client;
	st21nfc_dev->gpiod_irq = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR_OR_NULL(st21nfc_dev->gpiod_irq)) {
		pr_err("%s : Unable to request irq-gpios\n", __func__);
		return -ENODEV;
	}

	st21nfc_dev->gpiod_reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR_OR_NULL(st21nfc_dev->gpiod_reset)) {
		pr_warn("%s : Unable to request reset-gpios\n", __func__);
		return -ENODEV;
	}

	st21nfc_dev->gpiod_clkreq = devm_gpiod_get(dev, "clkreq", GPIOD_IN);
	if (!IS_ERR_OR_NULL(st21nfc_dev->gpiod_clkreq)) {
		ret = of_property_read_u32_index(dev->of_node, "clkreq-gpios",
						 1, &clkreq_gpio);
		if (ret < 0) {
			pr_err("%s Failed to read clkreq gpio number, ret: %d\n",
			       __func__, ret);
			return ret;
		}
		ret = msm_gpio_mpm_wake_set(clkreq_gpio, 1);
		if (ret < 0) {
			pr_err("%s Failed to setup clkreq gpio %d as wakeup capable, ret: %d\n",
			       __func__, clkreq_gpio, ret);
			return ret;
		}
		pr_info("%s clkreq gpio %d successfully setup for wakeup capable\n",
			__func__, clkreq_gpio);
	}

	client->irq = gpiod_to_irq(st21nfc_dev->gpiod_irq);
	ret = of_property_read_u32(dev->of_node, "i2c-retry",
				   &client->adapter->retries);
	if (ret < 0)
		client->adapter->retries = 0;

	init_waitqueue_head(&st21nfc_dev->read_wq);
	mutex_init(&st21nfc_dev->read_mutex);
	mutex_init(&st21nfc_dev->irq_dir_mutex);
	spin_lock_init(&st21nfc_dev->irq_enabled_lock);

	st21nfc_dev->st21nfc_device.minor = MISC_DYNAMIC_MINOR;
	st21nfc_dev->st21nfc_device.name = "st21nfc";
	st21nfc_dev->st21nfc_device.fops = &st21nfc_dev_fops;
	st21nfc_dev->st21nfc_device.parent = dev;

	i2c_set_clientdata(client, st21nfc_dev);
	ret = misc_register(&st21nfc_dev->st21nfc_device);
	if (ret) {
		pr_err("%s : misc_register failed\n", __func__);
		return ret;
	}

	ret = sysfs_create_group(&dev->kobj, &st21nfc_attr_grp);
	if (ret) {
		pr_err("%s : sysfs_create_group failed\n", __func__);
		misc_deregister(&st21nfc_dev->st21nfc_device);
		return ret;
	}

	st21nfc_dev->ws = wakeup_source_register(NULL, "st21nfc");
	st21nfc_dev->irq_wake_up = false;
	pr_info("%s: probing nfc i2c success\n", __func__);
	return 0;
}

static void st21nfc_remove(struct i2c_client *client)
{
	struct st21nfc_device *st21nfc_dev = i2c_get_clientdata(client);

	if (!st21nfc_dev)
		return;
	misc_deregister(&st21nfc_dev->st21nfc_device);
	sysfs_remove_group(&client->dev.kobj, &st21nfc_attr_grp);
	if (st21nfc_dev->ws) {
		wakeup_source_unregister(st21nfc_dev->ws);
		st21nfc_dev->ws = NULL;
	}
}

static int st21nfc_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct st21nfc_device *st21nfc_dev = i2c_get_clientdata(client);

	if (st21nfc_dev && st21nfc_dev->irq_enabled) {
		if (!enable_irq_wake(client->irq))
			st21nfc_dev->irq_wake_up = true;
	}
	return 0;
}

static int st21nfc_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct st21nfc_device *st21nfc_dev = i2c_get_clientdata(client);

	if (st21nfc_dev && st21nfc_dev->irq_wake_up) {
		if (!disable_irq_wake(client->irq))
			st21nfc_dev->irq_wake_up = false;
	}
	return 0;
}

static const struct dev_pm_ops st21nfc_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(st21nfc_suspend, st21nfc_resume)
};

static const struct i2c_device_id st21nfc_id[] = {
	{ "st21nfc", 0 },
	{}
};
MODULE_DEVICE_TABLE(i2c, st21nfc_id);

static const struct of_device_id st21nfc_of_match[] = {
	{ .compatible = "st,st21nfc" },
	{}
};
MODULE_DEVICE_TABLE(of, st21nfc_of_match);

static struct i2c_driver st21nfc_driver = {
	.id_table = st21nfc_id,
	.probe = st21nfc_probe,
	.remove = st21nfc_remove,
	.driver = {
		.owner = THIS_MODULE,
		.name = "st21nfc",
		.of_match_table = st21nfc_of_match,
		.pm = &st21nfc_pm_ops,
	},
};

static int __init st21nfc_dev_init(void)
{
	pr_info("Loading st21nfc driver %s\n", DRIVER_VERSION);
	return i2c_add_driver(&st21nfc_driver);
}
module_init(st21nfc_dev_init);

static void __exit st21nfc_dev_exit(void)
{
	pr_info("Unloading st21nfc driver\n");
	i2c_del_driver(&st21nfc_driver);
}
module_exit(st21nfc_dev_exit);

MODULE_AUTHOR("STMicroelectronics");
MODULE_DESCRIPTION("NFC ST21NFC driver");
MODULE_VERSION(DRIVER_VERSION);
MODULE_LICENSE("GPL");
