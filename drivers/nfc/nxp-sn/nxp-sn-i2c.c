// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP SN1xx NFC controller, I2C character device for the NXP Android HAL
 *
 * The NCI stack runs in userspace (NXP's snxxx HAL); this driver only moves
 * raw NCI / firmware download frames over I2C, signals the IRQ line and
 * drives the VEN and firmware download GPIOs through the ioctls the HAL
 * expects. Derived from NXP's SN1xx platform driver (nfcandroid_platform_drivers,
 * as shipped in the Xiaomi 4.19 tree as sn-nci), without the Qualcomm secure
 * peripheral, IPC logging and eSE cold reset parts.
 *
 * Copyright (C) 2010 Trusted Logic S.A.
 * Copyright (C) 2013-2022 NXP
 * Copyright (C) 2015, The Linux Foundation. All rights reserved.
 */

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

/* ioctls, as defined by the HAL (halimpl/tml/transport/NfccI2cTransport.h) */
#define NFC_MAGIC			0xE9
#define NFC_SET_PWR			_IOW(NFC_MAGIC, 0x01, u32)
#define ESE_SET_PWR			_IOW(NFC_MAGIC, 0x02, u32)
#define ESE_GET_PWR			_IOR(NFC_MAGIC, 0x03, u32)
#define NFC_SET_RESET_READ_PENDING	_IOW(NFC_MAGIC, 0x04, u32)
#define NFC_GET_GPIO_STATUS		_IOR(NFC_MAGIC, 0x05, u32)

enum nfc_pwr {
	NFC_POWER_OFF = 0,
	NFC_POWER_ON,
	NFC_FW_DWL_VEN_TOGGLE,
	NFC_ISO_RESET,
	NFC_FW_DWL_HIGH,
	NFC_VEN_FORCED_HARD_RESET,
	NFC_FW_DWL_LOW,
	NFC_ENABLE,
	NFC_DISABLE,
};

enum ese_pwr {
	ESE_POWER_ON = 0,
	ESE_POWER_OFF,
	ESE_POWER_STATE,
};

#define NCI_HDR_LEN		3
#define MAX_NCI_PAYLOAD_LEN	255
#define MAX_NCI_BUFFER_SIZE	(NCI_HDR_LEN + MAX_NCI_PAYLOAD_LEN)
/* firmware download frames: 2 byte header, 4K payload, 2 byte CRC */
#define MAX_DL_BUFFER_SIZE	(2 + 4096 + 2)

#define GPIO_SET_WAIT_US	10000
#define WRITE_RETRY_WAIT_US	3000
#define MAX_WRITE_IRQ_WAIT	5
#define NCI_RSP_TIMEOUT_MS	2000
#define WAKEUP_SRC_TIMEOUT_MS	100

struct nxp_sn {
	struct i2c_client *client;
	struct miscdevice misc;

	struct gpio_desc *irq_gpio;
	struct gpio_desc *ven_gpio;
	struct gpio_desc *dwl_gpio;
	struct gpio_desc *clkreq_gpio;
	int irq;

	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	struct mutex write_mutex;
	struct mutex open_mutex;
	unsigned int open_count;

	spinlock_t irq_lock;
	bool irq_enabled;
	bool irq_wake;
	bool release_read;
	/* VEN state requested by the NFC HAL, kept across eSE power votes */
	bool nfc_ven_enabled;

	u8 *read_buf;
	u8 *write_buf;
};

static void nxp_sn_enable_irq(struct nxp_sn *sn)
{
	unsigned long flags;

	spin_lock_irqsave(&sn->irq_lock, flags);
	if (!sn->irq_enabled) {
		sn->irq_enabled = true;
		enable_irq(sn->irq);
	}
	spin_unlock_irqrestore(&sn->irq_lock, flags);
}

static void nxp_sn_disable_irq(struct nxp_sn *sn)
{
	unsigned long flags;

	spin_lock_irqsave(&sn->irq_lock, flags);
	if (sn->irq_enabled) {
		disable_irq_nosync(sn->irq);
		sn->irq_enabled = false;
	}
	spin_unlock_irqrestore(&sn->irq_lock, flags);
}

static irqreturn_t nxp_sn_irq(int irq, void *data)
{
	struct nxp_sn *sn = data;

	if (device_may_wakeup(&sn->client->dev))
		pm_wakeup_event(&sn->client->dev, WAKEUP_SRC_TIMEOUT_MS);

	nxp_sn_disable_irq(sn);
	wake_up(&sn->read_wq);

	return IRQ_HANDLED;
}

static void nxp_sn_set_gpio(struct gpio_desc *gpio, int value)
{
	if (!gpio)
		return;
	gpiod_set_value_cansleep(gpio, value);
	/* hardware dependent delay */
	usleep_range(GPIO_SET_WAIT_US, GPIO_SET_WAIT_US + 100);
}

static void nxp_sn_set_ven(struct nxp_sn *sn, int value)
{
	if (gpiod_get_value_cansleep(sn->ven_gpio) != value)
		nxp_sn_set_gpio(sn->ven_gpio, value);
}

/* Wait for the IRQ line, then read one frame. timeout 0 waits forever. */
static int nxp_sn_read(struct nxp_sn *sn, u8 *buf, size_t count,
		       unsigned int timeout_ms)
{
	struct device *dev = &sn->client->dev;
	long ret;

	count = min_t(size_t, count, MAX_NCI_BUFFER_SIZE);

	while (!gpiod_get_value_cansleep(sn->irq_gpio)) {
		nxp_sn_enable_irq(sn);

		if (!gpiod_get_value_cansleep(sn->irq_gpio)) {
			if (timeout_ms) {
				ret = wait_event_interruptible_timeout(sn->read_wq,
						!sn->irq_enabled,
						msecs_to_jiffies(timeout_ms));
				if (ret == 0)
					return -ETIMEDOUT;
			} else {
				ret = wait_event_interruptible(sn->read_wq,
						!sn->irq_enabled);
			}
			if (ret < 0)
				return ret;
		}
		nxp_sn_disable_irq(sn);

		if (gpiod_get_value_cansleep(sn->irq_gpio))
			break;
		if (!gpiod_get_value_cansleep(sn->ven_gpio))
			return -EIO;
		/* flush() asked us to let the blocked reader go */
		if (sn->release_read)
			return 0;
		dev_dbg(dev, "spurious interrupt\n");
	}

	ret = i2c_master_recv(sn->client, buf, count);
	if (ret <= 0)
		dev_err(dev, "read failed: %ld\n", ret);

	return ret;
}

static int nxp_sn_write(struct nxp_sn *sn, const u8 *buf, size_t count)
{
	int i, ret;

	/*
	 * Give a pending read up to 15 ms to drain first, so that a reset
	 * from the host doesn't corrupt a frame being read in parallel.
	 */
	for (i = 0; i < MAX_WRITE_IRQ_WAIT &&
		    gpiod_get_value_cansleep(sn->irq_gpio); i++)
		usleep_range(WRITE_RETRY_WAIT_US, WRITE_RETRY_WAIT_US + 100);

	ret = i2c_master_send(sn->client, buf, count);
	if (ret < 0)
		/* the NFCC NAKs its first byte while waking from standby */
		dev_dbg(&sn->client->dev, "write failed: %d\n", ret);
	else if (ret != count)
		ret = -EIO;

	return ret;
}

static ssize_t nxp_sn_dev_read(struct file *filp, char __user *ubuf,
			       size_t count, loff_t *offset)
{
	struct nxp_sn *sn = filp->private_data;
	int ret;

	count = min_t(size_t, count, MAX_NCI_BUFFER_SIZE);

	mutex_lock(&sn->read_mutex);
	if (filp->f_flags & O_NONBLOCK)
		ret = i2c_master_recv(sn->client, sn->read_buf, count);
	else
		ret = nxp_sn_read(sn, sn->read_buf, count, 0);

	if (ret > 0 && copy_to_user(ubuf, sn->read_buf, ret))
		ret = -EFAULT;
	mutex_unlock(&sn->read_mutex);

	return ret;
}

static ssize_t nxp_sn_dev_write(struct file *filp, const char __user *ubuf,
				size_t count, loff_t *offset)
{
	struct nxp_sn *sn = filp->private_data;
	int ret;

	count = min_t(size_t, count, MAX_DL_BUFFER_SIZE);

	mutex_lock(&sn->write_mutex);
	if (copy_from_user(sn->write_buf, ubuf, count))
		ret = -EFAULT;
	else
		ret = nxp_sn_write(sn, sn->write_buf, count);
	mutex_unlock(&sn->write_mutex);

	return ret;
}

static int nxp_sn_set_pwr(struct nxp_sn *sn, unsigned long arg)
{
	switch (arg) {
	case NFC_POWER_OFF:
		/* hardware reset: no spurious notifications to the HAL */
		nxp_sn_disable_irq(sn);
		nxp_sn_set_gpio(sn->dwl_gpio, 0);
		nxp_sn_set_ven(sn, 0);
		sn->nfc_ven_enabled = false;
		break;
	case NFC_POWER_ON:
		nxp_sn_enable_irq(sn);
		nxp_sn_set_gpio(sn->dwl_gpio, 0);
		nxp_sn_set_ven(sn, 1);
		sn->nfc_ven_enabled = true;
		break;
	case NFC_FW_DWL_VEN_TOGGLE:
		/* enter download mode: DWL high, then toggle VEN */
		nxp_sn_disable_irq(sn);
		nxp_sn_set_gpio(sn->dwl_gpio, 1);
		nxp_sn_set_ven(sn, 0);
		nxp_sn_set_ven(sn, 1);
		nxp_sn_enable_irq(sn);
		break;
	case NFC_FW_DWL_HIGH:
		nxp_sn_set_gpio(sn->dwl_gpio, 1);
		break;
	case NFC_VEN_FORCED_HARD_RESET:
		nxp_sn_disable_irq(sn);
		nxp_sn_set_ven(sn, 0);
		nxp_sn_set_ven(sn, 1);
		nxp_sn_enable_irq(sn);
		break;
	case NFC_FW_DWL_LOW:
		nxp_sn_set_gpio(sn->dwl_gpio, 0);
		break;
	case NFC_ENABLE:
	case NFC_DISABLE:
		/* only feed eSE cold reset / BOB voting, which we don't have */
		break;
	default:
		return -ENOIOCTLCMD;
	}

	return 0;
}

/* The eSE sits behind the NFCC and shares its VEN line. */
static int nxp_sn_ese_pwr(struct nxp_sn *sn, unsigned long arg)
{
	switch (arg) {
	case ESE_POWER_ON:
		sn->nfc_ven_enabled = gpiod_get_value_cansleep(sn->ven_gpio);
		nxp_sn_set_ven(sn, 1);
		return 0;
	case ESE_POWER_OFF:
		if (!sn->nfc_ven_enabled)
			nxp_sn_set_ven(sn, 0);
		return 0;
	case ESE_POWER_STATE:
		return gpiod_get_value_cansleep(sn->ven_gpio);
	default:
		/* cold reset and reset protection need the NCI side channel */
		return -ENOIOCTLCMD;
	}
}

/* 2 bits per line, in the HAL's order irq, ven, clkreq, dwl; 2 = absent */
static int nxp_sn_gpio_status(struct nxp_sn *sn, u32 __user *uarg)
{
	struct gpio_desc *gpios[] = {
		sn->irq_gpio, sn->ven_gpio, sn->clkreq_gpio, sn->dwl_gpio
	};
	u32 status = 0;
	int i, v;

	for (i = 0; i < ARRAY_SIZE(gpios); i++) {
		v = gpios[i] ? gpiod_get_value_cansleep(gpios[i]) : -2;
		status |= (v & 3) << (2 * i);
	}

	return put_user(status, uarg);
}

static long nxp_sn_dev_ioctl(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	struct nxp_sn *sn = filp->private_data;

	switch (cmd) {
	case NFC_SET_PWR:
		return nxp_sn_set_pwr(sn, arg);
	case ESE_SET_PWR:
		return nxp_sn_ese_pwr(sn, arg);
	case ESE_GET_PWR:
		return nxp_sn_ese_pwr(sn, ESE_POWER_STATE);
	case NFC_SET_RESET_READ_PENDING:
		/* only used for the eSE cold reset handshake */
		return arg <= 1 ? 0 : -EINVAL;
	case NFC_GET_GPIO_STATUS:
		return nxp_sn_gpio_status(sn, (u32 __user *)arg);
	default:
		return -ENOIOCTLCMD;
	}
}

#ifdef CONFIG_COMPAT
static long nxp_sn_dev_compat_ioctl(struct file *filp, unsigned int cmd,
				    unsigned long arg)
{
	if (cmd == NFC_GET_GPIO_STATUS)
		arg = (unsigned long)compat_ptr(arg);
	return nxp_sn_dev_ioctl(filp, cmd, arg);
}
#endif

static int nxp_sn_dev_open(struct inode *inode, struct file *filp)
{
	struct nxp_sn *sn = container_of(filp->private_data, struct nxp_sn,
					 misc);

	filp->private_data = sn;

	mutex_lock(&sn->open_mutex);
	if (sn->open_count++ == 0) {
		nxp_sn_set_gpio(sn->dwl_gpio, 0);
		nxp_sn_enable_irq(sn);
	}
	mutex_unlock(&sn->open_mutex);

	return 0;
}

static int nxp_sn_dev_flush(struct file *filp, fl_owner_t id)
{
	struct nxp_sn *sn = filp->private_data;

	/* release a reader blocked in read() so that close() can proceed */
	if (!mutex_trylock(&sn->read_mutex)) {
		sn->release_read = true;
		nxp_sn_disable_irq(sn);
		wake_up(&sn->read_wq);
		mutex_lock(&sn->read_mutex);
		sn->release_read = false;
	}
	mutex_unlock(&sn->read_mutex);

	return 0;
}

static int nxp_sn_dev_release(struct inode *inode, struct file *filp)
{
	struct nxp_sn *sn = filp->private_data;

	mutex_lock(&sn->open_mutex);
	if (sn->open_count && --sn->open_count == 0) {
		nxp_sn_disable_irq(sn);
		nxp_sn_set_gpio(sn->dwl_gpio, 0);
	}
	mutex_unlock(&sn->open_mutex);

	return 0;
}

static const struct file_operations nxp_sn_fops = {
	.owner		= THIS_MODULE,
	.read		= nxp_sn_dev_read,
	.write		= nxp_sn_dev_write,
	.open		= nxp_sn_dev_open,
	.flush		= nxp_sn_dev_flush,
	.release	= nxp_sn_dev_release,
	.unlocked_ioctl	= nxp_sn_dev_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= nxp_sn_dev_compat_ioctl,
#endif
	.llseek		= noop_llseek,
};

/*
 * Reset the NFCC in NCI mode and log its firmware version. A controller in
 * download mode (or with a torn firmware) doesn't answer; that is left to
 * the HAL, which reflashes it, so this only fails on a dead bus.
 */
static int nxp_sn_hw_check(struct nxp_sn *sn)
{
	static const u8 core_reset[] = { 0x20, 0x00, 0x01, 0x00 };
	struct device *dev = &sn->client->dev;
	u8 *rsp = sn->read_buf;
	int ret, len;

	nxp_sn_set_ven(sn, 1);
	nxp_sn_set_ven(sn, 0);
	nxp_sn_set_ven(sn, 1);

	memcpy(sn->write_buf, core_reset, sizeof(core_reset));
	ret = nxp_sn_write(sn, sn->write_buf, sizeof(core_reset));
	if (ret < 0) {
		/* retry once: the first frame after VEN may be NAKed */
		usleep_range(WRITE_RETRY_WAIT_US, WRITE_RETRY_WAIT_US + 100);
		ret = nxp_sn_write(sn, sn->write_buf, sizeof(core_reset));
	}
	if (ret < 0)
		return dev_err_probe(dev, ret, "no answer on I2C\n");

	/* CORE_RESET_RSP, then CORE_RESET_NTF carrying the versions */
	for (len = 0; len < 2; len++) {
		ret = nxp_sn_read(sn, rsp, NCI_HDR_LEN, NCI_RSP_TIMEOUT_MS);
		if (ret == NCI_HDR_LEN && rsp[2])
			ret = nxp_sn_read(sn, rsp + NCI_HDR_LEN, rsp[2],
					  NCI_RSP_TIMEOUT_MS);
		if (ret <= 0)
			break;
		if (rsp[0] == 0x60 && rsp[1] == 0x00 && rsp[2] >= 3) {
			u8 *p = rsp + NCI_HDR_LEN + rsp[2];

			dev_info(dev, "NFCC firmware %02x.%02x.%02x\n",
				 p[-3], p[-2], p[-1]);
			break;
		}
	}
	if (ret <= 0)
		dev_warn(dev, "no NCI reset notification (download mode?)\n");

	nxp_sn_disable_irq(sn);
	nxp_sn_set_ven(sn, 0);
	nxp_sn_set_ven(sn, 1);
	sn->nfc_ven_enabled = true;

	return 0;
}

static int nxp_sn_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nxp_sn *sn;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	sn = devm_kzalloc(dev, sizeof(*sn), GFP_KERNEL);
	if (!sn)
		return -ENOMEM;

	sn->client = client;
	sn->read_buf = devm_kzalloc(dev, MAX_NCI_BUFFER_SIZE, GFP_KERNEL);
	sn->write_buf = devm_kzalloc(dev, MAX_DL_BUFFER_SIZE, GFP_KERNEL);
	if (!sn->read_buf || !sn->write_buf)
		return -ENOMEM;

	sn->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(sn->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(sn->irq_gpio), "irq gpio\n");
	sn->ven_gpio = devm_gpiod_get(dev, "ven", GPIOD_OUT_LOW);
	if (IS_ERR(sn->ven_gpio))
		return dev_err_probe(dev, PTR_ERR(sn->ven_gpio), "ven gpio\n");
	sn->dwl_gpio = devm_gpiod_get_optional(dev, "firmware", GPIOD_OUT_LOW);
	if (IS_ERR(sn->dwl_gpio))
		return dev_err_probe(dev, PTR_ERR(sn->dwl_gpio), "firmware gpio\n");
	sn->clkreq_gpio = devm_gpiod_get_optional(dev, "clkreq", GPIOD_IN);
	if (IS_ERR(sn->clkreq_gpio))
		return dev_err_probe(dev, PTR_ERR(sn->clkreq_gpio), "clkreq gpio\n");

	sn->irq = client->irq > 0 ? client->irq : gpiod_to_irq(sn->irq_gpio);
	if (sn->irq < 0)
		return dev_err_probe(dev, sn->irq, "no irq\n");

	init_waitqueue_head(&sn->read_wq);
	mutex_init(&sn->read_mutex);
	mutex_init(&sn->write_mutex);
	mutex_init(&sn->open_mutex);
	spin_lock_init(&sn->irq_lock);

	ret = devm_request_irq(dev, sn->irq, nxp_sn_irq,
			       IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
			       dev_name(dev), sn);
	if (ret)
		return dev_err_probe(dev, ret, "request irq\n");

	ret = nxp_sn_hw_check(sn);
	if (ret)
		return ret;

	i2c_set_clientdata(client, sn);
	device_init_wakeup(dev, true);

	/* the HAL opens NXP_NFC_DEV_NODE="/dev/nq-nci" */
	sn->misc.minor = MISC_DYNAMIC_MINOR;
	sn->misc.name = "nq-nci";
	sn->misc.fops = &nxp_sn_fops;
	sn->misc.parent = dev;
	ret = misc_register(&sn->misc);
	if (ret) {
		device_init_wakeup(dev, false);
		return dev_err_probe(dev, ret, "misc register\n");
	}

	return 0;
}

static void nxp_sn_remove(struct i2c_client *client)
{
	struct nxp_sn *sn = i2c_get_clientdata(client);

	misc_deregister(&sn->misc);
	device_init_wakeup(&client->dev, false);
	nxp_sn_set_ven(sn, 0);
}

static int nxp_sn_suspend(struct device *dev)
{
	struct nxp_sn *sn = dev_get_drvdata(dev);

	/* a reader is waiting: let the NFCC wake us (field, tag, eSE) */
	if (device_may_wakeup(dev) && sn->irq_enabled &&
	    !enable_irq_wake(sn->irq))
		sn->irq_wake = true;

	return 0;
}

static int nxp_sn_resume(struct device *dev)
{
	struct nxp_sn *sn = dev_get_drvdata(dev);

	if (sn->irq_wake && !disable_irq_wake(sn->irq))
		sn->irq_wake = false;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(nxp_sn_pm_ops, nxp_sn_suspend, nxp_sn_resume);

static const struct of_device_id nxp_sn_of_match[] = {
	{ .compatible = "nxp,sn100-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, nxp_sn_of_match);

static const struct i2c_device_id nxp_sn_id[] = {
	{ "sn100-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, nxp_sn_id);

static struct i2c_driver nxp_sn_driver = {
	.driver = {
		.name = "nxp-sn-i2c",
		.of_match_table = nxp_sn_of_match,
		.pm = pm_sleep_ptr(&nxp_sn_pm_ops),
	},
	.probe = nxp_sn_probe,
	.remove = nxp_sn_remove,
	.id_table = nxp_sn_id,
};
module_i2c_driver(nxp_sn_driver);

MODULE_DESCRIPTION("NXP SN1xx NFC controller I2C character device");
MODULE_LICENSE("GPL");
