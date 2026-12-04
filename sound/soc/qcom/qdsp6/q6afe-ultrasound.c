// SPDX-License-Identifier: GPL-2.0-only
/*
 * Client for the Elliptic Labs ultrasound engine of the Qualcomm ADSP
 *
 * Some ADSP firmwares (seen on SM7225) run an ultrasound proximity engine
 * inside an AFE capture port. It plays an ultrasonic tone through an output
 * slot and listens to its echo on a microphone. The engine is configured with
 * parameters of its module on that port and reports its data with unsolicited
 * AFE events, which userspace reads in fixed size frames from /dev/elliptic0
 * and /dev/elliptic1, the interface of the vendor sensor library.
 *
 * The controls keep the names of the vendor mixer configuration. They only
 * work while the engine's port runs.
 */

#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <sound/control.h>
#include <sound/soc.h>
#include "q6afe.h"

#define US_MODULE_ID		0x0f010201
#define US_PARAM_SET		2
#define US_EVENT_OPCODE		0x0ff10204
#define US_EVENT_ENGINE_DATA	3
#define US_RX_PSEUDO_PORT	0x8001

#define US_FRAME_SIZE		512
#define US_FIFO_SIZE		(8 * US_FRAME_SIZE)
#define US_NUM_READERS		2
#define US_WAKE_MS		250

#define US_CAL_SIZE		64
#define US_CAL_EXT_SIZE		448

#define US_IOCTL_CANCEL		_IO(0xc5, 2)

/* Engine parameter types (first word of a typed parameter) */
enum {
	US_MIC_INDEX = 4,
	US_MODE = 5,
	US_LOG_LEVEL = 12,
	US_CUSTOM_SETTING_0 = 16,
	US_SUSPEND = 32,
	US_EVENT = 35,
	US_DEBUG_MODE = 38,
	US_NUM_TYPES = 43,
};

struct q6us_reader {
	struct miscdevice misc;
	struct q6us *us;
	DECLARE_KFIFO(fifo, u8, US_FIFO_SIZE);
	wait_queue_head_t wait;
	bool opened;
	bool cancel;
};

struct q6us {
	struct device *dev;
	u32 port;
	void *event_handle;
	struct wakeup_source *ws;
	/* protects the readers' fifos and flags */
	spinlock_t lock;
	struct q6us_reader readers[US_NUM_READERS];
	/* serializes the controls */
	struct mutex ctl_lock;
	u32 values[US_NUM_TYPES];
	bool enabled;
	bool rx_port;
	u8 cal[US_CAL_SIZE];
	u8 cal_ext[US_CAL_EXT_SIZE];
};

static int q6us_send(struct q6us *us, const void *body, size_t size)
{
	return q6afe_port_set_module_param(us->dev, us->port, US_MODULE_ID,
					   US_PARAM_SET, body, size);
}

static void q6us_event(void *priv, const void *payload, size_t size)
{
	static const u8 zero[US_FRAME_SIZE];
	struct q6us *us = priv;
	const u32 *w = payload;
	size_t len;
	int i;

	if (size < 3 * sizeof(u32) || w[0] != US_MODULE_ID)
		return;

	if (w[1] != US_EVENT_ENGINE_DATA) {
		dev_dbg(us->dev, "engine event %u, %u bytes\n", w[1],
			w[2] & 0xffff);
		return;
	}

	len = min_t(size_t, w[2] & 0xffff, size - 3 * sizeof(u32));
	if (len > US_FRAME_SIZE)
		return;

	spin_lock(&us->lock);
	for (i = 0; i < US_NUM_READERS; i++) {
		struct q6us_reader *r = &us->readers[i];

		if (!r->opened)
			continue;
		/* Keep the newest frames */
		if (kfifo_avail(&r->fifo) < US_FRAME_SIZE)
			kfifo_skip_count(&r->fifo, US_FRAME_SIZE);
		kfifo_in(&r->fifo, (const u8 *)&w[3], len);
		kfifo_in(&r->fifo, zero, US_FRAME_SIZE - len);
		wake_up_interruptible(&r->wait);
	}
	spin_unlock(&us->lock);

	__pm_wakeup_event(us->ws, US_WAKE_MS);
}

static struct q6us_reader *q6us_file_reader(struct file *file)
{
	struct miscdevice *misc = file->private_data;

	return container_of(misc, struct q6us_reader, misc);
}

static int q6us_open(struct inode *inode, struct file *file)
{
	struct q6us_reader *r = q6us_file_reader(file);
	struct q6us *us = r->us;
	int ret = 0;

	spin_lock_irq(&us->lock);
	if (r->opened) {
		ret = -EBUSY;
	} else {
		kfifo_reset(&r->fifo);
		r->cancel = false;
		r->opened = true;
	}
	spin_unlock_irq(&us->lock);

	return ret;
}

static int q6us_release(struct inode *inode, struct file *file)
{
	struct q6us_reader *r = q6us_file_reader(file);

	spin_lock_irq(&r->us->lock);
	r->opened = false;
	r->cancel = true;
	spin_unlock_irq(&r->us->lock);
	wake_up_interruptible(&r->wait);

	return 0;
}

static bool q6us_readable(struct q6us_reader *r)
{
	bool ret;

	spin_lock_irq(&r->us->lock);
	ret = r->cancel || kfifo_len(&r->fifo) >= US_FRAME_SIZE;
	spin_unlock_irq(&r->us->lock);

	return ret;
}

/*
 * One frame per read. As the vendor driver, a cancel or a signal ends a
 * blocked read with 0, and O_NONBLOCK is not supported.
 */
static ssize_t q6us_read(struct file *file, char __user *buf, size_t count,
			 loff_t *ppos)
{
	struct q6us_reader *r = q6us_file_reader(file);
	u8 frame[US_FRAME_SIZE];
	unsigned int n = 0;

	if (count < US_FRAME_SIZE)
		return 0;

	if (wait_event_interruptible(r->wait, q6us_readable(r)))
		return 0;

	spin_lock_irq(&r->us->lock);
	if (r->cancel)
		r->cancel = false;
	else
		n = kfifo_out(&r->fifo, frame, US_FRAME_SIZE);
	spin_unlock_irq(&r->us->lock);

	if (n != US_FRAME_SIZE)
		return 0;
	if (copy_to_user(buf, frame, US_FRAME_SIZE))
		return -EFAULT;

	return US_FRAME_SIZE;
}

static __poll_t q6us_poll(struct file *file, poll_table *wait)
{
	struct q6us_reader *r = q6us_file_reader(file);
	__poll_t mask = 0;

	poll_wait(file, &r->wait, wait);
	spin_lock_irq(&r->us->lock);
	if (kfifo_len(&r->fifo) >= US_FRAME_SIZE)
		mask = EPOLLIN | EPOLLRDNORM;
	spin_unlock_irq(&r->us->lock);

	return mask;
}

static long q6us_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct q6us_reader *r = q6us_file_reader(file);

	if (cmd != US_IOCTL_CANCEL)
		return -ENOTTY;

	spin_lock_irq(&r->us->lock);
	r->cancel = true;
	spin_unlock_irq(&r->us->lock);
	wake_up_interruptible(&r->wait);

	return 0;
}

static const struct file_operations q6us_fops = {
	.owner = THIS_MODULE,
	.open = q6us_open,
	.release = q6us_release,
	.read = q6us_read,
	.poll = q6us_poll,
	.unlocked_ioctl = q6us_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static struct q6us *q6us_from_kcontrol(struct snd_kcontrol *kcontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);

	return snd_soc_component_get_drvdata(c);
}

/* Typed parameter: {type, value, 0} */
static int q6us_type_get(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct soc_mixer_control *mc = (void *)kcontrol->private_value;
	struct q6us *us = q6us_from_kcontrol(kcontrol);

	ucontrol->value.integer.value[0] = us->values[mc->reg];

	return 0;
}

static int q6us_type_put(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct soc_mixer_control *mc = (void *)kcontrol->private_value;
	struct q6us *us = q6us_from_kcontrol(kcontrol);
	long val = ucontrol->value.integer.value[0];
	u32 body[3] = { mc->reg, val, 0 };
	int ret;

	if (val < 0 || val > mc->max)
		return -EINVAL;

	mutex_lock(&us->ctl_lock);
	ret = q6us_send(us, body, sizeof(body));
	if (!ret) {
		ret = us->values[mc->reg] != val;
		us->values[mc->reg] = val;
	}
	mutex_unlock(&us->ctl_lock);

	return ret;
}

static const char * const q6us_off_on[] = { "Off", "On" };
static SOC_ENUM_SINGLE_EXT_DECL(q6us_off_on_enum, q6us_off_on);

static int q6us_enable_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.enumerated.item[0] = q6us_from_kcontrol(kcontrol)->enabled;

	return 0;
}

/* Enable: {0|1, 0, 0, 0} */
static int q6us_enable_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct q6us *us = q6us_from_kcontrol(kcontrol);
	bool on = ucontrol->value.enumerated.item[0];
	u32 body[4] = { on, 0, 0, 0 };
	int ret;

	mutex_lock(&us->ctl_lock);
	ret = q6us_send(us, body, sizeof(body));
	if (!ret) {
		ret = us->enabled != on;
		us->enabled = on;
	}
	mutex_unlock(&us->ctl_lock);

	return ret;
}

static int q6us_rampdown_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.enumerated.item[0] = 0;

	return 0;
}

/* RampDown, a strobe: {-1, 0, 0, 0} */
static int q6us_rampdown_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct q6us *us = q6us_from_kcontrol(kcontrol);
	u32 body[4] = { 0xffffffff, 0, 0, 0 };
	int ret;

	if (!ucontrol->value.enumerated.item[0])
		return 0;

	mutex_lock(&us->ctl_lock);
	ret = q6us_send(us, body, sizeof(body));
	mutex_unlock(&us->ctl_lock);

	return ret;
}

static int q6us_rx_port_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.enumerated.item[0] = q6us_from_kcontrol(kcontrol)->rx_port;

	return 0;
}

/* Rx Port: the engine's pseudo port */
static int q6us_rx_port_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct q6us *us = q6us_from_kcontrol(kcontrol);
	bool on = ucontrol->value.enumerated.item[0];
	int ret = 0;

	mutex_lock(&us->ctl_lock);
	if (on != us->rx_port) {
		if (on)
			ret = q6afe_pseudo_port_start(us->dev, US_RX_PSEUDO_PORT);
		else
			ret = q6afe_pseudo_port_stop(us->dev, US_RX_PSEUDO_PORT);
		if (!ret) {
			us->rx_port = on;
			ret = 1;
		}
	}
	mutex_unlock(&us->ctl_lock);

	return ret;
}

/* Calibration blobs, sent as they are */
static int q6us_bytes_get(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct soc_bytes_ext *be = (void *)kcontrol->private_value;
	struct q6us *us = q6us_from_kcontrol(kcontrol);
	const u8 *buf = be->max == US_CAL_SIZE ? us->cal : us->cal_ext;

	mutex_lock(&us->ctl_lock);
	memcpy(ucontrol->value.bytes.data, buf, be->max);
	mutex_unlock(&us->ctl_lock);

	return 0;
}

static int q6us_bytes_put(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct soc_bytes_ext *be = (void *)kcontrol->private_value;
	struct q6us *us = q6us_from_kcontrol(kcontrol);
	u8 *buf = be->max == US_CAL_SIZE ? us->cal : us->cal_ext;
	int ret;

	mutex_lock(&us->ctl_lock);
	ret = q6us_send(us, ucontrol->value.bytes.data, be->max);
	if (!ret) {
		ret = memcmp(buf, ucontrol->value.bytes.data, be->max) != 0;
		memcpy(buf, ucontrol->value.bytes.data, be->max);
	}
	mutex_unlock(&us->ctl_lock);

	return ret;
}

#define Q6US_TYPE(xname, xtype, xmax) \
	SOC_SINGLE_EXT(xname, xtype, 0, xmax, 0, q6us_type_get, q6us_type_put)

static const struct snd_kcontrol_new q6us_controls[] = {
	SOC_ENUM_EXT("Ultrasound Enable", q6us_off_on_enum,
		     q6us_enable_get, q6us_enable_put),
	SOC_ENUM_EXT("Ultrasound RampDown", q6us_off_on_enum,
		     q6us_rampdown_get, q6us_rampdown_put),
	SOC_ENUM_EXT("Ultrasound Rx Port", q6us_off_on_enum,
		     q6us_rx_port_get, q6us_rx_port_put),
	Q6US_TYPE("Ultrasound Mode", US_MODE, 1023),
	Q6US_TYPE("Ultrasound Microphone Index", US_MIC_INDEX, 20),
	Q6US_TYPE("Ultrasound Suspend", US_SUSPEND, 1),
	Q6US_TYPE("Ultrasound Event", US_EVENT, 255),
	Q6US_TYPE("Ultrasound Log Level", US_LOG_LEVEL, 7),
	Q6US_TYPE("Ultrasound Debug Mode", US_DEBUG_MODE, 255),
	Q6US_TYPE("Ultrasound Custom Setting 0", US_CUSTOM_SETTING_0 + 0, 255),
	Q6US_TYPE("Ultrasound Custom Setting 1", US_CUSTOM_SETTING_0 + 1, 255),
	Q6US_TYPE("Ultrasound Custom Setting 2", US_CUSTOM_SETTING_0 + 2, 255),
	Q6US_TYPE("Ultrasound Custom Setting 3", US_CUSTOM_SETTING_0 + 3, 255),
	SND_SOC_BYTES_EXT("Ultrasound Calibration Data", US_CAL_SIZE,
			  q6us_bytes_get, q6us_bytes_put),
	SND_SOC_BYTES_EXT("Ultrasound Calibration Ext Data", US_CAL_EXT_SIZE,
			  q6us_bytes_get, q6us_bytes_put),
};

static const struct snd_soc_component_driver q6us_component = {
	.name = "q6afe-ultrasound",
	.controls = q6us_controls,
	.num_controls = ARRAY_SIZE(q6us_controls),
};

static int q6us_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct q6us *us;
	int i, ret;

	us = devm_kzalloc(dev, sizeof(*us), GFP_KERNEL);
	if (!us)
		return -ENOMEM;

	us->dev = dev;
	spin_lock_init(&us->lock);
	ret = devm_mutex_init(dev, &us->ctl_lock);
	if (ret)
		return ret;

	ret = of_property_read_u32(dev->of_node, "qcom,afe-port", &us->port);
	if (ret)
		return dev_err_probe(dev, ret, "no qcom,afe-port\n");

	platform_set_drvdata(pdev, us);

	us->ws = wakeup_source_register(dev, dev_name(dev));
	if (!us->ws)
		return -ENOMEM;

	for (i = 0; i < US_NUM_READERS; i++) {
		struct q6us_reader *r = &us->readers[i];

		r->us = us;
		INIT_KFIFO(r->fifo);
		init_waitqueue_head(&r->wait);
		r->misc.minor = MISC_DYNAMIC_MINOR;
		r->misc.name = devm_kasprintf(dev, GFP_KERNEL, "elliptic%d", i);
		r->misc.fops = &q6us_fops;
		r->misc.parent = dev;
		if (!r->misc.name) {
			ret = -ENOMEM;
			goto err;
		}
		ret = misc_register(&r->misc);
		if (ret) {
			r->misc.name = NULL;
			goto err;
		}
	}

	us->event_handle = q6afe_register_event_handler(dev, US_EVENT_OPCODE,
							q6us_event, us);
	if (IS_ERR(us->event_handle)) {
		ret = PTR_ERR(us->event_handle);
		goto err;
	}

	ret = devm_snd_soc_register_component(dev, &q6us_component, NULL, 0);
	if (ret) {
		q6afe_unregister_event_handler(dev, us->event_handle);
		goto err;
	}

	return 0;

err:
	for (i = 0; i < US_NUM_READERS; i++)
		if (us->readers[i].misc.name &&
		    us->readers[i].misc.this_device)
			misc_deregister(&us->readers[i].misc);
	wakeup_source_unregister(us->ws);
	return ret;
}

static void q6us_remove(struct platform_device *pdev)
{
	struct q6us *us = platform_get_drvdata(pdev);
	int i;

	q6afe_unregister_event_handler(us->dev, us->event_handle);
	for (i = 0; i < US_NUM_READERS; i++)
		misc_deregister(&us->readers[i].misc);
	wakeup_source_unregister(us->ws);
}

static const struct of_device_id q6us_of_match[] = {
	{ .compatible = "qcom,q6afe-ultrasound" },
	{}
};
MODULE_DEVICE_TABLE(of, q6us_of_match);

static struct platform_driver q6us_driver = {
	.driver = {
		.name = "q6afe-ultrasound",
		.of_match_table = q6us_of_match,
	},
	.probe = q6us_probe,
	.remove = q6us_remove,
};
module_platform_driver(q6us_driver);

MODULE_DESCRIPTION("Q6 AFE client for the Elliptic Labs ultrasound engine");
MODULE_LICENSE("GPL");
