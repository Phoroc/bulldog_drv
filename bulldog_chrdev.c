/*
 * AKB-PCR20X (Bulldog) — chardev / ioctl interface
 *
 * Exposes /dev/bulldog<N> with the following flow:
 *   open → ioctl(SET_CH) → ioctl(START_REC) → read() → ioctl(STOP_REC) → close
 *
 * ioctl numbers follow the px4_drv / recisdb-rs convention (magic 0x8d).
 * struct bulldog_freq is layout-compatible with struct ptx_freq so that
 * recisdb-rs can drive this device without modification.
 */

#include <linux/module.h>
#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include "bulldog.h"

#define BULLDOG_MINOR_BASE   0
#define BULLDOG_MINOR_COUNT  8

static dev_t         bulldog_devt;
static struct class *bulldog_class;

/* ================================================================== */
/* kref release                                                         */
/* ================================================================== */

/*
 * Called when the last kref is dropped (either from disconnect or release).
 * Must not be called with any lock held.
 */
void bulldog_dev_free(struct kref *kref)
{
	struct bulldog_dev *dev = container_of(kref, struct bulldog_dev, kref);

	usb_put_dev(dev->udev);
	kfree(dev);
}

/* ================================================================== */
/* file_operations                                                      */
/* ================================================================== */

static int bulldog_open(struct inode *inode, struct file *filp)
{
	struct bulldog_dev *dev =
		container_of(inode->i_cdev, struct bulldog_dev, cdev);
	int ret;

	/* Single-open: atomically move open_count 0 → 1 */
	if (atomic_cmpxchg(&dev->open_count, 0, 1) != 0)
		return -EBUSY;

	if (READ_ONCE(dev->disconnected)) {
		atomic_set(&dev->open_count, 0);
		return -ENODEV;
	}

	kref_get(&dev->kref);
	filp->private_data = dev;
	dev->system_mode = BULLDOG_MODE_UNSPECIFIED;
	stream_open(inode, filp);

	ret = bulldog_alloc_urbs(dev);
	if (ret) {
		kref_put(&dev->kref, bulldog_dev_free);
		atomic_set(&dev->open_count, 0);
		return ret;
	}

	return 0;
}

static int bulldog_release(struct inode *inode, struct file *filp)
{
	struct bulldog_dev *dev = filp->private_data;

	if (atomic_read(&dev->urbs_active))
		bulldog_stop_urbs(dev);
	bulldog_free_urbs(dev);

	/*
	 * Suspend the demodulator only if the USB device is still attached.
	 * cur_system defaults to TC90532_ISDB_T if SET_CH was never called.
	 */
	if (!READ_ONCE(dev->disconnected))
		tc90532_suspend(dev, dev->cur_system, true);

	atomic_set(&dev->open_count, 0);
	kref_put(&dev->kref, bulldog_dev_free);
	return 0;
}

/*
 * bulldog_read — block until data is available in the kfifo, then copy
 * to userspace.
 *
 * The kfifo has a single consumer (single-open device) so kfifo_to_user
 * needs no lock on the consumer side.  The producer (URB complete) uses
 * kfifo_in_spinlocked to serialise concurrent URB completions.
 *
 * Returns 0 (EOF) when streaming is stopped and the fifo is drained,
 * allowing the caller's read thread to exit cleanly without a signal.
 */
static ssize_t bulldog_read(struct file *filp, char __user *ubuf,
			    size_t count, loff_t *ppos)
{
	struct bulldog_dev *dev = filp->private_data;
	unsigned int copied;
	int ret;

	if (READ_ONCE(dev->disconnected))
		return -EIO;

	ret = wait_event_interruptible(dev->wait,
		kfifo_len(&dev->fifo) > 0 ||
		!atomic_read(&dev->is_streaming) ||
		READ_ONCE(dev->disconnected));
	if (ret)
		return ret;
	if (READ_ONCE(dev->disconnected))
		return -EIO;
	if (!atomic_read(&dev->is_streaming) && kfifo_is_empty(&dev->fifo))
		return 0;

	ret = kfifo_to_user(&dev->fifo, ubuf, count, &copied);
	return ret ? ret : (ssize_t)copied;
}

static long bulldog_ioctl(struct file *filp, unsigned int cmd,
			  unsigned long arg)
{
	struct bulldog_dev *dev = filp->private_data;

	if (READ_ONCE(dev->disconnected))
		return -EIO;

	switch (cmd) {

	case BULLDOG_IOC_SET_CH: {
		struct bulldog_freq bf;
		u32 freq_khz;
		u8  system, stream_id;
		u16 tsid_val;
		int ret;

		if (copy_from_user(&bf, (void __user *)arg, sizeof(bf)))
			return -EFAULT;

		/*
		 * freq_no / slot → freq_khz / system / stream_id.
		 * Interpretation depends on system_mode (set via
		 * BULLDOG_IOC_SET_SYSTEM_MODE), matching px4_drv semantics.
		 *
		 * ISDB_S:      0-11 BS, 12-23 CS
		 * ISDB_T:      3-12 CATV C13-C22 (+2000 kHz for freq_no=12),
		 *              22-62 CATV C23-C63, 63-112 UHF
		 * UNSPECIFIED: BS/CS priority (0-23), then CATV C25+ (24-62),
		 *              UHF (63-112)
		 */
		switch (dev->system_mode) {
		case BULLDOG_MODE_ISDB_S:
			if (bf.freq_no >= 0 && bf.freq_no <= 11) {
				system    = BULLDOG_SYSTEM_ISDB_S;
				freq_khz  = 1049480U + 38360U * (u32)bf.freq_no;
				stream_id = (u8)bf.slot;
			} else if (bf.freq_no >= 12 && bf.freq_no <= 23) {
				system    = BULLDOG_SYSTEM_ISDB_S;
				freq_khz  = 1613000U + 40000U * (u32)(bf.freq_no - 12);
				stream_id = (u8)bf.slot;
			} else {
				return -EINVAL;
			}
			break;
		case BULLDOG_MODE_ISDB_T:
			if ((bf.freq_no >= 3 && bf.freq_no <= 12) ||
			    (bf.freq_no >= 22 && bf.freq_no <= 62)) {
				system    = BULLDOG_SYSTEM_ISDB_T;
				freq_khz  = 93143U + (u32)bf.freq_no * 6000U +
					    (u32)bf.slot;
				if (bf.freq_no == 12)
					freq_khz += 2000U; /* C22: 167.143 MHz */
				stream_id = 0;
			} else if (bf.freq_no >= 63 && bf.freq_no <= 112) {
				system    = BULLDOG_SYSTEM_ISDB_T;
				freq_khz  = 95143U + (u32)bf.freq_no * 6000U +
					    (u32)bf.slot;
				stream_id = 0;
			} else {
				return -EINVAL;
			}
			break;
		default: /* BULLDOG_MODE_UNSPECIFIED */
			if (bf.freq_no >= 0 && bf.freq_no <= 11) {
				system    = BULLDOG_SYSTEM_ISDB_S;
				freq_khz  = 1049480U + 38360U * (u32)bf.freq_no;
				stream_id = (u8)bf.slot;
			} else if (bf.freq_no >= 12 && bf.freq_no <= 23) {
				system    = BULLDOG_SYSTEM_ISDB_S;
				freq_khz  = 1613000U + 40000U * (u32)(bf.freq_no - 12);
				stream_id = (u8)bf.slot;
			} else if (bf.freq_no >= 24 && bf.freq_no <= 62) {
				system    = BULLDOG_SYSTEM_ISDB_T;
				freq_khz  = 93143U + (u32)bf.freq_no * 6000U +
					    (u32)bf.slot;
				stream_id = 0;
			} else if (bf.freq_no >= 63 && bf.freq_no <= 112) {
				system    = BULLDOG_SYSTEM_ISDB_T;
				freq_khz  = 95143U + (u32)bf.freq_no * 6000U +
					    (u32)bf.slot;
				stream_id = 0;
			} else {
				return -EINVAL;
			}
			break;
		}

		/*
		 * Decode slot for ISDB-S (recisdb IoctlFreq convention):
		 *   slot == -1  : AsIs — auto-select first available TS
		 *   slot  0..7  : relative stream index (RelTsNum)
		 *   slot >= 8   : absolute TSID value   (AbsTsId, --tsid option)
		 * For ISDB-T, slot is a fine-frequency offset in kHz (already
		 * consumed above); stream_id and tsid_val are unused.
		 */
		if (system == BULLDOG_SYSTEM_ISDB_S) {
			if (bf.slot > 7) {
				stream_id = 0xFF;
				tsid_val  = (u16)bf.slot;
			} else {
				/* slot -1 already produced stream_id=0xFF via (u8) cast */
				tsid_val = 0;
			}
		} else {
			tsid_val = 0;
		}

		/* Stop any running stream before retuning */
		if (atomic_read(&dev->urbs_active))
			bulldog_stop_urbs(dev);
		kfifo_reset(&dev->fifo);

		ret = bulldog_set_channel(dev, freq_khz, system, stream_id, tsid_val);
		if (ret)
			return ret;

		dev->cur_system = (system == BULLDOG_SYSTEM_ISDB_T)
				  ? TC90532_ISDB_T : TC90532_ISDB_S;

		return bulldog_start_urbs(dev);
	}

	case BULLDOG_IOC_SET_SYSTEM_MODE: {
		int mode = (int)arg;

		switch (mode) {
		case BULLDOG_MODE_UNSPECIFIED:
		case BULLDOG_MODE_ISDB_T:
		case BULLDOG_MODE_ISDB_S:
			dev->system_mode = mode;
			return 0;
		default:
			return -EINVAL;
		}
	}

	case BULLDOG_IOC_START_REC:
		atomic_set(&dev->is_streaming, 1);
		wake_up_interruptible(&dev->wait);
		return 0;

	case BULLDOG_IOC_STOP_REC:
		atomic_set(&dev->is_streaming, 0);
		wake_up_interruptible(&dev->wait);
		return 0;

	case BULLDOG_IOC_GET_CNR: {
		s64 cnr = tc90532_get_cnr(dev, dev->cur_system);

		if (cnr < 0)
			return (long)cnr;
		if (copy_to_user((void __user *)arg, &cnr, sizeof(cnr)))
			return -EFAULT;
		return 0;
	}

	case BULLDOG_IOC_ENABLE_LNB:
	case BULLDOG_IOC_DISABLE_LNB:
		/* AKB-PCR20X has no LNB power supply; accept and ignore */
		return 0;

	default:
		return -ENOTTY;
	}
}

static const struct file_operations bulldog_fops = {
	.owner          = THIS_MODULE,
	.open           = bulldog_open,
	.release        = bulldog_release,
	.read           = bulldog_read,
	.unlocked_ioctl = bulldog_ioctl,
};

/* ================================================================== */
/* Per-device registration / unregistration                            */
/* ================================================================== */

int bulldog_chrdev_register(struct bulldog_dev *dev)
{
	struct device *d;
	int ret;

	dev->devno = MKDEV(MAJOR(bulldog_devt),
			   MINOR(bulldog_devt) + dev->device_id);

	cdev_init(&dev->cdev, &bulldog_fops);
	dev->cdev.owner = THIS_MODULE;

	ret = cdev_add(&dev->cdev, dev->devno, 1);
	if (ret)
		return ret;

	d = device_create(bulldog_class, &dev->intf->dev,
			  dev->devno, NULL, "bulldogvideo%u", dev->device_id);
	if (IS_ERR(d)) {
		cdev_del(&dev->cdev);
		return PTR_ERR(d);
	}

	dev_info(&dev->intf->dev, "registered as /dev/bulldogvideo%u\n",
		 dev->device_id);
	return 0;
}

/*
 * bulldog_chrdev_unregister — called from disconnect().
 *
 * Sets disconnected=true so in-progress read/ioctl calls notice and
 * return -EIO.  Kills any running URBs and wakes up blocked readers.
 * Removes the cdev/device node so no new opens are accepted.
 *
 * Does NOT free dev — that happens when the last kref is dropped
 * (either here via the interface ref, or in release() via the file ref).
 */
void bulldog_chrdev_unregister(struct bulldog_dev *dev)
{
	WRITE_ONCE(dev->disconnected, true);

	if (atomic_read(&dev->urbs_active))
		bulldog_stop_urbs(dev);
	wake_up_interruptible(&dev->wait);

	device_destroy(bulldog_class, dev->devno);
	cdev_del(&dev->cdev);
}

/* ================================================================== */
/* Module-level init / exit                                            */
/* ================================================================== */

int bulldog_chrdev_init(void)
{
	int ret;

	ret = alloc_chrdev_region(&bulldog_devt,
				  BULLDOG_MINOR_BASE, BULLDOG_MINOR_COUNT,
				  "bulldog");
	if (ret) {
		pr_err("bulldog: alloc_chrdev_region failed (%d)\n", ret);
		return ret;
	}

	/* class_create(name) — kernel 6.4+ API (no THIS_MODULE argument) */
	bulldog_class = class_create("bulldog");
	if (IS_ERR(bulldog_class)) {
		unregister_chrdev_region(bulldog_devt, BULLDOG_MINOR_COUNT);
		return PTR_ERR(bulldog_class);
	}

	return 0;
}

void bulldog_chrdev_exit(void)
{
	class_destroy(bulldog_class);
	unregister_chrdev_region(bulldog_devt, BULLDOG_MINOR_COUNT);
}
