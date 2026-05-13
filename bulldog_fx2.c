/*
 * AKB-PCR20X (Bulldog) — I2C over FX2 command channel + TS URB streaming
 *
 * EP2OUT carries combined command packets; EP1IN carries responses.
 * Each I2C function holds xfer_lock for its entire send+receive sequence.
 *
 * URB streaming uses EP6IN (0x86).  The complete callback runs in atomic
 * context and must not take xfer_lock or sleep.
 */

#include <linux/slab.h>
#include <linux/usb.h>
#include "bulldog.h"

/*
 * bulldog_i2c_reg_write — write one register (pattern A)
 *
 * EP2OUT: [CMD_I2C_WRITE, addr, 2, reg, val]
 */
int bulldog_i2c_reg_write(struct bulldog_dev *dev, u8 addr, u8 reg, u8 val)
{
	u8 cmd[] = { CMD_I2C_WRITE, addr, 2, reg, val };
	int ret;

	mutex_lock(&dev->xfer_lock);
	ret = bulldog_cmd_write(dev, cmd, sizeof(cmd));
	mutex_unlock(&dev->xfer_lock);

	return ret;
}

/*
 * bulldog_i2c_reg_read — read 1..BULLDOG_I2C_MAX_LEN bytes from a register
 *                        (pattern C: WRITE+READ combined in one EP2OUT packet)
 *
 * EP2OUT: [CMD_I2C_WRITE, addr, 1, reg, CMD_I2C_READ, addr, len]
 * EP1IN:  [data × len]
 *
 * Returns number of bytes read on success, negative errno on error.
 */
int bulldog_i2c_reg_read(struct bulldog_dev *dev, u8 addr, u8 reg,
			 u8 *buf, int len)
{
	u8 cmd[] = {
		CMD_I2C_WRITE, addr, 1, reg,
		CMD_I2C_READ,  addr, (u8)len,
	};
	u8 *kbuf;
	int ret;

	if (len < 1 || len > BULLDOG_I2C_MAX_LEN)
		return -EINVAL;

	kbuf = kmalloc(len, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	mutex_lock(&dev->xfer_lock);
	ret = bulldog_cmd_write(dev, cmd, sizeof(cmd));
	if (ret == 0)
		ret = bulldog_cmd_read(dev, kbuf, len);
	mutex_unlock(&dev->xfer_lock);

	if (ret > 0)
		memcpy(buf, kbuf, ret);

	kfree(kbuf);
	return ret;
}

/*
 * bulldog_i2c_tuner_write — write one tuner register via TC90532 I2C bridge
 *                           (MxL5007.cpp::WriteTuner, pattern A variant)
 *
 * EP2OUT: [CMD_I2C_WRITE, demod_addr, 4, 0xFE, tuner_addr, reg, val]
 */
int bulldog_i2c_tuner_write(struct bulldog_dev *dev, u8 demod_addr,
			    u8 tuner_addr, u8 reg, u8 val)
{
	u8 cmd[] = {
		CMD_I2C_WRITE, demod_addr, 4,
		0xFE, tuner_addr, reg, val,
	};
	int ret;

	mutex_lock(&dev->xfer_lock);
	ret = bulldog_cmd_write(dev, cmd, sizeof(cmd));
	mutex_unlock(&dev->xfer_lock);

	return ret;
}

/*
 * bulldog_i2c_tuner_read — read tuner register(s) via TC90532 I2C bridge
 *                          (BonTuner.cpp::I2CRead(demod, tuner, reg, len),
 *                           pattern D)
 *
 * The TC90532 bridges the I2C access:
 *   0xFE tuner_addr reg  → sets target register on the tuner
 *   demod_addr<<1        → demod write address on the bus
 *   0xFE tuner_addr|0x01 → reads back from the tuner
 *
 * EP2OUT: [CMD_I2C_WRITE, demod_addr, 6,
 *          0xFE, tuner_addr, reg,
 *          demod_addr<<1, 0xFE, tuner_addr|0x01,
 *          CMD_I2C_READ, demod_addr, len]
 * EP1IN:  [data × len]
 */
int bulldog_i2c_tuner_read(struct bulldog_dev *dev, u8 demod_addr,
			   u8 tuner_addr, u8 reg, u8 *buf, int len)
{
	u8 cmd[] = {
		CMD_I2C_WRITE, demod_addr, 6,
		0xFE, tuner_addr, reg,
		(u8)(demod_addr << 1), 0xFE, (u8)(tuner_addr | 0x01),
		CMD_I2C_READ, demod_addr, (u8)len,
	};
	u8 *kbuf;
	int ret;

	if (len < 1 || len > BULLDOG_I2C_MAX_LEN)
		return -EINVAL;

	kbuf = kmalloc(len, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	mutex_lock(&dev->xfer_lock);
	ret = bulldog_cmd_write(dev, cmd, sizeof(cmd));
	if (ret == 0)
		ret = bulldog_cmd_read(dev, kbuf, len);
	mutex_unlock(&dev->xfer_lock);

	if (ret > 0)
		memcpy(buf, kbuf, ret);

	kfree(kbuf);
	return ret;
}

/* ================================================================== */
/* TS URB streaming                                                     */
/* ================================================================== */

/* ------------------------------------------------------------------ */
/* URB complete callback — atomic context, must not sleep              */
/* ------------------------------------------------------------------ */

static void bulldog_urb_complete(struct urb *urb)
{
	struct bulldog_dev *dev = urb->context;

	/*
	 * -ENOENT / -ECONNRESET / -ESHUTDOWN mean the URB was killed
	 * intentionally (usb_kill_urb / device removal).  Do not re-submit.
	 */
	if (urb->status == -ENOENT     ||
	    urb->status == -ECONNRESET ||
	    urb->status == -ESHUTDOWN)
		return;

	if (unlikely(urb->status))
		dev_dbg(&dev->intf->dev, "URB status %d\n", urb->status);

	if (atomic_read(&dev->is_streaming) && urb->actual_length > 0) {
		kfifo_in_spinlocked(&dev->fifo,
				    urb->transfer_buffer, urb->actual_length,
				    &dev->fifo_lock);
		wake_up_interruptible(&dev->wait);
	}

	if (atomic_read(&dev->urbs_active))
		usb_submit_urb(urb, GFP_ATOMIC);
}

/* ------------------------------------------------------------------ */
/* bulldog_alloc_urbs — allocate URB pool + kfifo                      */
/* ------------------------------------------------------------------ */

int bulldog_alloc_urbs(struct bulldog_dev *dev)
{
	int i, ret;

	ret = kfifo_alloc(&dev->fifo, BULLDOG_FIFO_SIZE,
			  GFP_KERNEL | __GFP_NOWARN);
	if (ret)
		return ret;

	for (i = 0; i < BULLDOG_URB_COUNT; i++) {
		dma_addr_t dma;
		void *buf;

		dev->urbs[i] = usb_alloc_urb(0, GFP_KERNEL);
		if (!dev->urbs[i]) {
			ret = -ENOMEM;
			goto err;
		}

		buf = usb_alloc_coherent(dev->udev, BULLDOG_URB_BUFSIZE,
					 GFP_KERNEL, &dma);
		if (!buf) {
			usb_free_urb(dev->urbs[i]);
			dev->urbs[i] = NULL;
			ret = -ENOMEM;
			goto err;
		}

		dev->urb_bufs[i] = buf;
		dev->urb_dma[i]  = dma;

		usb_fill_bulk_urb(dev->urbs[i], dev->udev,
				  usb_rcvbulkpipe(dev->udev, BULLDOG_EP_TS_IN),
				  buf, BULLDOG_URB_BUFSIZE,
				  bulldog_urb_complete, dev);
		dev->urbs[i]->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;
		dev->urbs[i]->transfer_dma    = dma;
	}
	return 0;

err:
	bulldog_free_urbs(dev);
	return ret;
}

/* ------------------------------------------------------------------ */
/* bulldog_free_urbs — release URB pool + kfifo                        */
/* ------------------------------------------------------------------ */

void bulldog_free_urbs(struct bulldog_dev *dev)
{
	int i;

	for (i = 0; i < BULLDOG_URB_COUNT; i++) {
		if (!dev->urbs[i])
			continue;
		if (dev->urb_bufs[i]) {
			usb_free_coherent(dev->udev, BULLDOG_URB_BUFSIZE,
					  dev->urb_bufs[i], dev->urb_dma[i]);
			dev->urb_bufs[i] = NULL;
		}
		usb_free_urb(dev->urbs[i]);
		dev->urbs[i] = NULL;
	}
	kfifo_free(&dev->fifo);
}

/* ------------------------------------------------------------------ */
/* bulldog_start_urbs — send EP6IN_START and submit all URBs           */
/* ------------------------------------------------------------------ */

/*
 * Caller must have already tuned the channel.
 * kfifo is reset here so stale data from a previous session is discarded.
 */
int bulldog_start_urbs(struct bulldog_dev *dev)
{
	static const u8 cmd_start[] = {
		CMD_EP6IN_START, CMD_PORT_WRITE, PIO_START,
	};
	int i, ret;

	kfifo_reset(&dev->fifo);

	/*
	 * Reset the endpoint's toggle and clear any pending data in the
	 * FX2's FIFO before submitting URBs.
	 */
	usb_reset_endpoint(dev->udev, BULLDOG_EP_TS_IN);

	ret = bulldog_cmd_write(dev, cmd_start, sizeof(cmd_start));
	if (ret)
		return ret;

	atomic_set(&dev->urbs_active, 1);

	for (i = 0; i < BULLDOG_URB_COUNT; i++) {
		ret = usb_submit_urb(dev->urbs[i], GFP_KERNEL);
		if (ret) {
			dev_err(&dev->intf->dev,
				"usb_submit_urb[%d] failed (%d)\n", i, ret);
			atomic_set(&dev->urbs_active, 0);
			while (--i >= 0)
				usb_kill_urb(dev->urbs[i]);
			return ret;
		}
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* bulldog_stop_urbs — kill all URBs and send EP6IN_STOP               */
/* ------------------------------------------------------------------ */

void bulldog_stop_urbs(struct bulldog_dev *dev)
{
	static const u8 cmd_stop[] = { CMD_EP6IN_STOP };
	int i;

	atomic_set(&dev->urbs_active,  0);
	atomic_set(&dev->is_streaming, 0);

	for (i = 0; i < BULLDOG_URB_COUNT; i++)
		usb_kill_urb(dev->urbs[i]);

	/* EP6IN_STOP: best-effort, ignore error (device may already be gone) */
	bulldog_cmd_write(dev, cmd_stop, sizeof(cmd_stop));
}
