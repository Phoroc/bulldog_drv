/*
 * AKB-PCR20X (Bulldog) ISDB-T/S USB tuner driver
 * USB layer: probe/disconnect, firmware upload, FX2 init, bulk I/O
 */

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/firmware.h>
#include <linux/usb.h>

#include "bulldog.h"

/* ------------------------------------------------------------------ */
/* USB device table                                                     */
/* ------------------------------------------------------------------ */

static const struct usb_device_id bulldog_usb_ids[] = {
	{ USB_DEVICE(BULLDOG_VID, BULLDOG_PID_DEFAULT) }, /* FW load before */
	{ USB_DEVICE(BULLDOG_VID, BULLDOG_PID_FX2)    }, /* FW load before/after */
	{ }
};
MODULE_DEVICE_TABLE(usb, bulldog_usb_ids);

/* ------------------------------------------------------------------ */
/* Firmware upload                                                      */
/* ------------------------------------------------------------------ */

/*
 * Custom binary format (hyrolean/BonFx2/unified/cusb2.cpp::fwload):
 *   bytes 0-7  : header (skip)
 *   repeating  : [len_hi][len_lo][ofs_hi][ofs_lo][data × (len & 0x7FFF)]
 *   len & 0x8000 set → last record; writing it releases the 8051.
 *
 * Before uploading, patch the BcdDevice field in the embedded USB descriptor
 * so the device re-enumerates with bcdDevice = 0xFF00 | device_id.
 */
static int bulldog_upload_firmware(struct usb_device *udev,
				   const struct firmware *fw)
{
	static const u8 vid_pid_pattern[] = { 0xB4, 0x04, 0x04, 0x10, 0x00, 0x00 };
	u8 device_id = 0;
	int ret = 0;
	int nrecords = 0;
	size_t pos;
	u8 halt = 1;
	u8 *buf;

	buf = kmemdup(fw->data, fw->size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	/* Patch BcdDevice in the embedded USB descriptor */
	for (pos = 0; pos + sizeof(vid_pid_pattern) <= fw->size; pos++) {
		if (memcmp(buf + pos, vid_pid_pattern,
			   sizeof(vid_pid_pattern)) == 0) {
			buf[pos + 4] = device_id;
			buf[pos + 5] = 0xFF;
			break;
		}
	}

	/* Halt 8051: Control Request 0xA0, wValue=0xE600, data={1} */
	ret = usb_control_msg(udev,
			      usb_sndctrlpipe(udev, 0),
			      0xA0,
			      USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
			      0xE600, 0,
			      &halt, 1,
			      BULLDOG_USB_TIMEOUT);
	if (ret < 0) {
		dev_err(&udev->dev, "8051 halt failed (%d)\n", ret);
		goto out;
	}

	/* Write records */
	pos = 8; /* skip 8-byte header */
	while (pos + 4 <= fw->size) {
		u16 raw_len = (buf[pos] << 8) | buf[pos + 1];
		u16 ofs     = (buf[pos + 2] << 8) | buf[pos + 3];
		u16 dlen    = raw_len & 0x7FFF;
		bool is_last = !!(raw_len & 0x8000);

		if (pos + 4 + dlen > fw->size) {
			dev_err(&udev->dev,
				"firmware record overruns file (pos=%zu)\n",
				pos);
			ret = -EINVAL;
			goto out;
		}

		ret = usb_control_msg(udev,
				      usb_sndctrlpipe(udev, 0),
				      0xA0,
				      USB_DIR_OUT | USB_TYPE_VENDOR |
				      USB_RECIP_DEVICE,
				      ofs, 0,
				      buf + pos + 4, dlen,
				      BULLDOG_USB_TIMEOUT);
		if (ret < 0) {
			dev_err(&udev->dev,
				"firmware write failed at ofs=0x%04x (%d)\n",
				ofs, ret);
			goto out;
		}

		nrecords++;

		if (is_last)
			break; /* 8051 now released, device will re-enumerate */

		pos += 4 + dlen;
	}

	dev_info(&udev->dev, "firmware loaded (%d records)\n", nrecords);
	ret = 0;

out:
	kfree(buf);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Endpoint presence check                                              */
/* ------------------------------------------------------------------ */

static int bulldog_check_endpoints(struct usb_interface *intf)
{
	struct usb_host_interface *alt = intf->cur_altsetting;
	bool has_out = false, has_in = false, has_ts = false;
	int i;

	for (i = 0; i < alt->desc.bNumEndpoints; i++) {
		u8 addr = alt->endpoint[i].desc.bEndpointAddress;

		if (addr == BULLDOG_EP_CMD_OUT) has_out = true;
		if (addr == BULLDOG_EP_CMD_IN)  has_in  = true;
		if (addr == BULLDOG_EP_TS_IN)   has_ts  = true;
	}

	if (!has_out || !has_in || !has_ts) {
		dev_err(&intf->dev,
			"missing endpoints (OUT=%d IN=%d TS=%d)\n",
			has_out, has_in, has_ts);
		return -ENODEV;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* Bulk command I/O                                                     */
/* ------------------------------------------------------------------ */

int bulldog_cmd_write(struct bulldog_dev *dev, const u8 *buf, int len)
{
	int ret, actual;
	u8 *kbuf;

	/* usb_bulk_msg requires a DMA-safe buffer */
	kbuf = kmemdup(buf, len, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	ret = usb_bulk_msg(dev->udev,
			   usb_sndbulkpipe(dev->udev, dev->ep_cmd_out),
			   kbuf, len, &actual,
			   BULLDOG_USB_TIMEOUT);
	kfree(kbuf);

	if (ret)
		return ret;
	return (actual == len) ? 0 : -EIO;
}

int bulldog_cmd_read(struct bulldog_dev *dev, u8 *buf, int len)
{
	int ret, actual;

	ret = usb_bulk_msg(dev->udev,
			   usb_rcvbulkpipe(dev->udev, dev->ep_cmd_in),
			   buf, len, &actual,
			   BULLDOG_USB_TIMEOUT);
	if (ret)
		return ret;
	return actual;
}

/* ------------------------------------------------------------------ */
/* FX2 initialisation commands (BonTuner.cpp::OpenTuner)               */
/* ------------------------------------------------------------------ */

/*
 * cmd1: PORT_CFG addr_mask=0x00 out_pins=PIO_START, then MODE_IDLE,
 *       then IFCONFIG 0xE3
 *
 * CMD_EP6IN_START is intentionally omitted here; bulldog_start_urbs()
 * sends it together with CMD_PORT_WRITE PIO_START when streaming begins.
 */
static int bulldog_fx2_init(struct bulldog_dev *dev)
{
	static const u8 cmd1[] = {
		CMD_PORT_CFG, 0x00, PIO_START,
		CMD_MODE_IDLE,
		CMD_IFCONFIG, 0xE3,
	};

	return bulldog_cmd_write(dev, cmd1, sizeof(cmd1));
}

/* ------------------------------------------------------------------ */
/* probe helpers                                                        */
/* ------------------------------------------------------------------ */

static int bulldog_probe_prefw(struct usb_interface *intf,
			       struct usb_device *udev)
{
	const struct firmware *fw;
	int ret;

	dev_info(&intf->dev, "pre-FW device detected, loading firmware\n");

	ret = request_firmware(&fw, BULLDOG_FW_NAME, &udev->dev);
	if (ret) {
		dev_err(&intf->dev,
			"request_firmware(%s) failed (%d) — "
			"install /lib/firmware/%s\n",
			BULLDOG_FW_NAME, ret, BULLDOG_FW_NAME);
		return ret;
	}

	ret = bulldog_upload_firmware(udev, fw);
	release_firmware(fw);

	if (ret) {
		dev_err(&intf->dev, "firmware upload failed (%d)\n", ret);
		return ret;
	}

	/*
	 * Writing the last record releases the 8051, which triggers RENUM.
	 * The device will disconnect and re-appear with bcdDevice=0xFF00.
	 * Return 0 here; bulldog_probe_postfw() handles the new instance.
	 */
	dev_info(&intf->dev, "firmware loaded, waiting for re-enumeration\n");
	return 0;
}

static int bulldog_probe_postfw(struct usb_interface *intf,
				struct usb_device *udev)
{
	struct bulldog_dev *dev;
	int ret;

	dev_info(&intf->dev, "post-FW device detected, initialising\n");

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->udev       = usb_get_dev(udev);
	dev->intf       = intf;
	dev->device_id  = 0;
	dev->ep_cmd_out = BULLDOG_EP_CMD_OUT;
	dev->ep_cmd_in  = BULLDOG_EP_CMD_IN;
	dev->ep_ts_in   = BULLDOG_EP_TS_IN;
	mutex_init(&dev->xfer_lock);
	spin_lock_init(&dev->fifo_lock);
	init_waitqueue_head(&dev->wait);
	atomic_set(&dev->is_streaming, 0);
	atomic_set(&dev->urbs_active,  0);
	kref_init(&dev->kref);
	atomic_set(&dev->open_count, 0);
	WRITE_ONCE(dev->disconnected, false);
	dev->cur_system   = TC90532_ISDB_T;
	dev->system_mode  = BULLDOG_MODE_UNSPECIFIED;

	ret = bulldog_check_endpoints(intf);
	if (ret)
		goto err_put;

	ret = bulldog_fx2_init(dev);
	if (ret) {
		dev_err(&intf->dev, "FX2 init failed (%d)\n", ret);
		goto err_put;
	}

	usb_set_intfdata(intf, dev);

	ret = bulldog_chrdev_register(dev);
	if (ret) {
		dev_err(&intf->dev, "chrdev register failed (%d)\n", ret);
		usb_set_intfdata(intf, NULL);
		goto err_put;
	}

	dev_info(&intf->dev,
		 "device initialized (EP_OUT=0x%02x EP_IN=0x%02x EP_TS=0x%02x)\n",
		 dev->ep_cmd_out, dev->ep_cmd_in, dev->ep_ts_in);

	return 0;

err_put:
	kref_put(&dev->kref, bulldog_dev_free);
	return ret;
}

/* ------------------------------------------------------------------ */
/* usb_driver callbacks                                                 */
/* ------------------------------------------------------------------ */

static int bulldog_probe(struct usb_interface *intf,
			 const struct usb_device_id *id)
{
	struct usb_device *udev = interface_to_usbdev(intf);
	u16 bcd = le16_to_cpu(udev->descriptor.bcdDevice);

	/*
	 * hyrolean/BonFx2/unified/cusb2.cpp::fwload detection logic:
	 *   pre-FW : (bcd & 0x0F00) == 0x0000  (FX2 / FX2LP default)
	 *   post-FW: bcd == 0xFF00 + device_id  (device_id=0 → 0xFF00)
	 */
	if ((bcd & 0x0F00) == 0x0000)
		return bulldog_probe_prefw(intf, udev);

	if (bcd == BULLDOG_BCD_LOADED)
		return bulldog_probe_postfw(intf, udev);

	return -ENODEV;
}

static void bulldog_disconnect(struct usb_interface *intf)
{
	struct bulldog_dev *dev = usb_get_intfdata(intf);

	usb_set_intfdata(intf, NULL);

	/* pre-FW probe does not store dev, so dev may be NULL */
	if (!dev)
		return;

	dev_info(&intf->dev, "device disconnected\n");

	/*
	 * Notify open file handles, kill URBs, and remove the cdev/device
	 * node.  Does not free dev — lifetime is managed by kref.
	 */
	bulldog_chrdev_unregister(dev);

	/* Drop the interface's reference; if a file is open, release() drops
	 * the last ref and bulldog_dev_free() will run then. */
	kref_put(&dev->kref, bulldog_dev_free);
}

static struct usb_driver bulldog_usb_driver = {
	.name       = "bulldog",
	.probe      = bulldog_probe,
	.disconnect = bulldog_disconnect,
	.id_table   = bulldog_usb_ids,
};

/* ------------------------------------------------------------------ */
/* Module init / exit                                                   */
/* ------------------------------------------------------------------ */

static int __init bulldog_init(void)
{
	int ret;

	ret = bulldog_chrdev_init();
	if (ret)
		return ret;

	ret = usb_register(&bulldog_usb_driver);
	if (ret) {
		pr_err("bulldog: usb_register failed (%d)\n", ret);
		bulldog_chrdev_exit();
	}
	return ret;
}

static void __exit bulldog_exit(void)
{
	usb_deregister(&bulldog_usb_driver);
	bulldog_chrdev_exit();
}

module_init(bulldog_init);
module_exit(bulldog_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("fx2_drv contributors");
MODULE_DESCRIPTION("AKB-PCR20X (Bulldog) ISDB-T/S tuner driver");
MODULE_FIRMWARE(BULLDOG_FW_NAME);
