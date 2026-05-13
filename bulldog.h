#ifndef __BULLDOG_H__
#define __BULLDOG_H__

#include <linux/usb.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/kfifo.h>
#include <linux/wait.h>
#include <linux/atomic.h>
#include <linux/kref.h>
#include <linux/cdev.h>
#include <linux/ioctl.h>

/* USB identity */
#define BULLDOG_VID          0x04B4
#define BULLDOG_PID_DEFAULT  0x8613   /* FX2 default PID (before FW load) */
#define BULLDOG_PID_FX2      0x1004   /* FX2 common PID (before/after FW load) */
#define BULLDOG_BCD_LOADED   0xFF00   /* bcdDevice after FW load (device_id=0) */

/* Endpoints */
#define BULLDOG_EP_CMD_OUT   0x01     /* EP2 Bulk OUT: command */
#define BULLDOG_EP_CMD_IN    0x81     /* EP1 Bulk IN:  I2C response */
#define BULLDOG_EP_TS_IN     0x86     /* EP6 Bulk IN:  TS data */

#define BULLDOG_USB_TIMEOUT  2000     /* ms */

/* FX2 firmware commands (from BonTuner.cpp, hyrolean/BonFx2/bond/BonDriver_Bulldog/src) */
#define CMD_EP6IN_START  0x50U
#define CMD_EP6IN_STOP   0x51U
#define CMD_PORT_CFG     0x54U   /* addr_mask, out_pins */
#define CMD_PORT_READ    0x57U
#define CMD_PORT_WRITE   0x58U   /* value */
#define CMD_IFCONFIG     0x59U   /* value */
#define CMD_MODE_IDLE    0x5AU
#define CMD_I2C_READ     0x60U   /* addr, len → returns len bytes (max 16) */
#define CMD_I2C_WRITE    0x61U   /* addr, len, data... (max 16 bytes) */

#define PIO_START        0x20U

#define BULLDOG_FW_NAME  "bulldog.fw"

/* TS URB streaming (BonTuner.cpp TSDATASIZE / TSQUEUENUM) */
#define BULLDOG_URB_COUNT    36
#define BULLDOG_URB_BUFSIZE  48128
#define BULLDOG_FIFO_SIZE    (256 * 1024)  /* 256 KB, must be power of 2 */

struct bulldog_dev {
	struct usb_device    *udev;
	struct usb_interface *intf;

	u8 ep_cmd_out;   /* = BULLDOG_EP_CMD_OUT */
	u8 ep_cmd_in;    /* = BULLDOG_EP_CMD_IN  */
	u8 ep_ts_in;     /* = BULLDOG_EP_TS_IN   */

	struct mutex xfer_lock;  /* serialises EP2OUT/EP1IN access */

	u8 device_id;    /* 0 for single-device setups */

	/* Phase 4: TS URB streaming */
	struct urb        *urbs[BULLDOG_URB_COUNT];
	void              *urb_bufs[BULLDOG_URB_COUNT];
	dma_addr_t         urb_dma[BULLDOG_URB_COUNT];

	DECLARE_KFIFO_PTR(fifo, u8);
	spinlock_t         fifo_lock;    /* protects kfifo_in in atomic context */
	wait_queue_head_t  wait;         /* woken by URB complete */

	atomic_t is_streaming; /* 1 = put URB data into fifo */
	atomic_t urbs_active;  /* 1 = re-submit URBs in complete callback */

	/* Phase 5: chardev */
	struct kref       kref;        /* freed via bulldog_dev_free() */
	struct cdev       cdev;
	dev_t             devno;
	atomic_t          open_count;  /* 0=free, 1=open; single-open via cmpxchg */
	bool              disconnected;
	int               cur_system;   /* TC90532_ISDB_T or TC90532_ISDB_S */
	int               system_mode;  /* BULLDOG_MODE_* */
};

int bulldog_cmd_write(struct bulldog_dev *dev, const u8 *buf, int len);
int bulldog_cmd_read(struct bulldog_dev *dev, u8 *buf, int len);

/* I2C addresses (from hyrolean/BonFx2 BonDriver_Bulldog/src/TC90532/tc90532.h and BonTuner.cpp) */
#define BULLDOG_I2C_DEMOD_T   0x10   /* TC90532 ISDB-T demodulator */
#define BULLDOG_I2C_DEMOD_S   0x11   /* TC90532 ISDB-S demodulator */
#define BULLDOG_I2C_TUNER_T   0xC0   /* MxL5007  (8-bit: 7-bit 0x60 << 1) */
#define BULLDOG_I2C_TUNER_S   0xC6   /* STV6110A (8-bit, via demod bridge) */

#define BULLDOG_I2C_MAX_LEN   16     /* FX2 FW I2C transfer limit */

/* bulldog_fx2.c — I2C */
int bulldog_i2c_reg_write(struct bulldog_dev *dev, u8 addr, u8 reg, u8 val);
int bulldog_i2c_reg_read(struct bulldog_dev *dev, u8 addr, u8 reg,
			 u8 *buf, int len);
int bulldog_i2c_tuner_write(struct bulldog_dev *dev, u8 demod_addr,
			    u8 tuner_addr, u8 reg, u8 val);
int bulldog_i2c_tuner_read(struct bulldog_dev *dev, u8 demod_addr,
			   u8 tuner_addr, u8 reg, u8 *buf, int len);

/* bulldog_fx2.c — URB streaming */
int  bulldog_alloc_urbs(struct bulldog_dev *dev);
void bulldog_free_urbs(struct bulldog_dev *dev);
int  bulldog_start_urbs(struct bulldog_dev *dev);
void bulldog_stop_urbs(struct bulldog_dev *dev);

/* tc90532 internal system identifiers (not exposed in ioctl) */
#define TC90532_ISDB_T  1
#define TC90532_ISDB_S  2

/* mxl5007.c */
int mxl5007_tune(struct bulldog_dev *dev, u32 rf_hz);

/* stv6110a.c */
int stv6110a_tune(struct bulldog_dev *dev, u32 freq_khz);

/* tc90532.c */
int  tc90532_set(struct bulldog_dev *dev, int system);
int  tc90532_reset(struct bulldog_dev *dev, int system);
int  tc90532_suspend(struct bulldog_dev *dev, int system, bool suspend);
int  tc90532_set_null_drop(struct bulldog_dev *dev, int system, bool drop);
bool tc90532_is_locked(struct bulldog_dev *dev, int system);
int  tc90532_set_tsid(struct bulldog_dev *dev, u16 tsid);
u16  tc90532_select_tsid(struct bulldog_dev *dev, u8 stream);
s64  tc90532_get_cnr(struct bulldog_dev *dev, int system);

/* ioctl interface (compatible with struct ptx_freq / recisdb-rs IoctlFreq) */
struct bulldog_freq {
	__s32 freq_no; /* BS: 0-11, CS: 12-23, CATV: 3-62*, UHF: 63-112
			* (* requires BULLDOG_IOC_SET_SYSTEM_MODE=ISDB_T for C13-C24) */
	__s32 slot;    /* BS/CS: stream_id (0-7); ISDB-T/CATV: fine_adjust kHz */
};

/* System mode constants (match ptx_ioctl.h enum ptx_system_type values) */
#define BULLDOG_MODE_UNSPECIFIED  0x00  /* auto-detect from freq_no (default) */
#define BULLDOG_MODE_ISDB_T       0x10  /* CATV / UHF */
#define BULLDOG_MODE_ISDB_S       0x20  /* BS / CS */

#define BULLDOG_IOC_SET_CH          _IOW(0x8d, 0x01, struct bulldog_freq)
#define BULLDOG_IOC_START_REC       _IO (0x8d, 0x02)
#define BULLDOG_IOC_STOP_REC        _IO (0x8d, 0x03)
#define BULLDOG_IOC_GET_CNR         _IOR(0x8d, 0x04, __s64)
/* LNB power: AKB-PCR20X has no LNB supply; accept and ignore (no-op) */
#define BULLDOG_IOC_ENABLE_LNB      _IOW(0x8d, 0x05, int)
#define BULLDOG_IOC_DISABLE_LNB     _IO (0x8d, 0x06)
#define BULLDOG_IOC_SET_SYSTEM_MODE _IOW(0x8d, 0x0b, int)

/* bulldog_chrdev.c */
void bulldog_dev_free(struct kref *kref);   /* kref_put callback */
int  bulldog_chrdev_init(void);
void bulldog_chrdev_exit(void);
int  bulldog_chrdev_register(struct bulldog_dev *dev);
void bulldog_chrdev_unregister(struct bulldog_dev *dev);

/* bulldog_tune.c */
#define BULLDOG_SYSTEM_ISDB_T  0
#define BULLDOG_SYSTEM_ISDB_S  1

/* BS/CS transponder frequency table indexed by channel number (1-24).
 * Odd  = BS (ch × 19180 + 1030300 kHz).
 * Even = CS (ch × 20000 + 1573000 kHz). */
extern const u32 bulldog_bs_freq_khz[25];

int bulldog_set_channel(struct bulldog_dev *dev,
			u32 freq_khz, u8 system, u8 stream_id, u16 tsid);

#endif /* __BULLDOG_H__ */
