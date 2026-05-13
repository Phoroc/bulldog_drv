/*
 * TC90532 demodulator control
 * Ported from tc90532.cpp (hyrolean/BonFx2/bond/BonDriver_Bulldog/src/TC90532)
 * and BonTuner.cpp (hyrolean/BonFx2 BonDriver_Bulldog/src)
 */

#include <linux/delay.h>
#include "bulldog.h"

/* ------------------------------------------------------------------ */
/* Register tables                                                      */
/* ------------------------------------------------------------------ */

/* SetTC90502(ISDB_T) — 17 writes, all to DEMOD_T (0x10) */
static const u8 tc90532_isdb_t_seq[][2] = {
	{0x01, 0x40}, {0x0E, 0x11}, {0x0F, 0x11},
	{0x13, 0x33}, {0x14, 0x20}, {0x23, 0x38},
	{0x25, 0x00}, {0x30, 0x20}, {0x31, 0x0D},
	{0x32, 0x56}, {0x47, 0x10}, {0x58, 0x08},
	{0x7D, 0xD2}, {0xF4, 0x80}, {0x73, 0x01},
	{0x74, 0x02}, {0x71, 0x20},
};

/*
 * SetTC90502(ISDB_S) — 14 writes.
 * 0x10 and 0x0F go to DEMOD_T (0x10); all others go to DEMOD_S (0x11).
 * Note: reg 0x0E appears at BOTH DEMOD_T {0x0E,0x77} and DEMOD_S {0x0E,0x50},
 * so we must encode the I2C address explicitly in each entry.
 */
static const struct { u8 addr; u8 reg; u8 val; } tc90532_isdb_s_seq[] = {
	{0x11, 0x01, 0x80},
	{0x11, 0x03, 0x01},
	{0x11, 0x06, 0x40},
	{0x10, 0x0E, 0x77}, /* PSK output — DEMOD_T */
	{0x10, 0x0F, 0x77}, /* PSK output — DEMOD_T */
	{0x11, 0x07, 0x11},
	{0x11, 0x08, 0x11},
	{0x11, 0x0C, 0x59},
	{0x11, 0x0D, 0xF2},
	{0x11, 0x0E, 0x50}, /* XSEL — DEMOD_S (same reg number, different addr) */
	{0x11, 0x10, 0xB1},
	{0x11, 0x11, 0x40},
	{0x11, 0x85, 0x7A},
	{0x11, 0xA5, 0x00},
};

/* ------------------------------------------------------------------ */
/* tc90532_set — SetTC90502                                             */
/* ------------------------------------------------------------------ */

int tc90532_set(struct bulldog_dev *dev, int system)
{
	int i, ret = 0;

	if (system == TC90532_ISDB_T) {
		for (i = 0; i < ARRAY_SIZE(tc90532_isdb_t_seq) && !ret; i++)
			ret = bulldog_i2c_reg_write(dev,
						    BULLDOG_I2C_DEMOD_T,
						    tc90532_isdb_t_seq[i][0],
						    tc90532_isdb_t_seq[i][1]);
	} else {
		for (i = 0; i < ARRAY_SIZE(tc90532_isdb_s_seq) && !ret; i++)
			ret = bulldog_i2c_reg_write(dev,
						    tc90532_isdb_s_seq[i].addr,
						    tc90532_isdb_s_seq[i].reg,
						    tc90532_isdb_s_seq[i].val);
	}
	return ret;
}

/* ------------------------------------------------------------------ */
/* tc90532_reset — ResetTC90502                                         */
/* ------------------------------------------------------------------ */

int tc90532_reset(struct bulldog_dev *dev, int system)
{
	if (system == TC90532_ISDB_T)
		return bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_T, 0x01, 0x40);
	return bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S, 0x03, 0x01);
}

/* ------------------------------------------------------------------ */
/* tc90532_suspend — SuspendTC90502                                     */
/* ------------------------------------------------------------------ */

int tc90532_suspend(struct bulldog_dev *dev, int system, bool suspend)
{
	int ret;

	if (system == TC90532_ISDB_T)
		return bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_T,
					     0x03, suspend ? 0xF0 : 0x00);

	/* ISDB_S */
	if (suspend) {
		ret = bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S, 0x13, 0x80);
		if (!ret)
			ret = bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S, 0x15, 0x00);
		if (!ret)
			ret = bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S, 0x17, 0xFF);
	} else {
		ret = bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S, 0x13, 0x00);
		if (!ret)
			ret = bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S, 0x15, 0x1F);
		if (!ret)
			ret = bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S, 0x17, 0x00);
	}
	return ret;
}

/* ------------------------------------------------------------------ */
/* tc90532_set_null_drop — SetNuValTC90502                              */
/* ------------------------------------------------------------------ */

int tc90532_set_null_drop(struct bulldog_dev *dev, int system, bool drop)
{
	if (system == TC90532_ISDB_T)
		return bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_T,
					     0x76, drop ? 0x08 : 0x00);
	return bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S,
				     0x8E, drop ? 0x26 : 0x24);
}

/* ------------------------------------------------------------------ */
/* tc90532_is_locked — IsLockISDBT / IsLockISDBS                        */
/* ------------------------------------------------------------------ */

bool tc90532_is_locked(struct bulldog_dev *dev, int system)
{
	u8 st, seq;

	if (system == TC90532_ISDB_T) {
		if (bulldog_i2c_reg_read(dev, BULLDOG_I2C_DEMOD_T, 0x80, &st,  1) <= 0)
			return false;
		if (bulldog_i2c_reg_read(dev, BULLDOG_I2C_DEMOD_T, 0xB0, &seq, 1) <= 0)
			return false;
		return (st & 0x28) == 0 && (seq & 0x0F) >= 8;
	}

	if (bulldog_i2c_reg_read(dev, BULLDOG_I2C_DEMOD_S, 0xC3, &st, 1) <= 0)
		return false;
	return (st & 0x10) == 0;
}

/* ------------------------------------------------------------------ */
/* tc90532_set_tsid / tc90532_select_tsid                               */
/* ------------------------------------------------------------------ */

int tc90532_set_tsid(struct bulldog_dev *dev, u16 tsid)
{
	int ret;

	ret = bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S,
				    0x8F, (tsid >> 8) & 0xFF);
	if (!ret)
		ret = bulldog_i2c_reg_write(dev, BULLDOG_I2C_DEMOD_S,
					    0x90, tsid & 0xFF);
	return ret;
}

/*
 * Read TSID list from regs 0xCE-0xDD (8 × 2-byte big-endian TSIDs).
 * Returns the first TSID whose lower 3 bits match stream,
 * or 0 if not found.  stream=0xFF matches any.
 */
u16 tc90532_select_tsid(struct bulldog_dev *dev, u8 stream)
{
	u8 data[16];
	int i;

	if (bulldog_i2c_reg_read(dev, BULLDOG_I2C_DEMOD_S,
				 0xCE, data, 16) < 16)
		return 0;

	for (i = 0; i < 16; i += 2) {
		u16 tsid = ((u16)data[i] << 8) | data[i + 1];

		if (tsid == 0 || tsid == 0xFFFF)
			continue;
		if (stream == 0xFF || (tsid & 7) == stream)
			return tsid;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* tc90532_get_cnr — raw CNR register value                            */
/* ------------------------------------------------------------------ */

/*
 * ISDB-T: regs 0x8B-0x8D (24-bit big-endian)
 * ISDB-S: regs 0xBC-0xBD (16-bit big-endian)
 * Returns raw cndata as s64, or negative errno on read failure.
 */
s64 tc90532_get_cnr(struct bulldog_dev *dev, int system)
{
	u8 d[3];

	if (system == TC90532_ISDB_T) {
		if (bulldog_i2c_reg_read(dev, BULLDOG_I2C_DEMOD_T, 0x8B, d, 3) < 3)
			return -EIO;
		return (s64)(((u32)d[0] << 16) | ((u32)d[1] << 8) | d[2]);
	}

	if (bulldog_i2c_reg_read(dev, BULLDOG_I2C_DEMOD_S, 0xBC, d, 2) < 2)
		return -EIO;
	return (s64)(((u32)d[0] << 8) | d[1]);
}
