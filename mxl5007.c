/*
 * MxL5007 terrestrial tuner control
 * Ported from MxL5007.cpp / tc90532.cpp (hyrolean/BonFx2/bond/BonDriver_Bulldog/src/TC90532)
 *
 * Accessed via TC90532 I2C bridge (bulldog_i2c_tuner_write/read).
 * Fixed configuration: ISDB-T mode, XTAL=16MHz, IF=4MHz,
 * Normal IF polarity, clock output disabled.
 */

#include <linux/delay.h>
#include "bulldog.h"

/* ------------------------------------------------------------------ */
/* Init register table                                                  */
/* ------------------------------------------------------------------ */

/*
 * Pre-computed from MxL5007_Init() with:
 *   Mode          = MxL_MODE_ISDBT  (0x06 bit[4:0] = 0x10)
 *   IF_Freq       = MxL_IF_4_MHZ   (reg 0x02 bit[3:0] = 0x00)
 *   IF_Spectrum   = MxL_NORMAL_IF  (reg 0x02 bit[4]   = 0)
 *   Xtal_Freq     = MxL_XTAL_16_MHZ(reg 0x03 bit[7:4] = 0x00,
 *                                    reg 0x05 bit[3:0] = 0x00)
 *   ClkOut_Enable = 0               (reg 0x03 bit[3]   = 0)
 *   ClkOut_Amp    = 0               (reg 0x03 bit[2:0] = 0)
 *
 * Values are the fixed output of MxL5007_Init() under the above parameters,
 * manually expanded from MxL5007.cpp (hyrolean/BonFx2/bond/BonDriver_Bulldog/src/TC90532).
 */
static const u8 mxl5007_init_regs[][2] = {
	{0x02, 0x00}, {0x03, 0x00}, {0x05, 0x00}, {0x06, 0x10},
	{0x2E, 0x15}, {0x30, 0x10}, {0x45, 0x58}, {0x48, 0x19},
	{0x52, 0x03}, {0x53, 0x44}, {0x6A, 0x4B}, {0x76, 0x00},
	{0x78, 0x18}, {0x7A, 0x17}, {0x85, 0x06}, {0x01, 0x01},
};

/* ------------------------------------------------------------------ */
/* Frequency → 10.6 fixed-point conversion (MxL5007_RFTune)            */
/* ------------------------------------------------------------------ */

/*
 * Converts rf_hz to the 16-bit dig_rf_freq used by the tuner:
 *   bits[15:6] = integer MHz
 *   bits[ 5:0] = fractional part (each bit = 1/2 of the previous frac_div)
 *
 * The final +1 corrects for rounding when the sub-fractional remainder
 * exceeds 7.8125 kHz (= 1/128 MHz).
 */
static u16 mxl5007_freq_to_dig(u32 rf_hz)
{
	u32 dig  = rf_hz / 1000000;
	u32 rem  = rf_hz % 1000000;
	u32 fdiv = 1000000;
	int i;

	for (i = 0; i < 6; i++) {
		dig <<= 1;
		fdiv >>= 1;
		if (rem > fdiv) {
			rem -= fdiv;
			dig++;
		}
	}
	if (rem > 7812)
		dig++;

	return (u16)dig;
}

/* ------------------------------------------------------------------ */
/* RFTune register array builder (MxL5007_RFTune, 6 MHz BW)            */
/* ------------------------------------------------------------------ */

#define MXL_RFTUNE_LEN 10

static void mxl5007_build_rftune(u32 rf_hz, u8 regs[MXL_RFTUNE_LEN][2])
{
	u16 dig = mxl5007_freq_to_dig(rf_hz);

	regs[0][0] = 0x0F; regs[0][1] = 0x00; /* abort tune */
	regs[1][0] = 0x0C; regs[1][1] = 0x15; /* 6 MHz BW   */
	regs[2][0] = 0x0D; regs[2][1] = dig & 0xFF;
	regs[3][0] = 0x0E; regs[3][1] = (dig >> 8) & 0xFF;
	regs[4][0] = 0x1F; regs[4][1] = 0x87;
	regs[5][0] = 0x20; regs[5][1] = 0x1F;
	regs[6][0] = 0x21; regs[6][1] = 0x87;
	regs[7][0] = 0x22; regs[7][1] = 0x1F;
	regs[8][0] = 0x80; regs[8][1] = (rf_hz >= 333000000U) ? 0x41 : 0x01;
	regs[9][0] = 0x0F; regs[9][1] = 0x01; /* start tune */
}

/* ------------------------------------------------------------------ */
/* mxl5007_tune — SetMxl5007                                            */
/* ------------------------------------------------------------------ */

/*
 * rf_hz = 0 : sleep only (stand-by, no wake-up)
 * rf_hz > 0 : init → rftune → standby → wakeup → rftune
 *
 * Sequence ported from tc90532.cpp::SetMxl5007() (hyrolean/BonFx2/bond/BonDriver_Bulldog/src/TC90532)
 * (MxL_Tuner_Init → MxL_Stand_By → MxL_Wake_Up).
 */
int mxl5007_tune(struct bulldog_dev *dev, u32 rf_hz)
{
	u8 rftune[MXL_RFTUNE_LEN][2];
	int i, ret = 0;

	mxl5007_build_rftune(rf_hz, rftune);

#define MXL_W(reg, val) \
	bulldog_i2c_tuner_write(dev, BULLDOG_I2C_DEMOD_T, \
				BULLDOG_I2C_TUNER_T, (reg), (val))

	/* 1. Soft reset (MxL_Soft_Reset: single pair {0xFF, 0x00}) */
	ret = MXL_W(0xFF, 0x00);
	if (ret)
		return ret;

	/* 2. Init register table */
	for (i = 0; i < ARRAY_SIZE(mxl5007_init_regs) && !ret; i++)
		ret = MXL_W(mxl5007_init_regs[i][0], mxl5007_init_regs[i][1]);
	if (ret)
		return ret;

	/* 3. RFTune (even for rf_hz=0 to set a stable abort state) */
	for (i = 0; i < MXL_RFTUNE_LEN && !ret; i++)
		ret = MXL_W(rftune[i][0], rftune[i][1]);
	if (ret)
		return ret;
	msleep(3);

	/* 4. Stand-by (MxL_Stand_By: {0x01,0x00} then {0x0F,0x00}) */
	ret = MXL_W(0x01, 0x00);
	if (!ret)
		ret = MXL_W(0x0F, 0x00);
	if (ret)
		return ret;

	/* 5. Wake-up + RFTune re-run (rf_hz > 0 only) */
	if (rf_hz > 0) {
		ret = MXL_W(0x01, 0x01);
		if (ret)
			return ret;
		for (i = 0; i < MXL_RFTUNE_LEN && !ret; i++)
			ret = MXL_W(rftune[i][0], rftune[i][1]);
		msleep(3);
	}

#undef MXL_W
	return ret;
}
