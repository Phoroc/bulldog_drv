/*
 * STV6110A satellite tuner control
 * Ported from tc90532.cpp SetStv6110a() (hyrolean/BonFx2/bond/BonDriver_Bulldog/src/TC90532)
 *
 * Accessed via TC90532 (addr=0x11) I2C bridge (bulldog_i2c_tuner_write).
 * XTAL = 16 MHz fixed.
 */

#include <linux/delay.h>
#include "bulldog.h"

/* ------------------------------------------------------------------ */
/* Initial register values (tc90532.cpp SetStv6110a)                    */
/* ------------------------------------------------------------------ */

static const u8 stv6110a_init[8] = {
	0x07, 0x13, 0xDC, 0x85, 0x17, 0x01, 0xE6, 0x1E,
};

/* ------------------------------------------------------------------ */
/* stv6110a_tune — SetStv6110a                                          */
/* ------------------------------------------------------------------ */

/*
 * Prescaler / P / rDivOpt calculation (XTAL=16 MHz):
 *
 * For all frequency ranges, divider = round(freq_MHz).
 * With XTAL=16, r=4 (rDivOpt=1) and P=1: r * 2^(P+1) / XTAL = 1.
 * With XTAL=16, r=8 (rDivOpt=2) and P=0: r * 2^(P+1) / XTAL = 1.
 * So: divider = round(freq_khz / 1000) = (freq_khz + 500) / 1000.
 *
 * reg3 upper nibble encodes (rDivOpt, Presc, P):
 *   freq ≤ 1023 MHz : P=1, Presc=0, rDivOpt=1 → 0x50
 *   1023 < freq ≤ 1300 MHz: P=1, Presc=1, rDivOpt=1 → 0x70
 *   1300 < freq ≤ 2046 MHz: P=0, Presc=0, rDivOpt=2 → 0x80
 *   freq > 2046 MHz        : P=0, Presc=1, rDivOpt=2 → 0xA0
 *
 * CF = 0x18: hardcoded in the original for symb=28.86 MHz
 *   (overrides the formula result; tc90532.cpp line "CF = 0x18;")
 */
int stv6110a_tune(struct bulldog_dev *dev, u32 freq_khz)
{
	u16 div;
	u8  reg2, reg3;
	u32 freq_mhz_x10;
	int i, ret = 0;

#define STV_W(reg, val) \
	bulldog_i2c_tuner_write(dev, BULLDOG_I2C_DEMOD_S, \
				BULLDOG_I2C_TUNER_S, (reg), (val))

	/* 1. Write all 8 initial registers (reg 0x00 – 0x07) */
	for (i = 0; i < 8 && !ret; i++)
		ret = STV_W(i, stv6110a_init[i]);
	if (ret)
		return ret;

	/*
	 * 2. Re-write reg 0x00 with XTAL offset applied.
	 * K = XTAL - 16 = 0, so STB6110A[0] = (0x07 & 0x07) | (0 << 3) = 0x07.
	 * Value is unchanged; write is kept to match the original sequence.
	 */
	ret = STV_W(0x00, stv6110a_init[0]);
	if (ret)
		return ret;

	/* 3. Compute divider and reg3 control bits */
	div          = (u16)((freq_khz + 500) / 1000);
	freq_mhz_x10 = (freq_khz + 50) / 100;   /* MHz × 10, rounded */

	if (freq_mhz_x10 <= 10230)
		reg3 = 0x50;
	else if (freq_mhz_x10 <= 13000)
		reg3 = 0x70;
	else if (freq_mhz_x10 <= 20460)
		reg3 = 0x80;
	else
		reg3 = 0xA0;

	reg2  = (u8)(div & 0xFF);
	reg3 |= (u8)((div >> 8) & 0x0F);

	ret = STV_W(0x02, reg2);
	if (!ret)
		ret = STV_W(0x03, reg3);
	if (ret)
		return ret;

	/* 4. VCO calibration start: reg5 bit2 set */
	ret = STV_W(0x05, stv6110a_init[5] | 0x04);
	if (ret)
		return ret;
	msleep(100);

	/*
	 * 5. Set channel filter bandwidth.
	 * CF = 0x18 is hardcoded for symb=28.86 MHz
	 * (tc90532.cpp: "CF = 0x18;" overrides the computed value).
	 * STB6110A[4] = 0x17; 0x17 & 0xE0 = 0x00; 0x00 | 0x18 = 0x18.
	 */
	ret = STV_W(0x04, (stv6110a_init[4] & 0xE0) | 0x18);
	if (ret)
		return ret;

	/* 6. IQ calibration start: reg5 bit1 set */
	ret = STV_W(0x05, stv6110a_init[5] | 0x02);
	if (ret)
		return ret;
	msleep(100);

#undef STV_W
	return ret;
}
