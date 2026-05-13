/*
 * AKB-PCR20X (Bulldog) — tuning sequence
 * Ported from BonTuner.cpp (hyrolean/BonFx2/bond/BonDriver_Bulldog/src)
 * SetRealChannel / SetISDBTChannel / SetISDBSChannel / SetISDBSFreq / ResetDemod
 */

#include <linux/delay.h>
#include <linux/ktime.h>
#include "bulldog.h"

/* ------------------------------------------------------------------ */
/* BS/CS transponder frequency table                                    */
/* ------------------------------------------------------------------ */

/*
 * Index = transponder channel number (1-24).
 * Odd  indices: BS, freq = ch × 19180 + 1030300 kHz
 * Even indices: CS, freq = ch × 20000 + 1573000 kHz
 * Index 0: unused (0).
 */
const u32 bulldog_bs_freq_khz[25] = {
	0,        /* 0: unused  */
	1049480,  /* BS ch  1   */
	1613000,  /* CS ch  2   */
	1087840,  /* BS ch  3   */
	1653000,  /* CS ch  4   */
	1126200,  /* BS ch  5   */
	1693000,  /* CS ch  6   */
	1164560,  /* BS ch  7   */
	1733000,  /* CS ch  8   */
	1202920,  /* BS ch  9   */
	1773000,  /* CS ch 10   */
	1241280,  /* BS ch 11   */
	1813000,  /* CS ch 12   */
	1279640,  /* BS ch 13   */
	1853000,  /* CS ch 14   */
	1318000,  /* BS ch 15   */
	1893000,  /* CS ch 16   */
	1356360,  /* BS ch 17   */
	1933000,  /* CS ch 18   */
	1394720,  /* BS ch 19   */
	1973000,  /* CS ch 20   */
	1433080,  /* BS ch 21   */
	2013000,  /* CS ch 22   */
	1471440,  /* BS ch 23   */
	2053000,  /* CS ch 24   */
};

/* ------------------------------------------------------------------ */
/* Lock polling helper — ResetDemod inner loop                          */
/* ------------------------------------------------------------------ */

/*
 * Poll tc90532_is_locked() every 40 ms up to wait_ms.
 * Returns true if locked within the deadline.
 */
static bool bulldog_wait_lock(struct bulldog_dev *dev, int system, int wait_ms)
{
	int elapsed = 0;

	while (elapsed < wait_ms) {
		msleep(40);
		elapsed += 40;
		if (tc90532_is_locked(dev, system))
			return true;
	}
	return false;
}

/* ------------------------------------------------------------------ */
/* ISDB-T tuning — SetISDBTChannel + ResetDemod                         */
/* ------------------------------------------------------------------ */

/*
 * BonTuner.cpp constants used here:
 *   ISDBTCOMMANDSENDTIMES = 2   (retry count)
 *   ISDBTCOMMANDSENDWAIT  = 100 ms (wait between retries)
 *   CHANNELWAIT           = 800 ms (lock timeout)
 */
static int bulldog_tune_isdb_t(struct bulldog_dev *dev, u32 freq_khz)
{
	int attempt, ret;

	/* Mode switch: suspend ISDB-S, activate ISDB-T */
	tc90532_suspend(dev, TC90532_ISDB_S, true);
	tc90532_suspend(dev, TC90532_ISDB_T, false);
	msleep(40);

	/* SetISDBTChannel × 2 (ISDBTCOMMANDSENDTIMES = 2) */
	for (attempt = 0; attempt < 2; attempt++) {
		ret = mxl5007_tune(dev, freq_khz * 1000);
		if (ret)
			return ret;
		msleep(30);
		ret = tc90532_set(dev, TC90532_ISDB_T);
		if (ret)
			return ret;
		if (attempt < 1)
			msleep(100); /* ISDBTCOMMANDSENDWAIT */
	}

	/* ResetDemod: soft-reset → wait lock → null-packet drop */
	ret = tc90532_reset(dev, TC90532_ISDB_T);
	if (ret)
		return ret;
	if (!bulldog_wait_lock(dev, TC90532_ISDB_T, 800))
		return -ETIMEDOUT;
	ret = tc90532_set_null_drop(dev, TC90532_ISDB_T, true);
	if (ret)
		return ret;
	msleep(40);
	return 0;
}

/* ------------------------------------------------------------------ */
/* ISDB-S tuning — SetISDBSChannel + ResetDemod                         */
/* ------------------------------------------------------------------ */

/*
 * BonTuner.cpp constants used here:
 *   ISDBSCOMMANDSENDTIMES = 1   (single attempt)
 *   ISDBSSETTSIDWAIT      = 800 ms (TSID acquisition timeout)
 *   ISDBSSETTSLOCKWAIT    = 10  ms (extra wait after lock acquired)
 *   CHANNELWAIT           = 800 ms (lock timeout in ResetDemod)
 *
 * stream_id: 0-7 selects the stream whose TSID lower 3 bits match.
 *            0xFF auto-selects the first non-zero TSID found.
 * tsid:      0 = auto-select via stream_id; non-zero = use directly.
 */
static int bulldog_tune_isdb_s(struct bulldog_dev *dev,
				u32 freq_khz, u8 stream_id, u16 tsid)
{
	const u16 orig_tsid = tsid;
	ktime_t deadline;
	bool locked = false;
	int ret;

	/* Mode switch: sleep MxL5007, suspend ISDB-T, activate ISDB-S */
	ret = mxl5007_tune(dev, 0);
	if (ret)
		return ret;
	tc90532_suspend(dev, TC90532_ISDB_T, true);
	tc90532_suspend(dev, TC90532_ISDB_S, false);
	msleep(40);

	/*
	 * SetISDBSFreq:
	 *   STV6110A tune → msleep(30) → SetTC90502(S) × 2 → ResetTC90502(S)
	 *
	 * tc90532_set is called twice: this matches the original SetISDBSFreq
	 * which calls SetTC90502 and then again in the outer loop body.
	 */
	ret = stv6110a_tune(dev, freq_khz);
	if (ret)
		return ret;
	msleep(30);
	ret = tc90532_set(dev, TC90532_ISDB_S);
	if (ret)
		return ret;
	ret = tc90532_set(dev, TC90532_ISDB_S);
	if (ret)
		return ret;
	ret = tc90532_reset(dev, TC90532_ISDB_S);
	if (ret)
		return ret;

	/* TSID acquisition loop (ISDBSSETTSIDWAIT = 800 ms) */
	tc90532_set_tsid(dev, 0);
	deadline = ktime_add_ms(ktime_get(), 800);

	while (ktime_before(ktime_get(), deadline)) {
		if (!locked) {
			locked = tc90532_is_locked(dev, TC90532_ISDB_S);
			if (locked)
				msleep(10); /* ISDBSSETTSLOCKWAIT */
		} else {
			if (!tsid)
				tsid = tc90532_select_tsid(dev, stream_id);
			if (tsid) {
				tc90532_set_tsid(dev, tsid);
				break;
			}
		}
		usleep_range(400, 600);
	}

	if (!tsid) {
		if (orig_tsid != 0) {
			dev_err(&dev->intf->dev,
				"ISDB-S: TSID 0x%04X not found on transponder\n",
				orig_tsid);
			return -ETIMEDOUT;
		}
		dev_warn(&dev->intf->dev,
			 "ISDB-S: TSID not found (stream_id=0x%02X), falling back to TS0\n",
			 stream_id);
	}

	/* ResetDemod: soft-reset → wait lock → null-packet drop */
	ret = tc90532_reset(dev, TC90532_ISDB_S);
	if (ret)
		return ret;
	if (!bulldog_wait_lock(dev, TC90532_ISDB_S, 800))
		return -ETIMEDOUT;
	ret = tc90532_set_null_drop(dev, TC90532_ISDB_S, true);
	if (ret)
		return ret;
	msleep(40);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Public entry point — called from ioctl SET_CH (Phase 5)             */
/* ------------------------------------------------------------------ */

int bulldog_set_channel(struct bulldog_dev *dev,
			u32 freq_khz, u8 system, u8 stream_id, u16 tsid)
{
	if (system == BULLDOG_SYSTEM_ISDB_T)
		return bulldog_tune_isdb_t(dev, freq_khz);
	if (system == BULLDOG_SYSTEM_ISDB_S)
		return bulldog_tune_isdb_s(dev, freq_khz, stream_id, tsid);
	return -EINVAL;
}
