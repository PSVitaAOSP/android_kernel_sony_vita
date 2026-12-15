// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: the GPU clock scaled with the GPU's load.
 *
 * Sony's ScePower never scales it by load: each title sets its own clock (111 MHz unless it
 * asks for more). Android has no such request, so the clock follows the share of time the GPU
 * was busy, as devfreq's simple_ondemand governor sets it; the levels, their voltages (from
 * the chip's IDs, vita-vid) and the switch itself (clk-vita) are ScePower's.
 *
 * Busy time is the master's TA-or-3D cycle counter (EMU_TA_OR_3D_CYCLE): cycles of the core
 * clock in which the TA or the 3D ran, over the clock's rate. psp2sgx_hw_init switches the
 * counters on as Sony's driver does for Razor. Each sample covers one rate:
 * devfreq samples just before it changes the clock. The 32-bit counter wraps after 19 s at
 * 222 MHz; a sample later than that (the polling timer is deferred while every CPU idles)
 * reads less busy than it was.
 */
#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/pm_opp.h>
#include <linux/soc/sony/vita-vid.h>

#include "psp2sgx_drv.h"

/* simple_ondemand's thresholds: panfrost's, chosen there by experiment */
#define PSP2SGX_DEVFREQ_UP		45
#define PSP2SGX_DEVFREQ_DOWN		5
#define PSP2SGX_DEVFREQ_POLL_MS		32

static int psp2sgx_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct dev_pm_opp *opp = devfreq_recommended_opp(dev, freq, flags);

	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);
	return dev_pm_opp_set_rate(dev, *freq);
}

static int psp2sgx_devfreq_status(struct device *dev, struct devfreq_dev_status *status)
{
	struct psp2sgx_device *sgx = dev_get_drvdata(dev);
	struct psp2sgx_devfreq *df = &sgx->devfreq;
	u32 cycles = sgx_read(sgx, SGX_MASTER_CORE + SGX_EMU_TA_OR_3D_CYCLE);
	unsigned long rate = clk_get_rate(sgx->clk);
	ktime_t now = ktime_get();
	u64 total = ktime_us_delta(now, df->at);
	u64 busy = div_u64((u64)(cycles - df->cycles) * USEC_PER_SEC, rate);

	/* in microseconds: nanoseconds overflow an unsigned long after 4.3 s */
	status->current_frequency = rate;
	status->total_time = total;
	status->busy_time = min(busy, total);
	df->cycles = cycles;
	df->at = now;
	return 0;
}

static int psp2sgx_devfreq_cur_freq(struct device *dev, unsigned long *freq)
{
	struct psp2sgx_device *sgx = dev_get_drvdata(dev);

	*freq = clk_get_rate(sgx->clk);
	return 0;
}

static struct devfreq_dev_profile psp2sgx_devfreq_profile = {
	.timer = DEVFREQ_TIMER_DEFERRABLE,
	.polling_ms = PSP2SGX_DEVFREQ_POLL_MS,
	.target = psp2sgx_devfreq_target,
	.get_dev_status = psp2sgx_devfreq_status,
	.get_cur_freq = psp2sgx_devfreq_cur_freq,
};

/* The counter's base after the GPU's power came back (the counters start again at 0) */
void psp2sgx_devfreq_resume(struct psp2sgx_device *sgx)
{
	sgx->devfreq.cycles = sgx_read(sgx, SGX_MASTER_CORE + SGX_EMU_TA_OR_3D_CYCLE);
	sgx->devfreq.at = ktime_get();
}

/*
 * The levels and their voltages, and the level the boot loader left set through the OPP core
 * so that it knows it; before the GPU's power is on (the supply may not be there yet).
 */
int psp2sgx_devfreq_init(struct psp2sgx_device *sgx)
{
	static const char * const supplies[] = { "vddg", NULL };
	struct device *dev = sgx->dev;
	struct dev_pm_opp *opp;
	unsigned long freq;
	int err;

	err = devm_pm_opp_set_regulators(dev, supplies);
	if (err)
		return dev_err_probe(dev, err, "no GPU supply\n");
	err = devm_pm_opp_of_add_table(dev);
	if (err)
		return dev_err_probe(dev, err, "no GPU operating points\n");
	err = vita_vid_opp_set_voltages(dev);
	if (err)
		return err;

	freq = clk_get_rate(sgx->clk);
	opp = devfreq_recommended_opp(dev, &freq, 0);
	if (IS_ERR(opp))
		return dev_err_probe(dev, PTR_ERR(opp), "GPU clock %lu Hz has no level\n",
				     clk_get_rate(sgx->clk));
	err = dev_pm_opp_set_opp(dev, opp);
	dev_pm_opp_put(opp);
	if (err)
		return dev_err_probe(dev, err, "cannot set the GPU's level\n");
	psp2sgx_devfreq_profile.initial_freq = freq;
	return 0;
}

/* The scaling started, once the GPU runs */
int psp2sgx_devfreq_start(struct psp2sgx_device *sgx)
{
	struct psp2sgx_devfreq *df = &sgx->devfreq;
	struct devfreq *devfreq;

	psp2sgx_devfreq_resume(sgx);
	df->ondemand.upthreshold = PSP2SGX_DEVFREQ_UP;
	df->ondemand.downdifferential = PSP2SGX_DEVFREQ_DOWN;
	devfreq = devm_devfreq_add_device(sgx->dev, &psp2sgx_devfreq_profile,
					  DEVFREQ_GOV_SIMPLE_ONDEMAND, &df->ondemand);
	if (IS_ERR(devfreq))
		return dev_err_probe(sgx->dev, PTR_ERR(devfreq), "no GPU devfreq\n");
	df->devfreq = devfreq;
	return 0;
}
