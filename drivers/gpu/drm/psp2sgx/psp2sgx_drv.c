// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: DRM driver for the PowerVR SGX543MP4+ of the PlayStation Vita.
 *
 * The driver's own microkernel runs the renders on the GPU (psp2sgx_mk.c,
 * psp2sgx_job.c).  The driver
 * exposes a render node only: buffer objects in a GPU address space per open
 * file, and jobs made of checked register operations, scheduled with
 * drm_sched.  Userspace (Mesa's psp2sgx gallium driver) compiles shaders to
 * USSE and PDS code and builds the vertex and render state.
 */
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/psp2sgx_drm.h>

#include "psp2sgx_drv.h"
#include "psp2sgx_gem.h"


static int psp2sgx_ioctl_get_param(struct drm_device *drm, void *data,
				   struct drm_file *file)
{
	struct psp2sgx_device *sgx = to_psp2sgx(drm);
	struct drm_psp2sgx_get_param *args = data;

	if (args->pad)
		return -EINVAL;
	switch (args->param) {
	case DRM_PSP2SGX_PARAM_UAPI_VERSION:
		args->value = PSP2SGX_UAPI_VERSION;
		break;
	case DRM_PSP2SGX_PARAM_CORE_ID:
		args->value = sgx->core_id;
		break;
	case DRM_PSP2SGX_PARAM_CORE_REVISION:
		args->value = sgx->core_revision;
		break;
	case DRM_PSP2SGX_PARAM_NUM_CORES:
		args->value = PSP2SGX_NUM_CORES;
		break;
	case DRM_PSP2SGX_PARAM_GENERAL_HEAP_BASE:
		args->value = PSP2SGX_GENERAL_BASE;
		break;
	case DRM_PSP2SGX_PARAM_GENERAL_HEAP_SIZE:
		args->value = PSP2SGX_GENERAL_END - PSP2SGX_GENERAL_BASE;
		break;
	case DRM_PSP2SGX_PARAM_CODE_VERTEX_BASE:
		args->value = PSP2SGX_CODE_VERTEX_BASE;
		break;
	case DRM_PSP2SGX_PARAM_CODE_FRAGMENT_BASE:
		args->value = PSP2SGX_CODE_FRAGMENT_BASE;
		break;
	case DRM_PSP2SGX_PARAM_CODE_WINDOW_SIZE:
		args->value = PSP2SGX_CODE_WINDOW;
		break;
	case DRM_PSP2SGX_PARAM_PDS_HEAP_BASE:
		args->value = PSP2SGX_PDS_BASE;
		break;
	case DRM_PSP2SGX_PARAM_PDS_HEAP_SIZE:
		args->value = PSP2SGX_PDS_END - PSP2SGX_PDS_BASE;
		break;
	case DRM_PSP2SGX_PARAM_MAX_REG_OPS:
		args->value = PSP2SGX_MAX_REG_OPS;
		break;
	case DRM_PSP2SGX_PARAM_CDRAM_SIZE:
		args->value = sgx->cdram.size;
		break;
	case DRM_PSP2SGX_PARAM_SCENE_REQ_BASE:
		args->value = PSP2SGX_SCENE_BASE;
		break;
	case DRM_PSP2SGX_PARAM_SCENE_HEAP_BASE:
		args->value = PSP2SGX_SCENE_HEAP_BASE;
		break;
	case DRM_PSP2SGX_PARAM_SCENE_HEAP_SIZE:
		args->value = PSP2SGX_SCENE_END - PSP2SGX_SCENE_HEAP_BASE;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int psp2sgx_open(struct drm_device *drm, struct drm_file *file)
{
	struct psp2sgx_device *sgx = to_psp2sgx(drm);
	struct drm_gpu_scheduler *sched = &sgx->sched;
	struct psp2sgx_file *pf;
	int err;

	pf = kzalloc(sizeof(*pf), GFP_KERNEL);
	if (!pf)
		return -ENOMEM;
	mutex_init(&pf->build_lock);
	pf->vm = psp2sgx_vm_create(sgx);
	if (IS_ERR(pf->vm)) {
		err = PTR_ERR(pf->vm);
		goto err_free;
	}
	err = drm_sched_entity_init(&pf->entity, DRM_SCHED_PRIORITY_NORMAL,
				    &sched, 1, NULL);
	if (err)
		goto err_vm;
	file->driver_priv = pf;
	return 0;

err_vm:
	psp2sgx_vm_put(pf->vm);
err_free:
	kfree(pf);
	return err;
}

static void psp2sgx_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct psp2sgx_device *sgx = container_of(drm, struct psp2sgx_device, drm);
	struct psp2sgx_file *pf = file->driver_priv;

	drm_sched_entity_destroy(&pf->entity);
	kvfree(pf->build_steps);
	psp2sgx_vm_evict(sgx, pf->vm);
	psp2sgx_vm_put(pf->vm);
	kfree(pf);
}

static const struct drm_ioctl_desc psp2sgx_ioctls[] = {
	DRM_IOCTL_DEF_DRV(PSP2SGX_GET_PARAM, psp2sgx_ioctl_get_param, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PSP2SGX_BO_CREATE, psp2sgx_ioctl_bo_create, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PSP2SGX_BO_INFO, psp2sgx_ioctl_bo_info, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PSP2SGX_BO_WAIT, psp2sgx_ioctl_bo_wait, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PSP2SGX_SUBMIT, psp2sgx_ioctl_submit, DRM_RENDER_ALLOW),
};

static const struct file_operations psp2sgx_fops = {
	.owner = THIS_MODULE,
	DRM_GEM_FOPS,
	.show_fdinfo = drm_show_fdinfo,	/* buffer objects by memory */
};

static const struct drm_driver psp2sgx_driver = {
	.driver_features = DRIVER_RENDER | DRIVER_GEM | DRIVER_SYNCOBJ | DRIVER_SYNCOBJ_TIMELINE,
	.open = psp2sgx_open,
	.postclose = psp2sgx_postclose,
	.ioctls = psp2sgx_ioctls,
	.num_ioctls = ARRAY_SIZE(psp2sgx_ioctls),
	.fops = &psp2sgx_fops,
	.name = "psp2sgx",
	.desc = "PlayStation Vita SGX543MP4+",
	.major = 1,
	.minor = 0,
	.gem_create_object = psp2sgx_gem_create_object,
	.gem_prime_import = psp2sgx_gem_prime_import,
	.gem_prime_import_sg_table = drm_gem_shmem_prime_import_sg_table,
	.show_fdinfo = psp2sgx_show_fdinfo,
};

static irqreturn_t psp2sgx_irq(int irq, void *data)
{
	struct psp2sgx_device *sgx = data;

	/* Signal fences directly in hardirq; only wake the thread for slow work. */
	if (!(sgx_read(sgx, SGX_EVENT_STATUS) & SGX_EVENT_SW))
		return IRQ_NONE;
	sgx_write(sgx, SGX_EVENT_HOST_CLEAR, SGX_EVENT_SW);
	return psp2sgx_job_irq_hard(sgx) ? IRQ_WAKE_THREAD : IRQ_HANDLED;
}

static irqreturn_t psp2sgx_irq_thread(int irq, void *data)
{
	psp2sgx_job_irq(data);
	return IRQ_HANDLED;
}

static DEVICE_ATTR(memtrack, 0444, psp2sgx_memtrack_show, NULL);

static int psp2sgx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct psp2sgx_device *sgx;
	u32 smc[2];
	int err;

	sgx = devm_drm_dev_alloc(dev, &psp2sgx_driver, struct psp2sgx_device, drm);
	if (IS_ERR(sgx))
		return PTR_ERR(sgx);
	sgx->dev = dev;
	mutex_init(&sgx->hw_lock);
	spin_lock_init(&sgx->slc_lock);
	platform_set_drvdata(pdev, sgx);

	sgx->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sgx->regs))
		return PTR_ERR(sgx->regs);
	sgx->irq = platform_get_irq(pdev, 0);
	if (sgx->irq < 0)
		return sgx->irq;
	/* the core clock, scaled with the load (psp2sgx_devfreq.c) */
	sgx->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sgx->clk))
		return dev_err_probe(dev, PTR_ERR(sgx->clk), "no GPU clock\n");
	err = psp2sgx_devfreq_init(sgx);
	if (err)
		return err;

	/* sony,power-smc = <service bus>: switch the power domain through the monitor */
	sgx->power_smc = -1;
	if (!of_property_read_u32_array(dev->of_node, "sony,power-smc", smc, 2)) {
		sgx->power_smc = smc[0];
		sgx->power_smc_bus = smc[1];
	}

	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return err;

	err = psp2sgx_cdram_init(sgx);
	if (err)
		return err;
	psp2sgx_cdram_debugfs_init(sgx);
	/* before any address space: each maps it */
	err = psp2sgx_pb_init(sgx);
	if (err)
		return err;

	err = psp2sgx_hw_power_on(sgx);
	if (err)
		return err;
	dev_info(dev, "SGX core id %#x, revision %#x\n", sgx->core_id,
		 sgx->core_revision);

	err = psp2sgx_mk_init(sgx);
	if (err)
		goto err_power;
	sgx->kernel_vm = psp2sgx_vm_create(sgx);
	if (IS_ERR(sgx->kernel_vm)) {
		err = PTR_ERR(sgx->kernel_vm);
		sgx->kernel_vm = NULL;
		goto err_mk;
	}
	err = psp2sgx_hw_init(sgx);
	if (err)
		goto err_vm;
	err = psp2sgx_mk_selftest(sgx);
	if (err)
		goto err_vm;

	err = psp2sgx_sched_init(sgx);
	if (err)
		goto err_vm;

	err = devm_request_threaded_irq(dev, sgx->irq, psp2sgx_irq,
					psp2sgx_irq_thread, IRQF_SHARED,
					dev_name(dev), sgx);
	if (err)
		goto err_sched;

	err = psp2sgx_devfreq_start(sgx);
	if (err)
		goto err_irq;
	err = drm_dev_register(&sgx->drm, 0);
	if (err) {
		devm_devfreq_remove_device(dev, sgx->devfreq.devfreq);
		goto err_irq;
	}
	device_create_file(dev, &dev_attr_memtrack);
	return 0;

err_irq:
	devm_free_irq(dev, sgx->irq, sgx);
err_sched:
	psp2sgx_sched_fini(sgx);
	psp2sgx_dir_slots_reset(sgx);
	psp2sgx_vm_put(sgx->current_vm);
	sgx->current_vm = NULL;
	psp2sgx_vm_put(sgx->ptla_vm);
	sgx->ptla_vm = NULL;
err_vm:
	psp2sgx_vm_put(sgx->kernel_vm);
err_mk:
	psp2sgx_mk_fini(sgx);
err_power:
	psp2sgx_hw_power_off(sgx);
	return err;
}

static void psp2sgx_remove(struct platform_device *pdev)
{
	struct psp2sgx_device *sgx = platform_get_drvdata(pdev);

	device_remove_file(sgx->dev, &dev_attr_memtrack);
	drm_dev_unregister(&sgx->drm);
	/* no more samples of the GPU's registers before its power goes */
	devm_devfreq_remove_device(sgx->dev, sgx->devfreq.devfreq);
	devm_free_irq(sgx->dev, sgx->irq, sgx);
	psp2sgx_sched_fini(sgx);
	psp2sgx_dir_slots_reset(sgx);
	psp2sgx_vm_put(sgx->current_vm);
	sgx->current_vm = NULL;
	psp2sgx_vm_put(sgx->ptla_vm);
	sgx->ptla_vm = NULL;
	psp2sgx_hw_power_off(sgx);
	psp2sgx_vm_put(sgx->kernel_vm);
	psp2sgx_mk_fini(sgx);
}

static const struct of_device_id psp2sgx_of_match[] = {
	{ .compatible = "sony,vita-gpu" },
	{ }
};
MODULE_DEVICE_TABLE(of, psp2sgx_of_match);

/*
 * A suspend to RAM cuts the SoC's power. The jobs on the GPU finish first (userspace is
 * frozen, the queue stopped); the microkernel's region, the address spaces and their buffers
 * stay in memory, with the microkernel idle and its counters where the driver's are. The GPU's
 * bus goes down in the boot loader's power change (SMC 0x110, once, as in Sony's); at the
 * resume it comes up again as at the probe, and the parameter buffer's table is linked anew
 * (the DPM's lists went with the power: reloading them over the table the DPM had relinked
 * hung the next render, DevKit susp6a) and loaded again with the next render.
 */
static int psp2sgx_pm_suspend(struct device *dev)
{
	struct psp2sgx_device *sgx = dev_get_drvdata(dev);
	unsigned long flags;
	bool idle = false;
	int i;

	drm_sched_wqueue_stop(&sgx->sched);
	for (i = 0; i < 500 && !idle; i++) {
		spin_lock_irqsave(&sgx->fence_lock, flags);
		idle = list_empty(&sgx->mk_jobs);
		spin_unlock_irqrestore(&sgx->fence_lock, flags);
		if (!idle)
			usleep_range(1000, 2000);
	}
	if (!idle) {
		dev_err(dev, "jobs still on the GPU: no suspend\n");
		drm_sched_wqueue_start(&sgx->sched);
		return -EBUSY;
	}
	sgx_write(sgx, SGX_EVENT_HOST_ENABLE, 0);
	sgx_write(sgx, SGX_EVENT_HOST_ENABLE2, 0);
	return 0;
}

static int psp2sgx_pm_resume(struct device *dev)
{
	struct psp2sgx_device *sgx = dev_get_drvdata(dev);
	int err;

	err = psp2sgx_hw_power_on(sgx);
	if (err)
		return err;
	mutex_lock(&sgx->hw_lock);
	sgx->pb.loaded = false;
	err = psp2sgx_pb_link(sgx);
	mutex_unlock(&sgx->hw_lock);
	if (err)
		return err;
	err = psp2sgx_hw_init(sgx);
	if (err)
		return err;
	psp2sgx_devfreq_resume(sgx);
	drm_sched_wqueue_start(&sgx->sched);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(psp2sgx_pm_ops, psp2sgx_pm_suspend, psp2sgx_pm_resume);

static struct platform_driver psp2sgx_platform_driver = {
	.probe = psp2sgx_probe,
	.remove = psp2sgx_remove,
	.driver = {
		.name = "psp2sgx",
		.of_match_table = psp2sgx_of_match,
		.pm = pm_sleep_ptr(&psp2sgx_pm_ops),
	},
};
module_platform_driver(psp2sgx_platform_driver);

MODULE_DESCRIPTION("PlayStation Vita SGX543MP4+ DRM driver");
MODULE_LICENSE("GPL");
