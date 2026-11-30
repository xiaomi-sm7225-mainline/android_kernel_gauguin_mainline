// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2022, The Linux Foundation. All rights reserved.

#include <linux/export.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/device.h>
#include <linux/of_platform.h>

#include "lpass-macro-common.h"

static DEFINE_MUTEX(lpass_codec_mutex);
static enum lpass_codec_version lpass_codec_version;

struct lpass_macro *lpass_macro_pds_init(struct device *dev)
{
	struct lpass_macro *l_pds;
	int ret;

	if (!of_property_present(dev->of_node, "power-domains"))
		return NULL;

	l_pds = devm_kzalloc(dev, sizeof(*l_pds), GFP_KERNEL);
	if (!l_pds)
		return ERR_PTR(-ENOMEM);

	l_pds->macro_pd = dev_pm_domain_attach_by_name(dev, "macro");
	if (IS_ERR_OR_NULL(l_pds->macro_pd)) {
		ret = l_pds->macro_pd ? PTR_ERR(l_pds->macro_pd) : -ENODATA;
		goto macro_err;
	}

	ret = pm_runtime_resume_and_get(l_pds->macro_pd);
	if (ret < 0)
		goto macro_sync_err;

	l_pds->dcodec_pd = dev_pm_domain_attach_by_name(dev, "dcodec");
	if (IS_ERR_OR_NULL(l_pds->dcodec_pd)) {
		ret = l_pds->dcodec_pd ? PTR_ERR(l_pds->dcodec_pd) : -ENODATA;
		goto dcodec_err;
	}

	ret = pm_runtime_resume_and_get(l_pds->dcodec_pd);
	if (ret < 0)
		goto dcodec_sync_err;
	return l_pds;

dcodec_sync_err:
	dev_pm_domain_detach(l_pds->dcodec_pd, false);
dcodec_err:
	pm_runtime_put(l_pds->macro_pd);
macro_sync_err:
	dev_pm_domain_detach(l_pds->macro_pd, false);
macro_err:
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(lpass_macro_pds_init);

void lpass_macro_pds_exit(struct lpass_macro *pds)
{
	if (pds) {
		pm_runtime_put(pds->macro_pd);
		dev_pm_domain_detach(pds->macro_pd, false);
		pm_runtime_put(pds->dcodec_pd);
		dev_pm_domain_detach(pds->dcodec_pd, false);
	}
}
EXPORT_SYMBOL_GPL(lpass_macro_pds_exit);

void lpass_macro_set_codec_version(enum lpass_codec_version version)
{
	mutex_lock(&lpass_codec_mutex);
	lpass_codec_version = version;
	mutex_unlock(&lpass_codec_mutex);
}
EXPORT_SYMBOL_GPL(lpass_macro_set_codec_version);

enum lpass_codec_version lpass_macro_get_codec_version(void)
{
	enum lpass_codec_version ver;

	mutex_lock(&lpass_codec_mutex);
	ver = lpass_codec_version;
	mutex_unlock(&lpass_codec_mutex);

	return ver;
}
EXPORT_SYMBOL_GPL(lpass_macro_get_codec_version);

MODULE_DESCRIPTION("Common macro driver");
MODULE_LICENSE("GPL");

/**
 * lpass_macro_link_clk_providers() - make the macro depend on its clock providers
 * @dev: macro device
 *
 * The macro clocks are provided by the DSP (q6afe clock controller), whose
 * device is created and removed together with the DSP services. Device links
 * inferred from the device tree at boot may only point to an ancestor of the
 * provider (e.g. the remoteproc), so the macro stays bound when the provider
 * goes away on a DSP restart and keeps using clocks that no longer exist.
 *
 * Link the macro to the provider devices themselves, so it is unbound (and
 * with it everything that depends on it) before its clocks go away. Providers
 * the macro is already linked to are left alone.
 */
void lpass_macro_link_clk_providers(struct device *dev)
{
	struct of_phandle_args args;
	struct device_link *link;
	struct platform_device *pdev;
	int i;

	for (i = 0; !of_parse_phandle_with_args(dev->of_node, "clocks",
						"#clock-cells", i, &args); i++) {
		bool linked = false;

		pdev = of_find_device_by_node(args.np);
		of_node_put(args.np);
		if (!pdev)
			continue;

		list_for_each_entry(link, &dev->links.suppliers, c_node) {
			if (link->supplier == &pdev->dev) {
				linked = true;
				break;
			}
		}

		if (!linked && &pdev->dev != dev &&
		    !device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
			dev_warn(dev, "failed to link to clock provider %s\n",
				 dev_name(&pdev->dev));

		put_device(&pdev->dev);
	}
}
EXPORT_SYMBOL_GPL(lpass_macro_link_clk_providers);
