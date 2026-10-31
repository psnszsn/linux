// SPDX-License-Identifier: GPL-2.0-only
/*
 * Root compatible and model replaced by the MediaTek LK boot loader
 *
 * The stock LK of some MediaTek phones applies its signed dtbo to the
 * device tree it boots, and a fragment there replaces the root
 * compatible with a vendor value; LK also sets the model to the SoC
 * name. The board device tree keeps its own values in the disabled
 * /lk-saved-root node: put them back on the root before drivers and
 * user space match the machine.
 */

#include <linux/init.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <linux/slab.h>

static int __init mtk_lk_root_restore(void)
{
	static const char * const names[] = { "compatible", "model" };
	struct device_node *saved;
	int i, ret = 0;

	saved = of_find_node_by_path("/lk-saved-root");
	if (!saved)
		return 0;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		const struct property *prop;
		struct property *new;

		prop = of_find_property(saved, names[i], NULL);
		if (!prop)
			continue;

		/* The unflattened tree is never freed: share name and value. */
		new = kzalloc(sizeof(*new), GFP_KERNEL);
		if (!new) {
			ret = -ENOMEM;
			break;
		}
		new->name = prop->name;
		new->length = prop->length;
		new->value = prop->value;

		ret = of_update_property(of_root, new);
		if (ret) {
			kfree(new);
			break;
		}
	}
	of_node_put(saved);

	if (ret)
		pr_err("lk-root: failed to restore the root %s: %d\n",
		       names[i], ret);
	else
		pr_info("lk-root: restored root compatible %pOFC\n", of_root);
	return ret;
}
early_initcall(mtk_lk_root_restore);
