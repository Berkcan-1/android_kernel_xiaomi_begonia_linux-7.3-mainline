// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6785 ATF SIP TRNG driver for Begonia (/dev/hw_random).
 * Required by Android 16 prng_seeder -> keystore2 (earlyBootEnded).
 * Reference: Suzaku drivers/char/hw_random/mt67xx-rng.c and mtk_secure_api.h.
 */
#include <linux/arm-smccc.h>
#include <linux/hw_random.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#define MTK_SIP_KERNEL_GET_RND	0xC200026AU
#define MT67XX_RNG_MAGIC	0x74726e67U

struct begonia_rng_priv {
	struct hwrng rng;
};

static void begonia_rng_sec_read(u32 val[4])
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_GET_RND, MT67XX_RNG_MAGIC,
		      0, 0, 0, 0, 0, 0, &res);
	val[0] = (u32)res.a0;
	val[1] = (u32)res.a1;
	val[2] = (u32)res.a2;
	val[3] = (u32)res.a3;
}

static int begonia_rng_read(struct hwrng *rng, void *buf, size_t max, bool wait)
{
	u32 val[4];
	u8 *dst = buf;
	size_t done = 0;

	if (!buf || !max)
		return 0;

	while (max > 0) {
		size_t chunk = min(max, sizeof(val));

		begonia_rng_sec_read(val);
		memcpy(dst, val, chunk);
		dst += chunk;
		done += chunk;
		max -= chunk;
	}

	return done;
}

static int begonia_rng_probe(struct platform_device *pdev)
{
	struct begonia_rng_priv *priv;
	u32 probe_val[4] = { 0 };
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6785"))
		return -ENODEV;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	begonia_rng_sec_read(probe_val);
	if (!(probe_val[0] | probe_val[1] | probe_val[2] | probe_val[3]))
		dev_warn(&pdev->dev, "ATF TRNG probe returned all zeros\n");

	priv->rng.name = "mt67xx_rng";
	priv->rng.read = begonia_rng_read;
	priv->rng.priv = (unsigned long)&pdev->dev;
	priv->rng.quality = 900;

	ret = devm_hwrng_register(&pdev->dev, &priv->rng);
	if (ret) {
		dev_err(&pdev->dev, "failed to register mt67xx_rng: %d\n", ret);
		return ret;
	}

	dev_info(&pdev->dev, "MT6785 ATF TRNG (mt67xx_rng) registered\n");
	return 0;
}

static const struct of_device_id begonia_rng_match[] = {
	{ .compatible = "mediatek,mt67xx-rng" },
	{ }
};
MODULE_DEVICE_TABLE(of, begonia_rng_match);

static struct platform_driver begonia_rng_driver = {
	.probe = begonia_rng_probe,
	.driver = {
		.name = "mt67xx_rng",
		.of_match_table = begonia_rng_match,
	},
};
builtin_platform_driver(begonia_rng_driver);
