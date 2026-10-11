// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6878 MIPI TX D-PHY.
 *
 * The register map and the PLL/lane sequences follow the MediaTek vendor
 * display driver for this SoC. The lane-swap mux in the display subsystem
 * and the efuse impedance codes are not touched; they are left as
 * programmed by the bootloader.
 */

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MIPITX_LANE_CON			0x0004
#define LANE_CON_BG_ON				0x3fff0180
#define LANE_CON_ACTIVE				0x3fff00c0
#define LANE_CON_OFF				0x3fff0100

#define MIPITX_VOLTAGE_SEL		0x0008
#define RG_DSI_PRD_REF_SEL			GENMASK(5, 0)
#define RG_DSI_HSTX_LDO_REF_SEL			GENMASK(9, 6)

#define MIPITX_PRESERVED		0x000c
#define PRESERVED_LT_2500M			0xffff00f0
#define PRESERVED_GE_2500M			0xffff0030

#define MIPITX_PLL_PWR			0x0028
#define AD_DSI_PLL_SDM_PWR_ON			BIT(0)
#define AD_DSI_PLL_SDM_ISO_EN			BIT(1)

#define MIPITX_PLL_CON0			0x002c
#define MIPITX_PLL_CON1			0x0030
#define RG_DSI_PLL_EN				BIT(0)
#define RG_DSI_PLL_POSDIV			GENMASK(10, 8)
#define RG_DSI_PLL_FBSEL			BIT(13)
#define RG_DSI_PLL_DIV3_EN			BIT(28)
#define MIPITX_PLL_CON4			0x003c
#define PLL_CON4_DEFAULT			0x00ff12e0

#define MIPITX_PHY_SEL0			0x0040
#define FLD_MIPI_TX_LPRX0_LN_SEL		GENMASK(6, 4)
#define FLD_MIPI_TX_LPRX1_LN_SEL		GENMASK(10, 8)

#define MIPITX_SW_CTRL_CON4		0x0050
#define SW_ANA_CK_EN				BIT(0)

#define MIPITX_CK_CKMODE_EN		0x0320
#define DSI_CK_CKMODE_EN			BIT(0)

#define MIPITX_REF_RATE			26000000

/*
 * The PLL power-up sequence needs sleeping delays, so it runs from the
 * prepare/unprepare clock ops rather than the atomic enable/disable ones.
 */
static int mtk_mipi_tx_pll_prepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = mipi_tx->regs;
	u32 rate = mipi_tx->data_rate / 1000000;
	unsigned int txdiv, txdiv0;
	u64 pcw;

	if (rate >= 2000) {
		txdiv = 1;
		txdiv0 = 0;
	} else if (rate >= 1000) {
		txdiv = 2;
		txdiv0 = 1;
	} else if (rate >= 500) {
		txdiv = 4;
		txdiv0 = 2;
	} else if (rate >= 250) {
		txdiv = 8;
		txdiv0 = 3;
	} else if (rate >= 125) {
		txdiv = 16;
		txdiv0 = 4;
	} else {
		return -EINVAL;
	}

	/* Keep the PLL the bootloader left running for the splash screen. */
	if (readl(base + MIPITX_PLL_CON1) & RG_DSI_PLL_EN)
		return 0;

	mtk_phy_update_field(base + MIPITX_VOLTAGE_SEL, RG_DSI_PRD_REF_SEL,
			     rate < 2500 ? 0x0 : 0x4);
	mtk_phy_update_field(base + MIPITX_VOLTAGE_SEL, RG_DSI_HSTX_LDO_REF_SEL, 0x7);
	writel(rate < 2500 ? PRESERVED_LT_2500M : PRESERVED_GE_2500M,
	       base + MIPITX_PRESERVED);
	writel(PLL_CON4_DEFAULT, base + MIPITX_PLL_CON4);

	/* Band gap on */
	writel(LANE_CON_BG_ON, base + MIPITX_LANE_CON);
	usleep_range(500, 600);
	writel(LANE_CON_ACTIVE, base + MIPITX_LANE_CON);

	/* PLL SDM power on, then release isolation */
	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);
	usleep_range(30, 100);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_FBSEL);

	/* PCW[31:24] integer, PCW[23:0] fraction of (rate / 2) * txdiv / 26 MHz */
	pcw = div_u64(((u64)(mipi_tx->data_rate / 2) * txdiv) << 24, MIPITX_REF_RATE);
	writel(pcw, base + MIPITX_PLL_CON0);

	mtk_phy_update_field(base + MIPITX_PLL_CON1, RG_DSI_PLL_POSDIV, txdiv0);
	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_DIV3_EN);
	mtk_phy_set_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);

	usleep_range(50, 100);

	return 0;
}

static void mtk_mipi_tx_pll_unprepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = mipi_tx->regs;

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	mtk_phy_clear_bits(base + MIPITX_SW_CTRL_CON4, SW_ANA_CK_EN);

	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);

	writel(LANE_CON_BG_ON, base + MIPITX_LANE_CON);
	writel(LANE_CON_OFF, base + MIPITX_LANE_CON);
}

static int mtk_mipi_tx_pll_determine_rate(struct clk_hw *hw,
					  struct clk_rate_request *req)
{
	req->rate = clamp_val(req->rate, 125000000, 2500000000UL);

	return 0;
}

static const struct clk_ops mtk_mipi_tx_pll_ops = {
	.prepare = mtk_mipi_tx_pll_prepare,
	.unprepare = mtk_mipi_tx_pll_unprepare,
	.determine_rate = mtk_mipi_tx_pll_determine_rate,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mtk_mipi_tx_pll_recalc_rate,
};

/* No lane swap: the clock lane is on the CK pad */
static void mtk_mipi_tx_power_on_signal(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);
	void __iomem *base = mipi_tx->regs;

	mtk_phy_set_bits(base + MIPITX_CK_CKMODE_EN, DSI_CK_CKMODE_EN);
	mtk_phy_update_field(base + MIPITX_PHY_SEL0, FLD_MIPI_TX_LPRX0_LN_SEL, 0x0);
	mtk_phy_update_field(base + MIPITX_PHY_SEL0, FLD_MIPI_TX_LPRX1_LN_SEL, 0x5);
}

static void mtk_mipi_tx_power_off_signal(struct phy *phy)
{
}

const struct mtk_mipitx_data mt6878_mipitx_data = {
	.mipi_tx_clk_ops = &mtk_mipi_tx_pll_ops,
	.mipi_tx_enable_signal = mtk_mipi_tx_power_on_signal,
	.mipi_tx_disable_signal = mtk_mipi_tx_power_off_signal,
};
