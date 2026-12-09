	// SPDX-License-Identifier: GPL-2.0+
	/*
	 * Copyright (C) 2019 STMicroelectronics - All Rights Reserved
	 * Author(s): Yannick Fertre <yannick.fertre@st.com> for STMicroelectronics.
	 *            Philippe Cornu <philippe.cornu@st.com> for STMicroelectronics.
	 *
	 * This otm8009a panel driver is inspired from the Linux Kernel driver
	 * drivers/gpu/drm/panel/panel-orisetech-otm8009a.c.
	 */
	#define LOG_DEBUG
	#define LOG_CATEGORY LOGC_DM

	#include <common.h>
	#include <backlight.h>
	#include <dm.h>
	#include <mipi_dsi.h>
	#include <panel.h>
	#include <asm/gpio.h>
	#include <dm/device_compat.h>
	#include <linux/delay.h>
	#include <power/regulator.h>
	#include <i2c.h>
	#include <command.h>
	#include <pwm.h>

	#include <common.h>
#include <adc.h>
#include <bootm.h>
#include <clk.h>
#include <config.h>
#include <dm.h>
#include <env.h>
#include <env_internal.h>
#include <fdt_support.h>
#include <g_dnl.h>
#include <generic-phy.h>
#include <hang.h>
#include <i2c.h>
#include <init.h>
#include <led.h>
#include <log.h>
#include <malloc.h>
#include <misc.h>
#include <mtd_node.h>
#include <net.h>
#include <netdev.h>
#include <phy.h>
#include <remoteproc.h>
#include <reset.h>
#include <syscon.h>
#include <usb.h>
#include <watchdog.h>
#include <asm/io.h>
#include <asm/gpio.h>
#include <asm/arch/stm32.h>
#include <asm/arch/sys_proto.h>
#include <jffs2/load_kernel.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/iopoll.h>
#include <power/regulator.h>
#include <usb/dwc2_udc.h>


	#define OTM8009A_BACKLIGHT_DEFAULT	100
	#define OTM8009A_BACKLIGHT_MAX		255


	/* ID registers */
	#define REG_ID(n)				                (0x00 + (n))
	/* Reset and clock registers */
	#define REG_RC_RESET				            0x09
	#define  REG_RC_RESET_SOFT_RESET		        0x01
	#define REG_RC_LVDS_PLL				            0x0a
	#define  REG_RC_LVDS_PLL_PLL_EN_STAT		    0x80
	#define  REG_RC_LVDS_PLL_LVDS_CLK_RANGE(n)	    (((n) & 0x7) << 1)
	#define  REG_RC_LVDS_PLL_HS_CLK_SRC_DPHY	    0x01
	#define REG_RC_DSI_CLK				            0x0b
	#define  REG_RC_DSI_CLK_DSI_CLK_DIVIDER(n)	    (((n) & 0x1f) << 3)
	#define  REG_RC_DSI_CLK_REFCLK_MULTIPLIER(n)	((n) & 0x3)
	#define REG_RC_PLL_EN				            0x0d
	#define  REG_RC_PLL_EN_PLL_EN			        0x01
	/* DSI registers */
	#define REG_DSI_LANE				            0x10
	#define  REG_DSI_LANE_LEFT_RIGHT_PIXELS		    0x80	      /* DSI85-only */
	#define  REG_DSI_LANE_DSI_CHANNEL_MODE_DUAL	    0	          /* DSI85-only */
	#define  REG_DSI_LANE_DSI_CHANNEL_MODE_2SINGLE	0x40	      /* DSI85-only */
	#define  REG_DSI_LANE_DSI_CHANNEL_MODE_SINGLE	0x20
	#define  REG_DSI_LANE_CHA_DSI_LANES(n)		    (((n) & 0x3) << 3)
	#define  REG_DSI_LANE_CHB_DSI_LANES(n)		    (((n) & 0x3) << 1)
	#define  REG_DSI_LANE_SOT_ERR_TOL_DIS		    0x01
	#define REG_DSI_EQ				                0x11
	#define  REG_DSI_EQ_CHA_DSI_DATA_EQ(n)		    (((n) & 0x3) << 6)
	#define  REG_DSI_EQ_CHA_DSI_CLK_EQ(n)		    (((n) & 0x3) << 2)
	#define REG_DSI_CLK				                0x12
	#define  REG_DSI_CLK_CHA_DSI_CLK_RANGE(n)	    ((n) & 0xff)
	/* LVDS registers */
	#define REG_LVDS_FMT				            0x18
	#define  REG_LVDS_FMT_DE_NEG_POLARITY		    0x80
	#define  REG_LVDS_FMT_HS_NEG_POLARITY		    0x40
	#define  REG_LVDS_FMT_VS_NEG_POLARITY		    0x20
	#define  REG_LVDS_FMT_LVDS_LINK_CFG		        0x10	      /* 0:AB 1:A-only */
	#define  REG_LVDS_FMT_CHA_24BPP_MODE		    0x08
	#define  REG_LVDS_FMT_CHB_24BPP_MODE		    0x04
	#define  REG_LVDS_FMT_CHA_24BPP_FORMAT1		    0x02
	#define  REG_LVDS_FMT_CHB_24BPP_FORMAT1		    0x01
	#define REG_LVDS_VCOM				            0x19
	#define  REG_LVDS_VCOM_CHA_LVDS_VOCM		    0x40
	#define  REG_LVDS_VCOM_CHB_LVDS_VOCM		    0x10
	#define  REG_LVDS_VCOM_CHA_LVDS_VOD_SWING(n)	(((n) & 0x3) << 2)
	#define  REG_LVDS_VCOM_CHB_LVDS_VOD_SWING(n)	((n) & 0x3)
	#define REG_LVDS_LANE				            0x1a
	#define  REG_LVDS_LANE_EVEN_ODD_SWAP		    0x40
	#define  REG_LVDS_LANE_CHA_REVERSE_LVDS		    0x20
	#define  REG_LVDS_LANE_CHB_REVERSE_LVDS		    0x10
	#define  REG_LVDS_LANE_CHA_LVDS_TERM		    0x02
	#define  REG_LVDS_LANE_CHB_LVDS_TERM		    0x01
	#define REG_LVDS_CM				                0x1b
	#define  REG_LVDS_CM_CHA_LVDS_CM_ADJUST(n)	    (((n) & 0x3) << 4)
	#define  REG_LVDS_CM_CHB_LVDS_CM_ADJUST(n)	    ((n) & 0x3)
	/* Video registers */
	#define REG_VID_CHA_ACTIVE_LINE_LENGTH_LOW	    0x20
	#define REG_VID_CHA_ACTIVE_LINE_LENGTH_HIGH	    0x21
	#define REG_VID_CHA_VERTICAL_DISPLAY_SIZE_LOW	0x24
	#define REG_VID_CHA_VERTICAL_DISPLAY_SIZE_HIGH	0x25
	#define REG_VID_CHA_SYNC_DELAY_LOW		        0x28
	#define REG_VID_CHA_SYNC_DELAY_HIGH		        0x29
	#define REG_VID_CHA_HSYNC_PULSE_WIDTH_LOW	    0x2c
	#define REG_VID_CHA_HSYNC_PULSE_WIDTH_HIGH	    0x2d
	#define REG_VID_CHA_VSYNC_PULSE_WIDTH_LOW	    0x30
	#define REG_VID_CHA_VSYNC_PULSE_WIDTH_HIGH	    0x31
	#define REG_VID_CHA_HORIZONTAL_BACK_PORCH	    0x34
	#define REG_VID_CHA_VERTICAL_BACK_PORCH		    0x36
	#define REG_VID_CHA_HORIZONTAL_FRONT_PORCH	    0x38
	#define REG_VID_CHA_VERTICAL_FRONT_PORCH	    0x3a
	#define REG_VID_CHA_TEST_PATTERN		        0x3c
	/* IRQ registers */
	#define REG_IRQ_GLOBAL				            0xe0
	#define  REG_IRQ_GLOBAL_IRQ_EN			        0x01
	#define REG_IRQ_EN				                0xe1
	#define  REG_IRQ_EN_CHA_SYNCH_ERR_EN		    0x80
	#define  REG_IRQ_EN_CHA_CRC_ERR_EN		        0x40
	#define  REG_IRQ_EN_CHA_UNC_ECC_ERR_EN		    0x20
	#define  REG_IRQ_EN_CHA_COR_ECC_ERR_EN		    0x10
	#define  REG_IRQ_EN_CHA_LLP_ERR_EN		        0x08
	#define  REG_IRQ_EN_CHA_SOT_BIT_ERR_EN		    0x04
	#define  REG_IRQ_EN_CHA_PLL_UNLOCK_EN		    0x01
	#define REG_IRQ_STAT				            0xe5
	#define  REG_IRQ_STAT_CHA_SYNCH_ERR		        0x80
	#define  REG_IRQ_STAT_CHA_CRC_ERR		        0x40
	#define  REG_IRQ_STAT_CHA_UNC_ECC_ERR		    0x20
	#define  REG_IRQ_STAT_CHA_COR_ECC_ERR		    0x10
	#define  REG_IRQ_STAT_CHA_LLP_ERR		        0x08
	#define  REG_IRQ_STAT_CHA_SOT_BIT_ERR		    0x04
	#define  REG_IRQ_STAT_CHA_PLL_UNLOCK		    0x01

	#define SINGLE_LINK		                        1		
	#define DUAL_LINK		                        2

	/* Manufacturer Command Set */


	struct otm8009a_panel_priv {
		struct udevice *reg;
		struct gpio_desc enable;
        struct gpio_desc backlight_en;
		struct gpio_desc backlight_pwm;
		struct udevice *backlight;
		struct udevice *pwm;
	};

	/*
	 * Noccarc: keep the splash logo at full backlight for at least
	 * TIANMA_LOGO_ON_MS before U-Boot switches the panel off for Linux.
	 */
	#define TIANMA_LOGO_ON_MS	2000
	static ulong tianma_bl_on_ms;
	static bool tianma_bl_on;

	static const struct display_timing default_timing = {
		/*
		 * Noccarc: PLL4 VCO is 594 MHz (clk dump: PLL4_Q 66, R 74.25 MHz).
		 * 66 MHz = 594/9 exactly: LTDC 66 MHz, DSI lane 792 Mbps (exact),
		 * SN65 LVDS = DSI/6 = 66 MHz. 65 MHz gave 594/10 = 59.4 MHz and a
		 * lane rate the DSI PLL cannot hit exactly.
		 */
		.pixelclock.typ = 66000000,
		.hactive.typ = 1024,
		.hfront_porch.typ = 24,
		.hsync_len.typ = 136,
		.hback_porch.typ = 160,
		.vactive.typ = 768,
		.vfront_porch.typ = 3,
		.vsync_len.typ = 6,
		.vback_porch.typ = 29,
		/*
		 * Noccarc: same as the Linux mode (NHSYNC | NVSYNC, DE high).
		 * Without flags, stm32_ltdc.c drives HS, VS and DE active LOW.
		 */
		.flags = DISPLAY_FLAGS_HSYNC_LOW | DISPLAY_FLAGS_VSYNC_LOW |
			 DISPLAY_FLAGS_DE_HIGH,
	};


	/*
	 * SN65DSI83 sits on the same controller as the STPMIC (hardware i2c4 =
	 * /soc/i2c@5c002000, aliased i2c3). Prefer that ofnode so we do not
	 * depend on bus sequence numbering during early video probe.
	 */
	static int sn65_get_i2c(struct udevice **devp)
	{
		struct udevice *bus, *chip;
		ofnode node;
		int ret, busnum;

		node = ofnode_path("/soc/i2c@5c002000");
		if (ofnode_valid(node)) {
			ret = uclass_get_device_by_ofnode(UCLASS_I2C, node, &bus);
			if (!ret) {
				ret = i2c_get_chip(bus, 0x2c, 1, &chip);
				if (!ret) {
					*devp = chip;
					return 0;
				}
				printf("tianma: chip 0x2c on i2c@5c002000 ret=%d\n",
				       ret);
			} else {
				printf("tianma: i2c@5c002000 bus ret=%d\n", ret);
			}
		}

		ret = i2c_get_chip_for_busnum(3, 0x2c, 1, &chip);
		if (!ret) {
			*devp = chip;
			return 0;
		}

		for (busnum = 0; busnum < 8; busnum++) {
			if (busnum == 3)
				continue;
			ret = i2c_get_chip_for_busnum(busnum, 0x2c, 1, &chip);
			if (!ret) {
				*devp = chip;
				printf("tianma: SN65DSI83 on i2c bus %d\n", busnum);
				return 0;
			}
		}

		printf("tianma: SN65DSI83 not found on any i2c bus\n");
		return -ENODEV;
	}

	static int sn65_wr(struct udevice *chip, uint reg, uint val)
	{
		int ret, rb;

		ret = dm_i2c_reg_write(chip, reg, val);
		if (ret) {
			printf("tianma: I2C write 0x%02x=0x%02x failed (%d)\n",
			       reg, val, ret);
			return ret;
		}

		/* Soft-reset is write-only and self-clearing — do not read back. */
		if (reg == REG_RC_RESET)
			return 0;

		rb = dm_i2c_reg_read(chip, reg);
		if (rb < 0) {
			printf("tianma: I2C readback 0x%02x failed (%d)\n",
			       reg, rb);
			return rb;
		}

		/*
		 * 0x0A bit7 is PLL_EN_STAT (RO). Mask it when checking the
		 * value we programmed into bits [3:0].
		 */
		if (reg == REG_RC_LVDS_PLL) {
			if ((rb & 0x0f) != (val & 0x0f)) {
				printf("tianma: CSR 0x%02x wrote 0x%02x read 0x%02x\n",
				       reg, val, rb);
				return -EIO;
			}
			return 0;
		}

		if (rb != val) {
			printf("tianma: CSR 0x%02x wrote 0x%02x read 0x%02x\n",
			       reg, val, rb);
			return -EIO;
		}

		return 0;
	}

	static int otm8009a_init_sequence(struct udevice *dev)
	{
		struct mipi_dsi_panel_plat *plat = dev_get_platdata(dev);
		struct mipi_dsi_device *device = plat->device;
		struct udevice *dev1;
		int ret1, i, val;
		bool pll_en_flag = false;
		u32 hback_porch, hsync_len, hfront_porch, hactive;
		u32 vback_porch, vsync_len, vfront_porch, vactive;
		u32 pixclk_khz, lvds_range, dsi_clk_range;

		/*
		 * EN was just asserted; TI requires >= 10 ms before I2C.
		 * Retry — a single early probe leaves the chip at POR defaults
		 * (0x0A=0x0A, 0x10=0x3E, 0x18=0x70, video CSRs 0), which matches
		 * the broken U-Boot-only dump while Linux still works.
		 */
		ret1 = -ENODEV;
		for (i = 0; i < 5; i++) {
			ret1 = sn65_get_i2c(&dev1);
			if (!ret1)
				break;
			mdelay(10);
		}
		if (ret1) {
			printf("tianma: sn65_get_i2c failed %d\n", ret1);
			return ret1;
		}

		/* Chip ID bytes 0x00..0x08 are RO; proves EN is high and I2C works. */
		val = dm_i2c_reg_read(dev1, REG_ID(0));
		debug("tianma: SN65 ID0=0x%02x (expect non-error)\n", val);

		{
			struct clk px_clk;

			pixclk_khz = default_timing.pixelclock.typ / 1000;
			if (device && !clk_get_by_name(device->dev, "px_clk", &px_clk)) {
				ulong rate = clk_get_rate(&px_clk);

				if (rate && rate != -ENOSYS && rate != -EINVAL)
					pixclk_khz = rate / 1000;
			}
		}

		/* Same formulas as Linux ti-sn65dsi83.c (24 bpp, 2 lanes, single link) */
		lvds_range = (pixclk_khz - 12500) / 25000;                 /* 0x0A[3:1] */
		/* Noccarc: TI table is floor(DSI_CLK / 5 MHz): 396 MHz -> 0x4F (395..400) */
		dsi_clk_range = clamp(pixclk_khz * 24 / 2 / 2,
				      40000U, 500000U) / 5000U;   /* 0x12 */
		/* debug(): a printf here costs ~6 ms of UART time inside VDD->LVDS window */
		debug("tianma: pixclk %u kHz, LVDS range %u, DSI clk range 0x%02x\n",
		       pixclk_khz, lvds_range, dsi_clk_range);

		ret1 = sn65_wr(dev1, REG_RC_PLL_EN, 0x00);
		if (ret1)
			return ret1;
		mdelay(1);

		ret1 = sn65_wr(dev1, REG_RC_LVDS_PLL,
			       REG_RC_LVDS_PLL_LVDS_CLK_RANGE(lvds_range) |
			       REG_RC_LVDS_PLL_HS_CLK_SRC_DPHY);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_DSI_CLK,
			       REG_DSI_CLK_CHA_DSI_CLK_RANGE(dsi_clk_range));
		if (ret1)
			return ret1;
		/*
		 * Field value is (divider - 1): 00101 = divide by 6.
		 * DSI byte clock / 6 = pixel clock (24bpp, 2 lanes, single link).
		 */
		ret1 = sn65_wr(dev1, REG_RC_DSI_CLK,
			       REG_RC_DSI_CLK_DSI_CLK_DIVIDER(5)); /* field = divider - 1: 5 -> /6, 0x0B = 0x28 */
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_RC_PLL_EN, 0x00);
		if (ret1)
			return ret1;
		/* 2 DSI lanes; bits [6:5] must stay 01b (datasheet reserved). */
		ret1 = sn65_wr(dev1, REG_DSI_LANE, 0x30);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_DSI_EQ, 0x00);
		if (ret1)
			return ret1;

		/* SPWG24, HS/VS active low, single LVDS link — same as Linux. */
		ret1 = sn65_wr(dev1, REG_LVDS_FMT, 0x78);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_LVDS_VCOM, REG_LVDS_VCOM_CHA_LVDS_VOD_SWING(2)); /* VOD swing 10b, was 00b (lowest) */
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_LVDS_LANE, 0x00);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_LVDS_CM, 0x00);
		if (ret1)
			return ret1;

		hback_porch  = default_timing.hback_porch.typ;
		hsync_len    = default_timing.hsync_len.typ;
		vback_porch  = default_timing.vback_porch.typ;
		vsync_len    = default_timing.vsync_len.typ;
		hfront_porch = default_timing.hfront_porch.typ;
		hactive      = default_timing.hactive.typ;
		vfront_porch = default_timing.vfront_porch.typ;
		vactive      = default_timing.vactive.typ;

		ret1 = sn65_wr(dev1, REG_VID_CHA_ACTIVE_LINE_LENGTH_LOW,
			       hactive & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_ACTIVE_LINE_LENGTH_HIGH,
			       (hactive >> 8) & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_VERTICAL_DISPLAY_SIZE_LOW,
			       vactive & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_VERTICAL_DISPLAY_SIZE_HIGH,
			       (vactive >> 8) & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_SYNC_DELAY_LOW, 32 + 1);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_SYNC_DELAY_HIGH, 0x00);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_HSYNC_PULSE_WIDTH_LOW,
			       hsync_len & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_HSYNC_PULSE_WIDTH_HIGH,
			       (hsync_len >> 8) & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_VSYNC_PULSE_WIDTH_LOW,
			       vsync_len & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_VSYNC_PULSE_WIDTH_HIGH,
			       (vsync_len >> 8) & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_HORIZONTAL_BACK_PORCH,
			       hback_porch & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_VERTICAL_BACK_PORCH,
			       vback_porch & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_HORIZONTAL_FRONT_PORCH,
			       hfront_porch & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_VERTICAL_FRONT_PORCH,
			       vfront_porch & 0xff);
		if (ret1)
			return ret1;
		ret1 = sn65_wr(dev1, REG_VID_CHA_TEST_PATTERN, 0x00);
		if (ret1)
			return ret1;

		/* Enable PLL, then wait 10 ms (TI init sequence step 6) */
		ret1 = sn65_wr(dev1, REG_RC_PLL_EN, REG_RC_PLL_EN_PLL_EN);
		if (ret1)
			return ret1;
		mdelay(10);

		for (i = 0; i < 10; i++) {
			mdelay(1);
			val = dm_i2c_reg_read(dev1, REG_RC_LVDS_PLL);
			if (val < 0)
				continue;
			if (val & REG_RC_LVDS_PLL_PLL_EN_STAT) {
				pll_en_flag = true;
				break;
			}
		}

		if (!pll_en_flag) {
			printf("tianma: failed to lock PLL, 0x0A=0x%02x 0x0B=0x%02x 0x12=0x%02x 0x18=0x%02x\n",
			       dm_i2c_reg_read(dev1, REG_RC_LVDS_PLL),
			       dm_i2c_reg_read(dev1, REG_RC_DSI_CLK),
			       dm_i2c_reg_read(dev1, REG_DSI_CLK),
			       dm_i2c_reg_read(dev1, REG_LVDS_FMT));
			dm_i2c_reg_write(dev1, REG_RC_PLL_EN, 0x00);
			return -EINVAL;
		}

		/* Soft reset after CSR update (does not clear CSR). */
		ret1 = sn65_wr(dev1, REG_RC_RESET, REG_RC_RESET_SOFT_RESET);
		if (ret1)
			return ret1;
		mdelay(10);

		printf("tianma: CSR 0x0A=0x%02x 0x0B=0x%02x 0x10=0x%02x 0x12=0x%02x 0x18=0x%02x 0x20=0x%02x 0x21=0x%02x\n",
		       dm_i2c_reg_read(dev1, REG_RC_LVDS_PLL),
		       dm_i2c_reg_read(dev1, REG_RC_DSI_CLK),
		       dm_i2c_reg_read(dev1, REG_DSI_LANE),
		       dm_i2c_reg_read(dev1, REG_DSI_CLK),
		       dm_i2c_reg_read(dev1, REG_LVDS_FMT),
		       dm_i2c_reg_read(dev1, REG_VID_CHA_ACTIVE_LINE_LENGTH_LOW),
		       dm_i2c_reg_read(dev1, REG_VID_CHA_ACTIVE_LINE_LENGTH_HIGH));

		val = dm_i2c_reg_read(dev1, REG_IRQ_STAT);
		if (val > 0)
			dm_i2c_reg_write(dev1, REG_IRQ_STAT, val);

		return 0;
	}

	static int otm8009a_panel_enable_backlight(struct udevice *dev)
	{
		struct mipi_dsi_panel_plat *plat = dev_get_platdata(dev);
		struct mipi_dsi_device *device = plat->device;
		struct otm8009a_panel_priv *priv = dev_get_priv(dev);
		int ret;

		printf("tianma: enable backlight (gpios en=%d pe15=%d pwm=%d)\n",
		       dm_gpio_is_valid(&priv->enable),
		       dm_gpio_is_valid(&priv->backlight_en),
		       dm_gpio_is_valid(&priv->backlight_pwm));

		if (!device || !device->host) {
			printf("tianma: mipi device/host not ready (device=%p)\n",
			       device);
			return -ENODEV;
		}

		ret = mipi_dsi_attach(device);
		if (ret < 0) {
			printf("tianma: mipi_dsi_attach failed %d\n", ret);
			return ret;
		}

		/*
		 * Noccarc: DV150X0M / TI SN65 power-up (DSI HS already running).
		 *   PF8  (pwm-gpios)      = LED PWM — only after T3
		 *   PE15 (backlight-gpios)= panel VDD (+ BL enable on this board)
		 *   PB10 (lvds-gpios)     = SN65 EN
		 * Match Linux ti_bridge_pre_enable: EN low >= 10 ms, then high
		 * >= 10 ms before I2C (TI init steps 3/4).
		 */
		/*
		 * DV150X0M: VDD must come BEFORE any LVDS signal, and LVDS must be
		 * valid <= 50 ms after VDD. SN65 LVDS outputs drive (1.2 V common
		 * mode) as soon as EN is high, so EN stays low until VDD is up,
		 * otherwise the outputs back-power the panel (same reason as the
		 * TF-A PB10/PE15 low patch). PE15 also drives BL_EN on this board;
		 * PF8 (LED PWM) stays low until T3, so the backlight stays dark.
		 *   t = 0      EN low, VDD off (TI: EN low >= 10 ms)
		 *   t = 10 ms  PE15 high  -> panel VDD
		 *   t = 15 ms  EN high
		 *   t = 25 ms  CSR init, PLL_EN -> LVDS clock (~VDD + 25..35 ms)
		 *   + 500 ms   PF8 high (T3)
		 */
		if (dm_gpio_is_valid(&priv->backlight_pwm))
			dm_gpio_set_value(&priv->backlight_pwm, false);	/* PF8 low */

		if (dm_gpio_is_valid(&priv->backlight_en))
			dm_gpio_set_value(&priv->backlight_en, false);	/* PE15 low */

		if (dm_gpio_is_valid(&priv->enable))
			dm_gpio_set_value(&priv->enable, false);	/* SN65 in reset */
		mdelay(10);	/* TI: EN low >= 10 ms (VDD still off) */

		if (dm_gpio_is_valid(&priv->backlight_en))
			dm_gpio_set_value(&priv->backlight_en, true);	/* PE15: VDD on */
		mdelay(5);	/* VDD rise (Linux panel_vdd startup-delay 5 ms) */

		if (dm_gpio_is_valid(&priv->enable))
			dm_gpio_set_value(&priv->enable, true);		/* SN65 out of reset */
		else
			printf("tianma: WARNING lvds-gpios (EN) invalid\n");
		mdelay(10);	/* TI: EN high >= 10 ms before I2C */

		ret = otm8009a_init_sequence(dev);			/* PLL_EN: LVDS starts */
		if (ret) {
			printf("tianma: init_sequence failed %d\n", ret);
			return ret;
		}

		mdelay(500);	/* T3: LVDS valid -> backlight PWM >= 500 ms */
		if (dm_gpio_is_valid(&priv->backlight_pwm)) {
			dm_gpio_set_value(&priv->backlight_pwm, true);	/* PF8: PWM on */
			tianma_bl_on_ms = get_timer(0);
			tianma_bl_on = true;
		}

		return 0;
	}

	static int otm8009a_panel_get_display_timing(struct udevice *dev,
							 struct display_timing *timings)
	{
		memcpy(timings, &default_timing, sizeof(*timings));

		return 0;
	}

	static int otm8009a_panel_ofdata_to_platdata(struct udevice *dev)
	{
		struct otm8009a_panel_priv *priv = dev_get_priv(dev);
		int ret;
		ofnode node;
	
		node = ofnode_path("/config");
		if (!ofnode_valid(node)) {
			debug("%s: no /config node?\n", __func__);
			return -ENODEV;
		}
		if (gpio_request_by_name_nodev(node, "backlight-gpios", 0,
					       &priv->backlight_en, GPIOD_IS_OUT)) {
			debug("%s: could not find a /config/backlight_en\n",
			      __func__);
				  log_info("driver: enable backlight-gpio not found\n");
		} 
		if (gpio_request_by_name_nodev(node, "lvds-gpios", 0,
					       &priv->enable, GPIOD_IS_OUT)) {
			debug("%s: could not find a /config/vds-gpios\n",
			      __func__);
				  log_info("driver: enable gpio not found\n");
		} 
		if (gpio_request_by_name_nodev(node, "pwm-gpios", 0,
					       &priv->backlight_pwm, GPIOD_IS_OUT)) {
			debug("%s: could not find a /config/pwm-gpios\n",
			      __func__);
				  log_info("driver: enable gpio not found\n");
		} 

		/*
		 * Noccarc: leave all three low here (GPIOD_IS_OUT starts low).
		 * Driving them high at this point powered the panel and released
		 * the SN65 before the DSI clock was running.
		 */

		log_info("driver: Entered of to plat \n");
		
		if (IS_ENABLED(CONFIG_DM_REGULATOR)) {
			ret =  device_get_supply_regulator(dev, "power-supply",
							   &priv->reg);
			if (ret && ret != -ENOENT) {
				dev_err(dev, "Warning: cannot get power supply\n");
				return ret;
			}
		}

		// ret = gpio_request_by_name(dev, "enable-gpios", 0, &priv->enable,
		// 			   GPIOD_IS_OUT | GPIOD_IS_OUT_ACTIVE);
		// if (ret) {
		// 	dev_err(dev, "warning: cannot get enable GPIO\n");
		// 	log_info("driver: enable gpio not found\n");
		// 	if (ret != -ENOENT)
		// 		return ret;	
		// }

		/*ret = gpio_request_by_name(dev, "backlight-enable", 0, &priv->backlight_en,
					   GPIOD_IS_OUT | GPIOD_IS_OUT_ACTIVE);
		if (ret) {
			dev_err(dev, "warning: cannot get backlight-enable GPIO= %d\n",ret);
			log_info("driver: backlight-enable gpio not found = %d \n ",ret);
			if (ret != -ENOENT)
				return ret;	
		}

		ret = gpio_request_by_name(dev, "backlight-pwm", 0, &priv->backlight_pwm,
					   GPIOD_IS_OUT | GPIOD_IS_OUT_ACTIVE);
		if (ret) {
			dev_err(dev, "warning: cannot get backlight-pwm GPIO = %d\n ",ret);
			log_info("driver: backlight-pwm gpio not found=%d\n",ret);
			if (ret != -ENOENT)
				return ret;	
		}*/
		
		// ret = uclass_get_device_by_phandle(UCLASS_PANEL_BACKLIGHT, dev,
		// 				   "backlight", &priv->backlight);
		// if (ret) {
		// 	log_info("%s: Cannot get backlight: ret=%d\n", __func__, ret);
		// 	return ret;
		// }
		


		return 0;
	}

	static int otm8009a_panel_probe(struct udevice *dev)
	{
		struct otm8009a_panel_priv *priv = dev_get_priv(dev);
		struct mipi_dsi_panel_plat *plat = dev_get_platdata(dev);
		int ret;
		
		log_info("driver: Entered probe \n");
		
		if (IS_ENABLED(CONFIG_DM_REGULATOR) && priv->reg) {
			dev_dbg(dev, "enable regulator '%s'\n", priv->reg->name);
			ret = regulator_set_enable(priv->reg, true);
			if (ret)
				return ret;
		}	

		/* enable panel */
		//dm_gpio_set_value(&priv->enable, false);
		//mdelay(10); /* >50us */
		//dm_gpio_set_value(&priv->enable, true);
		//mdelay(10); /* >5ms */
		// dm_gpio_set_value(&priv->backlight_gpio, true);

		// dm_gpio_set_value(&priv->backlight_en, true);

		// dm_gpio_set_value(&priv->backlight_pwm, true);


		/* fill characteristics of DSI data link */
		plat->lanes = 2;
		plat->format = MIPI_DSI_FMT_RGB888;
		/*
		 * Video burst mode. Note: Linux ti-sn65dsi83 uses non-burst
		 * SYNC_PULSE so DSI_CLK = pixclk*24/2lanes exactly and SN65
		 * /6 matches LVDS pixclk; burst may raise lane rate (~+20%).
		 */
		plat->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE;

		return 0;
	}

	/*
	 * Noccarc: called before booting Linux (DM_FLAG_OS_PREPARE). Backlight
	 * off, then LVDS off, then panel VDD off, so Linux starts the panel from
	 * a clean power-off instead of a powered panel whose clock stops.
	 */
	static int otm8009a_panel_remove(struct udevice *dev)
	{
		struct otm8009a_panel_priv *priv = dev_get_priv(dev);
		struct udevice *dev1;

		/* Logo stays at full backlight for at least TIANMA_LOGO_ON_MS */
		if (tianma_bl_on) {
			while (get_timer(tianma_bl_on_ms) < TIANMA_LOGO_ON_MS)
				mdelay(10);
			tianma_bl_on = false;
		}

		if (dm_gpio_is_valid(&priv->backlight_pwm))
			dm_gpio_set_value(&priv->backlight_pwm, false);
		mdelay(500);	/* T4: backlight off -> LVDS off >= 500 ms */

		if (!sn65_get_i2c(&dev1))
			dm_i2c_reg_write(dev1, REG_RC_PLL_EN, 0x00);	/* LVDS PLL off */
		if (dm_gpio_is_valid(&priv->enable))
			dm_gpio_set_value(&priv->enable, false);	/* SN65 EN low */
		mdelay(1);

		if (dm_gpio_is_valid(&priv->backlight_en))
			dm_gpio_set_value(&priv->backlight_en, false);	/* panel VDD off */

		return 0;
	}

	static const struct panel_ops otm8009a_panel_ops = {
		.enable_backlight = otm8009a_panel_enable_backlight,
		.get_display_timing = otm8009a_panel_get_display_timing,
	};

	static const struct udevice_id otm8009a_panel_ids[] = {
		{ .compatible = "tianma,nlb150xg01" },
		{ }
	};

	U_BOOT_DRIVER(otm8009a_panel) = {
		.name			  = "otm8009a_panel",
		.id			  = UCLASS_PANEL,
		.of_match		  = otm8009a_panel_ids,
		.ops			  = &otm8009a_panel_ops,
		.ofdata_to_platdata	  = otm8009a_panel_ofdata_to_platdata,
		.probe			  = otm8009a_panel_probe,
		.remove			  = otm8009a_panel_remove,
		.flags			  = DM_FLAG_OS_PREPARE,
		.platdata_auto_alloc_size = sizeof(struct mipi_dsi_panel_plat),
		.priv_auto_alloc_size	= sizeof(struct otm8009a_panel_priv),
	};