// SPDX-License-Identifier: MIT
/*
 * ov9281_tegra.c - OV9281 camera driver for NVIDIA Tegra (OOT tegracam)
 *
 * OV9281 (Arducam Pi / UC-788 Rev B) native port for Jetson Orin Nano.
 * Bypasses Jetvariety MCU — drives sensor at I2C 0x60 directly.
 *
 * Copyright (c) 2026 Andrei Bodrov. MIT licensed (see LICENSE).
 *
 * Register sequences reference the OV9281 datasheet and the mainline
 * ov9282.c driver. Platform glue follows NVIDIA tegracam conventions.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of_gpio.h>
#include <linux/regmap.h>

#include <media/camera_common.h>
#include <media/tegracam_core.h>
#include <media/tegra-v4l2-camera.h>

/* ------------------------------------------------------------------ */
/* Chip constants                                                       */
/* ------------------------------------------------------------------ */

#define OV9281_CHIP_ID_REG_H	0x300a
#define OV9281_CHIP_ID_REG_L	0x300b
#define OV9281_CHIP_ID		0x9281

#define OV9281_REG_STREAM	0x0100
#define OV9281_STREAM_ON	0x01
#define OV9281_STREAM_OFF	0x00

/* Analog gain: 0x10 = 1x, 0xff ≈ 16x */
#define OV9281_REG_AGAIN	0x3509
#define OV9281_AGAIN_MIN	0x10
#define OV9281_AGAIN_MAX	0xff
#define OV9281_AGAIN_DEF	0x10

/* Exposure: 20-bit value split across 3 regs, unit = 1/16 line */
#define OV9281_REG_EXPO_H	0x3500
#define OV9281_REG_EXPO_M	0x3501
#define OV9281_REG_EXPO_L	0x3502

/* Frame length (VTS) */
#define OV9281_REG_VTS_H	0x380e
#define OV9281_REG_VTS_L	0x380f

/* Group hold (register 0x3208, group 0) */
#define OV9281_REG_GROUP	0x3208

/* Timing parameters for 1280x800 @ 57fps (400 MHz link, 2 lanes, RAW10) */
#define OV9281_PIX_CLK_HZ	160000000	/* 400M*2*2/10 */
#define OV9281_HTS		1530
#define OV9281_VTS_57FPS	1822		/* 800+1022 */
#define OV9281_VTS_MIN		910		/* ~800+110 */

/* Register-table sentinels (passed to regmap_util_write_table_8) */
#define OV9281_TABLE_WAIT_MS	0xFFFE
#define OV9281_TABLE_END	0xFFFF

/* ------------------------------------------------------------------ */
/* Private state                                                        */
/* ------------------------------------------------------------------ */

struct ov9281 {
	struct tegracam_device		*tc_dev;
	struct camera_common_data	*s_data;
	struct regmap			*regmap;
	struct camera_common_pdata	*pdata;
};

/* ------------------------------------------------------------------ */
/* Register tables                                                      */
/* ------------------------------------------------------------------ */

static const struct reg_8 ov9281_sw_reset[] = {
	{0x0103, 0x01},
	{OV9281_TABLE_WAIT_MS, 10},
	{OV9281_TABLE_END, 0xFF},
};

/*
 * Common init (24 MHz MCLK, 400 MHz MIPI link, 2 lanes, RAW10).
 * Derived from mainline ov9282.c common_regs (Intel, GPL-2.0-only).
 */
static const struct reg_8 ov9281_init_regs[] = {
	/* PLL1 (pixel clock): XVCLK * mult / pre_div */
	{0x0302, 0x32},	/* PLL1 mult = 50 */
	/* PLL2 (pixel-readout clock) — mainline ov9282 RAW10 values.
	 * 0x030d=0x50 is the RAW10 divider (0x60 is RAW8); using the RAW8
	 * value made the array read out ~1.035x too fast vs the declared
	 * 160 MHz pix_clk, which sheared every captured line. */
	{0x030d, 0x50},	/* PLL2 div, RAW10 */
	{0x030e, 0x02},	/* PLL2 sys-div, RAW10 */
	/* MIPI lane count */
	{0x3031, 0x0c},	/* 2 data lanes */
	/* Analog common */
	{0x3001, 0x00},
	{0x3004, 0x00},
	{0x3005, 0x00},
	{0x3006, 0x04},
	{0x3011, 0x0a},
	{0x3013, 0x18},
	{0x301c, 0xf0},
	{0x3022, 0x01},
	{0x3030, 0x10},
	{0x3039, 0x32},
	{0x303a, 0x00},
	/* AEC/AGC manual */
	{0x3503, 0x08},
	{0x3505, 0x8c},
	{0x3507, 0x03},
	{0x3508, 0x00},
	{0x3509, OV9281_AGAIN_DEF},
	/*
	 * Default exposure ~600 lines (coarse = 600*16 = 0x2580).
	 * The power-on default is only 32 lines, which reads near-black
	 * in normal lighting. set_exposure() overrides this at runtime.
	 */
	{0x3500, 0x00},
	{0x3501, 0x25},
	{0x3502, 0x80},
	/* Analog tuning */
	{0x3610, 0x80},
	{0x3611, 0xa0},
	{0x3620, 0x6e},
	{0x3632, 0x56},
	{0x3633, 0x78},
	{0x3662, 0x05},	/* ANA_CORE2 for RAW10 */
	{0x3666, 0x00},
	{0x366f, 0x5a},
	{0x3680, 0x84},
	{0x3712, 0x80},
	{0x372d, 0x22},
	{0x3731, 0x80},
	{0x3732, 0x30},
	{0x377d, 0x22},
	{0x3788, 0x02},
	{0x3789, 0xa4},
	{0x378a, 0x00},
	{0x378b, 0x4a},
	{0x3799, 0x20},
	{0x3881, 0x42},
	{0x38a8, 0x02},
	{0x38a9, 0x80},
	{0x38b1, 0x00},
	{0x38c4, 0x00},
	{0x38c5, 0xc0},
	{0x38c6, 0x04},
	{0x38c7, 0x80},
	{0x3920, 0xff},
	/* Output / MIPI */
	{0x4010, 0x40},
	{0x4043, 0x40},
	{0x4307, 0x30},
	{0x4317, 0x00},
	{0x4501, 0x00},
	{0x450a, 0x08},
	{0x4601, 0x04},
	{0x470f, 0x00},
	{0x4800, 0x00},	/* MIPI continuous clock */
	{0x4f07, 0x00},
	/* ISP */
	{0x5000, 0x9f},
	{0x5001, 0x00},
	{0x5e00, 0x00},
	{0x5d00, 0x07},
	{0x5d01, 0x00},
	/* Misc */
	{0x0101, 0x01},
	{0x1000, 0x03},
	{0x5a08, 0x84},
	{0x5e00, 0x00},	/* test pattern off */
	{OV9281_TABLE_END, 0xFF},
};

/* 1280x800 crop/timing registers */
static const struct reg_8 ov9281_mode_1280x800[] = {
	{0x3778, 0x00},
	/* Window start */
	{0x3800, 0x00},
	{0x3801, 0x00},
	{0x3802, 0x00},
	{0x3803, 0x00},
	/* Window end */
	{0x3804, 0x05},
	{0x3805, 0x0f},
	{0x3806, 0x03},
	{0x3807, 0x2f},
	/* Output size 1280x800 */
	{0x3808, 0x05},
	{0x3809, 0x00},
	{0x380a, 0x03},
	{0x380b, 0x20},
	/* HTS = 1530 = 0x05FA */
	{0x380c, 0x05},
	{0x380d, 0xfa},
	/* VTS = 1822 = 0x071E */
	{0x380e, 0x07},
	{0x380f, 0x1e},
	/* ISP window offset */
	{0x3810, 0x00},
	{0x3811, 0x08},
	{0x3812, 0x00},
	{0x3813, 0x08},
	/* No binning */
	{0x3814, 0x11},
	{0x3815, 0x11},
	/* Timing format */
	{0x3820, 0x40},
	{0x3821, 0x00},
	/* Black level */
	{0x4003, 0x40},
	{0x4008, 0x04},
	{0x4009, 0x0b},
	{0x400c, 0x00},
	{0x400d, 0x07},
	{0x4507, 0x00},
	{0x4509, 0x00},
	{OV9281_TABLE_END, 0xFF},
};

/* ------------------------------------------------------------------ */
/* Frame formats                                                        */
/* ------------------------------------------------------------------ */

static const int ov9281_framerates[] = { 57 };

static const struct camera_common_frmfmt ov9281_frmfmt[] = {
	{
		.size		= {1280, 800},
		.framerates	= ov9281_framerates,
		.num_framerates	= 1,
		.hdr_en		= false,
		.mode		= 0,
	},
};

/* ------------------------------------------------------------------ */
/* Regmap                                                               */
/* ------------------------------------------------------------------ */

static const struct regmap_config ov9281_regmap_config = {
	.reg_bits	= 16,
	.val_bits	= 8,
	.cache_type	= REGCACHE_NONE,
};

/* ------------------------------------------------------------------ */
/* I2C helpers                                                          */
/* ------------------------------------------------------------------ */

static int ov9281_read_reg(struct camera_common_data *s_data,
			   u16 addr, u8 *val)
{
	struct ov9281 *priv = s_data->priv;
	unsigned int rval;
	int err;

	err = regmap_read(priv->regmap, addr, &rval);
	if (!err)
		*val = rval & 0xff;
	return err;
}

static int ov9281_write_reg(struct camera_common_data *s_data,
			    u16 addr, u8 val)
{
	struct ov9281 *priv = s_data->priv;
	return regmap_write(priv->regmap, addr, val);
}

static int ov9281_write_table(struct ov9281 *priv,
			      const struct reg_8 table[])
{
	return regmap_util_write_table_8(priv->regmap, table,
					 NULL, 0,
					 OV9281_TABLE_WAIT_MS,
					 OV9281_TABLE_END);
}

/* ------------------------------------------------------------------ */
/* DT parse                                                             */
/* ------------------------------------------------------------------ */

static struct camera_common_pdata *ov9281_parse_dt(
	struct tegracam_device *tc_dev)
{
	struct device *dev = tc_dev->dev;
	struct device_node *np = dev->of_node;
	struct camera_common_pdata *pdata;

	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return NULL;

	/* MCLK name: try property first, fall back to extperiph1 */
	if (of_property_read_string(np, "mclk", &pdata->mclk_name))
		pdata->mclk_name = "extperiph1";

	pdata->reset_gpio = of_get_named_gpio(np, "reset-gpios", 0);

	return pdata;
}

/* ------------------------------------------------------------------ */
/* Power                                                                */
/* ------------------------------------------------------------------ */

static int ov9281_power_get(struct tegracam_device *tc_dev)
{
	struct device *dev = tc_dev->dev;
	struct camera_common_data *s_data = tc_dev->s_data;
	struct camera_common_power_rail *pw = s_data->power;
	struct camera_common_pdata *pdata = s_data->pdata;
	int err;

	/* MCLK — optional; Pi OV9281 has on-board 24 MHz crystal */
	pw->mclk = devm_clk_get_optional(dev,
		pdata->mclk_name ? pdata->mclk_name : "extperiph1");
	if (IS_ERR(pw->mclk)) {
		dev_err(dev, "failed to get mclk: %ld\n", PTR_ERR(pw->mclk));
		return PTR_ERR(pw->mclk);
	}
	/* NULL means clock not in DT — that is fine, sensor runs on its crystal */

	/* Reset GPIO */
	pw->reset_gpio = pdata->reset_gpio;
	if (gpio_is_valid(pw->reset_gpio)) {
		err = devm_gpio_request(dev, pw->reset_gpio, "ov9281_reset");
		if (err) {
			/* May already be requested by gpio-hog; that's OK */
			dev_dbg(dev, "reset gpio %d: %d (hog?)\n",
				pw->reset_gpio, err);
		} else {
			gpio_direction_output(pw->reset_gpio, 0);
		}
	}

	pw->state = SWITCH_OFF;
	return 0;
}

static int ov9281_power_put(struct tegracam_device *tc_dev)
{
	return 0;	/* devm handles cleanup */
}

static int ov9281_power_on(struct camera_common_data *s_data)
{
	struct ov9281 *priv = s_data->priv;
	struct camera_common_power_rail *pw = s_data->power;
	int err;

	/* 1. Enable MCLK at 24 MHz */
	if (pw->mclk) {
		err = clk_set_rate(pw->mclk, s_data->def_clk_freq ?
				   s_data->def_clk_freq : 24000000);
		if (err)
			dev_warn(s_data->dev, "mclk set rate err: %d\n", err);
		err = clk_prepare_enable(pw->mclk);
		if (err) {
			dev_err(s_data->dev, "mclk enable err: %d\n", err);
			return err;
		}
	}
	usleep_range(5000, 5500);

	/* 2. Release reset: low → wait → high */
	if (gpio_is_valid(pw->reset_gpio)) {
		gpio_set_value(pw->reset_gpio, 0);
		usleep_range(10000, 10500);
		gpio_set_value(pw->reset_gpio, 1);
	}
	/* 3. Wait for sensor power-up */
	usleep_range(20000, 20500);

	/* 4. Software reset + wait */
	err = ov9281_write_table(priv, ov9281_sw_reset);
	if (err)
		dev_warn(s_data->dev, "sw reset warn: %d\n", err);

	pw->state = SWITCH_ON;
	return 0;
}

static int ov9281_power_off(struct camera_common_data *s_data)
{
	struct camera_common_power_rail *pw = s_data->power;

	/* Assert reset */
	if (gpio_is_valid(pw->reset_gpio))
		gpio_set_value(pw->reset_gpio, 0);

	usleep_range(1000, 1500);

	/* Disable MCLK */
	if (pw->mclk)
		clk_disable_unprepare(pw->mclk);

	pw->state = SWITCH_OFF;
	return 0;
}

/* ------------------------------------------------------------------ */
/* Mode and streaming                                                   */
/* ------------------------------------------------------------------ */

static int ov9281_set_mode(struct tegracam_device *tc_dev)
{
	struct ov9281 *priv = tegracam_get_privdata(tc_dev);
	int err;

	err = ov9281_write_table(priv, ov9281_init_regs);
	if (err) {
		dev_err(tc_dev->dev, "init regs write failed: %d\n", err);
		return err;
	}

	err = ov9281_write_table(priv, ov9281_mode_1280x800);
	if (err) {
		dev_err(tc_dev->dev, "mode regs write failed: %d\n", err);
		return err;
	}

	return 0;
}

static int ov9281_start_streaming(struct tegracam_device *tc_dev)
{
	struct ov9281 *priv = tegracam_get_privdata(tc_dev);
	int err;

	err = regmap_write(priv->regmap, OV9281_REG_STREAM, OV9281_STREAM_ON);
	if (err)
		dev_err(tc_dev->dev, "stream on failed: %d\n", err);
	return err;
}

static int ov9281_stop_streaming(struct tegracam_device *tc_dev)
{
	struct ov9281 *priv = tegracam_get_privdata(tc_dev);
	int err;

	err = regmap_write(priv->regmap, OV9281_REG_STREAM, OV9281_STREAM_OFF);
	if (err)
		dev_err(tc_dev->dev, "stream off failed: %d\n", err);
	return err;
}

/* ------------------------------------------------------------------ */
/* Controls                                                             */
/*                                                                      */
/* DT gain_factor=16: val=16 → 1x, val=255 → ~16x                    */
/* DT exposure_factor=1000000: val in us × 1e6; convert to reg lines  */
/* DT framerate_factor=1000000: val = fps × 1e6                       */
/* ------------------------------------------------------------------ */

static int ov9281_set_gain(struct tegracam_device *tc_dev, s64 val)
{
	struct ov9281 *priv = tegracam_get_privdata(tc_dev);
	u8 again = (u8)clamp_val((u32)val, OV9281_AGAIN_MIN, OV9281_AGAIN_MAX);

	return regmap_write(priv->regmap, OV9281_REG_AGAIN, again);
}

static int ov9281_set_exposure(struct tegracam_device *tc_dev, s64 val)
{
	struct ov9281 *priv = tegracam_get_privdata(tc_dev);
	/*
	 * val = exposure time in microseconds.
	 * The EXPOSURE control's range comes straight from the DT
	 * min/max_exp_time (10 .. 500000), so the value handed to this
	 * callback is already in us — do NOT divide by exposure_factor.
	 *
	 * lines = time_us × PIX_CLK_HZ / HTS / 1e6
	 * OV9281 register = lines × 16 (exposure is in 1/16-line units)
	 */
	u64 lines64 = (u64)val * OV9281_PIX_CLK_HZ;
	u32 lines, coarse;
	int err;

	do_div(lines64, OV9281_HTS);
	do_div(lines64, 1000000U);
	lines = (u32)lines64;
	coarse = lines * 16;

	coarse = clamp_val(coarse, 16U, (OV9281_VTS_57FPS - 4) * 16);

	err = regmap_write(priv->regmap, OV9281_REG_EXPO_H,
			   (coarse >> 16) & 0x0f);
	if (err) return err;
	err = regmap_write(priv->regmap, OV9281_REG_EXPO_M,
			   (coarse >> 8) & 0xff);
	if (err) return err;
	return regmap_write(priv->regmap, OV9281_REG_EXPO_L,
			    coarse & 0xff);
}

static int ov9281_set_frame_rate(struct tegracam_device *tc_dev, s64 val)
{
	struct ov9281 *priv = tegracam_get_privdata(tc_dev);
	u32 fps = (u32)(val / 1000000);
	u32 vts;
	int err;

	if (!fps)
		fps = 57;

	vts = OV9281_PIX_CLK_HZ / (OV9281_HTS * fps);
	vts = clamp_val(vts, (u32)OV9281_VTS_MIN, 0xFFFFU);

	err = regmap_write(priv->regmap, OV9281_REG_VTS_H, (vts >> 8) & 0xff);
	if (err) return err;
	return regmap_write(priv->regmap, OV9281_REG_VTS_L, vts & 0xff);
}

static int ov9281_set_group_hold(struct tegracam_device *tc_dev, bool hold)
{
	struct ov9281 *priv = tegracam_get_privdata(tc_dev);

	if (hold)
		return regmap_write(priv->regmap, OV9281_REG_GROUP, 0x00);

	/* End hold, then launch */
	regmap_write(priv->regmap, OV9281_REG_GROUP, 0x10);
	return regmap_write(priv->regmap, OV9281_REG_GROUP, 0xa0);
}

/* ------------------------------------------------------------------ */
/* Control ID list                                                      */
/* ------------------------------------------------------------------ */

static const u32 ov9281_ctrl_cid_list[] = {
	TEGRA_CAMERA_CID_GAIN,
	TEGRA_CAMERA_CID_EXPOSURE,
	TEGRA_CAMERA_CID_FRAME_RATE,
	/* GROUP_HOLD is registered by tegracam framework automatically */
};

static const struct tegracam_ctrl_ops ov9281_tcctrl_ops = {
	.numctrls	= ARRAY_SIZE(ov9281_ctrl_cid_list),
	.ctrl_cid_list	= ov9281_ctrl_cid_list,
	.set_gain	= ov9281_set_gain,
	.set_exposure	= ov9281_set_exposure,
	.set_frame_rate	= ov9281_set_frame_rate,
	.set_group_hold	= ov9281_set_group_hold,
};

/* ------------------------------------------------------------------ */
/* Sensor ops                                                           */
/* ------------------------------------------------------------------ */

static struct camera_common_sensor_ops ov9281_sensor_ops = {
	.numfrmfmts	= ARRAY_SIZE(ov9281_frmfmt),
	.frmfmt_table	= ov9281_frmfmt,
	.power_on	= ov9281_power_on,
	.power_off	= ov9281_power_off,
	.parse_dt	= ov9281_parse_dt,
	.power_get	= ov9281_power_get,
	.power_put	= ov9281_power_put,
	.set_mode	= ov9281_set_mode,
	.start_streaming = ov9281_start_streaming,
	.stop_streaming	= ov9281_stop_streaming,
	.write_reg	= ov9281_write_reg,
	.read_reg	= ov9281_read_reg,
};

/* ------------------------------------------------------------------ */
/* V4L2 subdev pad ops                                                  */
/*                                                                      */
/* camera_common helpers use the pre-5.14 mbus_framefmt signature;     */
/* kernel 5.15 pad_ops expect (sd, state, format) — wrap them.         */
/* ------------------------------------------------------------------ */

static int ov9281_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* try path: validate without applying */
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return camera_common_try_fmt(sd, &fmt->format);
	return camera_common_s_fmt(sd, &fmt->format);
}

static int ov9281_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	return camera_common_g_fmt(sd, &fmt->format);
}

static const struct v4l2_subdev_pad_ops ov9281_v4l2_pad_ops = {
	.enum_mbus_code		= camera_common_enum_mbus_code,
	.set_fmt		= ov9281_set_fmt,
	.get_fmt		= ov9281_get_fmt,
	.enum_frame_size	= camera_common_enum_framesizes,
	.enum_frame_interval	= camera_common_enum_frameintervals,
	.get_mbus_config	= camera_common_get_mbus_config,
};

static const struct v4l2_subdev_core_ops ov9281_v4l2_core_ops = {
	.s_power = camera_common_s_power,
};

static const struct v4l2_subdev_ops ov9281_v4l2sd_ops = {
	.core	= &ov9281_v4l2_core_ops,
	.pad	= &ov9281_v4l2_pad_ops,
};

/* ------------------------------------------------------------------ */
/* Chip ID verification (called with MCLK running, after reset)        */
/* ------------------------------------------------------------------ */

static int ov9281_verify_chip_id(struct ov9281 *priv)
{
	struct device *dev = priv->s_data->dev;
	unsigned int id_h = 0, id_l = 0;
	u16 chip_id;
	int err;

	err = regmap_read(priv->regmap, OV9281_CHIP_ID_REG_H, &id_h);
	if (err) {
		dev_err(dev, "chip id read H failed: %d\n", err);
		return err;
	}
	err = regmap_read(priv->regmap, OV9281_CHIP_ID_REG_L, &id_l);
	if (err) {
		dev_err(dev, "chip id read L failed: %d\n", err);
		return err;
	}

	chip_id = ((u16)(id_h & 0xff) << 8) | (id_l & 0xff);
	if (chip_id != OV9281_CHIP_ID) {
		dev_err(dev, "unexpected chip id: 0x%04x (expected 0x9281)\n",
			chip_id);
		return -ENODEV;
	}

	dev_info(dev, "OV9281 detected: chip_id=0x%04x\n", chip_id);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Probe / remove                                                       */
/* ------------------------------------------------------------------ */

static int ov9281_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct tegracam_device *tc_dev;
	struct ov9281 *priv;
	int err;

	dev_info(dev, "OV9281 probing at 0x%02x\n", client->addr);

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->regmap = devm_regmap_init_i2c(client, &ov9281_regmap_config);
	if (IS_ERR(priv->regmap)) {
		dev_err(dev, "regmap init failed: %ld\n", PTR_ERR(priv->regmap));
		return PTR_ERR(priv->regmap);
	}

	tc_dev = devm_kzalloc(dev, sizeof(*tc_dev), GFP_KERNEL);
	if (!tc_dev)
		return -ENOMEM;

	tc_dev->client			= client;
	tc_dev->dev			= dev;
	tc_dev->dev_regmap_config	= &ov9281_regmap_config;
	tc_dev->sensor_ops		= &ov9281_sensor_ops;
	tc_dev->v4l2sd_ops		= &ov9281_v4l2sd_ops;
	tc_dev->tcctrl_ops		= &ov9281_tcctrl_ops;
	strncpy(tc_dev->name, "ov9281", sizeof(tc_dev->name) - 1);

	err = tegracam_device_register(tc_dev);
	if (err) {
		dev_err(dev, "tegracam_device_register failed: %d\n", err);
		return err;
	}

	priv->tc_dev	= tc_dev;
	priv->s_data	= tc_dev->s_data;
	priv->pdata	= priv->s_data->pdata;
	priv->s_data->priv = priv;
	tegracam_set_privdata(tc_dev, priv);

	/* Power on to verify chip ID, then power off */
	err = ov9281_power_on(priv->s_data);
	if (err) {
		dev_err(dev, "power on failed during probe: %d\n", err);
		goto err_unregister;
	}
	err = ov9281_verify_chip_id(priv);
	ov9281_power_off(priv->s_data);
	if (err)
		goto err_unregister;

	err = tegracam_v4l2subdev_register(tc_dev, true);
	if (err) {
		dev_err(dev, "tegracam_v4l2subdev_register failed: %d\n", err);
		goto err_unregister;
	}

	dev_info(dev, "OV9281 probe success\n");
	return 0;

err_unregister:
	tegracam_device_unregister(tc_dev);
	return err;
}

static int ov9281_remove(struct i2c_client *client)
{
	struct camera_common_data *s_data = to_camera_common_data(&client->dev);
	struct tegracam_device *tc_dev;

	if (!s_data)
		return 0;

	tc_dev = to_tegracam_device(s_data);
	tegracam_v4l2subdev_unregister(tc_dev);
	tegracam_device_unregister(tc_dev);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Module boilerplate                                                   */
/* ------------------------------------------------------------------ */

static const struct of_device_id ov9281_of_match[] = {
	{ .compatible = "arducam,ov9281" },
	{ }
};
MODULE_DEVICE_TABLE(of, ov9281_of_match);

static const struct i2c_device_id ov9281_id[] = {
	{ "ov9281", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ov9281_id);

static struct i2c_driver ov9281_driver = {
	.driver = {
		.name		= "ov9281",
		.owner		= THIS_MODULE,
		.of_match_table	= of_match_ptr(ov9281_of_match),
	},
	.probe		= ov9281_probe,
	.remove		= ov9281_remove,
	.id_table	= ov9281_id,
};
module_i2c_driver(ov9281_driver);

MODULE_DESCRIPTION("OV9281 camera driver for NVIDIA Tegra (OOT tegracam)");
MODULE_AUTHOR("Andrey Bodrov");
MODULE_LICENSE("Dual MIT/GPL");
