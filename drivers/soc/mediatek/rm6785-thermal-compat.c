// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vendor thermal zone and cooling device aliases for realme RM6785 (MT6785).
 *
 * android.hardware.thermal-service.mediatek requires the four sensor zones
 * (mtktscpu, mtktsbattery, mtktsAP, mtktsbtsmdpa) and cooling devices declared
 * in thermal_info_config.json to exist under /sys/class/thermal.
 *
 * - mtktscpu      -> mainline LVTS cpu-big0-thermal zone
 * - mtktsbattery  -> mt6359_fg (BQ28Z610) power_supply TEMP
 * - mtktsAP       -> AUXADC channel 0 (AUX_IN0_NTC, 390k pull-up, 1.8V, Table7)
 * - mtktsbtsmdpa  -> AUXADC channel 1 (AUX_IN1_NTC, 390k pull-up, 1.8V, Table7)
 */
#include <linux/iio/consumer.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/thermal.h>

#define BTS_PULL_UP_OHM		390000
#define BTS_PULL_UP_MV		1800

struct bts_temp_point {
	int temp_c;
	int res_ohm;
};

/* Vendor MT6785 BTS_Temperature_Table7: NCP15WF104F03RC (100K NTC) */
static const struct bts_temp_point bts_table7[] = {
	{ -40, 4397119 }, { -35, 3088599 }, { -30, 2197225 }, { -25, 1581881 },
	{ -20, 1151037 }, { -15,  846579 }, { -10,  628988 }, {  -5,  471632 },
	{   0,  357012 }, {   5,  272500 }, {  10,  209710 }, {  15,  162651 },
	{  20,  127080 }, {  25,  100000 }, {  30,   79222 }, {  35,   63167 },
	{  40,   50677 }, {  41,   48528 }, {  42,   46482 }, {  43,   44533 },
	{  44,   42675 }, {  45,   40904 }, {  46,   39213 }, {  47,   37601 },
	{  48,   36063 }, {  49,   34595 }, {  50,   33195 }, {  51,   31859 },
	{  52,   30584 }, {  53,   29366 }, {  54,   28203 }, {  55,   27091 },
	{  56,   26028 }, {  57,   25013 }, {  58,   24042 }, {  59,   23113 },
	{  60,   22224 }, {  61,   21374 }, {  62,   20560 }, {  63,   19782 },
	{  64,   19036 }, {  65,   18322 }, {  66,   17640 }, {  67,   16986 },
	{  68,   16360 }, {  69,   15759 }, {  70,   15184 }, {  71,   14631 },
	{  72,   14100 }, {  73,   13591 }, {  74,   13103 }, {  75,   12635 },
	{  76,   12187 }, {  77,   11756 }, {  78,   11343 }, {  79,   10946 },
	{  80,   10565 }, {  81,   10199 }, {  82,    9847 }, {  83,    9509 },
	{  84,    9184 }, {  85,    8872 }, {  86,    8572 }, {  87,    8283 },
	{  88,    8005 }, {  89,    7738 }, {  90,    7481 }, {  95,    6337 },
	{ 100,    5384 }, { 105,    4594 }, { 110,    3934 }, { 115,    3380 },
	{ 120,    2916 }, { 125,    2522 },
};

static int bts_res_to_mc(s64 res)
{
	int n = ARRAY_SIZE(bts_table7);
	int i;

	if (res >= bts_table7[0].res_ohm)
		return bts_table7[0].temp_c * 1000;
	if (res <= bts_table7[n - 1].res_ohm)
		return bts_table7[n - 1].temp_c * 1000;

	for (i = 1; i < n; i++) {
		if (res >= bts_table7[i].res_ohm) {
			s64 r1 = bts_table7[i - 1].res_ohm;
			s64 r2 = bts_table7[i].res_ohm;
			s64 t1 = bts_table7[i - 1].temp_c * 1000;
			s64 t2 = bts_table7[i].temp_c * 1000;

			return (int)(t1 + (r1 - res) * (t2 - t1) / (r1 - r2));
		}
	}
	return 25000;
}

struct rm6785_tz_alias {
	const char *name;
	const char *source_tz;
	bool is_battery;
	int ntc_idx; /* -1 = none, 0 = AP, 1 = MDPA */
	int fallback_mc;
};

static const struct rm6785_tz_alias tz_aliases[] = {
	{ "mtktscpu",     "cpu-big0-thermal", false, -1, 40000 },
	{ "mtktsbattery", NULL,               true,  -1, 33000 },
	{ "mtktsAP",      NULL,               false,  0, 36000 },
	{ "mtktsbtsmdpa", NULL,               false,  1, 38000 },
};

static struct iio_channel *g_ntc_ch[2];

static const char * const cdev_aliases[] = {
	"mtk-cl-bcct00", "mtk-cl-bcct01", "mtk-cl-bcct02",
	"abcct_lcmoff", "abcct", "mtktsbattery-sysrst",
	"mtk-cl-backlight01", "mtk-cl-backlight02", "mtk-cl-backlight03",
	"mtk-cl-cam00", "mtk-cl-cam01", "mtk-cl-cam02", "mtk-cl-cam-urgent",
	"mtk-cl-kshutdown00", "mtk-cl-kshutdown01", "mtk-cl-kshutdown02",
	"mtk-cl-kshutdown03", "mtk-cl-kshutdown04", "mtk-cl-kshutdown05",
	"mtk-cl-kshutdown06", "mtk-cl-kshutdown07",
	"mtk-cl-shutdown00", "mtk-cl-shutdown01", "mtk-cl-shutdown02",
	"mtktsbuck-sysrst", "mtktsAP-sysrst",
	"mt6359dcxo-sysrst", "mt6359tsx-sysrst", "mt6359vcore-sysrst",
	"mt6359vgpu-sysrst", "mt6359vproc-sysrst", "mtktscharger-sysrst",
	"tzimgs0-sysrst", "tzimgs1-sysrst", "tzimgs2-sysrst",
	"tzimgs3-sysrst", "tzimgs4-sysrst", "tzimgs5-sysrst",
	"mtktspmic-sysrst", "mtktswmt-sysrst", "mtktswmt-pa1", "mtktswmt-pa2",
	"mtkclVR_FPS",
	"cpu_adaptive_0", "cpu_adaptive_1", "cpu_adaptive_2",
	"cpu00", "cpu01", "cpu02", "cpu03", "cpu04", "cpu05", "cpu06", "cpu07",
	"cpu08", "cpu09", "cpu10", "cpu11", "cpu12", "cpu13", "cpu14", "cpu15",
	"cpu16", "cpu17", "cpu18", "cpu19", "cpu20", "cpu21", "cpu22", "cpu23",
	"cpu24", "cpu25", "cpu26", "cpu27", "cpu28", "cpu29", "cpu30", "cpu31",
	"cpu32", "cpu33",
	"mtktscpu-sysrst",
	"mtk-cl-mutt00", "mtk-cl-mutt01", "mtk-cl-mutt02", "mtk-cl-mutt03",
	"mtk-cl-noIMS", "mtk-cl-mdoff", "mtk-cl-adp-mutt", "mtktspa-sysrst",
};

static int rm6785_read_ntc_mc(int idx, int *temp_mc)
{
	struct iio_channel *ch = (idx >= 0 && idx < 2) ? g_ntc_ch[idx] : NULL;
	int mv = 0, ret;
	s64 res;

	if (!ch)
		return -ENODEV;

	ret = iio_read_channel_processed(ch, &mv);
	if (ret < 0)
		return ret;
	if (mv <= 0 || mv >= BTS_PULL_UP_MV)
		return -ERANGE;

	res = (s64)BTS_PULL_UP_OHM * mv / (BTS_PULL_UP_MV - mv);
	*temp_mc = bts_res_to_mc(res);
	return 0;
}

static int rm6785_tz_get_temp(struct thermal_zone_device *tz, int *temp)
{
	const struct rm6785_tz_alias *a = thermal_zone_device_priv(tz);

	if (a->source_tz) {
		struct thermal_zone_device *src;

		src = thermal_zone_get_zone_by_name(a->source_tz);
		if (!IS_ERR(src) && !thermal_zone_get_temp(src, temp))
			return 0;
	}

	if (a->is_battery) {
		struct power_supply *psy = power_supply_get_by_name("mt6359_fg");

		if (!psy)
			psy = power_supply_get_by_name("battery");
		if (psy) {
			union power_supply_propval val;
			int ret = power_supply_get_property(psy,
							    POWER_SUPPLY_PROP_TEMP,
							    &val);
			power_supply_put(psy);
			if (!ret) {
				*temp = val.intval * 100;
				return 0;
			}
		}
	}

	if (a->ntc_idx >= 0 && !rm6785_read_ntc_mc(a->ntc_idx, temp))
		return 0;

	*temp = a->fallback_mc;
	return 0;
}

static const struct thermal_zone_device_ops rm6785_tz_ops = {
	.get_temp = rm6785_tz_get_temp,
};

static int rm6785_cdev_get_max_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	*state = 1;
	return 0;
}

static int rm6785_cdev_get_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	*state = 0;
	return 0;
}

static int rm6785_cdev_set_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long state)
{
	return 0;
}

static const struct thermal_cooling_device_ops rm6785_cdev_ops = {
	.get_max_state = rm6785_cdev_get_max_state,
	.get_cur_state = rm6785_cdev_get_cur_state,
	.set_cur_state = rm6785_cdev_set_cur_state,
};

static int rm6785_thermal_probe(struct platform_device *pdev)
{
	struct iio_channel *ch;

	ch = devm_iio_channel_get(&pdev->dev, "ap-ntc");
	if (!IS_ERR(ch))
		g_ntc_ch[0] = ch;
	else
		dev_warn(&pdev->dev, "ap-ntc channel unavailable (%ld)\n",
			 PTR_ERR(ch));

	ch = devm_iio_channel_get(&pdev->dev, "mdpa-ntc");
	if (!IS_ERR(ch))
		g_ntc_ch[1] = ch;
	else
		dev_warn(&pdev->dev, "mdpa-ntc channel unavailable (%ld)\n",
			 PTR_ERR(ch));

	dev_info(&pdev->dev, "bound NTC channels: ap=%d mdpa=%d\n",
		 !!g_ntc_ch[0], !!g_ntc_ch[1]);
	return 0;
}

static const struct of_device_id rm6785_thermal_of_match[] = {
	{ .compatible = "realme,rm6785-thermal-compat" },
	{ }
};

static struct platform_driver rm6785_thermal_drv = {
	.probe = rm6785_thermal_probe,
	.driver = {
		.name = "rm6785-thermal-compat",
		.of_match_table = rm6785_thermal_of_match,
	},
};

static int __init rm6785_thermal_compat_init(void)
{
	static struct thermal_zone_params tzp = {
		.no_hwmon = true,
	};
	size_t i, ok_cdev = 0;

	if (!of_machine_is_compatible("realme,rm6785"))
		return 0;

	platform_driver_register(&rm6785_thermal_drv);

	for (i = 0; i < ARRAY_SIZE(tz_aliases); i++) {
		struct thermal_zone_device *tz;

		tz = thermal_tripless_zone_device_register(tz_aliases[i].name,
							   (void *)&tz_aliases[i],
							   &rm6785_tz_ops,
							   &tzp);
		if (IS_ERR(tz)) {
			pr_warn("rm6785-tz: failed to register %s (%ld)\n",
				tz_aliases[i].name, PTR_ERR(tz));
			continue;
		}
		thermal_zone_device_enable(tz);
	}

	for (i = 0; i < ARRAY_SIZE(cdev_aliases); i++) {
		struct thermal_cooling_device *cdev;

		cdev = thermal_cooling_device_register(cdev_aliases[i], NULL,
						       &rm6785_cdev_ops);
		if (!IS_ERR(cdev))
			ok_cdev++;
	}

	pr_info("rm6785-tz: registered %zu zones and %zu/%zu cooling device aliases\n",
		ARRAY_SIZE(tz_aliases), ok_cdev, ARRAY_SIZE(cdev_aliases));
	return 0;
}
late_initcall(rm6785_thermal_compat_init);

MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_LICENSE("GPL");
