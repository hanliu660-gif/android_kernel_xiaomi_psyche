// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lionsemi LN8000 Dual 2:1 Direct Charge Pump driver for Xiaomi 12X (psyche)
 * Linux 6.18 mainline-clean port from Xiaomi psyche-r-oss ln8000_charger.c.
 *
 * Operates Master (i2c15@0x51, IRQ gpio68) and Slave (i2c13@0x51) in
 * Dual-Standalone mode with full hardware OVP/OCP/Tdie protection, ADC
 * telemetry, standby-by-default safety, and clean shutdown power-off.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>
#include <linux/usb/psyche_tcpm_cp.h>

#include "ln8000_charger.h"

#define I2C_RETRY_CNT	3

static const char * const ln8000_dev_name[] = {
	[LN_ROLE_STANDALONE]	= "ln8000-standalone",
	[LN_ROLE_MASTER]	= "ln8000-master",
	[LN_ROLE_SLAVE]		= "ln8000-slave",
};

struct ln8000_pdata {
	unsigned int bat_ovp_th;	/* uV */
	unsigned int bat_ovp_alarm_th;	/* uV */
	unsigned int bus_ovp_th;	/* uV */
	unsigned int bus_ovp_alarm_th;	/* uV */
	unsigned int bus_ocp_th;	/* uA */
	unsigned int bus_ocp_alarm_th;	/* uA */
	unsigned int ntc_alarm_cfg;

	bool vbat_ovp_disable;
	bool vbat_reg_disable;
	bool iin_ocp_disable;
	bool iin_reg_disable;
	bool tbus_mon_disable;
	bool tbat_mon_disable;
	bool tdie_prot_disable;
	bool tdie_reg_disable;
};

struct ln8000_info {
	struct device *dev;
	struct i2c_client *client;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply_desc psy_desc;
	struct ln8000_pdata pdata;

	struct mutex i2c_lock;
	struct mutex state_lock;

	enum ln8000_role dev_role;
	enum ln8000_opmode op_mode;
	bool chg_en;
	bool rcp_en;
	unsigned long chg_en_jiffies;
	unsigned long status_jiffies;
	bool status_valid;

	/* Hardware status snapshot */
	u8 sys_sts;
	u8 safety_sts;
	u8 fault1_sts;
	u8 fault2_sts;
	bool vbat_regulated;
	bool iin_regulated;
	bool vbat_ov;
	bool vbus_ov;
	bool vac_ov;
	bool vac_unplug;
	bool iin_oc;
	bool tdie_alarm;
	bool tdie_fault;
	bool iin_rc;

	/* Cached ADC readings */
	int vbus_uV;
	int vbat_uV;
	int iin_uA;
	int tdie_dC;

	/* Saved init regs to detect unexpected POR brownout reset */
	u32 reg_regulation_ctrl;
	u32 reg_adc_ctrl;
	u32 reg_v_float_ctrl;
	u32 reg_charge_ctrl;
};

static DEFINE_MUTEX(ln8000_global_lock);
static struct ln8000_info *ln8000_master_dev;
static struct ln8000_info *ln8000_slave_dev;

static int ln8000_read_reg(struct ln8000_info *info, u8 addr, u32 *val)
{
	int i, ret = -EIO;

	mutex_lock(&info->i2c_lock);
	for (i = 0; i < I2C_RETRY_CNT; i++) {
		ret = regmap_read(info->regmap, addr, val);
		if (!ret)
			break;
		usleep_range(1000, 1500);
	}
	mutex_unlock(&info->i2c_lock);
	if (ret)
		dev_err(info->dev, "read reg 0x%02x failed: %d\n", addr, ret);
	return ret;
}

static int ln8000_bulk_read_reg(struct ln8000_info *info, u8 addr, void *buf, size_t len)
{
	int i, ret = -EIO;

	mutex_lock(&info->i2c_lock);
	for (i = 0; i < I2C_RETRY_CNT; i++) {
		ret = regmap_bulk_read(info->regmap, addr, buf, len);
		if (!ret)
			break;
		usleep_range(1000, 1500);
	}
	mutex_unlock(&info->i2c_lock);
	if (ret)
		dev_err(info->dev, "bulk read reg 0x%02x (%zu) failed: %d\n", addr, len, ret);
	return ret;
}

static int ln8000_write_reg(struct ln8000_info *info, u8 addr, u8 val)
{
	int i, ret = -EIO;

	mutex_lock(&info->i2c_lock);
	for (i = 0; i < I2C_RETRY_CNT; i++) {
		ret = regmap_write(info->regmap, addr, val);
		if (!ret)
			break;
		usleep_range(1000, 1500);
	}
	mutex_unlock(&info->i2c_lock);
	if (ret)
		dev_err(info->dev, "write reg 0x%02x=0x%02x failed: %d\n", addr, val, ret);
	return ret;
}

static int ln8000_update_reg(struct ln8000_info *info, u8 addr, u8 mask, u8 val)
{
	int i, ret = -EIO;

	mutex_lock(&info->i2c_lock);
	for (i = 0; i < I2C_RETRY_CNT; i++) {
		ret = regmap_update_bits(info->regmap, addr, mask, val);
		if (!ret)
			break;
		usleep_range(1000, 1500);
	}
	mutex_unlock(&info->i2c_lock);
	if (ret)
		dev_err(info->dev, "update reg 0x%02x mask 0x%02x val 0x%02x failed: %d\n",
			addr, mask, val, ret);
	return ret;
}

static int ln8000_set_vac_ovp(struct ln8000_info *info, unsigned int ovp_uv)
{
	u8 cfg;

	if (ovp_uv <= 6500000)
		cfg = LN8000_VAC_OVP_6P5V;
	else if (ovp_uv <= 11000000)
		cfg = LN8000_VAC_OVP_11V;
	else if (ovp_uv <= 12000000)
		cfg = LN8000_VAC_OVP_12V;
	else
		cfg = LN8000_VAC_OVP_13V;

	return ln8000_update_reg(info, LN8000_REG_GLITCH_CTRL, 0x3 << 2, cfg << 2);
}

static int ln8000_set_vbat_float(struct ln8000_info *info, unsigned int uv)
{
	u8 val;

	if (uv < LN8000_VBAT_FLOAT_MIN)
		val = 0x00;
	else if (uv > LN8000_VBAT_FLOAT_MAX)
		val = 0xFF;
	else
		val = (uv - LN8000_VBAT_FLOAT_MIN) / LN8000_VBAT_FLOAT_LSB;

	return ln8000_write_reg(info, LN8000_REG_V_FLOAT_CTRL, val);
}

static int ln8000_set_iin_limit(struct ln8000_info *info, unsigned int ua)
{
	u8 val = clamp_t(unsigned int, ua, LN8000_IIN_CFG_MIN, 6000000) / LN8000_IIN_CFG_LSB;

	return ln8000_update_reg(info, LN8000_REG_IIN_CTRL, 0x7F, val);
}

static int ln8000_set_ntc_alarm(struct ln8000_info *info, unsigned int cfg)
{
	int ret;

	ret = ln8000_write_reg(info, LN8000_REG_NTC_CTRL, cfg & 0xFF);
	if (ret)
		return ret;
	return ln8000_update_reg(info, LN8000_REG_ADC_CTRL, 0x03, (cfg >> 8) & 0x03);
}

static int ln8000_enable_rcp(struct ln8000_info *info, bool enable)
{
	int ret;

	ret = ln8000_update_reg(info, LN8000_REG_SYS_CTRL,
				BIT(LN8000_BIT_REV_IIN_DET),
				enable ? BIT(LN8000_BIT_REV_IIN_DET) : 0);
	if (!ret)
		info->rcp_en = enable;
	return ret;
}

static int ln8000_change_opmode(struct ln8000_info *info, enum ln8000_opmode mode)
{
	u8 mask = BIT(LN8000_BIT_STANDBY_EN) | BIT(LN8000_BIT_EN_1TO1);
	u8 val;
	int ret;

	switch (mode) {
	case LN8000_OPMODE_STANDBY:
		val = BIT(LN8000_BIT_STANDBY_EN);
		break;
	case LN8000_OPMODE_BYPASS:
		val = BIT(LN8000_BIT_EN_1TO1);
		break;
	case LN8000_OPMODE_SWITCHING:
		val = 0;
		break;
	default:
		return -EINVAL;
	}

	ret = ln8000_update_reg(info, LN8000_REG_SYS_CTRL, mask, val);
	if (!ret)
		info->op_mode = mode;
	return ret;
}

static void ln8000_update_opmode(struct ln8000_info *info)
{
	u32 val = 0;
	enum ln8000_opmode mode;

	if (ln8000_read_reg(info, LN8000_REG_SYS_STS, &val))
		return;

	if (val & (LN8000_MASK_SHUTDOWN_STS | LN8000_MASK_STANDBY_STS))
		mode = LN8000_OPMODE_STANDBY;
	else if (val & LN8000_MASK_SWITCHING_ENABLED)
		mode = LN8000_OPMODE_SWITCHING;
	else if (val & LN8000_MASK_BYPASS_ENABLED)
		mode = LN8000_OPMODE_BYPASS;
	else
		mode = LN8000_OPMODE_UNKNOWN;

	if (mode != info->op_mode) {
		if (mode == LN8000_OPMODE_STANDBY) {
			ln8000_update_reg(info, LN8000_REG_SYS_CTRL,
					  BIT(LN8000_BIT_STANDBY_EN),
					  BIT(LN8000_BIT_STANDBY_EN));
			info->chg_en = false;
		}
		dev_info(info->dev, "op_mode %d -> %d (sys_sts=0x%02x)\n",
			 info->op_mode, mode, val);
		info->op_mode = mode;
	}
}

static void ln8000_soft_reset(struct ln8000_info *info)
{
	ln8000_write_reg(info, LN8000_REG_LION_CTRL, 0xC6);
	ln8000_update_reg(info, LN8000_REG_BC_OP_2, BIT(0), BIT(0));
	msleep(10);
}

static int ln8000_init_device(struct ln8000_info *info)
{
	unsigned int vbat_float;

	/* Hardware OVP = vbat_float * 1.02 */
	vbat_float = (info->pdata.bat_ovp_th * 100 / 102);
	vbat_float = (vbat_float / 1000) * 1000;

	ln8000_set_vbat_float(info, vbat_float);
	ln8000_set_vac_ovp(info, info->pdata.bus_ovp_th);
	ln8000_set_iin_limit(info, info->pdata.bus_ocp_th > 700000 ?
			     info->pdata.bus_ocp_th - 700000 : 2000000);
	ln8000_set_ntc_alarm(info, info->pdata.ntc_alarm_cfg);

	ln8000_update_reg(info, LN8000_REG_REGULATION_CTRL, 0x3 << 2,
			  LN8000_NTC_SHUTDOWN_CFG);
	/* Disable auto-recovery */
	ln8000_update_reg(info, LN8000_REG_RECOVERY_CTRL, 0xF << 4, 0);

	/* Configure protections */
	ln8000_update_reg(info, LN8000_REG_FAULT_CTRL, BIT(LN8000_BIT_DISABLE_VBAT_OV),
			  info->pdata.vbat_ovp_disable ? BIT(LN8000_BIT_DISABLE_VBAT_OV) : 0);
	ln8000_update_reg(info, LN8000_REG_REGULATION_CTRL, BIT(LN8000_BIT_DISABLE_VFLOAT_LOOP),
			  info->pdata.vbat_reg_disable ? BIT(LN8000_BIT_DISABLE_VFLOAT_LOOP) : 0);
	ln8000_update_reg(info, LN8000_REG_REGULATION_CTRL, BIT(LN8000_BIT_ENABLE_VFLOAT_LOOP_INT),
			  info->pdata.vbat_reg_disable ? 0 : BIT(LN8000_BIT_ENABLE_VFLOAT_LOOP_INT));
	ln8000_update_reg(info, LN8000_REG_FAULT_CTRL, BIT(LN8000_BIT_DISABLE_IIN_OCP),
			  info->pdata.iin_ocp_disable ? BIT(LN8000_BIT_DISABLE_IIN_OCP) : 0);
	ln8000_update_reg(info, LN8000_REG_REGULATION_CTRL, BIT(LN8000_BIT_DISABLE_IIN_LOOP),
			  info->pdata.iin_reg_disable ? BIT(LN8000_BIT_DISABLE_IIN_LOOP) : 0);
	ln8000_update_reg(info, LN8000_REG_REGULATION_CTRL, BIT(LN8000_BIT_ENABLE_IIN_LOOP_INT),
			  info->pdata.iin_reg_disable ? 0 : BIT(LN8000_BIT_ENABLE_IIN_LOOP_INT));
	ln8000_update_reg(info, LN8000_REG_REGULATION_CTRL, BIT(LN8000_BIT_TEMP_REG_EN),
			  info->pdata.tdie_reg_disable ? 0 : BIT(LN8000_BIT_TEMP_REG_EN));
	ln8000_update_reg(info, LN8000_REG_REGULATION_CTRL, BIT(LN8000_BIT_TEMP_MAX_EN),
			  info->pdata.tdie_prot_disable ? 0 : BIT(LN8000_BIT_TEMP_MAX_EN));

	ln8000_enable_rcp(info, true);
	ln8000_change_opmode(info, LN8000_OPMODE_STANDBY);
	info->chg_en = false;

	/* Slave does not drive OVPGATE */
	ln8000_update_reg(info, LN8000_REG_FAULT_CTRL, BIT(LN8000_BIT_DISABLE_VAC_OV),
			  info->dev_role == LN_ROLE_SLAVE ? BIT(LN8000_BIT_DISABLE_VAC_OV) : 0);

	/* WDT off; configure ADC continuous auto-hibernate */
	ln8000_update_reg(info, LN8000_REG_TIMER_CTRL, BIT(7), 0);
	ln8000_update_reg(info, LN8000_REG_ADC_CTRL, 0x7 << 5, ADC_SHUTDOWN_MODE << 5);
	ln8000_update_reg(info, LN8000_REG_ADC_CTRL, 0x3 << 3, ADC_HIBERNATE_4S << 3);
	ln8000_write_reg(info, LN8000_REG_ADC_CFG, 0x3E);
	ln8000_update_reg(info, LN8000_REG_RECOVERY_CTRL, BIT(1),
			  info->pdata.tbus_mon_disable ? 0 : BIT(1));
	ln8000_update_reg(info, LN8000_REG_RECOVERY_CTRL, BIT(0),
			  info->pdata.tbat_mon_disable ? 0 : BIT(0));
	if (!info->pdata.tbus_mon_disable)
		ln8000_update_reg(info, LN8000_REG_ADC_CFG, BIT(LN8000_ADC_CH_TSBUS - 1),
				  BIT(LN8000_ADC_CH_TSBUS - 1));
	if (!info->pdata.tbat_mon_disable)
		ln8000_update_reg(info, LN8000_REG_ADC_CFG, BIT(LN8000_ADC_CH_TSBAT - 1),
				  BIT(LN8000_ADC_CH_TSBAT - 1));
	ln8000_update_reg(info, LN8000_REG_ADC_CTRL, 0x7 << 5, ADC_AUTO_HIB_MODE << 5);

	/* Mark software initialized & set stock psyche threshold ctrl */
	ln8000_update_reg(info, LN8000_REG_CHARGE_CTRL, BIT(7), BIT(7));
	ln8000_write_reg(info, LN8000_REG_THRESHOLD_CTRL, 0x0E);

	/* Snapshot expected control registers for POR reset detection */
	ln8000_read_reg(info, LN8000_REG_REGULATION_CTRL, &info->reg_regulation_ctrl);
	ln8000_read_reg(info, LN8000_REG_ADC_CTRL, &info->reg_adc_ctrl);
	ln8000_read_reg(info, LN8000_REG_V_FLOAT_CTRL, &info->reg_v_float_ctrl);
	ln8000_read_reg(info, LN8000_REG_CHARGE_CTRL, &info->reg_charge_ctrl);

	dev_info(info->dev, "initialized (%s): vbat_float=%umV bus_ovp=%umV bus_ocp=%umA\n",
		 ln8000_dev_name[info->dev_role], vbat_float / 1000,
		 info->pdata.bus_ovp_th / 1000, info->pdata.bus_ocp_th / 1000);
	return 0;
}

static void ln8000_check_por_reset(struct ln8000_info *info)
{
	u32 r_reg = 0, r_adc = 0, r_vf = 0, r_chg = 0;

	if (ln8000_read_reg(info, LN8000_REG_REGULATION_CTRL, &r_reg) ||
	    ln8000_read_reg(info, LN8000_REG_ADC_CTRL, &r_adc) ||
	    ln8000_read_reg(info, LN8000_REG_V_FLOAT_CTRL, &r_vf) ||
	    ln8000_read_reg(info, LN8000_REG_CHARGE_CTRL, &r_chg))
		return;

	if (r_reg != info->reg_regulation_ctrl ||
	    r_adc != info->reg_adc_ctrl ||
	    r_vf != info->reg_v_float_ctrl ||
	    r_chg != info->reg_charge_ctrl) {
		dev_warn(info->dev, "POR register reset detected, re-initializing\n");
		ln8000_init_device(info);
	}
}

static int ln8000_get_adc_data(struct ln8000_info *info, enum ln8000_adc_ch ch, int *out)
{
	u8 sts[2] = { };
	int raw, res = 0, ret;

	ret = ln8000_update_reg(info, LN8000_REG_TIMER_CTRL, BIT(1), BIT(1));
	if (ret)
		return ret;

	switch (ch) {
	case LN8000_ADC_CH_VIN:
		ret = ln8000_bulk_read_reg(info, LN8000_REG_ADC03_STS, sts, 2);
		raw = ((sts[1] & 0x3F) << 4) | ((sts[0] & 0xF0) >> 4);
		res = raw * LN8000_ADC_VIN_STEP;
		break;
	case LN8000_ADC_CH_VBAT:
		ret = ln8000_bulk_read_reg(info, LN8000_REG_ADC06_STS, sts, 2);
		raw = ((sts[1] & 0x03) << 8) | sts[0];
		res = raw * LN8000_ADC_VBAT_STEP;
		break;
	case LN8000_ADC_CH_IIN:
		ret = ln8000_bulk_read_reg(info, LN8000_REG_ADC01_STS, sts, 2);
		raw = ((sts[1] & 0x03) << 8) | sts[0];
		res = raw * LN8000_ADC_IIN_STEP;
		break;
	case LN8000_ADC_CH_DIETEMP:
		ret = ln8000_bulk_read_reg(info, LN8000_REG_ADC07_STS, sts, 2);
		raw = ((sts[1] & 0x0F) << 6) | ((sts[0] & 0xFC) >> 2);
		res = (935 - raw) * 10000 / 2300;
		res = clamp(res, LN8000_ADC_DIETEMP_MIN, LN8000_ADC_DIETEMP_MAX);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	ln8000_update_reg(info, LN8000_REG_TIMER_CTRL, BIT(1), 0);
	if (!ret)
		*out = res;
	return ret;
}

static int ln8000_read_status_locked(struct ln8000_info *info)
{
	u8 val[4] = { };
	int ret;

	ret = ln8000_bulk_read_reg(info, LN8000_REG_SYS_STS, val, 4);
	if (ret)
		return ret;

	info->sys_sts = val[0];
	info->safety_sts = val[1];
	info->fault1_sts = val[2];
	info->fault2_sts = val[3];

	info->vbat_regulated = !!(val[0] & LN8000_MASK_VFLOAT_LOOP_STS);
	info->iin_regulated = !!(val[0] & LN8000_MASK_IIN_LOOP_STS);
	info->tdie_fault = !!(val[1] & LN8000_MASK_TEMP_MAX_STS);
	info->tdie_alarm = !!(val[1] & LN8000_MASK_TEMP_REGULATION_STS);
	info->iin_rc = !!(val[1] & LN8000_MASK_REV_IIN_STS);
	info->vbat_ov = !!(val[2] & LN8000_MASK_VBAT_OV_STS);
	info->vac_unplug = !!(val[2] & LN8000_MASK_VAC_UNPLUG_STS);
	info->vac_ov = !!(val[2] & LN8000_MASK_VAC_OV_STS);
	info->vbus_ov = !!(val[2] & LN8000_MASK_VIN_OV_STS);
	info->iin_oc = !!(val[3] & LN8000_MASK_IIN_OC_DETECTED);

	/* Clear latched volt fault bit if tripped while switching */
	if (info->chg_en && (val[3] & BIT(5))) {
		ln8000_update_reg(info, LN8000_REG_TIMER_CTRL, BIT(2), BIT(2));
		ln8000_update_reg(info, LN8000_REG_TIMER_CTRL, BIT(2), 0);
	}

	ln8000_update_opmode(info);
	ln8000_get_adc_data(info, LN8000_ADC_CH_VIN, &info->vbus_uV);
	ln8000_get_adc_data(info, LN8000_ADC_CH_VBAT, &info->vbat_uV);
	ln8000_get_adc_data(info, LN8000_ADC_CH_IIN, &info->iin_uA);
	ln8000_get_adc_data(info, LN8000_ADC_CH_DIETEMP, &info->tdie_dC);

	/* Auto re-enable RCP once current is established > 400mA */
	if (info->chg_en && !info->rcp_en) {
		int v_offset = info->vbus_uV > (info->vbat_uV * 2) ?
			       info->vbus_uV - (info->vbat_uV * 2) : 0;

		if (info->iin_uA > 400000) {
			ln8000_enable_rcp(info, true);
			dev_info(info->dev, "re-enabled RCP (iin=%dmA)\n", info->iin_uA / 1000);
		} else if (info->iin_uA < 70000 && v_offset < 100000 &&
			   time_after(jiffies, info->chg_en_jiffies + msecs_to_jiffies(600))) {
			ln8000_change_opmode(info, LN8000_OPMODE_STANDBY);
			ln8000_enable_rcp(info, true);
			info->chg_en = false;
			dev_warn(info->dev, "forced standby to prevent reverse current\n");
		}
	}

	info->status_jiffies = jiffies;
	info->status_valid = true;
	return 0;
}

static irqreturn_t ln8000_irq_handler(int irq, void *data)
{
	struct ln8000_info *info = data;
	u32 int1 = 0;

	mutex_lock(&info->state_lock);
	if (!ln8000_read_reg(info, LN8000_REG_INT1, &int1) && int1) {
		ln8000_read_status_locked(info);
		dev_info_ratelimited(info->dev,
				     "irq int1=0x%02x sys=0x%02x saf=0x%02x f1=0x%02x f2=0x%02x\n",
				     int1, info->sys_sts, info->safety_sts,
				     info->fault1_sts, info->fault2_sts);
	}
	mutex_unlock(&info->state_lock);
	return IRQ_HANDLED;
}

/* Public in-kernel API for psyche_pd_cp policy manager */
static struct ln8000_info *ln8000_get_handle(bool slave)
{
	struct ln8000_info *info;

	mutex_lock(&ln8000_global_lock);
	info = slave ? ln8000_slave_dev : ln8000_master_dev;
	mutex_unlock(&ln8000_global_lock);
	return info;
}

bool ln8000_psyche_is_ready(bool slave)
{
	return ln8000_get_handle(slave) != NULL;
}
EXPORT_SYMBOL_GPL(ln8000_psyche_is_ready);

int ln8000_psyche_set_charging(bool slave, bool enable)
{
	struct ln8000_info *info = ln8000_get_handle(slave);
	int ret;

	if (!info)
		return -ENODEV;

	mutex_lock(&info->state_lock);
	if (enable)
		ln8000_check_por_reset(info);

	if (enable == info->chg_en &&
	    ((enable && info->op_mode == LN8000_OPMODE_SWITCHING) ||
	     (!enable && info->op_mode == LN8000_OPMODE_STANDBY))) {
		mutex_unlock(&info->state_lock);
		return 0;
	}

	if (enable) {
		/* Disable RCP during soft-start; re-enabled once iin > 400mA */
		ln8000_enable_rcp(info, false);
		ret = ln8000_change_opmode(info, LN8000_OPMODE_SWITCHING);
	} else {
		ret = ln8000_change_opmode(info, LN8000_OPMODE_STANDBY);
		ln8000_enable_rcp(info, true);
	}

	if (!ret) {
		msleep(10);
		ln8000_update_opmode(info);
		info->chg_en = enable && (info->op_mode == LN8000_OPMODE_SWITCHING);
		if (info->chg_en)
			info->chg_en_jiffies = jiffies;
		info->status_valid = false;
		dev_info(info->dev, "set_charging(%d) -> chg_en=%d op_mode=%d\n",
			 enable, info->chg_en, info->op_mode);
	}
	mutex_unlock(&info->state_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ln8000_psyche_set_charging);

int ln8000_psyche_set_rcp(bool slave, bool enable)
{
	struct ln8000_info *info = ln8000_get_handle(slave);
	int ret;

	if (!info)
		return -ENODEV;

	mutex_lock(&info->state_lock);
	ret = ln8000_enable_rcp(info, enable);
	mutex_unlock(&info->state_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ln8000_psyche_set_rcp);

int ln8000_psyche_set_adc_active(bool slave, bool active)
{
	struct ln8000_info *info = ln8000_get_handle(slave);
	u8 mode = active ? ADC_NORMAL_MODE : ADC_AUTO_HIB_MODE;
	int ret;

	if (!info)
		return -ENODEV;

	mutex_lock(&info->state_lock);
	ret = ln8000_update_reg(info, LN8000_REG_ADC_CTRL, 0x7 << 5, mode << 5);
	if (!ret) {
		ln8000_read_reg(info, LN8000_REG_ADC_CTRL, &info->reg_adc_ctrl);
		info->status_valid = false;
	}
	mutex_unlock(&info->state_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ln8000_psyche_set_adc_active);

int ln8000_psyche_get_status(bool slave, struct ln8000_psyche_status *st)
{
	struct ln8000_info *info = ln8000_get_handle(slave);
	int ret;

	if (!st)
		return -EINVAL;
	memset(st, 0, sizeof(*st));
	if (!info)
		return -ENODEV;

	mutex_lock(&info->state_lock);
	ret = ln8000_read_status_locked(info);
	if (!ret) {
		st->present = true;
		st->chg_en = info->chg_en && (info->op_mode == LN8000_OPMODE_SWITCHING);
		st->vbat_regulated = info->vbat_regulated;
		st->iin_regulated = info->iin_regulated;
		st->vbus_ov = info->vbus_ov || info->vac_ov;
		st->vbat_ov = info->vbat_ov;
		st->ibus_ocp = info->iin_oc;
		st->tdie_alarm = info->tdie_alarm;
		st->tdie_shutdown = info->tdie_fault;
		st->vbus_present = !info->vac_unplug;
		st->vbus_mv = info->vbus_uV / 1000;
		st->vbat_mv = info->vbat_uV / 1000;
		st->ibus_ma = info->iin_uA / 1000;
		st->tdie_dc = info->tdie_dC;
		st->sys_sts = info->sys_sts;
		st->safety_sts = info->safety_sts;
	}
	mutex_unlock(&info->state_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ln8000_psyche_get_status);

/* Read-only power_supply & diagnostic sysfs telemetry */
static enum power_supply_property ln8000_psy_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MODEL_NAME,
};

static int ln8000_psy_get_prop(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct ln8000_info *info = power_supply_get_drvdata(psy);
	unsigned long ttl;

	if (psp == POWER_SUPPLY_PROP_MODEL_NAME) {
		val->strval = ln8000_dev_name[info->dev_role];
		return 0;
	}

	mutex_lock(&info->state_lock);
	ttl = msecs_to_jiffies(info->chg_en ? 250 : 2000);
	if (!info->status_valid || time_after(jiffies, info->status_jiffies + ttl))
		ln8000_read_status_locked(info);
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = (info->op_mode == LN8000_OPMODE_SWITCHING) ?
			      POWER_SUPPLY_STATUS_CHARGING :
			      POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = info->vbus_uV;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = info->iin_uA;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = info->tdie_dC;
		break;
	default:
		mutex_unlock(&info->state_lock);
		return -EINVAL;
	}
	mutex_unlock(&info->state_lock);
	return 0;
}

static ssize_t telemetry_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct ln8000_info *info = power_supply_get_drvdata(psy);
	ssize_t n;

	mutex_lock(&info->state_lock);
	ln8000_read_status_locked(info);
	n = sysfs_emit(buf,
		       "role=%s op_mode=%d chg_en=%d rcp=%d vbus_mv=%d vbat_mv=%d ibus_ma=%d tdie_dc=%d sys=0x%02x saf=0x%02x f1=0x%02x f2=0x%02x\n",
		       ln8000_dev_name[info->dev_role], info->op_mode,
		       info->chg_en, info->rcp_en,
		       info->vbus_uV / 1000, info->vbat_uV / 1000,
		       info->iin_uA / 1000, info->tdie_dC,
		       info->sys_sts, info->safety_sts,
		       info->fault1_sts, info->fault2_sts);
	mutex_unlock(&info->state_lock);
	return n;
}
static DEVICE_ATTR_RO(telemetry);

static struct attribute *ln8000_attrs[] = {
	&dev_attr_telemetry.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ln8000);

static const struct regmap_config ln8000_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= LN8000_REG_MAX,
};

static const struct of_device_id ln8000_of_match[] = {
	{ .compatible = "lionsemi,ln8000", .data = (void *)LN_ROLE_STANDALONE },
	{ .compatible = "lionsemi,ln8000-master", .data = (void *)LN_ROLE_MASTER },
	{ .compatible = "lionsemi,ln8000-slave", .data = (void *)LN_ROLE_SLAVE },
	{ }
};
MODULE_DEVICE_TABLE(of, ln8000_of_match);

static void ln8000_parse_dt(struct ln8000_info *info)
{
	struct device_node *np = info->dev->of_node;
	u32 prop;

	info->pdata.bat_ovp_th = !of_property_read_u32(np, "ln8000_charger,bat-ovp-threshold", &prop) ?
				 prop * 1000 : LN8000_BAT_OVP_DEFAULT;
	info->pdata.bat_ovp_alarm_th = !of_property_read_u32(np, "ln8000_charger,bat-ovp-alarm-threshold", &prop) ?
				       prop * 1000 : 4675000;
	info->pdata.bus_ovp_th = !of_property_read_u32(np, "ln8000_charger,bus-ovp-threshold", &prop) ?
				 prop * 1000 : LN8000_BUS_OVP_DEFAULT;
	info->pdata.bus_ovp_alarm_th = !of_property_read_u32(np, "ln8000_charger,bus-ovp-alarm-threshold", &prop) ?
				       prop * 1000 : 11000000;
	info->pdata.bus_ocp_th = !of_property_read_u32(np, "ln8000_charger,bus-ocp-threshold", &prop) ?
				 prop * 1000 : LN8000_BUS_OCP_DEFAULT;
	info->pdata.bus_ocp_alarm_th = !of_property_read_u32(np, "ln8000_charger,bus-ocp-alarm-threshold", &prop) ?
				       prop * 1000 : 3500000;
	info->pdata.ntc_alarm_cfg = !of_property_read_u32(np, "ln8000_charger,ntc-alarm-cfg", &prop) ?
				    prop : LN8000_NTC_ALARM_CFG_DEFAULT;

	info->pdata.vbat_ovp_disable = of_property_read_bool(np, "ln8000_charger,vbat-ovp-disable");
	info->pdata.vbat_reg_disable = of_property_read_bool(np, "ln8000_charger,vbat-reg-disable");
	info->pdata.iin_ocp_disable = of_property_read_bool(np, "ln8000_charger,iin-ocp-disable");
	info->pdata.iin_reg_disable = of_property_read_bool(np, "ln8000_charger,iin-reg-disable");
	info->pdata.tbus_mon_disable = of_property_read_bool(np, "ln8000_charger,tbus-mon-disable");
	info->pdata.tbat_mon_disable = of_property_read_bool(np, "ln8000_charger,tbat-mon-disable");
	info->pdata.tdie_prot_disable = of_property_read_bool(np, "ln8000_charger,tdie-prot-disable");
	info->pdata.tdie_reg_disable = of_property_read_bool(np, "ln8000_charger,tdie-reg-disable");

	/* Match official Xiaomi psyche dual-standalone overrides */
	if (info->dev_role == LN_ROLE_MASTER) {
		info->pdata.tbat_mon_disable = true;
	} else if (info->dev_role == LN_ROLE_SLAVE) {
		info->pdata.vbat_ovp_disable = true;
		info->pdata.tbat_mon_disable = true;
	}
}

static int ln8000_probe(struct i2c_client *client)
{
	struct ln8000_info *info;
	struct power_supply_config psy_cfg = { };
	u32 int_val = 0;
	u8 mask;
	int dev_id, ret;

	dev_id = i2c_smbus_read_byte_data(client, LN8000_REG_DEVICE_ID);
	if (dev_id < 0) {
		dev_err(&client->dev, "failed to probe LN8000 at 0x%02x: %d\n",
			client->addr, dev_id);
		return -ENODEV;
	}
	if (dev_id != LN8000_DEVICE_ID)
		dev_warn(&client->dev, "unexpected LN8000 device id=0x%02x (expected 0x%02x)\n",
			 dev_id, LN8000_DEVICE_ID);

	info = devm_kzalloc(&client->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->dev = &client->dev;
	info->client = client;
	info->dev_role = (enum ln8000_role)(uintptr_t)of_device_get_match_data(&client->dev);

	mutex_init(&info->i2c_lock);
	mutex_init(&info->state_lock);

	info->regmap = devm_regmap_init_i2c(client, &ln8000_regmap_config);
	if (IS_ERR(info->regmap))
		return PTR_ERR(info->regmap);

	i2c_set_clientdata(client, info);
	ln8000_parse_dt(info);

	ln8000_soft_reset(info);
	ln8000_init_device(info);

	/* Mask non-critical interrupts and clear pending INT1 */
	mask = LN8000_MASK_ADC_DONE_INT | LN8000_MASK_TIMER_INT |
	       LN8000_MASK_MODE_INT | LN8000_MASK_REV_CURR_INT;
	if (info->pdata.tdie_prot_disable && info->pdata.tdie_reg_disable)
		mask |= LN8000_MASK_TEMP_INT;
	if (info->pdata.iin_reg_disable && info->pdata.vbat_reg_disable)
		mask |= LN8000_MASK_CHARGE_PHASE_INT;
	if (info->pdata.tbat_mon_disable && info->pdata.tbus_mon_disable)
		mask |= LN8000_MASK_NTC_PROT_INT;
	ln8000_write_reg(info, LN8000_REG_INT1_MSK, mask);
	ln8000_read_reg(info, LN8000_REG_INT1, &int_val);

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
						ln8000_irq_handler,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						ln8000_dev_name[info->dev_role], info);
		if (ret) {
			dev_warn(&client->dev, "IRQ %d request failed (%d), continuing polled\n",
				 client->irq, ret);
		}
	}

	/*
	 * Register with POWER_SUPPLY_TYPE_UNKNOWN so Android healthd does not
	 * misclassify internal DC-DC charge pumps as an AC/MAINS adapter.
	 */
	info->psy_desc.name = ln8000_dev_name[info->dev_role];
	info->psy_desc.type = POWER_SUPPLY_TYPE_UNKNOWN;
	info->psy_desc.properties = ln8000_psy_props;
	info->psy_desc.num_properties = ARRAY_SIZE(ln8000_psy_props);
	info->psy_desc.get_property = ln8000_psy_get_prop;

	psy_cfg.drv_data = info;
	psy_cfg.fwnode = dev_fwnode(&client->dev);
	psy_cfg.attr_grp = ln8000_groups;

	info->psy = devm_power_supply_register(&client->dev, &info->psy_desc, &psy_cfg);
	if (IS_ERR(info->psy))
		return PTR_ERR(info->psy);

	mutex_lock(&ln8000_global_lock);
	if (info->dev_role == LN_ROLE_SLAVE)
		ln8000_slave_dev = info;
	else
		ln8000_master_dev = info;
	mutex_unlock(&ln8000_global_lock);

	dev_info(&client->dev, "%s probed (device_id=0x%02x, irq=%d)\n",
		 ln8000_dev_name[info->dev_role], dev_id, client->irq);
	return 0;
}

static void ln8000_remove(struct i2c_client *client)
{
	struct ln8000_info *info = i2c_get_clientdata(client);

	mutex_lock(&ln8000_global_lock);
	if (ln8000_master_dev == info)
		ln8000_master_dev = NULL;
	if (ln8000_slave_dev == info)
		ln8000_slave_dev = NULL;
	mutex_unlock(&ln8000_global_lock);

	mutex_lock(&info->state_lock);
	ln8000_change_opmode(info, LN8000_OPMODE_STANDBY);
	ln8000_enable_rcp(info, true);
	info->chg_en = false;
	mutex_unlock(&info->state_lock);
}

static void ln8000_shutdown(struct i2c_client *client)
{
	struct ln8000_info *info = i2c_get_clientdata(client);

	if (!info)
		return;
	mutex_lock(&info->state_lock);
	ln8000_change_opmode(info, LN8000_OPMODE_STANDBY);
	ln8000_enable_rcp(info, true);
	info->chg_en = false;
	mutex_unlock(&info->state_lock);
}

static const struct i2c_device_id ln8000_i2c_id[] = {
	{ "ln8000", LN_ROLE_STANDALONE },
	{ "ln8000-master", LN_ROLE_MASTER },
	{ "ln8000-slave", LN_ROLE_SLAVE },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ln8000_i2c_id);

static struct i2c_driver ln8000_driver = {
	.driver = {
		.name = "ln8000_charger",
		.of_match_table = ln8000_of_match,
	},
	.probe = ln8000_probe,
	.remove = ln8000_remove,
	.shutdown = ln8000_shutdown,
	.id_table = ln8000_i2c_id,
};
module_i2c_driver(ln8000_driver);

MODULE_AUTHOR("Antigravity / Xiaomi psyche 6.18 port");
MODULE_DESCRIPTION("Lionsemi LN8000 Dual 2:1 Charge Pump Driver");
MODULE_LICENSE("GPL");
