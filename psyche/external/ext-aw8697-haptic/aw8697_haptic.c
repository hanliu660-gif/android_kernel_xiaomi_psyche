// SPDX-License-Identifier: GPL-2.0-only
/*
 * Linux 6.18 mainline I2C driver for Awinic AW8697 X-axis LRA haptics
 * on Xiaomi 12X (psyche / SM8250-AC, i2c11@5a).
 *
 * Provides:
 *   1. /dev/awinic_haptic — 2 KB hardware RTP FIFO streaming (12/24 kHz 8-bit
 *      signed PCM) driven by gpio129 FF_AE edge IRQ with sub-ms preemption,
 *      live DATDBG gain updates, and boost-voltage control for ColorOS 17
 *      O-Haptics / RichTap HE 1.0 & 2.0 via psyche-vibrator HAL.
 *   2. /sys/class/leds/vibrator (default_trigger = "transient") + gain/f0/vmax
 *      for AOSP / Flyme backward compatibility.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/kstrtox.h>
#include <linux/leds.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

/* Official AW8697 register map (verified against LineageOS Xiaomi SM8250) */
#define AW8697_REG_ID			0x00
#define AW8697_CHIP_ID			0x97
#define AW8697_REG_SYSST		0x01
#define AW8697_REG_SYSINT		0x02
#define AW8697_REG_SYSINTM		0x03
#define AW8697_REG_SYSCTRL		0x04
#define AW8697_REG_GO			0x05
#define AW8697_REG_RTP_DATA		0x06
#define AW8697_REG_WAVSEQ1		0x07
#define AW8697_REG_WAVLOOP1		0x0f
#define AW8697_REG_DBGCTRL		0x20
#define AW8697_REG_BASE_ADDRH		0x21
#define AW8697_REG_BASE_ADDRL		0x22
#define AW8697_REG_FIFO_AEH		0x23
#define AW8697_REG_FIFO_AEL		0x24
#define AW8697_REG_FIFO_AFH		0x25
#define AW8697_REG_FIFO_AFL		0x26
#define AW8697_REG_PWMPRC		0x2d
#define AW8697_REG_PWMDBG		0x2e
#define AW8697_REG_DBGSTAT		0x30
#define AW8697_REG_BSTDBG1		0x31
#define AW8697_REG_BSTDBG2		0x32
#define AW8697_REG_BSTDBG3		0x33
#define AW8697_REG_BSTCFG		0x34
#define AW8697_REG_ANADBG		0x35
#define AW8697_REG_ANACTRL		0x36
#define AW8697_REG_DATDBG		0x39
#define AW8697_REG_BSTDBG4		0x3a
#define AW8697_REG_PRLVL		0x3e
#define AW8697_REG_PRTIME		0x3f
#define AW8697_REG_RAMADDRH		0x40
#define AW8697_REG_RAMADDRL		0x41
#define AW8697_REG_RAMDATA		0x42
#define AW8697_REG_GLB_STATE		0x46
#define AW8697_REG_BST_AUTO		0x47
#define AW8697_REG_CONT_CTRL		0x48
#define AW8697_REG_F_PRE_H		0x49
#define AW8697_REG_F_PRE_L		0x4a
#define AW8697_REG_TD_H			0x4b
#define AW8697_REG_TD_L			0x4c
#define AW8697_REG_TSET			0x4d
#define AW8697_REG_R_SPARE		0x5d
#define AW8697_REG_D2SCFG		0x5e
#define AW8697_REG_DETCTRL		0x5f
#define AW8697_REG_ADCTEST		0x66
#define AW8697_REG_DRV_LVL		0x7b
#define AW8697_REG_DRV_LVL_OV		0x7c

/* SYSST (0x01) / SYSINT (0x02) bits */
#define AW8697_BIT_SYSST_FF_AES		BIT(4)
#define AW8697_BIT_SYSST_FF_AFS		BIT(3)
#define AW8697_BIT_SYSST_DONES		BIT(0)
#define AW8697_BIT_SYSINT_BSTERRI	BIT(7)
#define AW8697_BIT_SYSINT_OVI		BIT(6)
#define AW8697_BIT_SYSINT_UVLI		BIT(5)
#define AW8697_BIT_SYSINT_FF_AEI	BIT(4)
#define AW8697_BIT_SYSINT_FF_AFI	BIT(3)
#define AW8697_BIT_SYSINT_OCDI		BIT(2)
#define AW8697_BIT_SYSINT_OTI		BIT(1)
#define AW8697_BIT_SYSINT_DONEI		BIT(0)
#define AW8697_BIT_SYSINT_FAULT_MASK	(AW8697_BIT_SYSINT_BSTERRI | \
					 AW8697_BIT_SYSINT_OVI | \
					 AW8697_BIT_SYSINT_UVLI | \
					 AW8697_BIT_SYSINT_OCDI | \
					 AW8697_BIT_SYSINT_OTI)

/* SYSINTM (0x03): 0 = enabled, 1 = masked */
#define AW8697_BIT_SYSINTM_FF_AE_MASK	((u8)(~BIT(4)))
#define AW8697_BIT_SYSINTM_FF_AE_OFF	((u8)BIT(4))
#define AW8697_BIT_SYSINTM_FF_AE_EN	0x00
#define AW8697_SYSINTM_ALL_OFF		0xff

/* SYSCTRL (0x04) bitfields */
#define AW8697_BIT_SYSCTRL_WAVDAT_1X	(1U << 6)
#define AW8697_BIT_SYSCTRL_RAMINIT_MASK	((u8)(~BIT(5)))
#define AW8697_BIT_SYSCTRL_RAMINIT_EN	((u8)BIT(5))
#define AW8697_BIT_SYSCTRL_RAMINIT_OFF	0x00
#define AW8697_BIT_SYSCTRL_PLAY_RAM	(0U << 2)
#define AW8697_BIT_SYSCTRL_PLAY_RTP	(1U << 2)
#define AW8697_BIT_SYSCTRL_PLAY_CONT	(2U << 2)
#define AW8697_BIT_SYSCTRL_BOOST_EN	BIT(1)
#define AW8697_BIT_SYSCTRL_STANDBY	BIT(0)

#define AW8697_SYSCTRL_STANDBY		(AW8697_BIT_SYSCTRL_WAVDAT_1X | AW8697_BIT_SYSCTRL_STANDBY)
#define AW8697_SYSCTRL_CONT_ACTIVE	(AW8697_BIT_SYSCTRL_WAVDAT_1X | AW8697_BIT_SYSCTRL_PLAY_CONT | AW8697_BIT_SYSCTRL_BOOST_EN)
#define AW8697_SYSCTRL_RTP_ACTIVE	(AW8697_BIT_SYSCTRL_WAVDAT_1X | AW8697_BIT_SYSCTRL_PLAY_RTP | AW8697_BIT_SYSCTRL_BOOST_EN)

/* DBGCTRL (0x20) */
#define AW8697_BIT_DBGCTRL_INT_MODE_MASK	((u8)(~BIT(2)))
#define AW8697_BIT_DBGCTRL_INT_MODE_EDGE	((u8)BIT(2))

/* PWMPRC (0x2d) */
#define AW8697_BIT_PWMPRC_PRC_MASK	((u8)(~BIT(7)))
#define AW8697_BIT_PWMPRC_PRC_DISABLE	0x00

/* PWMDBG (0x2e) */
#define AW8697_BIT_PWMDBG_PWM_MASK	((u8)(~(3U << 5)))
#define AW8697_BIT_PWMDBG_PWM_12K	(3U << 5)
#define AW8697_BIT_PWMDBG_PWM_24K	(2U << 5)
#define AW8697_BIT_PWMDBG_PWM_48K	(0U << 5)

/* ANADBG (0x35): H-bridge over-current threshold */
#define AW8697_BIT_ANADBG_IOC_MASK	((u8)(~(3U << 2)))
#define AW8697_BIT_ANADBG_IOC_4P65A	(3U << 2)

/* BSTDBG4 (0x3a): boost voltage bits [5:1] */
#define AW8697_BIT_BSTDBG4_BSTVOL_MASK	((u8)(~(0x1fU << 1)))
#define AW8697_MAX_BST_VOL		0x1fU

/* PRLVL (0x3e) */
#define AW8697_BIT_PRLVL_PR_MASK	((u8)(~BIT(7)))
#define AW8697_BIT_PRLVL_PR_DISABLE	0x00

/* BST_AUTO (0x47) */
#define AW8697_BIT_BST_AUTO_SW_MASK	((u8)(~BIT(2)))
#define AW8697_BIT_BST_AUTO_MANUAL	0x00

/* DETCTRL (0x5f) */
#define AW8697_BIT_DETCTRL_PROTECT_MASK		((u8)(~BIT(5)))
#define AW8697_BIT_DETCTRL_PROTECT_NO_ACTION	((u8)BIT(5))
#define AW8697_BIT_DETCTRL_DIAG_GO_MASK		((u8)(~BIT(0)))
#define AW8697_BIT_DETCTRL_DIAG_GO_ENABLE	((u8)BIT(0))

/* CONT_CTRL (0x48): open-loop sine + auto-brake */
#define AW8697_CONT_CTRL_DEFAULT	0x10

/* Default 2 KB RTP FIFO layout inside AW8697 SRAM */
#define AW8697_RTP_BASE_ADDR		0x0800U
#define AW8697_RTP_I2C_CHUNK		256U
#define AW8697_RTP_REFILL_CHUNK		512U
#define AW8697_RTP_MAX_WRITE		(512U * 1024U)

/* Userspace ioctl contract for /dev/awinic_haptic */
#define AW_HAPTIC_IOC_MAGIC		'A'
#define AW_IOC_STOP			_IO(AW_HAPTIC_IOC_MAGIC, 1)
#define AW_IOC_SET_GAIN			_IOW(AW_HAPTIC_IOC_MAGIC, 2, __u32)
#define AW_IOC_GET_F0			_IOR(AW_HAPTIC_IOC_MAGIC, 3, __u32)
#define AW_IOC_SET_F0			_IOW(AW_HAPTIC_IOC_MAGIC, 4, __u32)
#define AW_IOC_SET_RATE			_IOW(AW_HAPTIC_IOC_MAGIC, 5, __u32)
#define AW_IOC_SET_BST_VOL		_IOW(AW_HAPTIC_IOC_MAGIC, 6, __u32)

struct aw8697_dev {
	struct i2c_client *client;
	struct led_classdev cdev;
	struct miscdevice miscdev;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *irq_gpio;
	int irq;

	struct mutex lock;	/* protects I2C registers and chip state */
	struct mutex rtp_lock;	/* serializes /dev/awinic_haptic RTP streams */
	wait_queue_head_t rtp_wq;
	atomic_t rtp_cancel;
	atomic_t fifo_ae_event;
	atomic_t rtp_active;

	u32 f0_pre;
	u32 cont_drv_lvl;
	u32 cont_drv_lvl_ov;
	u32 cont_td;
	u32 gain;		/* 0x00..0x80 (0x80 = 100%) */
	u32 vmax;		/* 800..2400 mV (ColorOS informational/scaling) */
	u32 bst_vol_rtp;	/* 0x00..0x1f (DT default 0x10 = 8.0V) */
	u32 bst_vol_default;	/* 0x00..0x1f (DT default 0x0c) */
	u32 tset;
	u32 r_spare;
	u8 bstdbg[3];
	u32 rtp_rate;		/* 12000 or 24000 Hz */
	u32 fifo_size;		/* 0x0800 = 2048 B */

	u8 i2c_tx_buf[AW8697_RTP_I2C_CHUNK + 1];
};

static int aw8697_write(struct aw8697_dev *aw, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(aw->client, reg, val);
}

static int aw8697_read(struct aw8697_dev *aw, u8 reg, u8 *val)
{
	int ret = i2c_smbus_read_byte_data(aw->client, reg);

	if (ret < 0)
		return ret;
	*val = (u8)ret;
	return 0;
}

static int aw8697_write_bits(struct aw8697_dev *aw, u8 reg, u8 mask, u8 val)
{
	u8 cur = 0;
	int ret;

	ret = aw8697_read(aw, reg, &cur);
	if (ret < 0)
		return ret;
	cur = (cur & mask) | val;
	return aw8697_write(aw, reg, cur);
}

static int aw8697_i2c_writes_locked(struct aw8697_dev *aw, u8 reg,
				    const u8 *buf, size_t len)
{
	size_t off = 0;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off, AW8697_RTP_I2C_CHUNK);
		int ret;

		aw->i2c_tx_buf[0] = reg;
		memcpy(&aw->i2c_tx_buf[1], buf + off, chunk);
		ret = i2c_master_send(aw->client, aw->i2c_tx_buf, chunk + 1);
		if (ret < 0)
			return ret;
		off += chunk;
	}
	return 0;
}

static void aw8697_hw_reset(struct aw8697_dev *aw)
{
	if (!aw->reset_gpio)
		return;
	gpiod_set_value_cansleep(aw->reset_gpio, 0);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(aw->reset_gpio, 1);
	usleep_range(3500, 4000);
}

static void aw8697_set_rtp_aei_locked(struct aw8697_dev *aw, bool enable)
{
	aw8697_write_bits(aw, AW8697_REG_SYSINTM,
			  AW8697_BIT_SYSINTM_FF_AE_MASK,
			  enable ? AW8697_BIT_SYSINTM_FF_AE_EN
				 : AW8697_BIT_SYSINTM_FF_AE_OFF);
}

static void aw8697_set_bst_vol_locked(struct aw8697_dev *aw, u32 bst_vol)
{
	if (bst_vol > AW8697_MAX_BST_VOL)
		bst_vol = AW8697_MAX_BST_VOL;
	aw8697_write_bits(aw, AW8697_REG_BSTDBG4,
			  AW8697_BIT_BSTDBG4_BSTVOL_MASK,
			  (u8)(bst_vol << 1));
}

static void aw8697_set_pwm_locked(struct aw8697_dev *aw, u32 rate)
{
	u8 mode = (rate >= 24000U) ? AW8697_BIT_PWMDBG_PWM_24K
				   : AW8697_BIT_PWMDBG_PWM_12K;
	aw8697_write_bits(aw, AW8697_REG_PWMDBG, AW8697_BIT_PWMDBG_PWM_MASK, mode);
}

static void aw8697_config_fifo_locked(struct aw8697_dev *aw)
{
	u32 base = aw->fifo_size;
	u32 ae = base >> 2;		/* 512 B almost-empty threshold */
	u32 af = base - (base >> 2);	/* 1536 B almost-full threshold */

	aw8697_write_bits(aw, AW8697_REG_SYSCTRL,
			  AW8697_BIT_SYSCTRL_RAMINIT_MASK,
			  AW8697_BIT_SYSCTRL_RAMINIT_EN);

	aw8697_write(aw, AW8697_REG_BASE_ADDRH, (u8)((base >> 8) & 0xff));
	aw8697_write(aw, AW8697_REG_BASE_ADDRL, (u8)(base & 0xff));
	aw8697_write(aw, AW8697_REG_FIFO_AEH, (u8)((ae >> 8) & 0xff));
	aw8697_write(aw, AW8697_REG_FIFO_AEL, (u8)(ae & 0xff));
	aw8697_write(aw, AW8697_REG_FIFO_AFH, (u8)((af >> 8) & 0xff));
	aw8697_write(aw, AW8697_REG_FIFO_AFL, (u8)(af & 0xff));

	aw8697_write_bits(aw, AW8697_REG_SYSCTRL,
			  AW8697_BIT_SYSCTRL_RAMINIT_MASK,
			  AW8697_BIT_SYSCTRL_RAMINIT_OFF);
}

static void aw8697_offset_calibration_locked(struct aw8697_dev *aw)
{
	unsigned int cnt = 2000;
	u8 reg_val = 0;

	aw8697_write_bits(aw, AW8697_REG_SYSCTRL,
			  AW8697_BIT_SYSCTRL_RAMINIT_MASK,
			  AW8697_BIT_SYSCTRL_RAMINIT_EN);
	aw8697_write_bits(aw, AW8697_REG_DETCTRL,
			  AW8697_BIT_DETCTRL_DIAG_GO_MASK,
			  AW8697_BIT_DETCTRL_DIAG_GO_ENABLE);
	while (cnt--) {
		if (aw8697_read(aw, AW8697_REG_DETCTRL, &reg_val) < 0)
			break;
		if ((reg_val & AW8697_BIT_DETCTRL_DIAG_GO_ENABLE) == 0)
			break;
	}
	if (cnt == 0)
		dev_warn(&aw->client->dev, "offset calibration timed out\n");

	aw8697_write_bits(aw, AW8697_REG_SYSCTRL,
			  AW8697_BIT_SYSCTRL_RAMINIT_MASK,
			  AW8697_BIT_SYSCTRL_RAMINIT_OFF);
}

static void aw8697_init_hw_locked(struct aw8697_dev *aw)
{
	u8 dummy = 0;

	/* Mask all interrupts and switch INT pin to edge-triggered mode */
	aw8697_write(aw, AW8697_REG_SYSINTM, AW8697_SYSINTM_ALL_OFF);
	aw8697_read(aw, AW8697_REG_SYSINT, &dummy);
	aw8697_write_bits(aw, AW8697_REG_DBGCTRL,
			  AW8697_BIT_DBGCTRL_INT_MODE_MASK,
			  AW8697_BIT_DBGCTRL_INT_MODE_EDGE);

	/*
	 * Match stock Xiaomi psyche AW8697 init sequence:
	 *   1. Disable PWM/waveform motor protection so sustained RTP drives
	 *      do not trip reset-default 50% PRLVL/PWMPRC shutdown-restart loops.
	 *   2. Raise H-bridge OCP threshold (ANADBG) to 4.65A so it sits safely
	 *      above the 4.0A boost peak current limit (BSTCFG=0x07).
	 */
	aw8697_write_bits(aw, AW8697_REG_DETCTRL,
			  AW8697_BIT_DETCTRL_PROTECT_MASK,
			  AW8697_BIT_DETCTRL_PROTECT_NO_ACTION);
	aw8697_write_bits(aw, AW8697_REG_PWMPRC,
			  AW8697_BIT_PWMPRC_PRC_MASK,
			  AW8697_BIT_PWMPRC_PRC_DISABLE);
	aw8697_write_bits(aw, AW8697_REG_PRLVL,
			  AW8697_BIT_PRLVL_PR_MASK,
			  AW8697_BIT_PRLVL_PR_DISABLE);

	aw8697_write(aw, AW8697_REG_BSTDBG1, aw->bstdbg[0]);
	aw8697_write(aw, AW8697_REG_BSTDBG2, aw->bstdbg[1]);
	aw8697_write(aw, AW8697_REG_BSTDBG3, aw->bstdbg[2]);
	aw8697_write(aw, AW8697_REG_BSTCFG, 0x07); /* 4.0A boost peak current limit */
	aw8697_write_bits(aw, AW8697_REG_ANADBG,
			  AW8697_BIT_ANADBG_IOC_MASK,
			  AW8697_BIT_ANADBG_IOC_4P65A);
	aw8697_set_bst_vol_locked(aw, aw->bst_vol_rtp);
	aw8697_write_bits(aw, AW8697_REG_BST_AUTO,
			  AW8697_BIT_BST_AUTO_SW_MASK,
			  AW8697_BIT_BST_AUTO_MANUAL);

	/* Real AW8697 addresses: TSET=0x4d, R_SPARE=0x5d, D2SCFG=0x5e, DETCTRL=0x5f */
	aw8697_write(aw, AW8697_REG_TSET, (u8)aw->tset);
	aw8697_write(aw, AW8697_REG_R_SPARE, (u8)aw->r_spare);
	aw8697_write(aw, AW8697_REG_D2SCFG, 0x3c);
	aw8697_write(aw, AW8697_REG_DETCTRL, 0x20);

	/* Calibrate internal analog offset before enabling RTP playback */
	aw8697_offset_calibration_locked(aw);

	/* Program 2 KB hardware RTP FIFO thresholds */
	aw8697_config_fifo_locked(aw);
	aw8697_set_pwm_locked(aw, aw->rtp_rate);
}

static void aw8697_stop_locked(struct aw8697_dev *aw)
{
	u8 glb = 0;
	int i;

	aw8697_set_rtp_aei_locked(aw, false);
	aw8697_write(aw, AW8697_REG_GO, 0x00);
	for (i = 0; i < 10; i++) {
		if (aw8697_read(aw, AW8697_REG_GLB_STATE, &glb) == 0 &&
		    (glb & 0x0f) == 0x00)
			break;
		usleep_range(1000, 1500);
	}
	aw8697_write(aw, AW8697_REG_SYSCTRL, AW8697_SYSCTRL_STANDBY);
}

static void aw8697_start_cont_locked(struct aw8697_dev *aw,
				     enum led_brightness level)
{
	u32 f0_reg, scaled;
	u8 drv;

	/* f0_reg = 240000 / f0_pre (f0_pre in 0.1 Hz units -> 1700 = 170.0 Hz) */
	f0_reg = aw->f0_pre ? (2400000U / aw->f0_pre) : 1412U;
	scaled = (aw->cont_drv_lvl * (u32)level * aw->gain) / (255U * 128U);
	drv = (u8)clamp_t(u32, scaled, 12U, 125U);

	aw8697_stop_locked(aw);
	aw8697_set_bst_vol_locked(aw, aw->bst_vol_default);
	aw8697_write(aw, AW8697_REG_CONT_CTRL, AW8697_CONT_CTRL_DEFAULT);
	aw8697_write(aw, AW8697_REG_F_PRE_H, (f0_reg >> 8) & 0xff);
	aw8697_write(aw, AW8697_REG_F_PRE_L, f0_reg & 0xff);
	aw8697_write(aw, AW8697_REG_TD_H, (aw->cont_td >> 8) & 0xff);
	aw8697_write(aw, AW8697_REG_TD_L, aw->cont_td & 0xff);
	aw8697_write(aw, AW8697_REG_DRV_LVL, drv);
	aw8697_write(aw, AW8697_REG_DRV_LVL_OV,
		     (u8)clamp_t(u32, aw->cont_drv_lvl_ov, 48U, 125U));
	aw8697_write(aw, AW8697_REG_DATDBG, (u8)clamp_t(u32, aw->gain, 8U, 128U));
	aw8697_write(aw, AW8697_REG_SYSCTRL, AW8697_SYSCTRL_CONT_ACTIVE);
	aw8697_write(aw, AW8697_REG_GO, 0x01);
}

static irqreturn_t aw8697_irq_thread(int irq, void *data)
{
	struct aw8697_dev *aw = data;
	u8 sysint = 0;

	if (aw8697_read(aw, AW8697_REG_SYSINT, &sysint) < 0)
		return IRQ_HANDLED;

	if (sysint & AW8697_BIT_SYSINT_FAULT_MASK)
		dev_warn_ratelimited(&aw->client->dev,
				     "hw fault interrupt sysint=0x%02x\n",
				     sysint);

	if (sysint & (AW8697_BIT_SYSINT_FF_AEI | AW8697_BIT_SYSINT_DONEI)) {
		atomic_set(&aw->fifo_ae_event, 1);
		wake_up_interruptible(&aw->rtp_wq);
	}
	return IRQ_HANDLED;
}

static int aw8697_brightness_set(struct led_classdev *cdev,
				 enum led_brightness level)
{
	struct aw8697_dev *aw = container_of(cdev, struct aw8697_dev, cdev);

	/* Cancel any active RTP stream when legacy LED path is triggered */
	if (atomic_read(&aw->rtp_active)) {
		atomic_set(&aw->rtp_cancel, 1);
		wake_up_interruptible(&aw->rtp_wq);
	}

	mutex_lock(&aw->lock);
	if (level == LED_OFF)
		aw8697_stop_locked(aw);
	else
		aw8697_start_cont_locked(aw, level);
	mutex_unlock(&aw->lock);
	return 0;
}

/* ==================== /dev/awinic_haptic file ops ==================== */

static int aw8697_fops_open(struct inode *inode, struct file *file)
{
	struct aw8697_dev *aw = container_of(file->private_data,
					     struct aw8697_dev, miscdev);
	file->private_data = aw;
	return 0;
}

static ssize_t aw8697_fops_write(struct file *file, const char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct aw8697_dev *aw = file->private_data;
	u8 *kbuf;
	size_t pos = 0;
	size_t init_len;
	u8 sysst = 0, dummy = 0, glb = 0;
	int ret = 0;
	int drain_loops;

	if (!count)
		return 0;
	if (count > AW8697_RTP_MAX_WRITE)
		count = AW8697_RTP_MAX_WRITE;

	kbuf = kvmalloc(count, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	if (copy_from_user(kbuf, ubuf, count)) {
		kvfree(kbuf);
		return -EFAULT;
	}

	/* Preempt any previous RTP stream immediately before taking rtp_lock */
	atomic_set(&aw->rtp_cancel, 1);
	wake_up_interruptible(&aw->rtp_wq);

	if (mutex_lock_interruptible(&aw->rtp_lock)) {
		kvfree(kbuf);
		return -ERESTARTSYS;
	}

	atomic_set(&aw->rtp_cancel, 0);
	atomic_set(&aw->fifo_ae_event, 0);
	atomic_set(&aw->rtp_active, 1);

	/* 1. Arm chip in RTP mode and start GO before filling RTP FIFO */
	mutex_lock(&aw->lock);
	aw8697_stop_locked(aw);
	aw8697_set_bst_vol_locked(aw, aw->bst_vol_rtp);
	aw8697_set_pwm_locked(aw, aw->rtp_rate);
	aw8697_write(aw, AW8697_REG_DATDBG, (u8)clamp_t(u32, aw->gain, 0U, 128U));
	aw8697_read(aw, AW8697_REG_SYSINT, &dummy);
	aw8697_write(aw, AW8697_REG_SYSCTRL, AW8697_SYSCTRL_RTP_ACTIVE);
	aw8697_write(aw, AW8697_REG_GO, 0x01);
	mutex_unlock(&aw->lock);

	usleep_range(2000, 2500);

	/* 2. Fill initial FIFO burst (up to 2 KB base_addr) */
	mutex_lock(&aw->lock);
	if (!atomic_read(&aw->rtp_cancel)) {
		init_len = min_t(size_t, count, aw->fifo_size);
		ret = aw8697_i2c_writes_locked(aw, AW8697_REG_RTP_DATA,
					       kbuf, init_len);
		if (ret == 0)
			pos = init_len;
		if (ret == 0 && pos < count) {
			/* Clear stale FF_AEI latched during initial 2ms arming before unmasking */
			aw8697_read(aw, AW8697_REG_SYSINT, &dummy);
			atomic_set(&aw->fifo_ae_event, 0);
			aw8697_set_rtp_aei_locked(aw, true);
		}
	}
	mutex_unlock(&aw->lock);

	/* 3. Stream remaining PCM chunks on FF_AE IRQ (with 20 ms safety timeout) */
	while (ret == 0 && pos < count && !atomic_read(&aw->rtp_cancel)) {
		long wret = wait_event_interruptible_timeout(
			aw->rtp_wq,
			atomic_xchg(&aw->fifo_ae_event, 0) != 0 ||
			atomic_read(&aw->rtp_cancel) != 0,
			msecs_to_jiffies(20));

		if (wret < 0) {
			ret = -ERESTARTSYS;
			break;
		}
		if (atomic_read(&aw->rtp_cancel))
			break;

		mutex_lock(&aw->lock);
		while (pos < count && !atomic_read(&aw->rtp_cancel)) {
			if (aw8697_read(aw, AW8697_REG_SYSST, &sysst) < 0) {
				ret = -EIO;
				break;
			}
			if (sysst & AW8697_BIT_SYSST_FF_AFS)
				break;

			init_len = min_t(size_t, count - pos,
					 AW8697_RTP_REFILL_CHUNK);
			ret = aw8697_i2c_writes_locked(aw, AW8697_REG_RTP_DATA,
						       kbuf + pos, init_len);
			if (ret < 0)
				break;
			pos += init_len;
		}
		mutex_unlock(&aw->lock);
	}

	/* 4. Mask FF_AEI and wait cleanly for remaining FIFO samples to drain */
	mutex_lock(&aw->lock);
	aw8697_set_rtp_aei_locked(aw, false);
	mutex_unlock(&aw->lock);

	if (ret == 0 && !atomic_read(&aw->rtp_cancel)) {
		/* At 12 kHz, full 2 KB FIFO drains in <= 171 ms; poll at 4 ms */
		drain_loops = (aw->rtp_rate >= 24000U) ? 35 : 55;
		while (drain_loops-- > 0 && !atomic_read(&aw->rtp_cancel)) {
			mutex_lock(&aw->lock);
			if (aw8697_read(aw, AW8697_REG_GLB_STATE, &glb) == 0 &&
			    (glb & 0x0f) == 0x00) {
				mutex_unlock(&aw->lock);
				break;
			}
			mutex_unlock(&aw->lock);
			if (wait_event_interruptible_timeout(
				    aw->rtp_wq,
				    atomic_read(&aw->rtp_cancel) != 0,
				    msecs_to_jiffies(4)) < 0)
				break;
		}
	}

	mutex_lock(&aw->lock);
	aw8697_stop_locked(aw);
	mutex_unlock(&aw->lock);

	atomic_set(&aw->rtp_active, 0);
	mutex_unlock(&aw->rtp_lock);
	kvfree(kbuf);

	return (ret < 0) ? ret : (ssize_t)pos;
}

static long aw8697_fops_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	struct aw8697_dev *aw = file->private_data;
	u32 val;

	switch (cmd) {
	case AW_IOC_STOP:
		atomic_set(&aw->rtp_cancel, 1);
		wake_up_interruptible(&aw->rtp_wq);
		mutex_lock(&aw->lock);
		aw8697_stop_locked(aw);
		mutex_unlock(&aw->lock);
		return 0;

	case AW_IOC_SET_GAIN:
		if (copy_from_user(&val, (void __user *)arg, sizeof(val)))
			return -EFAULT;
		mutex_lock(&aw->lock);
		aw->gain = clamp_t(u32, val, 0U, 128U);
		/* Live DATDBG update scales active RTP playback immediately */
		aw8697_write(aw, AW8697_REG_DATDBG, (u8)aw->gain);
		mutex_unlock(&aw->lock);
		return 0;

	case AW_IOC_GET_F0:
		mutex_lock(&aw->lock);
		val = aw->f0_pre;
		mutex_unlock(&aw->lock);
		if (copy_to_user((void __user *)arg, &val, sizeof(val)))
			return -EFAULT;
		return 0;

	case AW_IOC_SET_F0:
		if (copy_from_user(&val, (void __user *)arg, sizeof(val)))
			return -EFAULT;
		mutex_lock(&aw->lock);
		aw->f0_pre = clamp_t(u32, val, 1200U, 2500U);
		mutex_unlock(&aw->lock);
		return 0;

	case AW_IOC_SET_RATE:
		if (copy_from_user(&val, (void __user *)arg, sizeof(val)))
			return -EFAULT;
		mutex_lock(&aw->lock);
		aw->rtp_rate = (val >= 24000U) ? 24000U : 12000U;
		aw8697_set_pwm_locked(aw, aw->rtp_rate);
		mutex_unlock(&aw->lock);
		return 0;

	case AW_IOC_SET_BST_VOL:
		if (copy_from_user(&val, (void __user *)arg, sizeof(val)))
			return -EFAULT;
		mutex_lock(&aw->lock);
		aw->bst_vol_rtp = clamp_t(u32, val, 0x04U, AW8697_MAX_BST_VOL);
		aw8697_set_bst_vol_locked(aw, aw->bst_vol_rtp);
		mutex_unlock(&aw->lock);
		return 0;

	default:
		return -ENOTTY;
	}
}

static const struct file_operations aw8697_fops = {
	.owner = THIS_MODULE,
	.open = aw8697_fops_open,
	.write = aw8697_fops_write,
	.unlocked_ioctl = aw8697_fops_ioctl,
	.compat_ioctl = aw8697_fops_ioctl,
};

/* ==================== /sys/class/leds/vibrator attrs ==================== */

static ssize_t gain_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw8697_dev *aw = container_of(cdev, struct aw8697_dev, cdev);
	u32 val;

	mutex_lock(&aw->lock);
	val = aw->gain;
	mutex_unlock(&aw->lock);
	return sysfs_emit(buf, "0x%02x\n", val);
}

static ssize_t gain_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw8697_dev *aw = container_of(cdev, struct aw8697_dev, cdev);
	u32 val;

	if (kstrtou32(buf, 0, &val))
		return -EINVAL;

	mutex_lock(&aw->lock);
	aw->gain = clamp_t(u32, val, 0U, 128U);
	aw8697_write(aw, AW8697_REG_DATDBG, (u8)aw->gain);
	mutex_unlock(&aw->lock);
	return count;
}
static DEVICE_ATTR_RW(gain);

static ssize_t f0_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw8697_dev *aw = container_of(cdev, struct aw8697_dev, cdev);
	u32 val;

	mutex_lock(&aw->lock);
	val = aw->f0_pre;
	mutex_unlock(&aw->lock);
	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t f0_store(struct device *dev, struct device_attribute *attr,
			const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw8697_dev *aw = container_of(cdev, struct aw8697_dev, cdev);
	u32 val;

	if (kstrtou32(buf, 0, &val))
		return -EINVAL;

	mutex_lock(&aw->lock);
	aw->f0_pre = clamp_t(u32, val, 1200U, 2500U);
	mutex_unlock(&aw->lock);
	return count;
}
static DEVICE_ATTR_RW(f0);

static ssize_t vmax_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw8697_dev *aw = container_of(cdev, struct aw8697_dev, cdev);
	u32 val;

	mutex_lock(&aw->lock);
	val = aw->vmax;
	mutex_unlock(&aw->lock);
	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t vmax_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw8697_dev *aw = container_of(cdev, struct aw8697_dev, cdev);
	u32 val;

	if (kstrtou32(buf, 0, &val))
		return -EINVAL;

	mutex_lock(&aw->lock);
	aw->vmax = clamp_t(u32, val, 600U, 2600U);
	mutex_unlock(&aw->lock);
	return count;
}
static DEVICE_ATTR_RW(vmax);

static struct attribute *aw8697_led_attrs[] = {
	&dev_attr_gain.attr,
	&dev_attr_f0.attr,
	&dev_attr_vmax.attr,
	NULL,
};
ATTRIBUTE_GROUPS(aw8697_led);

static void aw8697_misc_deregister_action(void *data)
{
	struct miscdevice *mdev = data;

	misc_deregister(mdev);
}

static int aw8697_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw8697_dev *aw;
	u32 dt_bstdbg[6] = { 0x30, 0xeb, 0xd4, 0, 0, 0 };
	u8 chipid = 0;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	aw->client = client;
	mutex_init(&aw->lock);
	mutex_init(&aw->rtp_lock);
	init_waitqueue_head(&aw->rtp_wq);
	atomic_set(&aw->rtp_cancel, 0);
	atomic_set(&aw->fifo_ae_event, 0);
	atomic_set(&aw->rtp_active, 0);
	i2c_set_clientdata(client, aw);

	/* Psyche stock defaults (overridden by DT if present) */
	aw->f0_pre = 1700;
	aw->cont_drv_lvl = 96;
	aw->cont_drv_lvl_ov = 110;
	aw->cont_td = 0x009a;
	aw->gain = 128;
	aw->vmax = 2000;
	aw->bst_vol_default = 0x0c;
	aw->bst_vol_rtp = 0x10; /* 8.0V boost */
	aw->tset = 0x12;
	aw->r_spare = 0x68;
	aw->rtp_rate = 12000;
	aw->fifo_size = AW8697_RTP_BASE_ADDR;

	of_property_read_u32(dev->of_node, "vib_f0_pre", &aw->f0_pre);
	of_property_read_u32(dev->of_node, "vib_cont_drv_lev", &aw->cont_drv_lvl);
	of_property_read_u32(dev->of_node, "vib_cont_drv_lvl_ov", &aw->cont_drv_lvl_ov);
	of_property_read_u32(dev->of_node, "vib_cont_td", &aw->cont_td);
	of_property_read_u32(dev->of_node, "vib_bst_vol_default", &aw->bst_vol_default);
	of_property_read_u32(dev->of_node, "vib_bst_vol_rtp", &aw->bst_vol_rtp);
	of_property_read_u32(dev->of_node, "vib_tset", &aw->tset);
	of_property_read_u32(dev->of_node, "vib_r_spare", &aw->r_spare);
	of_property_read_u32_array(dev->of_node, "vib_bstdbg", dt_bstdbg, 3);
	aw->bstdbg[0] = (u8)dt_bstdbg[0];
	aw->bstdbg[1] = (u8)dt_bstdbg[1];
	aw->bstdbg[2] = (u8)dt_bstdbg[2];

	aw->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(aw->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(aw->reset_gpio),
				     "failed to get reset-gpio\n");

	aw->irq_gpio = devm_gpiod_get_optional(dev, "irq", GPIOD_IN);
	if (IS_ERR(aw->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(aw->irq_gpio),
				     "failed to get irq-gpio\n");

	aw8697_hw_reset(aw);

	ret = aw8697_read(aw, AW8697_REG_ID, &chipid);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read AW8697 chip ID\n");

	mutex_lock(&aw->lock);
	aw8697_init_hw_locked(aw);
	aw8697_stop_locked(aw);
	mutex_unlock(&aw->lock);

	aw->irq = -1;
	if (aw->irq_gpio) {
		int irq = gpiod_to_irq(aw->irq_gpio);

		if (irq > 0) {
			ret = devm_request_threaded_irq(
				dev, irq, NULL, aw8697_irq_thread,
				IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
				"aw8697_haptic", aw);
			if (ret)
				dev_warn(dev, "failed to request IRQ %d (%d); using polling fallback\n",
					 irq, ret);
			else
				aw->irq = irq;
		}
	}

	aw->miscdev.minor = MISC_DYNAMIC_MINOR;
	aw->miscdev.name = "awinic_haptic";
	aw->miscdev.fops = &aw8697_fops;
	ret = misc_register(&aw->miscdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register /dev/awinic_haptic\n");

	ret = devm_add_action_or_reset(dev, aw8697_misc_deregister_action,
				       &aw->miscdev);
	if (ret)
		return ret;

	aw->cdev.name = "vibrator";
	aw->cdev.max_brightness = 255;
	aw->cdev.default_trigger = "transient";
	aw->cdev.groups = aw8697_led_groups;
	aw->cdev.brightness_set_blocking = aw8697_brightness_set;

	ret = devm_led_classdev_register(dev, &aw->cdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register vibrator LED\n");

	dev_info(dev, "AW8697 haptic ready (chip_id=%#x, f0=%u, bst_rtp=%#x, irq=%d, /dev/awinic_haptic)\n",
		 chipid, aw->f0_pre, aw->bst_vol_rtp, aw->irq);
	return 0;
}

static void aw8697_remove(struct i2c_client *client)
{
	struct aw8697_dev *aw = i2c_get_clientdata(client);

	atomic_set(&aw->rtp_cancel, 1);
	wake_up_interruptible(&aw->rtp_wq);
	mutex_lock(&aw->lock);
	aw8697_stop_locked(aw);
	mutex_unlock(&aw->lock);
}

static const struct of_device_id aw8697_of_match[] = {
	{ .compatible = "awinic,aw8697_haptic" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, aw8697_of_match);

static const struct i2c_device_id aw8697_id[] = {
	{ "aw8697_haptic", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, aw8697_id);

static struct i2c_driver aw8697_driver = {
	.driver = {
		.name = "aw8697_haptic",
		.of_match_table = aw8697_of_match,
	},
	.probe = aw8697_probe,
	.remove = aw8697_remove,
	.id_table = aw8697_id,
};
module_i2c_driver(aw8697_driver);

MODULE_AUTHOR("Color17 Psyche Mainline Port");
MODULE_DESCRIPTION("Awinic AW8697 LRA Haptics + 2KB RTP FIFO driver for Xiaomi 12X (psyche)");
MODULE_LICENSE("GPL");
