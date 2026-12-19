// SPDX-License-Identifier: GPL-2.0-only
/*
 * me173x-cpu-routines - CPU routines cooperating with the hardware
 * exactly as the stock Android kernel does (mt_idle / mt_spm_sleep
 * / mt_mci / mt_dcm), built into the kernel.
 *
 * Contains the CPU-idle path: one DPIDLE-standby cpuidle state
 * implementing the stock per-entry ritual - PCM reset/init, fetch
 * stock DPIDLE PCM firmware, UART sleep request, PCM register and
 * event-vector init, power control, wakeup-event programming
 * (TIMER_EN on, wake sources unmasked, ISR unmasked), PCM kick -
 * then PERI DCM disable + MCI snoop sleep + WFI, then snoop/DCM
 * restore, wake-status read and the full stock
 * clean_after_wakeup.  Without this per-entry hand-over the SPM
 * power FSM free-runs its timer and gates the cluster blindly
 * ~330 s after boot (every reactive variant died there; handler
 * cannot run with the CPU domain off).  UART-ACK failure aborts
 * the entry like stock WR_UART_BUSY.  Concurrent CPUs: ritual
 * spinlock, losers take plain WFI.  cpu_power_down(DORMANT) and
 * GIC->CIRQ cloning are not done (standby keeps domains powered).
 * Future CPU routines (hotplug assists, local timer quirks) go
 * here too, mirroring stock behaviour.
 */
#include <linux/cpuidle.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched/clock.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/spinlock.h>
#include <linux/threads.h>
#include <linux/workqueue.h>
#include <asm/barrier.h>
#include <asm/memory.h>
#include <asm/smp.h>
#include <asm/smp_plat.h>

/* ---- Secondary CPU bring-up (stock MT6589-family register path) ----
 * All 4 cores must come up: mainline platsmp has no mt8125 entry,
 * so every boot so far ran on CPU0 only (CPU1-3: failed to boot
 * -22).  SMP hooks are early initcall ops, not platform probe, so
 * they live here as CPU_METHOD_OF_DECLARE in the same built-in
 * routines file.  Register block/keys are the mt6589-family values
 * used by stock/mainline platsmp for this silicon generation.
 */
#define ME173X_SMP_BASE		0x10002000
#define ME173X_SMP_JUMP_REG	0x34
static const u32 me173x_smp_keys[3] = { 0x534c4131, 0x4c415332, 0x41534c33 };
static const u32 me173x_smp_regs[3] = { 0x38, 0x3c, 0x40 };
static void __iomem *me173x_smp_base;

static void __init me173x_smp_prepare_cpus(unsigned int max_cpus)
{
	me173x_smp_base = ioremap(ME173X_SMP_BASE, SZ_4K);
	if (!me173x_smp_base)
		return;
	writel_relaxed(__pa_symbol(secondary_startup_arm),
		       me173x_smp_base + ME173X_SMP_JUMP_REG);
}

static int me173x_smp_boot_secondary(unsigned int cpu,
				     struct task_struct *idle)
{
	if (!me173x_smp_base || cpu < 1 || cpu > 3)
		return -EINVAL;
	writel_relaxed(me173x_smp_keys[cpu - 1],
		       me173x_smp_base + me173x_smp_regs[cpu - 1]);
	arch_send_wakeup_ipi_mask(cpumask_of(cpu));
	return 0;
}

static const struct smp_operations me173x_smp_ops __initconst = {
	.smp_prepare_cpus = me173x_smp_prepare_cpus,
	.smp_boot_secondary = me173x_smp_boot_secondary,
};
CPU_METHOD_OF_DECLARE(me173x_cpu_smp, "me173x,cpu-smp", &me173x_smp_ops);

#define SPM_BASE_OFF		0x10006000
#define SPM_PCM_CON0		0x310
#define SPM_PCM_CON1		0x314
#define SPM_PCM_IM_PTR		0x318
#define SPM_PCM_IM_LEN		0x31c
#define SPM_PCM_REG_DATA_INI	0x320
#define SPM_PCM_EVENT_VECTOR0	0x340
#define SPM_PCM_EVENT_VECTOR1	0x344
#define SPM_PCM_EVENT_VECTOR2	0x348
#define SPM_PCM_EVENT_VECTOR3	0x34c
#define SPM_PCM_MAS_PAUSE_MASK	0x354
#define SPM_PCM_PWR_IO_EN		0x358
#define SPM_PCM_TIMER_VAL	0x35c
#define SPM_PCM_TIMER_OUT	0x360
#define SPM_PCM_EVENT_REG_STA	0x3c0
#define SPM_PCM_FSM_STA		0x3c4
#define SPM_PCM_REG13_DATA	0x3b4
#define SPM_CLK_CON		0x400
#define SPM_APMCU_PWRCTL	0x600
#define SPM_AP_STANBY_CON	0x608
#define SPM_SLEEP_WAKEUP_EVENT_MASK	0x810
#define SPM_SLEEP_CPU_WAKEUP_EVENT	0x814
#define SPM_SLEEP_ISR_MASK		0x900
#define SPM_SLEEP_ISR_STATUS		0x904
#define SPM_SLEEP_ISR_RAW_STA		0x910
#define SPM_POWERON_CONFIG_SET		0x000
#define SPM_POWER_ON_VAL0		0x010
#define SPM_POWER_ON_VAL1		0x014
#define SPM_CORE0_CON			0xf00
#define SPM_CORE1_CON			0xf04
#define SPM_CORE2_CON			0xf08
#define SPM_CORE3_CON			0xf0c

#define SPM_PROJECT_CODE	0x0b16
#define CON0_CFG_KEY		(SPM_PROJECT_CODE << 16)
#define CON1_CFG_KEY		(SPM_PROJECT_CODE << 16)
#define CON0_PCM_SW_RESET	BIT(15)
#define CON0_IM_SLEEP_DVS	BIT(3)
#define CON0_IM_KICK		BIT(1)
#define CON0_PCM_KICK		BIT(0)
#define CON1_IM_NONRP_EN	BIT(6)
#define CON1_PCM_TIMER_EN	BIT(5)
#define PCM_PWRIO_EN_R0		BIT(0)
#define PCM_PWRIO_EN_R1		BIT(1)
#define PCM_PWRIO_EN_R2		BIT(2)
#define PCM_PWRIO_EN_R7		BIT(7)
#define PCM_RF_SYNC_R0		BIT(16)
#define PCM_RF_SYNC_R7		BIT(23)
#define R7_UART_CLK_OFF_REQ	BIT(0)
#define R13_UART_CLK_OFF_ACK	BIT(20)
#define CC_LOCK_INFRA_DCM	BIT(5)
#define CC_DISABLE_DORM_PWR	BIT(14)
#define CC_DISABLE_INFRA_PWR	BIT(15)
#define CC_SYSCLK0_EN_0		BIT(0)
#define CC_SYSCLK0_EN_1		BIT(1)
#define CC_SYSCLK1_EN_1		BIT(3)
#define WAIT_UART_ACK_TIMES	10

/* WAKE_SRC bits (mt_spm.h) */
#define WAKE_SRC_KP		BIT(2)
#define WAKE_SRC_GPT		BIT(4)
#define WAKE_SRC_EINT		BIT(5)
#define WAKE_SRC_CCIF_MD2	BIT(7)
#define WAKE_SRC_CCIF_MD1	BIT(8)
#define WAKE_SRC_USB0_CD	BIT(14)
#define WAKE_SRC_USB1_CD	BIT(15)
#define WAKE_SRC_USB1_PDN	BIT(16)
#define WAKE_SRC_USB0_PDN	BIT(17)
#define WAKE_SRC_AFE		BIT(20)
#define WAKE_SRC_PWRAP		BIT(23)
#define WAKE_SRC_SYSPWREQ	BIT(24)
#define WAKE_SRC_MD_WDT		BIT(25)
#define WAKE_SRC_FOR_DPIDLE	(WAKE_SRC_KP | WAKE_SRC_GPT | WAKE_SRC_EINT | \
				 WAKE_SRC_CCIF_MD2 | WAKE_SRC_CCIF_MD1 | \
				 WAKE_SRC_USB0_CD | WAKE_SRC_USB1_CD | \
				 WAKE_SRC_USB1_PDN | WAKE_SRC_USB0_PDN | \
				 WAKE_SRC_AFE | WAKE_SRC_PWRAP | \
				 WAKE_SRC_SYSPWREQ | WAKE_SRC_MD_WDT)

#define EVENT_VEC(event, resume, imme, pc) \
	(((event) << 0) | ((resume) << 5) | ((imme) << 6) | ((pc) << 16))
#define PCM_DPIDLE_VEC0		EVENT_VEC(11, 1, 0, 0)
#define PCM_DPIDLE_VEC1		EVENT_VEC(12, 1, 0, 43)

/* Stock DPIDLE PCM firmware (mt_spm_sleep.c, non-MD2 variant). */
static const u32 spm_pcm_dpidle[] = {
    0x1800001f, 0xc7cf1f34, 0xe8208000, 0x10006354, 0xffff00fd, 0x19c0001f,
    0x00244b07, 0x18c0001f, 0x00000005, 0x1a00001f, 0x10006604, 0xe2000003,
    0x1b80001f, 0x20000080, 0x1800001f, 0xc7ce1f14, 0x1b80001f, 0x20000424,
    0x1800001f, 0xc78e1f14, 0x1b80001f, 0x20000424, 0x1800001f, 0xc38e1f14,
    0x1b80001f, 0x20000424, 0x1800001f, 0xc38e1e14, 0x1800001f, 0xc38e1e10,
    0x19c0001f, 0x00244b07, 0x19c0001f, 0x00244b05, 0xe8208000, 0x10006314,
    0x0b160060, 0x19c0001f, 0x00254b05, 0x1b00001f, 0x3ffff7ff, 0xf0000000,
    0x17c07c1f, 0x1b00001f, 0x3fffe7ff, 0x1b80001f, 0x20000004, 0x8090840d,
    0xb092044d, 0xd8000c2c, 0x17c07c1f, 0x1b00001f, 0x3ffff7ff, 0xd8000c22,
    0x17c07c1f, 0xe8208000, 0x10006314, 0x0b160068, 0xe8208000, 0x10006354,
    0xfffffffd, 0x19c0001f, 0x00244b27, 0x1b80001f, 0x20000100, 0x808ab401,
    0xd80009c2, 0x17c07c1f, 0x1880001f, 0x10006320, 0xe080000f, 0x1880001f,
    0x10006814, 0xe0800001, 0x1b00001f, 0x3fffe7ff, 0xd0000c20, 0x17c07c1f,
    0x1800001f, 0xc38e1e34, 0x1800001f, 0xc38e1f34, 0x1800001f, 0xc7ce1f34,
    0x1800001f, 0xc7cf1f34, 0x18c0001f, 0x00000007, 0x1a00001f, 0x10006604,
    0xe2000003, 0x1b80001f, 0x20000080, 0x1800001f, 0xc7cf1f1c, 0x1b00001f,
    0x3fffefff, 0xf0000000, 0x17c07c1f, 0xe2e00f16, 0x1380201f, 0xe2e00f1e,
    0x1380201f, 0xe2e00f0e, 0x1380201f, 0xe2e00f0c, 0xe2e00f0d, 0xe2e00e0d,
    0xe2e00c0d, 0xe2e0080d, 0xe2e0000d, 0xf0000000, 0x17c07c1f, 0xe2e0010d,
    0xe2e0030d, 0xe2e0070d, 0xe2e00f0d, 0xe2e00f1e, 0xe2e00f12, 0xf0000000,
    0x17c07c1f, 0xd8000fca, 0x17c07c1f, 0xe2e00036, 0xe2e0003e, 0xe2e0002e,
    0xd820108a, 0x17c07c1f, 0xe2e0006e, 0xe2e0004e, 0xe2e0004c, 0xe2e0004d,
    0xf0000000, 0x17c07c1f, 0xd800114a, 0x17c07c1f, 0xe2e0006d, 0xe2e0002d,
    0xd82011ea, 0x17c07c1f, 0xe2e0002f, 0xe2e0003e, 0xe2e00032, 0xf0000000,
    0x17c07c1f, 0x12007c1f, 0xa210a001, 0xe2c00008, 0xd800124a, 0x02a0040a,
    0xf0000000, 0x17c07c1f, 0x1a00001f, 0xffffffff, 0x1210a01f, 0xe2c00008,
    0xd800134a, 0x02a0040a, 0xf0000000, 0x17c07c1f, 0xa1d10407, 0x1b80001f,
    0x20000014, 0x12c07c1f, 0xf0000000, 0x17c07c1f, 0xa1d08407, 0x1b80001f,
    0x20000280, 0x82eab401, 0x1a00001f, 0x10006814, 0xe200000b, 0xf0000000,
    0x17c07c1f, 0x12802c1f, 0x82ed3401, 0xd82016ca, 0x17c07c1f, 0x1a00001f,
    0x10006814, 0xe200000b, 0xf0000000, 0x17c07c1f, 0x1a00001f, 0x10006604,
    0xd800182b, 0x17c07c1f, 0xe2200007, 0x1b80001f, 0x20000020, 0xd820188b,
    0x17c07c1f, 0xe2200005, 0x1b80001f, 0x20000020, 0xf0000000, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f,
    0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x17c07c1f, 0x1840001f, 0x00000001,
    0xa1d48407, 0x1b00001f, 0x3fffefff, 0x1b80001f, 0xd0010000, 0x8098840d,
    0x80d0840d, 0xb0d2046d, 0xa0800c02, 0xd8202322, 0x17c07c1f, 0x8880000c,
    0x3effe7ff, 0xd8003c22, 0x17c07c1f, 0x809c040c, 0xd8002062, 0x8098040d,
    0xd82022e2, 0x17c07c1f, 0x1014841f, 0xd0002060, 0x17c07c1f, 0xe8208000,
    0x10006310, 0x0b160038, 0xe8208000, 0x10006314, 0x0b160068, 0x1990001f,
    0x10006600, 0x1880001f, 0x10006320, 0x80c01801, 0x81009801, 0xa1d40407,
    0x1b80001f, 0x20000014, 0xa1d90407, 0xc0c01400, 0xe080000f, 0xd8002063,
    0x17c07c1f, 0xc0c014c0, 0xe080000f, 0xd8002063, 0x17c07c1f, 0xe080001f,
    0x19c0001f, 0x00244b27, 0x1950001f, 0x10006400, 0x80d70405, 0xd8002ba3,
    0x17c07c1f, 0x18c0001f, 0x10006200, 0xc0c010c0, 0x12807c1f, 0x1900001f,
    0x1000625c, 0x1a80001f, 0x00000010, 0xc1001220, 0x17c07c1f, 0xc0c010c0,
    0x1280041f, 0x18c0001f, 0x10006208, 0xc0c010c0, 0x12807c1f, 0x1900001f,
    0x10006248, 0x1a80001f, 0x00000020, 0xc1001300, 0x17c07c1f, 0x1900001f,
    0x10006250, 0x1a80001f, 0x00000008, 0xc1001300, 0x17c07c1f, 0x1900001f,
    0x10006258, 0x1a80001f, 0x00000004, 0xc1001300, 0x17c07c1f, 0xc0c010c0,
    0x1280041f, 0x18d0001f, 0x10000164, 0x88c00003, 0xfffffff8, 0x1900001f,
    0x10000164, 0xe1000003, 0x18d0001f, 0x10000164, 0x1800001f, 0x00000034,
    0x1800001f, 0x00001f34, 0x1800001f, 0x87c01f34, 0x1800001f, 0xc7cf1f34,
    0xc0c01700, 0x10c07c1f, 0x80c01801, 0xd8202ea3, 0x17c07c1f, 0x1800001f,
    0xc7cf1f3c, 0x1b00001f, 0x3fffefff, 0x1b80001f, 0x90100000, 0x80881c01,
    0xd80033a2, 0x17c07c1f, 0x1800001f, 0xc7cf1f34, 0x19c0001f, 0x00244b07,
    0xc0c01700, 0x10c0041f, 0x1800001f, 0x87c01f14, 0x1b80001f, 0x20000424,
    0x1800001f, 0x04001f14, 0x1b80001f, 0x20000424, 0x1800001f, 0x00001f14,
    0x1b80001f, 0x20000424, 0x1800001f, 0x00000014, 0x10007c1f, 0x18d0001f,
    0x10000164, 0xb8c08003, 0xfffffff8, 0x00000005, 0x1900001f, 0x10000164,
    0xe1000003, 0x18d0001f, 0x10000164, 0xd8203502, 0x17c07c1f, 0x1800001f,
    0x83801e10, 0x1b80001f, 0x20000424, 0x1800001f, 0x00001e10, 0x1b80001f,
    0x20000424, 0x1800001f, 0x00000010, 0x10007c1f, 0x19c0001f, 0x00254b04,
    0xe8208000, 0x10006354, 0xffff00fd, 0x19c0001f, 0x00214b04, 0x19c0001f,
    0x00214a04, 0xe8208000, 0x10006314, 0x0b160060, 0x1950001f, 0x10006400,
    0x80d70405, 0xd8003c23, 0x17c07c1f, 0x18c0001f, 0x10006208, 0xc0c00f20,
    0x12807c1f, 0x1900001f, 0x10006248, 0x1a80001f, 0x00000020, 0xc1001220,
    0x17c07c1f, 0x1900001f, 0x10006250, 0x1a80001f, 0x00000008, 0xc1001220,
    0x17c07c1f, 0x1900001f, 0x10006258, 0x1a80001f, 0x00000004, 0xc1001220,
    0x17c07c1f, 0x1b80001f, 0x20000080, 0xc0c00f20, 0x1280041f, 0x18c0001f,
    0x10006200, 0xc0c00f20, 0x12807c1f, 0x1900001f, 0x1000625c, 0x1a80001f,
    0x00000010, 0xc1001300, 0x17c07c1f, 0x1b80001f, 0x20000080, 0xc0c00f20,
    0x1280041f, 0x19c0001f, 0x00215800, 0x10007c1f, 0xf0000000
};

struct me173x_cpu_routines {
	struct device *dev;
	void __iomem *spm;
	void __iomem *mci;
	void __iomem *peri;
	void __iomem *disp;
	void __iomem *gpt;
	u32 mci_snoop_saved;
	u32 peri_dcm_saved;
	spinlock_t ritual_lock;
};

static struct me173x_cpu_routines *me173x_routines;

/* GPT register layout (base 0x10008000): common IRQ block, then one
 * 0x10-byte block per GPT1..GPT6.  GPT6 is the free-running 13 MHz
 * system counter feeding CNTPCT; GPT4 is the stock DPIDLE wake timer;
 * GPT3 is the stock SYSCCNT assist slot and is used here as the
 * 32-bit-rollover guard for the architected physical timers.
 */
#define ME173X_GPT_IRQ_EN	0x00
#define ME173X_GPT_IRQ_STA	0x04
#define ME173X_GPT_IRQ_ACK	0x08
#define ME173X_GPT3		0x30
#define ME173X_GPT4		0x40
#define ME173X_GPT6		0x60
#define ME173X_GPT_CON		0x00
#define ME173X_GPT_CLK		0x04
#define ME173X_GPT_CNT		0x08
#define ME173X_GPT_CMP		0x0c
#define ME173X_GPT_CNTH		0x18
#define ME173X_GPT_WRAP_POST	260000U	/* 20 ms after low-32 wrap */

static bool me173x_gpt4_woke;
static DEFINE_PER_CPU(call_single_data_t, me173x_kick_csd);
static atomic_t me173x_wrap_kicks = ATOMIC_INIT(0);
static unsigned long me173x_gpt3_check_jiffies;

static inline u32 spm_read(u32 off)
{
	return readl(me173x_routines->spm + off);
}

static inline void spm_write(u32 off, u32 val)
{
	writel(val, me173x_routines->spm + off);
	readl(me173x_routines->spm + off);
}

static void spm_reset_and_init_pcm(void)
{
	spm_write(SPM_PCM_CON0, CON0_CFG_KEY | CON0_PCM_SW_RESET);
	spm_write(SPM_PCM_CON0, CON0_CFG_KEY);
	spm_write(SPM_PCM_CON0, CON0_CFG_KEY | CON0_IM_SLEEP_DVS);
	spm_write(SPM_PCM_CON1, CON1_CFG_KEY | CON1_IM_NONRP_EN);
}

static void spm_kick_im_to_fetch(void)
{
	u32 con0;

	spm_write(SPM_PCM_IM_PTR, (u32)__pa(spm_pcm_dpidle));
	spm_write(SPM_PCM_IM_LEN, (u32)ARRAY_SIZE(spm_pcm_dpidle) - 1);
	con0 = spm_read(SPM_PCM_CON0) & ~(CON0_IM_KICK | CON0_PCM_KICK);
	spm_write(SPM_PCM_CON0, con0 | CON0_CFG_KEY | CON0_IM_KICK);
	spm_write(SPM_PCM_CON0, con0 | CON0_CFG_KEY);
}

static int spm_request_uart_to_sleep(void)
{
	u32 val1 = spm_read(SPM_POWER_ON_VAL1);
	int i = 0;

	spm_write(SPM_POWER_ON_VAL1, val1 | R7_UART_CLK_OFF_REQ);
	while (!(spm_read(SPM_PCM_REG13_DATA) & R13_UART_CLK_OFF_ACK)) {
		if (i++ >= WAIT_UART_ACK_TIMES) {
			spm_write(SPM_POWER_ON_VAL1, val1);
			return -EBUSY;
		}
		udelay(10);
	}
	return 0;
}

static void spm_init_pcm_register(void)
{
	spm_write(SPM_PCM_REG_DATA_INI, spm_read(SPM_POWER_ON_VAL0));
	spm_write(SPM_PCM_PWR_IO_EN, PCM_RF_SYNC_R0);
	spm_write(SPM_PCM_PWR_IO_EN, 0);
	spm_write(SPM_PCM_REG_DATA_INI, spm_read(SPM_POWER_ON_VAL1));
	spm_write(SPM_PCM_PWR_IO_EN, PCM_RF_SYNC_R7);
	spm_write(SPM_PCM_PWR_IO_EN, 0);
	spm_write(SPM_PCM_REG_DATA_INI, 0);
}

static void spm_init_event_vector(void)
{
	spm_write(SPM_PCM_EVENT_VECTOR0, PCM_DPIDLE_VEC0);
	spm_write(SPM_PCM_EVENT_VECTOR1, PCM_DPIDLE_VEC1);
	spm_write(SPM_PCM_EVENT_VECTOR2, 0);
	spm_write(SPM_PCM_EVENT_VECTOR3, 0);
}

static void spm_set_pwrctl_for_dpidle(void)
{
	spm_write(SPM_APMCU_PWRCTL, 1U << 0);
	spm_write(SPM_AP_STANBY_CON, (0x3 << 19) | (0x3 << 16) |
				     (0 << 6) | (0 << 5) | (1U << 4));
	spm_write(SPM_CORE0_CON, 0x1);
	spm_write(SPM_CORE1_CON, 0x1);
	spm_write(SPM_CORE2_CON, 0x1);
	spm_write(SPM_CORE3_CON, 0x1);
}

static void spm_set_wakeup_event(u32 wake_src)
{
	/* DPIDLE: timer disabled via sentinel, EN on (stock). */
	spm_write(SPM_PCM_TIMER_VAL, 0xffffffffU);
	spm_write(SPM_PCM_CON1,
		  spm_read(SPM_PCM_CON1) | CON1_CFG_KEY | CON1_PCM_TIMER_EN);
	spm_write(SPM_SLEEP_WAKEUP_EVENT_MASK, ~wake_src);
	spm_write(SPM_SLEEP_ISR_MASK, 0);
}

static void spm_kick_pcm_to_run(void)
{
	u32 clk, con0;

	/* cpu_pdn=false, infra_pdn=false (standby) */
	clk = spm_read(SPM_CLK_CON) & ~(CC_DISABLE_DORM_PWR |
					CC_DISABLE_INFRA_PWR);
	clk |= CC_DISABLE_DORM_PWR | CC_DISABLE_INFRA_PWR;
	spm_write(SPM_CLK_CON, clk | CC_LOCK_INFRA_DCM);
	spm_write(SPM_PCM_MAS_PAUSE_MASK, 0xffff00fd);
	spm_write(SPM_PCM_PWR_IO_EN, PCM_PWRIO_EN_R0 | PCM_PWRIO_EN_R7 |
				    PCM_PWRIO_EN_R1 | PCM_PWRIO_EN_R2);
	spm_write(SPM_CLK_CON, spm_read(SPM_CLK_CON) |
			    CC_SYSCLK0_EN_1 | CC_SYSCLK0_EN_0 | CC_SYSCLK1_EN_1);
	con0 = spm_read(SPM_PCM_CON0) & ~(CON0_IM_KICK | CON0_PCM_KICK);
	spm_write(SPM_PCM_CON0, con0 | CON0_CFG_KEY | CON0_PCM_KICK);
	spm_write(SPM_PCM_CON0, con0 | CON0_CFG_KEY);
}

static void spm_clean_after_wakeup(void)
{
	spm_write(SPM_POWER_ON_VAL1,
		  spm_read(SPM_POWER_ON_VAL1) & ~R7_UART_CLK_OFF_REQ);
	spm_write(SPM_CLK_CON, spm_read(SPM_CLK_CON) &
		  ~(CC_SYSCLK0_EN_1 | CC_SYSCLK0_EN_0 | CC_SYSCLK1_EN_1));
	spm_write(SPM_PCM_PWR_IO_EN, 0);
	spm_write(SPM_CLK_CON, spm_read(SPM_CLK_CON) & ~CC_LOCK_INFRA_DCM);
	spm_write(SPM_PCM_CON1, CON1_CFG_KEY |
		  (spm_read(SPM_PCM_CON1) & ~CON1_PCM_TIMER_EN));
	spm_write(SPM_SLEEP_CPU_WAKEUP_EVENT, 0);
	spm_write(SPM_SLEEP_WAKEUP_EVENT_MASK, 0xffffffffU);
	spm_write(SPM_SLEEP_ISR_MASK, 0x0008);
	spm_write(SPM_SLEEP_ISR_STATUS, 0x0018);
}


/* Stock mt_mci snoop sleep/restore (MCI_SCR_S0 at MCI+0x100,
 * physical 0x10208100): clear slave0 snoop enable bits around WFI.
 */
static void me173x_mci_snoop_sleep(void)
{
	u32 v = readl(me173x_routines->mci + 0x100);

	writel(v & ~0x11U, me173x_routines->mci + 0x100);
	dsb();
}

static void me173x_mci_snoop_restore(void)
{
	u32 v = readl(me173x_routines->mci + 0x100);

	writel((v & ~0x11U) | (me173x_routines->mci_snoop_saved & 0x11U),
	       me173x_routines->mci + 0x100);
	dsb();
}

/* Stock mt_dcm PERI DCM disable/restore (PERI_GCON_DCMCTL at
 * PERICFG+0x50, physical 0x10003050): save, clear bit0, restore.
 */
static void me173x_disable_peri_dcm(void)
{
	me173x_routines->peri_dcm_saved = readl(me173x_routines->peri + 0x50);
	writel(me173x_routines->peri_dcm_saved & ~1U,
	       me173x_routines->peri + 0x50);
}

static void me173x_restore_peri_dcm(void)
{
	writel(me173x_routines->peri_dcm_saved,
	       me173x_routines->peri + 0x50);
}

static void me173x_wfi(void)
{
	isb();
	dsb();
	asm volatile("wfi" ::: "memory");
}

/* Stock DPIDLE preconditions (mt_idle.c dpidle_can_enter):
 * clock manager forbids DPIDLE while any display/peripheral clock
 * from dpidle_condition_mask is enabled.  In particular DISP0/DISP1
 * are all blocked: entering DPIDLE with an active display stops
 * DRAM/display service and corrupts the screen (white noise).
 * The DISP CG status registers use 0 = clock ON (same convention as
 * the stock clkmgr general_grp_get_state_op: ~reg & mask).
 */
static bool me173x_dpidle_conditions_ok(void)
{
	u32 reg;

	/* DISP_CG_CON0 (physical 0x14000100): all 0x01ffffff clocks */
	reg = readl(me173x_routines->disp + 0x100);
	if (~reg & 0x01ffffffU)
		return false;
	/* DISP_CG_CON1 (physical 0x14000110): all 0x3ff clocks */
	reg = readl(me173x_routines->disp + 0x110);
	if (~reg & 0x000003ffU)
		return false;
	/* PERI_PDN0_STA / PERI_PDN1_STA (PERICFG+0x18/0x1c) */
	reg = readl(me173x_routines->peri + 0x18);
	if (~reg & 0xfdc40dc1U)
		return false;
	reg = readl(me173x_routines->peri + 0x1c);
	if (~reg & 0x00000009U)
		return false;
	return true;
}

/* Physical (secure) ARM generic timer, the one mainline uses here
 * (DT forces physical access): stock localtimer_get_counter()/
 * localtimer_set_next_event() equivalents.
 */
static inline u32 me173x_cntp_tval(void)
{
	u32 v;

	asm volatile("mrc p15, 0, %0, c14, c2, 0" : "=r"(v));
	return v;
}

static inline void me173x_cntp_set_next(u32 evt)
{
	asm volatile("mcr p15, 0, %0, c14, c2, 0" : : "r"(evt));
	asm volatile("mcr p15, 0, %0, c14, c2, 1" : : "r"(1U));
	isb();
}

static inline u64 me173x_cntpct(void)
{
	u32 lo, hi;

	asm volatile("mrrc p15, 0, %0, %1, c14" : "=r" (lo), "=r" (hi));
	return ((u64)hi << 32) | lo;
}

static void me173x_dbg_workfn(struct work_struct *work);
static DECLARE_DELAYED_WORK(me173x_dbg_work, me173x_dbg_workfn);
static void me173x_gpt3_keepalive(void);

static void me173x_dbg_workfn(struct work_struct *work)
{
	u64 pct = me173x_cntpct();
	void __iomem *g = me173x_routines->gpt;

	me173x_gpt3_keepalive();
	pr_info("me173x-dbg: CNTPCT=%08x.%08x GPT6 cnt=%08x cnth=%08x gpt3con=%08x gpt3cnt=%08x gpt4cnt=%08x gptirqen=%02x gptirqsta=%02x\n",
		(u32)(pct >> 32), (u32)pct,
		readl(g + 0x68), readl(g + 0x78),
		readl(g + 0x30), readl(g + 0x38),
		readl(g + 0x48),
		readl(g + ME173X_GPT_IRQ_EN), readl(g + ME173X_GPT_IRQ_STA));
	schedule_delayed_work(&me173x_dbg_work, msecs_to_jiffies(1000));
}

/* The Cortex-A7 physical timer comparator on this SoC wedges when
 * the event being programmed crosses the 32-bit rollover of the
 * 13 MHz counter: CNTP_CVAL stays at ...fffffffe, CNTP_CTL remains
 * ENABLE|!IMASK, but the PPI never fires again.  Stock avoids this
 * with the GPT3 "syscnt assist" IRQ every 2^32 ticks; do the same,
 * but align GPT3 to the counter rollover and re-arm any local timer
 * whose comparator target is already in the past.
 */
static u64 me173x_gpt6_now(void)
{
	void __iomem *g = me173x_routines->gpt + ME173X_GPT6;
	u32 hi1, lo, hi2;

	do {
		hi1 = readl(g + ME173X_GPT_CNTH);
		lo = readl(g + ME173X_GPT_CNT);
		hi2 = readl(g + ME173X_GPT_CNTH);
	} while (hi1 != hi2);

	return ((u64)hi2 << 32) | lo;
}

static void me173x_arch_timer_repair(void *info)
{
	u32 ctl, cval_lo, cval_hi, cnt_lo;
	u64 cval, now;
	s32 rem;

	asm volatile("mrc p15, 0, %0, c14, c2, 1" : "=r"(ctl));
	if (!(ctl & 1U) || (ctl & 2U))
		return;

	asm volatile("mrrc p15, 2, %0, %1, c14"
		     : "=r"(cval_lo), "=r"(cval_hi));
	cval = ((u64)cval_hi << 32) | cval_lo;

	now = me173x_gpt6_now();
	cnt_lo = readl(me173x_routines->gpt + ME173X_GPT6 + ME173X_GPT_CNT);
	rem = (s32)(cval_lo - cnt_lo);
	if (cval > now) {
		/* Right after the rollover the CP15 counter's high word
		 * can still read one behind GPT6.  If the low-word
		 * deadline is only slightly in the past, it is a stuck
		 * comparator, not a timer armed >165 s into the future.
		 */
		if (!(rem < 0 && rem > -13000000))
			return;
	}

	/* Target is in the past: force an immediate timer event so the
	 * clockevents core reprograms from a clean post-wrap counter.
	 */
	pr_info("me173x-cpu-routines: cpu%d timer stuck: CTL=0x%08x CVAL=%08x.%08x GPT6=%08x.%08x -> kick\n",
		smp_processor_id(), ctl, cval_hi, cval_lo,
		(u32)(now >> 32), (u32)now);
	me173x_cntp_set_next(1);
	atomic_inc(&me173x_wrap_kicks);
}

static u32 me173x_gpt3_next_delta(void)
{
	u32 cur = readl(me173x_routines->gpt + ME173X_GPT6 + ME173X_GPT_CNT);
	u32 delta = ME173X_GPT_WRAP_POST - cur;	/* mod 2^32 */

	if (!delta)
		delta = 1;
	/* Never use the very last compare values of a 32-bit GPT. */
	if (delta > 0xfffffff0U)
		delta = 0xf0000000U;
	return delta;
}

static void me173x_gpt3_arm_next(void)
{
	void __iomem *base = me173x_routines->gpt;
	void __iomem *g = base + ME173X_GPT3;
	u32 delta = me173x_gpt3_next_delta();

	writel(0, g + ME173X_GPT_CON);
	writel(2U, g + ME173X_GPT_CON);	/* clear counter */
	while (readl(g + ME173X_GPT_CNT))
		;
	writel(delta, g + ME173X_GPT_CMP);
	writel(readl(base + ME173X_GPT_IRQ_EN) | (1U << 2),
	       base + ME173X_GPT_IRQ_EN);
	writel(1U, g + ME173X_GPT_CON);	/* one-shot, enable */
}

static void me173x_gpt3_keepalive(void)
{
	void __iomem *base = me173x_routines->gpt;
	u32 en;

	if (!time_after_eq(jiffies, me173x_gpt3_check_jiffies + HZ))
		return;
	me173x_gpt3_check_jiffies = jiffies;

	en = readl(base + ME173X_GPT_IRQ_EN);
	if (!(en & (1U << 2))) {
		pr_warn("me173x-cpu-routines: GPT3 IRQ was masked (IRQEN=0x%02x), restoring\n",
			en);
		writel(en | (1U << 2), base + ME173X_GPT_IRQ_EN);
		/* If someone masked GPT IRQs before the compare fired,
		 * the one-shot stopped without raising status.  Re-arm
		 * it for the next rollover.
		 */
		if (!(readl(base + ME173X_GPT3 + ME173X_GPT_CON) & 1U) &&
		    !(readl(base + ME173X_GPT_IRQ_STA) & (1U << 2))) {
			pr_warn("me173x-cpu-routines: GPT3 stopped without IRQ, re-arming\n");
			me173x_gpt3_arm_next();
		}
	}
}

static irqreturn_t me173x_gpt_irq(int irq, void *dev_id)
{
	void __iomem *gpt = me173x_routines->gpt;
	u32 sta = readl(gpt + ME173X_GPT_IRQ_STA);
	u32 ack = 0;
	bool wrap = false;
	int cpu;

	if (sta & (1U << 2)) {
		ack |= 1U << 2;		/* GPT3 rollover guard */
		wrap = true;
	}
	if (sta & (1U << 3)) {
		ack |= 1U << 3;		/* GPT4 DPIDLE wake */
		WRITE_ONCE(me173x_gpt4_woke, true);
	}
	if (!ack)
		return IRQ_NONE;
	writel(ack, gpt + ME173X_GPT_IRQ_ACK);

	if (wrap) {
		pr_info("me173x-cpu-routines: GPT3 timer wrap guard fired, repairing timers\n");
		me173x_arch_timer_repair(NULL);
		for_each_online_cpu(cpu) {
			call_single_data_t *csd;

			if (cpu == smp_processor_id())
				continue;
			csd = per_cpu_ptr(&me173x_kick_csd, cpu);
			csd->func = me173x_arch_timer_repair;
			csd->info = NULL;
			smp_call_function_single_async(cpu, csd);
		}
		me173x_gpt3_arm_next();
		pr_info("me173x-cpu-routines: GPT3 guard re-armed, kicks=%d\n",
			atomic_read(&me173x_wrap_kicks));
	}
	return IRQ_HANDLED;
}

/* Stock dpidle_before_wfi()/after_wfi(): GPT4 is armed with the
 * remaining local-timer ticks and becomes the SPM wake source
 * (WAKE_SRC_GPT), then the local timer is re-armed on wake.
 * GPT4 block at 0x10008040, SYS 13 MHz / 1, one-shot.
 */
static void me173x_gpt4_arm(u32 ticks)
{
	u32 con;

	WRITE_ONCE(me173x_gpt4_woke, false);
	writel(ticks, me173x_routines->gpt + ME173X_GPT4 + ME173X_GPT_CMP);
	con = readl(me173x_routines->gpt + ME173X_GPT4);
	writel(con | 2U, me173x_routines->gpt + ME173X_GPT4);
	while (readl(me173x_routines->gpt + ME173X_GPT4 + 0x08))
		;
	writel(con | 1U, me173x_routines->gpt + ME173X_GPT4);
}

static void me173x_gpt4_finish(void)
{
	u32 base = ME173X_GPT4;
	u32 sta = readl(me173x_routines->gpt + ME173X_GPT_IRQ_STA);
	u32 cnt, cmp;

	if (READ_ONCE(me173x_gpt4_woke)) {
		WRITE_ONCE(me173x_gpt4_woke, false);
		me173x_cntp_set_next(1);
		return;
	}
	if (sta & (1U << 3)) {
		/* woken by WAKEUP_GPT: fire the local timer now */
		writel(1U << 3, me173x_routines->gpt + ME173X_GPT_IRQ_ACK);
		me173x_cntp_set_next(1);
		return;
	}
	cnt = readl(me173x_routines->gpt + base + ME173X_GPT_CNT);
	cmp = readl(me173x_routines->gpt + base + ME173X_GPT_CMP);
	writel(readl(me173x_routines->gpt + base) & ~1U,
	       me173x_routines->gpt + base);
	writel(1U << 3, me173x_routines->gpt + ME173X_GPT_IRQ_ACK);
	me173x_cntp_set_next((s32)(cmp - cnt) > 0 ? cmp - cnt : 1U);
}

/* Stock DPIDLE is a system-wide state (mt_idle/mc-scheduler only
 * enters it when every CPU is idle).  Gate the ritual the same
 * way: only the last CPU to enter runs it; everyone else plain
 * WFI.  Without the gate, a sibling CPU's ritual (PERI DCM / MCI
 * snoop / SPM programming) disturbs live work on other CPUs -
 * observed as MSDC init polling a gated/snoopless MSDC3 forever.
 */
static atomic_t me173x_idle_count = ATOMIC_INIT(0);

static int me173x_enter_dpidle(struct cpuidle_device *dev,
			       struct cpuidle_driver *drv, int index)
{
	u64 start = local_clock();
	int ret;
	int online = num_online_cpus();
	u32 tval = me173x_cntp_tval();
	int cnt;

	me173x_gpt3_keepalive();
	cnt = atomic_inc_return(&me173x_idle_count);

	/* Stock dpidle_can_enter(): timer must be far enough (26000
	 * ticks = 2 ms) and clocks must be idle (display off etc.).
	 * Otherwise plain WFI, never touch SPM or display state.
	 */
	if (cnt < online || (s32)tval < 26000 ||
	    !me173x_dpidle_conditions_ok() ||
	    !spin_trylock(&me173x_routines->ritual_lock)) {
		me173x_wfi();
		atomic_dec(&me173x_idle_count);
		dev->last_residency_ns = local_clock() - start;
		return index;
	}

	spm_reset_and_init_pcm();
	spm_kick_im_to_fetch();
	if (spm_request_uart_to_sleep()) {
		spm_clean_after_wakeup();
		spin_unlock(&me173x_routines->ritual_lock);
		atomic_dec(&me173x_idle_count);
		dev->last_residency_ns = local_clock() - start;
		return index;
	}
	spm_init_pcm_register();
	spm_init_event_vector();
	spm_set_pwrctl_for_dpidle();
	spm_set_wakeup_event(WAKE_SRC_FOR_DPIDLE);
	spm_kick_pcm_to_run();

	me173x_disable_peri_dcm();
	me173x_mci_snoop_sleep();
	me173x_gpt4_arm(me173x_cntp_tval());
	me173x_wfi();
	me173x_gpt4_finish();
	me173x_mci_snoop_restore();
	me173x_restore_peri_dcm();

	pr_debug("me173x-cpu-routines: wake TIMER_OUT=0x%08x ISR=0x%08x EVENT=0x%08x CPUWAKE=0x%08x\n",
		 spm_read(SPM_PCM_TIMER_OUT), spm_read(SPM_SLEEP_ISR_STATUS),
		 spm_read(SPM_PCM_EVENT_REG_STA),
		 spm_read(SPM_SLEEP_CPU_WAKEUP_EVENT));
	spm_clean_after_wakeup();
	spin_unlock(&me173x_routines->ritual_lock);
	atomic_dec(&me173x_idle_count);

	ret = index;
	dev->last_residency_ns = local_clock() - start;
	return ret;
}

static struct cpuidle_driver me173x_cpu_routines_drv = {
	.name = "mt8125-dpidle",
	.owner = THIS_MODULE,
	.state_count = 1,
	.states[0] = {
		.name = "DPIDLE-S",
		.desc = "SPM DPIDLE standby (stock ritual)",
		.flags = 0,
		.exit_latency = 3000,
		.target_residency = 10000,
		.power_usage = 10,
		.enter = me173x_enter_dpidle,
	},
};

static int me173x_cpu_routines_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret;

	dev_info(dev, "probing me173x CPU routines\n");
	me173x_routines = devm_kzalloc(dev, sizeof(*me173x_routines), GFP_KERNEL);
	if (!me173x_routines)
		return -ENOMEM;
	me173x_routines->dev = dev;
	spin_lock_init(&me173x_routines->ritual_lock);

	me173x_routines->spm = devm_ioremap(dev, SPM_BASE_OFF, SZ_4K);
	if (!me173x_routines->spm)
		return -ENOMEM;

	me173x_routines->mci = devm_ioremap(dev, 0x10208000, SZ_4K);
	if (!me173x_routines->mci)
		return -ENOMEM;
	me173x_routines->peri = devm_ioremap(dev, 0x10003000, SZ_4K);
	if (!me173x_routines->peri)
		return -ENOMEM;
	me173x_routines->mci_snoop_saved = readl(me173x_routines->mci + 0x100);
	me173x_routines->disp = devm_ioremap(dev, 0x14000000, SZ_4K);
	if (!me173x_routines->disp)
		return -ENOMEM;
	me173x_routines->gpt = devm_ioremap(dev, 0x10008000, SZ_4K);
	if (!me173x_routines->gpt)
		return -ENOMEM;
	/* GPT4 one-shot, 13 MHz sys clock, IRQ bit enabled, stopped. */
	writel(0, me173x_routines->gpt + ME173X_GPT4);
	writel(0, me173x_routines->gpt + ME173X_GPT4 + ME173X_GPT_CLK);
	writel(0, me173x_routines->gpt + ME173X_GPT4 + ME173X_GPT_CMP);
	writel(1U << 3, me173x_routines->gpt + ME173X_GPT_IRQ_ACK);

	/* GPT3: 13 MHz one-shot rollover guard for arch timer events. */
	writel(0, me173x_routines->gpt + ME173X_GPT3);
	writel(0, me173x_routines->gpt + ME173X_GPT3 + ME173X_GPT_CLK);
	writel(0, me173x_routines->gpt + ME173X_GPT3 + ME173X_GPT_CMP);
	writel(1U << 2, me173x_routines->gpt + ME173X_GPT_IRQ_ACK);
	writel(readl(me173x_routines->gpt) | (1U << 3) | (1U << 2),
	       me173x_routines->gpt);

	ret = platform_get_irq(pdev, 0);
	if (ret < 0) {
		dev_err(dev, "missing GPT IRQ: %d\n", ret);
		return ret;
	}
	ret = devm_request_irq(dev, ret, me173x_gpt_irq, IRQF_TIMER,
			       "me173x-gpt-wrap", NULL);
	if (ret) {
		dev_err(dev, "request GPT IRQ failed: %d\n", ret);
		return ret;
	}
	me173x_gpt3_arm_next();
	me173x_gpt3_check_jiffies = jiffies;
	schedule_delayed_work(&me173x_dbg_work, msecs_to_jiffies(1000));

	ret = cpuidle_register(&me173x_cpu_routines_drv, NULL);
	if (ret) {
		dev_err(dev, "cpuidle_register failed: %d\n", ret);
		return ret;
	}
	dev_info(dev, "me173x CPU routines registered (stock SPM ritual), %d CPUs\n",
		 num_online_cpus());
	return 0;
}

static const struct of_device_id me173x_cpu_routines_of_match[] = {
	{ .compatible = "me173x,cpu-routines" },
	{ }
};
MODULE_DEVICE_TABLE(of, me173x_cpu_routines_of_match);

static struct platform_driver me173x_cpu_routines_driver = {
	.probe = me173x_cpu_routines_probe,
	.driver = {
		.name = "me173x-cpu-routines",
		.of_match_table = me173x_cpu_routines_of_match,
	},
};
builtin_platform_driver(me173x_cpu_routines_driver);

MODULE_DESCRIPTION("MT8125 cpuidle via stock SPM DPIDLE ritual");
MODULE_LICENSE("GPL");
