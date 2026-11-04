// SPDX-License-Identifier: GPL-2.0
/*
 * AM625: SoC specific initialization
 *
 * Copyright (C) 2020-2022 Texas Instruments Incorporated - https://www.ti.com/
 *	Suman Anna <s-anna@ti.com>
 */

#include <spl.h>
#include <asm/io.h>
#include <asm/arch/hardware.h>
#include <dm.h>
#include <dm/uclass-internal.h>
#include <dm/pinctrl.h>

#include "../sysfw-loader.h"
#include "../common.h"

#define RTC_BASE_ADDRESS		0x2b1f0000
#define REG_K3RTC_S_CNT_LSW		(RTC_BASE_ADDRESS + 0x18)
#define REG_K3RTC_KICK0			(RTC_BASE_ADDRESS + 0x70)
#define REG_K3RTC_KICK1			(RTC_BASE_ADDRESS + 0x74)

/* Magic values for lock/unlock */
#define K3RTC_KICK0_UNLOCK_VALUE	0x83e70b13
#define K3RTC_KICK1_UNLOCK_VALUE	0x95a4f1e0

struct fwl_data rom_fwls[] = {
	{ "SOC_DEVGRP_MAIN", 641, 1 },
	{ "SOC_DEVGRP_MAIN", 642, 1 },
	{ "SOC_DEVGRP_MAIN", 642, 2 },
};

const struct k3_speed_grade_map am62x_map[] = {
	{'G', 300000000},
	{'K', 800000000},
	{'S', 1000000000},
	{'T', 1250000000},
	{/* List Terminator */ },
};

char k3_get_speed_grade(void)
{
	u32 efuse_val = readl(CTRLMMR_WKUP_JTAG_DEVICE_ID);
	u32 efuse_speed = (efuse_val & JTAG_DEV_SPEED_MASK) >>
			  JTAG_DEV_SPEED_SHIFT;

	return ('A' - 1) + efuse_speed;
}

const struct k3_speed_grade_map *k3_get_speed_grade_map(void)
{
	return am62x_map;
}

/*
 * This uninitialized global variable would normal end up in the .bss section,
 * but the .bss is cleared between writing and reading this variable, so move
 * it to the .data section.
 */
u32 bootindex __section(".data");
static struct rom_extended_boot_data bootdata __section(".data");

static void store_boot_info_from_rom(void)
{
	bootindex = *(u32 *)(CONFIG_SYS_K3_BOOT_PARAM_TABLE_INDEX);
	memcpy(&bootdata, (uintptr_t *)ROM_EXTENDED_BOOT_DATA_INFO,
	       sizeof(struct rom_extended_boot_data));
}

static void ctrl_mmr_unlock(void)
{
	/* Unlock all WKUP_CTRL_MMR0 module registers */
	mmr_unlock(WKUP_CTRL_MMR0_BASE, 0);
	mmr_unlock(WKUP_CTRL_MMR0_BASE, 1);
	mmr_unlock(WKUP_CTRL_MMR0_BASE, 2);
	mmr_unlock(WKUP_CTRL_MMR0_BASE, 3);
	mmr_unlock(WKUP_CTRL_MMR0_BASE, 4);
	mmr_unlock(WKUP_CTRL_MMR0_BASE, 5);
	mmr_unlock(WKUP_CTRL_MMR0_BASE, 6);
	mmr_unlock(WKUP_CTRL_MMR0_BASE, 7);

	/* Unlock all CTRL_MMR0 module registers */
	mmr_unlock(CTRL_MMR0_BASE, 0);
	mmr_unlock(CTRL_MMR0_BASE, 1);
	mmr_unlock(CTRL_MMR0_BASE, 2);
	mmr_unlock(CTRL_MMR0_BASE, 4);
	mmr_unlock(CTRL_MMR0_BASE, 6);

	/* Unlock all MCU_CTRL_MMR0 module registers */
	mmr_unlock(MCU_CTRL_MMR0_BASE, 0);
	mmr_unlock(MCU_CTRL_MMR0_BASE, 1);
	mmr_unlock(MCU_CTRL_MMR0_BASE, 2);
	mmr_unlock(MCU_CTRL_MMR0_BASE, 3);
	mmr_unlock(MCU_CTRL_MMR0_BASE, 4);
	mmr_unlock(MCU_CTRL_MMR0_BASE, 6);

	/* Unlock PADCFG_CTRL_MMR padconf registers */
	mmr_unlock(PADCFG_MMR0_BASE, 1);
	mmr_unlock(PADCFG_MMR1_BASE, 1);
}

static __maybe_unused void enable_mcu_esm_reset(void)
{
	/* Set CTRLMMR_MCU_RST_CTRL:MCU_ESM_ERROR_RST_EN_Z  to '0' (low active) */
	u32 stat = readl(CTRLMMR_MCU_RST_CTRL);

	stat &= RST_CTRL_ESM_ERROR_RST_EN_Z_MASK;
	writel(stat, CTRLMMR_MCU_RST_CTRL);
}

/*
 * RTC Erratum i2327 Workaround for Silicon Revision 1
 *
 * Due to a bug in initial synchronization out of cold power on,
 * IRQ status can get locked infinitely if we do not unlock RTC
 *
 * This workaround *must* be applied within 1 second of power on,
 * So, this is closest point to be able to guarantee the max
 * timing.
 *
 * https://www.ti.com/lit/er/sprz487c/sprz487c.pdf
 */
static __maybe_unused void rtc_erratumi2327_init(void)
{
	u32 counter;

	/*
	 * If counter has gone past 1, nothing we can do, leave
	 * system locked! This is the only way we know if RTC
	 * can be used for all practical purposes.
	 */
	counter = readl(REG_K3RTC_S_CNT_LSW);
	if (counter > 1)
		return;
	/*
	 * Need to set this up at the very start
	 * MUST BE DONE under 1 second of boot.
	 */
	writel(K3RTC_KICK0_UNLOCK_VALUE, REG_K3RTC_KICK0);
	writel(K3RTC_KICK1_UNLOCK_VALUE, REG_K3RTC_KICK1);
}


/*
 * BBW2 bring-up diagnostic: minimal DDR data-path pattern check.
 * Probes four scratch regions (all below 0x90000000, away from the
 * secure carve-outs) with fixed patterns and address-as-data words.
 * Must run before SPL relocates anything into DDR.
 */
static void __maybe_unused bbw2_ddr_check(void)
{
	const unsigned long regions[4] = { 0x80000000, 0x82000000,
					   0x85000000, 0x89000000 };
	const u32 patterns[5] = { 0xAAAAAAAA, 0x55555555,
				  0xA5A5A5A5, 0xFFFFFFFF, 0x00000000 };
	volatile u32 *base = (volatile u32 *)0x80000000;
	u32 bitfail[32];
	int r, i, w, b, pass, bad = 0;

	for (b = 0; b < 32; b++)
		bitfail[b] = 0;

	/* 3 遍重复：断线类故障三遍特征完全一致，时序/接触边际类会变 */
	for (pass = 1; pass <= 3; pass++) {
		int pass_bad = 0;

		for (r = 0; r < 4; r++) {
			volatile u32 *p = (volatile u32 *)regions[r];
			int region_fail = 0;

			/* 5 组固定模式 */
			for (i = 0; i < 5; i++) {
				for (w = 0; w < 256; w++)
					p[w] = patterns[i];
				for (w = 0; w < 256; w++) {
					u32 got = p[w];
					if (got != patterns[i]) {
						u32 diff = got ^ patterns[i];
						for (b = 0; b < 32; b++)
							if (diff & BIT(b))
								bitfail[b]++;
						region_fail = 1;
					}
				}
			}

			/* 逐位走 1 和走 0 */
			for (b = 0; b < 32; b++) {
				u32 v = BIT(b);
				p[0] = v;  if (p[0] != v) bitfail[b]++;
				p[0] = ~v; if (p[0] != (u32)~v) bitfail[b]++;
			}

			printf("DDR check 0x%08lx: %s\n", regions[r],
			       region_fail ? "FAIL" : "ok");
			pass_bad += region_fail;
		}

		/* 地址位逐一别名检测：基址放哨兵，向 base|(1<<bit) 写标记，
		 * 若基址被改写说明该地址位没起作用（写串扰到基址） */
		*base = 0xDEADBEEF;
		for (b = 20; b <= 28; b++) {
			volatile u32 *q =
				(volatile u32 *)(0x80000000 + BIT(b));
			u32 got;

			*q = 0xB0B00000u | (u32)b;
			got = *base;
			if (got != 0xDEADBEEF) {
				printf("ADDR bit %d: DEAD (base=%08x)\n",
				       b, got);
				pass_bad++;
				*base = 0xDEADBEEF;
			}
		}

		printf("pass %d/3: %s\n", pass, pass_bad ? "FAIL" : "ok");
		bad += pass_bad;
	}

	printf("DDR CHECK: %s\n", bad ? "FAIL" : "PASS");
	if (bad) {
		printf("DDR 失败位分布(bit:次数): ");
		for (b = 0; b < 32; b++)
			if (bitfail[b])
				printf("DQ%d:%d ", b, bitfail[b]);
		printf("\n");
	}
}

void board_init_f(ulong dummy)
{
	struct udevice *dev;
	int ret;
	int i;

	if (IS_ENABLED(CONFIG_CPU_V7R)) {
		setup_k3_mpu_regions();
		rtc_erratumi2327_init();
	}

	/*
	 * Cannot delay this further as there is a chance that
	 * K3_BOOT_PARAM_TABLE_INDEX can be over written by SPL MALLOC section.
	 */
	store_boot_info_from_rom();

	ctrl_mmr_unlock();

	/* Init DM early */
	spl_early_init();

	/*
	 * Process pinctrl for the serial0 and serial3, aka WKUP_UART0 and
	 * MAIN_UART1 modules and continue regardless of the result of pinctrl.
	 * Do this without probing the device, but instead by searching the
	 * device that would request the given sequence number if probed. The
	 * UARTs will be used by the DM firmware and TIFS firmware images
	 * respectively and the firmware depend on SPL to initialize the pin
	 * settings.
	 */
	ret = uclass_find_device_by_seq(UCLASS_SERIAL, 0, &dev);
	if (!ret)
		pinctrl_select_state(dev, "default");

	ret = uclass_find_device_by_seq(UCLASS_SERIAL, 3, &dev);
	if (!ret)
		pinctrl_select_state(dev, "default");

	preloader_console_init();

	do_board_detect();

	/*
	 * Allow establishing an early console as required for example when
	 * doing a UART-based boot. Note that this console may not "survive"
	 * through a SYSFW PM-init step and will need a re-init in some way
	 * due to changing module clock frequencies.
	 */
	if (IS_ENABLED(CONFIG_K3_EARLY_CONS))
		early_console_init();

	/*
	 * Configure and start up system controller firmware. Provide
	 * the U-Boot console init function to the SYSFW post-PM configuration
	 * callback hook, effectively switching on (or over) the console
	 * output.
	 */
	if (IS_ENABLED(CONFIG_K3_LOAD_SYSFW)) {
		ret = is_rom_loaded_sysfw(&bootdata);
		if (!ret)
			panic("ROM has not loaded TIFS firmware\n");

		k3_sysfw_loader(true, NULL, NULL);
	}

	/*
	 * Relocate boot information to OCRAM (after TIFS has opend this
	 * region for us) so the next bootloader stages can keep access to
	 * primary vs backup bootmodes.
	 */
	if (IS_ENABLED(CONFIG_CPU_V7R))
		writel(bootindex, K3_BOOT_PARAM_TABLE_INDEX_OCRAM);

	/*
	 * Force probe of clk_k3 driver here to ensure basic default clock
	 * configuration is always done.
	 */
	if (IS_ENABLED(CONFIG_SPL_CLK_K3)) {
		ret = uclass_get_device_by_driver(UCLASS_CLK,
						  DM_DRIVER_GET(ti_clk),
						  &dev);
		if (ret)
			printf("Failed to initialize clk-k3!\n");
	}

	/* Output System Firmware version info */
	k3_sysfw_print_ver();

	/* Disable firewalls ROM has configured. */
	if (IS_ENABLED(CONFIG_CPU_V7R))
		for (i = 0; i < ARRAY_SIZE(rom_fwls); i++)
			remove_fwl_region(&rom_fwls[i]);

	if (IS_ENABLED(CONFIG_ESM_K3)) {
		/* Probe/configure ESM0 */
		ret = uclass_get_device_by_name(UCLASS_MISC, "esm@420000", &dev);
		if (ret)
			printf("esm main init failed: %d\n", ret);

		/* Probe/configure MCUESM */
		ret = uclass_get_device_by_name(UCLASS_MISC, "esm@4100000", &dev);
		if (ret)
			printf("esm mcu init failed: %d\n", ret);

		enable_mcu_esm_reset();
	}

	if (IS_ENABLED(CONFIG_K3_AM64_DDRSS)) {
		ret = uclass_get_device(UCLASS_RAM, 0, &dev);
		if (ret)
			panic("DRAM init failed: %d\n", ret);
	}

	/*
	 * BBW2 bring-up diagnostic: DDR data-path pattern check.
	 * Runs right after DDRSS init, before anything (gd/stack) is
	 * relocated into DDR and before the cache is enabled, so the
	 * test itself lives entirely in SRAM. Prints one PASS/FAIL
	 * line per probed region. Safe to remove once DDR is stable.
	 *
	 * R5 only: on A53 the ATF-region firewall (EN|LOCK from the
	 * tispl FIT ti-secure processing) already protects 0x80000000,
	 * writing test patterns there aborts the bus before the first
	 * printf can go out.
	 */
	if (IS_ENABLED(CONFIG_CPU_V7R))
		bbw2_ddr_check();

	spl_enable_cache();

	k3_fix_rproc_clock("/a53@0");
}

u32 spl_mmc_boot_mode(struct mmc *mmc, const u32 boot_device)
{
	u32 devstat = readl(CTRLMMR_MAIN_DEVSTAT);
	u32 bootmode = (devstat & MAIN_DEVSTAT_PRIMARY_BOOTMODE_MASK) >>
				MAIN_DEVSTAT_PRIMARY_BOOTMODE_SHIFT;
	u32 bootmode_cfg = (devstat & MAIN_DEVSTAT_PRIMARY_BOOTMODE_CFG_MASK) >>
			    MAIN_DEVSTAT_PRIMARY_BOOTMODE_CFG_SHIFT;

	if (bootindex != K3_PRIMARY_BOOTMODE) {
		pr_alert("Fallback to backup bootmode MMCSD_MODE_FS\n");
		return MMCSD_MODE_FS;
	}

	switch (bootmode) {
	case BOOT_DEVICE_EMMC:
		if (IS_ENABLED(CONFIG_SUPPORT_EMMC_BOOT))
			return MMCSD_MODE_EMMCBOOT;
		if (IS_ENABLED(CONFIG_SPL_FS_FAT) || IS_ENABLED(CONFIG_SPL_FS_EXT4))
			return MMCSD_MODE_FS;
		return MMCSD_MODE_EMMCBOOT;
	case BOOT_DEVICE_MMC:
		if (bootmode_cfg & MAIN_DEVSTAT_PRIMARY_MMC_FS_RAW_MASK)
			return MMCSD_MODE_RAW;
	default:
		return MMCSD_MODE_FS;
	}
}

u32 spl_boot_device(void)
{
#if IS_ENABLED(CONFIG_SPL_OS_BOOT_SECURE) && !IS_ENABLED(CONFIG_ARM64)
	return k3_r5_falcon_bootmode();
#else
	return get_boot_device();
#endif
}
