/*
 * The PCIe root complex of the Xiaomi 14 Pro (shennong, SM8650) that carries
 * its WLAN: a WCN7850 ("kiwi") on pcie0 (qcom,pcie@1c00000, cnss_pci0 under
 * pcie0_rp; qcom,cnss-kiwi@b0000000, compatible "qcom,cnss-kiwi").
 *
 * The common kernel has no PCI: this driver does the host side by hand, the
 * way the vendor's Linux driver (drivers/pci/controller/dwc/pci-msm.c over
 * drivers/pci/controller/dwc/pcie-designware-host.c) and the Goodix touch
 * driver do (drivers/input/hakios.goodix.c): map the registers, follow the
 * device tree's sequence, poll for what should happen. Only with boot-arg
 * pcie=1. No interrupt is used: a thread looks at the link and, later, rings
 * the MHI doorbells (the modem's and the DSP's drivers share that pattern).
 *
 * Steps (boot-arg pcie_steps=N stops after step N; pcie_probe_us=N waits):
 *   1  map PARF/PHY/ELBI/dm_core/pcie_sm and read the link state (read-only)
 *   2  power the host side: port GDSCs on, CESTA sequence loaded, port clock
 *      votes, resets pulsed, PARF for training (RC mode, PHY clocks on,
 *      lane upscaling bits), PHY sequence, SerDes ready poll, LTSSM enabled
 *   3  CNSS power through RPMh, wlan_en high, AOP PDC votes for the RF
 *      island, PERST out, LTSSM enabled again, poll ELBI link-up and DLL
 *      active; read-only probes if still down
 *   4  ECAM: the endpoint's vendor/device IDs (link-gated, read-only)
 * Later: MHI, amss.bin download, ath11k attach.
 *
 * Register layouts: Linux drivers/pci/controller/dwc/pcie-designware.h
 * (ELBI/LTSSM), the phone's own vendor kernel (same compatible
 * "qcom,pci-msm", shennong-u-oss: drivers/pci/controller/pci-msm.c for the
 * PARF programming, reset pulse, PHY init, CESTA load and link_train order;
 * ath11k pci.c for the endpoint-side order; drivers/clk/qcom/gcc-pineapple.c
 * and qcom,gcc-pineapple.h for the port clocks, BCRs and reset IDs),
 * drivers/pmdomain/qcom/gdsc.c (collapse clear and power-on poll), and the
 * phone's own device tree (qcom,pcie@1c00000: parf/phy/dm_core/elbi/iatu/
 * conf/pcie_sm windows, sm-seq/branch-seq/start offsets, qcom,phy-sequence
 * with power-down/power-status offsets, perst-gpio 94, wlan-en-gpio 16 in
 * qcom,cnss-kiwi) plus its bootarg pci-msm-drv.pcie_sm_regs.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>

extern void hakios_tl(const char *format, ...) __printflike(1, 2);

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern lck_mtx_t hakios_smmu_lock;
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_return(void);   /* pcie_return: hand control back for the log */
extern void loader_checkpoint(uint64_t n);   /* pcie_cp: pause here for fastboot */

/* RPMh's sequencer lock (shared with the touch, ADSP, Wi-Fi and modem drivers) */
extern lck_mtx_t hakios_rsc_lock;

/* The always-on processor's mailbox lock (drivers/core/hakios.platform.c,
 * shared with the modem, Wi-Fi and ADSP drivers). */
extern lck_mtx_t hakios_aop_mailbox_lock;

/* SPMI (drivers/core/hakios.platform.c): PMIC GPIOs for the annibale scheme
 * (sleep clock, BT_EN). Present, shared with haptic/torch/power. */
extern bool hakios_spmi_find(uint16_t ppid, uint16_t *apid_out);
extern const char *hakios_spmi_read(uint16_t apid, uint8_t reg, uint8_t *bytes, uint32_t count);
extern const char *hakios_spmi_write(uint16_t apid, uint8_t reg, const uint8_t *bytes, uint32_t count);

/* ---- annibale scheme (iola1999/hackios-redmi-k90-annibale, SM8750) -------------------
 * What annibale proved on WCN7850/kiwi and shennong still lacks (docs/progress/
 * 2026-10-26-wifi-pcie-survey.md, 2026-10-31-wifi-firmware-boot.md,
 * 2026-11-01-wifi-ath12k-driver.md):
 *   - sleep clock out of PMK8550 GPIO3 (pcie_sleep_clock=board),
 *   - 5 switch rails in HPM (pcie_smps_hpm=1),
 *   - BT_EN high before WLAN_EN (done: TLMM gpio17, default ON),
 *   - S5F/S3G at OL-CPR 954/1866 mV instead of DT 932/1864,
 *   - CLKREQ/WAKE to function mode (done: DT pinctrl-0 default, default
 *     ON), then 100 ms, then PERST out,
 *   - SMMU bypass on the last context bank + loader low-DMA <4 GB (pcie=7),
 *     BHI/BHIe amss download, QRTR, WLFW with MLO (pcie=8/9), ath12k (pcie=10).
 * SM8650 differences: pcie0@0x1c00000 (not RC0), PERST gpio94 (not 102),
 * TCSRCC clkref is hyp-gated here (first read wedges the bus, sealed #if 0):
 * rely on the bootloader's rchng BIT22 like the current code does.
 * BT_EN (TLMM gpio17, shared antenna) is driven high before WLAN_EN and
 * CLKREQ/WAKE are put in the DT pinctrl-0 default, per the phone's own DT
 * and the doc's PCIe page (the RC must serve the EP's clkreq for refclk);
 * both are default ON with pcie enabled (pcie_bt_en=0 / pcie_clkreq=0 to
 * leave the pins alone). The rest stays boot-arg gated and default OFF:
 * sleep clock probe (pcie_sleep_clock=board, PPID TODO until the shennong
 * DT's spmi-gpio nodes are decoded), OL-CPR/HPM notes (pcie_ol_cpr,
 * pcie_smps_hpm).
 */

/* Sleep clock: PMK8550 GPIO3 (DT pinctrl@b800 ispv4_sleep_clk_active: func1, output-enable).
 * SPMI PPID = 0x0b8 (slave 0, reg 0xb800), gated by the boot-arg; read-only survey. */
static bool
pcie_sleep_clock_board(void)
{
	uint16_t apid = 0;
	uint32_t v = 0;

	PE_parse_boot_argn("pcie_sleep_clock", &v, sizeof(v));
	if (v == 0)
		return true;
	if (!hakios_spmi_find(0x0b8, &apid)) {
		printf("pcie: sleep_clock=board: SPMI PPID 0x0b8 absent, skipping\n");
		return false;
	}
	printf("pcie: sleep_clock=board: PMK8550 GPIO3 at APID %u; reading its config\n", apid);
	for (unsigned r = 0x40; r <= 0x48; r++) {
		uint8_t b = 0;
		if (hakios_spmi_read(apid, r, &b, 1) == NULL)
			printf("pcie: sleep_clock=board: reg %#x = %#x\n", r, b);
	}
	hakios_tl("tl: pcie sleep_clock probed ppid=0x0b8\n");
	return true;
}
















/* ---- TLMM GPIOs (per-pin 4KB maps, like the Synaptics driver) --------------------- */

#define TLMM_BASE               0x0f100000UL
#define PIN_PAGE(n)             (TLMM_BASE + 0x1000UL * (n))

#define PIN_WLAN_EN             16      /* wlan-en-gpio: high = WLAN powered */
#define PIN_BT_EN               17      /* bt-en-gpio: high with WLAN for the shared antenna */
#define PIN_SW_CTRL             18      /* qcom,sw-ctrl-gpio: AOSP cnss drives high before link */
#define PIN_WLAN_SW_CTRL        19      /* qcom,wlan-sw-ctrl-gpio: AOSP cnss drives high before link */
#define GPIO_SW_CTRL_CFG        (3u | 0 << 2 | 0u << 6 | 1u << 9)
#define GPIO_BT_EN_CFG          (3u | 0 << 2 | 0u << 6 | 1u << 9)
#define PIN_CLKREQ              95      /* pcie0_clkreq-gpio: pcie0_clk_req_n function */
#define PIN_PERST               94      /* perst-gpio: low = endpoint in reset */
#define PIN_WAKE                96      /* wake-gpio (input) */
/* DT pcie0 pinctrl-0 default (from the phone's own tree): clkreq to the
 * pcie0_clk_req_n function (2 mA, pull up, input), wake to gpio (2 mA,
 * pull up, input). The doc's PCIe page requires the RC to serve the EP's
 * clkreq (refclk back to L0); left as gpio input the EP's request goes
 * nowhere. */
#define GPIO_CLKREQ_CFG         (3u | 1 << 2 | 0u << 6 | 0u << 9)
#define GPIO_WAKE_CFG           (3u | 0 << 2 | 0u << 6 | 0u << 9)

static vm_offset_t pin_map[97];

static inline uint32_t
tlmm_rd(vm_offset_t addr)
{
	return *(volatile uint32_t *)addr;
}

static inline void
tlmm_wr(vm_offset_t addr, uint32_t v)
{
	*(volatile uint32_t *)addr = v;
}

/* BT_EN (TLMM gpio17) high before WLAN_EN: the WLAN shares its antenna
 * (dt qcom,cnss-kiwi vdd-wlan-ant-share-supply, qcom,bt-en-gpio 17), and
 * annibale proved the order on kiwi. DT only gives a sleep state (gpio,
 * 2 mA, pull down, out low); active mirrors it with pull up / out high.
 * Default ON with pcie enabled; pcie_bt_en=0 leaves the pin alone. */
static bool
pcie_bt_en(void)
{
	uint32_t v = 1;

	if (PE_parse_boot_argn("pcie_bt_en", &v, sizeof(v)) && v == 0) {
		printf("pcie: bt_en: skipped by boot-arg\n");
		return true;
	}
	if (pin_map[17] == 0) {
		printf("pcie: bt_en: TLMM gpio17 page not mapped, not driven\n");
		return false;
	}
	tlmm_wr(pin_map[17] + 4, 2);   /* out high */
	tlmm_wr(pin_map[17] + 0, GPIO_BT_EN_CFG);
	printf("pcie: bt_en high (io %#x cfg %#x)\n",
	    tlmm_rd(pin_map[17] + 4), tlmm_rd(pin_map[17] + 0));
	hakios_tl("tl: pcie bt_en high io=%#x cfg=%#x\n",
	    tlmm_rd(pin_map[17] + 4), tlmm_rd(pin_map[17] + 0));
	return true;
}

/* (CLKREQ/WAKE programming lives in pcie_pinctrl_default() below.) */




static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}


























static inline void
wr(vm_offset_t addr, uint32_t v)
{
	*(volatile uint32_t *)addr = v;
}
/* DT pcie0 pinctrl-0 default, applied before the PHY sequence so the SerDes
 * and the EP see the same pins Linux gives them: CLKREQ (TLMM gpio95) to
 * the pcie0_clk_req_n function, WAKE (gpio96) to gpio input, both 2 mA
 * pull up. The doc's PCIe page requires the RC to serve the EP's clkreq
 * (refclk back to L0); the old code left both pins at reset (gpio input,
 * no pull) unless pcie_clkreq=1. Default ON with pcie enabled;
 * pcie_clkreq=0 leaves both pins alone. */
static bool
pcie_pinctrl_default(void)
{
	uint32_t v = 1;

	if (PE_parse_boot_argn("pcie_clkreq", &v, sizeof(v)) && v == 0) {
		printf("pcie: pinctrl default: skipped by boot-arg\n");
		return true;
	}
	if (pin_map[95] == 0 || pin_map[96] == 0) {
		printf("pcie: pinctrl default: TLMM gpio95/96 pages not mapped, not driven\n");
		return false;
	}
	tlmm_wr(pin_map[95] + 4, 0);   /* input */
	tlmm_wr(pin_map[95] + 0, GPIO_CLKREQ_CFG);
	tlmm_wr(pin_map[96] + 4, 0);   /* input */
	tlmm_wr(pin_map[96] + 0, GPIO_WAKE_CFG);
	printf("pcie: pinctrl default: clkreq cfg %#x/io %#x (want func1, pull up), wake cfg %#x/io %#x (want gpio, pull up)\n",
	    tlmm_rd(pin_map[95] + 0), tlmm_rd(pin_map[95] + 4),
	    tlmm_rd(pin_map[96] + 0), tlmm_rd(pin_map[96] + 4));
	hakios_tl("tl: pcie pinctrl clkreq=%#x wake=%#x\n",
	    tlmm_rd(pin_map[95] + 0), tlmm_rd(pin_map[96] + 0));
	return true;
}



#define GPIO_CFG(n)             (pin_map[n] + 0)
#define GPIO_IO(n)              (pin_map[n] + 4)

/* TLMM values (pinctrl-msm: [1:0] pull, [5:2] function, [8:6] drive, [9] output).
 * wlan_en active is dt cnss_wlan_en_active (gpio, 16 mA, output high, pull up);
 * PERST is dt pcie0_perst_default (gpio, 2 mA, pull down, driven by hand). */
#define GPIO_WLAN_EN_CFG        (3u | 0 << 2 | 7u << 6 | 1u << 9)
#define GPIO_PERST_CFG          (1u | 0 << 2 | 0u << 6 | 1u << 9)

/* PERST (pci-msm asserts it across the whole bring-up and polls LTSSM after it
 * goes out; PCIe CEM T_PVPERL wants power stable 100 ms before it goes out). */
#define PERST_LOW_MS            100
#define PERST_SETTLE_MS         500

/* ---- PCIe0 windows (dt: qcom,pcie@1c00000) ------------------------------------------ */

#define PCIE_PARF               0x01c00000UL
#define PCIE_PARF_SIZE          0x3000UL
#define PCIE_PHY                0x01c06000UL
#define PCIE_PHY_SIZE           0x2000UL
#define PCIE_DM_CORE            0x60000000UL
#define PCIE_DM_CORE_SIZE       0xf1dUL
#define PCIE_ELBI               0x60000f20UL
#define PCIE_ELBI_SIZE          0xa8UL
#define PCIE_SM                 0x01d07000UL
#define PCIE_SM_SIZE            0x7000UL

static vm_offset_t parf, phy, dmcore, elbi, pcie_sm;

static inline uint32_t
rd(vm_offset_t addr)
{
	return *(volatile uint32_t *)addr;
}

/* PARF (Qualcomm application registers): version and link state first. */
#define PARF_VERSION            0x00
#define PARF_LTSSM              0x1b0           /* dt first parf-debug-reg; link state */
#define PARF_LTSSM_EN           (1u << 8)       /* pci-msm msm_pcie_enable: written to start training */
#define PARF_LTSSM_UP           0x111           /* L0 with the enable bit: what the Wi-Fi driver's
						 * step_cnss_probe gates ECAM on, with PHY bit 6 */
#define PARF_PHY_STATUS         0x214           /* dt qcom,phy-status-offset; upstream
						 * applies it on the phy window (see
						 * PHY_STATUS), parf+0x214 printed
						 * for continuity only */
#define PARF_PHY_STATUS_BIT     (1u << 6)       /* dt qcom,phy-status-bit */

/* PARF training programming (upstream pci-msm msm_pcie_enable_link; every
 * offset is inside the 0x3000 parf window). Upstream writes SYS_CTRL 0x365E
 * unconditionally, so 0x00 is not a version register to preserve. */
#define PARF_SYS_CTRL           0x00            /* = 0x365E (RC system control) */
#define PARF_SYS_CTRL_RC        0x365e
#define PARF_PHY_CTRL           0x40            /* clear bit0: PCIe clocks and resets on */
#define PARF_PM_CTRL            0x20
#define PARF_PM_CTRL_REQ_NOT_ENTR_L1 (1u << 5)
#define PARF_PHY_REFCLK         0x4c            /* Linux qcom: BIT12 USE_PAD, BIT16 SSP_EN; cerro: USE_PAD, !SSP */
#define PARF_PHY_REFCLK_USE_PAD (1u << 12)
#define PARF_PHY_REFCLK_SSP_EN  (1u << 16)

#define CRM_BASE                0x1d01000UL
#define CRM_SIZE                0x3000
#define CRMC_BASE               0x1d05000UL
#define CRMC_SIZE               0x2000
#define PARF_CESTA_CLKREQ_CFG   0x2c48
#define PARF_CESTA_CLKREQ_SEL   (1u << 0)
#define PARF_CESTA_L1SUB_TO     (1u << 3)
#define PARF_MHI_CLOCK_RESET_CTRL 0x174         /* clear bit4 */
#define PARF_AXI_MSTR_WR_ADDR_HALT 0x1a8        /* set bit31, keep the size */
#define PARF_INT_ALL_MASK       0x22c           /* all masked: no interrupts used here */
#define PARF_CFG_BITS_3         0x2c4           /* clear bit0 (fal10_veto override),
						 * set bit8 (dynamic width upscaling) */
#define PARF_DBI_BASE_ADDR      0x350           /* = 0 */
#define PARF_SLV_ADDR_SPACE_SIZE 0x358          /* dt qcom,slv-addr-space-size */
#define PARF_SLV_ADDR_SIZE      0x4000000UL
#define PARF_DEVICE_TYPE        0x1000          /* = 4: root complex */
#define PARF_DEVICE_TYPE_RC     0x4

/* Link-up test (upstream msm_pcie_link_train polls ELBI, not PARF). */
#define ELBI_SYS_STTS           0x08
#define ELBI_LINK_UP            (1u << 10)      /* pci-msm XMLH_LINK_UP */
#define ELBI_SYS_CTRL           0x04
#define DM_PORT_LINK_CTRL       0x70            /* DWC PORT_LINK_CTRL */
#define DM_GEN2_CTRL            0x90            /* DWC GEN2 (speed change) */
#define DM_MISC_CTRL            0xa0            /* DWC MISC (DBI_RO_WR_EN etc.) */
#define DM_LINK_WIDTH_SPEED     0x80            /* same word as LINKCTRLSTATUS read */

/* DWC core link status (upstream confirm_linkup also wants DLL active). */
#define DM_CAP_LINKCTRLSTATUS   0x80            /* cap 0x70 + 0x10 */
#define DM_DLL_ACTIVE           (1u << 29)
#define DM_LNKCAP               0x7c            /* cap + PCI_EXP_LNKCAP (32-bit) */
/* LNKSTA lives at cap + 0x12, not 32-bit aligned: read the 32-bit LINKCTRLSTA
 * at 0x80 and shift instead (an unaligned MMIO load faults). */
#define DM_LNKSTA_SHIFT         16
#define DM_AUX_CLK_FREQ         0xb40           /* what aux clock the core sees */
#define DM_LANE_SKEW_OFF        0x714           /* clear bit5 (dynamic width upscaling) */

/* PCIe_SM debug (dt qcom,pcie-sm-debug; read-only CESTA state probe). */
#define SM_DBG0                 0x1040
#define SM_DBG1                 0x1048
#define SM_START                0x1090          /* dt qcom,pcie-sm-start-offset */
/* CESTA state-manager load (upstream msm_pcie_cesta_load_sm_seq at probe).
 * PWR_CTRL/MASK offsets come from the phone's own bootarg
 * pci-msm-drv.pcie_sm_regs=0x1D07000,0x1040,0x1048,0x3000,0x2 (rc 0, no
 * stride); the sequences are dt qcom,pcie-sm-seq (13 words at +0x0) and
 * qcom,pcie-sm-branch-seq (7 words at branch offset 0x1000); enabling sets
 * BIT(0) of the start offset. All offsets lie in the 0x7000 pcie_sm window. */
#define SM_PWR_CTRL             0x1040
#define SM_PWR_MASK             0x1048
#define SM_BRANCH_OFF           0x1000          /* dt qcom,pcie-sm-branch-offset */
#define SM_INST_STRIDE          0x3000
static const uint32_t sm_seq[] = {
	0x1c018081, 0x70074002, 0x50028000, 0x28007003, 0x80804002, 0x70021c01,
	0x18001802, 0x70005000, 0x10004000, 0x80814002, 0x18001c01, 0x1c018080,
	0x00000100,
};
static const uint32_t sm_branch[] = {
	0x04, 0x1c, 0x24, 0x2c, 0x00, 0x00, 0x00,
};

/* ECAM (dt conf 0x60100000): one function; read-only here, BAR programming is ath11k's later. */
#define PCIE_CONF               0x60100000UL
#define PCIE_CONF_SIZE          0x100000UL
#define ECAM_VENDOR_DEVICE      0x00            /* [15:0] vendor, [31:16] device */
#define ECAM_CLASS              0x08
#define ECAM_BAR0_LO            0x10
#define ECAM_BAR0_HI            0x14
#define PCI_VENDOR_QCOM         0x17cb
#define PCI_DEVICE_WCN7850      0x1107          /* dt supported-ids of qcom,cnss-kiwi */

/* ---- GCC + GDSC for pcie0 (Linux gcc-sm8650.c) ---------------------------------------- */

#define GCC_BASE                0x00100000UL
#define GCC_PCIE_VOTE           0x52008         /* the port's vote register */
/* Port clock votes (gcc-pineapple.c; every pcie_0 branch votes 0x52008):
 * BIT(0) slv_axi, BIT(1) mstr_axi, BIT(2) cfg_ahb, BIT(3) aux, BIT(4) pipe,
 * BIT(5) slv_q2a, BIT(6) cnoc_pcie_sf_axi (the port's only DT clock). The DT
 * lists just that one but the bootloader's state is unknown and votes only
 * enable, so vote them all, the way Linux would for listed clocks. Halt
 * status (read-only): 0x6b01c/0x6b020/0x6b02c/0x6b038/0x6b03c/0x6b048.
 * Not written: phy_rchng (0x52000 BIT(22), a shared vote register; only the
 * rate-change clock, unneeded for initial training). */
#define GCC_PCIE_VOTE_ALL       ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | \
				 (1u << 4) | (1u << 5) | (1u << 6))
#define GCC_PCIE_0_BCR          0x6b000         /* dt reset pcie_0_core_reset (gcc 3) */
#define GCC_PCIE_0_PHY_BCR      0x6c01c         /* dt reset pcie_0_phy_reset (gcc 6) */
#define GCC_PCIE_0_LINK_DOWN_BCR 0x6c014        /* mainline reset array */
#define GCC_PCIE_0_NOCSR_BCR    0x6c020        /* mainline reset array */
#define GCC_PCIE_0_PHY_NOCSR_BCR 0x6c028       /* mainline reset array */
/* Port branch CBCRs (gcc-pineapple.c halt_reg; all branch2 ops: enabling is
 * the 0x52008 vote plus CBCR_ENABLE bit0 here, the GPU CBCR's way. OFF bit31
 * reads 0 even for an unenabled branch, so the check is bit0, not OFF; hwcg
 * bit1 on slv/mstr/cfg/cnoc is power gating only, untouched). */
#define GCC_CBCR_ENABLE         (1u << 0)
#define GCC_PCIE_0_SLV_Q2A_CBCR 0x6b01c
#define GCC_PCIE_0_SLV_AXI_CBCR 0x6b020
#define GCC_PCIE_0_MSTR_AXI_CBCR 0x6b02c
#define GCC_PCIE_0_CFG_AHB_CBCR 0x6b038
#define GCC_PCIE_0_AUX_CBCR     0x6b03c
#define GCC_PCIE_0_PIPE_CBCR    0x6b048
#define GCC_CNOC_PCIE_SF_AXI_CBCR 0x10058
#define GDSC_PCIE_0             0x6b004         /* bit31 on; clear bit0 (collapse) to power */
#define GDSC_PCIE_0_PHY         0x6c000
#define GDSC_ON                 (1u << 31)
#define GDSC_HW_CONTROL         (1u << 1)
#define GDSC_SW_COLLAPSE        (1u << 0)

static vm_offset_t gcc;

static inline uint32_t
gcc_rd(uint32_t off)
{
	return rd(gcc + off);
}

static inline void
gcc_wr(uint32_t off, uint32_t v)
{
	wr(gcc + off, v);
}

/* TCSRCC reference (upstream tcsrcc-sm8650.c tcsr_pcie_0_clkref_en:
 * enable/halt 0x31100 BIT0, branch2 CBCR: only set ENABLE, keep the rest.
 * pcie1's DT uses sibling #1 (0x31114) for "pcie_clkref_en", so #0 is this
 * port's own reference, not shared with pcie1. Base 0x1f40000 covers both. */
#define TCSRCC_BASE             0x01f40000UL
#define TCSRCC_SIZE             0x40000UL
#define TCSRCC_PCIE_0_CLKREF    0xb1100
#define TCSRCC_CLKREF_EN        (1u << 0)

static vm_offset_t tcsrcc;

/* Xiaomi's tcsrcc-pineapple.c uses 0xb1100 for pcie_0 clkref (not 0x31100).
 * Gate with pcie_tcsrcc=1; default off so a bad address cannot hang the phone. */
/* Reference clock on: read first, set ENABLE, verify it stuck. False: the
 * SerDes has nothing to lock to; polling for ready after this is pointless. */
static bool
tcsr_clkref_on(void)
{
	uint32_t v, enable = 0;

	PE_parse_boot_argn("pcie_tcsrcc", &enable, sizeof(enable));
	if (enable == 0)
		return true;
	if (!tcsrcc)
		tcsrcc = ml_io_map(TCSRCC_BASE, TCSRCC_SIZE);
	if (!tcsrcc) {
		printf("pcie: TCSRCC failed to map\n");
		return false;
	}
	v = rd(tcsrcc + TCSRCC_PCIE_0_CLKREF);
	printf("pcie: TCSRCC clkref as found %#x\n", v);
	if (!(v & TCSRCC_CLKREF_EN))
		wr(tcsrcc + TCSRCC_PCIE_0_CLKREF, v | TCSRCC_CLKREF_EN);
	v = rd(tcsrcc + TCSRCC_PCIE_0_CLKREF);
	printf("pcie: TCSRCC clkref now %#x%s\n", v,
	    v & TCSRCC_CLKREF_EN ? ": on" : ": STILL OFF");
	hakios_tl("tl: pcie tcsr clkref=%#x\n", v);
	return (v & TCSRCC_CLKREF_EN) != 0;
}
/* end tcsr_clkref_on */

/* Power a port domain: clear the software collapse bit and wait for bit 31,
 * the GPU CX GDSC's way (gdsc.c gdsc_enable). False: not ours, or stays off. */
static bool
gdsc_on(uint32_t off, const char *name)
{
	uint32_t gdscr = gcc_rd(off);

	printf("pcie: gdsc %s at %#x: %#x\n", name, GCC_BASE + off, gdscr);
	if (gdscr & GDSC_ON) {
		printf("pcie: gdsc %s is on already\n", name);
		return true;
	}
	if (gdscr & GDSC_HW_CONTROL) {
		printf("pcie: gdsc %s is under hardware control: not ours to operate\n", name);
		return false;
	}
	gcc_wr(off, gdscr & ~GDSC_SW_COLLAPSE);
	for (int i = 0; i < 500 && !(gcc_rd(off) & GDSC_ON); i++)
		sleep_us(100);
	gdscr = gcc_rd(off);
	printf("pcie: gdsc %s now %#x%s\n", name, gdscr, gdscr & GDSC_ON ? ": on" : ": STAYS OFF");
	hakios_tl("tl: pcie gdsc %s=%#x\n", name, gdscr);
	return (gdscr & GDSC_ON) != 0;
}

/* Load the CESTA state manager (upstream msm_pcie_cesta_load_sm_seq: clear
 * the PWR overrides, write both sequences, set START bit0). Goes after power:
 * an unpowered window must not be written. Readback printed, never gated. */
static void
cesta_load(void)
{
	unsigned i;

	/* Linux cerro: assert overrides on both instances first. */
	for (i = 0; i < 2; i++) {
		wr(pcie_sm + SM_PWR_CTRL + i * SM_INST_STRIDE, 1);
		wr(pcie_sm + SM_PWR_MASK + i * SM_INST_STRIDE, 1);
	}
	__asm__ volatile("dmb sy" ::: "memory");
	/* then drop overrides and load the microcode. */
	for (i = 0; i < 2; i++) {
		wr(pcie_sm + SM_PWR_CTRL + i * SM_INST_STRIDE, 0);
		wr(pcie_sm + SM_PWR_MASK + i * SM_INST_STRIDE, 0);
	}
	for (i = 0; i < sizeof(sm_seq) / sizeof(sm_seq[0]); i++)
		wr(pcie_sm + 4 * i, sm_seq[i]);
	for (i = 0; i < sizeof(sm_branch) / sizeof(sm_branch[0]); i++)
		wr(pcie_sm + SM_BRANCH_OFF + 4 * i, sm_branch[i]);
	wr(pcie_sm + SM_START, rd(pcie_sm + SM_START) | 1u);
	__asm__ volatile("dmb sy" ::: "memory");
	printf("pcie: CESTA loaded: start %#x seq0 %#x seq12 %#x branch %#x/%#x\n",
	    rd(pcie_sm + SM_START), rd(pcie_sm + 0), rd(pcie_sm + 4 * 12),
	    rd(pcie_sm + SM_BRANCH_OFF), rd(pcie_sm + SM_BRANCH_OFF + 4 * 3));
	hakios_tl("tl: pcie cesta start=%#x\n", rd(pcie_sm + SM_START));
}

/* (port branch clocks are vote-only; halt regs are read-only status, reported
 * inline in step 2 instead of a helper.) */


static void
cerro_crm_d0(void)
{
	vm_offset_t base, crmc;
	uint32_t crm_en, crm_cfg, num_ch, num_pwr, num_perf;
	uint32_t chn_update, ch = 0, drv_id = 0;
	const uint32_t pwr_off[2] = { 0x0, 0x40 };
	uint32_t res, j, offset, sts;
	int retry;

	base = ml_io_map(CRM_BASE, CRM_SIZE);
	if (base == 0) {
		printf("pcie: CRM: ioremap failed\n");
		return;
	}
	crm_en = rd(base + 0xc);
	if (crm_en == 0) {
		printf("pcie: CRM: CRM_ENABLE=0, skip D0 vote\n");
		/* ml_io_unmap(base, CRM_SIZE); */
		return;
	}
	crm_cfg = rd(base + 0x4);
	num_ch = (crm_cfg >> 4) & 0xf;
	num_pwr = crm_cfg & 0xf;
	num_perf = (crm_cfg >> 8) & 0xf;
	printf("pcie: CRM: en=%#x cfg=%#x ch=%u pwr=%u perf=%u\n",
	    crm_en, crm_cfg, num_ch, num_pwr, num_perf);
	if (num_ch == 0 || num_perf == 0) {
		printf("pcie: CRM: empty config, skip\n");
		/* ml_io_unmap(base, CRM_SIZE); */
		return;
	}
	chn_update = rd(base + 0x1020 + drv_id * 4);
	if (chn_update == 0)
		ch = 0;
	else if (chn_update & (1u << 0))
		ch = 1;
	else if (chn_update & (1u << 1))
		ch = 0;
	else {
		printf("pcie: CRM: no free channel (upd=%#x)\n", chn_update);
		/* ml_io_unmap(base, CRM_SIZE); */
		return;
	}
	for (res = 0; res < num_perf; res++) {
		for (j = 0; j < 2 && j < num_pwr; j++) {
			offset = 0x200 + drv_id * 0x200;
			offset += pwr_off[j];
			offset += ch * num_perf * 4;
			offset += res * 4;
			wr(base + offset, 5);
		}
	}
	__asm__ volatile("dmb sy" ::: "memory");
	wr(base + 0x1020 + drv_id * 4, (1u << ch));
	retry = 100;
	do {
		sts = rd(base + 0x1000 + drv_id * 4);
		if (ch == 0)
			sts &= (1u << 0);
		else
			sts &= (1u << 1);
		sleep_us(100);
	} while (sts != (1u << ch) && --retry != 0);
	if (retry == 0)
		printf("pcie: CRM: channel switch timeout ch=%u busy=%#x\n",
		    ch, rd(base + 0x1000 + drv_id * 4));
	else
		printf("pcie: CRM: D0 vote done ch=%u\n", ch);

	crmc = ml_io_map(CRMC_BASE, CRMC_SIZE);
	if (crmc != 0) {
		printf("pcie: CRM: crmc curr_perf_ol[0]=%#x aggr=%#x\n",
		    rd(crmc + 0xc), rd(crmc + 0x4));
		/* ml_io_unmap(crmc, CRMC_SIZE); */
	}
	/* ml_io_unmap(base, CRM_SIZE); */
}

static void
cerro_enable_cesta_parf(void)
{
	uint32_t val, nval;

	val = rd(parf + PARF_CESTA_CLKREQ_CFG);
	nval = val | PARF_CESTA_CLKREQ_SEL | PARF_CESTA_L1SUB_TO;
	wr(parf + PARF_CESTA_CLKREQ_CFG, nval);
	printf("pcie: CESTA CLKREQ_CFG %#x -> %#x\n", val, rd(parf + PARF_CESTA_CLKREQ_CFG));
}

/* The PHY init sequence (dt qcom,phy-sequence of qcom,pcie@1c00000): triples of
 * register offset, value, delay in us. pci-msm's pcie_phy_init writes each
 * value to phy + offset and waits the delay; all delays here are 0. */
/* SerDes ready (upstream pci-msm pcie_phy_is_ready, two call sites plus the
 * "PHY status bit is set ... PHY is off" comment): dt qcom,phy-status-offset
 * applied on the *phy* window (dev->phy + 0x214), bit set = PHY off, bit
 * clear = ready. Polled before pipe reset and PERST, so it is the SerDes
 * itself (power/sequence/start), not the pipe to the controller and not the
 * endpoint. The 0x200/0x240/0x244 readbacks below only prove the sequence's
 * own values stuck; no IP meaning is claimed for them. */
#define PHY_POWER_DOWN          0x240           /* dt qcom,phy-power-down-offset;
						 * sequence leaves 3 (powered up:
						 * upstream only clears it to power
						 * down, "active low") */
#define PHY_SW_RESET            0x200           /* sequence leaves 0: stuck check */
#define PHY_START_CTRL          0x244           /* sequence leaves 3: stuck check */
/* SerDes reference (mainline pcie0_phy "rchng", gcc-pineapple.c
 * gcc_pcie_0_phy_rchng_clk: vote 0x52000 BIT22, halt 0x6b054 is read-only).
 * The DT sequence assumes it; a bootloader that leaves it off leaves the
 * SerDes with nothing to lock to. Vote register, not a CBCR: set the bit,
 * keep the rest (shared register). */
#define GCC_RCHNG_VOTE          0x52000
#define GCC_RCHNG_BIT           (1u << 22)
#define GCC_RCHNG_HALT          0x6b054
#define PHY_STATUS              0x214           /* dt qcom,phy-status-offset, phy window;
						 * poll bit6 CLEAR = SerDes ready */
#define PHY_STATUS_BIT          (1u << 6)       /* set = PHY off (upstream) */
#define PHY_READY_WAIT_MS       200
#define PHY_STAB_MS             1               /* upstream PHY_STABILIZATION_DELAY ~1 ms */
static const uint32_t phy_seq[] = {
	0x240, 0x03, 0x00, 0xc0, 0x01, 0x00, 0xcc, 0x62, 0x00, 0xd0, 0x02, 0x00,
	0x60, 0xf8, 0x00, 0x64, 0x01, 0x00, 0x00, 0x93, 0x00, 0x04, 0x01, 0x00,
	0xe0, 0x90, 0x00, 0xe4, 0x82, 0x00, 0xf4, 0x07, 0x00, 0x70, 0x02, 0x00,
	0x10, 0x02, 0x00, 0x74, 0x16, 0x00, 0x14, 0x16, 0x00, 0x78, 0x36, 0x00,
	0x18, 0x36, 0x00, 0x110, 0x08, 0x00, 0xbc, 0x0a, 0x00, 0x120, 0x42, 0x00,
	0x80, 0x04, 0x00, 0x84, 0x0d, 0x00, 0x20, 0x0a, 0x00, 0x24, 0x1a, 0x00,
	0x88, 0x41, 0x00, 0x28, 0x34, 0x00, 0x90, 0xab, 0x00, 0x94, 0xaa, 0x00,
	0x98, 0x01, 0x00, 0x30, 0x55, 0x00, 0x34, 0x55, 0x00, 0x38, 0x01, 0x00,
	0x140, 0x14, 0x00, 0x164, 0x34, 0x00, 0x3c, 0x01, 0x00, 0x1c, 0x04, 0x00,
	0x174, 0x16, 0x00, 0x1bc, 0x0f, 0x00, 0x170, 0xa0, 0x00, 0x11a4, 0x38, 0x00,
	0x10dc, 0x11, 0x00, 0x1160, 0xbf, 0x00, 0x1164, 0xbf, 0x00, 0x1168, 0xb7, 0x00,
	0x116c, 0xea, 0x00, 0x115c, 0x3f, 0x00, 0x1174, 0x5c, 0x00, 0x1178, 0x9c, 0x00,
	0x117c, 0x1a, 0x00, 0x1180, 0x89, 0x00, 0x1170, 0xdc, 0x00, 0x1188, 0x94, 0x00,
	0x118c, 0x5b, 0x00, 0x1190, 0x1a, 0x00, 0x1194, 0x89, 0x00, 0x10cc, 0x00, 0x00,
	0x1008, 0x09, 0x00, 0x1014, 0x05, 0x00, 0x104c, 0x08, 0x00, 0x1050, 0x08, 0x00,
	0x10d8, 0x0f, 0x00, 0x1118, 0x1c, 0x00, 0x10f8, 0x07, 0x00, 0x11f8, 0x08, 0x00,
	0x1600, 0x00, 0x00, 0xe84, 0x15, 0x00, 0xe90, 0x3f, 0x00, 0xee4, 0x02, 0x00,
	0xe40, 0x09, 0x00, 0xe3c, 0x15, 0x00, 0x19a4, 0x38, 0x00, 0x18dc, 0x11, 0x00,
	0x1960, 0xbf, 0x00, 0x1964, 0xbf, 0x00, 0x1968, 0xb7, 0x00, 0x196c, 0xea, 0x00,
	0x195c, 0x3f, 0x00, 0x1974, 0x5c, 0x00, 0x1978, 0x9c, 0x00, 0x197c, 0x1a, 0x00,
	0x1980, 0x89, 0x00, 0x1970, 0xdc, 0x00, 0x1988, 0x94, 0x00, 0x198c, 0x5b, 0x00,
	0x1990, 0x1a, 0x00, 0x1994, 0x89, 0x00, 0x18cc, 0x00, 0x00, 0x1808, 0x09, 0x00,
	0x1814, 0x05, 0x00, 0x184c, 0x08, 0x00, 0x1850, 0x08, 0x00, 0x18d8, 0x0f, 0x00,
	0x1918, 0x1c, 0x00, 0x18f8, 0x07, 0x00, 0x19f8, 0x08, 0x00, 0x1684, 0x15, 0x00,
	0x1690, 0x3f, 0x00, 0x16e4, 0x02, 0x00, 0x1640, 0x09, 0x00, 0x163c, 0x15, 0x00,
	0x2dc, 0x05, 0x00, 0x388, 0x77, 0x00, 0x398, 0x0b, 0x00, 0x6a4, 0x1e, 0x00,
	0x6f4, 0x27, 0x00, 0x3e0, 0x0f, 0x00, 0x60c, 0x1d, 0x00, 0x614, 0x07, 0x00,
	0x620, 0xc1, 0x00, 0x694, 0x00, 0x00, 0x3d0, 0x8c, 0x00, 0x368, 0x17, 0x00,
	0x370, 0x2e, 0x00, 0x200, 0x00, 0x00, 0x244, 0x03, 0x00,
};

static void
phy_init(void)
{
	for (unsigned i = 0; i < sizeof(phy_seq) / sizeof(phy_seq[0]); i += 3) {
		wr(phy + phy_seq[i], phy_seq[i + 1]);
		if (phy_seq[i + 2] != 0)
			sleep_us(phy_seq[i + 2]);
	}
	printf("pcie: PHY sequence done (%u writes), status %#x\n",
	    (unsigned)(sizeof(phy_seq) / sizeof(phy_seq[0]) / 3), rd(parf + PARF_PHY_STATUS));
	hakios_tl("tl: pcie phy-seq done phy=%#x\n", rd(parf + PARF_PHY_STATUS));
}

/* SerDes ready: the sequence's key writes stuck, and the PHY status bit went
 * clear (upstream fails the enable (-ENODEV) when it never does). False: the
 * SerDes itself never came out of power-down (refclk/analog power live in
 * the bootloader's half); nothing after this point can train. */
static bool
phy_serdes_ready(void)
{
	printf("pcie: SerDes state: 0x200=%#x (want 0), 0x240=%#x (want 3), 0x244=%#x (want 3)\n",
	    rd(phy + PHY_SW_RESET), rd(phy + PHY_POWER_DOWN), rd(phy + PHY_START_CTRL));
	hakios_tl("tl: pcie serdes sw=%#x pd=%#x start=%#x\n",
	    rd(phy + PHY_SW_RESET), rd(phy + PHY_POWER_DOWN), rd(phy + PHY_START_CTRL));
	/* rchng first: the sequence assumes this reference, the poll below
	 * only passes once it runs. Vote register: read, set, verify. */
	if (!(gcc_rd(GCC_RCHNG_VOTE) & GCC_RCHNG_BIT))
		gcc_wr(GCC_RCHNG_VOTE, gcc_rd(GCC_RCHNG_VOTE) | GCC_RCHNG_BIT);
	printf("pcie: rchng vote %#x halt %#x\n",
	    gcc_rd(GCC_RCHNG_VOTE), gcc_rd(GCC_RCHNG_HALT));
	if (!(gcc_rd(GCC_RCHNG_VOTE) & GCC_RCHNG_BIT)) {
		printf("pcie: rchng vote did not stick: SerDes has no reference\n");
		return false;
	}
	/* reference next: TCSRCC is hyp-gated (first read wedges the bus,
	 * verdict 11-10) so the SerDes reference can neither be verified nor
	 * enabled from HLOS; the poll below is expected to fail, cleanly. */
	for (int i = 0; i < PHY_READY_WAIT_MS / 10; i++) {
		if (!(rd(phy + PHY_STATUS) & PHY_STATUS_BIT))
			break;
		sleep_ms(10);
	}
	printf("pcie: SerDes PHY status %#x%s\n", rd(phy + PHY_STATUS),
	    rd(phy + PHY_STATUS) & PHY_STATUS_BIT ? ": NOT READY (PHY off)" : ": ready");
	hakios_tl("tl: pcie serdes status=%#x\n", rd(phy + PHY_STATUS));
	return !(rd(phy + PHY_STATUS) & PHY_STATUS_BIT);
}

/* ---- RPMh votes for the CNSS rails (v3 TCS layout, like the touch driver) --------------- */

#define SYN_CMD_DB_PHYS         0x81c60000UL
#define SYN_CMD_DB_SIZE         0x20000UL
#define SYN_RSC_PHYS            0x17a20000UL
#define SYN_RSC_SIZE            0x10000UL

static vm_offset_t pcie_rsc, pcie_db;

struct pcie_cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};
struct pcie_cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct pcie_cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};
struct pcie_cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};

static const struct {
	uint32_t wait, control, status, enable, msgid, addr, data, cmd_status, stride;
} pcie_rh_v3 = { 0x20, 0x24, 0x28, 0x2c, 0x34, 0x38, 0x3c, 0x40, 24 };

static uint32_t
pcie_rpmh_address(const char *name)
{
	const struct pcie_cmd_db_header *db = (const struct pcie_cmd_db_header *)pcie_db;
	char id[8] = { 0 };

	if (!db || db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c)
		return 0;
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct pcie_cmd_db_slave *slave = &db->slave[s];
		const struct pcie_cmd_db_entry *entry =
		    (const struct pcie_cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id == 0 || slave->header_offset >= SYN_CMD_DB_SIZE - 0x1000 || slave->count > 512)
			continue;
		for (unsigned i = 0; i < slave->count; i++)
			if (memcmp(entry[i].id, id, sizeof(id)) == 0)
				return entry[i].address;
	}
	return 0;
}

/* read-only command-DB survey (pcie_cmd_db=1): list every RPMh resource
 * id so clock/BCM names (rfclk*, xo, ...) need no guessing. No writes. */
static void
pcie_cmd_db_survey(void)
{
	uint32_t enabled = 0;
	const struct pcie_cmd_db_header *db = (const struct pcie_cmd_db_header *)pcie_db;

	PE_parse_boot_argn("pcie_cmd_db", &enabled, sizeof(enabled));
	if (enabled == 0)
		return;
	if (!db || db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		printf("pcie: cmd-db survey: database not mapped\n");
		return;
	}
	for (unsigned q = 0; q < 8; q++) {
		const struct pcie_cmd_db_slave *slave = &db->slave[q];
		const struct pcie_cmd_db_entry *entry;

		if (slave->id == 0 || slave->count > 512)
			continue;
		entry = (const struct pcie_cmd_db_entry *)(db->data + slave->header_offset);
		for (unsigned i = 0; i < slave->count; i++) {
			char id[9];

			memcpy(id, entry[i].id, 8);
			id[8] = 0;
			printf("pcie: cmd-db: %.8s at %#x len %u\n", id, entry[i].address, entry[i].length);
		}
	}
	printf("pcie: cmd-db survey done\n");
}

/* vote one VRM rail (voltage uV, HPM); true: RPMh says done */
static bool
pcie_vote_rail(const char *name, uint32_t uv)
{
	const uint32_t TCS = 0xd00;
	uint32_t base = pcie_rpmh_address(name);
	uint32_t addr[3] = { base + 0, base + 4, base + 8 };
	uint32_t data[3] = { uv / 1000, 1, 7 };
	const typeof(pcie_rh_v3) *L = &pcie_rh_v3;
	int chosen = -1;

	if (base == 0 || (base >> 16 & 0xf) != 4) {
		hakios_tl("tl: pcie rail %s: no VRM (%#x)\n", name, base);
		return false;
	}
	lck_mtx_lock(&hakios_rsc_lock);
	for (unsigned t = 0; t < 3; t++) {
		uint32_t b = TCS + t * 0x2a0;

		if (chosen < 0 && rd(pcie_rsc + b + L->status) != 0 &&
		    rd(pcie_rsc + b + L->control) == 0 && rd(pcie_rsc + b + L->enable) == 0)
			chosen = (int)t;
	}
	if (chosen < 0) {
		lck_mtx_unlock(&hakios_rsc_lock);
		hakios_tl("tl: pcie rail %s: no free TCS\n", name);
		return false;
	}
	{
	uint32_t b = TCS + (uint32_t)chosen * 0x2a0, bit = 1u << (unsigned)chosen, done = 0;

	wr(pcie_rsc + TCS + 0, rd(pcie_rsc + TCS + 0) & ~bit);
	for (unsigned i = 0; i < 3; i++) {
		uint32_t cmd = b + i * L->stride;

		wr(pcie_rsc + cmd + L->msgid, 0x10008 | 0x100);
		wr(pcie_rsc + cmd + L->addr, addr[i]);
		wr(pcie_rsc + cmd + L->data, data[i]);
	}
	wr(pcie_rsc + b + L->wait, 7);
	wr(pcie_rsc + b + L->enable, 7);
	wr(pcie_rsc + b + L->control, 0);
	wr(pcie_rsc + b + L->control, 1u << 16);
	wr(pcie_rsc + b + L->control, (1u << 16) | (1u << 24));
	for (int i = 0; i < 1000; i++) {
		bool all = true;

		for (unsigned c = 0; c < 3; c++) {
			uint32_t cs = rd(pcie_rsc + b + L->cmd_status + c * L->stride);

			all &= cs != 0xffffffffu && (cs & 0x10100u) == 0x10100u;
		}
		if (all && rd(pcie_rsc + b + L->status) != 0) {
			done = 1;
			break;
		}
		sleep_us(100);
	}
	wr(pcie_rsc + b + L->control, 1u << 16);
	wr(pcie_rsc + b + L->control, 0);
	wr(pcie_rsc + b + L->enable, 0);
	wr(pcie_rsc + b + L->wait, 0);
	wr(pcie_rsc + TCS + 8, bit);
	wr(pcie_rsc + TCS + 0, rd(pcie_rsc + TCS + 0) | 0);
	lck_mtx_unlock(&hakios_rsc_lock);
	hakios_tl("tl: pcie rail %s=%u %s\n", name, uv, done ? "on" : "TIMEOUT");
	return done != 0;
	}

}

/* vote one RPMh clock on (Linux clk-rpmh VRM enable: single waited write of 1
 * to the resource address). Used for the WCN7850 rf_clk (rfclka1): without it
 * the endpoint PMU never starts and training sits in DETECT. True: done. */
static bool
pcie_vote_clock(const char *name)
{
	const uint32_t TCS = 0xd00;
	uint32_t base = pcie_rpmh_address(name);
	const typeof(pcie_rh_v3) *L = &pcie_rh_v3;
	int chosen = -1;

	if (base == 0) {
		hakios_tl("tl: pcie clock %s: no resource\n", name);
		return false;
	}
	lck_mtx_lock(&hakios_rsc_lock);
	for (unsigned t = 0; t < 3; t++) {
		uint32_t b = TCS + t * 0x2a0;

		if (chosen < 0 && rd(pcie_rsc + b + L->status) != 0 &&
		    rd(pcie_rsc + b + L->control) == 0 && rd(pcie_rsc + b + L->enable) == 0)
			chosen = (int)t;
	}
	if (chosen < 0) {
		lck_mtx_unlock(&hakios_rsc_lock);
		hakios_tl("tl: pcie clock %s: no free TCS\n", name);
		return false;
	}
	{
	uint32_t b = TCS + (uint32_t)chosen * 0x2a0, bit = 1u << (unsigned)chosen, done = 0;

	wr(pcie_rsc + TCS + 0, rd(pcie_rsc + TCS + 0) & ~bit);
	wr(pcie_rsc + b + L->msgid, 0x10008 | 0x100);
	wr(pcie_rsc + b + L->addr, base);
	wr(pcie_rsc + b + L->data, 1);
	wr(pcie_rsc + b + L->wait, 1);
	wr(pcie_rsc + b + L->enable, 1);
	wr(pcie_rsc + b + L->control, 0);
	wr(pcie_rsc + b + L->control, 1u << 16);
	wr(pcie_rsc + b + L->control, (1u << 16) | (1u << 24));
	for (int i = 0; i < 1000; i++) {
		uint32_t cs = rd(pcie_rsc + b + L->cmd_status);

		if (cs != 0xffffffffu && (cs & 0x10100u) == 0x10100u && rd(pcie_rsc + b + L->status) != 0) {
			done = 1;
			break;
		}
		sleep_us(100);
	}
	wr(pcie_rsc + b + L->control, 1u << 16);
	wr(pcie_rsc + b + L->control, 0);
	wr(pcie_rsc + b + L->enable, 0);
	wr(pcie_rsc + b + L->wait, 0);
	wr(pcie_rsc + TCS + 8, bit);
	wr(pcie_rsc + TCS + 0, rd(pcie_rsc + TCS + 0) | 0);
	lck_mtx_unlock(&hakios_rsc_lock);
	printf("pcie: clock %s (%#x) %s\n", name, base, done ? "on" : "TIMEOUT");
	hakios_tl("tl: pcie clock %s %s\n", name, done ? "on" : "TIMEOUT");
	return done != 0;
	}
}

/* RF clock for the WCN7850 (downstream cnss rf_clk; Linux rpmhcc RPMH_RF_CLK1).
 * Default ON with pcie; pcie_rf_clk=0 skips it. */
static bool
pcie_rf_clock(void)
{
	uint32_t v = 1;

	if (PE_parse_boot_argn("pcie_rf_clk", &v, sizeof(v)) && v == 0) {
		printf("pcie: rf_clk: skipped by boot-arg\n");
		return true;
	}
	return pcie_vote_clock("rfclka1");
}


/* ---- AOP votes for the WLAN RF island (QMP mailbox, like the modem's) --------------- */
/*
 * The 8 RSC rails are the PDC rails by another name (dt qcom,cnss-kiwi vdd
 * configs and pdc_init_table upvals agree to the volt: s4i=smpi4@940000,
 * s2c=smpc2@976000, s3c=smpc3@916000, s6c=smpc6@1864000, s1c=smpc1@1316000,
 * l15B=ldob15@1800000, l3c=ldoc3@1200000; ldok6 is extra). Voltages alone do
 * not run the island: the PDC table goes to the AOP as QMP text (dmesg shows
 * the same strings from bt_aop_send_msg), which sequences the RF power
 * domain. Linux qmp_send over the AOSS mailbox; the modem driver speaks the
 * same mailbox, under the same lock. Only the five upvals are sent; the
 * dwnvals belong to a teardown this flow never does. l15B/l3c have no table
 * entries, so there is nothing to send for them.
 */
#define QMP_MAGIC               0x00
#define QMP_MAGIC_VALUE         0x4d41494c      /* "MAIL" */
#define QMP_VERSION             0x04
#define QMP_THEIR_LINK          0x0c
#define QMP_THEIR_LINK_ACK      0x10
#define QMP_THEIR_CHANNEL       0x14
#define QMP_THEIR_CHANNEL_ACK   0x18
#define QMP_OUR_LINK            0x24
#define QMP_OUR_LINK_ACK        0x28
#define QMP_OUR_CHANNEL         0x2c
#define QMP_OUR_CHANNEL_ACK     0x30
#define QMP_OUR_BOX_SIZE        0x34
#define QMP_OUR_BOX             0x38
#define QMP_UP                  0x0000ffffu
#define QMP_DOWN                0xffff0000u
#define QMP_MESSAGE             64

#define QMP_AOSS_BASE           0x0c300000UL
#define QMP_AOSS_SIZE           0x400UL
#define QMP_IPCC_BASE           0x00406000UL    /* the APPS side (modem/Wi-Fi/ADSP all use 0x406000
						 * through soc_ipcc; 0x408000 is the modem's own and hangs) */
#define QMP_IPCC_SIZE           0x1000UL
#define QMP_IPCC_SEND           0x0c
#define QMP_IPCC_AOP            0u              /* client 0, signal 0 */

static vm_offset_t qmp_aoss, qmp_ipcc, qmp_box; /* qmp_box 0: mailbox not open */

/* Wait for a mailbox word, at most 2 s (200 x 10 ms); announce what is waited
 * for and what came back, so any stuck point shows within one round. */
static bool
qmp_wait(uint32_t off, uint32_t v, const char *what)
{
	printf("pcie: AOP waiting for %s == %#x\n", what, v);
	for (int i = 0; i < 200; i++) {
		if (rd(qmp_aoss + off) == v) {
			printf("pcie: AOP %s == %#x\n", what, v);
			return true;
		}
		sleep_ms(10);
	}
	printf("pcie: AOP %s timed out, reads %#x\n", what, rd(qmp_aoss + off));
	return rd(qmp_aoss + off) == v;
}

static void
qmp_ring(void)
{
	wr(qmp_ipcc + QMP_IPCC_SEND, QMP_IPCC_AOP << 16 | 0);
}

/* Linux qmp_open: what is done already is found done. Lock held by caller. */
static bool
qmp_open(void)
{
	uint32_t box, size;

	if (qmp_box != 0)
		return true;
	if (qmp_aoss == 0)
		qmp_aoss = ml_io_map(QMP_AOSS_BASE, QMP_AOSS_SIZE);
	if (qmp_ipcc == 0)
		qmp_ipcc = ml_io_map(QMP_IPCC_BASE, QMP_IPCC_SIZE);
	printf("pcie: AOP mailbox %p/%p\n", qmp_aoss, qmp_ipcc);
	if (!qmp_aoss || !qmp_ipcc) {
		printf("pcie: AOP mailbox failed to map\n");
		return false;
	}
	printf("pcie: AOP magic %#x version %#x (want 0x4d41494c/1)\n",
	    rd(qmp_aoss + QMP_MAGIC), rd(qmp_aoss + QMP_VERSION));
	if (rd(qmp_aoss + QMP_MAGIC) != QMP_MAGIC_VALUE || rd(qmp_aoss + QMP_VERSION) != 1) {
		printf("pcie: not a mailbox this knows\n");
		return false;
	}
	box = rd(qmp_aoss + QMP_OUR_BOX);
	size = rd(qmp_aoss + QMP_OUR_BOX_SIZE);
	printf("pcie: AOP our box %#x size %#x\n", box, size);
	if (size < QMP_MESSAGE + 4 || box < 0x3c || box + size > QMP_AOSS_SIZE || (box & 3)) {
		printf("pcie: our mailbox is not where a message fits (%#x+%#x)\n", box, size);
		return false;
	}
	printf("pcie: AOP link/ch as found: our_link %#x ack %#x, our_ch %#x ack %#x, their_ch %#x\n",
	    rd(qmp_aoss + QMP_OUR_LINK), rd(qmp_aoss + QMP_OUR_LINK_ACK),
	    rd(qmp_aoss + QMP_OUR_CHANNEL), rd(qmp_aoss + QMP_OUR_CHANNEL_ACK),
	    rd(qmp_aoss + QMP_THEIR_CHANNEL));
	if (rd(qmp_aoss + QMP_OUR_LINK) == QMP_UP && rd(qmp_aoss + QMP_OUR_LINK_ACK) == QMP_UP &&
	    rd(qmp_aoss + QMP_OUR_CHANNEL) == QMP_UP && rd(qmp_aoss + QMP_THEIR_CHANNEL) == QMP_UP &&
	    rd(qmp_aoss + QMP_OUR_CHANNEL_ACK) == QMP_UP) {
		printf("pcie: AOP mailbox is open already\n");
		qmp_box = box;
		return true;
	}
	wr(qmp_aoss + QMP_THEIR_LINK_ACK, rd(qmp_aoss + QMP_THEIR_LINK));
	wr(qmp_aoss + QMP_OUR_LINK, QMP_UP);
	qmp_ring();
	if (!qmp_wait(QMP_OUR_LINK_ACK, QMP_UP, "our link ack")) {
		printf("pcie: AOP does not ack our link; taking ours down\n");
		wr(qmp_aoss + QMP_OUR_LINK, QMP_DOWN);
		qmp_ring();
		return false;
	}
	wr(qmp_aoss + QMP_OUR_CHANNEL, QMP_UP);
	qmp_ring();
	if (!qmp_wait(QMP_THEIR_CHANNEL, QMP_UP, "their channel")) {
		printf("pcie: AOP does not open its channel; taking ours down\n");
		wr(qmp_aoss + QMP_OUR_CHANNEL, QMP_DOWN);
		wr(qmp_aoss + QMP_OUR_LINK, QMP_DOWN);
		qmp_ring();
		return false;
	}
	wr(qmp_aoss + QMP_THEIR_CHANNEL_ACK, QMP_UP);
	qmp_ring();
	if (!qmp_wait(QMP_OUR_CHANNEL_ACK, QMP_UP, "our channel ack")) {
		printf("pcie: AOP does not ack our channel; taking ours down\n");
		wr(qmp_aoss + QMP_OUR_CHANNEL, QMP_DOWN);
		wr(qmp_aoss + QMP_OUR_LINK, QMP_DOWN);
		qmp_ring();
		return false;
	}
	printf("pcie: AOP mailbox is open\n");
	qmp_box = box;
	return true;
}

/* Linux qmp_send: text in, length word, doorbell, wait for taken. Lock held. */
static bool
qmp_send(const char *text)
{
	uint32_t words[QMP_MESSAGE / 4] = { 0 };

	strlcpy((char *)words, text, sizeof(words));
	printf("pcie: telling AOP \"%s\"\n", text);
	if (rd(qmp_aoss + qmp_box) != 0) {
		printf("pcie: AOP mailbox still holds %u bytes: not sent\n", rd(qmp_aoss + qmp_box));
		return false;
	}
	for (unsigned i = 0; i < QMP_MESSAGE / 4; i++)
		wr(qmp_aoss + qmp_box + 4 + 4 * i, words[i]);
	wr(qmp_aoss + qmp_box, QMP_MESSAGE);
	(void)rd(qmp_aoss + qmp_box);
	qmp_ring();
	if (!qmp_wait(qmp_box, 0, "message taken")) {
		printf("pcie: AOP does not take the message; taken back\n");
		wr(qmp_aoss + qmp_box, 0);
		return false;
	}
	printf("pcie: AOP has taken it\n");
	return true;
}

/* ---- link-state trace: does LTSSM ever leave DETECT after PERST? ---------------------
 * The survey prints one sample every 200 ms, which can miss a brief POLLING or
 * CONFIGURATION. Count every 10 ms sample's low byte so the post-mortem can
 * tell "endpoint never answered" from "trained, then fell back". With
 * pcie_link_trace=1 each transition is printed as it happens. Read-only: uses
 * the already-mapped parf window, touches no registers. */
static uint32_t ltssm_seen[256];
static uint32_t ltssm_samples;
static uint8_t ltssm_last = 0xff;

static void
ltssm_record(uint32_t raw)
{
	static uint32_t trace_enabled, trace_checked;
	uint8_t state = (uint8_t)(raw & 0xff);

	if (!trace_checked) {
		PE_parse_boot_argn("pcie_link_trace", &trace_enabled, sizeof(trace_enabled));
		trace_checked = 1;
	}
	ltssm_seen[state]++;
	ltssm_samples++;
	if (state != ltssm_last) {
		if (trace_enabled)
			printf("pcie: trace t+%ums: LTSSM %#x -> %#x (PHY %#x)\n",
			    ltssm_samples * 10, ltssm_last, state, rd(parf + PARF_PHY_STATUS));
		ltssm_last = state;
	}
}

static void
ltssm_report(void)
{
	printf("pcie: trace: %u samples over %u ms, states (low byte of LTSSM):",
	    ltssm_samples, ltssm_samples * 10);
	for (unsigned i = 0; i < 256; i++) {
		if (ltssm_seen[i] != 0)
			printf(" %#x x%u", i, ltssm_seen[i]);
	}
	printf("\n");
	printf("pcie: trace: low byte %#x=DETECT %#x=POLLING %#x=CONFIG %#x=L0; enable bit is %#x\n",
	    0x00, 0x01, 0x02, 0x11, PARF_LTSSM_EN);
}

/* The WLAN PDC upvals (dt qcom,pdc_init_table of qcom,cnss-kiwi). False: the
 * RF island is not sequenced; PERST must not go out into a dark endpoint. */
static bool
pcie_rf_power(void)
{
	static const char *const votes[] = {
		"{class: wlan_pdc, ss: rf, res: s3c.v, upval: 916}",
		"{class: wlan_pdc, ss: rf, res: s1c.v, upval: 1316}",
		"{class: wlan_pdc, ss: rf, res: s6c.v, upval: 1864}",
		"{class: wlan_pdc, ss: bb, res: s2c.v, upval: 976}",
		"{class: wlan_pdc, ss: bb, res: s4i.v, upval: 940}",
	};
	bool ok = false;

	lck_mtx_lock(&hakios_aop_mailbox_lock);
	if (!qmp_open())
		goto out;
	ok = true;
	for (unsigned i = 0; i < sizeof(votes) / sizeof(votes[0]); i++) {
		if (!qmp_send(votes[i])) {
			ok = false;
			break;
		}
	}
	hakios_tl("tl: pcie pdc %s\n", ok ? "voted" : "FAILED");
out:
	lck_mtx_unlock(&hakios_aop_mailbox_lock);
	return ok;
}

/* ---- pcie=7: SMMU bypass for the endpoint's RID (annibale) ------------------------------
 * The WCN7850 arrives as RID 0x100 (dt iommu-map 0x100 -> 0x1401); give that stream an
 * empty match register and make it pass untranslated. Default off: no SMMU write unless
 * pcie>=7 or pcie_smmu_bypass=1. */
#define PCIE_STREAM             0x0100u
#define PCIE_STREAM_MASK        0x0000u
struct pcie_block { const char *name; vm_offset_t phys; vm_size_t size; vm_offset_t base; };
static struct pcie_block pcie_apps_smmu = { "apps smmu", 0x15000000, 0x2000, 0 };
#define PCIE_SMMU_SCR0          0x000
#define PCIE_SMMU_IDR0          0x020
#define PCIE_SMMU_IDR1          0x024
#define PCIE_SMMU_SMR(n)        (0x800 + 4 * (n))
#define PCIE_SMMU_S2CR(n)       (0xc00 + 4 * (n))

static bool
pcie_smmu_bypass(void)
{
	uint32_t pcie_level = 0, enabled = 0, scr0, idr0, idr1, matches, free = ~0u;

	PE_parse_boot_argn("pcie", &pcie_level, sizeof(pcie_level));
	PE_parse_boot_argn("pcie_smmu_bypass", &enabled, sizeof(enabled));
	if (pcie_level >= 7) {
		enabled = 1;
	}
	if (enabled == 0) {
		return true;
	}
	lck_mtx_lock(&hakios_smmu_lock);
	if (pcie_apps_smmu.base == 0) {
		pcie_apps_smmu.base = ml_io_map(pcie_apps_smmu.phys, pcie_apps_smmu.size);
	}
	if (pcie_apps_smmu.base == 0) {
		printf("pcie: smmu bypass: apps smmu did not map\n");
		lck_mtx_unlock(&hakios_smmu_lock);
		return false;
	}
	scr0 = rd(pcie_apps_smmu.base + PCIE_SMMU_SCR0);
	idr0 = rd(pcie_apps_smmu.base + PCIE_SMMU_IDR0);
	idr1 = rd(pcie_apps_smmu.base + PCIE_SMMU_IDR1);
	matches = idr0 & 0xff;
	printf("pcie: smmu bypass: scr0 %#x, %u match registers, %u contexts, stream %#x mask %#x\n",
	    scr0, matches, idr1 & 0xff, PCIE_STREAM, PCIE_STREAM_MASK);
	for (uint32_t n = 0; n < matches && PCIE_SMMU_SMR(n) < 0xc00; n++) {
		uint32_t smr;
		bool wide = (scr0 & (1u << 3)) != 0;

		printf("pcie: smmu survey: reading match %u/%u\n", n, matches);
		smr = rd(pcie_apps_smmu.base + PCIE_SMMU_SMR(n));
		/* The valid bit lives in SMR for the 7-bit stream numbers this SMMU uses
		 * (scr0 bit 3 clear); do not read S2CR for every index, the high ones
		 * are hypervisor-owned and reading them faults. */
		if (!(smr >> 31)) {
			if (free == ~0u) {
				free = n;
			}
			continue;
		}
		{
			uint32_t stream = wide ? (smr & 0xffffu) : (smr & 0x7fffu);
			uint32_t mask = wide ? ((smr >> 16) & 0xffffu) : ((smr >> 16) & 0x7fffu);

			if (stream == PCIE_STREAM && mask == PCIE_STREAM_MASK) {
				printf("pcie: smmu survey: stream %#x already covered by match register %u (smr %#x); S2CR is not read\n",
				    PCIE_STREAM, n, smr);
			}
		}
	}
	if (free == ~0u) {
		printf("pcie: smmu bypass: all %u match registers are in use; no slot for stream %#x\n", matches, PCIE_STREAM);
		lck_mtx_unlock(&hakios_smmu_lock);
		return false;
	}
	if (free >= 64u) {
		printf("pcie: smmu bypass: first free match register %u is outside the safe low range; left alone\n", free);
		lck_mtx_unlock(&hakios_smmu_lock);
		return false;
	}
	wr(pcie_apps_smmu.base + PCIE_SMMU_SMR(free), (1u << 31) | (PCIE_STREAM_MASK << 16) | PCIE_STREAM);
	wr(pcie_apps_smmu.base + PCIE_SMMU_S2CR(free), 1u << 16);
	printf("pcie: smmu bypass: stream %#x installed in match register %u (smr %#x, s2cr %#x)\n", PCIE_STREAM, free,
	    rd(pcie_apps_smmu.base + PCIE_SMMU_SMR(free)), rd(pcie_apps_smmu.base + PCIE_SMMU_S2CR(free)));
	lck_mtx_unlock(&hakios_smmu_lock);
	return true;
}

/* ---- the probe thread ---------------------------------------------------------------- */

static void
pcie_thread(__unused void *parameter, __unused wait_result_t result)
{
	static const unsigned pins[] = { PIN_WLAN_EN, PIN_BT_EN, PIN_SW_CTRL, PIN_WLAN_SW_CTRL, PIN_CLKREQ, PIN_PERST, PIN_WAKE };
	uint32_t steps = 99;

	PE_parse_boot_argn("pcie_steps", &steps, sizeof(steps));
	hakios_tl("tl: pcie probe thread running\n");
	printf("pcie: probe thread running (pcie_steps=%u)\n", steps);

	/* checkpoints for the Gunyah RM investigation (12-05): 60 = here (before the
	 * scan), 61 = after the scan (before the hvc), 62 = after the hvc. Each hands
	 * control to the loader, where fastboot answers. */
	{
		uint64_t cp = 0;

		PE_parse_boot_argn("pcie_cp", &cp, sizeof(cp));
		if (cp != 0) {
			printf("pcie: checkpoint %llu (thread start)\n", (unsigned long long)cp);
			loader_checkpoint(cp);
		}
	}

	/* Gunyah Resource Manager (docs/gunyah.md): the GPU driver's method of asking
	 * the hypervisor for its granted resources. */
	{
		uint32_t rm_call = 0;

		PE_parse_boot_argn("gunyah_rm", &rm_call, sizeof(rm_call));
		if (rm_call) {
			uint64_t dram_base = 0;

			{
				boot_args *ba = (boot_args *)PE_state.bootArgs;

				if (ba != NULL) {
					dram_base = ba->physBase;
				}
			}
			/* 1) the CapIDs: the loader's device tree sat at 0x95cde0000
			 * (the loader log prints it): map that page and walk it for
			 * qcom,resource-manager-rpc's reg. */
			static uint64_t g_tx = 0, g_rx = 0;

			{
				vm_offset_t va = ml_io_map(0x95cde0000ULL, 0x1000);
				const uint8_t *dtp;

				printf("pcie: gunyah rm: mapped the loader's DT page: %p\n", (void *)va);
				if (va != 0) {
					dtp = (const uint8_t *)(uintptr_t)va;
					printf("pcie: gunyah rm: DT head: %02x %02x %02x %02x %02x %02x %02x %02x\n",
					    dtp[0], dtp[1], dtp[2], dtp[3], dtp[4], dtp[5], dtp[6], dtp[7]);
					if (dtp[0] == 0xd0 && dtp[1] == 0x0d && dtp[2] == 0xfe && dtp[3] == 0xed) {
						uint32_t tot = (uint32_t)dtp[0] << 24 | (uint32_t)dtp[1] << 16 |
						    (uint32_t)dtp[2] << 8 | dtp[3];
						uint32_t offs = (uint32_t)dtp[4] << 24 | (uint32_t)dtp[5] << 16 |
						    (uint32_t)dtp[6] << 8 | dtp[7];
						uint32_t stroff = (uint32_t)dtp[8] << 24 | (uint32_t)dtp[9] << 16 |
						    (uint32_t)dtp[10] << 8 | dtp[11];
						const uint8_t *pp = dtp + offs, *endp = dtp + tot;
						const uint8_t *st = dtp + stroff;
						const uint8_t *reg = NULL;

						if (tot >= 40 && tot <= 0x1000 && offs < tot && stroff < tot) {
							while (pp + 4 <= endp) {
								uint32_t tok = (uint32_t)pp[0] << 24 | (uint32_t)pp[1] << 16 |
								    (uint32_t)pp[2] << 8 | pp[3];
								const uint8_t *p = pp + 4;

								pp += 4;
								if (tok == 1) {
									size_t nl = 0;
									const uint8_t *nam = p;
									char nm[64];
									int is_rm = 0;

									while (nl < 64 && nam[nl] != 0 && (p + nl) < endp) {
										nl++;
									}
									memcpy(nm, nam, nl);
									nm[nl] = 0;
									is_rm = strncmp(nm, "qcom,resource-manager-rpc", 24) == 0;
									{
										const uint8_t *q = p + ((nl + 3) & ~3u);

										while (q + 8 <= endp) {
											uint32_t pn = (uint32_t)q[0] << 24 | (uint32_t)q[1] << 16 |
											    (uint32_t)q[2] << 8 | q[3];
											uint32_t pl = (uint32_t)q[4] << 24 | (uint32_t)q[5] << 16 |
											    (uint32_t)q[6] << 8 | q[7];
											const uint8_t *pdata = q + 8;

											q += 8 + ((pl + 3) & ~3u);
											if (pn == 0 && pl == 0) {
												break;
											}
											if (is_rm && strncmp((const char *)pdata, "reg", 4) == 0 && pl >= 16) {
												reg = pdata;
											}
										}
									}
								} else if (tok == 4 || tok == 9) {
									break;
								}
							}
						}
						if (reg != NULL) {
							g_tx = (uint64_t)reg[0] << 56 | (uint64_t)reg[1] << 48 |
							    (uint64_t)reg[2] << 40 | (uint64_t)reg[3] << 32;
							g_rx = (uint64_t)reg[4] << 56 | (uint64_t)reg[5] << 48 |
							    (uint64_t)reg[6] << 40 | (uint64_t)reg[7] << 32;
							printf("pcie: gunyah rm: OUR capids tx=%#llx rx=%#llx\n",
							    (unsigned long long)g_tx, (unsigned long long)g_rx);
						} else {
							printf("pcie: gunyah rm: the DT has no resource-manager node\n");
						}
					} else {
						printf("pcie: gunyah rm: the DT page is not an FDT (overwritten)\n");
					}
				} else {
					printf("pcie: gunyah rm: cannot map the DT page\n");
				}
			}
			/* checkpoint 61: after the scan (before the hvc): paused here,
			 * the scan's prints are in the log ring and a fetch reads them */
			{
				uint64_t cp2 = 0;

				PE_parse_boot_argn("pcie_cp2", &cp2, sizeof(cp2));
				if (cp2 != 0) {
					printf("pcie: checkpoint 2 (%llu)\n", (unsigned long long)cp2);
					loader_checkpoint(cp2);
				}
			}
			/* 2) the exchange itself: hvc 0x601B (send) / 0x601C (recv) */
			if (g_tx != 0 && g_rx != 0) {
				static uint8_t rm_tx[256] __attribute__((aligned(64)));
				static uint8_t rm_rx[256] __attribute__((aligned(64)));
				uint32_t vmid = 3, rc = 0xffffffffu, rsz = 0;

				printf("pcie: gunyah rm: exchange with tx=%#llx rx=%#llx vmid %u\n",
				    (unsigned long long)g_tx, (unsigned long long)g_rx, vmid);
				memset(rm_tx, 0, sizeof(rm_tx));
				rm_tx[0] = 0x21;      /* version 1 | header words 2 */
				rm_tx[1] = 0x01;      /* type REQUEST | fragments 0 */
				rm_tx[2] = 1; rm_tx[3] = 0;	/* seq = 1 */
				*(uint32_t *)(void *)(rm_tx + 4) = 0x56000020u;	/* VM_GET_HYP_RESOURCES */
				*(uint16_t *)(void *)(rm_tx + 8) = (uint16_t)vmid;
				{
					register uint64_t x0 __asm__("x0") = g_tx, x1 __asm__("x1") = 12;
					register uint64_t x2 __asm__("x2") = (uint64_t)(uintptr_t)rm_tx, x3 __asm__("x3") = 1, x4 __asm__("x4") = 0;
					__asm__ volatile ("hvc #0x601b" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4));
					rc = (uint32_t)x0;
				}
				printf("pcie: gunyah rm: send rc=%u\n", rc);
				for (int t = 0; t < 300 && !(rc == 0 && rsz > 0); t++) {
					{
						register uint64_t x0 __asm__("x0") = g_rx, x1 __asm__("x1") = (uint64_t)(uintptr_t)rm_rx;
						register uint64_t x2 __asm__("x2") = 240, x3 __asm__("x3") = 0, x4 __asm__("x4") = 0;
						__asm__ volatile ("hvc #0x601c" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4));
						rc = (uint32_t)x0; rsz = (uint32_t)x1;
					}
					for (volatile int d = 0; d < 4000000; d++) {
						;
					}
				}
				printf("pcie: gunyah rm: recv rc=%u size=%u\n", rc, rsz);
				{
					/* the results, re-printed after a wait: the kernel log is a
					 * ring and a fetch minutes later has wrapped the early prints */
					uint32_t err = 0xffffffffu, n = 0;
					uint64_t wait = 0;

					if (rc == 0 && rsz >= 20) {
						err = *(uint32_t *)(void *)(rm_rx + 12);
						n = *(uint32_t *)(void *)(rm_rx + 16);
					}
					PE_parse_boot_argn("pcie_wait", &wait, sizeof(wait));
					for (uint64_t t = 0; t < wait * 1000000ULL; t++) {
						for (volatile int d = 0; d < 40; d++) {
							;
						}
					}
					printf("pcie: gunyah rm: FINAL tx=%#llx rx=%#llx rc=%u size=%u err=%u entries=%u\n",
					    (unsigned long long)g_tx, (unsigned long long)g_rx, rc, rsz, err, n);
					if (!err && n > 0) {
						uint8_t *e = rm_rx + 20;

						for (uint32_t i = 0; i < n && (void *)e < rm_rx + rsz; i++) {
							printf("pcie: gunyah rm: [%u] type=%u partner=%u base=%#x%08x size=%#x%08x\n",
							    i, e[0], *(uint16_t *)(e + 2),
							    *(uint32_t *)(e + 16), *(uint32_t *)(e + 12),
							    *(uint32_t *)(e + 24), *(uint32_t *)(e + 20));
							e += 28;
						}
					} else if (rc != 0) {
						printf("pcie: gunyah rm: FAILED (rc=%u): the RM did not take our request\n", rc);
					}
				}
			} else {
				printf("pcie: gunyah rm: no CapIDs: the exchange is not attempted\n");
			}
			{
				uint64_t cp = 0, ret = 0;

				PE_parse_boot_argn("pcie_cp3", &cp, sizeof(cp));
				if (cp != 0) {
					printf("pcie: checkpoint %llu (after the exchange)\n", (unsigned long long)cp);
					loader_checkpoint(cp);
				}
				/* pcie_ret=1: the exchange is diagnostic-only; hand back now so the
				 * log with its results stages (a running kernel never stages). */
				PE_parse_boot_argn("pcie_ret", &ret, sizeof(ret));
				if (ret) {
					printf("pcie: over; back to the loader (pcie_ret)\n");
					loader_return();
				}
			}
		}
	}

	/* step 1: map PARF/PHY/dm_core/ELBI/pcie_sm, read link state (read-only) */
	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++)
		if (pins[i] < sizeof(pin_map) / sizeof(pin_map[0]))
			pin_map[pins[i]] = ml_io_map(PIN_PAGE(pins[i]), 0x1000);
	/* pcie=7: bypass the endpoint's stream in the apps SMMU (default off). */
	pcie_smmu_bypass();
	parf = ml_io_map(PCIE_PARF, PCIE_PARF_SIZE);
	phy = ml_io_map(PCIE_PHY, PCIE_PHY_SIZE);
	dmcore = ml_io_map(PCIE_DM_CORE, PCIE_DM_CORE_SIZE);
	elbi = ml_io_map(PCIE_ELBI, PCIE_ELBI_SIZE);
	pcie_sm = ml_io_map(PCIE_SM, PCIE_SM_SIZE);
	printf("pcie: step 1: pins 16/17/94/96 %s, PARF %p PHY %p DM %p ELBI %p SM %p\n",
	    pin_map[16] && pin_map[17] && pin_map[94] && pin_map[96] ? "mapped" : "MAP FAILED",
	    parf, phy, dmcore, elbi, pcie_sm);
	hakios_tl("tl: pcie pins=%d parf=%p phy=%p dm=%p elbi=%p sm=%p\n",
	    pin_map[16] && pin_map[17] && pin_map[94] && pin_map[96], parf, phy, dmcore, elbi, pcie_sm);
	if (!parf || !phy || !dmcore || !elbi || !pcie_sm) {
		printf("pcie: windows failed to map: no PCIe\n");
		goto out;
	}
	printf("pcie: PARF sys_ctrl %#x, LTSSM %#x, PHY status %#x (bit6 %s)\n",
	    rd(parf + PARF_VERSION), rd(parf + PARF_LTSSM), rd(parf + PARF_PHY_STATUS),
	    (rd(parf + PARF_PHY_STATUS) & PARF_PHY_STATUS_BIT) ? "on" : "OFF");
	printf("pcie: PARF as found: device_type %#x phy_ctrl %#x dbi %#x slv %#x wr_halt %#x int_mask %#x\n",
	    rd(parf + PARF_DEVICE_TYPE), rd(parf + PARF_PHY_CTRL), rd(parf + PARF_DBI_BASE_ADDR),
	    rd(parf + PARF_SLV_ADDR_SPACE_SIZE), rd(parf + PARF_AXI_MSTR_WR_ADDR_HALT),
	    rd(parf + PARF_INT_ALL_MASK));
	hakios_tl("tl: pcie parf-ver=%#x ltssm=%#x phy=%#x\n",
	    rd(parf + PARF_VERSION), rd(parf + PARF_LTSSM), rd(parf + PARF_PHY_STATUS));
	printf("pcie: pins as found: wlan_en cfg %#x/io %#x, bt_en cfg %#x/io %#x, perst cfg %#x/io %#x, wake cfg %#x/io %#x\n",
	    tlmm_rd(GPIO_CFG(16)), tlmm_rd(GPIO_IO(16)),
	    tlmm_rd(GPIO_CFG(17)), tlmm_rd(GPIO_IO(17)),
	    tlmm_rd(GPIO_CFG(94)), tlmm_rd(GPIO_IO(94)),
	    tlmm_rd(GPIO_CFG(96)), tlmm_rd(GPIO_IO(96)));
	hakios_tl("tl: pcie pins 16=%#x 94=%#x 96=%#x\n",
	    tlmm_rd(GPIO_CFG(16)), tlmm_rd(GPIO_CFG(94)), tlmm_rd(GPIO_CFG(96)));
	if (steps < 2)
		goto out;

	/* step 2: power the host side (port GDSCs, votes, resets); endpoint rails come later */
	gcc = ml_io_map(GCC_BASE, 0x80000);
	printf("pcie: step 2: gcc %p, gdsc pcie_0 %#x phy %#x\n", gcc,
	    gcc ? gcc_rd(GDSC_PCIE_0) : 0, gcc ? gcc_rd(GDSC_PCIE_0_PHY) : 0);
	hakios_tl("tl: pcie gcc=%p gdsc=%#x/%#x\n", gcc,
	    gcc ? gcc_rd(GDSC_PCIE_0) : 0, gcc ? gcc_rd(GDSC_PCIE_0_PHY) : 0);
	if (!gcc)
		goto out;
	/* PERST low first: the endpoint stays in reset while the host comes up (pci-msm
	 * asserts PERST across the bring-up and lets it out only for training). */
	tlmm_wr(GPIO_IO(PIN_PERST), 0);
	tlmm_wr(GPIO_CFG(PIN_PERST), GPIO_PERST_CFG);
	printf("pcie: step 2: PERST asserted (io %#x cfg %#x)\n",
	    tlmm_rd(GPIO_IO(PIN_PERST)), tlmm_rd(GPIO_CFG(PIN_PERST)));
	/* the port GDSC (dt qcom,gdsc gcc_pcie_0_gdsc) and the PHY GDSC (dt gdsc-phy-vdd-supply):
	 * collapse clear and power-on poll, the GPU CX GDSC's way */
	if (!gdsc_on(GDSC_PCIE_0, "pcie_0") || !gdsc_on(GDSC_PCIE_0_PHY, "pcie_0_phy"))
		goto out;
	/* CESTA state manager first (upstream loads its sequence at probe, before
	 * anything else; writing only after power is the safe equivalent here) */
	/* cesta_load() runs immediately before LTSSM (Linux cerro ltssm_enable). */
	/* votes: every pcie_0 branch (gcc-pineapple.c BITs 0-6) and resets pulsed
	 * (upstream msm_pcie_core_phy_reset asserts, waits 1 ms, deasserts; dt
	 * reset-names are gcc 3 and 6 = BCR 0x6b000 and 0x6c01c, verified). */
	gcc_wr(GCC_PCIE_VOTE, gcc_rd(GCC_PCIE_VOTE) | GCC_PCIE_VOTE_ALL);
	gcc_wr(GCC_PCIE_0_BCR, gcc_rd(GCC_PCIE_0_BCR) | 1u);
	gcc_wr(GCC_PCIE_0_PHY_BCR, gcc_rd(GCC_PCIE_0_PHY_BCR) | 1u);
	gcc_wr(GCC_PCIE_0_LINK_DOWN_BCR, gcc_rd(GCC_PCIE_0_LINK_DOWN_BCR) | 1u);
	gcc_wr(GCC_PCIE_0_NOCSR_BCR, gcc_rd(GCC_PCIE_0_NOCSR_BCR) | 1u);
	gcc_wr(GCC_PCIE_0_PHY_NOCSR_BCR, gcc_rd(GCC_PCIE_0_PHY_NOCSR_BCR) | 1u);
	sleep_ms(1);
	gcc_wr(GCC_PCIE_0_BCR, gcc_rd(GCC_PCIE_0_BCR) & ~1u);
	gcc_wr(GCC_PCIE_0_PHY_BCR, gcc_rd(GCC_PCIE_0_PHY_BCR) & ~1u);
	gcc_wr(GCC_PCIE_0_LINK_DOWN_BCR, gcc_rd(GCC_PCIE_0_LINK_DOWN_BCR) & ~1u);
	gcc_wr(GCC_PCIE_0_NOCSR_BCR, gcc_rd(GCC_PCIE_0_NOCSR_BCR) & ~1u);
	gcc_wr(GCC_PCIE_0_PHY_NOCSR_BCR, gcc_rd(GCC_PCIE_0_PHY_NOCSR_BCR) & ~1u);
	sleep_ms(5);
	printf("pcie: after power: votes %#x bcr %#x/%#x/%#x/%#x/%#x sys_ctrl %#x\n",
	    gcc_rd(GCC_PCIE_VOTE),
	    gcc_rd(GCC_PCIE_0_BCR), gcc_rd(GCC_PCIE_0_PHY_BCR),
	    gcc_rd(GCC_PCIE_0_LINK_DOWN_BCR), gcc_rd(GCC_PCIE_0_NOCSR_BCR),
	    gcc_rd(GCC_PCIE_0_PHY_NOCSR_BCR),
	    rd(parf + PARF_VERSION));
	hakios_tl("tl: pcie powered votes=%#x bcr=%#x/%#x\n",
	    gcc_rd(GCC_PCIE_VOTE), gcc_rd(GCC_PCIE_0_BCR), gcc_rd(GCC_PCIE_0_PHY_BCR));
	if ((gcc_rd(GCC_PCIE_0_BCR) | gcc_rd(GCC_PCIE_0_PHY_BCR) |
	    gcc_rd(GCC_PCIE_0_LINK_DOWN_BCR) | gcc_rd(GCC_PCIE_0_NOCSR_BCR) |
	    gcc_rd(GCC_PCIE_0_PHY_NOCSR_BCR)) & 1u) {
		printf("pcie: resets stuck asserted: not training into that\n");
		goto out;
	}
	/* branch clocks are vote-only (upstream enable_reg = 0x52008 for all of them;
	 * the halt regs are read-only status: never write them). The votes above are the
	 * enable; report the halt bits for diagnosis and go on regardless. */
	printf("pcie: halt slv_q2a %#x slv_axi %#x mstr_axi %#x cfg_ahb %#x aux %#x pipe %#x cnoc %#x\n",
	    gcc_rd(GCC_PCIE_0_SLV_Q2A_CBCR), gcc_rd(GCC_PCIE_0_SLV_AXI_CBCR),
	    gcc_rd(GCC_PCIE_0_MSTR_AXI_CBCR), gcc_rd(GCC_PCIE_0_CFG_AHB_CBCR),
	    gcc_rd(GCC_PCIE_0_AUX_CBCR), gcc_rd(GCC_PCIE_0_PIPE_CBCR),
	    gcc_rd(GCC_CNOC_PCIE_SF_AXI_CBCR));
	/* The DT-listed port clock (cnoc sf axi) gets a direct enable too: harmless if the
	 * vote already did it, informative if hyp gates it (write takes but OFF stays). */
	gcc_wr(GCC_CNOC_PCIE_SF_AXI_CBCR, gcc_rd(GCC_CNOC_PCIE_SF_AXI_CBCR) | 1u);
	printf("pcie: cnoc CBCR after direct enable %#x\n", gcc_rd(GCC_CNOC_PCIE_SF_AXI_CBCR));
	/* giulia stock: RCHNG RCG (0x6b05c) must be XO-sourced ((val&0x371f)==1) with
	 * HW_CLK_CTRL_MODE (bit20); the rate is otherwise wrong for the SerDes.
	 * Pipe mux (0x6b070[1:0]): 0 = PHY PIPE, 2 = safe XO. Switched to PHY. */
	{
		uint32_t rchng = gcc_rd(0x6b05c), cmd, mux;

		printf("pcie: RCHNG CFG %#x CMD %#x pipe_mux %#x\n",
		    rchng, gcc_rd(0x6b058), gcc_rd(0x6b070) & 0xffff);
	/* training-observed rate 0x100605 (CESTA D0 changes it there on working
	 * hardware); XO 0x100001 did not train either, rule it in or out. */
	if (rchng != 0xffffffffu && rchng != 0x100605u) {
		cmd = gcc_rd(0x6b058);
		if (cmd != 0xffffffffu && !(cmd & 1u)) {
			gcc_wr(0x6b05c, 0x100605u);
			if (gcc_rd(0x6b05c) == 0x100605u) {
				gcc_wr(0x6b058, cmd | 1u);
				for (unsigned t = 0; t < 500; t++) {
					cmd = gcc_rd(0x6b058);
					if (cmd == 0xffffffffu)
						break;
					if (!(cmd & 1u))
						break;
					sleep_us(1);
				}
			}
			printf("pcie: RCHNG rate set: CFG %#x CMD %#x\n",
			    gcc_rd(0x6b05c), gcc_rd(0x6b058));
		}
	}
	mux = gcc_rd(0x6b070);
	/* Pipe mux (single-parent phy_mux): 0 = PHY PIPE, 2 = safe XO.
	 * Training needs the PHY source; safe XO never trains. */
	if (mux != 0xffffffffu && (mux & 3u) != 0u) {
		gcc_wr(0x6b070, mux & ~3u);
		printf("pcie: pipe mux switched: %#x -> %#x\n", mux, gcc_rd(0x6b070));
		mux = gcc_rd(0x6b070);
	}
	printf("pcie: pipe mux %#x (want PHY source)\n", mux);
	hakios_tl("tl: pcie rchng=%#x pipe_mux=%#x\n", gcc_rd(0x6b05c), mux);
	}
	/* PARF for training (upstream msm_pcie_enable_link; l1 PM left alone:
	 * the DT has no l1-supported for this port) */
	wr(parf + PARF_DEVICE_TYPE, PARF_DEVICE_TYPE_RC);
	wr(parf + PARF_PHY_CTRL, rd(parf + PARF_PHY_CTRL) & ~1u);
	wr(parf + PARF_PHY_REFCLK, (rd(parf + PARF_PHY_REFCLK) & ~PARF_PHY_REFCLK_SSP_EN) | PARF_PHY_REFCLK_USE_PAD);
	/* Upstream 1_9_0 also programs DBI/ATU/ECAM bases + the slave-AXI
	 * blocker here (dbi 0x60000000, atu 0x60001000, ecam = dbi, blocker
	 * open). Tried 11-12: on this phone those writes collapse CPU access
	 * to the config windows (ELBI/DWC read 0xffffffff from then on;
	 * reverted). The ABL-left decode (DBI_BASE 0) is what keeps the
	 * windows readable, so leave all of them alone. */
	wr(parf + PARF_DBI_BASE_ADDR, 0);
	wr(parf + PARF_SYS_CTRL, PARF_SYS_CTRL_RC);
	wr(parf + PARF_PM_CTRL, rd(parf + PARF_PM_CTRL) & ~PARF_PM_CTRL_REQ_NOT_ENTR_L1);
	wr(parf + PARF_MHI_CLOCK_RESET_CTRL, rd(parf + PARF_MHI_CLOCK_RESET_CTRL) | (1u << 4));
	/* Linux cerro programs neither INT_ALL_MASK (0x22c), CFG_BITS_3 (0x2c4)
	 * nor the DWC lane skew: leave them at reset. */
	wr(parf + PARF_SLV_ADDR_SPACE_SIZE, PARF_SLV_ADDR_SIZE);
	wr(parf + PARF_AXI_MSTR_WR_ADDR_HALT, rd(parf + PARF_AXI_MSTR_WR_ADDR_HALT) | (1u << 31));
	printf("pcie: PARF programmed: device_type %#x phy_ctrl %#x dbi %#x sys_ctrl %#x slv %#x\n",
	    rd(parf + PARF_DEVICE_TYPE), rd(parf + PARF_PHY_CTRL), rd(parf + PARF_DBI_BASE_ADDR),
	    rd(parf + PARF_SYS_CTRL), rd(parf + PARF_SLV_ADDR_SPACE_SIZE));
	/* DWC generic init (Linux dw_pcie_setup/dw_pcie_setup_rc): the link trains
	 * only with PORT_LINK_CTRL DLE set; reset leaves it clear on this port.
	 * 0x710/0x80C/0x8BC live in the same dm_core window as the status reads.
	 * Width: this port is x2 (LNKCAP MLW reads x2), speed: hardware Gen3 kept. */
	wr(dmcore + 0x8BC, rd(dmcore + 0x8BC) | 1u);   /* DBI_RO_WR_EN */
	{
		uint32_t plc = rd(dmcore + 0x710);
		uint32_t lwsc = rd(dmcore + 0x80C);

		printf("pcie: DWC PORT_LINK_CTRL as found %#x LWSC %#x\n", plc, lwsc);
		plc &= ~(1u << 7);         /* Fast Link Mode off */
		plc |= (1u << 5);          /* DLL Link Enable: training needs this */
		plc &= ~0x3F0000u;         /* Link Capable */
		plc |= 0x30000u;           /* x2 lanes */
		wr(dmcore + 0x710, plc);
		wr(dmcore + 0x80C, lwsc | (1u << 17));    /* SPEED_CHANGE, like setup_rc */
		wr(dmcore + 0x8BC, rd(dmcore + 0x8BC) & ~1u);
		printf("pcie: DWC PORT_LINK_CTRL now %#x LWSC %#x\n",
		    rd(dmcore + 0x710), rd(dmcore + 0x80C));
	}
	/* the PHY (dt qcom,phy-sequence), SerDes ready poll, then start training
	 * (pci-msm sets LTSSM_EN; read-modify-write like its write_mask).
	 * Annibale order: the sleep clock (PMK8550 GPIO3, pcie_sleep_clock=board)
	 * is a SerDes reference, so it goes before the PHY sequence, not with the
	 * endpoint power in step 3 (probe-only until the SPMI GPIO PPID is known). */
	pcie_sleep_clock_board();
	/* CLKREQ/WAKE to the DT pinctrl-0 default: the EP's clkreq must reach
	 * the RC for refclk (doc PCIe page), so this runs with pcie on. */
	pcie_pinctrl_default();
	/* TCSRCC pcie_0 clkref (Xiaomi: offset 0xb1100). Default off; test with pcie_tcsrcc=1. */
	tcsr_clkref_on();
	/* Linux cerro: refclk comes from the pad, not SSP (PARF_PHY_REFCLK=USE_PAD). */
	wr(parf + PARF_PHY_REFCLK, (rd(parf + PARF_PHY_REFCLK) & ~PARF_PHY_REFCLK_SSP_EN) | PARF_PHY_REFCLK_USE_PAD);
	printf("pcie: PARF_PHY_REFCLK %#x (USE_PAD, !SSP)\n", rd(parf + PARF_PHY_REFCLK));
	/* Linux cerro (s5eo): CRM D0 + CESTA SEL + SM init immediately before LTSSM. */
	cerro_crm_d0();
	cerro_enable_cesta_parf();
	cesta_load();
	wr(parf + PARF_SYS_CTRL, PARF_SYS_CTRL_RC);
	phy_init();
	sleep_ms(PHY_STAB_MS);
	{
		uint32_t force = 0;

		PE_parse_boot_argn("pcie_force", &force, sizeof(force));
		if (!phy_serdes_ready() && !force) {
			printf("pcie: SerDes not ready and pcie_force=0: stopping before LTSSM (round-3 wall: status 0x41)\n");
			goto out;
		}
		if (force)
			printf("pcie: pcie_force=1: training and step 3 run although the SerDes reports not ready\n");
	}
	/* Linux cerro: no LTSSM while PERST asserted; training starts after
	 * endpoint power + PERST release + re-pulse (see step 3). */
	printf("pcie: host ready, LTSSM %#x (training after PERST)\n", rd(parf + PARF_LTSSM));
	if (steps < 3)
		goto out;

	/* step 3: CNSS rails through RPMh, wlan_en high, PERST out, poll the link to L0 */
	{
		uint64_t cp = 0;

		PE_parse_boot_argn("pcie_cp", &cp, sizeof(cp));
		if (cp != 0) {
			printf("pcie: checkpoint %llu: handing control back for fastboot\n",
			    (unsigned long long)cp);
			loader_checkpoint(cp);
		}
	}
	pcie_rsc = ml_io_map(SYN_RSC_PHYS, SYN_RSC_SIZE);
	pcie_db = ml_io_map_wcomb(SYN_CMD_DB_PHYS, SYN_CMD_DB_SIZE);
	hakios_tl("tl: pcie rsc=%p db=%p\n", pcie_rsc, pcie_db);
	pcie_cmd_db_survey();
	if (pcie_rsc && pcie_db) {
		static const struct { const char *name; uint32_t uv; } rails[] = {
			{ "smpi4", 940000 }, { "smpc2", 976000 }, { "smpc3", 916000 },
			{ "smpc6", 1864000 }, { "smpc1", 1316000 },
			{ "ldob15", 1800000 }, { "ldoc3", 1200000 }, { "ldok6", 1800000 },
			{ "ldoi1", 880000 }, { "ldoi3", 1200000 },
		};
		unsigned ok = 0;

		/* Annibale OL-CPR override (SM8750: S5F 954/S3G 1866 vs DT 932/1864).
		 * SM8650 values pending (shennong DT + CPR table); pcie_ol_cpr=1
		 * logs the request without changing votes until confirmed. */
		{
			uint32_t ol = 0, hpm = 0;

			PE_parse_boot_argn("pcie_ol_cpr", &ol, sizeof(ol));
			if (ol != 0)
				printf("pcie: ol_cpr requested: SM8650 table TODO, votes unchanged (DT values above)\n");
			PE_parse_boot_argn("pcie_smps_hpm", &hpm, sizeof(hpm));
			if (hpm != 0)
				printf("pcie: smps_hpm: votes already HPM (mode 1 in pcie_vote_rail), nothing extra\n");
		}
		for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++)
			ok += pcie_vote_rail(rails[i].name, rails[i].uv);
		hakios_tl("tl: pcie rails %u/10 on\n", ok);
	}
	/* giulia stock: SW18/WLAN_SW19 remain inputs (PDC wake-forwarding only);
	 * cerro pwrseq drives them, both enumerate, inputs are the safer recipe. */
	pcie_rf_clock();
	pcie_bt_en();
	/* wlan_en power-cycle (TB710FU/tb710fu-linux pwrseq fix): XBL/ABL can
	 * leave the WCN chip powered but unclocked with its ROM wedged; writing
	 * high to an already-high line is then a no-op and the chip never
	 * resets. With PERST still asserted and rails+RF clock up, drive low
	 * for a full PMU power cycle (their 2 ms was not enough against the
	 * bulk caps; 100 ms), then high, before PERST release and training.
	 * shennong 11-12: 100 ms tried, no link; 500 ms here (phone PMU bulk
	 * caps bigger) - PERST stays asserted throughout, so harmless. */
	tlmm_wr(GPIO_CFG(PIN_WLAN_EN), GPIO_WLAN_EN_CFG);
	tlmm_wr(GPIO_IO(PIN_WLAN_EN), 0);
	printf("pcie: wlan_en low for PMU power cycle (io %#x)\n",
	    tlmm_rd(GPIO_IO(PIN_WLAN_EN)));
	sleep_ms(500);
	tlmm_wr(GPIO_IO(PIN_WLAN_EN), 2);
	printf("pcie: wlan_en high (io %#x cfg %#x)\n",
	    tlmm_rd(GPIO_IO(PIN_WLAN_EN)), tlmm_rd(GPIO_CFG(PIN_WLAN_EN)));
	printf("pcie: wake after pinctrl default cfg %#x/io %#x\n",
	    tlmm_rd(GPIO_CFG(PIN_WAKE)), tlmm_rd(GPIO_IO(PIN_WAKE)));
	/* the RF island is sequenced by the AOP, not by voltages alone; without
	 * its votes PERST would go out into a dark endpoint */
	if (!pcie_rf_power())
		goto out;
	/* Linux cerro: 400 ms settle while PERST asserted (s5ea; s5dz +150 ms DNF). */
	sleep_ms(400);
	/* Linux cerro post_init order: endpoint powered -> CRM D0 + CESTA SEL +
	 * SM init + SYS_CTRL + phy sequence, all before PERST release. */
	cerro_crm_d0();
	cerro_enable_cesta_parf();
	cesta_load();
	wr(parf + PARF_SYS_CTRL, PARF_SYS_CTRL_RC);
	phy_init();
	sleep_ms(PHY_STAB_MS);
	if (!phy_serdes_ready())
		printf("pcie: SerDes not ready after post_init phy-seq (continuing to PERST anyway)\n");
	/* giulia stock: clear the BDF2SID table while PERST asserted and LTSSM idle,
	 * then 0x2c4 (clear 0, set 8), DBI 0x714 bit5, PARF 0x508/0x22c to 0. */
	{
		uint32_t sidcfg = rd(parf + 0x2c00);

		printf("pcie: SID cfg %#x LTSSM %#x PERST io %#x\n",
		    sidcfg, rd(parf + PARF_LTSSM), tlmm_rd(GPIO_IO(PIN_PERST)));
		if ((sidcfg & 1u) && !(rd(parf + PARF_LTSSM) & PARF_LTSSM_EN) &&
		    !(tlmm_rd(GPIO_IO(PIN_PERST)) & 3u)) {
			unsigned bad = 0;

			for (unsigned i = 0; i < 256; i++) {
				wr(parf + 0x2000 + 4 * i, 0);
				if (rd(parf + 0x2000 + 4 * i) != 0)
					bad++;
			}
			printf("pcie: SID table cleared, bad words %u\n", bad);
		}
	}
	sleep_ms(10);
	wr(parf + 0x2c4, (rd(parf + 0x2c4) & ~1u) | (1u << 8));
	wr(dmcore + 0x714, rd(dmcore + 0x714) | (1u << 5));
	wr(parf + 0x508, 0);
	wr(parf + PARF_INT_ALL_MASK, 0);
	printf("pcie: stock regs: 2c4 %#x 714 %#x 508 %#x 22c %#x\n",
	    rd(parf + 0x2c4), rd(dmcore + 0x714), rd(parf + 0x508),
	    rd(parf + PARF_INT_ALL_MASK));
	/* power stable before PERST goes out (CEM T_PVPERL 100 ms; the old 10 ms is short) */
	sleep_ms(PERST_LOW_MS);
	tlmm_wr(GPIO_IO(PIN_PERST), 2);
	printf("pcie: PERST released (io %#x cfg %#x)\n",
	    tlmm_rd(GPIO_IO(PIN_PERST)), tlmm_rd(GPIO_CFG(PIN_PERST)));
	sleep_ms(50);
	/* Linux cerro s5ee: extra PERST assert/deassert cycle (AOSP pulses PERST
	 * around power/link bring-up). */
	tlmm_wr(GPIO_IO(PIN_PERST), 0);
	sleep_ms(100);
	tlmm_wr(GPIO_IO(PIN_PERST), 2);
	sleep_ms(100);
	printf("pcie: PERST re-pulse done (io %#x cfg %#x)\n",
	    tlmm_rd(GPIO_IO(PIN_PERST)), tlmm_rd(GPIO_CFG(PIN_PERST)));
	/* Linux cerro 2_3_2_ltssm_enable: CRM D0 + CESTA SEL + SM init
	 * immediately before LTSSM_EN (AOSP order). */
	cerro_crm_d0();
	cerro_enable_cesta_parf();
	cesta_load();
	/* stock link config (giulia pci-msm): LWSC width, GEN3 EQ, secondary
	 * preset, DEVCTL MRRS. Plain DBI writes like stock (no RO unlock needed
	 * for these); secondary cap absent is logged, not fatal. */
	{
		uint32_t cap = rd(dmcore + 0x7c), port = rd(dmcore + 0x710);
		uint32_t width = (cap >> 4) & 63u;

		printf("pcie: link config: cap %#x width %u port %#x\n", cap, width, port);
		wr(dmcore + 0x80c, (rd(dmcore + 0x80c) & ~0x1f00u) | 0x100u);
		wr(dmcore + 0x890, rd(dmcore + 0x890) & ~(3u << 24));
		wr(dmcore + 0x8a8, rd(dmcore + 0x8a8) & ~0xffff00u);
		wr(dmcore + 0x890, rd(dmcore + 0x890) & ~1u);
		wr(dmcore + 0x8ac, rd(dmcore + 0x8ac) & ~31u);
		{
			uint32_t off = 0x100, header;
			unsigned found = 0;

			for (unsigned n = 0; n < 120; n++) {
				if (off < 0x100 || off > 0xffc || (off & 3))
					break;
				header = rd(dmcore + off);
				if (header == 0 || header == 0xffffffffu)
					break;
				if ((header & 0xffffu) == 0x19u) {
					found = off;
					break;
				}
				{
					uint32_t next = (header >> 20) & 0xfffu;

					if (next == off)
						break;
					off = next;
				}
			}
			if (found && found <= 0xff0) {
				wr(dmcore + found + 12, 0x55555555u);
				printf("pcie: link config: secondary cap %#x preset %#x\n",
				    found, rd(dmcore + found + 12));
			} else {
				printf("pcie: link config: no secondary cap (off %#x)\n", found);
			}
		}
		wr(dmcore + 0x78, (rd(dmcore + 0x78) & 0x8fffu) | 0x5000u);
		/* pcie_gen1=1: train at Gen1 first (LNKCTL2 target speed 2.5 GT/s).
		 * Default keeps the hardware Gen3. Signal-integrity probe for a
		 * link that never leaves Detect. */
		{
			uint32_t gen1 = 0;

			PE_parse_boot_argn("pcie_gen1", &gen1, sizeof(gen1));
			if (gen1) {
				wr(dmcore + 0xa0, (rd(dmcore + 0xa0) & ~0xfu) | 0x1u);
				printf("pcie: link config: Gen1 target forced (lnkctl2 %#x)\n",
				    rd(dmcore + 0xa0));
			}
		}
		printf("pcie: link config: lwsc %#x devctl %#x\n",
		    rd(dmcore + 0x80c), rd(dmcore + 0x78) & 0xffffu);
	}
	/* enable training now the endpoint is out of reset, then poll what
	 * upstream polls: ELBI link-up (bit10) and DWC DLL active (dm_core 0x80
	 * bit29). Upstream polls 20x5 ms; 200x10 ms here is only more patient. */
	wr(parf + PARF_LTSSM, rd(parf + PARF_LTSSM) | PARF_LTSSM_EN);
	printf("pcie: LTSSM enabled, %#x\n", rd(parf + PARF_LTSSM));
	for (unsigned attempt = 0; ; attempt++) {
		if (attempt > 0) {
			/* downstream re-asserts PERST and retries training on failure */
			tlmm_wr(GPIO_IO(PIN_PERST), 0);
			sleep_ms(100);
			tlmm_wr(GPIO_IO(PIN_PERST), 2);
			sleep_ms(100);
			wr(parf + PARF_LTSSM, rd(parf + PARF_LTSSM) | PARF_LTSSM_EN);
			printf("pcie: retraining attempt %u, LTSSM %#x\n", attempt,
			    rd(parf + PARF_LTSSM));
		}
		for (unsigned t = 0; t < 200; t++) {
			sleep_ms(10);
			ltssm_record(rd(parf + PARF_LTSSM));
			if ((t % 20) == 0) {
				printf("pcie: training a%u t+%ums: LTSSM %#x ELBI %#x DLL %#x\n", attempt, t * 10,
				    rd(parf + PARF_LTSSM), rd(elbi + ELBI_SYS_STTS),
				    rd(dmcore + DM_CAP_LINKCTRLSTATUS));
			}
			if ((rd(elbi + ELBI_SYS_STTS) & ELBI_LINK_UP) &&
			    (rd(dmcore + DM_CAP_LINKCTRLSTATUS) & DM_DLL_ACTIVE))
				break;
		}
		if ((rd(elbi + ELBI_SYS_STTS) & ELBI_LINK_UP) &&
		    (rd(dmcore + DM_CAP_LINKCTRLSTATUS) & DM_DLL_ACTIVE))
			break;
		if (attempt >= 2)
			break;
	}
	/* late check: the thread is ending but LTSSM stays enabled; catch a slow EP */
	sleep_ms(30000);
	printf("pcie: late check: LTSSM %#x ELBI %#x DLL %#x\n",
	    rd(parf + PARF_LTSSM), rd(elbi + ELBI_SYS_STTS),
	    rd(dmcore + DM_CAP_LINKCTRLSTATUS));
	ltssm_report();
	hakios_tl("tl: pcie after PERST ltssm=%#x phy=%#x elbi=%#x dll=%#x\n",
	    rd(parf + PARF_LTSSM), rd(parf + PARF_PHY_STATUS),
	    rd(elbi + ELBI_SYS_STTS), rd(dmcore + DM_CAP_LINKCTRLSTATUS));
	printf("pcie: pins at end: wlan_en %#x/%#x bt %#x/%#x sw18 %#x/%#x sw19 %#x/%#x clkreq %#x/%#x perst %#x/%#x\n",
	    tlmm_rd(GPIO_IO(PIN_WLAN_EN)), tlmm_rd(GPIO_CFG(PIN_WLAN_EN)),
	    tlmm_rd(GPIO_IO(PIN_BT_EN)), tlmm_rd(GPIO_CFG(PIN_BT_EN)),
	    tlmm_rd(GPIO_IO(PIN_SW_CTRL)), tlmm_rd(GPIO_CFG(PIN_SW_CTRL)),
	    tlmm_rd(GPIO_IO(PIN_WLAN_SW_CTRL)), tlmm_rd(GPIO_CFG(PIN_WLAN_SW_CTRL)),
	    tlmm_rd(pin_map[95] + 4), tlmm_rd(pin_map[95] + 0),
	    tlmm_rd(GPIO_IO(PIN_PERST)), tlmm_rd(GPIO_CFG(PIN_PERST)));
	printf("pcie: step 3 done: LTSSM %#x PHY %#x ELBI %#x DLL %#x\n",
	    rd(parf + PARF_LTSSM), rd(parf + PARF_PHY_STATUS),
	    rd(elbi + ELBI_SYS_STTS), rd(dmcore + DM_CAP_LINKCTRLSTATUS));
	if (!(rd(elbi + ELBI_SYS_STTS) & ELBI_LINK_UP) ||
	    !(rd(dmcore + DM_CAP_LINKCTRLSTATUS) & DM_DLL_ACTIVE)) {
		/* read-only probes for the next suspect, one line each: a hung
		 * read wedges the bus, so each value is printed before the next
		 * read runs. Proven-readable first (0x80), pcie_sm last (its
		 * zeros mean the SM FSM was never kicked: no CESTA D0 runs
		 * here; upstream runs it before the resets, so a PHY that is
		 * ready but unreachable is the CESTA case). */
		printf("pcie: link is down: dll %#x (want bit29)\n",
		    rd(dmcore + DM_CAP_LINKCTRLSTATUS));
		printf("pcie: link is down: lnkcap %#x\n", rd(dmcore + DM_LNKCAP));
		printf("pcie: link is down: lnksta %#x\n", (rd(dmcore + DM_CAP_LINKCTRLSTATUS) >> DM_LNKSTA_SHIFT) & 0xffff);
		printf("pcie: link is down: aux_freq %#x (want 0x14)\n",
		    rd(dmcore + DM_AUX_CLK_FREQ));
		printf("pcie: link is down: elbi_ctrl %#x elbi_stts %#x\n",
		    rd(elbi + ELBI_SYS_CTRL), rd(elbi + ELBI_SYS_STTS));
		printf("pcie: link is down: dwc port_link_ctrl %#x misc %#x gen2 %#x\n",
		    rd(dmcore + DM_PORT_LINK_CTRL), rd(dmcore + DM_MISC_CTRL),
		    rd(dmcore + DM_GEN2_CTRL));
		printf("pcie: link is down: sm_dbg0 %#x\n", rd(pcie_sm + SM_DBG0));
		/* AOSP gold-style dump (read-only): PARF key regs, PHY head, SM. */
		printf("pcie: gold parf: 00=%#x 10=%#x 14=%#x 18=%#x 1c=%#x 20=%#x 28=%#x 2c=%#x\n",
		    rd(parf + 0x00), rd(parf + 0x10), rd(parf + 0x14), rd(parf + 0x18),
		    rd(parf + 0x1c), rd(parf + 0x20), rd(parf + 0x28), rd(parf + 0x2c));
		printf("pcie: gold parf: 30=%#x 40=%#x 4c=%#x 50=%#x 1b0=%#x 1b4=%#x 1b8=%#x 1bc=%#x\n",
		    rd(parf + 0x30), rd(parf + 0x40), rd(parf + 0x4c), rd(parf + 0x50),
		    rd(parf + 0x1b0), rd(parf + 0x1b4), rd(parf + 0x1b8), rd(parf + 0x1bc));
		printf("pcie: gold parf: 214=%#x 240=%#x 2b0=%#x 350=%#x 358=%#x 648=%#x 64c=%#x\n",
		    rd(parf + 0x214), rd(parf + 0x240), rd(parf + 0x2b0), rd(parf + 0x350),
		    rd(parf + 0x358), rd(parf + 0x648), rd(parf + 0x64c));
		printf("pcie: gold phy: 00=%#x 04=%#x 08=%#x 0c=%#x 10=%#x 14=%#x 18=%#x 1c=%#x\n",
		    rd(phy + 0x00), rd(phy + 0x04), rd(phy + 0x08), rd(phy + 0x0c),
		    rd(phy + 0x10), rd(phy + 0x14), rd(phy + 0x18), rd(phy + 0x1c));
		printf("pcie: gold phy: 20=%#x 24=%#x 28=%#x 2c=%#x 200=%#x 240=%#x 244=%#x\n",
		    rd(phy + 0x20), rd(phy + 0x24), rd(phy + 0x28), rd(phy + 0x2c),
		    rd(phy + 0x200), rd(phy + 0x240), rd(phy + 0x244));
		printf("pcie: gold phy lock: 1f8=%#x 214=%#x 218=%#x 21c=%#x\n",
		    rd(phy + 0x1f8), rd(phy + 0x214), rd(phy + 0x218), rd(phy + 0x21c));
		printf("pcie: dbg parf: 24=%#x 28=%#x 224=%#x 500=%#x 4d0=%#x 4d4=%#x 3c0=%#x 630=%#x 230=%#x\n",
		    rd(parf + 0x24), rd(parf + 0x28), rd(parf + 0x224), rd(parf + 0x500),
		    rd(parf + 0x4d0), rd(parf + 0x4d4), rd(parf + 0x3c0), rd(parf + 0x630),
		    rd(parf + 0x230));
		printf("pcie: dbg dbi: 104=%#x 110=%#x 1f4=%#x 730=%#x 734=%#x 738=%#x 73c=%#x\n",
		    rd(dmcore + 0x104), rd(dmcore + 0x110), rd(dmcore + 0x1f4), rd(dmcore + 0x730),
		    rd(dmcore + 0x734), rd(dmcore + 0x738), rd(dmcore + 0x73c));
		printf("pcie: dbg sm: 1050=%#x 1058=%#x 1060=%#x 1068=%#x 1070=%#x 1078=%#x 1080=%#x\n",
		    rd(pcie_sm + 0x1050), rd(pcie_sm + 0x1058), rd(pcie_sm + 0x1060), rd(pcie_sm + 0x1068),
		    rd(pcie_sm + 0x1070), rd(pcie_sm + 0x1078), rd(pcie_sm + 0x1080));
		printf("pcie: dbg sm: 1094=%#x 1098=%#x 109c=%#x\n",
		    rd(pcie_sm + 0x1094), rd(pcie_sm + 0x1098), rd(pcie_sm + 0x109c));
		printf("pcie: dbg phy2: 1cc=%#x 1d0=%#x 1d4=%#x 1d8=%#x 1dc=%#x 1e0=%#x 1e4=%#x 1f8=%#x\n",
		    rd(phy + 0x1cc), rd(phy + 0x1d0), rd(phy + 0x1d4), rd(phy + 0x1d8),
		    rd(phy + 0x1dc), rd(phy + 0x1e0), rd(phy + 0x1e4), rd(phy + 0x1f8));
		printf("pcie: dbg phy2: 11e0=%#x 19e0=%#x a00=%#x 1200=%#x c20=%#x 1420=%#x\n",
		    rd(phy + 0x11e0), rd(phy + 0x19e0), rd(phy + 0xa00), rd(phy + 0x1200),
		    rd(phy + 0xc20), rd(phy + 0x1420));
		printf("pcie: dbg dbi0: vendor=%#x\n", rd(dmcore + 0x0));
		printf("pcie: gold sm: 00=%#x 04=%#x 08=%#x 0c=%#x 1000=%#x 1040=%#x 1048=%#x 1088=%#x 1090=%#x 4040=%#x 4048=%#x\n",
		    rd(pcie_sm + 0x00), rd(pcie_sm + 0x04), rd(pcie_sm + 0x08), rd(pcie_sm + 0x0c),
		    rd(pcie_sm + 0x1000), rd(pcie_sm + 0x1040), rd(pcie_sm + 0x1048),
		    rd(pcie_sm + 0x1088), rd(pcie_sm + 0x1090),
		    rd(pcie_sm + 0x4040), rd(pcie_sm + 0x4048));
		printf("pcie: link is down: sm_dbg1/start %#x/%#x\n",
		    rd(pcie_sm + SM_DBG1), rd(pcie_sm + SM_START));
		printf("pcie: no ECAM (the Wi-Fi gate wants LTSSM %#x + PHY bit6)\n", PARF_LTSSM_UP);
	/* EP-alive test: wlan_en low should release CLKREQ# if the EP drives it.
	 * If CLKREQ# stays low unpowered, it is a board pull-down, not the EP. */
	tlmm_wr(GPIO_IO(PIN_WLAN_EN), 0);
	sleep_ms(500);
	printf("pcie: ep-alive: wlan_en low, clkreq io %#x (high = was EP)\n",
	    tlmm_rd(pin_map[95] + 4));
	tlmm_wr(GPIO_IO(PIN_WLAN_EN), 2);
	sleep_ms(500);
	printf("pcie: ep-alive: wlan_en high, clkreq io %#x\n",
	    tlmm_rd(pin_map[95] + 4));
	/* EP power test: drop all rails; if CLKREQ# was the EP, it releases. */
	{
		static const struct { const char *name; uint32_t uv; } all[] = {
			{ "smpi4", 940000 }, { "smpc2", 976000 }, { "smpc3", 916000 },
			{ "smpc6", 1864000 }, { "smpc1", 1316000 },
			{ "ldob15", 1800000 }, { "ldoc3", 1200000 }, { "ldok6", 1800000 },
			{ "ldoi1", 880000 }, { "ldoi3", 1200000 },
		};
		unsigned i;

		for (i = 0; i < sizeof(all) / sizeof(all[0]); i++)
			pcie_vote_rail(all[i].name, 0);
		sleep_ms(500);
		printf("pcie: ep-alive: rails off, clkreq io %#x (high was EP)\n",
		    tlmm_rd(pin_map[95] + 4));
		for (i = 0; i < sizeof(all) / sizeof(all[0]); i++)
			pcie_vote_rail(all[i].name, all[i].uv);
		sleep_ms(500);
		printf("pcie: ep-alive: rails restored, clkreq io %#x\n",
		    tlmm_rd(pin_map[95] + 4));
		/* Pin-follow test: does gpio95 follow the SoC pull?
		 * pull-down -> expect 0; pull-up -> 1 if floating/EP-off,
		 * 0 if something (EP/board) holds it low. */
		tlmm_wr(pin_map[95] + 0, 0x5u);
		sleep_ms(200);
		printf("pcie: ep-alive: pull-down, clkreq io %#x\n",
		    tlmm_rd(pin_map[95] + 4));
		tlmm_wr(pin_map[95] + 0, 0x7u);
		sleep_ms(200);
		printf("pcie: ep-alive: pull-up, clkreq io %#x\n",
		    tlmm_rd(pin_map[95] + 4));
		/* PERST toggle: a live EP reacts to reset on its status pins.
		 * PERST low (asserted) first, then released again. */
		tlmm_wr(GPIO_IO(PIN_PERST), 0);
		sleep_ms(500);
		printf("pcie: ep-alive: perst asserted, clkreq io %#x\n",
		    tlmm_rd(pin_map[95] + 4));
		tlmm_wr(GPIO_IO(PIN_PERST), 2);
		sleep_ms(500);
		printf("pcie: ep-alive: perst released, clkreq io %#x\n",
		    tlmm_rd(pin_map[95] + 4));
	}
		goto out;
	}
	if (steps < 4)
		goto out;

	/* step 4: ECAM vendor/device (link-gated: a configuration read with the endpoint
	 * absent aborts this SoC; the Wi-Fi driver's step_cnss_probe keeps the same gate) */
	{
	vm_offset_t conf = ml_io_map(PCIE_CONF, PCIE_CONF_SIZE);
	uint32_t ids;

	printf("pcie: step 4: conf %p\n", conf);
	if (!conf)
		goto out;
	ids = rd(conf + ECAM_VENDOR_DEVICE);
	printf("pcie: ECAM vendor/device %#x (vendor %#x device %#x), class %#x BAR0 %#x/%#x\n",
	    ids, ids & 0xffff, ids >> 16, rd(conf + ECAM_CLASS) >> 8,
	    rd(conf + ECAM_BAR0_LO), rd(conf + ECAM_BAR0_HI));
	hakios_tl("tl: pcie ecam=%#x bar0=%#x/%#x\n",
	    ids, rd(conf + ECAM_BAR0_LO), rd(conf + ECAM_BAR0_HI));
	if ((ids & 0xffff) != PCI_VENDOR_QCOM || ids >> 16 != PCI_DEVICE_WCN7850)
		printf("pcie: that is not a WCN7850 (want 0x17cb/0x1107)\n");
	else
		printf("pcie: THE ENDPOINT IS A WCN7850 (0x17cb/0x1107)\n");
	}
out:
	{
		uint32_t only = 0;

		if (PE_parse_boot_argn("pcie_return", &only, sizeof(only)) && only) {
		printf("pcie: over; back to the loader (pcie_return)\n");
		loader_return();
		}
	}
	thread_terminate(current_thread());
}

void
hakios_pcie_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("pcie", &enabled, sizeof(enabled)) || !enabled)
		return;
	if (kernel_thread_start(pcie_thread, NULL, &thread) == KERN_SUCCESS)
		thread_deallocate(thread);
}
