/*
 * The GPU of the Xiaomi 14 Pro (shennong), an Adreno 750 (SM8650 "pineapple", gen7), woken step
 * by step up to a picture that it fills and the panel shows. Every address below belongs to this phone,
 * and nothing here is
 * touched unless a boot-arg asks for it.
 *
 * Boot-arg gpu=1, on the phone and with the GPU's firmware in the small image: the GPU is
 * started while the system starts and kept for the window server to draw with (the service
 * HakiosGPU; "the GPU kept on" below). Should a step fail, one line says which, and the system
 * draws in software as it does without the boot-arg.
 *
 * The steps are how this was found out, and they stay for looking: how much of the GPU a kernel
 * under Qualcomm's hypervisor may reach was not known, and an access the hypervisor does not
 * like ends the run, at once or a quarter of a minute later, and often without a word. adreno=N
 * performs steps 1 to N and stops; a step says what it is about to touch before it touches it
 * and what it found after, reads come before writes, and a step that does not find what it
 * needs ends the sequence instead of going on blind.
 *
 *   1  reads   what feeds the GPU from outside: its clocks in the global clock controller, and
 *              the names RPMh knows its supplies by
 *   2  reads   the fuses that say which GPU this is
 *   3  reads   the GPU's own clock controller, as the boot loader left it
 *   4  writes  the "CX" power switch on: the half of the GPU block that is not the 3D core --
 *              the power management processor ("GMU"), the bus interface, the GPU's SMMU
 *   5  writes  the clocks of that half on, and measures with the SoC's frequency counter whether
 *              they run: the control register of one of them does not say
 *   6  reads   the first words from the GPU block itself: registers of the GMU (among them a
 *              counter that should be seen counting) and of the bus interface
 *   7  reads   the GMU's own channel to RPMh
 *   8  reads   the SMMU in front of the GPU: its ID registers, and which stream goes where
 *   9  reads   that SMMU's first translation context
 *  10  writes  two words into the GMU's memory and reads them back: the way its firmware goes
 *  11  asks    TrustZone questions that pass no memory: whether it takes calls from this kernel,
 *              and which firmware images it says it authenticates
 *  12  asks    TrustZone to check the signature of the GPU's "zap shader", the signed image
 *              without which the 3D core stays locked in secure mode: its header goes from the
 *              small image (fw/a660_zap.mdt) into memory of ours that TrustZone is pointed at
 *  13  writes  page tables for the memory the GMU's firmware asks for, and the SMMU: a
 *              translation context with those tables, and the GMU's requests sent through it
 *  14  writes  the GMU's firmware (fw/a660_gmu.bin) into its own memory and into that memory
 *  15  writes  the GMU's configuration, and lets its processor out of reset: the firmware runs
 *  16  writes  the GMU's connection to RPMh; starts its message queues ("HFI")
 *  17  talks   to the GMU: the tables it needs, and the request to power the 3D core, whose
 *              registers are then read
 *  18  writes  the 3D core's translation context, with its ring and its microcode
 *              (fw/a660_sqe.fw) in it
 *  19  asks    TrustZone to load the zap shader (and first to give up the one a kernel before
 *              this one may have left; the stop at the end of a run asks for that too)
 *  20  writes  the 3D core's registers; starts its command processor and gives it its first
 *              command
 *  21  commands the 3D core out of secure mode, and to write a word into a page of ours
 *  22  commands a picture filled with three colours, and shows it on the panel
 *  23  draws a triangle with the 3D pipeline and shaders of ours (the state turnip, Mesa's
 *      Vulkan driver, gives an A750 for its shader blits), over that picture, and shows it
 * When the steps are over, what they started is stopped again, in reverse, and the CX half
 * switched off: nothing of the GPU block outlives the run (its SMMU contexts point into this
 * kernel's memory), and the next one starts from what the phone's own start leaves.
 *
 * The firmware is the phone's own, from /vendor/firmware of its Android. There is no register that holds the chip ID (0x06030500,
 * "qcom,chipid" in the device tree): the fuses of step 2 are all the hardware says about
 * itself, and the GMU's version is a property of its firmware.
 *
 * More boot-args:
 *   adreno_only=K      step K alone (what steps 6 to 10 need, they check for themselves: within
 *                      one session of the loader, power and clocks stay as an earlier run left them)
 *   adreno_skip=MASK   leave out the steps whose bits are set (bit 2 = step 2)
 *   adreno_pause=MS    how long the newest step waits after announcing a group of accesses
 *                      (default 2200). The loader, watching from another core (bootcpu=N), writes
 *                      the end of our log to storage every two seconds, and after a silent reset
 *                      that note is all there is.
 *   adreno_fine=1      the newest step waits like that before every single access
 *   adreno_keep=1      with adreno=21: the GPU is not stopped again but kept for the system to draw
 *                      with, through the service HakiosGPU (see "the GPU kept on" below); it is
 *                      given back when the run ends (adreno_dirty=1: left as a panic leaves it)
 *   adreno_speed=N     step 17 asks the GMU for the 3D core's Nth speed (the phone's table:
 *                      1 231, 2 310, 3 366, 4 422, 5 500, 6 578, 7 629, 8 680, 9 720, 10 770,
 *                      11 834, 12 903 MHz; the default: the lowest, 231 MHz)
 *   adreno_blind=1     step 20 starts the command processor with its microcode nowhere, and
 *   adreno_stream1=N   step 18 leaves the core's second stream out (0) or gives it an empty
 *                      context of its own (2): what the SMMU then records shows what the core
 *                      asks for. With 0 and the microcode in place the phone resets.
 *   adreno_watch=S     after the last step, say once a second for S seconds (default 20) that
 *                      the machine is still alive, and what was written last
 *   adreno_return=1    when all is over, go back to the loader instead of starting the system
 *   display_probe=1    before any step: read what the firmware left the display controller
 *                      doing (display_probe() below; two clocks are turned on, nothing else written)
 * The system does not go on starting until all of this is over, so that the end of the log is
 * ours; the touch screen driver's start would talk across it (leave touchscreen=1 out).
 *
 * Addresses are from the phone's own device tree ("dt:" below; the nodes qcom,kgsl-3d0@3d00000,
 * qcom,gmu@3d69000, clock-controller@3d90000, qcom,gdsc@3d9106c, kgsl-smmu@3da0000,
 * qfprom@780000), register layouts from Linux, where SC7280 is this SoC: drivers/clk/qcom/
 * {gcc,gpucc}-sc7280.c, gdsc.c, clk-rcg2.c, drivers/gpu/drm/msm/adreno/a6xx_gmu.c with
 * registers/adreno/a6xx{,_gmu}.xml, drivers/iommu/arm/arm-smmu/arm-smmu.h, drivers/soc/qcom/
 * cmd-db.c, drivers/firmware/qcom/qcom_scm{,-smc}.c, drivers/soc/qcom/mdt_loader.c. The phone's
 * vendor kernel agrees on every offset used here, and is the only source for the frequency counter.
 */
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/hakios.tz.h>
#include <sys/stat.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#if __has_include(<vm/vm_kern_xnu.h>)
#include <vm/vm_kern_xnu.h> /* KMA_* + 5-arg kmem_alloc, xnu-12377+ */
#endif

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern vm_map_address_t ml_map_high_window(vm_offset_t phys_addr, vm_size_t len);
extern uint64_t kvtophys(vm_offset_t va);       /* pmap_paddr_t */

static uint32_t last_step, skip_steps, pause_ms = 2200, fine, watch_seconds = 20;
static uint32_t soak_default = 5;              /* step 6's sensor soak; gpu=0 (the bring-up) keeps it, gpu=1 does not */
static int itcm_probe = 0;
static int rm_call = 0;              /* adreno_itcmprobe=1: the ITCM-head reads that abort by construction (default off) */
static uint32_t step;                   /* the one being performed */
static uint32_t speed_bin;              /* which of the GPUs of this kind the fuses say this is (step 2) */
static uint32_t newest_step;            /* the highest one asked for: the one that has not been seen to work */
static char last_write[96] = "nothing written";
static bool quiet;                      /* repeating accesses that have been announced and seen to work: say nothing */

/*
 * The kernel's log reaches the loader when a run is over, and a run that ends in a reset
 * without a word leaves none. The loader also reads a log of the kernel's from another core
 * while it runs (loader_return.c; xl keeps it with XL_FOLLOW): every line said here goes there
 * as well, before the next register is touched.
 */
extern void loader_log_putc(char c);

static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[400];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	return printf("%s", line);
}
#define printf say

static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

/* A long delay must not sleep: _clock_delay_until_deadline hands intervals
 * above a threshold to the scheduler, and a woken-up thread never comes back
 * on this single-CPU system (the steps' short delays busy-loop fine). Spin on
 * the timebase instead. */
static void
spin_sec(uint32_t seconds)
{
	struct mach_timebase_info tb;
	uint64_t ticks;

	clock_timebase_info(&tb);
	ticks = (uint64_t)seconds * 1000000000ull * tb.denom / tb.numer;
	uint64_t start = mach_absolute_time();
	while (mach_absolute_time() - start < ticks) {
		;
	}
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* ---- register access ------------------------------------------------------------------------------- */

/*
 * One access is one plain load or store of a general register. Some of what is touched here (the
 * SMMU at least) is not the hardware but the hypervisor's imitation of it: the access traps and
 * is carried out on our behalf, which works for the simplest instruction forms only, and the
 * vendor's SMMU driver warns that this imitation "goes horribly wrong" for a store of the zero
 * register. So the compiler does not get to choose the instruction.
 */
static uint32_t __attribute__((noinline))
rd(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}

static uint32_t __attribute__((noinline))
rd8(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldrb %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}

static void __attribute__((noinline))
wr(vm_offset_t address, uint32_t value)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (value), "r" (address) : "memory");
}

/* A stretch of registers; mapped when a step first needs it. */
struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static void
need(struct block *b)
{
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
		printf("adreno: %u: %s mapped: %#x, %#x bytes, at %#llx\n", step, b->name, b->phys, b->size,
		    (unsigned long long)b->base);
	}
}

/* Time for the loader to note what has just been said, where it is not yet known to be harmless. */
static void
hold(bool single_access)
{
	if (step == newest_step && pause_ms && (!single_access || fine)) {
		sleep_ms(pause_ms);
	}
}

/* What a step is about to do, in a line. */
static void
announce(const char *what)
{
	printf("adreno: step %u: %s\n", step, what);
	hold(false);
}

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	need(b);
	if (quiet) {
		return rd(b->base + offset);
	}
	if (step == newest_step) {
		printf("adreno: %u: about to read %s %s at %#x\n", step, b->name, name, b->phys + offset);
		hold(true);
	}
	value = rd(b->base + offset);
	printf("adreno: %u: %s %s (%#x) = %#x\n", step, b->name, name, b->phys + offset, value);
	return value;
}

static void
put(struct block *b, const char *name, uint32_t offset, uint32_t value)
{
	need(b);
	if (!quiet) {
		printf("adreno: %u: about to write %s %s at %#x: %#x\n", step, b->name, name, b->phys + offset, value);
		snprintf(last_write, sizeof(last_write), "step %u wrote %#x to %s %s at %#x", step, value, b->name, name,
		    b->phys + offset);
		hold(true);
	}
	wr(b->base + offset, value);
}

/* Set bits of a register unless they are set. Returns what the register holds afterwards. */
static uint32_t
set(struct block *b, const char *name, uint32_t offset, uint32_t bits)
{
	uint32_t was = get(b, name, offset);

	if ((was & bits) == bits) {
		return was;
	}
	put(b, name, offset, was | bits);
	return get(b, name, offset);
}

/* Look at a register that has been read before until the masked bits have the value, for so many milliseconds. */
static bool
wait_for(struct block *b, uint32_t offset, uint32_t mask, uint32_t value, uint32_t ms)
{
	for (uint32_t i = 0; i < ms * 10; i++) {
		if ((rd(b->base + offset) & mask) == value) {
			return true;
		}
		sleep_us(100);
	}
	return (rd(b->base + offset) & mask) == value;
}

/* ---- step 1: the clocks from outside, and RPMh's names ------------------------------------------------ */

/*
 * dt: clock-controller@100000 (qcom,yupik-gcc). The GPU's clocks there, by the names the GPU's
 * nodes give them: gcc_gpu_memnoc_gfx and gcc_gpu_snoc_dvm_gfx (its two bus connections),
 * "axi_clk" = gcc_ddrss_gpu_axi (memory), gcc_gpu_cfg_ahb (the registers of its clock controller);
 * and the two taps of the 600 MHz PLL that its clock controller takes as inputs. None of them is
 * among that node's protected-clocks, the ones the hypervisor keeps to itself. Offsets:
 * gcc-sc7280.c. The touch screen driver uses this controller too.
 */
static struct block gcc = { "gcc", 0x00100000, 0x80000 };
#define GCC_PLL_VOTE            0x52000         /* bit 15: gcc_gpu_gpll0_clk_src (600 MHz), bit 16: ..._div_clk_src (300 MHz) */
#define GCC_PLL_VOTE_GPU_SRC    (1u << 15)
#define GCC_PLL_VOTE_GPU_DIV    (1u << 16)
#define GCC_GPLL0_MODE          0x00000         /* the 600 MHz PLL: bit 31 locked, bit 30 active */
#define GPLL_LOCK_DET           (1u << 31)
#define GPLL_ACTIVE             (1u << 30)
#define GCC_GPU_BCR             0x71000         /* the GPU block's reset: bit 0 asserted */
#define BCR_ASSERTED            (1u << 0)
#define GCC_GPU_CFG_AHB_CBCR    0x71004
#define GCC_GPU_MEMNOC_GFX_CBCR 0x71010         /* SM8650 gcc-sm8650.c (SC7280: 0x7100c) */
#define GCC_GPU_SNOC_DVM_GFX_CBCR 0x71018
#define GCC_DDRSS_GPU_AXI_CBCR  0x71154
#define CBCR_ENABLE             (1u << 0)       /* a clock's control register: on */
#define CBCR_OFF                (1u << 31)      /* ... and whether it is in fact off */

/*
 * dt: clock-controller@3d90000 (qcom,yupik-gpucc), 0x9000 long; offsets: gpucc-sc7280.c. Its
 * registers answer only while gcc_gpu_cfg_ahb runs, which Linux turns on for good when it
 * starts (gcc-sc7280.c, the end of the probe function).
 */
static struct block gpucc = { "gpucc", 0x03d90000, 0x9800 };      /* dt: clock-controller@3d90000 reg 0x9800 */
#define GPUCC_PLL0_MODE         0x0000          /* the 3D core's PLL: bit 31 locked, bit 0 output on; +4: times 19.2 MHz */
#define GPUCC_PLL1_MODE         0x1000          /* SM8650 gpucc-sm8650.c (SC7280: 0x0100) */
#define GPUCC_CXO_AON_CBCR      0x9004          /* SM8650 (SC7280: 0x1004) */
#define GPUCC_GMU_BCR           0x9314          /* SM8650 GPUCC_GPU_CC_GMU_BCR: the GMU held in reset */
#define GPUCC_CX_BCR            0x9104          /* SM8650 GPUCC_GPU_CC_CX_BCR */
#define GPUCC_GX_SW_RESET       0x9058          /* SM8650 GPUCC_GPU_CC_GX_BCR (SC7280: 0x1008) */
#define GPUCC_GX_ACD_BCR        0x9358          /* SM8650 GPUCC_GPU_CC_ACD_BCR: the 3D core's adaptive clocking */
#define GPUCC_GX_ACD_IROOT_BCR  0x958c          /* SM8650 GPUCC_GPU_CC_GX_ACD_IROOT_BCR */
#define GPUCC_GX_CLAMP_IO       0x9504          /* SM8650 gpu_gx_gdsc clamp_io_ctrl: bit 0 clamp, bit 4 AON reset */
#define CLAMP_ASSERTED          (1u << 0)
#define AON_RESET               (1u << 4)
#define GPUCC_GX_GDSCR          0x905c          /* SM8650 gpu_gx_gdsc (SC7280: 0x100c) */
#define GPUCC_GX_CFG_GDSCR      0x9060          /* its status: bit 16 up-complete, bit 15 down-complete */
#define GDSC_UP_COMPLETE        (1u << 16)
#define GDSC_DOWN_COMPLETE      (1u << 15)
#define GPUCC_GX_GMU_CBCR       0x90bc          /* SM8650 gpu_cc_gx_gmu_clk (SC7280: 0x1064) */
#define GPUCC_GX_GFX3D_CBCR     0x90a8          /* SM8650 gpu_cc_gx_gfx3d_clk */
#define GPUCC_GX_GFX3D_RDVM_CBCR 0x90c8        /* SM8650 gpu_cc_gx_gfx3d_rdvm_clk */
#define GPUCC_GX_VSENSE_CBCR    0x90b0          /* SM8650 gpu_cc_gx_vsense_clk */
#define GPUCC_CX_GDSCR          0x9108          /* SM8650 gpu_cx_gdsc (SC7280: 0x106c) */
#define GPUCC_CX_CFG_GDSCR      0x910c          /* its status: bit 16 up-complete, bit 15 down-complete */
#define GPUCC_AHB_CBCR          0x911c          /* SM8650 gpu_cc_ahb_clk (SC7280: 0x1078) */
#define GPUCC_CX_GMU_CBCR       0x913c          /* SM8650 gpu_cc_cx_gmu_clk (SC7280: 0x1098) */
#define GPUCC_CXO_CBCR          0x9144          /* SM8650 gpu_cc_cxo_clk (SC7280: 0x109c) */
#define GPUCC_GMU_RCGR          0x9318          /* SM8650 gpu_cc_gmu_clk_src (SC7280: 0x1120) */
#define GPUCC_CB_CBCR           0x9120          /* SM8650 has no cb_clk: CRC_AHB (0x9120). Linux keeps CB on; here approximated. */
#define GPUCC_HUB_AON_CBCR      0x93e8          /* SM8650 gpu_cc_hub_aon_clk (SC7280: 0x1178) */
#define GPUCC_HUB_RCGR          0x93ec          /* SM8650 gpu_cc_hub_clk_src (SC7280: 0x117c) */
#define GPUCC_HUB_DIV           0x942c          /* SM8650 gpu_cc_hub_div_clk_src (read-only divider) */
#define GPUCC_HUB_CX_INT_CBCR   0x9148          /* SM8650 gpu_cc_hub_cx_int_clk (SC7280: 0x1204) */
#define GPUCC_CX_HW_CTRL        0x9168          /* SM8650 gpu_cx_gdsc.gds_hw_ctrl (SC7280: 0x1540) */
#define GPUCC_GX_DOMAIN_MISC    0x958c          /* SM8650: no gx_domain_addr; ACD/IROOT BCR (SC7280: 0x158c). Verify. */
#define GPUCC_SMMU_VOTE_CBCR    0x7000          /* SM8650 gpu_cc_hlos1_vote_gpu_smmu_clk (SC7280: 0x5000) */
#define GPUCC_MEMNOC_GFX_CBCR   0x9150          /* SM8650 gpu_cc_memnoc_gfx_clk: the GMU's path to memory */

#define GDSC_SW_COLLAPSE        (1u << 0)       /* a power switch's control register (gdsc.c): off, by software */
#define GDSC_HW_CONTROL         (1u << 1)       /* something else than software operates it */
#define GDSC_POWER_ON           (1u << 31)

/* dt: reserved-memory cmd_db@80860000: the boot loader's list of what RPMh can switch (cmd-db.c)
 * SM8650 (shennong): cmd_db 0x81c60000. */
#define CMD_DB_PHYS_DEFAULT     0x81c60000UL     /* shennong (SC7280's 0x80860000 wedges this bus: no mapping there) */
#define CMD_DB_SIZE             0x20000UL
static uint32_t cmd_db_phys = CMD_DB_PHYS_DEFAULT;
#define CMD_DB_PHYS             cmd_db_phys

struct cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};
struct cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};
struct cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};

static const struct cmd_db_header *cmd_db;

/*
 * Where RPMh has a resource (0: nowhere) and, for a supply rail, the levels it knows: the GMU's
 * firmware is told the levels by their position in this list.
 */
static uint32_t
rpmh_resource(const char *name, uint16_t *levels, unsigned *level_count)
{
	const struct cmd_db_header *db = cmd_db;
	char id[8] = { 0 };

	if (level_count != NULL) {
		*level_count = 0;
	}
	if (db == NULL) {
		db = cmd_db = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);  /* memory, not registers */
	}
	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		return 0;
	}
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id == 0 || slave->count > 512) {
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			const uint8_t *data = db->data + slave->data_offset + entry[i].offset;
			unsigned count = entry[i].length / 2u;

			if (memcmp(entry[i].id, id, sizeof(id)) != 0) {
				continue;
			}
			if ((unsigned)slave->data_offset + entry[i].offset + entry[i].length > CMD_DB_SIZE - 0x1000) {
				count = 0;
			}
			for (unsigned l = 0; levels != NULL && l < count && l < 16; l++) {
				levels[l] = (uint16_t)(data[2 * l] | data[2 * l + 1] << 8);
				if (l > 0 && levels[l] == 0) {
					break;
				}
				*level_count = l + 1;
			}
			return entry[i].address;
		}
	}
	return 0;
}

static void
show_rpmh_resource(const char *name)
{
	uint16_t level[16];
	unsigned count = 0;
	uint32_t address = rpmh_resource(name, level, &count);
	char levels[160];
	int at = 0;

	if (address == 0) {
		printf("adreno: %u: RPMh has no \"%s\"\n", step, name);
		return;
	}
	levels[0] = 0;
	for (unsigned l = 0; l < count && at < (int)sizeof(levels) - 8; l++) {
		at += snprintf(levels + at, sizeof(levels) - (size_t)at, " %u", level[l]);
	}
	printf("adreno: %u: RPMh has \"%s\" at %#x; levels:%s\n", step, name, address, levels);
}

/* Every resource RPMh knows, to find what powers the GPU block (rails and power domains). */
static void
show_all_rpmh(void)
{
	const struct cmd_db_header *db = cmd_db;

	announce("list every resource in the boot loader's list of RPMh resources");
	if (db == NULL) {
		db = cmd_db = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	}
	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		printf("adreno: %u: no command DB at %#x\n", step, CMD_DB_PHYS);
		return;
	}
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id == 0 || slave->count > 512) {
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			char id[9];

			memcpy(id, entry[i].id, 8);
			id[8] = 0;
			if (id[0] == 0) {
				continue;
			}
			printf("adreno: %u: RPMh resource \"%s\" at %#x\n", step, id, entry[i].address);
		}
	}
}

static bool
step_outside(void)
{
	announce("read the GPU's clocks in the global clock controller (registers the touch screen driver uses too)");
	get(&gcc, "gpll0 mode", GCC_GPLL0_MODE);
	get(&gcc, "gpll0 vote", 0x52020);
	get(&gcc, "pll votes", GCC_PLL_VOTE);
	get(&gcc, "gpu_bcr", GCC_GPU_BCR);
	get(&gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR);
	get(&gcc, "gpu_memnoc_gfx", GCC_GPU_MEMNOC_GFX_CBCR);
	get(&gcc, "gpu_snoc_dvm_gfx", GCC_GPU_SNOC_DVM_GFX_CBCR);
	get(&gcc, "ddrss_gpu_axi", GCC_DDRSS_GPU_AXI_CBCR);

	announce("look up the GPU's supply rails in the boot loader's list of RPMh resources (memory at 0x81c60000)");
	show_rpmh_resource("gfx.lvl");          /* the 3D core's own rail (dt: VDD_GFX_LEVEL, PM8350C S7) */
	show_rpmh_resource("cx.lvl");           /* the rail of the CX half, shared with most of the SoC */
	show_rpmh_resource("mx.lvl");           /* memories */
	show_all_rpmh();
	/* The GPU clock controller itself is not touched here: its register bus runs only
	 * while gcc_gpu_cfg_ahb does, which nothing has enabled yet (step 3 turns it on and
	 * reads cx_gdscr there, after the clock). Probing it here hangs when the clock is off,
	 * which is the normal state after a fastboot boot. */
	return true;
}

/* ---- step 2: the fuses ------------------------------------------------------------------------------- */

/* Step 11's secure_init question, asked from step 2 as well (defined beside scm). */
static void fuse_probe(void);

/*
 * dt: qfprom@221c2000 (0x2000 long) with gpu_speed_bin@9b (one byte, 3 bits from bit 4).
 * (The SC7280 reference reads gpu_speed_bin@1e9/gaming_bin@1f5, first in efuse@784000's
 * error-corrected copy; SM8650 has neither that copy nor a gaming-bin cell.)
 */
static struct block qfprom = { "qfprom", 0x221c2000, 0x2000 };
#define QFPROM_GPU_SPEED_BIN    0x9b
#define QFPROM_GPU_SPEED_OFF    4
#define QFPROM_GPU_SPEED_BITS   3

static uint32_t
get8(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	need(b);
	if (step == newest_step) {
		printf("adreno: %u: about to read %s %s at %#x (a byte)\n", step, b->name, name, b->phys + offset);
		hold(true);
	}
	value = rd8(b->base + offset);
	printf("adreno: %u: %s %s (%#x) = %#x\n", step, b->name, name, b->phys + offset, value);
	return value;
}

static bool
step_fuses(void)
{
	uint32_t bin;

	announce("read the GPU's speed bin where the phone's device tree has it (0x221c2000 + 0x9b)");
	bin = get8(&qfprom, "speed bin", QFPROM_GPU_SPEED_BIN);
	bin = bin >> QFPROM_GPU_SPEED_OFF & ((1u << QFPROM_GPU_SPEED_BITS) - 1);
	speed_bin = bin;
	printf("adreno: %u: speed bin %u\n", step, bin);
	{
		/* The secure_init question needs no GMU state: ask it here, where a hanging answer
		 * cannot hide behind the later steps (adreno=2 runs only this). */
		uint32_t fuse = 0;

		if (PE_parse_boot_argn("adreno_fuse", &fuse, sizeof(fuse)) && fuse) {
			announce("ask TrustZone about its GPU register call, and have it program them");
			fuse_probe();
		}
	}
	return true;
}

/* ---- step 3: the GPU's clock controller ----------------------------------------------------------------- */


static bool
step_gpucc(void)
{
	announce("make sure the clock of the GPU clock controller's registers runs (gcc_gpu_cfg_ahb)");
	/* SM8650: the 600 MHz GPLL0 is off after a fastboot boot (nothing voted it);
	 * its taps cannot run until it does. Linux keeps it in gcc_gpll0.enable_reg. */
	put(&gcc, "gpll0", 0x52020, rd(gcc.base + 0x52020) | 1u);
	delay_for_interval(1, NSEC_PER_MSEC);
	set(&gcc, "pll votes", GCC_PLL_VOTE, GCC_PLL_VOTE_GPU_SRC | GCC_PLL_VOTE_GPU_DIV);
	get(&gcc, "gpll0 vote", 0x52020);
	/* The PLL must be locked before its tap can run: enabling cfg_ahb on an unlocked
	 * parent leaves it halted. */
	if (!wait_for(&gcc, GCC_GPLL0_MODE, GPLL_LOCK_DET, GPLL_LOCK_DET, 50)) {
		printf("adreno: %u: GPLL0 never locks (%#x): its tap cannot run\n", step,
		    rd(gcc.base + GCC_GPLL0_MODE));
		return false;
	}
	printf("adreno: %u: GPLL0 locked (%#x)\n", step, rd(gcc.base + GCC_GPLL0_MODE));
	/* The block may be held in reset (fastboot boot never released it, unlike a normal boot):
	 * no clock in it runs until GCC_GPU_BCR is let go of. */
	if (rd(gcc.base + GCC_GPU_BCR) & BCR_ASSERTED) {
		printf("adreno: %u: the GPU block is held in reset\n", step);
		put(&gcc, "gpu_bcr", GCC_GPU_BCR, rd(gcc.base + GCC_GPU_BCR) & ~BCR_ASSERTED);
		delay_for_interval(1, NSEC_PER_MSEC);
		printf("adreno: %u: GPU BCR now %#x\n", step, rd(gcc.base + GCC_GPU_BCR));
	}
	if ((set(&gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR, CBCR_ENABLE) & CBCR_OFF) &&
	    !wait_for(&gcc, GCC_GPU_CFG_AHB_CBCR, CBCR_OFF, 0, 10)) {
		uint32_t stuck = rd(gcc.base + GCC_GPU_CFG_AHB_CBCR);

		/* One unlatch attempt: a halt latched while the parent was down may need a toggle. */
		put(&gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR, stuck & ~CBCR_ENABLE);
		delay_for_interval(1, NSEC_PER_MSEC);
		set(&gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR, CBCR_ENABLE);
		if ((rd(gcc.base + GCC_GPU_CFG_AHB_CBCR) & CBCR_OFF) &&
		    !wait_for(&gcc, GCC_GPU_CFG_AHB_CBCR, CBCR_OFF, 0, 10)) {
			/* Not fatal: the GPU clock controller already answers through its
			 * always-on registers (step 1 reads them), and Linux never checks this
			 * bit either (critical CBCR). Its sibling gpu_cc_ahb reads 0 on this
			 * phone before and after its enable bit is written. The power switch
			 * (step 4) and the later steps will show whether the bus is real. */
			printf("adreno: %u: it stays off (%#x): going on anyway, the power switch next\n", step,
			    rd(gcc.base + GCC_GPU_CFG_AHB_CBCR));
		}
	}

	announce("read the GPU's clock controller (0x3d90000) as it is: the first access to the GPU's part of the SoC");
	get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
	get(&gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&gpucc, "gx_sw_reset", GPUCC_GX_SW_RESET);
	get(&gpucc, "gx_domain_misc", GPUCC_GX_DOMAIN_MISC);
	get(&gpucc, "pll0 mode", GPUCC_PLL0_MODE);
	get(&gpucc, "pll0 multiplier", GPUCC_PLL0_MODE + 4);
	get(&gpucc, "pll1 mode", GPUCC_PLL1_MODE);
	get(&gpucc, "pll1 multiplier", GPUCC_PLL1_MODE + 4);
	get(&gpucc, "gmu_clk_src command", GPUCC_GMU_RCGR);
	get(&gpucc, "gmu_clk_src source", GPUCC_GMU_RCGR + 4);
	get(&gpucc, "hub_clk_src command", GPUCC_HUB_RCGR);
	get(&gpucc, "hub_clk_src source", GPUCC_HUB_RCGR + 4);
	get(&gpucc, "cxo_aon", GPUCC_CXO_AON_CBCR);
	get(&gpucc, "gx_gmu", GPUCC_GX_GMU_CBCR);
	get(&gpucc, "ahb", GPUCC_AHB_CBCR);
	get(&gpucc, "cx_gmu", GPUCC_CX_GMU_CBCR);
	get(&gpucc, "cxo", GPUCC_CXO_CBCR);
	get(&gpucc, "cb", GPUCC_CB_CBCR);
	get(&gpucc, "hub_aon", GPUCC_HUB_AON_CBCR);
	get(&gpucc, "hub_cx_int", GPUCC_HUB_CX_INT_CBCR);
	get(&gpucc, "smmu vote", GPUCC_SMMU_VOTE_CBCR);
	return true;
}

/* ---- step 4: CX power --------------------------------------------------------------------------------- */

/* Not to touch the GPU's clock controller without the clock of its registers: where step 3 has not been. */
static bool clock_on(struct block *b, const char *name, uint32_t cbcr, bool must);

static bool
gpucc_answers(void)
{
	need(&gcc);
	need(&gpucc);
	/* The gcc_gpu_cfg_ahb halt bit stays set on this phone even with everything running
	 * (Linux never checks it either); what matters is that the controller answers. The
	 * clock halts again after the 3D core's power walks (step 6): re-vote it here, where
	 * every step starts, so the CX read below does not hang on a dead bus. */
	set(&gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR, CBCR_ENABLE);
	/* The CX clock tree halts with it (step 6's GMU reset pulses): bring the
	 * crystal-fed clocks back before the read, or the bus never answers. */
	(void)clock_on(&gpucc, "cxo_aon", GPUCC_CXO_AON_CBCR, false);
	(void)clock_on(&gpucc, "cb", GPUCC_CB_CBCR, false);
	(void)clock_on(&gpucc, "cxo", GPUCC_CXO_CBCR, true);
	(void)rd(gpucc.base + GPUCC_CX_GDSCR);
	return true;
}

static bool
cx_is_on(void)
{
	return (rd(gpucc.base + GPUCC_CX_GDSCR) | rd(gpucc.base + GPUCC_CX_HW_CTRL)) & GDSC_POWER_ON;
}

static void stale_stop(void);
static void gpu_forget(void);             /* the SMMU told to forget the 3D core's translations (step 23, the kept GPU) */
static bool rpmh_rail_vote(const char *name, uint32_t level);
static bool rpmh_rail_votes(unsigned n, const char *const *names, const uint32_t *levels);

/*
 * The switch hangs on the rail "cx.lvl", which is up for as long as the SoC runs at all; the
 * vendor's driver (gdsc-regulator.c) clears the collapse bit and waits for bit 31 of the register
 * the device tree calls hw-ctrl-addr, Linux for bit 31 of the control register itself.
 */
static bool
step_cx_power(void)
{
	uint32_t gdscr;

	/* No gpucc_answers() gate here: the switch and its control live in the always-on part,
	 * which step 1 already reads. The collapse bit below is what step 3's clock is waiting for. */
	announce("switch the CX half of the GPU block on (gpu_cx_gdsc): clear the collapse bit of its power switch");
	gdscr = get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
	get(&gpucc, "cx_cfg_gdscr", GPUCC_CX_CFG_GDSCR);
	get(&gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
	if (cx_is_on()) {
		/*
		 * A kernel that kept the GPU for the system to use (adreno_keep) leaves it running when
		 * its run ends. What it left -- the GMU's processor, the 3D core's power, the GMU's
		 * votes in RPMh, the SMMU's contexts pointing into memory that is somebody else's now --
		 * is taken down as gpu_block_stop() would have, and the start is from nothing.
		 */
		printf("adreno: %u: CX is on already: an earlier kernel left the GPU block running; stopping it first\n", step);
		stale_stop();
		if (cx_is_on()) {
			printf("adreno: %u: CX stays on: going on with it as it is\n", step);
			return true;
		}
		gdscr = rd(gpucc.base + GPUCC_CX_GDSCR);
	}
	if (gdscr & GDSC_HW_CONTROL) {
		printf("adreno: %u: the switch is under hardware control: not ours to operate\n", step);
		return false;
	}
	put(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR, gdscr & ~GDSC_SW_COLLAPSE);
	for (int i = 0; i < 500 && !cx_is_on(); i++) {
		sleep_us(100);
	}
	get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
	get(&gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
	if (!cx_is_on()) {
		printf("adreno: %u: CX does not come on\n", step);
		return false;
	}
	printf("adreno: %u: CX is on\n", step);
	/* Rails before clocks: enabling the GPU block's clocks while its rails are down leaves them
	 * latched off (seen: gcc_gpu_cfg_ahb stuck, except when an earlier kernel had voted the
	 * rails first). Vote all three now so step 5 finds them ramped. */
	announce("vote the GPU block's rails before its clocks (320, as the modem's rail takes)");
	{
		static const char *const names[] = { "gfx.lvl", "cx.lvl", "mx.lvl" };
		static const uint32_t levels[] = { 432, 320, 320 };

		rpmh_rail_votes(3, names, levels);
	}
	delay_for_interval(50, NSEC_PER_MSEC);      /* the rails ramp before the clocks */
	announce("with CX powered, the register clock of step 3 again");
	get(&gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR);
	if (rd(gpucc.base + GPUCC_GX_GDSCR) & GDSC_POWER_ON) {
		/*
		 * The 3D core kept its power while the rest of the block lost it: an ending that went
		 * wrong (a GMU that did not answer, before gpu_block_stop() switched the core off
		 * itself). Such a core is where it was, in the middle of things, and does not take the
		 * steps' commands (seen: step 21); switching it off from here has hung the whole phone
		 * (seen once). Left alone: no GPU until the phone has been restarted.
		 */
		printf("adreno: %u: THE 3D CORE HAS POWER ALREADY, left on by an earlier kernel: not usable until the phone is "
		    "restarted\n", step);
		return false;
	}
	return true;
}

/* ---- step 5: clocks ------------------------------------------------------------------------------------ */

#define RCG_UPDATE              (1u << 0)       /* command register (clk-rcg2.c): take the new source and divider */
#define RCG_ROOT_EN             (1u << 1)       /* force the RCG on while it is (re)configured (shared RCGs) */
#define RCG_ROOT_OFF            (1u << 31)      /* the RCG is off */
#define RCG_SOURCE_MASK         0x371fu         /* [4:0] 2*divider-1, [10:8] source, [13:12] mode */
#define RCG_GPLL0_DIV(twice)    (6u << 8 | ((twice) - 1))       /* source 6: the 300 MHz tap; twice the divider wanted */
#define RCG_GPLL0_MAIN_DIV3     (5u << 8 | 5u)                  /* source 5: the 600 MHz tap / 3 = 200 MHz (gpucc-sm8650.c) */

/* Turn a clock on and see it run. Not every clock's status can be believed (halt_check in Linux): `must` says which. */
static bool
clock_on(struct block *b, const char *name, uint32_t cbcr, bool must)
{
	if (!(set(b, name, cbcr, CBCR_ENABLE) & CBCR_OFF) || wait_for(b, cbcr, CBCR_OFF, 0, 10)) {
		return true;
	}
	printf("adreno: %u: %s %s stays off (%#x)%s\n", step, b->name, name, rd(b->base + cbcr),
	    must ? "" : "; its status bit is not one to rely on, going on");
	return !must;
}

static bool
clock_source(const char *name, uint32_t rcgr, uint32_t source)
{
	uint32_t was = get(&gpucc, name, rcgr + 4);

	if ((was & RCG_SOURCE_MASK) != source) {
		put(&gpucc, name, rcgr + 4, (was & ~RCG_SOURCE_MASK) | source);
	}
	/* Linux's force-enable for shared RCGs (hw_clk_ctrl): root on, wait on, reconfigure,
	 * update, root off again. XBL leaves the configuration right but never turns them on. */
	announce("force the clock source on, reconfigure it, update it");
	put(&gpucc, name, rcgr, rd(gpucc.base + rcgr) | RCG_ROOT_EN);
	if (!wait_for(&gpucc, rcgr, RCG_ROOT_OFF, 0, 10)) {
		printf("adreno: %u: %s does not turn on (command %#x)\n", step, name, rd(gpucc.base + rcgr));
		return false;
	}
	put(&gpucc, name, rcgr + 4, (rd(gpucc.base + rcgr + 4) & ~RCG_SOURCE_MASK) | source);
	put(&gpucc, name, rcgr, rd(gpucc.base + rcgr) | RCG_UPDATE);
	if (!wait_for(&gpucc, rcgr, RCG_UPDATE, 0, 10)) {
		printf("adreno: %u: %s does not take its new source (command %#x)\n", step, name, rd(gpucc.base + rcgr));
		return false;
	}
	put(&gpucc, name, rcgr, rd(gpucc.base + rcgr) & ~RCG_ROOT_EN);
	get(&gpucc, name, rcgr + 4);
	return true;
}

static bool measure_clocks(void);

/*
 * The clocks the device tree gives the GMU and the SMMU, at the rates both the vendor's driver
 * and Linux bring the GMU up with: 200 MHz for the GMU, 150 MHz for the "hub" (a6xx_gmu_resume).
 * Both come from the 300 MHz tap of the global 600 MHz PLL, which runs anyway: no PLL of the
 * GPU's own has to be started.
 */
static bool
step_clocks(void)
{
	if (!gpucc_answers()) {
		return false;
	}
	if (!cx_is_on()) {
		printf("adreno: %u: CX is off: step 4\n", step);
		return false;
	}
	announce("in the global clock controller: ask for the 300 MHz tap for the GPU; the GPU's bus and memory clocks on");
	set(&gcc, "pll votes", GCC_PLL_VOTE, GCC_PLL_VOTE_GPU_SRC | GCC_PLL_VOTE_GPU_DIV);
	if (!clock_on(&gcc, "gpu_memnoc_gfx", GCC_GPU_MEMNOC_GFX_CBCR, false) ||
	    !clock_on(&gcc, "gpu_snoc_dvm_gfx", GCC_GPU_SNOC_DVM_GFX_CBCR, true) ||
	    !clock_on(&gcc, "ddrss_gpu_axi", GCC_DDRSS_GPU_AXI_CBCR, false)) {
		return false;
	}

	announce("in the GPU's clock controller: the GMU's clock to 200 MHz, the hub's to 200 MHz (A750: a740 family)");
	/* a6xx_gmu_resume: core 200 MHz, hub 200 MHz for the a740 family (the A750 is one); the hub's
	 * 200 MHz is gpucc-sm8650's own table entry, F(200000000, P_GPLL0_OUT_MAIN, 3). */
	if (!clock_source("gmu_clk_src", GPUCC_GMU_RCGR, RCG_GPLL0_DIV(3)) ||       /* 300 MHz / 1.5 */
	    !clock_source("hub_clk_src", GPUCC_HUB_RCGR, RCG_GPLL0_MAIN_DIV3)) {     /* 600 MHz / 3 */
		return false;
	}

	announce("in the GPU's clock controller: the clocks of the GMU and of the SMMU on");
	/* Parents before children: ahb hangs off the hub, so the hub goes first (an ahb enabled
	 * before its parent never latches: it reads back 0). The always-on crystal clock goes first
	 * of all: the power switches' state machines run on it. The memory path (memnoc_gfx) is one
	 * of the GMU's own clocks in the phone's device tree: Linux enables every one of them. */
	if (!clock_on(&gpucc, "cxo_aon", GPUCC_CXO_AON_CBCR, false) ||
	    !clock_on(&gpucc, "cb", GPUCC_CB_CBCR, false) ||
	    !clock_on(&gpucc, "cxo", GPUCC_CXO_CBCR, true) ||
	    !clock_on(&gpucc, "hub_aon", GPUCC_HUB_AON_CBCR, true) ||
	    !clock_on(&gpucc, "hub_cx_int", GPUCC_HUB_CX_INT_CBCR, true) ||
	    !clock_on(&gpucc, "memnoc_gfx", GPUCC_MEMNOC_GFX_CBCR, false) ||
	    !clock_on(&gpucc, "ahb", GPUCC_AHB_CBCR, true) ||
	    !clock_on(&gpucc, "cx_gmu", GPUCC_CX_GMU_CBCR, true) ||
	    !clock_on(&gpucc, "gx_gmu", GPUCC_GX_GMU_CBCR, false) ||
	    !clock_on(&gpucc, "smmu vote", GPUCC_SMMU_VOTE_CBCR, false)) {
		return false;
	}
	announce("read back the hub divider, the always-on crystal clock and the register-bus clock");
	get(&gpucc, "hub_div", GPUCC_HUB_DIV);
	get(&gpucc, "cxo_aon", GPUCC_CXO_AON_CBCR);
	get(&gpucc, "ahb again", GPUCC_AHB_CBCR);
	return measure_clocks();
}

/*
 * Whether a clock runs is not always to be had from its control register: the one of the register
 * bus inside the GPU block, gpu_cc_ahb, reads 0 on this phone before and after its enable bit is
 * written (Linux, for which it has "no bit to check", writes the bit and waits 10 us). The SoC can
 * measure instead: a clock controller can put any of its clocks on a debug output, and the global
 * controller counts what it is given there against the crystal. The vendor's kernel shows the
 * result as "clk_measure"; registers, selections and procedure are its debugcc-yupik.c and
 * clk-debug.c (mainline Linux has no counterpart).
 */
#define GCC_DEBUG_MUX           0x62000         /* [9:0] which clock goes to the counter */
#define GCC_DEBUG_MUX_GPUCC     0x146           /* ... the debug output of the GPU's clock controller */
#define GCC_DEBUG_DIV           0x62004         /* [3:0] divider - 1; both controllers divide by 2 */
#define GCC_DEBUG_CBCR          0x62008
#define GCC_XO_DIV4_CBCR        0x6200c         /* the counter's time base: the crystal / 4, 4.8 MHz */
#define GCC_MEASURE_CTL         0x62038         /* [19:0] how many ticks of the time base to count for */
#define MEASURE_RUN             (1u << 20)
#define MEASURE_CLEAR           (1u << 21)
#define GCC_MEASURE_STATUS      0x6203c         /* [24:0] the count */
#define MEASURE_DONE            (1u << 25)
#define MEASURE_BRIEF           0x1000          /* ticks: a millisecond */
#define MEASURE_FULL            0x20000         /* 27 ms */
#define MEASURE_FAILED          0xffffffffu
#define GPUCC_DEBUG_DIV         0x10fc
#define GPUCC_DEBUG_CBCR        0x1100
#define GPUCC_DEBUG_MUX         0x1568          /* [7:0] which of the GPU's clocks */
#define GPUCC_DEBUG_CXO_AON     0x0b
#define GPUCC_DEBUG_GX_GFX3D    0x0d            /* the 3D core's own clock */
#define GPUCC_DEBUG_GX_GMU      0x11
#define GPUCC_DEBUG_AHB         0x12
#define GPUCC_DEBUG_CX_GMU      0x1a
#define GPUCC_DEBUG_CXO         0x1b
#define GPUCC_DEBUG_HUB_CX_INT  0x1c
#define GPUCC_DEBUG_CB          0x26
#define GPUCC_DEBUG_HUB_AON     0x27

/* Let the counter run for so many ticks of its time base; what it counted of the clock on its input. */
static uint32_t
count_clock(uint32_t ticks)
{
	uint32_t control = get(&gcc, "measure control", GCC_MEASURE_CTL) & ~(MEASURE_RUN | MEASURE_CLEAR | 0xfffffu);
	uint32_t status = 0;

	put(&gcc, "measure control", GCC_MEASURE_CTL, control | MEASURE_CLEAR);
	sleep_us(10);
	put(&gcc, "measure control", GCC_MEASURE_CTL, control | ticks);
	put(&gcc, "measure control", GCC_MEASURE_CTL, control | ticks | MEASURE_RUN);
	for (int i = 0; i < 2000 && !(status & MEASURE_DONE); i++) {
		sleep_us(100);
		status = rd(gcc.base + GCC_MEASURE_STATUS);
	}
	put(&gcc, "measure control", GCC_MEASURE_CTL, control | ticks);
	return status & MEASURE_DONE ? get(&gcc, "measure status", GCC_MEASURE_STATUS) & 0x1ffffff : MEASURE_FAILED;
}

/*
 * The rate in Hz of one of the GPU clock controller's clocks; 0 if it does not run, MEASURE_FAILED
 * if the counter does not finish. Everything that is changed for it is put back.
 */
static uint32_t
measure(uint32_t select)
{
	uint32_t gpu_mux = get(&gpucc, "debug mux", GPUCC_DEBUG_MUX), gpu_div = get(&gpucc, "debug divider", GPUCC_DEBUG_DIV);
	uint32_t gpu_cbcr = get(&gpucc, "debug output", GPUCC_DEBUG_CBCR), mux = get(&gcc, "debug mux", GCC_DEBUG_MUX);
	uint32_t div = get(&gcc, "debug divider", GCC_DEBUG_DIV), cbcr = get(&gcc, "debug input", GCC_DEBUG_CBCR);
	uint32_t base = get(&gcc, "crystal/4", GCC_XO_DIV4_CBCR), control = get(&gcc, "measure control", GCC_MEASURE_CTL);
	uint32_t brief, full;

	put(&gpucc, "debug mux", GPUCC_DEBUG_MUX, (gpu_mux & ~0xffu) | select);
	put(&gpucc, "debug divider", GPUCC_DEBUG_DIV, (gpu_div & ~0xfu) | 1);
	put(&gpucc, "debug output", GPUCC_DEBUG_CBCR, gpu_cbcr | CBCR_ENABLE);
	put(&gcc, "debug mux", GCC_DEBUG_MUX, (mux & ~0x3ffu) | GCC_DEBUG_MUX_GPUCC);
	put(&gcc, "debug divider", GCC_DEBUG_DIV, (div & ~0xfu) | 1);
	put(&gcc, "debug input", GCC_DEBUG_CBCR, cbcr | CBCR_ENABLE);
	put(&gcc, "crystal/4", GCC_XO_DIV4_CBCR, base | CBCR_ENABLE);
	/* a counter whose input stands still keeps its last count: the two counts differ only if the clock runs */
	brief = count_clock(MEASURE_BRIEF);
	full = brief == MEASURE_FAILED ? MEASURE_FAILED : count_clock(MEASURE_FULL);
	put(&gcc, "measure control", GCC_MEASURE_CTL, control);
	put(&gcc, "crystal/4", GCC_XO_DIV4_CBCR, base);
	put(&gcc, "debug input", GCC_DEBUG_CBCR, cbcr);
	put(&gcc, "debug divider", GCC_DEBUG_DIV, div);
	put(&gcc, "debug mux", GCC_DEBUG_MUX, mux);
	put(&gpucc, "debug output", GPUCC_DEBUG_CBCR, gpu_cbcr);
	put(&gpucc, "debug divider", GPUCC_DEBUG_DIV, gpu_div);
	put(&gpucc, "debug mux", GPUCC_DEBUG_MUX, gpu_mux);

	if (full == MEASURE_FAILED) {
		return MEASURE_FAILED;
	}
	if (full == brief) {
		return 0;
	}
	/* the vendor's formula; times 4 for the two dividers on the way to the counter */
	return (uint32_t)(((uint64_t)full * 10 + 15) * 4800000 / ((uint64_t)MEASURE_FULL * 10 + 35) * 4);
}

static uint32_t
measure_quietly(uint32_t select)
{
	bool was = quiet;
	uint32_t hz;

	quiet = true;
	hz = measure(select);
	quiet = was;
	return hz;
}

/*
 * Measure the clocks step 5 has turned on. The crystal's comes first and aloud: its rate is known,
 * so it shows whether the counter can be believed; one that is off (the 3D core's) comes last.
 */
static bool
measure_clocks(void)
{
	static const struct {
		const char *name;
		uint32_t select;
	} clocks[] = {
		{ "cx_gmu (200 MHz was asked for)", GPUCC_DEBUG_CX_GMU }, { "hub_cx_int (from 150 MHz)", GPUCC_DEBUG_HUB_CX_INT },
		{ "hub_aon", GPUCC_DEBUG_HUB_AON }, { "cb", GPUCC_DEBUG_CB }, { "cxo_aon", GPUCC_DEBUG_CXO_AON },
		{ "gx_gmu (should be off)", GPUCC_DEBUG_GX_GMU }, { "ahb, THE ONE IN QUESTION,", GPUCC_DEBUG_AHB },
	};
	uint32_t hz, ahb_hz = MEASURE_FAILED;

	announce("measure the GPU block's clocks with the SoC's frequency counter (debug registers at gcc 0x162000.., "
	    "gpucc 0x3d910fc, 0x3d91100, 0x3d91568)");
	hz = measure(GPUCC_DEBUG_CXO);
	if (hz == MEASURE_FAILED) {
		/* The counter does not run on this phone as set up here (not even the crystal
		 * finishes); its readings are unavailable, but the controller demonstrably answers
		 * reads and keeps writes. The GMU's boot below is the real proof of the clocks. */
		printf("adreno: %u: the counter did not finish: frequency measurement is unavailable, going on without it\n",
		    step);
		return true;
	}
	printf("adreno: %u: measured: cxo runs at %u Hz (the crystal: 19200000)\n", step, hz);
	if (hz < 18600000 || hz > 19800000) {
		printf("adreno: %u: the counter does not show the crystal's rate: nothing it says can be used\n", step);
		return false;
	}
	for (unsigned i = 0; i < sizeof(clocks) / sizeof(clocks[0]); i++) {
		hz = measure_quietly(clocks[i].select);
		if (hz == MEASURE_FAILED) {
			printf("adreno: %u: measured: %s: the counter did not finish\n", step, clocks[i].name);
		} else {
			printf("adreno: %u: measured: %s runs at %u Hz\n", step, clocks[i].name, hz);
		}
		if (clocks[i].select == GPUCC_DEBUG_AHB) {
			ahb_hz = hz;
		}
	}
	if (ahb_hz != MEASURE_FAILED && ahb_hz >= 1000000) {
		printf("adreno: %u: THE REGISTER BUS OF THE GPU BLOCK HAS ITS CLOCK, whatever its control register says\n", step);
		return true;
	}
	/* The counter does not run here (see above): without measurement the reads and writes that
	 * already worked are the evidence. The GMU's boot below is the real proof of the clocks. */
	printf("adreno: %u: no frequency measurement available; going on: the controller answers reads and keeps writes\n",
	    step);
	return true;
}

/*
 * What every later step stands on: CX powered, the GMU's clock running by its control register,
 * and the register bus's clock running by measurement (see above).
 */
static bool
cx_ready(void)
{
	uint32_t gmu_clock, ahb_hz;

	if (!gpucc_answers()) {
		return false;
	}
	gmu_clock = rd(gpucc.base + GPUCC_CX_GMU_CBCR);
	if (!cx_is_on() || (gmu_clock & (CBCR_ENABLE | CBCR_OFF)) != CBCR_ENABLE) {
		printf("adreno: %u: needs CX on (it is %s) and the GMU's clock running (cx_gmu %#x): steps 4 and 5\n", step,
		    cx_is_on() ? "on" : "off", gmu_clock);
		return false;
	}
	/* The frequency counter does not run on this phone as set up here (not even the crystal
	 * finishes it -- measured on every boot), and touching its debug registers is what
	 * faulted intermittently with gpu=1's back-to-back timing. The GMU's boot below
	 * proves the clocks. */
	return true;
}

static struct block rsc = { "rsc", 0x01822000, 0x10000 };       /* the application processor's sequencer */
#define RSC_TCS_BASE            0xd00
#define RSC_IRQ_STATUS          (RSC_TCS_BASE + 0x04)   /* a bit per TCS: done */
#define RSC_IRQ_CLEAR           (RSC_TCS_BASE + 0x08)
#define RSC_TCS(n)              (RSC_TCS_BASE + 672 * (n))
static uint32_t tcs_wait = 0x10, tcs_control = 0x14, tcs_status = 0x18, tcs_enabled = 0x1c;
static uint32_t tcs_cmd_base = 0x30, tcs_cmd_stride = 20;
static bool rsc_v3;
#define TCS_WAIT_FOR_DONE       tcs_wait
#define TCS_CONTROL             tcs_control
#define TCS_STATUS              tcs_status
#define TCS_ENABLED             tcs_enabled
#define TCS_COMMAND(c)          (tcs_cmd_base + tcs_cmd_stride * (c)) /* message id, address, value, status */
#define TCS_ACTIVE_MODE         (1u << 16)
#define TCS_TRIGGER             (1u << 24)
#define MSGID_WRITE_WAITED      (8u | 1u << 8 | 1u << 16)
extern lck_mtx_t hakios_rsc_lock;       /* RPMh's sequencer, shared with the touch screen's driver */

static void
rsc_layout(void)
{
	need(&rsc);
	if (!rsc_v3) {
		uint32_t id = rd(rsc.base + 0);
		unsigned major = (id >> 16) & 0xff;

		if (major >= 3) {
			tcs_wait = 0x20;
			tcs_control = 0x24;
			tcs_status = 0x28;
			tcs_enabled = 0x2c;
			tcs_cmd_base = 0x34;
			tcs_cmd_stride = 24;
			rsc_v3 = true;
			printf("adreno: %u: RSC version %u.%u: v3 TCS layout\n", step, major, (id >> 8) & 0xff);
		}
	}
}

/* Our ACTIVE TCS, picked once and kept: a vote stands only while its slot stays enabled.
 * TCS 0 belongs to somebody else on this phone (enabled at every boot); the touch screen's
 * driver takes TCS 1, so TCS 2 is where a first scan lands. -1: not picked yet. */
static int gpu_tcs = -1;

static int
rpmh_tcs_pick(void)
{
	rsc_layout();
	if (gpu_tcs >= 0) {
		return gpu_tcs;
	}
	for (unsigned t = 0; t < 3; t++) {
		uint32_t b = RSC_TCS_BASE + 672 * t;

		if (rd(rsc.base + b + TCS_STATUS) != 0 && rd(rsc.base + b + TCS_STATUS) != 0xffffffffu &&
		    rd(rsc.base + b + TCS_CONTROL) == 0 && rd(rsc.base + b + TCS_ENABLED) == 0 &&
		    rd(rsc.base + b + TCS_WAIT_FOR_DONE) == 0) {
			gpu_tcs = (int)t;
			printf("adreno: %u: the GPU votes through TCS %d (TCS 0 is somebody else's: status %#x, enabled %#x)\n",
			    step, gpu_tcs, rd(rsc.base + RSC_TCS_BASE + TCS_STATUS),
			    rd(rsc.base + RSC_TCS_BASE + TCS_ENABLED));
			return gpu_tcs;
		}
	}
	/* No pristine slot (a previous boot left our vote standing): reclaim a slot of ours by the
	 * address of its command, never TCS 0. Anything else keeps its owner. */
	for (unsigned t = 1; t < 3; t++) {
		uint32_t addr = rd(rsc.base + RSC_TCS_BASE + 672 * t + tcs_cmd_base + 4);

		if (rd(rsc.base + RSC_TCS_BASE + 672 * t + TCS_CONTROL) == 0 &&
		    (addr == 0x30050 || addr == 0x30000 || addr == 0x30010 || addr == 0x42e00)) {
			gpu_tcs = (int)t;
			printf("adreno: %u: the GPU reuses TCS %d (its command %#x stands from before)\n", step,
			    gpu_tcs, addr);
			return gpu_tcs;
		}
	}
	printf("adreno: %u: no free ACTIVE TCS (TCS 0 status %#x, control %#x, enabled %#x)\n", step,
	    rd(rsc.base + RSC_TCS_BASE + TCS_STATUS), rd(rsc.base + RSC_TCS_BASE + TCS_CONTROL),
	    rd(rsc.base + RSC_TCS_BASE + TCS_ENABLED));
	return -1;
}

/* Rails voted together go in one transfer (several commands of one TCS): one transfer per rail
 * would leave only the last one standing, each overwriting the previous in the slot. */
static void settle(void);

static bool
rail_request(const char *name, uint32_t level, uint32_t *address, uint32_t *value)
{
	uint16_t levels[16];
	unsigned count = 0, at;

	*address = rpmh_resource(name, levels, &count);
	if (*address == 0) {
		printf("adreno: %u: RPMh has no \"%s\": its rail is not voted\n", step, name);
		return false;
	}
	for (at = 0; at < count && levels[at] != (uint16_t)level; at++) {
	}
	if (at >= count) {
		printf("adreno: %u: no position for %s at level %u\n", step, name, level);
		return false;
	}
	*value = at;
	return true;
}

static bool
rpmh_rail_votes(unsigned n, const char *const *names, const uint32_t *levels)
{
	uint32_t address[4], value[4], done = 0;
	int tcs;

	if (n < 1 || n > 4) {
		return false;
	}
	for (unsigned i = 0; i < n; i++) {
		if (!rail_request(names[i], levels[i], &address[i], &value[i])) {
			return false;
		}
	}
	lck_mtx_lock(&hakios_rsc_lock);
	tcs = rpmh_tcs_pick();
	if (tcs < 0) {
		lck_mtx_unlock(&hakios_rsc_lock);
		return false;
	}
	for (unsigned i = 0; i < n; i++) {
		printf("adreno: %u: about to ask RPMh, through TCS %d, for %s (%#x) = %u (level %u)\n", step, tcs,
		    names[i], address[i], value[i], levels[i]);
	}
	hold(true);
	wr(rsc.base + RSC_IRQ_CLEAR, 1u << tcs);
	for (unsigned c = 0; c < n; c++) {
		wr(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(c), MSGID_WRITE_WAITED);
		wr(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(c) + 4, address[c]);
		wr(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(c) + 8, value[c]);
	}
	wr(rsc.base + RSC_TCS(tcs) + TCS_WAIT_FOR_DONE, (1u << n) - 1);
	wr(rsc.base + RSC_TCS(tcs) + TCS_ENABLED, (1u << n) - 1);
	settle();
	wr(rsc.base + RSC_TCS(tcs) + TCS_CONTROL, rd(rsc.base + RSC_TCS(tcs) + TCS_CONTROL) & ~TCS_TRIGGER);
	wr(rsc.base + RSC_TCS(tcs) + TCS_CONTROL, rd(rsc.base + RSC_TCS(tcs) + TCS_CONTROL) | TCS_ACTIVE_MODE);
	wr(rsc.base + RSC_TCS(tcs) + TCS_CONTROL, rd(rsc.base + RSC_TCS(tcs) + TCS_CONTROL) | TCS_TRIGGER);
	for (unsigned i = 0; i < 1000 && !(rd(rsc.base + RSC_IRQ_STATUS) & (1u << tcs)); i++) {
		sleep_us(100);
	}
	done = rd(rsc.base + RSC_IRQ_STATUS) & (1u << tcs);
	printf("adreno: %u: RPMh %s; the commands' status %#x %#x, the TCS's %#x\n", step,
	    done ? "HAS DONE IT" : "HAS NOT SAID DONE",
	    rd(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(0) + 12),
	    n > 1 ? rd(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(1) + 12) : 0,
	    rd(rsc.base + RSC_TCS(tcs) + TCS_STATUS));
	wr(rsc.base + RSC_IRQ_CLEAR, 1u << tcs);
	wr(rsc.base + RSC_TCS(tcs) + TCS_CONTROL, rd(rsc.base + RSC_TCS(tcs) + TCS_CONTROL) & ~(TCS_TRIGGER |
	    TCS_ACTIVE_MODE));
	/* The slot stays enabled: the votes stand while it is. A later vote reuses the slot. */
	lck_mtx_unlock(&hakios_rsc_lock);
	return done != 0;
}

static bool
rpmh_rail_vote(const char *name, uint32_t level)
{
	return rpmh_rail_votes(1, &name, &level);
}

#define GPU_VRM_GFX             0x42e00         /* cmd_db "vrm.gfx" (= smpd5): the GFX buck, direct */
#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define GFX_BRINGUP_MV          700             /* well inside the operating range, far from overvoltage */

/* The GFX rail, voted directly like the touch screen's IOVDD (the ARC "gfx.lvl" vote alone did
 * not bring the island up): voltage in mV, then enable. No mode change (keep XBL's). */
static bool
gpu_vrm_gfx_on(void)
{
	uint32_t address[2] = { GPU_VRM_GFX + VRM_VOLTAGE, GPU_VRM_GFX + VRM_ENABLE };
	uint32_t data[2] = { GFX_BRINGUP_MV, 1 };
	uint32_t status = 0;
	int tcs;

	announce("vote the GFX buck directly (700 mV, enable), as the touch screen votes its I/O supply");
	lck_mtx_lock(&hakios_rsc_lock);
	tcs = rpmh_tcs_pick();
	if (tcs < 0) {
		lck_mtx_unlock(&hakios_rsc_lock);
		return false;
	}
	wr(rsc.base + RSC_IRQ_CLEAR, 1u << tcs);
	for (unsigned c = 0; c < 2; c++) {
		wr(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(c), MSGID_WRITE_WAITED);
		wr(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(c) + 4, address[c]);
		wr(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(c) + 8, data[c]);
	}
	wr(rsc.base + RSC_TCS(tcs) + TCS_WAIT_FOR_DONE, 3);
	wr(rsc.base + RSC_TCS(tcs) + TCS_ENABLED, 3);
	settle();
	wr(rsc.base + RSC_TCS(tcs) + TCS_CONTROL, rd(rsc.base + RSC_TCS(tcs) + TCS_CONTROL) & ~TCS_TRIGGER);
	wr(rsc.base + RSC_TCS(tcs) + TCS_CONTROL, rd(rsc.base + RSC_TCS(tcs) + TCS_CONTROL) | TCS_ACTIVE_MODE);
	wr(rsc.base + RSC_TCS(tcs) + TCS_CONTROL, rd(rsc.base + RSC_TCS(tcs) + TCS_CONTROL) | TCS_TRIGGER);
	for (int i = 0; i < 1000 && !(status = rd(rsc.base + RSC_IRQ_STATUS) & (1u << tcs)); i++) {
		sleep_us(100);
	}
	printf("adreno: %u: RPMh %s; the commands' status %#x %#x, the TCS's %#x\n", step,
	    status ? "HAS DONE IT" : "HAS NOT SAID DONE",
	    rd(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(0) + 12), rd(rsc.base + RSC_TCS(tcs) + TCS_COMMAND(1) + 12),
	    rd(rsc.base + RSC_TCS(tcs) + TCS_STATUS));
	wr(rsc.base + RSC_IRQ_CLEAR, 1u << tcs);
	wr(rsc.base + RSC_TCS(tcs) + TCS_CONTROL, rd(rsc.base + RSC_TCS(tcs) + TCS_CONTROL) & ~(TCS_TRIGGER |
	    TCS_ACTIVE_MODE));
	/* The slot stays enabled: the vote stands while it is. A later vote reuses the slot. */
	lck_mtx_unlock(&hakios_rsc_lock);
	return status != 0;
}


/* ---- step 6: the first words from the GPU block ------------------------------------------------------- */

/*
 * dt: qcom,gmu@3d69000 "reg" at 0x3d68000, 0x37000 long on SM8650 (SC7280: 0x3d6a000, 0x34000).
 * Offsets in a6xx_gmu.xml are words from the GPU's start (0x3d00000); GMU_WORD() below turns
 * them into offsets from this block.
 */
static struct block gmu = { "gmu", 0x03d68000, 0x37000 };   /* SM8650: qcom,gmu reg 0x3d68000 0x37000 (SC7280: 0x3d6a000 0x34000) */
static struct block gmu_pdc = { "gmu_pdc", 0x0b280000, 0x10000 }; /* SM8650: qcom,gmu reg 0xb280000 0x10000 */
static struct block gmu_ao_blk = { "gmu_ao_blk", 0x03d40000, 0x10000 }; /* SM8650: qcom,gmu reg 0x3d40000 0x10000 (step 6 reads one word; the mapping's size matters to the hypervisor) */
/*
 * The GMU's register offsets (a6xx_gmu.xml) are words from the GPU's start (0x3d00000), not from
 * the GMU block (0x3d68000): Linux's gmu_read() subtracts the block's offset, GMU_BYTE_OFFSET
 * (a6xx_gmu.h). The constants below carry redwood's GMU at 0x3d6a000 subtracted (they came from
 * that driver); +0x2000 puts them back on shennong's 0x3d68000, exactly as
 * mariqnetr/hakios-shennong's shennong_adreno.c does with 4 * n - 0x68000 on this phone.
 * Without it every GMU register was read 0x2000 below its real address: the ITCM and CM3
 * windows faulted (they are holes there) while DTCM happened to answer some other word.
 */
#define GMU_WORD(n)             (4u * (n) + 0x2000)
#define GMU_DTCM                GMU_WORD(0x1c00)        /* the processor's 16K of data memory (its code: 0x0c00) */
#define GMU_ITCM                GMU_WORD(0x0c00)        /* its 16K of code memory */
#define GMU_DTCM_VERSIONS       GMU_WORD(0x1c00 + 0xff8) /* five words where loaded firmware carries its versions */
#define GMU_CM3_SYSRESET        GMU_WORD(0x5000)        /* 1: the processor is held in reset */
#define GMU_CM3_BOOT_CONFIG     GMU_WORD(0x5001)
#define GMU_CM3_FW_INIT_RESULT  GMU_WORD(0x501c)        /* 0xbabeface once firmware has started */
#define GMU_CM3_CFG             GMU_WORD(0x502d)
#define GMU_ALWAYS_ON_COUNTER_L GMU_WORD(0x5088)        /* counts the 19.2 MHz crystal */
#define GMU_ALWAYS_ON_COUNTER_H GMU_WORD(0x5089)
#define GMU_SPTPRAC_PWR_CLK_STATUS GMU_WORD(0x50d0)     /* bit 6: the 3D core has no power, bit 7: no clock */
#define GMU_RPMH_POWER_STATE    GMU_WORD(0x50ec)
#define GMU_HFI_CTRL_STATUS     GMU_WORD(0x5180)
#define GMU_HFI_VERSION_INFO    GMU_WORD(0x5181)
#define GMU_GENERAL_7           GMU_WORD(0x51cc)
#define GMU_GENERAL_8           GMU_WORD(0x51cd)        /* A7xx: where the log is (a6xx: pwr_col_cp_msg) */
#define GMU_GENERAL_9           GMU_WORD(0x51ce)        /* A7xx: how far the log was written; 0 before release */
#define GMU_GENERAL_10          GMU_WORD(0x51cf)        /* A7xx: which GPU this is (a6xx: hfi_sfr_addr) */
#define GMU_AO_HOST_INTERRUPT_STATUS GMU_WORD(0x9305)
#define GMU_RSCC_CONTROL_ACK    GMU_WORD(0x9308)
#define GMU_RSCC_CONTROL_REQ    GMU_WORD(0x9307)        /* before step 14: its pre-load wakes the channel */
#define GMU_AO_GPU_CX_BUSY_STATUS GMU_WORD(0x930c)
#define GMU_AHB_FENCE_STATUS    GMU_WORD(0x9313)
#define GMU_CX_FAL_INTF         GMU_WORD(0x50f0)        /* a6xx_gmu_fw_start votes the veto for FAL10 before loading */
#define GMU_CX_FALNEXT_INTF     GMU_WORD(0x50f1)        /* firmware: a7xx too (same names, same offsets) */

/*
 * dt: qcom,kgsl-3d0 "kgsl_3d0_reg_memory" at 0x3d00000 is the 3D core, and without power (the GMU
 * gives it) not to be touched -- except its bus interface ("GBIF", words 0x3c00 on in a6xx.xml),
 * which is in the CX half: the vendor's driver writes GBIF_HALT before it starts the GMU.
 * "cx_misc" at 0x3d9e000 is a page of odds and ends in the CX half.
 */
static struct block gbif = { "gbif", 0x03d00000 + 4 * 0x3c00, 0x1000 };

/* Forward: the 3D core's block and its registers (defined with step 17), probed in step 6. */
static struct block gpu;
#define GPU_WORD(n)             (4u * (n))
#define RBBM_STATUS             GPU_WORD(0x0210)
#define RBBM_INT_0_STATUS       GPU_WORD(0x0201)
#define CP_RB_BASE              GPU_WORD(0x0800)
#define CP_RB_RPTR              GPU_WORD(0x0806)

/* Forward: the always-on temperature sensors (defined beside step 21), read in step 6. */
static struct block tsens;
#define TSENS_STATUS(sensor)    (0xa0 + 4 * (sensor))
#define TSENS_VALID             (1u << 21)
/* The GPU's own sensors live in the third block (dt: gpuss-0..7 at tm 0xc22a000). */
static struct block tsens_gpu = { "tsens2", 0x0c22a000, 0x200 };
#define GBIF_SCACHE_CNTL0       (4 * 0x01)
#define GBIF_QSB_SIDE0          (4 * 0x03)      /* the bus interface's four sides */
#define GBIF_HALT               (4 * 0x45)
#define GBIF_HALT_ACK           (4 * 0x46)
static struct block cx_misc = { "cx_misc", 0x03d9e000, 0x2000 };   /* dt: kgsl-3d0 "cx_misc" 0x2000 */
#define CX_MISC_SYSTEM_CACHE_CNTL_0 (4 * 1)
#define CX_MISC_SYSTEM_CACHE_CNTL_1 (4 * 2)
#define CX_MISC_TCM_RET_CNTL    (4 * 0x39)        /* a7xx: TCM retention (a6xx.xml); Linux sets it before loading firmware */

static bool
step_first_words(void)
{
	uint64_t start, nanos;
	uint32_t before, hz;

	if (!cx_ready()) {
		return false;
	}
	announce("read the 3D core's switch: the GMU may live in its island");
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&gpucc, "gx_cfg_gdscr", GPUCC_GX_CFG_GDSCR);
	/* Sticky test: collapse bit is already 0 yet power is off. Set it, read back, clear it:
	 * if bit 0 never reads back 1, writes to the switch are blocked (hyp/XPU);
	 * if it does, the switch takes writes but its logic refuses to power on. */
	announce("test whether the 3D core's switch takes writes at all");
	put(&gpucc, "gx_gdscr_collapse", GPUCC_GX_GDSCR, rd(gpucc.base + GPUCC_GX_GDSCR) | GDSC_SW_COLLAPSE);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	put(&gpucc, "gx_gdscr_uncollapse", GPUCC_GX_GDSCR, rd(gpucc.base + GPUCC_GX_GDSCR) & ~GDSC_SW_COLLAPSE);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	if (!(rd(gpucc.base + GPUCC_GX_CFG_GDSCR) & GDSC_UP_COMPLETE)) {
		uint32_t gx = rd(gpucc.base + GPUCC_GX_GDSCR);

		if (gx & GDSC_HW_CONTROL) {
			printf("adreno: %u: GX is under hardware control: not ours to operate\n", step);
		} else {
		printf("adreno: %u: GX is off: voting its rail, then switching it on\n", step);
		/* Linux order (gdsc_enable -> toggle_logic): resets, clamp, REGULATOR, collapse.
		 * The rail vote goes after the clamp release, right before the switch. */
		/*
		 * Only GX's reset: the ACD (adaptive clock distribution) is the GMU firmware's to
		 * set up, and pulsing its resets here left it reporting "ClockAcdIfVer" at the
		 * speed vote (the reference driver never touches ACD).
		 */
		announce("pulse the 3D core's reset (GX)");
			put(&gpucc, "gx_bcr", GPUCC_GX_SW_RESET, rd(gpucc.base + GPUCC_GX_SW_RESET) | BCR_ASSERTED);
			delay_for_interval(1, NSEC_PER_MSEC);
			put(&gpucc, "gx_bcr", GPUCC_GX_SW_RESET, rd(gpucc.base + GPUCC_GX_SW_RESET) & ~BCR_ASSERTED);
			announce("pulse the AON reset and release the clamp (gx_clamp_io)");
			put(&gpucc, "gx_clamp_io", GPUCC_GX_CLAMP_IO, rd(gpucc.base + GPUCC_GX_CLAMP_IO) | AON_RESET);
			delay_for_interval(1, NSEC_PER_MSEC);
			put(&gpucc, "gx_clamp_io", GPUCC_GX_CLAMP_IO,
			    (rd(gpucc.base + GPUCC_GX_CLAMP_IO) & ~AON_RESET) & ~CLAMP_ASSERTED);
			get(&gpucc, "gx_clamp_io", GPUCC_GX_CLAMP_IO);
			announce("vote the rails after the clamp release, right before the switch");
			{
				static const char *const names[] = { "gfx.lvl", "cx.lvl", "mx.lvl" };
				static const uint32_t levels[] = { 432, 320, 320 };

				rpmh_rail_votes(3, names, levels);
			}
			delay_for_interval(50, NSEC_PER_MSEC);      /* the rails ramp before the switch */
			gx = rd(gpucc.base + GPUCC_GX_GDSCR);
			put(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR, gx & ~GDSC_SW_COLLAPSE);
			for (int i = 0; i < 5000 && !(rd(gpucc.base + GPUCC_GX_CFG_GDSCR) & GDSC_UP_COMPLETE); i++) {
				sleep_us(100);
			}
			get(&gpucc, "gx_cfg_gdscr", GPUCC_GX_CFG_GDSCR);
			if (!(rd(gpucc.base + GPUCC_GX_CFG_GDSCR) & GDSC_UP_COMPLETE)) {
				gx = rd(gpucc.base + GPUCC_GX_GDSCR);
				put(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR, gx & ~GDSC_SW_COLLAPSE);
				for (int i = 0; i < 5000 && !(rd(gpucc.base + GPUCC_GX_CFG_GDSCR) & GDSC_UP_COMPLETE);
				    i++) {
					sleep_us(100);
				}
				get(&gpucc, "gx_cfg_gdscr", GPUCC_GX_CFG_GDSCR);
			}
			if (rd(gpucc.base + GPUCC_GX_CFG_GDSCR) & GDSC_UP_COMPLETE) {
				put(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR,
				    rd(gpucc.base + GPUCC_GX_GDSCR) | (1u << 11));     /* RETAIN_FF */
				get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
			}
			printf("adreno: %u: GX is %s\n", step, (rd(gpucc.base + GPUCC_GX_CFG_GDSCR) & GDSC_UP_COMPLETE) ?
			    "on" : "STILL OFF (its rail is down: vote gfx.lvl)");
		}
	}
	/* The switch's status bits may lie under the hypervisor; the 3D core's own registers do not:
	 * readable means its island has power whatever the switch says (a hang means it does not). */
	announce("read the 3D core's status: if its island has power, this answers");
	get(&gpu, "rbbm_status", RBBM_STATUS);
	get(&gpu, "rbbm_int0_status", RBBM_INT_0_STATUS);
	get(&gpu, "cp_rb_rptr", CP_RB_RPTR);
	/* A read that answers says the bus is there; a write that sticks says the core is truly
	 * ours (hyp emulation would likely not keep state). Write a scratch value and put it back. */
	announce("write the 3D core's ring base and read it back: if it sticks, the core answers writes too");
	get(&gpu, "cp_rb_base", CP_RB_BASE);
	put(&gpu, "cp_rb_base", CP_RB_BASE, 0x12345000);
	get(&gpu, "cp_rb_base", CP_RB_BASE);
	put(&gpu, "cp_rb_base", CP_RB_BASE, 0);
	get(&gpu, "cp_rb_base", CP_RB_BASE);
	/* The 3D core's own clocks were never turned on (only the GMU's and the hub's were): without
	 * them its registers may take no writes. Turn them on and try the write again. */
	announce("turn the 3D core's clocks on and write its ring base again");
	clock_on(&gpucc, "gx_gfx3d", GPUCC_GX_GFX3D_CBCR, false);
	clock_on(&gpucc, "gx_gfx3d_rdvm", GPUCC_GX_GFX3D_RDVM_CBCR, false);
	clock_on(&gpucc, "gx_vsense", GPUCC_GX_VSENSE_CBCR, false);
	get(&gpucc, "gx_gfx3d", GPUCC_GX_GFX3D_CBCR);
	get(&gpucc, "gx_gfx3d_rdvm", GPUCC_GX_GFX3D_RDVM_CBCR);
	get(&gpucc, "gx_vsense", GPUCC_GX_VSENSE_CBCR);
	put(&gpu, "cp_rb_base", CP_RB_BASE, 0x12345000);
	get(&gpu, "cp_rb_base", CP_RB_BASE);
	put(&gpu, "cp_rb_base", CP_RB_BASE, 0);
	/* Vote efficacy, read back through hardware: the GFX rail has no other voter in these runs.
	 * Walk every corner of gfx.lvl and watch the GX sequencer after each: a twitch anywhere
	 * means the votes move the rail (and where its threshold is); flat means they change nothing. */
	announce("walk every corner of the GFX rail and watch the 3D core's switch after each");
	{
		static const uint16_t corners[] = { 0, 52, 56, 60, 64, 80, 128, 144, 192, 224, 256, 320, 384, 416, 432 };
		for (unsigned i = 0; i < sizeof(corners) / sizeof(corners[0]); i++) {
			rpmh_rail_vote("gfx.lvl", corners[i]);
			delay_for_interval(50, NSEC_PER_MSEC);
			printf("adreno: %u: gfx.lvl %u: gx_gdscr %#x, gx_cfg %#x\n", step, corners[i],
			    rd(gpucc.base + GPUCC_GX_GDSCR), rd(gpucc.base + GPUCC_GX_CFG_GDSCR));
		}
	}
	/* The thermometer does not lie: leakage warms the die when a rail comes up. Hold the rail
	 * at the top, read the two GPU sensors, hold the whole GMU in reset, read again: a drop
	 * means the CM3 runs (its clocks reach it) and only access is blocked; none means it never
	 * runs (its clocks are gated). Packed transfers throughout. The soak already proved the
	 * rails (adreno_soak=N: iterations of 10 s each, default 5; 0 skips both soaks but still
	 * reads the sensors once, for runs that only pass through). */
	announce("hold the top corner, read the GPU sensors, hold the GMU in reset, read again");
	{
		int32_t running[2], held[2];
		uint32_t soak = soak_default;

		(void)PE_parse_boot_argn("adreno_soak", &soak, sizeof(soak));
		if (soak > 5) {
			soak = 5;
		}
		need(&tsens_gpu);
		if (!rpmh_rail_votes(3, (const char *const[]) { "gfx.lvl", "cx.lvl", "mx.lvl" },
		    (const uint32_t[]) { 432, 320, 320 })) {
			return false;
		}
		printf("adreno: %u: soak entered; delaying\n", step);
		for (unsigned s = 0; s < soak; s++) {
			spin_sec(10);
			printf("adreno: %u: running at top: %u/50 s\n", step, (s + 1) * 10);
		}
		for (unsigned i = 0; i < 2; i++) {
			running[i] = -2730;
			for (unsigned again = 0; again < 16 && running[i] == -2730; again++) {
				uint32_t status = rd(tsens_gpu.base + TSENS_STATUS(1 + i));

				if (status & TSENS_VALID) {
					running[i] = (int32_t)(status << 20) >> 20;
				}
			}
		}
		put(&gpucc, "gmu_bcr_hold", GPUCC_GMU_BCR, rd(gpucc.base + GPUCC_GMU_BCR) | BCR_ASSERTED);
		for (unsigned s = 0; s < soak; s++) {
			spin_sec(10);
			printf("adreno: %u: held in reset: %u/50 s\n", step, (s + 1) * 10);
		}
		for (unsigned i = 0; i < 2; i++) {
			held[i] = -2730;
			for (unsigned again = 0; again < 16 && held[i] == -2730; again++) {
				uint32_t status = rd(tsens_gpu.base + TSENS_STATUS(1 + i));

				if (status & TSENS_VALID) {
					held[i] = (int32_t)(status << 20) >> 20;
				}
			}
		}
		put(&gpucc, "gmu_bcr_hold", GPUCC_GMU_BCR, rd(gpucc.base + GPUCC_GMU_BCR) & ~BCR_ASSERTED);
		printf("adreno: %u: GPU sensors running %d.%d %d.%d, held %d.%d %d.%d degrees\n", step,
		    running[0] / 10, running[0] % 10 < 0 ? -(running[0] % 10) : running[0] % 10,
		    running[1] / 10, running[1] % 10 < 0 ? -(running[1] % 10) : running[1] % 10,
		    held[0] / 10, held[0] % 10 < 0 ? -(held[0] % 10) : held[0] % 10,
		    held[1] / 10, held[1] % 10 < 0 ? -(held[1] % 10) : held[1] % 10);
	}
	announce("read the GMU's resets: a block held in reset does not answer its registers");
	get(&gpucc, "gmu_bcr", GPUCC_GMU_BCR);
	get(&gpucc, "cx_bcr", GPUCC_CX_BCR);
	get(&gpucc, "gx_bcr", GPUCC_GX_SW_RESET);
	get(&gpucc, "gx_acd_bcr", GPUCC_GX_ACD_BCR);
	get(&gpucc, "gx_acd_iroot_bcr", GPUCC_GX_ACD_IROOT_BCR);
	get(&gpucc, "gx_clamp_io", GPUCC_GX_CLAMP_IO);
	announce("read every other reset in the GPU clock controller (an asserted one darkens its block)");
	get(&gpucc, "xo_bcr", 0x9000);
	get(&gpucc, "gfx3d_aon_bcr", 0x9198);
	get(&gpucc, "fast_hub_bcr", 0x93e4);
	get(&gpucc, "ff_bcr", 0x9470);
	if (rd(gpucc.base + GPUCC_GMU_BCR) & BCR_ASSERTED) {
		printf("adreno: %u: the GMU is held in reset: letting go of it\n", step);
		put(&gpucc, "gmu_bcr", GPUCC_GMU_BCR, rd(gpucc.base + GPUCC_GMU_BCR) & ~BCR_ASSERTED);
		delay_for_interval(1, NSEC_PER_MSEC);
		get(&gpucc, "gmu_bcr", GPUCC_GMU_BCR);
	}
	/* The CM3 runs whatever XBL left (clocks on, never held): its fetches may wedge the bus
	 * against our ITCM writes (step 14 dies on the first). Holding the whole GMU in reset
	 * through GPUCC (safe) does not bring ITCM back: the window itself is dark (step 14 drops
	 * the SMMU route first instead). */
	announce("hold the whole GMU in reset and back: the reset itself must not hang the bus");
	put(&gpucc, "gmu_bcr", GPUCC_GMU_BCR, rd(gpucc.base + GPUCC_GMU_BCR) | BCR_ASSERTED);
	get(&gpucc, "gmu_bcr", GPUCC_GMU_BCR);
	get(&gmu, "dtcm+0 under reset", GMU_DTCM);
	put(&gpucc, "gmu_bcr", GPUCC_GMU_BCR, rd(gpucc.base + GPUCC_GMU_BCR) & ~BCR_ASSERTED);
	get(&gmu, "dtcm+0 released", GMU_DTCM);
	announce("probe the 3D core's bus interface (0x3d0f000): if GX is really on, it answers");
	get(&gbif, "canary", 0);
	/* The GMU's core registers (cm3_*) fault on this boot; probe its DTCM (where firmware
	 * goes) first, which may live in a different island. */
	announce("probe the GMU's data memory (DTCM at +0x7000): the firmware's place");
	get(&gmu, "dtcm+0", GMU_DTCM);
	get(&gmu, "dtcm+4", GMU_DTCM + 4);
	{
		uint32_t probe = 0;

		/* A warm reboot from an Android that has the GPU up may leave the islands powered:
		 * probe the ITCM (dark on a cold boot: the read hangs the core) only when asked.
		 * The TCM retention switch lives in cx_misc, a block that answers: turn it on
		 * first (holding the GMU in reset does not bring the code memory back). */
		(void)PE_parse_boot_argn("adreno_itcm", &probe, sizeof(probe));
		if (probe) {
			announce("turn on TCM retention, then probe the code memory");
			put(&cx_misc, "tcm_ret_cntl", CX_MISC_TCM_RET_CNTL, 1);
			get(&cx_misc, "tcm_ret_cntl", CX_MISC_TCM_RET_CNTL);
			announce("probe the GMU's code memory (ITCM at +0x3000)");
			get(&gmu, "itcm+0", GMU_ITCM);
			/* Linux (a6xx_gmu_fw_start) votes the FAL veto before loading firmware. */
			announce("vote the firewall veto for FAL10");
			get(&gmu, "cx_falnext_intf", GMU_CX_FALNEXT_INTF);
			get(&gmu, "cx_fal_intf", GMU_CX_FAL_INTF);
			put(&gmu, "cx_falnext_intf", GMU_CX_FALNEXT_INTF, 1);
			put(&gmu, "cx_fal_intf", GMU_CX_FAL_INTF, 1);
			get(&gmu, "cx_fal_intf", GMU_CX_FAL_INTF);
		}
	}
	{
		/* One GMU word, chosen by boot-arg: where the dark region begins and ends, one run a word. */
		uint32_t word = 0;

		if (PE_parse_boot_argn("adreno_gmuread", &word, sizeof(word)) && word < 0xd400) {
			announce("read one GMU word chosen by boot-arg");
			get(&gmu, "probed", GMU_WORD(word));
		}
	}
	announce("read the GMU's always-on corners first (PDC at 0xb280000, AO block at 0x3d40000)");
	get(&gmu_pdc, "rscc_reg_0", 0);
	get(&gmu_ao_blk, "ao_blk_dec0", 0);
	announce("read registers of the GMU (0x3d68000): the first words from the GPU block itself");
#if 0 /* the cm3_* system registers fault on this boot (unpowered island or XPU); revisited
       * once the DTCM probe above shows whether the GMU answers at all */
	get(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET);
	get(&gmu, "cm3_boot_config", GMU_CM3_BOOT_CONFIG);
	get(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
	get(&gmu, "cm3_cfg", GMU_CM3_CFG);
	get(&gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	get(&gmu, "hfi_version_info", GMU_HFI_VERSION_INFO);
	get(&gmu, "general_7", GMU_GENERAL_7);
	get(&gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	get(&gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
	get(&gmu, "ahb_fence_status", GMU_AHB_FENCE_STATUS);
	get(&gmu, "always_on_counter_h", GMU_ALWAYS_ON_COUNTER_H);
	get(&gmu, "always_on_counter_l", GMU_ALWAYS_ON_COUNTER_L);
#endif
#if 0 /* same fault class as cm3_* above */
	start = mach_absolute_time();
	before = rd(gmu.base + GMU_ALWAYS_ON_COUNTER_L);
	sleep_ms(10);
	hz = rd(gmu.base + GMU_ALWAYS_ON_COUNTER_L) - before;
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	hz = nanos ? (uint32_t)((uint64_t)hz * NSEC_PER_SEC / nanos) : 0;
	printf("adreno: %u: the GMU's counter counts at %u Hz: %s\n", step, hz, hz > 18000000 && hz < 20500000 ?
	    "the 19.2 MHz crystal: THE GPU BLOCK IS ALIVE" : "not the crystal's 19.2 MHz (firmware may start it): see the rest");
#endif
	for (uint32_t i = 0; i < 5; i++) {
		get(&gmu, "dtcm, where firmware has its versions", GMU_DTCM_VERSIONS + 4 * i);
	}

	announce("read the GPU's bus interface (0x3d0f000) and the CX odds and ends (0x3d9e000)");
	get(&gbif, "scache_cntl0", GBIF_SCACHE_CNTL0);
	get(&gbif, "halt", GBIF_HALT);
	get(&gbif, "halt_ack", GBIF_HALT_ACK);
	get(&cx_misc, "system_cache_cntl_0", CX_MISC_SYSTEM_CACHE_CNTL_0);
	get(&cx_misc, "system_cache_cntl_1", CX_MISC_SYSTEM_CACHE_CNTL_1);
	return true;
}

/* ---- step 7: the GMU's channel to RPMh ----------------------------------------------------------------- */

/*
 * dt: qcom,kgsl-3d0 "rscc" at 0x3de0000: the same kind of command slots through which this
 * kernel asks RPMh for the touch screen's supply, but the GMU's own; through them its firmware
 * raises the 3D core's rail. Offsets in words: a6xx_gmu.xml, domain A6XX_RSCC.
 */
static struct block rscc = { "rscc", 0x03d50000, 0x2000 };  /* SM8650: kgsl-3d0 "rscc" 0x3d50000 (SC7280: 0x3de0000) */
#define RSCC_RSC_STATUS0_DRV0   (4 * 0x004)
#define RSCC_PDC_SLAVE_ID_DRV0  (4 * 0x00b)
#define RSCC_SEQ_BUSY_DRV0      (4 * 0x101)
#define RSCC_SEQ_MEM_0_DRV0     (4 * 0x154)      /* A7xx (a6xx was 0x180; mariqnetr/hakios-shennong's RSCC_SEQ_MEM_0_DRV0_A7) */
#define RSCC_TCS0_DRV0_STATUS   (4 * 0x346)
#define RSCC_ASLEEP             (1u << 16)      /* of rsc_status0: handed over to the always-on sequencer */
#define RSCC_DRV_CONFIG         0x00c
#define RSCC_SLOTS              0xd00           /* +0 interrupts enabled, +4 pending */
#define RSCC_SLOT_SIZE          0x2a0

/*
 * The channel's state and its four command slots (Linux's rpmh-rsc.c: slot n at 0xd00 + 0x2a0 n:
 * +0x10 commands whose completion is waited for, +0x14 control, +0x18 idle, +0x1c commands
 * enabled, then 20 bytes a command from +0x30: number, address, data, status).
 */
static void
rscc_show(void)
{
	get(&rscc, "drv config", RSCC_DRV_CONFIG);
	get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	get(&rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	get(&rscc, "slots' interrupts enabled", RSCC_SLOTS);
	get(&rscc, "slots' interrupts pending", RSCC_SLOTS + 4);
	for (uint32_t slot = 0; slot < 4; slot++) {
		vm_offset_t at = rscc.base + RSCC_SLOTS + RSCC_SLOT_SIZE * slot;

		printf("adreno: %u: rscc slot %u: wait %#x, control %#x, idle %#x, enabled %#x; commands (number, address, data, "
		    "status):\n", step, slot, rd(at + 0x10), rd(at + 0x14), rd(at + 0x18), rd(at + 0x1c));
		printf("adreno: %u:   %x %x %x %x | %x %x %x %x | %x %x %x %x | %x %x %x %x\n", step,
		    rd(at + 0x30), rd(at + 0x34), rd(at + 0x38), rd(at + 0x3c), rd(at + 0x44), rd(at + 0x48), rd(at + 0x4c),
		    rd(at + 0x50), rd(at + 0x58), rd(at + 0x5c), rd(at + 0x60), rd(at + 0x64), rd(at + 0x6c), rd(at + 0x70),
		    rd(at + 0x74), rd(at + 0x78));
	}
}

static bool
step_rscc(void)
{
	printf("adreno: %u: step 7 entered\n", step);
	if (!cx_ready()) {
		return false;
	}
	/* Upstream a6xx_rpmh_start wakes the RSC channel through GMU MMIO
	 * (RSCC_CONTROL_REQ bit 1, poll ACK) BEFORE any direct RSCC touch:
	 * the RSCC block wedges the bus while its channel sleeps. The GMU
	 * answers MMIO (DTCM reads proven); if even the GMU ACK register
	 * faults, the panic names the island. No ACK: RSC down, stop here
	 * instead of wedging on the RSCC read. */
	announce("wake the GMU's RPMh channel through the GMU (upstream a6xx_rpmh_start)");
	get(&gmu, "rscc_control_ack as found", GMU_RSCC_CONTROL_ACK);
	put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 2);
	if (!wait_for(&gmu, GMU_RSCC_CONTROL_ACK, 2, 2, 100)) {
		printf("adreno: %u: RSCC wake not acked: the RSC channel is down, RSCC left untouched (no wedge)\n",
		    step);
		get(&gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
		return false;
	}
	printf("adreno: %u: RSCC wake acked\n", step);
	get(&gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
	put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
	announce("read the GMU's RPMh channel (0x3de0000)");
	get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	get(&rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0);
	get(&rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	get(&rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0);
	get(&rscc, "tcs0_drv0_status", RSCC_TCS0_DRV0_STATUS);
	get(&gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
	return true;
}

/* ---- steps 8 and 9: the SMMU --------------------------------------------------------------------------- */

/*
 * dt: kgsl-smmu@3da0000 (qcom,qsmmu-v500: an Arm MMU-500), 0x20000 long, with "qcom,skip-init":
 * the vendor's driver leaves its stream table as it finds it. Its streams (dt: qcom,kgsl-iommu
 * and qcom,gmu, "iommus"): 0 the GPU, 1 its low-priority twin, 2 secure content, 5 the GMU.
 * The global registers here are the ones the hypervisor imitates; offsets: arm-smmu.h.
 */
static struct block smmu = { "smmu", 0x03da0000, 0x40000 }; /* SM8650 kgsl-smmu: 0x40000 (not SC7280's 0x20000) */
#define SMMU_SCR0               0x000
#define SMMU_IDR0               0x020           /* [7:0] stream match registers */
#define SMMU_IDR1               0x024           /* bit 31: 64K pages, [30:28] log2(pages)-1, [7:0] translation contexts */
#define SMMU_IDR2               0x028
#define SMMU_IDR7               0x03c
#define SMMU_SGFSR              0x048
#define SMMU_SMR(n)             (0x800 + 4 * (n))       /* bit 31 valid, [30:16] mask, [14:0] stream */
#define SMMU_S2CR(n)            (0xc00 + 4 * (n))       /* [17:16] 0 translate 1 bypass 2 fault, [7:0] context */
#define SMMU_CBAR(n)            (4 * (n))               /* in the second page; [17:16] kind of context */
#define SMMU_CB_SCTLR           0x00            /* a context's own page: bit 0 = translation on */
#define SMMU_CB_TTBR0           0x20
#define SMMU_CB_TCR             0x30
#define SMMU_CB_FSR             0x58

static uint32_t smmu_page, smmu_pages, smmu_contexts, smmu_matches;

/* The layout of the SMMU's register space from its ID registers; false if it is not what the device tree says. */
static bool
smmu_layout(void)
{
	uint32_t idr0 = get(&smmu, "idr0", SMMU_IDR0), idr1 = get(&smmu, "idr1", SMMU_IDR1);

	smmu_page = idr1 >> 31 ? 0x10000 : 0x1000;
	smmu_pages = 2u << (idr1 >> 28 & 7);
	smmu_contexts = idr1 & 0xff;
	smmu_matches = idr0 & 0xff;
	printf("adreno: %u: SMMU: %u stream match registers, %u contexts, %u pages of %#x before the contexts' own\n", step,
	    smmu_matches, smmu_contexts, smmu_pages, smmu_page);
	if (2 * smmu_pages * smmu_page != smmu.size) {
		printf("adreno: %u: that makes %#x of registers, the device tree says %#x: not reading further\n", step,
		    2 * smmu_pages * smmu_page, smmu.size);
		return false;
	}
	return true;
}

static bool
step_smmu(void)
{
	if (!cx_ready()) {
		return false;
	}
	announce("read the ID registers of the GPU's SMMU (0x3da0000): global registers, which the hypervisor answers for");
	if (!smmu_layout()) {
		return false;
	}
	get(&smmu, "idr2", SMMU_IDR2);
	get(&smmu, "idr7", SMMU_IDR7);
	get(&smmu, "scr0", SMMU_SCR0);
	get(&smmu, "sgfsr", SMMU_SGFSR);

	announce("read the SMMU's stream table and the kinds of its contexts, as the boot loader and hypervisor left them");
	for (uint32_t i = 0; i < smmu_matches && i < 16; i++) {
		get(&smmu, "smr", SMMU_SMR(i));
		get(&smmu, "s2cr", SMMU_S2CR(i));
	}
	for (uint32_t i = 0; i < smmu_contexts && i < 16; i++) {
		get(&smmu, "cbar", smmu_page + SMMU_CBAR(i));
	}
	return true;
}

/*
 * Only context 0, the one both the vendor's driver and Linux give the GPU itself: of the others
 * at least one belongs to TrustZone (secure content), and not all can be expected to answer.
 */
static bool
step_smmu_context(void)
{
	uint32_t context;

	if (!cx_ready()) {
		return false;
	}
	announce("read translation context 0 of the SMMU: registers of the hardware itself, not the hypervisor's");
	if (!smmu_layout()) {
		return false;
	}
	context = smmu_pages * smmu_page;
	get(&smmu, "cb0 sctlr", context + SMMU_CB_SCTLR);
	get(&smmu, "cb0 ttbr0, low", context + SMMU_CB_TTBR0);
	get(&smmu, "cb0 ttbr0, high", context + SMMU_CB_TTBR0 + 4);
	get(&smmu, "cb0 tcr", context + SMMU_CB_TCR);
	get(&smmu, "cb0 fsr", context + SMMU_CB_FSR);
	return true;
}

/* ---- step 10: the GMU's memory -------------------------------------------------------------------------- */

/*
 * Firmware is loaded by writing it through these registers into the processor's memory while
 * the processor is held in reset (a6xx_gmu_fw_load). Two words of data memory go there and back,
 * and what was there is put back.
 */
static bool
step_gmu_memory(void)
{
	static const uint32_t pattern[2] = { 0x600d0001, 0x0a110002 };
	uint32_t was[2], back[2];

	if (!cx_ready()) {
		return false;
	}
	announce("hold the GMU's processor in reset, write two words into its data memory (0x3d71000), read them back");
#if 0 /* CM3 system registers fault on this boot (see step 6); DTCM is tested directly below */
	if (get(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT) == 0xbabeface) {
		printf("adreno: %u: firmware is running in the GMU: leaving its memory alone\n", step);
		return false;
	}
	put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	get(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET);
#endif
	for (int i = 0; i < 2; i++) {
		was[i] = get(&gmu, "dtcm", GMU_DTCM + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		put(&gmu, "dtcm", GMU_DTCM + 4 * i, pattern[i]);
	}
	for (int i = 0; i < 2; i++) {
		back[i] = get(&gmu, "dtcm", GMU_DTCM + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		put(&gmu, "dtcm", GMU_DTCM + 4 * i, was[i]);
	}
	printf("adreno: %u: the GMU's memory %s\n", step, back[0] == pattern[0] && back[1] == pattern[1] ?
	    "TAKES WHAT IS WRITTEN: its firmware can be loaded" : "does not hold what was written");
	return back[0] == pattern[0] && back[1] == pattern[1];
}

/* ---- memory the GPU block reaches ------------------------------------------------------------------- */

/*
 * Whatever in the GPU block reads or writes memory -- the GMU's processor, later the 3D core --
 * does it through the SMMU, which makes of the address it uses ("the GPU's address" below) a
 * physical one by walking page tables of ours, as a processor's MMU does: here always three
 * levels of 4K pages, 39 bits of address (dt: qcom,use-3-lvl-tables). The SMMU has seven such
 * translations ("contexts") and a table of which stream of requests -- 0 is the 3D core, 5 the
 * GMU (dt: iommus) -- goes through which. Formats and the order of programming: Linux
 * drivers/iommu/io-pgtable-arm.c and arm-smmu.c.
 */
#define PTE_TABLE               3ull
#define PTE_PAGE                3ull
#define PTE_CACHED              (1ull << 2)     /* memory attribute 1 of SMMU_MAIR0; without it 0, uncached */
#define PTE_UNPRIVILEGED        (1ull << 6)     /* the 3D core's accesses are; the GMU's are not */
#define PTE_SHARED              (2ull << 8)
#define PTE_ACCESSED            (1ull << 10)
#define PTE_NOT_GLOBAL          (1ull << 11)
#define PTE_ADDRESS             0x0000fffffffff000ull
#define PTE_GMU                 (PTE_SHARED | PTE_ACCESSED | PTE_NOT_GLOBAL)

#define SMMU_S2CR_FAULT         (2u << 16)
#define SMMU_SMR_VALID          (1u << 31)
#define SMMU_STREAM_MASK        0               /* dt: the third cell of every "iommus" of this SMMU (0 for streams 0 and 5) */
#define SMMU_CBAR_STAGE_1       (1u << 16 | 3u << 8 | 0xfu << 12)       /* our tables alone decide; weakest defaults */
#define SMMU_CBA2R(n)           (0x800 + 4 * (n))                       /* in the second page, like CBAR */
#define SMMU_CBA2R_64_BIT       1
#define SMMU_CB_TCR2            0x10
#define SMMU_CB_TTBR1           0x28
#define SMMU_CB_MAIR0           0x38
#define SMMU_CB_MAIR1           0x3c
#define SMMU_CB_FAR             0x60
#define SMMU_CB_FSYNR0          0x68
#define SMMU_CB_TLBIASID        0x610
#define SMMU_CB_TLBSYNC         0x7f0
#define SMMU_CB_TLBSTATUS       0x7f4
#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 12) /* on; faults recorded, no interrupt */
#define SMMU_TCR_39_BITS        (25u | 1u << 8 | 1u << 10 | 3u << 12 | 1u << 23)   /* one table of 4K pages, cached walks */
#define SMMU_TCR2               (1u | 1u << 4 | 7u << 15)       /* 36 bits of physical address, 16 of context tag */
#define SMMU_MAIR0              0xf404ff44      /* Linux's: 0 uncached, 1 cached, 2 device */
#define SMMU_FSR_ALL            0xc00001fe      /* every kind of fault, and "several" */

extern void loader_return(void);

/* Until every write to memory so far has been carried out. */
static void
settle(void)
{
	__asm__ volatile ("dsb sy");
}

/* Push what this processor has written to a stretch of memory out of its cache, and forget it: the GPU block reads memory. */
static void
to_memory(vm_offset_t start, vm_size_t size)
{
	for (vm_offset_t line = start & ~(vm_offset_t)63; line < start + size; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	settle();
}

#define SPACE_TABLES            1024            /* 2 GB of addresses, were they all in use */

struct gpu_space {
	const char *name;
	uint32_t context;               /* which of the SMMU's */
	uint32_t control;               /* bits of its control register besides the usual */
	uint32_t table_count;
	uint64_t *root;
	struct {
		uint64_t phys;
		uint64_t *table;
		bool changed;           /* since it was last written out of this processor's cache (space_commit()) */
	} tables[SPACE_TABLES];
	uint64_t *last_entry, *last_table;      /* the level 2 entry looked up last, and its table */
	uint32_t last_changed;                  /* the table an entry was written in last */
};

static uint64_t *
space_new_table(struct gpu_space *space)
{
	static vm_offset_t spare;
	static unsigned spare_left;
	uint64_t *table;

	if (space->table_count == SPACE_TABLES) {
		return NULL;
	}
	if (spare_left == 0) {
		if (kmem_alloc(kernel_map, &spare, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
		    KERN_SUCCESS) {
			return NULL;
		}
		spare_left = PAGE_SIZE / 4096;
	}
	table = (uint64_t *)(spare + PAGE_SIZE - 4096 * spare_left--);
	space->tables[space->table_count].phys = kvtophys((vm_offset_t)table);
	space->tables[space->table_count++].table = table;
	return table;
}

/* The table an entry of a higher table leads to; made if the entry is empty. */
/* An entry of one of the tables has been written: that table is to go out to memory. */
static void
space_changed(struct gpu_space *space, const uint64_t *entry)
{
	if ((uintptr_t)entry - (uintptr_t)space->tables[space->last_changed].table < 4096) {
		space->tables[space->last_changed].changed = true;      /* page after page of one buffer */
		return;
	}
	for (uint32_t i = space->table_count; i-- > 0;) {
		if ((uintptr_t)entry - (uintptr_t)space->tables[i].table < 4096) {
			space->tables[i].changed = true;
			space->last_changed = i;
			return;
		}
	}
}

/* The SMMU reads the tables from memory, not from this processor's cache. */
static void
space_commit(struct gpu_space *space)
{
	for (uint32_t i = 0; i < space->table_count; i++) {
		if (space->tables[i].changed) {
			to_memory((vm_offset_t)space->tables[i].table, 4096);
			space->tables[i].changed = false;
		}
	}
}

static uint64_t *
space_next(struct gpu_space *space, uint64_t *entry)
{
	uint64_t *table;

	if (*entry & 1) {
		for (uint32_t i = 0; i < space->table_count; i++) {
			if (space->tables[i].phys == (*entry & PTE_ADDRESS)) {
				return space->tables[i].table;
			}
		}
		return NULL;
	}
	table = space_new_table(space);
	if (table != NULL) {
		*entry = kvtophys((vm_offset_t)table) | PTE_TABLE;
		space_changed(space, entry);
	}
	return table;
}

/* One 4K page. */
static bool
space_map(struct gpu_space *space, uint64_t address, uint64_t phys, uint64_t attributes)
{
	uint64_t *level2, *level3;

	if (address >> 39 || (space->root == NULL && (space->root = space_new_table(space)) == NULL)) {
		return false;
	}
	level2 = space_next(space, &space->root[address >> 30 & 0x1ff]);
	if (level2 == NULL) {
		return false;
	}
	if (space->last_entry == &level2[address >> 21 & 0x1ff]) {
		level3 = space->last_table;             /* page after page of one buffer: the same table */
	} else {
		level3 = space_next(space, &level2[address >> 21 & 0x1ff]);
		space->last_entry = &level2[address >> 21 & 0x1ff];
		space->last_table = level3;
	}
	if (level3 == NULL) {
		space->last_entry = NULL;
		return false;
	}
	level3[address >> 12 & 0x1ff] = phys == 0 && attributes == 0 ? 0 : phys | attributes | PTE_PAGE;
	space_changed(space, level3);
	return true;
}

/* Memory of ours that the GPU block sees at an address of its own. */
struct gpu_block {
	uint64_t address;               /* the GPU's */
	uint32_t size;
	vm_offset_t memory;             /* ours */
};

static bool
block_new(struct gpu_space *space, struct gpu_block *block, uint64_t address, uint32_t size, uint64_t attributes)
{
	block->address = address;
	block->size = (size + 4095) & ~4095u;
	if (kmem_alloc(kernel_map, &block->memory, round_page(block->size), KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	for (uint32_t offset = 0; offset < block->size; offset += 4096) {
		if (!space_map(space, address + offset, kvtophys(block->memory + offset), attributes)) {
			return false;
		}
	}
	to_memory(block->memory, block->size);
	printf("adreno: %u: %s sees %#llx..%#llx in memory of ours (%#llx)\n", step, space->name, address,
	    address + block->size - 1, kvtophys(block->memory));
	return true;
}

/*
 * A second view of a block without this processor's cache in between, for memory that both
 * sides write a word at a time. Only blocks of one page of ours: those are in one piece.
 */
static vm_offset_t
block_uncached(const struct gpu_block *block)
{
	uint64_t phys = kvtophys(block->memory);

	for (uint32_t offset = 0; offset < block->size; offset += 4096) {
		if (kvtophys(block->memory + offset) != phys + offset) {
			return 0;
		}
	}
	return ml_io_map_wcomb(phys, block->size);
}

static uint32_t
smmu_context(const struct gpu_space *space)
{
	return (smmu_pages + space->context) * smmu_page;
}

/* What a context has recorded of a request it could not serve. */
static bool
space_faulted(const struct gpu_space *space)
{
	uint32_t context = smmu_context(space), status = rd(smmu.base + context + SMMU_CB_FSR);

	if ((status & SMMU_FSR_ALL) == 0) {             /* bits 10:9 only tell the format of the syndrome */
		return false;
	}
	printf("adreno: %u: THE SMMU REFUSED %s: status %#x, address %#llx, syndrome %#x\n", step, space->name, status,
	    (uint64_t)rd(smmu.base + context + SMMU_CB_FAR + 4) << 32 | rd(smmu.base + context + SMMU_CB_FAR),
	    rd(smmu.base + context + SMMU_CB_FSYNR0));
	return true;
}

/*
 * One more stream through a context that is on. A match is taken only as the device tree has
 * it, a stream and the mask 0: anything else the hypervisor refuses (on this phone, hanging the
 * bus instead of reading the entry back as 0).
 */
static bool
space_stream(struct gpu_space *space, uint32_t match, uint32_t stream)
{
	put(&smmu, "s2cr", SMMU_S2CR(match), space->context);
	put(&smmu, "smr", SMMU_SMR(match), SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | stream);
	if (get(&smmu, "smr", SMMU_SMR(match)) != (SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | stream) ||
	    (get(&smmu, "s2cr", SMMU_S2CR(match)) & 0x300ff) != space->context) {
		printf("adreno: %u: the SMMU did not take what was written: stream %u is not going through context %u\n", step,
		    stream, space->context);
		return false;
	}
	return true;
}

/* Give a context our tables and send a stream through it; `match` is the entry of the stream table to use. */
static bool
space_on(struct gpu_space *space, uint32_t match, uint32_t stream)
{
	uint32_t context = smmu_context(space);
	uint64_t root = space->tables[0].phys | (uint64_t)space->context << 48;        /* tagged with the context's number */

	/* Probe: writing an SMR entry hangs this phone's bus (step 13 dies on it) while its
	 * neighbours (S2CR, CBAR, CBA2R) take writes. Write the entry's own value back first:
	 * a hang here means the hypervisor traps the address itself; going on means the valid
	 * entry's effect is what wedges it, and the order below (context before stream) is suspect. */
	announce("probe the SMMU's stream table: write entry's own value back");
	get(&smmu, "smr", SMMU_SMR(match));
	put(&smmu, "smr", SMMU_SMR(match), rd(smmu.base + SMMU_SMR(match)));
	get(&smmu, "smr", SMMU_SMR(match));
	/* Route an idle stream (0, the 3D core's: its island is off, so nothing issues it)
	 * through entry 0: a hang here is the VALID bit itself (hypervisor or hardware);
	 * going on pins the hang on stream 5's live traffic (the GMU, out of reset). */
	announce("probe the stream table with a valid entry for an idle stream");
	put(&smmu, "s2cr", SMMU_S2CR(0), space->context);
	put(&smmu, "smr", SMMU_SMR(0), SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | 0);
	get(&smmu, "smr", SMMU_SMR(0));
	get(&smmu, "s2cr", SMMU_S2CR(0));
	for (uint32_t i = 0; i < space->table_count; i++) {
		to_memory((vm_offset_t)space->tables[i].table, 4096);
	}
	put(&smmu, "cb sctlr", context + SMMU_CB_SCTLR, 0);
	put(&smmu, "cba2r", smmu_page + SMMU_CBA2R(space->context), SMMU_CBA2R_64_BIT);
	put(&smmu, "cbar", smmu_page + SMMU_CBAR(space->context), SMMU_CBAR_STAGE_1);
	put(&smmu, "cb tcr2", context + SMMU_CB_TCR2, SMMU_TCR2);
	put(&smmu, "cb tcr", context + SMMU_CB_TCR, SMMU_TCR_39_BITS);
	put(&smmu, "cb ttbr0, low", context + SMMU_CB_TTBR0, (uint32_t)root);
	put(&smmu, "cb ttbr0, high", context + SMMU_CB_TTBR0 + 4, (uint32_t)(root >> 32));
	put(&smmu, "cb ttbr1, low", context + SMMU_CB_TTBR1, 0);
	put(&smmu, "cb ttbr1, high", context + SMMU_CB_TTBR1 + 4, 0);
	put(&smmu, "cb mair0", context + SMMU_CB_MAIR0, SMMU_MAIR0);
	put(&smmu, "cb mair1", context + SMMU_CB_MAIR1, 0);
	put(&smmu, "cb fsr", context + SMMU_CB_FSR, SMMU_FSR_ALL);
	put(&smmu, "cb tlbiasid", context + SMMU_CB_TLBIASID, space->context);
	put(&smmu, "cb tlbsync", context + SMMU_CB_TLBSYNC, 1);
	if (!wait_for(&smmu, context + SMMU_CB_TLBSTATUS, 1, 0, 100)) {
		printf("adreno: %u: the SMMU does not finish forgetting old translations (%#x)\n", step,
		    rd(smmu.base + context + SMMU_CB_TLBSTATUS));
		return false;
	}
	put(&smmu, "s2cr", SMMU_S2CR(match), space->context);
	/* Stream last and the context already on hung the bus (SMR VALID with a live context);
	 * route first while the context is still off, then enable it. */
	put(&smmu, "cb sctlr", context + SMMU_CB_SCTLR, 0);
	put(&smmu, "smr", SMMU_SMR(match), SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | stream);
	announce("with the stream routed and the context still off, enable the context");
	put(&smmu, "cb sctlr", context + SMMU_CB_SCTLR, SMMU_SCTLR_ON | space->control);

	/* the global ones are the hypervisor's to grant: see what it made of them */
	if (get(&smmu, "smr", SMMU_SMR(match)) != (SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | stream) ||
	    (get(&smmu, "s2cr", SMMU_S2CR(match)) & 0x300ff) != space->context ||
	    (get(&smmu, "cbar", smmu_page + SMMU_CBAR(space->context)) & 0x30000) != (SMMU_CBAR_STAGE_1 & 0x30000) ||
	    !(get(&smmu, "cb sctlr", context + SMMU_CB_SCTLR) & 1) ||
	    get(&smmu, "cb ttbr0, low", context + SMMU_CB_TTBR0) != (uint32_t)root ||
	    get(&smmu, "cb ttbr0, high", context + SMMU_CB_TTBR0 + 4) != (uint32_t)(root >> 32)) {
		printf("adreno: %u: the SMMU did not take what was written: stream %u is not going through context %u\n", step,
		    stream, space->context);
		return false;
	}
	get(&smmu, "cb tcr", context + SMMU_CB_TCR);
	get(&smmu, "cba2r", smmu_page + SMMU_CBA2R(space->context));
	get(&smmu, "cb tcr2", context + SMMU_CB_TCR2);
	get(&smmu, "cb fsr", context + SMMU_CB_FSR);
	get(&smmu, "sgfsr", SMMU_SGFSR);
	return true;
}

/* A stream goes nowhere again, and its context translates nothing. */
static void
space_off(struct gpu_space *space, uint32_t match)
{
	put(&smmu, "smr", SMMU_SMR(match), 0);
	put(&smmu, "s2cr", SMMU_S2CR(match), SMMU_S2CR_FAULT);
	put(&smmu, "cb sctlr", smmu_context(space) + SMMU_CB_SCTLR, 0);
}

/* ---- step 11: TrustZone -------------------------------------------------------------------------------- */

/*
 * The 3D core comes out of reset in "secure" mode, and on a phone only TrustZone lets it out: it
 * does when handed the vendor's signed zap shader to authenticate (a6xx_gpu.c: a6xx_hw_init;
 * qcom_scm.c: qcom_scm_pas_*; the GPU is image 13). Whether it will do that for this kernel
 * decides whether there can be a GPU at all. Questions that pass no memory show whether it
 * listens: the one Linux asks before anything else (is the call "is this call available"
 * available), whether the calls that authenticate an image are, and which images it says it
 * "supports". The last is asked of the GPU's and, for comparison, of images this phone is known
 * to start that way (dt: qcom,pas-id of the audio, modem and video firmware): no GPU driver asks
 * it, Linux's or the vendor's, so what the answer for the GPU means is not known beforehand.
 * A call is an SMC, which the hypervisor passes on; convention: qcom_scm-smc.c.
 */
#define SCM_FAST                (1ull << 31)            /* answered at once; without it a call may be preempted */
#define SCM_64                  (1ull << 30)
#define SCM_SIP                 (2ull << 24)            /* a call of the SoC maker's, not one of the Arm standard */
#define SCM_CALL(service, command) ((uint64_t)(service) << 8 | (command))
#define SCM_IS_CALL_AVAILABLE   SCM_CALL(6, 1)
#define SCM_PAS_INIT_IMAGE      SCM_CALL(2, 1)
#define SCM_PAS_AUTH_AND_RESET  SCM_CALL(2, 5)
#define SCM_PAS_SHUTDOWN        SCM_CALL(2, 6)
#define SCM_PAS_IS_SUPPORTED    SCM_CALL(2, 7)
#define SCM_GPU_INIT_REGS       SCM_CALL(0x28, 1)   /* QCOM_SCM_SVC_GPU, _INIT_REGS (qcom_scm.h) */
#define QCOM_SCM_GPU_ALWAYS_EN_REQ (1u << 0)
#define QCOM_SCM_GPU_TSENSE_EN_REQ (1u << 3)
#define SCM_ONE_VALUE           1                       /* the word describing the arguments: one, a plain number */
#define SCM_VALUE_AND_BUFFER    (2 | 2 << 6)            /* two: a number, and the address of memory it may read and write */
#define SCM_INTERRUPTED         1                       /* a call that was preempted says so, and is made again so */
#define PAS_GPU                 13

/* One call. What TrustZone returns: 0 or an error of its own, and a word of answer. */
static int32_t
scm_once(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third,
    uint64_t *answer)
{
	uint64_t session = 0;

	printf("adreno: %u: about to ask TrustZone %s: smc %#llx, arguments %#llx, %#llx, %#llx\n", step, what, function, first,
	    second, third);
	snprintf(last_write, sizeof(last_write), "step %u asked TrustZone %#llx(%#llx, %#llx)", step, function, first, second);
	hold(true);
	for (int i = 0; i < 100; i++) {
		register uint64_t x0 __asm__("x0") = i == 0 ? function : SCM_INTERRUPTED;
		register uint64_t x1 __asm__("x1") = arguments;
		register uint64_t x2 __asm__("x2") = first;
		register uint64_t x3 __asm__("x3") = second;
		register uint64_t x4 __asm__("x4") = third;
		register uint64_t x5 __asm__("x5") = 0;
		register uint64_t x6 __asm__("x6") = session;
		register uint64_t x7 __asm__("x7") = 0;

		__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6),
		    "+r" (x7) : : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		session = x6;
		if (x0 != SCM_INTERRUPTED) {
			printf("adreno: %u: TrustZone returns %d, answer %#llx\n", step, (int32_t)x0, x1);
			*answer = x1;
			return (int32_t)x0;
		}
	}
	printf("adreno: %u: TrustZone keeps saying the call was interrupted\n", step);
	return -1;
}

/* The call under the one lock of TrustZone's callers (sys/hakios.tz.h), and again if it was busy. */
static int32_t
scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third,
    uint64_t *answer)
{
	int32_t result;
	int busy = 0;

	do {
		bool held = hakios_tz_enter();

		result = scm_once(what, function, arguments, first, second, third, answer);
		hakios_tz_leave(held);
	} while (hakios_tz_retry(result, &busy, "sgpu"));
	return result;
}

/* Asked from step 2 as well: what Linux does before it starts the GMU on this GPU
 * (a6xx_gmu_secure_init): have TrustZone program the access-controlled registers. */
static void
fuse_probe(void)
{
	uint64_t answer = 0;

	scm("for the call that programs the GPU's registers", SCM_FAST | SCM_64 | SCM_SIP | SCM_IS_CALL_AVAILABLE,
	    SCM_ONE_VALUE, SCM_SIP | SCM_GPU_INIT_REGS, 0, 0, &answer);
	scm("to program the GPU's registers (fuses, sensors)", SCM_FAST | SCM_64 | SCM_SIP | SCM_GPU_INIT_REGS,
	    SCM_ONE_VALUE, QCOM_SCM_GPU_ALWAYS_EN_REQ | QCOM_SCM_GPU_TSENSE_EN_REQ, 0, 0, &answer);
}

static bool
step_trustzone(void)
{
	static const struct {
		const char *name;
		uint32_t id;
	} images[] = { { "audio", 1 }, { "modem", 4 }, { "video", 9 }, { "GPU zap shader", PAS_GPU } };
	uint64_t answer = 0, how = SCM_FAST | SCM_64 | SCM_SIP;
	uint32_t fast[4] = { 0 }, slow[4] = { 0 };

	announce("ask TrustZone what Linux asks it first: is the call \"is this call available\" available");
	if (scm("whether it can be asked", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE, SCM_SIP | SCM_IS_CALL_AVAILABLE, 0,
	    0, &answer) != 0 || answer != 1) {
		how = SCM_FAST | SCM_SIP;       /* the same with 32-bit arguments, Linux's second try */
		if (scm("the same, the 32-bit way", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE, SCM_SIP | SCM_IS_CALL_AVAILABLE,
		    0, 0, &answer) != 0 || answer != 1) {
			printf("adreno: %u: TrustZone does not answer the way it answers Linux\n", step);
			return false;
		}
	}

	announce("ask TrustZone whether it has the calls that authenticate a firmware image");
	scm("for the call that takes an image's signature", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE,
	    SCM_SIP | SCM_PAS_INIT_IMAGE, 0, 0, &answer);
	scm("for the call that authenticates and starts an image", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE,
	    SCM_SIP | SCM_PAS_AUTH_AND_RESET, 0, 0, &answer);

	announce("ask TrustZone which images it \"supports\": three this phone starts through it, and the GPU's; each asked "
	    "both ways, at once and (as Linux does) as a call that may be preempted");
	for (unsigned i = 0; i < 4; i++) {
		answer = 0;
		fast[i] = scm(images[i].name, how | SCM_PAS_IS_SUPPORTED, SCM_ONE_VALUE, images[i].id, 0, 0, &answer) == 0 && answer;
		answer = 0;
		slow[i] = scm(images[i].name, (how & ~SCM_FAST) | SCM_PAS_IS_SUPPORTED, SCM_ONE_VALUE, images[i].id, 0,
		    0, &answer) == 0 && answer;
	}
	announce("ask TrustZone about every other image id, in case the GMU has one of its own");
	for (unsigned id = 0; id < 32; id++) {
		bool known = false;

		for (unsigned i = 0; i < 4; i++) {
			known = known || images[i].id == id;
		}
		if (known) {
			continue;
		}
		answer = 0;
		if (scm("another image", how | SCM_PAS_IS_SUPPORTED, SCM_ONE_VALUE, id, 0, 0, &answer) == 0 && answer) {
			printf("adreno: %u: TrustZone lists image %u\n", step, id);
		}
	}
	printf("adreno: %u: \"supported\", asked at once / as Linux asks: audio %u/%u, modem %u/%u, video %u/%u, GPU %u/%u\n",
	    step, fast[0], slow[0], fast[1], slow[1], fast[2], slow[2], fast[3], slow[3]);
	printf("adreno: %u: %s\n", step, fast[3] || slow[3] ? "TrustZone lists the GPU's zap shader" :
	    fast[0] || slow[0] || fast[1] || slow[1] || fast[2] || slow[2] ?
	    "TrustZone lists others but not the GPU's: step 12 will show whether that matters" :
	    "TrustZone lists none, not even those the phone starts: this question tells nothing here");
	{
		/* What Linux does before it starts the GMU on this GPU (a6xx_gmu_secure_init): have
		 * TrustZone program the access-controlled registers (fuses, temperature sensors). */
		uint32_t fuse = 0;

		if (PE_parse_boot_argn("adreno_fuse", &fuse, sizeof(fuse)) && fuse) {
			announce("ask TrustZone about its GPU register call, and have it program them");
			scm("for the call that programs the GPU's registers", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE,
			    SCM_SIP | SCM_GPU_INIT_REGS, 0, 0, &answer);
			scm("to program the GPU's registers (fuses, sensors)", how | SCM_GPU_INIT_REGS, SCM_ONE_VALUE,
			    QCOM_SCM_GPU_ALWAYS_EN_REQ | QCOM_SCM_GPU_TSENSE_EN_REQ, 0, 0, &answer);
		}
	}
	return true;
}

/* ---- step 12: the zap shader's signature ----------------------------------------------------------------- */

extern dev_t mdevlookup(int devid);
extern int mdevgetkernelrange(dev_t dev, vm_offset_t *base, uint64_t *size);


/*
 * A file of the small image that travels with the kernel -- userland/build.sh puts what is in
 * fw-gpu/ into its directory fw/ -- found in the memory of the RAM disk itself: at this point of
 * the start that image is the root if there is no system image, and not mounted at all if there
 * is one (it is /dev/md1 then; see userland/src/stage0.c).
 */
static bool image_asked_quietly;        /* image_file() says nothing: is the file there at all */

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
static const uint8_t *
image_file(const char *directory, const char *name, uint64_t *size)
{
	int disk = -1;
	const uint8_t *data = hakios_image_file(directory, name, size, &disk);  /* (hakios.image.c) */

	if (data != NULL) {
		if (!image_asked_quietly) {
			printf("adreno: %u: %s/%s: %llu bytes in the image of /dev/md%d\n", step, directory, name, *size, disk);
		}
		return data;
	}
	if (!image_asked_quietly) {
		printf("adreno: %u: no %s/%s in the small image: put the phone's /vendor/firmware/%s into fw-gpu/ and run "
		    "userland/build.sh\n", step, directory, name, name);
	}
	return NULL;
}

/*
 * The GPU's firmware: SM8650 "pineapple" has an Adreno 750 (a750_*), the reference phone (SC7280)
 * an Adreno 642L (a660_*). Try this phone's first, then the reference's, so one kernel image serves
 * both: only names are tried, never contents substituted. Which one is found is said in the log.
 */
static const uint8_t *
gpu_fw(const char *a750_name, const char *a660_name, uint64_t *size)
{
	bool quiet = image_asked_quietly;
	const uint8_t *data;

	image_asked_quietly = true;
	data = image_file("fw", a750_name, size);
	if (data == NULL)
		data = image_file("fw", a660_name, size);
	image_asked_quietly = quiet;
	if (data != NULL && !quiet)
		printf("adreno: %u: GPU firmware is %s/%s\n", step, "fw", a750_name);
	return data;
}

/*
 * The first of the three calls with which Linux has a zap shader loaded (mdt_loader.c:
 * qcom_mdt_pas_init, qcom_scm.c: qcom_scm_pas_init_image): TrustZone is given the image's header --
 * the ELF header and the block of hashes and certificates, which is all of the file a660_zap.mdt
 * -- and checks the signature. Nothing of the GPU is involved, so it can be asked now. The other
 * two (where the image will be, and "authenticate and start") need the 3D core powered.
 *
 * The header goes in memory of ours, page-aligned and in one piece. Qualcomm's note at that
 * call says that for these calls the hypervisor itself arranges TrustZone's access to the memory
 * ("creates SHM bridges on behalf of Linux"), and that TrustZone protects the memory while it
 * works: so it is not touched again here, and never freed.
 */
/* The zap shader's header in a page of ours, as TrustZone wants it; where that page is in physical memory. */
static bool
zap_header(const char *name, uint64_t *phys)
{
	const uint8_t *header;
	vm_offset_t page = 0;
	uint64_t size = 0;
	uint32_t segments, hashes;

	header = image_file("fw", name, &size);
	if (header == NULL) {
		printf("adreno: %u: no fw/%s in the small image\n", step, name);
		return false;
	}
	/* a 32-bit ELF: the count of segments at 44, the table of them at 52, 32 bytes each, the file size of one at +16 */
	segments = size >= 52 + 2 * 32 ? header[44] | header[45] << 8 : 0;
	if (memcmp(header, "\177ELF\1", 5) != 0 || segments < 2 || size > PAGE_SIZE) {
		printf("adreno: %u: that is not such a header (%02x %02x %02x %02x, %u segments)\n", step, header[0], header[1],
		    header[2], header[3], segments);
		return false;
	}
	memcpy(&hashes, header + 52 + 32 + 16, sizeof(hashes));
	printf("adreno: %u: an ELF header of %u segments, %u bytes with its table, then %llu bytes; by the table, %u of hashes\n",
	    step, segments, 52 + 32 * segments, size - (52 + 32 * segments), hashes);
	if (52 + 32 * segments + (uint64_t)hashes != size) {
		/* gen7 images (a750_zap.mdt: 3 segments) carry more hashes than the second
		 * segment's file size alone: take the file as header plus hashes. */
		hashes = (uint32_t)(size - (52 + 32 * segments));
		printf("adreno: %u: %u segments: taking %u bytes of hashes after the table\n", step, segments, hashes);
	}
	if (hashes == 0 || hashes % 4 != 0 || 52 + 32 * segments + (uint64_t)hashes != size) {
		printf("adreno: %u: the file is not the header followed by the hashes alone: not what TrustZone takes\n", step);
		return false;
	}
	if (kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("adreno: %u: no memory\n", step);
		return false;
	}
	memcpy((void *)page, header, size);
	to_memory(page, PAGE_SIZE);             /* TrustZone reads memory, not this processor's cache */
	*phys = kvtophys(page);
	return true;
}

static const char *zap_accepted;        /* the zap header TrustZone took in step 12, reused in step 19 */
static bool zap_is_loaded;              /* defined with the core's state below; set here when step 12 authenticates */

/* The zap shader's reserved memory (dt: reserved-memory gpu_microcode_region@9b09a000;
 * redwood used 0x8b71a000), overridable: soc_zap=... (devices/shennong/soc.args). */
#define ZAP_MEMORY_DEFAULT        0x9b09a000ull
#define ZAP_MEMORY_SIZE         0x2000u
static uint64_t zap_memory = ZAP_MEMORY_DEFAULT;
#define ZAP_MEMORY              zap_memory
#define SCM_PAS_MEM_SETUP       SCM_CALL(2, 2)
#define SCM_THREE_VALUES        3

/* The segment file's name from the accepted header's (a750_zap_70900.mdt goes with a750_zap_70900.b02). */
static bool
zap_segment_name(char *out, size_t n)
{
	unsigned i;

	if (zap_accepted == NULL || n < 5) {
		return false;
	}
	for (i = 0; i + 1 < n && zap_accepted[i] != 0; i++) {
		out[i] = zap_accepted[i];
	}
	out[i] = 0;
	if (i < 5 || out[i - 3] != 'm' || out[i - 2] != 'd' || out[i - 1] != 't') {
		return false;
	}
	out[i - 3] = 'b';
	out[i - 2] = '0';
	out[i - 1] = '2';
	return true;
}

/* The rest of the zap load (step 19's work): place and authenticate. Done here already because it
 * needs neither the GMU nor the 3D core -- only TrustZone, which may power the GPU's rails itself
 * when it authenticates (our RPMh votes may not reach a secure rail). The name follows the accepted
 * header's (a750_zap_70900.mdt goes with a750_zap_70900.b02). */
static bool
zap_authenticate(void)
{
	const uint8_t *segment;
	volatile uint8_t *memory;
	uint64_t size = 0, header = 0, answer = ~0ull;
	char segname[32];

	if (zap_accepted == NULL) {
		return false;
	}
	if (!zap_segment_name(segname, sizeof(segname))) {
		return false;
	}
	segment = image_file("fw", segname, &size);
	if (segment == NULL || size == 0 || size > 0x1000) {
		printf("adreno: %u: no usable fw/%s in the small image\n", step, segname);
		return false;
	}
	announce("hand the accepted header to TrustZone again, tell it where the image goes, put the image there");
	if (!zap_header(zap_accepted, &header)) {
		return false;
	}
	if (scm("to take the zap shader's signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_GPU,
	    header, 0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not take the signature again (%#llx)\n", step, answer);
		return false;
	}
	if (scm("where the image will be", SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_GPU, ZAP_MEMORY, 0x1000,
	    &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not take the place (%#llx)\n", step, answer);
		return false;
	}
	memory = (volatile uint8_t *)ml_io_map_wcomb((uint32_t)ZAP_MEMORY, ZAP_MEMORY_SIZE);
	printf("adreno: %u: the reserved memory begins %02x %02x %02x %02x, the zap shader %02x %02x %02x %02x\n", step,
	    memory[0], memory[1], memory[2], memory[3], segment[0], segment[1], segment[2], segment[3]);
	printf("adreno: %u: about to write %llu bytes at %#llx\n", step, size, ZAP_MEMORY);
	for (uint64_t i = 0; i < 0x1000; i++) {
		memory[i] = i < size ? segment[i] : 0;
	}
	settle();
	if (scm("to authenticate the zap shader and run it", SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0,
	    0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not authenticate the zap shader (%#llx)\n", step, answer);
		return false;
	}
	printf("adreno: %u: TRUSTZONE HAS AUTHENTICATED AND STARTED THE ZAP SHADER\n", step);
	zap_is_loaded = true;
	/* The zap runs on the 3D core: if TrustZone powered it for the run, its registers change
	 * (before: 0, 0, 0 on a cold boot). Safe reads; the GMU's code memory below still hangs. */
	/*
	 * Read the 3D core only when it has power. The GMU gives it that at step 17; a run that
	 * leaves the GX power walk out (adreno_skip bit 7) would otherwise read a dark island
	 * and hang here.
	 */
	announce("with the zap shader authenticated, the 3D core's switch again");
	need(&gpucc);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	if (rd(gpucc.base + GPUCC_GX_GDSCR) & GDSC_POWER_ON) {
		get(&gpucc, "gx_cfg_gdscr", GPUCC_GX_CFG_GDSCR);
		announce("with the zap shader authenticated, the 3D core's registers again");
		get(&gpu, "rbbm_status after auth", RBBM_STATUS);
		get(&gpu, "rbbm_int0_status after auth", RBBM_INT_0_STATUS);
		get(&gpu, "cp_rb_rptr after auth", CP_RB_RPTR);
	} else {
		printf("adreno: %u: the 3D core has no power yet: the GMU gives it at step 17, not reading its registers\n",
		    step);
	}
	return true;
}

static bool
step_zap_signature(void)
{
	static const char *const candidates[] = { "a750_zap.mdt", "a750_zap_70900.mdt", "a660_zap.mdt" };
	uint64_t header = 0, answer = ~0ull;
	int32_t result = -1;

	announce("find the zap shader's header in the small image that came with the kernel; each candidate is offered to "
	    "TrustZone");
	for (unsigned c = 0; c < sizeof(candidates) / sizeof(candidates[0]); c++) {
		header = 0;
		answer = ~0ull;
		if (!zap_header(candidates[c], &header)) {
			continue;
		}
		announce("hand the header to TrustZone to check its signature (image 13); a call that may be preempted, as "
		    "Linux's is");
		result = scm("to take the zap shader's signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE,
		    SCM_VALUE_AND_BUFFER, PAS_GPU, header, 0, &answer);
		if (result == 0 && answer == 0) {
			printf("adreno: %u: TRUSTZONE ACCEPTS THE ZAP SHADER'S SIGNATURE FROM THIS KERNEL (fw/%s)\n", step,
			    candidates[c]);
			zap_accepted = candidates[c];
			/* Authenticate now: unlike step 19 this needs no GMU and no 3D core, and
			 * TrustZone may power the GPU's rails itself when it does. */
			zap_authenticate();
			return true;
		}
		printf("adreno: %u: TrustZone does not take fw/%s: the call returns %d, its answer is %#llx\n", step,
		    candidates[c], result, answer);
	}
	printf("adreno: %u: TrustZone takes none of the zap headers: the call returns %d, its answer is %#llx\n", step,
	    result, answer);
	return false;
}

/* ---- step 13: memory for the GMU ------------------------------------------------------------------------ */

/*
 * The GMU is a Cortex-M3 with 16K of code memory and 16K of data memory of its own (written
 * through registers, step 10); the rest of its firmware and everything it shares with us it
 * reaches through the SMMU, at addresses the firmware file names: a file of blocks, each "this
 * goes at address A" or, with no data, "I need N bytes at address A" (vendor's
 * adreno_a6xx_gmu.c: a6xx_gmu_parse_fw, a6xx_gmu_load_fw). Besides those, where the vendor's
 * driver puts them: 16K for the firmware's log and a page for the table and queues of the
 * message protocol ("HFI").
 */
#define GMU_ITCM_ADDRESS        0x00000000u
#define GMU_DTCM_ADDRESS        0x10004000u     /* a6xx_gmu_fw_load: the 650 family's */
#define GMU_TCM_SIZE            0x4000u
#define GMU_LOG_ADDRESS         0x60002000u     /* after the two pages the firmware asks for at 0x60000000 */
#define GMU_LOG_SIZE            0x4000u
#define GMU_HFI_ADDRESS         0x60006000u
#define GMU_STREAM              5
#define GMU_MATCH               1               /* entry of the stream table; 0 is kept for the 3D core */

struct gmu_firmware_block {
	uint32_t address, size, type, value;
};
#define GMU_FIRMWARE_NEEDS      1               /* types of blocks without data: memory wanted, value = bytes */
#define GMU_FIRMWARE_NEEDS_KEPT 7

static struct gpu_space gmu_space = { .name = "the GMU", .context = 1 };
static struct gpu_block gmu_blocks[12], gmu_log, gmu_hfi;
static unsigned gmu_block_count;
static const uint8_t *gmu_firmware;
static uint64_t gmu_firmware_size;
static bool gmu_space_is_on, gmu_runs, gmu_talks, core_is_on, rsc_awake, cx_off;
static bool tcm_retained;              /* the GMU's memories were kept through a collapse (step 14) */
static void gmu_post_mortem(void);

static bool
in_tcm(uint32_t address)
{
	return address - GMU_ITCM_ADDRESS < GMU_TCM_SIZE || address - GMU_DTCM_ADDRESS < GMU_TCM_SIZE;
}

static bool
step_gmu_space(void)
{
	if (!cx_ready()) {
		return false;
	}
	announce("find the GMU's firmware, fw/a660_gmu.bin, in the small image, and make the memory it asks for");
	/* The phone's own gen70900 firmware first: the reference port uses it and its ACD interface
	 * version matches this A750 (a750_gmu.bin is gen71100's, which reported ClockAcdIfVer). */
	gmu_firmware = gpu_fw("gmu_gen70900.bin", "a750_gmu.bin", &gmu_firmware_size);
	if (gmu_firmware == NULL) {
		return false;
	}
	for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= gmu_firmware_size;) {
		struct gmu_firmware_block block;

		memcpy(&block, gmu_firmware + at, sizeof(block));
		at += sizeof(block) + block.size;
		if (at > gmu_firmware_size) {
			printf("adreno: %u: the file ends inside a block\n", step);
			return false;
		}
		if (block.size != 0 || (block.type != GMU_FIRMWARE_NEEDS && block.type != GMU_FIRMWARE_NEEDS_KEPT) ||
		    in_tcm(block.address)) {
			continue;
		}
		if (gmu_block_count == sizeof(gmu_blocks) / sizeof(gmu_blocks[0]) || (block.address & 4095) ||
		    block.value > 0x100000 || !block_new(&gmu_space, &gmu_blocks[gmu_block_count++], block.address, block.value,
		    PTE_GMU)) {
			printf("adreno: %u: cannot make %#x bytes at %#x for the firmware\n", step, block.value, block.address);
			return false;
		}
	}
	if (!block_new(&gmu_space, &gmu_log, GMU_LOG_ADDRESS, GMU_LOG_SIZE, PTE_GMU) ||
	    !block_new(&gmu_space, &gmu_hfi, GMU_HFI_ADDRESS, PAGE_SIZE, PTE_GMU)) {
		return false;
	}

	announce("give the SMMU's context 1 these tables and send the GMU's requests (stream 5) through it: the first "
	    "writes to the SMMU, the global ones (cbar, cba2r, s2cr, smr) through the hypervisor");
	if (!smmu_layout()) {
		return false;
	}
	gmu_space_is_on = true;         /* whatever of it has been written by the time something fails is taken back */
	return space_on(&gmu_space, GMU_MATCH, GMU_STREAM);
}

/* ---- step 14: the GMU's firmware ----------------------------------------------------------------------- */

static bool
step_gmu_firmware(void)
{
	uint32_t wrong = 0, pre = 0;

	if (!cx_ready() || gmu_firmware == NULL) {
		return false;
	}
	/*
	 * What Linux does before it loads the firmware (a6xx_gmu_fw_start): TCM retention first --
	 * without it the TCM's dark regions are not powered and the ITCM writes below abort --
	 * then the FAL veto and the GMU's RPMh channel woken (a6xx_rpmh_start). Done here for
	 * good: the retention switch is what the firmware load needs, whatever else is asked
	 * for; the FAL veto's registers abort on this phone (step 6), so it stays out.
	 */
	announce("keep the GMU's own memories through a collapse, as Linux does before loading (cx_misc tcm_ret_cntl)");
	put(&cx_misc, "tcm_ret_cntl", CX_MISC_TCM_RET_CNTL, 1);
	get(&cx_misc, "tcm_ret_cntl", CX_MISC_TCM_RET_CNTL);
	tcm_retained = true;
	announce("load the GMU's firmware: its first 16K of code and of data through the GMU's registers (0x3d6d000, "
	    "0x3d71000), the rest into the memory just made");
#if 0 /* CM3 system registers fault on this boot (see step 6); DTCM writes work without holding reset (step 10) */
	put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
#endif
	{
		/* What Linux does before it loads the firmware (a6xx_gmu_fw_start): the FAL veto,
		 * TCM retention, and waking the GMU's RPMh channel (a6xx_rpmh_start). The veto's
		 * registers hang today, so this stays behind a boot-arg until the wall moves; the
		 * TCM retention above is not behind one. */
		uint32_t pre = 0;

		if (PE_parse_boot_argn("adreno_gmupre", &pre, sizeof(pre)) && pre) {
			announce("wake the GMU's RPMh channel before loading");
			rscc_show();
			if (rd(rscc.base + RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP) {
				put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 2);
				if (!wait_for(&gmu, GMU_RSCC_CONTROL_ACK, 2, 2, 100) ||
				    !wait_for(&rscc, RSCC_SEQ_BUSY_DRV0, ~0u, 0, 100)) {
					printf("adreno: %u: the GMU's RPMh channel does not wake\n", step);
				}
				get(&gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
				put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
				get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
				get(&rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
			}
			rsc_awake = true;
		}
	}
	/* Step 10 wrote DTCM with no SMMU route; step 13 routed stream 5 through our tables.
	 * Drop the route, but keep the GMU's clocks running for the load: TCM retention does not
	 * survive a clock stop, and with the clocks off the ITCM goes dark and its writes abort
	 * (seen 12-03: the first ITCM block's write loop data-aborts; upstream loads the
	 * firmware with the clocks on). */
	announce("write with the GMU's clocks on; stream 5 keeps its route until the load is in");
	/* The route drop made the ITCM window dark (its writes abort, seen 12-03); keep
	 * stream 5's bypass for the load and drop it after, as step 15's config expects. */
	if (PE_parse_boot_argn("adreno_keeproute", &pre, sizeof(pre)) && pre) {
		put(&smmu, "smr", SMMU_SMR(GMU_MATCH), SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | GMU_MATCH);
	}
	for (int pass = 0; pass < 2; pass++) {
		for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= gmu_firmware_size;) {
			struct gmu_firmware_block block;
			const uint8_t *data = gmu_firmware + at + sizeof(block);

			memcpy(&block, gmu_firmware + at, sizeof(block));
			at += sizeof(block) + block.size;
			if (block.size == 0) {
				continue;
			}
			printf("adreno: %u: block %#x size %#x%s\n", step, block.address, block.size,
			    in_tcm(block.address) ? " through the GMU's registers" : " into GMU memory");
			/* the end is worked out in 64 bits: a block whose address and size wrap past 4 GB is not "inside the TCM" and is not written */
			if (in_tcm(block.address) && (uint64_t)block.address + block.size <= 0x100000000ull &&
			    in_tcm(block.address + block.size - 1)) {
				uint32_t registers = block.address < GMU_DTCM_ADDRESS ? GMU_ITCM + block.address - GMU_ITCM_ADDRESS :
				    GMU_DTCM + block.address - GMU_DTCM_ADDRESS;

				if (pass == 0) {
					printf("adreno: %u: pass 0: %#x bytes at the GMU's %#x through registers at %#x\n", step,
					    block.size, block.address, gmu.phys + registers);
				}
				for (uint32_t offset = 0; offset + 4 <= block.size; offset += 4) {
					uint32_t word;

					memcpy(&word, data + offset, sizeof(word));
					if (pass == 0) {
						wr(gmu.base + registers + offset, word);
					} else if (rd(gmu.base + registers + offset) != word) {
						wrong++;
					}
				}
				if (pass == 1) {
					printf("adreno: %u: %#x bytes at the GMU's %#x, through its registers\n", step, block.size,
					    block.address);
				}
				continue;
			}
			for (unsigned i = 0; pass == 0 && i <= gmu_block_count; i++) {
				if (i == gmu_block_count) {
					printf("adreno: %u: the firmware has %#x bytes for %#x, where it asked for no memory\n", step,
					    block.size, block.address);
					return false;
				}
				/* (64-bit sum: with 32 bits a block that wraps would pass and the copy would run past the block's memory) */
				if (block.address >= gmu_blocks[i].address &&
				    (uint64_t)block.address + block.size <= gmu_blocks[i].address + gmu_blocks[i].size) {
					memcpy((void *)(gmu_blocks[i].memory + (block.address - gmu_blocks[i].address)), data, block.size);
					to_memory(gmu_blocks[i].memory, gmu_blocks[i].size);
					printf("adreno: %u: %#x bytes at the GMU's %#x, in memory\n", step, block.size, block.address);
					break;
				}
			}
		}
	}
	snprintf(last_write, sizeof(last_write), "step %u wrote the GMU's firmware into its code and data memory", step);
	if (wrong) {
		printf("adreno: %u: %u words of the GMU's own memory do not read back as written\n", step, wrong);
		return false;
	}
	printf("adreno: %u: THE GMU'S FIRMWARE IS LOADED; its versions, read back from the GMU: core %#x, power %#x, HFI %#x\n",
	    step, rd(gmu.base + GMU_DTCM_VERSIONS), rd(gmu.base + GMU_DTCM_VERSIONS + 8), rd(gmu.base + GMU_DTCM_VERSIONS + 16));
	return true;
}

/* ---- step 15: start the GMU ---------------------------------------------------------------------------- */

#define GMU_ICACHE_CONFIG       GMU_WORD(0x4c00)
#define GMU_DCACHE_CONFIG       GMU_WORD(0x4c01)
#define GMU_SYS_BUS_CONFIG      GMU_WORD(0x4c0f)
#define GMU_PWR_COL_INTER_FRAME_CTRL GMU_WORD(0x50c0)
#define GMU_RPMH_CTRL           GMU_WORD(0x50e8)
#define GMU_RPMH_CTRL_ALL       0xf11           /* the RPMh interface, and every vote the firmware may cast */
#define GMU_CX_FAL_INTF         GMU_WORD(0x50f0)
#define GMU_CX_FALNEXT_INTF     GMU_WORD(0x50f1)
#define GMU_PWR_COL_CP_MSG      GMU_WORD(0x5100)        /* at start: where the log is, and its pages - 1 */
#define GMU_PWR_COL_CP_RESP     GMU_WORD(0x5101)        /* ... and how far it was written before */
#define GMU_HFI_SFR_ADDR        GMU_WORD(0x5182)        /* at start: which GPU this is */
#define GMU_HFI_QTBL_INFO       GMU_WORD(0x5184)
#define GMU_HFI_QTBL_ADDR       GMU_WORD(0x5185)
#define GMU_HFI_CTRL_INIT       GMU_WORD(0x5186)
#define GMU_GMU2HOST_INTR_CLR   GMU_WORD(0x5191)
#define GMU_GMU2HOST_INTR_INFO  GMU_WORD(0x5192)        /* bit 0: a message for us; bit 31: the 3D core is ours */
#define GMU_HOST2GMU_INTR_SET   GMU_WORD(0x5194)        /* bit 0: a message for the GMU; bit 30, 31: see step 17 */
#define GMU_AO_AHB_FENCE_CTRL   GMU_WORD(0x9310)
#define GMU_AHB_FENCE_RANGE_0   GMU_WORD(0x9311)
#define GMU_CHIP                0x7090100       /* a7xx_catalog.c: the A750's gmu_chipid (was 0x06035000, the A642L's) */
#define GMU_STARTED_MASK        0x1ff           /* of fw_init_result, for firmware newer than core 0x20010004 */
#define GMU_STARTED             0x100
#define GMU_FAILED              0xe00

/* The table at the head of the HFI page and the three queues after it, as the vendor's driver lays them out. */
struct hfi_queue {
	uint32_t status, start, type, words, message_words, unused[5], read, write;
};
struct hfi_table {
	uint32_t version, words, first_queue, queue_words, queues, active_queues;
	struct hfi_queue queue[17];
};
#define HFI_QUEUES              3               /* 0: ours to the GMU; 1: its answers; 2: its debugging messages */
#define HFI_QUEUE_WORDS         1024
#define HFI_QUEUE_AT(n)         (((uint32_t)sizeof(struct hfi_table) + 15) / 16 * 16 + 4096 * (n))

static volatile struct hfi_table *hfi;  /* the uncached view */

static bool gmu_rpmh_program(void);

/*
 * Everything the vendor's driver writes before it lets the processor go (a6xx_gmu_register_config,
 * a6xx_gmu_power_config), in its order; then out of reset (a6xx_gmu_device_start).
 */
static bool
step_gmu_start(void)
{
	static const uint8_t priority[HFI_QUEUES] = { 10, 10, 40 };
	uint32_t result = 0;

	if (!cx_ready() || !gmu_space_is_on) {
		return false;
	}
	hfi = (volatile struct hfi_table *)block_uncached(&gmu_hfi);
	if (hfi == NULL) {
		printf("adreno: %u: the page for the messages is not in one piece\n", step);
		return false;
	}
	hfi->version = 0;
	hfi->words = sizeof(struct hfi_table) / 4;
	hfi->first_queue = 6;
	hfi->queue_words = sizeof(struct hfi_queue) / 4;
	hfi->queues = hfi->active_queues = HFI_QUEUES;
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		hfi->queue[i].start = GMU_HFI_ADDRESS + HFI_QUEUE_AT(i);
		hfi->queue[i].type = i | (uint32_t)priority[i] << 8;
		hfi->queue[i].words = HFI_QUEUE_WORDS;
		hfi->queue[i].read = hfi->queue[i].write = 0;
		hfi->queue[i].status = 1;
	}

	announce("tell the GMU where things are, by its registers: the message table, the log, which GPU this is; its "
	    "caches and its use of RPMh; then let its processor out of reset");
	if (get(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET) != 1) {
		printf("adreno: %u: the GMU's processor is not held in reset: not configuring it while it runs\n", step);
		return false;
	}
	/*
	 * The GMU's RPMh channel must be programmed before its firmware starts (Linux's
	 * a6xx_rpmh_start is called before a6xx_gmu_fw_start), or the firmware's first
	 * RPMh votes have nowhere to go and it reports 0x901 and stops. gmu_rpmh_program()
	 * writes the RSC's sequencer and starts the PDC; the ASLEEP wake that the reference
	 * driver does here is for a channel our own leaving handed to the AO sequencer, which
	 * a fresh boot does not have.
	 */
	if (!gmu_rpmh_program()) {
		return false;
	}
	rsc_awake = true;
	put(&gmu, "cx_falnext_intf", GMU_CX_FALNEXT_INTF, 1);
	put(&gmu, "cx_fal_intf", GMU_CX_FAL_INTF, 1);
	put(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT, 0);
	put(&gmu, "cm3_boot_config", GMU_CM3_BOOT_CONFIG, 2);
	put(&gmu, "hfi_qtbl_addr", GMU_HFI_QTBL_ADDR, GMU_HFI_ADDRESS);
	put(&gmu, "hfi_qtbl_info", GMU_HFI_QTBL_INFO, 1);
	put(&gmu, "ahb_fence_range_0", GMU_AHB_FENCE_RANGE_0, 1u << 31 | 0x32 << 18 | 0x8a0); /* A7xx (a6xx: 0xa) */
	put(&gmu, "cm3_cfg", GMU_CM3_CFG, 0x4052);
	for (int i = 0; i < 4; i++) {
		put(&gbif, "qsb_side", GBIF_QSB_SIDE0 + 4 * i, 0x00071620);
	}
	put(&gbif, "halt", GBIF_HALT, 0);
	put(&gmu, "pwr_col_cp_resp", GMU_PWR_COL_CP_RESP, 0);
	put(&gmu, "general_10", GMU_GENERAL_10, GMU_CHIP);   /* A7xx (a6xx: hfi_sfr_addr) */
	put(&gmu, "general_8", GMU_GENERAL_8, GMU_LOG_ADDRESS | (GMU_LOG_SIZE / 4096 - 1)); /* A7xx (a6xx: pwr_col_cp_msg) */
	put(&gmu, "sys_bus_config", GMU_SYS_BUS_CONFIG, 1);
	put(&gmu, "icache_config", GMU_ICACHE_CONFIG, 1);
	put(&gmu, "dcache_config", GMU_DCACHE_CONFIG, 1);
	/* A7xx knows better by itself (a6xx_gmu_power_config returns here): no inter-frame control,
	 * no RPMh votes from here; the firmware casts its own from its tables. */
	put(&gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, 0xffffffff);
	put(&gmu, "general_9", GMU_GENERAL_9, 0);        /* A7xx: the log's write pointer starts at 0 */

	gmu_runs = true;
	put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 0);
	for (int i = 0; i < 5000 && (result & GMU_STARTED_MASK) != GMU_STARTED && !(result & GMU_FAILED); i++) {
		sleep_us(100);
		result = rd(gmu.base + GMU_CM3_FW_INIT_RESULT);
	}
	get(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
	get(&gmu, "gmu2host_intr_info", GMU_GMU2HOST_INTR_INFO);
	get(&gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	get(&gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	if (space_faulted(&gmu_space) || (result & GMU_STARTED_MASK) != GMU_STARTED) {
		printf("adreno: %u: the GMU's firmware does not come up\n", step);
		gmu_post_mortem();
		return false;
	}
	printf("adreno: %u: THE GMU'S FIRMWARE RUNS\n", step);
	return true;
}

/* ---- step 16: the GMU's way to RPMh, and its message queues ------------------------------------------------ */

/*
 * The GMU raises and drops the 3D core's supply by itself, through command slots of its own
 * (step 7) and a sequencer in the always-on part of the SoC, "PDC". On this SoC the always-on
 * processor programs the PDC; left to us are its two enabling registers and the GMU side's
 * little program (vendor's a6xx_load_pdc_ucode with pdc_in_aop, a6xx_load_rsc_ucode: after the
 * firmware has started and before the message queues are).
 */
static struct block pdc = { "pdc", 0x0b280000, 0x10000 };       /* SM8650: qcom,gmu 2nd tuple 0xb280000 (SC7280: 0xb290000) */
#define PDC_GPU_ENABLE          (4 * 0x1140)
#define PDC_GPU_SEQ_START_ADDR  (4 * 0x1148)
#define RSCC_PDC_SEQ_START_ADDR (4 * 0x008)
#define RSCC_PDC_MATCH_VALUE_LO (4 * 0x009)
#define RSCC_PDC_MATCH_VALUE_HI (4 * 0x00a)
#define RSCC_HIDDEN_TCS_CMD0_ADDR (4 * 0x00d)
#define RSCC_HIDDEN_TCS_CMD0_DATA (4 * 0x00e)
#define RSCC_OVERRIDE_START_ADDR (4 * 0x100)

/*
 * The GMU's channel to RPMh, as Linux's a6xx_rpmh_start leaves it: the RSC's handshake with the
 * PDC and its sleep/wake sequencer, then the PDC started. This runs before the GMU's firmware is
 * let out of reset (a6xx_gmu_fw_start does its RPMh votes right after).
 */
static bool
gmu_rpmh_program(void)
{
	static const uint32_t program[5] = { 0xeaaae5a0, 0xe1a1ebab, 0xa2e0a581, 0xecac82e2, 0x0020edad };

	if (!cx_ready()) {
		return false;
	}
	announce("enable the GPU's part of the always-on sequencer (pdc, 0xb280000) and give the GMU's RPMh channel its "
	    "sleep and wake program (rscc, 0x3d50000)");
	/*
	 * Our own leaving (gpu_block_stop) hands the GMU's RPMh channel to the always-on
	 * sequencer; until it is taken back, its registers may not answer: the vendor's
	 * a6xx_rscc_wakeup_sequence, as Linux's a6xx_rpmh_start does before programming it.
	 * A fresh boot finds it awake (XBL), a run after another HakiOS run may not.
	 */
	if (get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP) {
		printf("adreno: %u: the GMU's RSC is asleep: waking it first\n", step);
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 2);
		if (!wait_for(&gmu, GMU_RSCC_CONTROL_ACK, 2, 2, 100) || !wait_for(&rscc, RSCC_SEQ_BUSY_DRV0, ~0u, 0, 100)) {
			printf("adreno: %u: the GMU's RPMh channel does not wake\n", step);
		}
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	if (get(&rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0) == program[0] &&
	    get(&rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4) == 0x80000021) {
		printf("adreno: %u: the RSC's sequencer already has its program\n", step);
	} else {
		put(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0, 1u << 24);
		put(&rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0, 1);
		put(&rscc, "hidden_tcs_cmd0_data", RSCC_HIDDEN_TCS_CMD0_DATA, 0);
		put(&rscc, "hidden_tcs_cmd0_addr", RSCC_HIDDEN_TCS_CMD0_ADDR, 0);
		put(&rscc, "hidden_tcs_cmd1_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 2, 0);
		put(&rscc, "hidden_tcs_cmd1_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 2, 0);
		put(&rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4, 0x80000021);    /* a650 and later */
		put(&rscc, "hidden_tcs_cmd2_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 4, 0);
		put(&rscc, "override_start_addr", RSCC_OVERRIDE_START_ADDR, 0);
		put(&rscc, "pdc_seq_start_addr", RSCC_PDC_SEQ_START_ADDR, 0x4520);
		put(&rscc, "pdc_match_value_lo", RSCC_PDC_MATCH_VALUE_LO, 0x4510);
		put(&rscc, "pdc_match_value_hi", RSCC_PDC_MATCH_VALUE_HI, 0x4514);
		for (unsigned i = 0; i < 5; i++) {
			put(&rscc, "seq_mem_drv0", RSCC_SEQ_MEM_0_DRV0 + 4 * i, program[i]);
		}
		for (unsigned i = 0; i < 5; i++) {
			if (get(&rscc, "seq_mem_drv0", RSCC_SEQ_MEM_0_DRV0 + 4 * i) != program[i]) {
				printf("adreno: %u: the RSC's sequencer does not keep its program\n", step);
				return false;
			}
		}
	}
	put(&pdc, "gpu_seq_start_addr", PDC_GPU_SEQ_START_ADDR, 0);
	put(&pdc, "gpu_enable", PDC_GPU_ENABLE, 0x80000001);
	printf("adreno: %u: the GMU's channel to RPMh is set up\n", step);
	return true;
}

static bool
step_gmu_queues(void)
{
	if (!cx_ready() || !gmu_runs) {
		return false;
	}
	announce("ask the GMU to start its message queues");
	put(&gmu, "hfi_ctrl_init", GMU_HFI_CTRL_INIT, 1);
	if (!wait_for(&gmu, GMU_HFI_CTRL_STATUS, 1, 1, 500)) {
		get(&gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
		get(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
		space_faulted(&gmu_space);
		printf("adreno: %u: the GMU does not start its message queues\n", step);
		return false;
	}
	get(&gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	get(&gmu, "hfi_version_info", GMU_HFI_VERSION_INFO);
	gmu_talks = true;
	printf("adreno: %u: THE GMU'S MESSAGE QUEUES ARE UP\n", step);
	return !space_faulted(&gmu_space);
}

/* ---- step 17: talk to the GMU; the 3D core powered ---------------------------------------------------------- */

/*
 * A message is words: the first says which (bits 7:0), how many words (15:8), a request or an
 * answer (19:16), and a number (31:20) that the answer repeats in its second word; the third word
 * of an answer is the GMU's verdict, 0 for done. Vendor's adreno_a6xx_hfi.c, Linux a6xx_hfi.c.
 */
#define HFI_BW_TABLE            3
#define HFI_PERF_TABLE          4
#define HFI_START               10
#define HFI_CORE_FW_START       14
#define HFI_GX_BW_PERF_VOTE     30
#define HFI_PREPARE_SLUMBER     33
#define HFI_ERROR               100
#define HFI_ANSWER              1               /* in bits 19:16 */
#define HFI_ACK                 126             /* the GMU's answer (Linux: HFI_F2H_MSG_ACK) */
#define HFI_NO_INDEX            0xff

struct hfi_perf_table {
	uint32_t header, gpu_levels, gmu_levels;
	struct {
		uint32_t vote, acd, khz;
	} gpu[16];
	struct {
		uint32_t vote, khz;
	} gmu[4];
};
struct hfi_bw_table {
	uint32_t header, levels, cnoc_commands, ddr_commands, cnoc_wait, ddr_wait;
	uint32_t cnoc_address[6], cnoc_data[2][6], ddr_address[8], ddr_data[16][8];
};

static uint32_t hfi_number;
static bool hfi_quiet;            /* (DCVS's votes, twenty a second: not said, nor paused for) */
static bool post_mortem_done;

/* Everything waiting in a queue of the GMU's; true if the answer to the message numbered `number` was among it. */
static bool
hfi_receive(unsigned which, uint32_t number, uint32_t *verdict)
{
	volatile struct hfi_queue *queue = &hfi->queue[which];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)hfi + HFI_QUEUE_AT(which));
	bool answered = false;

	while (queue->read != queue->write) {
		uint32_t message[8] = { 0 }, at = queue->read % HFI_QUEUE_WORDS, words = data[at] >> 8 & 0xff;

		for (uint32_t i = 0; i < words; i++) {
			if (i < 8) {
				message[i] = data[at];
			}
			at = (at + 1) % HFI_QUEUE_WORDS;
		}
		queue->read = (at + 3) / 4 * 4 % HFI_QUEUE_WORDS;
		if (((message[0] & 0xff) == HFI_ACK || (message[0] >> 16 & 0xf) == HFI_ANSWER) && message[1] >> 20 == number) {
			*verdict = message[2];
			answered = true;
		} else {
			message[7] = 0;
			if ((message[0] & 0xff) == HFI_ERROR) {         /* vendor's adreno_a6xx_receive_err_req */
				printf("adreno: %u: THE GMU REPORTS AN ERROR: %u, %u, \"%s\"\n", step, message[1] >> 16,
				    message[1] & 0xffff, (const char *)&message[2]);
			} else {
				printf("adreno: %u: the GMU says (queue %u, %u words): %#x %#x %#x %#x %#x %#x\n", step, which, words,
				    message[0], message[1], message[2], message[3], message[4], message[5]);
			}
		}
		if (words == 0) {
			break;
		}
	}
	return answered;
}

/* A word of the GMU's own data, by the GMU's address for it; only what lies in memory of ours. */
static uint32_t
gmu_data(uint32_t address)
{
	for (unsigned i = 0; i < gmu_block_count; i++) {
		if (address - (uint32_t)gmu_blocks[i].address < gmu_blocks[i].size - 3) {
			vm_offset_t at = gmu_blocks[i].memory + (address - (uint32_t)gmu_blocks[i].address);

			to_memory(at, 4);               /* what the GMU wrote, not what our cache remembers */
			return *(volatile uint32_t *)at;
		}
	}
	return 0xdeadbeef;
}

/*
 * What can be seen of a GMU that has stopped answering: the tail of its log (16 bytes an event:
 * which, the crystal's counter, two values; the firmware's function at 0x1a98; where it writes
 * next is in pwr_col_cp_resp), its record of what it was asked for and what it has (firmware
 * 1.8's data at 0x108454: +0x28 is what is in flight, +0x40.. what is in force), its RPMh
 * channel, and the 3D core's switch and PLLs, which only the GMU's firmware writes.
 */
#define GMU_STATE_ADDRESS       0x108454

static void
gmu_post_mortem(void)
{
	uint32_t next = rd(gmu.base + GMU_PWR_COL_CP_RESP) & 0xffff, entries = GMU_LOG_SIZE / 16;
	const volatile uint32_t *log = (const volatile uint32_t *)gmu_log.memory;

	to_memory(gmu_log.memory, GMU_LOG_SIZE);
	printf("adreno: %u: the GMU's log (event, time, two values), %u events in, the last 40:\n", step, next);
	for (uint32_t i = next > 40 ? next - 40 : 0; i < next && i + 4 <= entries; i += 4) {
		printf("adreno: %u:   %x %x %x %x | %x %x %x %x | %x %x %x %x | %x %x %x %x\n", step,
		    log[4 * i], log[4 * i + 1], log[4 * i + 2], log[4 * i + 3],
		    log[4 * i + 4], log[4 * i + 5], log[4 * i + 6], log[4 * i + 7],
		    log[4 * i + 8], log[4 * i + 9], log[4 * i + 10], log[4 * i + 11],
		    log[4 * i + 12], log[4 * i + 13], log[4 * i + 14], log[4 * i + 15]);
	}
	for (uint32_t i = 0; i < 24; i += 8) {
		printf("adreno: %u: the GMU's state +%#x: %x %x %x %x %x %x %x %x\n", step, 4 * i,
		    gmu_data(GMU_STATE_ADDRESS + 4 * i), gmu_data(GMU_STATE_ADDRESS + 4 * i + 4),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 8), gmu_data(GMU_STATE_ADDRESS + 4 * i + 12),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 16), gmu_data(GMU_STATE_ADDRESS + 4 * i + 20),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 24), gmu_data(GMU_STATE_ADDRESS + 4 * i + 28));
	}
	rscc_show();
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&gpucc, "gx_sw_reset", GPUCC_GX_SW_RESET);
	get(&gpucc, "gx_domain_misc", GPUCC_GX_DOMAIN_MISC);
	get(&gpucc, "pll0 mode", GPUCC_PLL0_MODE);
	get(&gpucc, "pll0 multiplier", GPUCC_PLL0_MODE + 4);
	get(&gpucc, "pll1 mode", GPUCC_PLL1_MODE);
	get(&gpucc, "pll1 multiplier", GPUCC_PLL1_MODE + 4);
	get(&gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	get(&gmu, "ahb_fence_status", GMU_AHB_FENCE_STATUS);
}

/* Send a message whose first word is yet to be made and wait for the GMU's verdict on it. */
static bool
hfi_send(const char *what, uint32_t id, uint32_t *message, uint32_t words)
{
	volatile struct hfi_queue *queue;

	/* (the GMU's queues are set up at step 15: before that, callers such as the
	 * thermal governor's speed query must be told "no" rather than fault) */
	if (hfi == NULL) {
		return false;
	}
	queue = &hfi->queue[0];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)hfi + HFI_QUEUE_AT(0));
	uint32_t at = queue->write % HFI_QUEUE_WORDS, number = ++hfi_number & 0xfff, verdict = 0, waiting = 0;
	bool answered = false;

	message[0] = id | words << 8 | number << 20;
	if (!hfi_quiet) {
		printf("adreno: %u: about to send the GMU %s: message %u, %u words, number %u\n", step, what, id, words, number);
		snprintf(last_write, sizeof(last_write), "step %u sent the GMU message %u (%s)", step, id, what);
		hold(true);
	}
	for (uint32_t i = 0; i < (words + 3) / 4 * 4; i++) {
		data[at] = i < words ? message[i] : 0xfafafafa;
		at = (at + 1) % HFI_QUEUE_WORDS;
	}
	queue->write = at;
	settle();
	wr(gmu.base + GMU_HOST2GMU_INTR_SET, 1);
	for (int i = 0; i < 10000 && !answered; i++) {
		sleep_us(100);
		waiting = rd(gmu.base + GMU_GMU2HOST_INTR_INFO);
		if (waiting & 1) {
			wr(gmu.base + GMU_GMU2HOST_INTR_CLR, 1);
			answered = hfi_receive(1, number, &verdict);
		}
		if (rd(gmu.base + GMU_CM3_FW_INIT_RESULT) & GMU_FAILED) {
			break;
		}
	}
	hfi_receive(2, ~0u, &waiting);
	if (!answered || verdict != 0) {
		printf("adreno: %u: the GMU %s (%#x) to %s; fw_init_result %#x, gmu2host_intr_info %#x\n", step,
		    answered ? "says no" : "does not answer", verdict, what, rd(gmu.base + GMU_CM3_FW_INIT_RESULT),
		    rd(gmu.base + GMU_GMU2HOST_INTR_INFO));
		space_faulted(&gmu_space);
		if (!post_mortem_done) {
			post_mortem_done = true;
			gmu_post_mortem();
		}
		return false;
	}
	if (!hfi_quiet) {
		printf("adreno: %u: the GMU accepts %s\n", step, what);
	}
	return true;
}

/*
 * A vote for a level of a supply: the level, its place in RPMh's list for the rail, and the place
 * of the level the memories' rail must have with it (vendor's setup_volt_dependency_tbl).
 */
static bool
rail_vote(uint32_t level, const uint16_t *rail, unsigned rail_levels, const uint16_t *mx, unsigned mx_levels, uint32_t *vote)
{
	unsigned at, with = 0;

	for (at = 0; at < rail_levels && rail[at] < level; at++) {
	}
	if (at == rail_levels || mx_levels == 0) {
		return false;
	}
	while (with + 1 < mx_levels && mx[with] < rail[at]) {
		with++;
	}
	*vote = (uint32_t)rail[at] << 16 | with << 8 | at;
	return true;
}

/* dt: kgsl_3d0_reg_memory: the 3D core's registers; a6xx.xml counts in words */
static struct block gpu = { "gpu", 0x03d00000, 0x40000 };
#define GPU_WORD(n)             (4u * (n))
#define RBBM_INT_0_STATUS       GPU_WORD(0x0201)
#define RBBM_STATUS             GPU_WORD(0x0210)
#define RBBM_CLOCK_CNTL         GPU_WORD(0x00ae)
#define CP_RB_BASE              GPU_WORD(0x0800)
#define GMU_CORE_REQUEST        (1u << 30)      /* of host2gmu_intr_set: keep the 3D core up for us; bit 31: no more */
#define GMU_CORE_GRANTED        (1u << 31)      /* of gmu2host_intr_info */

static uint32_t core_khz;               /* the 3D core's speed, as asked of the GMU */

/*
 * The 3D core's speeds and the level of "gfx.lvl" each needs: the phone's own (dt:
 * qcom,gpu-pwrlevels), off first, then 231 to 903 MHz -- NOM, NOM_L1 and TURBO among them, the
 * levels every bin of the phone's tables has; Linux sm8650.dtsi carries the same pairs and two
 * more. The GMU's: dt qcom,gmu-freq-table (Linux the same). The default is the lowest (231 MHz):
 * a fixed sgpu_speed is for measuring, and the table's top ran the phone hot as an oven with
 * the desktop idle (the reference port's note, 15 November).
 */
static const struct {
	uint32_t khz, level;
} gpu_speeds[] = {
	{ 0, 0 }, { 231000, 52 }, { 310000, 56 }, { 366000, 60 }, { 422000, 64 }, { 500000, 80 }, { 578000, 128 },
	{ 629000, 144 }, { 680000, 192 }, { 720000, 224 }, { 770000, 256 }, { 834000, 320 }, { 903000, 384 },
}, gmu_speeds[] = { { 0, 0 }, { 260000, 64 }, { 625000, 128 } };
#define GPU_SPEEDS              (sizeof(gpu_speeds) / sizeof(gpu_speeds[0]))
#define GMU_SPEEDS              (sizeof(gmu_speeds) / sizeof(gmu_speeds[0]))
static uint32_t speed_index = 1;        /* boot-arg adreno_speed=N: gpu_speeds[N] (default: the lowest) */

/*
 * What the vendor's driver sends at this point (a6xx_hfi_start; Linux the same with fewer
 * levels): the table of speeds of the 3D core with the supply level each needs -- the phone's
 * (dt: qcom,gpu-pwrlevels: 231 to 903 MHz at "levels" 52 to 384) -- and of the GMU itself; the
 * table of bus bandwidth votes, of which Linux gets by with the one for "off"
 * (a6xx_hfi.c: adreno_7c3_build_bw_table); "start"; and the speed wanted now. Then the request
 * to keep the 3D core powered while we use it (a6xx_gmu_oob_set), and its registers can be read.
 */
static bool
step_core_power(void)
{
	static struct hfi_perf_table perf;
	static struct hfi_bw_table bw;
	uint32_t core_start[2] = { 0, 0 }, start[1] = { 0 }, vote[4] = { 0, 1, 1, 0 }, granted = 0, speed = 0;
	uint16_t gfx[16], cx[16], mx[16];
	unsigned gfx_levels, cx_levels, mx_levels;

	if (!cx_ready() || !gmu_talks) {
		return false;
	}
	if (!rpmh_resource("gfx.lvl", gfx, &gfx_levels) || !rpmh_resource("cx.lvl", cx, &cx_levels) ||
	    !rpmh_resource("mx.lvl", mx, &mx_levels)) {
		printf("adreno: %u: RPMh's list lacks one of the rails\n", step);
		return false;
	}
	perf.gpu_levels = GPU_SPEEDS;
	for (unsigned i = 0; i < perf.gpu_levels; i++) {
		perf.gpu[i].khz = gpu_speeds[i].khz;
		perf.gpu[i].acd = 0xffffffff;           /* no adaptive clocking */
		if (!rail_vote(gpu_speeds[i].level, gfx, gfx_levels, mx, mx_levels, &perf.gpu[i].vote)) {
			printf("adreno: %u: RPMh has no level %u for the 3D core's rail\n", step, gpu_speeds[i].level);
			return false;
		}
		printf("adreno: %u: speed %u: %u MHz, vote %#x\n", step, i, perf.gpu[i].khz / 1000, perf.gpu[i].vote);
	}
	perf.gmu_levels = GMU_SPEEDS;
	for (unsigned i = 0; i < GMU_SPEEDS; i++) {
		perf.gmu[i].khz = gmu_speeds[i].khz;
		if (!rail_vote(gmu_speeds[i].level, cx, cx_levels, mx, mx_levels, &perf.gmu[i].vote)) {
			printf("adreno: %u: RPMh has no level %u for CX\n", step, gmu_speeds[i].level);
			return false;
		}
	}
	printf("adreno: %u: votes: 3D core %#x %#x %#x %#x, GMU %#x %#x\n", step, perf.gpu[0].vote, perf.gpu[1].vote,
	    perf.gpu[2].vote, perf.gpu[3].vote, perf.gmu[0].vote, perf.gmu[1].vote);

	bw.levels = 1;
	bw.ddr_commands = 3;
	bw.ddr_wait = 7;
	bw.ddr_address[0] = rpmh_resource("SH0", NULL, NULL);
	bw.ddr_address[1] = rpmh_resource("MC0", NULL, NULL);
	bw.ddr_address[2] = rpmh_resource("ACV", NULL, NULL);
	bw.ddr_data[0][0] = bw.ddr_data[0][1] = bw.ddr_data[0][2] = 0x40000000;
	bw.cnoc_commands = 1;
	bw.cnoc_wait = 1;
	bw.cnoc_address[0] = rpmh_resource("CN0", NULL, NULL);
	bw.cnoc_data[0][0] = 0x40000000;
	bw.cnoc_data[1][0] = 0x60000001;
	printf("adreno: %u: RPMh's bus resources: SH0 %#x, MC0 %#x, ACV %#x, CN0 %#x (Linux has 0x50004, 0x50000, 0x50088, "
	    "0x5006c)\n", step, bw.ddr_address[0], bw.ddr_address[1], bw.ddr_address[2], bw.cnoc_address[0]);
	if (bw.ddr_address[0] == 0 || bw.ddr_address[1] == 0 || bw.ddr_address[2] == 0 || bw.cnoc_address[0] == 0) {
		return false;
	}

	if (PE_parse_boot_argn("adreno_speed", &speed, sizeof(speed)) && speed >= 1 && speed < perf.gpu_levels) {
		vote[2] = speed;
	}
	core_khz = gpu_speeds[vote[2]].khz;
	printf("adreno: %u: the speed wanted: %u MHz\n", step, core_khz / 1000);
	announce("send the GMU its tables (speeds and supply levels, bus votes), \"start\", and the speed wanted; "
	    "from here on it casts votes in RPMh by itself");
	if (!hfi_send("the table of speeds", HFI_PERF_TABLE, &perf.header, sizeof(perf) / 4) ||
	    !hfi_send("the table of bus votes", HFI_BW_TABLE, &bw.header, sizeof(bw) / 4) ||
	    !hfi_send("\"start the core firmware\"", HFI_CORE_FW_START, core_start, 2) ||
	    !hfi_send("\"start\"", HFI_START, start, 1) ||
	    !hfi_send("the speed wanted", HFI_GX_BW_PERF_VOTE, vote, 4)) {
		return false;
	}

	announce("ask the GMU to power the 3D core and keep it powered");
	get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	put(&gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, GMU_CORE_REQUEST);
	for (int i = 0; i < 5000 && !(granted & GMU_CORE_GRANTED); i++) {
		sleep_us(100);
		granted = rd(gmu.base + GMU_GMU2HOST_INTR_INFO);
	}
	core_is_on = true;                      /* asked for, at least: to be given back */
	put(&gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, GMU_CORE_GRANTED);
	get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	if (!(granted & GMU_CORE_GRANTED) || (rd(gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS) & 0xc0) != 0) {
		printf("adreno: %u: the GMU does not power the 3D core (gmu2host_intr_info %#x, fw_init_result %#x)\n", step,
		    granted, rd(gmu.base + GMU_CM3_FW_INIT_RESULT));
		space_faulted(&gmu_space);
		return false;
	}
	if (!hfi_send("\"start\"", HFI_START, start, 1)) {
		return false;
	}
	printf("adreno: %u: measured: the 3D core's clock runs at %u Hz (%u MHz was asked for), the GMU's in it at %u Hz\n", step,
	    measure_quietly(GPUCC_DEBUG_GX_GFX3D), core_khz / 1000, measure_quietly(GPUCC_DEBUG_GX_GMU));

	announce("read registers of the 3D core itself (0x3d00000): the first time it has power");
	get(&gpu, "rbbm_status", RBBM_STATUS);
	get(&gpu, "rbbm_int_0_status", RBBM_INT_0_STATUS);
	get(&gpu, "rbbm_clock_cntl", RBBM_CLOCK_CNTL);
	get(&gpu, "cp_rb_base", CP_RB_BASE);
	printf("adreno: %u: THE 3D CORE HAS POWER AND ANSWERS\n", step);
	return !space_faulted(&gmu_space);
}

/* ---- step 18: the 3D core's memory and its microcode -------------------------------------------------------- */

/*
 * The 3D core takes its orders as words in a ring of memory, which a small processor inside it
 * ("SQE", with microcode of its own: a660_sqe.fw) reads up to where a register says we have
 * written. Like the GMU it reaches memory through the SMMU: stream 0, to which this gives
 * context 0, with tables of ours that hold the ring, the microcode and later what is drawn into.
 * What is written to the core's registers before its processor is started, and in what order,
 * is Linux's a6xx_gpu.c hw_init for this GPU, less what only matters once it draws (clock gating,
 * the protection of registers against user programs' commands, counters).
 */
#define CORE_STREAM             0
#define CORE_MATCH              0
#define PTE_CORE                (PTE_GMU | PTE_UNPRIVILEGED)
#define PTE_READ_ONLY           (1ull << 7)     /* Linux gives the core its microcode so (MSM_BO_GPU_READONLY) */
#define CORE_RING_ADDRESS       0x01000000u
#define CORE_RING_SIZE          0x8000u         /* Linux's; 8192 words */
#define CORE_SQE_ADDRESS        0x01100000u
#define CORE_SCRATCH_ADDRESS    0x01200000u
#define CORE_TARGET_ADDRESS     0x10000000u
#define CORE_NOWHERE            0x7f000000u     /* never given anything */

#define RBBM_GBIF_CLIENT_QOS_CNTL GPU_WORD(0x0011)
#define RBBM_GBIF_HALT          GPU_WORD(0x0016)
#define RBBM_GBIF_HALT_ACK      GPU_WORD(0x0017)
#define RBBM_INTERFACE_HANG_INT_CNTL GPU_WORD(0x001f)
#define RBBM_PERFCTR_CNTL       GPU_WORD(0x0500)
#define RBBM_PERFCTR_GPU_BUSY_MASKED GPU_WORD(0x050b)
#define CP_RB_CNTL              GPU_WORD(0x0802)
#define CP_RB_RPTR              GPU_WORD(0x0806)
#define CP_RB_WPTR              GPU_WORD(0x0807)
#define CP_SQE_CNTL             GPU_WORD(0x0808)
#define CP_HW_FAULT             GPU_WORD(0x0821)
#define CP_INTERRUPT_STATUS     GPU_WORD(0x0823)
#define CP_PROTECT_STATUS       GPU_WORD(0x0824)
#define CP_SQE_INSTR_BASE       GPU_WORD(0x0830)
#define CP_CHICKEN_DBG          GPU_WORD(0x0841)
#define CP_ADDR_MODE_CNTL       GPU_WORD(0x0842)
#define CP_APRIV_CNTL           GPU_WORD(0x0844)
#define CP_ROQ_THRESHOLDS_1     GPU_WORD(0x08c1)
#define CP_ROQ_THRESHOLDS_2     GPU_WORD(0x08c2)
#define CP_MEM_POOL_SIZE        GPU_WORD(0x08c3)
#define CP_AHB_CNTL             GPU_WORD(0x098d)
#define CP_LPAC_PROG_FIFO_SIZE  GPU_WORD(0x0b34)
#define UCHE_WRITE_RANGE_MAX    GPU_WORD(0x0e05)
#define UCHE_WRITE_THRU_BASE    GPU_WORD(0x0e07)
#define UCHE_TRAP_BASE          GPU_WORD(0x0e09)
#define UCHE_GMEM_RANGE_MIN     GPU_WORD(0x0e0b)
#define UCHE_GMEM_RANGE_MAX     GPU_WORD(0x0e0d)
#define UCHE_CACHE_WAYS         GPU_WORD(0x0e17)
#define UCHE_FILTER_CNTL        GPU_WORD(0x0e18)
#define UCHE_CLIENT_PF          GPU_WORD(0x0e19)
#define UCHE_GBIF_GX_CONFIG     GPU_WORD(0x0e3a)
#define UCHE_CMDQ_CONFIG        GPU_WORD(0x0e3c)
#define RB_DBG_ECO_CNTL         GPU_WORD(0x8e04)
#define RB_CMP_DBG_ECO_CNTL     GPU_WORD(0x8e28)
#define PC_DBG_ECO_CNTL         GPU_WORD(0x9e00)
#define CP_BV_APRIV_CNTL        GPU_WORD(0x0ad0)
#define CP_LPAC_APRIV_CNTL      GPU_WORD(0x0b31)
#define TPL1_DBG_ECO_CNTL1      GPU_WORD(0xb602)
#define RBBM_SECVID_TSB_TRUSTED_BASE GPU_WORD(0xf800)
#define RBBM_SECVID_TSB_TRUSTED_SIZE GPU_WORD(0xf802)
#define RBBM_SECVID_TSB_CNTL    GPU_WORD(0xf803)
#define RBBM_SECVID_TSB_ADDR_MODE_CNTL GPU_WORD(0xf810)
#define UCHE_TRAP_ADDRESS       0x0001fffffffff000ull
#define GMEM_START              0x1000000u      /* the A740 family's: 16M */
#define GMEM_SIZE               0x300000u      /* 3M of on-chip memory */
#define APRIV_ICACHE            (1u << 0)       /* what the command processors fetch and write privileged */
#define APRIV_RBFETCH           (1u << 1)
#define APRIV_RBPRIVLEVEL       (1u << 2)
#define APRIV_RBRPWB            (1u << 3)
#define APRIV_CDREAD            (1u << 5)
#define APRIV_CDWRITE           (1u << 6)
#define APRIV_A7XX              (APRIV_ICACHE | APRIV_RBFETCH | APRIV_RBPRIVLEVEL | APRIV_RBRPWB)
#define CP_RB_CNTL_VALUE        (12u | 2u << 8 | 1u << 27)      /* 2^12 pairs of words; do not copy the read position to memory */

/* commands (Mesa's adreno_pm4.xml); a packet is a header word and so many more */
#define CP_NOP                  0x10
#define CP_WAIT_FOR_IDLE        0x26
#define CP_BLIT                 0x2c
#define CP_MEM_WRITE            0x3d
#define CP_EVENT_WRITE          0x46
#define CP_ME_INIT              0x48
#define CP_SET_MARKER           0x65
#define CP_SET_SECURE_MODE      0x66
#define CP_THREAD_CONTROL       0x17
#define THREAD_SYNC             (1u << 31)      /* CP_THREAD_CONTROL: the threads wait for each other first */
#define THREAD_BR               1
#define THREAD_BOTH             3

/*
 * Linux (qcom_adreno_smmu_write_sctlr): after a fault the core's other requests are served, or it
 * hangs. And the core has a second stream, 1 (dt: gfx3d_lpac; Linux's sc7280.dtsi gives the GPU
 * both): once started, the microcode starts a second command processor ("LPAC"), which fetches
 * its own part of the microcode as that stream at once -- seen on the phone as a request for
 * 0x7e60 into the microcode, refused by an empty context given to stream 1 (adreno_stream1=2).
 * With nothing at all set up for stream 1 the phone resets without a word the moment the
 * command processor is started (adreno_stream1=0); a start with the microcode nowhere
 * (adreno_blind=1) does not get that far.
 */
#define SMMU_SCTLR_SERVE_AFTER_FAULT (1u << 8)
static struct gpu_space core_space = { .name = "the 3D core", .context = 0, .control = SMMU_SCTLR_SERVE_AFTER_FAULT };
/* adreno_stream1=2: the second stream gets a context of its own with nothing in it, to see what it asks for */
static struct gpu_space second_space = {
	.name = "the 3D core's second stream", .context = 2, .control = SMMU_SCTLR_SERVE_AFTER_FAULT,
};
#define SECOND_MATCH            2
static bool second_space_is_on, second_stream_is_on;
static struct gpu_block core_ring, core_sqe, core_scratch, core_target;
static bool core_space_is_on, core_runs;
#define RING_WORDS              (CORE_RING_SIZE / 4)
static uint32_t ring_at;                /* where the next word goes: the ring goes round */
static uint32_t ring_sent;              /* up to where the core has been told to read */

static uint32_t
odd_parity(uint32_t v)
{
	return 0x9669 >> (0xf & (v ^ v >> 4 ^ v >> 8 ^ v >> 12 ^ v >> 16 ^ v >> 20 ^ v >> 24 ^ v >> 28)) & 1;
}

static void
ring(uint32_t word)
{
	((uint32_t *)core_ring.memory)[ring_at] = word;
	ring_at = (ring_at + 1) % RING_WORDS;
}

/* The header of a command with so many words after it. */
static void
ring_command(uint32_t command, uint32_t words)
{
	ring(7u << 28 | words | odd_parity(words) << 15 | command << 16 | odd_parity(command) << 23);
}

/* A register of the 3D core (by its word number) written by command, in the order of the other commands. */
static void
ring_register(uint32_t number, uint32_t value)
{
	ring(4u << 28 | 1 | odd_parity(1) << 7 | number << 8 | odd_parity(number) << 27);
	ring(value);
}

/* What has been written to the ring since the last time: out to memory, and the core told how far to read. */
static void
ring_send(void)
{
	if (ring_at >= ring_sent) {
		to_memory(core_ring.memory + 4 * ring_sent, 4 * (ring_at - ring_sent));
	} else {
		to_memory(core_ring.memory + 4 * ring_sent, 4 * (RING_WORDS - ring_sent));
		to_memory(core_ring.memory, 4 * ring_at);
	}
	ring_sent = ring_at;
	wr(gpu.base + CP_RB_WPTR, ring_at);
}

/* Let the 3D core have what is in the ring, and wait until it has taken all of it and rests. */
static bool
ring_run(const char *what)
{
	uint32_t taken = ~0u, status = ~0u;

	printf("adreno: %u: about to have the 3D core %s: the ring up to word %u\n", step, what, ring_at);
	snprintf(last_write, sizeof(last_write), "step %u had the 3D core %s", step, what);
	hold(true);
	ring_send();
	for (int i = 0; i < 20000 && (taken != ring_at || (status & ~1u)); i++) {
		sleep_us(100);
		taken = rd(gpu.base + CP_RB_RPTR);
		status = rd(gpu.base + RBBM_STATUS);
	}
	if (taken == ring_at && !(status & ~1u) && rd(gpu.base + CP_HW_FAULT) == 0 && !space_faulted(&core_space)) {
		printf("adreno: %u: the 3D core has done it (ring read up to %u, status %#x)\n", step, taken, status);
		return true;
	}
	printf("adreno: %u: the 3D core does not get through: ring read up to %u of %u, status %#x, interrupts %#x, "
	    "command processor: fault %#x, interrupts %#x, protection %#x\n", step, taken, ring_at, status,
	    rd(gpu.base + RBBM_INT_0_STATUS), rd(gpu.base + CP_HW_FAULT), rd(gpu.base + CP_INTERRUPT_STATUS),
	    rd(gpu.base + CP_PROTECT_STATUS));
	space_faulted(&core_space);
	return false;
}

static void
put64(struct block *b, const char *name, uint32_t offset, uint64_t value)
{
	put(b, name, offset, (uint32_t)value);
	put(b, name, offset + 4, (uint32_t)(value >> 32));
}

static bool
step_core_space(void)
{
	const uint8_t *microcode;
	uint64_t size = 0;
	uint32_t stream1 = 1;

	if (!cx_ready() || !core_is_on) {
		return false;
	}
	PE_parse_boot_argn("adreno_stream1", &stream1, sizeof(stream1));
	announce("make the 3D core's memory: its ring, its microcode (fw/a660_sqe.fw), a page to try writing to");
	microcode = gpu_fw("gen70900_sqe.fw", "a750_sqe.fw", &size);
	if (microcode == NULL || size < 8 || size > 0x40000 ||
	    !block_new(&core_space, &core_ring, CORE_RING_ADDRESS, CORE_RING_SIZE, PTE_CORE) ||
	    !block_new(&core_space, &core_sqe, CORE_SQE_ADDRESS, (uint32_t)size - 4, PTE_CORE | PTE_READ_ONLY) ||
	    !block_new(&core_space, &core_scratch, CORE_SCRATCH_ADDRESS, 4096, PTE_CORE)) {
		return false;
	}
	memcpy((void *)core_sqe.memory, microcode + 4, size - 4);       /* the file's first word is not microcode */
	to_memory(core_sqe.memory, core_sqe.size);

	announce("give the SMMU's context 0 these tables and send the 3D core's requests (stream 0) through it");
	core_space_is_on = true;
	if (!space_on(&core_space, CORE_MATCH, CORE_STREAM)) {
		return false;
	}
	if (stream1 == 2) {
		if ((second_space.root = space_new_table(&second_space)) == NULL) {
			return false;
		}
		second_space_is_on = true;
		if (!space_on(&second_space, SECOND_MATCH, 1)) {
			return false;
		}
	} else if (stream1 == 1) {
		second_stream_is_on = true;
		if (!space_stream(&core_space, SECOND_MATCH, 1)) {
			return false;
		}
	}
	get(&gpu, "rbbm_status", RBBM_STATUS);
	return !space_faulted(&core_space);
}

/* ---- step 19: the zap shader, loaded -------------------------------------------------------------------- */

/*
 * The rest of what Linux does with the zap shader (mdt_loader.c: qcom_mdt_pas_init,
 * qcom_mdt_load; adreno_gpu.c: zap_shader_load_mdt): after the header (step 12), TrustZone is
 * told where the image will be -- the two pages the device tree reserves for it
 * (reserved-memory gpu_micro_code@8b71a000, the zap-shader node's memory-region) --, the image's
 * one segment (the file a660_zap.b02, relocatable: at the start of that memory) is put there,
 * and TrustZone is asked to authenticate it and run it. The vendor's driver does this before it
 * starts the 3D core's command processor (a6xx_rb_start: a6xx_microcode_load), Linux after;
 * this phone's own order is kept. Once that is done the memory is TrustZone's, and nothing
 * here can see whether it is so; to write there again would be the end of the run. Our kernels
 * come and go without the phone restarting, so a kernel leaves no zap shader behind: when it
 * gives the GPU back it has TrustZone take the shader away again (gpu_block_stop(); the
 * vendor's driver does the same when it is unloaded: kgsl_zap_shader_unload), and the next one
 * loads it as if the phone had just started. A kernel that did not end in order cannot have
 * done that. So the same request is made here first: TrustZone answers it with success whether
 * it had a shader or not, and hands the memory back cleared (it then reads as zeroes). Should
 * it ever refuse, and then refuse the header or the place too, that is taken to mean that it
 * has a zap shader from before and keeps it: it is used as it is, and nothing is written.
 * (Step 21 is what tells whether the 3D core gets out of secure mode with it.) There was a
 * boot-arg adreno_zap=0 for the second and later runs of a started phone; nothing reads it now.
 */

/* TrustZone is to give the zap shader up, and its memory with it. */
static bool
zap_unload(void)
{
	uint64_t answer = ~0ull;

	return scm("to give up the zap shader", SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_GPU, 0, 0, &answer) == 0 &&
	       answer == 0;
}

static bool
step_zap_load(void)
{
	const uint8_t *segment;
	volatile uint8_t *memory;
	uint64_t size = 0, header = 0, answer = ~0ull;

	if (!cx_ready() || !core_is_on) {
		return false;
	}
	announce("ask TrustZone to give up a zap shader that a kernel before this one may have left");
	printf("adreno: %u: %s\n", step, zap_unload() ? "TrustZone has given up what it had (it says so with none, too)" :
	    "TRUSTZONE DOES NOT GIVE IT UP: the next answers tell whether it keeps one");
	{
		char segname[32];

		if (!zap_segment_name(segname, sizeof(segname))) {
			return false;
		}
		segment = image_file("fw", segname, &size);
	}
	if (segment == NULL || size == 0 || size > 0x1000) {
		return false;
	}
	announce("hand the zap shader's header to TrustZone, tell it where the image goes, put the image there, and ask "
	    "TrustZone to authenticate and run it");
	if (!zap_header(zap_accepted != NULL ? zap_accepted : "a750_zap.mdt", &header)) {
		return false;
	}
	if (scm("to take the zap shader's signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_GPU,
	    header, 0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not take the signature (%#llx): TAKEN TO MEAN THAT IT KEEPS A ZAP SHADER FROM "
		    "BEFORE, which is used as it is\n", step, answer);
		zap_is_loaded = true;
		return true;
	}
	if (scm("where the image will be", SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_GPU, ZAP_MEMORY, 0x1000,
	    &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not take the place (%#llx): TAKEN TO MEAN THAT IT KEEPS A ZAP SHADER FROM "
		    "BEFORE, which is used as it is\n", step, answer);
		zap_is_loaded = true;
		return true;
	}
	/* (the memory is looked at only now: TrustZone has just said that it is not its own) */
	memory = (volatile uint8_t *)ml_io_map_wcomb(ZAP_MEMORY, ZAP_MEMORY_SIZE);
	printf("adreno: %u: the reserved memory begins %02x %02x %02x %02x, the zap shader %02x %02x %02x %02x\n", step,
	    memory[0], memory[1], memory[2], memory[3], segment[0], segment[1], segment[2], segment[3]);
	printf("adreno: %u: about to write %llu bytes at %#llx\n", step, size, ZAP_MEMORY);
	snprintf(last_write, sizeof(last_write), "step %u wrote the zap shader into memory at %#llx", step, ZAP_MEMORY);
	hold(true);
	for (uint64_t i = 0; i < 0x1000; i++) {
		memory[i] = i < size ? segment[i] : 0;
	}
	settle();
	if (scm("to authenticate the zap shader and run it", SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0,
	    0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not authenticate the zap shader (%#llx)\n", step, answer);
		return false;
	}
	printf("adreno: %u: TRUSTZONE HAS AUTHENTICATED AND STARTED THE ZAP SHADER\n", step);
	zap_is_loaded = true;
	return true;
}

/* ---- step 20: the 3D core's registers, its command processor started, its first command ------------------- */

static bool
step_core_start(void)
{
	uint32_t blind = 0;

	if (!cx_ready() || !core_is_on || !core_space_is_on) {
		return false;
	}
	announce("write the 3D core's registers as Linux does before it starts the command processor: the first writes "
	    "to the core itself");
	put(&gbif, "halt", GBIF_HALT, 0);
	put(&gpu, "rbbm_gbif_halt", RBBM_GBIF_HALT, 0);
	put(&gpu, "rbbm_secvid_tsb_cntl", RBBM_SECVID_TSB_CNTL, 0);
	put64(&gpu, "rbbm_secvid_tsb_trusted_base", RBBM_SECVID_TSB_TRUSTED_BASE, 0);
	put(&gpu, "rbbm_secvid_tsb_trusted_size", RBBM_SECVID_TSB_TRUSTED_SIZE, 0);
	/* (the A6xx list of 64-bit address-mode registers is left out: 0xbe05 does not exist on an
	 * A750 and the write aborted there; the A750's own list is Linux's a7xx one, and the
	 * reference port writes none of it.) */
	for (unsigned i = 0; i < 4; i++) {
		put(&gbif, "qsb_side", GBIF_QSB_SIDE0 + 4 * i, 0x00071620);
	}
	put(&gpu, "rbbm_gbif_client_qos_cntl", RBBM_GBIF_CLIENT_QOS_CNTL, 0x2120212);   /* the A750's (Linux's a7xx hw_init) */
	put(&gpu, "rbbm_perfctr_gpu_busy_masked", RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffff);
	put64(&gpu, "uche_write_range_max", UCHE_WRITE_RANGE_MAX, 0x0001ffffffffffc0ull);
	put64(&gpu, "uche_trap_base", UCHE_TRAP_BASE, UCHE_TRAP_ADDRESS);
	put64(&gpu, "uche_write_thru_base", UCHE_WRITE_THRU_BASE, UCHE_TRAP_ADDRESS);
	put64(&gpu, "uche_gmem_range_min", UCHE_GMEM_RANGE_MIN, GMEM_START);
	put64(&gpu, "uche_gmem_range_max", UCHE_GMEM_RANGE_MAX, GMEM_START + GMEM_SIZE - 1);
	put(&gpu, "uche_filter_cntl", UCHE_FILTER_CNTL, 0x804);
	put(&gpu, "uche_cache_ways", UCHE_CACHE_WAYS, 1u << 23);
	put(&gpu, "cp_roq_thresholds_2", CP_ROQ_THRESHOLDS_2, 0x02000140);
	put(&gpu, "cp_roq_thresholds_1", CP_ROQ_THRESHOLDS_1, 0x8040362c);
	put(&gpu, "cp_lpac_prog_fifo_size", CP_LPAC_PROG_FIFO_SIZE, 0x20);
	put(&gpu, "cp_mem_pool_size", CP_MEM_POOL_SIZE, 128);
	put(&gpu, "pc_dbg_eco_cntl", PC_DBG_ECO_CNTL, 0x00200200);
	put(&gpu, "cp_ahb_cntl", CP_AHB_CNTL, 1);
	/*
	 * How textures in the GPU's own tiled and compressed layouts are laid out in memory (Linux's
	 * a6xx_calc_ubwc_config, a6xx_set_ubwc_config for this GPU: highest bank bit 14, and the
	 * rest as below); Mesa is told the same (hakios_gpu_parameter()).
	 */
	put(&gpu, "rb_nc_mode_cntl", GPU_WORD(0x8e08), 1u << 11 | 1u << 4 | 1u << 1);
	put(&gpu, "tpl1_nc_mode_cntl", GPU_WORD(0xb604), 1u << 1);
	put(&gpu, "sp_nc_mode_cntl", GPU_WORD(0xae02), 2u << 4 | 1u << 1);
	put(&gpu, "uche_mode_cntl", GPU_WORD(0x0e01), 1u << 21);
	put(&gpu, "rbbm_nc_mode_cntl", GPU_WORD(0x0534), 1);
	put(&gpu, "rbbm_perfctr_cntl", RBBM_PERFCTR_CNTL, 1);
	put(&gpu, "rbbm_interface_hang_int_cntl", RBBM_INTERFACE_HANG_INT_CNTL, 1u << 30 | 0x1fffff);
	put(&gpu, "uche_client_pf", UCHE_CLIENT_PF, 1u << 7 | 1);
	put(&gpu, "uche_cmdq_config", UCHE_CMDQ_CONFIG, 6u << 16 | 6u << 12 | 9u << 8 | 1u << 3 | 1u << 2 | 2u);
	put(&gpu, "cp_chicken_dbg", CP_CHICKEN_DBG, 1);
	put(&gpu, "cp_apriv_cntl", CP_APRIV_CNTL, APRIV_A7XX | APRIV_CDREAD | APRIV_CDWRITE);
	put(&gpu, "cp_bv_apriv_cntl", CP_BV_APRIV_CNTL, APRIV_A7XX);
	put(&gpu, "cp_lpac_apriv_cntl", CP_LPAC_APRIV_CNTL, APRIV_A7XX);
	put(&gpu, "rb_dbg_eco_cntl", RB_DBG_ECO_CNTL, 0x04100000);     /* Mesa's value for this GPU */
	{
		uint32_t eco = get(&gpu, "rb_cmp_dbg_eco_cntl", RB_CMP_DBG_ECO_CNTL);

		put(&gpu, "rb_cmp_dbg_eco_cntl", RB_CMP_DBG_ECO_CNTL, eco | 1u << 19);   /* the A750's: no merged UFC requests */
	}
	put(&gpu, "tpl1_dbg_eco_cntl1", TPL1_DBG_ECO_CNTL1, 0xc0700);
	/*
	 * adreno_blind=1: the command processor is started with its microcode at an address where
	 * nothing is. All it can do then is ask the SMMU for it, and the SMMU's record of the refusal
	 * shows that its requests come through context 0 as meant, and what they look like.
	 */
	PE_parse_boot_argn("adreno_blind", &blind, sizeof(blind));
	put64(&gpu, "cp_sqe_instr_base", CP_SQE_INSTR_BASE, blind ? CORE_NOWHERE : CORE_SQE_ADDRESS);
	put64(&gpu, "cp_rb_base", CP_RB_BASE, CORE_RING_ADDRESS);
	ring_at = ring_sent = 0;             /* the ring from its start: a recovery runs this step again */
	put(&gpu, "cp_rb_cntl", CP_RB_CNTL, CP_RB_CNTL_VALUE);
	get(&gpu, "cp_sqe_instr_base", CP_SQE_INSTR_BASE);
	get(&gpu, "cp_rb_base", CP_RB_BASE);
	get(&gpu, "cp_rb_cntl", CP_RB_CNTL);
	get(&gpu, "cp_apriv_cntl", CP_APRIV_CNTL);
	get(&gpu, "rbbm_status", RBBM_STATUS);

	announce(blind ? "start the 3D core's command processor with its microcode nowhere" :
	    "start the 3D core's command processor");
	core_runs = true;
	put(&gpu, "cp_sqe_cntl", CP_SQE_CNTL, 1);
	sleep_ms(20);
	printf("adreno: %u: alive after it; status %#x, interrupts %#x, command processor: fault %#x, interrupts %#x, "
	    "protection %#x, ring read up to %u\n", step, rd(gpu.base + RBBM_STATUS), rd(gpu.base + RBBM_INT_0_STATUS),
	    rd(gpu.base + CP_HW_FAULT), rd(gpu.base + CP_INTERRUPT_STATUS), rd(gpu.base + CP_PROTECT_STATUS),
	    rd(gpu.base + CP_RB_RPTR));
	get(&smmu, "sgfsr", SMMU_SGFSR);
	get(&smmu, "sgfsynr0", SMMU_SGFSR + 8);
	get(&smmu, "sgfsynr1", SMMU_SGFSR + 12);
	if (blind) {
		return space_faulted(&core_space);
	}
	if (second_space_is_on) {
		sleep_ms(200);
		return space_faulted(&second_space) | !space_faulted(&core_space);
	}
	if (space_faulted(&core_space)) {
		return false;
	}

	/*
	 * a7xx_cp_init (Linux; the same words in mariqnetr/hakios-shennong): no concurrent binning
	 * first, then "initialize" with several hardware contexts, error detection, the default
	 * operation mode, no counters saved across preemption, and the list "with the spinlock".
	 * The A6xx form (one packet of 8 words, another first word) left the A7xx's two threads
	 * unconfigured, and a submission never came back.
	 */
	announce("give the 3D core its first command, \"no concurrent binning\" and \"initialize\"");
	ring_command(CP_THREAD_CONTROL, 1);
	ring(1u << 27);
	ring_command(CP_ME_INIT, 7);
	ring(1u << 0 | 1u << 1 | 1u << 3 | 1u << 6 | 1u << 8);
	ring(0x00000003);                       /* several hardware contexts */
	ring(0x20000000);                       /* error detection */
	ring(0x00000002);                       /* operation mode */
	ring(0);                                /* no counters saved across preemption */
	ring(0);                                /* the restore list "with the spinlock", at address 0 */
	ring(0);
	if (!ring_run("initialize its command processor")) {
		return false;
	}
	printf("adreno: %u: THE 3D CORE TAKES COMMANDS\n", step);
	return true;
}

/* ---- step 21: out of secure mode; a word written on command ------------------------------------------------ */

static bool
step_core_commands(void)
{
	volatile uint32_t *scratch = (volatile uint32_t *)core_scratch.memory;

	if (!cx_ready() || !core_runs) {
		return false;
	}
	announce("command the 3D core out of secure mode (it asks the zap shader), then to write a word into a page of ours");
	ring_command(CP_SET_SECURE_MODE, 1);
	ring(0);
	if (!ring_run("leave secure mode")) {
		return false;
	}
	ring_command(CP_MEM_WRITE, 3);
	ring(CORE_SCRATCH_ADDRESS);
	ring(0);
	ring(0x600dc0de);
	if (!ring_run("write a word to memory")) {
		return false;
	}
	to_memory(core_scratch.memory, 64);
	printf("adreno: %u: the page reads %#x: %s\n", step, scratch[0], scratch[0] == 0x600dc0de ?
	    "THE 3D CORE WRITES OUR MEMORY ON COMMAND" : "not what it was told to write");
	return scratch[0] == 0x600dc0de;
}

/* ---- step 22: a frame filled by the GPU, on the panel ------------------------------------------------------ */

/*
 * The simplest thing the 3D core draws: its 2D engine filling a rectangle with one colour (Mesa's
 * fd6_blitter.cc: fd6_clear_surface; the registers under their older names, as in Linux's
 * a6xx.xml), three times for three bands. The picture is 32-bit pixels in rows of a multiple of
 * 64 bytes, in memory of ours; the framebuffer driver copies it to the panel.
 */
#define RB_CCU_CNTL             0x8e07          /* register numbers: these are written by command */
#define GRAS_2D_BLIT_CNTL       0x8400
#define GRAS_2D_DST_TL          0x8405
#define GRAS_2D_DST_BR          0x8406
#define RB_2D_BLIT_CNTL         0x8c00
#define RB_2D_PIXEL_CNTL        0x8c01
#define RB_2D_DST_INFO          0x8c17
#define RB_2D_DST               0x8c18
#define RB_2D_DST_PITCH         0x8c1a
#define RB_2D_SRC_SOLID_C0      0x8c2c
#define SP_2D_DST_FORMAT        0xacc0
#define FORMAT_8888             0x30
#define BLIT_SOLID_8888         (1u << 7 | FORMAT_8888 << 8 | 0xfu << 20 | 0x10u << 24) /* one colour; all channels; 8-bit */
#define DST_BGRA_LINEAR         (FORMAT_8888 | 1u << 10)        /* rows of pixels, blue first in memory */
#define EVENT_FLUSH_COLOR       0x1d
#define EVENT_CACHE_FLUSH       0x04
#define TARGET_WIDTH            1080
#define TARGET_HEIGHT           2400
#define TARGET_ROW              4352            /* 1088 pixels: the next multiple of 64 bytes */

extern void MiniIOMobileFramebufferShow(const uint8_t *pixels, uint32_t width, uint32_t height, uint32_t row_bytes);

static void
ring_fill(uint32_t top, uint32_t bottom, uint32_t red, uint32_t green, uint32_t blue)
{
	ring_register(GRAS_2D_DST_TL, top << 16);
	ring_register(GRAS_2D_DST_BR, (TARGET_WIDTH - 1) | (bottom - 1) << 16);
	ring_register(RB_2D_SRC_SOLID_C0, red);         /* a register for each part of the colour, 0 to 255 */
	ring_register(RB_2D_SRC_SOLID_C0 + 1, green);
	ring_register(RB_2D_SRC_SOLID_C0 + 2, blue);
	ring_register(RB_2D_SRC_SOLID_C0 + 3, 255);
	ring_register(RB_2D_BLIT_CNTL, BLIT_SOLID_8888);
	ring_register(GRAS_2D_BLIT_CNTL, BLIT_SOLID_8888);
	ring_register(SP_2D_DST_FORMAT, 1 | FORMAT_8888 << 3 | 0xfu << 12);
	ring_register(RB_2D_PIXEL_CNTL, 0);
	ring_register(RB_2D_DST_INFO, DST_BGRA_LINEAR);
	ring_register(RB_2D_DST, CORE_TARGET_ADDRESS);
	ring_register(RB_2D_DST + 1, 0);
	ring_register(RB_2D_DST_PITCH, TARGET_ROW >> 6);
	ring_command(CP_WAIT_FOR_IDLE, 0);
	ring_command(CP_BLIT, 1);
	ring(3);                                /* "scale": the 2D engine's one operation */
}

static bool
step_frame(void)
{
	const volatile uint8_t *pixel;

	if (!cx_ready() || !core_runs) {
		return false;
	}
	announce("make a picture's worth of memory for the 3D core (10 MB) and have it fill three bands of colour");
	if (!block_new(&core_space, &core_target, CORE_TARGET_ADDRESS, TARGET_ROW * TARGET_HEIGHT, PTE_CORE)) {
		return false;
	}
	/* tables that the SMMU has in use have grown: it has not seen these addresses, so nothing stale to forget */
	for (uint32_t i = 0; i < core_space.table_count; i++) {
		to_memory((vm_offset_t)core_space.tables[i].table, 4096);
	}
	ring_command(CP_SET_MARKER, 1);
	ring(12);                               /* "2D blits follow" */
	ring_register(RB_CCU_CNTL, 0x10000004); /* Mesa's for this GPU when it draws straight into memory */
	ring_fill(0, 800, 255, 128, 0);         /* orange */
	ring_fill(800, 1600, 255, 255, 255);
	ring_fill(1600, TARGET_HEIGHT, 0, 128, 255);
	/*
	 * What it has drawn out of its caches into memory. Each of the two events is followed by an
	 * address and a word that the core writes there when it is done (Linux's a6xx_submit; Mesa's
	 * tu6_emit_event_write: the events named ..._TS): the core takes those three words whether
	 * they are there or not.
	 */
	ring_command(CP_EVENT_WRITE, 4);
	ring(EVENT_FLUSH_COLOR);
	ring(CORE_SCRATCH_ADDRESS + 32);
	ring(0);
	ring(0x0c0c0c0c);
	ring_command(CP_EVENT_WRITE, 4);
	ring(EVENT_CACHE_FLUSH);
	ring(CORE_SCRATCH_ADDRESS + 16);
	ring(0);
	ring(0x0d0e0d0e);
	ring_command(CP_WAIT_FOR_IDLE, 0);
	if (!ring_run("fill a picture")) {
		return false;
	}
	to_memory(core_scratch.memory, 64);
	printf("adreno: %u: the words it writes when its caches are in memory: %#x, %#x (told: 0xc0c0c0c, 0xd0e0d0e)\n", step,
	    ((volatile uint32_t *)core_scratch.memory)[8], ((volatile uint32_t *)core_scratch.memory)[4]);
	to_memory(core_target.memory, core_target.size);
	pixel = (const volatile uint8_t *)core_target.memory;
	printf("adreno: %u: the picture's first pixel is %02x %02x %02x %02x (blue green red alpha; told: 00 80 ff ff), one in "
	    "the middle %02x %02x %02x %02x, one in the last row %02x %02x %02x %02x\n", step, pixel[0], pixel[1], pixel[2],
	    pixel[3], pixel[1200 * TARGET_ROW + 2160], pixel[1200 * TARGET_ROW + 2161], pixel[1200 * TARGET_ROW + 2162],
	    pixel[1200 * TARGET_ROW + 2163], pixel[2399 * TARGET_ROW + 4316], pixel[2399 * TARGET_ROW + 4317],
	    pixel[2399 * TARGET_ROW + 4318], pixel[2399 * TARGET_ROW + 4319]);
	if ((pixel[0] | pixel[1] | pixel[2]) == 0 || pixel[1200 * TARGET_ROW + 2160] == 0 || (pixel[2399 * TARGET_ROW + 4316] |
	    pixel[2399 * TARGET_ROW + 4317] | pixel[2399 * TARGET_ROW + 4318]) == 0) {
		printf("adreno: %u: the picture is not what the 3D core was told to draw\n", step);
		return false;
	}
	MiniIOMobileFramebufferShow((const uint8_t *)core_target.memory, TARGET_WIDTH, TARGET_HEIGHT, TARGET_ROW);
	printf("adreno: %u: A PICTURE DRAWN BY THE GPU IS ON THE PANEL: orange, white, blue from the top\n", step);
	return true;
}

/* ---- step 23: a triangle drawn by the 3D pipeline, with shaders of ours ------------------------------------ */

/*
 * What turnip (Mesa's Vulkan driver) programs an A750 with to draw: its start of a command buffer
 * (tu_init_hw, tu6_init_static_regs and the A750's "magic" registers of freedreno_devices.py), its
 * start of drawing straight into memory (tu6_sysmem_render_begin), and the state of its shader
 * blits (r3d_setup, r3d_common) with the two shaders below in place of its own: each register as
 * Mesa's a6xx.xml has it for the A7xx, written out by a script (number, value, name).
 *
 * The vertex shader has nothing to do: the vertex fetch puts each vertex's position into r0 and its
 * colour into r1, and those are its outputs, the colour as varyings 0 to 3. Positions are in pixels
 * already (no viewport transform, no clipping, as r3d's). The fragment shader interpolates the four
 * varyings into r1 (bary.f with the barycentrics the hardware puts into r0.x and r0.y) and that is
 * its colour. The instructions as Mesa's ir3 disassembler tests have them, 16 to a shader (the unit
 * of SP_xS_INSTR_SIZE).
 */
#define GRAS_SC_WINDOW_SCISSOR_TL	0x80f0
#define GRAS_SC_WINDOW_SCISSOR_BR	0x80f1
#define GRAS_A2D_SCISSOR_TL	0x840a
#define GRAS_A2D_SCISSOR_BR	0x840b
#define RB_CCU_CACHE_CNTL      0x88e5          /* the colour and depth caches full size, at the start of GMEM */
#define SP_VS_BASE	0xa81c
#define SP_PS_BASE	0xa983
#define RB_MRT0_PITCH	0x8823
#define RB_MRT0_BASE	0x8825
#define VFD_VERTEX_BUFFER0_BASE	0xa010
#define VFD_VERTEX_BUFFER0_SIZE	0xa012

#define CP_SET_MODE             0x63
#define CP_SET_VISIBILITY_OVERRIDE 0x64
#define CP_DRAW_INDX_OFFSET     0x38
#define MARKER_DIRECT_RENDER    1               /* RM6_DIRECT_RENDER: straight into memory, no bins */
#define DRAW_TRIANGLES_AUTO     (4u | 2u << 6)  /* DI_PT_TRILIST, indices 0, 1, 2 made up */
#define EVENT_CCU_INVALIDATE_DEPTH 0x18
#define EVENT_CCU_INVALIDATE_COLOR 0x19
#define EVENT_LRZ_CACHE_INVALIDATE 0x28
#define EVENT_CACHE_INVALIDATE  0x33
#define EVENT_CCU_FLUSH_COLOR   0x1d
#define EVENT_CACHE_CLEAN       0x31
#define EVENT_WRITE_ENABLED     (1u << 27)      /* the event writes a word to an address when it is done */
#define CORE_DRAW_ADDRESS       0x01300000u     /* the shaders and the vertices, above the scratch page */
#define DRAW_VS                 0x000
#define DRAW_FS                 0x080
#define DRAW_VERTICES           0x100
#define SCRATCH_DRAW            0x020           /* of the scratch page: what step 23's last event writes */
#define FLOAT_ONE               0x3f800000u

static const uint32_t draw_init[][2] = {
	{ 0x8e07, 0x00000068 },	/* RB_CCU_CNTL */
	{ 0xae03, 0x10000402 },	/* SP_CHICKEN_BITS (Mesa: the A750's) */
	{ 0xae08, 0x00400000 },	/* SP_CHICKEN_BITS_1 (Mesa: the A750's) */
	{ 0xae09, 0x00431800 },	/* SP_CHICKEN_BITS_2 (Mesa: the A750's) */
	{ 0xae0a, 0x00800000 },	/* SP_CHICKEN_BITS_3 (Mesa: the A750's) */
	{ 0xae6c, 0x00000000 },	/* SP_HLSQ_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0xae00, 0x10000000 },	/* SP_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0x9804, 0x00003f1f },	/* PC_MODE_CNTL (Mesa: the A750's) */
	{ 0x9e00, 0x00100000 },	/* PC_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0x9e24, 0x01585600 },	/* PC_UNKNOWN_9E24 (Mesa: the A750's) */
	{ 0xa600, 0x00008000 },	/* VFD_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0xae06, 0x00000000 },	/* SP_ISDB_CNTL (Mesa: the A750's) */
	{ 0xae6a, 0x00000000 },	/* SP_UNKNOWN_AE6A (Mesa: the A750's) */
	{ 0xae6b, 0x00000080 },	/* SP_HLSQ_TIMEOUT_THRESHOLD_DP (Mesa: the A750's) */
	{ 0xae73, 0x00000000 },	/* SP_HLSQ_DBG_ECO_CNTL_1 (Mesa: the A750's) */
	{ 0xab02, 0x00000000 },	/* SP_HLSQ_MODE_CNTL (Mesa: the A750's) */
	{ 0xab01, 0x00000000 },	/* SP_UNKNOWN_AB01 (Mesa: the A750's) */
	{ 0xab22, 0x00000000 },	/* SP_UNKNOWN_AB22 (Mesa: the A750's) */
	{ 0xb310, 0x00000000 },	/* SP_UNKNOWN_B310 (Mesa: the A750's) */
	{ 0x80a7, 0x00000000 },	/* GRAS_ROTATION_CNTL (Mesa: the A750's) */
	{ 0x8600, 0x00004800 },	/* GRAS_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0x8e01, 0x00000000 },	/* RB_RBP_CNTL (Mesa: the A750's) */
	{ 0x8899, 0x00000000 },	/* RB_LRZ_CNTL2 (Mesa: the A750's) */
	{ 0x8e06, 0x02082000 },	/* RB_CCU_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0x960a, 0x00000001 },	/* VPC_FLATSHADE_MODE_CNTL (Mesa: the A750's) */
	{ 0xaa02, 0x00000000 },	/* SP_PS_OUTPUT_CONST_CNTL (Mesa: the A750's) */
	{ 0xaa03, 0x00000000 },	/* SP_PS_OUTPUT_CONST_MASK (Mesa: the A750's) */
	{ 0xb600, 0x13100000 },	/* TPL1_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0x9600, 0x02000000 },	/* VPC_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0x8e04, 0x00000001 },	/* RB_DBG_ECO_CNTL (Mesa: the A750's) */
	{ 0xae04, 0x00000000 },	/* SP_NC_MODE_CNTL_2 */
	{ 0xae0f, 0x0000003f },	/* SP_PERFCTR_SHADER_MASK */
	{ 0xab20, 0x00000000 },	/* SP_GFX_USIZE */
	{ 0xb182, 0x00000000 },	/* TPL1_PS_ROTATION_CNTL */
	{ 0xa9a8, 0x00000000 },	/* SP_UNKNOWN_A9A8 */
	{ 0xab00, 0x00000005 },	/* SP_MODE_CNTL */
	{ 0xa009, 0x00000003 },	/* VFD_MODE_CNTL */
	{ 0x8811, 0x00000010 },	/* RB_MODE_CNTL */
	{ 0x8110, 0x00000002 },	/* GRAS_MODE_CNTL */
	{ 0x8818, 0x00000000 },	/* RB_UNKNOWN_8818 */
	{ 0x9236, 0x00000000 },	/* VPC_REPLACE_MODE_CNTL */
	{ 0x9300, 0x00000000 },	/* VPC_ROTATION_CNTL */
	{ 0x9306, 0x00000001 },	/* VPC_SO_OVERRIDE */
	{ 0xb183, 0x00000000 },	/* TPL1_PS_SWIZZLE_CNTL */
	{ 0x80af, 0x00000000 },	/* GRAS_SC_SCREEN_SCISSOR_CNTL */
	{ 0x9602, 0x00000000 },	/* VPC_LB_MODE_CNTL */
	{ 0x9e72, 0x00000000 },	/* PC_CONTEXT_SWITCH_GFX_PREEMPTION_MODE */
	{ 0xb309, 0x000000a2 },	/* TPL1_MODE_CNTL */
	{ 0xa9cb, 0x000000fc },	/* SP_REG_PROG_ID_3 */
	{ 0xa007, 0x00000000 },	/* VFD_RENDER_MODE */
	{ 0x8864, 0x00000000 },	/* RB_ALPHA_TEST_CNTL */
	{ 0x8e09, 0x00000007 },	/* RB_UNKNOWN_8E09 */
	{ 0x930a, 0x00000000 },	/* VPC_UNKNOWN_CNTL */
	{ 0x8c34, 0x00000000 },	/* RB_A2D_DEST_BUFFER_ARRAY_PITCH */
	{ 0x88e5, 0xc0000000 },	/* RB_CCU_CACHE_CNTL */
	{ 0x9308, 0x00020000 },	/* VPC_ATTR_BUF_GMEM_SIZE */
	{ 0x9309, 0x001e0000 },	/* VPC_ATTR_BUF_GMEM_BASE */
	{ 0x9b09, 0x00020000 },	/* PC_ATTR_BUF_GMEM_SIZE */
};
static const uint32_t draw_pass[][2] = {
	{ 0xb307, 0x00000000 },	/* TPL1_WINDOW_OFFSET */
	{ 0x8890, 0x00000000 },	/* RB_WINDOW_OFFSET */
	{ 0x88d4, 0x00000000 },	/* RB_RESOLVE_WINDOW_OFFSET */
	{ 0xab21, 0x00000000 },	/* SP_WINDOW_OFFSET */
	{ 0xb2d1, 0x00000000 },	/* TPL1_A2D_WINDOW_OFFSET */
	{ 0x80a1, 0x03000000 },	/* GRAS_SC_BIN_CNTL */
	{ 0x8800, 0x03000000 },	/* RB_CNTL */
	{ 0x88d3, 0x00000000 },	/* RB_RESOLVE_CNTL_3 */
	{ 0x8812, 0x000003ff },	/* RB_BUFFER_CNTL */
	{ 0x88e4, 0x00000000 },	/* RB_CLEAR_TARGET */
};
static const uint32_t draw_program[][2] = {
	{ 0xab1f, 0x01fffe9f },	/* SP_UPDATE_CNTL */
	{ 0xa827, 0x00000102 },	/* SP_VS_CONST_CONFIG */
	{ 0xa83f, 0x00000000 },	/* SP_HS_CONST_CONFIG */
	{ 0xa867, 0x00000000 },	/* SP_DS_CONST_CONFIG */
	{ 0xa898, 0x00000000 },	/* SP_GS_CONST_CONFIG */
	{ 0xab03, 0x00000102 },	/* SP_PS_CONST_CONFIG */
	{ 0xa823, 0x00000100 },	/* SP_VS_CONFIG */
	{ 0xa83b, 0x00000000 },	/* SP_HS_CONFIG */
	{ 0xa863, 0x00000000 },	/* SP_DS_CONFIG */
	{ 0xa894, 0x00000000 },	/* SP_GS_CONFIG */
	{ 0xab04, 0x00000100 },	/* SP_PS_CONFIG */
	{ 0xa800, 0x00100100 },	/* SP_VS_CNTL_0 (r0 and r1) */
	{ 0xa824, 0x00000001 },	/* SP_VS_INSTR_SIZE (16 instructions) */
	{ 0xa81b, 0x00000000 },	/* SP_VS_PROGRAM_COUNTER_OFFSET */
	{ 0xa81e, 0x00000000 },	/* SP_VS_PVT_MEM_PARAM */
	{ 0xa81f, 0x00000000 },	/* SP_VS_PVT_MEM_BASE */
	{ 0xa820, 0x00000000 },	/* SP_VS_PVT_MEM_BASE+1 */
	{ 0xa821, 0x00000000 },	/* SP_VS_PVT_MEM_SIZE */
	{ 0xa825, 0x00000000 },	/* SP_VS_PVT_MEM_STACK_OFFSET */
	{ 0xa82d, 0x00000000 },	/* SP_VS_VGS_CNTL */
	{ 0xa980, 0x81400100 },	/* SP_PS_CNTL_0 */
	{ 0xab05, 0x00000001 },	/* SP_PS_INSTR_SIZE */
	{ 0xa982, 0x00000000 },	/* SP_PS_PROGRAM_COUNTER_OFFSET */
	{ 0xa985, 0x00000000 },	/* SP_PS_PVT_MEM_PARAM */
	{ 0xa986, 0x00000000 },	/* SP_PS_PVT_MEM_BASE */
	{ 0xa987, 0x00000000 },	/* SP_PS_PVT_MEM_BASE+1 */
	{ 0xa988, 0x00000000 },	/* SP_PS_PVT_MEM_SIZE */
	{ 0xa9a9, 0x00000000 },	/* SP_PS_PVT_MEM_STACK_OFFSET */
	{ 0xaa01, 0x00000000 },	/* SP_PS_VGS_CNTL */
	{ 0x9b00, 0x00000000 },	/* PC_CNTL */
	{ 0x9109, 0x00000000 },	/* VPC_PC_CNTL */
	{ 0x9200, 0x00000000 },	/* VPC_VARYING_INTERP_MODE[0] */
	{ 0x9208, 0x00000000 },	/* VPC_VARYING_REPLACE_MODE[0] */
	{ 0xa803, 0x0f000f04 },	/* SP_VS_OUTPUT[0] */
	{ 0xa813, 0x00000400 },	/* SP_VS_VPC_DEST[0] */
	{ 0x9301, 0x00ff0408 },	/* VPC_VS_CNTL */
	{ 0x9101, 0x00ffff00 },	/* VPC_VS_CLIP_CULL_CNTL */
	{ 0x9311, 0x00ffff00 },	/* VPC_VS_CLIP_CULL_CNTL_V2 */
	{ 0x8001, 0x00000000 },	/* GRAS_CL_VS_CLIP_CULL_DISTANCE */
	{ 0x9b01, 0x00000008 },	/* PC_VS_CNTL */
	{ 0xa802, 0x00000002 },	/* SP_VS_OUTPUT_CNTL */
	{ 0x9104, 0x00ffffff },	/* VPC_VS_SIV_CNTL */
	{ 0x9314, 0x00ffffff },	/* VPC_VS_SIV_CNTL_V2 */
	{ 0x809b, 0x00000000 },	/* GRAS_SU_VS_SIV_CNTL */
	{ 0xa9aa, 0x00000000 },	/* SP_RENDER_CNTL */
	{ 0x9b07, 0x00000006 },	/* PC_STEREO_RENDERING_CNTL */
	{ 0xa008, 0x00000006 },	/* VFD_STEREO_RENDERING_CNTL */
	{ 0x910c, 0x00000006 },	/* VPC_STEREO_RENDERING_CNTL */
	{ 0x910b, 0x00000000 },	/* VPC_STEREO_RENDERING_VIEWMASK */
	{ 0xa000, 0x00000202 },	/* VFD_CNTL_0 */
	{ 0xa0d0, 0x0000000f },	/* VFD_DEST_CNTL[0] */
	{ 0xa0d1, 0x0000004f },	/* VFD_DEST_CNTL[1] */
	{ 0xa001, 0xfcfcfcfc },	/* VFD_CNTL_1 */
	{ 0xa002, 0x0000fcfc },	/* VFD_CNTL_2 */
	{ 0xa003, 0xfcfcfcfc },	/* VFD_CNTL_3 */
	{ 0xa004, 0x000000fc },	/* VFD_CNTL_4 */
	{ 0xa005, 0x0000fcfc },	/* VFD_CNTL_5 */
	{ 0xa006, 0x00000000 },	/* VFD_CNTL_6 */
	{ 0xa090, 0xc8200000 },	/* VFD_FETCH_INSTR[0].INSTR */
	{ 0xa091, 0x00000000 },	/* VFD_FETCH_INSTR[0].STEP_RATE */
	{ 0xa092, 0xc8200200 },	/* VFD_FETCH_INSTR[1].INSTR */
	{ 0xa093, 0x00000000 },	/* VFD_FETCH_INSTR[1].STEP_RATE */
	{ 0xa013, 0x00000020 },	/* VFD_VERTEX_BUFFER[0].STRIDE */
	{ 0xa00e, 0x00000000 },	/* VFD_INDEX_OFFSET */
	{ 0xa00f, 0x00000000 },	/* VFD_INSTANCE_START_OFFSET */
	{ 0x9806, 0x00000000 },	/* PC_PS_CNTL */
	{ 0x8110, 0x00000002 },	/* GRAS_MODE_CNTL */
	{ 0xa99e, 0x01ff7fc0 },	/* SP_PS_INITIAL_TEX_LOAD_CNTL */
	{ 0xa9c7, 0x00000007 },	/* SP_LB_PARAM_LIMIT */
	{ 0xa9c8, 0xfcfcfcfc },	/* SP_REG_PROG_ID_0 */
	{ 0xa9c9, 0xfcfcfc00 },	/* SP_REG_PROG_ID_1 */
	{ 0xa9ca, 0xfcfcfcfc },	/* SP_REG_PROG_ID_2 */
	{ 0xa9cb, 0xfcfcfc00 },	/* SP_REG_PROG_ID_3 */
	{ 0xa9ae, 0x00000302 },	/* SP_PS_CNTL_1 */
	{ 0xa9c6, 0x00000002 },	/* SP_PS_WAVE_CNTL */
	{ 0x8005, 0x00000001 },	/* GRAS_CL_INTERP_CNTL */
	{ 0x8809, 0x00000401 },	/* RB_INTERP_CNTL */
	{ 0x880a, 0x00000000 },	/* RB_PS_INPUT_CNTL */
	{ 0x8810, 0x00000000 },	/* RB_PS_SAMPLEFREQ_CNTL */
	{ 0x8101, 0x00000000 },	/* GRAS_LRZ_PS_INPUT_CNTL */
	{ 0x8109, 0x00000000 },	/* GRAS_LRZ_PS_SAMPLEFREQ_CNTL */
	{ 0x9212, 0xfffffff0 },	/* VPC_VARYING_LM_TRANSFER_CNTL[0] */
	{ 0x9213, 0xffffffff },	/* VPC_VARYING_LM_TRANSFER_CNTL[1] */
	{ 0x9214, 0xffffffff },	/* VPC_VARYING_LM_TRANSFER_CNTL[2] */
	{ 0x9215, 0xffffffff },	/* VPC_VARYING_LM_TRANSFER_CNTL[3] */
	{ 0x9304, 0xff01ff04 },	/* VPC_PS_CNTL */
	{ 0xa98c, 0xfcfcfc00 },	/* SP_PS_OUTPUT_CNTL */
	{ 0xa98e, 0x00000004 },	/* SP_PS_OUTPUT[0] */
	{ 0xa98b, 0x0000000f },	/* SP_PS_OUTPUT_MASK */
	{ 0xaa02, 0x00000000 },	/* SP_PS_OUTPUT_CONST_CNTL */
	{ 0xaa03, 0x00000000 },	/* SP_PS_OUTPUT_CONST_MASK */
	{ 0x880b, 0x00000000 },	/* RB_PS_OUTPUT_CNTL */
	{ 0x880d, 0x0000000f },	/* RB_PS_OUTPUT_MASK */
	{ 0x8000, 0x00000381 },	/* GRAS_CL_CNTL */
	{ 0x8090, 0x00000000 },	/* GRAS_SU_CNTL */
	{ 0x9108, 0x00000003 },	/* VPC_RAST_CNTL */
	{ 0x9809, 0x00000003 },	/* PC_DGEN_RAST_CNTL */
	{ 0x9307, 0x00000003 },	/* VPC_PS_RAST_CNTL */
	{ 0x9107, 0x00000000 },	/* VPC_RAST_STREAM_CNTL */
	{ 0x9317, 0x00000000 },	/* VPC_RAST_STREAM_CNTL_V2 */
	{ 0x8801, 0x00000000 },	/* RB_RENDER_CNTL */
	{ 0x8116, 0x00000000 },	/* GRAS_SU_RENDER_CNTL */
	{ 0x980a, 0x00000000 },	/* PC_DGEN_SU_CONSERVATIVE_RAS_CNTL */
	{ 0x8099, 0x00000000 },	/* GRAS_SU_CONSERVATIVE_RAS_CNTL */
	{ 0x80d0, 0x00000000 },	/* GRAS_SC_VIEWPORT_SCISSOR[0].TL */
	{ 0x80d1, 0x7fff7fff },	/* GRAS_SC_VIEWPORT_SCISSOR[0].BR */
	{ 0x80b0, 0x00000000 },	/* GRAS_SC_SCREEN_SCISSOR[0].TL */
	{ 0x80b1, 0x7fff7fff },	/* GRAS_SC_SCREEN_SCISSOR[0].BR */
	{ 0x8004, 0x00000000 },	/* GRAS_CL_ARRAY_SIZE */
	{ 0xb300, 0x00000000 },	/* TPL1_RAS_MSAA_CNTL */
	{ 0x80a2, 0x00000000 },	/* GRAS_SC_RAS_MSAA_CNTL */
	{ 0x8802, 0x00000000 },	/* RB_RAS_MSAA_CNTL */
	{ 0xb301, 0x00000004 },	/* TPL1_DEST_MSAA_CNTL */
	{ 0x80a3, 0x00000004 },	/* GRAS_SC_DEST_MSAA_CNTL */
	{ 0x8803, 0x00000004 },	/* RB_DEST_MSAA_CNTL */
	{ 0xa98d, 0x00000001 },	/* SP_PS_MRT_CNTL */
	{ 0x880c, 0x00000001 },	/* RB_PS_MRT_CNTL */
	{ 0xa989, 0x00000000 },	/* SP_BLEND_CNTL */
	{ 0x8865, 0xffff0000 },	/* RB_BLEND_CNTL */
	{ 0x8870, 0x00000000 },	/* RB_DEPTH_PLANE_CNTL */
	{ 0x8871, 0x00000000 },	/* RB_DEPTH_CNTL */
	{ 0x8114, 0x00000000 },	/* GRAS_SU_DEPTH_CNTL */
	{ 0x8094, 0x00000000 },	/* GRAS_SU_DEPTH_PLANE_CNTL */
	{ 0x8880, 0x00000000 },	/* RB_STENCIL_CNTL */
	{ 0x8115, 0x00000000 },	/* GRAS_SU_STENCIL_CNTL */
	{ 0x8888, 0x00000000 },	/* RB_STENCIL_MASK */
	{ 0x8889, 0x00000000 },	/* RB_STENCIL_WRITE_MASK */
	{ 0x8887, 0x00000000 },	/* RB_STENCIL_REF_CNTL */
	{ 0xa996, 0x00000030 },	/* SP_PS_MRT[0] */
	{ 0x8820, 0x00000780 },	/* RB_MRT[0].CONTROL */
	{ 0x8821, 0x00000000 },	/* RB_MRT[0].BLEND_CONTROL */
	{ 0x8822, 0x00002030 },	/* RB_MRT[0].BUF_INFO */
	{ 0x8824, 0x00000000 },	/* RB_MRT[0].ARRAY_PITCH */
	{ 0x8827, 0x00000000 },	/* RB_MRT[0].BASE_GMEM */
	{ 0x880f, 0x00000000 },	/* RB_SRGB_CNTL */
	{ 0xa98a, 0x00000000 },	/* SP_SRGB_CNTL */
	{ 0x8100, 0x00000000 },	/* GRAS_LRZ_CNTL */
	{ 0x8898, 0x00000000 },	/* RB_LRZ_CNTL */
	{ 0x810b, 0x00000000 },	/* GRAS_LRZ_CNTL2 */
	{ 0x8113, 0x00000000 },	/* GRAS_LRZ_DEPTH_BUFFER_INFO */
	{ 0x88f4, 0x00000000 },	/* RB_VRS_CONFIG */
	{ 0xa9ad, 0x00000000 },	/* SP_VRS_CONFIG */
	{ 0x80f4, 0x00000000 },	/* GRAS_VRS_CONFIG */
	{ 0x8102, 0x00000030 },	/* GRAS_LRZ_MRT_BUFFER_INFO_0 */
	{ 0x80a0, 0x00000002 },	/* GRAS_SC_CNTL */
	{ 0x8891, 0x00000001 },	/* RB_SAMPLE_COUNTER_CNTL */
	{ 0x880e, 0x00000000 },	/* RB_DITHER_CNTL */
	{ 0xa9ac, 0x00000000 },	/* SP_DITHER_CNTL */
};

static const uint32_t shader_vs[] = {
	0x00000000, 0x00000000,                 /* nop */
	0x00000000, 0x03000000,                 /* end */
};
static const uint32_t shader_fs[] = {
	0x00002000, 0x47308b04,                 /* (rpt3)bary.f (ei)r1.x, (r)0, r0.x: varyings 0 to 3 into r1 */
	0x00000000, 0x00000500,                 /* (rpt5)nop */
	0x00000000, 0x03000000,                 /* end */
};

static struct gpu_block core_draw;

static void
ring_registers(const uint32_t (*list)[2], uint32_t count)
{
	for (uint32_t i = 0; i < count; i++) {
		ring_register(list[i][0], list[i][1]);
	}
}

static void
ring_event(uint32_t event)
{
	ring_command(CP_EVENT_WRITE, 1);
	ring(event);
}

/* A whole number as a 32-bit float's bits, without the floating point unit the kernel does not use. */
static uint32_t
float_bits(uint32_t n)
{
	uint32_t top = 31;

	if (n == 0) {
		return 0;
	}
	while (!(n >> top)) {
		top--;
	}
	return (127 + top) << 23 | ((top > 23 ? n >> (top - 23) : n << (23 - top)) & 0x7fffff);
}

/* A vertex: its position in pixels (z 0, w 1) and its colour (red, green, blue each 0 or 1, alpha 1). */
static void
draw_vertex(uint32_t *vertex, uint32_t x, uint32_t y, uint32_t rgb)
{
	vertex[0] = float_bits(x);
	vertex[1] = float_bits(y);
	vertex[2] = 0;
	vertex[3] = FLOAT_ONE;
	vertex[4] = rgb & 4 ? FLOAT_ONE : 0;
	vertex[5] = rgb & 2 ? FLOAT_ONE : 0;
	vertex[6] = rgb & 1 ? FLOAT_ONE : 0;
	vertex[7] = FLOAT_ONE;
}

/* The pixel at (x, y) of the picture, blue green red alpha. */
static const volatile uint8_t *
target_pixel(uint32_t x, uint32_t y)
{
	return (const volatile uint8_t *)(core_target.memory + (vm_offset_t)y * TARGET_ROW + 4 * x);
}

static bool
target_pixel_near(const char *where, uint32_t x, uint32_t y, uint8_t red, uint8_t green, uint8_t blue)
{
	const volatile uint8_t *pixel = target_pixel(x, y);
	bool near = pixel[0] + 12 >= blue && pixel[0] <= blue + 12 && pixel[1] + 12 >= green && pixel[1] <= green + 12 &&
	    pixel[2] + 12 >= red && pixel[2] <= red + 12;

	printf("adreno: %u: the pixel %s (%u, %u) is %02x %02x %02x %02x (blue green red alpha; about %02x %02x %02x ff "
	    "expected)%s\n", step, where, x, y, pixel[0], pixel[1], pixel[2], pixel[3], blue, green, red,
	    near ? "" : ": NOT WHAT IT SHOULD BE");
	return near;
}

static bool
step_triangle(void)
{
	volatile uint32_t *word = (volatile uint32_t *)(core_scratch.memory + SCRATCH_DRAW);
	uint32_t top_x, top_y, left_x, right_x, bottom_y, middle_x, middle_y;
	bool right;

	if (!cx_ready() || !core_runs || core_target.memory == 0) {
		return false;
	}
	announce("make memory for two shaders of ours and three vertices; have the 3D pipeline draw a triangle with them");
	if (!block_new(&core_space, &core_draw, CORE_DRAW_ADDRESS, 4096, PTE_CORE)) {
		return false;
	}
	/* tables that the SMMU has in use have grown: out to memory, and anything it may have kept of them forgotten */
	space_commit(&core_space);
	gpu_forget();
	memcpy((void *)(core_draw.memory + DRAW_VS), shader_vs, sizeof(shader_vs));
	memcpy((void *)(core_draw.memory + DRAW_FS), shader_fs, sizeof(shader_fs));
	top_x = TARGET_WIDTH / 2;
	top_y = TARGET_HEIGHT / 5;
	left_x = TARGET_WIDTH / 10;
	right_x = TARGET_WIDTH - TARGET_WIDTH / 10;
	bottom_y = TARGET_HEIGHT * 7 / 10;
	{
		uint32_t *vertices = (uint32_t *)(core_draw.memory + DRAW_VERTICES);

		draw_vertex(vertices, top_x, top_y, 4);                 /* red at the top */
		draw_vertex(vertices + 8, left_x, bottom_y, 2);         /* green at the bottom left */
		draw_vertex(vertices + 16, right_x, bottom_y, 1);      /* blue at the bottom right */
	}
	to_memory(core_draw.memory, core_draw.size);
	*word = 0;
	to_memory(core_scratch.memory + SCRATCH_DRAW, 4);

	/* the picture of step 22 painted over dark grey by the 2D engine, out of the colour cache */
	ring_register(RB_CCU_CNTL, 0);
	ring_register(RB_CCU_CACHE_CNTL, 0);
	ring_fill(0, TARGET_HEIGHT, 32, 32, 32);
	ring_event(EVENT_CCU_FLUSH_COLOR);
	ring_command(CP_WAIT_FOR_IDLE, 0);

	/* tu_init_hw: caches forgotten (the instruction cache too: the shaders are new), the static state */
	ring_event(EVENT_CCU_INVALIDATE_COLOR);
	ring_event(EVENT_CCU_INVALIDATE_DEPTH);
	ring_event(EVENT_LRZ_CACHE_INVALIDATE);
	ring_event(EVENT_CACHE_INVALIDATE);
	ring_command(CP_WAIT_FOR_IDLE, 0);
	ring_registers(draw_init, sizeof(draw_init) / sizeof(draw_init[0]));
	ring_command(CP_WAIT_FOR_IDLE, 0);      /* RB_CCU_CNTL takes effect after one */

	/* tu6_sysmem_render_begin: the whole picture, in memory */
	ring_registers(draw_pass, sizeof(draw_pass) / sizeof(draw_pass[0]));
	ring_register(GRAS_SC_WINDOW_SCISSOR_TL, 0);
	ring_register(GRAS_SC_WINDOW_SCISSOR_BR, (TARGET_WIDTH - 1) | (TARGET_HEIGHT - 1) << 16);
	ring_register(GRAS_A2D_SCISSOR_TL, 0);
	ring_register(GRAS_A2D_SCISSOR_BR, (TARGET_WIDTH - 1) | (TARGET_HEIGHT - 1) << 16);
	ring_command(CP_SET_MARKER, 1);
	ring(MARKER_DIRECT_RENDER);
	ring_event(EVENT_CCU_INVALIDATE_COLOR);
	ring_event(EVENT_CCU_INVALIDATE_DEPTH);
	ring_command(CP_SET_VISIBILITY_OVERRIDE, 1);
	ring(1);
	ring_command(CP_SET_MODE, 1);
	ring(0);

	/* the program, the vertices, the target */
	ring_registers(draw_program, sizeof(draw_program) / sizeof(draw_program[0]));
	ring_register(SP_VS_BASE, CORE_DRAW_ADDRESS + DRAW_VS);
	ring_register(SP_VS_BASE + 1, 0);
	ring_register(SP_PS_BASE, CORE_DRAW_ADDRESS + DRAW_FS);
	ring_register(SP_PS_BASE + 1, 0);
	ring_register(VFD_VERTEX_BUFFER0_BASE, CORE_DRAW_ADDRESS + DRAW_VERTICES);
	ring_register(VFD_VERTEX_BUFFER0_BASE + 1, 0);
	ring_register(VFD_VERTEX_BUFFER0_SIZE, 3 * 32);
	ring_register(RB_MRT0_PITCH, TARGET_ROW >> 6);
	ring_register(RB_MRT0_BASE, CORE_TARGET_ADDRESS);
	ring_register(RB_MRT0_BASE + 1, 0);

	ring_command(CP_DRAW_INDX_OFFSET, 3);
	ring(DRAW_TRIANGLES_AUTO);
	ring(1);                                /* one instance */
	ring(3);                                /* three vertices */

	ring_event(EVENT_CCU_FLUSH_COLOR);
	ring_command(CP_EVENT_WRITE, 4);
	ring(EVENT_CACHE_CLEAN | EVENT_WRITE_ENABLED);
	ring(CORE_SCRATCH_ADDRESS + SCRATCH_DRAW);
	ring(0);
	ring(0x0d0e0d0e);
	ring_command(CP_WAIT_FOR_IDLE, 0);
	if (!ring_run("draw a triangle")) {
		return false;
	}
	to_memory(core_scratch.memory + SCRATCH_DRAW, 4);
	printf("adreno: %u: the word it writes when its caches are in memory: %#x (told: 0xd0e0d0e)\n", step, *word);
	to_memory(core_target.memory, core_target.size);
	middle_x = (top_x + left_x + right_x) / 3;
	middle_y = (top_y + 2 * bottom_y) / 3;
	right = target_pixel_near("in a corner, outside the triangle", 2, 2, 32, 32, 32);
	right &= target_pixel_near("in the middle of the triangle (a third of each colour)", middle_x, middle_y, 85, 85, 85);
	right &= target_pixel_near("just under its top (red)", top_x, top_y + 4, 255, 0, 0);
	target_pixel_near("just inside its bottom left (green)", left_x + 8, bottom_y - 2, 0, 255, 0);
	target_pixel_near("just inside its bottom right (blue)", right_x - 8, bottom_y - 2, 0, 0, 255);
	MiniIOMobileFramebufferShow((const uint8_t *)core_target.memory, TARGET_WIDTH, TARGET_HEIGHT, TARGET_ROW);
	if (!right) {
		printf("adreno: %u: the picture is not what the 3D pipeline was told to draw (it is on the panel as it is)\n", step);
		return false;
	}
	printf("adreno: %u: A TRIANGLE DRAWN BY THE GPU'S 3D PIPELINE AND SHADERS OF OURS IS ON THE PANEL: red at the top, "
	    "green and blue below, the colours blended between\n", step);
	return true;
}

/* ---- the way back ------------------------------------------------------------------------------------- */

/*
 * Nothing of the GPU block may outlive the kernel that started it: the memory its SMMU context
 * points into is the next kernel's to use. In the order of Linux's a6xx_gmu_shutdown: the 3D
 * core given back, the GMU told to drop its votes ("slumber") and stopped, its RPMh channel put
 * to sleep; then the processor into reset and its stream sent nowhere.
 */
/*
 * The 3D core's own power switch is the GMU's to operate. Where the GMU is gone and has left it
 * on (it is in reset; it did not answer when told to slumber), the switch is turned off from
 * here (vendor's a6xx_gmu_suspend): a core that keeps its power while the rest of the block
 * loses it is found by the next start as the last one left it, in the middle of things.
 */
static void
gx_off(void)
{
	uint32_t gx = get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);

	if (gx & GDSC_POWER_ON) {
		put(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR, gx | GDSC_SW_COLLAPSE);
		wait_for(&gpucc, GPUCC_GX_GDSCR, GDSC_POWER_ON, 0, 100);
		get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	}
}

/* What step 4 does when it finds the GPU block running: see there. Nothing here has been set up by this kernel. */
static void
stale_stop(void)
{
	need(&gmu);
	need(&rscc);
#if 0 /* CM3/RSCC registers fault or hang on this boot (see step 6/7); only take down what answers */
	put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	if (rd(rscc.base + RSCC_SEQ_MEM_0_DRV0) == 0xeaaae5a0 && !(rd(rscc.base + RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP)) {
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 1);
		wait_for(&rscc, RSCC_RSC_STATUS0_DRV0, RSCC_ASLEEP, RSCC_ASLEEP, 100);
		get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
	}
#endif
	gx_off();
	if (smmu_layout()) {
		for (uint32_t match = 0; match < 3; match++) {
			put(&smmu, "smr", SMMU_SMR(match), 0);
			put(&smmu, "s2cr", SMMU_S2CR(match), SMMU_S2CR_FAULT);
			put(&smmu, "cb sctlr", (smmu_pages + match) * smmu_page + SMMU_CB_SCTLR, 0);
		}
	}
	put(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR, rd(gpucc.base + GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
	for (int i = 0; i < 1000 && cx_is_on(); i++) {
		sleep_us(100);
	}
	get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
	get(&gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
}

/*
 * The GPU block's bus interface is told to let what is under way finish and to start nothing
 * more (Linux's a6xx_bus_clear_pending_transactions). (Without it, a core whose SMMU context is
 * taken away under a draw leaves the SMMU waiting for good, and the CX half cannot be switched
 * off any more: only a restart of the phone gets the GPU back.)
 * `for_good`: the 3D core may be in the middle of a frame and nobody will tell it to stop (a
 * panic; a core that does not come to rest): its own side is halted too, and all of it stays
 * halted, so that nothing of it reaches memory after this, whatever becomes of its tables.
 * Otherwise the halt is lifted again at once, as Linux does: the GMU reaches its memory through
 * the same interface, and one that cannot read its messages does not answer "slumber".
 */
static void
core_bus_halt(bool for_good)
{
	if (for_good) {
		wr(gpu.base + RBBM_GBIF_HALT, 1);
		for (int i = 0; i < 100000 && !(rd(gpu.base + RBBM_GBIF_HALT_ACK) & 1); i++) {
		}
	}
	wr(gbif.base + GBIF_HALT, 1);
	for (int i = 0; i < 100000 && !(rd(gbif.base + GBIF_HALT_ACK) & 1); i++) {
	}
	wr(gbif.base + GBIF_HALT, 2);
	for (int i = 0; i < 100000 && !(rd(gbif.base + GBIF_HALT_ACK) & 2); i++) {
	}
	if (!for_good) {
		wr(gbif.base + GBIF_HALT, 0);
	}
}

static bool core_stuck;                 /* the 3D core has not finished what it was given, and is not waited for */

static void
gpu_block_stop(void)
{
	uint32_t slumber[3] = { 0, 0, 0 };
	bool power_off = false;

	step = 0;
	newest_step = ~0u;
	if (core_runs && core_is_on) {
		/* (what the core looks like when it is given back: a GMU that then does not answer may have its reasons here) */
		printf("adreno: %u: the 3D core before it is stopped: status %#x, interrupts %#x, ring read up to %u of %u; the GMU "
		    "sees it busy: %#x\n", step, rd(gpu.base + RBBM_STATUS), rd(gpu.base + RBBM_INT_0_STATUS),
		    rd(gpu.base + CP_RB_RPTR), ring_at, rd(gmu.base + GMU_AO_GPU_CX_BUSY_STATUS));
		core_bus_halt(core_stuck);
		printf("adreno: %u: the GPU block's bus has been halted%s (rbbm_gbif_halt_ack %#x, gbif halt_ack %#x)\n", step,
		    core_stuck ? ", the 3D core's side too, and stays so" : " and let go again", rd(gpu.base + RBBM_GBIF_HALT_ACK),
		    rd(gbif.base + GBIF_HALT_ACK));
	}
	if (core_is_on) {
		put(&gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, 1u << 31);
		core_is_on = false;
	}
	if (gmu_talks) {
		hfi_send("\"slumber\"", HFI_PREPARE_SLUMBER, slumber, 3);
		if (!wait_for(&gmu, GMU_AO_GPU_CX_BUSY_STATUS, 1u << 23, 0, 100)) {
			get(&gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
		}
		get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
		get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
		gmu_talks = false;
	}
	if (gmu_runs) {
		put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
		gmu_runs = false;
		gx_off();                               /* (a GMU that has slumbered has done it itself) */
	}
	if (tcm_retained) {             /* Linux leaves it on (a warm start next time); a run here starts cold */
		put(&cx_misc, "tcm_ret_cntl", CX_MISC_TCM_RET_CNTL, 0);
		tcm_retained = false;
	}
	if (zap_is_loaded) {
		/* the next kernel loads its own: see step_zap_load() */
		printf("adreno: %u: the zap shader: %s\n", step, zap_unload() ? "TrustZone has given it up" :
		    "TRUSTZONE DOES NOT GIVE IT UP; the next kernel will find it there");
		zap_is_loaded = false;
	}
	/* vendor's a6xx_rscc_sleep_sequence: the GMU's votes in RPMh are dropped, by the always-on sequencer */
	if (rsc_awake && rd(rscc.base + RSCC_SEQ_MEM_0_DRV0) == 0xeaaae5a0) {
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 1);
		if (!wait_for(&rscc, RSCC_RSC_STATUS0_DRV0, RSCC_ASLEEP, RSCC_ASLEEP, 100)) {
			printf("adreno: %u: the GMU's RPMh channel does not go to sleep\n", step);
		}
		get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
	}
	rsc_awake = false;
	if (gmu_space_is_on) {
		space_faulted(&gmu_space);
		space_off(&gmu_space, GMU_MATCH);
		gmu_space_is_on = false;
		power_off = true;
	}
	if (second_space_is_on) {
		space_faulted(&second_space);
		space_off(&second_space, SECOND_MATCH);
		second_space_is_on = false;
	}
	if (second_stream_is_on) {
		put(&smmu, "smr", SMMU_SMR(SECOND_MATCH), 0);
		put(&smmu, "s2cr", SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
		second_stream_is_on = false;
	}
	if (core_space_is_on) {
		space_faulted(&core_space);
		space_off(&core_space, CORE_MATCH);
		core_space_is_on = core_runs = false;
	}
	/*
	 * And the CX half off again, as it was when the phone started: the GMU with all it remembers
	 * and the SMMU lose their power, and the next time starts from nothing (vendor's
	 * a6xx_gmu_suspend). The switch takes votes; ours is all this withdraws.
	 */
	if (power_off && gpucc_answers()) {
		put(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR, rd(gpucc.base + GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && cx_is_on(); i++) {
			sleep_us(100);
		}
		get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
		get(&gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
		cx_off = !cx_is_on();
	}
	/*
	 * Our rail votes are withdrawn when the block is stopped (a cool phone for the next run;
	 * the kept GPU returns before this). RPMh keeps other clients' votes; the next run votes again.
	 */
	{
		static const char *const names[] = { "gfx.lvl", "cx.lvl", "mx.lvl" };
		static const uint32_t levels[] = { 0, 0, 0 };

		rpmh_rail_votes(3, names, levels);
	}
}

/*
 * The same when there is no time for asking: the kernel is on its way back to the loader (the
 * end of a run, a panic). Only the two writes that keep the GMU out of memory that is no longer
 * its to use.
 */
void
hakios_adreno_quiesce(void)
{
	if (cx_off) {
		return;
	}
	if (gmu_runs) {
		wr(gmu.base + GMU_CM3_SYSRESET, 1);
		gmu_runs = false;
	}
	if (core_runs) {
		core_bus_halt(true);
		core_runs = false;
	}
	if (gmu_space_is_on) {
		wr(smmu.base + smmu_context(&gmu_space) + SMMU_CB_SCTLR, 0);
		gmu_space_is_on = false;
	}
	if (core_space_is_on) {
		wr(smmu.base + smmu_context(&core_space) + SMMU_CB_SCTLR, 0);
		core_space_is_on = false;
	}
	if (second_space_is_on) {
		wr(smmu.base + smmu_context(&second_space) + SMMU_CB_SCTLR, 0);
		second_space_is_on = false;
	}
}

/* ---- the GPU kept on, for the system to draw with --------------------------------------------------- */

/*
 * With boot-arg adreno_keep=1 the steps are not undone: the GPU block stays as step 21 leaves it,
 * the 3D core powered and taking commands, and the service HakiosGPU (drivers/gpu/hakios.gpu.cpp)
 * hands it to programs through the interface of Linux's msm driver, which is what Mesa's
 * freedreno speaks. That file keeps the buffers and the clients; what is the GPU's is here:
 * addresses in the 3D core's SMMU context, the ring, and the word by which the core says how
 * far it has got (a "fence": a submission's number, written by the core when it is through
 * with it). The caller holds one lock around all of these.
 */
#define GPU_CHIP_ID             0x43051401ull   /* dt: qcom,chipid (Adreno 750; was the A642L's 0x06030500) */
#define GPU_ADDRESSES_START     0x20000000ull   /* above everything the steps use; below 4 GB, as Linux keeps them */
#define GPU_ADDRESSES_SIZE      0xe0000000ull
#define GPU_HIGHEST_BANK_BIT    16              /* Linux's a6xx_calc_ubwc_config for the A740 family; Mesa's FD750 the same (was the A642L's 14) */
#define GPU_UBWC_SWIZZLE        6               /* levels 2 and 3 of the swizzle on, the mode 0 */
#define GPU_FENCE_AT            0x40            /* in the scratch page */
#define GPU_PROGRESS_AT         0x80            /* ... the command processor's last marker (ring_progress), a line of its own */
#define GPU_TIMES_AT            0x400           /* ... and when the core began and ended each of its last submissions */
#define GPU_TIMES               64
#define CP_ALWAYS_ON_COUNTER    0x0980          /* ticks of the 19.2 MHz crystal, 64 bits: for the core to read itself */
#define CP_REG_TO_MEM           0x3e
#define CP_SCRATCH_REG2         0x0885
#define CP_IB1_BASE             GPU_WORD(0x0928)
#define CP_IB1_REM_SIZE         GPU_WORD(0x092a)
#define CP_IB2_BASE             GPU_WORD(0x092b)
#define CP_IB2_REM_SIZE         GPU_WORD(0x092d)
#define CP_INDIRECT_BUFFER      0x3f
#define EVENT_INVALIDATE_DEPTH  0x18
#define EVENT_INVALIDATE_COLOR  0x19
#define EVENT_CACHE_CLEAN       0x31

static bool gpu_kept;
static uint32_t gpu_fence;              /* the number of the last submission */
static uint32_t gpu_timed;              /* ... of the last whose times have been added up */
static uint64_t gpu_ticks;              /* how long the core has worked on the submissions added up */
static uint32_t gpu_timed_count;
static uint32_t gpu_timed_by[7];        /* ... how many of them under 0.1, 0.25, 0.5, 1, 2, 4 ms, and longer */
static uint32_t gpu_exact = 1;          /* boot-arg gpu_exact=0: the core does not wait to be idle before it notes the time */
static uint32_t gpu_chicken;            /* boot-arg gpu_chicken=MASK: the A750 draw's turnip magic to write (hakios-metal's
                                        * render::Options::chickenMask): bit 0 SP_UNKNOWN_AE08 0x00400000, bit 1 RB_UNKNOWN_8E09 7,
                                        * bit 2 VFD_ADD_OFFSET 3. From the reference's gpu_chicken table, shennong_adreno.c
                                        * gpu_turnip[]; 0 (none) unless asked, for the bisect on the phone. */
uint32_t gpu_log;                       /* boot-arg gpu_log=1: a line for every submission and the time the core spent on it */
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
static struct {
	uint64_t start, size;
} gpu_free[1024];                       /* the addresses not in use, in order */
static unsigned gpu_free_count;

extern void HakiosGPUStart(void);
extern void HakiosGPUStop(void);       /* takes the clients' lock, then calls hakios_gpu_stop() */
static void gpu_block_stop(void);

/*
 * a6xx_set_ubwc_config for an A750 (highest bank bit 16, so 3 above 13; the swizzle's levels 2 and 3 on;
 * AMSBC, the RGB565 predictor, UAV flag prefetch invalidation 2 and the macrotile mode of the A740
 * family): written before the first client, since Mesa lays its compressed pictures out by the same
 * numbers, which are answered to it as parameters (hakios_gpu_parameter()).
 */
#define RBBM_NC_MODE_CNTL       GPU_WORD(0x0534)
#define UCHE_MODE_CNTL          GPU_WORD(0x0e01)
#define GRAS_NC_MODE_CNTL       GPU_WORD(0x8602)
#define RB_NC_MODE_CNTL         GPU_WORD(0x8e08)
#define SP_NC_MODE_CNTL         GPU_WORD(0xae02)
#define TPL1_NC_MODE_CNTL       GPU_WORD(0xb604)

static void
gpu_ubwc(void)
{
	uint32_t hbb = GPU_HIGHEST_BANK_BIT - 13, hbb_hi = hbb >> 2, hbb_lo = hbb & 3;
	uint32_t mode = GPU_UBWC_SWIZZLE & 1, level2_off = !(GPU_UBWC_SWIZZLE & 2);

	put(&gpu, "rb_nc_mode_cntl", RB_NC_MODE_CNTL, level2_off << 12 | 1u << 11 | hbb_hi << 10 | 1u << 4 | hbb_lo << 1 | mode);
	put(&gpu, "tpl1_nc_mode_cntl", TPL1_NC_MODE_CNTL, level2_off << 6 | hbb_hi << 4 | hbb_lo << 1 | mode);
	put(&gpu, "sp_nc_mode_cntl", SP_NC_MODE_CNTL, level2_off << 12 | hbb_hi << 10 | 2u << 4 | hbb_lo << 1 | mode);
	put(&gpu, "gras_nc_mode_cntl", GRAS_NC_MODE_CNTL, hbb_lo << 5);
	put(&gpu, "uche_mode_cntl", UCHE_MODE_CNTL, hbb_lo << 21);
	put(&gpu, "rbbm_nc_mode_cntl", RBBM_NC_MODE_CNTL, 1);
}

/*
 * A run that ends in order -- its time is up, the host asks for the end, five fingers on the
 * screen, a halt: whoever is about to call loader_return() for one of these calls
 * hakios_adreno_stop() first, from a thread that may wait -- gives the GPU back as the steps'
 * own ending does, and the next kernel finds the GPU block as the phone's start leaves it. A
 * panic cannot: it leaves the GPU block running but quiet (hakios_adreno_quiesce()), and the
 * next kernel's step 4 takes it down (stale_stop()). Boot-arg adreno_dirty=1 makes every ending
 * a panic's in this respect, to see that work.
 */
void
hakios_gpu_stop(void)
{
	if (gpu_kept) {
		uint32_t waited = 0;

		gpu_kept = false;                       /* (nothing more is taken) */
		quiet = false;
		/*
		 * What the core has been given, it finishes first: told to slumber in the middle of a
		 * frame, the GMU may not answer. Half a second at the most; then its bus is halted
		 * for good, and its power switched off from here.
		 */
		while (!hakios_gpu_done(gpu_fence) && waited < 5000) {
			sleep_us(100);
			waited++;
		}
		core_stuck = !hakios_gpu_done(gpu_fence);
		printf("adreno: the run is about to end: the GPU is given back (%s after %u us)\n",
		    core_stuck ? "STILL AT WORK" : "it had finished what it was given", 100 * waited);
		gpu_block_stop();
	}
}

void
hakios_adreno_stop(void)
{
	uint32_t dirty = 0;

	if (gpu_kept && !(PE_parse_boot_argn("adreno_dirty", &dirty, sizeof(dirty)) && dirty)) {
		HakiosGPUStop();
	}
}

bool
hakios_gpu_ready(void)
{
	return gpu_kept;
}

/* The answers to msm's GET_PARAM (Linux's adreno_get_param for this GPU; the numbers are msm_drm.h's). */
bool
hakios_gpu_parameter(uint32_t which, uint64_t *value)
{
	switch (which) {
	case 0x01:                              /* GPU_ID: none, the chip ID says it */
	case 0x06:                              /* GMEM_BASE */
	case 0x08:                              /* PP_PGTABLE */
	case 0x09:                              /* FAULTS */
	case 0x0a:                              /* SUSPENDS */
	case 0x11:                              /* RAYTRACING */
		*value = 0;
		return true;
	case 0x02:                              /* GMEM_SIZE */
		*value = 512 * 1024;
		return true;
	case 0x03:                              /* CHIP_ID, with the speed bin above it */
		*value = GPU_CHIP_ID | (uint64_t)speed_bin << 32;
		return true;
	case 0x04:                              /* MAX_FREQ */
		*value = core_khz * 1000ull;
		return true;
	case 0x05:                              /* TIMESTAMP */
		*value = mach_absolute_time();
		return true;
	case 0x07:                              /* PRIORITIES */
		*value = 1;
		return true;
	case 0x10:                              /* HIGHEST_BANK_BIT */
		*value = GPU_HIGHEST_BANK_BIT;
		return true;
	case 0x12:                              /* UBWC_SWIZZLE */
		*value = 6;
		return true;
	case 0x13:                              /* MACROTILE_MODE */
		*value = 1;
		return true;
	case 0x20:                              /* not msm's: the A750 draw's turnip magic to apply (boot-arg gpu_chicken) */
		*value = gpu_chicken;
		return true;
	default:                                /* among them VA_START, VA_SIZE: addresses are ours to give */
		return false;
	}
}

/* Addresses for a buffer of so many bytes; 0: none left. */
uint64_t
hakios_gpu_address(uint64_t size)
{
	size = (size + 0xffff) & ~0xffffull;
	for (unsigned i = 0; i < gpu_free_count; i++) {
		if (gpu_free[i].size >= size) {
			uint64_t address = gpu_free[i].start;

			gpu_free[i].start += size;
			gpu_free[i].size -= size;
			if (gpu_free[i].size == 0) {
				memmove(&gpu_free[i], &gpu_free[i + 1], (--gpu_free_count - i) * sizeof(gpu_free[0]));
			}
			return address;
		}
	}
	return 0;
}

void
hakios_gpu_address_free(uint64_t address, uint64_t size)
{
	unsigned at;

	size = (size + 0xffff) & ~0xffffull;
	for (at = 0; at < gpu_free_count && gpu_free[at].start < address; at++) {
	}
	/* a range that overlaps one that is free already was given back twice: leave the list as it is, instead of merging it into nonsense */
	if ((at > 0 && gpu_free[at - 1].start + gpu_free[at - 1].size > address) ||
	    (at < gpu_free_count && address + size > gpu_free[at].start)) {
		printf("adreno: the addresses %#llx (%#llx bytes) are free already: not given back again\n", address, size);
		return;
	}
	if (at > 0 && gpu_free[at - 1].start + gpu_free[at - 1].size == address) {
		gpu_free[at - 1].size += size;
		if (at < gpu_free_count && address + size == gpu_free[at].start) {
			gpu_free[at - 1].size += gpu_free[at].size;
			memmove(&gpu_free[at], &gpu_free[at + 1], (--gpu_free_count - at) * sizeof(gpu_free[0]));
		}
	} else if (at < gpu_free_count && address + size == gpu_free[at].start) {
		gpu_free[at].start = address;
		gpu_free[at].size += size;
	} else if (gpu_free_count < sizeof(gpu_free) / sizeof(gpu_free[0])) {
		memmove(&gpu_free[at + 1], &gpu_free[at], (gpu_free_count++ - at) * sizeof(gpu_free[0]));
		gpu_free[at].start = address;
		gpu_free[at].size = size;
	}                                       /* (or else these addresses are lost) */
}

/* The SMMU told to forget what it knows of the 3D core's context: an address seen unmapped may be
 * remembered otherwise, and a repeated map/unmap would then hit stale translations. */
static void
gpu_forget(void)
{
	uint32_t context = smmu_context(&core_space);

	wr(smmu.base + context + SMMU_CB_TLBIASID, core_space.context);
	wr(smmu.base + context + SMMU_CB_TLBSYNC, 1);
	for (int i = 0; i < 1000 && (rd(smmu.base + context + SMMU_CB_TLBSTATUS) & 1); i++) {
	}
}

/* One 4K page of ours at an address of the 3D core's; after the last of a buffer's, hakios_gpu_mapped(). */
bool
hakios_gpu_map(uint64_t address, uint64_t phys, bool read_only)
{
	return space_map(&core_space, address, phys, PTE_CORE | (read_only ? PTE_READ_ONLY : 0));
}

void
hakios_gpu_mapped(void)
{
	space_commit(&core_space);
	gpu_forget();                         /* (step 22 had to: an address seen unmapped may be remembered so) */
}

void
hakios_gpu_unmap(uint64_t address, uint64_t size)
{
	for (uint64_t offset = 0; offset < size; offset += 4096) {
		space_map(&core_space, address + offset, 0, 0);
	}
	space_commit(&core_space);
	gpu_forget();
}

/* Memory that the 3D core and a program see without this processor's cache in between: out of that cache. */
void
hakios_gpu_to_memory(void *start, uint64_t size)
{
	to_memory((vm_offset_t)start, size);
}

/* How far the 3D core has got. */
bool
hakios_gpu_done(uint32_t fence)
{
	volatile uint32_t *word = (volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT);

	to_memory((vm_offset_t)word, 4);
	return (int32_t)(*word - fence) >= 0;
}

uint32_t
hakios_gpu_last(void)
{
	return gpu_fence;
}

/* The core is to write down what time it is: at one end of submission `fence`. */
static void
ring_time(uint32_t fence, uint32_t end)
{
	ring_command(CP_REG_TO_MEM, 3);
	ring(CP_ALWAYS_ON_COUNTER | 2u << 18 | 1u << 30);       /* two words, a 64-bit register */
	ring(CORE_SCRATCH_ADDRESS + GPU_TIMES_AT + 16 * (fence % GPU_TIMES) + 8 * end);
	ring(0);
}

/*
 * The command processor is to write down how far it has got: a plain memory write, no cache
 * flush, so it lands even when the pipeline behind it is stuck (the reference driver's
 * gpu_progress, shennong_adreno.c, does the same). WHERE: 1 the command buffers about to run,
 * 2 all of them run, 3 the pipeline idle. The word is fence << 8 | where, and a hung run's
 * report prints it.
 */
static void
ring_progress(uint32_t fence, uint32_t where)
{
	ring_command(CP_MEM_WRITE, 3);
	ring(CORE_SCRATCH_ADDRESS + GPU_PROGRESS_AT);
	ring(0);
	ring(fence << 8 | where);
}

/* Add up the times of the submissions the core has finished since this was last done. */
static uint64_t dcvs_ticks;                /* the core's work since the last DCVS tick (gpu_times) */
static void
gpu_times(void)
{
	volatile uint64_t *times = (volatile uint64_t *)(core_scratch.memory + GPU_TIMES_AT);
	uint32_t done;

	to_memory(core_scratch.memory, 4096);
	done = *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT);
	if (done - gpu_timed > GPU_TIMES) {
		gpu_timed = done - GPU_TIMES;           /* (the older ones have been written over) */
	}
	while (gpu_timed != done) {
		uint32_t slot = ++gpu_timed % GPU_TIMES;

		if (gpu_timed != 0 && times[2 * slot + 1] > times[2 * slot]) {
			static const uint32_t under[6] = { 1920, 4800, 9600, 19200, 38400, 76800 };     /* (19.2 ticks a microsecond) */
			uint64_t ticks = times[2 * slot + 1] - times[2 * slot];
			unsigned by = 0;

			if (gpu_log) {
				/* "tl: q FENCE took US": what the core spent on that submission (drivers/gpu/hakios.gpu.cpp: tl: Q) */
				hakios_tl("tl: q %u took %llu\n", gpu_timed, ticks * 10 / 192);
			}

			while (by < 6 && ticks >= under[by]) {
				by++;
			}
			gpu_timed_by[by]++;
			gpu_ticks += ticks;
			dcvs_ticks += ticks;
			gpu_timed_count++;
		}
	}
}

/*
 * How long the 3D core has worked since this was last asked, on how many submissions, and how
 * many of those took it under 0.1, 0.25, 0.5, 1, 2, 4 milliseconds and longer.
 */
void
hakios_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	gpu_times();
	*microseconds = gpu_ticks * 10 / 192;
	*submissions = gpu_timed_count;
	memcpy(by, gpu_timed_by, sizeof(gpu_timed_by));
	bzero(gpu_timed_by, sizeof(gpu_timed_by));
	gpu_ticks = 0;
	gpu_timed_count = 0;
}

/* ---- DCVS: the speed follows the load; the thermal ceiling; the counters; recovery; a hang's dump ---- */

/*
 * Boot-arg gpu_dcvs=1 (the reference's sgpu_dcvs): the 3D core's speed follows its load, as msm's
 * devfreq does, from 231 MHz up to the most it may have. One tick every 50 ms (hakios_gpu_dcvs,
 * from the service's five-second line, under the GPU's lock): how much of the window the core was
 * at work (its submissions' start-to-end times, gpu_times). Over 80% two speeds up, at once; under
 * 45% two windows running, one down. The GMU is told by the vote it was given at the start (HFI
 * GX_BW_PERF_VOTE, a6xx_hfi_set_freq). A fixed adreno_speed is for measuring and stays as asked.
 */
static uint32_t dcvs_on, dcvs_max, dcvs_low;
static uint64_t dcvs_window_start;
static uint64_t dcvs_time_at[GPU_SPEEDS];      /* mach_absolute_time spent at each speed, for the report */
static uint64_t dcvs_last_report, dcvs_since;
static uint32_t dcvs_changes, dcvs_failures;
static uint32_t gpu_touch;                     /* the thermal agent's: a finger on the glass (hakios_gpu_touch) */

static bool dcvs_vote(uint32_t index);         /* the GMU told the speed wanted (quietly) */

/*
 * The thermal service's ceiling (bsd/dev/shennong_thermal.c in the reference; here the thermal
 * agent's): the highest speed DCVS may pick, in kHz; 0 none. Set from the service's thread, carried
 * out by the next DCVS window (under the GPU's lock).
 */
static uint32_t dcvs_thermal_cap_khz;

void
hakios_gpu_thermal_cap(uint32_t cap_khz)
{
	dcvs_thermal_cap_khz = cap_khz;
}

/* The thermal agent says a finger is on the glass (the reference's shennong_touch_boosted, in its
 * thermal file; here a hook, since that file is another's). */
void
hakios_gpu_touch(uint32_t down)
{
	gpu_touch = down;
}

/* for the thermal service's table: the speed of index i (kHz, 0 past the end). */
uint32_t
hakios_gpu_speed_at(uint32_t index)
{
	return index < GPU_SPEEDS ? gpu_speeds[index].khz : 0;
}

/* The speed wanted, in kHz: voted for (the highest at or under it: a ceiling is never crossed), and
 * what the vote came to. */
uint32_t
hakios_gpu_speed_khz(uint32_t khz)
{
	uint32_t at = 1;

	while (at + 1 < GPU_SPEEDS && gpu_speeds[at + 1].khz <= khz) {
		at++;
	}
	if (dcvs_vote(at)) {
		return gpu_speeds[at].khz;
	}
	return gpu_speeds[speed_index].khz;
}

/* The speed now. */
void
hakios_gpu_speed_now(uint32_t *khz)
{
	*khz = gpu_speeds[speed_index].khz;
}

static bool
dcvs_vote(uint32_t index)
{
	uint32_t vote[4] = { 0, 1, index, 0 };
	bool ok;

	hfi_quiet = true;
	ok = hfi_send("a speed", HFI_GX_BW_PERF_VOTE, vote, 4);
	hfi_quiet = false;
	if (ok) {
		speed_index = index;
		dcvs_changes++;
	} else {
		dcvs_failures++;
	}
	return ok;
}

/*
 * How warm it is, for the 5 s line: the SoC's sensors (dt: tsens0 at 0xc228000, tsens2 at
 * 0xc22a000, qcom,tsens-v2; Linux's tsens-v2.c) each keep their last reading in a status word,
 * the low 12 bits signed in tenths of a degree, bit 21 when there is one. Read only. GPU: tsens2
 * sensors 1-8 (gpuss-0..7); the big CPUs: tsens0 sensors 5-10 (cpu-2-*). The hottest of each;
 * -273 when none answers.
 */
static struct block tsens0 = { "tsens0", 0x0c228000, 0x1000 };
#define SN_TSENS_STATUS(sensor) (0xa0 + 4 * (sensor))
#define SN_TSENS_VALID          (1u << 21)

static int32_t
tsens_hottest(struct block *b, unsigned first, unsigned last)
{
	int32_t best = -2730;

	need(b);
	for (unsigned s = first; s <= last; s++) {
		for (unsigned again = 0; again < 4; again++) {
			uint32_t status = rd(b->base + SN_TSENS_STATUS(s));

			if (status & SN_TSENS_VALID) {
				int32_t t = (int32_t)(status << 20) >> 20;
				if (t > best) {
					best = t;
				}
				break;
			}
		}
	}
	return best;
}

/*
 * The A750's own performance counters, read beside the 5 s DCVS line (boot-arg sgpu_counters=1,
 * the reference's name): what a frame's time goes on, as Qualcomm's profiler and Mesa's
 * fd7_perfcntr.c derive it. Each counter is chosen once by its group's select register (the
 * shader and texture groups' through the BR pipe's aperture, CP_APERTURE_CNTL_HOST, as KGSL
 * writes them) and read as a 64-bit RBBM_PERFCTR pair; the line gives what each counted in the
 * 5 s, against the cycles the GPU was busy (RBBM_STATUS_MASKED). Countables: Mesa's
 * a7xx_perfcntrs.xml; registers: a6xx.xml's A7XX variants.
 */
#define PC_APERTURE             GPU_WORD(0x0a00)
#define PC_CNTL                 GPU_WORD(0x0500)
static const struct sgpu_counter {
	const char *name;
	uint16_t sel, ctr;              /* the select register and the counter's low word, in words */
	uint8_t countable, br;
} sgpu_counters[] = {
	{ "busy", 0x0507, 0x031c, 6, 0 },               /* RBBM 0: STATUS_MASKED */
	{ "cp", 0x08d1, 0x0302, 2, 0 },                 /* CP 1: BUSY_CYCLES (CP 0 is KGSL's) */
	{ "sp", 0xae80, 0x03a6, 0, 1 },                 /* SP 0: BUSY_CYCLES */
	{ "alu", 0xae81, 0x03a8, 1, 1 },                /* SP 1: ALU_WORKING_CYCLES */
	{ "sp-stall-tp", 0xae82, 0x03aa, 4, 1 },        /* SP 2: STALL_CYCLES_TP */
	{ "sp-noexec", 0xae83, 0x03ac, 7, 1 },          /* SP 3: NON_EXECUTION_CYCLES */
	{ "sp-stall-rb", 0xae84, 0x03ae, 6, 1 },        /* SP 4: STALL_CYCLES_RB */
	{ "waves", 0xae85, 0x03b0, 9, 1 },              /* SP 5: WAVE_CONTEXT_CYCLES */
	{ "icl1-miss", 0xae86, 0x03b2, 52, 1 },         /* SP 6: ICL1_MISSES */
	{ "fs-full", 0xae87, 0x03b4, 40, 1 },           /* SP 7: FS_STAGE_FULL_ALU_INSTRUCTIONS */
	{ "fs-half", 0xae88, 0x03b6, 41, 1 },           /* SP 8: FS_STAGE_HALF_ALU_INSTRUCTIONS */
	{ "pixels", 0xae89, 0x03b8, 101, 1 },           /* SP 9: PIXELS */
	{ "eu-fs", 0xae8a, 0x03ba, 74, 1 },             /* SP 10: ANY_EU_WORKING_FS_STAGE */
	{ "tp", 0xb610, 0x038e, 0, 1 },                 /* TP 0: BUSY_CYCLES */
	{ "tp-l1-req", 0xb611, 0x0390, 6, 1 },          /* TP 1: L1_CACHELINE_REQUESTS */
	{ "tp-l1-miss", 0xb612, 0x0392, 7, 1 },         /* TP 2: L1_CACHELINE_MISSES */
	{ "rb", 0x8e10, 0x03d6, 0, 0 },                 /* RB 0: BUSY_CYCLES */
	{ "rb-starve-sp", 0x8e11, 0x03d8, 5, 0 },       /* RB 1: STARVE_CYCLES_SP */
	{ "rb-stall-ccu", 0x8e12, 0x03da, 44, 0 },      /* RB 2: STALL_CYCLES_CCU */
	{ "rb-stall-hlsq", 0x8e13, 0x03dc, 1, 0 },      /* RB 3: STALL_CYCLES_HLSQ */
	{ "ccu", 0x8e18, 0x035c, 0, 0 },                /* CCU 0: BUSY_CYCLES */
	{ "ccu-blocks", 0x8e19, 0x035e, 4, 0 },         /* CCU 1: COLOR_BLOCKS */
	{ "ccu-partial", 0x8e1a, 0x0360, 7, 0 },        /* CCU 2: PARTIAL_BLOCK_READ */
	{ "ccu-gmem-rd", 0x8e1b, 0x0362, 8, 0 },        /* CCU 3: GMEM_READ */
	{ "ccu-gmem-wr", 0x8e1c, 0x0364, 9, 0 },        /* CCU 4: GMEM_WRITE */
	{ "rb-fifo0-full", 0x8e14, 0x03de, 2, 0 },      /* RB 4: STALL_CYCLES_FIFO0_FULL */
	{ "uche-stall", 0x0e1c, 0x0376, 1, 0 },         /* UCHE 0: STALL_CYCLES_ARBITER */
	{ "rd-ch0", 0x0e1d, 0x0378, 27, 0 },            /* UCHE 1: VBIF_READ_BEATS_CH0 */
	{ "rd-ch1", 0x0e1e, 0x037a, 28, 0 },            /* UCHE 2: VBIF_READ_BEATS_CH1 */
	{ "wr-ch0", 0x0e1f, 0x037c, 52, 0 },            /* UCHE 3: VBIF_WRITE_BEATS_CH0 */
	{ "wr-ch1", 0x0e20, 0x037e, 53, 0 },            /* UCHE 4: VBIF_WRITE_BEATS_CH1 */
};
#define SGPU_COUNTERS (sizeof(sgpu_counters) / sizeof(sgpu_counters[0]))
static uint32_t sgpu_counters_on;
static uint64_t sgpu_counter_last[SGPU_COUNTERS];

static uint64_t
sgpu_counter_read(const struct sgpu_counter *c)
{
	uint32_t hi, lo, again;

	do {
		hi = rd(gpu.base + GPU_WORD(c->ctr + 1));
		lo = rd(gpu.base + GPU_WORD(c->ctr));
		again = rd(gpu.base + GPU_WORD(c->ctr + 1));
	} while (again != hi);
	return (uint64_t)hi << 32 | lo;
}

static void
sgpu_counters_select(void)
{
	wr(gpu.base + PC_CNTL, 1);
	for (uint32_t i = 0; i < SGPU_COUNTERS; i++) {
		const struct sgpu_counter *c = &sgpu_counters[i];

		wr(gpu.base + PC_APERTURE, c->br ? 1u << 12 : 0u);     /* PIPE_BR */
		wr(gpu.base + GPU_WORD(c->sel), c->countable);
		wr(gpu.base + PC_APERTURE, 0);
		sgpu_counter_last[i] = sgpu_counter_read(c);
	}
}

static void
sgpu_counters_report(void)
{
	char line[900];
	size_t used = 0;
	uint64_t d[SGPU_COUNTERS];

	if (!sgpu_counters_on) {
		return;
	}
	for (uint32_t i = 0; i < SGPU_COUNTERS; i++) {
		uint64_t now = sgpu_counter_read(&sgpu_counters[i]);

		d[i] = now >= sgpu_counter_last[i] ? now - sgpu_counter_last[i] : 0;
		sgpu_counter_last[i] = now;
	}
	/* (each against the busy cycles, in hundredths; the beats of 32 bytes as MB/s over the 5 s) */
	used += (size_t)snprintf(line + used, sizeof(line) - used, "busy %llu Mcycles;", (unsigned long long)(d[0] / 1000000));
	for (uint32_t i = 1; i < SGPU_COUNTERS && used + 40 < sizeof(line); i++) {
		if (i == 13 || i == 22) {   /* (in three lines: one too long is cut by the console) */
			printf("adreno: counters per busy cycle, the last 5 s: %s\n", line);
			used = (size_t)snprintf(line, sizeof(line), "(more)");
		}
		if (sgpu_counters[i].ctr >= 0x0378 && sgpu_counters[i].ctr <= 0x037e) {
			used += (size_t)snprintf(line + used, sizeof(line) - used, " %s %llu MB/s", sgpu_counters[i].name,
			    (unsigned long long)(d[i] * 32 / 5 / 1000000));
		} else {
			used += (size_t)snprintf(line + used, sizeof(line) - used, " %s %llu.%02llu", sgpu_counters[i].name,
			    (unsigned long long)(d[0] ? d[i] / d[0] : 0), (unsigned long long)(d[0] ? d[i] * 100 / d[0] % 100 : 0));
		}
	}
	printf("adreno: counters per busy cycle, the last 5 s: %s\n", line);
}

/* One DCVS tick: called from the service's five-second line, with the GPU's lock held. */
void
hakios_gpu_dcvs(void)
{
	uint64_t now = mach_absolute_time(), window_ns, busy_us, period;
	uint32_t busy, want, top;

	if (!dcvs_on || !gpu_kept) {
		return;
	}
	if (dcvs_window_start == 0) {
		dcvs_window_start = dcvs_last_report = dcvs_since = now;
		dcvs_max = speed_index;
		{
			uint32_t on = 0;

			if (PE_parse_boot_argn("sgpu_counters", &on, sizeof(on)) && on) {
				sgpu_counters_select();
				sgpu_counters_on = 1;
				printf("adreno: %u performance counters chosen (sgpu_counters=1)\n", (unsigned)SGPU_COUNTERS);
			}
		}
		return;
	}
	gpu_times();
	absolutetime_to_nanoseconds(now - dcvs_window_start, &window_ns);
	if (window_ns < 50 * NSEC_PER_MSEC) {
		return;
	}
	busy_us = dcvs_ticks * 10 / 192;
	dcvs_ticks = 0;
	busy = (uint32_t)(window_ns ? busy_us * 1000 * 100 / window_ns : 0);
	dcvs_time_at[speed_index] += now - dcvs_window_start;
	dcvs_window_start = now;
	want = speed_index;
	top = dcvs_max;
	if (dcvs_thermal_cap_khz != 0) {
		while (top > 1 && gpu_speeds[top].khz > dcvs_thermal_cap_khz) {
			top--;
		}
	}
	if (gpu_touch != 0) {
		want = top;                     /* a finger on the glass: the ceiling at once */
		dcvs_low = 0;
	} else if (busy > 80) {
		want = speed_index + 2 > top ? top : speed_index + 2;
		dcvs_low = 0;
	} else if (busy < 45) {
		if (++dcvs_low >= 2 && speed_index > 1) {
			want = speed_index - 1;
			dcvs_low = 0;
		}
	} else {
		dcvs_low = 0;
	}
	if (want > top) {
		want = top;                     /* the thermal ceiling came down: at once */
	}
	if (want != speed_index && dcvs_failures < 8) {
		(void)dcvs_vote(want);
	}
	/* every 5 s: how the time went by speed */
	nanoseconds_to_absolutetime(5 * NSEC_PER_SEC, &period);
	if (now - dcvs_last_report >= period) {
		char line[512];
		size_t used = 0;
		uint64_t all = now - dcvs_since;

		for (uint32_t i = 1; i < GPU_SPEEDS && used + 24 < sizeof(line); i++) {
			if (dcvs_time_at[i] != 0 && all != 0) {
				used += (size_t)snprintf(line + used, sizeof(line) - used, " %u:%llu%%", gpu_speeds[i].khz / 1000,
				    dcvs_time_at[i] * 100 / all);
			}
			dcvs_time_at[i] = 0;
		}
		int32_t tg = tsens_hottest(&tsens_gpu, 1, 8), tc = tsens_hottest(&tsens0, 5, 10);
		printf("adreno: dcvs: the last 5 s by MHz:%s; now %u MHz, %u changes, %u refused; gpu %d.%d C, cpu %d.%d C\n", line,
		    gpu_speeds[speed_index].khz / 1000, dcvs_changes, dcvs_failures, tg / 10, (tg < 0 ? -tg : tg) % 10, tc / 10,
		    (tc < 0 ? -tc : tc) % 10);
		dcvs_changes = 0;
		dcvs_last_report = dcvs_since = now;
		sgpu_counters_report();
	}
}

/*
 * The command buffers of the last submissions, for a report of one that hangs (the reference's
 * gpu_sent): each submission's number, how many command buffers it had, and the first few of
 * them -- the one the core stopped in is the offender.
 */
#define GPU_KEPT_SUBMISSIONS    8
#define GPU_KEPT_COMMANDS       16
static struct {
	uint32_t fence, count;
	uint64_t address[GPU_KEPT_COMMANDS];
	uint32_t words[GPU_KEPT_COMMANDS];
} gpu_sent[GPU_KEPT_SUBMISSIONS];
#define GPU_DUMP_WORDS          4096    /* of one command buffer, at most, in such a report */
#define GPU_DUMP_ALL            24576   /* ... and of all of them */
#define GPU_DUMP_BUFFERS        96      /* ... in so many buffers at most */
#define CP_SET_DRAW_STATE       0x43
#define CP_SDS_BASE             GPU_WORD(0x092e)
#define CP_SDS_REM_SIZE         GPU_WORD(0x0930)
#define CP_MRB_BASE             GPU_WORD(0x0931)
#define CP_MRB_REM_SIZE         GPU_WORD(0x0933)
#define CP_BV_RB_RPTR           GPU_WORD(0x0a66)
#define CP_BV_IB1_BASE          GPU_WORD(0x0a6d)
#define CP_BV_IB1_REM_SIZE      GPU_WORD(0x0a70)
#define CP_BV_IB2_BASE          GPU_WORD(0x0a71)
#define CP_BV_IB2_REM_SIZE      GPU_WORD(0x0a74)
static uint64_t gpu_dumped[GPU_DUMP_BUFFERS];
static uint32_t gpu_dumped_count, gpu_dumped_words;

extern vm_offset_t phystokv(uint64_t pa);

/* The memory behind an address of the 3D core's, by our own tables; 0: nothing there. */
static uint64_t
space_phys(const struct gpu_space *space, uint64_t address)
{
	const uint64_t *table = space->root;

	for (int level = 0; level < 3 && table != NULL; level++) {
		uint64_t entry = table[address >> (30 - 9 * level) & 0x1ff];

		if (!(entry & 1)) {
			return 0;
		}
		if (level == 2) {
			return (entry & PTE_ADDRESS) | (address & 0xfff);
		}
		table = NULL;
		for (uint32_t i = 0; i < space->table_count; i++) {
			if (space->tables[i].phys == (entry & PTE_ADDRESS)) {
				table = space->tables[i].table;
			}
		}
	}
	return 0;
}

/*
 * The words of a command buffer, into the log, eight to a line with their offset: for reading the
 * commands of a submission the core did not finish (by Mesa's adreno_pm4.xml) and finding the one
 * it stopped at.
 */
static uint64_t gpu_word_page = ~0ull, gpu_word_line = ~0ull;
static volatile uint8_t *gpu_word_at;

static uint32_t
gpu_word(uint64_t address)
{
	uint64_t page = address & ~0xfffull, line = address & ~63ull;
	volatile uint32_t *word;

	if (page != gpu_word_page) {
		uint64_t phys = space_phys(&core_space, page);

		gpu_word_page = page;
		gpu_word_at = phys != 0 ? (volatile uint8_t *)phystokv(phys) : NULL;
		gpu_word_line = ~0ull;
	}
	if (gpu_word_at == NULL) {
		return 0xdeadbeef;
	}
	word = (volatile uint32_t *)(gpu_word_at + (address & 0xfff));
	if (line != gpu_word_line) {
		to_memory((vm_offset_t)(gpu_word_at + (line & 0xfff)), 64);
		gpu_word_line = line;
	}
	return *word;
}

/* Anew for each submission: its buffers may be at addresses that were others' before. */
static void
gpu_word_forget(void)
{
	gpu_word_page = ~0ull;
	gpu_word_line = ~0ull;
	gpu_word_at = NULL;
}

/*
 * ... and, `depth` levels down, the buffers its commands call: CP_INDIRECT_BUFFER's, and the
 * groups of CP_SET_DRAW_STATE (where Mesa keeps a draw's shaders and state), each buffer once.
 */
static void
gpu_dump(uint64_t address, uint32_t words, unsigned depth)
{
	uint32_t line[8];

	gpu_word_forget();

	for (uint32_t i = 0; i < gpu_dumped_count; i++) {
		if (gpu_dumped[i] == address) {
			return;
		}
	}
	if (gpu_dumped_count == GPU_DUMP_BUFFERS || gpu_dumped_words >= GPU_DUMP_ALL) {
		printf("adreno: gpu:   (no more: %#llx, %u words)\n", address, words);
		return;
	}
	gpu_dumped[gpu_dumped_count++] = address;
	printf("adreno: gpu:   buffer %#llx, %u words\n", address, words);
	if (words > GPU_DUMP_WORDS) {
		printf("adreno: gpu:   (the first %u words of %u)\n", GPU_DUMP_WORDS, words);
		words = GPU_DUMP_WORDS;
	}
	gpu_dumped_words += words;
	for (uint32_t at = 0; at < words; at += 8) {
		unsigned n = words - at < 8 ? words - at : 8;

		for (unsigned i = 0; i < 8; i++) {
			line[i] = i < n ? gpu_word(address + 4 * (at + i)) : 0xdeadbeef;
		}
		printf("adreno: ib %#llx+%#05x: %08x %08x %08x %08x %08x %08x %08x %08x\n", address, 4 * at, line[0], line[1],
		    line[2], line[3], line[4], line[5], line[6], line[7]);
	}
	if (depth == 0) {
		return;
	}
	for (uint32_t at = 0; at < words;) {
		uint32_t header = gpu_word(address + 4 * at), count, command;

		if (header >> 28 == 4) {
			uint32_t reg = header >> 8 & 0x7ffff, n = header & 0x7f;
			static const uint32_t shaders[] = { SP_VS_BASE, SP_PS_BASE };

			for (unsigned j = 0; j < 2; j++) {
				if (reg <= shaders[j] && shaders[j] + 1 < reg + n) {
					uint64_t where = (uint64_t)gpu_word(address + 4 * (at + 2 + shaders[j] - reg)) << 32 |
					    gpu_word(address + 4 * (at + 1 + shaders[j] - reg));

					printf("adreno: gpu:   shader at %#llx (%s): %08x %08x %08x %08x %08x %08x %08x %08x\n", where,
					    j == 0 ? "vertex" : "fragment", gpu_word(where), gpu_word(where + 4), gpu_word(where + 8),
					    gpu_word(where + 12), gpu_word(where + 16), gpu_word(where + 20), gpu_word(where + 24),
					    gpu_word(where + 28));
				}
			}
			at += 1 + n;
			continue;
		}
		if (header >> 28 != 7) {
			break;                          /* (not a command: what follows is not either) */
		}
		count = header & 0x3fff;
		command = header >> 16 & 0x7f;
		if (command == CP_EVENT_WRITE && count >= 3) {
			uint64_t where = (uint64_t)gpu_word(address + 4 * (at + 3)) << 32 | gpu_word(address + 4 * (at + 2));

			printf("adreno: gpu:   memory an event writes, %#llx: %08x %08x %08x %08x\n", where, gpu_word(where),
			    gpu_word(where + 4), gpu_word(where + 8), gpu_word(where + 12));
		} else if (command == CP_INDIRECT_BUFFER && count == 3) {
			gpu_dump((uint64_t)gpu_word(address + 4 * (at + 2)) << 32 | gpu_word(address + 4 * (at + 1)),
			    gpu_word(address + 4 * (at + 3)) & 0xfffff, depth - 1);
		} else if (command == CP_SET_DRAW_STATE) {
			for (uint32_t g = 0; g + 3 <= count; g += 3) {
				uint32_t state = gpu_word(address + 4 * (at + 1 + g));
				uint64_t where = (uint64_t)gpu_word(address + 4 * (at + 3 + g)) << 32 |
				    gpu_word(address + 4 * (at + 2 + g));

				if ((state & 0xffff) != 0 && where != 0) {
					gpu_dump(where, state & 0xffff, depth - 1);
				}
			}
		}
		at += 1 + count;
	}
}

/*
 * boot-arg gpu_recover=1: a core that has stopped answering is reset and given work again, as
 * the reference's shennong_gpu_recover() does for this phone: its bus told to finish and start
 * nothing more, the GMU asked to keep it powered meanwhile, the 3D core's half reset
 * (RBBM_SW_RESET_CMD, a6xx.xml; the A6xx's sequence, Linux's a6xx_gpu_sw_reset), the writes the
 * GMU's fence dropped forgotten and the fence opened, then steps 20 and 21 again -- the registers
 * Linux writes before the command processor starts, the ring from its start, CP_ME_INIT, out of
 * secure mode -- and the submission that hung given up as done. The GMU itself, its firmware, the
 * SMMU's tables and every buffer in them are left as they are. Without the boot-arg, or past
 * GPU_RECOVERIES in one run, a core that has stopped stays stopped, as before.
 */
#define A7_RBBM_SW_RESET_CMD            GPU_WORD(0x0043)
#define A7_RBBM_INT_CLEAR_CMD           GPU_WORD(0x0038)        /* a6xx.xml */
#define A7_GMU_PWR_COL_KEEPALIVE        GMU_WORD(0x50c3)        /* a6xx_gmu.xml 0x50c3, the A7xx's GMU block 0x1a800 further */
#define A7_GMU_AHB_FENCE_STATUS_CLR     GMU_WORD(0x9314)
#define A7_GPU_RECOVERIES               64

int
hakios_gpu_recover(void)
{
	static uint32_t recoveries;
	uint32_t enabled = 0, fence_status;
	uint32_t was_step = step, was_newest = newest_step, was_pause = pause_ms;
	bool done;

	if (!PE_parse_boot_argn("gpu_recover", &enabled, sizeof(enabled)) || enabled == 0 || !gpu_kept) {
		return 0;
	}
	if (recoveries >= A7_GPU_RECOVERIES) {
		printf("adreno: the 3D core has been recovered %u times in this run already: no more\n", recoveries);
		return 0;
	}
	recoveries++;
	printf("adreno: recovering the 3D core (%u of at most %u in this run): status %#x, interrupts %#x, ring read up to %u of %u, "
	    "the last submission %u\n", recoveries, A7_GPU_RECOVERIES, rd(gpu.base + RBBM_STATUS), rd(gpu.base + RBBM_INT_0_STATUS),
	    rd(gpu.base + CP_RB_RPTR), ring_at, gpu_fence);
	step = 0;                               /* (no pauses, nothing new: the steps below are a boot's, done again) */
	newest_step = 0;
	pause_ms = 0;
	wr(gpu.base + CP_SQE_CNTL, 3);
	wr(gmu.base + A7_GMU_PWR_COL_KEEPALIVE, 1);
	core_bus_halt(false);
	wr(gpu.base + A7_RBBM_SW_RESET_CMD, 1);
	rd(gpu.base + A7_RBBM_SW_RESET_CMD);
	sleep_us(101);
	wr(gpu.base + A7_RBBM_SW_RESET_CMD, 0);
	rd(gpu.base + A7_RBBM_SW_RESET_CMD);
	sleep_us(1);
	fence_status = rd(gmu.base + GMU_AHB_FENCE_STATUS);
	wr(gmu.base + A7_GMU_AHB_FENCE_STATUS_CLR, 7);
	wr(gmu.base + GMU_AO_AHB_FENCE_CTRL, 0);
	wr(gpu.base + A7_RBBM_INT_CLEAR_CMD, rd(gpu.base + RBBM_INT_0_STATUS));
	printf("adreno: the 3D core's half has been reset: status %#x, interrupts %#x; the GMU had dropped writes of ours: %#x\n",
	    rd(gpu.base + RBBM_STATUS), rd(gpu.base + RBBM_INT_0_STATUS), fence_status);
	core_runs = false;
	done = step_core_start() && step_core_commands();
	wr(gmu.base + A7_GMU_PWR_COL_KEEPALIVE, 0);
	step = was_step;
	newest_step = was_newest;
	pause_ms = was_pause;
	if (!done) {
		printf("adreno: THE 3D CORE DOES NOT TAKE COMMANDS AGAIN after the reset: it is given up for this run\n");
		return 0;
	}
	*(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT) = gpu_fence;
	to_memory(core_scratch.memory + GPU_FENCE_AT, 4);
	gpu_timed = gpu_fence;
	printf("adreno: THE 3D CORE IS RECOVERED (%u time%s in this run); submissions up to %u are given up as done\n",
	    recoveries, recoveries == 1 ? "" : "s", gpu_fence);
	return 1;
}

/*
 * Command buffers for the 3D core to run, in order: each an address and a count of words. As
 * Linux's a6xx_submit puts them in the ring. Returns the submission's number; 0: the ring is
 * full and the core is not reading it.
 */
uint32_t
hakios_gpu_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	/* the fence, two event writes, the times, a progress marker, and a thread control around each command buffer */
	uint32_t wanted = 52 + 8 * count, room = 0;

	for (int i = 0; i < 20000; i++) {
		room = (rd(gpu.base + CP_RB_RPTR) + RING_WORDS - ring_at - 1) % RING_WORDS;
		if (room >= wanted) {
			break;
		}
		sleep_us(100);
	}
	if (room < wanted) {
		return 0;
	}
	gpu_times();
	gpu_word_forget();
	if (++gpu_fence == 0) {
		gpu_fence = 1;
	}
	gpu_sent[gpu_fence % GPU_KEPT_SUBMISSIONS].fence = gpu_fence;
	gpu_sent[gpu_fence % GPU_KEPT_SUBMISSIONS].count = count;
	for (uint32_t i = 0; i < count && i < GPU_KEPT_COMMANDS; i++) {
		gpu_sent[gpu_fence % GPU_KEPT_SUBMISSIONS].address[i] = addresses[i];
		gpu_sent[gpu_fence % GPU_KEPT_SUBMISSIONS].words[i] = words[i];
	}
	/*
	 * The A7xx command processor has two threads, BR (which the ring feeds and which runs the
	 * command buffers) and BV (visibility). The reference driver for this phone wraps every
	 * submission in CP_THREAD_CONTROL -- both threads together, each command buffer given to both
	 * threads, and the wait for the pipeline and the fence event under BR as Linux's a7xx_submit
	 * writes them -- because a command buffer given to BR alone never came back, and an event
	 * given to both is done by BV ahead of what BR is still drawing
	 * (mariqnetr/hakios-shennong, shennong_adreno.c).
	 */
	ring_command(CP_THREAD_CONTROL, 1);
	ring(THREAD_SYNC | THREAD_BOTH);
	ring_time(gpu_fence, 0);
	ring_command(CP_EVENT_WRITE, 1);
	ring(EVENT_INVALIDATE_DEPTH);
	ring_command(CP_EVENT_WRITE, 1);
	ring(EVENT_INVALIDATE_COLOR);
	ring_progress(gpu_fence, 1);            /* the command buffers about to run */
	for (uint32_t i = 0; i < count; i++) {
		/*
		 * The command buffer goes to both threads, as Linux's a7xx_submit puts it (CP_SET_THREAD_BOTH
		 * before the IB): the buffer says itself which of its commands are BR's, and one that turns
		 * concurrent binning off waits for BV to come there too. Given to BR alone, the first of them
		 * never came back -- the reference driver's note, and the reason it wraps the IB this way
		 * (mariqnetr/hakios-shennong, shennong_adreno.c).
		 */
		ring_command(CP_THREAD_CONTROL, 1);
		ring(THREAD_BOTH);
		ring_command(CP_INDIRECT_BUFFER, 3);
		ring((uint32_t)addresses[i]);
		ring((uint32_t)(addresses[i] >> 32));
		ring(words[i]);
		ring_command(CP_THREAD_CONTROL, 1);
		ring(THREAD_BR);
	}
	ring_progress(gpu_fence, 2);            /* all of them run */
	/*
	 * The wait for the pipeline is BR's, as the reference has it (shennong_adreno.c switches to
	 * THREAD_BR and then waits). In the run that stopped, the ring read exactly up to this wait and
	 * no further (logs: "ring: read up to 140, written up to 158"), so the wait is where it hung;
	 * whether the thread it is given to matters is what this ordering tests.
	 */
	ring_command(CP_THREAD_CONTROL, 1);
	ring(THREAD_BR);
	if (gpu_exact) {
		ring_command(CP_WAIT_FOR_IDLE, 0);      /* the time is the pipeline's, not the command processor's, which is ahead of it */
	}
	ring_progress(gpu_fence, 3);            /* the pipeline idle (or, with gpu_exact=0, the wait skipped) */
	ring_time(gpu_fence, 1);
	ring_register(CP_SCRATCH_REG2, gpu_fence);
	ring_command(CP_EVENT_WRITE, 4);
	ring(EVENT_CACHE_CLEAN | EVENT_WRITE_ENABLED);
	ring(CORE_SCRATCH_ADDRESS + GPU_FENCE_AT);
	ring(0);
	ring(gpu_fence);
	ring_command(CP_THREAD_CONTROL, 1);
	ring(THREAD_BOTH);
	ring_send();
	return gpu_fence;
}

/* A submission does not come back: what the 3D core and its SMMU context say. */
void
hakios_gpu_report(const char *why)
{
	uint32_t context = smmu_context(&core_space);
	uint32_t done;
	uint64_t ib;

	printf("adreno: gpu: %s: submission %u is the last, the core has done %u; ring: read up to %u, written up to %u; status "
	    "%#x, interrupts %#x; command processor: fault %#x, interrupts %#x, protection %#x\n", why, gpu_fence,
	    *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT), rd(gpu.base + CP_RB_RPTR), ring_at,
	    rd(gpu.base + RBBM_STATUS), rd(gpu.base + RBBM_INT_0_STATUS), rd(gpu.base + CP_HW_FAULT),
	    rd(gpu.base + CP_INTERRUPT_STATUS), rd(gpu.base + CP_PROTECT_STATUS));
	printf("adreno: gpu:   in the first command buffer at %#llx, %u words to go; in the second at %#llx, %u to go\n",
	    (uint64_t)rd(gpu.base + CP_IB1_BASE + 4) << 32 | rd(gpu.base + CP_IB1_BASE), rd(gpu.base + CP_IB1_REM_SIZE),
	    (uint64_t)rd(gpu.base + CP_IB2_BASE + 4) << 32 | rd(gpu.base + CP_IB2_BASE), rd(gpu.base + CP_IB2_REM_SIZE));
	{
		/*
		 * How far the command processor got (ring_progress): the last marker it wrote. 1: the
		 * command buffers were still to run; 2: they had all run, and the wait for the pipeline
		 * was next; 3: the wait was over. A submission whose marker is 2 stopped in the wait
		 * or just after it, and one at 1 in the command buffers themselves.
		 */
		volatile uint32_t *mark = (volatile uint32_t *)(core_scratch.memory + GPU_PROGRESS_AT);

		to_memory((vm_offset_t)mark, 4);
		printf("adreno: gpu:   the command processor's last marker: %#x (%s)\n", *mark,
		    (*mark >> 8) != gpu_fence ? "an earlier submission" :
		    (*mark & 0xff) == 1 ? "before the command buffers" :
		    (*mark & 0xff) == 2 ? "after them, at the wait for the pipeline" :
		    (*mark & 0xff) == 3 ? "past the wait" : "?");
	}
	step = 0;
	if (space_faulted(&core_space)) {
		wr(smmu.base + context + SMMU_CB_FSR, SMMU_FSR_ALL);    /* so that the next one shows */
	}
	/*
	 * The command buffers of the submission the core is in: the one with the command buffer it is reading,
	 * or else the one after the last one done.
	 */
	gpu_dumped_count = gpu_dumped_words = 0;
	done = *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT) + 1;
	ib = (uint64_t)rd(gpu.base + CP_IB1_BASE + 4) << 32 | rd(gpu.base + CP_IB1_BASE);
	for (uint32_t k = 0; k < GPU_KEPT_SUBMISSIONS; k++) {
		for (uint32_t i = 0; i < gpu_sent[k].count && i < GPU_KEPT_COMMANDS; i++) {
			if (ib >= gpu_sent[k].address[i] && ib < gpu_sent[k].address[i] + 4ull * gpu_sent[k].words[i]) {
				done = gpu_sent[k].fence;
			}
		}
	}
	for (uint32_t k = 0; k < GPU_KEPT_SUBMISSIONS; k++) {
		if (gpu_sent[k].fence != done) {
			continue;
		}
		for (uint32_t i = 0; i < gpu_sent[k].count && i < GPU_KEPT_COMMANDS; i++) {
			printf("adreno: gpu: submission %u, command buffer %u of %u: %#llx, %u words\n", done, i + 1, gpu_sent[k].count,
			    gpu_sent[k].address[i], gpu_sent[k].words[i]);
			gpu_dump(gpu_sent[k].address[i], gpu_sent[k].words[i], 2);
		}
	}
}

/* ---- all of it together ---------------------------------------------------------------------------- */

static bool(*const steps[])(void) = {
	step_outside, step_fuses, step_gpucc, step_cx_power, step_clocks, step_rscc, step_first_words, step_smmu,
	step_smmu_context, step_gmu_memory, step_trustzone, step_zap_signature, step_gmu_space, step_gmu_firmware,
	step_gmu_start, step_gmu_queues, step_core_power, step_core_space, step_zap_load, step_core_start, step_core_commands,
	step_frame, step_triangle,
};
#define STEPS                   ((uint32_t)(sizeof(steps) / sizeof(steps[0])))

/* ---- beside the steps: how warm the GPU is ------------------------------------------------------------------ */

/*
 * The SoC's temperature sensors report by themselves, in a block that is always on (dt: tsens1,
 * whose readings are at 0xc265000; Linux's tsens-v2.c): a status word a sensor, the last reading
 * in its low 12 bits, signed, in tenths of a degree, and bit 21 when there is one. Sensors 1 and
 * 2 sit at the GPU (dt: gpuss-0, gpuss-1). Read, never written: once a minute while the GPU is
 * kept, for the line beside the kernel's line about memory (osfmk/arm64/loader_return.c). A
 * sensor caught between two readings has none for a moment and is asked again; one that still
 * has none is put down as -273.0.
 * (Block and registers declared before step 6; set up here.)
 */
static struct block tsens = { "tsens1", 0x0c229000, 0x200 };   /* SM8650: tsens1 0xc229000 (SC7280: 0xc265000) */

void
hakios_adreno_minute(void)
{
	int32_t tenths[2];

	if (!gpu_kept) {
		return;
	}
	need(&tsens);
	for (unsigned i = 0; i < 2; i++) {
		tenths[i] = -2730;
		for (unsigned again = 0; again < 16 && tenths[i] == -2730; again++) {
			uint32_t status = rd(tsens.base + TSENS_STATUS(1 + i));

			if (status & TSENS_VALID) {
				tenths[i] = (int32_t)(status << 20) >> 20;
			}
		}
	}
	printf("adreno: the GPU's sensors read %d.%d and %d.%d degrees; its clock is set to %u MHz\n", tenths[0] / 10,
	    tenths[0] % 10 < 0 ? -(tenths[0] % 10) : tenths[0] % 10, tenths[1] / 10,
	    tenths[1] % 10 < 0 ? -(tenths[1] % 10) : tenths[1] % 10, core_khz / 1000);
}

/* ---- beside the steps: what the firmware left the display doing (boot-arg display_probe=1) ---------------- */

/*
 * The panel is a DSI video panel (dt: qcom,mdss_dsi_m20_36_02_0a_dsc_vid: 1080 x 2400 at 120
 * frames a second, 2432 lines with the porches; or at 60 with a longer vertical front porch):
 * the display controller sends it the framebuffer over and over at the rate of its timing
 * registers, which nobody has touched since the firmware. This reads them. Each read is behind
 * a check that what it reads has its clock: the bus clock of the display's clock controller (by
 * GCC, which answers always; the firmware leaves it off, Linux keeps it on always, and so it is
 * turned on here: one write), in that controller the display block's power switch and the bus
 * clock of its registers (the firmware set the panel going and took that clock away again; it
 * is turned on here: the other write, and the last), then the timing of the interface the panel
 * hangs on (Linux's dpu_hw_intf.c has the registers' meaning) and its two counters, read twice a
 * known time apart: how many frames a second the panel is really sent. Neither clock is turned
 * off again. Every access is announced and waited for (adreno_pause), as in the newest step.
 *
 * Seen: 476 clocks a line (360 of them picture: the panel takes it compressed three to one),
 * 2432 lines a frame of which 2400 are shown, and 119.93 frames a second: the panel runs in
 * its 120 Hz mode, whatever is put into the framebuffer 60 times a second. The two counters
 * count although the register that enables them reads 0; the line counter goes from 0 to 2431,
 * 429 lines in 1.47 ms. (The first clock is found off again by the next kernel.)
 */
static struct block dispcc = { "dispcc", 0x0af00000, 0x2000 };          /* dt: clock-controller@af00000 */
static struct block disp_intf = { "intf1", 0x0ae36000, 0x300 };         /* dt: mdss_dsi0's mdp_intf_base */
#define GCC_DISP_AHB_CBCR       0x27004
#define DISPCC_MDSS_CORE_GDSCR  0x1004          /* dt: disp_cc_mdss_core_gdsc */
#define DISPCC_MDSS_PCLK0_CBCR  0x1010
#define DISPCC_MDSS_MDP_CBCR    0x1014
#define DISPCC_MDSS_AHB_CBCR    0x1050
#define INTF_TIMING_ENGINE_EN   0x000
#define INTF_HSYNC_CTL          0x008           /* clocks a line << 16 | of which the pulse */
#define INTF_VSYNC_PERIOD       0x00c           /* clocks a frame */
#define INTF_DISPLAY_V_START    0x01c           /* clocks before the first line shown, and */
#define INTF_DISPLAY_V_END      0x024           /* ... up to the last */
#define INTF_DISPLAY_HCTL       0x03c
#define INTF_FRAME_LINE_COUNT_EN 0x0a8
#define INTF_FRAME_COUNT        0x0ac
#define INTF_LINE_COUNT         0x0b0

static void
display_probe(void)
{
	uint32_t saved_fine = fine, line, frame, shown, counting, frames[2], lines[2], bus;
	uint64_t times[2];

	step = newest_step = 0;
	fine = 1;
	announce("the display: has its clock controller its bus clock (gcc 0x127004; GCC answers always)");
	if (get(&gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR) & CBCR_OFF) {
		announce("turn the bus clock of the display's clock controller on (gcc 0x127004 bit 0: THE ONE WRITE)");
		put(&gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR, rd(gcc.base + GCC_DISP_AHB_CBCR) | CBCR_ENABLE);
		sleep_ms(10);
	}
	/*
	 * Turned on, the register still says the clock is off (seen: 0x8000000b). Its bit 1 is
	 * set as the firmware left it: the clock is gated by the hardware itself while nobody
	 * talks to the block, and that is what "off" then means. Linux turns the clock on the same
	 * way, never looks at this bit and reads the clock controller next; so does this, if the
	 * clock is at least asked for.
	 */
	if (!(get(&gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR) & CBCR_ENABLE)) {
		printf("adreno: 0: the display's clock controller has no bus clock, and does not get one: nothing more is read\n");
		goto out;
	}
	announce("the display block's power switch and clocks, in its clock controller (0xaf00000: NOT READ BEFORE)");
	get(&dispcc, "mdss_mdp_cbcr", DISPCC_MDSS_MDP_CBCR);
	get(&dispcc, "mdss_pclk0_cbcr", DISPCC_MDSS_PCLK0_CBCR);
	if (!(get(&dispcc, "mdss_core_gdscr", DISPCC_MDSS_CORE_GDSCR) & GDSC_POWER_ON)) {
		printf("adreno: 0: the display block is without power: nothing more is read\n");
		goto out;
	}
	bus = get(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR);
	if (bus & CBCR_OFF) {
		/* (seen: the power switch on, the display's own clock and the pixel clock running, this one off: 0x80000000) */
		announce("turn the bus clock of the display block's registers on (dispcc 0xaf01050 bit 0: THE ONE WRITE THERE)");
		put(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR, bus | CBCR_ENABLE);
		sleep_ms(10);
		bus = get(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR);
	}
	if (bus & CBCR_OFF) {
		/* (Linux waits for this bit to go, and gives up if it does not: there is no clock to read the block with) */
		printf("adreno: 0: the bus clock of the display block's registers does not run (%#x): nothing more is read\n", bus);
		goto out;
	}
	announce("the timing of the interface the panel hangs on (0xae36000: NOT READ BEFORE)");
	get(&disp_intf, "timing_engine_en", INTF_TIMING_ENGINE_EN);
	line = get(&disp_intf, "hsync_ctl", INTF_HSYNC_CTL) >> 16;
	frame = get(&disp_intf, "vsync_period", INTF_VSYNC_PERIOD);
	shown = get(&disp_intf, "display_v_end", INTF_DISPLAY_V_END) - get(&disp_intf, "display_v_start", INTF_DISPLAY_V_START);
	get(&disp_intf, "display_hctl", INTF_DISPLAY_HCTL);
	counting = get(&disp_intf, "frame_line_count_en", INTF_FRAME_LINE_COUNT_EN);
	frames[0] = get(&disp_intf, "frame_count", INTF_FRAME_COUNT);
	lines[0] = get(&disp_intf, "line_count", INTF_LINE_COUNT);
	/* the two counters together, twice, a second apart by our own clock */
	quiet = true;
	for (int i = 0; i < 2; i++) {
		frames[i] = rd(disp_intf.base + INTF_FRAME_COUNT);
		lines[i] = rd(disp_intf.base + INTF_LINE_COUNT);
		absolutetime_to_nanoseconds(mach_absolute_time(), &times[i]);
		if (rd(disp_intf.base + INTF_FRAME_COUNT) != frames[i]) {
			i--;                            /* (a frame began between the two reads: once more) */
			continue;
		}
		if (i == 0) {
			sleep_ms(1000);
		}
	}
	quiet = false;
	if (line != 0) {
		printf("adreno: 0: THE DISPLAY: %u lines a frame, of which %u shown, %u clocks a line (the device tree's timing "
		    "for 120 frames a second has 2432 lines; for 60, about twice that)\n", frame / line, (shown + 1) / line, line);
	}
	printf("adreno: 0: the interface's counters (frame_line_count_en %#x): frame %u line %u, then frame %u line %u %llu us "
	    "later\n", counting, frames[0], lines[0], frames[1], lines[1], (times[1] - times[0]) / 1000);
	if (line != 0 && frame >= line && frames[1] != frames[0] && times[1] > times[0]) {
		/* in thousandths of a frame a second: the frames gone by, and the part of one that the lines say */
		uint64_t per_frame = frame / line;
		uint64_t gone = (uint64_t)(frames[1] - frames[0]) * per_frame + lines[1] - lines[0];
		uint64_t rate = gone * 1000000000ull / per_frame * 1000 / (times[1] - times[0]);

		printf("adreno: 0: THE PANEL IS SENT %llu.%03llu FRAMES A SECOND (%llu lines in that time)\n", rate / 1000, rate % 1000,
		    gone);
	}
	/* where the scan is, read eight times a millisecond and a bit apart: how fast it goes down the panel */
	for (int i = 0; i < 8; i++) {
		uint64_t nanos;

		absolutetime_to_nanoseconds(mach_absolute_time(), &nanos);
		printf("adreno: 0: the scan: at %llu us line %u of frame %u\n", nanos / 1000 % 1000000, rd(disp_intf.base + INTF_LINE_COUNT),
		    rd(disp_intf.base + INTF_FRAME_COUNT));
		sleep_us(1300);
	}
out:
	fine = saved_fine;
	newest_step = 0;
}

/*
 * Boot-arg gpu=1: is this the phone, and is its GPU's firmware in the small image? Then the
 * GPU is started and kept for the system to draw with, which is what
 * "adreno=21 adreno_skip=0x1c00 adreno_pause=0 adreno_keep=1" asks for at length: the steps
 * that only look (10 to 12) left out, no pauses, no watch. Anywhere else -- QEMU, whose machine
 * has its peripherals elsewhere -- not one register of the above is touched.
 */
#define HAKIOS_SOC_BASE        0x00400000ul    /* where the loader says the phone's peripherals begin (its "redwood") */

extern vm_offset_t pe_arm_get_soc_base_phys(void);

static bool
start_by_itself(void)
{
	static const char *const files_660[] = { "a660_gmu.bin", "a660_sqe.fw", "a660_zap.mdt", "a660_zap.b02" };
	static const char *const files_750[] = { "a750_gmu.bin", "a750_sqe.fw", "a750_zap.mdt", "a750_zap.b02" };
	const char *missing = NULL;
	uint64_t size;

	if (pe_arm_get_soc_base_phys() != HAKIOS_SOC_BASE) {
		printf("adreno: THE GPU IS NOT STARTED: gpu=1 is for the phone, and this is not it\n");
		return false;
	}
	image_asked_quietly = true;
	for (unsigned set = 0; set < 2; set++) {
		const char *const *files = set == 0 ? files_750 : files_660;
		size_t n = set == 0 ? sizeof(files_750) / sizeof(files_750[0]) : sizeof(files_660) / sizeof(files_660[0]);
		bool ok = true;
		for (size_t i = 0; i < n; i++) {
			if (image_file("fw", files[i], &size) == NULL) {
				ok = false;
				if (set == 0 && missing == NULL)
					missing = files[i];
				break;
			}
		}
		if (ok) {
			missing = NULL;
			break;
		}
	}
	image_asked_quietly = false;
	if (missing != NULL) {
		printf("adreno: THE GPU IS NOT STARTED: the small image has no fw/%s (the phone's /vendor/firmware/%s goes into "
		    "fw-gpu/); the system draws with its software renderer\n", missing, missing);
		return false;
	}
	return true;
}

/*
 * Called while the system starts, before there is a root file system, and the start waits: for
 * as long as the steps and the watch after them last, nothing else writes to the log, so that
 * its end -- all that the loader's notes keep -- is about what is being done here.
 */
/* The Android device tree the firmware handed this VM is not in the tree the
 * loader builds for the kernel, so the RM's message-queue CapIDs are found the
 * dumb way: sweep the DRAM the firmware reported for an FDT that carries
 * qcom,resource-manager-rpc and read its reg (TX and RX CapIDs, 64-bit each). */
static uint32_t
rm_be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static const uint8_t *
rm_fdt_prop(const uint8_t *dt, const char *nodename, const char *prop, uint32_t *len)
{
	uint32_t total = rm_be32(dt + 4), offs = rm_be32(dt + 8), stroff = rm_be32(dt + 12);
	char path[96];
	const uint8_t *p = dt + offs, *end = dt + total;

	path[0] = 0;
	while (p + 4 <= end) {
		uint32_t tok = rm_be32(p);
		p += 4;
		if (tok == 9 || tok == 0) {
			break;
		}
		if (tok == 4) {
			continue;
		}
		if (tok == 1) {
			size_t nl = strnlen((const char *)p, (size_t)(end - p));
			if (path[0] != 0) {
				strlcat(path, "/", sizeof(path));
			}
			strlcat(path, (const char *)p, sizeof(path));
			p += (nl + 1 + 3) & ~3u;
			continue;
		}
		if (tok == 2) {
			char *slash = strrchr(path, '/');
			if (slash != NULL) {
				*slash = 0;
			} else {
				path[0] = 0;
			}
			continue;
		}
		if (tok == 3) {
			uint32_t plen = rm_be32(p), noff = rm_be32(p + 4);
			const char *pname;
			char *last = strrchr(path, '/');
			p += 8;
			if (p + plen > end) {
				break;
			}
			pname = (const char *)(dt + stroff + noff);
			/* the node carries its own instance in its name
			 * (qcom,resource-manager-rpc@<capid-ish>): match the prefix */
			if (last != NULL && strncmp(last + 1, nodename, strlen(nodename)) == 0 &&
			    strcmp(pname, prop) == 0 && plen >= 16) {
				*len = plen;
				return p;
			}
			p += (plen + 3) & ~3u;
			continue;
		}
	}
	return NULL;
}

static vm_offset_t rm_dt_base;   /* the Android device tree, found by the scan */

static bool
rm_capids_scan(uint64_t *tx_capid, uint64_t *rx_capid)
{
	/* The Android device tree the firmware handed this VM lives in DRAM that the
	 * firmware reports as free or reserved-but-backed; which regions those are
	 * is known only to the firmware, so the host hands them over as soc_dt_scan
	 * ranges ("base:span,base:span"). Probe page by page: a page mapping is
	 * small enough for the kernel's memory early in boot. */
	static char scan[512];
	static uint64_t bases[12], spans[12];
	static int n_scan;
	int i;

	if (n_scan == 0 && !PE_parse_boot_argn("soc_dt_scan", scan, sizeof(scan))) {
		printf("adreno: gunyah rm: no soc_dt_scan ranges; not scanning\n");
		return false;
	}
	if (n_scan == 0) {
		char *p = scan, *end = scan + sizeof(scan);

		while (p < end && *p && n_scan < 12) {
			uint64_t b = 0, s = 0;
			int n = 0;
			char c;

			while (n < 16 && (c = *p) != 0 && c != ':') {
				b = b * 16 + (uint64_t)(c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10);
				p++;
				n++;
			}
			if (*p != ':') {
				break;
			}
			p++;
			n = 0;
			while (n < 16 && (c = *p) != 0 && c != ',') {
				s = s * 16 + (uint64_t)(c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10);
				p++;
				n++;
			}
			bases[n_scan] = b;
			spans[n_scan] = s;
			n_scan++;
			if (*p == ',') {
				p++;
			} else {
				break;
			}
		}
	}
	for (i = 0; i < n_scan; i++) {
		uint64_t at;

		for (at = bases[i]; at + 0x1000 <= bases[i] + spans[i]; at += 0x40000) {
			vm_offset_t va = ml_io_map(at, 0x40000);
			const uint8_t *mem;
			uint64_t off;
			const uint8_t *hit = NULL;

			if (va == 0) {
				continue;
			}
			mem = (const uint8_t *)(uintptr_t)va;
			for (off = 0; off + 4 <= 0x40000; off += 4) {
				if (mem[off] == 0xd0 && mem[off + 1] == 0x0d && mem[off + 2] == 0xfe &&
				    mem[off + 3] == 0xed) {
					uint32_t total4 = rm_be32(mem + off + 4);

					if (total4 >= 40 && total4 <= 0x400000) {
						hit = mem + off;
						break;
					}
				}
			}
			if (hit == NULL) {
				continue;
			}
			{
				/* the tree can be larger than the chunk: map a window
				 * around it before parsing (a 4 MB one covers any DT) */
				uint64_t fdt_at = at + (uint64_t)(hit - mem) & ~0xfffull;
				vm_offset_t fva = ml_io_map(fdt_at, 0x200000);
				const uint8_t *reg;
				uint32_t prop_len2 = 0;

				if (fva == 0) {
					continue;
				}
				reg = rm_fdt_prop((const uint8_t *)(uintptr_t)fva + (at + (uint64_t)(hit - mem) - fdt_at),
				    "qcom,resource-manager-rpc", "reg", &prop_len2);
				rm_dt_base = fdt_at + (at + (uint64_t)(hit - mem) - fdt_at);
				printf("adreno: gunyah rm: FDT at %#llx\n",
				    (unsigned long long)(at + (uint64_t)(hit - mem)));
				if (reg == NULL) {
					printf("adreno: gunyah rm: this FDT has no resource-manager node\n");
					continue;
				}
				*tx_capid = (uint64_t)rm_be32(reg) << 32 | rm_be32(reg + 4);
				*rx_capid = (uint64_t)rm_be32(reg + 8) << 32 | rm_be32(reg + 12);
				printf("adreno: gunyah rm: capids tx=%#llx rx=%#llx\n",
				    (unsigned long long)*tx_capid, (unsigned long long)*rx_capid);
				return true;
			}
		}
	}
	return false;
}


void
hakios_adreno_init(void)
{
	static const char *const what[] = {
		"", "the clocks outside", "the fuses", "the clock controller", "the CX half's power", "the clocks", "the first words",
		"the GMU's RPMh sequencer", "the SMMU", "an SMMU context", "the GMU's memory", "TrustZone", "the zap shader's header",
		"the GMU's address space", "the GMU's firmware", "the GMU's start", "the GMU's message queues", "the 3D core's power",
		"the 3D core's address space", "the zap shader", "the 3D core's start", "the 3D core's first commands", "a frame",
		"a triangle"
	};
	uint32_t only = 0, done = 0, failed = 0, keep = 0;
	bool by_itself = false;

	/* SM8650 (shennong): soc_gmu=0x3d68000 (0x37000), soc_rscc=0x3d50000, soc_pdc=0xb280000,
	 * soc_cmd_db=0x81c60000, soc_tsens=0xc229000, soc_gcc=0x100000, soc_gpucc=0x3d90000,
	 * soc_kgsl=0x3d00000, soc_kgsl_smmu=0x3da0000 (devices/shennong/soc.args). The KD
	 * address space is the same on both SoCs; only the GMU/RSCC/PDC bases and the command
	 * DB differ, and the firmware is a750_* instead of a660_* (tried first, above). */
	{
		uint32_t phys;
		uint64_t addr;
		if (PE_parse_boot_argn("soc_cmd_db", &cmd_db_phys, sizeof(cmd_db_phys)) && cmd_db_phys == 0)
			cmd_db_phys = CMD_DB_PHYS_DEFAULT;
		if (PE_parse_boot_argn("soc_zap", &addr, sizeof(addr)) && addr != 0) zap_memory = addr;
		if (PE_parse_boot_argn("soc_rsc", &rsc.phys, sizeof(rsc.phys)) && rsc.phys == 0)
			rsc.phys = 0x01822000;
		if (PE_parse_boot_argn("soc_gmu", &phys, sizeof(phys)) && phys != 0) gmu.phys = phys;
		if (PE_parse_boot_argn("soc_rscc", &phys, sizeof(phys)) && phys != 0) rscc.phys = phys;
		if (PE_parse_boot_argn("soc_pdc", &phys, sizeof(phys)) && phys != 0) pdc.phys = phys;
		if (PE_parse_boot_argn("soc_gcc", &phys, sizeof(phys)) && phys != 0) gcc.phys = phys;
		if (PE_parse_boot_argn("soc_gpucc", &phys, sizeof(phys)) && phys != 0) gpucc.phys = phys;
		if (PE_parse_boot_argn("soc_kgsl", &phys, sizeof(phys)) && phys != 0) gpu.phys = phys;
		if (PE_parse_boot_argn("soc_kgsl_smmu", &phys, sizeof(phys)) && phys != 0) smmu.phys = phys;
		if (PE_parse_boot_argn("soc_tsens", &phys, sizeof(phys)) && phys != 0) tsens.phys = phys;
		if (PE_parse_boot_argn("soc_dispcc", &phys, sizeof(phys)) && phys != 0) dispcc.phys = phys;
		if (PE_parse_boot_argn("soc_disp_intf", &phys, sizeof(phys)) && phys != 0) disp_intf.phys = phys;
	}
	if (PE_parse_boot_argn("display_probe", &only, sizeof(only)) && only) {
		display_probe();
	}
	if (!PE_parse_boot_argn("adreno", &last_step, sizeof(last_step))) {
		if (!(PE_parse_boot_argn("gpu", &only, sizeof(only)) && only) || !start_by_itself()) {
			return;
		}
		by_itself = true;
		/* The verified configuration (the runs that drew a picture used exactly
		 * these through the adreno_* overrides): through step 22, steps 6 and 7
		 * (the GMU's RPMh wake before its firmware, the first words from the GPU
		 * block -- the GMU does both itself, in step 15) skipped, no soak, no
		 * pause, kept on for the system. */
		last_step = 22;
		skip_steps = 1u << 6 | 1u << 7;
		soak_default = 0;
		pause_ms = 0;
		watch_seconds = 0;
		keep = 1;
	}
	PE_parse_boot_argn("adreno_skip", &skip_steps, sizeof(skip_steps));
	if (PE_parse_boot_argn("adreno_only", &only, sizeof(only)) && only > 0 && only <= STEPS) {
		last_step = only;
		skip_steps = ~(1u << only);
	}
	PE_parse_boot_argn("adreno_pause", &pause_ms, sizeof(pause_ms));
	PE_parse_boot_argn("adreno_itcmprobe", &itcm_probe, sizeof(itcm_probe));
	PE_parse_boot_argn("adreno_fine", &fine, sizeof(fine));
	{
		/* One line per access is a lot for the loader's 32 KB live log: keep the
		 * announcements and the results, leave the reads and writes out. */
		uint32_t q = 0;

		if (PE_parse_boot_argn("adreno_quiet", &q, sizeof(q)) && q) {
			quiet = true;
		}
	}
	if (last_step == 0) {
		return;                                 /* (adreno=0: the GPU is left alone) */
	}
	if (last_step > STEPS) {
		last_step = STEPS;
	}
	PE_parse_boot_argn("adreno_watch", &watch_seconds, sizeof(watch_seconds));
	{
		/* the speed follows the load, as msm's devfreq does (the reference's sgpu_dcvs; gpu_dcvs too) */
		uint32_t dcvs = 0;

		if (PE_parse_boot_argn("gpu_dcvs", &dcvs, sizeof(dcvs)) || PE_parse_boot_argn("sgpu_dcvs", &dcvs, sizeof(dcvs))) {
			dcvs_on = dcvs != 0;
		}
	}
	for (newest_step = last_step; newest_step > 0 && (skip_steps & 1u << newest_step); newest_step--) {
	}

/* The Android device tree the firmware handed this VM is not in the tree the
 * loader builds for the kernel, so the RM's message-queue CapIDs are found the
 * dumb way: sweep the DRAM the firmware reported for an FDT that carries
/* Gunyah Resource Manager client: ask for our resource list. The RM
 * maps granted resources (GPU, DSP, PCIe) into our stage-2, which may
 * open the windows the GPU steps cannot reach. Gated by gunyah_rm=1. */
	if (PE_parse_boot_argn("gunyah_rm", &rm_call, sizeof(rm_call)) && rm_call) {
		static uint8_t rm_tx[256] __attribute__((aligned(64)));
		static uint8_t rm_rx[256] __attribute__((aligned(64)));
		struct { uint8_t version, hdr_words, type, fragments; uint16_t seq; uint32_t msg_id; } *rhdr = (void *)rm_tx;
		uint32_t vmid = 3, *n_entries;
		long rc;
		uint64_t tx_capid = 0, rx_capid = 0;

		if (!rm_capids_scan(&tx_capid, &rx_capid)) {
			printf("adreno: gunyah rm: no resource-manager node in any FDT; giving up\n");
			rm_call = 0;
		} else {
		printf("adreno: gunyah rm: asking for hyp resources (vmid %u)...\n", vmid);
		/* RPC header (2 words): api=0x21 (version 1, hdr words 2),
		 * type=1 (REQUEST), seq, msg_id=VM_GET_HYP_RESOURCES; then the
		 * common vmid request payload {vmid, reserved} */
		memset(rm_tx, 0, sizeof(rm_tx));
		rm_tx[0] = 0x21;		/* version 1 | header words 2 */
		rm_tx[1] = 0x01;		/* type REQUEST | fragments 0 */
		rm_tx[2] = 1; rm_tx[3] = 0;	/* seq = 1 */
		*(uint32_t *)(void *)(rm_tx + 4) = 0x56000020u;	/* msg_id */
		*(uint16_t *)(void *)(rm_tx + 8) = (uint16_t)vmid;

		for (unsigned vi = 0; vi < 6; vi++) {
			uint32_t vmid_try = vi;
			long rc;

			memset(rm_tx, 0, sizeof(rm_tx));
			rm_tx[0] = 0x21;
			rm_tx[1] = 0x01;
			rm_tx[2] = 1; rm_tx[3] = 0;
			*(uint32_t *)(void *)(rm_tx + 4) = 0x56000020u;
			*(uint16_t *)(void *)(rm_tx + 8) = (uint16_t)vmid_try;
			{ register uint64_t x0 __asm__("x0") = tx_capid, x1 __asm__("x1") = 12;
			  register uint64_t x2 __asm__("x2") = (uint64_t)(uintptr_t)rm_tx, x3 __asm__("x3") = 1, x4 __asm__("x4") = 0;
			  __asm__ volatile ("hvc #0x601b" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4));
			  rc = (long)x0;
			}
			printf("adreno: gunyah rm: vmid %u send rc=%ld\n", vmid_try, rc);
			if (rc) { continue; }
			{
				uint32_t rsz = 0, ne = 0;
				for (int t = 0; t < 300; t++) {
				{ register uint64_t x0 __asm__("x0") = rx_capid, x1 __asm__("x1") = (uint64_t)(uintptr_t)rm_rx;
				  register uint64_t x2 __asm__("x2") = 240, x3 __asm__("x3") = 0, x4 __asm__("x4") = 0;
				  __asm__ volatile ("hvc #0x601c" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4));
				  rc = (long)x0; rsz = (uint32_t)x1; ne = (uint32_t)x2;
				}
				if (rc == 0 && rsz > 0) break;
				for (volatile int d = 0; d < 4000000; d++) {
					;
				}
			}
			printf("adreno: gunyah rm: recv rc=%ld size=%u ne=%u\n", rc, rsz, ne);
			if (rc == 0 && rsz > 0) {
				printf("adreno: gunyah rm: reply err=%#x payload=%u\n",
				    *(uint32_t *)(void *)(rm_rx + 8), rsz - 12);
			}
			{   /* what arrived on the queue, if anything */
				printf("adreno: gunyah rm: rx dump:");
				for (int d = 0; d < 64; d += 4) {
					printf(" %08x", *(const uint32_t *)(const void *)(rm_rx + d));
				}
				printf("\n");
			}
			if (rc == 0 && rsz >= 20) {
				uint32_t err = *(uint32_t *)(rm_rx + 12);
				n_entries = (uint32_t *)(rm_rx + 16);
				printf("adreno: gunyah rm: reply err=%u entries=%u\n", err, n_entries[0]);
				if (!err && n_entries[0] > 0) {
					uint8_t *e = rm_rx + 20;
					for (uint32_t i = 0; i < n_entries[0] && (void *)e < rm_rx + rsz; i++) {
						uint8_t *en = e;
						printf("adreno: gunyah rm: [%u] type=%u partner=%u cap=%#x%08x base=%#x%08x size=%#x%08x virq=%u\n",
						    i, en[0], *(uint16_t *)(en + 2),
						    *(uint32_t *)(en + 16), *(uint32_t *)(en + 12),
						    *(uint32_t *)(en + 24), *(uint32_t *)(en + 20),
						    *(uint32_t *)(en + 28), *(uint32_t *)(en + 32), *(uint32_t *)(en + 36),
						    *(uint32_t *)(en + 8));
						e += 28;
					}
				}
			}
		}
		}
		}
	}

	if (rm_dt_base) {   /* the resources the RM granted are published in
	 * this tree: dump every node that carries a reg (capids live in reg
	 * props). Without a found tree there is nothing to walk. */
	{   vm_offset_t dtva = ml_io_map(rm_dt_base, 0x200000);
		uint32_t total5, offs5, stroff5;
		char path5[128];
		const uint8_t *p5, *end5;
		unsigned n5 = 0;

		if (dtva == 0) {
			printf("adreno: gunyah dt: cannot map the tree\n");
		} else {
		const uint8_t *dt5 = (const uint8_t *)(uintptr_t)dtva;
		total5 = rm_be32(dt5); offs5 = rm_be32(dt5 + 8); stroff5 = rm_be32(dt5 + 12);
		p5 = dt5 + offs5; end5 = dt5 + total5;

		path5[0] = 0;
		while (p5 + 4 <= end5 && n5 < 400) {
			uint32_t tok5 = rm_be32(p5);

			p5 += 4;
			if (tok5 == 1) {
				size_t nl5 = strnlen((const char *)p5, (size_t)(end5 - p5));

				if (path5[0] != 0) {
					strlcat(path5, "/", sizeof(path5));
				}
				strlcat(path5, (const char *)p5, sizeof(path5));
				p5 += (nl5 + 1 + 3) & ~3u;
				continue;
			}
			if (tok5 == 2) {
				char *sl5 = strrchr(path5, '/');

				if (sl5 != NULL) {
					*sl5 = 0;
				} else {
					path5[0] = 0;
				}
				continue;
			}
			if (tok5 == 3) {
				uint32_t plen5 = rm_be32(p5), noff5 = rm_be32(p5 + 4);
				const char *pn5 = (const char *)(dt5 + stroff5 + noff5);
				const uint8_t *pdata5 = p5 + 8;
				unsigned d5;

				p5 += 8 + (plen5 + 3) & ~3u;
				if (strcmp(pn5, "reg") == 0 && plen5 >= 8 && n5 < 400) {
					printf("adreno: gunyah dt: %s reg:", path5);
					for (d5 = 0; d5 < plen5 && d5 < 32; d5 += 4) {
						printf(" %08x", rm_be32(pdata5 + d5));
					}
					printf("\n");
					n5++;
				}
				continue;
			}
			if (tok5 == 4 || tok5 == 9) {
				break;
			}
		}
		printf("adreno: gunyah dt: %u nodes with reg\n", n5);
		}
		}
	}

	printf("adreno: steps up to %u, without those in mask %#x; step %u is the new one and waits %u ms %s\n", last_step,
	    skip_steps, newest_step, pause_ms, fine ? "before every access" : "after each announcement");
	for (step = 1; step <= last_step; step++) {
		if (skip_steps & 1u << step) {
			continue;
		}
		if (!steps[step - 1]()) {
			printf("adreno: step %u: FAILED; the steps after it are not attempted\n", step);
			failed = step;
			break;
		}
		printf("adreno: step %u: done\n", step);
		done = step;
	}
	PE_parse_boot_argn("adreno_keep", &keep, sizeof(keep));
	if (keep) {
		if (done >= 21 && core_runs) {
			gpu_free[0].start = GPU_ADDRESSES_START;
			gpu_free[0].size = GPU_ADDRESSES_SIZE;
			gpu_free_count = 1;
			bzero((void *)core_scratch.memory, 4096);
			to_memory(core_scratch.memory, 4096);
			PE_parse_boot_argn("gpu_exact", &gpu_exact, sizeof(gpu_exact));
			PE_parse_boot_argn("gpu_chicken", &gpu_chicken, sizeof(gpu_chicken));
			PE_parse_boot_argn("gpu_log", &gpu_log, sizeof(gpu_log));
			/* before any client exists: the layout of compressed pictures, as Mesa is told it */
			gpu_ubwc();
			gpu_kept = true;
			quiet = true;
			printf("adreno: THE GPU STAYS ON for the system to draw with: the service HakiosGPU\n");
			HakiosGPUStart();
			return;
		}
		if (!by_itself) {
			printf("adreno: not kept: the steps did not get as far as a 3D core that takes commands\n");
		}
	}
	if (by_itself) {
		/* (one line for whoever wonders why the picture is drawn slowly; the steps' own lines are above it) */
		printf("adreno: THE GPU IS NOT STARTED: step %u (%s) failed; the system draws with its software renderer\n",
		    failed != 0 ? failed : 21, what[failed != 0 && failed <= STEPS ? failed : 21]);
	}
	/*
	 * Punishment for a write may come late (a reset some 17 seconds after it has been seen):
	 * keep the end of the log saying where things stand.
	 */
	for (uint32_t second = 1; second <= watch_seconds; second++) {
		sleep_ms(1000);
		printf("adreno: alive %u s after step %u; %s\n", second, done, last_write);
	}
	gpu_block_stop();
	if (PE_parse_boot_argn("adreno_return", &only, sizeof(only)) && only) {
		printf("adreno: over; back to the loader (adreno_return)\n");
		loader_return();
	}
	printf("adreno: over; the system goes on starting\n");
}
