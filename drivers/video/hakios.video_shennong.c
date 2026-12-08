/*
 * The video codec of the Xiaomi 14 Pro (shennong, SM8650): Qualcomm's Iris ("VPU 3.3", four
 * pipes), brought up as far as its firmware answering a command -- the first part of a
 * hardware video encoder for iOS (its own software HEVC encoder, meant for photographs,
 * cannot take a movie: the recording's graph never becomes idle and mediaserverd is taken
 * down); the first three steps (what there is, its power and clocks, and the memory its
 * firmware and the kernel share behind the SMMU) were a slice of their own, and steps 4 to
 * 7 (the firmware authenticated and started by TrustZone, the controller's boot, its first
 * commands, and ten synthetic frames encoded to HEVC) are this slice's.
 *
 * Ported from mariqnetr/hakios-shennong's shennong_video.c (its steps 1-7, lines 281-1796),
 * itself what Linux's drivers/media/platform/qcom/iris does (iris_core_init) with the numbers
 * of Android's own driver for this chip (opensource/video-driver, platform/pineapple,
 * variant/iris33) and of this phone's device tree (qcom,vidc@aa00000, video_region@9bb00000,
 * clock-controller@aaf0000):
 *
 *   1  reads   the firmware file, and the codec's power domains and clocks as the boot loader
 *              left them; nothing is written
 *   2  powers  PLL 0 (588 MHz: the codec at 196 MHz, its lowest), the controller's domain, clocks
 *              and resets, the codec's domain and clock; its registers read; Android's presets written
 *   3  maps    3 MB for the queues through a free context of the SMMU, for streams 0x1940 and
 *              0x1947 exactly (no masks); 128 MB for the frames (step 7's)
 *   4  loads   vpu33_4v.mbn (the phone's own, signed: /odm/firmware) into its 8 MB, for TrustZone
 *              to authenticate and start (PAS 9), and the video's address ranges told to TrustZone
 *   5  boots   the controller: the queues' address, then its status until it says ready
 *   6  asks    SYSTEM_INIT and the image's version through the command queue; the answers are
 *              polled for, no interrupt
 *   7  encodes ten synthetic 3840x2160 frames (linear NV12) to HEVC in a session with Android's
 *              own settings for 4K30 (each property as its camera app had them set), and the
 *              stream is put into /private/var/mobile/Media/video-test.hevc
 *
 * Then everything is taken back (TrustZone shuts the firmware down, the clocks and domains off),
 * unless video_keep=1. No rail and no bus is voted for: MMCX is the display's (see
 * hakios.camera_shennong.c: camera_votes).
 *
 * Boot-args: video=1 (the steps), video=2 (the device; steps 1-6) or video_step=N; video_pll=MHZ,
 * PLL 0's rate; video_wait=MS after the thread starts (default 2000; the root is not needed before
 * step 4); video_pause=MS before each step (default 1500, for the loader to note the log);
 * video_keep=1; video_path=DIR, the firmware's directory should /fw not have it (default
 * /private/var/mobile/Media/video).
 *
 * With video=2 the steps up to 6 are taken (with no pause between them) and the firmware stays up
 * for the run; /dev/hakios-video's HEVC sessions for iOS (sys/hakios.video.h) are still to come:
 * TODO, the reference's lines 1798-2938.
 *
 * Status: WRITTEN, NOT RUN. The registers and their numbers are the reference's and this
 * phone's device tree's; the first run decides. Nothing runs without video=.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/startup.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/fcntl.h>
#include <sys/hakios.video.h>
#include <sys/kauth.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern uint64_t kvtophys(vm_offset_t va);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_putc(char c);
extern lck_mtx_t hakios_smmu_lock;

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

void hakios_video_quiesce(void);

static LCK_GRP_DECLARE(video_lock_group, "shennong-video");
static LCK_MTX_DECLARE(video_lock, &video_lock_group);          /* the codec being brought up or down */
static LCK_MTX_DECLARE(say_lock, &video_lock_group);

#define STEPS                   7
#define SERVICE_STEPS           6       /* video=2: what /dev/hakios-video needs */
#define SLICE_STEPS             7       /* what this file has: all seven */
static uint32_t last_step, wait_ms = 2000, pause_ms = 1500;
static uint32_t step;
static bool serve;              /* video=2: the device */
static bool ended;              /* the run is ending: nothing is started any more */
static bool leaving;            /* on the way back to the loader after a panic: no lock is taken, nothing sleeps */
static char video_path[64] = "/private/var/mobile/Media/video";

/* ---- saying things, waiting (the reference's :80-170) ------------------------------------------------ */

static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	if (!leaving) {
		lck_mtx_lock(&say_lock);
	}
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	if (!leaving) {
		printf("%s", line);
		lck_mtx_unlock(&say_lock);
	}
	return length;
}

static void
sleep_ms(uint32_t ms)
{
	if (!leaving) {
		delay_for_interval(ms, NSEC_PER_MSEC);
	}
}

static uint64_t
now_us(void)
{
	uint64_t nanoseconds;

	absolutetime_to_nanoseconds(mach_absolute_time(), &nanoseconds);
	return nanoseconds / 1000;
}

static void
spin_us(uint32_t us)
{
	uint64_t until = now_us() + us;

	while (now_us() < until) {
	}
}

static void
settle(void)
{
	__asm__ volatile ("dsb sy" : : : "memory");
}

static void
announce(const char *what)
{
	say("video-s: step %u: %s\n", step, what);
	sleep_ms(pause_ms);
}

/* ---- blocks, registers (the drivers' style: a physical window mapped once, read and written by hand) ---- */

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
		if (b->base == 0) {
			panic("video-s: %s at %#x cannot be mapped", b->name, b->phys);
		}
	}
}

static uint32_t
reg_read(struct block *b, uint32_t offset)
{
	need(b);
	return *(volatile uint32_t *)(b->base + offset);
}

static void
reg_write(struct block *b, uint32_t offset, uint32_t value)
{
	need(b);
	*(volatile uint32_t *)(b->base + offset) = value;
	__asm__ volatile ("dsb sy" : : : "memory");
}

static bool
wait_bits(struct block *b, uint32_t offset, uint32_t mask, uint32_t want, uint32_t us, uint32_t *last)
{
	uint64_t until = now_us() + us;

	do {
		*last = reg_read(b, offset);
	} while ((*last & mask) != want && now_us() < until);
	return (*last & mask) == want;
}

/* ---- the codec's registers, page by page (the reference's :225-279) ---------------------------------- */

#define VIDC_PHYS               0x0aa00000UL
#define IDLE_STATUS             0x00070         /* (+ 4 per pipe) */
#define CPU_A2H_CLEAR           0xa001c
#define CTRL_INIT               0xa0048
#define CTRL_STATUS             0xa004c
#define QTBL_INFO               0xa0050
#define QTBL_ADDR               0xa0054
#define SFR_ADDR                0xa005c
#define UC_REGION_ADDR          0xa0064
#define UC_REGION_SIZE          0xa0068
#define CPU_H2X_ENABLE          0xa0148
#define CPU_SOFTINT             0xa0150
#define CPU_X2RPMH              0xa0168
#define INTR_STATUS             0xb000c
#define INTR_MASK               0xb0010
#define DEBUG_BRIDGE_LPI        0xb0054
#define CPU_NOC_LPI             0xb005c
#define CORE_POWER_STATUS       0xb0080
#define CORE_CLOCK_CONFIG       0xb0088
#define TZ_CPU_STATUS           0xc0010
#define TZ_AXI_CLOCK            0xc0014
#define TZ_FIFO_RESET           0xc0018
#define AON_NOC_LPI             0xe0000

static struct block vidc_pages[] = {
	{ "vidc 0x00000", VIDC_PHYS + 0x00000, 0x1000, 0 },
	{ "vidc 0x13000", VIDC_PHYS + 0x13000, 0x1000, 0 },
	{ "vidc 0x17000", VIDC_PHYS + 0x17000, 0x1000, 0 },
	{ "vidc 0x1a000", VIDC_PHYS + 0x1a000, 0x1000, 0 },
	{ "vidc 0xa0000", VIDC_PHYS + 0xa0000, 0x1000, 0 },
	{ "vidc 0xb0000", VIDC_PHYS + 0xb0000, 0x1000, 0 },
	{ "vidc 0xc0000", VIDC_PHYS + 0xc0000, 0x1000, 0 },
	{ "vidc 0xe0000", VIDC_PHYS + 0xe0000, 0x1000, 0 },
};
#define VIDC_PAGES              (sizeof(vidc_pages) / sizeof(vidc_pages[0]))

static struct block *
vidc_block(uint32_t offset)
{
	for (unsigned i = 0; i < VIDC_PAGES; i++) {
		uint32_t from = vidc_pages[i].phys - VIDC_PHYS;

		if (offset >= from && offset < from + vidc_pages[i].size) {
			return &vidc_pages[i];
		}
	}
	panic("video-s: register %#x is in none of the mapped pages", offset);
}

static uint32_t
vidc_read(uint32_t offset)
{
	struct block *b = vidc_block(offset);

	return reg_read(b, offset - (b->phys - VIDC_PHYS));
}

static void
vidc_write(uint32_t offset, uint32_t value)
{
	struct block *b = vidc_block(offset);

	reg_write(b, offset - (b->phys - VIDC_PHYS), value);
}

static bool
vidc_wait_bits(uint32_t offset, uint32_t mask, uint32_t want, uint32_t us, uint32_t *last)
{
	struct block *b = vidc_block(offset);

	return wait_bits(b, offset - (b->phys - VIDC_PHYS), mask, want, us, last);
}

/* Android's after every power-on (pineapple_reg_preset_table), and its NoC's error logger (msm_vidc_iris33.c) */
static const struct { uint32_t offset, value, mask; } presets[] = {
	{ 0xb0088, 0x0, 0x11 },
	{ 0x13030, 0x33332222, ~0u }, { 0x13034, 0x44444444, ~0u }, { 0x13038, 0x1022, ~0u }, { 0x13040, 0x0, ~0u },
	{ 0x13048, 0xffff, ~0u }, { 0x13430, 0x33332222, ~0u }, { 0x13434, 0x44444444, ~0u }, { 0x13438, 0x1022, ~0u },
	{ 0x13440, 0x0, ~0u }, { 0x13448, 0xffff, ~0u }, { 0xa013c, 0x99, ~0u },
	{ 0x1a018, 0x1, ~0u }, { 0x1a008, 0x3, ~0u }, { 0x17040, 0x1, ~0u },
};

/* ---- the clocks and power domains (the reference's :172-224) ---------------------------------------- */

#define GCC_VIDEO_PHYS          0x00132000UL    /* (GCC 0x100000: its page with the video's clocks) */
#define GCC_VIDEO_AHB           0x004           /* (Linux keeps it and the XO on: gcc_sm8650_critical_cbcrs) */
#define GCC_VIDEO_AXI0          0x018
#define GCC_VIDEO_XO            0x030
#define VIDEOCC_PHYS            0x0aaf0000UL
#define VCC_PLL0                0x0000
#define VCC_MVS0_RCG            0x8000
#define VCC_MVS0C_GDSC          0x804c
#define VCC_MVS0C_CLK           0x8064
#define VCC_MVS0C_DIV           0x8070
#define VCC_MVS0_GDSC           0x80a4
#define VCC_MVS0_CLK            0x80b8
#define VCC_MVS0_DIV            0x80c4
#define VCC_AHB_CLK             0x80f4
#define VCC_XO_CLK              0x8124
#define VCC_SLEEP_CLK           0x8150

#define CBCR_ENABLE             (1u << 0)
#define CBCR_ARES               (1u << 2)
#define CBCR_OFF                (1u << 31)
#define GDSC_SW_COLLAPSE        (1u << 0)
#define GDSC_HW_CONTROL         (1u << 1)
#define GDSC_SW_OVERRIDE        (1u << 2)
#define GDSC_RETAIN_FF          (1u << 11)
#define GDSC_WAITS_MASK         (0xfu << 20 | 0xfu << 16 | 0xfu << 12)
#define GDSC_WAITS              (2u << 20 | 2u << 16 | 6u << 12)
#define GDSC_CFG                4               /* CFG_GDSCR, after GDSCR */
#define GDSC_UP                 (1u << 16)
#define GDSC_DOWN               (1u << 15)

#define PLL_MODE                0x00
#define PLL_OPMODE              0x04
#define PLL_L_VAL               0x10
#define PLL_ALPHA_VAL           0x14
#define PLL_USER_CTL            0x18
#define PLL_USER_CTL_U          0x1c
#define PLL_CONFIG_CTL          0x20
#define PLL_CONFIG_CTL_U        0x24
#define PLL_CONFIG_CTL_U1       0x28
#define PLL_TEST_CTL            0x2c
#define PLL_TEST_CTL_U          0x30
#define PLL_TEST_CTL_U1         0x34
#define PLL_TEST_CTL_U2         0x38
#define PLL_OUTCTRL             (1u << 0)
#define PLL_RESET_N             (1u << 2)
#define PLL_LOCK_DET            (1u << 31)
#define PLL_OUT_MASK            7u

static struct block gcc = { "gcc", GCC_VIDEO_PHYS, 0x1000 };
static struct block vcc = { "videocc", VIDEOCC_PHYS, 0xa000 };
static bool pll_ours, mvs0c_on, mvs0_on;        /* what is up by our doing */

static uint32_t
pll_read(uint32_t offset)
{
	return reg_read(&vcc, VCC_PLL0 + offset);
}

static void
pll_write(uint32_t offset, uint32_t value)
{
	reg_write(&vcc, VCC_PLL0 + offset, value);
}

/* ---- step 1: what there is (the reference's :281-473, without the firmware file: step 4's) ------------- */

static bool firmware_find(void);

static void
clocks_show(const char *when)
{
	say("video-s: %u: %s: GCC ahb %#x axi0 %#x xo %#x; PLL0 mode %#x l %#x alpha %#x\n", step, when,
	    reg_read(&gcc, GCC_VIDEO_AHB), reg_read(&gcc, GCC_VIDEO_AXI0), reg_read(&gcc, GCC_VIDEO_XO),
	    pll_read(PLL_MODE), pll_read(PLL_L_VAL), pll_read(PLL_ALPHA_VAL));
	say("video-s: %u: %s: mvs0c gdsc %#x/%#x clk %#x div %#x; mvs0 gdsc %#x/%#x clk %#x div %#x; rcg %#x cfg %#x; ahb %#x xo %#x\n",
	    step, when, reg_read(&vcc, VCC_MVS0C_GDSC), reg_read(&vcc, VCC_MVS0C_GDSC + GDSC_CFG),
	    reg_read(&vcc, VCC_MVS0C_CLK), reg_read(&vcc, VCC_MVS0C_DIV), reg_read(&vcc, VCC_MVS0_GDSC),
	    reg_read(&vcc, VCC_MVS0_GDSC + GDSC_CFG), reg_read(&vcc, VCC_MVS0_CLK), reg_read(&vcc, VCC_MVS0_DIV),
	    reg_read(&vcc, VCC_MVS0_RCG), reg_read(&vcc, VCC_MVS0_RCG + 4), reg_read(&vcc, VCC_AHB_CLK),
	    reg_read(&vcc, VCC_XO_CLK));
}

static bool
step_look(void)
{
	announce("the firmware, and the codec's clocks and domains as they are (nothing is written)");
	if (!firmware_find()) {
		return false;
	}
	if (!(reg_read(&gcc, GCC_VIDEO_AHB) & CBCR_ENABLE)) {
		say("video-s: %u: GCC's video AHB clock is off (%#x): the clock controller cannot be read yet\n", step,
		    reg_read(&gcc, GCC_VIDEO_AHB));
		return last_step > 1;
	}
	clocks_show("as found");
	return true;
}

/* ---- the firmware file (the reference's :283-442) --------------------------------------------- */

#define ELF_PT_LOAD             1
#define MDT_TYPE_MASK           (7u << 24)      /* of a segment's flags (qcom mdt_loader.h) */
#define MDT_TYPE_HASH           (2u << 24)
#define MDT_RELOCATABLE         (1u << 27)
#define FIRMWARE_PHYS           0x9bb00000u     /* dt: reserved-memory video_region */
#define FIRMWARE_MEMORY         0x00800000u

struct elf32_segment {
	uint32_t type, offset, vaddr, paddr, file_size, memory_size, flags, align;
};

static const uint8_t *firmware;
static uint64_t firmware_size;
static bool firmware_ours;              /* in memory of ours, to be given back */

static uint32_t elf_table, elf_segments, elf_header, elf_hash_offset, elf_hash_size, elf_lowest, elf_highest;

static void
elf_segment(unsigned i, struct elf32_segment *segment)
{
	memcpy(segment, firmware + elf_table + i * sizeof(*segment), sizeof(*segment));
}

static bool
elf_loadable(const struct elf32_segment *segment)
{
	return segment->type == ELF_PT_LOAD && (segment->flags & MDT_TYPE_MASK) != MDT_TYPE_HASH && segment->memory_size != 0;
}

/* A file of /fw on the root file system, read whole into memory of ours (as hakios.adsp.c's). */
static const uint8_t *
file_at(const char *dir, const char *name, uint64_t *size)
{
	char path[128];
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint8_t *data;
	int left = 0, error;

	if (rootvnode == NULLVP) {
		return NULL;
	}
	snprintf(path, sizeof(path), "%s/%s", dir, name);
	if (vnode_lookup(path, 0, &vnode, context) != 0) {
		return NULL;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_data_size);
	if (vnode_getattr(vnode, &attributes, context) != 0 || attributes.va_data_size == 0 ||
	    attributes.va_data_size > FIRMWARE_MEMORY) {
		vnode_put(vnode);
		return NULL;
	}
	data = kalloc_data(attributes.va_data_size, Z_WAITOK);
	if (data == NULL) {
		vnode_put(vnode);
		return NULL;
	}
	error = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attributes.va_data_size, 0, UIO_SYSSPACE, 0,
	    vfs_context_ucred(context), &left, vfs_context_proc(context));
	vnode_put(vnode);
	if (error != 0 || left != 0) {
		say("video-s: %u: %s: read error %d, %d bytes left\n", step, path, error, left);
		kfree_data(data, attributes.va_data_size);
		return NULL;
	}
	*size = attributes.va_data_size;
	say("video-s: %u: %s: %llu bytes\n", step, path, *size);
	return data;
}

/* A 32-bit ELF of the kind mdt_loader.c takes, all in one file, that fits the memory reserved for it:
 * the small image's fw/ first (hakios.image.c), then /fw on the root, then video_path (the data volume,
 * where usbfs puts it). */
static bool
firmware_find(void)
{
	static const char name[] = "vpu33_4v.mbn";
	struct elf32_segment segment;
	uint16_t entry = 0, count = 0;
	uint32_t hash = 0;
	bool relocatable = false;

	firmware = hakios_image_file("fw", name, &firmware_size, NULL);
	if (firmware == NULL) {
		firmware_ours = true;
		firmware = file_at("/fw", name, &firmware_size);
	}
	if (firmware == NULL) {
		firmware = file_at(video_path, name, &firmware_size);
	}
	if (firmware == NULL) {
		firmware_ours = false;
		say("video-s: %u: NO %s in the small image, /fw or %s (fw-video/: the phone's /odm/firmware)\n", step, name,
		    video_path);
		return false;
	}
	if (firmware_size >= 52) {
		memcpy(&elf_table, firmware + 28, sizeof(elf_table));
		memcpy(&entry, firmware + 42, sizeof(entry));
		memcpy(&count, firmware + 44, sizeof(count));
	}
	elf_segments = count;
	if (firmware_size < 52 || memcmp(firmware, "\177ELF\1", 5) != 0 || entry != sizeof(segment) || count < 2 ||
	    (uint64_t)elf_table + count * sizeof(segment) > firmware_size) {
		say("video-s: %u: %s is not a 32-bit ELF with a table of segments\n", step, name);
		return false;
	}
	elf_lowest = ~0u;
	elf_highest = 0;
	for (unsigned i = 0; i < count; i++) {
		elf_segment(i, &segment);
		if (i > 0 && hash == 0 && (segment.flags & MDT_TYPE_MASK) == MDT_TYPE_HASH) {
			hash = i;
		}
		if (!elf_loadable(&segment)) {
			continue;
		}
		if ((uint64_t)segment.offset + segment.file_size > firmware_size || segment.file_size > segment.memory_size ||
		    segment.paddr + segment.memory_size < segment.paddr) {
			say("video-s: %u: segment %u is not all in the file\n", step, i);
			return false;
		}
		relocatable |= (segment.flags & MDT_RELOCATABLE) != 0;
		if (segment.paddr < elf_lowest) {
			elf_lowest = segment.paddr;
		}
		if (segment.paddr + segment.memory_size > elf_highest) {
			elf_highest = (segment.paddr + segment.memory_size + 4095) & ~4095u;
		}
	}
	elf_segment(0, &segment);
	elf_header = segment.file_size;
	if (segment.type == ELF_PT_LOAD || hash == 0 || elf_lowest >= elf_highest || !relocatable) {
		say("video-s: %u: not the layout of a signed, relocatable image\n", step);
		return false;
	}
	elf_segment(hash, &segment);
	elf_hash_size = segment.file_size;
	elf_hash_offset = (uint64_t)elf_header + elf_hash_size == firmware_size ? elf_header : segment.offset;
	if ((uint64_t)elf_hash_offset + elf_hash_size > firmware_size || elf_header > firmware_size ||
	    elf_highest - elf_lowest > FIRMWARE_MEMORY) {
		say("video-s: %u: the hashes are not in the file, or the image (%#x bytes) does not fit %#x\n", step,
		    elf_highest - elf_lowest, FIRMWARE_MEMORY);
		return false;
	}
	say("video-s: %u: %s: %u segments, an image of %#x bytes; header %u bytes, hashes %u at %#x\n", step, name, elf_segments,
	    elf_highest - elf_lowest, elf_header, elf_hash_size, elf_hash_offset);
	return true;
}

static void
firmware_forget(void)
{
	if (firmware != NULL && firmware_ours) {
		uint8_t *ours = __DECONST(uint8_t *, firmware);

		kfree_data(ours, firmware_size);
	}
	firmware = NULL;
	firmware_ours = false;
}

/* ---- step 2: power (the reference's :475-698) --------------------------------------------------------- */

static bool
gdsc_up(uint32_t at, const char *name)
{
	uint32_t last, value = reg_read(&vcc, at);

	value &= ~(GDSC_HW_CONTROL | GDSC_SW_OVERRIDE | GDSC_WAITS_MASK);
	reg_write(&vcc, at, value | GDSC_WAITS);
	reg_write(&vcc, at, (value | GDSC_WAITS) & ~GDSC_SW_COLLAPSE);
	settle();
	if (!wait_bits(&vcc, at + GDSC_CFG, GDSC_UP, GDSC_UP, 10000, &last)) {
		say("video-s: %u: %s DOES NOT COME ON (%#x, %#x)\n", step, name, reg_read(&vcc, at), last);
		return false;
	}
	reg_write(&vcc, at, reg_read(&vcc, at) | GDSC_RETAIN_FF);
	spin_us(1);
	say("video-s: %u: %s on (%#x, %#x)\n", step, name, reg_read(&vcc, at), last);
	return true;
}

static void
gdsc_down(uint32_t at, const char *name)
{
	uint32_t last;

	reg_write(&vcc, at, (reg_read(&vcc, at) & ~GDSC_HW_CONTROL) | GDSC_SW_COLLAPSE);
	settle();
	say("video-s: %s %s\n", name, wait_bits(&vcc, at + GDSC_CFG, GDSC_DOWN, GDSC_DOWN, 10000, &last) ?
	    "off" : "DOES NOT GO OFF");
}

static bool
branch_on(struct block *b, uint32_t at, bool wait, const char *name)
{
	uint32_t last = 0;

	reg_write(b, at, reg_read(b, at) | CBCR_ENABLE);
	settle();
	if (wait && !wait_bits(b, at, CBCR_OFF, 0, 2000, &last)) {
		say("video-s: %u: %s DOES NOT COME ON (%#x)\n", step, name, last);
		return false;
	}
	say("video-s: %u: %s on (%#x)\n", step, name, reg_read(b, at));
	return true;
}

static void
reset_pulse(struct block *b, uint32_t at, uint32_t us)
{
	reg_write(b, at, reg_read(b, at) | CBCR_ARES);
	settle();
	spin_us(us);
	reg_write(b, at, reg_read(b, at) & ~CBCR_ARES);
	settle();
}

/* PLL0's rates, Android's for this codec (videocc-pineapple): the codec runs at a third of it. Above 588 MHz it needs more of
 * MMCX and MXC, for which nothing here votes: boot-arg video_pll=MHZ, 588 without it. */
static const struct { uint32_t mhz, l, alpha; } pll_rates[] = {
	{ 588, 0x1e, 0xa000 }, { 900, 0x2e, 0xe000 }, { 1140, 0x3b, 0x6000 }, { 1305, 0x43, 0xf800 }, { 1440, 0x4b, 0 },
	{ 1600, 0x53, 0x5555 },
};

/* 588 MHz = 30.625 x 19.2 (Linux's configuration of it for SM8650), as clk_lucid_ole_pll_configure() and _enable() do it */
static bool
pll_up(void)
{
	uint32_t last, mhz = 588, rate = 0;

	PE_parse_boot_argn("video_pll", &mhz, sizeof(mhz));
	for (uint32_t i = 0; i < sizeof(pll_rates) / sizeof(pll_rates[0]); i++) {
		rate = pll_rates[i].mhz == mhz ? i : rate;
	}
	if ((pll_read(PLL_MODE) & (PLL_OUTCTRL | PLL_LOCK_DET)) == (PLL_OUTCTRL | PLL_LOCK_DET)) {
		say("video-s: %u: PLL0 runs already: left as it is\n", step);
		return true;
	}
	pll_write(PLL_L_VAL, pll_rates[rate].l | 0x44u << 16 | 0x44u << 24);
	pll_write(PLL_ALPHA_VAL, pll_rates[rate].alpha);
	pll_write(PLL_CONFIG_CTL, 0x20485699);
	pll_write(PLL_CONFIG_CTL_U, 0x00182261);
	pll_write(PLL_CONFIG_CTL_U1, 0x82aa299c);
	pll_write(PLL_TEST_CTL, 0);
	pll_write(PLL_TEST_CTL_U, 3);
	pll_write(PLL_TEST_CTL_U1, 0x9000);
	pll_write(PLL_TEST_CTL_U2, 0x34);
	pll_write(PLL_USER_CTL, 0);
	pll_write(PLL_USER_CTL_U, 5);
	pll_write(PLL_MODE, pll_read(PLL_MODE) & ~PLL_OUTCTRL);
	pll_write(PLL_OPMODE, 0);               /* standby */
	pll_write(PLL_MODE, pll_read(PLL_MODE) | PLL_RESET_N);
	pll_ours = true;
	pll_write(PLL_OPMODE, 1);               /* run */
	settle();
	if (!wait_bits(&vcc, VCC_PLL0 + PLL_MODE, PLL_LOCK_DET, PLL_LOCK_DET, 2000, &last)) {
		say("video-s: %u: PLL0 DOES NOT LOCK (%#x)\n", step, last);
		return false;
	}
	pll_write(PLL_USER_CTL, pll_read(PLL_USER_CTL) | PLL_OUT_MASK);
	pll_write(PLL_MODE, pll_read(PLL_MODE) | PLL_OUTCTRL);
	settle();
	say("video-s: %u: PLL0 locked at %u MHz (%#x)\n", step, pll_rates[rate].mhz, pll_read(PLL_MODE));
	return true;
}

static void
pll_down(void)
{
	if (!pll_ours) {
		return;
	}
	pll_write(PLL_MODE, pll_read(PLL_MODE) & ~PLL_OUTCTRL);
	pll_write(PLL_USER_CTL, pll_read(PLL_USER_CTL) & ~PLL_OUT_MASK);
	pll_write(PLL_OPMODE, 0);
	pll_write(PLL_MODE, pll_read(PLL_MODE) & ~PLL_RESET_N);
	pll_ours = false;
}

static bool
step_power(void)
{
	uint32_t last;

	announce("PLL0 at 588 MHz, the controller's domain, resets and clocks, the codec's domain and clock");
	if (!branch_on(&gcc, GCC_VIDEO_AHB, false, "GCC's video AHB") ||
	    !branch_on(&gcc, GCC_VIDEO_XO, false, "GCC's video XO")) {
		return false;
	}
	if (!branch_on(&vcc, VCC_AHB_CLK, false, "video_cc_ahb") ||
	    !branch_on(&vcc, VCC_XO_CLK, false, "video_cc_xo") ||
	    !branch_on(&vcc, VCC_SLEEP_CLK, false, "video_cc_sleep") || !pll_up()) {
		return false;
	}
	mvs0c_on = true;                        /* (from here on there is something to take back) */
	if (!gdsc_up(VCC_MVS0C_GDSC, "mvs0c's domain")) {
		return false;
	}
	reset_pulse(&gcc, GCC_VIDEO_AXI0, 1000);
	reset_pulse(&vcc, VCC_MVS0C_CLK, 1000);
	if (!branch_on(&gcc, GCC_VIDEO_AXI0, false, "GCC's video AXI 0") ||
	    !branch_on(&vcc, VCC_MVS0C_CLK, true, "mvs0c")) {
		return false;
	}
	/* the root on PLL0 now that a branch of it runs (see shennong_camera.c: an RCG takes nothing while none does) */
	reg_write(&vcc, VCC_MVS0_RCG + 4, (reg_read(&vcc, VCC_MVS0_RCG + 4) & ~0x71fu) | 1u << 8);
	reg_write(&vcc, VCC_MVS0_RCG, reg_read(&vcc, VCC_MVS0_RCG) | 1);
	settle();
	if (!wait_bits(&vcc, VCC_MVS0_RCG, 1, 0, 2000, &last)) {
		say("video-s: %u: THE ROOT DOES NOT TAKE PLL0 (%#x)\n", step, last);
		return false;
	}
	mvs0_on = true;
	if (!gdsc_up(VCC_MVS0_GDSC, "mvs0's domain") || !branch_on(&vcc, VCC_MVS0_CLK, false, "mvs0")) {
		return false;
	}
	clocks_show("powered");
	announce("the codec's registers: read for the first time");
	say("video-s: %u: controller: status %#x init %#x, interrupts %#x mask %#x, power %#x, TZ cpu %#x\n", step,
	    vidc_read(CTRL_STATUS), vidc_read(CTRL_INIT), vidc_read(INTR_STATUS), vidc_read(INTR_MASK),
	    vidc_read(CORE_POWER_STATUS), vidc_read(TZ_CPU_STATUS));
	announce("Android's presets and its NoC's error logger");
	for (unsigned i = 0; i < sizeof(presets) / sizeof(presets[0]); i++) {
		uint32_t was = vidc_read(presets[i].offset);

		vidc_write(presets[i].offset, (was & ~presets[i].mask) | (presets[i].value & presets[i].mask));
		settle();
		say("video-s: %u: preset %#07x: %#x -> %#x\n", step, presets[i].offset, was, vidc_read(presets[i].offset));
	}
	return true;
}

/* iris_vpu33_power_off_hardware() and _controller() (without the MVP NoC's reset, which the EVA block shares) */
static void
power_down(void)
{
	uint32_t last = 0;

	if (mvs0_on && mvs0c_on && !(reg_read(&vcc, VCC_MVS0C_CLK) & CBCR_OFF) &&
	    (reg_read(&vcc, VCC_MVS0C_GDSC + GDSC_CFG) & GDSC_UP) &&
	    (reg_read(&vcc, VCC_MVS0_GDSC + GDSC_CFG) & GDSC_UP)) {
		vidc_write(CORE_CLOCK_CONFIG, 0);
		for (unsigned i = 0; i < 4; i++) {
			if (!vidc_wait_bits(IDLE_STATUS + 4 * i, 0x400000, 0x400000, 20000, &last)) {
				say("video-s: pipe %u is not idle (%#x)\n", i, last);
			}
		}
		vidc_write(AON_NOC_LPI, vidc_read(AON_NOC_LPI) | 1);
		if (!vidc_wait_bits(AON_NOC_LPI + 4, 1, 1, 2000, &last)) {
			say("video-s: the codec's NoC does not go to low power (%#x)\n", last);
		}
		vidc_write(AON_NOC_LPI, vidc_read(AON_NOC_LPI) & ~1u);
	}
	if (mvs0_on) {
		reg_write(&vcc, VCC_MVS0_CLK, reg_read(&vcc, VCC_MVS0_CLK) & ~CBCR_ENABLE);
		gdsc_down(VCC_MVS0_GDSC, "mvs0's domain");
		mvs0_on = false;
	}
	if (mvs0c_on && !(reg_read(&vcc, VCC_MVS0C_CLK) & CBCR_OFF) &&
	    (reg_read(&vcc, VCC_MVS0C_GDSC + GDSC_CFG) & GDSC_UP)) {
		vidc_write(CPU_X2RPMH, 3);
		vidc_write(CPU_NOC_LPI, vidc_read(CPU_NOC_LPI) | 1);
		if (!vidc_wait_bits(CPU_NOC_LPI + 4, 1, 1, 2000, &last)) {
			say("video-s: the controller's NoC does not go to low power (%#x)\n", last);
		}
		vidc_write(DEBUG_BRIDGE_LPI, 0);
		(void)vidc_wait_bits(DEBUG_BRIDGE_LPI + 4, ~0u, 0, 2000, &last);
		vidc_write(TZ_AXI_CLOCK, 3);
		vidc_write(TZ_FIFO_RESET, 1);
		vidc_write(TZ_FIFO_RESET, 0);
		vidc_write(TZ_AXI_CLOCK, 0);
		settle();
	}
	if (mvs0c_on) {
		reset_pulse(&gcc, GCC_VIDEO_AXI0, 1000);
		reset_pulse(&vcc, VCC_MVS0C_CLK, 1000);
		reg_write(&vcc, VCC_MVS0C_CLK, reg_read(&vcc, VCC_MVS0C_CLK) & ~CBCR_ENABLE);
		gdsc_down(VCC_MVS0C_GDSC, "mvs0c's domain");
		reg_write(&gcc, GCC_VIDEO_AXI0, reg_read(&gcc, GCC_VIDEO_AXI0) & ~CBCR_ENABLE);
		mvs0c_on = false;
	}
	pll_down();
}

/* ---- step 3: the memory the firmware and we share (the reference's :700-1013) ------------------------- */

#define SHARED_BYTES            0x300000u       /* Android's SHARED_QSIZE */
#define SHARED_ADDRESS          0x30000000u     /* (non_secure_cb's addresses: 0x25800000 and on) */
#define HEAP_ADDRESS            0xc0000000u     /* step 7's buffers: scattered pages, seen as one piece by the codec */
#define HEAP_BYTES              0x08000000u     /* 128 MB */
#define SFR_OFFSET              0x2fd000u       /* what the firmware says of its own failure */
#define SFR_BYTES               4096u
#define QUEUES                  3               /* commands, messages, debug */
#define QUEUE_BYTES             (1024u * 50 * 16)
#define TABLE_HEADER            288u
#define QUEUE_HEADER            56u
#define TABLE_BYTES             (TABLE_HEADER + QUEUES * QUEUE_HEADER)

enum { Q_STATUS, Q_START, Q_TYPE, Q_SIZE, Q_PACKET, Q_DROPPED, Q_RX_WM, Q_TX_WM, Q_RX_REQ, Q_TX_REQ, Q_RX_IRQ, Q_TX_IRQ, Q_READ,
    Q_WRITE };

#define SMMU_PHYS               0x15000000UL
#define SMMU_SGFSR              0x048
#define SMMU_SGFSYNR1           0x054
#define SMMU_IDR0               0x020
#define SMMU_IDR1               0x024
#define SMMU_SMR(n)             (0x800 + 4 * (n))
#define SMMU_S2CR(n)            (0xc00 + 4 * (n))
#define SMMU_CBAR(n)            (4 * (n))
#define SMMU_CBAR_STAGE_1       (1u << 16 | 3u << 8 | 0xfu << 12)
#define SMMU_CBA2R(n)           (0x800 + 4 * (n))
#define SMMU_CB_SCTLR           0x00
#define SMMU_CB_TCR2            0x10
#define SMMU_CB_TTBR0           0x20
#define SMMU_CB_TTBR1           0x28
#define SMMU_CB_TCR             0x30
#define SMMU_CB_MAIR0           0x38
#define SMMU_CB_MAIR1           0x3c
#define SMMU_CB_FSR             0x58
#define SMMU_CB_FAR             0x60
#define SMMU_CB_FSYNR0          0x68
#define SMMU_CB_TLBIASID        0x610
#define SMMU_CB_TLBSYNC         0x7f0
#define SMMU_CB_TLBSTATUS       0x7f4
#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12)
#define SMMU_TCR_39_BITS        (25u | 1u << 8 | 1u << 10 | 3u << 12 | 1u << 23)
#define SMMU_TCR2               (1u | 1u << 4 | 7u << 15)
#define SMMU_MAIR0              0xf404ff44
#define SMMU_FSR_ALL            0xc00001fe
#define VIDEO_PTE               (3ull | 1ull << 6 | 2ull << 8 | 1ull << 10 | 1ull << 11)       /* shennong_camera.c's */

#define STREAMS                 2
static const uint32_t streams[STREAMS] = { 0x1940, 0x1947 };    /* non_secure_cb, non_secure_pixel_cb; masks 0 */
static uint32_t smmu_match[STREAMS] = { ~0u, ~0u }, smmu_old_smr[STREAMS], smmu_old_s2cr[STREAMS], smmu_context;
static struct block smmu = { "smmu", SMMU_PHYS, 0x1000 };
static struct block smmu_second = { "smmu registers", 0, 0x1000 };
static struct block smmu_ctx = { "smmu context", 0, 0x1000 };
static vm_offset_t page_tables, shared_cached, shared, heap;
static uint64_t shared_phys;
static uint64_t *session_second;        /* the second-level table of the addresses from HEAP_ADDRESS on: the sessions' */

static void
clean_range(vm_offset_t from, uint64_t bytes)
{
	for (vm_offset_t line = from & ~63ul; line < from + bytes; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	settle();
}

static void
shared_write(uint32_t offset, uint32_t value)
{
	*(volatile uint32_t *)(shared + offset) = value;
}

static void
queue_write(unsigned q, unsigned word, uint32_t value)
{
	shared_write(TABLE_HEADER + q * QUEUE_HEADER + 4 * word, value);
}

static bool
smmu_put(struct block *b, uint32_t offset, uint32_t value, uint32_t check)
{
	reg_write(b, offset, value);
	if ((reg_read(b, offset) & check) != (value & check)) {
		say("video-s: %u: SMMU %#x <- %#x, but it reads %#x\n", step, offset, value, reg_read(b, offset));
		return false;
	}
	return true;
}

static bool
smmu_find(void)
{
	bool used[256] = { false };
	uint32_t idr0 = reg_read(&smmu, SMMU_IDR0), idr1 = reg_read(&smmu, SMMU_IDR1);
	uint32_t page = idr1 >> 31 ? 0x10000 : 0x1000, pages = 2u << (idr1 >> 28 & 7);

	smmu_match[0] = smmu_match[1] = ~0u;
	if (reg_read(&smmu, 0) & 1u << 3) {
		say("video-s: %u: the SMMU numbers its streams with 16 bits, which nothing here is written for\n", step);
		return false;
	}
	for (uint32_t n = 0; n < (idr0 & 0xff) && SMMU_SMR(n) < 0xc00; n++) {   /* (never past idr0's count) */
		uint32_t smr = reg_read(&smmu, SMMU_SMR(n)), s2cr = reg_read(&smmu, SMMU_S2CR(n));

		if (smr >> 31) {
			used[s2cr & 0xff] = true;
			for (unsigned i = 0; i < STREAMS; i++) {
				if ((((smr & 0x7fff) ^ streams[i]) & ~(smr >> 16 & 0x7fff)) == 0) {
					say("video-s: %u: SMMU match register %u (%#x, s2cr %#x) is somebody's for stream %#x: left alone\n",
					    step, n, smr, s2cr, streams[i]);
					smmu_match[0] = smmu_match[1] = ~0u;   /* (nothing was written: nothing to put back) */
					return false;
				}
			}
			continue;
		}
		for (unsigned i = 0; i < STREAMS; i++) {
			if (smmu_match[i] == ~0u) {
				smmu_match[i] = n;
				smmu_old_smr[i] = smr;
				smmu_old_s2cr[i] = s2cr;
				break;
			}
		}
	}
	for (smmu_context = 0; smmu_context < (idr1 & 0xff) && used[smmu_context]; smmu_context++) {
	}
	if (smmu_match[1] == ~0u || smmu_context >= (idr1 & 0xff)) {
		say("video-s: %u: the SMMU has no match registers or context left\n", step);
		smmu_match[0] = smmu_match[1] = ~0u;
		return false;
	}
	smmu_second.phys = SMMU_PHYS + page;
	smmu_ctx.phys = SMMU_PHYS + (pages + smmu_context) * page;
	if (reg_read(&smmu_ctx, SMMU_CB_SCTLR) & 1) {
		say("video-s: %u: SMMU context %u is on although no stream uses it: somebody's\n", step, smmu_context);
		smmu_match[0] = smmu_match[1] = ~0u;
		return false;
	}
	return true;
}

static void
smmu_faults(void)
{
	uint32_t status, global;

	if (smmu_match[0] == ~0u || smmu_ctx.phys == 0) {
		return;
	}
	status = reg_read(&smmu_ctx, SMMU_CB_FSR);
	global = reg_read(&smmu, SMMU_SGFSR);
	if ((status & SMMU_FSR_ALL) == 0) {
		say("video-s: the SMMU has refused the codec nothing (context %u; global status %#x, stream %#x)\n", smmu_context,
		    global, reg_read(&smmu, SMMU_SGFSYNR1));
		return;
	}
	say("video-s: THE SMMU HAS REFUSED A REQUEST: context %u status %#x, address %#llx, syndrome %#x; global %#x, stream %#x\n",
	    smmu_context, status, (uint64_t)reg_read(&smmu_ctx, SMMU_CB_FAR + 4) << 32 | reg_read(&smmu_ctx, SMMU_CB_FAR),
	    reg_read(&smmu_ctx, SMMU_CB_FSYNR0), global, reg_read(&smmu, SMMU_SGFSYNR1));
	reg_write(&smmu_ctx, SMMU_CB_FSR, SMMU_FSR_ALL);
}

static bool
smmu_up(void)
{
	uint64_t *root, *second, table_root;
	uint32_t thirds = (SHARED_BYTES + 0x1fffff) >> 21, heap_thirds = HEAP_BYTES >> 21, last;
	uint32_t tables = 2 + thirds + 1 + heap_thirds;
	bool ok;

	if (page_tables == 0 && kmem_alloc_contig(kernel_map, &page_tables, round_page(tables * 4096), PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		page_tables = 0;
		say("video-s: %u: no memory for page tables\n", step);
		return false;
	}
	lck_mtx_lock(&hakios_smmu_lock);
	if (!smmu_find()) {
		lck_mtx_unlock(&hakios_smmu_lock);
		return false;
	}
	root = (uint64_t *)page_tables;
	second = (uint64_t *)(page_tables + 4096);
	root[SHARED_ADDRESS >> 30 & 0x1ff] = kvtophys((vm_offset_t)second) | 3;
	for (uint32_t t = 0; t < thirds; t++) {
		uint64_t *third = (uint64_t *)(page_tables + (2 + t) * 4096);

		second[(SHARED_ADDRESS >> 21 & 0x1ff) + t] = kvtophys((vm_offset_t)third) | 3;
		for (uint32_t p = 0; p < 512 && t * 512 + p < SHARED_BYTES >> 12; p++) {
			third[p] = (shared_phys + 4096ull * (t * 512 + p)) | VIDEO_PTE;
		}
	}
	session_second = (uint64_t *)(page_tables + (2 + thirds) * 4096);
	root[HEAP_ADDRESS >> 30 & 0x1ff] = kvtophys((vm_offset_t)session_second) | 3;
	if (heap != 0) {
		uint64_t *heap_second = session_second;

		for (uint32_t t = 0; t < heap_thirds; t++) {
			uint64_t *third = (uint64_t *)(page_tables + (3 + thirds + t) * 4096);

			heap_second[(HEAP_ADDRESS >> 21 & 0x1ff) + t] = kvtophys((vm_offset_t)third) | 3;
			for (uint32_t p = 0; p < 512; p++) {
				third[p] = kvtophys(heap + 4096ull * (t * 512 + p)) | VIDEO_PTE;
			}
		}
	}
	clean_range(page_tables, tables * 4096ull);
	table_root = kvtophys(page_tables) | (uint64_t)smmu_context << 48;
	say("video-s: %u: SMMU: context %u, %u KB at %#x; match registers %u and %u for streams %#x and %#x\n", step,
	    smmu_context, SHARED_BYTES >> 10, SHARED_ADDRESS, smmu_match[0], smmu_match[1], streams[0], streams[1]);
	ok = smmu_put(&smmu_ctx, SMMU_CB_SCTLR, 0, ~0u) && smmu_put(&smmu_second, SMMU_CBA2R(smmu_context), 1, 1) &&
	    smmu_put(&smmu_second, SMMU_CBAR(smmu_context), SMMU_CBAR_STAGE_1, 0x30000) &&
	    smmu_put(&smmu_ctx, SMMU_CB_TCR2, SMMU_TCR2, 0) && smmu_put(&smmu_ctx, SMMU_CB_TCR, SMMU_TCR_39_BITS, ~0u) &&
	    smmu_put(&smmu_ctx, SMMU_CB_TTBR0, (uint32_t)table_root, ~0u) &&
	    smmu_put(&smmu_ctx, SMMU_CB_TTBR0 + 4, (uint32_t)(table_root >> 32), ~0u) &&
	    smmu_put(&smmu_ctx, SMMU_CB_TTBR1, 0, ~0u) && smmu_put(&smmu_ctx, SMMU_CB_TTBR1 + 4, 0, ~0u) &&
	    smmu_put(&smmu_ctx, SMMU_CB_MAIR0, SMMU_MAIR0, ~0u) && smmu_put(&smmu_ctx, SMMU_CB_MAIR1, 0, ~0u);
	if (ok) {
		reg_write(&smmu_ctx, SMMU_CB_FSR, SMMU_FSR_ALL);
		reg_write(&smmu_ctx, SMMU_CB_TLBIASID, smmu_context);
		reg_write(&smmu_ctx, SMMU_CB_TLBSYNC, 1);
		ok = wait_bits(&smmu_ctx, SMMU_CB_TLBSTATUS, 1, 0, 10000, &last);
	}
	ok = ok && smmu_put(&smmu_ctx, SMMU_CB_SCTLR, SMMU_SCTLR_ON, 1);
	for (unsigned i = 0; ok && i < STREAMS; i++) {
		ok = smmu_put(&smmu, SMMU_S2CR(smmu_match[i]), smmu_context, 0x300ff) &&
		    smmu_put(&smmu, SMMU_SMR(smmu_match[i]), 1u << 31 | streams[i], ~0u);
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	return ok;
}

static void
smmu_down(void)
{
	uint32_t last;

	if (smmu_match[0] == ~0u) {
		return;
	}
	smmu_faults();
	if (!leaving) {
		lck_mtx_lock(&hakios_smmu_lock);
	}
	for (unsigned i = 0; i < STREAMS; i++) {
		reg_write(&smmu, SMMU_SMR(smmu_match[i]), smmu_old_smr[i]);
		reg_write(&smmu, SMMU_S2CR(smmu_match[i]), smmu_old_s2cr[i]);
		smmu_match[i] = ~0u;
	}
	if (smmu_ctx.phys != 0) {
		reg_write(&smmu_ctx, SMMU_CB_SCTLR, 0);
		reg_write(&smmu_ctx, SMMU_CB_TLBIASID, smmu_context);
		reg_write(&smmu_ctx, SMMU_CB_TLBSYNC, 1);
		(void)wait_bits(&smmu_ctx, SMMU_CB_TLBSTATUS, 1, 0, 10000, &last);
	}
	if (!leaving) {
		lck_mtx_unlock(&hakios_smmu_lock);
	}
}

/* (clean and forget: what the codec is to read is out of this cache, what it wrote is read from memory) */
static void
heap_flush(uint32_t offset, uint32_t size)
{
	for (vm_offset_t line = (heap + offset) & ~63ul; line < heap + offset + size; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	settle();
}

static bool
step_memory(void)
{
	announce("3 MB for the queues, and the SMMU");
	if (shared == 0) {
		/* (in one piece and seen without this processor's cache, as lx_os_radio_memory() does it) */
		if (kmem_alloc_contig(kernel_map, &shared_cached, SHARED_BYTES, PAGE_MASK, 0, 0,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			say("video-s: %u: no %u bytes of memory in one piece\n", step, SHARED_BYTES);
			return false;
		}
		shared_phys = kvtophys(shared_cached);
		clean_range(shared_cached, SHARED_BYTES);
		shared = ml_io_map_unmappable(shared_phys, SHARED_BYTES, VM_WIMG_WCOMB);
		if (shared == 0) {
			say("video-s: %u: the shared memory cannot be mapped uncached\n", step);
			return false;
		}
	}
	if (last_step >= 7 && heap == 0) {
		/* (zeroed and cleaned out of the cache: the codec goes past it) */
		if (kmem_alloc(kernel_map, &heap, HEAP_BYTES, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
		    KERN_SUCCESS) {
			heap = 0;
			say("video-s: %u: no %u MB for the frames: step 7 cannot be done\n", step, HEAP_BYTES >> 20);
		} else {
			heap_flush(0, HEAP_BYTES);
		}
	}
	for (uint32_t i = 0; i < TABLE_BYTES; i += 4) {
		shared_write(i, 0);
	}
	shared_write(4, TABLE_BYTES);           /* (version 0) */
	shared_write(8, TABLE_HEADER);          /* the first queue's header */
	shared_write(12, QUEUE_HEADER);
	shared_write(16, QUEUES);
	shared_write(20, QUEUES);               /* active */
	for (unsigned q = 0; q < QUEUES; q++) {
		queue_write(q, Q_STATUS, 1);
		queue_write(q, Q_START, SHARED_ADDRESS + TABLE_BYTES + q * QUEUE_BYTES);
		queue_write(q, Q_TYPE, 0x01010000u | q);
		queue_write(q, Q_SIZE, QUEUE_BYTES / 4);
		queue_write(q, Q_RX_WM, 1);
		queue_write(q, Q_TX_WM, 1);
		queue_write(q, Q_RX_REQ, q != 2);  /* (no interrupt for the debug queue's) */
	}
	shared_write(SFR_OFFSET, SFR_BYTES);
	settle();
	return smmu_up();
}

/* ---- step 4: the firmware, by TrustZone (the reference's :1015-1167) -------------------------- */

#define SCM_64                  (1ull << 30)
#define SCM_SIP                 (2ull << 24)
#define SCM_CALL(service, command) ((uint64_t)(service) << 8 | (command))
#define SCM_PAS_INIT_IMAGE      SCM_CALL(2, 1)
#define SCM_PAS_MEM_SETUP       SCM_CALL(2, 2)
#define SCM_PAS_AUTH_AND_RESET  SCM_CALL(2, 5)
#define SCM_PAS_SHUTDOWN        SCM_CALL(2, 6)
#define SCM_VIDEO_VAR           SCM_CALL(0xc, 8)
#define SCM_ONE_VALUE           1
#define SCM_THREE_VALUES        3
#define SCM_FOUR_VALUES         4
#define SCM_VALUE_AND_BUFFER    (2 | 2 << 6)
#define SCM_INTERRUPTED         1
#define PAS_VIDEO               9

static bool firmware_started;
static vm_offset_t metadata;

/* A call to TrustZone, as hakios.adreno.c's and hakios.mpss.c's are: the SMC, with the "interrupted"
 * ones made again (the hypervisor passes it on; qcom_scm-smc.c's convention). Up to four values. */
static int32_t
scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third,
    uint64_t fourth, uint64_t *answer)
{
	uint64_t session = 0;

	function |= SCM_64 | SCM_SIP;
	say("video-s: %u: about to ask TrustZone %s: smc %#llx (%#llx, %#llx, %#llx, %#llx)\n", step, what, function, first,
	    second, third, fourth);
	for (int i = 0; i < 20000; i++) {
		if (i > 0) {
			spin_us(50);
		}
		register uint64_t x0 __asm__("x0") = i == 0 ? function : SCM_INTERRUPTED;
		register uint64_t x1 __asm__("x1") = arguments;
		register uint64_t x2 __asm__("x2") = first;
		register uint64_t x3 __asm__("x3") = second;
		register uint64_t x4 __asm__("x4") = third;
		register uint64_t x5 __asm__("x5") = fourth;
		register uint64_t x6 __asm__("x6") = session;
		register uint64_t x7 __asm__("x7") = 0;

		__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6),
		    "+r" (x7) : : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		session = x6;
		if (x0 != SCM_INTERRUPTED) {
			say("video-s: %u: TrustZone returns %d, answer %#llx\n", step, (int32_t)x0, x1);
			*answer = x1;
			return (int32_t)x0;
		}
	}
	say("video-s: %u: TrustZone keeps saying the call was interrupted\n", step);
	return -1;
}

static bool
firmware_stop(void)
{
	uint64_t answer = ~0ull;
	bool down = scm("to shut the video firmware down", SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_VIDEO, 0, 0, 0, &answer) == 0 &&
	    answer == 0;

	firmware_started = false;
	return down;
}

static bool
step_firmware(void)
{
	struct elf32_segment segment;
	uint64_t answer = ~0ull;
	uint32_t size = elf_header + elf_hash_size;
	volatile uint8_t *memory;

	announce("ask TrustZone to give up a video firmware that a kernel before this one may have left");
	say("video-s: %u: %s\n", step, firmware_stop() ? "it has given up what it had (it says so with none, too)" :
	    "IT DOES NOT: gone on with all the same");
	announce("the firmware's header and hashes to TrustZone, its 8 MB written, then authenticated and started");
	if (metadata == 0 && kmem_alloc_contig(kernel_map, &metadata, round_page(size), PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		metadata = 0;
		say("video-s: %u: no memory\n", step);
		return false;
	}
	memcpy((void *)metadata, firmware, elf_header);
	memcpy((void *)(metadata + elf_header), firmware + elf_hash_offset, elf_hash_size);
	for (vm_offset_t line = metadata; line < metadata + size; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	settle();
	if (scm("to take the firmware's signature", SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_VIDEO, kvtophys(metadata), 0,
	    0, &answer) != 0 || answer != 0) {
		say("video-s: %u: TRUSTZONE DOES NOT TAKE THE SIGNATURE\n", step);
		return false;
	}
	if (scm("where the firmware will be", SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_VIDEO, FIRMWARE_PHYS,
	    elf_highest - elf_lowest, 0, &answer) != 0 || answer != 0) {
		say("video-s: %u: TRUSTZONE DOES NOT TAKE THE PLACE\n", step);
		return false;
	}
	memory = (volatile uint8_t *)ml_io_map_unmappable(FIRMWARE_PHYS, FIRMWARE_MEMORY, VM_WIMG_WCOMB);
	if (memory == NULL) {
		say("video-s: %u: the firmware's memory cannot be mapped\n", step);
		return false;
	}
	for (uint32_t b = 0; b < FIRMWARE_MEMORY; b += 8) {
		*(volatile uint64_t *)(uintptr_t)(memory + b) = 0;
	}
	for (unsigned i = 0; i < elf_segments; i++) {
		elf_segment(i, &segment);
		if (!elf_loadable(&segment)) {
			continue;
		}
		for (uint32_t b = 0; b < segment.file_size; b++) {
			memory[segment.paddr - elf_lowest + b] = firmware[segment.offset + b];
		}
	}
	settle();
	ml_io_unmap((vm_offset_t)memory, FIRMWARE_MEMORY);
	say("video-s: %u: the image is written\n", step);
	sleep_ms(pause_ms);
	firmware_started = true;
	if (scm("to authenticate the video firmware and start it", SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_VIDEO, 0, 0, 0,
	    &answer) != 0 || answer != 0) {
		firmware_started = false;
		say("video-s: %u: TRUSTZONE DOES NOT AUTHENTICATE IT\n", step);
		return false;
	}
	say("video-s: %u: TRUSTZONE HAS AUTHENTICATED THE VIDEO FIRMWARE AND STARTED IT\n", step);
	if (scm("to take the video's address ranges", SCM_VIDEO_VAR, SCM_FOUR_VALUES, 0, 0x25800000, 0x01000000, 0x24800000,
	    &answer) != 0 || answer != 0) {
		say("video-s: %u: TRUSTZONE DOES NOT TAKE THE ADDRESS RANGES\n", step);
		return false;
	}
	return true;
}

/* ---- step 5: the controller (the reference's :1169-1224) ---------------------------------------- */

static void
controller_show(void)
{
	char text[128];

	say("video-s: %u: controller: status %#x init %#x, interrupts %#x, TZ cpu %#x, power %#x; NoC error %#x %#x %#x\n", step,
	    vidc_read(CTRL_STATUS), vidc_read(CTRL_INIT), vidc_read(INTR_STATUS), vidc_read(TZ_CPU_STATUS),
	    vidc_read(CORE_POWER_STATUS), vidc_read(0x1a020), vidc_read(0x1a024), vidc_read(0x1a028));
	for (unsigned i = 0; i < sizeof(text) - 1; i++) {
		uint32_t word = *(volatile uint32_t *)(shared + SFR_OFFSET + 4 + (i & ~3u));
		char c = (char)(word >> 8 * (i & 3));

		text[i] = c >= ' ' && c < 127 ? c : 0;
		if (text[i] == 0) {
			break;
		}
	}
	text[sizeof(text) - 1] = 0;
	say("video-s: the firmware's word on its failure: \"%s\"\n", text);
	smmu_faults();
}

static bool
step_boot(void)
{
	uint32_t status = 0;
	uint64_t began;

	announce("the queues' address to the controller, and its start");
	vidc_write(UC_REGION_ADDR, SHARED_ADDRESS);
	vidc_write(UC_REGION_SIZE, SHARED_BYTES);
	vidc_write(QTBL_ADDR, SHARED_ADDRESS);
	vidc_write(QTBL_INFO, 1);
	vidc_write(SFR_ADDR, SHARED_ADDRESS + SFR_OFFSET + 1);    /* (+ 1: the architecture, "LX") */
	settle();
	vidc_write(CTRL_INIT, 1);
	settle();
	began = now_us();
	do {
		status = vidc_read(CTRL_STATUS);
		spin_us(50);
	} while (status == 0 && now_us() - began < 200000);
	say("video-s: %u: controller status %#x after %llu us\n", step, status, now_us() - began);
	if ((status & 1) == 0 || (status & 0xfe) != 0) {        /* (ready, and none of CTRL_ERROR_STATUS__M) */
		say("video-s: %u: THE CONTROLLER DOES NOT SAY READY\n", step);
		controller_show();
		return false;
	}
	say("video-s: %u: THE VIDEO CONTROLLER HAS BOOTED ITS FIRMWARE\n", step);
	vidc_write(CPU_H2X_ENABLE, 1);
	vidc_write(CPU_X2RPMH, 0);
	settle();
	return true;
}

/* ---- step 6: the first commands (the reference's :1226-1439) ------------------------------------- */

#define HFI_CMD_INIT            0x01000001u
#define HFI_PROP_IMAGE_VERSION  0x03000001u
#define HFI_PROP_UBWC_FIRST     0x03000003u     /* channels, MAL, highest bank bit, swizzle 1, 2, 3, spreading */
#define HFI_INTR                1u
#define HFI_RESPONSE            2u
#define HFI_KEEP                4u
#define HFI_GET                 8u
#define HFI_U32                 1u

static uint32_t packet[256], packet_words, packet_ids, header_ids;

static void
packet_begin(void)
{
	bzero(packet, sizeof(packet));
	packet_words = 8;
	packet[0] = 4 * packet_words;
	packet[2] = header_ids++;
}

static void
packet_put(uint32_t type, uint32_t flags, uint32_t port, uint32_t info, const uint32_t *words, uint32_t count)
{
	uint32_t *p = &packet[packet_words];

	if (packet_words + 8 + count > sizeof(packet) / 4) {
		return;
	}
	p[0] = 4 * (8 + count);
	p[1] = type;
	p[2] = flags;
	p[3] = info;
	p[4] = port;
	p[5] = packet_ids++;
	memcpy(&p[8], words, 4 * count);
	packet_words += 8 + count;
	packet[0] = 4 * packet_words;
	packet[7]++;
}

static void
packet_add(uint32_t type, uint32_t flags, bool value, uint32_t payload)
{
	uint32_t *p = &packet[packet_words], words = 8 + (value ? 1 : 0);

	p[0] = 4 * words;
	p[1] = type;
	p[2] = flags;
	p[3] = value ? HFI_U32 : 0;
	p[5] = packet_ids++;
	if (value) {
		p[8] = payload;
	}
	packet_words += words;
	packet[0] = 4 * packet_words;
	packet[7]++;
}

static uint32_t
queue_read(unsigned q, unsigned word)
{
	return *(volatile uint32_t *)(shared + TABLE_HEADER + q * QUEUE_HEADER + 4 * word);
}

static bool
command_send(void)
{
	uint32_t total = QUEUE_BYTES / 4, at = queue_read(0, Q_WRITE), read = queue_read(0, Q_READ);
	uint32_t space = at >= read ? total - (at - read) : read - at;

	if (space <= packet_words || at >= total) {
		say("video-s: %u: the command queue is full\n", step);
		return false;
	}
	for (uint32_t i = 0; i < packet_words; i++) {
		shared_write(TABLE_BYTES + 4 * ((at + i) % total), packet[i]);
	}
	shared_write(TABLE_HEADER + 4 * Q_TX_REQ, 0);
	settle();
	shared_write(TABLE_HEADER + 4 * Q_WRITE, (at + packet_words) % total);
	settle();
	vidc_write(CPU_SOFTINT, 1);
	settle();
	return true;
}

static uint32_t answer[1024];

/* A packet of queue q (1: messages, 2: debug) into answer; its words, 0 for none. */
static uint32_t
queue_take(unsigned q)
{
	uint32_t total = QUEUE_BYTES / 4, read = queue_read(q, Q_READ), write = queue_read(q, Q_WRITE), words;

	if (read == write || read >= total || write >= total) {
		return 0;
	}
	words = *(volatile uint32_t *)(shared + TABLE_BYTES + q * QUEUE_BYTES + 4 * read) / 4;
	if (words == 0 || words > sizeof(answer) / 4) {
		say("video-s: %u: queue %u has a packet of %u words: emptied\n", step, q, words);
		shared_write(TABLE_HEADER + q * QUEUE_HEADER + 4 * Q_READ, write);
		settle();
		return 0;
	}
	for (uint32_t i = 0; i < words; i++) {
		answer[i] = *(volatile uint32_t *)(shared + TABLE_BYTES + q * QUEUE_BYTES + 4 * ((read + i) % total));
	}
	settle();
	shared_write(TABLE_HEADER + q * QUEUE_HEADER + 4 * Q_READ, (read + words) % total);
	settle();
	return words;
}

static void
debug_show(void)
{
	uint32_t words;

	for (unsigned n = 0; n < 40 && (words = queue_take(2)) != 0; n++) {
		char *text = (char *)&answer[4];        /* (after struct hfi_debug_header: size, level, two reserved) */
		uint32_t bytes = words > 4 ? 4 * (words - 4) : 0;

		for (uint32_t i = 0; i < bytes; i++) {
			if (text[i] == 0 || text[i] == '\n') {
				bytes = i;
			} else if (text[i] < ' ' || text[i] > 126) {
				text[i] = '.';
			}
		}
		say("video-s: the firmware says: %.*s\n", (int)(bytes > 300 ? 300 : bytes), text);
	}
}

/* Wait for the answer to a packet of type; its payload's place in answer, 0 for none; a refusal is said. */
static uint32_t
answer_wait(uint32_t type, uint32_t ms, bool *good)
{
	uint64_t until = now_us() + ms * 1000ull;
	uint32_t found = 0, words;

	*good = false;
	while (found == 0 && now_us() < until) {
		words = queue_take(1);
		if (words == 0) {
			sleep_ms(1);
			continue;
		}
		vidc_write(CPU_A2H_CLEAR, 1);
		say("video-s: %u: a message of %u words: session %#x, header %u, %u packets\n", step, words, answer[1], answer[2],
		    answer[7]);
		for (uint32_t at = 8, n = 0; n < answer[7] && at + 8 <= words && answer[at] >= 32; n++) {
			say("video-s: %u:   packet type %#x flags %#x payload type %#x id %u, %u bytes: %#x %#x %#x %#x\n", step,
			    answer[at + 1], answer[at + 2], answer[at + 3], answer[at + 5], answer[at],
			    at + 8 < words ? answer[at + 8] : 0, at + 9 < words ? answer[at + 9] : 0,
			    at + 10 < words ? answer[at + 10] : 0, at + 11 < words ? answer[at + 11] : 0);
			if (answer[at + 1] == type) {
				found = at + 8;
				*good = (answer[at + 2] & 1) != 0 && (answer[at + 2] & 0xc) == 0;
				return found;
			}
			at += answer[at] / 4;
		}
	}
	return found;
}

static bool
step_ask(void)
{
	/* ubwc_config_pineapple: 8 channels, MAL 32, highest bank bit 16, swizzle 0 1 1, spreading 1 */
	static const uint32_t ubwc[] = { 8, 32, 16, 0, 1, 1, 1 };
	bool good;
	uint32_t at;

	announce("SYSTEM_INIT through the command queue");
	packet_begin();
	packet_add(HFI_CMD_INIT, HFI_RESPONSE | HFI_INTR | HFI_KEEP, true, 1);
	for (unsigned i = 0; i < sizeof(ubwc) / sizeof(ubwc[0]); i++) {
		packet_add(HFI_PROP_UBWC_FIRST + i, 0, true, ubwc[i]);
	}
	if (!command_send()) {
		return false;
	}
	at = answer_wait(HFI_CMD_INIT, 2000, &good);
	debug_show();
	say("video-s: %u: SYSTEM_INIT: %s\n", step, at == 0 ? "NO ANSWER in 2 s" : good ? "ANSWERED: SUCCESS" : "REFUSED");
	if (at == 0 || !good) {
		say("video-s: %u: the queues: commands read %u written %u, messages read %u written %u\n", step,
		    queue_read(0, Q_READ), queue_read(0, Q_WRITE), queue_read(1, Q_READ), queue_read(1, Q_WRITE));
		controller_show();
		return false;
	}
	packet_begin();
	packet_add(HFI_PROP_IMAGE_VERSION, HFI_RESPONSE | HFI_INTR | HFI_GET, false, 0);
	if (!command_send()) {
		return false;
	}
	at = answer_wait(HFI_PROP_IMAGE_VERSION, 2000, &good);
	if (at != 0) {
		char text[129];
		uint32_t length = answer[at - 8] - 32;

		length = length > 128 ? 128 : length;
		memcpy(text, &answer[at], length);
		text[length] = 0;
		for (uint32_t i = 0; i < length; i++) {
			if (text[i] != 0 && (text[i] < ' ' || text[i] > 126)) {
				text[i] = '.';
			}
		}
		say("video-s: %u: THE VIDEO FIRMWARE IS %s\n", step, text);
	} else {
		say("video-s: %u: no answer about the image's version\n", step);
	}
	debug_show();
	smmu_faults();
	return true;
}

/* ---- step 7: ten frames encoded (the reference's :1441-1796) -------------------------------------- */

#define HFI_CMD_OPEN            0x01000003u
#define HFI_CMD_CLOSE           0x01000004u
#define HFI_CMD_START           0x01000005u
#define HFI_CMD_STOP            0x01000006u
#define HFI_CMD_BUFFER          0x01000009u
#define HFI_CMD_SUBSCRIBE       0x0100000bu
#define HFI_PROP_STRIDE         0x03000104u     /* HFI_PROP_LINEAR_STRIDE_SCANLINE */
#define HFI_STRUCTURE           5u
#define HFI_ARRAY               0xbu
#define PORT_NONE               0u
#define PORT_BITSTREAM          1u
#define PORT_RAW                2u
#define BUF_BITSTREAM           1u
#define BUF_RAW                 2u
#define CB_NON_SECURE           0x200u
#define CB_PIXEL                0x2000u
#define ENC_SESSION             0x5e551001u
#define ENC_WIDTH               3840u
#define ENC_HEIGHT              2160u
#define ENC_SCANLINES           2176u
#define ENC_STRIDE              ENC_WIDTH
#define ENC_RAW_BYTES           (ENC_STRIDE * ENC_SCANLINES * 3 / 2)
#define ENC_OUT_BYTES           0x779000u
#define ENC_OUTS                3
#define ENC_RAWS                2
#define ENC_FRAMES              10

/* Android's properties of a 4K30 HEVC encode, in its order (vidc/out/4k30.txt, HFI headers 1199..1243) */
static const struct { uint32_t type, port, info, words, value[2]; } enc_properties[] = {
	{ 0x3000100, 0, 0x9, 1, { 0x4 } },
	{ 0x3000102, 0, 0x1, 1, { 0x0 } },
	{ 0x3000103, 1, 0xa, 1, { 0xf000880 } },
	{ 0x3000105, 1, 0xd, 2, { 0x0, 0x10 } },
	{ 0x3000157, 1, 0x1, 1, { 0x0 } },
	{ 0x300012a, 1, 0x9, 1, { 0x0 } },
	{ 0x3000138, 1, 0x9, 1, { 0x1 } },
	{ 0x3000139, 1, 0x1, 1, { 0x1 } },
	{ 0x3000146, 1, 0x1, 1, { 0x1d } },
	{ 0x3000147, 1, 0x1, 1, { 0x0 } },
	{ 0x300017f, 1, 0x1, 1, { 0x0 } },
	{ 0x3000107, 1, 0x9, 1, { 0x0 } },
	{ 0x300013b, 1, 0x1, 1, { 0x24b76a0 } },
	{ 0x300017d, 1, 0x1, 1, { 0x0 } },
	{ 0x300012c, 1, 0x1, 1, { 0x1 } },
	{ 0x300014e, 1, 0x9, 1, { 0x0 } },
	{ 0x3000106, 0, 0x1, 1, { 0x1 } },
	{ 0x300010b, 0, 0x1, 1, { 0x4 } },
	{ 0x300013a, 1, 0xa, 1, { 0xc0c01 } },
	{ 0x3000129, 1, 0xa, 1, { 0x60600 } },
	{ 0x3000109, 1, 0x9, 1, { 0x1 } },
	{ 0x3000108, 1, 0x9, 1, { 0xffffffff } },
	{ 0x3000151, 1, 0x1, 1, { 0x0 } },
	{ 0x3000157, 1, 0x1, 1, { 0x0 } },
	{ 0x3000145, 2, 0x9, 1, { 0x2 } },
	{ 0x300017b, 1, 0x9, 1, { 0x4 } },
	{ 0x3000149, 1, 0x9, 1, { 0xc } },
	{ 0x300014b, 1, 0x1, 1, { 0x0 } },
	{ 0x300014c, 1, 0x9, 1, { 0x0 } },
	{ 0x300014c, 1, 0x9, 1, { 0x0 } },
	{ 0x3000102, 0, 0x1, 1, { 0x0 } },
	{ 0x300019c, 1, 0x1, 1, { 0x0 } },
	{ 0x300010c, 1, 0x8, 1, { 0x1e0000 } },
	{ 0x300018e, 1, 0x9, 1, { 0x0 } },
	{ 0x3000194, 1, 0x1, 1, { 0x1 } },
	{ 0x3000123, 1, 0x1, 1, { 0x40 } },
	{ 0x3000123, 2, 0x1, 1, { 0x40 } },
	{ 0x300012d, 1, 0x1, 1, { 0x19 } },
	{ 0x3000131, 1, 0x1, 1, { 0x0 } },
	{ 0x3000134, 1, 0x1, 1, { 0x0 } },
	{ 0x300010a, 0, 0x1, 1, { 0x2 } },
	{ 0x300012b, 1, 0x1, 1, { 0x1 } },
	{ 0x3000148, 1, 0x9, 1, { 0x2 } },
	{ 0x300019c, 1, 0x1, 1, { 0x0 } },
};

static const struct { uint32_t type, bytes, flags; } enc_internal[] = {
	{ 0x7, 0x2499e00, CB_NON_SECURE },      /* BIN */
	{ 0xa, 0x1be800, CB_NON_SECURE },       /* COMV */
	{ 0xb, 0x84900, CB_NON_SECURE },        /* NON_COMV */
	{ 0x8, 0x155b00, CB_NON_SECURE },       /* LINE */
	{ 0x6, 0xc06000, CB_PIXEL },            /* DPB, twice */
	{ 0x6, 0xc06000, CB_PIXEL },
};
static uint32_t enc_arp, enc_raw[ENC_RAWS], enc_out[ENC_OUTS], heap_next;

static uint32_t
heap_take(uint32_t bytes)
{
	uint32_t at = heap_next;

	heap_next = (heap_next + bytes + 0xfffff) & ~0xfffffu;
	return heap_next > HEAP_BYTES ? ~0u : at;
}

static bool
enc_send(uint32_t type, uint32_t flags, uint32_t port, uint32_t info, const uint32_t *words, uint32_t count)
{
	packet_begin();
	packet[1] = ENC_SESSION;
	packet_put(type, flags, port, info, words, count);
	return command_send();
}

/* a buffer of the session: struct hfi_buffer, 16 words */
static bool
enc_buffer(uint32_t port, uint32_t type, uint32_t index, uint32_t offset, uint32_t bytes, uint32_t data, uint64_t stamp,
    uint32_t flags)
{
	uint32_t b[16] = { type, index, HEAP_ADDRESS + offset, 0, 0, bytes, 0, data, (uint32_t)stamp, (uint32_t)(stamp >> 32),
	    flags };

	return enc_send(HFI_CMD_BUFFER, HFI_INTR, port, HFI_STRUCTURE, b, 16);
}

static bool
enc_command(uint32_t type, uint32_t port, const char *what)
{
	bool good;
	uint32_t at;

	if (!enc_send(type, type == HFI_CMD_STOP || type == HFI_CMD_CLOSE ? 7 : 3, port, 0, NULL, 0)) {
		return false;
	}
	at = answer_wait(type, 2000, &good);
	debug_show();
	say("video-s: %u: %s (port %u): %s\n", step, what, port, at == 0 ? "NO ANSWER in 2 s" : good ? "done" : "REFUSED");
	return at != 0 && good;
}

static void
enc_fill(uint32_t at, uint32_t frame)
{
	uint8_t *y = (uint8_t *)(heap + at), *uv = y + ENC_STRIDE * ENC_SCANLINES;

	for (uint32_t row = 0; row < ENC_HEIGHT; row++) {
		for (uint32_t x = 0; x < ENC_WIDTH; x++) {
			bool box = row - 200u < 400 && x - (200u + 40 * frame) < 400;

			y[ENC_STRIDE * row + x] = box ? 235 : (uint8_t)(40 + (((x >> 4) + (row >> 4)) & 0x7f));
		}
	}
	for (uint32_t row = 0; row < ENC_HEIGHT / 2; row++) {
		for (uint32_t x = 0; x < ENC_WIDTH; x += 2) {
			uv[ENC_STRIDE * row + x] = (uint8_t)(96 + (row >> 4 & 0x3f));
			uv[ENC_STRIDE * row + x + 1] = (uint8_t)(96 + (x >> 5 & 0x3f));
		}
	}
	heap_flush(at, ENC_RAW_BYTES);
}

/* the next message's buffer answer; -1 for none in ms, else its type << 8 | index, with the bytes written (0: none) */
static int
enc_answer(uint32_t ms, uint32_t *bytes)
{
	uint64_t until = now_us() + ms * 1000ull;
	uint32_t words;

	while (now_us() < until) {
		words = queue_take(1);
		if (words == 0) {
			sleep_ms(1);
			continue;
		}
		vidc_write(CPU_A2H_CLEAR, 1);
		for (uint32_t at = 8, n = 0; n < answer[7] && at + 8 <= words && answer[at] >= 32; n++) {
			if (answer[at + 2] & 0xc) {
				say("video-s: %u: the firmware refuses: type %#x flags %#x\n", step, answer[at + 1], answer[at + 2]);
			}
			if (answer[at + 1] == HFI_CMD_BUFFER && at + 16 < words && (answer[at + 4] == PORT_RAW ||
			    answer[at + 4] == PORT_BITSTREAM) && (answer[at + 8] == BUF_RAW || answer[at + 8] == BUF_BITSTREAM)) {
				*bytes = answer[at + 15];
				return (int)(answer[at + 8] << 8 | (answer[at + 9] & 0xff));
			}
			at += answer[at] / 4;
		}
	}
	return -1;
}

static bool
step_encode(void)
{
	char path[96];
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	uint32_t total = 0, in_flight = 0, sent = 0, got = 0, file_at_byte = 0;
	uint64_t began = now_us();
	bool good = false;

	if (heap == 0) {
		say("video-s: %u: there is no memory for the frames\n", step);
		return false;
	}
	announce("a 4K HEVC session with Android's settings, ten frames");
	if (enc_arp == 0) {
		enc_arp = heap_take(0x32000);
		for (unsigned i = 0; i < sizeof(enc_internal) / sizeof(enc_internal[0]); i++) {
			(void)heap_take(enc_internal[i].bytes);     /* (the internal ones, one after another) */
		}
		for (unsigned i = 0; i < ENC_RAWS; i++) {
			enc_raw[i] = heap_take(ENC_RAW_BYTES);
		}
		for (unsigned i = 0; i < ENC_OUTS; i++) {
			enc_out[i] = heap_take(ENC_OUT_BYTES);
		}
		if (heap_next > HEAP_BYTES) {
			say("video-s: %u: the buffers do not fit %u MB\n", step, HEAP_BYTES >> 20);
			return false;
		}
	}
	/* OPEN says its session's number in the payload and comes back under it */
	packet_begin();
	{
		uint32_t id = ENC_SESSION;

		packet_put(HFI_CMD_OPEN, 3, PORT_NONE, HFI_U32, &id, 1);
	}
	if (!command_send()) {
		return false;
	}
	{
		uint32_t at = answer_wait(HFI_CMD_OPEN, 2000, &good);

		debug_show();
		say("video-s: %u: OPEN: %s\n", step, at == 0 ? "NO ANSWER in 2 s" : good ? "done" : "REFUSED");
		if (at == 0 || !good) {
			controller_show();
			return false;
		}
	}
	good = false;
	for (unsigned i = 0; i < sizeof(enc_properties) / sizeof(enc_properties[0]); i++) {
		if (!enc_send(enc_properties[i].type, 0, enc_properties[i].port, enc_properties[i].info, enc_properties[i].value,
		    enc_properties[i].words)) {
			goto out;
		}
		if (i == 1 && !enc_buffer(PORT_NONE, 0x9, 0, enc_arp, 0x32000, 0, 0, CB_NON_SECURE)) {
			goto out;               /* (ARP, after CODEC and SECURE, as Android does) */
		}
	}
	{
		/* (what comes back from here on is said by answer_wait) */
		uint32_t at = enc_arp + 0x100000;

		for (unsigned i = 0; i < sizeof(enc_internal) / sizeof(enc_internal[0]); i++) {
			if (!enc_buffer(PORT_BITSTREAM, enc_internal[i].type, i == 5 ? 1 : 0, at, enc_internal[i].bytes, 0, 0,
			    enc_internal[i].flags)) {
				goto out;
			}
			at = (at + enc_internal[i].bytes + 0xfffff) & ~0xfffffu;
		}
	}
	{
		static const uint32_t subscribe_out[] = { 2, 0x3000162, 0x300016c, 0x3000174 };
		static const uint32_t subscribe_in[] = { 2, 0x300016a };
		static const uint32_t color = 1;        /* HFI_COLOR_FMT_NV12 (Android's is 2, UBWC) */
		static const uint32_t size = ENC_WIDTH << 16 | ENC_HEIGHT;
		static const uint32_t no_crop[2] = { 0, 0 };
		static const uint32_t stride[2] = { ENC_STRIDE << 16 | ENC_SCANLINES, ENC_STRIDE << 16 | ENC_SCANLINES / 2 };
		static const uint32_t signal = 0x35010101;

		if (!enc_send(HFI_CMD_SUBSCRIBE, 3, PORT_BITSTREAM, HFI_ARRAY, subscribe_out, 4) ||
		    !enc_command(HFI_CMD_START, PORT_BITSTREAM, "START of the output") ||
		    !enc_send(0x03000101, 0, PORT_RAW, 9, &color, 1) || !enc_send(0x03000178, 0, PORT_RAW, 0xa, &size, 1) ||
		    !enc_send(0x03000105, 0, PORT_RAW, 0xd, no_crop, 2) || !enc_send(HFI_PROP_STRIDE, 0, PORT_RAW, 0xd, stride, 2) ||
		    !enc_send(0x03000155, 0, PORT_RAW, 0xa, &signal, 1) ||
		    !enc_send(HFI_CMD_SUBSCRIBE, 3, PORT_RAW, HFI_ARRAY, subscribe_in, 2) ||
		    !enc_command(HFI_CMD_START, PORT_RAW, "START of the input")) {
			goto out;
		}
	}
	for (unsigned i = 0; i < ENC_OUTS; i++) {
		if (!enc_buffer(PORT_BITSTREAM, BUF_BITSTREAM, i, enc_out[i], ENC_OUT_BYTES, 0, 0, CB_NON_SECURE)) {
			goto out;
		}
	}
	snprintf(path, sizeof(path), "%s", "/private/var/mobile/Media/video-test.hevc");
	if (rootvnode != NULLVP && vnode_open(path, O_CREAT | O_TRUNC | FWRITE, 0644, 0, &vnode, context) != 0) {
		vnode = NULLVP;
		say("video-s: %u: %s cannot be made (the data volume is needed): the stream is not kept\n", step, path);
	}
	while (got < ENC_FRAMES) {
		uint32_t bytes = 0;
		int which;

		if (sent < ENC_FRAMES && in_flight < ENC_RAWS) {
			unsigned b = sent % ENC_RAWS;

			enc_fill(enc_raw[b], sent);
			if (!enc_buffer(PORT_RAW, BUF_RAW, b, enc_raw[b], ENC_RAW_BYTES, ENC_RAW_BYTES, 33333333ull * sent,
			    CB_PIXEL)) {
				goto out;
			}
			sent++;
			in_flight++;
			if (sent == 1) {
				began = now_us();
			}
			continue;
		}
		which = enc_answer(3000, &bytes);
		if (which < 0) {
			say("video-s: %u: NO FRAME OUT in 3 s (%u sent, %u out)\n", step, sent, got);
			controller_show();
			debug_show();
			goto out;
		}
		if (which >> 8 == (int)BUF_RAW) {
			in_flight--;
			continue;
		}
		if ((uint32_t)(which & 0xff) >= ENC_OUTS || bytes > ENC_OUT_BYTES) {
			say("video-s: %u: an output of buffer %d, %u bytes\n", step, which & 0xff, bytes);
			goto out;
		}
		if (bytes != 0) {
			uint32_t b = (uint32_t)which & 0xff;
			const uint8_t *d = (const uint8_t *)(heap + enc_out[b]);

			heap_flush(enc_out[b], bytes);
			if (got < 2) {
				say("video-s: %u: frame %u: %u bytes: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n", step,
				    got, bytes, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8], d[9], d[10], d[11]);
			} else {
				say("video-s: %u: frame %u: %u bytes\n", step, got, bytes);
			}
			if (vnode != NULLVP) {
				int left = 0;

				if (vn_rdwr(UIO_WRITE, vnode, __DECONST(caddr_t, d), (int)bytes, file_at_byte, UIO_SYSSPACE, 0,
				    vfs_context_ucred(context), &left, vfs_context_proc(context)) == 0) {
					file_at_byte += bytes - (uint32_t)left;
				}
			}
			total += bytes;
			got++;
			(void)enc_buffer(PORT_BITSTREAM, BUF_BITSTREAM, b, enc_out[b], ENC_OUT_BYTES, 0, 0, CB_NON_SECURE);
		}
	}
	good = true;
	say("video-s: %u: TEN FRAMES ENCODED: %u bytes in %llu ms (%u kept in %s)\n", step, total, (now_us() - began) / 1000,
	    file_at_byte, path);
out:
	if (vnode != NULLVP) {
		(void)vnode_close(vnode, FWRITE, context);
	}
	if (good) {
		smmu_faults();
		(void)enc_command(HFI_CMD_STOP, PORT_RAW, "STOP of the input");
		(void)enc_command(HFI_CMD_STOP, PORT_BITSTREAM, "STOP of the output");
		(void)enc_command(HFI_CMD_CLOSE, PORT_NONE, "CLOSE");
	}
	return good;
}

/* ---- all of it ---------------------------------------------------------------------------------------- */

static bool (*const steps[STEPS])(void) = { step_look, step_power, step_memory, step_firmware, step_boot, step_ask,
	step_encode };

static void
all_down(const char *why)
{
	if (!mvs0c_on && !mvs0_on && !pll_ours && smmu_match[0] == ~0u && !firmware_started) {
		return;
	}
	say("video-s: %s: taken down\n", why);
	if (firmware_started) {
		firmware_stop();
	}
	firmware_forget();
	power_down();
	smmu_down();
}

/* On a panic's way back to the loader: one processor, interrupts off, no lock, no sleep. */
void
hakios_video_quiesce(void)
{
	leaving = true;
	ended = true;
	all_down("the kernel is on its way back to the loader");
}

static void
video_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t done = 0, keep = 0;

	sleep_ms(wait_ms);
	lck_mtx_lock(&video_lock);
	for (step = 1; step <= last_step && !ended; step++) {
		if (!steps[step - 1]()) {
			say("video-s: step %u: FAILED; the steps after it are not attempted\n", step);
			break;
		}
		say("video-s: step %u: done\n", step);
		done = step;
	}
	step = done;
	if (serve || (done == last_step && PE_parse_boot_argn("video_keep", &keep, sizeof(keep)) && keep != 0)) {
		/* (video=2: the firmware stays up for the run, for /dev/hakios-video's sessions) */
		say("video-s: kept as it is%s\n", serve ? " (the device's run)" : " (video_keep=1)");
	} else {
		all_down("the steps are over");
	}
	lck_mtx_unlock(&video_lock);
	say("video-s: OVER: %u of %u steps done\n", done, last_step);
	thread_terminate(current_thread());
}

__startup_func
static void
video_init(void)
{
	uint32_t on = 0;
	thread_t thread;

	PE_parse_boot_argn("video_step", &last_step, sizeof(last_step));
	if (last_step == 0 && (!PE_parse_boot_argn("video", &on, sizeof(on)) || (on != 1 && on != 2))) {
		return;
	}
	if (last_step == 0 && on == 2) {
		serve = true;
		last_step = SERVICE_STEPS;
		pause_ms = 0;
	}
	if (last_step == 0 || last_step > STEPS) {
		last_step = STEPS;
	}
	PE_parse_boot_argn("video_wait", &wait_ms, sizeof(wait_ms));
	PE_parse_boot_argn("video_pause", &pause_ms, sizeof(pause_ms));
	PE_parse_boot_argn("video_path", video_path, sizeof(video_path));
	if (serve) {
		say("video-s: %s is not served yet (steps 1-%u only)\n", HAKIOS_VIDEO_DEVICE, SERVICE_STEPS);
	}
	if (kernel_thread_start(video_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
		say("video-s: steps up to %u, %u ms after the thread starts\n", last_step, wait_ms);
	} else {
		say("video-s: no thread: the codec is not brought up\n");
	}
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, video_init);
