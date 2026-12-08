/*
 * The microphones of the Xiaomi 14 Pro (shennong, SM8650), through the audio DSP. Every address and number
 * below belongs to this phone: its device tree (lpass-cdc with tx-macro@6AE0000 and va-macro@6D44000, the
 * VA macro's SoundWire master va_swr_master at 0x6d30000 with wcd939x-tx-slave, lpi_pinctrl@6E80000 and
 * tx_swr_clk_data_pinctrl, wcd939x_reset_active), Xiaomi's mixer paths (odm/etc/audio/sku_pineapple/
 * mixer_paths_pineapple_mtp.xml), what Android sent the DSP and what its registers were while it recorded
 * (build/android-capture/: gpr-mic-session.txt, mic-open-890-at-0x1000.bin, mic-regs/), and Linux 7.0's
 * drivers for the same blocks (sound/soc/codecs/lpass-tx-macro.c, lpass-va-macro.c, wcd939x.c,
 * drivers/soundwire/qcom.c, its SoundWire master of version 2.0).
 *
 * The four microphones are analog, on the WCD9395 codec's ADCs (Xiaomi's paths "amic1".."amic5": the main
 * one at the top is amic1, ADC1 -> SWR_MIC4 -> the TX macro's decimator 2; the bottom ones amic3 and amic4,
 * ADC3/ADC4 -> SWR_MIC8/9 -> decimators 5 and 3; the back one amic5, ADC2 -> SWR_MIC5). The codec's TX side
 * speaks SoundWire to the master of the VA macro, the samples go through the TX macro's decimators and out of
 * the codec DMA interface TX_3 (LPAIF type 1 "RXTX", index 4) into the DSP's recording graph. The DSP gives the
 * LPASS's clocks out (its PRM): Android asks for the two hardware cores and the TX macro's core clock
 * (0x30c) at 19.2 MHz before it records.
 *
 * Nothing here happens unless boot-arg mic=N asks for it, with the DSP up to its audio framework
 * (adsp_step=11, as for sound=N; hakios.adsp.c calls hakios_mic_shennong_dsp_up() then):
 *
 *   mic=1    a look: the two cores voted for and the TX macro's core clock asked of the PRM, then -- only if
 *            all three were given -- the registers of the TX macro, of the VA macro, of the SoundWire master,
 *            of its four LPASS pins and of the codec's reset pin read (nothing written to any of them); then
 *            the clock and the votes given back. Each block is named before it is read and the run waits
 *            mic_pause ms (default 500) so that the loader's log has it if the read hangs the bus.
 *
 *   mic=2    ... and the codec brought up far enough to answer on SoundWire, nothing of it set: its supplies as
 *            the boot chain leaves them (L15B 1.8 V, BOB1, L3C 1.2 V: nothing of the PMICs is touched), its reset
 *            released (gpio107 low 20 us, then high, 16 mA), the master's pins to their active state (LPASS gpio0,
 *            1, 2, 14: function 1, 4 mA, slew rate 1; the clock without a pull, the data with a keeper), the VA
 *            macro's clocks (its fs-gen sequence and its SoundWire clock with a reset), the master started as
 *            qcom_swrm_init() starts a v2 master (50 rows x 16 columns, auto-enumeration; its interrupts left off:
 *            polled), the codec's TX device waited for (ID 0x000e01170223) and its chip ID read over SoundWire.
 *            Then all of it undone, in reverse: the codec back in reset, pins and registers as they were found.
 *            Every write is said and read back; one that does not read back stops it there.
 *   mic=3    ... and the main microphone (amic1: ADC1 -> the codec's TX port 1 -> the master's port 2 -> SWR_MIC4 ->
 *            decimator 0) listened to for mic_secs seconds (default 10), its level each second to the log. It needs
 *            sound=4: the recording graph's periods are in the speakers' shared memory (hakios_sound_shennong_mic_memory()),
 *            its commands go through their APM path (hakios_sound_shennong_apm()), their read "done"s come back through
 *            their events' handler (hakios_mic_shennong_event()). The codec as wcd939x_io_init() sets it up, "MIC BIAS1"
 *            2750 mV, ADC1 in HIFI mode (Android's), gain mic_gain (0x0e, Android's); the port as sm8650.dtsi's swr2
 *            port 2 (interval mic_si=1, lane mic_lane=2), the banks switched; the TX macro's clocks and decimator 0 as
 *            tx_macro_enable_dec() (unmuted after 100 ms, its filter back after 300 ms); the VA macro's SWR mic
 *            clocks 0xcc (Android's). The DSP's graph: the codec DMA source (TX_3, decimator 0, 24 bits) -> PCM
 *            converter -> PCM encoder (16 bits, one channel) -> the shared memory end point, 20 ms periods. Tests:
 *            mic_input=N (decimator 0's SWR mic; 0 ZERO: silence), mic_test=1 (no mic bias), 2 (ADC1's input held).
 *
 * What is asked for is given back at the end, and before the DSP is shut down (hakios_mic_shennong_dsp_down()).
 *
 * Ported from the reference port (mariqnetr/hakios-shennong, port/xnu/files/bsd/dev/shennong_mic.c): the APM
 * commands go through hakios.sound_shennong.c's exported helpers, and this tree's GPR carries no token, so a
 * read's "done" is attributed to the oldest read still outstanding (the DSP gives the periods back in the order
 * they were asked for).
 */
#include <kern/clock.h>
#include <kern/debug.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/uio.h>
#include <sys/hakios.audio.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_putc(char c);

/* The sound driver's exported helpers (hakios.sound_shennong.c), and its events' handler of the DSP's. */
extern bool hakios_sound_shennong_apm(const char *what, uint32_t to_port, uint32_t opcode, const void *params, uint32_t length);
extern bool hakios_sound_shennong_mic_memory(uintptr_t *memory, uint64_t *address, uint32_t *handle, uint32_t *bytes);

/* The audio DSP's GPR (hakios.adsp.c). */
extern int hakios_adsp_gpr_send(uint32_t service, uint32_t command, uint32_t *payload, uint32_t len);

static LCK_GRP_DECLARE(mic_lock_group, "hakios-mic-shennong");
static LCK_MTX_DECLARE(mic_lock, &mic_lock_group);      /* what is asked for, and given back */

static uint32_t level, pause_ms = 500;
static uint32_t lpm_vote;               /* boot-arg mic_lpm=1: the PRM's 0x08001a6e = 1 asked for first, as Android does */
static bool lpm_voted;

static bool running;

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
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	printf("%s", line);
	return length;
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

static uint32_t __attribute__((noinline))
rd(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}

/*
 * The blocks. Each mapped once, by the 4 KB page it needs (the kernel's I/O maps are never given back):
 * only the pages read here.
 */
struct block {
	const char *name;
	uint32_t phys;
	vm_offset_t page[4];            /* the first four 4 KB pages from phys, mapped when first read */
};

static struct block tx_macro = { "the TX macro", 0x06ae0000, { 0 } };
static struct block va_macro = { "the VA macro", 0x06d44000, { 0 } };
static struct block swr = { "the SoundWire master (VA)", 0x06d30000, { 0 } };
static struct block swr_v2 = { "the SoundWire master (VA), its v2 registers", 0x06d35000, { 0 } };
static struct block lpi = { "the LPASS pins", 0x06e80000, { 0 } };      /* (only page 0 used: one pin per 4 KB) */
static struct block lpi_14 = { "the LPASS pin 14", 0x06e8e000, { 0 } };
static struct block tlmm_107 = { "the pin controller's gpio107", 0x0f16b000, { 0 } };

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	unsigned p = offset / 0x1000;
	uint32_t value;

	if (p >= 4) {
		say("mic: %s %s (%#x): beyond what is mapped\n", b->name, name, b->phys + offset);
		return 0;
	}
	if (b->page[p] == 0) {
		b->page[p] = ml_io_map(b->phys + 0x1000 * p, 0x1000);
	}
	value = rd(b->page[p] + offset % 0x1000);
	say("mic: %s %s (%#x) = %#x\n", b->name, name, b->phys + offset, value);
	return value;
}

static void
announce(const char *what)
{
	say("mic: about to read %s\n", what);
	if (pause_ms != 0) {
		sleep_ms(pause_ms);
	}
}

/* ---- the DSP's PRM: the cores voted for, the TX macro's core clock ---------------------------------- */

#define PRM_PORT                        2
#define GPR_BASIC_RSP_RESULT            0x02001005u
#define GPR_WAIT_MS                     1000
#define GPR_NOT_SENT                    0xffffffffu
#define PRM_CMD_REQUEST_HW_RSC          0x0100100fu
#define PRM_CMD_RELEASE_HW_RSC          0x01001010u
#define PRM_CMD_RSP_REQUEST_HW_RSC      0x02001002u
#define PRM_CMD_RSP_RELEASE_HW_RSC      0x02001003u
#define PARAM_ID_RSC_AUDIO_HW_CLK       0x0800102cu
#define PARAM_ID_RSC_HW_CORE            0x08001032u
#define HW_CORE_LPASS                   1
#define HW_CORE_DCODEC                  2
#define CLOCK_TX_CORE                   0x30c   /* LPASS_CLK_ID_TX_CORE_MCLK: what Android asked for (gpr-mic-session.txt) */
#define CLOCK_HZ                        19200000
#define CLOCK_ATTRIBUTE                 1       /* (as Android: "couple no") */

/* The DSP's answers, as the sound driver's events' handler gives them back (one PRM answer at a time). */
#define MIC_ANSWERS_MAX                 4
static struct mic_answer {
	uint32_t service, length;
	volatile uint32_t command;        /* (written by the events' thread, read by the commands' thread) */
	uint32_t words[64];
} mic_answers[MIC_ANSWERS_MAX];
static unsigned mic_answer_at;

static const char *
dsp_error(uint32_t status)
{
	static const char *const names[] = { "no error", "failed", "bad parameter", "unsupported", "bad version", "unexpected",
		                             "panic", "no resource", "bad handle", "already", "not ready", "pending", "busy",
		                             "aborted", "continue", "immediate", "not implemented", "needs more", "no memory",
		                             "does not exist" };

	return status < sizeof(names) / sizeof(names[0]) ? names[status] : "unknown";
}

/* A PRM command with one parameter inline (apm_cmd_header: address 0, map 0, the parameters' size). */
static bool
prm(const char *what, bool request, uint32_t param, const uint32_t *data, uint32_t words)
{
	uint32_t packet[4 + 4 + 8];
	struct mic_answer answer;
	uint32_t opcode = request ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC;
	uint32_t wanted = request ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC;
	uint32_t size = 4 * words;              /* (not padded: as Android sends it) */
	bool taken = false;

	bzero(packet, sizeof(packet));
	packet[3] = 16 + size;
	packet[4] = PRM_PORT;                   /* the module instance: the PRM itself */
	packet[5] = param;
	packet[6] = size;
	memcpy(&packet[8], data, 4 * words);
	say("mic: > the PRM: %s\n", what);
	answer.command = 0;
	if (hakios_adsp_gpr_send(PRM_PORT, opcode, packet, 16 + 16 + size) != 0) {
		say("mic: %s: NOT SENT\n", what);
		return false;
	}
	for (uint64_t waited = 0; waited < GPR_WAIT_MS && !taken; waited++) {
		for (unsigned i = 0; i < MIC_ANSWERS_MAX; i++) {
			struct mic_answer *seen = &mic_answers[i];

			if (!seen->command) {
				continue;
			}
			if (seen->command == GPR_BASIC_RSP_RESULT || seen->command == wanted) {
				answer = *seen;
				seen->command = 0;
				taken = true;
				break;
			}
		}
		if (!taken) {
			sleep_ms(1);
		}
	}
	if (!taken) {
		say("mic: %s: NO ANSWER\n", what);
		return false;
	}
	if (answer.command == GPR_BASIC_RSP_RESULT && answer.words[1] != 0) {
		say("mic: %s: REFUSED: status %u (%s)\n", what, answer.words[1], dsp_error(answer.words[1]));
		return false;
	}
	if (answer.command == GPR_BASIC_RSP_RESULT || answer.command == wanted) {
		say("mic: %s: done (opcode %#x: %#x %#x)\n", what, answer.command, answer.words[0], answer.words[1]);
		return true;
	}
	say("mic: %s: AN ANSWER NOT LOOKED FOR: opcode %#x: %#x %#x\n", what, answer.command, answer.words[0], answer.words[1]);
	return false;
}

static bool voted_lpass, voted_dcodec, clock_on;

static bool
hw_core(uint32_t core, bool on)
{
	char what[64];

	snprintf(what, sizeof(what), "a vote for hardware core %u (%s), %s", core, core == HW_CORE_LPASS ? "LPASS" : "DCODEC",
	    on ? "asked for" : "given back");
	return prm(what, on, PARAM_ID_RSC_HW_CORE, &core, 1);
}

static bool
tx_core_clock(bool on)
{
	uint32_t data[5] = { 1, CLOCK_TX_CORE, CLOCK_HZ, CLOCK_ATTRIBUTE, 0 };

	return prm(on ? "the TX macro's core clock (0x30c) at 19.2 MHz" : "the TX macro's core clock, given back", on,
	           PARAM_ID_RSC_AUDIO_HW_CLK, data, on ? 5 : 2);
}

/* More clocks of the PRM's (boot-arg mic_clk=mask): 1 the TX NPL clock 0x30d, 2 the VA core 0x307, 4 the VA core 2X 0x308 */
static const uint32_t more_clock_id[3] = { 0x30d, 0x307, 0x308 };
static uint32_t more_clocks = 0, more_on;  /* (run 201627: 0x30d went unanswered and the DSP died: "PRM:0x131") */

static bool
more_clock(unsigned i, bool on)
{
	uint32_t data[5] = { 1, more_clock_id[i], CLOCK_HZ, CLOCK_ATTRIBUTE, 0 };
	char what[64];

	snprintf(what, sizeof(what), "the clock %#x at 19.2 MHz%s", more_clock_id[i], on ? "" : ", given back");
	return prm(what, on, PARAM_ID_RSC_AUDIO_HW_CLK, data, on ? 5 : 2);
}

static bool
clocks_on(void)
{
	if (lpm_vote) {
		uint32_t one = 1;

		lpm_voted = prm("0x08001a6e = 1 (Android asks for it before it records)", true, 0x08001a6eu, &one, 1);
	}
	voted_lpass = hw_core(HW_CORE_LPASS, true);
	voted_dcodec = voted_lpass && hw_core(HW_CORE_DCODEC, true);
	clock_on = voted_dcodec && tx_core_clock(true);
	for (unsigned i = 0; i < 3 && clock_on; i++) {
		if ((more_clocks & 1u << i) && more_clock(i, true)) {
			more_on |= 1u << i;
		}
	}
	return clock_on;
}

static void
clocks_off(void)
{
	for (unsigned i = 0; i < 3; i++) {
		if (more_on & 1u << i) {
			(void)more_clock(i, false);
		}
	}
	more_on = 0;
	if (clock_on) {
		(void)tx_core_clock(false);
		clock_on = false;
	}
	if (voted_dcodec) {
		(void)hw_core(HW_CORE_DCODEC, false);
		voted_dcodec = false;
	}
	if (voted_lpass) {
		(void)hw_core(HW_CORE_LPASS, false);
		voted_lpass = false;
	}
	if (lpm_voted) {
		uint32_t one = 1;

		(void)prm("0x08001a6e, given back", false, 0x08001a6eu, &one, 1);
		lpm_voted = false;
	}
}

/* ---- mic=1: a look ------------------------------------------------------------------------------- */

static void
look(void)
{
	static const struct { const char *name; uint32_t offset; } tx[] = {
		/* lpass-tx-macro.c; the values Android had while recording in mic-regs/rec1 (the lpass-cdc map's 0x0000..) */
		{ "CLK_RST_CTRL_MCLK_CONTROL", 0x000 }, { "CLK_RST_CTRL_FS_CNT_CONTROL", 0x004 },
		{ "CLK_RST_CTRL_SWR_CONTROL", 0x008 }, { "TOP_CSR_TOP_CFG0", 0x080 }, { "TOP_CSR_SWR_CTRL", 0x088 },
		{ "TOP_CSR_FREQ_MCLK", 0x090 }, { "TOP_CSR_SWR_MIC0_CTL", 0x0c0 }, { "TOP_CSR_SWR_MIC1_CTL", 0x0c4 },
		{ "INP_MUX_ADC_MUX0_CFG0", 0x100 }, { "INP_MUX_ADC_MUX2_CFG0", 0x108 }, { "TX0_TX_PATH_CTL", 0x400 },
		{ "TX2_TX_PATH_CTL", 0x500 },
	}, va[] = {
		{ "CLK_RST_CTRL_MCLK_CONTROL", 0x000 }, { "CLK_RST_CTRL_FS_CNT_CONTROL", 0x004 },
		{ "CLK_RST_CTRL_SWR_CONTROL", 0x008 }, { "TOP_CSR_TOP_CFG0", 0x080 },
	}, master[] = {
		/* drivers/soundwire/qcom.c */
		{ "COMP_HW_VERSION", 0x000 }, { "COMP_CFG", 0x004 }, { "COMP_STATUS", 0x014 }, { "COMP_PARAMS", 0x100 },
		{ "COMP_MASTER_ID", 0x104 }, { "ENUMERATOR_CFG", 0x500 }, { "MCP_FRAME_CTRL_BANK0", 0x101c },
		{ "MCP_BUS_CTRL", 0x1044 }, { "MCP_CFG", 0x1048 }, { "MCP_STATUS", 0x104c }, { "MCP_SLV_STATUS", 0x1090 },
	}, master_v2[] = {
		{ "INTERRUPT_STATUS (v2)", 0x000 }, { "INTERRUPT_CPU_EN (v2)", 0x004 }, { "CMD_FIFO_STATUS (v2)", 0x050 },
		{ "CLK_CTRL (v2)", 0x060 }, { "LINK_STATUS (v2)", 0x064 },
	};
	static const unsigned pins[] = { 0, 1, 2 };

	announce("the TX macro (0x6ae0000)");
	for (size_t i = 0; i < sizeof(tx) / sizeof(tx[0]); i++) {
		(void)get(&tx_macro, tx[i].name, tx[i].offset);
	}
	announce("the SoundWire master (0x6d30000)");
	for (size_t i = 0; i < sizeof(master) / sizeof(master[0]); i++) {
		(void)get(&swr, master[i].name, master[i].offset);
	}
	for (size_t i = 0; i < sizeof(master_v2) / sizeof(master_v2[0]); i++) {
		(void)get(&swr_v2, master_v2[i].name, master_v2[i].offset);
	}
	announce("the LPASS pins 0, 1, 2, 14 (the SoundWire clock and data) and the codec's reset, gpio107");
	for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
		char name[48];

		snprintf(name, sizeof(name), "gpio%u config", pins[i]);
		(void)get(&lpi, name, 0x1000 * pins[i]);
		snprintf(name, sizeof(name), "gpio%u in/out", pins[i]);
		(void)get(&lpi, name, 0x1000 * pins[i] + 4);
	}
	(void)get(&lpi_14, "gpio14 config", 0);
	(void)get(&lpi_14, "gpio14 in/out", 4);
	(void)get(&tlmm_107, "config", 0);
	(void)get(&tlmm_107, "in/out", 4);
	/* (last: Xiaomi's VA macro runs from the TX macro's clock, va-clk-mux-select; if its clock is off, this may hang) */
	announce("the VA macro (0x6d44000)");
	for (size_t i = 0; i < sizeof(va) / sizeof(va[0]); i++) {
		(void)get(&va_macro, va[i].name, va[i].offset);
	}
}

/* ---- writing: every write said and read back; one that does not read back stops the bring-up ---------- */

static bool broken;

static void __attribute__((noinline))
wr(vm_offset_t address, uint32_t value)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (value), "r" (address) : "memory");
}

static void
spin_us(uint32_t us)
{
	uint64_t until;

	nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &until);
	until += mach_absolute_time();
	while (mach_absolute_time() < until) {
	}
}

static vm_offset_t
at(struct block *b, uint32_t offset)
{
	unsigned p = offset / 0x1000;

	if (p >= 4) {
		panic("hakios_mic_shennong: %s offset %#x beyond what is mapped", b->name, offset);
	}
	if (b->page[p] == 0) {
		b->page[p] = ml_io_map(b->phys + 0x1000 * p, 0x1000);
	}
	return b->page[p] + offset % 0x1000;
}

static uint32_t
peek(struct block *b, uint32_t offset)
{
	return rd(at(b, offset));
}

/* A register written and, in the bits of `check', read back (0: not read back: bits that clear themselves). */
static bool
put(struct block *b, const char *name, uint32_t offset, uint32_t value, uint32_t check)
{
	uint32_t back;

	if (broken) {
		return false;
	}
	wr(at(b, offset), value);
	back = rd(at(b, offset));
	if ((back & check) != (value & check)) {
		say("mic: %s %s (%#x) <- %#x, but it reads %#x: STOPPING HERE\n", b->name, name, b->phys + offset, value, back);
		broken = true;
		return false;
	}
	say("mic: %s %s (%#x) <- %#x%s\n", b->name, name, b->phys + offset, value, check ? ", reads back" : "");
	return true;
}

static bool
put_bits(struct block *b, const char *name, uint32_t offset, uint32_t mask, uint32_t value)
{
	return put(b, name, offset, (peek(b, offset) & ~mask) | (value & mask), mask);
}

/* ---- mic=2: the codec's reset (gpio107, wcd939x_reset_active/sleep) ----------------------------------- */

#define TLMM_CFG                0x0
#define TLMM_IO                 0x4
#define TLMM_OUT                (1u << 1)
static uint32_t found_reset_cfg, found_reset_io;
static bool reset_taken;
static bool long_reset;                 /* the codec's reset held 20 ms (a recording's second try) */

static bool
reset_release(void)
{
	found_reset_cfg = peek(&tlmm_107, TLMM_CFG);
	found_reset_io = peek(&tlmm_107, TLMM_IO);
	reset_taken = true;
	/* wcd939x_reset(): low, 20 us, high, 20 us; the pin: gpio, 16 mA ((16 / 2 - 1) << 6), no pull, an output */
	if (!put(&tlmm_107, "out: low (the codec in reset)", TLMM_IO, 0, TLMM_OUT) ||
	    !put(&tlmm_107, "config: gpio, 16 mA, no pull, output", TLMM_CFG, 0x3c0, 0x3ff)) {
		return false;
	}
	if (long_reset) {
		sleep_ms(20);
	} else {
		spin_us(30);
	}
	if (!put(&tlmm_107, "out: high (the codec out of reset)", TLMM_IO, TLMM_OUT, TLMM_OUT)) {
		return false;
	}
	if (long_reset) {
		sleep_ms(20);
	} else {
		spin_us(30);
	}
	return true;
}

static void
reset_restore(void)
{
	if (!reset_taken) {
		return;
	}
	broken = false;         /* (what is put back is put back whatever went before) */
	(void)put(&tlmm_107, "out: low (the codec in reset)", TLMM_IO, 0, TLMM_OUT);
	(void)put(&tlmm_107, "config, as it was found", TLMM_CFG, found_reset_cfg, 0x3ff);
	(void)put(&tlmm_107, "out, as it was found", TLMM_IO, found_reset_io & TLMM_OUT, TLMM_OUT);
	reset_taken = false;
}

/* ---- the SoundWire pins: LPASS gpio0 (clock), 1, 2, 14 (data): tx_swr_*_active --------------------------- */

/*
 * [1:0] pull (0 none, 2 keeper), [5:2] function, [8:6] drive (mA / 2 - 1), [9] output, [12:11] slew rate
 * (SM8650: in the same register, LPI_FLAG_SLEW_RATE_SAME_REG, slew offset 11): function 1, 4 mA, slew rate 1;
 * the clock without a pull, the data with a keeper (bias-bus-hold).
 */
static const struct { unsigned pin; uint32_t pull; const char *name; } swr_pins[] = {
	{ 0, 0, "gpio0 (SoundWire clock)" }, { 1, 2, "gpio1 (data 0)" }, { 2, 2, "gpio2 (data 1)" }, { 14, 2, "gpio14 (data 2)" },
};
#define SWR_PINS                (sizeof(swr_pins) / sizeof(swr_pins[0]))
#define LPI_CFG_BITS            0x1bffu         /* pull, function, drive, output, slew rate */
static uint32_t found_pin_cfg[SWR_PINS];
static bool pins_taken;

static struct block *
pin_block(unsigned pin, uint32_t *offset)
{
	if (pin == 14) {
		*offset = 0;
		return &lpi_14;
	}
	*offset = 0x1000 * pin;
	return &lpi;
}

static bool
pins_on(void)
{
	for (unsigned i = 0; i < SWR_PINS; i++) {
		uint32_t offset;
		struct block *b = pin_block(swr_pins[i].pin, &offset);

		found_pin_cfg[i] = peek(b, offset);
	}
	pins_taken = true;
	for (unsigned i = 0; i < SWR_PINS; i++) {
		uint32_t offset;
		struct block *b = pin_block(swr_pins[i].pin, &offset);
		uint32_t cfg = (found_pin_cfg[i] & ~LPI_CFG_BITS) | swr_pins[i].pull | 1u << 2 | 1u << 6 | 1u << 11;

		if (!put(b, swr_pins[i].name, offset, cfg, LPI_CFG_BITS)) {
			return false;
		}
	}
	return true;
}

static void
pins_restore(void)
{
	if (!pins_taken) {
		return;
	}
	broken = false;
	for (unsigned i = 0; i < SWR_PINS; i++) {
		uint32_t offset;
		struct block *b = pin_block(swr_pins[i].pin, &offset);

		(void)put(b, "a SoundWire pin, as it was found", offset, found_pin_cfg[i], LPI_CFG_BITS);
	}
	pins_taken = false;
}

/* ---- the VA macro's clocks and its SoundWire clock (lpass-va-macro.c: fsgen_gate_enable()) ---------------- */

#define VA_MCLK_CONTROL         0x000
#define VA_FS_CNT_CONTROL       0x004
#define VA_SWR_CONTROL          0x008
#define VA_TOP_CFG0             0x080
static bool va_clocks_taken;

static bool
va_clocks_on(void)
{
	va_clocks_taken = true;
	/* va_clk_rsc_fs_gen_request(): the MCLK, the frame counter cleared and on, its broadcast */
	return put_bits(&va_macro, "MCLK_CONTROL: on", VA_MCLK_CONTROL, 0x01, 0x01) &&
	       put_bits(&va_macro, "FS_CNT_CONTROL: on, cleared", VA_FS_CNT_CONTROL, 0x03, 0x03) &&
	       put_bits(&va_macro, "FS_CNT_CONTROL: on", VA_FS_CNT_CONTROL, 0x03, 0x01) &&
	       put_bits(&va_macro, "TOP_CFG0: FS broadcast", VA_TOP_CFG0, 0x02, 0x02) &&
	       /* (probe: the SoundWire block reset, its clock on, the reset over) */
	       put_bits(&va_macro, "SWR_CONTROL: reset", VA_SWR_CONTROL, 0x02, 0x02) &&
	       put_bits(&va_macro, "SWR_CONTROL: clock on", VA_SWR_CONTROL, 0x01, 0x01) &&
	       put_bits(&va_macro, "SWR_CONTROL: reset over", VA_SWR_CONTROL, 0x02, 0x00);
}

static void
va_clocks_off(void)
{
	if (!va_clocks_taken) {
		return;
	}
	broken = false;
	(void)put_bits(&va_macro, "SWR_CONTROL: clock off", VA_SWR_CONTROL, 0x01, 0x00);
	(void)put_bits(&va_macro, "MCLK_CONTROL: off", VA_MCLK_CONTROL, 0x01, 0x00);
	(void)put_bits(&va_macro, "FS_CNT_CONTROL: off", VA_FS_CNT_CONTROL, 0x01, 0x00);
	(void)put_bits(&va_macro, "TOP_CFG0: no FS broadcast", VA_TOP_CFG0, 0x02, 0x00);
	va_clocks_taken = false;
}

/* ---- the SoundWire master, version 2.1 (drivers/soundwire/qcom.c: qcom_swrm_init(), its v2 layout) ------- */

#define SWRM_COMP_CFG                   0x0004
#define SWRM_COMP_SW_RESET              0x0008
#define SWRM_LINK_MANAGER_EE            0x0018
#define SWRM_CMD_FIFO_CMD               0x0308
#define SWRM_CMD_FIFO_CFG               0x0314
#define SWRM_ENUMERATOR_CFG             0x0500
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_1(m) (0x0530 + 0x8 * (m))
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_2(m) (0x0534 + 0x8 * (m))
#define SWRM_MCP_FRAME_CTRL_BANK(m)     (0x101c + 0x40 * (m))
#define SWRM_MCP_CFG                    0x1048
#define SWRM_MCP_STATUS                 0x104c
#define SWRM_MCP_SLV_STATUS             0x1090
/* (the v2 registers, in the swr_v2 block: 0x5000 on) */
#define SWRM_V2_INTERRUPT_STATUS        0x000
#define SWRM_V2_INTERRUPT_CPU_EN        0x004
#define SWRM_V2_INTERRUPT_CLEAR         0x008
#define SWRM_V2_CMD_FIFO_WR_CMD         0x020
#define SWRM_V2_CMD_FIFO_RD_CMD         0x024
#define SWRM_V2_CMD_FIFO_RD_FIFO        0x040
#define SWRM_V2_CMD_FIFO_STATUS         0x050
#define SWRM_V2_CLK_CTRL                0x060
#define SWRM_V2_LINK_STATUS             0x064
#define SWR_ROWS_50                     1       /* sdw_rows[]: 48, 50, 60, ... */
#define SWR_COLS_16                     7       /* sdw_cols[]: 2, 4, ... 16 (swrm_v2_0_data: 50 x 16) */
#define CODEC_TX_ID                     0x000e01170223ull       /* the tree's wcd939x-tx-slave, reg <0x0e 0x1170223> */

static bool master_taken;
static uint8_t read_id;
static uint32_t master_reset = 1;       /* boot-arg mic_swreset=0: the master set up without its software reset first */

static void
master_said(const char *when)
{
	say("mic: the SoundWire master %s: bank %u, frames %#x %#x, command FIFOs %#x, link %#x, interrupts %#x\n", when,
	    peek(&swr, SWRM_MCP_STATUS) & 1, peek(&swr, SWRM_MCP_FRAME_CTRL_BANK(0)), peek(&swr, SWRM_MCP_FRAME_CTRL_BANK(1)),
	    peek(&swr_v2, SWRM_V2_CMD_FIFO_STATUS), peek(&swr_v2, SWRM_V2_LINK_STATUS), peek(&swr_v2, SWRM_V2_INTERRUPT_STATUS));
}

static bool
master_on(void)
{
	bool linked = false;
	uint32_t cfg;

	master_taken = true;
	master_said("as it is found");
	if (master_reset) {
		/*
		 * Android's swr-mstr-ctrl.c sets the master up again (swrm_runtime_resume()) after SWRM_COMP_SW_RESET, written
		 * twice. Without it the second recording of a run found the master as the first had left it (in bank 1, its
		 * read FIFO full of old answers) and the codec "did not answer" (runs 213348 to 204026: only the first
		 * recording after a boot had sound).
		 */
		wr(at(&swr, SWRM_COMP_SW_RESET), 1);
		wr(at(&swr, SWRM_COMP_SW_RESET), 1);
		spin_us(100);
		wr(at(&swr, SWRM_CMD_FIFO_CMD), 1);
		spin_us(100);
		master_said("after its software reset");
	}
	cfg = (peek(&swr, SWRM_MCP_CFG) & ~0x3e0000u) | 0x1fu << 17;
	if (!put(&swr, "MCP_FRAME_CTRL_BANK0: 50 rows, 16 columns", SWRM_MCP_FRAME_CTRL_BANK(0), SWR_ROWS_50 << 3 | SWR_COLS_16,
	    0xff) ||
	    !put(&swr, "ENUMERATOR_CFG: auto", SWRM_ENUMERATOR_CFG, 1, 1) ||
	    !put(&swr, "MCP_CFG: 31 commands without pings", SWRM_MCP_CFG, cfg, 0x3e0000) ||
	    !put(&swr, "LINK_MANAGER_EE: the CPU", SWRM_LINK_MANAGER_EE, 1, 0) ||
	    !put(&swr_v2, "CLK_CTRL: the clock started", SWRM_V2_CLK_CTRL, 1, 0) ||
	    !put(&swr, "CMD_FIFO_CFG: 7 retries, go on past an ignored command", SWRM_CMD_FIFO_CFG, 7u | 1u << 31, 0) ||
	    !put(&swr, "COMP_CFG: on", SWRM_COMP_CFG, 1, 0) ||
	    !put(&swr, "COMP_CFG: interrupts as pulses", SWRM_COMP_CFG, 2, 0) ||
	    !put(&swr_v2, "INTERRUPT_CLEAR", SWRM_V2_INTERRUPT_CLEAR, 0xffffffff, 0) ||
	    /* (the CPU's interrupts left off: nobody takes them, we poll) */
	    !put(&swr, "COMP_CFG: on, pulses", SWRM_COMP_CFG, 3, 0)) {
		return false;
	}
	for (int i = 0; i < 100 && !linked; i++) {
		linked = peek(&swr_v2, SWRM_V2_LINK_STATUS) & 1;
		if (!linked) {
			spin_us(510);
		}
	}
	say("mic: the SoundWire link %s (LINK_STATUS %#x, MCP_STATUS %#x, interrupts %#x)\n", linked ? "IS UP" : "DID NOT COME UP",
	    peek(&swr_v2, SWRM_V2_LINK_STATUS), peek(&swr, SWRM_MCP_STATUS), peek(&swr_v2, SWRM_V2_INTERRUPT_STATUS));
	return linked;
}

static void
master_off(void)
{
	if (!master_taken) {
		return;
	}
	broken = false;
	(void)put(&swr, "COMP_CFG: off", SWRM_COMP_CFG, 0, 0);
	(void)put(&swr_v2, "CLK_CTRL: stopped", SWRM_V2_CLK_CTRL, 0, 0);
	(void)put(&swr, "ENUMERATOR_CFG: off", SWRM_ENUMERATOR_CFG, 0, 0);
	(void)put(&swr_v2, "INTERRUPT_CLEAR", SWRM_V2_INTERRUPT_CLEAR, 0xffffffff, 0);
	master_taken = false;
}

/* A register of a device on the bus read (SWRM_REG_VAL_PACK, one byte): false if no answer of this command's. */
static bool
swr_read(uint8_t device, uint16_t reg, uint8_t *value)
{
	uint32_t answer = 0;

	read_id = read_id < 14 ? read_id + 1 : 0;
	wr(at(&swr_v2, SWRM_V2_CMD_FIFO_RD_CMD), reg | (uint32_t)read_id << 16 | (uint32_t)device << 20 | 1u << 24);
	spin_us(255);
	for (int tries = 0; tries < 4; tries++) {
		for (int i = 0; i < 20 && ((peek(&swr_v2, SWRM_V2_CMD_FIFO_STATUS) >> 16) & 0x1f) == 0; i++) {
			spin_us(500);
		}
		answer = peek(&swr_v2, SWRM_V2_CMD_FIFO_RD_FIFO);
		if (((answer >> 8) & 0xf) == read_id) {
			*value = (uint8_t)answer;
			return true;
		}
		spin_us(505);
		wr(at(&swr, SWRM_CMD_FIFO_CMD), 1);     /* (flushed, and asked again, as qcom.c does) */
		wr(at(&swr_v2, SWRM_V2_CMD_FIFO_RD_CMD), reg | (uint32_t)read_id << 16 | (uint32_t)device << 20 | 1u << 24);
		spin_us(255);
	}
	say("mic: SoundWire: device %u register %#x: no answer (fifo status %#x, last %#x, interrupts %#x)\n", device, reg,
	    peek(&swr_v2, SWRM_V2_CMD_FIFO_STATUS), answer, peek(&swr_v2, SWRM_V2_INTERRUPT_STATUS));
	return false;
}

static uint8_t codec_device;

/* The codec's TX device, enumerated: its device number, 0 if it did not show up within a second. */
static uint8_t
codec_wait(void)
{
	for (int waited = 0; waited < 1000; waited++) {
		for (uint8_t d = 1; d <= 11; d++) {
			uint64_t id = (uint64_t)peek(&swr, SWRM_ENUMERATOR_SLAVE_DEV_ID_2(d)) << 32 |
			    peek(&swr, SWRM_ENUMERATOR_SLAVE_DEV_ID_1(d));
			uint32_t status = (peek(&swr, SWRM_MCP_SLV_STATUS) >> (2 * d)) & 3;

			if ((id & 0xffffffffffffull) == CODEC_TX_ID && (status == 1 || status == 2)) {
				say("mic: THE CODEC'S TX DEVICE IS ON THE BUS: device %u (ID %#llx, status %u) after %d ms\n", d,
				    id & 0xffffffffffffull, status, waited);
				return d;
			}
		}
		sleep_ms(1);
	}
	say("mic: the codec's TX device did not show up within a second; the master has seen:\n");
	for (uint8_t d = 0; d <= 11; d++) {
		uint64_t id = (uint64_t)peek(&swr, SWRM_ENUMERATOR_SLAVE_DEV_ID_2(d)) << 32 | peek(&swr, SWRM_ENUMERATOR_SLAVE_DEV_ID_1(d));

		if (id != 0) {
			say("mic:   device %u: ID %#llx\n", d, id);
		}
	}
	say("mic:   slave status %#x, interrupts %#x\n", peek(&swr, SWRM_MCP_SLV_STATUS), peek(&swr_v2, SWRM_V2_INTERRUPT_STATUS));
	return 0;
}

static void
codec_look(void)
{
	static const struct { const char *name; uint16_t reg; } regs[] = {
		{ "SCP DEVICE_ID_0", 0x0050 }, { "SCP DEVICE_ID_1", 0x0051 }, { "SCP DEVICE_ID_2", 0x0052 },
		{ "DIGITAL_CHIP_ID0", 0x3401 }, { "DIGITAL_CHIP_ID1", 0x3402 }, { "DIGITAL_CHIP_ID2", 0x3403 },
		{ "DIGITAL_CHIP_ID3", 0x3404 },
	};

	for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		uint8_t value;

		if (swr_read(codec_device, regs[i].reg, &value)) {
			say("mic: the codec's %s (%#x) = %#x\n", regs[i].name, regs[i].reg, value);
		}
	}
}

/* mic=2: the codec up far enough to answer on SoundWire, and its chip ID read; then all of it undone. */
static void
bring_up(void)
{
	say("mic: mic=2: the codec out of reset, the SoundWire pins, the VA macro's clocks, the master, the codec waited for\n");
	broken = false;
	if (reset_release() && pins_on() && va_clocks_on() && master_on()) {
		codec_device = codec_wait();
		if (codec_device != 0) {
			codec_look();
		}
	}
}

static void
take_down(void)
{
	master_off();
	va_clocks_off();
	pins_restore();
	reset_restore();
}

/* ---- mic=3: the codec's registers, over SoundWire ------------------------------------------------------- */

static uint8_t write_id;

static bool
swr_write(uint8_t device, uint16_t reg, uint8_t value, uint8_t id)
{
	/* (room in the write FIFO: COMP_PARAMS says 16 deep) */
	for (int i = 0; i < 20 && ((peek(&swr_v2, SWRM_V2_CMD_FIFO_STATUS) >> 8) & 0x1f) >= 15; i++) {
		spin_us(500);
	}
	wr(at(&swr_v2, SWRM_V2_CMD_FIFO_WR_CMD), reg | (uint32_t)id << 16 | (uint32_t)device << 20 | (uint32_t)value << 24);
	spin_us(155);
	return true;
}

static uint8_t
next_id(void)
{
	write_id = write_id < 14 ? write_id + 1 : 0;
	return write_id;
}

/* A register of the codec's written and, unless `check' is 0, read back. */
static bool
codec_put(uint16_t reg, uint8_t value, uint8_t check)
{
	uint8_t back = 0;

	if (broken) {
		return false;
	}
	swr_write(codec_device, reg, value, next_id());
	if (check == 0) {
		say("mic: the codec's %#06x <- %#04x\n", reg, value);
		return true;
	}
	if (!swr_read(codec_device, reg, &back) || (back & check) != (value & check)) {
		say("mic: the codec's %#06x <- %#04x, but it reads %#04x: STOPPING HERE\n", reg, value, back);
		broken = true;
		return false;
	}
	say("mic: the codec's %#06x <- %#04x, reads back\n", reg, value);
	return true;
}

static bool
codec_bits(uint16_t reg, uint8_t mask, uint8_t value)
{
	uint8_t now = 0;

	if (broken || !swr_read(codec_device, reg, &now)) {
		broken = true;
		return false;
	}
	return codec_put(reg, (uint8_t)((now & ~mask) | (value & mask)), mask);
}

/* WCD939x (wcd939x.h) */
#define WCD_ANA_BIAS                    0x3001
#define WCD_ANA_TX_CH1                  0x300e
#define WCD_ANA_TX_CH2                  0x300f
#define WCD_ANA_MICB1                   0x3022
#define WCD_ANA_MICB2                   0x3023
#define WCD_ANA_MICB3                   0x3025
#define WCD_ANA_MICB4                   0x3026
#define WCD_MICB1_TEST_CTL_1            0x306b
#define WCD_MICB1_TEST_CTL_2            0x306c
#define WCD_MICB2_TEST_CTL_1            0x306e
#define WCD_MICB2_TEST_CTL_2            0x306f
#define WCD_MICB3_TEST_CTL_1            0x3071
#define WCD_MICB3_TEST_CTL_2            0x3072
#define WCD_MICB4_TEST_CTL_1            0x3074
#define WCD_MICB4_TEST_CTL_2            0x3075
#define WCD_TX_3_4_TEST_BLK_EN2         0x308f
#define WCD_HPH_OCP_CTL                 0x30ce
#define WCD_HPH_SURGE_EN                0x30e2
#define WCD_TX_NEW_CH12_MUX             0x3127
#define WCD_HPH_NEW_INT_RDAC_HD2_CTL_L  0x3140
#define WCD_HPH_NEW_INT_RDAC_HD2_CTL_R  0x3141
#define WCD_TXFE_ICTRL_STG2MAIN_ULP     0x31df
#define WCD_TXFE_ICTRL_STG2CASC_ULP     0x31e1
#define WCD_SWR_TX_CLK_RATE             0x3405
#define WCD_CDC_ANA_CLK_CTL             0x3408
#define WCD_CDC_DIG_CLK_CTL             0x3409
#define WCD_CDC_TX_ANA_MODE_0_1         0x3410
#define WCD_CDC_ANA_TX_CLK_CTL          0x3417
#define WCD_CDC_REQ_CTL                 0x3457
#define WCD_CDC_DMIC_CTL                0x345b
#define WCD_INTR_LEVEL_0                0x3474
#define WCD_E_CFG0                      0x3581
#define ADC_MODE_HIFI                   0x01    /* ADC_MODE_VAL_HIFI: what Android had (TX_ANA_MODE_0_1 0x11) */
#define MICB_VOUT_2750                  ((2750 - 1000) / 50)    /* the tree's qcom,cdc-micbias1..4-mv */

/* wcd939x_soc_codec_probe(): wcd939x_io_init(), the interrupts as edges; wcd939x_set_micbias_data() */
static bool
codec_init(void)
{
	if (!codec_bits(WCD_ANA_MICB1, 0x3f, MICB_VOUT_2750) || !codec_bits(WCD_ANA_MICB2, 0x3f, MICB_VOUT_2750) ||
	    !codec_bits(WCD_ANA_MICB3, 0x3f, MICB_VOUT_2750) || !codec_bits(WCD_ANA_MICB4, 0x3f, MICB_VOUT_2750) ||
	    !codec_bits(WCD_ANA_BIAS, 0x80, 0x80) || !codec_bits(WCD_ANA_BIAS, 0x40, 0x40)) {
		return false;
	}
	sleep_ms(10);
	if (!codec_bits(WCD_ANA_BIAS, 0x40, 0x00) ||
	    !codec_bits(WCD_HPH_NEW_INT_RDAC_HD2_CTL_L, 0x3f, 0x15) || !codec_bits(WCD_HPH_NEW_INT_RDAC_HD2_CTL_R, 0x3f, 0x15) ||
	    !codec_bits(WCD_CDC_DMIC_CTL, 0x02, 0x02) ||
	    !codec_bits(WCD_TXFE_ICTRL_STG2CASC_ULP, 0xf0, 1u << 4) || !codec_bits(WCD_TXFE_ICTRL_STG2CASC_ULP, 0x0f, 4) ||
	    !codec_bits(WCD_TXFE_ICTRL_STG2MAIN_ULP, 0x1f, 8) ||
	    !codec_bits(WCD_MICB1_TEST_CTL_1, 0xe0, 7u << 5) || !codec_bits(WCD_MICB2_TEST_CTL_1, 0xe0, 7u << 5) ||
	    !codec_bits(WCD_MICB3_TEST_CTL_1, 0xe0, 7u << 5) || !codec_bits(WCD_MICB4_TEST_CTL_1, 0xe0, 7u << 5) ||
	    !codec_bits(WCD_TX_3_4_TEST_BLK_EN2, 0x01, 0x00) ||
	    !codec_bits(WCD_HPH_SURGE_EN, 0xc0, 0x00) || !codec_bits(WCD_HPH_OCP_CTL, 0x12, 0x12) ||
	    !codec_put(WCD_E_CFG0, 0x05, 0) ||
	    !codec_put(WCD_INTR_LEVEL_0, 0, 0) || !codec_put(WCD_INTR_LEVEL_0 + 1, 0, 0) || !codec_put(WCD_INTR_LEVEL_0 + 2, 0, 0) ||
	    !codec_put(WCD_INTR_LEVEL_0 + 3, 0, 0)) {
		return false;
	}
	say("mic: the codec is set up as wcd939x_io_init() sets it up\n");
	return true;
}

static uint32_t mic_gain = 0x0e;        /* boot-arg mic_gain=N: "ADC1 Volume" (ANA_TX_CH1 [4:0]); 0x0e: what Android had */
static uint32_t test_bits;              /* boot-arg mic_test=N: 1 no mic bias, 2 ADC1's input held (HPF init) */
static bool adc_taken;

/* "MIC BIAS1" (wcd939x_micbias_control(MICB_ENABLE)), "ADC1 MUX" CH1_AMIC1, ADC1 and its request, HIFI */
static bool
adc1_on(void)
{
	adc_taken = true;
	return codec_bits(WCD_CDC_DIG_CLK_CTL, 0xf0, 0xf0) && codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10) &&
	       codec_bits(WCD_CDC_ANA_TX_CLK_CTL, 0x01, 0x01) && codec_bits(WCD_MICB1_TEST_CTL_2, 0x07, 0x07) &&
	       codec_bits(WCD_MICB2_TEST_CTL_2, 0x07, 0x07) && codec_bits(WCD_MICB3_TEST_CTL_2, 0x07, 0x07) &&
	       codec_bits(WCD_MICB4_TEST_CTL_2, 0x07, 0x07) &&
	       codec_bits(WCD_ANA_MICB1, 0xc0, (test_bits & 1) ? 0x00 : 0x40) &&
	       (sleep_ms(1), codec_bits(WCD_TX_NEW_CH12_MUX, 0x07, 1)) &&          /* ADC1 MUX: CH1_AMIC1 */
	       codec_bits(WCD_ANA_TX_CH1, 0x1f, (uint8_t)mic_gain) &&
	       /* wcd939x_codec_enable_adc() */
	       codec_bits(WCD_CDC_ANA_CLK_CTL, 0x08, 0x08) && codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10) &&
	       /* wcd939x_adc_enable_req() */
	       codec_bits(WCD_CDC_REQ_CTL, 0x02, 0x02) && codec_bits(WCD_CDC_REQ_CTL, 0x01, 0x00) &&
	       codec_bits(WCD_ANA_TX_CH2, 0x40, 0x40) && codec_bits(WCD_CDC_TX_ANA_MODE_0_1, 0x0f, ADC_MODE_HIFI) &&
	       codec_bits(WCD_CDC_DIG_CLK_CTL, 0x10, 0x10) && codec_bits(WCD_ANA_TX_CH2, 0x40, (test_bits & 2) ? 0x40 : 0x00) &&
	       /* wcd939x_tx_swr_ctrl(): the TX clock rate of HIFI, 9.6 MHz (0), both banks */
	       codec_bits(WCD_SWR_TX_CLK_RATE, 0xff, 0x00);
}

static void
adc1_off(void)
{
	if (!adc_taken) {
		return;
	}
	broken = false;
	(void)codec_bits(WCD_CDC_TX_ANA_MODE_0_1, 0x0f, 0);
	(void)codec_bits(WCD_CDC_DIG_CLK_CTL, 0x10, 0);
	(void)codec_bits(WCD_CDC_ANA_CLK_CTL, 0x18, 0);
	(void)codec_bits(WCD_ANA_MICB1, 0xc0, 0);
	(void)codec_bits(WCD_TX_NEW_CH12_MUX, 0x07, 0);
	adc_taken = false;
}

/* ---- mic=3: the data port: the codec's TX port 1 (ADC1..4) to the master's port 2 (tx-port-mapping <2 2 3 4>) --- */

#define SWRS_SCP_CONTROL                0x0044
#define SWRS_SCP_FRAME_CTRL_BANK(m)     (0x0060 + 0x10 * (m))
#define SWRS_DP1_CHANNEL_ENABLE(m)      (0x0120 + 0x10 * (m))
#define SWRS_DP1_SAMPLE_CTRL1(m)        (0x0122 + 0x10 * (m))
#define SWRS_DP1_SAMPLE_CTRL2(m)        (0x0123 + 0x10 * (m))
#define SWRS_DP1_OFFSET_CTRL1(m)        (0x0124 + 0x10 * (m))
#define SWRS_DP1_OFFSET_CTRL2(m)        (0x0125 + 0x10 * (m))
#define SWRS_DP1_HCTRL(m)               (0x0126 + 0x10 * (m))
#define SWRS_DP1_LANE_CTRL(m)           (0x0128 + 0x10 * (m))
/* the master's port n (v2.0 layout: swrm_v2_0_reg_layout, 0x1124 + 0x100 (n - 1) + 0x40 bank) */
#define SWRM_DP_PORT_CTRL(n, m)         (0x1124 + 0x100 * ((n) - 1) + 0x40 * (m))
#define SWRM_DP_PORT_CTRL_2(n, m)       (0x1128 + 0x100 * ((n) - 1) + 0x40 * (m))
#define SWRM_DP_BLOCK_CTRL_1(n)         (0x112c + 0x100 * ((n) - 1))
#define SWRM_DP_PORT_HCTRL(n, m)        (0x1134 + 0x100 * ((n) - 1) + 0x40 * (m))
#define MASTER_PORT                     2

/* sm8650.dtsi swr2: qcom,ports-sinterval-low 1, offset1 0, offset2 0, hstart/hstop default, lane 2 for port 2 */
static uint32_t port_si = 1, port_lane = 2;     /* boot-args mic_si=N, mic_lane=N */
static bool port_taken;

static bool
port_config(uint8_t bank)
{
	swr_write(codec_device, SWRS_DP1_SAMPLE_CTRL1(bank), (uint8_t)port_si, next_id());
	swr_write(codec_device, SWRS_DP1_SAMPLE_CTRL2(bank), 0, next_id());
	swr_write(codec_device, SWRS_DP1_OFFSET_CTRL1(bank), 0, next_id());
	swr_write(codec_device, SWRS_DP1_OFFSET_CTRL2(bank), 0, next_id());
	swr_write(codec_device, SWRS_DP1_HCTRL(bank), 0x0f, next_id());                /* hstart 0, hstop 15 */
	swr_write(codec_device, SWRS_DP1_LANE_CTRL(bank), (uint8_t)port_lane, next_id());
	swr_write(codec_device, SWRS_DP1_CHANNEL_ENABLE(bank), 0x01, next_id());       /* ADC1: channel 1 */
	say("mic: the codec's DP1, bank %u: channel 1, interval %u, offsets 0 0, lane %u\n", bank, port_si, port_lane);
	return put(&swr, "DP_PORT_CTRL (port 2): channel 1, offsets 0 0, interval", SWRM_DP_PORT_CTRL(MASTER_PORT, bank),
	           1u << 24 | port_si, 0xffffffff) &&
	       put(&swr, "DP_PORT_CTRL_2 (port 2): the lane", SWRM_DP_PORT_CTRL_2(MASTER_PORT, bank), port_lane, 0) &&
	       put(&swr, "DP_PORT_HCTRL (port 2): hstop 15, hstart 0", SWRM_DP_PORT_HCTRL(MASTER_PORT, bank), 0xf0, 0);
}

static bool
datapath_on(void)
{
	uint8_t bank, now_bank;

	port_taken = true;
	bank = (peek(&swr, SWRM_MCP_STATUS) & 1) ? 0 : 1;      /* the bank not in use */
	if (!put(&swr, "DP_BLOCK_CTRL_1 (port 2): 1 bit a sample", SWRM_DP_BLOCK_CTRL_1(MASTER_PORT), 0, 0) || !port_config(bank)) {
		return false;
	}
	/* qcom_swrm_pre_bank_switch(): the frame of the bank to come; then the switch, to all devices */
	if (!put_bits(&swr, "MCP_FRAME_CTRL (the bank to come): 50 x 16", SWRM_MCP_FRAME_CTRL_BANK(bank), 0xff,
	    SWR_ROWS_50 << 3 | SWR_COLS_16)) {
		return false;
	}
	swr_write(0xf, SWRS_SCP_FRAME_CTRL_BANK(bank), SWR_ROWS_50 << 3 | SWR_COLS_16, 0xf);
	sleep_ms(10);
	now_bank = peek(&swr, SWRM_MCP_STATUS) & 1;
	say("mic: the banks switched: the master is in bank %u now (asked for %u)\n", now_bank, bank);
	if (now_bank != bank || !port_config(bank ? 0 : 1)) {
		return false;
	}
	{
		uint8_t v[4] = { 0 };

		(void)swr_read(codec_device, SWRS_DP1_CHANNEL_ENABLE(bank), &v[0]);
		(void)swr_read(codec_device, SWRS_DP1_SAMPLE_CTRL1(bank), &v[1]);
		(void)swr_read(codec_device, SWRS_DP1_LANE_CTRL(bank), &v[2]);
		(void)swr_read(codec_device, SWRS_SCP_CONTROL, &v[3]);
		say("mic: the codec's DP1 in bank %u: channels %#x, interval %u, lane %u; SCP control %#x; master interrupts %#x\n",
		    bank, v[0], v[1], v[2], v[3], peek(&swr_v2, SWRM_V2_INTERRUPT_STATUS));
	}
	return true;
}

static void
datapath_off(void)
{
	if (!port_taken) {
		return;
	}
	broken = false;
	for (uint8_t b = 0; b < 2; b++) {
		swr_write(codec_device, SWRS_DP1_CHANNEL_ENABLE(b), 0, next_id());
		(void)put(&swr, "DP_PORT_CTRL (port 2): off", SWRM_DP_PORT_CTRL(MASTER_PORT, b), 0, 0);
	}
	port_taken = false;
}

/* ---- mic=3: the TX macro: its clocks, decimator 0 from SWR_MIC4 (Android's first: ADC_MUX0_CFG0 5) ---------- */

#define TX_MCLK_CONTROL         0x000
#define TX_FS_CNT_CONTROL       0x004
#define TX_ADC_MUX_CFG0(n)      (0x100 + 0x8 * (n))
#define TX_ADC_MUX_CFG1(n)      (0x104 + 0x8 * (n))
#define TX_PATH_CTL(n)          (0x400 + 0x80 * (n))
#define TX_PATH_CFG0(n)         (0x404 + 0x80 * (n))
#define TX_VOL_CTL(n)           (0x40c + 0x80 * (n))
#define TX_PATH_SEC2(n)         (0x418 + 0x80 * (n))
#define VA_SWR_MIC_CTL(n)       (0x0d0 + 0x4 * (n))
#define DEC                     0

static uint32_t smic_input = 5;         /* boot-arg mic_input=N: decimator 0's SWR mic (5: SWR_MIC4, Android's; 0: ZERO) */
static bool tx_taken, dec_taken, va_mic_taken;
static uint32_t found_va_mic[3];
static uint8_t hpf_cut_off[8];

static bool
tx_clocks_on(void)
{
	tx_taken = true;
	return put_bits(&tx_macro, "MCLK_CONTROL: on", TX_MCLK_CONTROL, 0x01, 0x01) &&
	       put_bits(&tx_macro, "FS_CNT_CONTROL: on, cleared", TX_FS_CNT_CONTROL, 0x03, 0x03) &&
	       put_bits(&tx_macro, "FS_CNT_CONTROL: on", TX_FS_CNT_CONTROL, 0x03, 0x01);
}

/* The SWR mics' clock dividers in the VA macro: 0xcc, what Android's were (mic-regs: 0x30d0..0x30d8) */
static bool
va_mics_on(void)
{
	for (unsigned i = 0; i < 3; i++) {
		found_va_mic[i] = peek(&va_macro, VA_SWR_MIC_CTL(i));
	}
	va_mic_taken = true;
	return put(&va_macro, "SWR_MIC_CTL0", VA_SWR_MIC_CTL(0), 0xcc, 0xff) &&
	       put(&va_macro, "SWR_MIC_CTL1", VA_SWR_MIC_CTL(1), 0xcc, 0xff) &&
	       put(&va_macro, "SWR_MIC_CTL2", VA_SWR_MIC_CTL(2), 0xcc, 0xff);
}

/* the mixer controls ("TX SMIC MUX0" SWR_MIC4, "TX DEC0 MUX" SWR_MIC), the rate, tx_macro_enable_dec() PRE/POST_PMU */
static bool
dec_on_one(unsigned d)
{
	uint32_t cfg0;

	dec_taken = true;
	if (!put_bits(&tx_macro, "TX0_TX_PATH_CFG0: an analog mic", TX_PATH_CFG0(d), 0x80, 0x00) ||
	    !put_bits(&tx_macro, "ADC_MUX0_CFG0: the SWR mic", TX_ADC_MUX_CFG0(d), 0x0f, smic_input & 0x0f) ||
	    !put_bits(&tx_macro, "ADC_MUX0_CFG1: SWR_MIC", TX_ADC_MUX_CFG1(d), 0x03, 0x01) ||
	    !put_bits(&tx_macro, "TX0_TX_PATH_CTL: 48 kHz", TX_PATH_CTL(d), 0x0f, 0x04) ||
	    !put_bits(&tx_macro, "TX0_TX_PATH_CFG0: mode 0", TX_PATH_CFG0(d), 0x06, 0x00) ||
	    !put_bits(&tx_macro, "TX0_TX_PATH_CTL: muted", TX_PATH_CTL(d), 0x10, 0x10) ||
	    !put_bits(&tx_macro, "TX0_TX_PATH_CTL: on", TX_PATH_CTL(d), 0x20, 0x20)) {
		return false;
	}
	cfg0 = peek(&tx_macro, TX_PATH_CFG0(d));
	hpf_cut_off[d] = (cfg0 & 0x60) >> 5;
	if (hpf_cut_off[d] != 2) {
		if (!put_bits(&tx_macro, "TX0_TX_PATH_CFG0: high-pass 150 Hz", TX_PATH_CFG0(d), 0x60, 2u << 5) ||
		    !put_bits(&tx_macro, "TX0_TX_PATH_SEC2: filter gate", TX_PATH_SEC2(d), 0x03, 0x02) ||
		    !put_bits(&tx_macro, "TX0_TX_PATH_SEC2", TX_PATH_SEC2(d), 0x03, 0x01)) {
			return false;
		}
		sleep_ms(6);
	}
	return put(&tx_macro, "TX0_TX_VOL_CTL: its gain again", TX_VOL_CTL(d), peek(&tx_macro, TX_VOL_CTL(d)), 0xff);
}

static bool
dec_unmute_one(unsigned d)
{
	return put_bits(&tx_macro, "TX0_TX_PATH_CTL: unmuted", TX_PATH_CTL(d), 0x10, 0x00);
}

static bool
dec_settled_one(unsigned d)
{
	if (hpf_cut_off[d] == 2) {
		return true;
	}
	return put_bits(&tx_macro, "TX0_TX_PATH_CFG0: high-pass as it was", TX_PATH_CFG0(d), 0x60, (uint32_t)hpf_cut_off[d] << 5) &&
	       put_bits(&tx_macro, "TX0_TX_PATH_SEC2", TX_PATH_SEC2(d), 0x03, 0x02) &&
	       (spin_us(21), put_bits(&tx_macro, "TX0_TX_PATH_SEC2", TX_PATH_SEC2(d), 0x03, 0x01));
}

static uint32_t mic_ch = 1;              /* boot-arg mic_ch=N: decimators 0..N-1, all from the same SWR mic, and N channels */

static bool
dec_on(void)
{
	for (unsigned d = 0; d < mic_ch; d++) {
		if (!dec_on_one(d)) {
			return false;
		}
	}
	return true;
}

static bool
dec_unmute(void)
{
	bool ok = true;

	for (unsigned d = 0; d < mic_ch; d++) {
		ok = dec_unmute_one(d) && ok;
	}
	return ok;
}

static bool
dec_settled(void)
{
	bool ok = true;

	for (unsigned d = 0; d < mic_ch; d++) {
		ok = dec_settled_one(d) && ok;
	}
	return ok;
}

static void
tx_off(void)
{
	broken = false;
	if (dec_taken) {
		for (unsigned d = 0; d < mic_ch; d++) {
			(void)put_bits(&tx_macro, "TXn_TX_PATH_CTL: muted", TX_PATH_CTL(d), 0x10, 0x10);
			(void)put_bits(&tx_macro, "TXn_TX_PATH_CTL: off", TX_PATH_CTL(d), 0x20, 0x00);
			(void)put_bits(&tx_macro, "ADC_MUXn_CFG1: none", TX_ADC_MUX_CFG1(d), 0x03, 0x00);
			(void)put_bits(&tx_macro, "ADC_MUXn_CFG0: ZERO", TX_ADC_MUX_CFG0(d), 0x0f, 0x00);
		}
		dec_taken = false;
	}
	if (va_mic_taken) {
		for (unsigned i = 0; i < 3; i++) {
			(void)put(&va_macro, "SWR_MIC_CTL, as it was found", VA_SWR_MIC_CTL(i), found_va_mic[i], 0);
		}
		va_mic_taken = false;
	}
	if (tx_taken) {
		(void)put_bits(&tx_macro, "FS_CNT_CONTROL: off", TX_FS_CNT_CONTROL, 0x01, 0x00);
		(void)put_bits(&tx_macro, "MCLK_CONTROL: off", TX_MCLK_CONTROL, 0x01, 0x00);
		tx_taken = false;
	}
}

/* ---- mic=3 as Android records (mic_android=1, the default): its writes, in its order --------------------------- */

/*
 * What Android's kernel wrote while the phone began to record (kprobes on __lpass_cdc_reg_write, swr_master_write
 * and swrm_cmd_fifo_wr_cmd: build/android-capture/mic-regs/mictrace3.txt), reads and the clock requests left out.
 * The four microphones: ADC1..4 of the codec, its TX port DP1 (ADC1, ADC2) to the master's port 3 on lane 1 and DP2
 * (ADC3, ADC4) to port 4 on lane 2, into the TX macro's decimators 0, 1, 3, 5 (SWR_MIC4, 5, 9, 8); out of the codec
 * DMA TX_3 with the mask 0x2b. Written into the bank not in use (1), the banks switched, then bank 0.
 */
enum { TXM, VAM, CODEC, MASTER, MASTER5, BCAST, WAIT };
static const struct { uint8_t to; uint16_t reg; uint32_t value; } android_on[] = {
	/* the decimators' inputs, the codec's ADC muxes, its TX channels */
	{ TXM, 0x104, 0x01 }, { TXM, 0x100, 0x05 }, { CODEC, 0x3127, 0x01 },
	{ TXM, 0x10c, 0x01 }, { TXM, 0x108, 0x06 }, { CODEC, 0x3127, 0x09 },
	{ TXM, 0x12c, 0x01 }, { TXM, 0x128, 0x09 }, { CODEC, 0x3128, 0x02 },
	{ TXM, 0x11c, 0x01 }, { TXM, 0x118, 0x0a }, { CODEC, 0x3128, 0x12 },
	{ CODEC, 0x300e, 0x2e }, { CODEC, 0x300f, 0x00 }, { CODEC, 0x3010, 0x20 }, { CODEC, 0x3011, 0x0e },
	/* the TX macro's SWR mic controls, its clocks */
	{ TXM, 0x088, 0x60 }, { TXM, 0x0c0, 0x0e }, { TXM, 0x0c4, 0x0e }, { TXM, 0x0c8, 0x0e }, { TXM, 0x0cc, 0x0e },
	{ TXM, 0x0d0, 0x0e }, { TXM, 0x0d4, 0x0e }, { TXM, 0x42c, 0x0a }, { TXM, 0x000, 0x01 }, { TXM, 0x004, 0x01 },
	/* the codec's clocks and the mic bias */
	{ CODEC, 0x3408, 0x10 }, { CODEC, 0x3417, 0x1f }, { CODEC, 0x306c, 0x01 }, { CODEC, 0x306f, 0x01 },
	{ CODEC, 0x3072, 0x81 }, { CODEC, 0x3075, 0x81 }, { CODEC, 0x3022, 0x63 },
	/* the decimators: rate and muted, then each on with its filter (6 ms each) */
	{ TXM, 0x400, 0x14 }, { TXM, 0x480, 0x14 }, { TXM, 0x580, 0x14 }, { TXM, 0x680, 0x14 },
	{ TXM, 0x400, 0x34 }, { TXM, 0x404, 0x50 }, { TXM, 0x418, 0x02 }, { TXM, 0x418, 0x01 }, { WAIT, 0, 6 }, { TXM, 0x40c, 0x00 },
	{ TXM, 0x480, 0x34 }, { TXM, 0x484, 0x50 }, { TXM, 0x498, 0x02 }, { TXM, 0x498, 0x01 }, { WAIT, 0, 6 }, { TXM, 0x48c, 0x00 },
	{ TXM, 0x580, 0x34 }, { TXM, 0x584, 0x50 }, { TXM, 0x598, 0x02 }, { TXM, 0x598, 0x01 }, { WAIT, 0, 6 }, { TXM, 0x58c, 0x00 },
	{ TXM, 0x680, 0x34 }, { TXM, 0x684, 0x50 }, { TXM, 0x698, 0x02 }, { TXM, 0x698, 0x01 }, { WAIT, 0, 6 }, { TXM, 0x68c, 0x00 },
	/* the ADCs' requests and modes (HIFI), their high-pass filters held and let go */
	{ CODEC, 0x3408, 0x18 }, { CODEC, 0x3457, 0x03 }, { CODEC, 0x3457, 0x02 }, { CODEC, 0x300f, 0x40 },
	{ CODEC, 0x3410, 0x01 }, { CODEC, 0x300f, 0x00 }, { CODEC, 0x300f, 0x20 }, { CODEC, 0x3410, 0x11 },
	{ CODEC, 0x300f, 0x00 }, { CODEC, 0x3011, 0x4e }, { CODEC, 0x3411, 0x01 }, { CODEC, 0x3011, 0x0e },
	{ CODEC, 0x3011, 0x2e }, { CODEC, 0x3411, 0x11 }, { CODEC, 0x3011, 0x0e },
	/* the ports, bank 1: the devices' clock halved; DP1 -> port 3 (lane 1), DP2 -> port 4 (lane 2) */
	{ BCAST, 0x00f0, 0x01 },
	{ CODEC, 0x0130, 0x03 }, { CODEC, 0x0132, 0x01 }, { CODEC, 0x0133, 0x00 }, { CODEC, 0x0134, 0x00 },
	{ CODEC, 0x0135, 0x00 }, { CODEC, 0x0138, 0x01 }, { CODEC, 0x0102, 0x00 }, { CODEC, 0x01d4, 0x00 },
	{ MASTER, 0x1364, 0x03000001 }, { MASTER, 0x137c, 0x00 }, { MASTER, 0x1368, 0x01 }, { MASTER, 0x1374, 0xf0 },
	{ CODEC, 0x0230, 0x03 }, { CODEC, 0x0232, 0x01 }, { CODEC, 0x0233, 0x00 }, { CODEC, 0x0234, 0x00 },
	{ CODEC, 0x0235, 0x00 }, { CODEC, 0x0238, 0x02 }, { CODEC, 0x0202, 0x00 }, { CODEC, 0x02d4, 0x00 },
	{ MASTER, 0x1464, 0x03000001 }, { MASTER, 0x147c, 0x00 }, { MASTER, 0x1468, 0x02 }, { MASTER, 0x1474, 0xf0 },
	/* the switch: the master's frame of bank 1, then the devices' */
	{ MASTER, 0x105c, 0x0005000f }, { BCAST, 0x0070, 0x0f }, { WAIT, 0, 10 },
	{ MASTER5, 0x008, 0x00080000 }, { MASTER5, 0x008, 0x00000400 },
	/* bank 0, the same */
	{ CODEC, 0x0120, 0x03 }, { CODEC, 0x0122, 0x01 }, { CODEC, 0x0123, 0x00 }, { CODEC, 0x0124, 0x00 },
	{ CODEC, 0x0125, 0x00 }, { CODEC, 0x0128, 0x01 }, { CODEC, 0x0102, 0x00 }, { CODEC, 0x01d4, 0x00 },
	{ MASTER, 0x1324, 0x03000001 }, { MASTER, 0x133c, 0x00 }, { MASTER, 0x1328, 0x01 }, { MASTER, 0x1334, 0xf0 },
	{ CODEC, 0x0220, 0x03 }, { CODEC, 0x0222, 0x01 }, { CODEC, 0x0223, 0x00 }, { CODEC, 0x0224, 0x00 },
	{ CODEC, 0x0225, 0x00 }, { CODEC, 0x0228, 0x02 }, { CODEC, 0x0202, 0x00 }, { CODEC, 0x02d4, 0x00 },
	{ MASTER, 0x1424, 0x03000001 }, { MASTER, 0x143c, 0x00 }, { MASTER, 0x1428, 0x02 }, { MASTER, 0x1434, 0xf0 },
	{ MASTER5, 0x008, 0x00080000 },
};
#define ANDROID_ON              (sizeof(android_on) / sizeof(android_on[0]))

/*
 * What Android wrote when its camera began to record a video (build/android-capture/mic-regs/vidtrace.txt, Nov 22
 * 2026; generated from the trace up to the decimators' unmute): all four microphones with their own mic biases (MICB1,
 * MICB3 and MICB4: the voice recorder had MICB1 alone, which is why its channels 1 and 3 were ten times quieter), the
 * ADCs in low power mode at 4.8 MHz (the ports' interval 3, not 1), gains 8, the decimators fed so: 0 SWR_MIC4 (ADC1,
 * the top), 1 SWR_MIC8 (ADC3, AMIC3 the bottom), 3 SWR_MIC5 (ADC2, AMIC4), 5 SWR_MIC9 (ADC4, AMIC5: the microphone by
 * the camera). The DMA then takes 16 bits (Android's video graph). mic_video=1, the default.
 */
static const struct { uint8_t to; uint16_t reg; uint32_t value; } android_video_on[] = {
	{ TXM, 0x104, 0x1 }, { WAIT, 0, 7 }, { TXM, 0x100, 0x5 }, { VAM, 0x0, 0x1 }, { VAM, 0x4, 0x3 }, { VAM, 0x4, 0x1 },
	{ VAM, 0x80, 0x2 }, { VAM, 0x8, 0x1 }, { WAIT, 0, 6 }, { CODEC, 0x3127, 0x1 }, { CODEC, 0x300e, 0x28 }, { TXM, 0x10c, 0x1 },
	{ TXM, 0x108, 0x9 }, { CODEC, 0x3128, 0x2 }, { CODEC, 0x3010, 0x28 }, { TXM, 0x12c, 0x1 }, { TXM, 0x128, 0xa }, { CODEC, 0x3128, 0x22 },
	{ CODEC, 0x3011, 0x8 }, { TXM, 0x11c, 0x1 }, { TXM, 0x118, 0x6 }, { CODEC, 0x3127, 0x21 }, { CODEC, 0x300f, 0x8 }, { WAIT, 0, 20 },
	{ CODEC, 0x3408, 0x10 }, { CODEC, 0x3417, 0x1f }, { CODEC, 0x306c, 0x1 }, { CODEC, 0x306f, 0x1 }, { CODEC, 0x3072, 0x81 }, { CODEC, 0x3075, 0x81 },
	{ CODEC, 0x3026, 0x63 }, { CODEC, 0x3022, 0x63 }, { CODEC, 0x3025, 0x63 }, { WAIT, 0, 4 }, { TXM, 0x88, 0x60 }, { TXM, 0xc0, 0xe },
	{ TXM, 0xc4, 0xe }, { TXM, 0xc8, 0xe }, { TXM, 0xcc, 0xe }, { TXM, 0xd0, 0xe }, { TXM, 0xd4, 0xe }, { TXM, 0x100, 0x5 },
	{ TXM, 0x104, 0x1 }, { TXM, 0x108, 0x9 }, { TXM, 0x10c, 0x1 }, { TXM, 0x118, 0x6 }, { TXM, 0x11c, 0x1 }, { TXM, 0x128, 0xa },
	{ TXM, 0x12c, 0x1 }, { TXM, 0x42c, 0xa }, { TXM, 0x0, 0x1 }, { TXM, 0x4, 0x1 }, { TXM, 0x400, 0x14 }, { TXM, 0x480, 0x14 },
	{ TXM, 0x580, 0x14 }, { TXM, 0x680, 0x14 }, { TXM, 0x400, 0x34 }, { TXM, 0x404, 0x50 }, { TXM, 0x418, 0x2 }, { TXM, 0x418, 0x1 },
	{ WAIT, 0, 7 }, { TXM, 0x40c, 0x0 }, { TXM, 0x480, 0x34 }, { TXM, 0x484, 0x50 }, { TXM, 0x498, 0x2 }, { TXM, 0x498, 0x1 },
	{ WAIT, 0, 6 }, { TXM, 0x48c, 0x0 }, { TXM, 0x580, 0x34 }, { TXM, 0x584, 0x50 }, { TXM, 0x598, 0x2 }, { TXM, 0x598, 0x1 },
	{ WAIT, 0, 6 }, { TXM, 0x58c, 0x0 }, { TXM, 0x680, 0x34 }, { TXM, 0x684, 0x50 }, { TXM, 0x698, 0x2 }, { TXM, 0x698, 0x1 },
	{ WAIT, 0, 6 }, { TXM, 0x68c, 0x0 }, { CODEC, 0x3408, 0x18 }, { CODEC, 0x3457, 0x3 }, { CODEC, 0x3457, 0x2 }, { CODEC, 0x300f, 0x48 },
	{ CODEC, 0x3410, 0x5 }, { CODEC, 0x300f, 0x8 }, { CODEC, 0x300f, 0x28 }, { CODEC, 0x3410, 0x55 }, { CODEC, 0x300f, 0x8 }, { CODEC, 0x3011, 0x48 },
	{ CODEC, 0x3411, 0x5 }, { CODEC, 0x3011, 0x8 }, { CODEC, 0x3011, 0x28 }, { CODEC, 0x3411, 0x55 }, { CODEC, 0x3011, 0x8 }, { CODEC, 0x3405, 0x10 },
	{ BCAST, 0xf0, 0x1 }, { CODEC, 0x130, 0x3 }, { CODEC, 0x132, 0x3 }, { CODEC, 0x133, 0x0 }, { CODEC, 0x134, 0x0 }, { CODEC, 0x135, 0x0 },
	{ CODEC, 0x138, 0x1 }, { CODEC, 0x102, 0x0 }, { CODEC, 0x1d4, 0x0 }, { MASTER, 0x1364, 0x3000003 }, { MASTER, 0x137c, 0x0 }, { MASTER, 0x1368, 0x1 },
	{ MASTER, 0x1374, 0xf0 }, { CODEC, 0x230, 0x3 }, { CODEC, 0x232, 0x3 }, { CODEC, 0x233, 0x0 }, { CODEC, 0x234, 0x0 }, { CODEC, 0x235, 0x0 },
	{ CODEC, 0x238, 0x2 }, { CODEC, 0x202, 0x0 }, { CODEC, 0x2d4, 0x0 }, { MASTER, 0x1464, 0x3000003 }, { MASTER, 0x147c, 0x0 }, { MASTER, 0x1468, 0x2 },
	{ MASTER, 0x1474, 0xf0 }, { MASTER, 0x105c, 0x5000f }, { BCAST, 0x70, 0xf }, { CODEC, 0x120, 0x3 }, { CODEC, 0x122, 0x3 }, { CODEC, 0x123, 0x0 },
	{ CODEC, 0x124, 0x0 }, { CODEC, 0x125, 0x0 }, { CODEC, 0x128, 0x1 }, { CODEC, 0x102, 0x0 }, { CODEC, 0x1d4, 0x0 }, { MASTER, 0x1324, 0x3000003 },
	{ MASTER, 0x133c, 0x0 }, { MASTER, 0x1328, 0x1 }, { MASTER, 0x1334, 0xf0 }, { CODEC, 0x220, 0x3 }, { CODEC, 0x222, 0x3 }, { CODEC, 0x223, 0x0 },
	{ CODEC, 0x224, 0x0 }, { CODEC, 0x225, 0x0 }, { CODEC, 0x228, 0x2 }, { CODEC, 0x202, 0x0 }, { CODEC, 0x2d4, 0x0 }, { MASTER, 0x1424, 0x3000003 },
	{ MASTER, 0x143c, 0x0 }, { MASTER, 0x1428, 0x2 }, { MASTER, 0x1434, 0xf0 }, { CODEC, 0x3405, 0x11 }, { CODEC, 0x3405, 0x10 }, { CODEC, 0x3405, 0x0 },
};
#define ANDROID_VIDEO_ON        (sizeof(android_video_on) / sizeof(android_video_on[0]))
static uint32_t mic_video = 1;          /* boot-arg mic_video=0: the voice recorder's way (one mic bias) */
static uint32_t mic_android = 1;        /* boot-arg mic_android=0: mic=3 as written from Linux's drivers (one channel) */
static bool android_taken;

static bool
android_path_on(void)
{
	android_taken = true;
	for (size_t j = 0, n = mic_video ? ANDROID_VIDEO_ON : ANDROID_ON; j < n; j++) {
		const typeof(android_on[0]) *e = mic_video ? (const void *)&android_video_on[j] : (const void *)&android_on[j];
		size_t i = 0;
		typeof(android_on[0]) one = *e;
		const typeof(android_on[0]) *android_on_one = &one;
#define android_on android_on_one
		switch (android_on[i].to) {
		case TXM:
			wr(at(&tx_macro, android_on[i].reg), android_on[i].value);
			break;
		case VAM:
			wr(at(&va_macro, android_on[i].reg), android_on[i].value);
			break;
		case CODEC:
			swr_write(codec_device, android_on[i].reg, (uint8_t)android_on[i].value, next_id());
			break;
		case MASTER:
			wr(at(&swr, android_on[i].reg), android_on[i].value);
			break;
		case MASTER5:
			wr(at(&swr_v2, android_on[i].reg), android_on[i].value);
			break;
		case BCAST:
			swr_write(0xf, android_on[i].reg, (uint8_t)android_on[i].value, 0xf);
			sleep_ms(1);
			break;
		case WAIT:
			sleep_ms(android_on[i].value);
			break;
		}
#undef android_on
	}
	{
		uint8_t v[6] = { 0 };

		(void)swr_read(codec_device, 0x0130, &v[0]);
		(void)swr_read(codec_device, 0x0230, &v[1]);
		(void)swr_read(codec_device, 0x3022, &v[2]);
		(void)swr_read(codec_device, 0x3410, &v[3]);
		(void)swr_read(codec_device, 0x3127, &v[4]);
		(void)swr_read(codec_device, SWRS_SCP_CONTROL, &v[5]);
		say("mic: Android's %u writes (%s) done: the master in bank %u (frame %#x, %#x), its ports 3 and 4 %#x %#x; the codec's DP1 "
		    "%#x DP2 %#x, MICB1 %#x, ADC modes %#x, mux %#x, SCP %#x; the TX macro's decimators %#x %#x %#x %#x; master "
		    "interrupts %#x\n", (unsigned)(mic_video ? ANDROID_VIDEO_ON : ANDROID_ON), mic_video ? "its camera's" : "its voice recorder's", peek(&swr, SWRM_MCP_STATUS) & 1, peek(&swr, SWRM_MCP_FRAME_CTRL_BANK(0)),
		    peek(&swr, SWRM_MCP_FRAME_CTRL_BANK(1)), peek(&swr, 0x1324), peek(&swr, 0x1424), v[0], v[1], v[2], v[3], v[4], v[5],
		    peek(&tx_macro, 0x400), peek(&tx_macro, 0x480), peek(&tx_macro, 0x580), peek(&tx_macro, 0x680),
		    peek(&swr_v2, SWRM_V2_INTERRUPT_STATUS));
	}
	return true;
}

/* after 100 ms: the decimators unmuted; after 300 ms: their filters back (Android: 0x24, then CFG0 0x10, SEC2 2, 1) */
static void
android_unmute(void)
{
	static const uint16_t ctl[4] = { 0x400, 0x480, 0x580, 0x680 };

	for (unsigned i = 0; i < 4; i++) {
		wr(at(&tx_macro, ctl[i]), 0x24);
	}
	say("mic: the four decimators unmuted (%#x %#x %#x %#x)\n", peek(&tx_macro, 0x400), peek(&tx_macro, 0x480),
	    peek(&tx_macro, 0x580), peek(&tx_macro, 0x680));
}

static void
android_settled(void)
{
	static const uint16_t ctl[4] = { 0x400, 0x480, 0x580, 0x680 };

	for (unsigned i = 0; i < 4; i++) {
		wr(at(&tx_macro, ctl[i] + 4), 0x10);
		wr(at(&tx_macro, ctl[i] + 0x18), 0x02);
		wr(at(&tx_macro, ctl[i] + 0x18), 0x01);
	}
}

static void
android_path_off(void)
{
	static const uint16_t ctl[4] = { 0x400, 0x480, 0x580, 0x680 };

	if (!android_taken) {
		return;
	}
	for (uint8_t b = 0; b < 2; b++) {
		swr_write(codec_device, 0x0120 + 0x10 * b, 0, next_id());
		swr_write(codec_device, 0x0220 + 0x10 * b, 0, next_id());
		wr(at(&swr, 0x1324 + 0x40 * b), 0);
		wr(at(&swr, 0x1424 + 0x40 * b), 0);
	}
	for (unsigned i = 0; i < 4; i++) {
		wr(at(&tx_macro, ctl[i]), 0x14);
		wr(at(&tx_macro, ctl[i]), 0x04);
	}
	swr_write(codec_device, 0x3022, 0x23, next_id());       /* MICB1 off */
	swr_write(codec_device, 0x3025, 0x23, next_id());       /* MICB3 off (the camera's way has it on) */
	swr_write(codec_device, 0x3026, 0x23, next_id());       /* MICB4 off */
	swr_write(codec_device, 0x3410, 0x00, next_id());
	swr_write(codec_device, 0x3411, 0x00, next_id());
	swr_write(codec_device, 0x3408, 0x00, next_id());
	for (uint16_t r = 0x100; r <= 0x12c; r += 4) {
		wr(at(&tx_macro, r), 0);
	}
	wr(at(&tx_macro, 0x004), 0);
	wr(at(&tx_macro, 0x000), 0);
	android_taken = false;
	say("mic: Android's path taken down\n");
}

/* ---- mic=3: the DSP's recording graph, in the speakers' shared memory (hakios.sound_shennong.c) ----------------------- */

#define APM_PORT                                1
#define APM_CMD_GRAPH_OPEN                      0x01001000u
#define APM_CMD_GRAPH_PREPARE                   0x01001001u
#define APM_CMD_GRAPH_START                     0x01001002u
#define APM_CMD_GRAPH_STOP                      0x01001003u
#define APM_CMD_GRAPH_CLOSE                     0x01001004u
#define APM_CMD_SET_CFG                         0x01001006u
#define APM_PARAM_ID_CONTAINER_CONFIG           0x08001000u
#define APM_PARAM_ID_SUB_GRAPH_CONFIG           0x08001001u
#define APM_PARAM_ID_MODULE_LIST                0x08001002u
#define APM_PARAM_ID_MODULE_PROP                0x08001003u
#define APM_PARAM_ID_MODULE_CONN                0x08001004u
#define APM_PARAM_ID_SUB_GRAPH_LIST             0x08001005u
#define MODULE_ID_RD_SHARED_MEM_EP              0x07001001u
#define MODULE_ID_PCM_CNV                       0x07001003u
#define MODULE_ID_PCM_ENC                       0x07001004u
#define MODULE_ID_CODEC_DMA_SOURCE              0x07001024u
#define PARAM_ID_PCM_OUTPUT_FORMAT_CFG          0x08001008u
#define PARAM_ID_HW_EP_MF_CFG                   0x08001017u
#define PARAM_ID_CODEC_DMA_INTF_CFG             0x08001063u
#define DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2    0x0400100bu
#define DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2 0x05001005u
/* (Android's own numbers for these, from its graph: our earlier 0x40xx/0x50xx/0x60xx left the end point refusing all) */
#define SG_MIC_DEVICE           0xb0000039u
#define SG_MIC_STREAM           0xb000010fu
#define CONTAINER_MIC_DEVICE    0xe0000045u
#define CONTAINER_MIC_STREAM    0xe000016du
#define IID_DMA                 0x43af
#define IID_CNV                 0x46f4
#define IID_ENC                 0x46f5
#define IID_RD_EP               0x46f7
#define READ_TOKEN              0x40000000u
#define MIC_RATE                48000
#define MIC_PERIOD_FRAMES       (mic_ch > 2 ? 480u : 960u)      /* 20 ms (10 ms for more than two channels) */
#define MIC_PERIOD_BYTES        (MIC_PERIOD_FRAMES * 2 * mic_ch)

static uint32_t *build;                 /* the parameters being built (in params[]) */
static uint32_t params[256];

static uint32_t *
param(uint32_t iid, uint32_t id, uint32_t size)
{
	uint32_t *w = build;

	w[0] = iid;
	w[1] = id;
	w[2] = size;
	w[3] = 0;
	build = w + 4 + (size + 7) / 8 * 2;
	bzero(w + 4, (size + 7) / 8 * 8);
	return w + 4;
}

static uint32_t
built(void)
{
	return (uint32_t)((uintptr_t)build - (uintptr_t)params);
}

static bool
apm(const char *what, uint32_t opcode)
{
	return hakios_sound_shennong_apm(what, APM_PORT, opcode, params, built());
}

static void
sub_graphs(void)
{
	uint32_t *w;

	build = params;
	w = param(APM_PORT, APM_PARAM_ID_SUB_GRAPH_LIST, 12);
	w[0] = 2;
	w[1] = SG_MIC_DEVICE;
	w[2] = SG_MIC_STREAM;
}

static void
sub_graph(uint32_t id)
{
	uint32_t *w;

	build = params;
	w = param(APM_PORT, APM_PARAM_ID_SUB_GRAPH_LIST, 8);
	w[0] = 1;
	w[1] = id;
}

static uint32_t dma_bits = 24;          /* boot-arg mic_bits=N: the DMA's sample width (24, Android's; 16, 32) */
static uint32_t rd_cfg = 1;             /* boot-arg mic_rdcfg=0: no PARAM_ID_RD_SH_MEM_CFG for the end point; N > 1: N - 1 frames a buffer */
static uint32_t rd_delay = 100;         /* boot-arg mic_rddelay=ms: the first reads that long after the start */
static uint32_t power_mode = 2;         /* boot-arg mic_pm=N: the DMA's power mode (2: as Android's HAL gives its end points) */
static uint32_t ep_1233 = 0;            /* boot-arg mic_1233=0: without 0x08001233 = 1 */
static uint32_t dma_upstream = 1;       /* boot-arg mic_up=0: without Linux's frame size factor and power mode for the DMA */
static uint32_t start_each;             /* boot-arg mic_start=1: each sub-graph started alone, to see which the DSP refuses */

static bool graph_open, graph_started;
static uint32_t mic_graph;
static void android_sub_graphs(void);

/* Android's recording graph, made small: the codec DMA source (TX_3) in a device sub-graph; PCM converter, PCM
 * encoder and the shared memory end point that we read in a stream sub-graph. The properties are Android's.
 */
static bool
graph_on(void)
{
	uint32_t *w;

	build = params;
	w = param(APM_PORT, APM_PARAM_ID_SUB_GRAPH_CONFIG, 4 + 2 * 44);
	*w++ = 2;
	*w++ = SG_MIC_DEVICE; *w++ = 3;
	*w++ = 0x0800100e; *w++ = 4; *w++ = 2;          /* performance mode: as Android's device sub-graph */
	*w++ = 0x0800100f; *w++ = 4; *w++ = 1;          /* direction: TX */
	*w++ = 0x08001010; *w++ = 4; *w++ = 0xffffffff; /* scenario */
	*w++ = SG_MIC_STREAM; *w++ = 3;
	*w++ = 0x0800100e; *w++ = 4; *w++ = 1;
	*w++ = 0x0800100f; *w++ = 4; *w++ = 1;
	*w++ = 0x08001010; *w++ = 4; *w++ = 2;          /* scenario: record */
	w = param(APM_PORT, APM_PARAM_ID_CONTAINER_CONFIG, 4 + 2 * 96);
	*w++ = 2;
	*w++ = CONTAINER_MIC_DEVICE; *w++ = 7;
	*w++ = 0x08001011; *w++ = 8; *w++ = 1; *w++ = 0x0b001001;
	*w++ = 0x08001012; *w++ = 4; *w++ = 4;          /* global device */
	*w++ = 0x08001013; *w++ = 4; *w++ = 0x2000;
	*w++ = 0x08001014; *w++ = 4; *w++ = 2;
	*w++ = 0x08001174; *w++ = 4; *w++ = 2;
	*w++ = 0x080010cb; *w++ = 4; *w++ = 0xffffffff;
	*w++ = 0x0800124d; *w++ = 4; *w++ = 1;
	*w++ = CONTAINER_MIC_STREAM; *w++ = 7;
	/* (0x0b001001, as Android's e000016d that holds its end point: in a 0x0b001000 container ours was never made) */
	*w++ = 0x08001011; *w++ = 8; *w++ = 1; *w++ = 0x0b001001;
	*w++ = 0x08001012; *w++ = 4; *w++ = 1;          /* stream */
	*w++ = 0x08001013; *w++ = 4; *w++ = 0x2000;
	*w++ = 0x08001014; *w++ = 4; *w++ = 2;
	*w++ = 0x08001174; *w++ = 4; *w++ = 1;
	*w++ = 0x080010cb; *w++ = 4; *w++ = 0xffffffff;
	*w++ = 0x0800124d; *w++ = 4; *w++ = 1;
	w = param(APM_PORT, APM_PARAM_ID_MODULE_LIST, 4 + 2 * 12 + 4 * 8);
	*w++ = 2;
	*w++ = SG_MIC_DEVICE; *w++ = CONTAINER_MIC_DEVICE; *w++ = 1;
	*w++ = MODULE_ID_CODEC_DMA_SOURCE; *w++ = IID_DMA;
	*w++ = SG_MIC_STREAM; *w++ = CONTAINER_MIC_STREAM; *w++ = 3;
	*w++ = MODULE_ID_PCM_CNV; *w++ = IID_CNV;
	*w++ = MODULE_ID_PCM_ENC; *w++ = IID_ENC;
	*w++ = MODULE_ID_RD_SHARED_MEM_EP; *w++ = IID_RD_EP;
	w = param(APM_PORT, APM_PARAM_ID_MODULE_PROP, 4 + 4 * 24);
	*w++ = 4;
	*w++ = IID_DMA; *w++ = 1; *w++ = 0x08001015; *w++ = 8; *w++ = 0; *w++ = 1;
	*w++ = IID_CNV; *w++ = 1; *w++ = 0x08001015; *w++ = 8; *w++ = 1; *w++ = 1;
	*w++ = IID_ENC; *w++ = 1; *w++ = 0x08001015; *w++ = 8; *w++ = 1; *w++ = 1;
	*w++ = IID_RD_EP; *w++ = 1; *w++ = 0x08001015; *w++ = 8; *w++ = 1; *w++ = 0;
	w = param(APM_PORT, APM_PARAM_ID_MODULE_CONN, 4 + 3 * 16);
	*w++ = 3;
	*w++ = IID_DMA; *w++ = 1; *w++ = IID_CNV; *w++ = 2;
	*w++ = IID_CNV; *w++ = 1; *w++ = IID_ENC; *w++ = 2;
	*w++ = IID_ENC; *w++ = 1; *w++ = IID_RD_EP; *w++ = 2;
	if (!apm("the APM: the recording graph, opened", APM_CMD_GRAPH_OPEN)) {
		return false;
	}
	graph_open = true;
	/* the formats: the DMA's (Android's, one channel: decimator 0), then 16 bits mono out of the converter and encoder */
	build = params;
	w = param(IID_DMA, PARAM_ID_HW_EP_MF_CFG, 12);
	w[0] = MIC_RATE; w[1] = dma_bits | mic_ch << 16; w[2] = 1;                  /* rate; bits (24), one channel; fixed point */
	w = param(IID_DMA, PARAM_ID_CODEC_DMA_INTF_CFG, 16);
	w[0] = 1; w[1] = 4; w[2] = mic_android ? 0x2b : (1u << mic_ch) - 1; w[3] = 0;                /* RXTX, TX_3 (index 4), decimators 0.. */
	if (dma_upstream) {
		/* (audioreach_codec_dma_set_media_format(): Linux sends these two as well; Android did not) */
		w = param(IID_DMA, 0x08001018u, 4);                             /* PARAM_ID_HW_EP_FRAME_SIZE_FACTOR */
		w[0] = 1;
		w = param(IID_DMA, 0x08001176u, 4);                             /* PARAM_ID_HW_EP_POWER_MODE_CFG */
		w[0] = power_mode;
		/*
		 * (the Android HAL's calibration for another hardware end point, in a shared-memory snapshot of its
		 * (android-capture/snaps.tar, snap_000 0x1320): MF_CFG, FRAME_SIZE_FACTOR 1, POWER_MODE 2 and 0x08001233 = 1)
		 */
		w = param(IID_DMA, 0x0800108au, 2);                             /* (Android's calibration: two bytes, 0) */
		w[0] = 0;
		if (ep_1233) {
			w = param(IID_DMA, 0x08001233u, 4);
			w[0] = 1;
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		w = param(i == 0 ? IID_CNV : IID_ENC, PARAM_ID_PCM_OUTPUT_FORMAT_CFG, 12 + 16 + mic_ch);
		w[0] = 1; w[1] = 0x09001000; w[2] = 16 + mic_ch;                         /* fixed point, PCM, 17 bytes: */
		w[3] = 16 | 1u << 16;                                           /* 16 bits, LSB aligned */
		w[4] = 16 | 15u << 16;                                          /* 16 a sample, Q15 */
		w[5] = 1 | 1u << 16;                                            /* little endian, interleaved */
		w[6] = 0 | mic_ch << 16;                                        /* channels */
		w[7] = mic_ch == 1 ? 3 : 0x04030201;                            /* FC; or L, R, C, LS */
	}
	if (rd_cfg) {
		/* PARAM_ID_RD_SH_MEM_CFG (audioreach.h): frames per buffer (0: as many as fit), no metadata */
		w = param(IID_RD_EP, 0x08001007u, 8);
		w[0] = rd_cfg == 1 ? 0 : rd_cfg - 1;
		w[1] = 0;
	}
	{
		/* each parameter on its own, to see which one the DSP refuses; the refused are said and left out */
		uint32_t all = built(), at = 0, copy[256];
		char what[96];

		memcpy(copy, params, all);
		while (at + 16 <= all) {
			uint32_t *h = (uint32_t *)((uint8_t *)copy + at), one = 16 + ((h[2] + 7) & ~7u);

			memcpy(params, h, one);
			build = (uint32_t *)((uint8_t *)params + one);
			snprintf(what, sizeof(what), "the APM: instance %#x, parameter %#x (%u bytes)", h[0], h[1], h[2]);
			(void)apm(what, APM_CMD_SET_CFG);
			at += one;
		}
	}
	sub_graphs();
	if (!apm("the APM: the recording graph, prepared", APM_CMD_GRAPH_PREPARE)) {
		return false;
	}
	if (start_each) {
		sub_graph(SG_MIC_DEVICE);
		if (!apm("the APM: the recording graph's device sub-graph (the codec DMA), started alone", APM_CMD_GRAPH_START)) {
			return false;
		}
		graph_started = true;
		sub_graph(SG_MIC_STREAM);
		return apm("the APM: the recording graph's stream sub-graph (converter, encoder, end point), started alone",
		           APM_CMD_GRAPH_START);
	}
	sub_graphs();
	if (!apm("the APM: the recording graph, started", APM_CMD_GRAPH_START)) {
		return false;
	}
	graph_started = true;
	return true;
}

static void
graph_off(void)
{
	if (graph_started) {
		if (mic_graph) {
			android_sub_graphs();
		} else {
			sub_graphs();
		}
		(void)apm("the APM: the recording graph, stopped", APM_CMD_GRAPH_STOP);
		graph_started = false;
	}
	if (graph_open) {
		if (mic_graph) {
			android_sub_graphs();
		} else {
			sub_graphs();
		}
		(void)apm("the APM: the recording graph, closed", APM_CMD_GRAPH_CLOSE);
		graph_open = false;
	}
}


/* ---- mic=3 with Android's own recording graph (mic_graph=1) ---------------------------------------------------- */

/*
 * The APM_CMD_GRAPH_OPEN that Android's audio HAL sent (build/android-capture/mic-open-890-at-0x1000.bin, 0x890 bytes
 * out of band): three sub-graphs, b0000039 the device (codec DMA 43af, logging 4147, 4167), b00001bb processing,
 * b000010f the stream (... PCM converter 46f4, encoder 46f5, the shared memory end point 46f7). Its one connection to
 * a module outside it (4167 -> 4021, the echo reference) taken out.
 */
static const uint32_t android_graph[] = {
	0x00000001, 0x08001001, 0x00000030, 0x00000000, 0x00000001, 0xb000010f, 0x00000003, 0x0800100e,
	0x00000004, 0x00000001, 0x0800100f, 0x00000004, 0x00000001, 0x08001010, 0x00000004, 0x00000002,
	0x00000001, 0x08001000, 0x000000c4, 0x00000000, 0x00000002, 0xe000016d, 0x00000007, 0x08001011,
	0x00000008, 0x00000001, 0x0b001001, 0x08001012, 0x00000004, 0x00000001, 0x08001013, 0x00000004,
	0x00002000, 0x08001014, 0x00000004, 0x00000002, 0x08001174, 0x00000004, 0x00000001, 0x080010cb,
	0x00000004, 0xffffffff, 0x0800124d, 0x00000004, 0x00000001, 0xe000016e, 0x00000007, 0x08001014,
	0x00000004, 0x00000002, 0x08001013, 0x00000004, 0x00001000, 0x08001011, 0x00000008, 0x00000001,
	0x0b001000, 0x08001012, 0x00000004, 0x00000001, 0x08001174, 0x00000004, 0x00000001, 0x080010cb,
	0x00000004, 0xffffffff, 0x0800124d, 0x00000004, 0x00000001, 0x00000000, 0x00000001, 0x08001002,
	0x00000054, 0x00000000, 0x00000002, 0xb000010f, 0xe000016d, 0x00000006, 0x0700101b, 0x000046f3,
	0x07001003, 0x000046f4, 0x07001004, 0x000046f5, 0x0700101a, 0x000046f6, 0x07001001, 0x000046f7,
	0x0700101a, 0x000046f8, 0xb000010f, 0xe000016e, 0x00000001, 0x07001015, 0x000046f9, 0x00000000,
	0x00000001, 0x08001003, 0x000000ac, 0x00000000, 0x00000007, 0x000046f3, 0x00000001, 0x08001015,
	0x00000008, 0x00000001, 0x00000001, 0x000046f4, 0x00000001, 0x08001015, 0x00000008, 0x00000001,
	0x00000001, 0x000046f5, 0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000001, 0x000046f6,
	0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000001, 0x000046f7, 0x00000001, 0x08001015,
	0x00000008, 0x00000001, 0x00000000, 0x000046f9, 0x00000001, 0x08001015, 0x00000008, 0x00000001,
	0x00000001, 0x000046f8, 0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000001, 0x00000000,
	0x00000001, 0x08001004, 0x00000064, 0x00000000, 0x00000006, 0x000046f3, 0x00000001, 0x000046f4,
	0x00000002, 0x000046f4, 0x00000001, 0x000046f5, 0x00000002, 0x000046f5, 0x00000001, 0x000046f6,
	0x00000002, 0x000046f6, 0x00000001, 0x000046f7, 0x00000002, 0x000046f8, 0x00000001, 0x000046f3,
	0x00000002, 0x000046f9, 0x00000001, 0x000046f8, 0x00000002, 0x00000000, 0x00000001, 0x08001001,
	0x00000030, 0x00000000, 0x00000001, 0xb00001bb, 0x00000003, 0x0800100e, 0x00000004, 0x00000001,
	0x0800100f, 0x00000004, 0x00000001, 0x08001010, 0x00000004, 0xffffffff, 0x00000001, 0x08001000,
	0x000000c4, 0x00000000, 0x00000002, 0xe000020f, 0x00000007, 0x080010cb, 0x00000004, 0xffffffff,
	0x08001012, 0x00000004, 0x00000003, 0x08001013, 0x00000004, 0x00001000, 0x08001014, 0x00000004,
	0x00000002, 0x08001011, 0x00000008, 0x00000001, 0x0b001000, 0x0800124d, 0x00000004, 0x00000001,
	0x08001174, 0x00000004, 0x00000001, 0xe00001f7, 0x00000007, 0x080010cb, 0x00000004, 0xffffffff,
	0x08001012, 0x00000004, 0x00000003, 0x08001013, 0x00000004, 0x00001000, 0x08001014, 0x00000004,
	0x00000002, 0x08001011, 0x00000008, 0x00000001, 0x0b001000, 0x0800124d, 0x00000004, 0x00000001,
	0x08001174, 0x00000004, 0x00000001, 0x00000000, 0x00000001, 0x08001002, 0x0000007c, 0x00000000,
	0x00000002, 0xb00001bb, 0xe000020f, 0x00000009, 0x07001015, 0x00004a13, 0x0700101a, 0x00004a14,
	0x07001014, 0x00004a17, 0x07001017, 0x00004a18, 0x1000a020, 0x00004a1a, 0x07001002, 0x00004a1b,
	0x0700101a, 0x000040e6, 0x1000a030, 0x0000498e, 0x0700101a, 0x00004990, 0xb00001bb, 0xe00001f7,
	0x00000003, 0x07001011, 0x0000404f, 0x0700101a, 0x000040e5, 0x070010d8, 0x00004b2d, 0x00000000,
	0x00000001, 0x08001003, 0x00000124, 0x00000000, 0x0000000c, 0x00004a13, 0x00000001, 0x08001015,
	0x00000008, 0x00000001, 0x00000001, 0x00004a14, 0x00000001, 0x08001015, 0x00000008, 0x00000001,
	0x00000001, 0x00004a17, 0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000001, 0x00004a18,
	0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000001, 0x00004a1a, 0x00000001, 0x08001015,
	0x00000008, 0x00000001, 0x00000001, 0x00004a1b, 0x00000001, 0x08001015, 0x00000008, 0x00000001,
	0x00000001, 0x0000404f, 0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000004, 0x000040e5,
	0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000001, 0x000040e6, 0x00000001, 0x08001015,
	0x00000008, 0x00000001, 0x00000001, 0x0000498e, 0x00000001, 0x08001015, 0x00000008, 0x00000001,
	0x00000001, 0x00004990, 0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000001, 0x00004b2d,
	0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x00000001, 0x00000000, 0x00000001, 0x08001004,
	0x000000b4, 0x00000000, 0x0000000b, 0x00004a1b, 0x00000001, 0x00004a17, 0x00000002, 0x000040e5,
	0x00000001, 0x0000404f, 0x00000002, 0x00004a13, 0x00000001, 0x00004a1a, 0x00000002, 0x00004a1a,
	0x00000001, 0x00004a14, 0x00000002, 0x00004a17, 0x00000001, 0x00004a18, 0x00000002, 0x00004a18,
	0x00000001, 0x000040e6, 0x00000002, 0x00004a14, 0x00000001, 0x0000498e, 0x00000002, 0x0000498e,
	0x00000001, 0x00004990, 0x00000002, 0x00004990, 0x00000001, 0x00004a1b, 0x00000002, 0x000040e6,
	0x00000001, 0x00004b2d, 0x00000002, 0x00004b2d, 0x00000001, 0x000040e5, 0x00000002, 0x00000000,
	0x00000001, 0x08001061, 0x00000034, 0x00000000, 0x00000001, 0x00004a1a, 0x80000000, 0x0000498e,
	0x80000000, 0x00000002, 0x08001062, 0x00000008, 0x00000001, 0x1000a04e, 0x0800136f, 0x00000004,
	0x00000001, 0x00000000, 0x00000001, 0x08001001, 0x00000030, 0x00000000, 0x00000001, 0xb0000039,
	0x00000003, 0x0800100e, 0x00000004, 0x00000002, 0x0800100f, 0x00000004, 0x00000001, 0x08001010,
	0x00000004, 0xffffffff, 0x00000001, 0x08001000, 0x00000064, 0x00000000, 0x00000001, 0xe0000045,
	0x00000007, 0x08001011, 0x00000008, 0x00000001, 0x0b001001, 0x08001012, 0x00000004, 0x00000004,
	0x08001013, 0x00000004, 0x00002000, 0x08001014, 0x00000004, 0x00000002, 0x08001174, 0x00000004,
	0x00000002, 0x080010cb, 0x00000004, 0xffffffff, 0x0800124d, 0x00000004, 0x00000001, 0x00000000,
	0x00000001, 0x08001002, 0x00000028, 0x00000000, 0x00000001, 0xb0000039, 0xe0000045, 0x00000003,
	0x0700101a, 0x00004147, 0x07001011, 0x00004167, 0x07001024, 0x000043af, 0x00000001, 0x08001003,
	0x0000004c, 0x00000000, 0x00000003, 0x00004147, 0x00000001, 0x08001015, 0x00000008, 0x00000001,
	0x00000001, 0x00004167, 0x00000001, 0x08001015, 0x00000008, 0x00000001, 0x0000001d, 0x000043af,
	0x00000001, 0x08001015, 0x00000008, 0x00000000, 0x00000001, 0x00000000, 0x00000001, 0x08001004,
	0x00000024, 0x00000000, 0x00000002, 0x00004147, 0x00000001, 0x00004167, 0x00000002, 0x000043af,
	0x00000001, 0x00004147, 0x00000002, 0x00000000, 0x00000001, 0x08001004, 0x00000014, 0x00000000,
	0x00000001, 0x0000404f, 0x00000001, 0x000046f9, 0x00000002, 0x00000000, 0x00000001, 0x08001004,
	0x00000014, 0x00000000, 0x00000001, 0x00004167, 0x00000021, 0x00004a13, 0x00000002, 0x00000000,
};
/* (mic_graph, boot-arg mic_graph=1: Android's recording graph instead of ours) */
#define ANDROID_RD_EP           0x46f7
static uintptr_t mic_memory;            /* (hakios_sound_shennong_mic_memory()) */
static uint64_t mic_address;
static uint32_t mic_handle, mic_periods;
#define COMMAND_PAGE_MIC        7        /* our last page: commands too large to go inline */

/* An APM command whose parameters go out of band, in our command page. */
static bool
apm_oob(const char *what, uint32_t opcode, const void *data, uint32_t length)
{
	struct mic_answer answer;
	uint64_t address = mic_address + 4096ull * COMMAND_PAGE_MIC;
	uint32_t header[4] = { (uint32_t)address, (uint32_t)(address >> 32), mic_handle, length };
	uintptr_t page = mic_memory + 4096 * COMMAND_PAGE_MIC;

	if (length > 4096) {
		return false;
	}
	memcpy((void *)page, data, length);
	for (uintptr_t line = page; line < page + length; line += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy");
	say("mic: > %s (opcode %#x, %u bytes out of band at %#llx)\n", what, opcode, length, address);
	answer.command = 0;
	if (hakios_adsp_gpr_send(APM_PORT, opcode, header, sizeof(header)) != 0) {
		say("mic: %s: NOT SENT\n", what);
		return false;
	}
	for (uint64_t waited = 0; waited < GPR_WAIT_MS; waited++) {
		for (unsigned i = 0; i < MIC_ANSWERS_MAX; i++) {
			struct mic_answer *seen = &mic_answers[i];

			if (!seen->command) {
				continue;
			}
			if (seen->command == GPR_BASIC_RSP_RESULT) {
				answer = *seen;
				seen->command = 0;
				break;
			}
		}
		if (answer.command) {
			break;
		}
		sleep_ms(1);
	}
	if (answer.command == 0) {
		say("mic: %s: NO ANSWER\n", what);
		return false;
	}
	if (answer.command == GPR_BASIC_RSP_RESULT && answer.words[1] != 0) {
		say("mic: %s: REFUSED: status %u (%s)\n", what, answer.words[1], dsp_error(answer.words[1]));
		return false;
	}
	say("mic: %s: done\n", what);
	return true;
}

static void
android_sub_graphs(void)
{
	uint32_t *w;

	build = params;
	w = param(APM_PORT, APM_PARAM_ID_SUB_GRAPH_LIST, 16);
	w[0] = 3;
	w[1] = 0xb000010f;
	w[2] = 0xb00001bb;
	w[3] = 0xb0000039;
}

static bool
android_graph_on(void)
{
	uint32_t *w;

	if (!apm_oob("the APM: Android's recording graph, opened", APM_CMD_GRAPH_OPEN, android_graph, sizeof(android_graph))) {
		return false;
	}
	graph_open = true;
	/* Android's own set_cfg's, inline (gpr-mic-session.txt, 695.87) */
	build = params;
	w = param(0x46f9, 0x08001024, 12);              /* the MFC's output: 48 kHz, 16 bits, two channels, L R */
	w[0] = 48000; w[1] = 16 | 2u << 16; w[2] = 1 | 2u << 16;
	w = param(0x43af, PARAM_ID_HW_EP_MF_CFG, 12);   /* the DMA: 48 kHz, 24 bits, four channels, fixed point */
	w[0] = 48000; w[1] = 24 | 4u << 16; w[2] = 1;
	w = param(0x43af, PARAM_ID_CODEC_DMA_INTF_CFG, 12);
	w[0] = 1; w[1] = 4; w[2] = 0x2b;
	for (unsigned i = 0; i < 2; i++) {
		w = param(i == 0 ? 0x46f5 : 0x46f4, PARAM_ID_PCM_OUTPUT_FORMAT_CFG, 30);
		w[0] = 1; w[1] = 0x09001000; w[2] = 18;
		w[3] = 16 | 1u << 16; w[4] = 16 | 15u << 16; w[5] = 1 | 1u << 16; w[6] = 0 | 2u << 16; w[7] = 0x0201;
	}
	if (!apm("the APM: Android's recording graph's formats", APM_CMD_SET_CFG)) {
		return false;
	}
	android_sub_graphs();
	if (!apm("the APM: Android's recording graph, prepared", APM_CMD_GRAPH_PREPARE)) {
		return false;
	}
	android_sub_graphs();
	if (!apm("the APM: Android's recording graph, started", APM_CMD_GRAPH_START)) {
		return false;
	}
	graph_started = true;
	return true;
}

/* ---- mic=3: the periods read: each one given to the DSP to fill, and asked for again when it comes back ---------- */

static volatile uint32_t reads_done, read_errors, read_bytes;
static volatile uint32_t ready_mask;

/* The reads asked for and not given back yet (the sound driver's events' thread pops, the listening thread pushes). */
#define READS_OUTSTANDING       16
static volatile uint32_t reads_outstanding[READS_OUTSTANDING];
static volatile unsigned reads_outstanding_head, reads_outstanding_count;

/* An event the speakers' handler does not know (hakios.sound_shennong.c): ours if it is a read's. On the link's thread. */
bool
hakios_mic_shennong_event(uint32_t opcode, const uint32_t *payload, uint32_t length)
{
	if (opcode != DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2 && opcode != GPR_BASIC_RSP_RESULT) {
		return false;
	}
	/* (no token: the oldest read still outstanding is the one the DSP is done with) */
	if (opcode == GPR_BASIC_RSP_RESULT || (length >= 4 && payload[0] != 0)) {
		if (read_errors < 4) {
			say("mic: a read %s: opcode %#x, %u bytes: %#x %#x %#x %#x %#x %#x\n", opcode == GPR_BASIC_RSP_RESULT ?
			    "REFUSED" : "DONE WITH AN ERROR", opcode, length, length >= 4 ? payload[0] : 0, length >= 8 ? payload[1] : 0,
			    length >= 12 ? payload[2] : 0, length >= 16 ? payload[3] : 0, length >= 20 ? payload[4] : 0, length >= 24 ? payload[5] : 0);
		}
		OSIncrementAtomic((volatile SInt32 *)&read_errors);
	} else if (length >= 20) {
		read_bytes = payload[4];
	}
	if (reads_outstanding_count > 0) {
		uint32_t period = reads_outstanding[reads_outstanding_head];

		reads_outstanding_head = (reads_outstanding_head + 1) % READS_OUTSTANDING;
		OSDecrementAtomic((volatile SInt32 *)&reads_outstanding_count);
		OSBitOrAtomic(1u << period, &ready_mask);
	}
	OSIncrementAtomic((volatile SInt32 *)&reads_done);
	return true;
}

/* A period's lines out of our caches: the DSP writes it through the SMMU, not through them. */
static void
period_uncached(unsigned period)
{
	for (uintptr_t line = mic_memory + 4096 * period; line < mic_memory + 4096 * period + MIC_PERIOD_BYTES; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy");
}

static uint32_t own_map = 1;            /* boot-arg mic_map=0: the reads in the speakers' map; 1: a map of our own, as Linux maps each direction */
static uint32_t offset_mode;            /* boot-arg mic_offset=1: the reads' addresses as offsets into the map (Android's look so) */
static bool own_mapped;

/* Our pages mapped for the DSP on their own (APM_CMD_SHARED_MEM_MAP_REGIONS, one region), through the speakers' path. */
static bool
mic_map(void)
{
	uint32_t command[5] = { 3u | 1u << 16, 0, (uint32_t)mic_address, (uint32_t)(mic_address >> 32), 4096 * 8 };

	if (!hakios_sound_shennong_apm("the APM: our pages, mapped on their own", APM_PORT, 0x0100100cu, command, sizeof(command))) {
		say("mic: our own map: refused\n");
		return false;
	}
	own_mapped = true;
	say("mic: OUR PAGES MAPPED ON THEIR OWN at %#llx\n", mic_address);
	return true;
}

static void
mic_unmap(void)
{
	uint32_t command[1] = { mic_handle };

	if (!own_mapped) {
		return;
	}
	(void)hakios_sound_shennong_apm("the APM: our pages, unmapped", APM_PORT, 0x0100100du, command, sizeof(command));
	own_mapped = false;
}

static bool
mic_read(unsigned period)
{
	period_uncached(period);
	uint64_t address = offset_mode ? (own_mapped ? 0 : 4096ull * 10) + 4096ull * period : mic_address + 4096ull * period;
	uint32_t command[8] = { (uint32_t)address, (uint32_t)(address >> 32), mic_handle, MIC_PERIOD_BYTES, 0, 0, 0, 0 };

	if (hakios_adsp_gpr_send(mic_graph ? ANDROID_RD_EP : IID_RD_EP, DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2, command,
	    sizeof(command)) != 0) {
		say("mic: the read of period %u could not be sent\n", period);
		return false;
	}
	if (reads_outstanding_count < READS_OUTSTANDING) {
		reads_outstanding[(reads_outstanding_head + reads_outstanding_count) % READS_OUTSTANDING] = period;
		OSIncrementAtomic((volatile SInt32 *)&reads_outstanding_count);
	}
	return true;
}

static uint32_t mic_secs = 10;
static volatile bool stopping;     /* the DSP is about to be shut down: the listening ends */

/* ---- mic=4: the microphone for iOS (/dev/hakios-mic) --------------------------------------------------------- */

/*
 * As hakios.audio.c gives it to iOS's audio server (userland/src/audio_plugin.c's plug-in): 16-bit
 * samples, one channel, 48 kHz; the path up only while the device is open; a read never waits, it gives what has come,
 * keeping the reader about 40 ms behind the DSP. One of the four channels goes to iOS: mic_ios_ch (default 0, the
 * loudest of them in run 003621, ADC1: the main microphone at the top).
 */
#define RING_FRAMES             16384           /* 341 ms; a power of two */
#define RING_KEEP               1920            /* 40 ms */
#define RING_MOST               4800            /* 100 ms */

static int16_t *ring;
static volatile uint64_t ring_written;
static uint64_t ring_read;
static bool ring_primed;
static uint64_t ring_skipped, ring_dry;
static volatile uint32_t ios_wants;
static uint32_t ios_ch;                 /* boot-arg mic_ios_ch=N */

/*
 * Stereo (boot-arg mic_ios_stereo=1, the default; it must match the audio plug-in's "Codec" input, two channels since
 * the userland's audio_plugin.c of Nov 22 2026): left the top microphone (channel 0), right the bottom one (channel 2,
 * mic_ios_ch2=N). The ring holds frames of ring_ch samples.
 */
/* (1 again: the audio plug-in's "Codec" input has two channels, and with a mono ring iOS got half of the sound,
 * runs 215744, 220903, 204026: "18.74 s of 37.71 s from the kernel"; mic_ios_stereo=0 for a plug-in of one) */
static uint32_t ios_stereo = 1, ios_ch2 = 2, ring_ch = 1;   /* (0 by default: run 132506, the plug-in with a stereo input made iOS never start it) */

static void
ring_put_channel(const int16_t *frames, uint32_t count, uint32_t channels, uint32_t channel)
{
	uint64_t at = ring_written;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t slot = (at + i) % RING_FRAMES;

		ring[slot * ring_ch] = frames[i * channels + channel];
		if (ring_ch == 2) {
			ring[slot * 2 + 1] = frames[i * channels + (ios_ch2 < channels ? ios_ch2 : 0)];
		}
	}
	__atomic_store_n(&ring_written, at + count, __ATOMIC_RELEASE);
}

static int
mic_dev_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint64_t written = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE), avail, want;
	int error = 0;

	if (ring == NULL || uio_resid(uio) < 2 * (user_ssize_t)ring_ch) {
		return 0;
	}
	want = (uint64_t)uio_resid(uio) / (2 * ring_ch);
	avail = written - ring_read;
	if (avail > RING_MOST) {
		ring_skipped += avail - RING_KEEP;
		ring_read = written - RING_KEEP;
		avail = RING_KEEP;
	}
	if (!ring_primed) {
		if (avail < RING_KEEP) {
			return 0;
		}
		ring_primed = true;
	}
	if (avail < want) {
		ring_dry++;
		ring_primed = false;
	}
	while (want > 0 && avail > 0 && error == 0) {
		uint64_t at = ring_read % RING_FRAMES, n = want < avail ? want : avail;

		n = n < RING_FRAMES - at ? n : RING_FRAMES - at;
		error = uiomove((caddr_t)&ring[at * ring_ch], (int)(n * 2 * ring_ch), uio);
		ring_read += n;
		want -= n;
		avail -= n;
	}
	return error;
}

static int
mic_dev_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	ios_wants = 1;
	return 0;
}

static int
mic_dev_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	ios_wants = 0;
	return 0;
}

static const struct cdevsw mic_cdevsw = {
	.d_open = mic_dev_open, .d_close = mic_dev_close, .d_read = mic_dev_read, .d_write = eno_rdwrt,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static void
listen(bool for_ios)
{
	uint64_t energy = 0, samples = 0;
	int32_t peak = 0, ch_peak[4] = { 0, 0, 0, 0 };
	uint32_t second = 0, unmute_at = 100, settle_at = 300, ms = 0;

	sleep_ms(rd_delay);
	for (unsigned p = 0; p < mic_periods; p++) {
		(void)mic_read(p);
	}
	say("mic: LISTENING%s for %u s: %u periods given to the DSP\n", for_ios ? " for iOS" : "", for_ios ? 0 : mic_secs, mic_periods);
	while (for_ios ? (ios_wants && !stopping) : (second < mic_secs && !stopping)) {
		uint32_t ready = OSBitAndAtomic(0, &ready_mask);

		for (unsigned p = 0; p < mic_periods; p++) {
			if (!(ready & 1u << p)) {
				continue;
			}
			period_uncached(p);
			{
				const int16_t *s = (const int16_t *)(mic_memory + 4096 * p);

				for (unsigned i = 0; i < MIC_PERIOD_FRAMES * mic_ch; i++) {
					int32_t v = s[i];

					energy += (uint64_t)((int64_t)v * v);
					peak = v > peak ? v : -v > peak ? -v : peak;
					ch_peak[i % mic_ch] = v > ch_peak[i % mic_ch] ? v : -v > ch_peak[i % mic_ch] ? -v : ch_peak[i % mic_ch];
				}
				samples += MIC_PERIOD_FRAMES * mic_ch;
				if (for_ios) {
					ring_put_channel(s, MIC_PERIOD_FRAMES, mic_ch, ios_ch < mic_ch ? ios_ch : 0);
				}
			}
			if (read_errors < 50 || reads_done > read_errors) {
				(void)mic_read(p);
			}
		}
		sleep_ms(5);
		ms += 5;
		if (ms >= unmute_at && unmute_at != 0) {
			if (mic_android) {
				android_unmute();
			} else {
				(void)dec_unmute();
			}
			unmute_at = 0;
		}
		if (ms >= settle_at && settle_at != 0) {
			if (mic_android) {
				android_settled();
			} else {
				(void)codec_bits(WCD_ANA_TX_CH2, 0x40, (test_bits & 2) ? 0x40 : 0x00);
				(void)dec_settled();
			}
			settle_at = 0;
		}
		if (ms >= 1000 * (second + 1)) {
			uint32_t rms = 0;

			if (samples != 0) {
				uint64_t mean = energy / samples, r = 0;

				while ((r + 1) * (r + 1) <= mean) {
					r++;
				}
				rms = (uint32_t)r;
			}
			second++;
			if (!for_ios || second <= 3 || second % 30 == 0)
			say("mic: second %u: %llu samples, peak %d, rms %u (of 32767); channels' peaks %d %d %d %d; reads done %u, errors %u, "
			    "last %u bytes\n", second, samples, peak, rms, ch_peak[0], ch_peak[1], ch_peak[2], ch_peak[3], reads_done, read_errors,
			    read_bytes);
			energy = 0;
			samples = 0;
			peak = 0;
			bzero(ch_peak, sizeof(ch_peak));
		}
	}
}

/* The whole recording path up, as Android brings it up (mic=3, and mic=4 each time iOS records); false if it is not. */
static bool
record_path(void)
{
	uint32_t bytes = 0;

	say("mic: mic=3: waiting for the speakers' shared memory (sound=4 maps it)\n");
	for (int waited = 0; waited < 600 && !hakios_sound_shennong_mic_memory(&mic_memory, &mic_address, &mic_handle, &bytes); waited++) {
		sleep_ms(100);
	}
	if (mic_memory == 0) {
		say("mic: mic=3: NO SHARED MEMORY within a minute: is sound=4 on? nothing recorded\n");
		return false;
	}
	mic_periods = bytes / 4096 > 8 ? 8 : bytes / 4096;
	say("mic: mic=3: %u pages of shared memory at %#llx (handle %#x) for the periods\n", mic_periods, mic_address, mic_handle);
	broken = false;
	if (!(reset_release() && pins_on() && va_clocks_on() && va_mics_on() && tx_clocks_on() && master_on())) {
		return false;
	}
	codec_device = codec_wait();
	if (codec_device == 0 || !codec_init()) {
		return false;
	}
	if (mic_android) {
		mic_ch = 4;
		if (mic_video) {
			dma_bits = 16;  /* (Android's video graph: 16 bits) */
		}
		if (!android_path_on()) {
			return false;
		}
	} else if (!adc1_on() || !datapath_on() || !dec_on()) {
		return false;
	}
	if (own_map && !mic_map()) {
		return false;
	}
	if (mic_graph) {
		mic_ch = 2;             /* (what Android's graph gives: two channels of 16 bits out of its MFC) */
		if (mic_periods > COMMAND_PAGE_MIC) {
			mic_periods = COMMAND_PAGE_MIC;
		}
		if (!android_graph_on()) {
			return false;
		}
	} else if (!graph_on()) {
		return false;
	}
	reads_done = read_errors = 0;
	ready_mask = 0;
	return true;
}

static void
record_down(void)
{
	graph_off();
	mic_unmap();
	android_path_off();
	tx_off();
	adc1_off();
	datapath_off();
}

/* ---- the thread ------------------------------------------------------------------------------------ */

/* mic=4: the path up whenever iOS opens /dev/hakios-mic, down when it closes it; after three that broke off, no more. */
static void
for_ios(void)
{
	int major = cdevsw_add(-1, &mic_cdevsw);
	unsigned recordings = 0, failures = 0;

	ring_ch = ios_stereo ? 2 : 1;
	ring = kalloc_data(RING_FRAMES * ring_ch * sizeof(int16_t), Z_WAITOK | Z_ZERO);
	if (ring == NULL || major < 0 ||
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-mic") == NULL) {
		say("mic: /dev/hakios-mic cannot be made\n");
		return;
	}
	say("mic: THE MICROPHONES ARE IOS'S (/dev/hakios-mic, %s: channel %u%s of 4) until the run ends: up only while iOS records\n",
	    ring_ch == 2 ? "stereo" : "mono", ios_ch, ring_ch == 2 ? " left, channel 2 right" : "");
	while (!stopping) {
		bool ok;

		if (!ios_wants) {
			sleep_ms(20);
			continue;
		}
		lck_mtx_lock(&mic_lock);
		if (stopping) {
			lck_mtx_unlock(&mic_lock);
			break;
		}
		recordings++;
		ring_primed = false;
		ring_skipped = ring_dry = 0;
		ring_read = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE);
		say("mic: iOS records (%u): the path up\n", recordings);
		ok = clocks_on() && record_path();
		if (!ok && !stopping && ios_wants) {
			/* a second try: all of it down, and up again with the codec's reset held 20 ms (wcd939x_reset(): 20 us) */
			say("mic: iOS's recording %u did not start: all of it down, and up again with the codec's reset held 20 ms\n",
			    recordings);
			record_down();
			take_down();
			clocks_off();
			sleep_ms(20);
			long_reset = true;
			ok = clocks_on() && record_path();
			long_reset = false;
		}
		if (ok) {
			listen(true);
		}
		say("mic: iOS's recording %u %s; reads %u, errors %u; %llu frames skipped as too late, %llu reads found too little\n",
		    recordings, ok ? "ended" : "DID NOT START", reads_done, read_errors, ring_skipped, ring_dry);
		record_down();
		take_down();
		clocks_off();
		lck_mtx_unlock(&mic_lock);
		if (!ok) {
			broken = false;
			if (++failures >= 3) {
				say("mic: three recordings did not start: the microphones stay off until the run ends\n");
				break;
			}
			while (ios_wants && !stopping) {
				sleep_ms(20);
			}
		}
	}
}

static void
mic_thread(__unused void *parameter, __unused wait_result_t result)
{
	if (level == 4) {
		for_ios();
		running = false;
		say("mic: mic=4 done\n");
		thread_terminate(current_thread());
		return;
	}
	lck_mtx_lock(&mic_lock);
	say("mic: mic=%u: the cores and the TX macro's core clock asked of the DSP's PRM\n", level);
	if (clocks_on()) {
		say("mic: THE PRM HAS GIVEN THE CORES AND THE TX CORE CLOCK\n");
		if (level == 1) {
			look();
			say("mic: the look is over\n");
		} else if (level == 3) {
			if (record_path()) {
				listen(false);
			}
			record_down();
			take_down();
			say("mic: mic=3: all of it undone\n");
		} else {
			bring_up();
			take_down();
			say("mic: mic=2: all of it undone (codec in reset, pins, clocks and the master as they were found)\n");
		}
	} else {
		say("mic: the PRM did not give all three: nothing of the LPASS is read\n");
	}
	clocks_off();
	running = false;
	say("mic: mic=%u done; all given back\n", level);
	lck_mtx_unlock(&mic_lock);
	thread_terminate(current_thread());
}

/* The DSP's audio framework is up (hakios.adsp.c, step 11): boot-arg mic=N begins. */
void
hakios_mic_shennong_dsp_up(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("mic", &level, sizeof(level)) || level == 0) {
		return;
	}
	if (level > 4) {
		level = 4;
	}
	PE_parse_boot_argn("mic_pause", &pause_ms, sizeof(pause_ms));
	PE_parse_boot_argn("mic_secs", &mic_secs, sizeof(mic_secs));
	PE_parse_boot_argn("mic_gain", &mic_gain, sizeof(mic_gain));
	PE_parse_boot_argn("mic_test", &test_bits, sizeof(test_bits));
	PE_parse_boot_argn("mic_input", &smic_input, sizeof(smic_input));
	PE_parse_boot_argn("mic_si", &port_si, sizeof(port_si));
	PE_parse_boot_argn("mic_lane", &port_lane, sizeof(port_lane));
	PE_parse_boot_argn("mic_bits", &dma_bits, sizeof(dma_bits));
	PE_parse_boot_argn("mic_start", &start_each, sizeof(start_each));
	PE_parse_boot_argn("mic_up", &dma_upstream, sizeof(dma_upstream));
	PE_parse_boot_argn("mic_pm", &power_mode, sizeof(power_mode));
	PE_parse_boot_argn("mic_rdcfg", &rd_cfg, sizeof(rd_cfg));
	PE_parse_boot_argn("mic_rddelay", &rd_delay, sizeof(rd_delay));
	PE_parse_boot_argn("mic_1233", &ep_1233, sizeof(ep_1233));
	PE_parse_boot_argn("mic_clk", &more_clocks, sizeof(more_clocks));
	PE_parse_boot_argn("mic_ch", &mic_ch, sizeof(mic_ch));
	PE_parse_boot_argn("mic_android", &mic_android, sizeof(mic_android));
	PE_parse_boot_argn("mic_video", &mic_video, sizeof(mic_video));
	PE_parse_boot_argn("mic_graph", &mic_graph, sizeof(mic_graph));
	PE_parse_boot_argn("mic_ios_ch", &ios_ch, sizeof(ios_ch));
	PE_parse_boot_argn("mic_ios_ch2", &ios_ch2, sizeof(ios_ch2));
	PE_parse_boot_argn("mic_ios_stereo", &ios_stereo, sizeof(ios_stereo));
	PE_parse_boot_argn("mic_map", &own_map, sizeof(own_map));
	PE_parse_boot_argn("mic_offset", &offset_mode, sizeof(offset_mode));
	PE_parse_boot_argn("mic_swreset", &master_reset, sizeof(master_reset));
	if (mic_ch < 1 || mic_ch > 4) {
		mic_ch = 1;
	}
	PE_parse_boot_argn("mic_lpm", &lpm_vote, sizeof(lpm_vote));
	if (mic_secs > 600) {
		mic_secs = 600;
	}
	running = true;
	if (kernel_thread_start(mic_thread, NULL, &thread) != KERN_SUCCESS) {
		running = false;
		say("mic: no thread\n");
		return;
	}
	thread_deallocate(thread);
}

/* Before the DSP is shut down at the run's end: what was asked of it given back (after the look, if it runs still). */
void
hakios_mic_shennong_dsp_down(void)
{
	stopping = true;
	for (int waited = 0; waited < 100 && running; waited++) {
		sleep_ms(50);
	}
	lck_mtx_lock(&mic_lock);
	record_down();
	take_down();
	clocks_off();
	lck_mtx_unlock(&mic_lock);
}

/* The names hakios.adsp.c calls (the common mic driver is not built for shennong: MIC_S replaces it). */
void
hakios_mic_dsp_up(void)
{
	hakios_mic_shennong_dsp_up();
}

void
hakios_mic_dsp_down(void)
{
	hakios_mic_shennong_dsp_down();
}

/*
 * The way back to the loader is special: loader_return() has already stopped
 * every other CPU (psci_smp_stop_others()), so the audio DSP cannot answer.
 * hakios_mic_shennong_dsp_down() ends in record_down()/take_down()/clocks_off(),
 * whose APM/GPR sends wait for a DSP answer and would spin until the watchdog
 * in this context. That path is kept for the normal sound/ADSP caller; this
 * one never enters those waits and never touches mic_lock.
 */
void
hakios_mic_shennong_quiesce(void)
{
	stopping = true;
	if (!running) {
		say("mic: quiesce: the mic path never started: nothing to give back\n");
		return;
	}
	/* At most one second, of time alone: no DSP answer is asked for or needed. */
	for (int waited = 0; waited < 20 && running; waited++) {
		sleep_ms(50);
	}
	say("mic: quiesce: back to the loader, so the DSP power-down is skipped (running=%d): no DSP answer awaited\n",
	    running);
	/* Deliberately no record_down()/take_down()/clocks_off(): each waits for a DSP answer. */
}

void
hakios_mic_quiesce(void)
{
	hakios_mic_shennong_quiesce();
}
