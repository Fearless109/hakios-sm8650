/*
 * The speakers of the Xiaomi 14 Pro (shennong): their two amplifiers, Cirrus Logic CS35L43s.
 * Every address below belongs to this phone, from its device tree and from Android's own driver
 * (Linux's cs35l41.c family), and nothing here is touched unless a boot-arg asks for it.
 *
 * Each speaker has an amplifier of its own, set up over I2C -- the bus of the serial engine 8
 * (QUP2 SE0, i2c@880000: GPIO 0 data, 1 clock, pull-ups, on which the device tree has these two
 * and nothing else) -- and fed by the SoC's second I2S interface (sec_tdm_pinctrl: GPIO 121 bit
 * clock, 123 frame sync, 124 data out, 122 data in), which the audio DSP drives:
 *
 *   0x40   "B" (the bottom speaker), reset GPIO 85 (high = running), interrupt GPIO 98
 *   0x42   "T" (the top one), reset GPIO 111, interrupt GPIO 99
 *
 * The chip's registers are 32 bits wide at 32-bit addresses, both sent most significant byte
 * first (Linux's regmap for the CS35L41 family: reg_bits 32, val_bits 32).
 *
 *   spk_probe=1    the pins, reading only
 *   spk_probe=2    ... and the resets released (low 2 ms, then high, as Cirrus's driver does; they
 *                  stay released until the run ends, then low again), and the first registers of
 *                  each amplifier read: the device ID (0x00), revision (0x04), and 0x08..0x10.
 *                  Nothing is written to the chips.
 *   spk_probe=3    ... and the whole bus asked: every address 0x08..0x77 called (to read, a byte
 *                  taken and not acknowledged), and who answers said -- with the resets released
 *                  and, after, held low.
 *   spk_probe=4    ... and first the two lines tested: each pulled low and let go with both read,
 *                  then both left with the pins' own pull-downs (the bus's pull-ups still win if
 *                  they are powered); the interrupt pins get pull-ups so what they read means
 *                  something.
 *
 * The sound driver (hakios.sound.c) calls the rest once the TDM clock runs -- prepare(),
 * start(), volume(), healthy(), stop(), quiesce(), monitor(): the two amplifiers let out of
 * reset, given Android's configuration (its regmap dump after playback, below), and started as
 * Android's driver starts them -- PLL, ASP on, power, the test key, global enable. The DAC takes
 * the TDM slot straight (ASPRX1, 0x08); Android's own DSP path (0x36) needs Cirrus's speaker
 * protection firmware, which is not in this repository.
 *
 * The CS35L43 has no Awinic-style ACF file: prepare() takes the caller's blob for the Awinic
 * amplifiers of the other phone and does not use it. Its level is the one the start writes; the
 * samples' volume is Darwin's own (hakios.audio.c), so volume() has no register to change and
 * says so once.
 *
 * I2C is done by hand, as in the reference port (mariqnetr/hakios-shennong) and in
 * hakios.speaker.c: a pin is pulled low or let go (the internal pull-ups raise it), 100 kHz at
 * most, the two pins taken from the serial engine for each transfer and given back as they were
 * found right after. Each pin's page is mapped by itself, once, when first used.
 *
 * Status: written for shennong from the reference port's driver; spk_probe=1..4 can be run on
 * the phone without the DSP, the sound path needs the audio DSP up (device.conf: audio partial).
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/hakios.audio.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_putc(char c);

static uint32_t probe_level;
static bool leaving;                    /* on a panic's way out: nothing sleeps, nothing is said but to the loader */
static bool released;                   /* the amplifiers' resets were let go */
static bool configured;                 /* Android's configuration is in them */
static bool amplifiers_on;              /* started */

/* Every line to the loader's log as well: what is written to the amplifiers should be known even if the kernel dies. */
static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[300];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	if (!leaving) {
		printf("%s", line);
	}
	return length;
}

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

/* Waits without sleeping (also with interrupts off, on a panic's way out). */
static void
spin_us(uint32_t us)
{
	uint64_t until;

	nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &until);
	until += mach_absolute_time();
	while (mach_absolute_time() < until) {
	}
}

static void
wait_ms(uint32_t ms)
{
	if (leaving) {
		spin_us(ms * 1000);
	} else {
		delay_for_interval(ms, NSEC_PER_MSEC);
	}
}

/* ---- pins ------------------------------------------------------------------------------------------ */

#define TLMM_PHYS               0x0f100000UL    /* pinctrl@f000000 + 0x100000 (pinctrl-sm8650.c) */
#define GPIO_CFG(n)             (pin_page(n))                   /* [1:0] pull, [5:2] function, [8:6] drive, [9] output */
#define GPIO_IO(n)              (pin_page(n) + 4)               /* bit 0 in, bit 1 out */
#define CFG_PULL_UP             3
#define CFG_OUTPUT              (1u << 9)
/*
 * An "eGPIO": a pin that another subsystem may own (pinctrl-msm.c, egpio_present/egpio_enable,
 * bits 11 and 12 on SM8650). Bit 11 reads 1 on such a pin, and the pin is APPS's only while bit 12
 * is set: written without it, the pin went to its other owner.
 */
#define CFG_EGPIO_PRESENT       (1u << 11)
#define CFG_EGPIO_ENABLE        (1u << 12)

static vm_offset_t pin_pages[256];

/* Each pin's page mapped by itself, once: the kernel's room for mappings is not forever. */
static vm_offset_t
pin_page(unsigned pin)
{
	if (pin >= 256) {
		return 0;
	}
	if (pin_pages[pin] == 0) {
		pin_pages[pin] = ml_io_map(TLMM_PHYS + 0x1000UL * pin, 0x1000);
	}
	return pin_pages[pin];
}

/* a pin's configuration, the pin claimed for APPS when it is an eGPIO */
static void
cfg_wr(vm_offset_t address, uint32_t value)
{
	if (rd(address) & CFG_EGPIO_PRESENT) {
		value |= CFG_EGPIO_ENABLE;
	}
	wr(address, value);
}

#define PIN_SDA                 0
#define PIN_SCL                 1

static const struct amplifier {
	const char *    name;
	uint8_t         address;
	unsigned        reset, interrupt;
} amplifiers[] = {
	{ "B (bottom)", 0x40, 85, 98 },
	{ "T (top)", 0x42, 111, 99 },
};

static void
show_pins(void)
{
	static const struct {
		unsigned pin;
		const char *what;
	} pins[] = { { PIN_SDA, "I2C data" }, { PIN_SCL, "I2C clock" }, { 85, "B reset" }, { 98, "B interrupt" }, { 111, "T reset" },
		     { 99, "T interrupt" }, { 121, "I2S bit clock" }, { 123, "I2S frame sync" }, { 124, "I2S data out" },
		     { 122, "I2S data in" } };

	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
		uint32_t cfg, io;

		if (pin_page(pins[i].pin) == 0) {
			say("speaker: gpio%u (%s): cannot be mapped\n", pins[i].pin, pins[i].what);
			continue;
		}
		cfg = rd(GPIO_CFG(pins[i].pin));
		io = rd(GPIO_IO(pins[i].pin));
		say("speaker: gpio%u (%s): function %u, pull %u, %u mA, %s, reads %u (cfg %#x%s)\n", pins[i].pin, pins[i].what,
		    (cfg >> 2) & 15, cfg & 3, (((cfg >> 6) & 7) + 1) * 2, (cfg & CFG_OUTPUT) ? (io & 2 ? "drives high" : "drives low") :
		    "input", io & 1, cfg, (cfg & CFG_EGPIO_PRESENT) ? ((cfg & CFG_EGPIO_ENABLE) ? ", an eGPIO, APPS's" :
		    ", an eGPIO, NOT APPS's") : "");
	}
}

/* a reset pin as an output of the GPIO function, driving `high' (no pull) */
static void
reset_pin(unsigned pin, bool high)
{
	if (pin_page(pin) == 0) {
		return;
	}
	wr(GPIO_IO(pin), high ? 2 : 0);
	cfg_wr(GPIO_CFG(pin), CFG_OUTPUT | (3u << 6));  /* 8 mA */
}

/* ---- I2C by hand (as in hakios.speaker.c) ---------------------------------------------------------- */

static void
half_bit(void)
{
	spin_us(5);
}

static void
line(unsigned pin, bool high)
{
	wr(GPIO_IO(pin), 0);
	cfg_wr(GPIO_CFG(pin), CFG_PULL_UP | (high ? 0 : CFG_OUTPUT));
}

static bool
level_of(unsigned pin)
{
	return rd(GPIO_IO(pin)) & 1;
}

static void
i2c_start(void)
{
	line(PIN_SDA, true);
	line(PIN_SCL, true);
	half_bit();
	line(PIN_SDA, false);
	half_bit();
	line(PIN_SCL, false);
	half_bit();
}

static void
i2c_stop(void)
{
	line(PIN_SDA, false);
	half_bit();
	line(PIN_SCL, true);
	half_bit();
	line(PIN_SDA, true);
	half_bit();
}

static bool
i2c_bit(bool out)
{
	bool in;

	line(PIN_SDA, out);
	half_bit();
	line(PIN_SCL, true);
	for (unsigned stretched = 0; !level_of(PIN_SCL) && stretched < 100; stretched++) {
		half_bit();
	}
	half_bit();
	in = level_of(PIN_SDA);
	line(PIN_SCL, false);
	return in;
}

static bool
i2c_write(uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		i2c_bit((byte >> bit) & 1);
	}
	return !i2c_bit(true);
}

static uint8_t
i2c_read(bool more)
{
	uint8_t byte = 0;

	for (int bit = 7; bit >= 0; bit--) {
		byte = (uint8_t)(byte << 1 | i2c_bit(true));
	}
	i2c_bit(!more);
	return byte;
}

static uint32_t taken_cfg[2], taken_io[2];

static void
bus_give_back(void)
{
	wr(GPIO_IO(PIN_SDA), taken_io[0] & 2);
	wr(GPIO_IO(PIN_SCL), taken_io[1] & 2);
	wr(GPIO_CFG(PIN_SDA), taken_cfg[0]);
	wr(GPIO_CFG(PIN_SCL), taken_cfg[1]);
}

static bool
bus_take(void)
{
	if (pin_page(PIN_SDA) == 0 || pin_page(PIN_SCL) == 0) {
		return false;
	}
	taken_cfg[0] = rd(GPIO_CFG(PIN_SDA));
	taken_cfg[1] = rd(GPIO_CFG(PIN_SCL));
	taken_io[0] = rd(GPIO_IO(PIN_SDA));
	taken_io[1] = rd(GPIO_IO(PIN_SCL));
	line(PIN_SDA, true);
	line(PIN_SCL, true);
	half_bit();
	if (!level_of(PIN_SDA) || !level_of(PIN_SCL)) {
		say("speaker: the I2C bus is not at rest (gpio%u reads %u, gpio%u reads %u): not touched\n", PIN_SDA, level_of(PIN_SDA),
		    PIN_SCL, level_of(PIN_SCL));
		bus_give_back();
		return false;
	}
	return true;
}

/* one 32-bit register read: its address and then its value, most significant byte first */
static bool
register_read(uint8_t address, uint32_t reg, uint32_t *value)
{
	bool answered;
	uint32_t v = 0;

	if (!bus_take()) {
		return false;
	}
	i2c_start();
	answered = i2c_write((uint8_t)(address << 1));
	for (int shift = 24; answered && shift >= 0; shift -= 8) {
		answered = i2c_write((uint8_t)(reg >> shift));
	}
	if (answered) {
		i2c_start();
		answered = i2c_write((uint8_t)(address << 1 | 1));
	}
	for (int i = 0; answered && i < 4; i++) {
		v = v << 8 | i2c_read(i < 3);
	}
	i2c_stop();
	bus_give_back();
	*value = v;
	return answered;
}

/* one 32-bit register written: its address and then its value, most significant byte first */
static bool
register_write(uint8_t address, uint32_t reg, uint32_t value)
{
	bool answered;

	if (!bus_take()) {
		return false;
	}
	i2c_start();
	answered = i2c_write((uint8_t)(address << 1));
	for (int shift = 24; answered && shift >= 0; shift -= 8) {
		answered = i2c_write((uint8_t)(reg >> shift));
	}
	for (int shift = 24; answered && shift >= 0; shift -= 8) {
		answered = i2c_write((uint8_t)(value >> shift));
	}
	i2c_stop();
	bus_give_back();
	return answered;
}

/* who answers to `address' (a read: one byte taken, not acknowledged) */
static bool
answers(uint8_t address)
{
	bool answered;

	if (!bus_take()) {
		return false;
	}
	i2c_start();
	answered = i2c_write((uint8_t)(address << 1 | 1));
	if (answered) {
		(void)i2c_read(false);
	}
	i2c_stop();
	bus_give_back();
	return answered;
}

static void
scan(const char *when)
{
	char line[200];
	size_t at = (size_t)snprintf(line, sizeof(line), "speaker: the bus %s: answering", when);
	unsigned found = 0;

	for (uint8_t address = 0x08; address <= 0x77; address++) {
		if (answers(address)) {
			found++;
			at += (size_t)snprintf(line + at, sizeof(line) - at, " %#04x", address);
		}
	}
	say("%s%s\n", line, found ? "" : " nobody");
}

/*
 * spk_probe=4: are the two lines ours at all? Each is pulled low by its own pin and then let go, and
 * both are read each time; then each is left as an input with the pin's own pull-DOWN, which the bus's
 * pull-ups (if they are powered) still hold high.
 */
static void
line_test(void)
{
	static const unsigned pins[] = { PIN_SDA, PIN_SCL };

	taken_cfg[0] = rd(GPIO_CFG(PIN_SDA));
	taken_cfg[1] = rd(GPIO_CFG(PIN_SCL));
	taken_io[0] = rd(GPIO_IO(PIN_SDA));
	taken_io[1] = rd(GPIO_IO(PIN_SCL));
	for (unsigned i = 0; i < 2; i++) {
		line(PIN_SDA, true);
		line(PIN_SCL, true);
		spin_us(20);
		line(pins[i], false);
		spin_us(20);
		say("speaker: line test: gpio%u pulled low: gpio%u reads %u, gpio%u reads %u (cfg %#x)\n", pins[i], PIN_SDA,
		    level_of(PIN_SDA), PIN_SCL, level_of(PIN_SCL), rd(GPIO_CFG(pins[i])));
		line(pins[i], true);
		spin_us(20);
		say("speaker: line test: gpio%u let go: gpio%u reads %u, gpio%u reads %u\n", pins[i], PIN_SDA, level_of(PIN_SDA),
		    PIN_SCL, level_of(PIN_SCL));
	}
	for (unsigned i = 0; i < 2; i++) {
		cfg_wr(GPIO_CFG(pins[i]), 1);   /* input, pull-down */
	}
	spin_us(50);
	say("speaker: line test: both with the pins' pull-downs: gpio%u reads %u, gpio%u reads %u (1: the bus has powered pull-ups)\n",
	    PIN_SDA, level_of(PIN_SDA), PIN_SCL, level_of(PIN_SCL));
	bus_give_back();
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		cfg_wr(GPIO_CFG(amplifiers[i].interrupt), CFG_PULL_UP);
	}
}

/* ---- spk_probe=N ----------------------------------------------------------------------------------- */

static void
show_amplifier(const struct amplifier *a)
{
	static const uint32_t regs[] = { 0x00, 0x04, 0x08, 0x0c, 0x10 };
	uint32_t v;

	for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		if (!register_read(a->address, regs[i], &v)) {
			say("speaker: %s at %#x: nobody answers (register %#x)\n", a->name, a->address, regs[i]);
			return;
		}
		say("speaker: %s at %#x: register %#010x = %#010x%s\n", a->name, a->address, regs[i], v,
		    regs[i] == 0 ? ((v & 0xffff0) == 0x35a40 ? " (a CS35L4x device ID)" : " (not the CS35L4x ID 0x35a4x expected)") : "");
	}
}

/* spk_probe=5: the write path itself (defined after the configuration table). */
static void write_test(void);

static void
probe_thread(__unused void *parameter, __unused wait_result_t result)
{
	say("speaker: shennong, probe level %u: %s\n", probe_level, probe_level == 1 ? "the pins, reading only" : probe_level == 2 ?
	    "the resets released and the amplifiers asked who they are" : probe_level == 3 ? "... and every address of the bus asked" :
	    probe_level == 4 ? "... and the two lines of the bus tested first" :
	    "... and Android's configuration written into both, then read back");
	show_pins();
	if (probe_level >= 4) {
		line_test();
	}
	if (probe_level >= 2) {
		for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
			say("speaker: %s: reset gpio%u low for 2 ms, then high\n", amplifiers[i].name, amplifiers[i].reset);
			reset_pin(amplifiers[i].reset, false);
		}
		released = true;
		wait_ms(2);
		for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
			reset_pin(amplifiers[i].reset, true);
		}
		wait_ms(5);
		for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
			uint32_t interrupt;

			show_amplifier(&amplifiers[i]);
			interrupt = rd(GPIO_IO(amplifiers[i].interrupt)) & 1;
			say("speaker: %s: interrupt gpio%u reads %u%s\n", amplifiers[i].name, amplifiers[i].interrupt, interrupt,
			    interrupt ? "" : " (low: the chip may have something to say)");
		}
	}
	if (probe_level >= 3) {
		scan("with the resets released");
		for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
			reset_pin(amplifiers[i].reset, false);
		}
		wait_ms(2);
		scan("with the resets held low");
		for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
			reset_pin(amplifiers[i].reset, true);
		}
		/* (the chip needs a moment after its reset before its I2C answers, as the level-2 block above waits;
		 * without it the first write of the first amplifier may be refused) */
		wait_ms(5);
	}
	if (probe_level >= 5) {
		write_test();
	}
	say("speaker: done\n");
	thread_terminate(current_thread());
}

/* ---- the amplifiers on, as Android leaves and starts them -------------------------------------------- */

/*
 * The configuration Android's driver leaves the two CS35L43 in, read out of their regmaps (debugfs) after it had
 * played through them: every register of 0x2000..0x7fff but those the start below writes itself, the bottom's
 * value then the top's (they differ in which TDM slot each takes: 0x4810, 0x4820).
 */
static const struct {
	uint32_t reg, bottom, top;
} android_config[] = {
	{ 0x0201c, 0x01001010, 0x01001010 },
	{ 0x02020, 0x00000002, 0x00000002 },
	{ 0x02024, 0x00000000, 0x00000000 },
	{ 0x02028, 0x00000001, 0x00000001 },
	{ 0x0202c, 0x00000000, 0x00000000 },
	{ 0x02030, 0x00000000, 0x00000000 },
	{ 0x02034, 0x00000000, 0x00000000 },
	{ 0x02038, 0x00000000, 0x00000000 },
	{ 0x02040, 0x007ffe01, 0x007ffe01 },
	{ 0x02044, 0x42800020, 0x42800020 },
	{ 0x02418, 0x00000007, 0x00000007 },
	{ 0x0241c, 0x00000007, 0x00000007 },
	{ 0x02420, 0x00000007, 0x00000007 },
	{ 0x02424, 0x00000007, 0x00000007 },
	{ 0x0242c, 0x64000000, 0x64000000 },
	{ 0x02440, 0x00000000, 0x00000000 },
	{ 0x02900, 0x00000002, 0x00000002 },
	{ 0x02904, 0x00000010, 0x00000010 },
	{ 0x02908, 0x00000000, 0x00000000 },
	{ 0x0290c, 0x00000001, 0x00000001 },
	{ 0x02910, 0x00000000, 0x00000000 },
	{ 0x02914, 0x00000000, 0x00000000 },
	{ 0x02c08, 0x00000009, 0x00000009 },
	{ 0x02c0c, 0x00000003, 0x00000003 },
	{ 0x02c14, 0x00000000, 0x00000000 },
	{ 0x02d3c, 0x01010101, 0x01010101 },
	{ 0x02d40, 0x00000101, 0x00000101 },
	{ 0x02d60, 0x01010101, 0x01010101 },
	{ 0x02d64, 0x00000101, 0x00000101 },
	{ 0x0300c, 0x000040a4, 0x000040a4 },
	{ 0x03400, 0x00000200, 0x00000200 },
	{ 0x03800, 0x000000aa, 0x000000aa },
	{ 0x03804, 0x00000001, 0x00000001 },
	{ 0x03808, 0x00000040, 0x00000040 },
	{ 0x0380c, 0x00000003, 0x00000003 },
	{ 0x03810, 0x00002424, 0x00002424 },
	{ 0x03814, 0x00007500, 0x00007500 },
	{ 0x03818, 0x01008000, 0x01008000 },
	{ 0x0381c, 0x00000051, 0x00000051 },
	{ 0x03820, 0x00000000, 0x00000000 },
	{ 0x03830, 0x00000130, 0x00000130 },
	{ 0x03850, 0x50000802, 0x50000802 },
	{ 0x04008, 0x00000000, 0x00000000 },
	{ 0x04220, 0x00000002, 0x00000002 },
	{ 0x04224, 0x00000000, 0x00000000 },
	{ 0x04300, 0x00000000, 0x00000000 },
	{ 0x04304, 0x00000200, 0x00000200 },
	{ 0x04308, 0x00000000, 0x00000000 },
	{ 0x04804, 0x00000028, 0x00000028 },
	{ 0x04808, 0x20200000, 0x20200000 },
	{ 0x0480c, 0x00000003, 0x00000003 },
	{ 0x04810, 0x00000001, 0x00000000 },
	{ 0x04820, 0x00020401, 0x00020200 },
	{ 0x04830, 0x00000020, 0x00000020 },
	{ 0x04840, 0x00000020, 0x00000020 },
	{ 0x04c08, 0x00000037, 0x00000037 },
	{ 0x04c20, 0x00000036, 0x00000036 },
	{ 0x04c24, 0x00000000, 0x00000000 },
	{ 0x04c28, 0x00000020, 0x00000020 },
	{ 0x04c2c, 0x00000021, 0x00000021 },
	{ 0x04c40, 0x00000008, 0x00000008 },
	{ 0x04c44, 0x00000008, 0x00000008 },
	{ 0x04c48, 0x00000029, 0x00000029 },
	{ 0x04c4c, 0x00000019, 0x00000019 },
	{ 0x04c50, 0x00000018, 0x00000018 },
	{ 0x04c54, 0x00000028, 0x00000028 },
	{ 0x04c60, 0x00000008, 0x00000008 },
	{ 0x04c64, 0x00000009, 0x00000009 },
	{ 0x06000, 0x00008004, 0x00008004 },
	{ 0x06004, 0x00000000, 0x00000000 },
	{ 0x06008, 0x00000000, 0x00000000 },
	{ 0x0600c, 0x00000000, 0x00000000 },
	{ 0x06010, 0x00000680, 0x00000680 },
	{ 0x06200, 0x0000000d, 0x0000000d },
	{ 0x06204, 0x00000000, 0x00000000 },
	{ 0x06208, 0x00000000, 0x00000000 },
	{ 0x0620c, 0x00000000, 0x00000000 },
	{ 0x06404, 0x02005308, 0x02005308 },
	{ 0x06408, 0x02aa1905, 0x02aa1905 },
	{ 0x0640c, 0x00000000, 0x00000000 },
	{ 0x06410, 0x00000000, 0x00000000 },
	{ 0x06414, 0x00000001, 0x00000001 },
	{ 0x06418, 0x00000000, 0x00000000 },
	{ 0x06450, 0x00000000, 0x00000000 },
	{ 0x06800, 0x000b0405, 0x000b0405 },
	{ 0x06804, 0x00000111, 0x00000111 },
	{ 0x06c04, 0x00000240, 0x00000240 },
	{ 0x07400, 0xd0580010, 0xd0580010 },
	{ 0x07404, 0x11330000, 0x11330000 },
	{ 0x07424, 0x00000003, 0x00000003 },
};

static unsigned amp_write(const struct amplifier *a, uint32_t reg, uint32_t value);
static unsigned amp_start(const struct amplifier *a);

static unsigned
amp_write(const struct amplifier *a, uint32_t reg, uint32_t value)
{
	if (!register_write(a->address, reg, value)) {
		say("speaker: %s: register %#x NOT WRITTEN (%#x)\n", a->name, reg, value);
		return 1;
	}
	return 0;
}

/*
 * spk_probe=5: Android's configuration written into both amplifiers, and every register read back.
 * It is the write path itself that is tested -- nothing is started -- and the registers that do not
 * read back as written are said one by one (some of the table's may be status or self-clearing, so
 * a mismatch is a question, not a verdict). Both go back into reset after, as they were at boot, so
 * the sound path later configures them itself.
 */
static void
write_test(void)
{
	unsigned total = (unsigned)(sizeof(android_config) / sizeof(android_config[0]));

	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		const struct amplifier *a = &amplifiers[i];
		unsigned not_written = 0, not_read = 0, differs = 0;

		for (unsigned r = 0; r < total; r++) {
			uint32_t want = i == 0 ? android_config[r].bottom : android_config[r].top, got = 0;

			if (!register_write(a->address, android_config[r].reg, want)) {
				uint32_t now = 0;

				/* (a refused write may still have landed: say what the register holds all the same) */
				if (register_read(a->address, android_config[r].reg, &now)) {
					say("speaker: %s: register %#x NOT WRITTEN (%#x), but reads %#x%s\n", a->name, android_config[r].reg,
					    want, now, now == want ? " -- the value is there anyway" : "");
				} else {
					say("speaker: %s: register %#x NOT WRITTEN (%#x), and not readable\n", a->name, android_config[r].reg,
					    want);
				}
				not_written++;
				continue;
			}
			if (!register_read(a->address, android_config[r].reg, &got)) {
				say("speaker: %s: register %#x NOT READ BACK\n", a->name, android_config[r].reg);
				not_read++;
				continue;
			}
			if (got != want) {
				say("speaker: %s: register %#x reads %#x, written %#x\n", a->name, android_config[r].reg, got, want);
				differs++;
			}
		}
		say("speaker: %s: of %u registers, %u not written, %u not read back, %u read back different\n", a->name, total,
		    not_written, not_read, differs);
	}
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		reset_pin(amplifiers[i].reset, false);
	}
	released = configured = false;
}

/*
 * Android's playback start of one amplifier (regmap trace): the PLL, the ASP, power, the key, global enable.
 * The DAC takes the TDM slot straight (ASPRX1, 0x08): the DSP path (0x36) needs Cirrus's protection firmware.
 */
static unsigned
amp_start(const struct amplifier *a)
{
	unsigned failed = 0;

	failed += amp_write(a, 0x6808, 0x3f75);
	failed += amp_write(a, 0x2c04, 0xd10);
	failed += amp_write(a, 0x2c04, 0xd00);
	failed += amp_write(a, 0x2c04, 0x500);
	failed += amp_write(a, 0x2c04, 0x510);
	failed += amp_write(a, 0x2d10, 0x21012);
	failed += amp_write(a, 0x4800, 0x10001);
	failed += amp_write(a, 0x2018, 0x3720);
	failed += amp_write(a, 0x40, 0x55);
	failed += amp_write(a, 0x40, 0xaa);
	failed += amp_write(a, 0x2084, 0xf1aa0);
	failed += amp_write(a, 0x40, 0xcc);
	failed += amp_write(a, 0x40, 0x33);
	failed += amp_write(a, 0x2014, 0x1);
	failed += amp_write(a, 0x2018, 0x3721);
	return failed;
}

/* ... and its stop (power down, the key, global enable off, the ASP off) */
static void
amp_stop(const struct amplifier *a)
{
	amp_write(a, 0x2018, 0x21);
	amp_write(a, 0x2018, 0x20);
	amp_write(a, 0x40, 0x55);
	amp_write(a, 0x40, 0xaa);
	amp_write(a, 0x2084, 0xf1aa3);
	amp_write(a, 0x40, 0xcc);
	amp_write(a, 0x40, 0x33);
	amp_write(a, 0x2014, 0);
	amp_write(a, 0x4800, 0);
}

/* reset, identify, Android's configuration into both; the DAC source left at the TDM slot. */
static bool
configure(void)
{
	unsigned failed = 0;

	if (configured) {
		return true;
	}
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		reset_pin(amplifiers[i].reset, false);
	}
	released = true;
	wait_ms(2);
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		reset_pin(amplifiers[i].reset, true);
	}
	wait_ms(10);
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		const struct amplifier *a = &amplifiers[i];
		uint32_t id = 0;

		if (!register_read(a->address, 0, &id)) {
			say("speaker: %s: NOBODY ANSWERS after its reset (address %#x)\n", a->name, a->address);
			failed++;
			continue;
		}
		say("speaker: %s at %#x: device ID %#010x%s\n", a->name, a->address, id,
		    (id & 0xffff0) == 0x35a40 ? " (a CS35L4x)" : " (NOT the CS35L4x ID 0x35a4x expected)");
		for (unsigned r = 0; r < sizeof(android_config) / sizeof(android_config[0]); r++) {
			failed += amp_write(a, android_config[r].reg, i == 0 ? android_config[r].bottom : android_config[r].top);
		}
		failed += amp_write(a, 0x4c00, 0x08);   /* the DAC's source: ASPRX1, the TDM slot straight */
	}
	configured = failed == 0;
	say("speaker: the amplifiers %s\n", configured ? "ARE CONFIGURED (powered down, muted)" : "ARE NOT ALL CONFIGURED");
	return configured;
}

/* ---- what the sound driver calls -------------------------------------------------------------------- */

void
hakios_speaker_init(void)
{
	thread_t thread;
	uint32_t probe = 0;

	if (!PE_parse_boot_argn("spk_probe", &probe, sizeof(probe)) || probe == 0) {
		return;
	}
	probe_level = probe > 5 ? 5 : probe;
	if (kernel_thread_start(probe_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

bool
hakios_speaker_prepare(const uint8_t *acf, uint64_t size)
{
	(void)acf;
	say("speaker: shennong: two CS35L43; the %llu-byte ACF belongs to the Awinic amplifiers and is not used here\n", size);
	if (!configure()) {
		return false;
	}
	return true;
}

bool
hakios_speaker_start(void)
{
	unsigned failed = 0;

	if (!configured) {
		return false;
	}
	if (amplifiers_on) {
		return true;
	}
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		failed += amp_start(&amplifiers[i]);
	}
	amplifiers_on = failed == 0;
	say("speaker: the amplifiers %s (%u writes not taken)\n", amplifiers_on ? "ARE ON" : "ARE NOT ALL ON", failed);
	return amplifiers_on;
}

bool
hakios_speaker_volume(uint32_t below, uint32_t step_ms)
{
	static bool said;

	(void)below;
	(void)step_ms;
	if (!said) {
		said = true;
		say("speaker: the CS35L43's level is the one the start wrote: no volume register is changed here "
		    "(Darwin applies its volume to the samples)\n");
	}
	return true;
}

/*
 * No fault is read yet: the interrupt status registers are said (and cleared) when not zero, but which
 * bit is a fault is not known here, so this never powers them down on its own. False only when a chip
 * does not answer at all.
 */
bool
hakios_speaker_healthy(void)
{
	if (!configured) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		const struct amplifier *a = &amplifiers[i];
		uint32_t st[4] = { 0 };
		bool any = false;

		for (unsigned r = 0; r < 4; r++) {
			if (!register_read(a->address, 0x10010 + 4 * r, &st[r])) {
				return false;
			}
			any |= st[r] != 0;
		}
		if (any) {
			say("speaker: %s: interrupt status %#x %#x %#x %#x\n", a->name, st[0], st[1], st[2], st[3]);
			for (unsigned r = 0; r < 4; r++) {
				if (st[r] != 0) {
					register_write(a->address, 0x10010 + 4 * r, st[r]);
				}
			}
		}
	}
	return true;
}

/* The CS35L43's temperature is not read: nothing to ask the guard for. */
uint32_t
hakios_speaker_monitor(__unused bool tell)
{
	return 0;
}

void
hakios_speaker_stop(void)
{
	if (!amplifiers_on) {
		return;
	}
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		amp_stop(&amplifiers[i]);
	}
	amplifiers_on = false;
	say("speaker: stopped\n");
}

/*
 * At the run's end and on a panic's way out: the amplifiers back into reset, if they were let out.
 * Nothing is written to them first: their reset low turns them off, which is what matters, and an
 * I2C write on this path was seen not to be acknowledged (their rails may be gone by then). The
 * reference's quiesce touches the reset pins only as well.
 */
void
hakios_speaker_quiesce(void)
{
	if (!released) {
		return;
	}
	leaving = true;
	for (unsigned i = 0; i < sizeof(amplifiers) / sizeof(amplifiers[0]); i++) {
		reset_pin(amplifiers[i].reset, false);
	}
	amplifiers_on = false;
}
