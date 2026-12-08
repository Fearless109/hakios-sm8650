/*
 * The flashlight of the Xiaomi 14 Pro (shennong): the PMIC flash LED block
 * (qcom,flash_led@ee00 on PM8550@1: slave 1, peripheral 0xee, PPID 0x1ee),
 * behind the PMIC arbiter (soc_arb_* from the phone's tree). Only with
 * boot-arg torch=N: 1 = look (read-only), 2 = flash once at Android's torch
 * current, 3 = on until the run ends.
 *
 * The device tree (devices/shennong/prebuilt/device-tree.dtb, qcom,pm8550@1)
 * puts the module's interrupts on SPMI slave 1 (<0x01 0xee ...>), and
 * qcom,camera-flash0 lights torch_0 and torch_1 together (led:switch_2,
 * led-mask 0x3, "qcom,symmetry-en"): channels 0 and 1, each at most
 * qcom,max-current-ma 100 with a resolution of 12500 uA (qcom,ires-ua), so
 * ITARGET's code is at most round(100000 / 12500) - 1 = 7.
 *
 * Register layout: the common torch driver (drivers/camera/hakios.torch.c,
 * qcom,pm8350c-flash-led family) and the vendor's leds-qti-flash.c: the
 * channel-n registers SAFETY_TIMER 0x3e+n, ITARGET 0x42+n, STROBE 0x4a+n,
 * then IRESOLUTION 0x49, MODULE_EN 0x46 and LED_CTRL 0x4e (a bit per channel).
 *
 * Nothing here is done unless a boot-arg asks for it:
 *
 *   torch=1    a look, reading only: the arbiter's channel for the module and
 *              who may write through it, the module's type, its registers,
 *              the PM8550's temperature alarm
 *   torch=2    ... and the light on once at torch_ma (default 50, at most
 *              Android's 100) in both LEDs for torch_secs (default 2), then
 *              off, every write read back
 *   torch=3    ... no light at the start; the light for Darwin until the run
 *              ends: /dev/hakios-torch takes a level of 0 to 1000 (a 32-bit
 *              number; thousandths of torch_ma, 0 off) and the module is set
 *              to it -- never above Android's 100 mA; a read gives what is
 *              lit now
 *
 * torch_leds=1: channel 0 alone (one LED) instead of both.
 *
 * Limits, whatever asks: Android's 100 mA a channel at most; the light on for
 * torch_max_s at a time at most (default 30, never more than 120), after
 * which it stays off until it is asked for anew (0, then more); while it is
 * on, ten times a second, the module's fault and over-temperature flags, the
 * PM8550's temperature alarm and the battery's temperature (at most 45 C):
 * any of them, a read that fails or a write that does not read back, and the
 * light goes off and stays off for the rest of the run. At the run's end (and
 * on a panic's way out) it goes off.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>
#include <sys/uio.h>

extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern kern_return_t thread_terminate(thread_t thread);
extern void hakios_spmi_survey_slave(uint8_t slave);
extern uint32_t hakios_spmi_owner(uint16_t apid);       /* the system allowed to write through an APID */
extern void loader_log_putc(char c);

static uint32_t level;
static bool broken, leaving;

static int say(const char *format, ...) __printflike(1, 2);

/* every line to the loader's log as well (and to the console) */
static int
say(const char *format, ...)
{
	char line[300];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != '\0'; c++) {
		loader_log_putc(*c);
	}
	printf("%s", line);
	return length;
}

/*
 * The events that matter (lit, off, cut, trouble) are also kept, and said again at the run's end:
 * the log of a long run keeps its beginning and its end, and these happen in between.
 */
#define NOTES                   24
static char notes[NOTES][200];
static unsigned noted;

static void note(const char *format, ...) __printflike(1, 2);

static void
note(const char *format, ...)
{
	char *slot = notes[noted++ % NOTES];
	uint64_t ns;
	va_list list;
	int n;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	n = snprintf(slot, sizeof(notes[0]), "%llu.%03llu s: ", ns / NSEC_PER_SEC, ns / NSEC_PER_MSEC % 1000);
	va_start(list, format);
	vsnprintf(slot + n, sizeof(notes[0]) - (size_t)n, format, list);
	va_end(list);
	say("torch-s: %s\n", slot);
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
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

/* at the run's end (and on a panic's way out): a busy spin, the arbiter's lock is not taken then */
static void
wait_ms(uint32_t ms)
{
	if (leaving) {
		spin_us(ms * 1000);
	} else {
		sleep_ms(ms);
	}
}

#define FLASH_PPID              0x1ee         /* PM8550@1 flash_led@ee00 (slave 1, peripheral 0xee) */
#define FLASH_SLAVE             1
#define ALARM_PPID              0x10a         /* PM8550@1's temperature alarm (slave 1, peripheral 0x0a) */
#define FLASH_TYPE              0x04
#define FLASH_SUBTYPE           0x05
#define FLASH_RT_STATUS         0x10
#define FLASH_STATUS1           0x06
#define FLASH_STATUS2           0x07
#define  STATUS2_OTST1          0x20          /* over-temperature, the first and the second threshold */
#define  STATUS2_OTST2          0x10
#define  STATUS2_VPH_LOW        0x01          /* the supply drooped */
#define  RT_STS_FAULT           0x01          /* open, short, or its supply not ready */
#define FLASH_SAFETY_TIMER0     0x3e
#define FLASH_SAFETY_TIMER1     0x3f
#define FLASH_ITARGET0          0x42
#define FLASH_ITARGET1          0x43
#define FLASH_MODULE_EN         0x46
#define FLASH_IRESOLUTION       0x49
#define FLASH_STROBE_CTRL0      0x4a
#define FLASH_STROBE_CTRL1      0x4b
#define FLASH_EN_LED_CTRL       0x4e
#define ALARM_SUBTYPE           0x05          /* 0x08: the first generation, 0x09 the second */
#define ALARM_STATUS            0x08          /* the over-temperature stage: [1:0] or [6:4] */

#define ANDROID_TORCH_MA        100           /* torch_0/torch_1's qcom,max-current-ma */
#define DEFAULT_TORCH_MA        50
#define IRES_UA                 12500         /* qcom,ires-ua: (code + 1) x 12.5 mA */
#define ANDROID_ITARGET         7             /* round(100000 / 12500) - 1 */
#define HOTTEST_BATTERY_C       45

static uint16_t flash_apid = 0xffff;
static uint16_t alarm_apid = 0xffff;
static uint8_t alarm_subtype;
static uint32_t torch_secs = 2;
static bool lit;

/* the channels lit: 0 and 1 (Android's switch_2), or 0 alone with torch_leds=1; and at what current */
static uint8_t leds = 0x03;
static uint32_t torch_ma = DEFAULT_TORCH_MA;

/* (the arbiter one transfer at a time with the buttons' driver; at the run's end the others are
 * stopped, perhaps holding it) */
static void
lock(void)
{
	if (!leaving) {
		hakios_spmi_lock();
	}
}

static void
unlock(void)
{
	if (!leaving) {
		hakios_spmi_unlock();
	}
}

static bool
pmi_read(uint16_t apid, uint8_t reg, uint8_t *v)
{
	const char *problem = hakios_spmi_read(apid, reg, v, 1);

	if (problem != NULL) {
		printf("torch-s: read %#x: %s\n", reg, problem);
		return false;
	}
	return true;
}

static bool
pmi_write(uint16_t apid, uint8_t reg, uint8_t v)
{
	const char *problem = hakios_spmi_write(apid, reg, &v, 1);
	uint8_t back = 0xff;

	if (problem != NULL) {
		printf("torch-s: write %#x <- %#x: %s\n", reg, v, problem);
		return false;
	}
	if (!pmi_read(apid, reg, &back) || back != v) {
		printf("torch-s: %#x <- %#x, reads back %#x\n", reg, v, back);
		return false;
	}
	return true;
}

static bool
flash_read(uint8_t reg, uint8_t *v)
{
	lock();
	bool ok = pmi_read(flash_apid, reg, v);
	unlock();
	return ok;
}

static bool
flash_write(uint8_t reg, uint8_t v)
{
	lock();
	bool ok = pmi_write(flash_apid, reg, v);
	unlock();
	return ok;
}

/* A field of a register that other bits also live in: read, change under `mask', read back the mask. */
static bool
flash_put_bits(uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t now = 0, want, back = 0;

	if (!flash_read(reg, &now)) {
		return false;
	}
	want = (uint8_t)((now & ~mask) | (value & mask));
	if (want == now) {
		return true;
	}
	lock();
	bool ok = hakios_spmi_write(flash_apid, reg, &want, 1) == NULL && pmi_read(flash_apid, reg, &back) &&
	    (back & mask) == (want & mask);
	unlock();
	if (!ok) {
		printf("torch-s: %#x <- %#x (mask %#x), reads back %#x\n", reg, want, mask, back);
	}
	return ok;
}

/* What would make the light go off now, or NULL. */
static const char *
trouble(void)
{
	static char why[180];
	uint8_t rt = 0, status1 = 0, status2 = 0, alarm_status = 0, stage;

	if (!flash_read(FLASH_RT_STATUS, &rt) || !flash_read(FLASH_STATUS1, &status1) ||
	    !flash_read(FLASH_STATUS2, &status2) || (alarm_apid != 0xffff && !pmi_read(alarm_apid, ALARM_STATUS, &alarm_status))) {
		return "a read of the flags that failed";
	}
	stage = alarm_subtype == 0x08 ? alarm_status & 0x03 : (alarm_status >> 4) & 0x07;
	if ((rt & RT_STS_FAULT) || status1 != 0 || (status2 & (STATUS2_OTST1 | STATUS2_OTST2 | STATUS2_VPH_LOW)) || stage != 0) {
		uint8_t more[8] = { 0 }, latched[2] = { 0 };

		lock();
		(void)hakios_spmi_read(flash_apid, 0x06, more, 8);
		(void)hakios_spmi_read(flash_apid, 0x18, latched, 2);
		unlock();
		snprintf(why, sizeof(why), "the module says fault %#x, channels %#x, temperature and supply %#x (0x06-0x0d: %02x %02x "
		    "%02x %02x %02x %02x %02x %02x, latched %#x); the PMIC's temperature stage %u", rt, status1, status2,
		    more[0], more[1], more[2], more[3], more[4], more[5], more[6], more[7], latched[0], stage);
		return why;
	}
	if (hakios_battery_temperature() >= HOTTEST_BATTERY_C) {
		snprintf(why, sizeof(why), "the battery is at %d C", hakios_battery_temperature());
		return why;
	}
	return NULL;
}

static void
give_up(const char *why)
{
	if (!broken) {
		broken = true;
		note("%s: no more writing to the flash module for the rest of the run", why);
	}
}

/* What the module says now: for torch=1 and around the light. */
static void
show(void)
{
	uint32_t owner = hakios_spmi_owner(flash_apid);
	static const struct { uint8_t reg; const char *name; } regs[] = {
		{ 0x00, "revision" }, { 0x04, "type" }, { 0x05, "subtype" }, { 0x06, "status1" }, { 0x07, "status2" },
		{ FLASH_RT_STATUS, "rt status" }, { FLASH_SAFETY_TIMER0, "timer0" }, { FLASH_SAFETY_TIMER1, "timer1" },
		{ FLASH_ITARGET0, "itarget0" }, { FLASH_ITARGET1, "itarget1" }, { FLASH_MODULE_EN, "module en" },
		{ FLASH_IRESOLUTION, "ires" }, { FLASH_STROBE_CTRL0, "strobe0" }, { FLASH_STROBE_CTRL1, "strobe1" },
		{ FLASH_EN_LED_CTRL, "led ctrl" },
	};

	/* Reads go through the observer (every system may read); the write channel is the owner's. */
	printf("torch-s:   written by system %u%s\n", owner, owner == 0 ? " (us)" : owner == 0xff ? " (unknown)" :
	    ": a write through it is refused, not aborted");
	for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		uint8_t value;

		if (flash_read(regs[i].reg, &value)) {
			printf("torch-s:   %-10s %#02x: %#04x\n", regs[i].name, regs[i].reg, value);
		}
	}
	{
		uint8_t status1 = 0, rt = 0;

		/*
		 * What the two fault registers say, by the vendor's own bits (leds-qti-flash.c and
		 * Linux leds-qcom-flash.c): status1 is two bits a channel, the lower one a short
		 * (the driver tests BIT(2*channel)), the upper one an open; the rt status is
		 * [0] any fault (open, short, or the supply not ready), [3] all ramp down done,
		 * [4] all ramp up done.
		 */
		(void)flash_read(FLASH_STATUS1, &status1);
		(void)flash_read(FLASH_RT_STATUS, &rt);
		for (unsigned ch = 0; ch < 4; ch++) {
			unsigned f = (status1 >> (2 * ch)) & 3;

			if (f != 0) {
				printf("torch-s:   channel %u: %s%s\n", ch, f & 1 ? "SHORTED" : "", f & 2 ? (f & 1 ? " and open" : "OPEN") : "");
			}
		}
		printf("torch-s:   rt bits: fault %u, ramp-down-done %u, ramp-up-done %u\n",
		    rt & 1, (rt >> 3) & 1, (rt >> 4) & 1);
	}
}

/* Android's probe, once: both channels strobed by software, their safety timers off. */
static bool
configure(void)
{
	return flash_put_bits(FLASH_STROBE_CTRL0, 0x74, 0x00) && flash_put_bits(FLASH_SAFETY_TIMER0, 0x80, 0x00) &&
	    flash_put_bits(FLASH_STROBE_CTRL1, 0x74, 0x00) && flash_put_bits(FLASH_SAFETY_TIMER1, 0x80, 0x00);
}

/* Both LEDs at `permille' of torch_ma (at most Android's 100), in Android's order: resolution,
 * targets, module, channels. */
static bool
light(uint32_t permille)
{
	uint32_t ua = torch_ma * 1000 * permille / 1000, code;
	const char *why;

	if (ua < IRES_UA) {
		ua = IRES_UA;           /* (the driver's least: one step) */
	}
	code = (ua + IRES_UA / 2) / IRES_UA - 1;
	if (code > ANDROID_ITARGET) {
		code = ANDROID_ITARGET;
	}
	if (!lit && (why = trouble()) != NULL) {
		note("not lit: %s", why);
		give_up("trouble before the light");
		return false;
	}
	if (!configure() || !flash_put_bits(FLASH_IRESOLUTION, 0x03, 0x00) ||
	    !flash_put_bits(FLASH_ITARGET0, 0x7f, (uint8_t)code) ||
	    !flash_put_bits(FLASH_ITARGET1, 0x7f, (leds & 0x02) ? (uint8_t)code : 0x00)) {
		return false;
	}
	if (!lit) {
		/* lit first: a write that lands but fails its read-back must still get a dark() */
		lit = true;
		if (!flash_write(FLASH_MODULE_EN, 0x80) || !flash_put_bits(FLASH_EN_LED_CTRL, 0x03, leds)) {
			return false;
		}
	}
	return true;
}

/* Off, in Android's order: the channels, the module, the targets, the timers. Every step is tried. */
static bool
dark(void)
{
	bool ok = flash_put_bits(FLASH_EN_LED_CTRL, 0x03, 0x00);

	ok = flash_write(FLASH_MODULE_EN, 0x00) && ok;
	ok = flash_put_bits(FLASH_ITARGET0, 0x7f, 0x00) && ok;
	ok = flash_put_bits(FLASH_ITARGET1, 0x7f, 0x00) && ok;
	ok = flash_put_bits(FLASH_SAFETY_TIMER0, 0x80, 0x00) && ok;
	ok = flash_put_bits(FLASH_SAFETY_TIMER1, 0x80, 0x00) && ok;
	lit = !ok && lit;
	return ok;
}

/* ---- torch=3: the light for Darwin ---------------------------------------------------------------- */

static volatile uint32_t wanted;                /* the level asked for last, 0 to 1000 */
static volatile uint32_t asked;                 /* how many times one was */
static uint32_t max_secs = 30;

static int
torch_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t value;
	int error;

	while (uio_resid(uio) >= (user_ssize_t)sizeof(value)) {
		if ((error = uiomove((caddr_t)&value, sizeof(value), uio)) != 0) {
			return error;
		}
		wanted = value > 1000 ? 1000 : value;
		asked++;
	}
	return 0;
}

/* what is lit now: the level, 0 if nothing */
static uint32_t shown;

static int
torch_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t value = shown;

	return uiomove((caddr_t)&value, (int)MIN(sizeof(value), (size_t)uio_resid(uio)), uio);
}

static int
torch_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static const struct cdevsw torch_cdevsw = {
	.d_open = torch_open, .d_close = torch_open, .d_read = torch_read, .d_write = torch_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static uint64_t
now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

static void
serve(void)
{
	uint32_t applied = 0, times = 0, cut = 0;
	uint64_t since = 0, last_look = 0;
	bool waiting_for_off = false;           /* cut at the limit: dark until Darwin asks for 0 */
	int major = cdevsw_add(-1, &torch_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-torch") == NULL) {
		say("torch-s: /dev/hakios-torch cannot be made\n");
		return;
	}
	say("torch-s: THE LIGHT IS DARWIN'S (/dev/hakios-torch) from here on, until the run ends: at most %u mA a LED "
	    "(%s), at most %u s at a time\n", torch_ma, leds == 0x03 ? "both" : "channel 0 alone", max_secs);
	while (!broken) {
		uint32_t want = wanted;
		uint64_t now = now_ms();

		if (want == 0) {
			waiting_for_off = false;
		}
		if (waiting_for_off) {
			want = 0;
		}
		if (want != applied) {
			if (want == 0 ? dark() : light(want)) {
				if (applied == 0) {
					since = now;
					times++;
				}
				if (want == 0) {
					note("off (Darwin asked for 0)");
				} else {
					note("ON (Darwin asked for %u of 1000; the battery %d C)", wanted, hakios_battery_temperature());
				}
				applied = want;
				shown = want;
			} else {
				break;
			}
		}
		if (applied != 0 && now - since >= max_secs * 1000ull) {
			cut++;
			note("on for %u s, the limit: off until Darwin asks again", max_secs);
			waiting_for_off = true;
			if (!dark()) {
				break;
			}
			applied = 0;
			shown = 0;
			continue;
		}
		if (applied != 0 && now - last_look >= 100) {
			const char *why;

			last_look = now;
			if ((why = trouble()) != NULL) {
				note("OFF: %s", why);
				(void)dark();
				give_up("trouble while lit");
				break;
			}
		}
		wait_ms(20);
	}
	if (lit) {
		(void)dark();
	}
	shown = 0;
	say("torch-s: the light is given up on (%u times lit, %u cut at %u s)\n", times, cut, max_secs);
}

static void
torch_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint8_t type[2] = { 0, 0 };
	uint32_t level_arg = 0, torch_ma_arg = DEFAULT_TORCH_MA, one = 0;

	hakios_tl("tl: torch-s thread running\n");
	(void)PE_parse_boot_argn("torch", &level_arg, sizeof(level_arg));
	(void)PE_parse_boot_argn("torch_secs", &torch_secs, sizeof(torch_secs));
	(void)PE_parse_boot_argn("torch_ma", &torch_ma_arg, sizeof(torch_ma_arg));
	level = level_arg;
	if (level == 0) {
		goto out;
	}
	level = level > 3 ? 3 : level;
	printf("torch-s: PM8550 flash (torch=%u): arbiter version %#x\n", level, hakios_spmi_version());
	hakios_tl("tl: torch-s arbiter version %#x\n", hakios_spmi_version());
	flash_apid = 0xffff;
	alarm_apid = 0xffff;
	if (!hakios_spmi_find(FLASH_PPID, &flash_apid)) {
		printf("torch-s: no APID is the flash module (PPID %#x)\n", FLASH_PPID);
		hakios_tl("tl: torch-s no APID for %#x\n", FLASH_PPID);
		hakios_spmi_survey_slave(FLASH_SLAVE);
		goto out;
	}
	printf("torch-s: flash module at APID %u\n", flash_apid);
	hakios_tl("tl: torch-s APID %u\n", flash_apid);
	if (hakios_spmi_owner(flash_apid) != 0) {
		/* The write channel is the owner's: list every APID of the slave to see the alternatives. */
		printf("torch-s: APID %u is not ours to write through; slave %u's APIDs:\n", flash_apid, FLASH_SLAVE);
		hakios_spmi_survey_slave(FLASH_SLAVE);
	}
	if (hakios_spmi_find(ALARM_PPID, &alarm_apid)) {
		uint8_t subtype = 0, status = 0;

		if (pmi_read(alarm_apid, ALARM_SUBTYPE, &subtype)) {
			alarm_subtype = subtype;
			if (pmi_read(alarm_apid, ALARM_STATUS, &status)) {
				uint8_t stage = subtype == 0x08 ? status & 0x03 : (status >> 4) & 0x07;

				printf("torch-s: the PM8550's temperature alarm (subtype %#x) says %#x: stage %u%s\n", subtype,
				    status, stage, stage == 0 ? " (all is well)" : "");
			}
		}
	}
	if (!flash_read(FLASH_TYPE, &type[0]) || !flash_read(FLASH_SUBTYPE, &type[1])) {
		goto out;
	}
	printf("torch-s: type %#x, subtype %#x\n", type[0], type[1]);
	hakios_tl("tl: torch-s type %#x sub %#x\n", type[0], type[1]);
	if (type[0] != 0x18) {
		printf("torch-s: not a flash LED module: left alone\n");
		hakios_tl("tl: torch-s not flash\n");
		goto out;
	}
	if (type[1] != 0x07) {
		printf("torch-s: %u channels, not the four the driver expects: the light is left alone\n", type[1]);
		goto out;
	}
	show();
	if (level == 1) {
		goto out;
	}
	torch_ma = torch_ma_arg < 13 ? 13 : torch_ma_arg > ANDROID_TORCH_MA ? ANDROID_TORCH_MA : torch_ma_arg;
	PE_parse_boot_argn("torch_max_s", &max_secs, sizeof(max_secs));
	max_secs = max_secs < 1 ? 1 : max_secs > 120 ? 120 : max_secs;
	if (PE_parse_boot_argn("torch_leds", &one, sizeof(one)) && one == 1) {
		leds = 0x01;
	}
	if (level == 2) {
		uint32_t secs = torch_secs;
		uint64_t until;
		const char *why = NULL;

		secs = secs < 1 ? 1 : secs > max_secs ? max_secs : secs;
		say("torch-s: the light ON at %u mA a LED (%s; Android's most is %u mA, 12.5 mA steps) for %u s\n", torch_ma,
		    leds == 0x03 ? "channels 0 and 1" : "channel 0 alone", ANDROID_TORCH_MA, secs);
		if (light(1000)) {
			uint8_t rt = 0, s1 = 0, s2 = 0;

			sleep_ms(50);
			(void)flash_read(FLASH_RT_STATUS, &rt);
			(void)flash_read(FLASH_STATUS1, &s1);
			(void)flash_read(FLASH_STATUS2, &s2);
			note("lit at %u mA; 50 ms on: interrupt status %#x (%s), channels %#x, temperature and supply %#x", torch_ma,
			    rt, (rt & 0x10) ? "ramped up" : "NOT ramped up", s1, s2);
			show();
			for (until = now_ms() + secs * 1000ull; now_ms() < until && (why = trouble()) == NULL;) {
				sleep_ms(100);
			}
			if (why != NULL) {
				note("OFF early: %s", why);
			}
			if (dark()) {
				note("off again after %u s", secs);
			}
			show();
		} else if (lit) {
			/* light() failed after it may have enabled the channel: switch it off again */
			(void)dark();
		}
	} else {
		serve();
	}
out:
	thread_terminate(current_thread());
}

void
hakios_torch_quiesce(void)
{
	uint8_t module = 0xff, channels = 0xff, target = 0xff;

	if (level < 2 || flash_apid == 0xffff) {
		return;
	}
	leaving = true;
	if (lit) {
		broken = false;         /* (one last time, whatever went before) */
		say("torch-s: at the run's end: the light %s\n", dark() ? "switched off" : "COULD NOT BE SWITCHED OFF");
	}
	say("torch-s: what happened in this run (%u events):\n", noted);
	for (unsigned i = noted > NOTES ? noted - NOTES : 0; i < noted; i++) {
		say("torch-s:   %s\n", notes[i % NOTES]);
	}
	(void)pmi_read(flash_apid, FLASH_MODULE_EN, &module);
	(void)pmi_read(flash_apid, FLASH_EN_LED_CTRL, &channels);
	(void)pmi_read(flash_apid, FLASH_ITARGET0, &target);
	say("torch-s: at the run's end the module reads: enable %#04x, channels %#04x, target %#04x%s\n", module, channels,
	    target, module == 0 && (channels & 0x03) == 0 && target == 0 ? " (dark)" : " (NOT DARK)");
}

void
hakios_torch_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("torch", &enabled, sizeof(enabled)) || enabled == 0) {
		return;
	}
	if (kernel_thread_start(torch_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
