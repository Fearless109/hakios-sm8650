/*
 * The thermal mitigation executor of the Xiaomi 14 Pro (shennong, SM8650 "pineapple"):
 * what actually slows the processor when the phone is hot. Only with boot-arg therm_clamp=1.
 *
 * Why it exists. The SoC's thermal service (drivers/power/hakios.thermal.c, thermal=1) reads
 * this phone's three TSENS blocks and keeps a governor; its CPU part writes EPSS only with
 * cpufreq=1, and on shennong under load the sensors have read 98 C (cpu-1-2-1) while every
 * core ran at its top row. This driver is the executor for shennong: it reads the temperatures
 * that service has already read (kern.hakios.thermal_max_mc -- it maps no TSENS block itself,
 * and changes nothing of that driver), and clamps each EPSS group of the SM8650 down to a row
 * at or below a frequency cap that follows the hottest sensor. It shares the EPSS register
 * layout with drivers/power/hakios.cpufreq.c and hakios.thermal.c (Linux
 * drivers/cpufreq/qcom-cpufreq-hw.c): a group's frequency table at 0x100 (one word a row:
 * [31:30] the clock source, [7:0] a multiple of 19.2 MHz; source 0 is a fixed 300 MHz), and
 * the row asked for at 0x320. The four groups are 0x1000 apart from 0x17d91000 on this phone:
 * 0 = cores 0-1 (A520), 1 = cores 2-3 (A720), 2 = cores 4-6 (A720), 3 = core 7 (X4).
 *
 * The policy (all of it boot-args; the numbers are the defaults):
 *
 *   hottest sensor   every EPSS group
 *   below 70 C       no cap: the row found at start (the top row, with cpufreq=1)
 *   70 C             therm_cpu_max  (1800000 kHz)
 *   80 C             therm_cpu_hot  (1400000 kHz)
 *   88 C             therm_cpu_crit (1000000 kHz)
 *   95 C             the lowest row of each group
 *
 *   the battery, from the gauge's temperature (hakios.battery.c's loader cache first, else
 *   the PMIC VADC's pack NTC through kern.hakios.chg_temp_c): at therm_batt (42 C) and above,
 *   a "budget" step for every 2 C takes 7% off the cap, six steps at most (42% off) -- the
 *   skin's thermometer, as Android's thermal engine uses it.
 *
 * Hysteresis: a level is left only 5 C below the temperature that entered it, and a row is
 * raised only after therm_up ticks (20: 5 s at 250 ms) wanting it. Down is immediate. A row is
 * never written above the one found at start, except with cpufreq=1, where the top row is what
 * that driver asks for anyway.
 *
 * How to run it. `thermal=2 therm_clamp=1 cpufreq=1`: the thermal service then reads the
 * sensors every 100 ms and writes no EPSS row itself (thermal=2 is watch only), and this driver
 * is the only one that clamps. `thermal=1 therm_clamp=1` without cpufreq=1 also works (the
 * service reads every 2 s and does not touch EPSS either), but then the cores stay at the boot
 * loader's rows and the executor only ever clamps below them.
 *
 * Status (what has and has not been seen): WRITTEN, NOT RUN. The EPSS layout is the one the
 * two local drivers already use on this phone (cpu works, devices/shennong/device.conf); the
 * temperature inputs are the ones the 12-07 runs filled in. Nothing here has run on a phone:
 * the first run should be thermal=2 therm_clamp=1 cpufreq=1 with therm_log=5 and
 * `sysctl kern.hakios.therm_text` watched while the phone heats, then a load run.
 *
 * Boot-args:
 *   therm_clamp=1        on
 *   therm_poll=<ms>      how often a tick (50 to 5000; 250)
 *   therm_warm=<C>       the first cap (70); therm_hot= (80); therm_crit= (88); therm_max= (95)
 *   therm_cpu_max=<kHz>  the cap at therm_warm (1800000); therm_cpu_hot= (1400000); therm_cpu_crit= (1000000)
 *   therm_batt=<C>       the battery's budget starts here (42); therm_batt_hyst=<C> (2)
 *   therm_hyst=<C>       how far below a level's temperature it is left (5)
 *   therm_up=<ticks>     ticks wanting a higher row before it is raised (20)
 *   therm_restore=0|1    go back to the starting row when cool (1)
 *   therm_epss=<pa>      the EPSS base (0x17d91000; soc_epss= is read too)
 *   therm_domains=<n>    EPSS groups to clamp (1 to 4; 4 on SM8650)
 *   therm_log=<s>        a line this often (30; 0 only on changes)
 */
#include <stdint.h>
#include <kern/clock.h>
#include <kern/startup.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void loader_log_putc(char c);
extern int kernel_sysctlbyname(const char *name, void *oldp, size_t *oldlenp, void *newp, size_t newlen);

SYSCTL_DECL(_kern_hakios);

static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[420];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	return printf("%s", line);
}

/* ---- what is clamped: the EPSS groups (the same registers as drivers/power/hakios.cpufreq.c) ---- */

#define EPSS_DOMAIN_SIZE        0x1000
#define EPSS_FREQ_TABLE         0x100           /* a word a row: [31:30] source, [7:0] a multiple of 19.2 MHz */
#define EPSS_PERF_STATE         0x320           /* the row that is wanted */
#define EPSS_XO_KHZ             19200
#define EPSS_ALTERNATE_KHZ      300000          /* source 0: a fixed 300 MHz */
#define EPSS_ROWS               40
#define MAX_DOMAINS             4
#define EPSS_SHENNONG           0x17d91000      /* devices/shennong/soc.args passes it as soc_epss= too */
#define TH_INVALID              INT32_MIN
#define BUDGET_MAX              6
#define BUDGET_PERCENT          7               /* percent off the cap a budget step */

struct therm_domain {
	vm_offset_t     va;                     /* 0: not there */
	uint32_t        rows;                   /* 0: not governed */
	uint32_t        khz[EPSS_ROWS];
	uint32_t        base_row;               /* the row to go back to, never passed */
	uint32_t        up_ticks;               /* ticks in a row wanting a higher row */
	bool            clamped;                /* this driver has written it down: only then may it raise it */
};

static struct therm_domain domains[MAX_DOMAINS];
static uint32_t domains_named;

/* ---- the policy ------------------------------------------------------------------------------- */

static uint32_t poll_ms = 250, log_seconds = 30, up_ticks_needed = 20;
static int32_t warm_tenths = 700, hot_tenths = 800, crit_tenths = 880, max_tenths = 950;
static int32_t batt_tenths = 420, batt_hyst_tenths = 20, hyst_tenths = 50;
static uint32_t warm_khz = 1800000, hot_khz = 1400000, crit_khz = 1000000;
static bool restore_row = true;

static int level;
static uint32_t budget, clamps;
static int32_t soc_tenths = TH_INVALID, battery_tenths = TH_INVALID;
static uint64_t last_log;
static thread_call_t call;

static int therm_level_value, therm_mhz_value, therm_budget_value, therm_battery_value, therm_clamps_value;
static char therm_text[640];

SYSCTL_INT(_kern_hakios, OID_AUTO, therm_level, CTLFLAG_RD | CTLFLAG_LOCKED, &therm_level_value, 0,
    "the mitigation level in force: 0 none, 1 warm, 2 hot, 3 critical, 4 emergency");
SYSCTL_INT(_kern_hakios, OID_AUTO, therm_mhz, CTLFLAG_RD | CTLFLAG_LOCKED, &therm_mhz_value, 0,
    "the frequency cap of the level in force, MHz (0: none, or the lowest row)");
SYSCTL_INT(_kern_hakios, OID_AUTO, therm_budget, CTLFLAG_RD | CTLFLAG_LOCKED, &therm_budget_value, 0,
    "the battery's budget step, 0..6: each takes 7% off the cap");
SYSCTL_INT(_kern_hakios, OID_AUTO, therm_battery_c, CTLFLAG_RD | CTLFLAG_LOCKED, &therm_battery_value, 0,
    "the battery temperature the budget used, C (-273: not known)");
SYSCTL_INT(_kern_hakios, OID_AUTO, therm_clamps, CTLFLAG_RD | CTLFLAG_LOCKED, &therm_clamps_value, 0,
    "how many times a group was written a row down");
SYSCTL_STRING(_kern_hakios, OID_AUTO, therm_text, CTLFLAG_RD | CTLFLAG_LOCKED, therm_text, 0,
    "what the executor sees and has done: the level, temperatures, budget and each group's row");

static bool
read_int(const char *name, int *value)
{
	size_t size = sizeof(*value);

	return kernel_sysctlbyname(name, value, &size, NULL, 0) == 0 && size == sizeof(*value);
}

/* the temperature that entered a level, tenths of a degree */
static int32_t
level_at(int at)
{
	switch (at) {
	case 1: return warm_tenths;
	case 2: return hot_tenths;
	case 3: return crit_tenths;
	case 4: return max_tenths;
	default: return 0;
	}
}

/*
 * The level the hottest sensor asks for. It goes down at once and comes back only hyst degrees
 * below the temperature that entered the level it is in, so a reading on a threshold does not
 * make it flap.
 */
static void
decide_level(void)
{
	int next = 0;

	if (soc_tenths != TH_INVALID) {
		if (soc_tenths >= max_tenths) {
			next = 4;
		} else if (soc_tenths >= crit_tenths) {
			next = 3;
		} else if (soc_tenths >= hot_tenths) {
			next = 2;
		} else if (soc_tenths >= warm_tenths) {
			next = 1;
		}
	}
	if (next < level && level > 0 && soc_tenths != TH_INVALID && soc_tenths > level_at(level) - hyst_tenths) {
		next = level;
	}
	level = next;
}

/* the battery's step: one at the limit, one more each 2 C, and back to none 2 C under it */
static void
decide_budget(void)
{
	if (battery_tenths == TH_INVALID || battery_tenths <= batt_tenths - batt_hyst_tenths) {
		budget = 0;
	} else if (battery_tenths >= batt_tenths) {
		uint32_t steps = 1 + (uint32_t)(battery_tenths - batt_tenths) / 20;

		budget = steps > BUDGET_MAX ? BUDGET_MAX : steps;
	}
}

static void
read_temperatures(void)
{
	int mc = -273000, c = -273;

	if (read_int("kern.hakios.thermal_max_mc", &mc) && mc > -273000) {
		soc_tenths = mc / 100;
	} else {
		soc_tenths = TH_INVALID;
	}
	if (read_int("kern.hakios.battery_temperature_c", &c) && c > -273) {
		battery_tenths = c * 10;
	} else if (read_int("kern.hakios.chg_temp_c", &c) && c > -273) {
		battery_tenths = c * 10;
	} else {
		battery_tenths = TH_INVALID;
	}
	therm_battery_value = battery_tenths == TH_INVALID ? -273 : battery_tenths / 10;
}

/* the highest row of a group at or below the cap, never above where it started */
static uint32_t
row_for(const struct therm_domain *d)
{
	uint64_t khz = d->khz[d->base_row];
	uint32_t row = 0, percent = budget * BUDGET_PERCENT;

	if (level >= 4) {
		khz = 0;
	} else if (level == 3) {
		khz = MIN(khz, (uint64_t)crit_khz);
	} else if (level == 2) {
		khz = MIN(khz, (uint64_t)hot_khz);
	} else if (level == 1) {
		khz = MIN(khz, (uint64_t)warm_khz);
	}
	khz = khz * (100 - percent) / 100;
	for (uint32_t r = 0; r < d->rows && d->khz[r] <= khz; r++) {
		row = r;
	}
	return MIN(row, d->base_row);
}

static void
apply(void)
{
	bool down = false;

	for (uint32_t i = 0; i < domains_named; i++) {
		struct therm_domain *d = &domains[i];
		uint32_t want, now;

		if (d->rows == 0) {
			continue;
		}
		if (!restore_row && level == 0 && budget == 0) {
			continue;               /* hold the last clamp instead of going back */
		}
		want = row_for(d);
		now = *(volatile uint32_t *)(d->va + EPSS_PERF_STATE);
		if (want == now) {
			d->up_ticks = 0;
			if (now >= d->base_row) {
				d->clamped = false;
			}
		} else if (want < now) {
			*(volatile uint32_t *)(d->va + EPSS_PERF_STATE) = want;
			d->up_ticks = 0;
			d->clamped = true;
			down = true;
		} else if (d->clamped && ++d->up_ticks >= up_ticks_needed) {
			*(volatile uint32_t *)(d->va + EPSS_PERF_STATE) = want;
			d->up_ticks = 0;
			if (want >= d->base_row) {
				d->clamped = false;
			}
		} else if (!d->clamped) {
			d->up_ticks = 0;        /* it is above the cap without our having put it down: not ours to move */
		}
	}
	if (down) {
		clamps++;
	}
}

/* "-" for a temperature that is not known */
static const char *
celsius(char *buf, size_t size, int32_t tenth)
{
	if (tenth == TH_INVALID) {
		snprintf(buf, size, "-");
	} else {
		int whole = tenth / 10, frac = tenth % 10;

		snprintf(buf, size, "%s%d.%d", (tenth < 0 && whole == 0) ? "-" : "", whole, frac < 0 ? -frac : frac);
	}
	return buf;
}

static void
add_text(size_t *at, const char *format, ...)
{
	size_t left;
	va_list list;
	int wrote;

	if (*at >= sizeof(therm_text) - 1) {
		return;
	}
	left = sizeof(therm_text) - *at;
	va_start(list, format);
	wrote = vsnprintf(therm_text + *at, left, format, list);
	va_end(list);
	if (wrote > 0) {
		*at += MIN((size_t)wrote, left - 1);
	}
}

static uint32_t
row_now(const struct therm_domain *d)
{
	uint32_t row = *(volatile uint32_t *)(d->va + EPSS_PERF_STATE);

	return row < d->rows ? row : d->rows - 1;
}

/* the numbers the sysctls show, and the text */
static void
publish(void)
{
	char a[16], b[16];
	size_t n = 0;

	therm_level_value = level;
	therm_mhz_value = level == 0 || level >= 4 ? 0 :
	    (int)(level == 1 ? warm_khz : level == 2 ? hot_khz : crit_khz) / 1000;
	therm_budget_value = (int)budget;
	therm_clamps_value = (int)clamps;
	add_text(&n, "level %d (%d MHz), hottest %s C, battery %s C, budget %u of %u (%u%% off), clamps %u\n", level,
	    therm_mhz_value, celsius(a, sizeof(a), soc_tenths), celsius(b, sizeof(b), battery_tenths), budget,
	    BUDGET_MAX, budget * BUDGET_PERCENT, clamps);
	for (uint32_t i = 0; i < domains_named; i++) {
		struct therm_domain *d = &domains[i];
		uint32_t row;

		if (d->rows == 0) {
			add_text(&n, "g%u not there\n", i);
			continue;
		}
		row = row_now(d);
		add_text(&n, "g%u row %u of %u (%u MHz), back to row %u (%u MHz)\n", i, row, d->rows - 1,
		    d->khz[row] / 1000, d->base_row, d->khz[d->base_row] / 1000);
	}
}

static void
log_line(void)
{
	char a[16], b[16], rows[200];
	size_t n = 0;

	rows[0] = 0;
	for (uint32_t i = 0; i < domains_named && n < sizeof(rows); i++) {
		struct therm_domain *d = &domains[i];

		if (d->rows != 0) {
			n += snprintf(rows + n, sizeof(rows) - n, " g%u %u MHz", i, d->khz[row_now(d)] / 1000);
		}
	}
	say("therm: hottest %s C, battery %s C: level %d, budget %u (%u%% off);%s\n", celsius(a, sizeof(a), soc_tenths),
	    celsius(b, sizeof(b), battery_tenths), level, budget, budget * BUDGET_PERCENT, rows);
}

static void
tick(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	uint64_t deadline;
	int before = level;
	uint32_t budget_before = budget;

	read_temperatures();
	decide_level();
	decide_budget();
	apply();
	publish();
	if (level != before || budget != budget_before) {
		log_line();
		last_log = mach_absolute_time();
	} else if (log_seconds != 0) {
		uint64_t ns = 0;

		absolutetime_to_nanoseconds(mach_absolute_time() - last_log, &ns);
		if (last_log == 0 || ns / NSEC_PER_SEC >= log_seconds) {
			log_line();
			last_log = mach_absolute_time();
		}
	}
	clock_interval_to_deadline(poll_ms, NSEC_PER_MSEC, &deadline);
	thread_call_enter_delayed(call, deadline);
}

/* ---- start-up ---------------------------------------------------------------------------------- */

static void
epss_setup(void)
{
	uint32_t base = EPSS_SHENNONG, count = MAX_DOMAINS, cpufreq_on = 0;
	bool top;

	if (!PE_parse_boot_argn("therm_epss", &base, sizeof(base))) {
		(void)PE_parse_boot_argn("soc_epss", &base, sizeof(base));
	}
	if (PE_parse_boot_argn("therm_domains", &count, sizeof(count))) {
		count = count < 1 ? 1 : count > MAX_DOMAINS ? MAX_DOMAINS : count;
	}
	/*
	 * With cpufreq=1 the top row is where the cores are meant to be, and this driver may run
	 * before that one raises them: go back to the top, not to the boot loader's row.
	 */
	top = PE_parse_boot_argn("cpufreq", &cpufreq_on, sizeof(cpufreq_on)) && cpufreq_on != 0;
	for (uint32_t i = 0; i < count; i++) {
		struct therm_domain *d = &domains[i];
		uint32_t top_khz = 0;

		domains_named = i + 1;
		d->va = ml_io_map(base + i * EPSS_DOMAIN_SIZE, EPSS_DOMAIN_SIZE);
		if (d->va == 0) {
			continue;
		}
		for (uint32_t row = 0; row < EPSS_ROWS; row++) {
			uint32_t entry = *(volatile uint32_t *)(d->va + EPSS_FREQ_TABLE + 4 * row);
			uint32_t khz = (entry >> 30) ? EPSS_XO_KHZ * (entry & 0xff) : EPSS_ALTERNATE_KHZ;

			if (row > 0 && khz <= top_khz) {
				break;          /* the table ends by repeating its last row */
			}
			d->khz[row] = khz;
			d->rows = row + 1;
			top_khz = khz;
		}
		if (d->rows == 0) {
			d->va = 0;
			continue;
		}
		d->base_row = top ? d->rows - 1 : *(volatile uint32_t *)(d->va + EPSS_PERF_STATE);
		if (d->base_row >= d->rows) {
			d->base_row = d->rows - 1;
		}
	}
}

__startup_func
static void
therm_init(void)
{
	uint32_t enabled = 0, value, on = 1;
	uint64_t deadline;
	bool any = false;

	if (!PE_parse_boot_argn("therm_clamp", &enabled, sizeof(enabled)) || enabled == 0) {
		return;
	}
	if (PE_parse_boot_argn("therm_poll", &value, sizeof(value)) && value >= 50 && value <= 5000) {
		poll_ms = value;
	}
	if (PE_parse_boot_argn("therm_log", &value, sizeof(value)) && value <= 3600) {
		log_seconds = value;
	}
	if (PE_parse_boot_argn("therm_up", &value, sizeof(value)) && value >= 1 && value <= 1000) {
		up_ticks_needed = value;
	}
	if (PE_parse_boot_argn("therm_warm", &value, sizeof(value)) && value <= 120) {
		warm_tenths = (int32_t)value * 10;
	}
	if (PE_parse_boot_argn("therm_hot", &value, sizeof(value)) && value <= 130) {
		hot_tenths = (int32_t)value * 10;
	}
	if (PE_parse_boot_argn("therm_crit", &value, sizeof(value)) && value <= 140) {
		crit_tenths = (int32_t)value * 10;
	}
	if (PE_parse_boot_argn("therm_max", &value, sizeof(value)) && value <= 150) {
		max_tenths = (int32_t)value * 10;
	}
	(void)PE_parse_boot_argn("therm_cpu_max", &warm_khz, sizeof(warm_khz));
	(void)PE_parse_boot_argn("therm_cpu_hot", &hot_khz, sizeof(hot_khz));
	(void)PE_parse_boot_argn("therm_cpu_crit", &crit_khz, sizeof(crit_khz));
	if (PE_parse_boot_argn("therm_batt", &value, sizeof(value)) && value <= 100) {
		batt_tenths = (int32_t)value * 10;
	}
	if (PE_parse_boot_argn("therm_batt_hyst", &value, sizeof(value)) && value <= 50) {
		batt_hyst_tenths = (int32_t)value * 10;
	}
	if (PE_parse_boot_argn("therm_hyst", &value, sizeof(value)) && value <= 50) {
		hyst_tenths = (int32_t)value * 10;
	}
	(void)PE_parse_boot_argn("therm_restore", &on, sizeof(on));
	restore_row = on != 0;

	/* the levels must rise, and so must what each allows */
	hot_tenths = MAX(hot_tenths, warm_tenths + 1);
	crit_tenths = MAX(crit_tenths, hot_tenths + 1);
	max_tenths = MAX(max_tenths, crit_tenths + 1);
	hot_khz = MIN(hot_khz, warm_khz);
	crit_khz = MIN(crit_khz, hot_khz);

	epss_setup();
	for (uint32_t i = 0; i < domains_named; i++) {
		any |= domains[i].rows != 0;
	}
	if (!any) {
		say("therm: no EPSS frequency table; off\n");
		return;
	}
	say("therm: on: no cap below %d C, then %u, %u, %u MHz, the lowest from %d C; battery from %d C, %u%% a step (up to %u); "
	    "poll %u ms; %u groups\n", warm_tenths / 10, warm_khz / 1000, hot_khz / 1000, crit_khz / 1000,
	    max_tenths / 10, batt_tenths / 10, BUDGET_PERCENT, BUDGET_MAX, poll_ms, domains_named);
	say("therm: it reads the temperatures of drivers/power/hakios.thermal.c (thermal=1, or 2): with no reading it clamps nothing\n");

	call = thread_call_allocate(tick, NULL);
	clock_interval_to_deadline(poll_ms, NSEC_PER_MSEC, &deadline);
	thread_call_enter_delayed(call, deadline);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, therm_init);
