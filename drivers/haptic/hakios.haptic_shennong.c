/*
 * The vibration motor of the Xiaomi 14 Pro (shennong): PM8550B hv-haptics
 * (qcom,hv-haptics@f000 on PM8550B@7: slave 7, peripheral 0xf0, PPID 0x7f0),
 * behind the PMIC arbiter (hakios_spmi_* of drivers/core/hakios.platform.c).
 * Only with boot-arg haptic=N:
 *   1 = look (read-only): the arbiter's channels for the module's three blocks
 *       and the SDAM, the blocks' revisions as the HAP525_HV check reads them,
 *       their registers as the boot loader leaves them, and what they say
 *   2 = ... and Android's configuration written (every write read back): the
 *       module enabled, VMAX and its headroom, sine drive, brake, the RC
 *       clock's calibration, the period if the boot loader's is not plausible.
 *       Nothing moves.
 *   3 = ... and the motor driven: haptic_count times (default 3, at most 10)
 *       for haptic_ms each (default 200, at most 1000), 600 ms apart, at
 *       amplitude haptic_amp (1..255, default 255) and haptic_mv (default
 *       1600, at most 3600); then as many Android clicks.
 *   4 = ... configured as for 2, and instead the motor for iOS until the run
 *       ends: what iOS plays on its "Actuator" device (the HAL plug-in's) is
 *       written to /dev/hakios-haptic as samples of one channel; while it is
 *       not silence the motor plays, as strong as iOS's waveform (Android's
 *       full level from a third of full scale up, down to five eighths of it
 *       for the softest), for 1000 ms at most, after which it rests for as
 *       long. Each waveform of iOS's starts with Android's click, and only
 *       one that goes on for longer than the click goes on as direct play.
 *
 * Register layout: Xiaomi's qcom-hv-haptics.c (HAP525_HV = PM8550B) --
 * the configuration block at 0xf000 (type 0x04, subtype 0x05, revision 0x01;
 * EN_CTL 0x46 [7] on, VMAX 0x48 and its headroom 0x67 in 50 mV steps, SPMI_PLAY
 * 0x4c [7] play, [3] brake, [2:0] the source), the pattern block at 0xf100
 * (revision 0x01, DIRECT_PLAY 0x26: one amplitude byte), the boost block at
 * 0xf200 (revision 0x00/0x01), and the SDAM at PMK8550 0x9d00 (PPID 0x09d:
 * PBS argument 0x42 = 1 on / 2 off, PBS trigger 0xe5, the motor's resistance
 * 0x75/0x76 in 250 mOhm steps). DIRECT_PLAY mode: the amplitude byte drives
 * the LRA until PLAY_EN clears.
 *
 * TODO: HyperOS's RichTap taps (fw/rtpN.bin, put there by get-haptic.sh, then
 * build-ios.sh): fw-haptic/ is empty and there is no get-haptic.sh here, so
 * Android's click is used instead.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>
#include <sys/uio.h>

extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern kern_return_t thread_terminate(thread_t thread);
extern uint32_t hakios_spmi_owner(uint16_t apid);       /* the system allowed to write through an APID */

static uint32_t level;
static bool broken, leaving, playing, ready;

static void
sleep_ms(uint32_t ms)
{
	if (leaving) {
		uint64_t until;

		nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &until);
		until += mach_absolute_time();
		while (mach_absolute_time() < until) {
		}
	} else {
		delay_for_interval(ms, NSEC_PER_MSEC);
	}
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

static uint64_t
now_us(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_USEC;
}

/* ---- the module's blocks, each behind its own APID ------------------------ */

#define HAP_CFG_PPID             0x7f0         /* PM8550B@7 hv-haptics@f000 */
#define HAP_PTN_PPID             0x7f1         /* the pattern block @f100 */
#define HAP_HBST_PPID            0x7f2         /* the boost block @f200 */
#define HAP_SDAM_PPID            0x09d         /* PMK8550 SDAM @9d00 */

/* the registers written, each block's; those that do not read back as written are marked below (no_readback()) */
static const uint8_t cfg_regs[] = { 0x46, 0x48, 0x49, 0x4c, 0x50, 0x5c, 0x5d, 0x63, 0x66, 0x67, 0x68, 0x70, 0x71, 0x72 };
static const uint8_t ptn_regs[] = { 0x20, 0x21, 0x22, 0x23, 0x24, 0x26, 0x2a, 0x2c, 0x2d, 0x30, 0x31, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f, 0x40,
	                            0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x4b, 0x70, 0x71, 0x72, 0x73, 0x74,
	                            0x75, 0x76, 0x77 };
static const uint8_t sdam_regs[] = { 0x42, 0xe5 };

static struct hap_block {
	uint16_t apid;              /* the arbiter's channel for the block */
	const char *name;
	const uint8_t *regs;
	unsigned nregs;
} cfg = { .apid = 0xffff, .name = "the haptics' configuration (PM8550B 0xf000)", .regs = cfg_regs,
	                         .nregs = sizeof(cfg_regs) },
	    ptn = { .apid = 0xffff, .name = "the haptics' patterns (PM8550B 0xf100)", .regs = ptn_regs,
	                         .nregs = sizeof(ptn_regs) },
	    hbst = { .apid = 0xffff, .name = "the haptics' boost (PM8550B 0xf200)" },
	    sdam = { .apid = 0xffff, .name = "the haptics' SDAM (PMK8550 0x9d00)", .regs = sdam_regs,
	                          .nregs = sizeof(sdam_regs) };

/* registers that do not hold what is written: the fault clear, the status selectors, the PBS trigger */
static bool
no_readback(const struct hap_block *b, uint8_t reg)
{
	return (b == &cfg && (reg == 0x66 || reg == 0x70 || reg == 0x71)) || (b == &sdam && reg == 0xe5);
}

static void give_up(const char *why);       /* defined below, with stop_now() */

/* one register read: false if it cannot be (a read never gives up: the write paths do) */
static bool
hap_get(const struct hap_block *b, uint8_t reg, uint8_t *value)
{
	const char *problem = hakios_spmi_read(b->apid, reg, value, 1);

	if (problem != NULL) {
		printf("haptic-s: reading %#04x of %s: %s\n", reg, b->name, problem);
		hakios_tl("tl: haptic-s read %#04x of %s: %s\n", reg, b->name, problem);
		return false;
	}
	return true;
}

/*
 * `count' (1 to 8) registers of `b' from `reg' on written, and read back unless they are of those that
 * do not hold what is written: false, and no more writing, if that cannot be done or they do not.
 */
static bool
hap_put_n(const struct hap_block *b, uint8_t reg, const uint8_t *values, uint32_t count)
{
	uint8_t back[8];
	const char *problem;

	for (uint32_t i = 0; i < count; i++) {
		bool allowed = false;

		for (unsigned j = 0; j < b->nregs; j++) {
			allowed |= b->regs[j] == (uint8_t)(reg + i);
		}
		if (!allowed) {
			give_up("a register that is not to be written");
			return false;
		}
	}
	if (broken || count < 1 || count > 8) {
		give_up("a write that may not be made");
		return false;
	}
	if (hakios_spmi_owner(b->apid) != 0) {
		give_up("the block's channel is not ours to write through");
		return false;
	}
	if ((problem = hakios_spmi_write(b->apid, reg, values, count)) != NULL) {
		printf("haptic-s: %#04x of %s <- %#04x...: %s\n", reg, b->name, values[0], problem);
		hakios_tl("tl: haptic-s write %#04x of %s: %s\n", reg, b->name, problem);
		give_up("a write that failed");
		return false;
	}
	if (no_readback(b, reg)) {
		return true;
	}
	if ((problem = hakios_spmi_read(b->apid, reg, back, count)) != NULL) {
		printf("haptic-s: %#04x of %s read back: %s\n", reg, b->name, problem);
		give_up("a write that could not be read back");
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		if (back[i] != values[i]) {
			printf("haptic-s: %#04x of %s <- %#04x, but it reads %#04x\n", reg + i, b->name, values[i], back[i]);
			give_up("a register that did not read back as written");
			return false;
		}
	}
	return true;
}

static bool
hap_put(const struct hap_block *b, uint8_t reg, uint8_t value)
{
	return hap_put_n(b, reg, &value, 1);
}

/* only the bits of `mask' changed, as the driver's masked writes do */
static bool
hap_put_bits(const struct hap_block *b, uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t now;

	if (!hap_get(b, reg, &now)) {
		return false;
	}
	return hap_put(b, reg, (uint8_t)((now & ~mask) | (value & mask)));
}

/* ---- the module's registers ------------------------------------------------ */

#define CFG_REVISION2           0x01            /* 4: HAP525_HV (with the pattern block's 4) */
#define CFG_STATUS_DATA_MSB     0x09            /* what MOD_STATUS_SEL selects */
#define CFG_STATUS_DATA_LSB     0x0a
#define CFG_HPWR_INTF           0x0b            /* [1:0] 0 disabled, 3 ready */
#define CFG_FAULT_STATUS        0x0c            /* [2] short circuit, [1] auto-resonance error, [0] power not ready */
#define CFG_HW_CONFIG           0x0d            /* [1] the high-voltage driver */
#define CFG_EN_CTL              0x46            /* [7] the module on */
#define CFG_VMAX                0x48            /* 50 mV steps (the high-voltage driver) */
#define CFG_DRV_WF_SEL          0x49            /* [4] 2's complement, [1:0] 0 square, 1 sine */
#define CFG_SPMI_PLAY           0x4c            /* [7] play, [3] brake, [2:0] the source: 1 direct play */
#define CFG_BRAKE_MODE_CFG      0x50            /* [7:6] mode, [3:2] sine gain, [1:0] shape */
#define CFG_TLRA_OL_HIGH        0x5c            /* the open-loop period, 5 us steps, [3:0] of the high byte */
#define CFG_TLRA_OL_LOW         0x5d
#define CFG_AUTORES_CFG         0x63            /* [7] auto-resonance */
#define CFG_FAULT_CLR           0x66
#define CFG_VMAX_HDRM           0x67            /* 50 mV steps */
#define CFG_VSET_CFG            0x68            /* [1] force VSET ack, [0] force VREG ready */
#define CFG_MOD_STATUS_SEL      0x70
#define CFG_MOD_STATUS_XT       0x71
#define CFG_CAL_EN              0x72            /* [3:2] the RC clock's calibration: 0 off, 1 auto, 2 manual */

#define PTN_REVISION2           0x01
#define PTN_DIRECT_PLAY         0x26            /* the amplitude of direct play */
#define PTN_BRAKE_AMP           0x70            /* eight samples */
#define PTN_PTRN1_TLRA          0x30            /* PATTERN1's period, 5 us steps: [3:0] of 0x30, then 0x31 */
#define PTN_PTRN1_CFG           0x34            /* PATTERN1's eight samples, three bytes each */

#define HBST_REVISION1          0x00
#define HBST_REVISION2          0x01
#define HBST_HW_CTRL_FOLLOW     0x41            /* [7] follows the module */
#define HBST_VREG_EN            0x46            /* [7] on */
#define HBST_CLAMP              0x70            /* [0] clamped at 5 V */

#define SDAM_PBS_ARG            0x42            /* 1 the boost on, 2 off */
#define SDAM_PBS_TRIG_SET       0xe5
#define SDAM_NOMINAL_OHM        0x75            /* the motor's resistance, 250 mOhm steps */
#define SDAM_DETECTED_OHM       0x76

#define SPMI_PLAY_EN            0x80
#define SRC_DIRECT_PLAY         0x01
#define SRC_PATTERN1            0x02

#define ANDROID_TLRA_US         7692            /* qcom,lra-period-us: 130 Hz */
#define F0_MIN_HZ               120             /* qcom,lra-f0-min, -max */
#define F0_MAX_HZ               140
#define ANDROID_VMAX_MV         1600            /* qcom,vmax-mv: its constant vibration */
#define ANDROID_EFFECT_VMAX_MV  3600            /* qcom,wf-vmax-mv: its effects, the most ever set here */
#define BRAKE_CFG               0x41            /* closed-loop brake (1 << 6), sine gain x1, sine shape */
#define HAPTIC_MAX_MS           1000

static const uint8_t brake_pattern[8] = { 0xff, 0x3f, 0x1f, 0, 0, 0, 0, 0 };     /* qcom,brake-pattern */
static const uint16_t click_samples[8] = { 0x1f, 0x3f, 0x5f, 0x7f, 0x17f, 0x15f, 0x13f, 0x11f };    /* effect_0 */
#define CLICK_PERIOD_US         6667            /* effect_0's qcom,wf-pattern-period-us */
#define CLICK_US                (8 * CLICK_PERIOD_US)
static uint32_t click = 1, click_mv = ANDROID_EFFECT_VMAX_MV, constant_mv = ANDROID_VMAX_MV;
static bool click_loaded;
static uint32_t nominal_ohm;            /* from the SDAM, 0 if it does not say */
static bool sw_boost;                   /* the boost is to be switched on and off through the SDAM (revision 0.1) */
static uint32_t vmax_now;
static uint32_t t_lra_us = ANDROID_TLRA_US;

/* ---- the run's end ---------------------------------------------------------- */

/* the play stopped at once, without sleeping if the run is ending: the source kept, the play bit cleared */
static void
stop_now(void)
{
	uint8_t source = SRC_DIRECT_PLAY;

	if (cfg.apid == 0xffff || hakios_spmi_owner(cfg.apid) != 0) {
		return;
	}
	(void)hakios_spmi_write(cfg.apid, CFG_SPMI_PLAY, &source, 1);
	playing = false;
}

static void
give_up(const char *why)
{
	if (!broken) {
		printf("haptic-s: %s: THE PLAY IS STOPPED and nothing more is written for the rest of the run\n", why);
		hakios_tl("tl: haptic-s GIVE UP: %s\n", why);
		stop_now();
		broken = true;
	}
}

/* ---- a look ---------------------------------------------------------------- */

static void
show(const struct hap_block *b, const char *what, const uint8_t *regs, unsigned n)
{
	char line[200];
	size_t at = 0;

	at += (size_t)snprintf(line, sizeof(line), "haptic-s: %s:", what);
	for (unsigned i = 0; i < n && at < sizeof(line) - 12; i++) {
		uint8_t v;

		if (hakios_spmi_read(b->apid, regs[i], &v, 1) == NULL) {
			at += (size_t)snprintf(line + at, sizeof(line) - at, " %02x=%02x", regs[i], v);
		} else {
			at += (size_t)snprintf(line + at, sizeof(line) - at, " %02x=??", regs[i]);
		}
	}
	printf("%s\n", line);
	hakios_tl("tl: haptic-s %s", line);
}

static void
show_registers(void)
{
	static const uint8_t c1[] = { 0x01, 0x04, 0x05, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x10, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x4b, 0x4c,
		                      0x4d, 0x4e };
	static const uint8_t c2[] = { 0x50, 0x51, 0x52, 0x53, 0x5a, 0x5c, 0x5d, 0x5e, 0x5f, 0x60, 0x61, 0x62, 0x63, 0x64, 0x65, 0x67,
		                      0x68, 0x70, 0x71, 0x72, 0x77, 0x80, 0x84, 0xa4 };
	static const uint8_t p1[] = { 0x01, 0x04, 0x05, 0x08, 0x09, 0x24, 0x26, 0x28, 0x2a, 0x2b, 0x2d, 0x70, 0x71, 0x72, 0x73, 0xa0, 0xa1 };
	static const uint8_t b1[] = { 0x00, 0x01, 0x04, 0x05, 0x0b, 0x41, 0x46, 0x70 };
	static const uint8_t s1[] = { 0x04, 0x05, 0x42, 0x46, 0x47, 0x4b, 0x64, 0x65, 0x75, 0x76, 0x7e, 0xe5 };

	show(&cfg, "cfg", c1, sizeof(c1));
	show(&cfg, "cfg", c2, sizeof(c2));
	show(&ptn, "ptn", p1, sizeof(p1));
	if (hbst.apid != 0xffff) {
		show(&hbst, "hbst", b1, sizeof(b1));
	}
	if (sdam.apid != 0xffff) {
		show(&sdam, "sdam", s1, sizeof(s1));
	}
}

/* What the registers say, in Android's words. False if the module is not the one this driver knows. */
static bool
look(void)
{
	uint8_t cfg_rev = 0, ptn_rev = 0, hw = 0, en = 0, vmax = 0, hdrm = 0, cal = 0, b[2] = { 0, 0 }, ohm = 0, det = 0;
	uint8_t v[2] = { 0, 0 };
	uint32_t tlra;

	if (!hap_get(&cfg, CFG_REVISION2, &cfg_rev) || !hap_get(&ptn, PTN_REVISION2, &ptn_rev)) {
		return false;
	}
	printf("haptic-s: revisions: configuration %u, patterns %u%s\n", cfg_rev, ptn_rev,
	    cfg_rev == 4 && ptn_rev == 4 ? ": HAP525_HV, as Android's driver expects on this phone" : ": NOT HAP525_HV (4 and 4): left alone");
	hakios_tl("tl: haptic-s rev %u/%u\n", cfg_rev, ptn_rev);
	show_registers();
	if (cfg_rev != 4 || ptn_rev != 4) {
		return false;
	}
	(void)hap_get(&cfg, CFG_HW_CONFIG, &hw);
	(void)hap_get(&cfg, CFG_EN_CTL, &en);
	(void)hap_get(&cfg, CFG_VMAX, &vmax);
	(void)hap_get(&cfg, CFG_VMAX_HDRM, &hdrm);
	(void)hap_get(&cfg, CFG_CAL_EN, &cal);
	(void)hakios_spmi_read(cfg.apid, CFG_TLRA_OL_HIGH, v, 2);
	tlra = ((uint32_t)(v[0] & 0x0f) << 8 | v[1]) * 5;
	printf("haptic-s: the module is %s; %s driver; VMAX %u mV, headroom %u mV; open-loop period %u us (%u Hz); RC clock "
	    "calibration %s\n", (en & 0x80) ? "on" : "OFF", (hw & 0x02) ? "the high-voltage" : "the MEDIUM-voltage", vmax * 50,
	    (hdrm & 0x7f) * 50, tlra, tlra ? 1000000 / tlra : 0, ((cal >> 2) & 3) == 1 ? "auto" : ((cal >> 2) & 3) == 0 ? "off" : "manual");
	if (!(hw & 0x02)) {
		printf("haptic-s: not the high-voltage driver Android's VMAX steps are for: left alone\n");
		return false;
	}
	if (tlra != 0 && 1000000 / tlra >= F0_MIN_HZ && 1000000 / tlra <= F0_MAX_HZ) {
		t_lra_us = tlra;
		printf("haptic-s: the boot loader's period is plausible (%u..%u Hz): it is kept\n", F0_MIN_HZ, F0_MAX_HZ);
	} else {
		printf("haptic-s: the period is not within %u..%u Hz: Android's %u us is to be written\n", F0_MIN_HZ, F0_MAX_HZ,
		    ANDROID_TLRA_US);
	}
	/* the boost block's revision: 0.1 is switched on and off through the SDAM; later ones follow the module */
	if (hbst.apid != 0xffff && hakios_spmi_read(hbst.apid, HBST_REVISION1, b, 2) == NULL) {
		uint8_t follow = 0, vreg = 0, clamp = 0;

		(void)hap_get(&hbst, HBST_HW_CTRL_FOLLOW, &follow);
		(void)hap_get(&hbst, HBST_VREG_EN, &vreg);
		(void)hap_get(&hbst, HBST_CLAMP, &clamp);
		sw_boost = (b[1] << 8 | b[0]) == 0x0001;
		printf("haptic-s: the boost: revision %#06x (%s), %s, %s the module, %s\n", b[1] << 8 | b[0], sw_boost ?
		    "0.1: switched on and off through the SDAM, as Android does" : "follows the module by itself", (vreg & 0x80) ?
		    "on" : "off", (follow & 0x80) ? "follows" : "does NOT follow", (clamp & 1) ? "CLAMPED AT 5 V" : "not clamped");
	} else if (hbst.apid != 0xffff) {
		printf("haptic-s: the boost's revision could not be read: it is left to follow the module\n");
	}
	if (sdam.apid != 0xffff && hap_get(&sdam, SDAM_NOMINAL_OHM, &ohm) && hap_get(&sdam, SDAM_DETECTED_OHM, &det)) {
		nominal_ohm = ohm * 250 / 1000;
		printf("haptic-s: the motor: nominal %u.%02u Ohm, detected %u.%02u Ohm (the SDAM)\n", nominal_ohm, nominal_ohm % 1000 / 10,
		    det * 250 / 1000, det * 250 % 1000 / 10);
	}
	return true;
}

/* ---- Android's configuration ------------------------------------------------ */

/* until the module's power interface says disabled or ready, 10 ms at most; if neither, the module toggled (as Android does) */
static bool
hpwr_settled(void)
{
	uint8_t v = 0xff;

	for (int i = 0; i < 10; i++) {
		if (!hap_get(&cfg, CFG_HPWR_INTF, &v)) {
			return false;
		}
		if ((v & 3) == 0 || (v & 3) == 3) {
			return true;
		}
		sleep_ms(1);
	}
	printf("haptic-s: the power interface stays at %u after VMAX was set: the module is toggled off and on\n", v & 3);
	hakios_tl("tl: haptic-s hpwr %u: toggle\n", v & 3);
	spin_us(100);
	if (!hap_put(&cfg, CFG_EN_CTL, 0)) {
		return false;
	}
	spin_us(100);
	return hap_put(&cfg, CFG_EN_CTL, 0x80);
}

/* VMAX and its headroom as Android's haptics_set_vmax_mv() sets them */
static bool
set_vmax(uint32_t mv)
{
	uint32_t hdrm = 500;

	if (mv == vmax_now) {
		return true;
	}
	if (nominal_ohm != 0) {
		hdrm = (nominal_ohm >= 15 && mv > 4500) ? 1000 : (nominal_ohm < 15 && mv > 3500) ? 1000 : 500;
		if (!hap_put(&cfg, CFG_VMAX_HDRM, (uint8_t)(hdrm / 50))) {
			return false;
		}
	}
	if (!hap_put(&cfg, CFG_VMAX, (uint8_t)(mv / 50)) || !hpwr_settled()) {
		return false;
	}
	vmax_now = mv;
	return true;
}

/*
 * Android's configuration for its constant vibration (haptics_hw_init(), haptics_load_constant_effect()):
 * the module on, VMAX, sine drive, the brake, the RC clock's calibration on auto, the period, direct play
 * at 0 and auto-resonance off.
 */
static bool
configure(uint32_t vmax_mv)
{
	uint8_t en = 0;
	uint32_t tlra = t_lra_us / 5;

	printf("haptic-s: Android's configuration is written\n");
	hakios_tl("tl: haptic-s configure\n");
	if (!hap_get(&cfg, CFG_EN_CTL, &en) || (!(en & 0x80) && !hap_put(&cfg, CFG_EN_CTL, 0x80))) {
		return false;
	}
	if (!set_vmax(vmax_mv) ||
	    !hap_put_bits(&cfg, CFG_DRV_WF_SEL, 0x13, 0x01) ||
	    !hap_put_bits(&cfg, CFG_BRAKE_MODE_CFG, 0xcf, BRAKE_CFG) ||
	    !hap_put_n(&ptn, PTN_BRAKE_AMP, brake_pattern, 8) ||
	    !hap_put_bits(&cfg, CFG_CAL_EN, 0x0c, 1 << 2) ||
	    !hap_put(&cfg, CFG_TLRA_OL_HIGH, (uint8_t)((tlra >> 8) & 0x0f)) || !hap_put(&cfg, CFG_TLRA_OL_LOW, (uint8_t)tlra) ||
	    !hap_put(&ptn, PTN_DIRECT_PLAY, 0) ||
	    !hap_put_bits(&cfg, CFG_AUTORES_CFG, 0x80, 0)) {
		return false;
	}
	printf("haptic-s: configured: VMAX %u mV, sine drive, closed-loop brake ff 3f 1f, period %u us, direct play\n", vmax_now,
	    tlra * 5);
	return true;
}

/* the boost on or off through the PMIC's sequencer, as Android's haptics_boost_vreg_enable() (revision 0.1 only) */
static bool
boost(bool on)
{
	if (!sw_boost) {
		return true;
	}
	if (sdam.apid == 0xffff || hakios_spmi_owner(sdam.apid) != 0) {
		give_up("the boost must be switched through the SDAM, which is not ours to write");
		return false;
	}
	return hap_put(&sdam, SDAM_PBS_ARG, on ? 1 : 2) && hap_put(&sdam, SDAM_PBS_TRIG_SET, 1);
}

/* the module's faults: false, and the play stopped, on a short circuit or power not ready */
static bool
healthy(const char *when)
{
	uint8_t f = 0;

	if (!hap_get(&cfg, CFG_FAULT_STATUS, &f)) {
		give_up("the faults could not be read");
		return false;
	}
	if (f & 0x05) {
		printf("haptic-s: %s: the module reports %#04x:%s%s%s\n", when, f, (f & 0x04) ? " SHORT CIRCUIT" : "",
		    (f & 0x02) ? " auto-resonance error" : "", (f & 0x01) ? " POWER NOT READY" : "");
		give_up("a fault");
		return false;
	}
	return true;
}

/* ---- playing --------------------------------------------------------------- */

/* direct play on at `amplitude' (Android's haptics_enable_play(true) for DIRECT_PLAY) */
static bool
play_start(uint8_t amplitude)
{
	uint8_t clear = 0x07;

	if (!hap_put(&ptn, PTN_DIRECT_PLAY, amplitude) || !hap_put_n(&cfg, CFG_FAULT_CLR, &clear, 1) ||
	    !hap_put_bits(&cfg, CFG_VSET_CFG, 0x03, 0) || !hap_put(&cfg, CFG_SPMI_PLAY, SPMI_PLAY_EN | SRC_DIRECT_PLAY)) {
		return false;
	}
	playing = true;
	return boost(true);
}

/* stopped, and the brake waited for (Android's haptics_enable_play(false), haptics_wait_brake_complete()) */
static bool
play_stop_from(uint8_t source)
{
	uint32_t waited = 0, longest = (t_lra_us * 3 / 2 + t_lra_us) / 1000 + 2;
	uint8_t v = 0xff;

	if (!hap_put(&cfg, CFG_SPMI_PLAY, source)) {
		return false;
	}
	playing = false;
	for (; waited <= longest; waited++) {
		if (!hap_get(&cfg, CFG_HPWR_INTF, &v)) {
			return false;
		}
		if ((v & 3) == 0) {
			break;
		}
		sleep_ms(1);
	}
	if ((v & 3) != 0) {
		printf("haptic-s: still not disabled %u ms after the stop (the brake's %u ms): the module is toggled off and on\n",
		    waited, longest);
		if (!hap_put(&cfg, CFG_EN_CTL, 0) || !hap_put(&cfg, CFG_EN_CTL, 0x80)) {
			return false;
		}
	}
	return boost(false);
}

static bool
play_stop(void)
{
	return play_stop_from(SRC_DIRECT_PLAY);
}

/* ---- Android's click --------------------------------------------------------- */

/* Android's click put into PATTERN1, once: its period and its eight samples (haptics_set_pattern()) */
static bool
click_load(void)
{
	uint32_t tlra = CLICK_PERIOD_US / 5;
	uint8_t period[2] = { (uint8_t)((tlra >> 8) & 0x0f), (uint8_t)tlra }, v[24];

	if (click_loaded) {
		return true;
	}
	for (unsigned i = 0; i < 8; i++) {
		v[3 * i] = 0;                                   /* T_LRA, not doubled */
		v[3 * i + 1] = (uint8_t)(click_samples[i] >> 8 & 1);
		v[3 * i + 2] = (uint8_t)click_samples[i];
	}
	if (!hap_put_n(&ptn, PTN_PTRN1_TLRA, period, 2) || !hap_put_n(&ptn, PTN_PTRN1_CFG, v, 8) ||
	    !hap_put_n(&ptn, PTN_PTRN1_CFG + 8, v + 8, 8) || !hap_put_n(&ptn, PTN_PTRN1_CFG + 16, v + 16, 8)) {
		return false;
	}
	click_loaded = true;
	printf("haptic-s: Android's click is in PATTERN1: 8 samples at %u us (%u ms), up to %u mV\n", CLICK_PERIOD_US, CLICK_US / 1000,
	    click_mv);
	return true;
}

/* the click played at `amplitude' of its VMAX (Android: magnitude * wf-vmax-mv / 0x7fff) */
static bool
click_start(uint8_t amplitude)
{
	uint8_t clear = 0x07;
	uint32_t mv = click_mv * amplitude / 255 / 50 * 50;

	mv = mv < 1000 ? 1000 : mv;
	if (!click_load() || !set_vmax(mv) || !hap_put_n(&cfg, CFG_FAULT_CLR, &clear, 1) || !hap_put_bits(&cfg, CFG_VSET_CFG, 0x03, 0) ||
	    !hap_put(&cfg, CFG_SPMI_PLAY, SPMI_PLAY_EN | SRC_PATTERN1)) {
		return false;
	}
	playing = true;
	return boost(true);
}

static bool
click_once(uint8_t amplitude, unsigned n)
{
	uint64_t began;

	if (!healthy("before the click") || !click_start(amplitude)) {
		return false;
	}
	began = now_us();
	sleep_ms(CLICK_US / 1000 + 1);
	if (!play_stop_from(SRC_PATTERN1) || !set_vmax(constant_mv)) {
		return false;
	}
	printf("haptic-s: click %u at VMAX %u mV: stopped after %llu ms\n", n, click_mv * amplitude / 255 / 50 * 50,
	    (now_us() - began) / 1000);
	return healthy("after the click");
}

/* what the module drives from, by its status selector (HAP_DRV_STS: [2:0] of the second byte, 1 direct play) */
static void
show_drive(const char *when)
{
	uint8_t xt = 0, sel = 5, v[2] = { 0, 0 }, hp = 0, f = 0;

	if (!hap_put_n(&cfg, CFG_MOD_STATUS_XT, &xt, 1) || !hap_put_n(&cfg, CFG_MOD_STATUS_SEL, &sel, 1)) {
		return;
	}
	(void)hakios_spmi_read(cfg.apid, CFG_STATUS_DATA_MSB, v, 2);
	(void)hap_get(&cfg, CFG_HPWR_INTF, &hp);
	(void)hap_get(&cfg, CFG_FAULT_STATUS, &f);
	printf("haptic-s: %s: drive status %02x %02x (source %u), power interface %u (3 ready), faults %#04x\n", when, v[0], v[1],
	    v[1] & 7, hp & 3, f);
}

static bool
buzz(uint32_t ms, uint8_t amplitude, unsigned n)
{
	uint64_t began;

	printf("haptic-s: buzz %u: direct play at %#04x of VMAX %u mV for %u ms\n", n, amplitude, vmax_now, ms);
	hakios_tl("tl: haptic-s buzz %u\n", n);
	if (!healthy("before playing") || !play_start(amplitude)) {
		return false;
	}
	began = now_us();
	sleep_ms(ms < 20 ? ms : 20);
	show_drive("20 ms in");
	while (now_us() - began < ms * 1000ull && playing) {
		sleep_ms(10);
		if (!healthy("while playing")) {
			return false;
		}
	}
	if (!play_stop()) {
		return false;
	}
	printf("haptic-s: buzz %u: stopped after %llu ms\n", n, (now_us() - began) / 1000);
	return healthy("after playing");
}

/* ---- haptic=4: the motor for iOS --------------------------------------------- */

#define ACTIVE_US               30000           /* a write that was not silence counts for this long */
#define SILENT_BELOW            256             /* of 32768: samples no larger are silence */
#define FOLLOW_US               20000           /* how often the strength follows iOS's */
#define TOLD_EVENTS             24

static volatile uint64_t heard_us, quiet_us, onset_us;
static volatile uint32_t heard_peak;
static uint64_t written_frames;
static unsigned plays, capped;

/* From the audio server's I/O thread: never waits. */
static int
haptic_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t samples[256];
	int error = 0;

	while (uio_resid(uio) >= 2) {
		user_ssize_t bytes = uio_resid(uio);
		uint32_t peak = 0;

		if (bytes > (user_ssize_t)sizeof(samples)) {
			bytes = sizeof(samples);
		}
		bytes &= ~(user_ssize_t)1;
		if ((error = uiomove((caddr_t)samples, (int)bytes, uio)) != 0) {
			break;
		}
		for (unsigned i = 0; i < bytes / 2; i++) {
			uint32_t v = samples[i] < 0 ? (uint32_t)-(int32_t)samples[i] : (uint32_t)samples[i];

			peak = v > peak ? v : peak;
		}
		written_frames += (uint64_t)bytes / 2;
		if (peak > SILENT_BELOW) {
			uint64_t now = now_us();

			if (heard_us == 0 || quiet_us > heard_us || now - heard_us >= ACTIVE_US) {
				onset_us = now;
				heard_peak = 0;
			}
			heard_us = now;
			if (peak > heard_peak) {
				heard_peak = peak;
			}
		} else {
			quiet_us = now_us();
		}
	}
	return error;
}

static int
haptic_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static const struct cdevsw haptic_cdevsw = {
	.d_open = haptic_open, .d_close = haptic_open, .d_read = eno_rdwrt, .d_write = haptic_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* Android's full level from a third of full scale up, down to five eighths of it for the softest (as on redwood) */
static uint8_t
amplitude_for(uint32_t peak, uint8_t top)
{
	uint32_t low = top * 5u / 8, third = 32767 / 3;

	return (uint8_t)(peak >= third ? top : low + (top - low) * peak / third);
}

static void
serve(uint8_t top)
{
	enum { IDLE, CLICK, AFTER, PLAY, REST } state = IDLE;
	uint64_t since = 0, rest_until = 0, followed = 0, last_look = 0, clicked = 0;
	uint8_t now_amp = 0;
	int major = cdevsw_add(-1, &haptic_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-haptic") == NULL) {
		printf("haptic-s: /dev/hakios-haptic cannot be made\n");
		hakios_tl("tl: haptic-s no /dev/hakios-haptic\n");
		return;
	}
	printf("haptic-s: THE MOTOR PLAYS WHAT IOS PLAYS ON ITS ACTUATOR (/dev/hakios-haptic) from here on, until the run ends\n");
	hakios_tl("tl: haptic-s serving iOS\n");
	while (!broken) {
		uint64_t now = now_us();
		bool active = heard_us != 0 && now - heard_us < ACTIVE_US;
		uint32_t peak = heard_peak;
		uint8_t amp = amplitude_for(peak, top);

		switch (state) {
		case IDLE:
			if (!active || onset_us == clicked) {
				break;
			}
			/* iOS's waveform begins: Android's click for its strength, else direct play */
			clicked = onset_us;
			plays++;
			if (click) {
				if (!click_start(amp ? amp : 1)) {
					break;
				}
				state = CLICK;
				since = now;
				if (plays <= TOLD_EVENTS) {
					printf("haptic-s: play %u: iOS's waveform peaks at %u of 32768: Android's click at %u mV\n", plays, peak,
					    click_mv * amp / 255 / 50 * 50);
					hakios_tl("tl: haptic-s play %u click\n", plays);
				}
			} else {
				if (!play_start(amp ? amp : 1)) {
					break;
				}
				state = PLAY;
				since = followed = now;
				now_amp = amp;
				if (plays <= TOLD_EVENTS) {
					printf("haptic-s: play %u: iOS's waveform peaks at %u of 32768: amplitude %#04x\n", plays, peak, amp);
					hakios_tl("tl: haptic-s play %u direct %#x\n", plays, amp);
				}
			}
			break;
		case CLICK:
			if (now - since >= CLICK_US) {
				if (!play_stop_from(SRC_PATTERN1) || !set_vmax(constant_mv)) {
					break;
				}
				state = AFTER;
			}
			break;
		case AFTER:
			/* a waveform longer than the click goes on as direct play; a new one is clicked again */
			if (!active || onset_us != clicked) {
				state = IDLE;
				if (plays <= TOLD_EVENTS) {
					printf("haptic-s: play %u: a tap (%llu ms)\n", plays, (now - since) / 1000);
				}
			} else if (heard_us - onset_us >= CLICK_US) {
				if (!play_start(amp ? amp : 1)) {
					break;
				}
				state = PLAY;
				followed = now;
				now_amp = amp;
				if (plays <= TOLD_EVENTS) {
					printf("haptic-s: play %u: iOS's waveform goes on: direct play at %#04x after the tap\n", plays, amp);
				}
			}
			break;
		case PLAY:
			if (active && now - followed >= FOLLOW_US) {
				followed = now;
				heard_peak = 0;
				if (peak != 0 && (amp > now_amp + 8 || amp + 8 < now_amp)) {
					if (!hap_put(&ptn, PTN_DIRECT_PLAY, amp)) {
						break;
					}
					now_amp = amp;
				}
			}
			if (!active || now - since > HAPTIC_MAX_MS * 1000ull) {
				bool cut = active;

				if (cut) {
					capped++;
					rest_until = now + HAPTIC_MAX_MS * 1000ull;
				}
				if (play_stop()) {
					state = cut ? REST : IDLE;
					if (plays <= TOLD_EVENTS) {
						printf("haptic-s: play %u: %s after %llu ms\n", plays, cut ? "CUT at the limit" :
						    "iOS stopped, and so does the motor", (now - since) / 1000);
					}
				}
			}
			break;
		case REST:
			if (now >= rest_until) {
				state = IDLE;
			}
			break;
		}
		if ((state == PLAY || state == CLICK) && now - last_look > 50000) {
			last_look = now;
			if (!healthy("while playing")) {
				break;
			}
		}
		sleep_ms(4);
	}
	printf("haptic-s: the motor is given up on (%u plays, %u cut at %u ms)\n", plays, capped, HAPTIC_MAX_MS);
	hakios_tl("tl: haptic-s serving done: %u plays, %u cut\n", plays, capped);
}

/* ---- the run ------------------------------------------------------------------ */

static bool
hap_find(uint16_t ppid, struct hap_block *b, const char *what)
{
	uint32_t owner;

	if (!hakios_spmi_find(ppid, &b->apid)) {
		printf("haptic-s: no APID is %s (PPID %#x)\n", what, ppid);
		hakios_tl("tl: haptic-s no APID for %#x\n", ppid);
		return false;
	}
	owner = hakios_spmi_owner(b->apid);
	printf("haptic-s: %s at APID %u (written by system %u%s)\n", what, b->apid, owner, owner == 0 ? ", ours" : "");
	hakios_tl("tl: haptic-s %s APID %u owner %u\n", what, b->apid, owner);
	return true;
}

static void
haptic_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t mv = ANDROID_VMAX_MV, amp = 255, ms = 200, count = 3;

	printf("haptic-s: shennong, level %u: %s\n", level, level == 1 ? "a look, reading only" : level == 2 ?
	    "Android's configuration written, nothing moves" : level == 3 ? "the motor driven a few times" : "the motor for iOS");
	hakios_tl("tl: haptic-s level %u\n", level);
	if (!hap_find(HAP_CFG_PPID, &cfg, "the haptics' configuration block") ||
	    !hap_find(HAP_PTN_PPID, &ptn, "the haptics' pattern block")) {
		goto out;
	}
	(void)hap_find(HAP_HBST_PPID, &hbst, "the haptics' boost block");
	(void)hap_find(HAP_SDAM_PPID, &sdam, "the haptics' SDAM");
	if (hakios_spmi_owner(cfg.apid) != 0 || hakios_spmi_owner(ptn.apid) != 0) {
		printf("haptic-s: the module's channels are not ours to write through: nothing written\n");
		hakios_tl("tl: haptic-s channels not ours\n");
		goto out;
	}
	if (!look()) {
		goto out;
	}
	ready = true;
	PE_parse_boot_argn("haptic_mv", &mv, sizeof(mv));
	PE_parse_boot_argn("haptic_amp", &amp, sizeof(amp));
	PE_parse_boot_argn("haptic_ms", &ms, sizeof(ms));
	PE_parse_boot_argn("haptic_count", &count, sizeof(count));
	PE_parse_boot_argn("haptic_click", &click, sizeof(click));
	PE_parse_boot_argn("haptic_click_mv", &click_mv, sizeof(click_mv));
	click_mv = click_mv < 1000 ? 1000 : click_mv > ANDROID_EFFECT_VMAX_MV ? ANDROID_EFFECT_VMAX_MV : click_mv;
	mv = mv < 500 ? 500 : mv > ANDROID_EFFECT_VMAX_MV ? ANDROID_EFFECT_VMAX_MV : mv;
	amp = amp < 1 ? 1 : amp > 255 ? 255 : amp;
	ms = ms < 10 ? 10 : ms > HAPTIC_MAX_MS ? HAPTIC_MAX_MS : ms;
	count = count < 1 ? 1 : count > 10 ? 10 : count;
	constant_mv = mv;
	if (!configure(mv)) {
		goto out;
	}
	show_registers();
	if (level == 3) {
		for (unsigned i = 1; i <= count && !broken; i++) {
			if (!buzz(ms, (uint8_t)amp, i)) {
				break;
			}
			if (i < count) {
				sleep_ms(600);
			}
		}
		for (unsigned i = 1; i <= count && click && !broken; i++) {
			sleep_ms(600);
			if (!click_once((uint8_t)amp, i)) {
				break;
			}
		}
		show_registers();
	} else if (level == 4) {
		serve((uint8_t)amp);
	}
out:
	printf("haptic-s: done\n");
	hakios_tl("tl: haptic-s done\n");
	thread_terminate(current_thread());
}

void
hakios_haptic_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("haptic", &enabled, sizeof(enabled)) || enabled == 0) {
		return;
	}
	level = enabled > 4 ? 4 : enabled;
	if (kernel_thread_start(haptic_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/* a test's stand-in for iOS's waveform (hakios.mic.c, mic_tap=1: the microphone hears the motor): as if
 * a write of this loudness (of 32767) had just come, or silence for 0. The service plays it with all
 * its own limits, as it plays iOS's. */
void
hakios_haptic_pretend(uint32_t peak)
{
	uint64_t now = now_us();

	if (peak <= SILENT_BELOW) {
		quiet_us = now;
		return;
	}
	if (heard_us == 0 || quiet_us > heard_us || now - heard_us >= ACTIVE_US) {
		onset_us = now;
		heard_peak = 0;
	}
	heard_us = now;
	if (peak > heard_peak) {
		heard_peak = peak;
	}
}

/* At the run's end and on a panic's way out: the play stopped, if one may be going on. */
void
hakios_haptic_quiesce(void)
{
	if (!ready) {
		return;
	}
	leaving = true;
	if (playing) {
		stop_now();
		hakios_tl("tl: haptic-s at the run's end: the play stopped\n");
	}
	if (level == 4) {
		hakios_tl("tl: haptic-s at the run's end: %u plays (%u cut at %u ms), from %llu frames iOS wrote\n", plays, capped,
		    HAPTIC_MAX_MS, written_frames);
	}
}
