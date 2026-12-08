/*
 * The cameras of the Xiaomi 14 Pro (shennong): the CCI buses (qcom,cci0@ac15000, cci1@ac16000,
 * cci2@ac17000) and their sensors (qcom,cam-sensor0..3, aperture/actuator/eeprom/OIS per sensor),
 * with sensor tables and tuning from the phone's own firmware (fw-camera/, devices/shennong/
 * pull-firmware.sh). This stands in for the reference phone's sensor set (HAKIOS_CAMERA). Only
 * with boot-arg cam=N: 1 = a look (read-only), 2 = probe (power up, chip ID, power down).
 *
 * The four sensors, as Android's device tree has them (devices/shennong/prebuilt/device-tree.dts,
 * decompiled with dtc) and as their module files describe them (fw-camera/
 * com.qti.sensormodule.shennong_*.bin, decoded with tools/camsensor.py into camera-*.tab):
 *
 *   wide  (cam-sensor0): OmniVision OVX9000 (Light Hunter 900, 50 MP), CCI 0 master 1
 *           (GPIO 115 data, 116 clock), slave 0x20, chip ID 0x5650 at 0x300a; reset GPIO 108;
 *           MCLK0 (camcc RCG 0x15000, branch 0x15018) at 19.2 MHz on GPIO 100 (function cam_mclk);
 *           VANA a fixed 2.9 V regulator switched by GPIO 127 (camera_wide_avdd_ldo);
 *           VIO ldob10 at 1.8 V, VDIG ldom2 at 1.2 V, VAF ldom6 at 3.3 V, VCUSTOM1 ldom7 at
 *           3.3 V, BOB2 bobb2 at 3.296 V (all RPMh VRM votes); 3 C-PHY trios into CSIPHY 3.
 *           Second source semco_ovx9000 (same slave and ID): its table is tried when the sunny
 *           one does not match.
 *   ultra (cam-sensor2): Samsung S5KJN1 (50 MP), CCI 0 master 0 (GPIO 113/114), slave 0x7a,
 *           chip ID 0x38e1 at 0x0000; reset GPIO 109; MCLK1 (RCG 0x1501c, branch 0x15034) on
 *           GPIO 101; VANA fixed 2.8 V by GPIO 126; VIO ldob10 1.8 V, VDIG ldoe1 1.056 V,
 *           VAF ldom4 2.8 V, BOB2 3.296 V; 4 D-PHY lanes into CSIPHY 1.
 *   tele  (cam-sensor3): Samsung S5KJN1 (50 MP, with OIS), CCI 1 master 0 (GPIO 117/118),
 *           slave 0x5a, chip ID 0x38e1 at 0x0000; reset GPIO 110; MCLK3 (RCG 0x15054,
 *           branch 0x1506c) on GPIO 103; VANA fixed 2.8 V by GPIO 125; VIO ldob10 1.8 V,
 *           VDIG ldoc2 1.056 V, VAF ldob9 3.104 V, BOB2 3.296 V; 4 D-PHY lanes into CSIPHY 0.
 *   front (cam-sensor1): OmniVision OV32B40 (32 MP), on GENI I2C qupv3_se9 (GPIO 4/5, NOT a CCI;
 *           reg 0x10), slave 0x20, chip ID 0x3242 at 0x300b; reset GPIO 7; MCLK4
 *           (camcc RCG 0x15070, branch 0x15088, always-on) on GPIO 104 (function cam_aon_mclk4);
 *           VANA ldom3 2.8 V, VIO ldom5 1.8 V, VDIG ldom1 1.104 V, BOB2 3.296 V.
 *
 * Rails are RPMh VRM votes (like the touch screen's I/O supply) or GPIO-switched fixed
 * regulators; MCLK comes from camcc's RCGs straight off the crystal (19.2 MHz, no PLL), behind
 * titan_top_gdsc (camcc 0x132bc); the CCI pins are driven by hand for the ID read (like the
 * reference driver) and never clock the CCI hardware. Nothing here is done unless a boot-arg
 * asks for it: cam=1 reads only (pins, tables), cam=2 powers the sensor as the module file's
 * power sequence says, reads its chip ID and powers it down again. Boot-arg cam_sensor=
 * wide|tele|ultra|front picks the sensor (default: the wide one).
 *
 *   cam=3   the camera's blocks (CPAS, CSID-lite 0, IFE-lite 0, TPG 0) up to their clocks at
 *           19.2 MHz, their versions read (a look; needs cam_cn0=1 for the registers to answer)
 *   cam=4   TPG 0's colour bars through CSID-lite 0's RDI 0 and IFE-lite 0 into memory, through a
 *           context of ours in the SMMU; the loader hands the memory to the host (xl camera)
 *   cam=5   the sensor's own frames that way: camcc's PLL0 and the blocks' clocks at their
 *           Android rates, the sensor's CSIPHY (3 C-PHY trios for the wide, 4 D-PHY lanes for the
 *           ultra-wide and the tele), the sensor initialised by its module file's tables, streaming
 *           into CSID (cam_full=1, the default: CSID 0 and IFE 0, as the reference found the lite
 *           path overflowing; cam_full=0: CSID-lite 0 and IFE-lite 0), RDI 0, memory. Boot-args:
 *           cam_mode (the mode), cam_vts (frame length in lines), cam_exp (exposure, lines),
 *           cam_gain (0x3508), cam_mhz (400 or 480: CSID, IFE-lite, CPHY RX), cam_mipi_div (the
 *           sensor's MIPI rate over its PLL's 3.4992 Gsps), cam_settle (the PHY's settle count),
 *           cam_full, cam_cn0 (the camera's bus vote).
 *           The reference's cam=5 also serves iOS through a device node; only the frame production
 *           (one sweep for the host) is ported here.
 *
 * Limits, whatever asks: only the voltages named above are voted (the device tree's and the
 * module files'); only the registers named above are written (camcc's MCLK RCGs/branches and
 * titan_top, each read back); an unacknowledged byte, a vote RPMh does not take, and everything
 * is switched off again in the power-down's order. At the run's end whatever was switched on is
 * switched off. The sensors' bayer orders are the vendors' convention (OmniVision BGGR, Samsung
 * GRBG): the first picture on hardware decides (red and blue come out swapped if wrong).
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/locks.h>
#include <vm/vm_kern.h>
#include <vm/memory_types.h>

/* Ported from nokichh's shennong_camera.c (the Xiaomi 14 Pro's camera driver): its cam=3/4/5
 * frame production path -- the camera's blocks (CPAS, CSID, IFE, TPG), their clocks (camcc's
 * PLL0 and the Android rates), the sensor's CSIPHY, the frames' memory behind the SMMU. Its
 * line numbers are cited in the comments of each part. Its cam=5 serves iOS through a device
 * node; here only the production of the frames (one sweep for the host, as its cam_once=1) is
 * ported. */

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern kern_return_t thread_terminate(thread_t thread);
extern lck_mtx_t hakios_rsc_lock;
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk);
extern uint64_t loader_recording[3];   /* { physical address, bytes, kernel address }: the loader hands it to the host (xl camera) */
extern uint64_t kvtophys(vm_offset_t va);
extern lck_mtx_t hakios_smmu_lock;

static uint32_t step;                   /* the step being performed */
static uint32_t level;                  /* boot-arg cam= */
static bool broken;                     /* a fault: nothing more is written in this run */
static bool quiet;

static void
announce(const char *what)
{
	printf("camera-s: step %u: %s\n", step, what);
	hakios_tl("tl: camera-s step %u: %s\n", step, what);
}

static void
give_up(const char *why)
{
	if (!broken) {
		broken = true;
		printf("camera-s: FAILED: %s: nothing more is written in this run\n", why);
		hakios_tl("tl: camera-s FAILED: %s\n", why);
	}
}

/* ---- blocks, get/put -------------------------------------------------------------------------- */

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
	}
}

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	need(b);
	if (!quiet) {
		printf("camera-s: %u: read %s %s at %#x\n", step, b->name, name, b->phys + offset);
	}
	value = *(volatile uint32_t *)(b->base + offset);
	if (!quiet) {
		printf("camera-s: %u: %s %s (%#x) = %#x\n", step, b->name, name, b->phys + offset, value);
	}
	return value;
}

/* A register written and read back where it keeps what it is given. */
static bool
put(struct block *b, const char *name, uint32_t offset, uint32_t value, uint32_t check_mask)
{
	need(b);
	if (!quiet) {
		printf("camera-s: %u: %s %s at %#x <- %#x\n", step, b->name, name, b->phys + offset, value);
	}
	*(volatile uint32_t *)(b->base + offset) = value;
	if (((*(volatile uint32_t *)(b->base + offset)) & check_mask) != (value & check_mask)) {
		printf("camera-s: %u: %s %#x <- %#x, but it reads %#x\n", step, name, offset, value,
		    *(volatile uint32_t *)(b->base + offset));
		give_up("a register that did not read back");
		return false;
	}
	return true;
}

static bool
wait_bits(struct block *b, uint32_t offset, uint32_t mask, uint32_t want, uint32_t us)
{
	uint32_t waited;

	need(b);
	for (waited = 0; waited <= us; waited += 10) {
		if ((*(volatile uint32_t *)(b->base + offset) & mask) == want) {
			return true;
		}
		delay_for_interval(10, NSEC_PER_USEC);
	}
	return false;
}

/* a busy wait of `us' microseconds (nokichh's spin_us, shennong_camera.c:139-148): the PHY's
 * programming writes are microseconds apart, where sleeping is too coarse */
static void
spin_us(uint32_t us)
{
	uint64_t until;

	nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &until);
	until += mach_absolute_time();
	while (mach_absolute_time() < until) {
	}
}

/* ---- pins (TLMM, pinctrl@f000000) ------------------------------------------------------------- */
/* Per-pin 4KB maps (like the touch screen driver): GPIO n's CFG at PIN_PAGE(n). */

#define TLMM_PHYS               0x0f100000UL
#define TLMM_GPIO_STRIDE        0x1000UL
#define PIN_PAGE(n)             (TLMM_PHYS + TLMM_GPIO_STRIDE * (n))

static vm_offset_t pin_map[165];

static vm_offset_t
pin_base(unsigned pin)
{
	if (pin >= sizeof(pin_map) / sizeof(pin_map[0])) {
		return 0;
	}
	if (pin_map[pin] == 0) {
		pin_map[pin] = ml_io_map(PIN_PAGE(pin), 0x1000);
	}
	return pin_map[pin];
}

#define GPIO_CFG(pin)           (pin_base(pin) + 0)     /* [1:0] pull, [5:2] function, [8:6] drive, [9] output */
#define GPIO_IO(pin)            (pin_base(pin) + 4)     /* bit 0 in, bit 1 out */
#define CFG_PULL_NONE           0
#define CFG_PULL_UP             3
#define CFG_OUTPUT              (1u << 9)
#define CFG_FUNCTION(f)         ((uint32_t)(f) << 2)
#define CFG_DRIVE_MA(ma)        ((uint32_t)((ma) / 2 - 1) << 6)
#define FUNC_GPIO               0
#define FUNC_CAM_MCLK           1       /* cam_mclk and cam_aon_mclk4 (pinctrl-sm8650.c) */

static uint32_t
pin_rd_cfg(unsigned pin)
{
	return *(volatile uint32_t *)GPIO_CFG(pin);
}

static uint32_t
pin_rd_io(unsigned pin)
{
	return *(volatile uint32_t *)GPIO_IO(pin);
}

static void
show_pin(unsigned pin, const char *what)
{
	printf("camera-s: gpio%u (%s): function %u, pull %u, %u mA, %s, reads %u\n", pin, what,
	    (pin_rd_cfg(pin) >> 2) & 15, pin_rd_cfg(pin) & 3, (((pin_rd_cfg(pin) >> 6) & 7) + 1) * 2,
	    (pin_rd_cfg(pin) & CFG_OUTPUT) ? (pin_rd_io(pin) & 2 ? "drives high" : "drives low") : "input",
	    pin_rd_io(pin) & 1);
}

/* ---- the sensors --------------------------------------------------------------------------------
 * Kinds of rail: an RPMh VRM regulator (voted by resource name), or a GPIO-switched fixed one.
 * The voltages are the device tree's (the cam-sensor nodes' rgltr-min/max-voltage); BOB2's 3296 mV
 * is the module files' (the power sequences' kind 14).
 */

enum { SUPPLY_NONE, SUPPLY_VRM, SUPPLY_GPIO };
struct supply {
	uint8_t kind;
	const char *vrm;        /* SUPPLY_VRM: RPMh resource name ("ldob10") */
	uint16_t mv;            /* ... at this set point (mV) */
	uint16_t gpio;          /* SUPPLY_GPIO: the pin, active high */
};

struct sensor_hw {
	const char *name;       /* cam_sensor= names match on a prefix ("wide" matches "wide ...") */
	const char *tab;        /* in fw/ (tools/camsensor.py); the wide one falls back to tab2 */
	const char *tab2;
	uint32_t cci;           /* which CCI (0/1; ~0u: GENI I2C, not a CCI) */
	unsigned sda, scl;      /* the serial pins, taken by hand */
	unsigned reset;         /* reset GPIO, high = running */
	unsigned mclk;          /* which MCLK (0/1/3/4): RCG 0x15000+0x1c*mclk, branch +0x18 ... */
	unsigned mclk_pin;      /* ... on this pin (function 1) */
	bool mclk_aon;          /* already on is fine (the front camera's always-on MCLK4) */
	struct supply vana, vdig, vio, vaf, vcustom;
	unsigned csiphy;        /* for the frames' header (cam=4 comes later) */
	uint8_t regs;           /* REGS_SMIA or REGS_OV16 (exposure registers for cam=4) */
	uint8_t bayer;          /* the picture's order (camraw.py's codes: 1 GRBG, 3 BGGR) */
	uint8_t slave, id_bytes;/* from the module files (checked against the tables) */
	uint16_t id_address, id;
};

enum {
	REGS_SMIA,              /* SMIA: frame length 0x0340, coarse integration 0x0202, analog gain 0x0204, hold 0x0104 */
	REGS_OV16,              /* OmniVision, 16-bit addresses: exposure 0x3500.., gain 0x3508, VTS 0x380e, hold 0x3208 */
};

static const struct sensor_hw sensors[] = {
	{
		.name = "wide (OVX9000)", .tab = "camera-sunny_ovx9000_wide.tab",
		.tab2 = "camera-semco_ovx9000_wide_ii.tab",
		.cci = 0, .sda = 115, .scl = 116, .reset = 108,
		.mclk = 0, .mclk_pin = 100, .mclk_aon = false,
		.vana = { SUPPLY_GPIO, NULL, 2900, 127 }, .vdig = { SUPPLY_VRM, "ldom2", 1200, 0 },
		.vio = { SUPPLY_VRM, "ldob10", 1800, 0 }, .vaf = { SUPPLY_VRM, "ldom6", 3300, 0 },
		.vcustom = { SUPPLY_VRM, "ldom7", 3300, 0 },
		.csiphy = 3, .regs = REGS_OV16, .bayer = 3, .slave = 0x20, .id_bytes = 2,
		.id_address = 0x300a, .id = 0x5650,
	},
	{
		.name = "ultra-wide (S5KJN1)", .tab = "camera-ofilm_s5kjn1_ultra.tab", .tab2 = NULL,
		.cci = 0, .sda = 113, .scl = 114, .reset = 109,
		.mclk = 1, .mclk_pin = 101, .mclk_aon = false,
		.vana = { SUPPLY_GPIO, NULL, 2800, 126 }, .vdig = { SUPPLY_VRM, "ldoe1", 1056, 0 },
		.vio = { SUPPLY_VRM, "ldob10", 1800, 0 }, .vaf = { SUPPLY_VRM, "ldom4", 2800, 0 },
		.vcustom = { SUPPLY_NONE, NULL, 0, 0 },
		.csiphy = 1, .regs = REGS_SMIA, .bayer = 1, .slave = 0x7a, .id_bytes = 2,
		.id_address = 0x0000, .id = 0x38e1,
	},
	{
		.name = "tele (S5KJN1)", .tab = "camera-ofilm_s5kjn1_tele.tab", .tab2 = NULL,
		.cci = 1, .sda = 117, .scl = 118, .reset = 110,
		.mclk = 3, .mclk_pin = 103, .mclk_aon = false,
		.vana = { SUPPLY_GPIO, NULL, 2800, 125 }, .vdig = { SUPPLY_VRM, "ldoc2", 1056, 0 },
		.vio = { SUPPLY_VRM, "ldob10", 1800, 0 }, .vaf = { SUPPLY_VRM, "ldob9", 3104, 0 },
		.vcustom = { SUPPLY_NONE, NULL, 0, 0 },
		.csiphy = 0, .regs = REGS_SMIA, .bayer = 1, .slave = 0x5a, .id_bytes = 2,
		.id_address = 0x0000, .id = 0x38e1,
	},
	{
		.name = "front (OV32B40)", .tab = "camera-sunny_ov32b40_front.tab", .tab2 = NULL,
		.cci = ~0u, .sda = 4, .scl = 5, .reset = 7,
		.mclk = 4, .mclk_pin = 104, .mclk_aon = true,
		.vana = { SUPPLY_VRM, "ldom3", 2800, 0 }, .vdig = { SUPPLY_VRM, "ldom1", 1104, 0 },
		.vio = { SUPPLY_VRM, "ldom5", 1800, 0 }, .vaf = { SUPPLY_NONE, NULL, 0, 0 },
		.vcustom = { SUPPLY_NONE, NULL, 0, 0 },
		.csiphy = 4, .regs = REGS_OV16, .bayer = 3, .slave = 0x20, .id_bytes = 2,
		.id_address = 0x300b, .id = 0x3242,
	},
};

static const struct sensor_hw *hw = &sensors[0];

/* ---- I2C by hand -------------------------------------------------------------------------------- */

struct bus {
	unsigned sda, scl;
	uint32_t cfg[2], io[2];  /* the pins as they were found, while taken */
};
static struct bus cci_bus;              /* the sensor's (from hw) */

/* a busy wait of `ns' nanoseconds (the reference's spin_ns: sleeping is too coarse for
 * the I2C's microseconds-apart writes) */
static void
spin_ns(uint32_t ns)
{
	uint64_t until;

	nanoseconds_to_absolutetime(ns, &until);
	until += mach_absolute_time();
	while (mach_absolute_time() < until) {
	}
}

/* Half a clock: 400 kHz, the reference's i2c_half_ns (0630; 100 kHz before: 0.9 s of the
 * wide's 1484 writes at each start). Android's CCI has the wide's bus in its "custom"
 * mode and two others' in fast mode plus. */
static uint32_t i2c_half_ns = 1250;

static void
half_bit(void)
{
	spin_ns(i2c_half_ns);
}

static void
line(unsigned pin, bool high)
{
	*(volatile uint32_t *)GPIO_IO(pin) = 0;
	*(volatile uint32_t *)GPIO_CFG(pin) = CFG_PULL_UP | (high ? 0 : CFG_OUTPUT);
}

static bool
level_of(unsigned pin)
{
	return pin_rd_io(pin) & 1;
}

static void
i2c_start(struct bus *b)
{
	line(b->sda, true);
	line(b->scl, true);
	half_bit();
	line(b->sda, false);
	half_bit();
	line(b->scl, false);
	half_bit();
}

static void
i2c_stop(struct bus *b)
{
	line(b->sda, false);
	half_bit();
	line(b->scl, true);
	half_bit();
	line(b->sda, true);
	half_bit();
}

static bool
i2c_bit(struct bus *b, bool out)
{
	bool in;

	line(b->sda, out);
	half_bit();
	line(b->scl, true);
	for (unsigned stretched = 0; !level_of(b->scl) && stretched < 100; stretched++) {
		half_bit();
	}
	half_bit();
	in = level_of(b->sda);
	line(b->scl, false);
	return in;
}

static bool
i2c_write(struct bus *b, uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		i2c_bit(b, (byte >> bit) & 1);
	}
	return !i2c_bit(b, true);
}

static uint8_t
i2c_read(struct bus *b, bool more)
{
	uint8_t byte = 0;

	for (int bit = 7; bit >= 0; bit--) {
		byte = (uint8_t)(byte << 1 | i2c_bit(b, true));
	}
	i2c_bit(b, !more);
	return byte;
}

static void
bus_give_back(struct bus *b)
{
	*(volatile uint32_t *)GPIO_IO(b->sda) = b->io[0] & 2;
	*(volatile uint32_t *)GPIO_IO(b->scl) = b->io[1] & 2;
	*(volatile uint32_t *)GPIO_CFG(b->sda) = b->cfg[0];
	*(volatile uint32_t *)GPIO_CFG(b->scl) = b->cfg[1];
}

static bool
bus_take(struct bus *b)
{
	b->cfg[0] = pin_rd_cfg(b->sda);
	b->cfg[1] = pin_rd_cfg(b->scl);
	b->io[0] = pin_rd_io(b->sda);
	b->io[1] = pin_rd_io(b->scl);
	line(b->sda, true);
	line(b->scl, true);
	half_bit();
	if (level_of(b->sda) && level_of(b->scl)) {
		return true;
	}
	bus_give_back(b);
	printf("camera-s: the bus (gpio%u/gpio%u) is not at rest: not touched\n", b->sda, b->scl);
	return false;
}

/*
 * A transaction: `out' (the register's address, and for a write the data) written, then for a read
 * `in_count' bytes read after a repeated start. False if anybody did not acknowledge.
 */
static bool
i2c_transfer(struct bus *b, uint8_t address, const uint8_t *out, unsigned out_count, uint8_t *in, unsigned in_count)
{
	bool answered;

	if (!bus_take(b)) {
		return false;
	}
	i2c_start(b);
	answered = i2c_write(b, (uint8_t)(address << 1));
	for (unsigned i = 0; answered && i < out_count; i++) {
		answered = i2c_write(b, out[i]);
	}
	if (answered && in_count != 0) {
		i2c_start(b);
		answered = i2c_write(b, (uint8_t)(address << 1 | 1));
		for (unsigned i = 0; answered && i < in_count; i++) {
			in[i] = i2c_read(b, i + 1 < in_count);
		}
	}
	i2c_stop(b);
	bus_give_back(b);
	return answered;
}

/* ---- RPMh (rails) ---------------------------------------------------------------------------------
 * Like the touch screen driver: resource addresses from the command DB, votes through a free TCS
 * of DRV 2 (RSC v3 layout). A VRM regulator takes voltage (mV), mode (7: HPM for an LDO) and
 * enable; enable 0 alone switches it off again.
 */

#define CMD_DB_PHYS             0x81c60000UL
#define CMD_DB_SIZE             0x20000UL
#define RSC_PHYS                0x17a20000UL
#define RSC_SIZE                0x10000UL
#define RSC_TCS_BASE            0xd00
#define RSC_TCS_STRIDE          0x2a0
#define RSC_TCS_COUNT           3
#define TCS_MSGID               0x20    /* v3 layout: msgid, control, status, enable, ... */
#define TCS_CONTROL             0x24
#define TCS_STATUS              0x28
#define TCS_ENABLE              0x2c
#define TCS_WAIT                0x20    /* (the synaptics driver's v3 offsets) */
#define TCS_CONTROL_ENABLE      (1u << 16)
#define TCS_CONTROL_TRIGGER     (1u << 24)
#define TCS_CMD_MSGID(c)        (0x34 + 24 * (c))
#define TCS_CMD_ADDR(c)         (0x38 + 24 * (c))
#define TCS_CMD_DATA(c)         (0x3c + 24 * (c))
#define TCS_CMD_STATUS(c)       (0x40 + 24 * (c))
#define MSGID_WRITE             0x10008
#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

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

static vm_offset_t cmd_db, rsc;

static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db;
	char id[8] = { 0 };

	if (cmd_db == 0) {
		cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	}
	db = (const struct cmd_db_header *)cmd_db;
	if (!(db->magic[0] == 0xdb && db->magic[1] == 0x30 && db->magic[2] == 0x03 && db->magic[3] == 0x0c)) {
		return 0;
	}
	/* cmd-db ids are 8 raw bytes (an 8-char name has no NUL): copy up to
	 * 8 chars, strlcpy would cut "mmcx.lvl" to 7. id is zero-filled. */
	{
		size_t n = strnlen(name, sizeof(id));

		memcpy(id, name, n);
	}
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry;

		if (slave->id == 0 || slave->header_offset >= CMD_DB_SIZE - 0x1000 || slave->count > 512) {
			continue;
		}
		entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);
		for (unsigned i = 0; i < slave->count; i++) {
			if (memcmp(entry[i].id, id, sizeof(id)) == 0) {
				return entry[i].address;
			}
		}
	}
	return 0;
}

/* Up to three writes to RPMh's resources through a free TCS, waited for. */
static bool
rpmh_write(unsigned n, const uint32_t *addresses, const uint32_t *values, bool force)
{
	int chosen = -1;
	bool done = false;

	if (rsc == 0) {
		rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
	}
	if (broken && !force) {
		give_up("a vote after a fault");
		return false;
	}
	lck_mtx_lock(&hakios_rsc_lock);
	/* TCS 0 first would overwrite the slot the boot loader's standing votes sit in
	 * (hakios.adsp.c's rpmh_tcs_pick and hakios.adreno750.c's call it somebody else's):
	 * the last resort, 1 and 2 first. */
	static const unsigned order[RSC_TCS_COUNT] = { 1, 2, 0 };

	for (unsigned k = 0; k < RSC_TCS_COUNT; k++) {
		unsigned t = order[k];
		uint32_t b = RSC_TCS_BASE + t * RSC_TCS_STRIDE;
		uint32_t st = *(volatile uint32_t *)(rsc + b + TCS_STATUS);
		uint32_t ctl = *(volatile uint32_t *)(rsc + b + TCS_CONTROL);
		uint32_t en = *(volatile uint32_t *)(rsc + b + TCS_ENABLE);

		if (chosen < 0 && st != 0 && st != 0xffffffffu && ctl == 0 && en == 0) {
			chosen = (int)t;
		}
	}
	if (chosen < 0) {
		lck_mtx_unlock(&hakios_rsc_lock);
		printf("camera-s: no free TCS: not voted\n");
		give_up("RPMh without a free TCS");
		return false;
	}
	{
		uint32_t tb = RSC_TCS_BASE + (uint32_t)chosen * RSC_TCS_STRIDE;

		for (unsigned i = 0; i < n; i++) {
			*(volatile uint32_t *)(rsc + tb + TCS_CMD_MSGID(i)) = MSGID_WRITE | 0x100;
			*(volatile uint32_t *)(rsc + tb + TCS_CMD_ADDR(i)) = addresses[i];
			*(volatile uint32_t *)(rsc + tb + TCS_CMD_DATA(i)) = values[i];
		}
		*(volatile uint32_t *)(rsc + tb + TCS_WAIT) = (1u << n) - 1;
		*(volatile uint32_t *)(rsc + tb + TCS_ENABLE) = (1u << n) - 1;
		*(volatile uint32_t *)(rsc + tb + TCS_CONTROL) = 0;
		*(volatile uint32_t *)(rsc + tb + TCS_CONTROL) = TCS_CONTROL_ENABLE;
		*(volatile uint32_t *)(rsc + tb + TCS_CONTROL) = TCS_CONTROL_ENABLE | TCS_CONTROL_TRIGGER;
		for (int i = 0; i < 1000; i++) {
			bool all = true;

			for (unsigned c = 0; c < n; c++) {
				uint32_t cs = *(volatile uint32_t *)(rsc + tb + TCS_CMD_STATUS(c));

				all &= cs != 0xffffffffu && (cs & 0x10100u) == 0x10100u;
			}
			if (all && *(volatile uint32_t *)(rsc + tb + TCS_STATUS) != 0) {
				done = true;
				break;
			}
			delay_for_interval(100, NSEC_PER_USEC);
		}
		*(volatile uint32_t *)(rsc + tb + TCS_CONTROL) = TCS_CONTROL_ENABLE;
		*(volatile uint32_t *)(rsc + tb + TCS_CONTROL) = 0;
		*(volatile uint32_t *)(rsc + tb + TCS_ENABLE) = 0;
		*(volatile uint32_t *)(rsc + tb + TCS_WAIT) = 0;
	}
	lck_mtx_unlock(&hakios_rsc_lock);
	if (!done) {
		printf("camera-s: RPMh did not take the vote\n");
		give_up("RPMh did not take a vote");
	}
	return done;
}

/* A VRM regulator on at `mv' (mV) in HPM, or off (`on' false: enable 0 alone). */
static uint32_t vrm_on_addr[8];
static unsigned vrm_on_n;

static bool
vrm_vote(const char *resource, uint32_t mv, bool on, bool force)
{
	uint32_t base = rpmh_address(resource);
	uint32_t addresses[3], values[3];

	if (base == 0) {
		printf("camera-s: RPMh has no regulator \"%s\"\n", resource);
		give_up("a rail RPMh does not know");
		return false;
	}
	if (on) {
		addresses[0] = base + VRM_VOLTAGE;
		values[0] = mv;
		addresses[1] = base + VRM_MODE;
		values[1] = VRM_MODE_LDO_HPM;
		addresses[2] = base + VRM_ENABLE;
		values[2] = 1;
		if (!rpmh_write(3, addresses, values, force)) {
			return false;
		}
		if (vrm_on_n < sizeof(vrm_on_addr) / sizeof(vrm_on_addr[0])) {
			vrm_on_addr[vrm_on_n++] = base;
		}
		printf("camera-s: RPMh: %s at %u mV, on\n", resource, mv);
	} else {
		addresses[0] = base + VRM_ENABLE;
		values[0] = 0;
		if (!rpmh_write(1, addresses, values, force)) {
			return false;
		}
		printf("camera-s: RPMh: %s off\n", resource);
	}
	return true;
}

/* ---- camcc: titan_top and the sensor's MCLK ---------------------------------------------------------
 * SM8650 camcc (clock-controller@ade0000, qcom,pineapple-camcc-v2; drivers/clk/qcom/
 * camcc-sm8650.c): cam_cc_mclkN_clk_src at 0x15000 + 0x1c*N (CFG +4, CBCR +0x18),
 * cam_cc_titan_top_gdsc at 0x132bc. MCLK at 19.2 MHz is the crystal itself (source 0), divider 1.
 */

static struct block camcc = { "camcc", 0x0ade0000, 0x20000 };

static void blocks_down(void);
static uint8_t sensor_address(void);

/* GCC's camera clocks (gcc_camera base 0x26000): the AHB (GCC_CAMERA_AHB_CLK, CBCR 0x26004, a
 * critical CBCR in gcc-sm8650: no branch, no PLL parent) and the XO (GCC_CAMERA_XO_CLK,
 * 0x26028), then camcc's always-on clocks (cam_cc_sm8650_critical_cbcrs: the GDSC's own clock,
 * its sleep clock, the DRV's XO and AHB). The GDSC's state machine runs on them, so they are
 * enabled before its collapse is cleared (the reference driver's titan_up does the same). The
 * camera's HF and SF AXI clocks are enabled with the blocks' clocks (the SF one, 0x2601c, is
 * the camera NoC's NRT path to memory: without it the CDM/IPE reads answer DISC). */
#define GCC_CAM_AHB_CBCR        0x26004
#define GCC_CAM_XO_CBCR         0x26028
static const uint32_t camcc_always_on[] = { 0x132ec, 0x13308, 0x13314, 0x13318 };
static struct block gcc = { "gcc", 0x00100000, 0x80000 };
#define MCLK_CMD(n)             (0x15000 + 0x1c * (n))
#define MCLK_CFG(n)             (0x15000 + 0x1c * (n) + 4)
#define MCLK_CBCR(n)            (0x15000 + 0x1c * (n) + 0x18)
#define TITAN_TOP_GDSCR         0x132bc
/* The titan_top GDSC (cam_cc_titan_top_gdsc): SW_COLLAPSE (GDSCR bit 0) clear powers it,
 * bit 31 says it is on. The reference driver's titan_up() -- known good on this silicon --
 * enables the clocks above and clears the collapse, then waits for bit 31 (10 ms); nothing
 * else: no wait values, no retain bit, no SW_OVERRIDE/HW_CTRL mode bits, no CFG polling. */
#define GDSC_COLLAPSE           1u      /* GDSCR bit 0, SW_COLLAPSE (Linux gdsc.c): 1 off, 0 on -- no enable bit */
#define GDSC_PWR_ON             (1u << 31)      /* GDSCR bit 31: the vendor driver's and the GPU driver's "on" */
#define CMD_UPDATE              1u
#define CBCR_ENABLE             1u
#define CBCR_HW_CTL             (1u << 1)      /* clk-branch.h: the hardware controls this branch */
#define CBCR_OFF                (1u << 31)

static bool gdsc_switched, mclk_switched;
static uint32_t found_mclk_cfg, found_mclk_cbcr, found_mclk_pin;
static bool cn0_vote;                    /* cam_cn0=1 */
static bool sensor_verify = 1;           /* cam_verify=0: no read-back of the sensor's tables */

/* A clock's branch on, the reference driver's branch_on(): enabled, then its CLK_OFF gone --
 * unless the hardware controls it (GCC's camera AHB on SM8650 is exactly this: it runs when
 * its bus is used, and CLK_OFF stays set while it is idle; Linux does not wait on such a
 * branch). False if it does not come on. */
static bool
branch_on_best_effort(struct block *b, const char *name, uint32_t offset)
{
	uint32_t cbcr = get(b, name, offset), after;

	if ((cbcr & CBCR_ENABLE) == 0) {
		*(volatile uint32_t *)(b->base + offset) = cbcr | CBCR_ENABLE;
	}
	if (*(volatile uint32_t *)(b->base + offset) & CBCR_HW_CTL) {
		printf("camera-s: %s: enabled, hardware-gated (%#x): its enable is the hardware's, left to it\n",
		    name, *(volatile uint32_t *)(b->base + offset));
		return true;
	}
	if (!wait_bits(b, offset, CBCR_OFF, 0, 2000)) {
		printf("camera-s: %s does not come on (%#x)\n", name, get(b, name, offset));
		return false;
	}
	after = *(volatile uint32_t *)(b->base + offset);
	printf("camera-s: 2: %s: %#x -> %#x (enable %u, hw %u, clk_off %u)\n", name, cbcr, after,
	    (after & CBCR_ENABLE) != 0, (after & CBCR_HW_CTL) != 0, (after & CBCR_OFF) != 0);
	return true;
}

/*
 * The GDSC's NoC path (DT qcom,gdsc@adf32bc: interconnects = <&mmnoc ...>, "mmnoc"). The
 * reference driver votes BCM CN0 to its largest value and keeps it: without it the camera's
 * registers do not answer. cam_cn0=1 asks for it; it is never withdrawn (the display shares
 * this NoC), as the reference does.
 */
static bool
camera_bus_vote(void)
{
	uint32_t address = rpmh_address("CN0");
	uint32_t value = (1u << 30) | (1u << 29) | (0x3fffu << 14) | 0x3fffu;  /* BCM_VOTE(1,1,max,max) */

	if (address == 0) {
		printf("camera-s: cmd-db has no BCM CN0\n");
		return false;
	}
	if (!rpmh_write(1, &address, &value, false)) {
		return false;
	}
	printf("camera-s: BCM CN0 at %#x voted %#x (the largest), kept\n", address, value);
	return true;
}

/* The reference driver's titan_up(): GCC's camera AHB and XO clocks, camcc's always-on
 * clocks, then the titan_top GDSC's collapse cleared and PWR_ON waited for (10 ms). The
 * rails are not voted here (the reference votes none: the boot loader's standing votes
 * are used as they are), and nothing else is written. */
static bool
gdsc_on(void)
{
	if (!branch_on_best_effort(&gcc, "camera AHB", GCC_CAM_AHB_CBCR) ||
	    !branch_on_best_effort(&gcc, "camera XO", GCC_CAM_XO_CBCR)) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(camcc_always_on) / sizeof(camcc_always_on[0]); i++) {
		char name[32];

		snprintf(name, sizeof(name), "camcc always-on %u", i);
		if (!branch_on_best_effort(&camcc, name, camcc_always_on[i])) {
			return false;
		}
	}
	if (!(get(&camcc, "titan top GDSC", TITAN_TOP_GDSCR) & GDSC_PWR_ON)) {
		if (!put(&camcc, "titan top GDSC", TITAN_TOP_GDSCR,
		    get(&camcc, "titan top GDSC", TITAN_TOP_GDSCR) & ~GDSC_COLLAPSE, GDSC_COLLAPSE)) {
			return false;
		}
		gdsc_switched = true;   /* power_down/gdsc_off switch the domain off again */
		if (!wait_bits(&camcc, TITAN_TOP_GDSCR, GDSC_PWR_ON, GDSC_PWR_ON, 10000)) {
			printf("camera-s: titan top GDSC does not come on (%#x)\n",
			    get(&camcc, "titan top GDSC", TITAN_TOP_GDSCR));
			return false;
		}
	}
	printf("camera-s: GCC's camera clocks and camcc's on; titan top GDSC %#x\n",
	    get(&camcc, "titan top GDSC", TITAN_TOP_GDSCR));
	return true;
}

static void
gdsc_off(void)
{
	if (!gdsc_switched) {
		return;
	}
	*(volatile uint32_t *)(camcc.base + TITAN_TOP_GDSCR) |= GDSC_COLLAPSE;
	gdsc_switched = false;
	printf("camera-s: the titan top power domain off\n");
}

static bool
mclk_on(unsigned n, uint32_t khz)
{
	if (khz != 19200) {
		give_up("an MCLK rate not known here");
		return false;
	}
	found_mclk_cfg = get(&camcc, "MCLK RCG cfg", MCLK_CFG(n));
	found_mclk_cbcr = get(&camcc, "MCLK branch", MCLK_CBCR(n));
	if (found_mclk_cbcr & CBCR_ENABLE) {
		/* somebody else's (the front camera's always-on MCLK4): use as is, leave at the end */
		printf("camera-s: MCLK%u on already: left as it is\n", n);
		return true;
	}
	mclk_switched = true;
	if (!put(&camcc, "MCLK RCG cfg", MCLK_CFG(n), (found_mclk_cfg & ~0x371fu) | 0u << 8 | 0u, 0x371f) ||
	    !put(&camcc, "MCLK RCG cmd", MCLK_CMD(n),
	    get(&camcc, "MCLK RCG cmd", MCLK_CMD(n)) | CMD_UPDATE, 0)) {
		return false;
	}
	if (!wait_bits(&camcc, MCLK_CMD(n), CMD_UPDATE, 0, 500)) {
		printf("camera-s: MCLK%u's RCG does not take its configuration\n", n);
		give_up("an RCG that does not update");
		return false;
	}
	if (!put(&camcc, "MCLK branch", MCLK_CBCR(n), found_mclk_cbcr | CBCR_ENABLE, CBCR_ENABLE)) {
		return false;
	}
	if (!wait_bits(&camcc, MCLK_CBCR(n), CBCR_OFF, 0, 500)) {
		printf("camera-s: MCLK%u's branch does not come on\n", n);
		give_up("a clock that does not come on");
		return false;
	}
	found_mclk_pin = pin_rd_cfg(hw->mclk_pin);
	*(volatile uint32_t *)GPIO_CFG(hw->mclk_pin) = CFG_FUNCTION(FUNC_CAM_MCLK) | CFG_DRIVE_MA(2);
	printf("camera-s: MCLK%u on at 19.2 MHz (gpio%u function cam_mclk)\n", n, hw->mclk_pin);
	return true;
}

static void
mclk_off(unsigned n)
{
	if (!mclk_switched) {
		return;
	}
	*(volatile uint32_t *)GPIO_CFG(hw->mclk_pin) = found_mclk_pin;
	*(volatile uint32_t *)(camcc.base + MCLK_CBCR(n)) &= ~CBCR_ENABLE;
	(void)wait_bits(&camcc, MCLK_CBCR(n), CBCR_OFF, CBCR_OFF, 500);
	*(volatile uint32_t *)(camcc.base + MCLK_CFG(n)) = found_mclk_cfg;
	*(volatile uint32_t *)(camcc.base + MCLK_CMD(n)) |= CMD_UPDATE;
	(void)wait_bits(&camcc, MCLK_CMD(n), CMD_UPDATE, 0, 500);
	mclk_switched = false;
	printf("camera-s: MCLK%u off (RCG back as found)\n", n);
}

/* ---- the camera's blocks: their clocks (cam=3 and up) ----------------------------------------------
 * Ported from nokichh's shennong_camera.c (its cam=3, lines 1037-1235, and its cam=5's fast clocks,
 * 2224-2279): the camera subsystem's blocks on SM8650 (Titan 780, Linux's camss-csid-gen3.c and
 * camss-vfe-gen3.c as nokichh read them): CSIPHY -> CSID-lite 0 -> IFE-lite 0's write master ->
 * the SMMU -> memory, or the test pattern generator (TPG 0) in place of the CSIPHY. First their
 * clocks, every root at the crystal's 19.2 MHz (cam=3: a look), or camcc's PLL0 and the blocks'
 * roots at their Android rates (cam=5). titan_top (gdsc_on(): the reference's titan_up) is what
 * holds the domain up while the blocks run; the camera's bus
 * (BCM CN0, without which the blocks' registers do not answer) is voted only when cam_cn0=1 --
 * nokichh votes it unconditionally (shennong_camera.c:1090-1110), here it stays opt-in as the
 * GDSC fix wants: a vote through our DRV replaces the display's on the same rails. */

#define CPAS_TOP_PHYS           0x0ac13000UL     /* qcom,cam-cpas "cam_cpas_top" (nokichh :1047) */
#define CSID_LITE0_PHYS         0x0accb000UL     /* qcom,csid-lite0 (nokichh :1048) */
#define IFE_LITE0_PHYS          0x0accc000UL     /* qcom,ife-lite0's registers past the CSID's (nokichh :1049) */
#define TPG0_PHYS               0x0acf6000UL     /* qcom,tpg13 (nokichh :1050) */
#define CSID0_PHYS              0x0acb8000UL     /* qcom,csid0 "qcom,csid880" (nokichh :1051) */
#define CSID_TOP_PHYS           0x0acb6000UL     /* "csid_top" (nokichh :1052) */
#define IFE0_PHYS               0x0ac62000UL     /* qcom,ife0 "qcom,vfe880" (nokichh :1053) */
#define GCC_CAM_HF_AXI_CBCR     0x26010          /* hardware-gated (nokichh :1054; gcc + 0x26000) */
/* the SF AXI clock (gcc_camera_sf_axi_clk): the camera NoC's NRT ports to memory -- the CDM's
 * (and later the IPE's/BPS's). Without it the NoC answered the CDM's reads of its commands
 * with DISC: no request reached the SMMU, an invalid command came back (the reference, 0602) */
#define GCC_CAM_SF_AXI_CBCR     0x2601c

/* NOTE: the task's "CSIPHY 0xacs12000" and "IFE 0x9920000" do not exist in the reference; its
 * addresses (Linux's SM8650 device tree) are CSIPHY 0x0ace4000 + 0x2000*n (nokichh :1935; the wide
 * sensor's PHY 3 at 0x0acea000) and IFE 0 0x0ac62000 -- used here. */

static struct block blk_cpas = { "CPAS top", CPAS_TOP_PHYS, 0x1000, 0 };
static struct block blk_csid_lite = { "CSID-lite 0", CSID_LITE0_PHYS, 0x1000, 0 };
static struct block blk_ife_lite = { "IFE-lite 0", IFE_LITE0_PHYS, 0x2000, 0 };
static struct block blk_tpg = { "TPG 0", TPG0_PHYS, 0x1000, 0 };
static struct block blk_csid0 = { "CSID 0", CSID0_PHYS, 0x1000, 0 };
static struct block blk_csid_top = { "CSID top", CSID_TOP_PHYS, 0x1000, 0 };
static struct block blk_ife0 = { "IFE 0", IFE0_PHYS, 0xf000, 0 };

static vm_offset_t cam_cpas, cam_csid, cam_ife, cam_tpg, cam_csid_top, csid0, ife0;

/* camcc's clocks of the blocks (nokichh :1056-1073) */
struct cc_rcg {
	const char *    name;
	uint32_t        rcg;
};
static const struct cc_rcg block_rcgs[] = {
	{ "slow_ahb", 0x10034 }, { "fast_ahb", 0x10018 }, { "camnoc_axi_rt", 0x1325c }, { "ife_lite", 0x13000 },
	{ "ife_lite_csid", 0x13028 }, { "cphy_rx", 0x1104c }, { "csid", 0x13238 },
};
#define CAMCC_CSIPHY_CBCR        csiphy_cbcr[hw->csiphy]        /* the sensor's PHY (nokichh :1939) */
#define CAMCC_CSI3PHYTIMER_CBCR  phytimer_cbcr[hw->csiphy]
struct cc_branch {
	const char *    name;
	uint32_t        cbcr;
};
static const struct cc_branch block_branches[] = {
	{ "core_ahb", 0x132d0 }, { "cpas_ahb", 0x13220 }, { "cpas_fast_ahb", 0x1322c }, { "camnoc_axi_rt", 0x13274 },
	{ "camnoc_dcd_xo", 0x13290 }, { "cpas_ife_lite", 0x13024 }, { "ife_lite", 0x13018 }, { "ife_lite_ahb", 0x13050 },
	{ "ife_lite_csid", 0x13040 }, { "ife_lite_cphy_rx", 0x1304c }, { "csid_csiphy_rx", 0x15100 },
	{ "camnoc_axi_nrt", 0x13284 }, { "qdss_debug_xo", 0x132b8 },
};
#define BLOCK_BRANCHES          (sizeof(block_branches) / sizeof(block_branches[0]))

static bool blocks_up;
static bool block_ours[BLOCK_BRANCHES], hf_axi_ours, sf_axi_ours;

static void capture_down(void);
static void fast_clocks_down(void);
static void csiphy_down(void);

/* an RCG whose source and divider are 0 (the crystal, no divider): update it (nokichh's
 * rcg_at_xo, :1112-1130); one already on another source or divider is left as it is */
static bool
rcg_at_xo(const struct cc_rcg *r)
{
	uint32_t cfg = get(&camcc, r->name, r->rcg + 4);

	printf("camera-s:   %-14s RCG %#07x: cmd %#x cfg %#x", r->name, r->rcg, get(&camcc, r->name, r->rcg), cfg);
	if (cfg & 0x7ff) {
		printf(", left as it is\n");
		return true;
	}
	if (!put(&camcc, r->name, r->rcg, get(&camcc, r->name, r->rcg) | CMD_UPDATE, CMD_UPDATE) ||
	    !wait_bits(&camcc, r->rcg, CMD_UPDATE, 0, 500)) {
		/* a root clock held off by the hardware (fast_ahb reads 0x80000000) must not stop the
		 * rest of the bring-up: say so and go on. */
		printf(", DOES NOT TAKE IT (going on)\n");
	} else {
		printf(", 19.2 MHz\n");
	}
	return true;
	printf(", 19.2 MHz\n");
	return true;
}

/* a branch on: enabled, then its CLK_OFF gone (nokichh's branch_on, :554-575; hardware-gated
 * branches report and are left to the hardware, as on this phone) */
static bool
block_branch_on(unsigned i)
{
	struct block *b = &camcc;
	uint32_t cbcr = get(b, block_branches[i].name, block_branches[i].cbcr);

	if (!(cbcr & CBCR_ENABLE)) {
		/* best effort: some block branches are gated by the hardware and their enable bit
		 * never sticks (the fast_ahb of the CPAS block reads 0x80000000 after 0x80000001 was
		 * written); a clock we cannot turn on must not stop the rest of the bring-up. */
		*(volatile uint32_t *)(b->base + block_branches[i].cbcr) = cbcr | CBCR_ENABLE;
		if (*(volatile uint32_t *)(b->base + block_branches[i].cbcr) & CBCR_ENABLE) {
			block_ours[i] = true;
		} else {
			printf("camera-s:   %-16s enable did not stick (%#x): going on\n", block_branches[i].name,
			    *(volatile uint32_t *)(b->base + block_branches[i].cbcr));
		}
	}
	if (get(b, block_branches[i].name, block_branches[i].cbcr) & CBCR_HW_CTL) {
		printf("camera-s:   %-16s hardware-controlled (%#x): its enable is the hardware's\n", block_branches[i].name,
		    get(b, block_branches[i].name, block_branches[i].cbcr));
		return true;
	}
	if (!wait_bits(b, block_branches[i].cbcr, CBCR_OFF, 0, 500)) {
		printf("camera-s:   %-16s does not come on (%#x): going on\n", block_branches[i].name,
		    get(b, block_branches[i].name, block_branches[i].cbcr));
	}
	printf("camera-s:   %-16s %#07x: %#x\n", block_branches[i].name, block_branches[i].cbcr,
	    get(b, block_branches[i].name, block_branches[i].cbcr));
	return true;
}

/* the same for a branch outside block_branches[] (IFE 0's, CSIPHY's) */
static bool
block_branch_on2(const char *name, uint32_t cbcr)
{
	uint32_t cbcr_now = get(&camcc, name, cbcr);

	if (!(cbcr_now & CBCR_ENABLE)) {
		if (!put(&camcc, name, cbcr, cbcr_now | CBCR_ENABLE, CBCR_ENABLE)) {
			return false;
		}
	}
	if (get(&camcc, name, cbcr) & CBCR_HW_CTL) {
		printf("camera-s:   %-16s hardware-controlled (%#x): its enable is the hardware's\n", name, get(&camcc, name, cbcr));
		return true;
	}
	if (!wait_bits(&camcc, cbcr, CBCR_OFF, 0, 500)) {
		printf("camera-s:   %-16s does not come on (%#x)\n", name, get(&camcc, name, cbcr));
		give_up("a clock of the camera's blocks that does not come on");
		return false;
	}
	printf("camera-s:   %-16s %#07x: %#x\n", name, cbcr, get(&camcc, name, cbcr));
	return true;
}

/* votes (as cam_cn0 asks), the top power domain (gdsc_on: the reference's titan_up), GCC's
 * camera HF and SF AXI clocks, the blocks' roots at 19.2 MHz and their branches; the blocks'
 * register maps made. False: everything taken back (blocks_down()) */
static bool
blocks_clocks_up(void)
{
	announce("the camera's blocks: the top power domain and their clocks at 19.2 MHz");
	if (cn0_vote && !camera_bus_vote()) {
		printf("camera-s: 3: the CN0 vote failed: going on anyway\n");
	}
	if (!gdsc_on()) {
		give_up("the camera's top power domain");
		return false;
	}
	blocks_up = true;
	if (!(get(&gcc, "camera HF AXI", GCC_CAM_HF_AXI_CBCR) & CBCR_ENABLE)) {
		if (!put(&gcc, "camera HF AXI", GCC_CAM_HF_AXI_CBCR,
		    get(&gcc, "camera HF AXI", GCC_CAM_HF_AXI_CBCR) | CBCR_ENABLE, CBCR_ENABLE)) {
			return false;
		}
		hf_axi_ours = true;
	}
	printf("camera-s: GCC's camera HF AXI clock %#x\n", get(&gcc, "camera HF AXI", GCC_CAM_HF_AXI_CBCR));
	if (!(get(&gcc, "camera SF AXI", GCC_CAM_SF_AXI_CBCR) & CBCR_ENABLE)) {
		if (!put(&gcc, "camera SF AXI", GCC_CAM_SF_AXI_CBCR,
		    get(&gcc, "camera SF AXI", GCC_CAM_SF_AXI_CBCR) | CBCR_ENABLE, CBCR_ENABLE)) {
			return false;
		}
		sf_axi_ours = true;
	}
	printf("camera-s: GCC's camera SF AXI clock %#x\n", get(&gcc, "camera SF AXI", GCC_CAM_SF_AXI_CBCR));
	for (unsigned i = 0; i < sizeof(block_rcgs) / sizeof(block_rcgs[0]); i++) {
		if (!rcg_at_xo(&block_rcgs[i])) {
			blocks_down();
			return false;
		}
	}
	for (unsigned i = 0; i < BLOCK_BRANCHES; i++) {
		if (!block_branch_on(i)) {
			blocks_down();
			return false;
		}
	}
	need(&blk_cpas);
	need(&blk_csid_lite);
	need(&blk_ife_lite);
	need(&blk_tpg);
	cam_cpas = blk_cpas.base;
	cam_csid = blk_csid_lite.base;
	cam_ife = blk_ife_lite.base;
	cam_tpg = blk_tpg.base;
	printf("camera-s:   CPAS top version %#x, CSID-lite 0 %#x, IFE-lite 0 %#x (bus %#x), TPG 0 %#x\n",
	    *(volatile uint32_t *)cam_cpas, *(volatile uint32_t *)cam_csid, *(volatile uint32_t *)cam_ife,
	    *(volatile uint32_t *)(cam_ife + 0x200), *(volatile uint32_t *)cam_tpg);
	return true;
}

/* the blocks down again, in the reverse order (blocks_clocks_up()'s caller does the rest) */
static void
blocks_down(void)
{
	if (!blocks_up) {
		return;
	}
	capture_down();
	fast_clocks_down();
	for (unsigned i = BLOCK_BRANCHES; i-- > 0;) {
		if (block_ours[i]) {
			put(&camcc, block_branches[i].name, block_branches[i].cbcr,
			    get(&camcc, block_branches[i].name, block_branches[i].cbcr) & ~CBCR_ENABLE, CBCR_ENABLE);
			block_ours[i] = false;
		}
	}
	if (hf_axi_ours) {
		put(&gcc, "camera HF AXI", GCC_CAM_HF_AXI_CBCR,
		    get(&gcc, "camera HF AXI", GCC_CAM_HF_AXI_CBCR) & ~CBCR_ENABLE, CBCR_ENABLE);
		hf_axi_ours = false;
	}
	if (sf_axi_ours) {
		put(&gcc, "camera SF AXI", GCC_CAM_SF_AXI_CBCR,
		    get(&gcc, "camera SF AXI", GCC_CAM_SF_AXI_CBCR) & ~CBCR_ENABLE, CBCR_ENABLE);
		sf_axi_ours = false;
	}
	blocks_up = false;
	gdsc_off();
	printf("camera-s: the blocks' clocks off again\n");
}

/* cam=3: the blocks up to their clocks, their versions read, all down again (nokichh :1221-1235) */
static void
blocks_look(void)
{
	if (!blocks_clocks_up()) {
		return;
	}
	printf("camera-s:   CPAS top version %#x, CSID-lite 0 %#x, IFE-lite 0 %#x (bus %#x), TPG 0 %#x\n",
	    *(volatile uint32_t *)cam_cpas, *(volatile uint32_t *)cam_csid, *(volatile uint32_t *)cam_ife,
	    *(volatile uint32_t *)(cam_ife + 0x200), *(volatile uint32_t *)cam_tpg);
	blocks_down();
}

/* ---- the frames' memory and the SMMU (cam=4 and up) -----------------------------------------------
 * Ported from nokichh's shennong_camera.c :1342-1611: the frames in one piece of kernel memory
 * (a header the loader hands to the host with xl camera, tools/camraw.py reads it), behind
 * FRAME_ADDRESSES for the IFE's streams through a free context of the application processors'
 * SMMU with page tables of ours (as the other drivers do their SMMU work). */

#define FRAME_ADDRESSES         0x40000000ull     /* the IFE's addresses for the memory (nokichh :1256) */
#define CAM_HEADER_BYTES        4096
#define CAM_FRAMES              2
#define RAW10_DT                0x2b
#define IFE_STREAM              0x800
#define IFE_STREAM_MASK         0x20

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
#define CAM_PTE                 (3ull | 1ull << 6 | 2ull << 8 | 1ull << 10 | 1ull << 11)

/* What the loader hands to the host (tools/camraw.py reads it; nokichh :1374-1385). */
struct cam_header {
	char            magic[8];       /* "RWCAM001" */
	uint32_t        width, height;
	uint32_t        stride;
	uint32_t        format;         /* 1: MIPI RAW10, packed */
	uint32_t        bayer;          /* 0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR */
	uint32_t        frames;
	uint32_t        frame_bytes;
	uint32_t        source;         /* 0: a test pattern, 1: the sensor */
	char            sensor[16];
	uint32_t        last;
};

static vm_offset_t smmu, frames, smmu_second, smmu_ctx, page_tables;
static uint64_t frames_bytes;
static uint32_t smmu_match = ~0u, smmu_context_n, smmu_old_smr, smmu_old_s2cr;
static bool smmu_on;

/* what the processor wrote out of its caches (the IFE writes past them; nokichh :1396-1407) */
static void
flush_range(vm_offset_t from, uint64_t bytes, bool invalidate)
{
	for (vm_offset_t line = from & ~63UL; line < from + bytes; line += 64) {
		if (invalidate) {
			__asm__ volatile ("dc civac, %0" : : "r" (line));
		} else {
			__asm__ volatile ("dc cvac, %0" : : "r" (line));
		}
	}
	__asm__ volatile ("dsb sy");
}

/* one piece of memory for the frames (nokichh :1409-1443) */
static bool
frames_alloc(uint32_t width, uint32_t height, uint32_t stride, const char *sensor, uint32_t bayer)
{
	struct cam_header *h;
	uint32_t frame_bytes = stride * height;

	frames_bytes = round_page(CAM_HEADER_BYTES + (uint64_t)CAM_FRAMES * frame_bytes);
	if (kmem_alloc_contig(kernel_map, &frames, frames_bytes, PAGE_MASK, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("camera-s: no memory in one piece for %u frames (%llu KB)\n", CAM_FRAMES, frames_bytes >> 10);
		frames = 0;
		return false;
	}
	h = (struct cam_header *)frames;
	memcpy(h->magic, "RWCAM001", 8);
	h->width = width;
	h->height = height;
	h->stride = stride;
	h->format = 1;
	h->bayer = bayer;
	h->frame_bytes = frame_bytes;
	h->source = 1;
	strlcpy(h->sensor, sensor, sizeof(h->sensor));
	/* (a mark in every frame's place, to tell what the IFE wrote from what it did not) */
	for (unsigned f = 0; f < CAM_FRAMES; f++) {
		memset((void *)(frames + CAM_HEADER_BYTES + (vm_offset_t)f * frame_bytes), 0x5a, 64);
	}
	flush_range(frames, frames_bytes, true);
	loader_recording[0] = kvtophys(frames);
	loader_recording[1] = frames_bytes;
	loader_recording[2] = (uint64_t)frames;
	printf("camera-s: %llu KB for %u frames at %#llx, handed to the loader for the host (xl camera)\n",
	    frames_bytes >> 10, CAM_FRAMES, loader_recording[0]);
	return true;
}

static bool
smmu_put(vm_offset_t base, uint32_t offset, uint32_t value, uint32_t check)
{
	*(volatile uint32_t *)(base + offset) = value;
	__asm__ volatile ("dsb sy");
	if ((*(volatile uint32_t *)(base + offset) & check) != (value & check)) {
		printf("camera-s: SMMU %#x <- %#x, but it reads %#x\n", offset, value, *(volatile uint32_t *)(base + offset));
		return false;
	}
	return true;
}

/* a match register and a context nobody uses (nokichh :1456-1498) */
static bool
smmu_find(void)
{
	bool used[256] = { false };
	uint32_t idr0 = *(volatile uint32_t *)(smmu + SMMU_IDR0), idr1 = *(volatile uint32_t *)(smmu + SMMU_IDR1);
	uint32_t page = idr1 >> 31 ? 0x10000 : 0x1000, pages = 2u << (idr1 >> 28 & 7);

	if (*(volatile uint32_t *)smmu & 1u << 3) {
		printf("camera-s: the SMMU numbers its streams with 16 bits, which nothing here is written for\n");
		return false;
	}
	for (uint32_t n = 0; n < (idr0 & 0xff) && SMMU_SMR(n) < 0xc00; n++) {
		uint32_t smr = *(volatile uint32_t *)(smmu + SMMU_SMR(n)), s2cr = *(volatile uint32_t *)(smmu + SMMU_S2CR(n));

		if (smr >> 31) {
			used[s2cr & 0xff] = true;
			if ((((smr & 0x7fff) ^ IFE_STREAM) & ~((smr >> 16 & 0x7fff) | IFE_STREAM_MASK)) == 0) {
				printf("camera-s: SMMU match register %u (%#x, s2cr %#x) is somebody's for the IFE's streams: left alone\n",
				    n, smr, s2cr);
				return false;
			}
		} else if (smmu_match == ~0u) {
			smmu_match = n;
			smmu_old_smr = smr;
			smmu_old_s2cr = s2cr;
		}
	}
	for (smmu_context_n = 0; smmu_context_n < (idr1 & 0xff) && used[smmu_context_n]; smmu_context_n++) {
	}
	if (smmu_match == ~0u || smmu_context_n >= (idr1 & 0xff)) {
		printf("camera-s: the SMMU has no match register or context left\n");
		smmu_match = ~0u;
		return false;
	}
	smmu_second = ml_io_map(SMMU_PHYS + page, 0x1000);
	smmu_ctx = ml_io_map(SMMU_PHYS + (vm_offset_t)(pages + smmu_context_n) * page, 0x1000);
	if (*(volatile uint32_t *)(smmu_ctx + SMMU_CB_SCTLR) & 1) {
		printf("camera-s: SMMU context %u is switched on although no stream uses it: somebody's\n", smmu_context_n);
		smmu_match = ~0u;
		return false;
	}
	return true;
}

/* the frames' memory behind FRAME_ADDRESSES for the IFE's streams (nokichh :1500-1567) */
static bool
smmu_up(void)
{
	uint64_t *root, *second, table_root;
	uint32_t thirds = (uint32_t)((frames_bytes + 0x1fffff) >> 21), pages = (uint32_t)(frames_bytes >> 12);
	bool ok;

	if (smmu == 0) {
		smmu = ml_io_map(SMMU_PHYS, 0x1000);
	}
	lck_mtx_lock(&hakios_smmu_lock);
	if (!smmu_find()) {
		lck_mtx_unlock(&hakios_smmu_lock);
		give_up("no place in the SMMU");
		return false;
	}
	if (kmem_alloc(kernel_map, &page_tables, (2 + thirds) * 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
	    KERN_SUCCESS) {
		smmu_match = ~0u;
		lck_mtx_unlock(&hakios_smmu_lock);
		give_up("no memory for page tables");
		return false;
	}
	root = (uint64_t *)page_tables;
	second = (uint64_t *)(page_tables + 4096);
	root[FRAME_ADDRESSES >> 30 & 0x1ff] = kvtophys((vm_offset_t)second) | 3;
	for (uint32_t t = 0; t < thirds; t++) {
		uint64_t *third = (uint64_t *)(page_tables + (2 + t) * 4096);

		second[(FRAME_ADDRESSES >> 21 & 0x1ff) + t] = kvtophys((vm_offset_t)third) | 3;
		for (uint32_t p = 0; p < 512 && t * 512 + p < pages; p++) {
			third[p] = kvtophys(frames + 4096ull * (t * 512 + p)) | CAM_PTE;
		}
	}
	flush_range(page_tables, (2 + thirds) * 4096ull, true);
	table_root = kvtophys(page_tables) | (uint64_t)smmu_context_n << 48;
	printf("camera-s: SMMU: context %u gets our tables for %llu KB at %#llx; match register %u sends streams %#x/%#x "
	    "through it\n", smmu_context_n, frames_bytes >> 10, FRAME_ADDRESSES, smmu_match, IFE_STREAM, IFE_STREAM_MASK);
	ok = smmu_put(smmu_ctx, SMMU_CB_SCTLR, 0, ~0u) && smmu_put(smmu_second, SMMU_CBA2R(smmu_context_n), 1, 1) &&
	    smmu_put(smmu_second, SMMU_CBAR(smmu_context_n), SMMU_CBAR_STAGE_1, 0x30000) &&
	    smmu_put(smmu_ctx, SMMU_CB_TCR2, SMMU_TCR2, 0) && smmu_put(smmu_ctx, SMMU_CB_TCR, SMMU_TCR_39_BITS, ~0u) &&
	    smmu_put(smmu_ctx, SMMU_CB_TTBR0, (uint32_t)table_root, ~0u) &&
	    smmu_put(smmu_ctx, SMMU_CB_TTBR0 + 4, (uint32_t)(table_root >> 32), ~0u) &&
	    smmu_put(smmu_ctx, SMMU_CB_TTBR1, 0, ~0u) && smmu_put(smmu_ctx, SMMU_CB_TTBR1 + 4, 0, ~0u) &&
	    smmu_put(smmu_ctx, SMMU_CB_MAIR0, SMMU_MAIR0, ~0u) && smmu_put(smmu_ctx, SMMU_CB_MAIR1, 0, ~0u);
	if (ok) {
		uint32_t waited;

		*(volatile uint32_t *)(smmu_ctx + SMMU_CB_FSR) = SMMU_FSR_ALL;
		*(volatile uint32_t *)(smmu_ctx + SMMU_CB_TLBIASID) = smmu_context_n;
		*(volatile uint32_t *)(smmu_ctx + SMMU_CB_TLBSYNC) = 1;
		for (waited = 0; *(volatile uint32_t *)(smmu_ctx + SMMU_CB_TLBSTATUS) & 1; waited++) {
			if (waited > 1000) {
				printf("camera-s: the SMMU does not finish forgetting\n");
				ok = false;
				break;
			}
			spin_us(10);
		}
	}
	ok = ok && smmu_put(smmu_ctx, SMMU_CB_SCTLR, SMMU_SCTLR_ON, 1);
	smmu_on = true;
	ok = ok && smmu_put(smmu, SMMU_S2CR(smmu_match), smmu_context_n, 0x300ff) &&
	    smmu_put(smmu, SMMU_SMR(smmu_match), 1u << 31 | (uint32_t)IFE_STREAM_MASK << 16 | IFE_STREAM, ~0u);
	lck_mtx_unlock(&hakios_smmu_lock);
	if (!ok) {
		give_up("an SMMU register that did not read back");
	}
	return ok;
}

static void
smmu_faults(void)
{
	uint32_t status, global;

	if (!smmu_on || smmu_ctx == 0) {
		return;
	}
	status = *(volatile uint32_t *)(smmu_ctx + SMMU_CB_FSR);
	global = *(volatile uint32_t *)(smmu + SMMU_SGFSR);
	if ((status & SMMU_FSR_ALL) == 0) {
		printf("camera-s: the SMMU has refused the IFE nothing (context %u; global status %#x)\n", smmu_context_n, global);
		return;
	}
	printf("camera-s: THE SMMU HAS REFUSED A REQUEST: context %u status %#x, address %#llx, syndrome %#x; global "
	    "status %#x, stream %#x\n", smmu_context_n, status,
	    (uint64_t)*(volatile uint32_t *)(smmu_ctx + SMMU_CB_FAR + 4) << 32 | *(volatile uint32_t *)(smmu_ctx + SMMU_CB_FAR),
	    *(volatile uint32_t *)(smmu_ctx + SMMU_CB_FSYNR0), global, *(volatile uint32_t *)(smmu + SMMU_SGFSYNR1));
}

/* the SMMU's match register and context put back as they were found (nokichh :1588-1611) */
static void
smmu_down(void)
{
	if (smmu_match == ~0u) {
		return;
	}
	smmu_faults();
	lck_mtx_lock(&hakios_smmu_lock);
	*(volatile uint32_t *)(smmu + SMMU_SMR(smmu_match)) = smmu_old_smr;
	*(volatile uint32_t *)(smmu + SMMU_S2CR(smmu_match)) = smmu_old_s2cr;
	if (smmu_on) {
		*(volatile uint32_t *)(smmu_ctx + SMMU_CB_SCTLR) = 0;
		*(volatile uint32_t *)(smmu_ctx + SMMU_CB_TLBIASID) = smmu_context_n;
		*(volatile uint32_t *)(smmu_ctx + SMMU_CB_TLBSYNC) = 1;
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	smmu_on = false;
	smmu_match = ~0u;
	printf("camera-s: the SMMU's match register and context put back as they were found\n");
}

/* ---- CSID-lite 0, IFE-lite 0, TPG 0 (cam=4) -------------------------------------------------------
 * Ported from nokichh's shennong_camera.c :1260-1912 (its cam=4: TPG 0's colour bars on four lanes,
 * CSID-lite 0 through its RX's test pattern mux down RDI 0 as they come (payload only, MIPI packing),
 * IFE-lite 0's write master 0 writing each frame whole (frame mode) through the SMMU as stream 0x800
 * with mask 0x20). On Titan gen3 the register update and the "buffer done" are the CSID's, not the
 * IFE's. */

/* CSID gen3 (camss-csid-gen3.c), the lite one (nokichh :1261-1292) */
#define CSID_RST_CFG            0x0c
#define CSID_RST_CMD            0x10
#define CSID_IRQ_CMD            0x14
#define CSID_RUP_AUP_CMD        0x18
#define CSID_TOP_IRQ_STATUS     0x7c
#define CSID_TOP_IRQ_MASK       0x80
#define CSID_TOP_IRQ_CLEAR      0x84
#define CSID_BUF_DONE_STATUS    0x8c
#define CSID_BUF_DONE_MASK      0x90
#define CSID_BUF_DONE_CLEAR     0x94
#define CSID_RX_IRQ_STATUS      0x9c
#define CSID_RX_IRQ_MASK        0xa0
#define CSID_RX_IRQ_CLEAR       0xa4
#define CSID_RDI0_IRQ_STATUS    0xec
#define CSID_RDI0_IRQ_CLEAR     0xf4
#define CSID_RX_CFG0            0x200
#define CSID_RX_CFG1            0x204
#define CSID_RDI0_CFG0          0x500
#define CSID_RDI0_CTRL          0x504
#define CSID_RDI0_CFG1          0x510
#define CSID_RDI0_SUB_PATTERN   0x548
#define CSID_RDI0_SUB_PERIOD    0x54c
/* the virtual channel RDI 0 takes (nokichh :1284-1292): mode 9 sends the picture (1920x1080) on
 * VC 0 and PDAF (1920x540) on VC 1, both RAW10; with the RX in EPD mode both frame properly */
static uint32_t cam_vc = 0, cam_epd = 1;
static bool rdi_smooth = true;          /* RDI 0's line smoothing (cfg1 bit 10); cam_smooth=0: off */
static uint32_t cam_rec = 1u | 8u;      /* RDI 0's err_recovery_cfg0 (cam_rec=0: no overflow recovery) */
static uint32_t buf_done_rdi0 = 1u << 1;        /* the lite CSID's: RDI n at bit 1 + n */
#define BUF_DONE_RDI0           buf_done_rdi0

/* IFE-lite 780's bus (camss-vfe-gen3.c), write master 0 = RDI 0 (nokichh :1294-1320) */
static uint32_t ife_bus = 0x200, ife_wm = 0x400, ife_wm_status = 0x74;
static uint32_t ife_top[5] = { 0x1c, 0x20, 0x44, 0x48, 0x54 };  /* irq status 0 1, diag 0 1, violation */
static uint32_t wm_lines;               /* 0: frame mode (the lite's); else line mode, this many lines */
static uint32_t wm_stride;              /* (line mode's stride in bytes) */
static uint32_t buf_lines;              /* the lines of a frame's place in memory */
#define BUS                     ife_bus
#define BUS_CGC_OVERRIDE        (BUS + 0x08)
#define BUS_TEST_CTRL           (BUS + 0xdc)
#define WM0_CFG                 (ife_wm + 0x00)
#define WM0_IMAGE_ADDR          (ife_wm + 0x04)
#define WM0_FRAME_INCR          (ife_wm + 0x08)
#define WM0_IMAGE_CFG_0         (ife_wm + 0x0c)
#define WM0_IMAGE_CFG_2         (ife_wm + 0x14)
#define WM0_PACKER_CFG          (ife_wm + 0x18)
#define WM0_SUB_PERIOD          (ife_wm + 0x30)
#define WM0_SUB_PATTERN         (ife_wm + 0x34)
#define WM0_DROP_PERIOD         (ife_wm + 0x38)
#define WM0_DROP_PATTERN        (ife_wm + 0x3c)
#define WM0_PREFETCH_CFG        (ife_wm + 0x60)
#define WM0_PREFETCH_MAX        (ife_wm + 0x64)

/* TPG v1.4 (Android's camera-kernel, cam_tpg/tpg_hw/tpg_hw_v_1_4: cam_tpg104_reg), virtual
 * channel 0, data type 0. Unlike Linux's gen1 TPG, its TPG_CTRL has no enable bit: it starts by
 * "test enable" (bit 4) in TPG_CTRL_CMD (0x1f4) (nokichh :1322-1340). */
#define TPG_CTRL                0x64
#define TPG_VC0_CFG0            0x68
#define TPG_VC0_LFSR_SEED       0x6c
#define TPG_VC0_HBI             0x70
#define TPG_VC0_VBI             0x74
#define TPG_VC0_COLOR_BARS      0x78
#define TPG_DT0_CFG0            0x7c
#define TPG_DT0_CFG1            0x80
#define TPG_DT0_CFG2            0x84
#define TPG_TOP_IRQ_STATUS      0x1e0
#define TPG_TOP_IRQ_MASK        0x1e4
#define TPG_TOP_IRQ_CLEAR       0x1e8
#define TPG_IRQ_CMD             0x1f0
#define TPG_CTRL_CMD            0x1f4           /* bit 0 the hardware's reset, bit 4 "test enable": the start */

#define TPG_WIDTH               640
#define TPG_HEIGHT              480
#define TPG_LANES               4

static bool tpg_running, csid_running, ife_running;
static bool full_path;                   /* cam=5: CSID 0 and IFE 0 in place of the lite ones (set in capture_sensor) */

/* A register of the camera's blocks: written, and read back where it keeps what it is given --
 * noted and gone on where it keeps fewer bits (nokichh's blk_put, :1613-1624) */
static bool
blk_put(vm_offset_t base, const char *what, uint32_t offset, uint32_t value, bool check)
{
	*(volatile uint32_t *)(base + offset) = value;
	__asm__ volatile ("dsb sy");
	if (check && *(volatile uint32_t *)(base + offset) != value) {
		printf("camera-s: %s %#x <- %#x, but it reads %#x\n", what, offset, value, *(volatile uint32_t *)(base + offset));
	}
	return true;
}

/* csid_reset() of camss-csid-gen3.c, polled: the top interrupt's reset-done bit (nokichh :1626-1650) */
static bool
csid_reset(void)
{
	announce("CSID-lite 0: its reset");
	*(volatile uint32_t *)(cam_csid + CSID_TOP_IRQ_CLEAR) = 1;
	*(volatile uint32_t *)(cam_csid + CSID_IRQ_CMD) = 1;
	*(volatile uint32_t *)(cam_csid + CSID_TOP_IRQ_MASK) = 1;
	*(volatile uint32_t *)(cam_csid + CSID_BUF_DONE_CLEAR) = BUF_DONE_RDI0;
	*(volatile uint32_t *)(cam_csid + CSID_IRQ_CMD) = 1;
	*(volatile uint32_t *)(cam_csid + CSID_BUF_DONE_MASK) = BUF_DONE_RDI0;
	*(volatile uint32_t *)(cam_csid + CSID_RST_CFG) = 1u << 4 | 1u << 0;        /* RST_LOCATION | RST_MODE */
	*(volatile uint32_t *)(cam_csid + CSID_RST_CMD) = 1u << 2 | 1u << 0;        /* SELECT_IRQ_RST | SELECT_HW_RST */
	{
		uint32_t waited;

		for (waited = 0; waited < 10000; waited++) {
			if (*(volatile uint32_t *)(cam_csid + CSID_TOP_IRQ_STATUS) & 1) {
				break;
			}
			spin_us(10);
		}
		if (!(*(volatile uint32_t *)(cam_csid + CSID_TOP_IRQ_STATUS) & 1)) {
			printf("camera-s: CSID-lite 0's reset does not finish (top irq %#x)\n",
			    *(volatile uint32_t *)(cam_csid + CSID_TOP_IRQ_STATUS));
			give_up("a CSID that does not reset");
			return false;
		}
	}
	*(volatile uint32_t *)(cam_csid + CSID_TOP_IRQ_CLEAR) = 1;
	*(volatile uint32_t *)(cam_csid + CSID_IRQ_CMD) = 1;
	printf("camera-s: CSID-lite 0 reset (version %#x)\n", *(volatile uint32_t *)cam_csid);
	return true;
}

/* vfe_wm_start() and vfe_wm_update() of camss-vfe-gen3.c for RDI 0 (nokichh :1652-1682):
 * frame mode (width 0xffff, no height: what comes is written) on the lite IFE */
static bool
ife_config(uint64_t address, uint32_t frame_bytes)
{
	uint32_t cfg0 = wm_lines != 0 ? wm_lines << 16 | (wm_stride + 15) / 16 : 0xffff, cfg2 = wm_lines != 0 ? wm_stride : 0xffff;
	uint32_t en = wm_lines != 0 ? 1u : 1u << 0 | 1u << 16;

	announce(full_path ? "IFE 0: write master 23 (RDI 0)" : "IFE-lite 0: write master 0 for RDI 0");
	if (!blk_put(cam_ife, "IFE", BUS_CGC_OVERRIDE, 0x7ffffff, false) ||
	    !blk_put(cam_ife, "IFE", BUS_TEST_CTRL, 0, false) ||
	    !blk_put(cam_ife, "IFE", WM0_FRAME_INCR, frame_bytes >> 8, true) ||
	    !blk_put(cam_ife, "IFE", WM0_IMAGE_CFG_0, cfg0, true) || !blk_put(cam_ife, "IFE", WM0_IMAGE_CFG_2, cfg2, true) ||
	    !blk_put(cam_ife, "IFE", WM0_PACKER_CFG, 0, true) || !blk_put(cam_ife, "IFE", WM0_DROP_PERIOD, 0, true) ||
	    !blk_put(cam_ife, "IFE", WM0_DROP_PATTERN, 1, true) || !blk_put(cam_ife, "IFE", WM0_SUB_PERIOD, 0, true) ||
	    !blk_put(cam_ife, "IFE", WM0_SUB_PATTERN, 1, true) || !blk_put(cam_ife, "IFE", WM0_PREFETCH_CFG, 1, false) ||
	    !blk_put(cam_ife, "IFE", WM0_PREFETCH_MAX, 0xffffffff, false) ||
	    !blk_put(cam_ife, "IFE", WM0_IMAGE_ADDR, (uint32_t)(address >> 8), false)) {
		return false;
	}
	ife_running = true;
	if (!blk_put(cam_ife, "IFE", WM0_CFG, en, false)) {
		return false;
	}
	/* the write master's constraint error detection */
	return blk_put(cam_ife, "IFE", ife_wm + ife_wm_status + 0x10, 11u << 8, false);
}

/* __csid_configure_rdi_stream() and __csid_configure_rx() of camss-csid-gen3.c: RDI 0 from TPG 0
 * (rx_cfg0 == 0), or from a PHY (rx_cfg0 given), RAW10 on vc 0 (nokichh :1684-1770) */
static bool
csid_config(uint32_t rx_cfg0, uint32_t rx_cfg1)
{
	uint32_t cfg0 = 1u << 6 | 1u << 8 | 0xfu << 12 | (uint32_t)RAW10_DT << 16 | 0u << 22 | 0u << 27;
	uint32_t cfg1 = 1u << 15 | 1u << 10 | 1u << 5 | 1u << 6 | 1u << 7 | 1u << 8;
	bool sensor = rx_cfg0 != 0;

	announce(rx_cfg0 == 0 ? "CSID-lite 0: RDI 0 from the test pattern generator" : "CSID: RDI 0 from a CSIPHY");
	if (rx_cfg0 == 0) {
		/* the RX: four lanes in order, the test pattern mux on, TPG 0 (its select is the TPG's number + 1) */
		rx_cfg0 = (TPG_LANES - 1) | 0x3210u << 4 | 1u << 27 | 1u << 28;
		rx_cfg1 = 1;
	} else {
		/*
		 * as cam_ife_csid_ver2_init_config_rdi_path() for a lite 780's RDI: the timestamp with strobe 2 in
		 * cfg0; in cfg1 only the MIPI packing -- no crop, no drop (enabled without a window, they cut the
		 * first line short and the CSID stopped the path: CCIF violation); the overflow recovery on
		 */
		cfg0 = 1u << 6 | 2u << 8 | 0xfu << 12 | (uint32_t)RAW10_DT << 16 | (cam_vc & 0x1f) << 22;
		/*
		 * the RX's cfg1 as cam_ife_csid_ver2_init_config_rx() writes it: ECC correction, the MISR, and the
		 * EPD mode (bit 8) for a C-PHY sensor that sends its packets with embedded delimiters, without LP
		 * states between them -- the CSID's constant ERROR_CPHY_EOT_RECEPTION (rx irq bit 11) is what
		 * Android ignores "for EPD sensor"; without the mode the packets' ends are not seen (cam_epd=0: off)
		 */
		rx_cfg1 = 1u | 1u << 6 | (cam_epd ? 1u << 8 : 0);
		cfg1 = 1u << 15;
		if (rdi_smooth) {
			cfg1 |= 1u << 10;
		}
	}
	if (!blk_put(cam_csid, "CSID", CSID_RDI0_CFG0, cfg0, true) ||
	    !blk_put(cam_csid, "CSID", CSID_RDI0_CFG1, cfg1, true) ||
	    (sensor && !blk_put(cam_csid, "CSID", 0x514, cam_rec, true)) ||
	    !blk_put(cam_csid, "CSID", CSID_RDI0_SUB_PERIOD, 0, true) || !blk_put(cam_csid, "CSID", CSID_RDI0_SUB_PATTERN, 1, true) ||
	    !blk_put(cam_csid, "CSID", CSID_RDI0_CTRL, 0, false) || !blk_put(cam_csid, "CSID", CSID_RDI0_CFG0, cfg0 | 1u << 31, true) ||
	    !blk_put(cam_csid, "CSID", CSID_RX_CFG0, rx_cfg0, true) || !blk_put(cam_csid, "CSID", CSID_RX_CFG1, rx_cfg1, true)) {
		return false;
	}
	csid_running = true;
	if (!blk_put(cam_csid, "CSID", CSID_RDI0_CTRL, 1, false)) {
		return false;
	}
	/* the register and address update for RDI 0 (gen3: the CSID's, for the IFE's write master too) */
	return blk_put(cam_csid, "CSID", CSID_RUP_AUP_CMD, 1u << 4 | 1u << 20, false);
}

/* tpg_stream_on() of camss-tpg-gen1.c: colour bars, RAW10 (nokichh :1772-1803) */
static bool
tpg_start(void)
{
	uint32_t version = *(volatile uint32_t *)cam_tpg, enc_shift = version >= 0x20010000 ? 28 : 20;
	uint32_t hbi = (TPG_WIDTH * 10 * 545 + 8 * TPG_LANES * 100 - 1) / (8 * TPG_LANES * 100), vbi = TPG_HEIGHT * 10 / 100;

	announce("TPG 0: colour bars");
	/* tpg_hw_v_1_4_reset(): control and interrupts cleared, then the hardware's reset */
	*(volatile uint32_t *)(cam_tpg + TPG_CTRL) = 0;
	*(volatile uint32_t *)(cam_tpg + TPG_TOP_IRQ_MASK) = 0;
	*(volatile uint32_t *)(cam_tpg + TPG_TOP_IRQ_CLEAR) = 1;
	*(volatile uint32_t *)(cam_tpg + TPG_IRQ_CMD) = 1;
	*(volatile uint32_t *)(cam_tpg + TPG_CTRL_CMD) = 1;
	spin_us(100);
	if (!blk_put(cam_tpg, "TPG", TPG_VC0_CFG0, 0, true) || !blk_put(cam_tpg, "TPG", TPG_VC0_LFSR_SEED, 0x12345678, true) ||
	    !blk_put(cam_tpg, "TPG", TPG_VC0_HBI, hbi, true) || !blk_put(cam_tpg, "TPG", TPG_VC0_VBI, vbi, true) ||
	    !blk_put(cam_tpg, "TPG", TPG_VC0_COLOR_BARS, 0xau << 8, true) ||
	    !blk_put(cam_tpg, "TPG", TPG_DT0_CFG0, TPG_HEIGHT | (uint32_t)TPG_WIDTH << 16, true) ||
	    !blk_put(cam_tpg, "TPG", TPG_DT0_CFG1, RAW10_DT, true) ||
	    /* payload mode 8 (colour bars: Linux's mode 9 less one), user payload 0xbe, encoding 2 (10 bits) */
	    !blk_put(cam_tpg, "TPG", TPG_DT0_CFG2, 8u | 0xbeu << 4 | 2u << enc_shift, true)) {
		return false;
	}
	/* configure_global_configs(): the TPG's done and RUP-done interrupts (status only), one VC, four lanes, D-PHY; then the start */
	*(volatile uint32_t *)(cam_tpg + TPG_TOP_IRQ_MASK) = 1u << 1 | 1u << 0;
	if (!blk_put(cam_tpg, "TPG", TPG_CTRL, (TPG_LANES - 1u) << 4, true)) {
		return false;
	}
	tpg_running = true;
	return blk_put(cam_tpg, "TPG", TPG_CTRL_CMD, 1u << 4, false);
}

static void
show_paths(const char *when)
{
	printf("camera-s: %s: CSID top irq %#x, rx irq %#x, buf done %#x, RDI0 irq %#x, rx cfg0 %#x, RDI0 cfg0 %#x ctrl %#x; "
	    "IFE WM0 cfg %#x addr %#x; TPG status %#x ctrl %#x cmd %#x irq %#x\n", when,
	    *(volatile uint32_t *)(cam_csid + CSID_TOP_IRQ_STATUS), *(volatile uint32_t *)(cam_csid + CSID_RX_IRQ_STATUS),
	    *(volatile uint32_t *)(cam_csid + CSID_BUF_DONE_STATUS), *(volatile uint32_t *)(cam_csid + CSID_RDI0_IRQ_STATUS),
	    *(volatile uint32_t *)(cam_csid + CSID_RX_CFG0), *(volatile uint32_t *)(cam_csid + CSID_RDI0_CFG0),
	    *(volatile uint32_t *)(cam_csid + CSID_RDI0_CTRL), *(volatile uint32_t *)(cam_ife + WM0_CFG),
	    *(volatile uint32_t *)(cam_ife + WM0_IMAGE_ADDR), *(volatile uint32_t *)(cam_tpg + 4),
	    *(volatile uint32_t *)(cam_tpg + TPG_CTRL), *(volatile uint32_t *)(cam_tpg + TPG_CTRL_CMD),
	    *(volatile uint32_t *)(cam_tpg + TPG_TOP_IRQ_STATUS));
}

/* the paths stopped, the SMMU put back (blocks_down() calls it first; nokichh :1816-1844) */
static void
capture_down(void)
{
	csiphy_down();
	if (tpg_running) {
		*(volatile uint32_t *)(cam_tpg + TPG_CTRL_CMD) = 0;
		*(volatile uint32_t *)(cam_tpg + TPG_CTRL) = 0;
		*(volatile uint32_t *)(cam_tpg + TPG_TOP_IRQ_MASK) = 0;
		tpg_running = false;
	}
	if (csid_running) {
		*(volatile uint32_t *)(cam_csid + CSID_RDI0_CTRL) = 0;
		*(volatile uint32_t *)(cam_csid + CSID_RDI0_CFG0) = *(volatile uint32_t *)(cam_csid + CSID_RDI0_CFG0) & ~(1u << 31);
		*(volatile uint32_t *)(cam_csid + CSID_RX_CFG0) = 0;
		*(volatile uint32_t *)(cam_csid + CSID_BUF_DONE_MASK) = 0;
		*(volatile uint32_t *)(cam_csid + CSID_TOP_IRQ_MASK) = 0;
		csid_running = false;
	}
	if (ife_running) {
		*(volatile uint32_t *)(cam_ife + WM0_CFG) = 0;
		ife_running = false;
		spin_us(1000);
	}
	smmu_down();
}

/* cam=4: a few frames of TPG 0's colour bars through CSID-lite 0's RDI 0 and IFE-lite 0 into memory
 * (nokichh :1846-1912) */
static void
capture_tpg(void)
{
	const uint32_t stride = TPG_WIDTH * 10 / 8, frame_bytes = stride * TPG_HEIGHT;
	struct cam_header *h;
	const uint8_t *p;
	unsigned done = 0;

	if (!frames_alloc(TPG_WIDTH, TPG_HEIGHT, stride, "TPG 0", 0)) {
		return;
	}
	if (!blocks_clocks_up()) {
		return;
	}
	if (!smmu_up() || !csid_reset() || !ife_config(FRAME_ADDRESSES + CAM_HEADER_BYTES, frame_bytes) || !csid_config(0, 0)) {
		show_paths("at the fault");
		blocks_down();
		return;
	}
	show_paths("configured");
	if (!tpg_start()) {
		blocks_down();
		return;
	}
	h = (struct cam_header *)frames;
	for (unsigned ms = 0; ms < 3000; ms += 50) {
		uint32_t buf = *(volatile uint32_t *)(cam_csid + CSID_BUF_DONE_STATUS);

		delay_for_interval(50, NSEC_PER_MSEC);
		if (buf & BUF_DONE_RDI0) {
			done++;
			printf("camera-s: RDI 0's buffer done after %u ms (%u)\n", ms + 50, done);
			*(volatile uint32_t *)(cam_csid + CSID_BUF_DONE_CLEAR) = BUF_DONE_RDI0;
			*(volatile uint32_t *)(cam_csid + CSID_IRQ_CMD) = 1;
			if (done == 2) {
				break;
			}
		}
		if (ms % 500 == 0) {
			show_paths("streaming");
		}
	}
	show_paths("after the frames");
	smmu_faults();
	blocks_down();
	flush_range(frames, CAM_HEADER_BYTES + frame_bytes, true);
	h->frames = done != 0 ? 1 : 0;
	h->last = 0;
	p = (const uint8_t *)(frames + CAM_HEADER_BYTES);
	printf("camera-s: the frame's first bytes: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x; at its middle: %02x %02x %02x %02x "
	    "(0x5a: not written) -- buffers done: %u\n", p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9],
	    p[frame_bytes / 2], p[frame_bytes / 2 + 1], p[frame_bytes / 2 + 2], p[frame_bytes / 2 + 3], done);
	if (p[0] != 0x5a || p[1] != 0x5a) {
		h->frames = 1;          /* (written, even if no "done" was seen: worth a look) */
	}
	flush_range(frames, CAM_HEADER_BYTES, false);
}

/* ---- the sensor's tables (RWCTAB02, made by tools/camsensor.py) ---------------------------------- */

struct ctab_head {
	char magic[8];          /* "RWCTAB02" */
	uint32_t slave, address_bytes, data_bytes, id_address, id, id_mask, lane_assign, modes;
};
struct ctab_mode {
	uint32_t width, height, x, y, lanes, cphy, settle, pixel_clock, line_length, frame_length, fps_milli, data_type;
};
struct ctab_entry {
	uint16_t address, data;  /* (a power sequence's: kind, value -- MCLK in kHz, BOB2 in mV) */
	uint8_t address_bytes, data_bytes, operation, zero;
	uint32_t delay_us;
};

static const struct ctab_head *ctab;
static const struct ctab_mode *ctab_modes;
static const uint8_t *ctab_power, *ctab_tables;
static uint64_t ctab_size;

static bool
ctab_load(const char *tab)
{
	const uint8_t *at, *end;

	ctab = (const struct ctab_head *)hakios_image_file("fw", tab, &ctab_size, NULL);
	if (ctab == NULL || ctab_size < sizeof(*ctab) || memcmp(ctab->magic, "RWCTAB02", 8) != 0 || ctab->modes == 0 ||
	    ctab->modes > 64) {
		printf("camera-s: no %s (RWCTAB02) in fw/ of the small image (made from fw-camera/)\n", tab);
		ctab = NULL;
		return false;
	}
	end = (const uint8_t *)ctab + ctab_size;
	ctab_modes = (const struct ctab_mode *)(ctab + 1);
	ctab_power = (const uint8_t *)(ctab_modes + ctab->modes);
	at = ctab_power;
	for (int p = 0; p < 2; p++) {
		if (at + 12 > end) {
			ctab = NULL;
			return false;
		}
		at += 12 + *(const uint32_t *)(at + 8) * sizeof(struct ctab_entry);
	}
	ctab_tables = at;
	if (ctab_tables + 4 > end) {
		ctab = NULL;
		return false;
	}
	printf("camera-s: %s: slave %#x, chip ID %#x at %#x, lanes %#x, %u modes, %u tables\n", tab, ctab->slave,
	    ctab->id, ctab->id_address, ctab->lane_assign, ctab->modes, *(const uint32_t *)ctab_tables);
	if (ctab->slave != hw->slave || (ctab->id & ctab->id_mask) != (hw->id & ctab->id_mask)) {
		printf("camera-s: the table is not the %s sensor's (slave %#x, ID %#x)\n", hw->name, hw->slave, hw->id);
		ctab = NULL;
		return false;
	}
	return true;
}

static const struct ctab_entry *
ctab_block(const uint8_t *at, uint32_t blocks, const char *name, uint32_t *count)
{
	const uint8_t *end = (const uint8_t *)ctab + ctab_size;

	for (uint32_t t = 0; t < blocks && at + 12 <= end; t++) {
		uint32_t n = *(const uint32_t *)(at + 8);

		if (strncmp((const char *)at, name, 8) == 0 && at + 12 + n * sizeof(struct ctab_entry) <= end) {
			*count = n;
			return (const struct ctab_entry *)(at + 12);
		}
		at += 12 + n * sizeof(struct ctab_entry);
	}
	*count = 0;
	return NULL;
}

/* one of the sensor's tables ("init", "resN", "on", "off", ...): the tables area after the two
 * power sequences (as the reference driver's ctab_find, drivers/camera/hakios.camera.c:1163-1167) */
static void sensor_delay(uint32_t us);

static const struct ctab_entry *
ctab_find(const char *name, uint32_t *count)
{
	return ctab == NULL ? NULL : ctab_block(ctab_tables + 4, *(const uint32_t *)ctab_tables, name, count);
}

/* one of the sensor's tables written in order, as Android's sensor driver writes it (the
 * reference driver's sensor_table, drivers/camera/hakios.camera.c:2675-2715) */
static bool
sensor_table(const char *name)
{
	uint32_t count, bad = 0, fails = 0;
	const struct ctab_entry *e = ctab_find(name, &count);

	if (e == NULL) {
		printf("camera-s: the tables have no \"%s\"\n", name);
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		uint8_t out[4];
		unsigned n = 0;

		if (e[i].operation != 0 || e[i].address_bytes < 1 || e[i].address_bytes > 2 || e[i].data_bytes < 1 ||
		    e[i].data_bytes > 2) {
			printf("camera-s: \"%s\" %u: an operation not known here (%u, %u/%u bytes)\n", name, i, e[i].operation,
			    e[i].address_bytes, e[i].data_bytes);
			give_up("a sensor table not understood");
			return false;
		}
		if (e[i].address_bytes == 2) {
			out[n++] = (uint8_t)(e[i].address >> 8);
		}
		out[n++] = (uint8_t)e[i].address;
		if (e[i].data_bytes == 2) {
			out[n++] = (uint8_t)(e[i].data >> 8);
		}
		out[n++] = (uint8_t)e[i].data;
		if (!i2c_transfer(&cci_bus, sensor_address(), out, n, NULL, 0)) {
			printf("camera-s: \"%s\" %u: %#x <- %#x not acknowledged\n", name, i, e[i].address, e[i].data);
			give_up("a sensor write nobody acknowledged");
			return false;
		}
		if (sensor_verify) {   /* cam_verify=0: no read-back */
			/* each register's last written value against what it reads (the reference's
			 * cam_verify: a write the bit-banged I2C got wrong would show here) */
			uint8_t back[2] = { 0, 0 };

			if (i2c_transfer(&cci_bus, sensor_address(), out, n, back, e[i].data_bytes)) {
				uint32_t got = e[i].data_bytes == 2 ? (uint32_t)back[0] << 8 | back[1] : back[0];

				if (got != e[i].data) {
					bad++;
					if (bad <= 24) {
						printf("camera-s: \"%s\" %u: %#x wrote %#x reads %#x\n", name, i, e[i].address, e[i].data,
						    got);
					}
				}
			} else {
				fails++;
				if (fails <= 24) {
					printf("camera-s: \"%s\" %u: %#x <- %#x not readable back\n", name, i, e[i].address,
					    e[i].data);
				}
			}
		}
		if (e[i].delay_us != 0) {
			sensor_delay(e[i].delay_us > 100000 ? 100000 : e[i].delay_us);
		}
	}
	if (sensor_verify) {
		printf("camera-s: the sensor's \"%s\": %u writes, %u read back, %u differ, %u reads failed\n", name, count,
		    count, bad, fails);
	} else {
		printf("camera-s: the sensor's \"%s\": %u writes\n", name, count);
	}
	return true;
}

/* ---- power (the module file's sequences) and the chip ID -------------------------------------------- */

static uint8_t
sensor_address(void)
{
	return (uint8_t)(ctab->slave >> 1);     /* (the module file's is the 8-bit one) */
}

static bool powered, reset_driven;
static uint32_t found_reset_cfg, found_reset_io, found_gpio_cfg[3], found_gpio_io[3];
static bool gpio_switched[3];

static void
sensor_delay(uint32_t us)
{
	if (us >= 1000) {
		delay_for_interval(us / 1000, NSEC_PER_MSEC);
		us %= 1000;
	}
	delay_for_interval(us, NSEC_PER_USEC);
}

/* A GPIO-switched fixed regulator (the sensors' VANA): the pin a high output. */
static bool
gpio_supply_on(const struct supply *s, unsigned which)
{
	if (which >= 3 || s->kind != SUPPLY_GPIO) {
		give_up("a supply this sensor does not have");
		return false;
	}
	found_gpio_cfg[which] = pin_rd_cfg(s->gpio);
	found_gpio_io[which] = pin_rd_io(s->gpio);
	gpio_switched[which] = true;
	*(volatile uint32_t *)GPIO_IO(s->gpio) = 2;
	*(volatile uint32_t *)GPIO_CFG(s->gpio) = CFG_OUTPUT | CFG_DRIVE_MA(2);
	if ((pin_rd_cfg(s->gpio) & 0x3ff) != (CFG_OUTPUT | CFG_DRIVE_MA(2)) || !(pin_rd_io(s->gpio) & 2)) {
		give_up("a supply's pin that does not read back");
		return false;
	}
	sensor_delay(100);      /* the fixed regulators' enable-ramp-delay */
	printf("camera-s: gpio%u high: the fixed %u.%u V regulator on\n", s->gpio, s->mv / 1000, s->mv % 1000 / 100);
	return true;
}

static void
gpio_supply_off(const struct supply *s, unsigned which)
{
	if (which >= 3 || !gpio_switched[which]) {
		return;
	}
	*(volatile uint32_t *)GPIO_IO(s->gpio) = 0;
	delay_for_interval(10, NSEC_PER_USEC);
	*(volatile uint32_t *)GPIO_IO(s->gpio) = found_gpio_io[which] & 2;
	*(volatile uint32_t *)GPIO_CFG(s->gpio) = found_gpio_cfg[which];
	gpio_switched[which] = false;
	printf("camera-s: gpio%u back as it was found: the fixed regulator off\n", s->gpio);
}

/* the sensor's reset pin driven (high = running): as it was found, until power_down gives it back */
static void
drive_reset(bool high)
{
	found_reset_cfg = pin_rd_cfg(hw->reset);
	found_reset_io = pin_rd_io(hw->reset);
	reset_driven = true;
	*(volatile uint32_t *)GPIO_IO(hw->reset) = high ? 2 : 0;
	*(volatile uint32_t *)GPIO_CFG(hw->reset) = CFG_OUTPUT | CFG_DRIVE_MA(2);
}

/* One step of the module file's power sequence (`up': part of the power-up, where a fault stops it). */
static bool
power_step(const struct ctab_entry *e, bool up)
{
	const struct supply *s = e->address == 1 ? &hw->vana : e->address == 2 ? &hw->vdig :
	    e->address == 3 ? &hw->vio : e->address == 4 ? &hw->vaf : e->address == 6 ? &hw->vcustom : NULL;

	/* the sensor's reset pin driven (high = running): remembered, given back by power_down */
	switch (e->address) {
	case 8:
		drive_reset(e->data != 0);
		break;
	case 0:
		if (e->data != 0 && e->data != 19200) {
			give_up("an MCLK rate not known here");
			return false;
		}
		if (e->data != 0) {
			if (!up || !mclk_on(hw->mclk, e->data)) {
				return false;
			}
		} else {
			mclk_off(hw->mclk);
		}
		break;
	case 1: case 2: case 3: case 4: case 6: case 14: {
		const char *resource = NULL;
		uint32_t mv = 0;
		bool gpio = false;
		unsigned which = 0;

		if (e->address == 14) {
			resource = "bobb2";     /* the boost rail, in mV from the module file */
			mv = e->data;
		} else {
			if (s == NULL || (s->kind != SUPPLY_VRM && s->kind != SUPPLY_GPIO) ||
			    (s->kind == SUPPLY_VRM && s->vrm == NULL)) {
				give_up("a supply the device tree does not give this sensor");
				return false;
			}
			if (s->kind == SUPPLY_VRM) {
				resource = s->vrm;
				mv = s->mv;
			} else {
				gpio = true;
				which = e->address == 1 ? 0 : e->address == 2 ? 1 : 2;
			}
		}
		if (e->data != 0) {
			if (!up) {
				break;
			}
			if (gpio) {
				if (!gpio_supply_on(s, which)) {
					return false;
				}
			} else if (!vrm_vote(resource, mv, true, false)) {
				return false;
			}
		} else {
			if (gpio) {
				gpio_supply_off(s, which);
			} else {
				(void)vrm_vote(resource, 0, false, true);
			}
		}
		break;
	}
	default:
		printf("camera-s: a power step of kind %u, which this does not know\n", e->address);
		give_up("a power sequence not understood");
		return false;
	}
	sensor_delay(e->delay_us > 100000 ? 100000 : e->delay_us);
	return true;
}

/* Everything that was switched on, off again: the module file's power-down, then the rest as found. */
static void
power_down(void)
{
	bool was = powered || mclk_switched || gdsc_switched || reset_driven || vrm_on_n != 0 ||
	    gpio_switched[0] || gpio_switched[1] || gpio_switched[2];
	uint32_t count = 0;
	const struct ctab_entry *e = ctab != NULL ? ctab_block(ctab_power, 2, "pwrdn", &count) : NULL;

	if (!was) {
		return;
	}
	printf("camera-s: powering down\n");
	for (uint32_t i = 0; e != NULL && i < count; i++) {
		(void)power_step(&e[i], false);
	}
	mclk_off(hw->mclk);
	if (reset_driven) {
		*(volatile uint32_t *)GPIO_IO(hw->reset) = found_reset_io & 2;
		*(volatile uint32_t *)GPIO_CFG(hw->reset) = found_reset_cfg;
		reset_driven = false;
	}
	gpio_supply_off(&hw->vana, 0);
	gpio_supply_off(&hw->vdig, 1);
	gpio_supply_off(&hw->vio, 2);
	for (unsigned i = 0; i < vrm_on_n; i++) {
		uint32_t addresses[1] = { vrm_on_addr[i] + VRM_ENABLE }, values[1] = { 0 };

		(void)rpmh_write(1, addresses, values, true);
	}
	if (vrm_on_n != 0) {
		printf("camera-s: %u RPMh rail vote(s) given back\n", vrm_on_n);
		vrm_on_n = 0;
	}
	gdsc_off();
	powered = false;
	printf("camera-s: powered down\n");
}

static bool
power_up(void)
{
	uint32_t count = 0;
	const struct ctab_entry *e = ctab != NULL ? ctab_block(ctab_power, 2, "pwrup", &count) : NULL;

	if (e == NULL) {
		give_up("no power sequence");
		return false;
	}
	powered = true;
	/* (reset low first, as Android's pinctrl "cam_suspend" leaves it, before any supply;
	 * the reference's power_up then brings titan_top up before the steps' rails) */
	drive_reset(false);
	if (!gdsc_on()) {
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		if (!power_step(&e[i], true)) {
			return false;
		}
	}
	printf("camera-s: the %s sensor powered up (%u steps)\n", hw->name, count);
	return true;
}

static bool
read_chip_id(void)
{
	uint8_t where[2] = { (uint8_t)(ctab->id_address >> 8), (uint8_t)ctab->id_address }, id[4] = { 0, 0, 0, 0 };
	uint8_t first[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
	unsigned out = ctab->address_bytes == 2 ? 2 : 1, in = ctab->data_bytes >= 1 && ctab->data_bytes <= 4 ?
	    ctab->data_bytes : 2;
	uint32_t chip = 0;
	unsigned go;

	for (go = 0; go < 20; go++) {
		if (i2c_transfer(&cci_bus, sensor_address(), out == 2 ? where : where + 1, out, id, in)) {
			break;
		}
		delay_for_interval(2, NSEC_PER_MSEC);
	}
	if (go == 20) {
		printf("camera-s: the %s sensor does not answer at %#04x\n", hw->name, sensor_address());
		/* who is on this bus at all (the reference's probe) */
		{
			char seen[160];
			int n = 0;

			seen[0] = '\0';
			for (uint8_t a = 0x08; a < 0x78; a++) {
				if (i2c_transfer(&cci_bus, a, NULL, 0, NULL, 0) && n < (int)sizeof(seen) - 6) {
					n += snprintf(seen + n, sizeof(seen) - (size_t)n, " 0x%02x", a);
				}
			}
			printf("camera-s: the %s sensor: on this bus answer:%s\n", hw->name, n ? seen : " nobody");
		}
		return false;
	}
	if (go != 0) {
		printf("camera-s: the %s sensor answered at %#04x after %u more goes\n", hw->name, sensor_address(), go);
	}
	for (unsigned i = 0; i < in; i++) {
		chip = chip << 8 | id[i];
	}
	/* the registers around the ID (the reference's probe: 16 bytes from the ID's own 16) */
	for (uint16_t reg = ctab->id_address & ~0xfu; reg < (ctab->id_address & ~0xfu) + 0x10; reg += 8) {
		uint8_t at[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };

		if (i2c_transfer(&cci_bus, sensor_address(), at, 2, first, 8)) {
			printf("camera-s: the %s sensor: %#06x: %02x %02x %02x %02x %02x %02x %02x %02x\n", hw->name, reg,
			    first[0], first[1], first[2], first[3], first[4], first[5], first[6], first[7]);
		}
	}
	printf("camera-s: the %s sensor's chip ID: %#06x (%s)\n", hw->name, chip,
	    (chip & ctab->id_mask) == (ctab->id & ctab->id_mask) ? "as the module file expects" :
	    "NOT what the module file expects");
	return (chip & ctab->id_mask) == (ctab->id & ctab->id_mask);
}

/* ---- cam=5: the sensor's own frames ---------------------------------------------------------------
 * Ported from nokichh's shennong_camera.c :1914-3284 (its cam=5: the way of cam=4 with the sensor in
 * place of the TPG). What more it takes: camcc's PLL0 (Lucid OLE, 1200 MHz) and the blocks' roots on
 * it at their Android rates (an RCG's CFG: source << 8 | (2 x divider - 1)); the sensor's CSIPHY
 * (as Android's cam_csiphy_core.c starts it for a C-PHY sensor: reset, the trios' lane enable,
 * the common registers, the data rate's table, the three-phase table with the module file's settle
 * count, the interrupt masks, out of reset); the sensor initialised and set to its mode by its
 * module file's tables; streaming into CSID (the full path by default: CSID 0 and IFE 0, whose RDI 0
 * write master is client 23; the lite path overflowed within the first line at every rate and
 * width), RDI 0, memory. Everything goes back to the crystal and PLL0 off again at the end (if it
 * was we who started it). The reference also sweeps the MIPI divider and the PHY's rate tables,
 * reads registers back (cam_verify), dumps the CSID's RX, sets the camera NoC's QoS (camnoc) and
 * serves iOS through a device node -- none of those are ported here: the production of the frames
 * is. */

/* CSIPHY (nokichh :1927-1948): csiphy@ace4000 + n x 0x2000, its camcc clocks */
#define CSIPHY_PHYS(n)          (0x0ace4000UL + 0x2000UL * (n))
static const uint32_t csiphy_cbcr[5] = { 0x150fc, 0x15120, 0x15140, 0x15160, 0x1517c };   /* camcc-sm8650.c (nokichh :1936) */
static const uint32_t phytimer_cbcr[5] = { 0x150f8, 0x1511c, 0x1513c, 0x1515c, 0x1517c }; /* (nokichh :1937) */
static const uint32_t phytimer_rcg[5] = { 0x150e0, 0x15104, 0x15124, 0x15144, 0x15164 };  /* (nokichh :1938) */
#define PHY_RESET               0x1000
#define PHY_LANE_ENABLE         0x1014
#define PHY_IRQ_STATUS(n)       (0x10b0 + 4 * (n))
#define PHY_IRQ_CLEAR(n)        (0x1058 + 4 * (n))
#define PHY_IRQ_CMD             0x1028
#define PHY_LANES_CPHY_012      (1u << 1 | 1u << 3 | 1u << 5)
#define PHY_LANES_DPHY_4        (1u << 0 | 1u << 2 | 1u << 4 | 1u << 6 | 1u << 7)

/* camcc's Lucid OLE PLL (nokichh :1950-1966): PLL n at camcc + n x 0x1000 */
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

/* IFE 0 (the full path): its own power domain (cam_cc_ife_0_gdsc 0x11004, under titan_top), its
 * root ife_0_clk_src (0x11018) on PLL3's even output (932 / 2 = 466 MHz: the device tree's
 * lowsvs rate), its clocks and CSID 0's own csid clock (nokichh :2060-2072) */
#define CAMCC_IFE0_GDSCR        0x11004
#define CAMCC_IFE0_RCG          0x11018
static const struct cc_branch ife0_branches[] = {
	{ "ife_0_fast_ahb", 0x11048 }, { "cpas_ife_0", 0x1103c }, { "ife_0", 0x11030 }, { "csid", 0x13250 },
};
#define IFE0_BRANCHES           (sizeof(ife0_branches) / sizeof(ife0_branches[0]))

static vm_offset_t csiphy;
static bool pll0_ours, pll3_ours, phy_running, phy_clocks_ours[2];
static bool ife0_gdsc_ours, ife0_rcg_set, ife0_branch_ours[IFE0_BRANCHES];
static uint32_t ife0_rcg_was;
static vm_offset_t lite_csid, lite_ife;

struct fast_rate {
	const char *    name;
	uint32_t        rcg, cfg, was;
	bool            set;
};
static struct fast_rate fast_rates[] = {
	{ "camnoc_axi_rt", 0x1325c, 3u << 8 | 1, 0, false },       /* 400 MHz: PLL0 odd / 1 */
	{ "csi3phytimer", 0x15144, 1u << 8 | 5, 0, false },        /* 400 MHz: main / 3 */
	{ "cphy_rx", 0x1104c, 0, 0, false },                      /* (cam_mhz: 400 main / 3, 480 main / 2.5) */
	{ "csid", 0x13238, 0, 0, false },
	{ "ife_lite", 0x13000, 0, 0, false },
	{ "ife_lite_csid", 0x13028, 0, 0, false },
};
#define FAST_RATES              (sizeof(fast_rates) / sizeof(fast_rates[0]))

/* cam=5's boot-args (nokichh's wide_args, :3120-3185, simplified: the sweep, the verify, the
 * lens motor, the crop and the iOS limits are not ported) */
static uint32_t cam_vts = 2768, cam_exp = 2700, cam_gain = 15, cam_mhz = 480;
static uint32_t cam_mmcx, cam_noc = 1, cam_bus, cam_mipi_div = 3, cam_settle = 30, cam_skew;
static uint32_t cam_rate = ~0u;

static bool
pll_up(unsigned n, uint32_t l, uint32_t alpha, uint32_t user, bool *ours)
{
	printf("camera-s: camcc PLL%u: mode %#x opmode %#x l %#x alpha %#x user %#x\n", n, get(&camcc, "PLL mode", PLL_MODE),
	    get(&camcc, "PLL opmode", PLL_OPMODE), get(&camcc, "PLL L", PLL_L_VAL), get(&camcc, "PLL alpha", PLL_ALPHA_VAL),
	    get(&camcc, "PLL user", PLL_USER_CTL));
	if ((get(&camcc, "PLL mode", PLL_MODE) & (PLL_OUTCTRL | PLL_LOCK_DET)) == (PLL_OUTCTRL | PLL_LOCK_DET)) {
		printf("camera-s: camcc PLL%u runs already: left as it is\n", n);
		return (get(&camcc, "PLL L", PLL_L_VAL) & 0xffff) == l;
	}
	if (!put(&camcc, "PLL L", PLL_L_VAL, l | 0x44u << 16 | 0x44u << 24, ~0u) ||
	    !put(&camcc, "PLL alpha", PLL_ALPHA_VAL, alpha, ~0u) ||
	    !put(&camcc, "PLL config ctl", PLL_CONFIG_CTL, 0x20485699, ~0u) ||
	    !put(&camcc, "PLL config ctl U", PLL_CONFIG_CTL_U, 0x00182261, ~0u) ||
	    !put(&camcc, "PLL config ctl U1", PLL_CONFIG_CTL_U1, 0x82aa299c, ~0u) ||
	    !put(&camcc, "PLL test ctl", PLL_TEST_CTL, 0, ~0u) || !put(&camcc, "PLL test ctl U", PLL_TEST_CTL_U, 3, ~0u) ||
	    !put(&camcc, "PLL test ctl U1", PLL_TEST_CTL_U1, 0x9000, ~0u) ||
	    !put(&camcc, "PLL test ctl U2", PLL_TEST_CTL_U2, 0x34, ~0u) ||
	    !put(&camcc, "PLL user", PLL_USER_CTL, user, ~0u) || !put(&camcc, "PLL user U", PLL_USER_CTL_U, 5, ~0u) ||
	    !put(&camcc, "PLL mode", PLL_MODE, get(&camcc, "PLL mode", PLL_MODE) & ~PLL_OUTCTRL, PLL_OUTCTRL) ||
	    !put(&camcc, "PLL opmode", PLL_OPMODE, 0, ~0u)) {
		return false;
	}
	*ours = true;
	if (!put(&camcc, "PLL mode", PLL_MODE, get(&camcc, "PLL mode", PLL_MODE) | PLL_RESET_N, PLL_RESET_N) ||
	    !put(&camcc, "PLL opmode", PLL_OPMODE, 1, ~0u)) {
		return false;
	}
	if (!wait_bits(&camcc, PLL_MODE, PLL_LOCK_DET, PLL_LOCK_DET, 2000)) {
		printf("camera-s: camcc PLL%u does not lock (mode %#x)\n", n, get(&camcc, "PLL mode", PLL_MODE));
		return false;
	}
	if (!put(&camcc, "PLL user", PLL_USER_CTL, get(&camcc, "PLL user", PLL_USER_CTL) | PLL_OUT_MASK, PLL_OUT_MASK) ||
	    !put(&camcc, "PLL mode", PLL_MODE, get(&camcc, "PLL mode", PLL_MODE) | PLL_OUTCTRL, PLL_OUTCTRL)) {
		return false;
	}
	printf("camera-s: camcc PLL%u locked (L %#x alpha %#x): mode %#x user %#x\n", n, l, alpha,
	    get(&camcc, "PLL mode", PLL_MODE), get(&camcc, "PLL user", PLL_USER_CTL));
	return true;
}

static void
pll_down(unsigned n, bool *ours)
{
	if (!*ours) {
		return;
	}
	put(&camcc, "PLL mode", PLL_MODE, get(&camcc, "PLL mode", PLL_MODE) & ~PLL_OUTCTRL, PLL_OUTCTRL);
	put(&camcc, "PLL user", PLL_USER_CTL, get(&camcc, "PLL user", PLL_USER_CTL) & ~PLL_OUT_MASK, PLL_OUT_MASK);
	put(&camcc, "PLL opmode", PLL_OPMODE, 0, ~0u);
	put(&camcc, "PLL mode", PLL_MODE, get(&camcc, "PLL mode", PLL_MODE) & ~PLL_RESET_N, PLL_RESET_N);
	*ours = false;
	printf("camera-s: camcc PLL%u off again\n", n);
}

/* PLL0: 19.2 MHz x 62.5 = 1200 MHz (camcc-sm8650.c's cam_cc_pll0_config; nokichh :2053-2058) */
static bool
pll0_up(void)
{
	return pll_up(0, 0x3e, 0x8000, 0x8400, &pll0_ours);
}

static bool
rcg_set(uint32_t rcg, uint32_t cfg)
{
	if (!put(&camcc, "RCG cfg", rcg + 4, (get(&camcc, "RCG cfg", rcg + 4) & ~0x7ffu) | cfg, 0x7ff) ||
	    !put(&camcc, "RCG cmd", rcg, get(&camcc, "RCG cmd", rcg) | CMD_UPDATE, CMD_UPDATE)) {
		return false;
	}
	return wait_bits(&camcc, rcg, CMD_UPDATE, 0, 500);
}

/* IFE 0 up for the full path (nokichh :2076-2159) */
static bool
ife0_up(void)
{
	announce("IFE 0: PLL3, its root at 466 MHz, its power domain and clocks");
	if (!pll_up(3, 0x30, 0x8aaa, 0x400, &pll3_ours)) {
		give_up("camcc's PLL3");
		return false;
	}
	if (!(get(&camcc, "ife0 GDSC", CAMCC_IFE0_GDSCR) & GDSC_PWR_ON)) {
		if (!put(&camcc, "ife0 GDSC", CAMCC_IFE0_GDSCR, get(&camcc, "ife0 GDSC", CAMCC_IFE0_GDSCR) & ~GDSC_COLLAPSE,
		    GDSC_COLLAPSE)) {
			return false;
		}
		ife0_gdsc_ours = true;
		if (!wait_bits(&camcc, CAMCC_IFE0_GDSCR, GDSC_PWR_ON, GDSC_PWR_ON, 10000)) {
			printf("camera-s: ife_0_gdsc does not come on (%#x)\n", get(&camcc, "ife0 GDSC", CAMCC_IFE0_GDSCR));
			give_up("IFE 0's power domain");
			return false;
		}
	}
	printf("camera-s: ife_0_gdsc %s (%#x)\n", ife0_gdsc_ours ? "switched on" : "was on already",
	    get(&camcc, "ife0 GDSC", CAMCC_IFE0_GDSCR));
	for (unsigned i = 0; i < IFE0_BRANCHES; i++) {
		ife0_branch_ours[i] = !(get(&camcc, ife0_branches[i].name, ife0_branches[i].cbcr) & CBCR_ENABLE);
		if (!block_branch_on2(ife0_branches[i].name, ife0_branches[i].cbcr)) {
			give_up("a clock of IFE 0 or CSID 0 that does not come on");
			return false;
		}
		printf("camera-s:   %-16s %#07x: %#x\n", ife0_branches[i].name, ife0_branches[i].cbcr,
		    get(&camcc, ife0_branches[i].name, ife0_branches[i].cbcr));
	}
	/*
	 * the root on PLL3 only now: an RCG takes a new configuration only while a branch of it runs
	 * (the update stayed pending when it came first on a warm start)
	 */
	ife0_rcg_was = get(&camcc, "ife0 RCG cfg", CAMCC_IFE0_RCG + 4) & 0x7ff;
	ife0_rcg_set = true;
	if (!rcg_set(CAMCC_IFE0_RCG, 6u << 8 | 1)) {
		printf("camera-s:   ife_0 RCG DOES NOT TAKE PLL3 even (cmd %#x cfg %#x)\n", get(&camcc, "ife0 RCG cmd", CAMCC_IFE0_RCG),
		    get(&camcc, "ife0 RCG cfg", CAMCC_IFE0_RCG + 4));
		give_up("IFE 0's root clock");
		return false;
	}
	printf("camera-s:   ife_0 RCG %#07x: cfg %#x (was %#x)\n", CAMCC_IFE0_RCG, get(&camcc, "ife0 RCG cfg", CAMCC_IFE0_RCG + 4),
	    ife0_rcg_was);
	need(&blk_csid0);
	need(&blk_csid_top);
	need(&blk_ife0);
	csid0 = blk_csid0.base;
	cam_csid_top = blk_csid_top.base;
	ife0 = blk_ife0.base;
	lite_csid = cam_csid;
	lite_ife = cam_ife;
	cam_csid = csid0;
	cam_ife = ife0;
	printf("camera-s:   CSID 0 version %#x, CSID top io path 0 %#x, IFE 0 version %#x (bus %#x)\n",
	    *(volatile uint32_t *)cam_csid, *(volatile uint32_t *)cam_csid_top, *(volatile uint32_t *)cam_ife,
	    *(volatile uint32_t *)(cam_ife + BUS));
	return true;
}

static void
ife0_down(void)
{
	if (ife0_rcg_set) {
		(void)rcg_set(CAMCC_IFE0_RCG, ife0_rcg_was);     /* (while its branches still run) */
		ife0_rcg_set = false;
	}
	for (unsigned i = IFE0_BRANCHES; i-- > 0;) {
		if (ife0_branch_ours[i]) {
			put(&camcc, ife0_branches[i].name, ife0_branches[i].cbcr,
			    get(&camcc, ife0_branches[i].name, ife0_branches[i].cbcr) & ~CBCR_ENABLE, CBCR_ENABLE);
			ife0_branch_ours[i] = false;
		}
	}
	if (ife0_gdsc_ours) {
		put(&camcc, "ife0 GDSC", CAMCC_IFE0_GDSCR, get(&camcc, "ife0 GDSC", CAMCC_IFE0_GDSCR) | GDSC_COLLAPSE, GDSC_COLLAPSE);
		ife0_gdsc_ours = false;
		printf("camera-s: ife_0_gdsc switched off again (%#x)\n", get(&camcc, "ife0 GDSC", CAMCC_IFE0_GDSCR));
	}
	pll_down(3, &pll3_ours);
	if (cam_csid == csid0 && csid0 != 0) {
		cam_csid = lite_csid;
		cam_ife = lite_ife;
	}
}

/* the camera's NoC to memory at its most (nokichh :2194-2222): the largest vote is never less than
 * what the display voted through the same DRV, but here it stays opt-in (cam_bus=1): a vote taken
 * back could take a rail from something else voted for through the same channel */
static bool bus_max_voted;

static void
bus_votes_max(void)
{
	static const char *const names[] = { "MM0", "MM1", "SH0", "MC0" };
	uint32_t d = (1u << 30) | (1u << 29) | (0x3fffu << 14) | 0x3fffu;      /* BCM_VOTE(1,1,max,max) */

	if (bus_max_voted) {
		return;
	}
	for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		uint32_t a = rpmh_address(names[i]);

		if (a == 0) {
			printf("camera-s: cmd-db has no BCM %s\n", names[i]);
			continue;
		}
		if (!rpmh_write(1, &a, &d, false)) {
			printf("camera-s: bus BCM %s (RPMh %#x): vote NOT TAKEN\n", names[i], a);
		} else {
			printf("camera-s: bus BCM %s (RPMh %#x): the largest vote, kept\n", names[i], a);
		}
	}
	bus_max_voted = true;
}

/* PLL0, the blocks' roots at their Android rates, CSIPHY's clocks (nokichh :2224-2279) */
static bool
fast_clocks_up(void)
{
	uint32_t cfg = cam_mhz == 400 ? 1u << 8 | 5 : 1u << 8 | 4;

	announce("camcc's PLL0 and the blocks' clocks at their rates");
	/* MMCX: our DRV's vote would replace the display's (see camera_bus_vote): only when cam_mmcx asks,
	 * and then only upward */
	if (cam_mmcx != 0 && cam_mmcx < 8) {
		uint32_t base = rpmh_address("mmcx.lvl"), level = cam_mmcx;

		if (base != 0 && rpmh_write(1, &base, &level, false)) {
			printf("camera-s: MMCX: level %u voted (cam_mmcx; only ever up)\n", cam_mmcx);
		} else {
			printf("camera-s: MMCX: level %u NOT TAKEN\n", cam_mmcx);
		}
	}
	if (cam_bus) {
		bus_votes_max();
	}
	if (!pll0_up()) {
		give_up("camcc's PLL0");
		return false;
	}
	fast_rates[1].rcg = phytimer_rcg[hw->csiphy];   /* (the sensor's PHY timer RCG: nokichh :4239) */
	for (unsigned i = 0; i < FAST_RATES; i++) {
		struct fast_rate *r = &fast_rates[i];
		uint32_t rcg = r->rcg;

		if (r->cfg == 0 || i >= 2) {
			r->cfg = cfg;
		}
		if (i == 0 && !cam_noc) {
			printf("camera-s:   %-14s RCG %#07x: left at %#x (cam_noc=0)\n", r->name, r->rcg,
			    get(&camcc, r->name, r->rcg + 4));
			continue;
		}
		r->was = get(&camcc, r->name, r->rcg + 4) & 0x7ff;
		r->set = true;
		if (!rcg_set(rcg, r->cfg)) {
			printf("camera-s:   %-14s RCG %#07x DOES NOT TAKE cfg %#x (cmd %#x)\n", r->name, r->rcg, r->cfg,
			    get(&camcc, r->name, r->rcg));
			give_up("a root clock that does not take PLL0");
			return false;
		}
		printf("camera-s:   %-14s RCG %#07x: cfg %#x (was %#x)\n", r->name, r->rcg, get(&camcc, r->name, r->rcg + 4), r->was);
	}
	phy_clocks_ours[0] = !(get(&camcc, "csi3phytimer", CAMCC_CSI3PHYTIMER_CBCR) & CBCR_ENABLE);
	phy_clocks_ours[1] = !(get(&camcc, "csiphy", CAMCC_CSIPHY_CBCR) & CBCR_ENABLE);
	if (!block_branch_on2("csi3phytimer", CAMCC_CSI3PHYTIMER_CBCR) ||
	    !block_branch_on2("csiphy", CAMCC_CSIPHY_CBCR)) {
		give_up("CSIPHY's clocks");
		return false;
	}
	printf("camera-s: csi3phytimer %#x, csiphy %#x\n", get(&camcc, "csi3phytimer", CAMCC_CSI3PHYTIMER_CBCR),
	    get(&camcc, "csiphy", CAMCC_CSIPHY_CBCR));
	return true;
}

/* back to the crystal, PLL0 off if it was ours (blocks_down() calls it) */
static void
fast_clocks_down(void)
{
	ife0_down();
	if (phy_clocks_ours[1]) {
		put(&camcc, "csiphy", CAMCC_CSIPHY_CBCR, get(&camcc, "csiphy", CAMCC_CSIPHY_CBCR) & ~CBCR_ENABLE, CBCR_ENABLE);
		phy_clocks_ours[1] = false;
	}
	if (phy_clocks_ours[0]) {
		put(&camcc, "csi3phytimer", CAMCC_CSI3PHYTIMER_CBCR,
		    get(&camcc, "csi3phytimer", CAMCC_CSI3PHYTIMER_CBCR) & ~CBCR_ENABLE, CBCR_ENABLE);
		phy_clocks_ours[0] = false;
	}
	for (unsigned i = FAST_RATES; i-- > 0;) {
		if (fast_rates[i].set) {
			(void)rcg_set(fast_rates[i].rcg, fast_rates[i].was);
			fast_rates[i].set = false;
		}
	}
	if (pll0_ours) {
		pll_down(0, &pll0_ours);
		printf("camera-s: the roots back at the crystal\n");
	}
}

/* ---- the sensor's CSIPHY -------------------------------------------------------------------------- */

/* one register written, with its delay (nokichh's phy_table, :2306-2316) */
struct phy_write {
	uint32_t address, data, delay_us;
};

static void
phy_table(const struct phy_write *t, unsigned n)
{
	for (unsigned i = 0; i < n; i++) {
		*(volatile uint32_t *)(csiphy + t[i].address) = t[i].data;
		__asm__ volatile ("dsb sy");
		if (t[i].delay_us) {
			spin_us(t[i].delay_us);
		}
	}
}

/*
 * D-PHY, four data lanes and the clock lane (the ultra-wide's and the telephoto's S5KJN1), as
 * cam_csiphy_config_dev() does it with csiphy_v2_2_0 (cam_csiphy_2_2_0_hwreg.h), not combo
 * (nokichh :2352-2381)
 */
static const struct phy_write csiphy_2ph[] = {
	{ 0x0e94, 0x00, 0 }, { 0x0ea0, 0x00, 0 }, { 0x0e90, 0x0f, 0 }, { 0x0e98, 0x08, 0 }, { 0x0e94, 0x07, 209 },
	{ 0x0094, 0x00, 0 }, { 0x00a0, 0x00, 0 }, { 0x0090, 0x0f, 0 }, { 0x0098, 0x08, 0 }, { 0x0094, 0x07, 209 },
	{ 0x0494, 0x00, 0 }, { 0x04a0, 0x00, 0 }, { 0x0490, 0x0f, 0 }, { 0x0498, 0x08, 0 }, { 0x0494, 0x07, 209 },
	{ 0x0894, 0x00, 0 }, { 0x08a0, 0x00, 0 }, { 0x0890, 0x0f, 0 }, { 0x0898, 0x08, 0 }, { 0x0894, 0x07, 209 },
	{ 0x0c94, 0x00, 0 }, { 0x0ca0, 0x00, 0 }, { 0x0c90, 0x0f, 0 }, { 0x0c98, 0x08, 0 }, { 0x0c94, 0x07, 209 },
	{ 0x0e30, 0x00, 0 }, { 0x0e28, 0x04, 0 }, { 0x0e00, 0x80, 0 }, { 0x0e0c, 0xff, 0 }, { 0x0e38, 0x1f, 0 },
	{ 0x0e2c, 0x01, 0 }, { 0x0e34, 0x0f, 0 }, { 0x0e1c, 0x0a, 0 }, { 0x0e14, 0x60, 0 }, { 0x0e3c, 0xb8, 0 },
	{ 0x0e04, 0x0c, 0 }, { 0x0e20, 0x00, 0 }, { 0x0e08, 0xff, 0 }, { 0x0e10, 0x52, 0 },
};
/* each data lane's (at 0x400 x lane; 0xff at 0x08: the settle count) */
static const struct phy_write csiphy_2ph_lane[] = {
	{ 0x0030, 0x00, 0 }, { 0x0000, 0x8e, 0 }, { 0x0038, 0xfe, 0 }, { 0x002c, 0x01, 0 }, { 0x0034, 0x0f, 0 },
	{ 0x001c, 0x0a, 0 }, { 0x0014, 0x60, 0 }, { 0x003c, 0xb8, 0 }, { 0x0004, 0x0c, 0 }, { 0x0020, 0x00, 0 },
	{ 0x0008, 0xff, 0 }, { 0x0010, 0x52, 0 },
};
static const struct phy_write csiphy_2ph_skew[] = {
	{ 0x0094, 0xd7, 0 }, { 0x005c, 0x04, 0 }, { 0x0060, 0xbd, 0 }, { 0x0064, 0x7f, 0 },
};

/*
 * C-PHY (the wide's OVX9000): the trios' table (csiphy_3ph) and the data rate's table (phy_rates)
 * are nokichh's shennong_ovx9000.h (included at shennong_camera.c:82-84), used at :2453-2472 --
 * PLACEHOLDERS below (the file is not in this tree; the wide's rate is 3.5 Gsps a trio, its output
 * pixel clock 2394000000 x 10 bits / 3). The D-PHY tables above are complete in nokichh's .c.
 */
struct phy_rate {
	const char *    name;
	uint32_t        centi_gsps;
	const struct phy_write *table;
	unsigned        count;
};
static const struct phy_rate phy_rates[] = {
	{ "PLACEHOLDER (from nokichh's shennong_ovx9000.h)", 350, NULL, 0 },   /* 3.5 Gsps a trio: the wide's rate */
};
#define PHY_RATES               (sizeof(phy_rates) / sizeof(phy_rates[0]))
/* the three-phase common registers and the interrupt masks (also shennong_ovx9000.h) */
static const struct phy_write csiphy_3ph[] = { };   /* PLACEHOLDER: nokichh :2471 (the three-phase common registers) */
static const struct phy_write csiphy_irq_masks[] = { { 0, 0, 0 } };   /* PLACEHOLDER: nokichh :2437, 2472 */

/* the PHY's tables tried from the one Android would pick (the first not below the rate) on
 * (nokichh :2486-2514) */
static unsigned rate_order[PHY_RATES];

static void
rate_order_make(void)
{
	unsigned target = 350 / (cam_mipi_div ? cam_mipi_div : 1), n = 0;
	bool used[PHY_RATES] = { false };

	if (cam_rate < PHY_RATES) {
		rate_order[n++] = cam_rate;
		used[cam_rate] = true;
	}
	while (n < PHY_RATES) {
		unsigned best = PHY_RATES, best_d = ~0u;

		for (unsigned r = 0; r < PHY_RATES; r++) {
			unsigned c = phy_rates[r].centi_gsps, d = c >= target ? c - target : (target - c) * 4 + 1;

			if (!used[r] && d < best_d) {
				best = r;
				best_d = d;
			}
		}
		used[best] = true;
		rate_order[n++] = best;
	}
}

static bool
csiphy_program_dphy(unsigned settle)
{
	printf("camera-s: CSIPHY %u: four D-PHY lanes, settle count %u%s\n", hw->csiphy, settle, cam_skew ? ", skew calibration" : "");
	for (unsigned i = 0; i < 11; i++) {
		*(volatile uint32_t *)(csiphy + PHY_IRQ_CLEAR(i)) = *(volatile uint32_t *)(csiphy + PHY_IRQ_STATUS(i));
	}
	*(volatile uint32_t *)(csiphy + PHY_IRQ_CMD) = 1;
	spin_us(2);
	*(volatile uint32_t *)(csiphy + PHY_IRQ_CMD) = 0;
	*(volatile uint32_t *)(csiphy + PHY_RESET) = 1;                      /* reset enter */
	spin_us(2);
	phy_running = true;
	*(volatile uint32_t *)(csiphy + PHY_LANE_ENABLE) = PHY_LANES_DPHY_4;
	*(volatile uint32_t *)(csiphy + 0x1084) = 0;
	*(volatile uint32_t *)(csiphy + 0x108c) = 0;
	spin_us(1);
	*(volatile uint32_t *)(csiphy + 0x101c) = 0x7a;
	*(volatile uint32_t *)(csiphy + 0x1018) = 1;
	for (unsigned i = 0; i < sizeof(csiphy_2ph) / sizeof(csiphy_2ph[0]); i++) {
		*(volatile uint32_t *)(csiphy + csiphy_2ph[i].address) =
		    csiphy_2ph[i].address == 0x0e08 ? (cam_settle & 0xff) : csiphy_2ph[i].data;
		__asm__ volatile ("dsb sy");
		if (csiphy_2ph[i].delay_us) {
			spin_us(csiphy_2ph[i].delay_us);
		}
	}
	for (unsigned lane = 0; lane < 4; lane++) {
		for (unsigned i = 0; i < sizeof(csiphy_2ph_lane) / sizeof(csiphy_2ph_lane[0]); i++) {
			const struct phy_write *w = &csiphy_2ph_lane[i];

			*(volatile uint32_t *)(csiphy + 0x400 * lane + w->address) = w->address == 0x0008 ? (cam_settle & 0xff) : w->data;
		}
	}
	for (unsigned lane = 0; cam_skew && lane < 4; lane++) {
		for (unsigned i = 0; i < sizeof(csiphy_2ph_skew) / sizeof(csiphy_2ph_skew[0]); i++) {
			*(volatile uint32_t *)(csiphy + 0x400 * lane + csiphy_2ph_skew[i].address) = csiphy_2ph_skew[i].data;
		}
	}
	__asm__ volatile ("dsb sy");
	if (csiphy_irq_masks[0].address != 0) {
		phy_table(csiphy_irq_masks, sizeof(csiphy_irq_masks) / sizeof(csiphy_irq_masks[0]));
	}
	*(volatile uint32_t *)(csiphy + PHY_RESET) = 0x02;                   /* out of reset, two-phase */
	spin_us(100);
	return true;
}

static bool
csiphy_program_cphy(unsigned rate, unsigned settle)
{
	if (phy_rates[rate].count == 0) {
		printf("camera-s: CSIPHY %u: C-PHY table %s is a placeholder (nokichh's shennong_ovx9000.h is not in "
		    "this tree): nothing programmed\n", hw->csiphy, phy_rates[rate].name);
		give_up("the CSIPHY's C-PHY tables");
		return false;
	}
	printf("camera-s: CSIPHY %u: three C-PHY trios at %s Gsps\n", hw->csiphy, phy_rates[rate].name);
	for (unsigned i = 0; i < 11; i++) {
		*(volatile uint32_t *)(csiphy + PHY_IRQ_CLEAR(i)) = *(volatile uint32_t *)(csiphy + PHY_IRQ_STATUS(i));
	}
	*(volatile uint32_t *)(csiphy + PHY_IRQ_CMD) = 1;
	spin_us(2);
	*(volatile uint32_t *)(csiphy + PHY_IRQ_CMD) = 0;
	*(volatile uint32_t *)(csiphy + PHY_RESET) = 1;                      /* reset enter */
	spin_us(2);
	phy_running = true;
	*(volatile uint32_t *)(csiphy + PHY_LANE_ENABLE) = PHY_LANES_CPHY_012;
	/* the common registers */
	*(volatile uint32_t *)(csiphy + 0x1084) = 0;
	*(volatile uint32_t *)(csiphy + 0x108c) = 0;
	spin_us(1);
	*(volatile uint32_t *)(csiphy + 0x101c) = 0x7a;
	*(volatile uint32_t *)(csiphy + 0x1018) = 1;
	phy_table(phy_rates[rate].table, phy_rates[rate].count);
	phy_table(csiphy_3ph, sizeof(csiphy_3ph) / sizeof(csiphy_3ph[0]));
	if (csiphy_irq_masks[0].address != 0) {
		phy_table(csiphy_irq_masks, sizeof(csiphy_irq_masks) / sizeof(csiphy_irq_masks[0]));
	}
	*(volatile uint32_t *)(csiphy + PHY_RESET) = 0x0e;                   /* out of reset, three-phase */
	spin_us(3048);
	return true;
}

/* the PHY's supplies (csi-vdd-1p2: ldoi3 1.2 V, csi-vdd-0p9: ldoi2 0.88..0.912 V in the device
 * tree): shared with the display's DSI PHY, so voted at the top of their range and never taken back
 * (nokichh :2516-2532) */
static bool
csiphy_start(bool cphy, unsigned rate, unsigned settle)
{
	announce("CSIPHY: its supplies and its lanes");
	if (!vrm_vote("ldoi3", 1200, true, false) || !vrm_vote("ldoi2", 912, true, false)) {
		give_up("CSIPHY's supplies");
		return false;
	}
	spin_us(100);
	if (csiphy == 0) {
		csiphy = ml_io_map(CSIPHY_PHYS(hw->csiphy), 0x2000);
	}
	if (cphy) {
		return csiphy_program_cphy(rate, settle);
	}
	return csiphy_program_dphy(settle);
}

/* (capture_down() calls it) */
static void
csiphy_down(void)
{
	if (!phy_running || csiphy == 0) {
		return;
	}
	*(volatile uint32_t *)(csiphy + PHY_RESET) = 1;
	*(volatile uint32_t *)(csiphy + PHY_LANE_ENABLE) = 0;
	*(volatile uint32_t *)(csiphy + 0x1084) = 0;
	*(volatile uint32_t *)(csiphy + 0x108c) = 0;
	*(volatile uint32_t *)(csiphy + 0x101c) = 0;
	*(volatile uint32_t *)(csiphy + 0x1018) = 0;
	phy_running = false;
	printf("camera-s: CSIPHY %u: reset, lanes off\n", hw->csiphy);
}

/* ---- the sensor's registers for the stream (nokichh :2758-2824, adapted to the local tables) ----- */

/* the exposure and the MIPI rate, the sensor's way (nokichh's sensor_start's extra[] :2762-2769 for
 * the wide, :2701-2705 for the S5KJN1): REGS_OV16 (OmniVision, 16-bit addresses: VTS 0x380e/f,
 * exposure 0x3501/2, gain 0x3508/9, the mode's width 0x3808/9, hold 0x3208) or REGS_SMIA (frame
 * length 0x0340, coarse integration 0x0202, analog gain 0x0204, hold 0x0104) */
static bool
exposure_write(uint32_t vts, uint32_t exp, uint32_t gain, uint32_t width)
{
	bool ok = true;

	if (hw->regs == REGS_OV16) {
		uint8_t w[6][3] = { { 0x38, 0x0e, (uint8_t)(vts >> 8) }, { 0x38, 0x0f, (uint8_t)vts },
		                    { 0x35, 0x01, (uint8_t)(exp >> 8) }, { 0x35, 0x02, (uint8_t)exp },
		                    { 0x38, 0x08, width != 0 ? (uint8_t)(width >> 8) : 0 },
		                    { 0x38, 0x09, width != 0 ? (uint8_t)width : 0 } };

		for (unsigned i = 0; i < 6; i++) {
			uint8_t bytes[3] = { w[i][0], w[i][1], w[i][2] };

			ok = i2c_transfer(&cci_bus, sensor_address(), bytes, 3, NULL, 0) && ok;
		}
		/* 0x3508/0x3509: the analog gain, 0x100 is 1x */
		{
			uint8_t bytes[3] = { 0x35, 0x08, (uint8_t)(gain >> 8 & 0x1f) };

			ok = i2c_transfer(&cci_bus, sensor_address(), bytes, 3, NULL, 0) && ok;
		}
		{
			uint8_t bytes[3] = { 0x35, 0x09, (uint8_t)gain };

			ok = i2c_transfer(&cci_bus, sensor_address(), bytes, 3, NULL, 0) && ok;
		}
	} else {
		uint16_t regs[3] = { 0x0340, 0x0202, 0x0204 };
		uint16_t vals[3] = { (uint16_t)vts, (uint16_t)exp, (uint16_t)(gain < 0x20 ? 0x20 : gain > 0x200 ? 0x200 : gain) };

		for (unsigned i = 0; i < 3; i++) {
			uint8_t bytes[4] = { (uint8_t)(regs[i] >> 8), (uint8_t)regs[i], (uint8_t)(vals[i] >> 8), (uint8_t)vals[i] };

			ok = i2c_transfer(&cci_bus, sensor_address(), bytes, 4, NULL, 0) && ok;
		}
	}
	if (!ok) {
		give_up("a sensor write nobody acknowledged (the exposure)");
		return false;
	}
	printf("camera-s: the exposure: frame length %u, exposure %u, gain %#x\n", vts, exp, gain);
	return true;
}

/* the sensor's MIPI rate: its PLL1 (0x0303 pre-divider, 0x0304/0x0305 multiplier 729: 19.2 MHz x 729
 * / 4 = 3.4992 Gsps a trio) divided by cam_mipi_div, the timing unit 0x4837 growing with it
 * (nokichh :2480-2487) */
static bool
mipi_write(uint32_t div)
{
	uint8_t hi[3] = { 0x03, 0x04, (uint8_t)((729 / div) >> 8) }, lo[3] = { 0x03, 0x05, (uint8_t)(729 / div) };
	uint8_t unit[3] = { 0x48, 0x37, (uint8_t)(4 * div) };

	if (!i2c_transfer(&cci_bus, sensor_address(), hi, 3, NULL, 0) ||
	    !i2c_transfer(&cci_bus, sensor_address(), lo, 3, NULL, 0) ||
	    !i2c_transfer(&cci_bus, sensor_address(), unit, 3, NULL, 0)) {
		give_up("a sensor write nobody acknowledged (the MIPI rate)");
		return false;
	}
	printf("camera-s: the MIPI rate: multiplier %u (729 / %u), timing unit %u\n", 729 / div, div, 4 * div);
	return true;
}

/* the sensor up and streaming (nokichh's sensor_start, adapted: its tables come from fw/ here) */
static bool
sensor_start(const struct ctab_mode *mode, const char *res)
{
	uint32_t vts = cam_vts, exp = cam_exp, gain = hw->regs == REGS_SMIA ? 0x20 : cam_gain;

	if (hw->regs == REGS_SMIA && cam_gain == 15) {
		gain = 0x20;             /* (the S5KJN1's analog gain: 0x20 is 1x) */
	}
	if (!power_up()) {
		give_up("the sensor's power-up");
		return false;
	}
	if (!read_chip_id()) {
		give_up("the sensor is not there");
		return false;
	}
	if (!sensor_table("init") || !sensor_table(res)) {
		give_up("the sensor's tables");
		return false;
	}
	if (!exposure_write(vts, exp, gain, mode->width) || !mipi_write(cam_mipi_div)) {
		return false;
	}
	if (!sensor_table("on")) {
		give_up("the sensor's stream on");
		return false;
	}
	{
		uint8_t streaming = 0;

		(void)i2c_transfer(&cci_bus, sensor_address(), (uint8_t[]){ 0x01, 0x00 }, 2, &streaming, 1);
		printf("camera-s: the %s sensor streaming (0x0100 reads %#x)\n", hw->name, streaming);
	}
	return true;
}

/* cam=5's mode (set by capture_sensor, read by full_path_regs) */
static const struct ctab_mode *sensor_mode;
static uint32_t sensor_mode_n, mode_height;

/* IFE 0's and CSID 0's places for the full path (nokichh :3090-3118) */
static void
full_path_regs(void)
{
	if (!full_path) {
		return;
	}
	/* IFE 0's bus and its RDI 0's write master (client 23), top registers (cam_vfe880.h), line
	 * mode for the S5KJN1 (its picture's lines; the wide's mode sends two streams on VC 1, so it
	 * stays in frame mode) */
	ife_bus = 0xc00;
	ife_wm = 0x2500;
	ife_wm_status = 0x78;
	ife_top[0] = 0x44;
	ife_top[1] = 0x48;
	ife_top[2] = 0x54;
	ife_top[3] = 0x58;
	ife_top[4] = 0x64;
	wm_lines = hw->regs == REGS_SMIA ? mode_height : 0;
	(void)PE_parse_boot_argn("cam_lines", &wm_lines, sizeof(wm_lines));
	buf_done_rdi0 = ~0u;
}

/* cam=5: frames of the sensor through its CSIPHY, CSID and IFE into memory (nokichh :3187-3284) */
static void
capture_sensor(void)
{
	uint32_t stride, frame_bytes, lanes, lane_map, rx_cfg0;
	struct cam_header *h;
	const uint8_t *p;
	unsigned done = 0;
	char res[8];
	bool cphy;

	if (ctab == NULL && !ctab_load(hw->tab) && (hw->tab2 == NULL || !ctab_load(hw->tab2))) {
		printf("camera-s: done\n");
		return;
	}

	/* the mode: cam_mode=N, or the one with the fewest pixels */
	sensor_mode_n = 0;
	for (uint32_t m = 1; m < ctab->modes; m++) {
		if ((uint64_t)ctab_modes[m].width * ctab_modes[m].height <
		    (uint64_t)ctab_modes[sensor_mode_n].width * ctab_modes[sensor_mode_n].height) {
			sensor_mode_n = m;
		}
	}
	(void)PE_parse_boot_argn("cam_mode", &sensor_mode_n, sizeof(sensor_mode_n));
	if (sensor_mode_n >= ctab->modes) {
		printf("camera-s: mode %u: not one of %u modes\n", sensor_mode_n, ctab->modes);
		return;
	}
	sensor_mode = &ctab_modes[sensor_mode_n];
	mode_height = sensor_mode->height;
	cam_vts = sensor_mode->frame_length;      /* (the mode's own frame length) */
	cam_exp = cam_vts / 2;
	lanes = sensor_mode->lanes;
	lane_map = ctab->lane_assign & ((1u << (4 * lanes)) - 1);
	cphy = sensor_mode->cphy != 0;
	stride = wm_stride = (sensor_mode->width * 10 / 8 + 15) & ~15u;
	(void)PE_parse_boot_argn("cam_vts", &cam_vts, sizeof(cam_vts));
	(void)PE_parse_boot_argn("cam_exp", &cam_exp, sizeof(cam_exp));
	(void)PE_parse_boot_argn("cam_gain", &cam_gain, sizeof(cam_gain));
	(void)PE_parse_boot_argn("cam_mhz", &cam_mhz, sizeof(cam_mhz));
	(void)PE_parse_boot_argn("cam_mipi_div", &cam_mipi_div, sizeof(cam_mipi_div));
	(void)PE_parse_boot_argn("cam_settle", &cam_settle, sizeof(cam_settle));
	(void)PE_parse_boot_argn("cam_skew", &cam_skew, sizeof(cam_skew));
	(void)PE_parse_boot_argn("cam_noc", &cam_noc, sizeof(cam_noc));
	(void)PE_parse_boot_argn("cam_bus", &cam_bus, sizeof(cam_bus));
	(void)PE_parse_boot_argn("cam_rec", &cam_rec, sizeof(cam_rec));
	(void)PE_parse_boot_argn("cam_vc", &cam_vc, sizeof(cam_vc));
	(void)PE_parse_boot_argn("cam_epd", &cam_epd, sizeof(cam_epd));
	(void)PE_parse_boot_argn("cam_rate", &cam_rate, sizeof(cam_rate));
	cam_mipi_div = cam_mipi_div < 1 ? 1 : cam_mipi_div > 8 ? 8 : cam_mipi_div;
	cam_settle = cam_settle == 0 ? sensor_mode->settle : cam_settle;
	rate_order_make();
	/* the CSID's RX from the sensor's PHY: three lanes, lane map 0x210, PHY_NUM_SEL the PHY's
	 * number + 1, PHY_TYPE_SEL 1 (C-PHY); or four D-PHY lanes (nokichh :1688-1692) */
	rx_cfg0 = cphy ? 2u | lane_map << 4 | (hw->csiphy + 1) << 20 | 1u << 24 :
	    3u | lane_map << 4 | (hw->csiphy + 1) << 20;
	snprintf(res, sizeof(res), "res%u", sensor_mode_n);
	buf_lines = mode_height;
	frame_bytes = stride * buf_lines;
	if (!frames_alloc(sensor_mode->width, buf_lines, stride, hw->name, hw->bayer)) {
		return;
	}
	if (!blocks_clocks_up()) {
		return;
	}
	{
		uint32_t full = 1;

		(void)PE_parse_boot_argn("cam_full", &full, sizeof(full));
		full_path = full != 0;
	}
	full_path_regs();
	if (!(fast_clocks_up() && (!full_path || ife0_up()) && smmu_up() && csid_reset() &&
	    ife_config(FRAME_ADDRESSES + CAM_HEADER_BYTES, frame_bytes) &&
	    csid_config(rx_cfg0, 0) && csiphy_start(cphy, rate_order[0], cam_settle))) {
		show_paths("at the fault");
		blocks_down();
		return;
	}
	show_paths("configured");
	if (!sensor_start(sensor_mode, res)) {
		(void)sensor_table("off");
		power_down();
		blocks_down();
		return;
	}
	h = (struct cam_header *)frames;
	for (unsigned ms = 0; ms < 2000; ms += 50) {
		uint32_t buf = *(volatile uint32_t *)(cam_csid + CSID_BUF_DONE_STATUS);

		delay_for_interval(50, NSEC_PER_MSEC);
		if (buf & BUF_DONE_RDI0) {
			done++;
			printf("camera-s: RDI 0's buffer done after %u ms (%u; status %#x)\n", ms + 50, done, buf);
			*(volatile uint32_t *)(cam_csid + CSID_BUF_DONE_CLEAR) = BUF_DONE_RDI0;
			*(volatile uint32_t *)(cam_csid + CSID_IRQ_CMD) = 1;
			if (done == 3) {
				break;
			}
		}
		if (ms % 500 == 0) {
			show_paths("streaming");
		}
	}
	show_paths("after the frames");
	(void)sensor_table("off");
	power_down();
	smmu_faults();
	blocks_down();
	flush_range(frames, CAM_HEADER_BYTES + frame_bytes, true);
	h->frames = done != 0 ? 1 : 0;
	h->last = 0;
	p = (const uint8_t *)(frames + CAM_HEADER_BYTES);
	printf("camera-s: the frame's first bytes: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x; at its middle: %02x %02x %02x %02x "
	    "(0x5a: not written) -- buffers done: %u\n", p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9],
	    p[frame_bytes / 2], p[frame_bytes / 2 + 1], p[frame_bytes / 2 + 2], p[frame_bytes / 2 + 3], done);
	if (p[0] != 0x5a || p[1] != 0x5a) {
		h->frames = 1;
	}
	flush_range(frames, CAM_HEADER_BYTES, false);
}

/* ---- cam=1: a look, reading only ------------------------------------------------------------------ */

static void
look(void)
{
	show_pin(hw->reset, "the sensor's reset");
	show_pin(hw->mclk_pin, "the sensor's MCLK");
	show_pin(hw->sda, "the sensor's data");
	show_pin(hw->scl, "the sensor's clock");
	if (hw->vana.kind == SUPPLY_GPIO) {
		show_pin(hw->vana.gpio, "the sensor's VANA switch");
	}
}

/* ---- the thread ----------------------------------------------------------------------------------- */

static void
select_sensor(unsigned i)
{
	hw = &sensors[i];
	cci_bus.sda = hw->sda;
	cci_bus.scl = hw->scl;
	ctab = NULL;
}

static void
camera_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t secs = 20, flag = 0;
	char which[16] = "";

	(void)PE_parse_boot_argn("cam_after", &secs, sizeof(secs));
	if (PE_parse_boot_argn("cam_cn0", &flag, sizeof(flag))) {
		cn0_vote = flag != 0;
	}
	if (PE_parse_boot_argn("cam_verify", &flag, sizeof(flag))) {
		sensor_verify = flag != 0;
	}
	select_sensor(0);       /* the wide sensor; cam_sensor= picks another */
	if (PE_parse_boot_arg_str("cam_sensor", which, sizeof(which))) {
		for (unsigned i = 0; i < sizeof(sensors) / sizeof(sensors[0]); i++) {
			if (strncmp(which, sensors[i].name, strlen(which)) == 0) {
				select_sensor(i);
			}
		}
	}
	delay_for_interval(secs, NSEC_PER_SEC);     /* (the system up first: nothing else is on these buses then) */
	if (level == 1) {
		step = 1;
		announce("a look, reading only: the sensor's pins");
		look();
		step = 2;
		announce("the sensor's tables from fw/ of the small image");
		for (unsigned i = 0; i < sizeof(sensors) / sizeof(sensors[0]); i++) {
			select_sensor(i);
			if (ctab_load(hw->tab) || (hw->tab2 != NULL && ctab_load(hw->tab2))) {
				uint32_t n = *(const uint32_t *)ctab_tables;

				printf("camera-s: the %s sensor: %u tables\n", hw->name, n);
			}
		}
		printf("camera-s: done\n");
		thread_terminate(current_thread());
	}
	/* cam=3: the camera's blocks up to their clocks, their versions read */
	if (level == 3) {
		step = 1;
		announce("the camera's blocks: the top power domain and their clocks at 19.2 MHz");
		blocks_look();
		printf("camera-s: done\n");
		thread_terminate(current_thread());
	}
	/* cam=4: TPG 0's colour bars through CSID-lite 0's RDI 0 and IFE-lite 0 into memory */
	if (level == 4) {
		step = 1;
		announce("the test pattern generator's frames into memory (xl camera gets them)");
		capture_tpg();
		printf("camera-s: done\n");
		thread_terminate(current_thread());
	}
	/* cam=5: the sensor's own frames that way */
	if (level == 5) {
		step = 1;
		announce("the sensor's frames through its CSIPHY, CSID and IFE into memory (xl camera gets them)");
		capture_sensor();
		printf("camera-s: done\n");
		thread_terminate(current_thread());
	}
	/* cam=2: powered up, its chip ID read, powered down */
	step = 1;
	announce("load the sensor's tables");
	if (!ctab_load(hw->tab) && (hw->tab2 == NULL || !ctab_load(hw->tab2))) {
		power_down();
		printf("camera-s: done\n");
		thread_terminate(current_thread());
	}
	step = 2;
	announce("power the sensor up as its module file powers it");
	if (!power_up()) {
		power_down();
		printf("camera-s: done\n");
		thread_terminate(current_thread());
	}
	step = 3;
	announce("read the sensor's chip ID");
	(void)read_chip_id();
	step = 4;
	announce("power the sensor down again");
	power_down();
	printf("camera-s: done\n");
	thread_terminate(current_thread());
}

void
hakios_camera_init(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("cam", &level, sizeof(level)) || level == 0) {
		return;
	}
	level = level > 5 ? 5 : level;
	if (kernel_thread_start(camera_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

void
hakios_camera_quiesce(void)
{
	if (level < 2) {
		return;
	}
	broken = false;
	power_down();
	blocks_down();       /* (cam=4/5: the paths, the SMMU, the blocks' clocks, the top power domain) */
}
