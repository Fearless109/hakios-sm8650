/*
 * The Xiaomi 14 Pro's (shennong) display: the panel's timing, and its brightness.
 *
 * The panel is a command-mode OLED (1440 x 3200, up to 120 Hz, DSC) that the UEFI firmware has
 * already initialized and left running by the time XNU starts: nothing here initializes it.
 * What is missing in this kernel is the way to *talk* to it afterwards -- the DSI controller's
 * command path -- and the two things that use it: the panel's refresh timing, and its brightness.
 * Both are ported from the finished shennong reference (ShennongBacklight.cpp and the panel part
 * of its MiniIOMobileFramebuffer.cpp).
 *
 * The DSI controller is left by the firmware able to send commands (enabled, command mode,
 * commands from memory, triggered by software: fb_probe=16 of the reference, 28 October). A
 * command is a packet written into a page of the display's reserved memory (the splash region),
 * whose physical address the controller's DMA is given; the controller reads it and sends it to
 * the panel. The memory must be inside the display's reserved region: from a page of the kernel's
 * own the first command was never sent and the panel got no frame after it (reference, 28
 * October). The splash region is 0x2b00000 bytes from 0xfc400000, of which the framebuffer is the
 * first 0x1194000: the last page is the timing commands', the one before it the brightness's.
 *
 * The registers are shared by every sender (one command DMA), so all sends are under one lock.
 *
 *   fb_panel_hz=120|90|60|40|30   set the panel's refresh timing (the device tree's timing-switch commands)
 *   fb_panel_test=S     S seconds after start, try every timing the panel has, 3 s each, and say
 *                       which rates the interface then sends (watch the screen: a timing that
 *                       flickers or tears is seen, not measured)
 *   bright=1            publish AppleARMBacklight, and set the panel's brightness from Darwin's
 *   bright=2            ... and a line for every level sent
 *   bright_max=N        the panel's level at Darwin's full brightness (default 2866; at most 4095,
 *                       the panel's high brightness mode, for sunlight)
 *   bright_way=N        how the level is sent (default 0: DCS 0x51, high byte first, low power);
 *                       1 the same in high speed, 2 0x53 0x20 before it, 3 the low byte first,
 *                       4 0x51 with six bytes, 5 the panel's page 0 chosen before it
 *   bright_test=S       S seconds after start, every way in turn, the panel brightest and dimmest
 *                       2 s each, twice (watch the screen)
 *   bright_auto=0       the light sensor does not move the level (default: it does, once it has a reading)
 *
 * Auto-brightness: the sensors driver owns the light (hakios_als_mlux(), sys/hakios.sensors.h,
 * devices/shennong/drivers/sensors) and hands each reading to hakios_display_auto_brightness()
 * below, which maps it onto the level by the reference's curve (ShennongBacklight.cpp's
 * bright_auto) and fades to it.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/proc.h>
#include <sys/systm.h>

extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

/* ---- the DSI controller's command path ---------------------------------------------------------------------- */

#define DSI0                    0x0ae94000      /* the first DSI controller (Linux's dsi.xml, 6G) */
#define DSI_CTRL                0x004
#define DSI_CMD_DMA_CTRL        0x03c
#define DSI_DMA_BASE            0x048
#define DSI_DMA_LEN             0x04c
#define DSI_ACK_ERR_STATUS      0x068
#define DSI_TRIG_CTRL           0x084
#define DSI_TRIG_DMA            0x090
#define DSI_INTR_CTRL           0x110           /* bit 0: a command sent (written 1 to clear) */

#define INTF1                   0x0ae36000      /* the first DSI's interface (dt: qcom,sde-intf-off 0x36000) */
#define INTF_FRAME_COUNT        0x0ac           /* frames sent to the panel, by the interface */

/*
 * The panel command pages: the splash region's (dt: reserved-memory/splash_region at 0xfc400000,
 * 0x2b00000 bytes) last two pages. The brightness's below the timing's, as in the reference.
 */
#define SPLASH_BASE             0xfc400000u
#define SPLASH_SIZE             0x02b00000u
#define PANEL_COMMAND_PAGE      (SPLASH_BASE + SPLASH_SIZE - 0x1000u)
#define BL_COMMAND_PAGE         (SPLASH_BASE + SPLASH_SIZE - 0x2000u)

/* The display's clocks, checked (never changed) before the interface is read: see frameCounter(). */
#define GCC_DISP_AHB            0x00127004      /* GCC's bus clock of the display's clock controller: bit 0 */
#define DISPCC                  0x0af00000      /* the display's clock controller (dt: clock-controller@af00000) */
#define DISPCC_SIZE             0x10000
#define DISPCC_MDSS_GDSCR       0x9000          /* ... the display block's power switch: bit 31 on */
#define DISPCC_MDSS_AHB_CBCR    0x80a4          /* ... the bus clock of its registers: bit 31 off */

static IOLock * gDSILock;

static void
dsiLock(void)
{
	if (gDSILock != NULL) {
		IOLockLock(gDSILock);
	}
}

static void
dsiUnlock(void)
{
	if (gDSILock != NULL) {
		IOLockUnlock(gDSILock);
	}
}

/* the first DSI's frame counter, where it can be read without harm (its clocks running); NULL where not */
static volatile uint32_t *
frameCounter(void)
{
	static volatile uint32_t * intf;
	static bool looked;

	if (!looked) {
		volatile uint32_t * gcc = (volatile uint32_t *) ml_io_map(GCC_DISP_AHB & ~0xfffu, 0x1000);
		volatile uint32_t * dispcc = (volatile uint32_t *) ml_io_map(DISPCC, DISPCC_SIZE);

		looked = true;
		if (gcc == NULL || dispcc == NULL) {
			IOLog("hakios-display: the display's clock registers could not be mapped: commands go when they come\n");
		} else if (!(gcc[(GCC_DISP_AHB & 0xfffu) / 4] & 1)) {
			IOLog("hakios-display: the display's bus clock is off (gcc 0x127004): commands go when they come\n");
		} else if (!(dispcc[DISPCC_MDSS_GDSCR / 4] & 1u << 31)) {
			IOLog("hakios-display: the display block has no power (dispcc 0x9000): commands go when they come\n");
		} else if (dispcc[DISPCC_MDSS_AHB_CBCR / 4] & 1u << 31) {
			IOLog("hakios-display: the display block's register clock is off (dispcc 0x80a4): commands go when they come\n");
		} else {
			intf = (volatile uint32_t *) ml_io_map(INTF1, 0x1000);
		}
		if (intf != NULL) {
			IOLog("hakios-display: commands go between frames\n");
		}
	}
	return intf;
}

/* the page a command packet is written into, mapped once; NULL for another address */
static volatile uint8_t *
packetFor(uint32_t physical)
{
	static const uint32_t known[2] = { PANEL_COMMAND_PAGE, BL_COMMAND_PAGE };
	static volatile uint8_t * mapped[2];

	for (unsigned i = 0; i < 2; i++) {
		if (physical == known[i]) {
			if (mapped[i] == NULL) {
				mapped[i] = (volatile uint8_t *) ml_io_map(physical, 0x1000);
			}
			return mapped[i];
		}
	}
	return NULL;
}

/*
 * `commands' to the panel (each: the packet's data type, its length, its bytes; a 0 type ends them), written
 * into `page' and sent between two frames; in high speed (`hs') instead of the low power mode the firmware
 * leaves for commands. False if one could not be sent.
 */
static bool
sendCommands(const uint8_t * commands, uint32_t page, bool hs)
{
	static volatile uint32_t * dsi;
	static bool said;
	volatile uint32_t * intf = frameCounter();
	volatile uint8_t * packet = packetFor(page);
	uint32_t dmaCtrl;
	bool sent = true;

	if (commands == NULL || packet == NULL) {
		return false;
	}
	if (dsi == NULL) {
		dsi = (volatile uint32_t *) ml_io_map(DSI0, 0x1000);
	}
	if (dsi == NULL) {
		return false;
	}
	dsiLock();
	/* (as the firmware leaves it: enabled, in command mode, commands from memory, triggered by software) */
	if ((dsi[DSI_CTRL / 4] & 0x5) != 0x5 || !(dsi[DSI_CMD_DMA_CTRL / 4] & 1u << 28) || (dsi[DSI_TRIG_CTRL / 4] & 7) != 4) {
		if (!said) {
			said = true;
			IOLog("hakios-display: the DSI controller is not as the firmware leaves it (ctrl %#x, cmd_dma_ctrl %#x, "
			    "trig_ctrl %#x): no command is sent\n", dsi[DSI_CTRL / 4], dsi[DSI_CMD_DMA_CTRL / 4], dsi[DSI_TRIG_CTRL / 4]);
		}
		sent = false;
		goto out;
	}
	/*
	 * The moment a frame has gone (not more than 17 ms away at 60 Hz) -- unless no frame has gone since the
	 * last command: the display idles (fb_dyn's deep idle sends the panel nothing), and waiting would only
	 * hold the DSI lock for nothing, 40 ms a step of a fade.
	 */
	if (intf != NULL) {
		static uint32_t lastFrame = ~0u;

		uint32_t frame = intf[INTF_FRAME_COUNT / 4];

		if (frame != lastFrame) {
			for (uint32_t waited = 0; intf[INTF_FRAME_COUNT / 4] == frame && waited < 40000; waited += 5) {
				IODelay(5);
			}
		}
		lastFrame = intf[INTF_FRAME_COUNT / 4];
	}
	dmaCtrl = dsi[DSI_CMD_DMA_CTRL / 4];
	if (hs) {
		dsi[DSI_CMD_DMA_CTRL / 4] = dmaCtrl & ~(1u << 26);      /* (bit 26: low power) */
	}
	for (const uint8_t * c = commands; *c != 0 && sent; c += 2 + c[1]) {
		uint8_t type = c[0], length = c[1];
		uint32_t size, status = 0;

		/* the controller's own form of a packet: its header's three bytes in this order, then a last-and-long byte */
		if (type == 0x39) {
			packet[0] = length;
			packet[1] = 0;
			packet[2] = type;
			packet[3] = 0x80 | 0x40;
			for (uint32_t i = 0; i < length; i++) {
				packet[4 + i] = c[2 + i];
			}
			size = 4 + length;
			while (size & 3) {
				packet[size++] = 0xff;
			}
		} else {
			packet[0] = c[2];
			packet[1] = length > 1 ? c[3] : 0;
			packet[2] = type;
			packet[3] = 0x80;
			size = 4;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		dsi[DSI_INTR_CTRL / 4] = dsi[DSI_INTR_CTRL / 4] | 1;
		dsi[DSI_DMA_BASE / 4] = page;
		dsi[DSI_DMA_LEN / 4] = size;
		__asm__ volatile ("dsb sy" ::: "memory");
		dsi[DSI_TRIG_DMA / 4] = 1;
		for (uint32_t waited = 0; waited < 20000; waited += 5) {
			status = dsi[DSI_INTR_CTRL / 4];
			if (status & 1) {
				break;
			}
			IODelay(5);
		}
		if (status & 1) {
			dsi[DSI_INTR_CTRL / 4] = status | 1;
		} else {
			sent = false;
			IOLog("hakios-display: command %#x was not sent in 20 ms (intr_ctrl %#x, ack_err %#x)\n", c[2], status,
			    dsi[DSI_ACK_ERR_STATUS / 4]);
		}
	}
	if (hs) {
		dsi[DSI_CMD_DMA_CTRL / 4] = dmaCtrl;
	}
	if (dsi[DSI_ACK_ERR_STATUS / 4] != 0) {
		IOLog("hakios-display: the panel reports an error: ack_err %#x\n", dsi[DSI_ACK_ERR_STATUS / 4]);
	}
out:
	dsiUnlock();
	return sent;
}

/* ---- the panel's timing ------------------------------------------------------------------------------------- */

/*
 * The commands the phone's own device tree has for the panel (qcom,mdss_dsi_n2_42_02_0a_dsc_cmd, and its p11
 * and p2 the same: "qcom,mdss-dsi-timing-switch-command" of timing@wqhd_normal_120hz_index_01 and
 * _60hz_index_00; the line rate, the porches and the compression are the same in both). Register 0xba
 * (after 0x6f 0x1c, in the page f0 55 aa 52 08 00) is how many of the base rate's refreshes are skipped,
 * 0xbc the base (0x00 120, 0x20 60, 0x40 40, 0x60 30).
 */
static const uint8_t gPanel120[] = {
	0x15, 2, 0x26, 0x00,
	0x15, 2, 0x2f, 0x00,
	0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	0x15, 2, 0xbc, 0x00,
	0x15, 2, 0x2c, 0x00,
	0
};
static const uint8_t gPanel60[] = {
	0x15, 2, 0x26, 0x01,
	0x15, 2, 0x2f, 0x00,
	0x15, 2, 0x2f, 0x30,
	0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	0x15, 2, 0x6f, 0x1c,
	0x39, 10, 0xba, 0x91, 0x01, 0x01, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00,
	0x15, 2, 0xbc, 0x20,
	0x15, 2, 0x2c, 0x00,
	0
};
static const uint8_t gPanel90[] = {
	0x15, 2, 0x2f, 0x01,
	0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	0x15, 2, 0xbc, 0x00,
	0
};
static const uint8_t gPanel40[] = {
	0x15, 2, 0x26, 0x01, 0x15, 2, 0x2f, 0x00, 0x15, 2, 0x2f, 0x30,
	0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00, 0x15, 2, 0x6f, 0x1c,
	0x39, 10, 0xba, 0x91, 0x01, 0x01, 0x00, 0x01, 0x02, 0x02, 0x00, 0x00,
	0x15, 2, 0xbc, 0x40, 0x15, 2, 0x2c, 0x00,
	0
};
static const uint8_t gPanel30[] = {
	0x15, 2, 0x26, 0x01, 0x15, 2, 0x2f, 0x00, 0x15, 2, 0x2f, 0x30,
	0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00, 0x15, 2, 0x6f, 0x1c,
	0x39, 10, 0xba, 0x91, 0x01, 0x01, 0x00, 0x01, 0x03, 0x03, 0x00, 0x00,
	0x15, 2, 0xbc, 0x60, 0x15, 2, 0x2c, 0x00,
	0
};
static const uint8_t gPanelIdle1[] = {         /* idle 60 to 1 Hz */
	0x15, 2, 0x26, 0x01, 0x15, 2, 0x2f, 0x00, 0x15, 2, 0x2f, 0x30,
	0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00, 0x15, 2, 0x6f, 0x1c,
	0x39, 10, 0xba, 0x91, 0x0b, 0x03, 0x00, 0x11, 0x77, 0x77, 0x00, 0x05,
	0x15, 2, 0xbc, 0x20, 0x15, 2, 0x2c, 0x00,
	0
};
static const uint8_t gPanelHalf[] = {          /* test 120 to 0.5 Hz */
	0x15, 2, 0x26, 0x01, 0x15, 2, 0x2f, 0x00, 0x15, 2, 0x2f, 0x30,
	0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00, 0x15, 2, 0x6f, 0x1c,
	0x39, 10, 0xba, 0x91, 0xef, 0xef, 0x00, 0x01, 0xef, 0xef, 0x00, 0x00,
	0x15, 2, 0xbc, 0x00, 0x15, 2, 0x2c, 0x00,
	0
};
static const uint8_t gPanelAuto120[] = {       /* auto 120 to 60 */
	0x15, 2, 0x26, 0x00, 0x15, 2, 0x2f, 0x30,
	0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00, 0x15, 2, 0x6f, 0x1c,
	0x39, 10, 0xba, 0x91, 0x01, 0x01, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00,
	0x15, 2, 0x5a, 0x00, 0x15, 2, 0xbc, 0x00, 0x15, 2, 0x2c, 0x00,
	0
};

static uint32_t gPanelHz;

/* The frames a second the interface sends the panel now (its frame counter over `ms'), in tenths. */
static uint32_t
panelMeasure(volatile uint32_t * intf, uint32_t ms)
{
	uint64_t began, nanos;
	uint32_t frames;

	frames = intf[INTF_FRAME_COUNT / 4];
	began = mach_absolute_time();
	IOSleep(ms);
	frames = intf[INTF_FRAME_COUNT / 4] - frames;
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &nanos);
	return (uint32_t) ((uint64_t) frames * 10 * NSEC_PER_SEC / (nanos ? nanos : 1));
}

static const uint8_t *
commandsFor(uint32_t hz)
{
	switch (hz) {
	case 120: return gPanel120;
	case 90:  return gPanel90;
	case 60:  return gPanel60;
	case 40:  return gPanel40;
	case 30:  return gPanel30;
	default:  return NULL;
	}
}

/* fb_panel_hz: tell the panel to refresh `hz' times a second, then say what the interface sends after it. */
static void
panelRate(uint32_t hz)
{
	volatile uint32_t * intf = frameCounter();
	const uint8_t * commands = commandsFor(hz);
	uint32_t tenths;

	if (commands == NULL) {
		IOLog("hakios-display: fb_panel_hz=%u: only 120, 90, 60, 40 and 30 are known\n", hz);
		return;
	}
	if (intf == NULL) {
		IOLog("hakios-display: fb_panel_hz=%u: the interface cannot be read: nothing sent\n", hz);
		return;
	}
	if (!sendCommands(commands, PANEL_COMMAND_PAGE, false)) {
		IOLog("hakios-display: fb_panel_hz=%u: the commands were not sent\n", hz);
		return;
	}
	IOSleep(50);
	tenths = panelMeasure(intf, 200);
	IOLog("hakios-display: fb_panel_hz=%u: the panel is now sent %u.%u frames a second\n", hz, tenths / 10, tenths % 10);
}

static void
panelRateThread(__unused void * parameter, __unused wait_result_t result)
{
	panelRate(gPanelHz);
}

static uint32_t gPanelTest;

static void
panelTestThread(__unused void * parameter, __unused wait_result_t result)
{
	static const struct {
		const char *    name;
		const uint8_t * commands;
	} timings[] = {
		{ "120", gPanel120 }, { "90", gPanel90 }, { "60", gPanel60 }, { "40", gPanel40 }, { "30", gPanel30 },
		{ "idle 60 to 1", gPanelIdle1 }, { "test 120 to 0.5", gPanelHalf }, { "auto 120 to 60", gPanelAuto120 },
	};
	volatile uint32_t * intf = frameCounter();

	IOSleep(gPanelTest * 1000);
	if (intf == NULL) {
		IOLog("hakios-display: fb_panel_test: the interface cannot be read: nothing tried\n");
		return;
	}
	IOLog("hakios-display: fb_panel_test: %u timings, 3 s each\n", (unsigned) (sizeof(timings) / sizeof(timings[0])));
	for (unsigned i = 0; i < sizeof(timings) / sizeof(timings[0]); i++) {
		bool sent = sendCommands(timings[i].commands, PANEL_COMMAND_PAGE, false);
		uint32_t first, last;

		IOSleep(50);
		first = panelMeasure(intf, 950);
		last = panelMeasure(intf, 2000);
		IOLog("hakios-display: fb_panel_test: %s: %s; %u.%u frames a second the first second, %u.%u the last two\n",
		    timings[i].name, sent ? "sent" : "NOT SENT", first / 10, first % 10, last / 10, last % 10);
	}
	if (gPanelHz != 0) {
		sendCommands(commandsFor(gPanelHz), PANEL_COMMAND_PAGE, false);
	} else {
		sendCommands(gPanel120, PANEL_COMMAND_PAGE, false);
	}
	IOLog("hakios-display: fb_panel_test: done, back to %u\n", gPanelHz != 0 ? gPanelHz : 120);
}

/* ---- the brightness ---------------------------------------------------------------------------------------- */

#define BL_RANGE                65536           /* Darwin's brightness: 0 to this */
#define BL_PANEL_MIN            25              /* the panel's dimmest level that is not dark */
#define BL_PANEL_MAX            2866            /* its brightest outside the high brightness mode */

static uint32_t gMode;
static uint32_t gPanelMax = BL_PANEL_MAX;
static IOLock * gLock;
static uint32_t gWanted = ~0u;                  /* the panel's level Darwin asks for (none yet) */
static uint32_t gSent = ~0u;                    /* ... and the last one sent */
static uint32_t gSends;

/*
 * How the level goes (boot-arg bright_way=N, default 0): 0 DCS 0x51, high byte first, low power mode; 1 the same
 * in high speed; 2 0x53 0x20 (brightness control on) before it; 3 the low byte first; 4 0x51 with six bytes, as
 * the panel's on-commands have it (the level, then zeros); 5 the panel's command page 0 chosen before it.
 */
static uint32_t gWay;
#define BL_WAYS                 6

static bool
sendLevelWay(uint32_t level, uint32_t way)
{
	uint8_t hi = (uint8_t) (level >> 8), lo = (uint8_t) level;
	uint8_t c[32];
	unsigned n = 0;

	if (way == 2) {
		c[n++] = 0x15; c[n++] = 2; c[n++] = 0x53; c[n++] = 0x20;
	}
	if (way == 5) {
		static const uint8_t page0[] = { 0x39, 6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00 };

		memcpy(c + n, page0, sizeof(page0));
		n += sizeof(page0);
	}
	if (way == 4) {
		c[n++] = 0x39; c[n++] = 7; c[n++] = 0x51; c[n++] = hi; c[n++] = lo;
		for (int i = 0; i < 4; i++) {
			c[n++] = 0;
		}
	} else {
		c[n++] = 0x39; c[n++] = 3; c[n++] = 0x51;
		c[n++] = way == 3 ? lo : hi;
		c[n++] = way == 3 ? hi : lo;
	}
	c[n] = 0;
	return sendCommands(c, BL_COMMAND_PAGE, way == 1);
}

static bool
sendLevel(uint32_t level)
{
	return sendLevelWay(level, gWay);
}

static uint32_t gTest;
static volatile bool gTesting;                  /* (Darwin's levels meanwhile kept, not sent) */

/* bright_test=S: every way of sending the level in turn, the panel brightest and dimmest 2 s each, twice. */
static void
testThread(__unused void * parameter, __unused wait_result_t result)
{
	IOSleep(gTest * 1000);
	gTesting = true;
	IOLog("hakios-display: bright_test: %u ways, 8 s each: watch the screen\n", (unsigned) BL_WAYS);
	for (uint32_t way = 0; way < BL_WAYS; way++) {
		for (int i = 0; i < 2; i++) {
			bool a = sendLevelWay(gPanelMax, way);
			IOLog("hakios-display: bright_test: way %u: BRIGHT (%s)\n", way, a ? "sent" : "NOT SENT");
			IOSleep(2000);
			a = sendLevelWay(BL_PANEL_MIN, way);
			IOLog("hakios-display: bright_test: way %u: DIM (%s)\n", way, a ? "sent" : "NOT SENT");
			IOSleep(2000);
		}
	}
	IOLog("hakios-display: bright_test: done\n");
	sendLevelWay(0x133, 0);
	gTesting = false;
}

static void
senderThread(__unused void * parameter, __unused wait_result_t result)
{
	IOLockLock(gLock);
	for (;;) {
		uint32_t level;
		bool sent;

		while (gWanted == gSent) {
			IOLockSleep(gLock, &gWanted, THREAD_UNINT);
		}
		level = gWanted;
		IOLockUnlock(gLock);
		sent = sendLevel(level);
		IOLockLock(gLock);
		if (sent) {
			gSends++;
			if (gMode >= 2) {
				IOLog("hakios-display: panel level %u\n", level);
			}
		}
		gSent = level;          /* (one that failed is not tried again until another comes) */
	}
}

/* ---- auto-brightness, from the light sensor ------------------------------------------------------------------ */

/*
 * The reference's auto-brightness (ShennongBacklight.cpp, bright_auto): the light is mapped onto a
 * share of the panel's range by the curve below, smoothed, and the level glided to it. The reference
 * reads the light itself every 100 ms; here the sensors' driver pushes each reading
 * (hakios_display_auto_brightness(), from hakios.sensors_shennong.c), 10 a second by default.
 */
static const struct {
	uint32_t lux, permille;                 /* a light, and the share of the range for it */
} gCurve[] = {
	{ 0, 50 }, { 1, 90 }, { 3, 150 }, { 10, 250 }, { 30, 360 }, { 100, 480 }, { 300, 620 }, { 1000, 780 }, { 3000, 900 },
	{ 10000, 1000 },
};

static uint32_t gAuto = 1;                       /* bright_auto=0: the level is Darwin's alone */
static uint64_t gAutoSmooth;                     /* the light, smoothed */
static bool gAutoStarted;
static uint32_t gAutoTarget;                     /* the level the fade goes to */
static uint32_t gAutoLevel;                      /* ... and where it is now */

/* the share (per mille) for `mlux' thousandths of a lux: the curve, between its points by the log of the light */
static uint32_t
curvePermille(uint32_t mlux)
{
	unsigned n = sizeof(gCurve) / sizeof(gCurve[0]);
	uint32_t lux = mlux / 1000;

	if (lux <= gCurve[0].lux) {
		return gCurve[0].permille;
	}
	for (unsigned i = 1; i < n; i++) {
		if (lux < gCurve[i].lux) {
			/* (log-ish: by the light's place between the two points, its square root the measure) */
			uint64_t lo = gCurve[i - 1].lux, hi = gCurve[i].lux, at = lux;
			uint64_t a = 0;

			while ((a + 1) * (a + 1) <= (at - lo) * 1000000 / (hi - lo)) {
				a++;
			}
			return gCurve[i - 1].permille + (uint32_t) ((gCurve[i].permille - gCurve[i - 1].permille) * a / 1000);
		}
	}
	return gCurve[n - 1].permille;
}

/*
 * The light to the panel's level, called from the sensors' thread (not from an interrupt): a target
 * from the curve, taken anew only when it is more than 6 % away (so the level does not wander with the
 * light's noise), and the level glided to it, at most a sixth of the way a reading -- the reference's
 * 1.5 % a 16 ms tick, at the light's 10 a second: about a second and a half for a change. Darwin's
 * brightness 0 (the screen off) is left alone: the light does not light the panel.
 */
extern "C" void
hakios_display_auto_brightness(uint32_t mlux)
{
	uint32_t permille, target, level, step;

	if (gLock == NULL || gMode == 0 || gAuto == 0) {
		return;
	}
	gAutoSmooth = gAutoStarted ? (gAutoSmooth * 4 + mlux) / 5 : mlux;
	gAutoStarted = true;
	permille = curvePermille((uint32_t) gAutoSmooth);
	permille = permille < 10 ? 10 : permille > 1000 ? 1000 : permille;
	target = BL_PANEL_MIN + (uint32_t) (((uint64_t) (gPanelMax - BL_PANEL_MIN) * permille) / 1000);
	if (gAutoTarget == 0 || (target > gAutoTarget ? target - gAutoTarget : gAutoTarget - target) * 100 > gAutoTarget * 6) {
		gAutoTarget = target;
	}
	IOLockLock(gLock);
	if (gWanted == 0 || gTesting) {
		IOLockUnlock(gLock);
		return;
	}
	level = gAutoLevel == 0 ? gAutoTarget : gAutoLevel;
	step = level * 160 / 1000;
	step = step == 0 ? 1 : step;
	if (level < gAutoTarget) {
		level = level + step > gAutoTarget ? gAutoTarget : level + step;
	} else {
		level = level < gAutoTarget + step ? gAutoTarget : level - step;
	}
	gAutoLevel = level;
	gWanted = level;
	if (gWanted != gSent) {
		IOLockWakeup(gLock, &gWanted, true);
	}
	IOLockUnlock(gLock);
}

class AppleARMBacklight : public IOService
{
	OSDeclareDefaultStructors(AppleARMBacklight);

public:
	virtual IOReturn setProperties(OSObject * properties) APPLE_KEXT_OVERRIDE;
	void publish(uint32_t value);
};

OSDefineMetaClassAndStructors(AppleARMBacklight, IOService);

static uint32_t
panelLevel(uint32_t value)
{
	if (value == 0) {
		return 0;
	}
	if (value > BL_RANGE) {
		value = BL_RANGE;
	}
	return BL_PANEL_MIN + (uint32_t) (((uint64_t) value * (gPanelMax - BL_PANEL_MIN) + BL_RANGE - 1) / BL_RANGE);
}

/* IODisplayParameters = { brightness = { min = 0, max = BL_RANGE, value } }, as CoreBrightness reads it */
void
AppleARMBacklight::publish(uint32_t value)
{
	OSDictionary * parameters = OSDictionary::withCapacity(1);
	OSDictionary * brightness = OSDictionary::withCapacity(3);
	OSNumber * min = OSNumber::withNumber(0ULL, 32);
	OSNumber * max = OSNumber::withNumber((unsigned long long) BL_RANGE, 32);
	OSNumber * now = OSNumber::withNumber((unsigned long long) value, 32);

	if (parameters != NULL && brightness != NULL && min != NULL && max != NULL && now != NULL) {
		brightness->setObject("min", min);
		brightness->setObject("max", max);
		brightness->setObject("value", now);
		parameters->setObject("brightness", brightness);
		setProperty("IODisplayParameters", parameters);
	}
	OSSafeReleaseNULL(now);
	OSSafeReleaseNULL(max);
	OSSafeReleaseNULL(min);
	OSSafeReleaseNULL(brightness);
	OSSafeReleaseNULL(parameters);
}

IOReturn
AppleARMBacklight::setProperties(OSObject * properties)
{
	static uint32_t calls;
	OSDictionary * dict = OSDynamicCast(OSDictionary, properties);
	OSNumber * brightness;
	char who[32];

	if (dict == NULL) {
		return kIOReturnBadArgument;
	}
	calls++;
	if (calls <= 3) {
		OSCollectionIterator * keys = OSCollectionIterator::withCollection(dict);
		OSObject * next;

		proc_selfname(who, sizeof(who));
		while (keys != NULL && (next = keys->getNextObject()) != NULL) {
			const OSSymbol * key = OSDynamicCast(OSSymbol, next);
			OSNumber * n = key != NULL ? OSDynamicCast(OSNumber, dict->getObject(key)) : NULL;

			IOLog("hakios-display: %s sets %s = %lld%s\n", who, key != NULL ? key->getCStringNoCopy() : "?",
			    n != NULL ? (long long) n->unsigned64BitValue() : 0LL, n != NULL ? "" : " (not a number)");
		}
		OSSafeReleaseNULL(keys);
	}
	brightness = OSDynamicCast(OSNumber, dict->getObject("brightness"));
	if (brightness == NULL) {
		return kIOReturnSuccess;        /* (the rest is Darwin's own bookkeeping) */
	}
	publish(brightness->unsigned32BitValue());
	IOLockLock(gLock);
	{
		uint32_t value = brightness->unsigned32BitValue();

		gWanted = panelLevel(value);        /* (0: the screen off, the panel dark) */
		if (gWanted != gSent && !gTesting) {
			IOLockWakeup(gLock, &gWanted, true);
		}
	}
	IOLockUnlock(gLock);
	return kIOReturnSuccess;
}

/* the service Darwin's CoreBrightness finds (backlight-control = true, class AppleARMBacklight) */
static void
backlightStart(void)
{
	if (!PE_parse_boot_argn("bright", &gMode, sizeof(gMode)) || gMode == 0) {
		return;
	}
	{
		uint32_t max;

		if (PE_parse_boot_argn("bright_max", &max, sizeof(max)) && max > BL_PANEL_MIN && max <= 4095) {
			gPanelMax = max;
		}
	}
	PE_parse_boot_argn("bright_way", &gWay, sizeof(gWay));
	gWay %= BL_WAYS;
	PE_parse_boot_argn("bright_test", &gTest, sizeof(gTest));
	PE_parse_boot_argn("bright_auto", &gAuto, sizeof(gAuto));
	{
		thread_t thread;

		if (kernel_thread_start(senderThread, NULL, &thread) == KERN_SUCCESS) {
			thread_set_thread_name(thread, "the panel's brightness");
			thread_deallocate(thread);
		} else {
			IOLog("hakios-display: no thread for the panel's brightness commands\n");
			return;
		}
		if (gTest != 0 && kernel_thread_start(testThread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		}
	}
	{
		AppleARMBacklight * service = OSTypeAlloc(AppleARMBacklight);
		IOService * platform = IOService::getPlatform();

		if (service == NULL || platform == NULL || !service->init()) {
			IOLog("hakios-display: cannot be set up\n");
			OSSafeReleaseNULL(service);
			return;
		}
		/* (Darwin's value until it sets one: the level the panel is started with, qcom,mdss-brightness-init-level 0x133) */
		service->publish((uint32_t) (((uint64_t) (0x133 - BL_PANEL_MIN) * BL_RANGE) / (gPanelMax - BL_PANEL_MIN)));
		service->setProperty("backlight-control", kOSBooleanTrue);
		if (!service->attach(platform)) {
			service->release();
			return;
		}
		service->setName("AppleARMBacklight");
		if (!service->start(platform)) {
			service->detach(platform);
			service->release();
			return;
		}
		service->registerService();
	}
	IOLog("hakios-display: bright=%u: AppleARMBacklight is up; Darwin's brightness 0..%u is the panel's %u..%u (0: dark)\n",
	    gMode, (unsigned) BL_RANGE, (unsigned) BL_PANEL_MIN, gPanelMax);
}

/* ---- start ------------------------------------------------------------------------------------------------- */

/* at boot (drivers/input/hakios.input.c), with fb_panel_hz=, fb_panel_test=, bright= on shennong */
extern "C" void
hakios_display_init(void)
{
	uint32_t test;

	gDSILock = IOLockAlloc();
	gLock = IOLockAlloc();
	if (gDSILock == NULL || gLock == NULL) {
		IOLog("hakios-display: cannot be set up (no lock)\n");
		return;
	}
	if (PE_parse_boot_argn("fb_panel_hz", &gPanelHz, sizeof(gPanelHz)) && gPanelHz != 0) {
		thread_t thread;

		if (kernel_thread_start(panelRateThread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		}
	}
	if (PE_parse_boot_argn("fb_panel_test", &test, sizeof(test)) && test != 0) {
		thread_t thread;

		gPanelTest = test;
		if (kernel_thread_start(panelTestThread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		}
	}
	backlightStart();
}
