/*
 * SPDX-License-Identifier: MIT
 * Copyright 2026 R5OS Contributors
 *
 * DCN 2.1 step 2 (docs/DISPLAY-DCN.md): with `dcn_hdmi_modeset true`, light
 * one HDMI or DVI connector on a pipe the firmware left off, as a DVI (TMDS)
 * stream without a plane. The OPP's display pattern generator (DPG) shows
 * colour squares. The panel's OTG, OPP, DIG and PHY are never written.
 *
 * The sequence is Linux v6.12 DC (all MIT, AMD) for a stream without a
 * plane on DCN 2.1, in the same order with the same values:
 *   hwss/dce110/dce110_hwseq.c  dce110_apply_single_controller_ctx_to_hw()
 *   hwss/dcn20/dcn20_hwseq.c    dcn20_enable_stream_timing(),
 *                               dcn20_blank_pixel_data(),
 *                               dcn20_wait_for_blank_complete(),
 *                               dcn20_setup_vupdate_interrupt(),
 *                               dcn20_enable_stream()
 *   hwss/dcn10/dcn10_hwseq.c    dcn10_get_vupdate_offset_from_vsync()
 *   optc/dcn10/dcn10_optc.c     optc1_enable_optc_clock(),
 *                               optc1_program_timing(),
 *                               optc1_program_global_sync(),
 *                               optc1_set_vtg_params(), optc1_set_drr(),
 *                               optc1_set_static_screen_control(),
 *                               optc1_setup_vertical_interrupt2()
 *   optc/dcn20/dcn20_optc.c     optc2_enable_crtc(),
 *                               optc2_setup_manual_trigger()
 *   opp/dcn10/dcn10_opp.c       opp1_program_fmt(), opp1_set_dyn_expansion(),
 *                               opp1_pipe_clock_control()
 *   opp/dcn20/dcn20_opp.c       opp2_set_disp_pattern_generator(),
 *                               opp2_program_left_edge_extra_pixel(),
 *                               opp2_dpg_is_pending()
 *   core/dc_resource.c          resource_build_bit_depth_reduction_params(),
 *                               resource_map_clock_resources()
 *   dce/dce_clock_source.c      dce112_program_pix_clk(),
 *                               dce112_program_pixel_clk_resync()
 *   bios/command_table2.c       set_pixel_clock_v7(),
 *                               encoder_control_digx_v1_5(),
 *                               transmitter_control_v1_6()
 *   bios/dce112/command_table_helper2_dce112.c (parameter values)
 *   dio/dcn10/dcn10_stream_encoder.c enc1_dig_connect_to_otg(),
 *                               enc1_setup_stereo_sync(),
 *                               enc1_stream_encoder_dvi_set_stream_attribute()
 *   dio/dcn10/dcn10_link_encoder.c dcn10_link_encoder_setup(),
 *                               dcn10_link_encoder_connect_dig_be_to_fe(),
 *                               dcn10_link_encoder_enable_tmds_output()
 *   link/link_dpms.c            link_set_dpms_on(), enable_link_hdmi()
 *   link/hwss/link_hwss_dio.c   setup_dio_stream_encoder(),
 *                               setup_dio_stream_attribute()
 *
 * Deliberate differences (docs/DISPLAY-DCN.md, "Step 2, compared with
 * Linux"): DVI signal on the HDMI connector; DPG colour squares instead of
 * black (Linux's own visual_confirm path); no DISPCLK/DCFCLK update and no
 * watermarks (no plane, no HUBP fetch); VSTARTUP/VUPDATE/VREADY without DML;
 * no DMCUB (the VBIOS tables run in the accelerant's interpreter, the
 * fallback command_table2.c has); no dc init_hw (the firmware state is kept,
 * as with Linux's seamless boot).
 */


#include "dcn_display.h"

#include <string.h>

#include <Debug.h>
#include <OS.h>

#include "accelerant.h"
#include "accelerant_protos.h"
#include "bios.h"
#include "connector.h"
#include "dcn21_regs.h"
#include "edid.h"


#define HEADLOG(x...) _sPrintf("radeon_hd: dcn head: " x)


// atomfirmware.h atom_master_list_of_command_functions_v2_1, from 0.
static const int kTableDigEncoderControl = 4;
static const int kTableSetPixelClock = 12;
static const int kTableTransmitterControl = 76;

// atomfirmware.h and atombios.h values.
static const uint8 kAtomComboPhyPll0 = 20;			// ATOM_COMBOPHY_PLL0
// Round 8: a TMDS stream uses the PLL of its own PHY, ATOM_COMBOPHY_PLL0
// + n for PHY n (atomfirmware.h, PLL0 20 to PLL5 25; dcn21_resource.c
// clock_sources[PLLn] = clk_src_regs[n], PHYPLL A to E). PLL0 is PHY A,
// the eDP panel's PHY, and the DP DTO the panel runs on reuses PHYPLLA's
// registers. The 5625U mmiotrace programs PHYPLLB for HDMI-A-1.
static const uint8 kAtomCrtcInvalid = 0xff;			// ATOM_CRTC_INVALID
// PIXEL_CLOCK_V7_MISC_FORCE_PROG_PPLL (dce110_clock_source_power_down sets
// FORCE_PROGRAMMING_OF_PLL).
static const uint8 kPixelClockForceProgPpll = 0x01;
static const uint8 kAtomEncoderModeDvi = 2;			// ATOM_ENCODER_MODE_DVI
static const uint8 kAtomEncoderModeHdmi = 3;		// ATOM_ENCODER_MODE_HDMI
static const uint8 kAtomEncoderCmdStreamSetup = 0x0f;
static const uint8 kAtomTransmitterDisable = 0;
static const uint8 kAtomTransmitterEnable = 1;
static const uint8 kAtomDigModeV6Dvi = 2;			// ATOM_TRANSMITTER_DIGMODE_V6_DVI
static const uint8 kAtomDigModeV6Hdmi = 3;			// ATOM_TRANSMITTER_DIGMODE_V6_HDMI
// hw_shared.h: TEST_PATTERN_MODE_COLORSQUARES_RGB 0,
// TEST_PATTERN_DYN_RANGE_VESA 0, TEST_PATTERN_COLOR_FORMAT_BPC_8 1.
static const uint32 kDpgBitDepth8 = 1;
// optc2_setup_manual_trigger(): TRIGA source 21, rising edge 1.
static const uint32 kTrigaSource = 21;

// DVI single link stops at 165 MHz; HDMI 2.0 goes up to 600 MHz.
static const uint32 kDviSingleLinkKHz = 165000;
static const uint32 kHdmi20MaxKHz = 600000;
static const uint32 kHdmiScrambleThresholdKHz = 340000;

// VBIOS/display SMU mailbox (MP1 seg 0 0x16000, rn_clk_mgr_vbios_smu.c).
static const uint32 kVbiosSmuMsgByte = (0x16000u + 0x0283u) * 4u;	// C2PMSG_67
static const uint32 kVbiosSmuParamByte = (0x16000u + 0x0293u) * 4u;	// C2PMSG_83
static const uint32 kVbiosSmuRespByte = (0x16000u + 0x029bu) * 4u;	// C2PMSG_91
static const uint32 kVbiosSmuSetDispclk = 0x04u;
static const uint32 kVbiosSmuSetHardMinDcfclk = 0x05u;
static const uint32 kVbiosSmuSetDppclk = 0x07u;
static const uint32 kVbiosSmuSetDisplayCount = 0x0cu;

// ObjectID.h encoder ids.
static const uint16 kUniphy = 0x1e;
static const uint16 kUniphy1 = 0x20;
static const uint16 kUniphy2 = 0x21;

// Waits, with Linux's limits.
static const bigtime_t kClockOnTimeout = 1000;		// REG_WAIT 1 x 1000 us
static const int kBlankPolls = 1000;				// 1000 x 100 us


// The VBIOS parameter blocks, laid out as in atomfirmware.h.
struct dcn21_set_pixel_clock_v1_7 {
	uint32	pixclk_100hz;
	uint8	pll_id;
	uint8	encoderobjid;
	uint8	encoder_mode;
	uint8	miscinfo;
	uint8	crtc_id;
	uint8	deep_color_ratio;
	uint8	reserved1[2];
	uint32	reserved2;
} _PACKED;

struct dcn21_dig_encoder_stream_setup_v1_5 {
	uint8	digid;
	uint8	action;
	uint8	digmode;
	uint8	lanenum;
	uint32	pclk_10khz;
	uint8	bitpercolor;
	uint8	dplinkrate_270mhz;
	uint8	reserved[2];
} _PACKED;

struct dcn21_dig_transmitter_control_v1_6 {
	uint8	phyid;
	uint8	action;
	uint8	digmode;
	uint8	lanenum;
	uint32	symclk_10khz;
	uint8	hpdsel;
	uint8	digfe_sel;
	uint8	connobj_id;
	uint8	reserved;
	uint32	reserved1;
} _PACKED;

static_assert(sizeof(dcn21_set_pixel_clock_v1_7) == 16, "pixel clock v1.7");
static_assert(sizeof(dcn21_dig_encoder_stream_setup_v1_5) == 12,
	"stream setup v1.5");
static_assert(sizeof(dcn21_dig_transmitter_control_v1_6) == 16,
	"transmitter control v1.6");


// The pipe being started. Bounds are checked once in dcn21_head_start().
struct dcn21_head {
	uint32		otg;		// instance 0..3; OPP, DPG and FMT use the same
	uint32		dig;		// instance 0..4 = transmitter = PHY
	uint32		pll;		// COMBOPHY PLL index = PHY (round 8)
	int32		hpd;		// 0-based
	uint8		encoderObject;
	uint8		connectorObject;
	dcn_timing	timing;
	// Round 6 options (all off by default so dcn_hdmi_modeset alone stays DVI + DPG).
	bool		hdmiSignal;		// dcn_hdmi_signal: HDMI vs DVI signalling
	bool		hdmiAvi;		// dcn_hdmi_avi: CEA-861 AVI infoframe
	bool		hdmiLimited;	// dcn_hdmi_limited_range: RGB limited vs full
	bool		hdmiScramble;	// dcn_hdmi_scrambling: HDMI 2.0 scrambling
	bool		realPlane;		// dcn_hdmi_plane: Step 3 VRAM buffer via HUBP/DPP/MPC
	// What has been turned on, so dcn21_head_off() undoes exactly that.
	bool		clocksOn;
	bool		pixelClockOn;
	bool		oppClockOn;
	bool		otgStarted;
	bool		beConnected;
	bool		phyOn;
	bool		planeOn;
};


// Set when a register read all ones during the start: the block stopped
// answering, and nothing more is written.
static bool sAccessLost = false;


static inline uint32
dcn21_read(uint32 offset)
{
	return Read32(OUT, DCN21_BYTES(offset));
}


static inline void
dcn21_write(uint32 offset, uint32 value)
{
	Write32(OUT, DCN21_BYTES(offset), value);
}


// Read-modify-write that never writes back a value read as all ones.
static inline bool
dcn21_update(uint32 offset, uint32 mask, uint32 value)
{
	uint32 old = dcn21_read(offset);
	if (old == 0xffffffff) {
		if (!sAccessLost)
			HEADLOG("register 0x%" B_PRIx32 " reads 0xffffffff, stopping\n",
				offset);
		sAccessLost = true;
		return false;
	}
	dcn21_write(offset, (old & ~mask) | (value & mask));
	return true;
}


// DCCG registers are in DMU segment 1 (BASE_IDX 1), not 2.
static inline uint32
dcn21_read_seg1(uint32 offset)
{
	return Read32(OUT, DCN21_SEG1_BYTES(offset));
}


static inline bool
dcn21_update_seg1(uint32 offset, uint32 mask, uint32 value)
{
	uint32 old = dcn21_read_seg1(offset);
	if (old == 0xffffffff) {
		sAccessLost = true;
		return false;
	}
	Write32(OUT, DCN21_SEG1_BYTES(offset), (old & ~mask) | (value & mask));
	return true;
}


// REG_WAIT for a bit to become set; all ones is not "set".
static bool
dcn21_wait_set(uint32 offset, uint32 bit, bigtime_t timeout)
{
	bigtime_t end = system_time() + timeout;
	do {
		uint32 value = dcn21_read(offset);
		if (value == 0xffffffff) {
			sAccessLost = true;
			return false;
		}
		if ((value & bit) != 0)
			return true;
		spin(10);
	} while (system_time() < end);
	return false;
}


// REG_WAIT for a bit to become clear; all ones is not "clear".
static bool
dcn21_wait_clear(uint32 offset, uint32 bit, bigtime_t timeout)
{
	bigtime_t end = system_time() + timeout;
	do {
		uint32 value = dcn21_read(offset);
		if (value != 0xffffffff && (value & bit) == 0)
			return true;
		snooze(100);
	} while (system_time() < end);
	return false;
}


static status_t
dcn21_run_table(int index, const void* params, size_t bytes)
{
	// The tables may use the rest of their ps_allocation block, so they get
	// a larger zeroed block. atom_execute_table() stops a table that loops
	// for more than ATOM_OP_JMP_TIMEOUT (5) seconds.
	uint32 block[16];
	memset(block, 0, sizeof(block));
	memcpy(block, params, bytes);
	return atom_execute_table(gAtomContext, index, block);
}


static int32
dcn21_transmitter(const encoder_info& encoder)
{
	// link_factory.c translate_encoder_to_transmitter().
	if (!encoder.valid || encoder.isExternal)
		return -1;
	int32 base;
	switch (encoder.objectID) {
		case kUniphy:
			base = 0;
			break;
		case kUniphy1:
			base = 2;
			break;
		case kUniphy2:
			base = 4;
			break;
		default:
			return -1;
	}
	if (encoder.linkEnumeration == 1)
		return base;
	if (encoder.linkEnumeration == 2)
		return base + 1;
	return -1;
}


// Undo, in reverse order, what a failed start turned on: the PHY
// (dcn10_link_encoder_disable_output, VBIOS transmitter disable), the
// DIG back end's front-end select, the OTG (optc1_disable_crtc: master
// off, VTG off, wait up to 100 ms for OTG_BUSY to clear), the DPG, the OPP
// clock (opp1_pipe_clock_control(false)), the OTG and OPTC clocks
// (optc1_enable_optc_clock(false)) and the PLL
// (dce110_clock_source_power_down: setpixelclock with pixel clock 0).
// Writes stop if the block stops answering.
static void
dcn21_head_off(const dcn21_head& head)
{
	uint32 dig = head.dig * DCN21_DIG_STRIDE;
	uint32 otg = head.otg * DCN21_OTG_STRIDE;
	uint32 odm = head.otg * DCN21_ODM_STRIDE;
	uint32 opp = head.otg * DCN21_OPP_STRIDE;
	if (head.phyOn) {
		dcn21_dig_transmitter_control_v1_6 tx;
		memset(&tx, 0, sizeof(tx));
		tx.phyid = (uint8)head.dig;
		tx.action = kAtomTransmitterDisable;
		tx.digmode = kAtomDigModeV6Dvi;
		tx.lanenum = 4;
		tx.symclk_10khz = head.timing.pixelKHz / 10;
		tx.hpdsel = (uint8)(head.hpd + 1);
		tx.connobj_id = head.connectorObject;
		status_t status = dcn21_run_table(kTableTransmitterControl, &tx,
			sizeof(tx));
		HEADLOG("transmitter %" B_PRIu32 " off: %s\n", head.dig,
			strerror(status));
	}
	if (head.beConnected)
		dcn21_update(DCN21_DIG_BE_CNTL + dig, DCN21_DIG_FE_SOURCE_SELECT_MASK,
			0);
	if (head.otgStarted) {
		dcn21_update(DCN21_OTG_CONTROL + otg, DCN21_OTG_DISABLE_POINT_MASK
			| DCN21_OTG_MASTER_EN, 3u << DCN21_OTG_DISABLE_POINT_SHIFT);
		dcn21_update(DCN21_VTG_CONTROL + head.otg, DCN21_VTG_ENABLE, 0);
		if (!dcn21_wait_clear(DCN21_OTG_CLOCK_CONTROL + otg,
				DCN21_OTG_BUSY, 100000))
			HEADLOG("otg%" B_PRIu32 " still busy after 100 ms\n", head.otg);
	}
	dcn21_update(DCN21_DPG_CONTROL + opp, DCN21_DPG_EN, 0);
	if (head.oppClockOn)
		dcn21_update(DCN21_OPP_PIPE_CONTROL + opp, DCN21_OPP_PIPE_CLOCK_EN, 0);
	if (head.clocksOn) {
		dcn21_update(DCN21_OTG_CLOCK_CONTROL + otg,
			DCN21_OTG_CLOCK_GATE_DIS | DCN21_OTG_CLOCK_EN, 0);
		dcn21_update(DCN21_OPTC_INPUT_CLOCK_CONTROL + odm,
			DCN21_OPTC_INPUT_CLK_GATE_DIS | DCN21_OPTC_INPUT_CLK_EN, 0);
	}
	if (head.pixelClockOn) {
		dcn21_set_pixel_clock_v1_7 clock;
		memset(&clock, 0, sizeof(clock));
		clock.pll_id = (uint8)(kAtomComboPhyPll0 + head.pll);
		clock.crtc_id = kAtomCrtcInvalid;
		clock.miscinfo = kPixelClockForceProgPpll;
		status_t status = dcn21_run_table(kTableSetPixelClock, &clock,
			sizeof(clock));
		HEADLOG("pll combophy%" B_PRIu32 " off: %s\n", head.pll,
			strerror(status));
	}
	HEADLOG("otg%" B_PRIu32 " off\n", head.otg);
}


// opp1_program_fmt() with resource_build_bit_depth_reduction_params() for
// 8 bpc RGB and the default dither option (DITHER_OPTION_SPATIAL8), and
// clamping CLAMPING_FULL_RANGE (0, the value a new stream has); then
// opp1_set_dyn_expansion() for a DVI signal (only the reset).
static void
dcn21_program_fmt(uint32 opp)
{
	// opp1_set_truncation(): TRUNCATE_ENABLED 0.
	dcn21_update(DCN21_FMT_BIT_DEPTH_CONTROL + opp, DCN21_FMT_TRUNCATE_EN
		| DCN21_FMT_TRUNCATE_MODE | DCN21_FMT_TRUNCATE_DEPTH_MASK, 0);
	// opp1_set_spatial_dither(): clear, FRAME_RANDOM 0 so the counter
	// fields are 0, seeds 0, then the SPATIAL8 flags.
	dcn21_update(DCN21_FMT_BIT_DEPTH_CONTROL + opp, DCN21_FMT_SPATIAL_DITHER_EN
		| DCN21_FMT_SPATIAL_DITHER_MODE_MASK
		| DCN21_FMT_SPATIAL_DITHER_DEPTH_MASK | DCN21_FMT_TEMPORAL_DITHER_EN
		| DCN21_FMT_HIGHPASS_RANDOM_ENABLE | DCN21_FMT_FRAME_RANDOM_ENABLE
		| DCN21_FMT_RGB_RANDOM_ENABLE, 0);
	dcn21_update(DCN21_FMT_CONTROL + opp,
		DCN21_FMT_DITHER_FRAME_COUNTER_MAX_MASK
		| DCN21_FMT_DITHER_FRAME_COUNTER_BIT_SWAP_MASK, 0);
	dcn21_write(DCN21_FMT_DITHER_RAND_R_SEED + opp, 0);
	dcn21_write(DCN21_FMT_DITHER_RAND_G_SEED + opp, 0);
	dcn21_write(DCN21_FMT_DITHER_RAND_B_SEED + opp, 0);
	dcn21_update(DCN21_FMT_BIT_DEPTH_CONTROL + opp, DCN21_FMT_SPATIAL_DITHER_EN
		| DCN21_FMT_SPATIAL_DITHER_MODE_MASK
		| DCN21_FMT_SPATIAL_DITHER_DEPTH_MASK
		| DCN21_FMT_HIGHPASS_RANDOM_ENABLE | DCN21_FMT_FRAME_RANDOM_ENABLE
		| DCN21_FMT_RGB_RANDOM_ENABLE, DCN21_FMT_SPATIAL_DITHER_EN
		| (1u << DCN21_FMT_SPATIAL_DITHER_DEPTH_SHIFT)
		| DCN21_FMT_HIGHPASS_RANDOM_ENABLE | DCN21_FMT_RGB_RANDOM_ENABLE);
	// opp1_set_clamping(): reset, then CLAMPING_FULL_RANGE.
	dcn21_update(DCN21_FMT_CLAMP_CNTL + opp, DCN21_FMT_CLAMP_DATA_EN
		| DCN21_FMT_CLAMP_COLOR_FORMAT_MASK, 0);
	dcn21_update(DCN21_FMT_CLAMP_CNTL + opp, DCN21_FMT_CLAMP_DATA_EN
		| DCN21_FMT_CLAMP_COLOR_FORMAT_MASK, DCN21_FMT_CLAMP_DATA_EN);
	// opp1_set_pixel_encoding(): RGB.
	dcn21_update(DCN21_FMT_CONTROL + opp, DCN21_FMT_PIXEL_ENCODING_MASK
		| DCN21_FMT_SUBSAMPLING_MODE_MASK | DCN21_FMT_CBCR_BIT_REDUCTION_BYPASS,
		0);
	// opp1_set_dyn_expansion(): reset; DVI is not in the list that enables it.
	dcn21_update(DCN21_FMT_DYNAMIC_EXP_CNTL + opp,
		DCN21_FMT_DYNAMIC_EXP_EN | DCN21_FMT_DYNAMIC_EXP_MODE, 0);
}


// optc1_set_drr() with zero parameters: only optc2_setup_manual_trigger().
// Then optc1_set_static_screen_control(event 0, 2 frames).
static void
dcn21_drr_and_static_screen(uint32 otgIndex)
{
	uint32 otg = otgIndex * DCN21_OTG_STRIDE;
	dcn21_update(DCN21_OTG_V_TOTAL_CONTROL + otg, DCN21_OTG_V_TOTAL_MIN_SEL
		| DCN21_OTG_V_TOTAL_MAX_SEL | DCN21_OTG_FORCE_LOCK_ON_EVENT
		| DCN21_OTG_SET_V_TOTAL_MIN_MASK_MASK, DCN21_OTG_V_TOTAL_MIN_SEL
		| DCN21_OTG_V_TOTAL_MAX_SEL
		| ((1u << 1) << DCN21_OTG_SET_V_TOTAL_MIN_MASK_SHIFT));
	dcn21_write(DCN21_OTG_TRIGA_CNTL + otg,
		(kTrigaSource << DCN21_OTG_TRIGA_SOURCE_SELECT_SHIFT)
		| (otgIndex << DCN21_OTG_TRIGA_SOURCE_PIPE_SELECT_SHIFT)
		| (1u << DCN21_OTG_TRIGA_RISING_EDGE_DETECT_SHIFT)
		| DCN21_OTG_TRIGA_CLEAR);
	dcn21_write(DCN21_OTG_STATIC_SCREEN_CONTROL + otg,
		2u << DCN21_OTG_STATIC_SCREEN_FRAME_COUNT_SHIFT);
}


// dcn20_enable_stream_timing(), for one OTG without ODM. Returns an error
// instead of waiting without a limit.
static status_t
dcn21_enable_stream_timing(dcn21_head& head)
{
	const dcn_timing& t = head.timing;
	uint32 o = head.otg;
	uint32 otg = o * DCN21_OTG_STRIDE;
	uint32 odm = o * DCN21_ODM_STRIDE;
	uint32 opp = o * DCN21_OPP_STRIDE;

	// set_pixel_rate_div: dccg21_funcs has none.

	dcn_step("otg-clocks");	// round 8
	// optc1_enable_optc_clock(true).
	dcn21_update(DCN21_OPTC_INPUT_CLOCK_CONTROL + odm,
		DCN21_OPTC_INPUT_CLK_EN | DCN21_OPTC_INPUT_CLK_GATE_DIS,
		DCN21_OPTC_INPUT_CLK_EN | DCN21_OPTC_INPUT_CLK_GATE_DIS);
	bool optcOn = dcn21_wait_set(DCN21_OPTC_INPUT_CLOCK_CONTROL + odm,
		DCN21_OPTC_INPUT_CLK_ON, kClockOnTimeout);
	dcn21_update(DCN21_OTG_CLOCK_CONTROL + otg, DCN21_OTG_CLOCK_EN
		| DCN21_OTG_CLOCK_GATE_DIS, DCN21_OTG_CLOCK_EN
		| DCN21_OTG_CLOCK_GATE_DIS);
	head.clocksOn = true;
	bool otgOn = dcn21_wait_set(DCN21_OTG_CLOCK_CONTROL + otg,
		DCN21_OTG_CLOCK_ON, kClockOnTimeout);
	HEADLOG("otg%" B_PRIu32 " clocks optc %s otg %s\n", o,
		optcOn ? "on" : "OFF", otgOn ? "on" : "OFF");
	if (!optcOn || !otgOn)
		return B_TIMED_OUT;

	dcn_step("setpixelclock");	// round 8
	// program_pix_clk: dcn20_program_pix_clk() -> dce112_program_pix_clk():
	// SET_XTALIN_REF_SRC (0) for a PLL, no spread spectrum change on DCN.
	dcn21_set_pixel_clock_v1_7 clock;
	memset(&clock, 0, sizeof(clock));
	clock.pixclk_100hz = t.pixelKHz * 10;
	clock.pll_id = (uint8)(kAtomComboPhyPll0 + head.pll);
	clock.encoderobjid = head.encoderObject;
	clock.encoder_mode = head.hdmiSignal ? kAtomEncoderModeHdmi
		: kAtomEncoderModeDvi;
	clock.crtc_id = (uint8)o;
	status_t status = dcn21_run_table(kTableSetPixelClock, &clock,
		sizeof(clock));
	head.pixelClockOn = true;
	HEADLOG("setpixelclock: %s, pixel rate 0x%08" B_PRIx32 "\n",
		strerror(status), dcn21_read_seg1(DCN21_OTG_PIXEL_RATE_CNTL + o * 4));
	if (status != B_OK)
		return status;
	// dce112_program_pixel_clk_resync(): 8 bpc, so deep colour 0, on the
	// PHYPLL of this stream's PLL (clk_src_regs[pll] in dcn21_resource.c;
	// round 8: the trace writes PHYPLLB_PIXCLK_RESYNC_CNTL for HDMI-A-1).
	dcn21_update_seg1(DCN21_PHYPLL_PIXCLK_RESYNC_CNTL(head.pll),
		DCN21_PHYPLL_DCCG_DEEP_COLOR_CNTL_MASK, 0);

	dcn_step("otg-timing");	// round 8
	// optc1_program_timing().
	uint32 hBlankStart = t.hTotal - t.hFrontPorch;
	uint32 hBlankEnd = hBlankStart - t.hActive;
	uint32 vBlankStart = t.vTotal - t.vFrontPorch;
	uint32 vBlankEnd = vBlankStart - t.vActive;
	dcn21_write(DCN21_OTG_H_TOTAL + otg, t.hTotal - 1);
	dcn21_update(DCN21_OTG_H_SYNC_A + otg, 0x7fff7fffu, t.hSync << 16);
	dcn21_update(DCN21_OTG_H_BLANK_START_END + otg, 0x7fff7fffu,
		hBlankStart | (hBlankEnd << 16));
	dcn21_update(DCN21_OTG_H_SYNC_A_CNTL + otg, 1, t.hPositive ? 0 : 1);
	dcn21_write(DCN21_OTG_V_TOTAL + otg, t.vTotal - 1);
	// set_vtotal_min_max(v_total, v_total).
	dcn21_write(DCN21_OTG_V_TOTAL_MAX + otg, t.vTotal - 1);
	dcn21_write(DCN21_OTG_V_TOTAL_MIN + otg, t.vTotal - 1);
	dcn21_update(DCN21_OTG_V_SYNC_A + otg, 0x7fff7fffu, t.vSync << 16);
	dcn21_update(DCN21_OTG_V_BLANK_START_END + otg, 0x7fff7fffu,
		vBlankStart | (vBlankEnd << 16));
	dcn21_update(DCN21_OTG_V_SYNC_A_CNTL + otg, 1, t.vPositive ? 0 : 1);
	// DVI: start point 0, field number 0.
	dcn21_update(DCN21_OTG_INTERLACE_CONTROL + otg, 1, 0);
	dcn21_update(DCN21_VTG_CONTROL + o, DCN21_VTG_ENABLE, 0);
	dcn21_update(DCN21_OTG_CONTROL + otg,
		DCN21_OTG_START_POINT_CNTL | DCN21_OTG_FIELD_NUMBER_CNTL, 0);
	// optc1_program_global_sync(). Linux takes these from DML for the HUBP
	// fetch. This pipe has no plane. VSTARTUP counts lines back from the
	// start of active: vblank - 1 puts it at the first line of the blank.
	// VUPDATE offset 0 width 1, VREADY 1 (difference, see the doc).
	uint32 vstartup = t.vTotal - t.vActive - 1;
	if (vstartup > DCN21_OTG_VSTARTUP_MASK)
		vstartup = DCN21_OTG_VSTARTUP_MASK;
	dcn21_write(DCN21_OTG_VSTARTUP_PARAM + otg, vstartup);
	dcn21_write(DCN21_OTG_VUPDATE_PARAM + otg,
		1u << DCN21_OTG_VUPDATE_WIDTH_SHIFT);
	dcn21_write(DCN21_OTG_VREADY_PARAM + otg, 1);
	// optc1_set_vtg_params(program_fp2 true).
	uint32 vInit = t.vTotal - t.vFrontPorch;
	int32 lineStart = (int32)(vInit - t.vActive) - (int32)vstartup + 1;
	uint32 fp2 = lineStart < 0 ? (uint32)-lineStart : 0;
	dcn21_update(DCN21_VTG_CONTROL + o, DCN21_VTG_FP2_MASK
		| DCN21_VTG_VCOUNT_INIT_MASK, fp2 | (vInit << DCN21_VTG_VCOUNT_INIT_SHIFT));
	// OPTC_DATA_FORMAT 0 (RGB), OTG_H_TIMING_DIV_BY2 0.
	dcn21_update(DCN21_OPTC_DATA_FORMAT_CONTROL + odm,
		DCN21_OPTC_DATA_FORMAT_MASK, 0);
	dcn21_update(DCN21_OTG_H_TIMING_CNTL + otg, 1, 0);

	// set_out_rate_control: the DCN 2.0 MPC has none.
	// opp1_pipe_clock_control(true), opp2_program_left_edge_extra_pixel(RGB).
	dcn21_update(DCN21_OPP_PIPE_CONTROL + opp, DCN21_OPP_PIPE_CLOCK_EN,
		DCN21_OPP_PIPE_CLOCK_EN);
	head.oppClockOn = true;
	dcn21_update(DCN21_FMT_422_CONTROL + opp,
		DCN21_FMT_LEFT_EDGE_EXTRA_PIXEL_COUNT, 0);

	dcn_step("dpg");	// round 8
	// dcn20_blank_pixel_data(true) with visual_confirm: DPG colour squares
	// (opp2_set_disp_pattern_generator).
	dcn21_write(DCN21_DPG_DIMENSIONS + opp,
		(t.hActive << DCN21_DPG_WIDTH_SHIFT) | t.vActive);
	dcn21_write(DCN21_DPG_OFFSET_SEGMENT + opp, 0);
	dcn21_update(DCN21_DPG_CONTROL + opp, DCN21_DPG_CONTROL_FIELDS,
		DCN21_DPG_EN | (kDpgBitDepth8 << DCN21_DPG_BIT_DEPTH_SHIFT)
		| (6u << DCN21_DPG_VRES_SHIFT) | (6u << DCN21_DPG_HRES_SHIFT));

	// Nothing is started on a block that stopped answering.
	if (sAccessLost)
		return B_IO_ERROR;

	dcn_step("otg-enable");	// round 8
	// optc2_enable_crtc().
	dcn21_update(DCN21_OPTC_DATA_SOURCE_SELECT + odm,
		DCN21_OPTC_SEG0_SRC_SEL_MASK | DCN21_OPTC_NUM_OF_INPUT_SEGMENT,
		o << DCN21_OPTC_SEG0_SRC_SEL_SHIFT);
	dcn21_update(DCN21_VTG_CONTROL + o, DCN21_VTG_ENABLE, DCN21_VTG_ENABLE);
	dcn21_update(DCN21_OTG_CONTROL + otg, DCN21_OTG_DISABLE_POINT_MASK
		| DCN21_OTG_MASTER_EN, (3u << DCN21_OTG_DISABLE_POINT_SHIFT)
		| DCN21_OTG_MASTER_EN);
	head.otgStarted = true;

	// dcn20_wait_for_blank_complete(): up to 1000 x 100 us.
	int polls = 0;
	while (polls < kBlankPolls
		&& (dcn21_read(DCN21_DPG_STATUS + opp)
			& DCN21_DPG_DOUBLE_BUFFER_PENDING) != 0) {
		snooze(100);
		polls++;
	}
	if (polls == kBlankPolls) {
		HEADLOG("otg%" B_PRIu32 " dpg still pending after 100 ms\n", o);
		return B_TIMED_OUT;
	}

	dcn21_drr_and_static_screen(o);

	// Not in Linux: check that the OTG counts frames, so a pixel clock that
	// did not arrive stops here and not after the PHY is on.
	uint32 frame0 = dcn21_read(DCN21_OTG_STATUS_FRAME_COUNT + otg)
		& DCN21_OTG_FRAME_COUNT_MASK;
	snooze(100000);
	uint32 frame1 = dcn21_read(DCN21_OTG_STATUS_FRAME_COUNT + otg)
		& DCN21_OTG_FRAME_COUNT_MASK;
	HEADLOG("otg%" B_PRIu32 " control 0x%08" B_PRIx32 " frames %" B_PRIu32
		" -> %" B_PRIu32 " in 100 ms\n", o, dcn21_read(DCN21_OTG_CONTROL + otg),
		frame0, frame1);
	if (frame1 == frame0)
		return B_TIMED_OUT;
	return B_OK;
}


// Send one message on the VBIOS/display SMU mailbox (MP1 C2PMSG_67/83/91,
// Linux v6.12 rn_clk_mgr_vbios_smu.c). Used by Step 3 (dcn_hdmi_plane) to
// ensure DISPCLK/DPPCLK/DCFCLK and DisplayCount cover two active pipes.
static bool
dcn21_vbios_smu_send(uint32 msg, uint32 param, uint32* _resp)
{
	if (_resp != NULL)
		*_resp = 0;
	for (int i = 0; i < 1000; i++) {
		uint32 r = Read32(OUT, kVbiosSmuRespByte);
		if (r != 0 && r != 0xffffffff)
			break;
		snooze(100);
	}
	Write32(OUT, kVbiosSmuRespByte, 0);
	Write32(OUT, kVbiosSmuParamByte, param);
	Write32(OUT, kVbiosSmuMsgByte, msg);
	uint32 resp = 0;
	for (int i = 0; i < 10000; i++) {
		resp = Read32(OUT, kVbiosSmuRespByte);
		if (resp != 0)
			break;
		snooze(100);
	}
	if (_resp != NULL)
		*_resp = resp;
	return resp == 1;
}


// CEA-861 AVI InfoFrame (Version 2, Type 0x82, Length 13) + HDMI packet
// enable, following Linux v6.12 dcn10_stream_encoder.c
// enc1_stream_encoder_hdmi_set_stream_attribute() and
// enc1_update_hdmi_info_packets().
static void
dcn21_program_hdmi_signal(const dcn21_head& head)
{
	uint32 dig = head.dig * DCN21_DIG_STRIDE;
	bool scramble = head.hdmiScramble
		|| head.timing.pixelKHz > kHdmiScrambleThresholdKHz;

	// HDMI_CONTROL: packet gen v1, keepout mode, 8 bpc (deep color off),
	// optional HDMI 2.0 TMDS scrambling (>340 MHz or dcn_hdmi_scrambling).
	uint32 hdmiCntl = DCN21_HDMI_KEEPOUT_MODE | DCN21_HDMI_PACKET_GEN_VERSION;
	if (scramble) {
		hdmiCntl |= DCN21_HDMI_DATA_SCRAMBLE_EN;
		if (head.timing.pixelKHz > kHdmiScrambleThresholdKHz)
			hdmiCntl |= DCN21_HDMI_CLOCK_CHANNEL_RATE;
	}
	dcn21_write(DCN21_HDMI_CONTROL + dig, hdmiCntl);
	dcn21_write(DCN21_HDMI_DB_CONTROL + dig, 0);
	dcn21_write(DCN21_HDMI_GC + dig, 0);
	dcn21_write(DCN21_HDMI_VBI_PACKET_CONTROL + dig,
		DCN21_HDMI_NULL_SEND | DCN21_HDMI_GC_SEND | DCN21_HDMI_GC_CONT);

	if (head.hdmiAvi) {
		// CEA-861 AVI InfoFrame payload (13 bytes, RGB 8 bpc):
		// PB1: Y=0 (RGB), A0=1 (active format valid), B=0, S=0 -> 0x10
		// PB2: C=0 (no data), M=0 (no data), R=8 (same as picture) -> 0x08
		// PB3: ITC=0, EC=0, Q=2 (full) or Q=1 (limited), SC=0
		uint8 pb[13];
		memset(pb, 0, sizeof(pb));
		pb[0] = 0x10;
		pb[1] = 0x08;
		pb[2] = head.hdmiLimited ? (1u << 2) : (2u << 2);
		uint32 sum = 0x82u + 0x02u + 13u;
		for (int i = 0; i < 13; i++)
			sum += pb[i];
		uint8 checksum = (uint8)((256u - (sum & 0xffu)) & 0xffu);

		// Pack into AFMT_GENERIC_HDR (hb0 | hb1<<8 | hb2<<16) and
		// AFMT_GENERIC_0..3 (checksum + pb[0..12]).
		uint32 hdr = 0x82u | (0x02u << 8) | (13u << 16);
		uint32 d0 = (uint32)checksum | ((uint32)pb[0] << 8)
			| ((uint32)pb[1] << 16) | ((uint32)pb[2] << 24);
		uint32 d1 = (uint32)pb[3] | ((uint32)pb[4] << 8)
			| ((uint32)pb[5] << 16) | ((uint32)pb[6] << 24);
		uint32 d2 = (uint32)pb[7] | ((uint32)pb[8] << 8)
			| ((uint32)pb[9] << 16) | ((uint32)pb[10] << 24);
		uint32 d3 = (uint32)pb[11] | ((uint32)pb[12] << 8);

		dcn21_update(DCN21_AFMT_INFOFRAME_CONTROL0 + dig,
			DCN21_AFMT_AVI_INFO_VERSION_MASK,
			2u << DCN21_AFMT_AVI_INFO_VERSION_SHIFT);
		dcn21_write(DCN21_AFMT_GENERIC_HDR + dig, hdr);
		dcn21_write(DCN21_AFMT_GENERIC_0 + dig, d0);
		dcn21_write(DCN21_AFMT_GENERIC_0 + 1 + dig, d1);
		dcn21_write(DCN21_AFMT_GENERIC_0 + 2 + dig, d2);
		dcn21_write(DCN21_AFMT_GENERIC_0 + 3 + dig, d3);
		dcn21_write(DCN21_HDMI_INFOFRAME_CONTROL1 + dig, 2u);
		dcn21_update(DCN21_HDMI_INFOFRAME_CONTROL0 + dig,
			DCN21_HDMI_AVI_INFO_SEND | DCN21_HDMI_AVI_INFO_CONT,
			DCN21_HDMI_AVI_INFO_SEND | DCN21_HDMI_AVI_INFO_CONT);
	}

	HEADLOG("hdmi dig%" B_PRIu32 ": cntl 0x%08" B_PRIx32 " avi %s range %s"
		" scramble %s\n", head.dig, dcn21_read(DCN21_HDMI_CONTROL + dig),
		head.hdmiAvi ? "on" : "off", head.hdmiLimited ? "limited" : "full",
		scramble ? "on" : "off");
}


// Step 3 (dcn_hdmi_plane true): allocate a real linear XRGB8888 scanout buffer
// in visible VRAM, raise display clocks via VBIOS SMU, program HUBP + DPP +
// MPC for pipe head.otg, and turn off OPP DPG so the real buffer scans out.
// Linux v6.12: dcn20_hubp.c, dcn10_mpc.c, rn_clk_mgr_vbios_smu.c.
static status_t
dcn21_enable_real_plane(dcn21_head& head)
{
	uint32 width = head.timing.hActive;
	uint32 height = head.timing.vActive;
	uint32 pitchPixels = (width + 63u) & ~63u;
	uint64 pitchBytes = (uint64)pitchPixels * 4u;
	uint64 bytes = pitchBytes * height;
	uint64 vramOffset = 0;
	uint8* cpu = NULL;
	status_t alloc = radeon_vram_alloc(bytes, 4096, &vramOffset, &cpu);
	if (alloc != B_OK || cpu == NULL) {
		HEADLOG("plane vram alloc %" B_PRIu64 " bytes failed: %s\n", bytes,
			strerror(alloc));
		return alloc == B_OK ? B_NO_MEMORY : alloc;
	}

	// Paint a distinct R5 test frame (slate blue fill, white 8px border,
	// amber diagonal band) so it is unmistakable vs OPP DPG colour squares.
	for (uint32 y = 0; y < height; y++) {
		uint32* row = (uint32*)(cpu + (uint64)y * pitchBytes);
		for (uint32 x = 0; x < width; x++) {
			bool border = x < 8 || y < 8 || x >= width - 8 || y >= height - 8;
			bool band = (x > y ? x - y : y - x) < 16;
			row[x] = border ? 0x00f4f4f4u : (band ? 0x00f0a830u : 0x001c3552u);
		}
	}

	// Ensure DISPCLK/DPPCLK/DCFCLK and DisplayCount cover two active pipes.
	uint32 minClkMHz = (head.timing.pixelKHz + 999u) / 1000u;
	if (minClkMHz < 720)
		minClkMHz = 720;
	uint32 rDisp = 0, rDpp = 0, rDcf = 0, rCnt = 0;
	dcn21_vbios_smu_send(kVbiosSmuSetDisplayCount, 2, &rCnt);
	dcn21_vbios_smu_send(kVbiosSmuSetDispclk, minClkMHz, &rDisp);
	dcn21_vbios_smu_send(kVbiosSmuSetDppclk, minClkMHz, &rDpp);
	dcn21_vbios_smu_send(kVbiosSmuSetHardMinDcfclk, 400, &rDcf);

	// GPU MC address of the visible VRAM buffer: MMHUB MC_VM_FB_LOCATION_BASE
	// (0x1a82c in mmhub_1_0_offset.h, verified 0x0000f400 on 5625U in Round 2).
	uint32 fbLoc = Read32(OUT, 0x1a82cu * 4u);
	uint64 fbBase = ((uint64)(fbLoc & 0xffffu)) << 24;
	if (fbBase == 0)
		fbBase = 0xf400000000ull;
	uint64 surfMc = fbBase + vramOffset;

	uint32 o = head.otg;
	uint32 hubp = o * DCN21_HUBP_STRIDE;
	uint32 dpp = o * DCN21_DPP_STRIDE;
	uint32 mpcc = o * DCN21_MPCC_STRIDE;
	uint32 opp = o * DCN21_OPP_STRIDE;

	// HUBP clock + linear ARGB8888 surface + viewport + primary address.
	dcn21_update(DCN21_HUBP_CLK_CNTL + hubp, DCN21_HUBP_CLOCK_ENABLE,
		DCN21_HUBP_CLOCK_ENABLE);
	dcn21_write(DCN21_HUBP_SURFACE_CONFIG + hubp,
		DCN21_HUBP_PIXEL_FMT_ARGB8888);
	dcn21_write(DCN21_HUBPREQ_SURFACE_PITCH + hubp, pitchPixels - 1);
	dcn21_write(DCN21_HUBP_PRI_VIEWPORT_START + hubp, 0);
	dcn21_write(DCN21_HUBP_PRI_VIEWPORT_DIM + hubp, (height << 16) | width);
	dcn21_write(DCN21_HUBPREQ_PRIMARY_ADDRESS_HIGH + hubp,
		(uint32)(surfMc >> 32));
	dcn21_write(DCN21_HUBPREQ_PRIMARY_ADDRESS + hubp, (uint32)surfMc);
	dcn21_update(DCN21_HUBP_DCHUBP_CNTL + hubp, DCN21_HUBP_BLANK_EN, 0);

	// DPP bypass (DSCL + CM).
	dcn21_write(DCN21_DSCL_SCL_MODE + dpp, 0);
	dcn21_write(DCN21_CM_CONTROL + dpp, 0);

	// MPC: route DPP o -> MPCC o -> OPP o (mode 1 = top layer pass-through).
	dcn21_write(DCN21_MPCC_TOP_SEL + mpcc, o);
	dcn21_write(DCN21_MPCC_BOT_SEL + mpcc, 0xfu);
	dcn21_write(DCN21_MPCC_OPP_ID + mpcc, o);
	dcn21_write(DCN21_MPCC_CONTROL + mpcc, 1u);
	dcn21_write(DCN21_MPC_OUT_MUX + o * DCN21_MPC_OUT_MUX_STRIDE, o);

	// Disable OPP DPG so the real HUBP/DPP/MPC stream scans out.
	dcn21_update(DCN21_DPG_CONTROL + opp, DCN21_DPG_EN, 0);
	head.planeOn = true;

	HEADLOG("plane on: hubp%" B_PRIu32 " surf 0x%" B_PRIx64 " %" B_PRIu32
		"x%" B_PRIu32 " pitch %" B_PRIu32 " smu(cnt=%" B_PRIu32 " disp=%"
		B_PRIu32 " dpp=%" B_PRIu32 " dcf=%" B_PRIu32 ")\n", o, surfMc, width,
		height, pitchPixels, rCnt, rDisp, rDpp, rDcf);
	return sAccessLost ? B_IO_ERROR : B_OK;
}


// Post-check_access DMCUB state log + opt-in dmub_srv_hw_init
// (docs/DISPLAY-DCN.md, round 6; Linux v6.12 amdgpu_dm.c:1149-1310).
void
dcn21_dmub_hw_init()
{
	uint32 cntl = dcn21_read(DCN21_DMCUB_CNTL);
	uint32 mem = dcn21_read(DCN21_DMCUB_MEM_CNTL);
	uint32 scratch0 = dcn21_read(DCN21_DMCUB_SCRATCH0);
	uint32 inBase = dcn21_read(DCN21_DMCUB_INBOX1_BASE);
	uint32 inSize = dcn21_read(DCN21_DMCUB_INBOX1_SIZE);
	uint32 inRptr = dcn21_read(DCN21_DMCUB_INBOX1_RPTR);
	uint32 inWptr = dcn21_read(DCN21_DMCUB_INBOX1_WPTR);
	HEADLOG("dmub state: cntl 0x%08" B_PRIx32 " (%s) mem 0x%08" B_PRIx32
		" scratch0 0x%08" B_PRIx32 " inbox1 base 0x%08" B_PRIx32 " sz 0x%"
		B_PRIx32 " r %" B_PRIu32 " w %" B_PRIu32 "\n",
		cntl, (cntl & DCN21_DMCUB_ENABLE) != 0 ? "enabled" : "off",
		mem, scratch0, inBase, inSize, inRptr, inWptr);

	if (!dcn_setting("dcn_dmub_hw_init", false))
		return;
	if (cntl == 0xffffffff || (cntl & DCN21_DMCUB_ENABLE) != 0)
		return;

	// Round 7: dmub_srv_hw_init() for firmware the PSP loaded (Linux v6.12
	// dmub_srv.c dmub_srv_hw_init(), dmub_dcn20.c reset, setup_windows,
	// setup_outbox0, setup_mailbox, setup_out_mailbox, reset_release), in
	// that order, with the sizes and values of the 5625U mmiotrace
	// (docs/DISPLAY-DCN.md, "DMUB start, Linux and R5"). One VRAM block
	// holds the VBIOS copy (CW3), the mailbox (REGION4), the trace buffer
	// (CW5/REGION5) and the firmware state (CW6). CW2 (data) is empty, as
	// in the trace. CW0 and CW1 belong to the PSP load.
	const uint32 kBiosBytes = gInfo->shared_info->rom_size;
	const uint32 kMailboxBytes = 0x4000;	// 2 x DMUB_RB_SIZE (trace)
	const uint32 kRingBytes = 0x2000;
	const uint32 kTraceBytes = 0x440;		// trace: REGION5 top 0x43f
	const uint32 kTraceEntryOffset = 0x10;	// trace: OUTBOX0 base 0xa0000010
	const uint32 kFwStateBytes = 0x1200;	// trace: CW6 top 0x66001200
	if (gInfo->rom == NULL || kBiosBytes == 0 || kBiosBytes > 0x100000) {
		HEADLOG("dmub_hw_init: no VBIOS copy (%" B_PRIu32 " bytes)\n",
			kBiosBytes);
		return;
	}
	uint64 biosAt = 0;
	uint64 mailAt = (biosAt + kBiosBytes + 0xfff) & ~(uint64)0xfff;
	uint64 traceAt = mailAt + kMailboxBytes;
	uint64 stateAt = (traceAt + kTraceBytes + 0xfff) & ~(uint64)0xfff;
	uint64 blockBytes = (stateAt + kFwStateBytes + 0xfff) & ~(uint64)0xfff;
	uint64 vramOffset = 0;
	uint8* cpu = NULL;
	if (radeon_vram_alloc(blockBytes, 4096, &vramOffset, &cpu) != B_OK
		|| cpu == NULL) {
		HEADLOG("dmub_hw_init: vram alloc %" B_PRIu64 " bytes failed\n",
			blockBytes);
		return;
	}
	memset(cpu, 0, blockBytes);
	memcpy(cpu + biosAt, gInfo->rom, kBiosBytes);

	// dmub_dcn20_translate_addr(): gpu - fb_base + fb_offset. The block's
	// GPU address is fb_base + vramOffset, so the DMCUB offset is
	// fb_offset + vramOffset. fb_offset is MC_VM_FB_OFFSET << 24 (GC,
	// gc_9_0_offset.h mmMC_VM_FB_OFFSET 0x096b, byte 0xa5ac; trace 0x810).
	uint64 fbOffset = (uint64)(Read32(OUT, 0xa5acu) & 0xffffffu) << 24;
	if (fbOffset == 0) {
		HEADLOG("dmub_hw_init: MC_VM_FB_OFFSET reads 0\n");
		return;
	}
	uint64 dmcub = fbOffset + vramOffset;

	if (!dcn_marker_arm("dmub-hw-init"))
		return;
	// dmub_dcn20_reset(): firmware not running (SOFT_RESET set), so no
	// GPINT stop. SOFT_RESET 1, ENABLE 0, DMUIF reset, rings and SCRATCH0 0.
	dcn21_update(DCN21_DMCUB_CNTL, DCN21_DMCUB_SOFT_RESET,
		DCN21_DMCUB_SOFT_RESET);
	dcn21_update(DCN21_DMCUB_CNTL, DCN21_DMCUB_ENABLE, 0);
	dcn21_update(DCN21_MMHUBBUB_SOFT_RESET, DCN21_DMUIF_SOFT_RESET,
		DCN21_DMUIF_SOFT_RESET);
	dcn21_write(DCN21_DMCUB_INBOX1_RPTR, 0);
	dcn21_write(DCN21_DMCUB_INBOX1_WPTR, 0);
	dcn21_write(DCN21_DMCUB_OUTBOX1_RPTR, 0);
	dcn21_write(DCN21_DMCUB_OUTBOX1_WPTR, 0);
	dcn21_write(DCN21_DMCUB_SCRATCH0, 0);
	if (sAccessLost) {
		dcn_marker_clear();
		return;
	}

	// dmub_dcn20_setup_windows(): CW2 empty, CW3 VBIOS, REGION4 mailbox
	// (firmware 1.1 has no cached inbox, dmub_dcn20_use_cached_inbox()),
	// CW5 and REGION5 trace buffer, CW6 firmware state.
	dcn21_write(DCN21_DMCUB_CW_OFFSET(2), 0);
	dcn21_write(DCN21_DMCUB_CW_OFFSET_HIGH(2), 0);
	dcn21_write(DCN21_DMCUB_CW_BASE(2), 0);
	dcn21_write(DCN21_DMCUB_CW_TOP(2), 0);
	uint64 at = dmcub + biosAt;
	dcn21_write(DCN21_DMCUB_CW_OFFSET(3), (uint32)at);
	dcn21_write(DCN21_DMCUB_CW_OFFSET_HIGH(3), (uint32)(at >> 32));
	dcn21_write(DCN21_DMCUB_CW_BASE(3), 0x63000000u);
	dcn21_write(DCN21_DMCUB_CW_TOP(3), DCN21_DMCUB_WINDOW_ENABLE
		| ((0x63000000u + kBiosBytes) & DCN21_DMCUB_TOP_MASK));
	at = dmcub + mailAt;
	dcn21_write(DCN21_DMCUB_REGION4_OFFSET, (uint32)at);
	dcn21_write(DCN21_DMCUB_REGION4_OFFSET_HIGH, (uint32)(at >> 32));
	dcn21_write(DCN21_DMCUB_REGION4_TOP, DCN21_DMCUB_WINDOW_ENABLE
		| ((kMailboxBytes - 1) & DCN21_DMCUB_TOP_MASK));
	at = dmcub + traceAt;
	dcn21_write(DCN21_DMCUB_CW_OFFSET(5), (uint32)at);
	dcn21_write(DCN21_DMCUB_CW_OFFSET_HIGH(5), (uint32)(at >> 32));
	dcn21_write(DCN21_DMCUB_CW_BASE(5), 0x65000000u);
	dcn21_write(DCN21_DMCUB_CW_TOP(5), DCN21_DMCUB_WINDOW_ENABLE
		| ((0x65000000u + kTraceBytes) & DCN21_DMCUB_TOP_MASK));
	dcn21_write(DCN21_DMCUB_REGION5_OFFSET, (uint32)at);
	dcn21_write(DCN21_DMCUB_REGION5_OFFSET_HIGH, (uint32)(at >> 32));
	dcn21_write(DCN21_DMCUB_REGION5_TOP, DCN21_DMCUB_WINDOW_ENABLE
		| ((kTraceBytes - 1) & DCN21_DMCUB_TOP_MASK));
	at = dmcub + stateAt;
	dcn21_write(DCN21_DMCUB_CW_OFFSET(6), (uint32)at);
	dcn21_write(DCN21_DMCUB_CW_OFFSET_HIGH(6), (uint32)(at >> 32));
	dcn21_write(DCN21_DMCUB_CW_BASE(6), 0x66000000u);
	dcn21_write(DCN21_DMCUB_CW_TOP(6), DCN21_DMCUB_WINDOW_ENABLE
		| ((0x66000000u + kFwStateBytes) & DCN21_DMCUB_TOP_MASK));
	// setup_outbox0(), setup_mailbox(), setup_out_mailbox() (uncached).
	dcn21_write(DCN21_DMCUB_OUTBOX0_BASE, 0xa0000000u + kTraceEntryOffset);
	dcn21_write(DCN21_DMCUB_OUTBOX0_SIZE, kTraceBytes - kTraceEntryOffset);
	dcn21_write(DCN21_DMCUB_INBOX1_BASE, 0x80000000u);
	dcn21_write(DCN21_DMCUB_INBOX1_SIZE, kRingBytes);
	dcn21_write(DCN21_DMCUB_OUTBOX1_BASE, 0x80000000u + kRingBytes);
	dcn21_write(DCN21_DMCUB_OUTBOX1_SIZE, kMailboxBytes - kRingBytes);
	// enable_dmub_boot_options() and skip_dmub_panel_power_sequence(false):
	// SCRATCH14 0 in the trace.
	dcn21_write(DCN21_DMCUB_SCRATCH14, 0);
	// dmub_dcn20_reset_release(): DMUIF out of reset, SCRATCH15 = PSP
	// version & 0x001100ff (0 in the trace), ENABLE + TRACEPORT_EN, then
	// SOFT_RESET 0.
	dcn21_update(DCN21_MMHUBBUB_SOFT_RESET, DCN21_DMUIF_SOFT_RESET, 0);
	dcn21_write(DCN21_DMCUB_SCRATCH15, 0);
	dcn21_update(DCN21_DMCUB_CNTL,
		DCN21_DMCUB_ENABLE | DCN21_DMCUB_TRACEPORT_EN,
		DCN21_DMCUB_ENABLE | DCN21_DMCUB_TRACEPORT_EN);
	dcn21_update(DCN21_DMCUB_CNTL, DCN21_DMCUB_SOFT_RESET, 0);
	// dm_dmub_hw_init() then waits for the firmware (dmub_srv_wait_for_
	// auto_load): SCRATCH0 bits 0 and 1 (the trace reads 0x3 at once).
	bool ready = dcn21_wait_set(DCN21_DMCUB_SCRATCH0, 1u, 100000);
	dcn_marker_clear();
	HEADLOG("dmub_hw_init: %s (cntl 0x%08" B_PRIx32 " scratch0 0x%08" B_PRIx32
		")\n", ready ? "DMUB hardware initialized" : "scratch0 timeout",
		dcn21_read(DCN21_DMCUB_CNTL), dcn21_read(DCN21_DMCUB_SCRATCH0));
}


// link_set_dpms_on() for a DVI or HDMI signal.
static status_t
dcn21_dpms_on(dcn21_head& head)
{
	const dcn_timing& t = head.timing;
	uint32 dig = head.dig * DCN21_DIG_STRIDE;

	dcn_step("encoder-setup");	// round 8
	// dcn10_link_encoder_setup(DVI or HDMI).
	dcn21_update(DCN21_DIG_BE_CNTL + dig, DCN21_DIG_MODE_MASK,
		(head.hdmiSignal ? DCN21_DIG_MODE_HDMI : DCN21_DIG_MODE_DVI)
			<< DCN21_DIG_MODE_SHIFT);

	// setup_dio_stream_attribute(): enc1_setup_stereo_sync(otg, false), then
	// enc1_stream_encoder_{dvi,hdmi}_set_stream_attribute().
	dcn21_update(DCN21_DIG_FE_CNTL + dig, DCN21_DIG_STEREOSYNC_SELECT_MASK
		| DCN21_DIG_STEREOSYNC_GATE_EN, (head.otg
			<< DCN21_DIG_STEREOSYNC_SELECT_SHIFT) | DCN21_DIG_STEREOSYNC_GATE_EN);
	dcn21_dig_encoder_stream_setup_v1_5 stream;
	memset(&stream, 0, sizeof(stream));
	stream.digid = (uint8)head.dig;
	stream.action = kAtomEncoderCmdStreamSetup;
	stream.digmode = head.hdmiSignal ? kAtomEncoderModeHdmi
		: kAtomEncoderModeDvi;
	stream.lanenum = 4;
	stream.pclk_10khz = t.pixelKHz / 10;
	status_t status = dcn21_run_table(kTableDigEncoderControl, &stream,
		sizeof(stream));
	HEADLOG("digxencodercontrol stream setup: %s\n", strerror(status));
	if (status != B_OK)
		return status;
	dcn21_update(DCN21_DIG_FE_CNTL + dig, DCN21_DIG_TMDS_PIXEL_ENCODING
		| DCN21_DIG_TMDS_COLOR_FORMAT_MASK, 0);

	dcn_step("hdmi-signal");	// round 8
	// Real HDMI signalling + AVI infoframe + optional HDMI 2.0 scrambling.
	if (head.hdmiSignal)
		dcn21_program_hdmi_signal(head);

	// enable_link_hdmi(): setup_dio_stream_encoder() connects the back end
	// to this front end (dcn10_link_encoder_connect_dig_be_to_fe); the
	// DCN 2.1 stream encoder has no enable_stream, map_stream_to_link,
	// set_input_mode or enable_fifo.
	dcn21_update(DCN21_DIG_BE_CNTL + dig, DCN21_DIG_FE_SOURCE_SELECT_MASK,
		dcn21_read(DCN21_DIG_BE_CNTL + dig) | ((1u << head.dig)
			<< DCN21_DIG_FE_SOURCE_SELECT_SHIFT));
	head.beConnected = true;
	if (sAccessLost)
		return B_IO_ERROR;

	dcn_step("transmitter-on");	// round 8
	// dcn10_link_encoder_enable_tmds_output(): VBIOS transmitter enable.
	dcn21_dig_transmitter_control_v1_6 tx;
	memset(&tx, 0, sizeof(tx));
	tx.phyid = (uint8)head.dig;
	tx.action = kAtomTransmitterEnable;
	tx.digmode = head.hdmiSignal ? kAtomDigModeV6Hdmi : kAtomDigModeV6Dvi;
	tx.lanenum = 4;
	tx.symclk_10khz = t.pixelKHz / 10;
	tx.hpdsel = (uint8)(head.hpd + 1);
	tx.digfe_sel = 0;	// dig_encoder_sel_to_atom() is 0 after DCE 8
	tx.connobj_id = head.connectorObject;
	status = dcn21_run_table(kTableTransmitterControl, &tx, sizeof(tx));
	HEADLOG("dig1transmittercontrol enable: %s\n", strerror(status));
	if (status != B_OK)
		return status;
	head.phyOn = true;

	return B_OK;
}


status_t
dcn21_head_start(const dcn_connector_state* state, const edid1_info* edid)
{
	if (state == NULL || edid == NULL
		|| state->connector >= ATOM_MAX_SUPPORTED_DEVICE)
		return B_BAD_VALUE;
	connector_info* connector = gConnector[state->connector];
	HEADLOG("connector %" B_PRIu32 " start (dcn_hdmi_modeset true)\n",
		state->connector);

	dcn21_head head;
	memset(&head, 0, sizeof(head));
	head.hdmiSignal = dcn_setting("dcn_hdmi_signal", false);
	head.hdmiAvi = dcn_setting("dcn_hdmi_avi", head.hdmiSignal);
	head.hdmiLimited = dcn_setting("dcn_hdmi_limited_range", false);
	head.hdmiScramble = dcn_setting("dcn_hdmi_scrambling", false);
	head.realPlane = dcn_setting("dcn_hdmi_plane", false);
	sAccessLost = false;

	uint32 dmcub = dcn21_read(DCN21_DMCUB_CNTL);
	if (dmcub == 0xffffffff
		|| ((dmcub & DCN21_DMCUB_ENABLE) != 0
			&& !dcn_setting("dcn_dmub_allow_vbios", false))) {
		HEADLOG("dmcub cntl 0x%08" B_PRIx32 ": %s, not started\n", dmcub,
			dmcub == 0xffffffff ? "does not answer"
				: "DMCUB is enabled (set dcn_dmub_allow_vbios true to override)");
		return B_NOT_ALLOWED;
	}
	uint32 maxKHz = head.hdmiSignal ? kHdmi20MaxKHz : kDviSingleLinkKHz;
	if (!dcn_timing_from_edid(edid, maxKHz, &head.timing)) {
		HEADLOG("no EDID timing up to %" B_PRIu32 " kHz, not started\n",
			maxKHz);
		return B_NOT_SUPPORTED;
	}
	int32 transmitter = dcn21_transmitter(connector->encoder);
	if (transmitter < 0 || (uint32)transmitter >= DCN21_DIG_COUNT) {
		HEADLOG("encoder 0x%x enum %" B_PRIu32 " has no DCN 2.1 DIG, not"
			" started\n", (unsigned)connector->encoder.objectID,
			connector->encoder.linkEnumeration);
		return B_NOT_SUPPORTED;
	}
	if (state->hpd < 0) {
		HEADLOG("no HPD pin, not started\n");
		return B_NOT_SUPPORTED;
	}
	head.dig = (uint32)transmitter;
	head.pll = head.dig;
	HEADLOG("connector %" B_PRIu32 " encoder 0x%x enum %" B_PRIu32
		" -> transmitter %" B_PRIu32 ", pll combophy%" B_PRIu32 "\n",
		state->connector, (unsigned)connector->encoder.objectID,
		connector->encoder.linkEnumeration, head.dig, head.pll);
	head.hpd = state->hpd;
	head.encoderObject = (uint8)connector->encoder.objectID;
	head.connectorObject = (uint8)connector->objectID;

	// command_table2.c picks these implementations by revision.
	uint8 frev;
	uint8 crev;
	if (atom_parse_cmd_header(gAtomContext, kTableSetPixelClock, &frev, &crev)
			!= B_OK || crev != 7
		|| atom_parse_cmd_header(gAtomContext, kTableDigEncoderControl, &frev,
			&crev) != B_OK || crev != 5
		|| atom_parse_cmd_header(gAtomContext, kTableTransmitterControl, &frev,
			&crev) != B_OK || crev != 6) {
		HEADLOG("VBIOS tables are not setpixelclock 7, digxencodercontrol 5"
			" and dig1transmittercontrol 6, not started\n");
		return B_NOT_SUPPORTED;
	}

	// The DIG of this connector must be free: no front end routed to it.
	uint32 beCntl = dcn21_read(DCN21_DIG_BE_CNTL + head.dig * DCN21_DIG_STRIDE);
	if ((beCntl & DCN21_DIG_FE_SOURCE_SELECT_MASK) != 0) {
		HEADLOG("dig%" B_PRIu32 " be 0x%08" B_PRIx32 " is in use, not started\n",
			head.dig, beCntl);
		return B_BUSY;
	}

	// The first OTG the firmware left off; the panel's OTG is on.
	bool found = false;
	for (uint32 i = 0; i < DCN21_OTG_COUNT; i++) {
		uint32 control = dcn21_read(DCN21_OTG_CONTROL + i * DCN21_OTG_STRIDE);
		if ((control & (DCN21_OTG_MASTER_EN | DCN21_OTG_CURRENT_MASTER_EN))
				== 0) {
			head.otg = i;
			found = true;
			break;
		}
	}
	if (!found) {
		HEADLOG("no free OTG, not started\n");
		return B_BUSY;
	}

	HEADLOG("connector %" B_PRIu32 " otg%" B_PRIu32 " dig%" B_PRIu32 " phy %"
		B_PRIu32 " pll combophy%" B_PRIu32 " hpd%" B_PRId32 " mode %" B_PRIu32
		"x%" B_PRIu32 " total %" B_PRIu32 "x%" B_PRIu32 " %" B_PRIu32
		" kHz %s\n", state->connector, head.otg, head.dig, head.dig, head.pll,
		head.hpd + 1,
		head.timing.hActive, head.timing.vActive, head.timing.hTotal,
		head.timing.vTotal, head.timing.pixelKHz,
		head.hdmiSignal ? "hdmi" : "dvi");

	// Round 8: the panel's PHY (the DIG whose back end has a front end)
	// and its PLL are never touched.
	for (uint32 i = 0; i < DCN21_DIG_COUNT; i++) {
		uint32 be = dcn21_read(DCN21_DIG_BE_CNTL + i * DCN21_DIG_STRIDE);
		if (be != 0xffffffff && (be & DCN21_DIG_FE_SOURCE_SELECT_MASK) != 0
			&& i == head.pll) {
			HEADLOG("pll combophy%" B_PRIu32 " belongs to the lit dig%" B_PRIu32
				", not started\n", head.pll, i);
			return B_BUSY;
		}
	}

	uint32 opp = head.otg * DCN21_OPP_STRIDE;
	uint32 otg = head.otg * DCN21_OTG_STRIDE;

	dcn_step("fmt");	// round 8
	// dce110_apply_single_controller_ctx_to_hw(), in its order.
	// disable_stream_gating: DSC only; no DSC on this stream.
	dcn21_program_fmt(opp);
	status_t status = dcn21_enable_stream_timing(head);
	if (status != B_OK) {
		dcn21_head_off(head);
		return status;
	}
	// dcn20_setup_vupdate_interrupt(): start line from
	// dcn10_get_vupdate_offset_from_vsync().
	int32 asicBlankEnd = (int32)(head.timing.vTotal
		- (head.timing.vActive + head.timing.vFrontPorch));
	int32 vstartup = (int32)(dcn21_read(DCN21_OTG_VSTARTUP_PARAM + otg)
		& DCN21_OTG_VSTARTUP_MASK);
	int32 startLine = asicBlankEnd - vstartup + 1;
	if (startLine < 0)
		startLine = 0;
	dcn21_write(DCN21_OTG_VERTICAL_INTERRUPT2_POSITION + otg,
		(uint32)startLine & DCN21_OTG_FIELD15_MASK);
	// set_drr and set_static_screen_control again, as the caller does.
	dcn21_drr_and_static_screen(head.otg);
	dcn_step("dig-connect");	// round 8
	// enc1_dig_connect_to_otg().
	dcn21_update(DCN21_DIG_FE_CNTL + head.dig * DCN21_DIG_STRIDE,
		DCN21_DIG_SOURCE_SELECT_MASK, head.otg);

	status = dcn21_dpms_on(head);
	if (status != B_OK) {
		dcn21_head_off(head);
		return status;
	}

	dcn_step("plane");	// round 8
	if (head.realPlane) {
		status = dcn21_enable_real_plane(head);
		if (status != B_OK)
			HEADLOG("real plane failed (%s); keeping DPG output\n",
				strerror(status));
	}

	snooze(100000);
	uint32 dig = head.dig * DCN21_DIG_STRIDE;
	HEADLOG("head on: otg%" B_PRIu32 " control 0x%08" B_PRIx32 " frame %"
		B_PRIu32 " pixel rate 0x%08" B_PRIx32 " dig%" B_PRIu32 " fe 0x%08"
		B_PRIx32 " be 0x%08" B_PRIx32 " dpg 0x%08" B_PRIx32 "\n", head.otg,
		dcn21_read(DCN21_OTG_CONTROL + otg),
		dcn21_read(DCN21_OTG_STATUS_FRAME_COUNT + otg)
			& DCN21_OTG_FRAME_COUNT_MASK,
		dcn21_read_seg1(DCN21_OTG_PIXEL_RATE_CNTL + head.otg * 4), head.dig,
		dcn21_read(DCN21_DIG_FE_CNTL + dig), dcn21_read(DCN21_DIG_BE_CNTL + dig),
		dcn21_read(DCN21_DPG_CONTROL + opp));
	return B_OK;
}
