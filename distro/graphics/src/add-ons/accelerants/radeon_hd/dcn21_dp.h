/*
 * SPDX-License-Identifier: MIT
 * Copyright 2026 R5OS Contributors
 *
 * DCN 2.1 DisplayPort: the AUX channel (dcn21_aux.cpp) and the link
 * (dcn21_dp.cpp). docs/DISPLAY-DCN.md, "DisplayPort over USB-C".
 * Internal to the accelerant.
 */
#ifndef DCN21_DP_H
#define DCN21_DP_H


#include <SupportDefs.h>


// One AUX engine (dce_aux.c aux_engine_dce110). The engine is the DDC line
// of the connector: enc_init_data->channel - 1 in dcn21_link_encoder_create()
// (DDC1 is AUX0).
struct dcn21_aux {
	uint32	inst;			// 0..4
	uint32	ddcMask;		// DC_GPIO_DDCn_MASK offset of the pad
	uint32	ddcNumber;		// n of DDCn, 1..5
	int32	hpd;			// 0-based HPD source
	uint32	pollUs;			// polling timeout (aux110->polling_timeout_period)
	uint32	transactions;	// counted for the log
	uint32	failures;
};


// dce_aux.c and link_ddc.c reply codes (i2caux_interface.h).
enum {
	DCN21_AUX_REPLY_ACK			= 0x00,
	DCN21_AUX_REPLY_NACK		= 0x01,
	DCN21_AUX_REPLY_DEFER		= 0x02,
	DCN21_AUX_REPLY_I2C_NACK	= 0x04,
	DCN21_AUX_REPLY_I2C_DEFER	= 0x08
};


// enc2_hw_init() (AUX part) and dcn10_aux_initialize(). Writes the AUX
// PHY and the AUX control of this engine only.
status_t	dcn21_aux_init(dcn21_aux& aux);
// dce_aux_configure_timeout(): returns the previous timeout in us.
uint32		dcn21_aux_configure_timeout(dcn21_aux& aux, uint32 timeoutUs);
// Native AUX (DPCD) with drm_dp_dpcd_access()'s retry rule, at most 16
// bytes per transaction; longer accesses are split.
status_t	dcn21_dpcd_read(dcn21_aux& aux, uint32 address, uint8* data,
				uint32 length);
status_t	dcn21_dpcd_write(dcn21_aux& aux, uint32 address, const uint8* data,
				uint32 length);
// EDID block `block` (128 bytes) over I2C-over-AUX at 0x50 (segment 0 only).
status_t	dcn21_aux_read_edid_block(dcn21_aux& aux, uint32 block,
				uint8* raw);


#endif	// DCN21_DP_H
