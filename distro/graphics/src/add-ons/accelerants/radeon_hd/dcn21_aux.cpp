/*
 * SPDX-License-Identifier: MIT
 * Copyright 2026 R5OS Contributors
 *
 * DCN 2.1 DisplayPort AUX channel (docs/DISPLAY-DCN.md, "DisplayPort over
 * USB-C"). Written from Linux v6.12 (all MIT or permissive, cited per
 * function), not copied:
 *   display/dc/dce/dce_aux.c          acquire(), acquire_engine(),
 *                                     submit_channel_request(),
 *                                     get_channel_status(),
 *                                     read_channel_reply(), release_engine(),
 *                                     dce_aux_configure_timeout(),
 *                                     dce_aux_transfer_raw()
 *   display/dc/dce/dce_aux.h          AUX_TIMEOUT_PERIOD 400,
 *                                     SW_AUX_TIMEOUT_PERIOD_MULTIPLIER 6
 *   display/dc/gpio/hw_ddc.c          set_config(GPIO_DDC_CONFIG_TYPE_MODE_AUX)
 *   display/dc/dio/dcn20/dcn20_link_encoder.c enc2_hw_init()
 *   display/dc/dio/dcn10/dcn10_link_encoder.c dcn10_aux_initialize()
 *   display/dc/bios/bios_parser2.c    bios_get_golden_table()
 *   display/amdgpu_dm/amdgpu_dm_mst_types.c dm_dp_aux_transfer()
 *   drivers/gpu/drm/display/drm_dp_helper.c drm_dp_dpcd_access(),
 *                                     drm_dp_i2c_do_msg(), drm_dp_i2c_xfer()
 *                                     (Copyright 2009 Keith Packard,
 *                                     permissive notice)
 *
 * amdgpu reads DPCD and the EDID through the DRM AUX helpers, which call
 * the DC AUX engine one transaction at a time (dm_dp_aux_transfer() ->
 * dc_link_aux_transfer_raw()); the retries are the DRM helpers'. R5 does
 * the same: one raw transaction as dce_aux_transfer_raw(), retried as
 * drm_dp_dpcd_access() (native) and drm_dp_i2c_do_msg() (I2C over AUX).
 *
 * Every wait is bounded (the engine's own timeout and Linux's poll limits).
 * A register that reads all ones stops the transaction.
 */


#include "dcn21_dp.h"

#include <string.h>

#include <Debug.h>
#include <OS.h>

#include "accelerant.h"
#include "accelerant_protos.h"
#include "bios.h"
#include "dcn21_dp_regs.h"
#include "dcn21_regs.h"


#define AUXLOG(x...) _sPrintf("radeon_hd: dcn dp: " x)


// dce_aux.h: AUX_TIMEOUT_PERIOD 400 us x SW_AUX_TIMEOUT_PERIOD_MULTIPLIER 6.
static const uint32 kAuxTimeoutPeriodUs = 400;
static const uint32 kSwAuxTimeoutMultiplier = 6;
// i2caux_interface.h i2caux_transaction_action.
static const uint32 kActionI2cRead = 0x10;
static const uint32 kActionI2cWriteMot = 0x40;
static const uint32 kActionI2cReadMot = 0x50;
static const uint32 kActionDpWrite = 0x80;
static const uint32 kActionDpRead = 0x90;
// AUX_ARB_CONTROL AUX_REG_RW_CNTL_STATUS (dce_aux.c).
static const uint32 kSwCanAccessAux = 1;
static const uint32 kDmcuCanAccessAux = 2;
// drm_dp_helper.c: 32 native tries, AUX_RETRY_INTERVAL 500 us; I2C 7 tries.
static const int kNativeTries = 32;
static const bigtime_t kAuxRetryInterval = 500;
static const int kI2cTries = 7;
static const uint32 kAuxMaxBytes = 16;
// atomfirmware.h atom_master_list_of_data_tables_v2_1: dce_info is 27.
static const int kDceInfoIndex = 27;
static const uint32 kEdidI2cAddress = 0x50;


enum aux_result {
	AUX_OK,
	AUX_TIMEOUT,
	AUX_INVALID_REPLY,
	AUX_HPD_DISCON,
	AUX_ENGINE_ACQUIRE,
	AUX_NO_ANSWER		// a register read all ones
};


static inline uint32
aux_read(uint32 offset)
{
	return Read32(OUT, DCN21_BYTES(offset));
}


static inline void
aux_write(uint32 offset, uint32 value)
{
	Write32(OUT, DCN21_BYTES(offset), value);
}


static inline bool
aux_update(uint32 offset, uint32 mask, uint32 value)
{
	uint32 old = aux_read(offset);
	if (old == 0xffffffff)
		return false;
	aux_write(offset, (old & ~mask) | (value & mask));
	return true;
}


static inline uint32
aux_reg(const dcn21_aux& aux, uint32 aux0Offset)
{
	return aux0Offset + aux.inst * DCN21_AUX_STRIDE;
}


// REG_WAIT(reg, field, value, delay_us, tries); all ones is never a match.
static bool
aux_wait(uint32 offset, uint32 mask, bool set, bigtime_t delay, uint32 tries)
{
	for (uint32 i = 0; i < tries; i++) {
		uint32 value = aux_read(offset);
		if (value != 0xffffffff && ((value & mask) != 0) == set)
			return true;
		spin(delay);
	}
	return false;
}


// The VBIOS golden table (bios_parser2.c bios_get_golden_table()): only
// atom_display_controller_info v4.4 with dc_golden_table_ver 1 has one.
static bool
aux_golden_values(uint32* rx0, uint32* tx, uint32* rx1)
{
	uint16 size = 0;
	uint8 frev = 0;
	uint8 crev = 0;
	uint16 offset = 0;
	if (atom_parse_data_header(gAtomContext, kDceInfoIndex, &size, &frev,
			&crev, &offset) != B_OK)
		return false;
	AUXLOG("vbios dce_info %u.%u (%u bytes)\n", frev, crev, size);
	if (frev != 4 || crev != 4 || size < 72)
		return false;
	const uint8* table = gAtomContext->bios + offset;
	// atom_display_controller_info_v4_4: dc_golden_table_offset at byte 68,
	// dc_golden_table_ver at 70.
	uint16 goldenOffset = table[68] | (table[69] << 8);
	uint16 goldenVer = table[70] | (table[71] << 8);
	AUXLOG("vbios dc golden table offset 0x%x version %u\n", goldenOffset,
		goldenVer);
	if (goldenOffset == 0 || goldenVer != 1)
		return false;
	uint32 at = (uint32)offset + goldenOffset;
	if (at + 12 > gInfo->shared_info->rom_size)
		return false;
	const uint8* golden = gAtomContext->bios + at;
	*rx0 = golden[0] | (golden[1] << 8) | (golden[2] << 16)
		| ((uint32)golden[3] << 24);
	*tx = golden[4] | (golden[5] << 8) | (golden[6] << 16)
		| ((uint32)golden[7] << 24);
	*rx1 = golden[8] | (golden[9] << 8) | (golden[10] << 16)
		| ((uint32)golden[11] << 24);
	return true;
}


status_t
dcn21_aux_init(dcn21_aux& aux)
{
	if (aux.inst >= DCN21_AUX_COUNT || aux.hpd < 0 || aux.hpd > 5)
		return B_BAD_VALUE;
	aux.pollUs = kSwAuxTimeoutMultiplier * kAuxTimeoutPeriodUs;

	// enc2_hw_init(): the golden table's AUX PHY values, or the defaults
	// 0x103d1110 and 0x21c7a (AUX_DPHY_RX_CONTROL1 then stays as it is).
	uint32 rx0 = 0x103d1110;
	uint32 tx = 0x21c7a;
	uint32 rx1 = 0;
	bool golden = aux_golden_values(&rx0, &tx, &rx1);
	uint32 before0 = aux_read(aux_reg(aux, DCN21_AUX_DPHY_RX_CONTROL0));
	uint32 beforeTx = aux_read(aux_reg(aux, DCN21_AUX_DPHY_TX_CONTROL));
	uint32 before1 = aux_read(aux_reg(aux, DCN21_AUX_DPHY_RX_CONTROL1));
	uint32 control = aux_read(aux_reg(aux, DCN21_AUX_CONTROL));
	AUXLOG("aux%" B_PRIu32 " before: control 0x%08" B_PRIx32 " rx0 0x%08"
		B_PRIx32 " tx 0x%08" B_PRIx32 " rx1 0x%08" B_PRIx32 " arb 0x%08"
		B_PRIx32 "\n", aux.inst, control, before0, beforeTx, before1,
		aux_read(aux_reg(aux, DCN21_AUX_ARB_CONTROL)));
	if (control == 0xffffffff || before0 == 0xffffffff)
		return B_IO_ERROR;
	aux_write(aux_reg(aux, DCN21_AUX_DPHY_RX_CONTROL0), rx0);
	aux_write(aux_reg(aux, DCN21_AUX_DPHY_TX_CONTROL), tx);
	if (golden)
		aux_write(aux_reg(aux, DCN21_AUX_DPHY_RX_CONTROL1), rx1);

	// dcn10_aux_initialize(): AUX_HPD_SEL = hpd source, AUX_LS_READ_EN 0;
	// AUX_RX_RECEIVE_WINDOW 0.
	aux_update(aux_reg(aux, DCN21_AUX_CONTROL), DCN21_AUX_HPD_SEL_MASK
		| DCN21_AUX_LS_READ_EN, (uint32)aux.hpd << DCN21_AUX_HPD_SEL_SHIFT);
	aux_update(aux_reg(aux, DCN21_AUX_DPHY_RX_CONTROL0),
		DCN21_AUX_RX_RECEIVE_WINDOW_MASK, 0);
	AUXLOG("aux%" B_PRIu32 " init (%s): control 0x%08" B_PRIx32 " rx0 0x%08"
		B_PRIx32 " tx 0x%08" B_PRIx32 " rx1 0x%08" B_PRIx32 "\n", aux.inst,
		golden ? "vbios golden table" : "enc2_hw_init defaults",
		aux_read(aux_reg(aux, DCN21_AUX_CONTROL)),
		aux_read(aux_reg(aux, DCN21_AUX_DPHY_RX_CONTROL0)),
		aux_read(aux_reg(aux, DCN21_AUX_DPHY_TX_CONTROL)),
		aux_read(aux_reg(aux, DCN21_AUX_DPHY_RX_CONTROL1)));
	return B_OK;
}


uint32
dcn21_aux_configure_timeout(dcn21_aux& aux, uint32 timeoutUs)
{
	// dce_aux_configure_timeout(): polling period 6 x the timeout, and the
	// engine's own timeout in units of 8, 16, 32 or 64 us, up to 127.
	aux.pollUs = timeoutUs * kSwAuxTimeoutMultiplier;
	uint32 multiplier = 0;
	uint32 length = 69;			// DEFAULT_AUX_ENGINE_LENGTH
	if (timeoutUs != 0) {
		static const uint32 kUnit[4] = { 8, 16, 32, 64 };
		multiplier = timeoutUs <= 1016 ? 0 : timeoutUs <= 2032 ? 1
			: timeoutUs <= 4064 ? 2 : 3;
		length = (timeoutUs + kUnit[multiplier] - 1) / kUnit[multiplier];
	}
	if (length > 127)
		length = 127;
	uint32 reg = aux_reg(aux, DCN21_AUX_DPHY_RX_CONTROL1);
	uint32 old = aux_read(reg);
	if (old == 0xffffffff)
		return 0;
	static const uint32 kUnitOld[4] = { 8, 16, 32, 64 };
	uint32 previous = ((old & DCN21_AUX_RX_TIMEOUT_LEN_MASK)
			>> DCN21_AUX_RX_TIMEOUT_LEN_SHIFT)
		* kUnitOld[(old & DCN21_AUX_RX_TIMEOUT_LEN_MUL_MASK)
			>> DCN21_AUX_RX_TIMEOUT_LEN_MUL_SHIFT];
	aux_write(reg, (old & ~(DCN21_AUX_RX_TIMEOUT_LEN_MASK
			| DCN21_AUX_RX_TIMEOUT_LEN_MUL_MASK))
		| (length << DCN21_AUX_RX_TIMEOUT_LEN_SHIFT)
		| (multiplier << DCN21_AUX_RX_TIMEOUT_LEN_MUL_SHIFT));
	return previous;
}


static void aux_release(dcn21_aux& aux);


// acquire(): the engine must not be the DMCU's; the pad goes to AUX mode
// (hw_ddc.c set_config MODE_AUX: AUX_PADn_MODE 1, DDC_PADn_I2CMODE 0);
// acquire_engine(): enable + reset the engine once, then request it.
static aux_result
aux_acquire(dcn21_aux& aux)
{
	uint32 arb = aux_read(aux_reg(aux, DCN21_AUX_ARB_CONTROL));
	if (arb == 0xffffffff)
		return AUX_NO_ANSWER;
	if (((arb & DCN21_AUX_REG_RW_CNTL_STATUS_MASK)
			>> DCN21_AUX_REG_RW_CNTL_STATUS_SHIFT) == kDmcuCanAccessAux)
		return AUX_ENGINE_ACQUIRE;

	uint32 padMask = aux_read(aux.ddcMask);
	if (padMask == 0xffffffff)
		return AUX_NO_ANSWER;
	if ((padMask & DCN21_DDC_AUX_PAD_MODE) == 0)
		aux_write(aux.ddcMask, padMask | DCN21_DDC_AUX_PAD_MODE);
	aux_update(DCN21_GPIO_AUX_CTRL_5, DCN21_DDC_PAD_I2CMODE(aux.ddcNumber), 0);

	uint32 controlReg = aux_reg(aux, DCN21_AUX_CONTROL);
	uint32 control = aux_read(controlReg);
	if (control == 0xffffffff)
		return AUX_NO_ANSWER;
	if ((control & DCN21_AUX_EN) == 0) {
		// AUX_RESET_MASK is set for DCN 2.1 (dcn21_resource.c
		// aux_engine_regs): reset as part of the enable, REG_WAIT 1 us x 11.
		control |= DCN21_AUX_EN | DCN21_AUX_RESET;
		aux_write(controlReg, control);
		aux_wait(controlReg, DCN21_AUX_RESET_DONE, true, 1, 11);
		control &= ~DCN21_AUX_RESET;
		aux_write(controlReg, control);
		aux_wait(controlReg, DCN21_AUX_RESET_DONE, false, 1, 11);
	}
	aux_update(aux_reg(aux, DCN21_AUX_ARB_CONTROL),
		DCN21_AUX_SW_USE_AUX_REG_REQ, DCN21_AUX_SW_USE_AUX_REG_REQ);
	arb = aux_read(aux_reg(aux, DCN21_AUX_ARB_CONTROL));
	if (((arb & DCN21_AUX_REG_RW_CNTL_STATUS_MASK)
			>> DCN21_AUX_REG_RW_CNTL_STATUS_SHIFT) != kSwCanAccessAux) {
		// acquire(): a failed acquire_engine() releases the engine; an
		// engine the DMCU owns (above) is left alone.
		aux_release(aux);
		return AUX_ENGINE_ACQUIRE;
	}
	return AUX_OK;
}


static void
aux_release(dcn21_aux& aux)
{
	aux_update(aux_reg(aux, DCN21_AUX_ARB_CONTROL),
		DCN21_AUX_SW_DONE_USING_AUX_REG | DCN21_AUX_SW_USE_AUX_REG_REQ,
		DCN21_AUX_SW_DONE_USING_AUX_REG);
}


// dce_aux_transfer_raw(): one request, one reply. Returns the reply code in
// *reply and the number of data bytes read in *_bytes.
static aux_result
aux_transfer_raw(dcn21_aux& aux, uint32 action, uint32 address, uint8* data,
	uint32 length, bool write, uint8* reply, uint32* _bytes)
{
	*reply = 0xff;
	*_bytes = 0;
	if (length > kAuxMaxBytes)
		return AUX_INVALID_REPLY;
	aux.transactions++;
	aux_result result = aux_acquire(aux);
	if (result != AUX_OK) {
		aux.failures++;
		return result;
	}

	// submit_channel_request(): no AUXN_IMPCAL on DCN 2.1.
	uint32 statusReg = aux_reg(aux, DCN21_AUX_SW_STATUS);
	uint32 dataReg = aux_reg(aux, DCN21_AUX_SW_DATA);
	aux_update(aux_reg(aux, DCN21_AUX_INTERRUPT_CONTROL), DCN21_AUX_SW_DONE_ACK,
		DCN21_AUX_SW_DONE_ACK);
	aux_wait(statusReg, DCN21_AUX_SW_DONE, false, 10, aux.pollUs / 10);
	uint32 bytes = length != 0 ? 4 : 3;
	if (write)
		bytes += length;
	aux_update(aux_reg(aux, DCN21_AUX_SW_CONTROL), DCN21_AUX_SW_START_DELAY_MASK
		| DCN21_AUX_SW_WR_BYTES_MASK, bytes << DCN21_AUX_SW_WR_BYTES_SHIFT);
	// AUX_SW_DATA: the first write sets index 0 with auto-increment off,
	// the next ones auto-increment (REG_UPDATE_4, then REG_SET from the
	// value written).
	uint32 value = aux_read(dataReg);
	if (value == 0xffffffff) {
		aux_release(aux);
		return AUX_NO_ANSWER;
	}
	value &= ~(DCN21_AUX_SW_INDEX_MASK | DCN21_AUX_SW_DATA_RW
		| DCN21_AUX_SW_AUTOINCREMENT_DISABLE | DCN21_AUX_SW_DATA_MASK);
	value |= DCN21_AUX_SW_AUTOINCREMENT_DISABLE
		| ((action | ((address & 0xf0000) >> 16)) << DCN21_AUX_SW_DATA_SHIFT);
	aux_write(dataReg, value);
	value &= ~(DCN21_AUX_SW_AUTOINCREMENT_DISABLE | DCN21_AUX_SW_DATA_MASK);
	aux_write(dataReg, value | (((address & 0xff00) >> 8)
		<< DCN21_AUX_SW_DATA_SHIFT));
	aux_write(dataReg, value | ((address & 0xff) << DCN21_AUX_SW_DATA_SHIFT));
	if (length != 0)
		aux_write(dataReg, value | ((length - 1) << DCN21_AUX_SW_DATA_SHIFT));
	if (write) {
		for (uint32 i = 0; i < length; i++)
			aux_write(dataReg, value | ((uint32)data[i] << DCN21_AUX_SW_DATA_SHIFT));
	}
	aux_update(aux_reg(aux, DCN21_AUX_SW_CONTROL), DCN21_AUX_SW_GO,
		DCN21_AUX_SW_GO);

	// get_channel_status().
	aux_wait(statusReg, DCN21_AUX_SW_DONE, true, 10, aux.pollUs / 10);
	uint32 status = aux_read(statusReg);
	if (status == 0xffffffff)
		result = AUX_NO_ANSWER;
	else if ((status & DCN21_AUX_SW_HPD_DISCON) != 0)
		result = AUX_HPD_DISCON;
	else if ((status & DCN21_AUX_SW_DONE) == 0)
		result = AUX_TIMEOUT;
	else if ((status & (DCN21_AUX_SW_RX_TIMEOUT_STATE_MASK
			| DCN21_AUX_SW_RX_TIMEOUT)) != 0)
		result = AUX_TIMEOUT;
	else if ((status & (DCN21_AUX_SW_RX_INVALID_STOP
			| DCN21_AUX_SW_RX_RECV_NO_DET | DCN21_AUX_SW_RX_RECV_INVALID_H
			| DCN21_AUX_SW_RX_RECV_INVALID_L)) != 0)
		result = AUX_INVALID_REPLY;
	else if (((status & DCN21_AUX_SW_REPLY_BYTE_COUNT_MASK)
			>> DCN21_AUX_SW_REPLY_BYTE_COUNT_SHIFT) == 0)
		result = AUX_INVALID_REPLY;

	if (result == AUX_OK) {
		// read_channel_reply(): index 0, auto-increment off, read; the
		// first byte's high nibble is the reply.
		uint32 replied = (status & DCN21_AUX_SW_REPLY_BYTE_COUNT_MASK)
			>> DCN21_AUX_SW_REPLY_BYTE_COUNT_SHIFT;
		aux_update(dataReg, DCN21_AUX_SW_INDEX_MASK
			| DCN21_AUX_SW_AUTOINCREMENT_DISABLE | DCN21_AUX_SW_DATA_RW,
			DCN21_AUX_SW_AUTOINCREMENT_DISABLE | DCN21_AUX_SW_DATA_RW);
		uint32 first = aux_read(dataReg);
		*reply = (uint8)(((first & DCN21_AUX_SW_DATA_MASK)
			>> DCN21_AUX_SW_DATA_SHIFT) >> 4);
		if (*reply == DCN21_AUX_REPLY_ACK) {
			replied--;
			if (replied > length)
				result = AUX_INVALID_REPLY;
			else {
				for (uint32 i = 0; i < replied; i++) {
					data[i] = (uint8)((aux_read(dataReg)
						& DCN21_AUX_SW_DATA_MASK) >> DCN21_AUX_SW_DATA_SHIFT);
				}
				*_bytes = replied;
			}
		}
	}
	aux_release(aux);
	if (result != AUX_OK)
		aux.failures++;
	return result;
}


static const char*
aux_result_name(aux_result result)
{
	switch (result) {
		case AUX_OK: return "ok";
		case AUX_TIMEOUT: return "timeout";
		case AUX_INVALID_REPLY: return "invalid reply";
		case AUX_HPD_DISCON: return "hpd low";
		case AUX_ENGINE_ACQUIRE: return "engine busy";
		case AUX_NO_ANSWER: return "registers do not answer";
	}
	return "?";
}


// drm_dp_dpcd_access(): up to 32 tries, 500 us apart unless the last one
// timed out (the engine already waited); ACK with all bytes ends it, NACK
// and DEFER are tried again.
static status_t
dpcd_access(dcn21_aux& aux, bool write, uint32 address, uint8* data,
	uint32 length)
{
	aux_result first = AUX_OK;
	uint8 firstReply = 0;
	aux_result last = AUX_OK;
	for (int attempt = 0; attempt < kNativeTries; attempt++) {
		if (attempt > 0 && last != AUX_TIMEOUT)
			snooze(kAuxRetryInterval);
		uint8 reply;
		uint32 bytes;
		uint8 buffer[kAuxMaxBytes];
		if (write)
			memcpy(buffer, data, length);
		last = aux_transfer_raw(aux, write ? kActionDpWrite : kActionDpRead,
			address, buffer, length, write, &reply, &bytes);
		if (last == AUX_OK && (reply & 0x3) == DCN21_AUX_REPLY_ACK) {
			// dm_dp_aux_transfer(): a write that got an ACK wrote all.
			if (write || bytes == length) {
				if (!write)
					memcpy(data, buffer, length);
				return B_OK;
			}
		}
		if (last == AUX_HPD_DISCON || last == AUX_NO_ANSWER) {
			first = last;
			break;
		}
		if (attempt == 0) {
			first = last;
			firstReply = reply;
		}
	}
	AUXLOG("aux%" B_PRIu32 " dpcd %s 0x%05" B_PRIx32 " (%" B_PRIu32
		" bytes) failed: %s, reply 0x%x\n", aux.inst, write ? "write" : "read",
		address, length, aux_result_name(first), firstReply);
	if (first == AUX_HPD_DISCON)
		return B_DEV_NOT_READY;
	return first == AUX_TIMEOUT ? B_TIMED_OUT : B_IO_ERROR;
}


status_t
dcn21_dpcd_read(dcn21_aux& aux, uint32 address, uint8* data, uint32 length)
{
	while (length > 0) {
		uint32 chunk = length > kAuxMaxBytes ? kAuxMaxBytes : length;
		status_t status = dpcd_access(aux, false, address, data, chunk);
		if (status != B_OK)
			return status;
		address += chunk;
		data += chunk;
		length -= chunk;
	}
	return B_OK;
}


status_t
dcn21_dpcd_write(dcn21_aux& aux, uint32 address, const uint8* data,
	uint32 length)
{
	while (length > 0) {
		uint32 chunk = length > kAuxMaxBytes ? kAuxMaxBytes : length;
		status_t status = dpcd_access(aux, true, address, (uint8*)data, chunk);
		if (status != B_OK)
			return status;
		address += chunk;
		data += chunk;
		length -= chunk;
	}
	return B_OK;
}


// drm_dp_i2c_do_msg(): 7 tries plus one per I2C DEFER; a native DEFER or
// I2C DEFER waits 400 to 500 us; a NACK is final.
static status_t
i2c_msg(dcn21_aux& aux, uint32 action, uint8* data, uint32 length,
	bool write)
{
	int deferI2c = 0;
	for (int attempt = 0; attempt < kI2cTries + deferI2c; attempt++) {
		uint8 reply;
		uint32 bytes;
		aux_result result = aux_transfer_raw(aux, action, kEdidI2cAddress, data,
			length, write, &reply, &bytes);
		if (result == AUX_HPD_DISCON || result == AUX_NO_ANSWER)
			return B_DEV_NOT_READY;
		if (result != AUX_OK)
			continue;
		switch (reply & 0x3) {
			case DCN21_AUX_REPLY_ACK:
				break;
			case DCN21_AUX_REPLY_NACK:
				return B_IO_ERROR;
			default:
				snooze(400);
				continue;
		}
		switch (reply & 0xc) {
			case 0:
				if (!write && bytes != length)
					continue;
				return B_OK;
			case DCN21_AUX_REPLY_I2C_NACK:
				return B_IO_ERROR;
			default:
				if (deferI2c < 7)
					deferI2c++;
				snooze(400);
				continue;
		}
	}
	return B_TIMED_OUT;
}


status_t
dcn21_aux_read_edid_block(dcn21_aux& aux, uint32 block, uint8* raw)
{
	// drm_dp_i2c_xfer() for drm_do_get_edid()'s two messages (write the
	// offset, read 128 bytes): a bare address with MOT opens each message,
	// the data goes in 16-byte pieces with MOT, a bare address without MOT
	// closes the transfer.
	if (block > 1)
		return B_BAD_VALUE;		// E-DDC segment pointer not used
	uint8 offset = (uint8)(block * 128);
	status_t status = i2c_msg(aux, kActionI2cWriteMot, NULL, 0, true);
	if (status == B_OK)
		status = i2c_msg(aux, kActionI2cWriteMot, &offset, 1, true);
	if (status == B_OK)
		status = i2c_msg(aux, kActionI2cReadMot, NULL, 0, false);
	for (uint32 at = 0; status == B_OK && at < 128; at += kAuxMaxBytes)
		status = i2c_msg(aux, kActionI2cReadMot, raw + at, kAuxMaxBytes, false);
	// Close the transfer whatever happened (I2C stop).
	status_t stop = i2c_msg(aux, kActionI2cRead, NULL, 0, false);
	if (status == B_OK && stop != B_OK)
		AUXLOG("aux%" B_PRIu32 " edid: stop not acknowledged (%s)\n", aux.inst,
			strerror(stop));
	return status;
}
