#include "drv_sofarModbus.h"
#include "../obk_config.h"

#if ENABLE_DRIVER_SOFARMB

#include <stdint.h>

#include "../new_common.h"
#include "../logging/logging.h"
#include "../new_cfg.h"
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "drv_uart.h"

/*
 * Sofar Modbus RTU master driver.
 *
 * Usage (autoexec.bat):
 *   startDriver SofarMB
 *   SofarMB_Setup 9600 1 5          // baud, slave address, poll interval [s]
 *   SofarMB_Block 0x0480 46         // read 46 registers starting at 0x0480
 *   SofarMB_Map 0x0484 1 u16 1      // register, channel, type, multiplier
 *   SofarMB_Map 0x0485 2 s16 1
 *   SofarMB_Status 10               // optional: channel 1 = online, 0 = no reply
 *
 * Types: u16, s16, u32, s32 (32-bit = high word in the lower register).
 * Channel value = (int)round(raw * multiplier); use setChannelType for
 * scaling on display (e.g. Voltage_div10).
 */

#define SMB_MAX_BLOCKS   4
#define SMB_MAX_REGS     64      // registers per block (response must fit RX buffer)
#define SMB_MAX_MAPS     32
#define SMB_RX_BUFFER    256
#define SMB_TIMEOUT_SEC  2

enum { SMB_U16 = 0, SMB_S16, SMB_U32, SMB_S32 };

typedef struct {
	uint16_t start;
	uint8_t count;
	uint8_t valid;
	uint16_t data[SMB_MAX_REGS];
} smb_block_t;

typedef struct {
	uint16_t reg;
	int16_t channel;
	uint8_t type;
	float mul;
} smb_map_t;

static smb_block_t smb_blocks[SMB_MAX_BLOCKS];
static int smb_nblocks = 0;
static smb_map_t smb_maps[SMB_MAX_MAPS];
static int smb_nmaps = 0;

static int smb_baud = 9600;
static int smb_addr = 1;
static int smb_interval = 5;
static int smb_statusCh = -1;

static bool smb_cmdsRegistered = false;
static bool smb_waiting = false;
static bool smb_cycleActive = false;
static int smb_cur = 0;
static int smb_waitSec = 0;
static int smb_timer = 1;
static uint32_t smb_okCount = 0;
static uint32_t smb_errCount = 0;

static uint16_t SMB_Crc16(const uint8_t *d, int n) {
	uint16_t crc = 0xFFFF;
	int i, j;
	for (i = 0; i < n; i++) {
		crc ^= d[i];
		for (j = 0; j < 8; j++) {
			if (crc & 1) crc = (crc >> 1) ^ 0xA001;
			else crc >>= 1;
		}
	}
	return crc;
}

static void SMB_SetStatus(int v) {
	if (smb_statusCh >= 0) {
		CHANNEL_Set(smb_statusCh, v, 0);
	}
}

static void SMB_SendRequest(int bi) {
	uint8_t f[8];
	uint16_t crc;
	int i;

	// drop stale bytes
	UART_ConsumeBytes(UART_GetDataSize());

	f[0] = (uint8_t)smb_addr;
	f[1] = 0x03;
	f[2] = (uint8_t)(smb_blocks[bi].start >> 8);
	f[3] = (uint8_t)(smb_blocks[bi].start & 0xFF);
	f[4] = 0;
	f[5] = smb_blocks[bi].count;
	crc = SMB_Crc16(f, 6);
	f[6] = (uint8_t)(crc & 0xFF);   // CRC low byte first
	f[7] = (uint8_t)(crc >> 8);
	for (i = 0; i < 8; i++) {
		UART_SendByte(f[i]);
	}
	smb_waiting = true;
	smb_waitSec = 0;
	ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: sent req block %i reg 0x%04X cnt %i", bi, smb_blocks[bi].start, smb_blocks[bi].count);
}

static void SMB_EndCycle(void) {
	smb_waiting = false;
	smb_cycleActive = false;
	smb_timer = smb_interval;
}

static void SMB_NextBlock(void) {
	smb_waiting = false;
	smb_cur++;
	if (smb_cur >= smb_nblocks) {
		SMB_EndCycle();
	} else {
		SMB_SendRequest(smb_cur);
	}
}

static int SMB_Round(float f) {
	return (int)(f >= 0 ? f + 0.5f : f - 0.5f);
}

// returns 1 if the register(s) are inside block b and fills raw
static int SMB_GetRaw(const smb_block_t *b, int reg, int type, int32_t *raw) {
	int off = reg - b->start;
	int words = (type == SMB_U32 || type == SMB_S32) ? 2 : 1;
	if (!b->valid || off < 0 || off + words > b->count) {
		return 0;
	}
	switch (type) {
	case SMB_U16: *raw = (int32_t)b->data[off]; break;
	case SMB_S16: *raw = (int32_t)(int16_t)b->data[off]; break;
	case SMB_U32: *raw = (int32_t)(((uint32_t)b->data[off] << 16) | b->data[off + 1]); break;
	default:      *raw = (int32_t)(((uint32_t)b->data[off] << 16) | b->data[off + 1]); break;
	}
	return 1;
}

static void SMB_Publish(int bi) {
	int i;
	for (i = 0; i < smb_nmaps; i++) {
		int32_t raw;
		float v;
		if (!SMB_GetRaw(&smb_blocks[bi], smb_maps[i].reg, smb_maps[i].type, &raw)) {
			continue;
		}
		v = (smb_maps[i].type == SMB_U32) ? (float)(uint32_t)raw : (float)raw;
		CHANNEL_Set(smb_maps[i].channel, SMB_Round(v * smb_maps[i].mul), 0);
	}
}

static void SMB_ParseRx(void) {
	uint8_t buf[SMB_RX_BUFFER];
	int n, i, need, cnt;
	smb_block_t *b = &smb_blocks[smb_cur];

	n = UART_GetDataSize();
	if (n <= 0) return;

	// resync on slave address
	while (n > 0 && UART_GetByte(0) != (byte)smb_addr) {
		UART_ConsumeBytes(1);
		n--;
	}
	if (n < 2) return;

	if (UART_GetByte(1) == 0x83) {
		// exception response: addr, 0x83, code, crc, crc
		if (n < 5) return;
		for (i = 0; i < 5; i++) buf[i] = UART_GetByte(i);
		UART_ConsumeBytes(5);
		if (SMB_Crc16(buf, 3) == (uint16_t)(buf[3] | (buf[4] << 8))) {
			ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: exception %i for block 0x%04X", buf[2], b->start);
			smb_errCount++;
			SMB_SetStatus(0);
			SMB_EndCycle();
		}
		return;
	}
	if (UART_GetByte(1) != 0x03) {
		UART_ConsumeBytes(1);
		return;
	}

	cnt = b->count;
	need = 5 + 2 * cnt;
	if (n < need) return;          // wait for the rest of the frame

	for (i = 0; i < need; i++) buf[i] = UART_GetByte(i);

	if (buf[2] != 2 * cnt ||
		SMB_Crc16(buf, need - 2) != (uint16_t)(buf[need - 2] | (buf[need - 1] << 8))) {
		// bad frame, drop one byte and look for a valid one
		UART_ConsumeBytes(1);
		smb_errCount++;
		return;
	}
	UART_ConsumeBytes(need);

	for (i = 0; i < cnt; i++) {
		b->data[i] = (uint16_t)((buf[3 + 2 * i] << 8) | buf[4 + 2 * i]);
	}
	b->valid = 1;
	smb_okCount++;
	ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: response OK block %i", smb_cur);
	SMB_SetStatus(1);
	SMB_Publish(smb_cur);
	SMB_NextBlock();
}

// ---------------------------------------------------------------- commands

static void SMB_UartStart(void) {
	UART_InitUART(smb_baud, 0, false);
	UART_InitReceiveRingBuffer(SMB_RX_BUFFER);
	ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: UART started, baud=%i, secondary UART flag=%i",
		smb_baud, CFG_HasFlag(OBK_FLAG_USE_SECONDARY_UART) ? 1 : 0);
}

// test: sends N bytes of 0x55 (alternating bits) so the line is easy to see on a scope/analyzer
static commandResult_t CMD_SMB_Tx(const void *context, const char *cmd, const char *args, int cmdFlags) {
	int i, n;
	Tokenizer_TokenizeString(args, 0);
	n = Tokenizer_GetArgIntegerDefault(0, 16);
	if (n < 1) n = 1;
	if (n > 200) n = 200;
	for (i = 0; i < n; i++) {
		UART_SendByte(0x55);
	}
	ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: sent %i x 0x55", n);
	return CMD_RES_OK;
}

static commandResult_t CMD_SMB_Setup(const void *context, const char *cmd, const char *args, int cmdFlags) {
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_GetArgsCount() >= 1) smb_baud = Tokenizer_GetArgInteger(0);
	if (Tokenizer_GetArgsCount() >= 2) smb_addr = Tokenizer_GetArgInteger(1);
	if (Tokenizer_GetArgsCount() >= 3) smb_interval = Tokenizer_GetArgInteger(2);
	if (smb_interval < 1) smb_interval = 1;
	if (smb_addr < 1 || smb_addr > 247) smb_addr = 1;
	SMB_UartStart();
	smb_waiting = false;
	smb_cycleActive = false;
	smb_timer = 1;
	ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: baud=%i addr=%i interval=%is", smb_baud, smb_addr, smb_interval);
	return CMD_RES_OK;
}

static commandResult_t CMD_SMB_Block(const void *context, const char *cmd, const char *args, int cmdFlags) {
	int start, count;
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_GetArgsCount() < 2) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	start = Tokenizer_GetArgInteger(0);
	count = Tokenizer_GetArgInteger(1);
	if (start < 0 || start > 0xFFFF || count < 1 || count > SMB_MAX_REGS) return CMD_RES_BAD_ARGUMENT;
	if (smb_nblocks >= SMB_MAX_BLOCKS) {
		ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: too many blocks (max %i)", SMB_MAX_BLOCKS);
		return CMD_RES_ERROR;
	}
	smb_blocks[smb_nblocks].start = (uint16_t)start;
	smb_blocks[smb_nblocks].count = (uint8_t)count;
	smb_blocks[smb_nblocks].valid = 0;
	smb_nblocks++;
	return CMD_RES_OK;
}

static commandResult_t CMD_SMB_Map(const void *context, const char *cmd, const char *args, int cmdFlags) {
	int reg, ch, type = SMB_U16;
	float mul = 1.0f;
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_GetArgsCount() < 2) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	reg = Tokenizer_GetArgInteger(0);
	ch = Tokenizer_GetArgInteger(1);
	if (Tokenizer_GetArgsCount() >= 3) {
		const char *t = Tokenizer_GetArg(2);
		if (!stricmp(t, "u16")) type = SMB_U16;
		else if (!stricmp(t, "s16")) type = SMB_S16;
		else if (!stricmp(t, "u32")) type = SMB_U32;
		else if (!stricmp(t, "s32")) type = SMB_S32;
		else return CMD_RES_BAD_ARGUMENT;
	}
	if (Tokenizer_GetArgsCount() >= 4) mul = Tokenizer_GetArgFloat(3);
	if (reg < 0 || reg > 0xFFFF || ch < 0) return CMD_RES_BAD_ARGUMENT;
	if (smb_nmaps >= SMB_MAX_MAPS) {
		ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: too many mappings (max %i)", SMB_MAX_MAPS);
		return CMD_RES_ERROR;
	}
	smb_maps[smb_nmaps].reg = (uint16_t)reg;
	smb_maps[smb_nmaps].channel = (int16_t)ch;
	smb_maps[smb_nmaps].type = (uint8_t)type;
	smb_maps[smb_nmaps].mul = mul;
	smb_nmaps++;
	return CMD_RES_OK;
}

static commandResult_t CMD_SMB_Status(const void *context, const char *cmd, const char *args, int cmdFlags) {
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_GetArgsCount() < 1) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	smb_statusCh = Tokenizer_GetArgInteger(0);
	return CMD_RES_OK;
}

static commandResult_t CMD_SMB_Clear(const void *context, const char *cmd, const char *args, int cmdFlags) {
	smb_nblocks = 0;
	smb_nmaps = 0;
	smb_waiting = false;
	smb_cycleActive = false;
	return CMD_RES_OK;
}

// logs cached register values, 8 per line - handy while exploring the map
static commandResult_t CMD_SMB_Dump(const void *context, const char *cmd, const char *args, int cmdFlags) {
	int bi, i, j;
	for (bi = 0; bi < smb_nblocks; bi++) {
		const smb_block_t *b = &smb_blocks[bi];
		if (!b->valid) {
			ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: block 0x%04X no data yet", b->start);
			continue;
		}
		for (i = 0; i < b->count; i += 8) {
			char line[80];
			int len = snprintf(line, sizeof(line), "%04X:", b->start + i);
			for (j = i; j < i + 8 && j < b->count && len < (int)sizeof(line) - 6; j++) {
				len += snprintf(line + len, sizeof(line) - len, " %04X", b->data[j]);
			}
			ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: %s", line);
		}
	}
	ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: ok=%u err=%u nb=%i wait=%i cycle=%i timer=%i", (unsigned)smb_okCount, (unsigned)smb_errCount, smb_nblocks, smb_waiting, smb_cycleActive, smb_timer);
	return CMD_RES_OK;
}

// ---------------------------------------------------------------- driver API

void SofarMB_Init(void) {
	SMB_UartStart();
	smb_waiting = false;
	smb_cycleActive = false;
	smb_timer = 1;
	if (!smb_cmdsRegistered) {
		smb_cmdsRegistered = true;
		//cmddetail:{"name":"SofarMB_Setup","args":"[baud] [addr] [intervalSec]","descr":"Sets Sofar Modbus UART baud, slave address and poll interval.","fn":"CMD_SMB_Setup","file":"driver/drv_sofarModbus.c","requires":"","examples":"SofarMB_Setup 9600 1 5"}
		CMD_RegisterCommand("SofarMB_Setup", CMD_SMB_Setup, NULL);
		//cmddetail:{"name":"SofarMB_Block","args":"[startReg] [count]","descr":"Adds a block of holding registers to read (function 0x03).","fn":"CMD_SMB_Block","file":"driver/drv_sofarModbus.c","requires":"","examples":"SofarMB_Block 0x0480 46"}
		CMD_RegisterCommand("SofarMB_Block", CMD_SMB_Block, NULL);
		//cmddetail:{"name":"SofarMB_Map","args":"[reg] [channel] [type u16|s16|u32|s32] [multiplier]","descr":"Maps a register from a read block to a channel.","fn":"CMD_SMB_Map","file":"driver/drv_sofarModbus.c","requires":"","examples":"SofarMB_Map 0x0484 1 u16 1"}
		CMD_RegisterCommand("SofarMB_Map", CMD_SMB_Map, NULL);
		//cmddetail:{"name":"SofarMB_Status","args":"[channel]","descr":"Channel set to 1 when the inverter answers, 0 on timeout.","fn":"CMD_SMB_Status","file":"driver/drv_sofarModbus.c","requires":"","examples":"SofarMB_Status 10"}
		CMD_RegisterCommand("SofarMB_Status", CMD_SMB_Status, NULL);
		//cmddetail:{"name":"SofarMB_Clear","args":"","descr":"Removes all blocks and mappings.","fn":"CMD_SMB_Clear","file":"driver/drv_sofarModbus.c","requires":"","examples":"SofarMB_Clear"}
		CMD_RegisterCommand("SofarMB_Clear", CMD_SMB_Clear, NULL);
		//cmddetail:{"name":"SofarMB_Dump","args":"","descr":"Logs cached register values and counters.","fn":"CMD_SMB_Dump","file":"driver/drv_sofarModbus.c","requires":"","examples":"SofarMB_Dump"}
		CMD_RegisterCommand("SofarMB_Dump", CMD_SMB_Dump, NULL);
		CMD_RegisterCommand("SofarMB_Tx", CMD_SMB_Tx, NULL);
	}
}

void SofarMB_OnEverySecond(void) {
	static int dbgTicks = 0;
	if (smb_nblocks == 0) return;
	if (dbgTicks < 40) {
		dbgTicks++;
		ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: tick nb=%i wait=%i cycle=%i timer=%i ok=%u err=%u rx=%i",
			smb_nblocks, smb_waiting, smb_cycleActive, smb_timer, (unsigned)smb_okCount, (unsigned)smb_errCount, UART_GetDataSize());
	}

	if (smb_waiting) {
		smb_waitSec++;
		if (smb_waitSec >= SMB_TIMEOUT_SEC) {
			// no answer (inverter off at night?) - abort cycle, retry after the interval
			smb_errCount++;
			ADDLOG_INFO(LOG_FEATURE_DRV, "SofarMB: timeout, rx bytes=%i", UART_GetDataSize());
			SMB_SetStatus(0);
			SMB_EndCycle();
		}
	} else if (!smb_cycleActive) {
		if (--smb_timer <= 0) {
			smb_cycleActive = true;
			smb_cur = 0;
			SMB_SendRequest(0);
		}
	}
}

void SofarMB_RunQuickTick(void) {
	if (smb_waiting) {
		SMB_ParseRx();
	}
}

void SofarMB_Shutdown(void) {
	smb_waiting = false;
	smb_cycleActive = false;
}

#endif // ENABLE_DRIVER_SOFARMB
