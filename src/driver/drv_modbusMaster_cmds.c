#include "drv_modbusMaster.h"
#include "../obk_config.h"

#if ENABLE_DRIVER_MODBUSMASTER

#include "../logging/logging.h"
#include "../cmnds/cmd_public.h"

static bool mb_cmdsRegistered = false;

static commandResult_t CMD_MB_Setup(const void *context, const char *cmd, const char *args, int cmdFlags) {
	Tokenizer_TokenizeString(args, 0);
	int oldBaud = mb_baud;
	if (Tokenizer_GetArgsCount() >= 1) mb_baud = Tokenizer_GetArgInteger(0);
	if (Tokenizer_GetArgsCount() >= 2) mb_addr = Tokenizer_GetArgInteger(1);
	if (Tokenizer_GetArgsCount() >= 3) mb_interval = Tokenizer_GetArgInteger(2);
	if (mb_interval < 1) mb_interval = 1;
	if (mb_addr < 1 || mb_addr > 247) mb_addr = 1;
	if (mb_baud != oldBaud) MB_UartStart();
	mb_waiting = false;
	mb_cycleActive = false;
	mb_timer = 1;
	ADDLOG_INFO(LOG_FEATURE_DRV, "ModbusMaster: baud=%i addr=%i interval=%is", mb_baud, mb_addr, mb_interval);
	return CMD_RES_OK;
}

static commandResult_t CMD_MB_Block(const void *context, const char *cmd, const char *args, int cmdFlags) {
	int start, count, func = 0x03;
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_GetArgsCount() < 2) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	start = Tokenizer_GetArgInteger(0);
	count = Tokenizer_GetArgInteger(1);
	if (Tokenizer_GetArgsCount() >= 3) func = Tokenizer_GetArgInteger(2);
	if (start < 0 || start > 0xFFFF || count < 1 || count > MB_MAX_REGS) return CMD_RES_BAD_ARGUMENT;
	if (func != 0x03 && func != 0x04) return CMD_RES_BAD_ARGUMENT;
	if (mb_nblocks >= MB_MAX_BLOCKS) {
		ADDLOG_INFO(LOG_FEATURE_DRV, "ModbusMaster: too many blocks (max %i)", MB_MAX_BLOCKS);
		return CMD_RES_ERROR;
	}
	mb_blocks[mb_nblocks].start = (uint16_t)start;
	mb_blocks[mb_nblocks].count = (uint8_t)count;
	mb_blocks[mb_nblocks].func = (uint8_t)func;
	mb_blocks[mb_nblocks].valid = 0;
	mb_nblocks++;
	return CMD_RES_OK;
}

static commandResult_t CMD_MB_Map(const void *context, const char *cmd, const char *args, int cmdFlags) {
	int reg, ch, type = MB_U16;
	float mul = 1.0f;
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_GetArgsCount() < 2) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	reg = Tokenizer_GetArgInteger(0);
	ch = Tokenizer_GetArgInteger(1);
	if (Tokenizer_GetArgsCount() >= 3) {
		const char *t = Tokenizer_GetArg(2);
		if (!stricmp(t, "u16")) type = MB_U16;
		else if (!stricmp(t, "s16")) type = MB_S16;
		else if (!stricmp(t, "u32")) type = MB_U32;
		else if (!stricmp(t, "s32")) type = MB_S32;
		else return CMD_RES_BAD_ARGUMENT;
	}
	if (Tokenizer_GetArgsCount() >= 4) mul = Tokenizer_GetArgFloat(3);
	if (reg < 0 || reg > 0xFFFF || ch < 0) return CMD_RES_BAD_ARGUMENT;
	if (mb_nmaps >= MB_MAX_MAPS) {
		ADDLOG_INFO(LOG_FEATURE_DRV, "ModbusMaster: too many mappings (max %i)", MB_MAX_MAPS);
		return CMD_RES_ERROR;
	}
	mb_maps[mb_nmaps].reg = (uint16_t)reg;
	mb_maps[mb_nmaps].channel = (int16_t)ch;
	mb_maps[mb_nmaps].type = (uint8_t)type;
	mb_maps[mb_nmaps].mul = mul;
	mb_nmaps++;
	return CMD_RES_OK;
}

static commandResult_t CMD_MB_Status(const void *context, const char *cmd, const char *args, int cmdFlags) {
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_GetArgsCount() < 1) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	mb_statusCh = Tokenizer_GetArgInteger(0);
	return CMD_RES_OK;
}

static commandResult_t CMD_MB_Clear(const void *context, const char *cmd, const char *args, int cmdFlags) {
	mb_nblocks = 0;
	mb_nmaps = 0;
	mb_waiting = false;
	mb_cycleActive = false;
	return CMD_RES_OK;
}

static commandResult_t CMD_MB_Dump(const void *context, const char *cmd, const char *args, int cmdFlags) {
	int bi, i, j;
	for (bi = 0; bi < mb_nblocks; bi++) {
		const mb_block_t *b = &mb_blocks[bi];
		if (!b->valid) {
			ADDLOG_INFO(LOG_FEATURE_DRV, "ModbusMaster: block 0x%04X no data yet", b->start);
			continue;
		}
		for (i = 0; i < b->count; i += 8) {
			char line[80];
			int len = snprintf(line, sizeof(line), "%04X:", b->start + i);
			for (j = i; j < i + 8 && j < b->count && len < (int)sizeof(line) - 6; j++) {
				len += snprintf(line + len, sizeof(line) - len, " %04X", b->data[j]);
			}
			ADDLOG_INFO(LOG_FEATURE_DRV, "ModbusMaster: %s", line);
		}
	}
	ADDLOG_INFO(LOG_FEATURE_DRV, "ModbusMaster: ok=%u err=%u", (unsigned)mb_okCount, (unsigned)mb_errCount);
	return CMD_RES_OK;
}

void MB_RegisterCommands(void) {
	if (!mb_cmdsRegistered) {
		mb_cmdsRegistered = true;
		//cmddetail:{"name":"MB_Setup","args":"[baud] [addr] [intervalSec]","descr":"Sets Modbus RTU UART baud, slave address and poll interval.","fn":"CMD_MB_Setup","file":"driver/drv_modbusMaster_cmds.c","requires":"","examples":"MB_Setup 9600 1 5"}
		CMD_RegisterCommand("MB_Setup", CMD_MB_Setup, NULL);
		//cmddetail:{"name":"MB_Block","args":"[startReg] [count] [func=0x03]","descr":"Adds a block of registers to read (function 0x03 or 0x04).","fn":"CMD_MB_Block","file":"driver/drv_modbusMaster_cmds.c","requires":"","examples":"MB_Block 0x0485 31"}
		CMD_RegisterCommand("MB_Block", CMD_MB_Block, NULL);
		//cmddetail:{"name":"MB_Map","args":"[reg] [channel] [type u16|s16|u32|s32] [multiplier]","descr":"Maps a register from a read block to a channel.","fn":"CMD_MB_Map","file":"driver/drv_modbusMaster_cmds.c","requires":"","examples":"MB_Map 0x0485 1 s16 10"}
		CMD_RegisterCommand("MB_Map", CMD_MB_Map, NULL);
		//cmddetail:{"name":"MB_Status","args":"[channel]","descr":"Channel set to 1 when the slave answers, 0 on timeout.","fn":"CMD_MB_Status","file":"driver/drv_modbusMaster_cmds.c","requires":"","examples":"MB_Status 20"}
		CMD_RegisterCommand("MB_Status", CMD_MB_Status, NULL);
		//cmddetail:{"name":"MB_Clear","args":"","descr":"Removes all blocks and mappings.","fn":"CMD_MB_Clear","file":"driver/drv_modbusMaster_cmds.c","requires":"","examples":"MB_Clear"}
		CMD_RegisterCommand("MB_Clear", CMD_MB_Clear, NULL);
		//cmddetail:{"name":"MB_Dump","args":"","descr":"Logs cached register values and counters.","fn":"CMD_MB_Dump","file":"driver/drv_modbusMaster_cmds.c","requires":"","examples":"MB_Dump"}
		CMD_RegisterCommand("MB_Dump", CMD_MB_Dump, NULL);
	}
}

#endif // ENABLE_DRIVER_MODBUSMASTER
