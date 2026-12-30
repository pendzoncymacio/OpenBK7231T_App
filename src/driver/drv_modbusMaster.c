#include "drv_modbusMaster.h"
#include "../obk_config.h"

#if ENABLE_DRIVER_MODBUSMASTER

#include "../logging/logging.h"
#include "../new_cfg.h"
#include "../new_pins.h"
#include "drv_uart.h"

mb_block_t mb_blocks[MB_MAX_BLOCKS];
int mb_nblocks = 0;
mb_map_t mb_maps[MB_MAX_MAPS];
int mb_nmaps = 0;

int mb_baud = 9600;
int mb_addr = 1;
int mb_interval = 5;
int mb_statusCh = -1;

bool mb_waiting = false;
bool mb_cycleActive = false;
int mb_timer = 1;
uint32_t mb_okCount = 0;
uint32_t mb_errCount = 0;

static int mb_cur = 0;
static int mb_waitSec = 0;

static uint16_t MB_Crc16(const uint8_t *d, int n) {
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

static void MB_SetStatus(int v) {
	if (mb_statusCh >= 0) {
		CHANNEL_Set(mb_statusCh, v, 0);
	}
}

static void MB_SendRequest(int bi) {
	uint8_t f[8];
	uint16_t crc;
	int i;

	UART_ConsumeBytes(UART_GetDataSize());

	f[0] = (uint8_t)mb_addr;
	f[1] = mb_blocks[bi].func;
	f[2] = (uint8_t)(mb_blocks[bi].start >> 8);
	f[3] = (uint8_t)(mb_blocks[bi].start & 0xFF);
	f[4] = 0;
	f[5] = mb_blocks[bi].count;
	crc = MB_Crc16(f, 6);
	f[6] = (uint8_t)(crc & 0xFF);
	f[7] = (uint8_t)(crc >> 8);
	for (i = 0; i < 8; i++) {
		UART_SendByte(f[i]);
	}
	mb_waiting = true;
	mb_waitSec = 0;
}

static void MB_EndCycle(void) {
	mb_waiting = false;
	mb_cycleActive = false;
	mb_timer = mb_interval;
}

static void MB_NextBlock(void) {
	mb_waiting = false;
	mb_cur++;
	if (mb_cur >= mb_nblocks) {
		MB_EndCycle();
	} else {
		MB_SendRequest(mb_cur);
	}
}

static int MB_Round(float f) {
	return (int)(f >= 0 ? f + 0.5f : f - 0.5f);
}

static int MB_GetRaw(const mb_block_t *b, int reg, int type, int32_t *raw) {
	int off = reg - b->start;
	int words = (type == MB_U32 || type == MB_S32) ? 2 : 1;
	if (!b->valid || off < 0 || off + words > b->count) {
		return 0;
	}
	switch (type) {
	case MB_U16: *raw = (int32_t)b->data[off]; break;
	case MB_S16: *raw = (int32_t)(int16_t)b->data[off]; break;
	case MB_U32: *raw = (int32_t)(((uint32_t)b->data[off] << 16) | b->data[off + 1]); break;
	default:     *raw = (int32_t)(((uint32_t)b->data[off] << 16) | b->data[off + 1]); break;
	}
	return 1;
}

static void MB_Publish(int bi) {
	int i;
	for (i = 0; i < mb_nmaps; i++) {
		int32_t raw;
		float v;
		if (!MB_GetRaw(&mb_blocks[bi], mb_maps[i].reg, mb_maps[i].type, &raw)) {
			continue;
		}
		v = (mb_maps[i].type == MB_U32) ? (float)(uint32_t)raw : (float)raw;
		CHANNEL_Set(mb_maps[i].channel, MB_Round(v * mb_maps[i].mul), 0);
	}
}

static void MB_ParseRx(void) {
	if (!mb_waiting || mb_cur < 0 || mb_cur >= mb_nblocks) return;
	uint8_t buf[MB_RX_BUFFER];
	int n, i, need, cnt;
	mb_block_t *b = &mb_blocks[mb_cur];

	n = UART_GetDataSize();
	if (n <= 0) return;

	while (n > 0 && UART_GetByte(0) != (byte)mb_addr) {
		UART_ConsumeBytes(1);
		n--;
	}
	if (n < 2) return;

	if (UART_GetByte(1) == (byte)(b->func | 0x80)) {
		if (n < 5) return;
		for (i = 0; i < 5; i++) buf[i] = UART_GetByte(i);
		UART_ConsumeBytes(5);
		if (MB_Crc16(buf, 3) == (uint16_t)(buf[3] | (buf[4] << 8))) {
			ADDLOG_INFO(LOG_FEATURE_DRV, "ModbusMaster: exception %i for block 0x%04X", buf[2], b->start);
			mb_errCount++;
			MB_SetStatus(0);
			MB_EndCycle();
		}
		return;
	}
	if (UART_GetByte(1) != b->func) {
		UART_ConsumeBytes(1);
		return;
	}

	cnt = b->count;
	need = 5 + 2 * cnt;
	if (n < need) return;

	for (i = 0; i < need; i++) buf[i] = UART_GetByte(i);

	if (buf[2] != 2 * cnt ||
		MB_Crc16(buf, need - 2) != (uint16_t)(buf[need - 2] | (buf[need - 1] << 8))) {
		UART_ConsumeBytes(1);
		mb_errCount++;
		return;
	}
	UART_ConsumeBytes(need);

	for (i = 0; i < cnt; i++) {
		b->data[i] = (uint16_t)((buf[3 + 2 * i] << 8) | buf[4 + 2 * i]);
	}
	b->valid = 1;
	mb_okCount++;
	MB_SetStatus(1);
	MB_Publish(mb_cur);
	MB_NextBlock();
}

void MB_UartStart(void) {
	UART_InitUART(mb_baud, 0, false);
	UART_InitReceiveRingBuffer(MB_RX_BUFFER);
}

void ModbusMaster_Init(void) {
	MB_UartStart();
	mb_waiting = false;
	mb_cycleActive = false;
	mb_timer = 1;
	MB_RegisterCommands();
}

void ModbusMaster_OnEverySecond(void) {
	if (mb_nblocks == 0) return;

	if (mb_waiting) {
		mb_waitSec++;
		if (mb_waitSec >= MB_TIMEOUT_SEC) {
			mb_errCount++;
			MB_SetStatus(0);
			MB_EndCycle();
		}
	} else if (!mb_cycleActive) {
		if (--mb_timer <= 0) {
			mb_cycleActive = true;
			mb_cur = 0;
			MB_SendRequest(0);
		}
	}
}

void ModbusMaster_RunQuickTick(void) {
	if (mb_waiting) {
		MB_ParseRx();
	}
}

void ModbusMaster_Shutdown(void) {
	mb_waiting = false;
	mb_cycleActive = false;
}

#endif // ENABLE_DRIVER_MODBUSMASTER
