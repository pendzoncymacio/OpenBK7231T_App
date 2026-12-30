#ifndef __DRV_MODBUS_MASTER_H__
#define __DRV_MODBUS_MASTER_H__

#include <stdint.h>
#include "../new_common.h"

#define MB_MAX_BLOCKS   4
#define MB_MAX_REGS     64
#define MB_MAX_MAPS     32
#define MB_RX_BUFFER    512
#define MB_TIMEOUT_SEC  2

enum { MB_U16 = 0, MB_S16, MB_U32, MB_S32 };

typedef struct {
	uint16_t start;
	uint8_t count;
	uint8_t func;
	uint8_t valid;
	uint16_t data[MB_MAX_REGS];
} mb_block_t;

typedef struct {
	uint16_t reg;
	int16_t channel;
	uint8_t type;
	float mul;
} mb_map_t;

// Współdzielony stan między logiką a komendami
extern mb_block_t mb_blocks[MB_MAX_BLOCKS];
extern int mb_nblocks;
extern mb_map_t mb_maps[MB_MAX_MAPS];
extern int mb_nmaps;

extern int mb_baud;
extern int mb_addr;
extern int mb_interval;
extern int mb_statusCh;

extern bool mb_waiting;
extern bool mb_cycleActive;
extern int mb_timer;
extern uint32_t mb_okCount;
extern uint32_t mb_errCount;

// Funkcje główne sterownika
void ModbusMaster_Init(void);
void ModbusMaster_OnEverySecond(void);
void ModbusMaster_RunQuickTick(void);
void ModbusMaster_Shutdown(void);

// Funkcje pomocnicze i rejestracja komend
void MB_UartStart(void);
void MB_RegisterCommands(void);

#endif // __DRV_MODBUS_MASTER_H__
