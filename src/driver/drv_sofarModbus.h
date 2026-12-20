
#ifndef __DRV_SOFARMODBUS_H__
#define __DRV_SOFARMODBUS_H__

// Sofar inverter Modbus RTU master (function 0x03) -> OBK channels.
// Prototypes are always visible; the code is compiled only when
// ENABLE_DRIVER_SOFARMB is set.
void SofarMB_Init(void);
void SofarMB_OnEverySecond(void);
void SofarMB_RunQuickTick(void);
void SofarMB_Shutdown(void);

#endif
