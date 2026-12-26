#include "drv_sofarModbus.h"
#include "../obk_config.h"

#if ENABLE_DRIVER_SOFARMB

// EMPTY STUB for bisecting: registered in the driver table, does nothing.
void SofarMB_Init(void) { }
void SofarMB_OnEverySecond(void) { }
void SofarMB_RunQuickTick(void) { }
void SofarMB_Shutdown(void) { }

#endif
