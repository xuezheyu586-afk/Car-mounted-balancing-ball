#ifndef __RACE_TIMER_H__
#define __RACE_TIMER_H__

#include "ti_msp_dl_config.h"

void RaceTimer_Start(void);
void RaceTimer_Stop(void);
uint32_t RaceTimer_GetSeconds(void);

#endif
