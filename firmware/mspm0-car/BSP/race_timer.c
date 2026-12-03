#include "race_timer.h"
#include "Timer/timer.h"
#include "OLED/oled.h"

static uint32_t start_time  = 0;
static uint32_t stop_time   = 0;
static uint8_t  running     = 0;

void RaceTimer_Start(void)
{
    start_time = Get_Time();
    running = 1;
}

void RaceTimer_Stop(void)
{
    stop_time = Get_Time();
    running = 0;
}

uint32_t RaceTimer_GetSeconds(void)
{
    if (running) {
        return (Get_Time() - start_time) / 1000;
    } else {
        return (stop_time - start_time) / 1000;
    }
}

