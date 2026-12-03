#ifndef _SYSTIME_H_
#define _SYSTIME_H_

#include "delay.h"

#define mspm0_delay_ms(ms)  delay_ms(ms)

void mspm0_get_clock_ms(unsigned long *time);

#endif  /* #ifndef _SYSTIME_H_ */
