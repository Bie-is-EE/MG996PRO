#ifndef __PROF_H
#define __PROF_H
#include "ch32v20x.h"

/* TIM4 自由计数 @1MHz, 用于测量代码段耗时 */
volatile extern uint32_t g_pf[10];
static inline uint32_t prof_now(void) { return (uint32_t)(TIM4->CNT); }
#define PROF_DT(a,b) ((uint16_t)((uint16_t)(b) - (uint16_t)(a)))

#endif
