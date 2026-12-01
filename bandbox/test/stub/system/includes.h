#pragma once
#include <stdio.h>
#include <string.h>
#include "typedef.h"
u32 sys_timer_get_ms(void);
u16 sys_timer_add(void *p, void (*f)(void *), u32 ms);
void sys_timer_del(u16 id);
static inline void local_irq_disable(void) {}
static inline void local_irq_enable(void) {}
