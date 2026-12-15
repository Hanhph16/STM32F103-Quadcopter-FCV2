#ifndef PLATFORM_SAFETY_H_
#define PLATFORM_SAFETY_H_

#include <stdbool.h>

void safety_init(void);
void safety_feed(void);
bool safety_was_iwdg_reset(void);
void safety_fault_handler(void);

#endif
