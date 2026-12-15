#ifndef SERVICES_ALTITUDE_H_
#define SERVICES_ALTITUDE_H_

#include <stdbool.h>

void  altitude_init(void);
void  altitude_update(float pressure_pa);
float altitude_get_m(void);

#endif
