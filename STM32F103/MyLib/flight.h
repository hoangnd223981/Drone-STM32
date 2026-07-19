#ifndef __FLIGHT_H
#define __FLIGHT_H

#include "main.h"



extern int16_t esc_1;
extern int16_t esc_2;
extern int16_t esc_3;
extern int16_t esc_4;


void no_fly(void);
void limit_value(int16_t min, int16_t max);
void angle_mod(void);
void alt_hold_mod(void);
void loiter_mod(void);

#endif /* __FLIGHT_H */