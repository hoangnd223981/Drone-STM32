#ifndef GETALT_H
#define GETALT_H

#include "main.h"

void baro_init(I2C_HandleTypeDef *hi2c);
void baro_calibrate(void);
float read_baro(void);

#endif