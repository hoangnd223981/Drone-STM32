#ifndef __ICM20602_H
#define __ICM20602_H

#include "main.h"


extern SPI_HandleTypeDef hspi1; 
#define ICM_SPI &hspi1


#define ICM_CS_PORT GPIOB
#define ICM_CS_PIN  GPIO_PIN_0


#define WHO_AM_I        0x75
#define PWR_MGMT_1      0x6B
#define ACCEL_XOUT_H    0x3B
#define GYRO_XOUT_H     0x43
#define GYRO_CONFIG     0x1B
#define ACCEL_CONFIG    0x1C
#define CONFIG          0x1A
#define ACCEL_CONFIG2   0x1D

#define DEG2RAD 0.01745329251f


extern float roll;
extern float pitch;
extern float RateRoll, RatePitch, RateYaw;
extern float AccZInertial, AccZFiltered;

void icm20602_setup(void);
void icm20602_loop(void);
void computeAccZInertial(void);

#endif /* __ICM20602_H */