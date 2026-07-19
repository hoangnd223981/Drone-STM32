#ifndef KALMAN_H
#define KALMAN_H

void Kalman_Init(void);
void Kalman_Update(float accZ, float baroAlt);

extern float AltitudeKalman;
extern float VelocityVerticalKalman;

#endif