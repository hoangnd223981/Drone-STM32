#ifndef __PID_H
#define __PID_H


#include <stdint.h>
#include "KalmanFilter.h"


extern float InputRoll;
extern float InputPitch;
extern float InputYaw;
extern float InputThrottle;


void reset_pid(void);
void angle_PID(float roll_target, float pitch_target, float yaw_target, float roll, float pitch, float yaw);
void rate_PID(float DesireRateRoll, float DesireRatePitch, float DesireRateYaw, float RateRoll, float RatePitch, float RateYaw);
void velocity_Vz(float DesiredVelocityVz, float VelocityVz);
void reset_status(void);

void pid_equation(float Error, float P, float I, float D, float PrevError, float PrevIterm, float Imax, float PIDmax);

#endif 