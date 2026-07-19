#include "flight.h"
#include "PID.h"
#include "SBUS.h"
#include "motor.h"

int16_t esc_1, esc_2, esc_3, esc_4;


extern float InputRoll, InputPitch, InputYaw;

extern float roll_target, pitch_target;
extern float roll, pitch;

extern float DesireRateRoll, DesireRatePitch, DesireRateYaw;
extern float RateRoll, RatePitch, RateYaw;


#define CONSTRAIN(amt, low, high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))

void no_fly()
{
    esc_1 = ESC_MIN_US;
    esc_2 = ESC_MIN_US;
    esc_3 = ESC_MIN_US;
    esc_4 = ESC_MIN_US;
		
    reset_status();

}

void limit_value(int16_t min, int16_t max)
{
    esc_1 = CONSTRAIN(esc_1, min, max);
    esc_2 = CONSTRAIN(esc_2, min, max);
    esc_3 = CONSTRAIN(esc_3, min, max);
    esc_4 = CONSTRAIN(esc_4, min, max);
}

void angle_mod()
{
    angle_PID(roll_target, pitch_target, 0, roll, pitch, 0);
    rate_PID(DesireRateRoll, DesireRatePitch, yaw_vel_target, RateRoll, RatePitch, RateYaw);
    
    esc_1 = (int16_t)(throttle_smoot - InputRoll - InputPitch - InputYaw); 
    esc_2 = (int16_t)(throttle_smoot - InputRoll + InputPitch + InputYaw); 
    esc_3 = (int16_t)(throttle_smoot + InputRoll + InputPitch - InputYaw); 
    esc_4 = (int16_t)(throttle_smoot + InputRoll - InputPitch + InputYaw); 
    
    limit_value(MOTOR_IDLE_US, MOTOR_MAX_US);
}

void alt_hold_mod()
{	
	velocity_Vz(throttle_vel_target, VelocityVerticalKalman);
	angle_PID(roll_target, pitch_target, 0, roll, pitch, 0);
	rate_PID(DesireRateRoll, DesireRatePitch, yaw_vel_target, RateRoll, RatePitch, RateYaw);
	
	esc_1 = (int16_t)(InputThrottle - InputRoll - InputPitch - InputYaw); 
	esc_2 = (int16_t)(InputThrottle - InputRoll + InputPitch + InputYaw); 
	esc_3 = (int16_t)(InputThrottle + InputRoll + InputPitch - InputYaw); 
	esc_4 = (int16_t)(InputThrottle + InputRoll - InputPitch + InputYaw); 
	
	limit_value(MOTOR_IDLE_US, MOTOR_MAX_US);
}
	
void loiter_mod()
{
		velocity_Vz(throttle_vel_target, VelocityVerticalKalman);
		angle_PID(roll_target, pitch_target, 0, roll, pitch, 0);
    rate_PID(DesireRateRoll, DesireRatePitch, yaw_vel_target, RateRoll, RatePitch, RateYaw);
    
    esc_1 = (int16_t)(InputThrottle - InputRoll - InputPitch - InputYaw); 
    esc_2 = (int16_t)(InputThrottle - InputRoll + InputPitch + InputYaw); 
    esc_3 = (int16_t)(InputThrottle + InputRoll + InputPitch - InputYaw); 
    esc_4 = (int16_t)(InputThrottle + InputRoll - InputPitch + InputYaw); 
    
    limit_value(MOTOR_IDLE_US, MOTOR_MAX_US);
}