#include "PID.h"
#include "icm20602.h"
#include "SBUS.h"
#include "flight.h"

float InputRoll, InputPitch, InputYaw, InputThrottle;

//PID Angle
float DesireAngleRoll, DesireAnglePitch, DesireAngleYaw;
float ErrorAngleRoll, ErrorAnglePitch, ErrorAngleYaw;
float PrevErrorAngleRoll, PrevErrorAnglePitch, PrevErrorAngleYaw;
float PrevItermAngleRoll, PrevItermAnglePitch, PrevItermAngleYaw;

//PID Rate
float DesireRateRoll, DesireRatePitch, DesireRateYaw;
float ErrorRateRoll, ErrorRatePitch, ErrorRateYaw;
float PrevErrorRateRoll, PrevErrorRatePitch, PrevErrorRateYaw;
float PrevItermRateRoll, PrevItermRatePitch, PrevItermRateYaw;

//PID Vertical Velocity
float DesiredVelocityVz;
float ErrorVelocityVz;
float PrevErrorVelocityVz = 0; 
float PrevItermVelocityVz = 0;

//HE SO PID CHUNG

static float PIDReturn[] = {0, 0, 0};

//HE SO PID Rate
static float PRateRoll 	= 1;
static float PRatePitch = 1;
static float PRateYaw 	= 1;

static float IRateRoll 	= 0.02;
static float IRatePitch = 0.02;
static float IRateYaw 	= 0.05;

static float DRateRoll 	= 0.18;
static float DRatePitch = 0.18;
static float DRateYaw 	= 0.5;

//HE SO PID Angle
static float PAngleRoll 	= 14;
static float PAnglePitch 	= 14;
static float PAngleYaw 		= 4;

static float IAngleRoll 	= 0;
static float IAnglePitch 	= 0;
static float IAngleYaw 		= 0;

static float DAngleRoll 	= 0;
static float DAnglePitch 	= 0;
static float DAngleYaw 		= 0;

//HE SO PID Velocity
static float PVelocityVz = 6;
static float IVelocityVz = 10;
static float DVelocityVz = 0;

void reset_pid()
{
	PrevItermAnglePitch *= 0.9, PrevItermAngleRoll *= 0.9, PrevItermAngleYaw *= 0.9;
	PrevItermRatePitch 	*= 0.9, PrevItermRateRoll  *= 0.9, PrevItermRateYaw  *= 0.9;
	PrevErrorAnglePitch  = 0, 	PrevErrorAngleRoll  = 0, 	 PrevErrorAngleYaw  = 0;
	PrevErrorRatePitch 	 = 0, 	PrevErrorRateRoll   = 0,   PrevErrorRateYaw   = 0;
} 

void reset_status()
{
	PrevItermAnglePitch  = 0, PrevItermAngleRoll    = 0,   PrevItermAngleYaw  = 0;
	PrevItermRatePitch 	 = 0, PrevItermRateRoll     = 0,   PrevItermRateYaw   = 0;
	PrevErrorAnglePitch  = 0, 	PrevErrorAngleRoll  = 0, 	 PrevErrorAngleYaw  = 0;
	PrevErrorRatePitch 	 = 0, 	PrevErrorRateRoll   = 0,   PrevErrorRateYaw   = 0;
	PrevItermVelocityVz  = 0;
}

void pid_equation(float Error, float P, float I, float D, float PrevError, float PrevIterm, float Imax, float PIDmax)
{
	float Pterm = P * Error;
	float Iterm = PrevIterm + I * (Error + PrevError) * 0.004/2;
	if(Iterm > Imax) Iterm = Imax;
	else if (Iterm < -Imax) Iterm = -Imax;
	float Dterm = D * (Error - PrevError) / 0.004;
	
	float PIDOutput = Pterm + Iterm + Dterm;
	if(PIDOutput > PIDmax) PIDOutput = PIDmax;
	else if(PIDOutput < -PIDmax) PIDOutput = -PIDmax;
	
	PIDReturn[0] = PIDOutput;
	PIDReturn[1] = Error;
	PIDReturn[2] = Iterm;
}

void angle_PID(float roll_target, float pitch_target, float yaw_target, float roll, float pitch, float yaw)
{
	//PID Goc Roll
	ErrorAngleRoll = roll_target - roll;
	pid_equation(ErrorAngleRoll, PAngleRoll, IAngleRoll, DAngleRoll, PrevErrorAngleRoll, PrevItermAngleRoll, 0, 400);
	DesireRateRoll 		 = PIDReturn[0];
	PrevErrorAngleRoll = PIDReturn[1];
	PrevItermAngleRoll = PIDReturn[2];
	
	//PID Goc Pitch
	ErrorAnglePitch = pitch_target - pitch;
	pid_equation(ErrorAnglePitch, PAnglePitch, IAnglePitch, DAnglePitch, PrevErrorAnglePitch, PrevItermAnglePitch, 0, 400);
	DesireRatePitch 		= PIDReturn[0];
	PrevErrorAnglePitch = PIDReturn[1];
	PrevItermAnglePitch = PIDReturn[2];
	
	//PID Goc Yaw
	ErrorAngleYaw = yaw_target - yaw;
  if (ErrorAngleYaw > 180)
  {
     ErrorAngleYaw -= 360;
  }
  else if (ErrorAngleYaw < -180)
  {
    ErrorAngleYaw += 360;
  }
  pid_equation(ErrorAngleYaw, PAngleYaw, IAngleYaw, DAngleYaw, PrevErrorAngleYaw, PrevItermAngleYaw, 0, 90);
  DesireRateYaw      = -PIDReturn[0];
  PrevErrorAngleYaw  = PIDReturn[1];
  PrevItermAngleYaw  = PIDReturn[2];
}

void rate_PID(float DesireRateRoll, float DesireRatePitch, float DesireRateYaw, float RateRoll, float RatePitch, float RateYaw)
{
	//PID cho toc do goc Roll
	ErrorRateRoll = DesireRateRoll - RateRoll;
	pid_equation(ErrorRateRoll, PRateRoll, IRateRoll, DRateRoll, PrevErrorRateRoll, PrevItermRateRoll, 200, 400);
	InputRoll 				= PIDReturn[0];
	PrevErrorRateRoll = PIDReturn[1];
	PrevItermRateRoll = PIDReturn[2];
	
	//PID cho toc do goc Pitch
	ErrorRatePitch = DesireRatePitch - RatePitch;
	pid_equation(ErrorRatePitch, PRatePitch, IRatePitch, DRatePitch, PrevErrorRatePitch, PrevItermRatePitch, 200, 400);
	InputPitch 				 = PIDReturn[0];
	PrevErrorRatePitch = PIDReturn[1];
	PrevItermRatePitch = PIDReturn[2];
	
	//PID cho toc do goc Yaw
	ErrorRateYaw = yaw_vel_target - RateYaw;
	pid_equation(ErrorRateYaw, PRateYaw, IRateYaw, DRateYaw, PrevErrorRateYaw, PrevItermRateYaw, 100, 200);
	InputYaw         = PIDReturn[0];
	PrevErrorRateYaw = PIDReturn[1];
	PrevItermRateYaw = PIDReturn[2];
}

void velocity_Vz(float DesiredVelocityVz, float VelocityVz){
  ErrorVelocityVz = DesiredVelocityVz - VelocityVz;
  pid_equation(ErrorVelocityVz, PVelocityVz, IVelocityVz, DVelocityVz, PrevErrorVelocityVz, PrevItermVelocityVz, 300, 300);
  InputThrottle       = 1200 + PIDReturn[0];
  PrevErrorVelocityVz = PIDReturn[1];
  PrevItermVelocityVz = PIDReturn[2];
}