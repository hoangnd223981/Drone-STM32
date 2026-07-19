#include "KalmanFilter.h"
#include <math.h>   // ? thêm cho fabs n?u c?n

/* state */
static float S[2] = {0,0};

/* covariance */
static float P[2][2];

/* system matrix */
static float F[2][2];
static float G[2];
static float H[2];

static float Q[2][2];
static float R;

static float I[2][2] = {
    {1,0},
    {0,1}
};

float AltitudeKalman = 0;
float VelocityVerticalKalman = 0;

/* ================= INIT ================= */
void Kalman_Init(void)
{
    float dt = 0.005f;

    F[0][0] = 1;
    F[0][1] = dt;
    F[1][0] = 0;
    F[1][1] = 1;

    G[0] = 0.5f * dt * dt;
    G[1] = dt;

    H[0] = 1;
    H[1] = 0;

    float sigma = 10.0f;

    Q[0][0] = G[0]*G[0]*sigma*sigma;
    Q[0][1] = G[0]*G[1]*sigma*sigma;
    Q[1][0] = G[1]*G[0]*sigma*sigma;
    Q[1][1] = G[1]*G[1]*sigma*sigma;

    R = 30.0f * 30.0f;

    P[0][0] = 0;
    P[0][1] = 0;
    P[1][0] = 0;
    P[1][1] = 0;

    S[0] = 0;
    S[1] = 0;
}

void Kalman_Update(float accZ, float baroAlt)
{
    float Sp[2];
    float Pp[2][2];

    /* ===== PROTECT (r?t quan tr?ng cho drone) ===== */
		accZ = accZ * 981.0f;
    if (fabs(accZ) < 0.01f) accZ = 0;   // ch?ng drift
		

    /* ===== prediction state ===== */
    Sp[0] = F[0][0]*S[0] + F[0][1]*S[1] + G[0]*accZ;
    Sp[1] = F[1][0]*S[0] + F[1][1]*S[1] + G[1]*accZ;

    /* ===== prediction covariance ===== */
    Pp[0][0] = F[0][0]*P[0][0] + F[0][1]*P[1][0];
    Pp[0][1] = F[0][0]*P[0][1] + F[0][1]*P[1][1];
    Pp[1][0] = F[1][0]*P[0][0] + F[1][1]*P[1][0];
    Pp[1][1] = F[1][0]*P[0][1] + F[1][1]*P[1][1];

    float Ptemp00 = Pp[0][0]*F[0][0] + Pp[0][1]*F[0][1] + Q[0][0];
    float Ptemp01 = Pp[0][0]*F[1][0] + Pp[0][1]*F[1][1] + Q[0][1];
    float Ptemp10 = Pp[1][0]*F[0][0] + Pp[1][1]*F[0][1] + Q[1][0];
    float Ptemp11 = Pp[1][0]*F[1][0] + Pp[1][1]*F[1][1] + Q[1][1];

    Pp[0][0] = Ptemp00;
    Pp[0][1] = Ptemp01;
    Pp[1][0] = Ptemp10;
    Pp[1][1] = Ptemp11;

    /* ===== innovation ===== */
    float L = H[0]*Pp[0][0]*H[0] + R;

    /* ===== ch?ng chia 0 (c?c quan tr?ng) ===== */
    if (L < 1e-6f) L = 1e-6f;

    /* ===== kalman gain ===== */
    float K0 = Pp[0][0]*H[0] / L;
    float K1 = Pp[1][0]*H[0] / L;

    /* ===== update state ===== */
    float y = baroAlt - (H[0]*Sp[0] + H[1]*Sp[1]);

    S[0] = Sp[0] + K0*y;
    S[1] = Sp[1] + K1*y;

    /* ===== update covariance ===== */
    P[0][0] = (I[0][0] - K0*H[0]) * Pp[0][0];
    P[0][1] = (I[0][0] - K0*H[0]) * Pp[0][1];
    P[1][0] = (I[1][1] - K1*H[0]) * Pp[1][0];
    P[1][1] = (I[1][1] - K1*H[0]) * Pp[1][1];

    /* ===== output ===== */
    AltitudeKalman = S[0];
    VelocityVerticalKalman = S[1];
}