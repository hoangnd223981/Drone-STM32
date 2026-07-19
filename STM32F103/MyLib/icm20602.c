#include "icm20602.h"
#include <math.h>


float acc_x_trung_binh = 0, acc_y_trung_binh = 0, acc_z_trung_binh = 0;
float offset_a_x = 0, offset_a_y = 0, offset_a_z = 0;


float RateRoll, RatePitch, RateYaw;
float AccX, AccY, AccZ;

float RateCalibrationRoll, RateCalibrationPitch, RateCalibrationYaw;

float AngleRoll, AnglePitch;
float roll = 0, pitch = 0;

float AccZInertial, AccZFiltered;

float KalmanAngleRoll = 0, KalmanUncertaintyAngleRoll = 4.0f;
float KalmanAnglePitch = 0, KalmanUncertaintyAnglePitch = 4.0f;
float Kalman1DOutput[2] = {0, 0};


static void writeRegister(uint8_t reg, uint8_t value) {
    uint8_t txData[2] = {reg & 0x7F, value};
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(ICM_SPI, txData, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_SET);
}

static uint8_t readRegister(uint8_t reg) {
    uint8_t txData[2] = {reg | 0x80, 0x00};
    uint8_t rxData[2] = {0};
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(ICM_SPI, txData, rxData, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_SET);
    return rxData[1];
}


static void readAccel(int16_t *x, int16_t *y, int16_t *z) {
    uint8_t txData[7] = {ACCEL_XOUT_H | 0x80, 0, 0, 0, 0, 0, 0};
    uint8_t rxData[7] = {0};
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(ICM_SPI, txData, rxData, 7, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_SET);
    
    *x = (rxData[1] << 8) | rxData[2];
    *y = (rxData[3] << 8) | rxData[4];
    *z = (rxData[5] << 8) | rxData[6];
}

static void readGyro(int16_t *x, int16_t *y, int16_t *z) {
    uint8_t txData[7] = {GYRO_XOUT_H | 0x80, 0, 0, 0, 0, 0, 0};
    uint8_t rxData[7] = {0};
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(ICM_SPI, txData, rxData, 7, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_SET);
    
    *x = (rxData[1] << 8) | rxData[2];
    *y = (rxData[3] << 8) | rxData[4];
    *z = (rxData[5] << 8) | rxData[6];
}


static void kalman_1d(float KalmanState, float KalmanUncertainty, float KalmanInput, float KalmanMeasurement) {
    KalmanState = KalmanState + 0.005f * KalmanInput;
    KalmanUncertainty = KalmanUncertainty + 0.005f * 0.005f * 4.0f * 4.0f;

    float KalmanGain = KalmanUncertainty * 1.0f / (1.0f * KalmanUncertainty + 3.0f * 3.0f);

    KalmanState = KalmanState + KalmanGain * (KalmanMeasurement - KalmanState);
    KalmanUncertainty = (1.0f - KalmanGain) * KalmanUncertainty;

    Kalman1DOutput[0] = KalmanState;
    Kalman1DOutput[1] = KalmanUncertainty;
}


static void gyro_signals(void) {
    int16_t AccXLSB, AccYLSB, AccZLSB;
    int16_t GyroX, GyroY, GyroZ;

    readAccel(&AccXLSB, &AccYLSB, &AccZLSB);
    readGyro(&GyroX, &GyroY, &GyroZ);

    RateRoll  = (float)GyroX / 65.5f;
    RatePitch = (float)GyroY / 65.5f;
    RateYaw   = (float)GyroZ / 65.5f;

    AccX = (float)AccXLSB / 4096.0f + offset_a_x;
    AccY = (float)AccYLSB / 4096.0f + offset_a_y;
    AccZ = (float)AccZLSB / 4096.0f + offset_a_z;

    AngleRoll  = atanf(AccY / sqrtf(AccX * AccX + AccZ * AccZ)) * (180.0f / 3.14159265f);
    AnglePitch = -atanf(AccX / sqrtf(AccY * AccY + AccZ * AccZ)) * (180.0f / 3.14159265f);
}

void icm20602_setup() {
    HAL_GPIO_WritePin(ICM_CS_PORT, ICM_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(10);

    writeRegister(PWR_MGMT_1, 0x00);
    HAL_Delay(100);

    writeRegister(CONFIG,        0x06);
    writeRegister(ACCEL_CONFIG,  0x10);
    writeRegister(GYRO_CONFIG,   0x08);
    writeRegister(ACCEL_CONFIG2, 0x05);
    HAL_Delay(100);

    RateCalibrationRoll = 0;
    RateCalibrationPitch = 0;
    RateCalibrationYaw = 0;
	
		gyro_signals();
    acc_x_trung_binh = AccX;
    acc_y_trung_binh = AccY;
    acc_z_trung_binh = AccZ;
	
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    
    for (int i = 0; i < 2000; i++) {
        gyro_signals();
        RateCalibrationRoll  += RateRoll;
        RateCalibrationPitch += RatePitch;
        RateCalibrationYaw   += RateYaw;
			
			acc_x_trung_binh = acc_x_trung_binh * 0.998f + AccX * 0.002f;
			acc_y_trung_binh = acc_y_trung_binh * 0.998f + AccY * 0.002f;
			acc_z_trung_binh = acc_z_trung_binh * 0.998f + AccZ * 0.002f;
			
			if(i % 100 == 0) HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
			HAL_Delay(1); 
    }
		
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
		
		offset_a_x = 0.0f - acc_x_trung_binh;
    offset_a_y = 0.0f - acc_y_trung_binh;
    offset_a_z = 1.0f - acc_z_trung_binh;

    RateCalibrationRoll  /= 2000.0f;
    RateCalibrationPitch /= 2000.0f;
    RateCalibrationYaw   /= 2000.0f;
}

void icm20602_loop() {
    gyro_signals();

    RateRoll  -= RateCalibrationRoll;
    RatePitch -= RateCalibrationPitch;
    RateYaw   -= RateCalibrationYaw;

    kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, RateRoll, AngleRoll);
    KalmanAngleRoll = Kalman1DOutput[0];
    KalmanUncertaintyAngleRoll = Kalman1DOutput[1];

    kalman_1d(KalmanAnglePitch, KalmanUncertaintyAnglePitch, RatePitch, AnglePitch);
    KalmanAnglePitch = Kalman1DOutput[0];
    KalmanUncertaintyAnglePitch = Kalman1DOutput[1];

    roll  = KalmanAngleRoll;
    pitch = KalmanAnglePitch;
}

void computeAccZInertial(){
  float rollRad   = roll  * DEG2RAD;
  float pitchRad  = pitch * DEG2RAD;
  AccZInertial    = -AccX * sin(pitchRad) + AccY * sin(rollRad) * cos(pitchRad) + AccZ * cos(rollRad) * cos(pitchRad) - 1;

  AccZFiltered = 0.9 * AccZFiltered + AccZInertial * 0.1; 
}