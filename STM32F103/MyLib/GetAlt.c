#include "GetAlt.h"
#include <math.h>

#define BMP388_ADDR (0x76 << 1)

static I2C_HandleTypeDef *bmp_i2c;

float baro_offset = 0;
float baro_filtered = 0;


/* d?c altitude chua tr? offset */
static float read_baro_raw(void)
{
    uint8_t data[6];

    HAL_I2C_Mem_Read(bmp_i2c,
                     BMP388_ADDR,
                     0x04,
                     I2C_MEMADD_SIZE_8BIT,
                     data,
                     6,
                     100);

    int32_t raw_press =
        ((int32_t)data[2] << 16) |
        ((int32_t)data[1] << 8)  |
        data[0];

    float pressure = raw_press / 256.0f;

    float altitude =
        44330.0f *
        (1.0f - powf(pressure / 101325.0f, 0.1903f));

    return altitude;
}


/* init BMP388 */
void baro_init(I2C_HandleTypeDef *hi2c)
{
    bmp_i2c = hi2c;

    uint8_t cmd;

    /* reset sensor */
    cmd = 0xB6;
    HAL_I2C_Mem_Write(bmp_i2c, BMP388_ADDR, 0x7E, 1, &cmd, 1, 100);

    HAL_Delay(100);

    /* enable pressure + temperature */
    cmd = 0x33;
    HAL_I2C_Mem_Write(bmp_i2c, BMP388_ADDR, 0x1B, 1, &cmd, 1, 100);

    HAL_Delay(200);
}


/* calib barometer */
void baro_calibrate(void)
{
    float sum = 0;

    for(int i = 0; i < 100; i++)
    {
        sum += read_baro_raw();
        HAL_Delay(20);
    }

    baro_offset = sum / 100.0f;
}


/* d?c altitude */
float read_baro(void)
{
    float altitude = read_baro_raw();

    altitude -= baro_offset;

    baro_filtered = 0.95f * baro_filtered + 0.05f * altitude;

    return baro_filtered;
}