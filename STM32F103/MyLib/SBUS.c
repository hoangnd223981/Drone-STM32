#include "SBUS.h"


float roll_target, pitch_target, yaw_target, throttle_smoot = 800;
float vel_target_x, vel_target_y, yaw_vel_target; 
float	throttle_vel_target;
uint8_t sbus_status = 0;
uint16_t sbus_ch[17];


static uint8_t sbus_rx_buffer[SBUS_FRAME_SIZE];
static uint32_t last_sbus_time = 0;
static UART_HandleTypeDef *sbus_huart;


static long map_val(long x, long in_min, long in_max, long out_min, long out_max) 
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}


void SBUS_Init(UART_HandleTypeDef *huart) 
{
    sbus_huart = huart;
 
    HAL_UARTEx_ReceiveToIdle_DMA(sbus_huart, sbus_rx_buffer, SBUS_FRAME_SIZE);
    __HAL_DMA_DISABLE_IT(sbus_huart->hdmarx, DMA_IT_HT); 
}


static void parse_sbus(uint8_t *frame) 
{
    if (frame[0] == 0x0F) { 
        uint16_t channel_input[17];
        
        channel_input[1]  = ((frame[1]    | frame[2] << 8)                     & 0x07FF);
        channel_input[2]  = ((frame[2] >> 3 | frame[3] << 5)                   & 0x07FF);
        channel_input[3]  = ((frame[3] >> 6 | frame[4] << 2 | frame[5] << 10)  & 0x07FF);
        channel_input[4]  = ((frame[5] >> 1 | frame[6] << 7)                   & 0x07FF);
        channel_input[5]  = ((frame[6] >> 4 | frame[7] << 4)                   & 0x07FF);
        channel_input[6]  = ((frame[7] >> 7 | frame[8] << 1 | frame[9] << 9)   & 0x07FF);
        channel_input[7]  = ((frame[9] >> 2 | frame[10] << 6)                  & 0x07FF);
        channel_input[8]  = ((frame[10] >> 5 | frame[11] << 3)                 & 0x07FF);
        channel_input[9]  = ((frame[12]   | frame[13] << 8)                    & 0x07FF);
        channel_input[10] = ((frame[13] >> 3 | frame[14] << 5)                 & 0x07FF);
        channel_input[11] = ((frame[14] >> 6 | frame[15] << 2 | frame[16] << 10)& 0x07FF);
        channel_input[12] = ((frame[16] >> 1 | frame[17] << 7)                 & 0x07FF);
        channel_input[13] = ((frame[17] >> 4 | frame[18] << 4)                 & 0x07FF);
        channel_input[14] = ((frame[18] >> 7 | frame[19] << 1 | frame[20] << 9)& 0x07FF);
        channel_input[15] = ((frame[20] >> 2 | frame[21] << 6)                 & 0x07FF);
        channel_input[16] = ((frame[21] >> 5 | frame[22] << 3)                 & 0x07FF);

        
        if ((frame[23] & 0x08) == 0) 
        { 
            sbus_status = 1; 
            last_sbus_time = HAL_GetTick(); 
            
            for (int i = 1; i <= 16; i++) 
            {
                sbus_ch[i] = map_val(channel_input[i], SBUS_MIN_OFFSET, SBUS_MAX_OFFSET, RC_CHANNEL_MIN, RC_CHANNEL_MAX);
            }
        } 
        else 
        {
            sbus_status = 0;
        }
    }
}


void SBUS_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) 
{
    if (huart->Instance == sbus_huart->Instance) 
    {
        if (Size == SBUS_FRAME_SIZE) 
        { 
            parse_sbus(sbus_rx_buffer); 
        }
       
        HAL_UARTEx_ReceiveToIdle_DMA(sbus_huart, sbus_rx_buffer, SBUS_FRAME_SIZE);
        __HAL_DMA_DISABLE_IT(sbus_huart->hdmarx, DMA_IT_HT); 
    }
}


uint8_t SBUS_Process(void) 
{
    if (HAL_GetTick() - last_sbus_time > SIGNAL_TIMEOUT) 
    {
        sbus_status = 0;
    }
    if (sbus_status == 1) 
    {
        roll_target = roll_target * (1 - low_value_filter_roll_pitch) + (((float)sbus_ch[1] - 1500) / (500.0 / euler_max)) * low_value_filter_roll_pitch;

    pitch_target = pitch_target * (1 - low_value_filter_roll_pitch) + (((float)sbus_ch[2] - 1500) / (500.0 / euler_max)) * low_value_filter_roll_pitch;

    if(yaw_target > 360) yaw_target = yaw_target - 360;
    if(yaw_target <= 0) yaw_target = yaw_target + 360;

    throttle_smoot = throttle_smoot * (1 - thr_smoot_value) + map_val(sbus_ch[3], 1000, 2000, 800, 1600) * thr_smoot_value;

    yaw_vel_target = yaw_vel_target * (1 - low_value_filter_yaw) + -(((float)sbus_ch[4] - 1500) / (500.0 / yaw_v_max)) * low_value_filter_yaw;

    vel_target_x = vel_target_x * (1 - low_value_filter_x_y) + (((float)sbus_ch[2] - 1500) / (500.0 / V_xy_max)) * low_value_filter_x_y;

    vel_target_y = vel_target_y * (1 - low_value_filter_x_y) + (((float)sbus_ch[1] - 1500) / (500.0 / V_xy_max)) * low_value_filter_x_y;

    throttle_vel_target = throttle_vel_target * (1 - low_value_filter_throttle) + -(((float)sbus_ch[3] - 1500) / -(500.0 / throttle_v_max)) * low_value_filter_throttle;

    } 
    else 
    {
        roll_target = 0;
        pitch_target = 0;
        yaw_vel_target = 0;
        throttle_smoot = 800;
    }

    return sbus_status;
}