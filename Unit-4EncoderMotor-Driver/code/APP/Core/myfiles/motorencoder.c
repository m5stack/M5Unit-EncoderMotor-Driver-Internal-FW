#include "../myfiles/motorencoder.h"
#include "tim.h"
#include "sys_utils.h"

volatile encoder_raw_t encoder_raw[4] = {0};

int32_t GetEncoderPos(uint8_t port)
{
    int32_t pos;
    switch (port) {
        case ENC_M1: {
            pos = encoder_raw[0].encoder_raw.value;
            break;
        }
        case ENC_M2: {
            pos = encoder_raw[1].encoder_raw.value;
            break;
        }
        case ENC_M3: {
            pos = encoder_raw[2].encoder_raw.value;
            break;
        }
        case ENC_M4: {
            pos = encoder_raw[3].encoder_raw.value;
            break;
        }
    }
    return pos;
}

void SetEncoderPos(uint8_t port, int32_t pos)
{
    switch (port) {
        case ENC_M1: {
            encoder_raw[0].encoder_raw.value = pos;
            break;
        }
        case ENC_M2: {
            encoder_raw[1].encoder_raw.value = pos;
            break;
        }
        case ENC_M3: {
            encoder_raw[2].encoder_raw.value = pos;
            break;
        }
        case ENC_M4: {
            encoder_raw[3].encoder_raw.value = pos;
            break;
        }
    }
}
void ResetEncoderPos(uint8_t port)
{
    switch (port) {
        case ENC_M1: {
            encoder_raw[0].encoder_raw.value = 0;
            break;
        }
        case ENC_M2: {
            encoder_raw[1].encoder_raw.value = 0;
            break;
        }
        case ENC_M3: {
            encoder_raw[2].encoder_raw.value = 0;
            break;
        }
        case ENC_M4: {
            encoder_raw[3].encoder_raw.value = 0;
            break;
        }
    }
}

void InitMotorEncoder(void)
{
    ResetEncoderPos(ENC_M1);
    ResetEncoderPos(ENC_M2);
    ResetEncoderPos(ENC_M3);
    ResetEncoderPos(ENC_M4);
}

void InterruptMotorEncoder(void)
{
    volatile uint32_t gpioa_buf = GPIOA->IDR;
    volatile uint32_t gpiob_buf = GPIOB->IDR;

    if (!motor_data.encoder_ab_mode) {
        // M1: interrupt on PA6 (A), sample PA7 (B) for direction.
        if (__HAL_GPIO_EXTI_GET_IT(MCU_ENC_M1A_Pin) != RESET) {
            if ((gpioa_buf & MCU_ENC_M1B_Pin) ^ ((gpioa_buf & MCU_ENC_M1A_Pin) << 1)) {
                encoder_raw[0].encoder_raw.value += 1;
            } else {
                encoder_raw[0].encoder_raw.value -= 1;
            }
            __HAL_GPIO_EXTI_CLEAR_IT(MCU_ENC_M1A_Pin);
        }

        // M2: interrupt on PA4 (A), sample PA5 (B) for direction.
        if (__HAL_GPIO_EXTI_GET_IT(MCU_ENC_M2A_Pin) != RESET) {
            if ((gpioa_buf & MCU_ENC_M2B_Pin) ^ ((gpioa_buf & MCU_ENC_M2A_Pin) << 1)) {
                encoder_raw[1].encoder_raw.value += 1;
            } else {
                encoder_raw[1].encoder_raw.value -= 1;
            }
            __HAL_GPIO_EXTI_CLEAR_IT(MCU_ENC_M2A_Pin);
        }

        // M3: interrupt on PB7 (A), sample PB6 (B) for direction.
        if (__HAL_GPIO_EXTI_GET_IT(MCU_ENC_M3A_Pin) != RESET) {
            if ((gpiob_buf & MCU_ENC_M3B_Pin) ^ ((gpiob_buf & MCU_ENC_M3A_Pin) >> 1)) {
                encoder_raw[2].encoder_raw.value += 1;
            } else {
                encoder_raw[2].encoder_raw.value -= 1;
            }
            __HAL_GPIO_EXTI_CLEAR_IT(MCU_ENC_M3A_Pin);
        }

        // M4: interrupt on PB9 (A), sample PB8 (B) for direction.
        if (__HAL_GPIO_EXTI_GET_IT(MCU_ENC_M4A_Pin) != RESET) {
            if ((gpiob_buf & MCU_ENC_M4B_Pin) ^ ((gpiob_buf & MCU_ENC_M4A_Pin) >> 1)) {
                encoder_raw[3].encoder_raw.value += 1;
            } else {
                encoder_raw[3].encoder_raw.value -= 1;
            }
            __HAL_GPIO_EXTI_CLEAR_IT(MCU_ENC_M4A_Pin);
        }
    } else {
        // Alternative mode - interrupt on B pins
        // M1: interrupt on PA7 (B), sample PA6 (A) for direction.
        if (__HAL_GPIO_EXTI_GET_IT(MCU_ENC_M1B_Pin) != RESET) {
            if (((gpioa_buf & MCU_ENC_M1A_Pin) << 1) ^ (gpioa_buf & MCU_ENC_M1B_Pin)) {
                encoder_raw[0].encoder_raw.value += 1;
            } else {
                encoder_raw[0].encoder_raw.value -= 1;
            }
            __HAL_GPIO_EXTI_CLEAR_IT(MCU_ENC_M1B_Pin);
        }

        // M2: interrupt on PA5 (B), sample PA4 (A) for direction.
        if (__HAL_GPIO_EXTI_GET_IT(MCU_ENC_M2B_Pin) != RESET) {
            if (((gpioa_buf & MCU_ENC_M2A_Pin) << 1) ^ (gpioa_buf & MCU_ENC_M2B_Pin)) {
                encoder_raw[1].encoder_raw.value += 1;
            } else {
                encoder_raw[1].encoder_raw.value -= 1;
            }
            __HAL_GPIO_EXTI_CLEAR_IT(MCU_ENC_M2B_Pin);
        }

        // M3: interrupt on PB6 (B), sample PB7 (A) for direction.
        if (__HAL_GPIO_EXTI_GET_IT(MCU_ENC_M3B_Pin) != RESET) {
            if (((gpiob_buf & MCU_ENC_M3A_Pin) >> 1) ^ (gpiob_buf & MCU_ENC_M3B_Pin)) {
                encoder_raw[2].encoder_raw.value += 1;
            } else {
                encoder_raw[2].encoder_raw.value -= 1;
            }
            __HAL_GPIO_EXTI_CLEAR_IT(MCU_ENC_M3B_Pin);
        }

        // M4: interrupt on PB8 (B), sample PB9 (A) for direction.
        if (__HAL_GPIO_EXTI_GET_IT(MCU_ENC_M4B_Pin) != RESET) {
            if (((gpiob_buf & MCU_ENC_M4A_Pin) >> 1) ^ (gpiob_buf & MCU_ENC_M4B_Pin)) {
                encoder_raw[3].encoder_raw.value += 1;
            } else {
                encoder_raw[3].encoder_raw.value -= 1;
            }
            __HAL_GPIO_EXTI_CLEAR_IT(MCU_ENC_M4B_Pin);
        }
    }
}
