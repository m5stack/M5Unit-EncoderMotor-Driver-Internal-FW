/**
 ******************************************************************************
 * File Name          : i2c_ex.h
 * Description        : I2C2 slave interrupt control, addressing
 *                      and response buffer interfaces.
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics.
 * All rights reserved.</center></h2>
 *
 * This software component is licensed by ST under BSD 3-Clause license,
 * the "License"; You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                        opensource.org/licenses/BSD-3-Clause
 *
 ******************************************************************************
 */
/* Define to prevent recursive inclusion -------------------------------------*/
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __i2c_ex_H
#define __i2c_ex_H
#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

#define I2C_TIMEOUT_MS         2000
#define I2C_RECEIVE_BUFFER_LEN 128

typedef enum {
    I2C_SLAVE_STATE_IDLE  = 0,
    I2C_SLAVE_STATE_READ  = 1,
    I2C_SLAVE_STATE_WRITE = 2,
    I2C_SLAVE_STATE_ERROR = 3
} i2c_slave_state_enum_t;

extern volatile uint8_t i2c_slave_state;
extern volatile uint32_t i2c_ex_timeout_start;
extern __IO uint8_t tx_buffer[I2C_RECEIVE_BUFFER_LEN];
extern __IO uint16_t ubReceiveIndex;

void i2c2_it_enable(void);
void i2c2_tx_rx_it_enable(void);
void i2c2_it_disable(void);
void i2c2_reset(void);
void i2c2_set_send_data(uint8_t *tx_ptr, uint16_t len);
void set_i2c_slave_address(uint8_t addr);
#ifdef __cplusplus
}
#endif
#endif /* __i2c_ex_H */

// #ifndef __i2c_ex_H
// #define __i2c_ex_H
// #ifdef __cplusplus
//   extern "C" {
// #endif
//
///* Includes ------------------------------------------------------------------*/
// #include "main.h"
//
// #define I2C_UPGRADE_BUFFER_LEN  1050
//
// extern volatile uint8_t Receive_Buffer[I2C_UPGRADE_BUFFER_LEN];
//
// extern void i2c1_set_send_data(uint8_t *tx_ptr, uint16_t len);
// extern void I2CAddReg(uint8_t reg, uint8_t* buff, uint8_t len, uint8_t bit);
// extern void I2CInit(void);
// extern uint8_t I2CGetTxState(void);
//
// #ifdef __cplusplus
// }
// #endif
// #endif /* __i2c_ex_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
