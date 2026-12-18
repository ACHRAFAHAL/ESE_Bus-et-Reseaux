/**
  ******************************************************************************
  * @file           : mpu9250.h
  * @brief          : Driver I2C HAL pour l'accelerometre du MPU9250
  ******************************************************************************
  */

#ifndef INC_MPU9250_H_
#define INC_MPU9250_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* Adresses I2C possibles (format 8 bits attendu par STM32 HAL) */
#define MPU9250_ADDR_AD0_LOW    (0x68U << 1)  /* AD0 = GND (0xD0) */
#define MPU9250_ADDR_AD0_HIGH   (0x69U << 1)  /* AD0 = VCC (0xD2) */

/* Registres MPU9250 utiles pour l'accelerometre */
#define MPU9250_REG_SMPLRT_DIV    0x19U
#define MPU9250_REG_CONFIG        0x1AU
#define MPU9250_REG_ACCEL_CONFIG  0x1CU
#define MPU9250_REG_ACCEL_CONFIG2 0x1DU
#define MPU9250_REG_ACCEL_XOUT_H  0x3BU  /* Debut des 6 octets (X_H..Z_L) */
#define MPU9250_REG_PWR_MGMT_1    0x6BU
#define MPU9250_REG_PWR_MGMT_2    0x6CU
#define MPU9250_REG_WHO_AM_I      0x75U

/* Valeur attendue de WHO_AM_I pour MPU9250 */
#define MPU9250_WHO_AM_I_VAL      0x71U

/* Pleine echelle accelerometre (ACCEL_CONFIG[4:3]) */
typedef enum
{
  MPU9250_ACCEL_FS_2G  = 0x00U,  /* +/- 2g  (16384 LSB/g) */
  MPU9250_ACCEL_FS_4G  = 0x08U,  /* +/- 4g  (8192 LSB/g)  */
  MPU9250_ACCEL_FS_8G  = 0x10U,  /* +/- 8g  (4096 LSB/g)  */
  MPU9250_ACCEL_FS_16G = 0x18U   /* +/- 16g (2048 LSB/g)  */
} MPU9250_AccelRange_t;

/* Donnees brutes signees 16 bits sur 3 axes */
typedef struct
{
  int16_t x;
  int16_t y;
  int16_t z;
} MPU9250_AccelRaw_t;

/* Acceleration convertie en milli-g (mg) sur 3 axes */
typedef struct
{
  int32_t x_mg;
  int32_t y_mg;
  int32_t z_mg;
} MPU9250_AccelMg_t;

/* Contexte du capteur */
typedef struct
{
  I2C_HandleTypeDef *hi2c;
  uint16_t dev_addr;
  uint8_t who_am_i;
  MPU9250_AccelRange_t range;
} MPU9250_Handle_t;

HAL_StatusTypeDef MPU9250_Init(MPU9250_Handle_t *dev,
                               I2C_HandleTypeDef *hi2c,
                               MPU9250_AccelRange_t range);

HAL_StatusTypeDef MPU9250_ReadAccelRaw(const MPU9250_Handle_t *dev,
                                       MPU9250_AccelRaw_t *raw);

void MPU9250_ConvertToMg(const MPU9250_Handle_t *dev,
                         const MPU9250_AccelRaw_t *raw,
                         MPU9250_AccelMg_t *mg);

#ifdef __cplusplus
}
#endif

#endif /* INC_MPU9250_H_ */
