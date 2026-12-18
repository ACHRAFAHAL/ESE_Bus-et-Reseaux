/**
  ******************************************************************************
  * @file           : mpu9250.c
  * @brief          : Driver I2C HAL pour l'accelerometre du MPU9250
  ******************************************************************************
  */

#include "mpu9250.h"

#define MPU9250_I2C_TIMEOUT_MS  100U
#define MPU9250_INIT_RETRIES    5U

/**
  * @brief  Ecrit un octet dans un registre du MPU9250 via I2C.
  */
static HAL_StatusTypeDef mpu9250_write_reg(const MPU9250_Handle_t *dev,
                                           uint8_t reg,
                                           uint8_t value)
{
  uint8_t tx[2] = {reg, value};
  return HAL_I2C_Master_Transmit(dev->hi2c, dev->dev_addr, tx, 2U, MPU9250_I2C_TIMEOUT_MS);
}

/**
  * @brief  Lit un ou plusieurs registres consecutifs du MPU9250 via I2C.
  */
static HAL_StatusTypeDef mpu9250_read_regs(const MPU9250_Handle_t *dev,
                                           uint8_t start_reg,
                                           uint8_t *buf,
                                           uint16_t len)
{
  HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(dev->hi2c,
                                                     dev->dev_addr,
                                                     &start_reg,
                                                     1U,
                                                     MPU9250_I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    return status;
  }

  return HAL_I2C_Master_Receive(dev->hi2c,
                                dev->dev_addr,
                                buf,
                                len,
                                MPU9250_I2C_TIMEOUT_MS);
}

/**
  * @brief  Retourne la sensibilite en LSB/g pour la pleine echelle configuree.
  */
static int32_t mpu9250_accel_sensitivity(MPU9250_AccelRange_t range)
{
  switch (range)
  {
    case MPU9250_ACCEL_FS_4G:
      return 8192;
    case MPU9250_ACCEL_FS_8G:
      return 4096;
    case MPU9250_ACCEL_FS_16G:
      return 2048;
    case MPU9250_ACCEL_FS_2G:
    default:
      return 16384;
  }
}

/**
  * @brief  Detecte, identifie et configure l'accelerometre du MPU9250.
  * @note   Teste les 2 adresses I2C possibles (AD0=0 -> 0x68, AD0=1 -> 0x69).
  * @param  dev   : pointeur vers le handle MPU9250
  * @param  hi2c  : handle I2C HAL (ex: &hi2c1)
  * @param  range : pleine echelle desiree (+/-2g, +/-4g, +/-8g, +/-16g)
  * @retval HAL_OK si le capteur repond et est configure correctement
  */
HAL_StatusTypeDef MPU9250_Init(MPU9250_Handle_t *dev,
                               I2C_HandleTypeDef *hi2c,
                               MPU9250_AccelRange_t range)
{
  const uint16_t candidate_addrs[2] = {MPU9250_ADDR_AD0_LOW, MPU9250_ADDR_AD0_HIGH};

  if (dev == NULL || hi2c == NULL)
  {
    return HAL_ERROR;
  }

  dev->hi2c = hi2c;
  dev->dev_addr = 0U;
  dev->who_am_i = 0U;
  dev->range = range;

  /* 1. Detection de l'adresse I2C et lecture du registre WHO_AM_I (0x75) */
  for (uint8_t attempt = 0U; attempt < MPU9250_INIT_RETRIES; attempt++)
  {
    for (uint8_t i = 0U; i < 2U; i++)
    {
      uint8_t id = 0U;
      dev->dev_addr = candidate_addrs[i];
      if (mpu9250_read_regs(dev, MPU9250_REG_WHO_AM_I, &id, 1U) == HAL_OK)
      {
        dev->who_am_i = id;
        break;
      }
    }
    if (dev->who_am_i != 0U)
    {
      break;
    }
    HAL_Delay(20U);
  }

  if (dev->who_am_i != MPU9250_WHO_AM_I_VAL)
  {
    return HAL_ERROR;
  }

  /* 2. Sortie du mode veille et selection de l'horloge PLL (PWR_MGMT_1 = 0x01) */
  if (mpu9250_write_reg(dev, MPU9250_REG_PWR_MGMT_1, 0x01U) != HAL_OK)
  {
    return HAL_ERROR;
  }
  HAL_Delay(10U);

  /* Activation des 3 axes accelerometre et gyroscope (PWR_MGMT_2 = 0x00) */
  if (mpu9250_write_reg(dev, MPU9250_REG_PWR_MGMT_2, 0x00U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 3. Configuration de la pleine echelle et du filtre passe-bas (~44.8 Hz) */
  if (mpu9250_write_reg(dev, MPU9250_REG_ACCEL_CONFIG, (uint8_t)range) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (mpu9250_write_reg(dev, MPU9250_REG_ACCEL_CONFIG2, 0x03U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* Verification par relecture de ACCEL_CONFIG */
  uint8_t cfg_read = 0U;
  if (mpu9250_read_regs(dev, MPU9250_REG_ACCEL_CONFIG, &cfg_read, 1U) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if ((cfg_read & 0x18U) != (uint8_t)range)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

/**
  * @brief  Lit les 6 octets d'acceleration brute (0x3B -> 0x40) en rafale.
  * @param  dev : pointeur vers le handle MPU9250 initialise
  * @param  raw : structure recevant les valeurs signees 16 bits X, Y, Z
  * @retval Statut HAL de la transaction I2C
  */
HAL_StatusTypeDef MPU9250_ReadAccelRaw(const MPU9250_Handle_t *dev,
                                       MPU9250_AccelRaw_t *raw)
{
  uint8_t buf[6] = {0};
  HAL_StatusTypeDef status;

  if (dev == NULL || raw == NULL || dev->dev_addr == 0U)
  {
    return HAL_ERROR;
  }

  status = mpu9250_read_regs(dev, MPU9250_REG_ACCEL_XOUT_H, buf, 6U);
  if (status != HAL_OK)
  {
    return status;
  }

  raw->x = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
  raw->y = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
  raw->z = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);

  return HAL_OK;
}

/**
  * @brief  Convertit les valeurs brutes de l'accelerometre en milli-g (mg).
  */
void MPU9250_ConvertToMg(const MPU9250_Handle_t *dev,
                         const MPU9250_AccelRaw_t *raw,
                         MPU9250_AccelMg_t *mg)
{
  int32_t lsb_per_g = mpu9250_accel_sensitivity(dev->range);

  mg->x_mg = ((int32_t)raw->x * 1000) / lsb_per_g;
  mg->y_mg = ((int32_t)raw->y * 1000) / lsb_per_g;
  mg->z_mg = ((int32_t)raw->z * 1000) / lsb_per_g;
}
