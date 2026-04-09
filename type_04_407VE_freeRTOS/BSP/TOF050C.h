#ifndef __TOF050C_H
#define __TOF050C_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include "app_build_config.h"

#define TOF_IIC                         hi2c2
#define TOF050C_I2C_ADDR_7BIT          APP_TOF_I2C_ADDR_7BIT
#define TOF050C_I2C_ADDR_8BIT          (TOF050C_I2C_ADDR_7BIT << 1)

typedef struct
{
  uint8_t device_ready;
  uint8_t init_ok;
  uint16_t model_id;
  uint8_t range_status;
  uint16_t last_distance_mm;
  uint32_t sample_count;
  uint32_t restart_count;
  uint8_t scan_found_count;
  uint8_t scan_first_addr;
  uint32_t scan_tick;
  int32_t last_error;
  uint32_t hal_i2c_error;
  uint32_t hal_i2c_state;
} tof050c_diag_t;

uint8_t TOF050C_Init(void);
uint8_t TOF050C_ReadDistanceMm(uint16_t *distance_mm, uint8_t *valid);
void TOF050C_GetDiag(tof050c_diag_t *out_diag);
void TOF050C_ScanI2cBus(uint8_t *found_count, uint8_t *first_addr, uint32_t tick_now);
void TOF050C_IncRestartCount(void);

#endif /* __TOF050C_H */
