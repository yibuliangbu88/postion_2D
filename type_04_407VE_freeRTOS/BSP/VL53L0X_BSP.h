#ifndef __VL53L0X_BSP_H
#define __VL53L0X_BSP_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include "app_build_config.h"

#define VL53L0X_BSP_I2C_HANDLE                         hi2c2
#define VL53L0X_BSP_I2C_ADDR_7BIT          APP_TOF_I2C_ADDR_7BIT
#define VL53L0X_BSP_I2C_ADDR_8BIT          (VL53L0X_BSP_I2C_ADDR_7BIT << 1)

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
  uint8_t last_ready_addr_8bit;
  uint32_t ready_ack_count;
  uint8_t last_rx_addr_8bit;
  uint8_t last_rx_reg;
  uint16_t last_rx_req_len;
  uint8_t last_rx_capture_len;
  uint8_t last_rx_status;
  uint32_t last_rx_hal_status;
  uint8_t scl_level;
  uint8_t sda_level;
  uint8_t model_probe_count;
  uint8_t model_probe_data[8];
  uint8_t model_probe_status[8];
  uint32_t model_probe_hal_status[8];
  uint8_t last_rx_data[16];
} vl53l0x_bsp_diag_t;

uint8_t VL53L0X_BSP_Init(void);
uint8_t VL53L0X_BSP_ReadDistanceMm(uint16_t *distance_mm, uint8_t *valid);
void VL53L0X_BSP_GetDiag(vl53l0x_bsp_diag_t *out_diag);
void VL53L0X_BSP_ScanI2cBus(uint8_t *found_count, uint8_t *first_addr, uint32_t tick_now);
void VL53L0X_BSP_IncRestartCount(void);

#endif /* __VL53L0X_BSP_H */

