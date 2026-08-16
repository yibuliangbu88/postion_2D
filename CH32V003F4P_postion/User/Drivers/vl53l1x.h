#ifndef VL53L1X_H
#define VL53L1X_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VL53L1X_DEFAULT_ADDR_7B  0x29u

typedef struct
{
    int (*write_reg16)(uint8_t addr_7b, uint16_t reg, const uint8_t *data, uint16_t len);
    int (*read_reg16)(uint8_t addr_7b, uint16_t reg, uint8_t *data, uint16_t len);
    void (*delay_ms)(uint32_t ms);
} VL53L1X_Port;

typedef struct
{
    int init_ret;
    int soft_reset_ret;
    int model_id_ret;
    int calibration_ret;
    int start_ret;
    int data_ready_ret;
    int get_distance_ret;
    int clear_interrupt_ret;
    uint16_t model_id;
    uint8_t model_id_high;
    uint8_t model_id_low;
    uint8_t sysrange_start;
    uint8_t sequence_config;
    uint8_t interrupt_config;
    uint8_t range_status;
    uint16_t distance_mm;
    float filtered_distance_mm;
    uint8_t ok;
    uint8_t gpio_status;
    uint8_t ready;
    uint8_t result_raw[17];
    uint32_t poll_count;
    uint32_t ready_count;
    uint32_t distance_update_count;
} VL53L1X_Debug;

typedef struct
{
    VL53L1X_Port port;
    uint8_t addr_7b;
    uint8_t stop_variable;
    uint16_t polls_since_start;
    VL53L1X_Debug debug;
} VL53L1X_Handle;

void VL53L1X_InitHandle(VL53L1X_Handle *dev, const VL53L1X_Port *port, uint8_t addr_7b);
int VL53L1X_ReadModelId(VL53L1X_Handle *dev, uint16_t *model_id);
int VL53L1X_Init(VL53L1X_Handle *dev);
int VL53L1X_SoftReset(VL53L1X_Handle *dev);
int VL53L1X_StartRanging(VL53L1X_Handle *dev);
int VL53L1X_DataReady(VL53L1X_Handle *dev, uint8_t *ready);
int VL53L1X_GetDistanceMm(VL53L1X_Handle *dev, uint16_t *distance_mm);
int VL53L1X_ClearInterrupt(VL53L1X_Handle *dev);

#ifdef __cplusplus
}
#endif

#endif
