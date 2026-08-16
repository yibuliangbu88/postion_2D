#ifndef PMW3901_H
#define PMW3901_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PMW3901_PRODUCT_ID_EXPECTED  0x49u

typedef struct
{
    uint8_t product_id;
    uint8_t revision_id;
    uint8_t motion;
    uint8_t delta_x_l;
    uint8_t delta_x_h;
    uint8_t delta_y_l;
    uint8_t delta_y_h;
    uint8_t squal;
    uint8_t raw_data_sum;
    uint8_t maximum_raw_data;
    uint8_t minimum_raw_data;
    uint8_t shutter_lower;
    uint8_t shutter_upper;
    uint8_t observation;
    uint8_t raw_data_grab;
    uint8_t raw_data_grab_status;
    uint8_t inverse_product_id;
} PMW3901_RegisterSnapshot;

typedef struct
{
    uint8_t (*spi_transfer)(uint8_t data);
    void (*cs_low)(void);
    void (*cs_high)(void);
    void (*delay_us)(uint32_t us);
    void (*delay_ms)(uint32_t ms);
} PMW3901_Port;

typedef struct
{
    int16_t delta_x;
    int16_t delta_y;
    uint8_t motion;
    uint8_t observation;
    PMW3901_RegisterSnapshot reg;
} PMW3901_Motion;

typedef struct
{
    PMW3901_Port port;
} PMW3901_Handle;

void PMW3901_InitHandle(PMW3901_Handle *dev, const PMW3901_Port *port);
uint8_t PMW3901_ReadRegister(PMW3901_Handle *dev, uint8_t reg);
void PMW3901_WriteRegister(PMW3901_Handle *dev, uint8_t reg, uint8_t val);
void PMW3901_SelectBank(PMW3901_Handle *dev, uint8_t bank);
int PMW3901_ReadRegisterSnapshot(PMW3901_Handle *dev, PMW3901_Motion *motion);
uint8_t PMW3901_ReadProductId(PMW3901_Handle *dev);
int PMW3901_Init(PMW3901_Handle *dev);
int PMW3901_ReadMotion(PMW3901_Handle *dev, PMW3901_Motion *motion);

#ifdef __cplusplus
}
#endif

#endif
