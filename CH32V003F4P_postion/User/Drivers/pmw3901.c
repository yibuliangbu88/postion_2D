#include "pmw3901.h"

#define REG_PRODUCT_ID    0x00u
#define REG_MOTION        0x02u
#define REG_DELTA_X_L     0x03u
#define REG_DELTA_X_H     0x04u
#define REG_DELTA_Y_L     0x05u
#define REG_DELTA_Y_H     0x06u
#define REG_SQUAL         0x07u
#define REG_RAW_DATA_SUM  0x08u
#define REG_MAX_RAW_DATA  0x09u
#define REG_MIN_RAW_DATA  0x0Au
#define REG_SHUTTER_LOWER 0x0Bu
#define REG_SHUTTER_UPPER 0x0Cu
#define REG_OBSERVATION   0x15u
#define REG_POWER_UP_RST  0x3Au
#define REG_RAW_DATA_GRAB 0x58u
#define REG_RAW_GRAB_STAT 0x59u
#define REG_INV_PROD_ID   0x5Fu

typedef struct
{
    uint8_t reg;
    uint8_t val;
} PMW3901_RegVal;

static const PMW3901_RegVal init_table[] =
{
    {0x7F, 0x00}, {0x61, 0xAD}, {0x7F, 0x03}, {0x40, 0x00}, {0x7F, 0x05},
    {0x41, 0xB3}, {0x43, 0xF1}, {0x45, 0x14}, {0x5B, 0x32}, {0x5F, 0x34},
    {0x7B, 0x08}, {0x7F, 0x06}, {0x44, 0x1B}, {0x40, 0xBF}, {0x4E, 0x3F},
    {0x7F, 0x08}, {0x65, 0x20}, {0x6A, 0x18},
    {0x7F, 0x09}, {0x4F, 0xAF}, {0x5F, 0x40}, {0x48, 0x80}, {0x49, 0x80},
    {0x57, 0x77}, {0x60, 0x78}, {0x61, 0x78}, {0x62, 0x08}, {0x63, 0x50},
    {0x7F, 0x0A}, {0x45, 0x60}, {0x7F, 0x00}, {0x4D, 0x11}, {0x55, 0x80},
    {0x74, 0x1F}, {0x75, 0x1F}, {0x4A, 0x78}, {0x4B, 0x78}, {0x44, 0x08},
    {0x45, 0x50}, {0x64, 0xFF}, {0x65, 0x1F}, {0x7F, 0x14}, {0x65, 0x67},
    {0x66, 0x08}, {0x63, 0x78}, {0x7F, 0x15}, {0x48, 0x58}, {0x7F, 0x07},
    {0x41, 0x0D}, {0x43, 0x14}, {0x4B, 0x0E}, {0x45, 0x0F}, {0x44, 0x42},
    {0x4C, 0x80}, {0x7F, 0x10}, {0x5B, 0x02}, {0x7F, 0x07}, {0x40, 0x41},
    {0x70, 0x00}, {0x32, 0x44}, {0x7F, 0x07}, {0x40, 0x40}, {0x7F, 0x06},
    {0x62, 0xF0}, {0x63, 0x00}, {0x7F, 0x0D}, {0x48, 0xC0}, {0x6F, 0xD5},
    {0x7F, 0x00}, {0x5B, 0xA0}, {0x4E, 0xA8}, {0x5A, 0x50}, {0x40, 0x80}
};

static uint8_t read_reg(PMW3901_Handle *dev, uint8_t reg)
{
    uint8_t val;

    dev->port.cs_low();
    dev->port.delay_us(1);
    dev->port.spi_transfer((uint8_t)(reg & 0x7Fu));
    dev->port.delay_us(35);
    val = dev->port.spi_transfer(0);
    dev->port.delay_us(1);
    dev->port.cs_high();
    dev->port.delay_us(20);

    return val;
}

static void write_reg(PMW3901_Handle *dev, uint8_t reg, uint8_t val)
{
    dev->port.cs_low();
    dev->port.delay_us(1);
    dev->port.spi_transfer((uint8_t)(reg | 0x80u));
    dev->port.spi_transfer(val);
    dev->port.delay_us(20);
    dev->port.cs_high();
    dev->port.delay_us(20);
}

void PMW3901_InitHandle(PMW3901_Handle *dev, const PMW3901_Port *port)
{
    if((dev == 0) || (port == 0))
    {
        return;
    }

    dev->port = *port;
    dev->port.cs_high();
}

uint8_t PMW3901_ReadProductId(PMW3901_Handle *dev)
{
    return read_reg(dev, REG_PRODUCT_ID);
}

uint8_t PMW3901_ReadRegister(PMW3901_Handle *dev, uint8_t reg)
{
    return read_reg(dev, reg);
}

void PMW3901_WriteRegister(PMW3901_Handle *dev, uint8_t reg, uint8_t val)
{
    write_reg(dev, reg, val);
}

void PMW3901_SelectBank(PMW3901_Handle *dev, uint8_t bank)
{
    write_reg(dev, 0x7Fu, bank);
}

int PMW3901_ReadRegisterSnapshot(PMW3901_Handle *dev, PMW3901_Motion *motion)
{
    if((dev == 0) || (motion == 0))
    {
        return -1;
    }

    PMW3901_SelectBank(dev, 0x00u);
    motion->reg.product_id = read_reg(dev, REG_PRODUCT_ID);
    motion->reg.revision_id = read_reg(dev, 0x01u);
    motion->reg.motion = read_reg(dev, REG_MOTION);
    motion->reg.delta_x_l = read_reg(dev, REG_DELTA_X_L);
    motion->reg.delta_x_h = read_reg(dev, REG_DELTA_X_H);
    motion->reg.delta_y_l = read_reg(dev, REG_DELTA_Y_L);
    motion->reg.delta_y_h = read_reg(dev, REG_DELTA_Y_H);
    motion->reg.squal = read_reg(dev, REG_SQUAL);
    motion->reg.raw_data_sum = read_reg(dev, REG_RAW_DATA_SUM);
    motion->reg.maximum_raw_data = read_reg(dev, REG_MAX_RAW_DATA);
    motion->reg.minimum_raw_data = read_reg(dev, REG_MIN_RAW_DATA);
    motion->reg.shutter_lower = read_reg(dev, REG_SHUTTER_LOWER);
    motion->reg.shutter_upper = read_reg(dev, REG_SHUTTER_UPPER);
    motion->reg.observation = read_reg(dev, REG_OBSERVATION);
    motion->reg.raw_data_grab = read_reg(dev, REG_RAW_DATA_GRAB);
    motion->reg.raw_data_grab_status = read_reg(dev, REG_RAW_GRAB_STAT);
    motion->reg.inverse_product_id = read_reg(dev, REG_INV_PROD_ID);

    return 0;
}

int PMW3901_Init(PMW3901_Handle *dev)
{
    uint16_t i;
    uint8_t id;
    uint8_t inverse_id;

    if(dev == 0)
    {
        return -1;
    }

    dev->port.cs_high();
    dev->port.delay_ms(1);
    dev->port.cs_low();
    dev->port.delay_ms(1);
    dev->port.cs_high();
    dev->port.delay_ms(40);

    write_reg(dev, REG_POWER_UP_RST, 0x5A);
    dev->port.delay_ms(5);

    (void)read_reg(dev, REG_MOTION);
    (void)read_reg(dev, REG_DELTA_X_L);
    (void)read_reg(dev, REG_DELTA_X_H);
    (void)read_reg(dev, REG_DELTA_Y_L);
    (void)read_reg(dev, REG_DELTA_Y_H);
    dev->port.delay_ms(1);

    id = PMW3901_ReadProductId(dev);
    inverse_id = read_reg(dev, REG_INV_PROD_ID);
    if((id != PMW3901_PRODUCT_ID_EXPECTED) || (inverse_id != 0xB6u))
    {
        return -2;
    }

    for(i = 0; i < (uint16_t)(sizeof(init_table) / sizeof(init_table[0])); i++)
    {
        write_reg(dev, init_table[i].reg, init_table[i].val);
        if((init_table[i].reg == 0x70u) && (init_table[i].val == 0x00u))
        {
            dev->port.delay_ms(100);
        }
    }

    return 0;
}

int PMW3901_ReadMotion(PMW3901_Handle *dev, PMW3901_Motion *motion)
{
    uint8_t xl;
    uint8_t xh;
    uint8_t yl;
    uint8_t yh;

    if((dev == 0) || (motion == 0))
    {
        return -1;
    }

    PMW3901_SelectBank(dev, 0x00u);
    motion->motion = read_reg(dev, REG_MOTION);
    xl = read_reg(dev, REG_DELTA_X_L);
    xh = read_reg(dev, REG_DELTA_X_H);
    yl = read_reg(dev, REG_DELTA_Y_L);
    yh = read_reg(dev, REG_DELTA_Y_H);
    motion->observation = read_reg(dev, REG_OBSERVATION);
    motion->reg.product_id = read_reg(dev, REG_PRODUCT_ID);
    motion->reg.revision_id = read_reg(dev, 0x01u);
    motion->reg.squal = read_reg(dev, REG_SQUAL);
    motion->reg.raw_data_sum = read_reg(dev, REG_RAW_DATA_SUM);
    motion->reg.maximum_raw_data = read_reg(dev, REG_MAX_RAW_DATA);
    motion->reg.minimum_raw_data = read_reg(dev, REG_MIN_RAW_DATA);

    motion->delta_x = (int16_t)((uint16_t)xl | ((uint16_t)xh << 8));
    motion->delta_y = (int16_t)((uint16_t)yl | ((uint16_t)yh << 8));

    motion->reg.motion = motion->motion;
    motion->reg.delta_x_l = xl;
    motion->reg.delta_x_h = xh;
    motion->reg.delta_y_l = yl;
    motion->reg.delta_y_h = yh;
    motion->reg.observation = motion->observation;

    return 0;
}
