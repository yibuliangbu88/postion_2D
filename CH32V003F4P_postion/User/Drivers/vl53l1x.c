#include "vl53l1x.h"

/*
 * The public API name is retained for application compatibility.
 * The implementation below is for the VL53L0X module.
 */
#define VL53L0X_REG_SYSRANGE_START             0x00u
#define VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG     0x01u
#define VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG    0x0Au
#define VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR     0x0Bu
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS    0x13u
#define VL53L0X_REG_RESULT_RANGE_STATUS        0x14u
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID    0xC0u
#define VL53L0X_REG_IDENTIFICATION_MODULE      0xC1u
#define VL53L0X_REG_STOP_VARIABLE              0x91u
#define VL53L0X_REG_MSRC_CONFIG_CONTROL        0x60u
#define VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH    0x84u
#define VL53L0X_REG_SIGNAL_RATE_LIMIT_HIGH     0x44u
#define VL53L0X_REG_SIGNAL_RATE_LIMIT_LOW      0x45u

#define VL53L0X_MODEL_ID_EXPECTED              0xEEu
#define VL53L0X_MODULE_ID_EXPECTED             0xAAu

static int write_u8(VL53L1X_Handle *dev, uint16_t reg, uint8_t value)
{
    return dev->port.write_reg16(dev->addr_7b, reg, &value, 1);
}

static int read_u8(VL53L1X_Handle *dev, uint16_t reg, uint8_t *value)
{
    return dev->port.read_reg16(dev->addr_7b, reg, value, 1);
}

static int read_bytes(VL53L1X_Handle *dev, uint16_t reg, uint8_t *data, uint16_t len)
{
    return dev->port.read_reg16(dev->addr_7b, reg, data, len);
}

static int vl53l0x_data_init(VL53L1X_Handle *dev)
{
    int ret;

    /* Read the private stop variable using the standard page sequence. */
    ret = write_u8(dev, 0x88u, 0x00u);
    if(ret != 0) return ret;
    ret = write_u8(dev, 0x80u, 0x01u);
    if(ret != 0) return ret;
    ret = write_u8(dev, 0xFFu, 0x01u);
    if(ret != 0) return ret;
    ret = write_u8(dev, 0x00u, 0x00u);
    if(ret != 0) return ret;
    ret = read_u8(dev, VL53L0X_REG_STOP_VARIABLE, &dev->stop_variable);
    if(ret != 0) return ret;
    ret = write_u8(dev, 0x00u, 0x01u);
    if(ret != 0) return ret;
    ret = write_u8(dev, 0xFFu, 0x00u);
    if(ret != 0) return ret;
    return write_u8(dev, 0x80u, 0x00u);
}

static int vl53l0x_static_init(VL53L1X_Handle *dev)
{
    uint8_t value;
    int ret;

    /*
     * Minimal baseline: keep factory tuning, only configure public ranging
     * controls. This is the last known stable state for this module.
     */
    ret = read_u8(dev, VL53L0X_REG_MSRC_CONFIG_CONTROL, &value);
    if(ret != 0) return ret;
    ret = write_u8(dev, VL53L0X_REG_MSRC_CONFIG_CONTROL, (uint8_t)(value | 0x12u));
    if(ret != 0) return ret;

    ret = write_u8(dev, VL53L0X_REG_SIGNAL_RATE_LIMIT_HIGH, 0x00u);
    if(ret != 0) return ret;
    ret = write_u8(dev, VL53L0X_REG_SIGNAL_RATE_LIMIT_LOW, 0x20u);
    if(ret != 0) return ret;

    ret = write_u8(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0xE8u);
    if(ret != 0) return ret;
    ret = write_u8(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG, 0x04u);
    if(ret != 0) return ret;

    ret = read_u8(dev, VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH, &value);
    if(ret != 0) return ret;
    ret = write_u8(dev, VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH,
                  (uint8_t)(value & (uint8_t)~0x10u));
    if(ret != 0) return ret;

    return write_u8(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01u);
}

void VL53L1X_InitHandle(VL53L1X_Handle *dev, const VL53L1X_Port *port, uint8_t addr_7b)
{
    if((dev == 0) || (port == 0))
    {
        return;
    }

    dev->port = *port;
    dev->addr_7b = addr_7b;
    dev->stop_variable = 0;
    dev->polls_since_start = 0;
    dev->debug.init_ret = 0;
    dev->debug.soft_reset_ret = 0;
    dev->debug.model_id_ret = 0;
    dev->debug.calibration_ret = 0;
    dev->debug.start_ret = 0;
    dev->debug.data_ready_ret = 0;
    dev->debug.get_distance_ret = 0;
    dev->debug.clear_interrupt_ret = 0;
    dev->debug.model_id = 0;
    dev->debug.model_id_high = 0;
    dev->debug.model_id_low = 0;
    dev->debug.sysrange_start = 0;
    dev->debug.sequence_config = 0;
    dev->debug.interrupt_config = 0;
    dev->debug.range_status = 0;
    dev->debug.distance_mm = 0;
    dev->debug.filtered_distance_mm = 0.0f;
    dev->debug.ok = 0;
    dev->debug.gpio_status = 0;
    dev->debug.ready = 0;
    dev->debug.poll_count = 0;
    dev->debug.ready_count = 0;
    dev->debug.distance_update_count = 0;
}

int VL53L1X_ReadModelId(VL53L1X_Handle *dev, uint16_t *model_id)
{
    uint8_t id[2];
    int ret;

    if((dev == 0) || (model_id == 0))
    {
        return -1;
    }

    ret = read_bytes(dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, id, 2);
    dev->debug.model_id_ret = ret;
    if(ret != 0)
    {
        return ret;
    }

    dev->debug.model_id_high = id[0];
    dev->debug.model_id_low = id[1];
    *model_id = (uint16_t)(((uint16_t)id[0] << 8) | id[1]);
    dev->debug.model_id = *model_id;
    return 0;
}

int VL53L1X_Init(VL53L1X_Handle *dev)
{
    uint16_t model_id;
    int ret;

    if(dev == 0)
    {
        return -1;
    }

    /* Return to the default register page after an MCU-only reset. */
    ret = write_u8(dev, 0xFFu, 0x00u);
    if(ret != 0) goto fail;
    ret = write_u8(dev, 0x80u, 0x00u);
    if(ret != 0) goto fail;
    dev->port.delay_ms(10);

    ret = VL53L1X_ReadModelId(dev, &model_id);
    if(ret != 0) goto fail;
    if(((uint8_t)(model_id >> 8) != VL53L0X_MODEL_ID_EXPECTED) ||
       ((uint8_t)model_id != VL53L0X_MODULE_ID_EXPECTED))
    {
        ret = -2;
        goto fail;
    }

    ret = vl53l0x_data_init(dev);
    if(ret != 0) goto fail;
    ret = vl53l0x_static_init(dev);
    if(ret != 0) goto fail;

    (void)read_u8(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG,
                  &dev->debug.sequence_config);
    (void)read_u8(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG,
                  &dev->debug.interrupt_config);
    dev->debug.calibration_ret = 0;
    dev->debug.init_ret = 0;
    dev->debug.ok = 1;
    return 0;

fail:
    dev->debug.init_ret = ret;
    dev->debug.ok = 0;
    return ret;
}

int VL53L1X_SoftReset(VL53L1X_Handle *dev)
{
    if(dev == 0)
    {
        return -1;
    }

    dev->debug.soft_reset_ret = 0;
    dev->port.delay_ms(10);
    return 0;
}

int VL53L1X_StartRanging(VL53L1X_Handle *dev)
{
    int ret;

    if(dev == 0)
    {
        return -1;
    }

    ret = write_u8(dev, 0x80u, 0x01u);
    if(ret != 0) goto fail;
    ret = write_u8(dev, 0xFFu, 0x01u);
    if(ret != 0) goto fail;
    ret = write_u8(dev, 0x00u, 0x00u);
    if(ret != 0) goto fail;
    ret = write_u8(dev, VL53L0X_REG_STOP_VARIABLE, dev->stop_variable);
    if(ret != 0) goto fail;
    ret = write_u8(dev, 0x00u, 0x01u);
    if(ret != 0) goto fail;
    ret = write_u8(dev, 0xFFu, 0x00u);
    if(ret != 0) goto fail;
    ret = write_u8(dev, 0x80u, 0x00u);
    if(ret != 0) goto fail;

    ret = write_u8(dev, VL53L0X_REG_SYSRANGE_START, 0x01u);
    dev->polls_since_start = 0;
    (void)read_u8(dev, VL53L0X_REG_SYSRANGE_START,
                  &dev->debug.sysrange_start);

fail:
    dev->debug.start_ret = ret;
    return ret;
}

int VL53L1X_DataReady(VL53L1X_Handle *dev, uint8_t *ready)
{
    uint8_t status;
    int ret;

    if((dev == 0) || (ready == 0))
    {
        return -1;
    }

    dev->debug.poll_count++;
    if(dev->polls_since_start < 0xFFFFu)
    {
        dev->polls_since_start++;
    }

    ret = read_u8(dev, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &status);
    dev->debug.data_ready_ret = ret;
    if(ret != 0)
    {
        return ret;
    }

    dev->debug.gpio_status = status;
    (void)read_u8(dev, VL53L0X_REG_RESULT_RANGE_STATUS,
                  &dev->debug.range_status);
    *ready = ((status & 0x07u) != 0u) ? 1u : 0u;
    if((*ready == 0u) &&
       (dev->polls_since_start >= 50u) &&
       (dev->debug.sysrange_start == 0u))
    {
        *ready = 1u;
    }
    dev->debug.ready = *ready;
    if(*ready != 0u)
    {
        dev->debug.ready_count++;
    }
    return 0;
}

int VL53L1X_GetDistanceMm(VL53L1X_Handle *dev, uint16_t *distance_mm)
{
    uint8_t buf[2];
    int ret;

    if((dev == 0) || (distance_mm == 0))
    {
        return -1;
    }

    ret = read_bytes(dev, (uint16_t)(VL53L0X_REG_RESULT_RANGE_STATUS + 10u), buf, 2);
    dev->debug.get_distance_ret = ret;
    if(ret != 0)
    {
        return ret;
    }

    *distance_mm = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    dev->debug.distance_mm = *distance_mm;
    dev->debug.distance_update_count++;
    dev->debug.result_raw[10] = buf[0];
    dev->debug.result_raw[11] = buf[1];
    return 0;
}

int VL53L1X_ClearInterrupt(VL53L1X_Handle *dev)
{
    int ret;

    if(dev == 0)
    {
        return -1;
    }

    ret = write_u8(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01u);
    if(ret == 0)
    {
        ret = write_u8(dev, VL53L0X_REG_SYSRANGE_START, 0x01u);
        dev->polls_since_start = 0;
        (void)read_u8(dev, VL53L0X_REG_SYSRANGE_START,
                      &dev->debug.sysrange_start);
    }
    dev->debug.clear_interrupt_ret = ret;
    return ret;
}
