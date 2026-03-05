#include "TOF050C.h"
#include "main.h"
#include "i2c.h"

#include <string.h>

static uint8_t ptp_offset = 0U;
static uint8_t scaling = 1U;
static uint16_t io_timeout = 1U;

volatile uint8_t tof_tx_complete = 0U;
volatile uint8_t tof_rx_complete = 0U;
volatile uint8_t tof_operation = 0U; /* 0: idle, 1: tx, 2: rx */

static uint8_t tof_read_buffer[1] = {0U};
static uint8_t tof_reg_buffer[2] = {0U};

static const uint16_t ScalerValues[] = {0U, 253U, 127U, 84U};

static void split_register_address(uint16_t reg, uint8_t *high_byte, uint8_t *low_byte)
{
    *high_byte = (uint8_t)((reg >> 8) & 0xFFU);
    *low_byte = (uint8_t)(reg & 0xFFU);
}

static HAL_StatusTypeDef I2C_Master_Transmit(uint16_t DevAddress,
                                             uint8_t *pData,
                                             uint16_t Size,
                                             uint32_t Timeout)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return HAL_I2C_Master_Transmit(&TOF_IIC, DevAddress, pData, Size, Timeout);
#elif (TOF_IIC_COMMUNICATION == Transmit_IT)
    tof_tx_complete = 0U;
    tof_operation = 1U;
    return HAL_I2C_Master_Transmit_IT(&TOF_IIC, DevAddress, pData, Size);
#elif (TOF_IIC_COMMUNICATION == Transmit_DMA)
    tof_tx_complete = 0U;
    tof_operation = 1U;
    return HAL_I2C_Master_Transmit_DMA(&TOF_IIC, DevAddress, pData, Size);
#else
    return HAL_I2C_Master_Transmit(&TOF_IIC, DevAddress, pData, Size, Timeout);
#endif
}

static HAL_StatusTypeDef I2C_Master_Receive(uint16_t DevAddress,
                                            uint8_t *pData,
                                            uint16_t Size,
                                            uint32_t Timeout)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return HAL_I2C_Master_Receive(&TOF_IIC, DevAddress, pData, Size, Timeout);
#elif (TOF_IIC_COMMUNICATION == Transmit_IT)
    tof_rx_complete = 0U;
    tof_operation = 2U;
    return HAL_I2C_Master_Receive_IT(&TOF_IIC, DevAddress, pData, Size);
#elif (TOF_IIC_COMMUNICATION == Transmit_DMA)
    tof_rx_complete = 0U;
    tof_operation = 2U;
    return HAL_I2C_Master_Receive_DMA(&TOF_IIC, DevAddress, pData, Size);
#else
    return HAL_I2C_Master_Receive(&TOF_IIC, DevAddress, pData, Size, Timeout);
#endif
}

static void I2C_WaitComplete(uint32_t timeout_ms)
{
#if (TOF_IIC_COMMUNICATION != Transmit)
    uint32_t start = HAL_GetTick();
    while (tof_operation != 0U)
    {
        if ((HAL_GetTick() - start) > timeout_ms)
        {
            tof_operation = 0U;
            break;
        }
    }
#else
    (void)timeout_ms;
#endif
}

HAL_StatusTypeDef VL6180X_WR_CMD(uint16_t reg, uint8_t data)
{
    uint8_t high_byte;
    uint8_t low_byte;
    uint8_t write_buf[3];
    HAL_StatusTypeDef ret;

    split_register_address(reg, &high_byte, &low_byte);

    write_buf[0] = high_byte;
    write_buf[1] = low_byte;
    write_buf[2] = data;

    ret = I2C_Master_Transmit((uint16_t)(VL6180X_I2C_ADDR << 1), write_buf, 3U, io_timeout);

#if (TOF_IIC_COMMUNICATION != Transmit)
    if (ret == HAL_OK)
    {
        I2C_WaitComplete(io_timeout);
    }
#endif

    return ret;
}

HAL_StatusTypeDef VL6180X_WR_CMD2(uint16_t reg, uint16_t data)
{
    uint8_t high_byte;
    uint8_t low_byte;
    uint8_t write_buf[4];
    HAL_StatusTypeDef ret;

    split_register_address(reg, &high_byte, &low_byte);

    write_buf[0] = high_byte;
    write_buf[1] = low_byte;
    write_buf[2] = (uint8_t)((data >> 8) & 0xFFU);
    write_buf[3] = (uint8_t)(data & 0xFFU);

    ret = I2C_Master_Transmit((uint16_t)(VL6180X_I2C_ADDR << 1), write_buf, 4U, io_timeout);

#if (TOF_IIC_COMMUNICATION != Transmit)
    if (ret == HAL_OK)
    {
        I2C_WaitComplete(io_timeout);
    }
#endif

    return ret;
}

uint8_t VL6180X_ReadByte(uint16_t reg)
{
    uint8_t high_byte;
    uint8_t low_byte;
    HAL_StatusTypeDef ret;

    split_register_address(reg, &high_byte, &low_byte);

    tof_reg_buffer[0] = high_byte;
    tof_reg_buffer[1] = low_byte;

    ret = I2C_Master_Transmit((uint16_t)(VL6180X_I2C_ADDR << 1), tof_reg_buffer, 2U, io_timeout);
    if (ret != HAL_OK)
    {
        return 0U;
    }

#if (TOF_IIC_COMMUNICATION != Transmit)
    I2C_WaitComplete(io_timeout);
#endif

    tof_read_buffer[0] = 0U;
    ret = I2C_Master_Receive((uint16_t)(VL6180X_I2C_ADDR << 1), tof_read_buffer, 1U, io_timeout);
    if (ret != HAL_OK)
    {
        return 0U;
    }

#if (TOF_IIC_COMMUNICATION != Transmit)
    I2C_WaitComplete(io_timeout);
#endif

    return tof_read_buffer[0];
}

HAL_StatusTypeDef VL6180X_ReadByte_Start(uint16_t reg)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    (void)reg;
    return HAL_ERROR;
#else
    uint8_t high_byte;
    uint8_t low_byte;

    split_register_address(reg, &high_byte, &low_byte);

    tof_reg_buffer[0] = high_byte;
    tof_reg_buffer[1] = low_byte;

    return I2C_Master_Transmit((uint16_t)(VL6180X_I2C_ADDR << 1), tof_reg_buffer, 2U, io_timeout);
#endif
}

HAL_StatusTypeDef VL6180X_ReadByte_Receive(void)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return HAL_ERROR;
#else
    tof_read_buffer[0] = 0U;
    return I2C_Master_Receive((uint16_t)(VL6180X_I2C_ADDR << 1), tof_read_buffer, 1U, io_timeout);
#endif
}

uint8_t VL6180X_GetReadResult(void)
{
    return tof_read_buffer[0];
}

uint8_t VL6180X_IsOperationComplete(void)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return 1U;
#else
    return (tof_operation == 0U) ? 1U : 0U;
#endif
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == TOF_IIC.Instance)
    {
        tof_tx_complete = 1U;
        tof_operation = 0U;
    }
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == TOF_IIC.Instance)
    {
        tof_rx_complete = 1U;
        tof_operation = 0U;
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == TOF_IIC.Instance)
    {
        tof_operation = 0U;
    }
}

uint8_t VL6180X_Init(void)
{
    uint8_t reset;

    ptp_offset = 0U;
    scaling = 1U;
    io_timeout = 1U;

    ptp_offset = VL6180X_ReadByte(SYSRANGE__PART_TO_PART_RANGE_OFFSET);
    reset = VL6180X_ReadByte(0x016U);

    if (reset == 1U)
    {
        VL6180X_WR_CMD(0X0207U, 0X01U);
        VL6180X_WR_CMD(0X0208U, 0X01U);
        VL6180X_WR_CMD(0X0096U, 0X00U);
        VL6180X_WR_CMD(0X0097U, 0XFDU);
        VL6180X_WR_CMD(0X00E3U, 0X00U);
        VL6180X_WR_CMD(0X00E4U, 0X04U);
        VL6180X_WR_CMD(0X00E5U, 0X02U);
        VL6180X_WR_CMD(0X00E6U, 0X01U);
        VL6180X_WR_CMD(0X00E7U, 0X03U);
        VL6180X_WR_CMD(0X00F5U, 0X02U);
        VL6180X_WR_CMD(0X00D9U, 0X05U);
        VL6180X_WR_CMD(0X00DBU, 0XCEU);
        VL6180X_WR_CMD(0X02DCU, 0X03U);
        VL6180X_WR_CMD(0X00DDU, 0XF8U);
        VL6180X_WR_CMD(0X009FU, 0X00U);
        VL6180X_WR_CMD(0X00A3U, 0X3CU);
        VL6180X_WR_CMD(0X00B7U, 0X00U);
        VL6180X_WR_CMD(0X00BBU, 0X3CU);
        VL6180X_WR_CMD(0X00B2U, 0X09U);
        VL6180X_WR_CMD(0X00CAU, 0X09U);
        VL6180X_WR_CMD(0X0198U, 0X01U);
        VL6180X_WR_CMD(0X01B0U, 0X17U);
        VL6180X_WR_CMD(0X01ADU, 0X00U);
        VL6180X_WR_CMD(0X00FFU, 0X05U);
        VL6180X_WR_CMD(0X0100U, 0X05U);
        VL6180X_WR_CMD(0X0199U, 0X05U);
        VL6180X_WR_CMD(0X01A6U, 0X1BU);
        VL6180X_WR_CMD(0X01ACU, 0X3EU);
        VL6180X_WR_CMD(0X01A7U, 0X1FU);
        VL6180X_WR_CMD(0X0030U, 0X00U);

        VL6180X_WR_CMD(0X0011U, 0X10U);
        VL6180X_WR_CMD(0X010AU, 0X30U);
        VL6180X_WR_CMD(0X003FU, 0X46U);
        VL6180X_WR_CMD(0X0031U, 0XFFU);
        VL6180X_WR_CMD(0X0040U, 0X63U);
        VL6180X_WR_CMD(0X002EU, 0X01U);
        VL6180X_WR_CMD(0X001BU, 0X09U);
        VL6180X_WR_CMD(0X003EU, 0X31U);
        VL6180X_WR_CMD(0X0014U, 0X24U);

        VL6180X_WR_CMD(0x016U, 0x00U);
        return 1U;
    }

    return 0U;
}

void VL6180X_SetScaling(uint8_t new_scaling)
{
    const uint8_t DefaultCrosstalkValidHeight = 20U;
    uint8_t rce;

    if ((new_scaling < 1U) || (new_scaling > 3U))
    {
        return;
    }

    scaling = new_scaling;
    VL6180X_WR_CMD2(RANGE_SCALER, ScalerValues[scaling]);

    VL6180X_WR_CMD(SYSRANGE__PART_TO_PART_RANGE_OFFSET, (uint8_t)(ptp_offset / scaling));
    VL6180X_WR_CMD(SYSRANGE__CROSSTALK_VALID_HEIGHT, (uint8_t)(DefaultCrosstalkValidHeight / scaling));

    rce = VL6180X_ReadByte(SYSRANGE__RANGE_CHECK_ENABLES);
    VL6180X_WR_CMD(SYSRANGE__RANGE_CHECK_ENABLES, (uint8_t)((rce & 0xFEU) | (scaling == 1U)));
}

void VL6180X_ConfigureDefault(void)
{
    VL6180X_WR_CMD(READOUT__AVERAGING_SAMPLE_PERIOD, 0x30U);
    VL6180X_WR_CMD(SYSALS__ANALOGUE_GAIN, 0x46U);
    VL6180X_WR_CMD(SYSRANGE__VHV_REPEAT_RATE, 0xFFU);
    VL6180X_WR_CMD2(SYSALS__INTEGRATION_PERIOD, 0x0063U);
    VL6180X_WR_CMD(SYSRANGE__VHV_RECALIBRATE, 0x01U);
    VL6180X_WR_CMD(SYSRANGE__INTERMEASUREMENT_PERIOD, 0x09U);
    VL6180X_WR_CMD(SYSALS__INTERMEASUREMENT_PERIOD, 0x31U);
    VL6180X_WR_CMD(SYSTEM__INTERRUPT_CONFIG_GPIO, 0x24U);
    VL6180X_WR_CMD(SYSRANGE__MAX_CONVERGENCE_TIME, 0x31U);
    VL6180X_WR_CMD(INTERLEAVED_MODE__ENABLE, 0U);
    VL6180X_SetScaling(1U);
}

void VL6180X_SetTimeout(uint16_t timeout)
{
    io_timeout = timeout;
}

uint8_t VL6180X_Start_Range(void)
{
    VL6180X_WR_CMD(0x018U, 0x01U);
    return 0U;
}

uint8_t VL6180X_Poll_Range(void)
{
    uint8_t status;
    uint8_t range_status;
    uint16_t timeoutcnt = 0U;

    status = VL6180X_ReadByte(0x04FU);
    range_status = (uint8_t)(status & 0x07U);

    while (range_status != 0x04U)
    {
        timeoutcnt++;
        if (timeoutcnt > io_timeout)
        {
            break;
        }
        status = VL6180X_ReadByte(0x04FU);
        range_status = (uint8_t)(status & 0x07U);
        HAL_Delay(1U);
    }

    return 0U;
}

uint8_t VL6180_Read_Range(void)
{
    return VL6180X_ReadByte(0x062U);
}

void VL6180X_Clear_Interrupt(void)
{
    VL6180X_WR_CMD(0x015U, 0x07U);
}

uint16_t VL6180X_ReadRangeSingleMillimeters(void)
{
    VL6180X_Start_Range();
    VL6180X_Poll_Range();

    return (uint16_t)((uint16_t)scaling * (uint16_t)VL6180_Read_Range());
}
