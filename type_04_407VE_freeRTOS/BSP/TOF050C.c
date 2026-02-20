// TOF050C.c - STM32F407 HAL 库完整版本

#include "TOF050C.h"
#include "main.h"
#include <string.h>
#include "i2c.h"

// 全局变量
static uint8_t ptp_offset = 0;
static uint8_t scaling = 0;
static uint16_t io_timeout = 2;

// 中断/DMA 状态标志
volatile uint8_t tof_tx_complete = 0;
volatile uint8_t tof_rx_complete = 0;
volatile uint8_t tof_operation = 0;  // 0:空闲, 1:发送中, 2:接收中

// 读取缓冲区
static uint8_t tof_read_buffer[1];
static uint8_t tof_reg_buffer[2];  // 寄存器地址缓冲区

// 辅助函数：将16位寄存器地址拆分为高字节和低字节
static void split_register_address(uint16_t reg, uint8_t *high_byte, uint8_t *low_byte)
{
    *high_byte = (reg >> 8) & 0xFF;
    *low_byte = reg & 0xFF;
}

// 根据通信方式选择不同的 I2C 发送函数
static HAL_StatusTypeDef I2C_Master_Transmit(uint16_t DevAddress, uint8_t *pData, uint16_t Size, uint32_t Timeout)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return HAL_I2C_Master_Transmit(&TOF_IIC, DevAddress, pData, Size, Timeout);
#elif (TOF_IIC_COMMUNICATION == Transmit_IT)
    tof_tx_complete = 0;
    tof_operation = 1;
    return HAL_I2C_Master_Transmit_IT(&TOF_IIC, DevAddress, pData, Size);
#elif (TOF_IIC_COMMUNICATION == Transmit_DMA)
    tof_tx_complete = 0;
    tof_operation = 1;
    return HAL_I2C_Master_Transmit_DMA(&TOF_IIC, DevAddress, pData, Size);
#else
    return HAL_I2C_Master_Transmit(&TOF_IIC, DevAddress, pData, Size, Timeout);
#endif
}

// 根据通信方式选择不同的 I2C 接收函数
static HAL_StatusTypeDef I2C_Master_Receive(uint16_t DevAddress, uint8_t *pData, uint16_t Size, uint32_t Timeout)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return HAL_I2C_Master_Receive(&TOF_IIC, DevAddress, pData, Size, Timeout);
#elif (TOF_IIC_COMMUNICATION == Transmit_IT)
    tof_rx_complete = 0;
    tof_operation = 2;
    return HAL_I2C_Master_Receive_IT(&TOF_IIC, DevAddress, pData, Size);
#elif (TOF_IIC_COMMUNICATION == Transmit_DMA)
    tof_rx_complete = 0;
    tof_operation = 2;
    return HAL_I2C_Master_Receive_DMA(&TOF_IIC, DevAddress, pData, Size);
#else
    return HAL_I2C_Master_Receive(&TOF_IIC, DevAddress, pData, Size, Timeout);
#endif
}

// 等待操作完成（用于中断/DMA模式阻塞等待）
static void I2C_WaitComplete(uint32_t timeout_ms)
{
#if (TOF_IIC_COMMUNICATION != Transmit)
    uint32_t start = HAL_GetTick();
    while (tof_operation != 0) {
        if (HAL_GetTick() - start > timeout_ms) {
            break;  // 超时
        }
    }
#endif
}

// I2C 写单字节
HAL_StatusTypeDef VL6180X_WR_CMD(uint16_t reg, uint8_t data)
{
    uint8_t high_byte, low_byte;
    split_register_address(reg, &high_byte, &low_byte);

    static uint8_t write_buf[3];
    write_buf[0] = high_byte;
    write_buf[1] = low_byte;
    write_buf[2] = data;

    HAL_StatusTypeDef ret = I2C_Master_Transmit(VL6180X_I2C_ADDR << 1, write_buf, 3, 100);
    
#if (TOF_IIC_COMMUNICATION != Transmit)
    if (ret == HAL_OK) {
        I2C_WaitComplete(100);  // 等待发送完成
    }
#endif
    
    return ret;
}

// I2C 写双字节
HAL_StatusTypeDef VL6180X_WR_CMD2(uint16_t reg, uint16_t data)
{
    uint8_t high_byte, low_byte;
    split_register_address(reg, &high_byte, &low_byte);

    static uint8_t write_buf[4];
    write_buf[0] = high_byte;
    write_buf[1] = low_byte;
    write_buf[2] = (data >> 8) & 0xFF;
    write_buf[3] = data & 0xFF;

    HAL_StatusTypeDef ret = I2C_Master_Transmit(VL6180X_I2C_ADDR << 1, write_buf, 4, 100);
    
#if (TOF_IIC_COMMUNICATION != Transmit)
    if (ret == HAL_OK) {
        I2C_WaitComplete(100);
    }
#endif
    
    return ret;
}

// I2C 读单字节（两步：先写寄存器地址，再读数据）
uint8_t VL6180X_ReadByte(uint16_t reg)
{
    uint8_t high_byte, low_byte;
    split_register_address(reg, &high_byte, &low_byte);

    tof_reg_buffer[0] = high_byte;
    tof_reg_buffer[1] = low_byte;

    // 第一步：发送寄存器地址
    HAL_StatusTypeDef ret = I2C_Master_Transmit(VL6180X_I2C_ADDR << 1, tof_reg_buffer, 2, 100);
    if (ret != HAL_OK) {
        return 0;
    }
    
#if (TOF_IIC_COMMUNICATION != Transmit)
    I2C_WaitComplete(100);  // 等待发送完成
#endif

    // 第二步：接收数据
    tof_read_buffer[0] = 0;
    ret = I2C_Master_Receive(VL6180X_I2C_ADDR << 1, tof_read_buffer, 1, 100);
    
#if (TOF_IIC_COMMUNICATION != Transmit)
    if (ret == HAL_OK) {
        I2C_WaitComplete(100);  // 等待接收完成
    }
#endif

    return tof_read_buffer[0];
}

// 非阻塞读：启动读取（仅用于中断/DMA模式）
HAL_StatusTypeDef VL6180X_ReadByte_Start(uint16_t reg)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return HAL_ERROR;  // 阻塞模式不支持
#else
    uint8_t high_byte, low_byte;
    split_register_address(reg, &high_byte, &low_byte);

    tof_reg_buffer[0] = high_byte;
    tof_reg_buffer[1] = low_byte;

    return I2C_Master_Transmit(VL6180X_I2C_ADDR << 1, tof_reg_buffer, 2, 100);
#endif
}

// 非阻塞读：启动接收（在发送完成后调用）
HAL_StatusTypeDef VL6180X_ReadByte_Receive(void)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return HAL_ERROR;
#else
    tof_read_buffer[0] = 0;
    return I2C_Master_Receive(VL6180X_I2C_ADDR << 1, tof_read_buffer, 1, 100);
#endif
}

// 获取读取结果
uint8_t VL6180X_GetReadResult(void)
{
    return tof_read_buffer[0];
}

// 检查操作是否完成（用于中断/DMA模式轮询）
uint8_t VL6180X_IsOperationComplete(void)
{
#if (TOF_IIC_COMMUNICATION == Transmit)
    return 1;  // 阻塞模式总是完成
#else
    return (tof_operation == 0) ? 1 : 0;
#endif
}

// HAL I2C 回调函数
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == TOF_IIC.Instance) {
        tof_tx_complete = 1;
        tof_operation = 0;
    }
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == TOF_IIC.Instance) {
        tof_rx_complete = 1;
        tof_operation = 0;
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == TOF_IIC.Instance) {
        tof_operation = 0;  // 错误时重置状态
    }
}

/**
 * @brief 初始化VL6180X传感器
 * @return uint8_t 1表示成功完成初始化(检测到复位状态)，0表示无需初始化
 */
uint8_t VL6180X_Init(void)
{
    ptp_offset = 0;
    scaling = 0;
    io_timeout = 2;
    
    ptp_offset = VL6180X_ReadByte(SYSRANGE__PART_TO_PART_RANGE_OFFSET);
    uint8_t reset = VL6180X_ReadByte(0x016);
    
    if (reset == 1) {
        VL6180X_WR_CMD(0X0207, 0X01);
        VL6180X_WR_CMD(0X0208, 0X01);
        VL6180X_WR_CMD(0X0096, 0X00);
        VL6180X_WR_CMD(0X0097, 0XFD);
        VL6180X_WR_CMD(0X00E3, 0X00);
        VL6180X_WR_CMD(0X00E4, 0X04);
        VL6180X_WR_CMD(0X00E5, 0X02);
        VL6180X_WR_CMD(0X00E6, 0X01);
        VL6180X_WR_CMD(0X00E7, 0X03);
        VL6180X_WR_CMD(0X00F5, 0X02);
        VL6180X_WR_CMD(0X00D9, 0X05);
        VL6180X_WR_CMD(0X00DB, 0XCE);
        VL6180X_WR_CMD(0X02DC, 0X03);
        VL6180X_WR_CMD(0X00DD, 0XF8);
        VL6180X_WR_CMD(0X009F, 0X00);
        VL6180X_WR_CMD(0X00A3, 0X3C);
        VL6180X_WR_CMD(0X00B7, 0X00);
        VL6180X_WR_CMD(0X00BB, 0X3C);
        VL6180X_WR_CMD(0X00B2, 0X09);
        VL6180X_WR_CMD(0X00CA, 0X09);
        VL6180X_WR_CMD(0X0198, 0X01);
        VL6180X_WR_CMD(0X01B0, 0X17);
        VL6180X_WR_CMD(0X01AD, 0X00);
        VL6180X_WR_CMD(0X00FF, 0X05);
        VL6180X_WR_CMD(0X0100, 0X05);
        VL6180X_WR_CMD(0X0199, 0X05);
        VL6180X_WR_CMD(0X01A6, 0X1B);
        VL6180X_WR_CMD(0X01AC, 0X3E);
        VL6180X_WR_CMD(0X01A7, 0X1F);
        VL6180X_WR_CMD(0X0030, 0X00);
         
        VL6180X_WR_CMD(0X0011, 0X10);
        VL6180X_WR_CMD(0X010A, 0X30);
        VL6180X_WR_CMD(0X003F, 0X46);
        VL6180X_WR_CMD(0X0031, 0XFF);
        VL6180X_WR_CMD(0X0040, 0X63);
        VL6180X_WR_CMD(0X002E, 0X01);
        VL6180X_WR_CMD(0X001B, 0X09);
        VL6180X_WR_CMD(0X003E, 0X31);
        VL6180X_WR_CMD(0X0014, 0X24);
         
        VL6180X_WR_CMD(0x016, 0x00);

        return 1;
    }
    return 0;
}

// 缩放因子表
const uint16_t ScalerValues[] = {0, 253, 127, 84};

/**
 * @brief 设置测距缩放因子
 * @param new_scaling 新的缩放因子(1-3)
 */
void VL6180X_SetScaling(uint8_t new_scaling)
{
    uint8_t const DefaultCrosstalkValidHeight = 20;

    if (new_scaling < 1 || new_scaling > 3) { 
        return; 
    }
    
    scaling = new_scaling;
    VL6180X_WR_CMD2(RANGE_SCALER, ScalerValues[scaling]);

    VL6180X_WR_CMD(SYSRANGE__PART_TO_PART_RANGE_OFFSET, ptp_offset / scaling);
    VL6180X_WR_CMD(SYSRANGE__CROSSTALK_VALID_HEIGHT, DefaultCrosstalkValidHeight / scaling);

    uint8_t rce = VL6180X_ReadByte(SYSRANGE__RANGE_CHECK_ENABLES);
    VL6180X_WR_CMD(SYSRANGE__RANGE_CHECK_ENABLES, (rce & 0xFE) | (scaling == 1));
}

/**
 * @brief 配置VL6180X为默认设置
 */
void VL6180X_ConfigureDefault(void)
{
    VL6180X_WR_CMD(READOUT__AVERAGING_SAMPLE_PERIOD, 0x30);
    VL6180X_WR_CMD(SYSALS__ANALOGUE_GAIN, 0x46);
    VL6180X_WR_CMD(SYSRANGE__VHV_REPEAT_RATE, 0xFF);
    VL6180X_WR_CMD2(SYSALS__INTEGRATION_PERIOD, 0x0063);
    VL6180X_WR_CMD(SYSRANGE__VHV_RECALIBRATE, 0x01);
    VL6180X_WR_CMD(SYSRANGE__INTERMEASUREMENT_PERIOD, 0x09);
    VL6180X_WR_CMD(SYSALS__INTERMEASUREMENT_PERIOD, 0x31);
    VL6180X_WR_CMD(SYSTEM__INTERRUPT_CONFIG_GPIO, 0x24);
    VL6180X_WR_CMD(SYSRANGE__MAX_CONVERGENCE_TIME, 0x31);
    VL6180X_WR_CMD(INTERLEAVED_MODE__ENABLE, 0);
    VL6180X_SetScaling(1);
}

/**
 * @brief 设置VL6180X超时时间
 * @param timeout 超时时间
 */
void VL6180X_SetTimeout(uint16_t timeout)
{ 
    io_timeout = timeout; 
}

/**
 * @brief 启动测距
 * @return uint8_t 总是返回0
 */
uint8_t VL6180X_Start_Range(void)
{
    VL6180X_WR_CMD(0x018, 0x01);
    return 0;
}

// 全局变量用于轮询模式
uint16_t timeoutcnt = 0;

/**
 * @brief 轮询等待测距完成
 * @return uint8_t 总是返回0
 */
uint8_t VL6180X_Poll_Range(void)
{
    uint8_t status;
    uint8_t range_status;
    status = VL6180X_ReadByte(0x04F);
    range_status = status & 0x07;
    
    while (range_status != 0x04) {
        timeoutcnt++;
        if (timeoutcnt > io_timeout) {
            break;
        }
        status = VL6180X_ReadByte(0x04F);
        range_status = status & 0x07;
        HAL_Delay(1);
    }          
    return 0;
}

/**
 * @brief 读取测距结果(原始值)
 * @return uint8_t 测距原始值
 */
uint8_t VL6180_Read_Range(void)
{
    return VL6180X_ReadByte(0x062);
}

/**
 * @brief 清除中断状态
 */
void VL6180X_Clear_Interrupt(void)
{
    VL6180X_WR_CMD(0x015, 0x07);
}

/**
 * @brief 执行单次测距并返回距离(毫米)
 * @return uint16_t 测距结果(毫米)
 */
uint16_t VL6180X_ReadRangeSingleMillimeters(void) 
{
    VL6180X_Start_Range();
    VL6180X_Poll_Range();
    
    return (uint16_t)scaling * VL6180_Read_Range();
}
