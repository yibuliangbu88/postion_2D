#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/*
 * STM32F407VE 片内 Flash BSP 接口。
 *
 * 使用说明：
 * 1. 本模块只针对芯片内部 Flash；
 * 2. 写入前必须先确保目标区域已经擦除；
 * 3. Flash 位只能从 1 写成 0，不能直接把 0 改回 1；
 * 4. 参数掉电保存相关逻辑都依赖这里的基础读写接口。
 */

#ifdef __cplusplus
extern "C" {
#endif

/* STM32F407VE 片内 Flash 的起止地址。 */
#define BSP_FLASH_START_ADDR    (0x08000000U)
#define BSP_FLASH_END_ADDR      (0x0807FFFFU)

/* 判断地址是否位于片内 Flash 合法范围内。 */
uint8_t BSP_FLASH_IsAddrValid(uint32_t addr);

/* 擦除覆盖 [start_addr, end_addr] 的所有扇区。 */
HAL_StatusTypeDef BSP_FLASH_EraseByAddr(uint32_t start_addr, uint32_t end_addr);

/* 按 32 位字写入一个字。 */
HAL_StatusTypeDef BSP_FLASH_WriteWord(uint32_t addr, uint32_t data);

/* 按 32 位字读取一个字。 */
uint32_t BSP_FLASH_ReadWord(uint32_t addr);

/* 按字节写入，支持非 4 字节对齐的地址和长度。 */
HAL_StatusTypeDef BSP_FLASH_WriteBytes(uint32_t addr, const uint8_t *buf, uint32_t len);

/* 按字节读取。 */
HAL_StatusTypeDef BSP_FLASH_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len);

/* 写入后立即读回校验。 */
HAL_StatusTypeDef BSP_FLASH_WriteBytesVerify(uint32_t addr, const uint8_t *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FLASH_H */
