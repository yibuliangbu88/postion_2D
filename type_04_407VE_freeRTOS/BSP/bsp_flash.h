#ifndef BSP_FLASH_H
#define BSP_FLASH_H
#include "stm32f4xx_hal.h"
#include <stdint.h>
/* STM32F407VE Flash BSP ??? */
#ifdef __cplusplus
extern "C" {
#endif
#define BSP_FLASH_START_ADDR    (0x08000000U)
#define BSP_FLASH_END_ADDR      (0x0807FFFFU)
uint8_t BSP_FLASH_IsAddrValid(uint32_t addr);
HAL_StatusTypeDef BSP_FLASH_EraseByAddr(uint32_t start_addr, uint32_t end_addr);
HAL_StatusTypeDef BSP_FLASH_WriteWord(uint32_t addr, uint32_t data);
uint32_t BSP_FLASH_ReadWord(uint32_t addr);
HAL_StatusTypeDef BSP_FLASH_WriteBytes(uint32_t addr, const uint8_t *buf, uint32_t len);
HAL_StatusTypeDef BSP_FLASH_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len);
HAL_StatusTypeDef BSP_FLASH_WriteBytesVerify(uint32_t addr, const uint8_t *buf, uint32_t len);
#ifdef __cplusplus
}
#endif
#endif /* BSP_FLASH_H */
