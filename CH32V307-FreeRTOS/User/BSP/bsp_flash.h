#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include "app_platform.h"
#include <stdint.h>

#define BSP_FLASH_START_ADDR (0x0801E000U)
#define BSP_FLASH_END_ADDR   (0x0801EFFFU)
#define BSP_FLASH_PAGE_SIZE  (0x00001000U)
#define BSP_FLASH_ERASED_WORD (0xE339E339U)

extern volatile uint32_t g_bsp_flash_erase_try_count;
extern volatile uint32_t g_bsp_flash_erase_ok_count;
extern volatile uint32_t g_bsp_flash_write_try_count;
extern volatile uint32_t g_bsp_flash_write_ok_count;
extern volatile uint32_t g_bsp_flash_error_count;
extern volatile uint32_t g_bsp_flash_last_status;
extern volatile uint32_t g_bsp_flash_last_statr;
extern volatile uint32_t g_bsp_flash_last_addr;
extern volatile uint32_t g_bsp_flash_last_data;
extern volatile uint32_t g_bsp_flash_last_readback;

uint8_t BSP_FLASH_IsAddrValid(uint32_t addr);
uint8_t BSP_FLASH_IsWordErased(uint32_t word);
app_status_t BSP_FLASH_EraseByAddr(uint32_t start_addr, uint32_t end_addr);
app_status_t BSP_FLASH_WriteWord(uint32_t addr, uint32_t data);
uint32_t BSP_FLASH_ReadWord(uint32_t addr);
app_status_t BSP_FLASH_WriteBytes(uint32_t addr, const uint8_t *buf, uint32_t len);
app_status_t BSP_FLASH_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len);
app_status_t BSP_FLASH_WriteBytesVerify(uint32_t addr,
                                            const uint8_t *buf,
                                            uint32_t len);

#endif
