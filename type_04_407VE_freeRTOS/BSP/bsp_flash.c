#include "bsp_flash.h"
#include <string.h>

/*
 * Sector map for STM32F407VE (512 KB Flash, Sector 0~7).
 * STM32F407VE（512 KB，Sector 0~7）扇区映射表。
 */
typedef struct
{
  uint32_t start_addr;
  uint32_t end_addr;
  uint32_t sector_id;
} BSP_FlashSectorMap_t;

static const BSP_FlashSectorMap_t kFlashSectorMap[] =
{
  {0x08000000U, 0x08003FFFU, FLASH_SECTOR_0}, /* 16 KB */
  {0x08004000U, 0x08007FFFU, FLASH_SECTOR_1}, /* 16 KB */
  {0x08008000U, 0x0800BFFFU, FLASH_SECTOR_2}, /* 16 KB */
  {0x0800C000U, 0x0800FFFFU, FLASH_SECTOR_3}, /* 16 KB */
  {0x08010000U, 0x0801FFFFU, FLASH_SECTOR_4}, /* 64 KB */
  {0x08020000U, 0x0803FFFFU, FLASH_SECTOR_5}, /* 128 KB */
  {0x08040000U, 0x0805FFFFU, FLASH_SECTOR_6}, /* 128 KB */
  {0x08060000U, 0x0807FFFFU, FLASH_SECTOR_7}  /* 128 KB */
};

#define BSP_FLASH_SECTOR_COUNT      ((uint32_t)(sizeof(kFlashSectorMap) / sizeof(kFlashSectorMap[0])))
#define BSP_FLASH_WORD_SIZE         (4U)

/*
 * Convert address to sector id.
 * 根据地址查找对应扇区号。
 *
 * Return value / 返回值:
 * - Valid sector id (FLASH_SECTOR_x) on success.
 *   成功时返回合法扇区号（FLASH_SECTOR_x）。
 * - 0xFFFFFFFF on failure.
 *   失败时返回 0xFFFFFFFF。
 */
static uint32_t BSP_FLASH_GetSectorByAddr(uint32_t addr)
{
  uint32_t i;

  for (i = 0U; i < BSP_FLASH_SECTOR_COUNT; i++)
  {
    if ((addr >= kFlashSectorMap[i].start_addr) && (addr <= kFlashSectorMap[i].end_addr))
    {
      return kFlashSectorMap[i].sector_id;
    }
  }

  return 0xFFFFFFFFU;
}

/*
 * Check if programming would require 0->1 bit transition.
 * 检查写入是否会触发不允许的 0->1 位翻转。
 *
 * Flash programming allows only 1->0 transitions.
 * Flash 编程仅允许 1->0，若存在 0->1 需求需先擦除扇区。
 */
static uint8_t BSP_FLASH_HasForbiddenBitTransition(uint32_t old_data, uint32_t new_data)
{
  return (uint8_t)((~old_data & new_data) != 0U);
}

/*
 * Check whether [addr, addr + len - 1] is fully inside valid Flash space.
 * 检查区间 [addr, addr + len - 1] 是否完整落在有效 Flash 空间内。
 *
 * This helper avoids integer overflow by converting to "distance-to-end" check.
 * 该函数通过“到末地址的距离”判断，避免 addr + len 发生整数溢出。
 */
static uint8_t BSP_FLASH_IsRangeValid(uint32_t addr, uint32_t len)
{
  if (len == 0U)
  {
    return 0U;
  }
  if ((addr < BSP_FLASH_START_ADDR) || (addr > BSP_FLASH_END_ADDR))
  {
    return 0U;
  }
  if ((len - 1U) > (BSP_FLASH_END_ADDR - addr))
  {
    return 0U;
  }
  return 1U;
}

uint8_t BSP_FLASH_IsAddrValid(uint32_t addr)
{
  return (uint8_t)((addr >= BSP_FLASH_START_ADDR) && (addr <= BSP_FLASH_END_ADDR));
}

HAL_StatusTypeDef BSP_FLASH_EraseByAddr(uint32_t start_addr, uint32_t end_addr)
{
  FLASH_EraseInitTypeDef erase_init;
  uint32_t page_error = 0U;
  uint32_t first_sector;
  uint32_t last_sector;
  HAL_StatusTypeDef status;

  if ((start_addr > end_addr) ||
      (BSP_FLASH_IsAddrValid(start_addr) == 0U) ||
      (BSP_FLASH_IsAddrValid(end_addr) == 0U))
  {
    return HAL_ERROR;
  }

  first_sector = BSP_FLASH_GetSectorByAddr(start_addr);
  last_sector = BSP_FLASH_GetSectorByAddr(end_addr);
  if ((first_sector == 0xFFFFFFFFU) || (last_sector == 0xFFFFFFFFU) || (last_sector < first_sector))
  {
    return HAL_ERROR;
  }

  erase_init.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  erase_init.Sector = first_sector;
  erase_init.NbSectors = (last_sector - first_sector) + 1U;

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP |
                         FLASH_FLAG_OPERR |
                         FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR |
                         FLASH_FLAG_PGPERR |
                         FLASH_FLAG_PGSERR);

  status = HAL_FLASHEx_Erase(&erase_init, &page_error);
  (void)HAL_FLASH_Lock();

  return status;
}

HAL_StatusTypeDef BSP_FLASH_WriteWord(uint32_t addr, uint32_t data)
{
  HAL_StatusTypeDef status;
  uint32_t old_data;

  if ((addr % BSP_FLASH_WORD_SIZE) != 0U)
  {
    return HAL_ERROR;
  }
  if (BSP_FLASH_IsRangeValid(addr, BSP_FLASH_WORD_SIZE) == 0U)
  {
    return HAL_ERROR;
  }

  old_data = *(const uint32_t *)addr;
  if (BSP_FLASH_HasForbiddenBitTransition(old_data, data) != 0U)
  {
    return HAL_ERROR;
  }

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP |
                         FLASH_FLAG_OPERR |
                         FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR |
                         FLASH_FLAG_PGPERR |
                         FLASH_FLAG_PGSERR);

  status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, data);
  (void)HAL_FLASH_Lock();

  if ((status == HAL_OK) && (*(const uint32_t *)addr != data))
  {
    return HAL_ERROR;
  }

  return status;
}

uint32_t BSP_FLASH_ReadWord(uint32_t addr)
{
  if (BSP_FLASH_IsRangeValid(addr, BSP_FLASH_WORD_SIZE) == 0U)
  {
    return 0xFFFFFFFFU;
  }
  return *(const uint32_t *)addr;
}

HAL_StatusTypeDef BSP_FLASH_WriteBytes(uint32_t addr, const uint8_t *buf, uint32_t len)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint32_t first_word_addr;
  uint32_t last_word_addr;
  uint32_t word_addr;

  /*
   * Support zero-length write as success for easier upper-layer logic.
   * 长度为 0 视为成功，简化上层调用流程。
   */
  if (len == 0U)
  {
    return HAL_OK;
  }

  if ((buf == NULL) ||
      (BSP_FLASH_IsRangeValid(addr, len) == 0U))
  {
    return HAL_ERROR;
  }

  first_word_addr = addr & ~(BSP_FLASH_WORD_SIZE - 1U);
  last_word_addr = (addr + len - 1U) & ~(BSP_FLASH_WORD_SIZE - 1U);

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP |
                         FLASH_FLAG_OPERR |
                         FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR |
                         FLASH_FLAG_PGPERR |
                         FLASH_FLAG_PGSERR);

  for (word_addr = first_word_addr; word_addr <= last_word_addr; word_addr += BSP_FLASH_WORD_SIZE)
  {
    uint32_t old_word = *(const uint32_t *)word_addr;
    uint32_t new_word = old_word;
    uint32_t i;

    /*
     * Merge user bytes into the target 32-bit word.
     * 把用户数据按字节合并到目标 32 位字中。
     */
    for (i = 0U; i < BSP_FLASH_WORD_SIZE; i++)
    {
      uint32_t byte_addr = word_addr + i;
      if ((byte_addr >= addr) && (byte_addr < (addr + len)))
      {
        uint32_t byte_shift = i * 8U;
        uint32_t byte_value = (uint32_t)buf[byte_addr - addr];
        new_word &= ~(0xFFUL << byte_shift);
        new_word |= (byte_value << byte_shift);
      }
    }

    if (new_word == old_word)
    {
      continue;
    }

    if (BSP_FLASH_HasForbiddenBitTransition(old_word, new_word) != 0U)
    {
      status = HAL_ERROR;
      break;
    }

    status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, word_addr, new_word);
    if (status != HAL_OK)
    {
      break;
    }
  }

  (void)HAL_FLASH_Lock();
  return status;
}

HAL_StatusTypeDef BSP_FLASH_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len)
{
  if (len == 0U)
  {
    return HAL_OK;
  }

  if ((buf == NULL) ||
      (BSP_FLASH_IsRangeValid(addr, len) == 0U))
  {
    return HAL_ERROR;
  }

  (void)memcpy(buf, (const void *)addr, len);
  return HAL_OK;
}

HAL_StatusTypeDef BSP_FLASH_WriteBytesVerify(uint32_t addr, const uint8_t *buf, uint32_t len)
{
  HAL_StatusTypeDef status;
  uint32_t i;

  status = BSP_FLASH_WriteBytes(addr, buf, len);
  if (status != HAL_OK)
  {
    return status;
  }

  for (i = 0U; i < len; i++)
  {
    if (*(const uint8_t *)(addr + i) != buf[i])
    {
      return HAL_ERROR;
    }
  }

  return HAL_OK;
}
