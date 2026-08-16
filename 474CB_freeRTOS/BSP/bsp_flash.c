#include "bsp_flash.h"

#include <string.h>

#define BSP_FLASH_WORD_SIZE (8U)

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
  FLASH_EraseInitTypeDef erase_init = {0};
  uint32_t page_error = 0U;
  uint32_t first_page;
  uint32_t last_page;
  HAL_StatusTypeDef status;

  if ((start_addr > end_addr) ||
      (BSP_FLASH_IsAddrValid(start_addr) == 0U) ||
      (BSP_FLASH_IsAddrValid(end_addr) == 0U))
  {
    return HAL_ERROR;
  }

  first_page = (start_addr - FLASH_BASE) / FLASH_PAGE_SIZE;
  last_page = (end_addr - FLASH_BASE) / FLASH_PAGE_SIZE;

  erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
  erase_init.Banks = FLASH_BANK_1;
  erase_init.Page = first_page;
  erase_init.NbPages = (last_page - first_page) + 1U;

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
  status = HAL_FLASHEx_Erase(&erase_init, &page_error);
  (void)HAL_FLASH_Lock();
  return status;
}

HAL_StatusTypeDef BSP_FLASH_WriteWord(uint32_t addr, uint32_t data)
{
  uint64_t prog_data;
  HAL_StatusTypeDef status;

  if ((addr & (BSP_FLASH_WORD_SIZE - 1U)) != 0U)
  {
    return HAL_ERROR;
  }

  if (BSP_FLASH_IsRangeValid(addr, BSP_FLASH_WORD_SIZE) == 0U)
  {
    return HAL_ERROR;
  }

  prog_data = ((uint64_t)0xFFFFFFFFUL << 32) | (uint64_t)data;

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
  status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr, prog_data);
  (void)HAL_FLASH_Lock();

  if ((status == HAL_OK) && (*(const uint32_t *)addr != data))
  {
    return HAL_ERROR;
  }

  return status;
}

uint32_t BSP_FLASH_ReadWord(uint32_t addr)
{
  if (BSP_FLASH_IsRangeValid(addr, 4U) == 0U)
  {
    return 0xFFFFFFFFU;
  }

  return *(const uint32_t *)addr;
}

HAL_StatusTypeDef BSP_FLASH_WriteBytes(uint32_t addr, const uint8_t *buf, uint32_t len)
{
  uint32_t offset;
  HAL_StatusTypeDef status;

  if (len == 0U)
  {
    return HAL_OK;
  }

  if ((buf == NULL) || (BSP_FLASH_IsRangeValid(addr, len) == 0U))
  {
    return HAL_ERROR;
  }

  for (offset = 0U; offset < len; offset += 4U)
  {
    uint32_t word = 0xFFFFFFFFU;
    uint32_t copy_len = ((len - offset) >= 4U) ? 4U : (len - offset);
    (void)memcpy(&word, &buf[offset], copy_len);
    status = BSP_FLASH_WriteWord(addr + offset, word);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  return HAL_OK;
}

HAL_StatusTypeDef BSP_FLASH_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len)
{
  if (len == 0U)
  {
    return HAL_OK;
  }

  if ((buf == NULL) || (BSP_FLASH_IsRangeValid(addr, len) == 0U))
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
