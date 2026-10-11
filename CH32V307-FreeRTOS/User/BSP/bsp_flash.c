#include "bsp_flash.h"
#include "ch32v30x_flash.h"
#include "ch32v30x_rcc.h"
#include <string.h>


volatile uint32_t g_bsp_flash_erase_try_count = 0U;
volatile uint32_t g_bsp_flash_erase_ok_count = 0U;
volatile uint32_t g_bsp_flash_write_try_count = 0U;
volatile uint32_t g_bsp_flash_write_ok_count = 0U;
volatile uint32_t g_bsp_flash_error_count = 0U;
volatile uint32_t g_bsp_flash_last_status = (uint32_t)FLASH_COMPLETE;
volatile uint32_t g_bsp_flash_last_statr = 0U;
volatile uint32_t g_bsp_flash_last_addr = 0U;
volatile uint32_t g_bsp_flash_last_data = 0U;
volatile uint32_t g_bsp_flash_last_readback = 0U;

uint8_t BSP_FLASH_IsAddrValid(uint32_t addr)
{
  return (addr >= BSP_FLASH_START_ADDR && addr <= BSP_FLASH_END_ADDR) ? 1U : 0U;
}

uint8_t BSP_FLASH_IsWordErased(uint32_t word)
{
  return ((word == BSP_FLASH_ERASED_WORD) || (word == 0xFFFFFFFFU)) ? 1U : 0U;
}

uint32_t BSP_FLASH_ReadWord(uint32_t addr)
{
  return BSP_FLASH_IsAddrValid(addr) ? (*(const uint32_t *)addr) : 0xFFFFFFFFU;
}

app_status_t BSP_FLASH_EraseByAddr(uint32_t start_addr, uint32_t end_addr)
{
  uint32_t page_addr;
  uint32_t irq_state;
  FLASH_Status status = FLASH_COMPLETE;

  if ((start_addr > end_addr) ||
      (BSP_FLASH_IsAddrValid(start_addr) == 0U) ||
      (BSP_FLASH_IsAddrValid(end_addr) == 0U) ||
      ((start_addr & (BSP_FLASH_PAGE_SIZE - 1U)) != 0U))
  {
    g_bsp_flash_last_status = 0xFFFFFFFEU;
    g_bsp_flash_last_addr = start_addr;
    g_bsp_flash_error_count++;
    return APP_ERROR;
  }

  g_bsp_flash_erase_try_count++;
  g_bsp_flash_last_addr = start_addr;
  irq_state = __get_MSTATUS();
  __disable_irq();

  /* EVT requires HCLK/2 when SYSCLK is above 120 MHz. */
  RCC_HCLKConfig(RCC_SYSCLK_Div2);
  FLASH_Access_Clock_Cfg(FLASH_Access_SYSTEM_HALF);
  FLASH_Unlock();
  FLASH_ClearFlag(FLASH_FLAG_BSY | FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);

  for (page_addr = start_addr; page_addr <= end_addr; page_addr += BSP_FLASH_PAGE_SIZE)
  {
    status = FLASH_ErasePage(page_addr);
    g_bsp_flash_last_status = (uint32_t)status;
    g_bsp_flash_last_statr = FLASH->STATR;
    if (status != FLASH_COMPLETE)
    {
      g_bsp_flash_last_addr = page_addr;
      break;
    }
  }

  FLASH_Lock();
  RCC_HCLKConfig(RCC_SYSCLK_Div1);
  __set_MSTATUS(irq_state);

  if (status != FLASH_COMPLETE)
  {
    g_bsp_flash_error_count++;
    return APP_ERROR;
  }

  for (page_addr = start_addr; page_addr <= end_addr; page_addr += 4U)
  {
    uint32_t readback = *(const uint32_t *)page_addr;
    if (BSP_FLASH_IsWordErased(readback) == 0U)
    {
      g_bsp_flash_last_status = 0xFFFFFFFCU;
      g_bsp_flash_last_addr = page_addr;
      g_bsp_flash_last_readback = readback;
      g_bsp_flash_error_count++;
      return APP_ERROR;
    }
  }

  g_bsp_flash_last_readback = BSP_FLASH_ReadWord(start_addr);
  g_bsp_flash_erase_ok_count++;
  return APP_OK;
}

app_status_t BSP_FLASH_WriteWord(uint32_t addr, uint32_t data)
{
  FLASH_Status status;
  uint32_t irq_state;

  if ((addr & 3U) != 0U || BSP_FLASH_IsAddrValid(addr) == 0U)
  {
    g_bsp_flash_last_status = 0xFFFFFFFDU;
    g_bsp_flash_last_addr = addr;
    g_bsp_flash_last_data = data;
    g_bsp_flash_error_count++;
    return APP_ERROR;
  }

  if (BSP_FLASH_IsWordErased(*(const uint32_t *)addr) == 0U)
  {
    g_bsp_flash_last_status = 0xFFFFFFFBU;
    g_bsp_flash_last_addr = addr;
    g_bsp_flash_last_data = data;
    g_bsp_flash_last_readback = *(const uint32_t *)addr;
    g_bsp_flash_error_count++;
    return APP_ERROR;
  }

  g_bsp_flash_write_try_count++;
  g_bsp_flash_last_addr = addr;
  g_bsp_flash_last_data = data;
  irq_state = __get_MSTATUS();
  __disable_irq();
  RCC_HCLKConfig(RCC_SYSCLK_Div2);
  FLASH_Access_Clock_Cfg(FLASH_Access_SYSTEM_HALF);
  FLASH_Unlock();
  FLASH_ClearFlag(FLASH_FLAG_BSY | FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
  status = FLASH_ProgramWord(addr, data);
  g_bsp_flash_last_status = (uint32_t)status;
  g_bsp_flash_last_statr = FLASH->STATR;
  if (status != FLASH_COMPLETE)
  {
    g_bsp_flash_error_count++;
    FLASH_Lock();
    RCC_HCLKConfig(RCC_SYSCLK_Div1);
    __set_MSTATUS(irq_state);
    return APP_ERROR;
  }
  FLASH_Lock();
  RCC_HCLKConfig(RCC_SYSCLK_Div1);
  __set_MSTATUS(irq_state);
  g_bsp_flash_last_readback = *(const uint32_t *)addr;
  if (g_bsp_flash_last_readback != data)
  {
    g_bsp_flash_error_count++;
    return APP_ERROR;
  }

  g_bsp_flash_write_ok_count++;
  return APP_OK;
}

app_status_t BSP_FLASH_WriteBytes(uint32_t addr,
                                       const uint8_t *buf,
                                       uint32_t len)
{
  uint32_t i;
  if ((buf == NULL) || (BSP_FLASH_IsAddrValid(addr) == 0U) ||
      (len > (BSP_FLASH_END_ADDR - addr + 1U)))
  {
    return APP_ERROR;
  }
  for (i = 0U; i < len; i += 4U)
  {
    uint32_t word = BSP_FLASH_ERASED_WORD;
    uint32_t copy_len = (len - i >= 4U) ? 4U : (len - i);
    (void)memcpy(&word, &buf[i], copy_len);
    if (BSP_FLASH_WriteWord(addr + i, word) != APP_OK)
    {
      return APP_ERROR;
    }
  }
  return APP_OK;
}

app_status_t BSP_FLASH_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len)
{
  if ((buf == NULL) || (BSP_FLASH_IsAddrValid(addr) == 0U) ||
      (len > (BSP_FLASH_END_ADDR - addr + 1U)))
  {
    return APP_ERROR;
  }
  (void)memcpy(buf, (const void *)addr, len);
  return APP_OK;
}

app_status_t BSP_FLASH_WriteBytesVerify(uint32_t addr,
                                             const uint8_t *buf,
                                             uint32_t len)
{
  uint8_t verify[64];
  uint32_t offset = 0U;
  if ((buf == NULL) || (len > (BSP_FLASH_END_ADDR - addr + 1U)))
  {
    return APP_ERROR;
  }
  if (BSP_FLASH_WriteBytes(addr, buf, len) != APP_OK)
  {
    return APP_ERROR;
  }
  while (offset < len)
  {
    uint32_t part = (len - offset > sizeof(verify)) ? sizeof(verify) : (len - offset);
    if (BSP_FLASH_ReadBytes(addr + offset, verify, part) != APP_OK ||
        memcmp(verify, &buf[offset], part) != 0)
    {
      return APP_ERROR;
    }
    offset += part;
  }
  return APP_OK;
}
