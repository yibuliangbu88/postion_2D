#include "board_native.h"
#include "message_app.h"
#include <stdint.h>

int Rcv_DealData(void)
{
  uint8_t line[128];
  uint16_t len = 0U;

  if (Hardware_Uart1ReadLine(line, &len, (uint16_t)sizeof(line)) != 0)
  {
    MessageApp_OnUartRx(line, len);
    return 1;
  }

  return 0;
}

void can2_filter_init(void)
{
}

uint32_t App_RtosGetRunTimeCounterValue(void)
{
  return Board_GetTickMs();
}
