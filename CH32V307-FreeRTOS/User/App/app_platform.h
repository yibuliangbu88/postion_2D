#ifndef APP_PLATFORM_H
#define APP_PLATFORM_H

#include "ch32v30x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include <stdint.h>

typedef enum
{
  APP_OK = 0U,
  APP_ERROR = 1U,
  APP_BUSY = 2U,
  APP_TIMEOUT = 3U
} app_status_t;

#define APP_MAX_DELAY (0xFFFFFFFFU)

#define SPI_DATASIZE_8BIT             (8U)
#define SPI_DATASIZE_16BIT            (16U)
#define SPI_POLARITY_LOW              (0U)
#define SPI_POLARITY_HIGH             (1U)
#define SPI_PHASE_1EDGE               (0U)
#define SPI_PHASE_2EDGE               (1U)
#define SPI_BAUDRATEPRESCALER_2       (2U)
#define SPI_BAUDRATEPRESCALER_4       (4U)
#define SPI_BAUDRATEPRESCALER_8       (8U)
#define SPI_BAUDRATEPRESCALER_16      (16U)
#define SPI_BAUDRATEPRESCALER_32      (32U)
#define SPI_BAUDRATEPRESCALER_64      (64U)
#define SPI_BAUDRATEPRESCALER_128     (128U)
#define SPI_BAUDRATEPRESCALER_256     (256U)

typedef struct
{
  uint32_t StdId;
  uint32_t ExtId;
  uint32_t IDE;
  uint32_t RTR;
  uint32_t DLC;
  uint32_t IdType;
  uint32_t Identifier;
  uint32_t DataLength;
} app_can_rx_header_t;


#endif
