#ifndef MCU_COMM_API_COMMON_H
#define MCU_COMM_API_COMMON_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define COMM_API_OK            (0)
#define COMM_API_ERR_ARG       (-1)
#define COMM_API_ERR_PORT      (-2)
#define COMM_API_ERR_TIMEOUT   (-3)
#define COMM_API_ERR_IO        (-4)
#define COMM_API_ERR_FILTER    (-5)

#ifdef __cplusplus
}
#endif

#endif  /* MCU_COMM_API_COMMON_H */
