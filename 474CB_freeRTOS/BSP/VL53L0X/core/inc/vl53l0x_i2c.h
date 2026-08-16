#ifndef __VL53L0_I2C_H
#define __VL53L0_I2C_H

#include <stdint.h>

#define STATUS_OK       0x00U
#define STATUS_FAIL     0x01U

uint8_t VL53L0X_write_byte(uint8_t address, uint8_t index, uint8_t data);
uint8_t VL53L0X_write_word(uint8_t address, uint8_t index, uint16_t data);
uint8_t VL53L0X_write_dword(uint8_t address, uint8_t index, uint32_t data);
uint8_t VL53L0X_write_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint16_t count);
uint8_t VL53L0X_read_byte(uint8_t address, uint8_t index, uint8_t *pdata);
uint8_t VL53L0X_read_word(uint8_t address, uint8_t index, uint16_t *pdata);
uint8_t VL53L0X_read_dword(uint8_t address, uint8_t index, uint32_t *pdata);
uint8_t VL53L0X_read_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint16_t count);

#endif /* __VL53L0_I2C_H */
