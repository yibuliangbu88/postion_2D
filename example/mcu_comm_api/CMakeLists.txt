cmake_minimum_required(VERSION 3.5)
project(mcu_comm_api C)

add_library(mcu_comm_api STATIC
  src/usb_comm_api.c
  src/can_comm_api.c
  src/uart_comm_api.c
)

target_include_directories(mcu_comm_api PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
