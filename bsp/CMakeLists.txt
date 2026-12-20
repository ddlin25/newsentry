target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/bsp_can/bsp_can.c
    ${CMAKE_CURRENT_LIST_DIR}/bsp_uart/bsp_uart.c
    ${CMAKE_CURRENT_LIST_DIR}/bsp_usb/bsp_usb.c
    ${CMAKE_CURRENT_LIST_DIR}/bsp_gpio/bsp_gpio.c
    ${CMAKE_CURRENT_LIST_DIR}/bsp_led/bsp_led.c
    ${CMAKE_CURRENT_LIST_DIR}/dwt/bsp_dwt.c
    ${CMAKE_CURRENT_LIST_DIR}/log/bsp_log.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/bsp_can
    ${CMAKE_CURRENT_LIST_DIR}/bsp_uart
    ${CMAKE_CURRENT_LIST_DIR}/bsp_usb
    ${CMAKE_CURRENT_LIST_DIR}/bsp_gpio
    ${CMAKE_CURRENT_LIST_DIR}/bsp_led
    ${CMAKE_CURRENT_LIST_DIR}/dwt
    ${CMAKE_CURRENT_LIST_DIR}/log
)
