set(_app_sources
    ${CMAKE_CURRENT_LIST_DIR}/can_device/can_device.c
)

target_sources(${PROJECT_NAME} PRIVATE ${_app_sources})

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/can_device
)
