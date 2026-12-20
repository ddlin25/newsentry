# 遥控控制解算后端二选一：DR16（默认，与原 sentry 一致）或 VT13
# 切换方式：cmake --preset Debug -DSENTRY_RC_BACKEND=VT13
set(SENTRY_RC_BACKEND "DR16" CACHE STRING "Control backend: DR16 or VT13")
set_property(CACHE SENTRY_RC_BACKEND PROPERTY STRINGS DR16 VT13)

if(SENTRY_RC_BACKEND STREQUAL "VT13")
    set(_calculate_sources
        ${CMAKE_CURRENT_LIST_DIR}/vt13_calculate/chassis_control_vt13/chassis_control.c
        ${CMAKE_CURRENT_LIST_DIR}/vt13_calculate/gimbal_control_vt13/gimbal_control.c
        ${CMAKE_CURRENT_LIST_DIR}/vt13_calculate/shoot_control_vt13/shoot_control.c
    )
    set(_calculate_include_dirs
        ${CMAKE_CURRENT_LIST_DIR}/vt13_calculate/chassis_control_vt13
        ${CMAKE_CURRENT_LIST_DIR}/vt13_calculate/gimbal_control_vt13
        ${CMAKE_CURRENT_LIST_DIR}/vt13_calculate/shoot_control_vt13
    )
else()
    set(_calculate_sources
        ${CMAKE_CURRENT_LIST_DIR}/dr16_calculate/chassis_control_dr16/chassis_auto.c
        ${CMAKE_CURRENT_LIST_DIR}/dr16_calculate/chassis_control_dr16/chassis_control.c
        ${CMAKE_CURRENT_LIST_DIR}/dr16_calculate/gimbal_control_dr16/gimbal_auto.c
        ${CMAKE_CURRENT_LIST_DIR}/dr16_calculate/gimbal_control_dr16/gimbal_control.c
        ${CMAKE_CURRENT_LIST_DIR}/dr16_calculate/shoot_control_dr16/shoot_control.c
    )
    set(_calculate_include_dirs
        ${CMAKE_CURRENT_LIST_DIR}/dr16_calculate/chassis_control_dr16
        ${CMAKE_CURRENT_LIST_DIR}/dr16_calculate/gimbal_control_dr16
        ${CMAKE_CURRENT_LIST_DIR}/dr16_calculate/shoot_control_dr16
    )
endif()

target_sources(${PROJECT_NAME} PRIVATE ${_calculate_sources})
target_include_directories(${PROJECT_NAME} PRIVATE ${_calculate_include_dirs})
