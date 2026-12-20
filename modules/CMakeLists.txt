target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/DR16/dr16.c
    ${CMAKE_CURRENT_LIST_DIR}/vt13/vt13.c
    ${CMAKE_CURRENT_LIST_DIR}/dm_imu/imu_can.c
    # ${CMAKE_CURRENT_LIST_DIR}/dm_imu/imu_rs485.c  # 备用保留，默认不参与编译与调用
    ${CMAKE_CURRENT_LIST_DIR}/bmi088/bmi088.c
    ${CMAKE_CURRENT_LIST_DIR}/bmi088/imu_onboard.c
    ${CMAKE_CURRENT_LIST_DIR}/vision/vision_link.c
    ${CMAKE_CURRENT_LIST_DIR}/motor/dj_motor/dj_motor_drv.c
    ${CMAKE_CURRENT_LIST_DIR}/motor/dj_motor/dj_motor_ctrl.c
    ${CMAKE_CURRENT_LIST_DIR}/motor/dm_motor/dm_motor_drv.c
    ${CMAKE_CURRENT_LIST_DIR}/motor/dm_motor/dm_motor_ctrl.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/DR16
    ${CMAKE_CURRENT_LIST_DIR}/vt13
    ${CMAKE_CURRENT_LIST_DIR}/dm_imu
    ${CMAKE_CURRENT_LIST_DIR}/bmi088
    ${CMAKE_CURRENT_LIST_DIR}/vision
    ${CMAKE_CURRENT_LIST_DIR}/motor/dj_motor
    ${CMAKE_CURRENT_LIST_DIR}/motor/dm_motor
)
