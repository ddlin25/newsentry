set(_task_sources
    ${CMAKE_CURRENT_LIST_DIR}/dr16_task/dr16_task.c
    ${CMAKE_CURRENT_LIST_DIR}/vt13_task/vt13_task.c
    ${CMAKE_CURRENT_LIST_DIR}/imu_can_task/imu_can_task.c
    ${CMAKE_CURRENT_LIST_DIR}/imu_onboard_task/imu_onboard_task.c
    # ${CMAKE_CURRENT_LIST_DIR}/imu_485_task/imu_485_task.c  # 备用保留，默认不参与编译与调用
    ${CMAKE_CURRENT_LIST_DIR}/vision_task/vision_task.c
    ${CMAKE_CURRENT_LIST_DIR}/chassis_task/chassis_task.c
    ${CMAKE_CURRENT_LIST_DIR}/gimbal_task/gimbal_task.c
    ${CMAKE_CURRENT_LIST_DIR}/shoot_task/shoot_task.c
)

target_sources(${PROJECT_NAME} PRIVATE ${_task_sources})

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/dr16_task
    ${CMAKE_CURRENT_LIST_DIR}/vt13_task
    ${CMAKE_CURRENT_LIST_DIR}/imu_can_task
    ${CMAKE_CURRENT_LIST_DIR}/imu_onboard_task
    # ${CMAKE_CURRENT_LIST_DIR}/imu_485_task
    ${CMAKE_CURRENT_LIST_DIR}/vision_task
    ${CMAKE_CURRENT_LIST_DIR}/chassis_task
    ${CMAKE_CURRENT_LIST_DIR}/gimbal_task
    ${CMAKE_CURRENT_LIST_DIR}/shoot_task
)
