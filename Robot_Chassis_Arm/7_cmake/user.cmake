# 用户代码清单
#
# 位置：与 CubeMX 工程目录 Robot_Chassis_Arm_cmake/ 平级。
# 用法：在 Robot_Chassis_Arm_cmake/CMakeLists.txt 末尾加一行
#     include(${CMAKE_CURRENT_SOURCE_DIR}/../Robot_Chassis_Arm/7_cmake/user.cmake)

set(USER_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)

# 源文件：按目录逐个登记，不递归、不用 GLOB
set(USER_SOURCES
    # app
    ${USER_ROOT}/1_app/app_init.c
    ${USER_ROOT}/1_app/topics/topics.c
    ${USER_ROOT}/1_app/tasks/control_task.c
    ${USER_ROOT}/1_app/tasks/command_task.c
    # service
    ${USER_ROOT}/2_service/motion/motion.c
    ${USER_ROOT}/2_service/motion/motion_traj.c
    ${USER_ROOT}/2_service/chassis/chassis_control.c
    ${USER_ROOT}/2_service/chassis/chassis_odometry.c
    ${USER_ROOT}/2_service/time/time_service.c
    ${USER_ROOT}/2_service/pubsub/pubsub.c
    # common / error
    # ${USER_ROOT}/5_common/error/error_code.c
    # common / general
    # ${USER_ROOT}/5_common/general/xxx.c
    ${USER_ROOT}/5_common/general/buffer/ring_buffer.c
    ${USER_ROOT}/5_common/general/buffer/double_buffer.c
    # common / protocol
    ${USER_ROOT}/5_common/protocal/host_protocol.c
    # common / algorithm
    ${USER_ROOT}/5_common/algorithm/mecanum/mecanum_kinematics.c
    ${USER_ROOT}/5_common/algorithm/pid.c
    # ${USER_ROOT}/5_common/algorithm/filter.c
    # common / filter
    ${USER_ROOT}/5_common/filter/kalman.c
    ${USER_ROOT}/5_common/filter/lowpass.c
    # common / message
    # middleware（6_middleware）：FreeRTOS-Plus-CLI 命令行解释器
    ${USER_ROOT}/6_middleware/freertos_cli/FreeRTOS_CLI.c
    # middleware（6_middleware）：SystemView / RTT 调试可视化（SEGGER 官方源码）
    ${USER_ROOT}/6_middleware/systemview/RTT/SEGGER_RTT.c
    ${USER_ROOT}/6_middleware/systemview/RTT/SEGGER_RTT_ASM_ARMv7M.S
    ${USER_ROOT}/6_middleware/systemview/SYSVIEW/SEGGER_SYSVIEW.c
    ${USER_ROOT}/6_middleware/systemview/FreeRTOS11/SEGGER_SYSVIEW_FreeRTOS.c
    ${USER_ROOT}/6_middleware/systemview/FreeRTOS11/SEGGER_SYSVIEW_Config_FreeRTOS.c
    # driver
    ${USER_ROOT}/8_driver/can/can.c
    # device
    ${USER_ROOT}/3_device/device_handles.c
    ${USER_ROOT}/3_device/motor/motor.c
    ${USER_ROOT}/3_device/motor/motor_can.c
    ${USER_ROOT}/3_device/motor/motor_stepper_zdt_emm.c
    ${USER_ROOT}/3_device/motor/motor_stepper_zdt_x.c
    ${USER_ROOT}/3_device/imu/imu.c
    ${USER_ROOT}/3_device/imu/imu_atk.c
    ${USER_ROOT}/3_device/host_link/host_link.c
    ${USER_ROOT}/3_device/host_link/host_link_can.c
    # bsp
    ${USER_ROOT}/4_bsp/board_init.c
)

set(USER_INCLUDE_DIRS
    ${USER_ROOT}/1_app
    ${USER_ROOT}/1_app/messages
    ${USER_ROOT}/1_app/topics
    ${USER_ROOT}/1_app/tasks
    ${USER_ROOT}/2_service/motion
    ${USER_ROOT}/2_service/chassis
    ${USER_ROOT}/2_service/time
    ${USER_ROOT}/2_service/pubsub
    ${USER_ROOT}/5_common/error
    ${USER_ROOT}/5_common/general
    ${USER_ROOT}/5_common/general/buffer
    ${USER_ROOT}/5_common/general/math/math_utils
    ${USER_ROOT}/5_common/protocal
    ${USER_ROOT}/5_common/algorithm
    ${USER_ROOT}/5_common/algorithm/mecanum
    ${USER_ROOT}/5_common/filter
    ${USER_ROOT}/6_middleware/freertos_cli
    ${USER_ROOT}/6_middleware/systemview/Config
    ${USER_ROOT}/6_middleware/systemview/RTT
    ${USER_ROOT}/6_middleware/systemview/SYSVIEW
    ${USER_ROOT}/6_middleware/systemview/FreeRTOS11
    ${USER_ROOT}/8_driver/can
    ${USER_ROOT}/3_device
    ${USER_ROOT}/3_device/motor
    ${USER_ROOT}/3_device/imu
    ${USER_ROOT}/3_device/host_link
    ${USER_ROOT}/4_bsp
)

if(USER_SOURCES)
    target_sources(${PROJECT_NAME} PRIVATE ${USER_SOURCES})
endif()

target_include_directories(${PROJECT_NAME} PRIVATE ${USER_INCLUDE_DIRS})

# FreeRTOS-Plus-CLI（6_middleware）需要的配置宏：输出缓冲区大小
# FreeRTOSConfig.h 是 CubeMX2 生成物、里面没有这个宏，所以在这里以编译定义补上
target_compile_definitions(${PROJECT_NAME} PRIVATE configCOMMAND_INT_MAX_OUTPUT_SIZE=128)
