# STM32C593RGT6 底盘工程文档

底盘 + 机械臂控制工程，固件在 `Robot_Chassis_Arm/`，CubeMX2 工程在 `Robot_Chassis_Arm_cmake/`。
写代码前先读 [代码架构与编码规范](代码架构.md)；通用 C 风格、注释格式和行为对比工具见 [embedded-coding-standard](../.agents/skills/embedded-coding-standard/SKILL.md)。

## 文档地图

| 文档 | 什么时候读 |
|---|---|
| [代码架构.md](代码架构.md) | 分层、目录职责、C 语言 OOP、设备接口、任务/数据流、并发、单位、新增代码检查清单 |
| [外设及硬件映射.md](外设及硬件映射.md) | 外设/引脚/连接器/跳线、板级参数、CubeMX 重新生成检查清单、BSP 边界 |
| [项目开发环境配置.md](项目开发环境配置.md) | 工具链、构建命令、烧写、格式化、已知环境问题 |
| [待确认问题.md](待确认问题.md) | 当前未决问题、代码约束和台架验证清单 |
| [电机协议_ZDT_X.md](电机协议_ZDT_X.md) | ZDT Emm/X 帧格式、CAN 映射、单位换算和台架检查 |
| [IMU协议_ATK.md](IMU协议_ATK.md) | ATK-MS601M 帧格式、校验、角度/角速度/加速度解析 |
| [上位机遥控协议.md](上位机遥控协议.md) | 上位机下行命令、模式、心跳、反馈帧与当前固件实现 |

## 快速构建

```powershell
cd Robot_Chassis_Arm_cmake
cmake --preset debug_GCC_STM32C593RGT6
cmake --build --preset debug_GCC_STM32C593RGT6
```

产物：`Robot_Chassis_Arm_cmake/build/debug_GCC_STM32C593RGT6/Robot_Chassis_Arm.elf`。
**注意**：`CMakeLists.txt`、`CMakePresets.json`、`cmake/` 和 `generated/` 当前是 CubeMX2 生成物且未纳入 Git；换机或 clean clone 后需先用 CubeMX2 打开 `Robot_Chassis_Arm.ioc2` 重新生成，或另行恢复这些文件。

## 维护约定

1. 代码是实现的唯一事实来源；本目录只维护当前有效的规范、接口和待确认事项，不写逐次变更流水账，历史看 Git。
2. 架构、接口、协议、板级映射或构建方式变化时，同步更新对应文档；纯 bugfix 或实现细节不新增专题文档。
3. 新增“不知道”先写 [待确认问题.md](待确认问题.md)；新增源文件/目录必须登记到 `Robot_Chassis_Arm/7_cmake/user.cmake`。
4. `generated/`、厂商 HAL/CMSIS、FreeRTOS 和 FreeRTOS-Plus-CLI 第三方代码不按本项目风格改写。
5. 只有 `4_bsp/board_config.h` 与 `4_bsp/board_init.c` 放板级映射；底盘几何放 `2_service/chassis/chassis_config.h`；控制参数放对应 `*_config.h`。
