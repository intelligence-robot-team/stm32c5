---
name: embedded-cstyle
description: 用于生成、修改、审查或重构嵌入式固件项目的 C 代码（STM32、GD32、ESP32、FreeRTOS、裸机、驱动开发、机器人）。强制执行命名、类型、函数、变量、宏、头文件、内存、并发、错误处理和文档等工程编码规范。检查 AI 常犯的错误：使用全局变量和魔数、遗漏 static/const、滥用 volatile、忽略返回值、未判空，以及在业务逻辑中调用 HAL。
---

# 嵌入式 C 编码风格

## 目的

本技能定义嵌入式固件项目必须遵守的编码规范。

目标：

- 可读性
- 可维护性
- 可移植性
- 安全性
- 行为确定性

本风格借鉴 MISRA-C、Linux 内核编码风格、AUTOSAR C 指南和 STM32 固件最佳实践，并按中小型嵌入式项目的实际需要调整，不要求严格照搬。

生成、修改、审查或重构 C 代码时均适用本技能。

权衡时的优先级：**安全性 > 确定性 > 可维护性 > 可读性**。


## 1. 命名规则

### 1. 类型命名

**注意：必须用typedef另别名，禁止用`struct xxx`等作为数据类型传入**

- 数据类型
格式：`typename_t`

要求：
```c
Motor_t
Imu_t
Pid_t
Uart_Config_t
```
禁止出现如下声明：
```c
typedef struct Motor_StepperZDT_Emm Motor_StepperZDT_Emm;
```

- 枚举类型
格式：`typename_m`

要求：
```
Motor_m
Imu_m
```
禁止：
```
Motor
IMU
```

### 2. 函数命名

格式：`Module_Action()`，首字母大写，下划线分隔，每个词都隔开。

要求：

```c
Motor_Init()
Motor_Set_Speed()
Imu_Read()
Pid_Update()
```

禁止：

```c
InitMotor()
ReadIMU()
PID()
```

内部函数（文件作用域）均为小写，必须声明为 `static`：

```c
static void motor_update(void);
```

### 3. 宏命名

格式：`MODULE_DESCRIPTION`，大写，下划线分隔。

要求：

```c
MOTOR_MAX_SPEED_RPM
UART_RX_BUFFER_SIZE
PID_DEFAULT_KP
```

禁止：

```c
MaxSpeed
bufferSize
```

### 4. 变量命名

**注意：全部为小写**
- 静态变量：格式为s_xxxx_xxxx

要求：
`s_motors`
- 全局变量：格式为g_xxxx_xxxx
- 局部变量：小写下划线

## 2. 类型规则

始终使用 `<stdint.h>` 中的固定位宽类型。

禁止：

```c
int
short
long
unsigned
```

要求：

```c
uint8_t
uint16_t
uint32_t
int8_t
int16_t
int32_t
```

布尔值必须使用 `<stdbool.h>`：

```c
#include <stdbool.h>

bool ready;
```

禁止用以下类型代替布尔类型：

```c
u8 flag;
uint8_t status;
```

## 3. 变量规则

### 1. 全局变量

禁止普通全局变量：

```c
int speed;  // 禁止
```

允许文件私有的静态变量，但注意不要随意创建静态变量：

```c
static int32_t speed;  // 允许
```

跨模块访问必须通过接口函数：

```c
motor_get_speed()  // 正确
```

不得使用：

```c
extern int speed;  // 禁止
```

允许初始化时写入一次、运行期只读的句柄表

### 2. 优先使用 `const`

不可变数据必须声明为 `const`：

```c
static const uint8_t crc_table[256];
static const float pid_gains[3] = {1.0f, 0.1f, 0.05f};
```

### 3. 限制使用 `volatile`

`volatile` 仅可用于：

- 与 ISR 共享的变量
- DMA 状态变量
- 内存映射的外设寄存器
- 以及相关频繁切换任务的场景

```c
volatile bool uart_rx_done;  // 正确
```

普通变量禁止使用：

```c
volatile int count;  // 禁止
```

## 4. 函数规则

### 1. 参数校验

指针参数解引用前必须判空：

```c
if (ptr == NULL) {
    return ERR_INVALID_PARAM;
}
```

禁止：

```c
ptr->data = 1;  // 未判空
```

### 2. 返回值检查

调用方必须检查返回值：

```c
ret = uart_write(...);
if (ret != ERR_OK) {
    return ret;
}
```

禁止：

```c
uart_write(...);  // 忽略返回值
```

## 5. 宏规则

### 1. 禁止魔数

禁止：

```c
if (speed > 123)
```
简单的数字除外，如：初始化设为0，设数组下标取数据，数据右移动8位等等
要求：

```c
#define MOTOR_MAX_SPEED_RPM (123U)

if (speed > MOTOR_MAX_SPEED_RPM)
```

### 2. 宏体加括号

禁止：

```c
#define MAX_SPEED 100 + 20
```

要求：

```c
#define MAX_SPEED (120U)
```

## 6. 头文件规则

### 1. 防止重复包含

每个头文件必须使用以下方式之一：

```c
#ifndef MOTOR_H
#define MOTOR_H

// ...

#endif /*MOTOR_H */
```

或：

```c
#pragma once
```

### 2. 尽量减少头文件依赖

头文件中优先使用前向声明，少用 `#include`：

而非：

```c
#include "a.h"
#include "b.h"
#include "c.h"
#include "d.h"
```

## 7. 内存规则

### 禁止动态分配

禁止运行时堆分配：

```c
malloc()
calloc()
realloc()
free()
```

改用静态分配：

```c
static uint8_t rx_buffer[256];
```

这样可避免堆碎片和不可预测的分配延迟，这对实时嵌入式系统至关重要。

## 8. 并发规则

### 临界区

多个线程或 ISR 访问的共享资源必须受保护：

```c
osMutexAcquire(mutex_id, timeout);
// ... 访问共享资源 ...
osMutexRelease(mutex_id);
```

或：

```c
taskENTER_CRITICAL();
// ... 访问共享资源 ...
taskEXIT_CRITICAL();
```

## 9. 错误处理规则

### 统一错误码

全项目使用统一的错误枚举，不用魔数作返回值
禁止：

```c
return -1;
return -2;
return -3;
```

## 验证清单

生成或审查代码后，确认：

- [ ] 使用 `<stdint.h>` 类型，不直接使用 `int`、`short`、`long`、`unsigned`
- [ ] 布尔值使用 `<stdbool.h>`
- [ ] 内部函数声明为 `static`
- [ ] 指针解引用前均已检查
- [ ] 未忽略返回值
- [ ] 运行时不使用 `malloc`/`free`
- [ ] 无魔数，所有常量均为具名宏
- [ ] 宏体已加括号
- [ ] 尽量少用全局变量，跨模块通过函数访问
- [ ] 不可变数据均使用 `const`
- [ ] `volatile` 仅用于 ISR、DMA 或寄存器相关变量
- [ ] 命名遵循 `typename_t`、`MACRO_NAME` 约定
- [ ] 公开接口有 Doxygen 文档注释块

## 自动修复策略

发现违规时：

1. **报告**违规项，注明文件和行号
2. **说明**对嵌入式系统的影响（安全性、确定性或可移植性风险）
3. **就地给出**修正后的代码
4. 若修复只需机械替换，则自动**重构**

修复优先级：

```
安全性 > 确定性 > 可维护性 > 可读性
```
