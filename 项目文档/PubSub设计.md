# PubSub 发布订阅模块设计

> 状态：已实现（`5_common/general/pubsub/pubsub.c/.h` + `pubsub_config.h`，2026-12-20）。
> 模块只提供通用 Topic、Subscriber 和广播机制，不依赖应用消息类型。项目级 Topic 与消息分别由 `1_app/topics/` 和 `1_app/messages/` 管理。

## 1. 目标与边界

- 在 `5_common/general/pubsub/` 提供可复用的 C 语言发布订阅模块（不依赖本项目，按 common 规则归入 `general/`）。
- 每个 Subscriber 持有独立 FreeRTOS Queue。同一 Topic 的订阅者可设置不同队列长度与策略。
- 第一版使用按值传递和静态内存，不实现消息池、引用计数或消息所有权管理。
- PubSub 不负责遥控/导航仲裁、业务决策、消息解析或 Dispatcher 任务。
- 第一版 API 仅允许任务上下文调用，不允许从 ISR 调用。
- Topic 与订阅关系在启动前完成初始化，运行期间不动态增删 Subscriber。

## 2. 模块结构与依赖

```text
5_common/general/pubsub/
├── pubsub.c
├── pubsub.h
└── pubsub_config.h

1_app/
├── topics/
│   ├── topics.c
│   └── topics.h
├── messages/
│   ├── motion_cmd.h
│   ├── chassis_feedback.h
│   └── remote_cmd.h
└── tasks/
    ├── control_task.c/.h
    └── command_task.c/.h
```

依赖方向为 `1_app → 5_common/general/pubsub → FreeRTOS`。`pubsub` 只 include C 标准库/FreeRTOS 与自身头文件，不 include `1_app`、`2_service`、`3_device`、`4_bsp` 或具体消息头文件（符合 common 的“不依赖上层用户文件”判定）。

## 3. 策略与数据结构

`PUBSUB_MAX_SUBSCRIBERS` 在 `pubsub_config.h` 配置，默认建议为 8。Topic 的 Subscriber 指针表固定容量，便于预估 RAM。

```c
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "pubsub_config.h"
#include <stddef.h>
#include <stdint.h>

typedef enum
{
    PUBSUB_FIFO = 0,
    PUBSUB_LATEST
} PubSubPolicy_m;

typedef struct PubSubTopic PubSubTopic_t;
typedef struct PubSubSubscriber PubSubSubscriber_t;

struct PubSubSubscriber
{
    QueueHandle_t queue;       /* 订阅后非 NULL，也用作“已订阅”标志 */
    StaticQueue_t queue_ctrl;  /* 静态 Queue 控制块 */
    PubSubPolicy_m policy;     /* FIFO 或 LATEST */
};

struct PubSubTopic
{
    size_t msg_size;
    PubSubSubscriber_t *subs[PUBSUB_MAX_SUBSCRIBERS];
    UBaseType_t sub_count;
    SemaphoreHandle_t lock;    /* 发布锁，NULL 表示未初始化 */
    StaticSemaphore_t lock_ctrl;
};
```

`PubSubTopic_t` 保存消息大小、订阅表、发布锁及静态控制块，不缓存业务消息。`PubSubSubscriber_t` 只保留订阅后仍需要的内容：队列句柄、静态控制块和投递策略。队列长度、消息大小和存储区只在 `PubSub_Subscribe()` 中用于校验和创建，创建成功后由 FreeRTOS 保存，不再重复存放。

类型名沿用 `PubSubTopic_t` / `PubSubSubscriber_t`，函数名使用 `PubSub_` 前缀以标明所属模块；项目业务层的实例名使用 `g_topic_*` / `g_sub_*`。

调用方提供 Queue 的数据存储区。其容量至少为 `queue_len × topic->msg_size` 字节，且生命周期必须覆盖 Subscriber 的整个使用期。静态 Queue 创建需要控制块和消息数据区两部分内存。

## 4. API

```c
typedef enum
{
    PUBSUB_OK = 0,
    PUBSUB_TIMEOUT,
    PUBSUB_PARTIAL,      /* 部分订阅者成功 */
    PUBSUB_ALL_FAIL,     /* 有订阅者，但全部失败 */
    PUBSUB_NO_SUBS,      /* 当前没有订阅者 */
    PUBSUB_ERR_ARG,
    PUBSUB_ERR_UNINIT,
    PUBSUB_ERR_DUP,
    PUBSUB_ERR_FULL,
    PUBSUB_ERR_BUF,
    PUBSUB_ERR_LOCK,
    PUBSUB_ERR_CREATE
} PubSubStatus_m;

typedef struct
{
    UBaseType_t total;   /* 订阅者总数 */
    UBaseType_t ok;      /* 投递成功数 */
    UBaseType_t fail;    /* 投递失败数 */
} PubSubResult_t;

PubSubStatus_m PubSub_Topic_Init(PubSubTopic_t *topic, size_t msg_size);

PubSubStatus_m PubSub_Subscribe(
    PubSubTopic_t *topic,
    PubSubSubscriber_t *sub,
    UBaseType_t queue_len,
    PubSubPolicy_m policy,
    uint8_t *buf,
    size_t buf_size);

PubSubStatus_m PubSub_Publish(
    PubSubTopic_t *topic,
    const void *msg,
    TickType_t lock_wait,
    PubSubResult_t *res);

PubSubStatus_m PubSub_Receive(
    PubSubSubscriber_t *sub,
    void *out_msg,
    TickType_t wait);
```

### `PubSub_Topic_Init`

传入 Topic 与非零消息大小，清空订阅表并用 `xSemaphoreCreateMutexStatic()` 创建发布锁。`topic->lock == NULL` 表示尚未初始化。每个 Topic 只初始化一次，须在任务启动前完成。

### `PubSub_Subscribe`

验证参数、策略、队列长度、Topic 容量和存储区大小。`sub->queue != NULL` 表示已经订阅，拒绝重复订阅。使用 `xQueueCreateStatic()` 创建独立 Queue，再将 Subscriber 注册到 Topic。

FIFO 可使用大于零的队列长度。LATEST 必须使用长度 1。检查 `queue_len × msg_size` 计算溢出，并确认存储区容量足够。

### `PubSub_Publish`

验证 Topic 和消息后，用 `xSemaphoreTake()` 获取 Topic 锁。按注册顺序向每个 Subscriber 的 Queue 投递，用 `total/ok/fail` 统计结果，最后释放锁。`lock_wait` 只限制等待其他 Publisher 的锁，不会使 Queue 投递等待。

发布状态含义如下：

| 结果 | 含义 |
|---|---|
| `PUBSUB_OK` | 所有订阅者都收到消息 |
| `PUBSUB_PARTIAL` | 至少一个成功，至少一个失败 |
| `PUBSUB_ALL_FAIL` | 有订阅者，但全部投递失败 |
| `PUBSUB_NO_SUBS` | Topic 当前没有订阅者 |
| `PUBSUB_ERR_LOCK` | 未能在指定时间内取得发布锁，本次未开始广播 |

其他状态表示参数、初始化、容量或创建错误。即使返回部分成功，已成功投递的消息也不会撤回。

### `PubSub_Receive`

`sub->queue == NULL` 时返回 `PUBSUB_ERR_UNINIT`。从指定 Subscriber 的 Queue 接收一条按值复制的消息。`wait=0` 表示立即返回。队列为空且等待超时，返回 `PUBSUB_TIMEOUT`。

## 5. FIFO 和 LATEST

- FIFO 使用 `xQueueSend(queue, message, 0)`。队列满时此次投递失败，结果中 `fail` 加一，不能静默忽略。
- LATEST 使用 `xQueueOverwrite(queue, message)`，队列长度固定为 1。新值覆盖尚未读取的旧值。覆盖视为成功投递。
- 所有发送均零等待。发布锁只序列化 Publisher，不会等待慢订阅者腾出队列空间。

FreeRTOS Queue 按值复制指定 `msg_size` 字节。消息结构体含指针成员时，Queue 只复制指针值，不会深拷贝指向的数据。第一版应优先使用标量和固定长度数组。

Queue 不保存 `message` 参数的地址。`PubSub_Publish()` 在调用期间将消息内容复制进各个 Queue，因此传入局部变量地址是安全的，前提是局部对象在函数调用期间有效。

## 6. 并发与上下文

多个 Publisher 发布同一 Topic 时，由 Topic 互斥锁串行化广播，顺序按成功获取互斥锁的先后确定。FreeRTOS Queue 自带并发保护，发送和接收不再额外套互斥锁。

广播是逐 Queue 投递，不是事务。某个 Subscriber 可能已经收到消息时，其他 Subscriber 仍未收到或最终失败。不同队列满载情况也可能使各订阅者观察到不同的消息集合。LATEST 策略允许跳过中间状态。

订阅表只在启动前修改，因此运行期间发布时无需额外锁定订阅表。注册完成后不得动态增删或销毁 Subscriber。

所有 API 都只能从任务上下文调用。Publisher 互斥锁不能在 ISR 中获取，第一版不提供 `FromISR` 接口。ISR 如需通知应用，应先使用 FreeRTOS ISR-safe 通知机制，再由任务发布。

## 7. 静态内存与配置

本模块使用 FreeRTOS V11.3.1 官方 API，不自行实现 Queue 或 Mutex：

- Queue：`xQueueCreateStatic()`
- Topic 发布锁：`xSemaphoreCreateMutexStatic()`
- FIFO 投递：`xQueueSend(..., 0)`
- LATEST 投递：`xQueueOverwrite()`
- 接收：`xQueueReceive()`

静态 API 需要 `configSUPPORT_STATIC_ALLOCATION=1`。Mutex API 还需要 `configUSE_MUTEXES=1`。FreeRTOS 的 Queue/Mutex 内部机制仍由内核实现，应用只提供静态内存并调用创建 API。工程实际使用 `Robot_Chassis_Arm_cmake/generated/middleware/FreeRTOSConfig.h`：2026-12-20 已将 `configSUPPORT_STATIC_ALLOCATION` 改为 `1U`（`configUSE_MUTEXES=1U` 原已开启），同时按已确认目标将 `configTOTAL_HEAP_SIZE` 置 32768、`configCHECK_FOR_STACK_OVERFLOW` 置 2、`configUSE_MALLOC_FAILED_HOOK` 置 1；CubeMX 重生成后须复核这些宏（见 外设及硬件映射.md 重生成检查清单）。`configKERNEL_PROVIDED_STATIC_MEMORY=1U` 时 Idle/Timer 任务静态内存由内核提供，应用无需实现 `vApplicationGet*TaskMemory`。

本模块不调用 `pvPortMalloc()` 或动态创建 API。静态存储区可直接定义为：

```c
static uint8_t s_chassis_buf[sizeof(ChassisCmd_t)];
static uint8_t s_monitor_buf[8U * sizeof(ChassisCmd_t)];
```

## 8. RAM 估算

Queue 消息数据区精确计算为：

```text
Σ(每个订阅者创建时的 queue_len × Topic.msg_size)
```

总 RAM 还需加上每个 Subscriber 的 `StaticQueue_t`、每个 Topic 的 `StaticSemaphore_t`、Topic 元数据及 `PUBSUB_MAX_SUBSCRIBERS` 个指针。控制块大小由当前 FreeRTOS 配置决定，使用目标编译器测量 `sizeof(StaticQueue_t)`、`sizeof(StaticSemaphore_t)` 和 `sizeof(PubSubTopic_t)`。

例如 `sizeof(ChassisCmd_t)=24` 时，底盘 LATEST 队列长度 1、监控 FIFO 队列长度 8 的消息数据区为 `24 + 8 × 24 = 216` 字节，此外还需两份 Queue 控制块和 Topic 控制块。

## 9. 项目用法

项目里的 Topic / Subscriber 对象是 `topics.c` 的私有 `static` 存储，`topics.h` 只声明初始化和收发函数，不暴露全局对象：

```c
/* app/topics/topics.h */
PubSubStatus_m Topics_Init(void);
PubSubStatus_m Topics_Publish_Motion_Cmd(const MotionCmd_t *cmd,
                                       TickType_t lock_wait, PubSubResult_t *res);
PubSubStatus_m Topics_Receive_Motion_Cmd(MotionCmd_t *out_cmd, TickType_t wait);

/* app/topics/topics.c */
static PubSubTopic_t      g_topic_motion_cmd;
static PubSubSubscriber_t g_sub_motion_cmd;
static uint8_t      s_motion_cmd_buf[sizeof(MotionCmd_t)];

PubSubStatus_m Topics_Init(void)
{
    PubSubStatus_m ret;

    ret = PubSub_Topic_Init(&g_topic_motion_cmd, sizeof(MotionCmd_t));
    if (ret != PUBSUB_OK)
    {
        return ret;
    }

    return PubSub_Subscribe(&g_topic_motion_cmd, &g_sub_motion_cmd,
                            1U, PUBSUB_LATEST,
                            s_motion_cmd_buf, sizeof(s_motion_cmd_buf));
}
```

发布与接收通过本模块导出的函数完成，调用方不接触 Topic / Subscriber 指针：

```c
PubSubResult_t res;
PubSubStatus_m ret = Topics_Publish_Motion_Cmd(
    &cmd, pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS), &res);

if (ret != PUBSUB_OK)
{
    /* 应用层记录或处理投递失败，PubSub 不决定业务恢复策略。 */
}

if (Topics_Receive_Motion_Cmd(&rx_cmd, 0U) == PUBSUB_OK)
{
    Chassis_ProcessCommand(&rx_cmd);
}
```

原 `app_control` 的控制源仲裁已删除。2026-12-24 起 APP 只有两个任务：`command_task` 是统一 `MotionCmd_t`（LATEST）的唯一生产者，`control_task` 是唯一消费者，也是唯一调用 `ChassisControl_Set_Body_Velocity()` 的电机输出者；两者分别通过 `Topics_Publish_Motion_Cmd()` / `Topics_Receive_Motion_Cmd()` 访问命令 Topic，Topic / Subscriber 对象本身是 `topics.c` 的内部 `static`。`command_task` 从遥控环形缓冲区读取 DTO，不通过 PubSub 读取远程 DTO；mode 1~3 与 mode 4 都转换成同一种命令类型，没有 `ChassisCmd_t` 或跨任务路径切换延迟。导航等其他控制源的互斥仍由上层/CLI 负责。PubSub 的 Topic 锁只串行化广播内部对订阅队列的投递，不负责选择命令来源，也不能代替业务互斥。`Chassis_Feedback_t` 不走 PubSub，而是由 `control_task` 用双缓冲快照发布，`command_task` 调 `ChassisFeedback_Get_Latest()` 读取。

## 10. 初始化顺序

1. `Topics_Init()` 初始化所有 Topic。
2. 初始化各任务的 Subscriber，并检查每次初始化返回值。
3. 所有注册成功后创建任务。
4. 初始化失败时不启动依赖该 Topic 的任务，并由应用层报告错误。

Topic、Subscriber 和 Queue 存储区都需保持静态生命周期。运行期间不提供订阅增删 API。

## 11. 错误处理原则

- 参数为空、消息大小为零、队列长度非法或策略不匹配时返回 `PUBSUB_ERR_ARG`。
- 未初始化时返回 `PUBSUB_ERR_UNINIT`。
- Subscriber 重复注册返回 `PUBSUB_ERR_DUP`，Topic 容量耗尽返回 `PUBSUB_ERR_FULL`。
- 存储区不足或大小乘法溢出返回 `PUBSUB_ERR_BUF`；FreeRTOS 创建 API 失败返回 `PUBSUB_ERR_CREATE`。
- FIFO 满载属于逐 Subscriber 投递失败，通过 `PubSubResult_t` 向调用者报告。是否重试、降级或停车由应用层按消息业务决定。
- 无订阅者返回 `PUBSUB_NO_SUBS`，避免误认为广播成功。

---

**设计结论**：PubSub 复用 FreeRTOS Queue 和 Mutex 官方 API，以静态内存保存 Topic、Subscriber、队列控制块及队列数据区。模块只处理通用广播，应用层决定谁发布什么业务消息。
