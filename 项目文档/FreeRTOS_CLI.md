# FreeRTOS-Plus-CLI（RTOS 命令行组件）

> 状态：**源码已入库，已移入 `Robot_Chassis_Arm/6_middleware/freertos_cli/` 层；已登记进 `Robot_Chassis_Arm/cmake/user.cmake`，但顶层 `CMakeLists.txt` 还没 include user.cmake，所以尚未真正参与编译**（2026-12-19）。
> 来源：FreeRTOS 官方主仓 `FreeRTOS/FreeRTOS`，`main` 分支，`FreeRTOS-Plus/Source/FreeRTOS-Plus-CLI/`（稀疏克隆，commit `881f542`，克隆后删掉了 .git 和无关文件）。
>
> 相关：[项目开发环境配置.md](项目开发环境配置.md) · [工程文件架构.md](../工程文件架构.md) · [代码架构.md](代码架构.md)

---

## 1. 一句话

FreeRTOS 官方的一个**可扩展命令行解释器**框架：把一行字符串（比如串口收到的命令）分发到你注册的回调函数，再把输出写回一个字符串缓冲区。

**它只做"解析 + 分发 + 输出格式化"，不做串口收发。**

## 2. 源码位置

```
Robot_Chassis_Arm\6_middleware\freertos_cli\
  FreeRTOS_CLI.c              398 行  实现
  FreeRTOS_CLI.h              127 行  API / 结构体
  LICENSE_INFORMATION.txt             MIT 许可原文（随源码保留）
```

- 许可：**MIT**（自 FreeRTOS V10.0.0 起与内核同许可）
- 版本：文件头写 `FreeRTOS V202212.00`，但代码里已有 `FreeRTOS_CLIRegisterCommandStatic`（static allocation 支持），比 History 里最后的 V1.0.4 新
- 上游：[GitHub 目录](https://github.com/FreeRTOS/FreeRTOS/tree/main/FreeRTOS-Plus/Source/FreeRTOS-Plus-CLI)；文档：[FreeRTOS-Plus-CLI](https://www.freertos.org/FreeRTOS-Plus/FreeRTOS_Plus_CLI/FreeRTOS_Plus_Command_Line_Interface.html)
- git：已跟踪（3 个文件，位于 `Robot_Chassis_Arm/6_middleware/freertos_cli/`）；`Robot_Chassis_Arm/` 整目录在白名单内（旧的 `!/freertos_cli/` 规则已随搬家删除）

## 3. 它做什么 / 不做什么

| 做 | 不做（要你自己写） |
|---|---|
| 按命令名查表、校验参数个数 | 串口收发、中断、环形缓冲 |
| 从命令串里取第 N 个参数 | 行编辑（退格、历史、回显） |
| 内置 `help` 命令，列出所有已注册命令 | 权限校验 / 登录 |
| 回调可以分段输出（返回 pdTRUE 表示还有下一段） | 重入 / 多任务并发（**只能一个任务调**） |

## 4. 核心数据结构

`FreeRTOS_CLI.h:41-53`：

```c
typedef BaseType_t (* pdCOMMAND_LINE_CALLBACK)( char * pcWriteBuffer,
                                                size_t xWriteBufferLen,
                                                const char * pcCommandString );

typedef struct xCOMMAND_LINE_INPUT
{
    const char * const pcCommand;                     // 命令名，必须全小写，如 "help"
    const char * const pcHelpString;                  // help 里显示的一句说明
    const pdCOMMAND_LINE_CALLBACK pxCommandInterpreter; // 执行回调
    int8_t cExpectedNumberOfParameters;               // 期望参数个数，-1 = 不校验
} CLI_Command_Definition_t;
```

内部还有一个单链表节点 `CLI_Definition_List_Item_t`（`{ 命令定义指针, next }`），初始只有 `help` 一个节点。
`FreeRTOS_CLI.h:63` 有个旧名兼容宏 `#define xCommandLineInput CLI_Command_Definition_t`。

## 5. API

| 函数 | 说明 |
|---|---|
| `FreeRTOS_CLIRegisterCommand(&cmd)` | 注册命令。内部 `pvPortMalloc(sizeof(CLI_Definition_List_Item_t))` 分配节点并加到链表尾（**需要堆**） |
| `FreeRTOS_CLIRegisterCommandStatic(&cmd, &node)` | 静态节点版，需 `configSUPPORT_STATIC_ALLOCATION == 1`（**本工程是 0，编不到**） |
| `FreeRTOS_CLIProcessCommand(input, out, outlen)` | 解释一行输入，写出到 `out`。**返回 pdTRUE 表示还有后续输出，要反复调直到 pdFALSE**（分页输出就是靠它） |
| `FreeRTOS_CLIGetParameter(cmdStr, n, &len)` | 取第 n 个参数（n 从 1 开始），返回指针并带长度（不保证 NUL 结尾；参数按空格分隔） |
| `FreeRTOS_CLIGetOutputBuffer()` | 返回内部共享缓冲区 `cOutputBuffer` 的地址 |

### 回调约定

```c
BaseType_t my_cmd(char *out, size_t outlen, const char *cmd);
```
- 把要输出的文字写进 `out`（不超过 `outlen`），返回 `pdTRUE` 表示还有下一段，返回 `pdFALSE` 表示输出完了。
- 返回 `pdFALSE` 之后框架会复位，准备下一次命令。
- 命令匹配失败会往 `out` 里写 `"Command not recognised..."`；参数个数不对写 `"Incorrect command parameter(s)..."`（`FreeRTOS_CLI.c:223` 附近）。

## 6. 配置宏（都来自 `FreeRTOSConfig.h`）

| 宏 | 本工程现状 | 说明 |
|---|---|---|
| `configCOMMAND_INT_MAX_OUTPUT_SIZE` | ❌ **未定义** | **必须自己定义**（如 128）。`FreeRTOS_CLI.c:102` 的 `static char cOutputBuffer[...]` 用它；实测不定义时编译报 `undeclared` |
| `configAPPLICATION_PROVIDES_cOutputBuffer` | 未定义 → 默认 0 | 设 1 时改成你自己提供 `char cOutputBuffer[...]`（放到固定地址） |
| `configSUPPORT_DYNAMIC_ALLOCATION` | `1U` | ✅ 所以 `FreeRTOS_CLIRegisterCommand` 可用；每注册一个命令的节点是 2 个指针 = 8 字节（另加 heap_4 的块头开销） |
| `configSUPPORT_STATIC_ALLOCATION` | `0U` | → `FreeRTOS_CLIRegisterCommandStatic` 编不进来 |
| `configTOTAL_HEAP_SIZE` | 8192 B | 注册命令的 8 字节从这里出（日常开销很小） |
| `configASSERT` | 已定义（DISABLE 中断后死循环） | `pvPortMalloc` 失败 → `configASSERT` → 卡死，注意别把堆用光 |

## 7. 依赖

| 依赖 | 说明 |
|---|---|
| 标准库 | `<string.h>`、`<stdint.h>`（`strncmp/strncpy/strlen/int8_t`） |
| FreeRTOS 内核 | `FreeRTOS.h`、`task.h`：`pvPortMalloc`、`taskENTER_CRITICAL`、`taskEXIT_CRITICAL`、`configASSERT`、`BaseType_t`/`UBaseType_t` |
| 自身 | `FreeRTOS_CLI.h` |
| 不依赖 | HAL、串口驱动、其他第三方库 |

⚠ **`FreeRTOS_CLI.h` 里一个 `#include` 都没有**（FreeRTOS 写法，头文件不自包含）。调用方必须先 include `<stdint.h>`、`FreeRTOS.h`，就像 `FreeRTOS_CLI.c` 的顺序：
`string.h → stdint.h → FreeRTOS.h → task.h → FreeRTOS_CLI.h`。
单独在编辑器里打开 `.h` 会一片红（`unknown type name 'size_t'` 之类），**这不是代码 bug**。

## 8. 接入本工程还要做的

已做（2026-12-19）：

1. 源文件已移到 `Robot_Chassis_Arm/6_middleware/freertos_cli/`（`6_middleware/` 层）
2. `Robot_Chassis_Arm/cmake/user.cmake` 已登记：
   - `USER_SOURCES` 加 `${USER_ROOT}/6_middleware/freertos_cli/FreeRTOS_CLI.c`
   - `USER_INCLUDE_DIRS` 加 `${USER_ROOT}/6_middleware/freertos_cli`
   - 加编译定义 `configCOMMAND_INT_MAX_OUTPUT_SIZE=128`

还没有做：

3. **顶层 `Robot_Chassis_Arm_cmake/CMakeLists.txt` 末尾还没加** `include(${CMAKE_CURRENT_SOURCE_DIR}/../Robot_Chassis_Arm/cmake/user.cmake)` —— 目前 build 的 `compile_commands.json` 里 0 条 `3_device` 源文件，说明 user.cmake 整份没被加载，CLI 和 device 代码都没编进去
4. 写自己的命令回调 + 注册 + 一个收行的任务（`command_task` 里）

（`CMakeLists.txt` 归 CubeMX2，手改要自己承担重生成后被冲/报冲突的风险；`main.c`、`main.h`、`user_modifiable/` 则是 user-owned，不会被覆盖。）
（`CMakeLists.txt` 归 CubeMX2，手改要自己承担重生成后被冲/报冲突的风险；`main.c`、`main.h`、`user_modifiable/` 则是 user-owned，不会被覆盖。）

### 注册一个命令的骨架（示意，未编译验证）

```c
#include "FreeRTOS.h"
#include "task.h"
#include "FreeRTOS_CLI.h"
#include <string.h>

static BaseType_t prvHello(char *out, size_t outlen, const char *cmd)
{
    (void)cmd;
    strncpy(out, "hello from CLI\r\n", outlen);
    out[outlen - 1] = '\0';
    return pdFALSE;          /* 没有后续输出 */
}

static const CLI_Command_Definition_t xHello = {
    "hello",                 /* 命令名，全小写 */
    "hello: 打印一句问候\r\n", /* help 里显示的说明 */
    prvHello,
    0                        /* 期望 0 个参数 */
};

void cli_init(void)
{
    FreeRTOS_CLIRegisterCommand(&xHello);   /* 动态分配链表节点 */
}

/* 收到一行（串口那边自己收）之后，在任务上下文里跑：out 是调用者的缓冲区 */
void cli_handle_line(const char *line, char *out, size_t outlen)
{
    BaseType_t more;
    do {
        more = FreeRTOS_CLIProcessCommand(line, out, outlen);
        uart_send(out);      /* 你的串口发送函数（HAL_UART_Transmit 等） */
    } while (more != pdFALSE);
}
```

串口接收、拼行、换行判定、回显都是自己的事；`FreeRTOS_CLIProcessCommand` 只吃一条已经拼好的 NUL 结尾字符串。

## 9. 坑 / 注意

- **命令名必须小写**（源码按原样 `strncmp` 比较）
- **非重入**：只能从一个任务调用（`FreeRTOS.h` 注释也写明）；多路串口共享时自己加锁
- 回调返回 `pdTRUE` 表示"还有下一段"，**每段都会覆盖同一缓冲区**，要立刻发出去
- `cExpectedNumberOfParameters = -1` 表示不校验参数个数；`0` 表示必须无参
- 输入行长度不上限检查——由你传给它的字符串决定；**拼行缓冲要自己设上限**
- 堆只有 8 KB（`configTOTAL_HEAP_SIZE 8192`）；`FreeRTOS_CLIRegisterCommand` 失败会先 `configASSERT` 卡死
- 缺 `configCOMMAND_INT_MAX_OUTPUT_SIZE` 时 GCC 报 `error: 'configCOMMAND_INT_MAX_OUTPUT_SIZE' undeclared here`（已实测）；补 `-DconfigCOMMAND_INT_MAX_OUTPUT_SIZE=128` 后全量 flags 语法检查通过
- 未接入构建时，clangd 靠"从别的文件推断编译命令"来解析，诊断可能不准；接进 `compile_commands.json` 后稳定

## 10. 参考

- 上游目录：<https://github.com/FreeRTOS/FreeRTOS/tree/main/FreeRTOS-Plus/Source/FreeRTOS-Plus-CLI>
- 官方文档：<https://www.freertos.org/FreeRTOS-Plus/FreeRTOS_Plus_CLI/FreeRTOS_Plus_Command_Line_Interface.html>
- 本仓源码：`Robot_Chassis_Arm/6_middleware/freertos_cli/FreeRTOS_CLI.c`、`FreeRTOS_CLI.h`
- 许可：`Robot_Chassis_Arm/6_middleware/freertos_cli/LICENSE_INFORMATION.txt`（MIT）

---

| 日期 | 变更 |
|---|---|
| 2026-12-19 | 新建：FreeRTOS-Plus-CLI 组件说明（来源、API、配置宏、依赖、接入清单、注意事项） |
| 2026-12-19 | 移入 `Robot_Chassis_Arm/6_middleware/freertos_cli/`（新增 `6_middleware` 层）；更新路径、git 说明与接入状态（已登记 user.cmake，CMakeLists 尚未 include） |
