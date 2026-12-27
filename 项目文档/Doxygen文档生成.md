# Doxygen 文档生成

工程应用层代码的 API 文档生成配置。用于查看函数调用关系、头文件依赖，以及全部宏、枚举、结构体与静态变量的索引。

## 目录与入库策略

配置与生成物**分开放**，只让配置入库：

| 路径 | 内容 | 是否入库 |
|---|---|---|
| `项目文档/Doxygen文档生成/Doxyfile` | 生成配置 | **入库** |
| `项目文档/Doxygen文档生成/build.ps1` | 一键生成脚本 | **入库** |
| `docs/doxygen/html/` | 生成的 HTML + 图（289 页、722 张 SVG、约 10.6 MB） | 不入库 |
| `docs/doxygen/doxygen_warnings.log` | 生成警告日志 | 不入库 |

理由：`html/` 是纯生成物，页面之间靠上千个文件互相链接、拆不开单独提交；放进版本库只会让每次重新生成都产生巨量 diff。谁需要就本地跑一次，12 秒左右。

`.gitignore` 中对应的规则（`docs` 段）已配好，配置目录靠 `!/项目文档/` 整体放行，无需额外规则。

## 用法

在仓库根目录执行：

```powershell
.\项目文档\Doxygen文档生成\build.ps1 -Clean -Open
```

| 参数 | 作用 |
|---|---|
| `-Clean` | 生成前删除旧的 `html/` 与警告日志，避免旧文件堆积 |
| `-Open` | 生成后自动在浏览器打开首页 |
| `-DoxygenExe <路径>` | 指定 Doxygen 可执行文件（默认从 PATH 找 `doxygen`） |

若 PowerShell 拒绝运行脚本（默认执行策略限制），改用：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "项目文档\Doxygen文档生成\build.ps1" -Clean -Open
```

也可直接调用 Doxygen，注意**必须先 cd 到 Doxyfile 所在目录**，因为 `INPUT`、`EXCLUDE`、`INCLUDE_PATH`、`STRIP_FROM_PATH` 都是相对 Doxyfile 解析的：

```powershell
cd 项目文档\Doxygen文档生成
doxygen Doxyfile
```

## 前置依赖

| 依赖 | 说明 |
|---|---|
| Doxygen | 已用 1.17.0 验证 |
| Graphviz | 画调用图的必需依赖，已验证 15.1.0 |

Graphviz 安装后 `dot.exe` 常常**不进 PATH**，因此 Doxyfile 里用绝对路径指定：

```
DOT_PATH = "C:/Program Files/Graphviz/bin"
```

若本机装到别的位置，改这一行即可。

## 收录范围

只收录应用层四个目录，共 58 个源文件：

```
Robot_Chassis_Arm/1_app
Robot_Chassis_Arm/2_service
Robot_Chassis_Arm/3_device
Robot_Chassis_Arm/5_common
```

刻意排除：

- `Robot_Chassis_Arm/6_middleware`：FreeRTOS 及 FreeRTOS_CLI，框架内部调用会淹没业务逻辑
- `Robot_Chassis_Arm_cmake`：CubeMX 生成的 HAL / CMSIS / DFP 副本

## 生成的图表

| 图 | 位置 | 用途 |
|---|---|---|
| Call graph | 每个函数页 | 这个函数调用了谁，可穿透到下层模块 |
| Caller graph | 每个函数页 | 谁调用了这个函数 |
| Include graph | 每个头文件页 | 它包含了哪些头文件 |
| Included-by graph | 每个头文件页 | 它被哪些文件包含 |
| Collaboration graph | 每个结构体页 | 结构体之间的组合关系 |
| Directory graph | 目录页 | 目录级依赖 |

举个实际用处：打开 `Motion_Init()` 页面会发现 **Caller graph 是空的**，而 `Motion_Update_Velocity()` 有调用者——这正是判断"某个函数是否真的被接入"的最快方式。

## 关键配置说明

### 输出路径

```makefile
OUTPUT_DIRECTORY = ../../docs/doxygen
WARN_LOGFILE     = ../../docs/doxygen/doxygen_warnings.log
```

都相对 Doxyfile 所在目录（`项目文档/Doxygen文档生成/`）回退两级到仓库根。注意 `WARN_LOGFILE` 若不显式指定，默认会落在配置目录里，把入库目录弄脏。

### 路径剥离

```makefile
STRIP_FROM_PATH = ../..
```

让页面只显示 `Robot_Chassis_Arm/2_service/motion/motion.c` 这样的相对路径，不泄漏本机绝对路径。

### EXTRACT_ALL / EXTRACT_STATIC

都设为 `YES`。本工程 `.c` 里有大量 `static` 内部函数（如 `motion_move_to_pose_step`、`motion_traj_step_translation`），不开这两项就只能看到对外接口，调用链会断在中间。

### 预处理

```makefile
PREDEFINED = __cplusplus= RTE_Components_H= STM32C593xx=1 "__attribute__(x)="
```

- `__cplusplus` 剔除：本工程全是 C，留着会让 `extern "C"` 块被当 C++ 处理
- `RTE_Components_H` 置空：跳过 CubeMX 的 RTE 头文件依赖
- `STM32C593xx`：芯片型号宏，HAL 条件编译需要
- `__attribute__(x)` 清空：避免 GCC 属性干扰函数解析

`INCLUDE_PATH` 手工补了 DFP / HAL 三个目录，保证预处理结果与真实编译一致。

### 关于 `@return None` 与 WARN_IF_DOC_ERROR

工程注释规范（`.agents/skills/embedded-coding-standard`）要求 void 函数写 `@return None`，Doxygen 会把 `None` 当成返回类型描述，从而对每个 void 函数报：

```
warning: found documented return type for Xxx_Yyy that does not return anything
```

试过用 `PREDEFINED` / `EXPAND_AS_DEFINED` 把 `None` 展开为空，都无效——Doxygen 不展开普通文档文本里的词。

**选择是关闭 `WARN_IF_DOC_ERROR`，而不是改源码注释**：规范是项目约定，不该为了迁就工具去改。Doxyfile 里已注明原因；若想审查文档问题，临时改回 `YES` 再看日志即可。

### 界面语言

`OUTPUT_LANGUAGE = English`。Doxygen 的中文翻译自 1.16.0 起停止维护，每次都会打印警告且仍有英文句子。用英文界面换来零警告，源码里的中文注释照常显示。

### 图的数量

722 张图是正常的，不是配置错误：Doxygen 给每个函数生成 call + caller 两张图（外加 `_org.svg` 备份），约 180 个函数。

如需压缩体积（某些场景下可减到 3~5 MB），可考虑：

- 关掉 `CALLER_GRAPH` → 图减一半，但失去"谁调用我"的能力
- 调小 `DOT_GRAPH_MAX_NODES`（当前 80）→ 单图更小、穿透更浅
- 关闭 `DIRECTORY_GRAPH` / `COLLABORATION_GRAPH`

## 已知注意事项

1. **`build.ps1` 必须存成带 BOM 的 UTF-8**。Windows PowerShell 5.1 按 ANSI 读取无 BOM 文件，中文注释会乱码并导致语法错误。
2. **`.NET` 的当前目录与 PowerShell 的 `cd` 不同步**。脚本改文件时用绝对路径，`Split-Path $MyInvocation.MyCommand.Path` 是可靠做法。
3. 生成耗时约 12 秒（含 722 张图）。日常只看调用关系时，不要加 `-Clean`，增量生成更快。
