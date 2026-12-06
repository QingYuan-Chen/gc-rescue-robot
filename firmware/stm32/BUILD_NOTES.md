# 工程构建入口与历史记录

## 当前有效入口（2026-12-06）

当前为 TB67H450 底盘：左 M2、右 M1；HAL 时基与电机守护使用 TIM6（中断优先级 5），TIM2/TIM1 分别用于左右轮 PWM，QSPI Flash（8 MiB，JEDEC ID `85 20 17`）用于存放 AXI SRAM 启动镜像。有效构建由 `CMakePresets.json`、`cmake/`、`Boot/` 和 `App/CMakeLists.txt` 共同定义。

在 `firmware/stm32/` 下执行 `cmake --preset <预设>` 与 `cmake --build --preset <预设> --parallel 8`，输出统一位于仓库根 `build/<预设>/`：

| 预设 | 用途 | 产物 |
| --- | --- | --- |
| `stm32-debug` | 片内 Flash 回退应用（含调试符号，<= 128 KiB） | `build/stm32-debug/rescue.{elf,hex,bin}` |
| `stm32-release` | 片内 Flash 回退应用（优化版，<= 128 KiB） | `build/stm32-release/rescue.{elf,hex,bin}` |
| `stm32-ram` | AXI SRAM 运行应用及带 CRC 的 QSPI 封装镜像 | `build/stm32-ram/rescue.bin`、`rescue.qspi.bin` |
| `stm32-boot` | 烧录至片内 `0x08000000` 的 QSPI 引导程序 | `build/stm32-boot/qspi_boot.{elf,bin}` |
| `stm32-boot-ram` | D2 SRAM 运行的 SWD 调试与 QSPI 分区读写工具镜像 | `build/stm32-boot-ram/qspi_boot.{elf,bin}` |

### 内存布局与 QSPI 分区

- **AXI SRAM（512 KiB）**：应用向量表起自 `0x24000000`，前 320 KiB（`0x24000000..0x2404FFFF`）存放代码、常量与 `.data` 初值，后 192 KiB（`0x24050000..0x2407FFFF`）存放运行时数据与栈。片内引导使用 DTCM（`0x20000000`，128 KiB）存放可写数据与栈，给应用搬运留出完整 AXI SRAM。
- **QSPI 分区**：偏移 `0x00780000..0x007FEFFF`（508 KiB，保留末尾 4 KiB 扇区）。16 字节头依次为魔数 `GCQ1`、小端镜像字节长、CRC-32/IEEE 和保留零字段。引导启动时先关闭全部电机与舵机输出，校验头、长度、CRC 与启动向量全部通过后再关闭并清理 SysTick，切换 `SCB->VTOR`、MSP 与 `Reset_Handler`。

### 烧录顺序、单槽恢复与回退步骤

从仓库根目录使用 `firmware/stm32/Boot/swd_qspi.py`（依赖 OpenOCD、`arm-none-eabi-nm` 与 `stm32h750vbt6.cfg`，支持 `--uid <w0> <w1> <w2>` 锁定目标芯片）：

1. **首次部署片内引导**：
   - 先完整备份当前片内 128 KiB Flash 至 `build/` 之外（如外部备份目录并记录 SHA-256），确认留存可用回退镜像。
   - 先烧写 QSPI 应用分区并完成独立回读：
     ```powershell
     python firmware/stm32/Boot/swd_qspi.py write --backup build/qspi-main-validation/qspi-before-update.bin
     ```
   - 确认 QSPI 镜像独立回读一致后，再将 `build/stm32-boot/qspi_boot.bin` 烧录至 `0x08000000` 并做整片 128 KiB 回读校验（引导字节一致且剩余擦除区全为 `0xFF`），最后复位验证 `VTOR=0x24000000` 及串口 `ping/status`。
2. **日常更新应用**：重编 `stm32-ram`，执行上述 `swd_qspi.py write --backup <新路径>`（每次使用新备份文件名），复位核心板即可生效。
3. **单槽写入中断定向恢复**：QSPI 分区当前为单槽，若写入中途断电或 SWD 断开，分区可能残留无有效 `GCQ1` 头的半写入数据，默认 `write` 会先完整备份并拒绝覆盖。核对备份确认是上次中断残留后，加 `--force-slot` 执行定向恢复（仍会先备份、校验新镜像头与 CRC、逐页校验并做整包独立回读）：
   ```powershell
   python firmware/stm32/Boot/swd_qspi.py write --backup build/qspi-main-validation/qspi-corrupt-backup.bin --force-slot
   ```
4. **回退片内直接启动**：将 `build/` 之外保存的原片内 128 KiB 备份（或新编的 `build/stm32-release/rescue.bin` / `build/stm32-debug/rescue.bin`）经 OpenOCD 写回 `0x08000000` 并 `verify_image`，复位即可恢复片内 Flash 启动：
   ```powershell
   openocd -f firmware/stm32/stm32h750vbt6.cfg -c "init; reset halt; flash write_image erase <备份或rescue.bin> 0x08000000 bin; verify_image <备份或rescue.bin> 0x08000000 bin; reset run; shutdown"
   ```

工具链路径从 PATH 发现。详细实板验证记录见[QSPI 启动与引导验收记录](../../docs/validation/2026-12-06-qspi-boot-acceptance.md)，接口与协作规范见[基础电机与编码器接口](../../docs/基础电机与编码器接口.md)及[工程规范](../../docs/工程规范.md)。

## 历史记录边界

下方内容对应各自日期的旧硬件/旧实现，保留作为追溯证据。其中的 TIM17 时基、已烧录、旧 PID、旧构建目录和自动增量提交等描述均不代表当前状态，也不是当前执行指令。新版未烧录、未完成实物电机或编码器验收。

## 2026-10-12 阶段 1 最小运行基础

新增 `App/`，当前固件只接入 GPIO 默认输出、TIM17 HAL 时基及 FreeRTOS 最小应用任务。旧业务已退出链接；有效 CMake 与 CLion 模板共用 `cmake/` 定义，源文件显式注册，编译选项按目标配置。

Debug/Release 各完成 36/36 步构建；新模块进一步启用 `-Wall -Wextra -Werror` 后，各完成 4/4 步增量构建，均无警告，BIN 未变。Debug 为 17,788 字节，Release 为 18,616 字节，两者 RAM_D1 均为 23,272 字节。

Debug 已通过无线 DAPLink 烧录、完整 Flash 回读、三次复位和基础运行观察。Release 仅完成构建。构建日志在 `build/<预设>/`，烧录、回读和运行日志在 `build/stage1-validation/`；固件标识及验收边界见[阶段 1 验证记录](../../docs/validation/2026-10-12-stage1-runtime.md)。

当前协作规则为[工程规范 V1.2](../../docs/工程规范.md)：修改与验证完成后先交用户审核，确认后才执行 commit 或 push，稳定版本合入 `main` 也需授权。下方为此前的历史记录。

## 2026-10-12 注释统一与规范核查

详细范围、未迁移的结构差异及验证证据见[核查记录](../../docs/validation/2026-10-12-comment-and-conventions-audit.md)。本次统一项目自有注释、纠正说明与实现不一致之处并移除废弃注释代码，保留旧文件编码、有效代码与构建参数。

`stm32-debug`、`stm32-release` 均重新配置成功，各完成 11/11 步增量构建。两种 BIN 的 SHA256 与下方此前构建记录一致；各出现 3 条原有 MaixCAM `volatile` 警告，未重编译的 IMU 文件不计入本次增量警告数量。未执行烧录或设备运行验证。

## 2026-10-12 协作规范更新

当前约定见 [工程规范 V1.1](../../docs/工程规范.md)：项目自有注释统一使用中文，模块保持高内聚、低耦合与单一职责，方案替换时同步清理旧实现和相关配置。开发增量及时提交到 `develop`，通过相应阶段验收的稳定版本再合入 `main`。

本次更新规范、配置说明和注释，不改变 CMake 预设的构建参数，也不修改固件源码。下方保留此前构建的实际记录。

## 2026-10-11 工程规范与统一预设

开发约定见 [工程规范](../../docs/工程规范.md)。本次新增 `CMakePresets.json`，使用当前有效 CMake 构建入口和原编译选项，未改固件源码、控制算法或参数。命令行与 CLion 统一使用 `stm32-debug`，Release 按需使用 `stm32-release`。

在 `firmware/stm32/` 执行 `cmake --preset <预设名>` 和 `cmake --build --preset <预设名> --parallel 8`。默认产物统一到仓库根目录的 `build/stm32-debug/` 或 `build/stm32-release/`，本机绝对工具路径不进入共享预设。

两种预设均已用 CMake 3.28.1、Ninja、ARM GCC 13.3.1 完成 53/53 步构建，各保留 6 条既有 `volatile` 警告：

| 预设 | FLASH 字节 | RAM_D1 字节 | BIN SHA256 |
| --- | ---: | ---: | --- |
| `stm32-debug` | 40664 | 25416 | `ca3a763e4847abc09f9edce60cc746fcd44869447de252b8f974e182bf15c8f0` |
| `stm32-release` | 41936 | 25456 | `94b5eb0bd729cf45043314a50066d9482156334c5041515d4373047f697bd6c4` |

Debug BIN 与已烧录的原工程固件一致。此次仅验证配置、构建与开发规则，没有再次烧录或启动程序；Release 的编译成功不代表其硬件运行已验收。日志保留在各构建目录的 `configure-conventions.log` 和 `build-conventions.log`。

格式配置通过 CLion 自带 clang-format 22 解析与样例检查；旧业务、CubeMX 和第三方源码的排除规则已验证，没有对它们进行格式化或转码。已有 CLion 窗口仍需加载并启用新预设，项目文件本身不自动修改本机的活动配置。

## 2026-10-11 当前重构入口

本仓库的 `firmware/stm32/` 为后续逐层重构目录，构建方法与目录说明以 [仓库 README](../../README.md) 为准。日常开发使用 `develop`，稳定版本合入 `main`，远端为 `QingYuan-Chen/gc-rescue-robot`。

同级原工程 `../gc_rescue/`（相对仓库根目录）已在新路径下完成 53/53 步构建，并通过无线 CMSIS-DAP 烧录和完整 Flash 回读校验。固件 BIN 为 40,664 字节，SHA256 为 `ca3a763e4847abc09f9edce60cc746fcd44869447de252b8f974e182bf15c8f0`。操作结束后芯片保持暂停，未验证用户程序或整车运行，详见 [原工程验证记录](../../docs/validation/2026-10-11-original-firmware.md)。

用户确认进入重构，原工程审核问题不再作为整改任务或开始重构的前置条件。下一步在本目录建立最小运行基础，再逐项实现 A/B 车轮输出与编码器，随后迁移原 PID 和参数、速度环及转向环。

本次仅更新文档与忽略规则，没有修改本仓库固件源码或重新执行构建、烧录。下方保留恢复时的历史命令、产物及验证边界；历史 `cmake-build-verified` 不作为当前统一构建目录。

## 2026-09-17 历史恢复记录

验证日期：2026-09-17。

## 修复范围

从 Git 提交 `8e1bed2` 恢复缺失的 20 个业务文件。业务目录 `gc_rescue/` 与该提交一致，未改抓球流程、任务开关或视觉通信协议。原有外设配置修改保留。

本次修复在 `CMakeLists.txt` 和 `CMakeLists_template.txt` 的 `project()` 周围设置局部 `CMP0125 OLD` 兼容策略，随后立即恢复策略作用域。
本机的 CMake 3.28.1 和独立对照版本 3.31.6 在最小 C/C++/汇编 ARM 工程启用 `CMP0125 NEW` 时均出现进程退出码 `0xC0000409`；单独切换 CMP0125 后配置成功。此记录定位的是可复现的触发条件，并未分析 CMake 原生崩溃堆栈。
最终构建使用原有 STM32CubeCLT 工具链，不依赖另行下载的对照版本，也不需要更改全局环境。

## 构建方法

在本工程根目录的 PowerShell 中执行：

```powershell
cmake -S . -B cmake-build-verified -G Ninja -DCMAKE_BUILD_TYPE=Debug
if ($LASTEXITCODE -ne 0) { throw 'CMake 配置失败' }
cmake --build cmake-build-verified --parallel 8
if ($LASTEXITCODE -ne 0) { throw '编译失败' }
```

需要 PATH 中存在 `cmake`、`ninja` 及 `arm-none-eabi-*`。本次使用 CMake 3.28.1、ARM GCC 13.3.1，来自 `D:/STM32CubeCLT_1.20.0`。

原来的 `cmake-build-debug/` 含有复制前 `D:/competiion/gc_new/gc_rescue` 的路径缓存，已保留；不要直接复用它。CLion 可将构建目录改为新的目录并重新加载 CMake。

## 验证结果

完整执行 53 个编译/链接步骤，退出码为 0，并生成 ELF、HEX、BIN。

- FLASH：40,664 / 131,072 字节（31.02%）。
- RAM_D1：25,416 / 524,288 字节（4.85%，链接脚本统计，含预留堆栈）。
- 保留 6 条既有 `-Wdiscarded-qualifiers` 警告，来自 MaixCAM、陀螺仪 DMA 缓冲区传给 HAL/memset 时丢弃 `volatile` 限定；未通过关闭警告或强制转换掩盖。
- 未烧录、未验证实车。旧控制端与当前 `视觉Maxicam/main.py` 的协议差异仍待后续单独修复。

产物位于 `cmake-build-verified/`，下列校验值仅对应本次构建：

| 文件 | 字节数 | SHA256 |
| --- | ---: | --- |
| rescue.elf | 654044 | `1c8d2e705ae33a3526aaf113d1702ba634888ea6b3168f6c79562d7452788439` |
| rescue.hex | 114435 | `5527822cf018c0f4cbc3ba752526b10ab5dc05e81d55a554e08f4be29a7bae26` |
| rescue.bin | 40664 | `ca3a763e4847abc09f9edce60cc746fcd44869447de252b8f974e182bf15c8f0` |
