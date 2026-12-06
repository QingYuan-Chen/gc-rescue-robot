# STM32H750 QSPI + AXI SRAM 启动移植与实板验收记录

- **日期**：2026-12-06
- **代码基线**：`develop @ 635c78b` + 主工程 `firmware/stm32` QSPI 启动移植
- **目标硬件**：STM32H750VBT6（`IDCODE=0x20036450`，`UID=00330044_34345108_33383536`），QSPI Flash 8 MiB（JEDEC `85 20 17`，QE=1），Horco CMSIS-DAP v2（`VID:PID=0xfaed:0x4873`，SWD 100 kHz），调试串口 `COM5`（115200 8N1）

## 1. 移植范围

仅将 `firmware_fork/` 中与 QSPI/AXI SRAM 启动和构建相关的改动移植到主工程 `firmware/stm32/`，完整保留 `635c78b` 的 CLI 严格白名单、TIM6 中断优先级 5、开局速度/里程组合校验、跨停稳在途帧检查与废弃 `gimbal_switch` 清理：

- `firmware/stm32/Boot/qspi_boot.c`、`pack_image.py`、`swd_qspi.py`（路径改为主工程 `build/stm32-ram` / `build/stm32-boot-ram`，并新增 `--force-slot` 单槽中断残留定向恢复参数）
- `firmware/stm32/cmake/qspi_boot.cmake`、`cmake/stm32_firmware.cmake`、`CMakePresets.json`
- `firmware/stm32/STM32H750VBTX_FLASH.ld`、`Core/Src/system_stm32h7xx.c`
- `firmware/stm32/BUILD_NOTES.md`、`README.md` 与本验收记录

原片内 128 KiB Flash 完整备份已另存至 `build/` 之外：`../backups/stm32h750-internal-flash-20261206/internal-flash-before.bin`（131,072 B，SHA-256 `2bd27bf73b75ffa4ad25694529c3c554377182b372b11399dffc2c37868b5be1`，附 `SHA256SUMS.txt`）。

## 2. 干净重编与宿主机回归

### 2.1 五预设干净重编（`build/stm32-*`，日志存 `build/qspi-main-validation/`）

| 预设 | 产物 | 镜像大小 | 区域占用 | SHA-256 |
| --- | --- | ---: | --- | --- |
| `stm32-debug` | `build/stm32-debug/rescue.bin` | 129,688 B | FLASH 98.94% / 128 KiB，RAM_D1 42,096 B | `870885471a2390f49d4f550bdc4b8fb3df678d1bef6bc2a779917b66f4b93ce5` |
| `stm32-release` | `build/stm32-release/rescue.bin` | 124,216 B | FLASH 94.77% / 128 KiB，RAM_D1 42,096 B | `f1e3c3d49b251813394063e07151ebcc8f1cc33b1c2b440863602d7458c26898` |
| `stm32-ram` | `build/stm32-ram/rescue.bin` | 124,232 B | AXI SRAM 代码区 37.91% / 320 KiB，数据区 42,096 B / 192 KiB | `51dbfd47196cba9255a8a882589e9cdf167bdac3e7d74aa4bde7c52f9e495cd8` |
| `stm32-ram` | `build/stm32-ram/rescue.qspi.bin` | 124,248 B | QSPI 分区 `0x00780000..0x007FEFFF` | `8356de36977581a14e9da8ee509bf03ca412c13145167914eef02902913aa5c8` |
| `stm32-boot` | `build/stm32-boot/qspi_boot.bin` | 4,320 B | FLASH 3.30% / 128 KiB，DTCM 1,600 B / 128 KiB | `b0690a2e7275e48756d85c71b6361d1d692729e6764bc710c9dc287bc37d75cf` |
| `stm32-boot-ram` | `build/stm32-boot-ram/qspi_boot.bin` | 4,996 B | D2 SRAM 7.62% / 64 KiB，DTCM 1,600 B / 128 KiB | `5b8b922b6d125dd099631be998345ab60302014839c8b80128946f1c050d633b` |

两套片内应用（`stm32-debug` 与 `stm32-release`）均通过 128 KiB（131,072 B）容量校验。

### 2.2 宿主机回归

- C 宿主机测试：`vision`（4×2）、`mission`（6×2）、`chassis`（6×2）、`oled`（1×2），共 8 组 34/34 项全部通过。
- Python 校验：`tests/vision/test_protocol_parity.py` 5/5 通过，`Boot/swd_qspi.py --help` 解析正常。

## 3. 实板验收结果

所有实板 SWD 与串口日志保存在本机 `build/qspi-main-validation/`。

| 检查项 | 执行方式与结果 |
| --- | --- |
| QSPI 写入与独立回读 | 使用 `Boot/swd_qspi.py write --uid 0x00330044 0x34345108 0x33383536` 先备份旧分区（`boot_status=0x8`），逐页写入并校验（`boot_status=0xb`），独立回读（`boot_status=0x8`）后 `rescue.qspi.bin` 与回读文件 SHA-256 同为 `8356de36977581a14e9da8ee509bf03ca412c13145167914eef02902913aa5c8`。 |
| 片内引导烧录与 128 KiB 回读 | 备份原片内 Flash 后写入 `qspi_boot.bin`（4,320 B，SHA-256 `b0690a2e...`）至 `0x08000000`，整片 128 KiB 回读确认前 4,320 B 逐字节一致且尾部 126,752 B 全为 `0xFF`。 |
| 复位启动、VTOR、镜像校验与串口 | 复位后确认 `VTOR=0x24000000`、NVIC `TIM6_IPR=0x50`（优先级 5 生效）；SWD 回读 `0x24000000` 起 124,232 B 与 `build/stm32-ram/rescue.bin` SHA-256 同为 `51dbfd47...`。COM5 查询 `ping` 返回 `OK pong`，`status` 为 `clock_hz=480000000 period_ticks=10 interval=10 min=10 max=10 delay_errors=0 outputs_low=1 motor ready=1 fault=0 phase_left=0 phase_right=0`，`qspi get` 返回 `ready=1 id=852017 cap=8388608 qe=1`，`mission set v_bump 150` 实机拦截返回 `ERR mission set value out of safe range`。 |
| IWDG1 硬件看门狗复位 | 清除 `RCC_RSR` 后在停车态跳转 `Error_Handler`（`0x24000d30`）停止喂狗，1200 ms 后观测 `RCC_RSR=0x04460000`（`IWDG1RSTF` 置位），引导自动从 QSPI 重新搬运镜像至 `VTOR=0x24000000`；COM5 恢复 `OK pong`、10 ms 周期无误差及 `outputs_low=1`。 |
| CRC 故障注入拒绝 | 在片内引导完成 QSPI 搬运后、CRC 计算前（`0x0800035c`）命中硬件断点并翻转 `0x24000100` 第 0 位，继续运行后观测 `boot_status=5`（`BOOT_BAD_CRC`）、`VTOR=0x08000000`，且 `GPIOA`（PA5/8/11）、`GPIOB`（PB3）、`GPIOE`（PE9/11/13/14）全部为推挽输出低电平（`ODR=0x0000`）。再次复位后正常应用恢复运行。 |
| 断电重上电冷启动 | 核心板物理断电重上电后先无干扰查询 COM5，返回 `OK pong`、`clock_hz=480000000 period_ticks=10 samples=8089 interval=10 min=10 max=10 delay_errors=0 outputs_low=1 motor ready=1 fault=0 phase_left=0 phase_right=0`、`qspi ready=1 id=852017 cap=8388608 qe=1`；随后 SWD 不复位直连读出 `RCC_RSR=0x00fe0000`（上电/欠压复位标志置位，`IWDG1RSTF=0`）、`VTOR=0x24000000`、`TIM6_IPR=0x50`，回读 `0x24000000` 起 124,232 B 的 SHA-256 为 `51dbfd47196cba9255a8a882589e9cdf167bdac3e7d74aa4bde7c52f9e495cd8`，与 `build/stm32-ram/rescue.bin` 逐字节一致。 |

## 4. 最终发布镜像补验（20 mm 紫墙遮挡 `-10 mm` 定标）

针对实车 20 mm 紫色围栏同时遮挡基地内 `base_divider` 与入区物块底部的几何特性，后续提交将 `MISSION_DELIVER_RAMP_HEIGHT_MM` 定标为 `0.0f`、`MISSION_DELIVER_RESIDUAL_EXTRA_X_MM` 定标为 `-10.0f`（保留全部 fail-closed 校验与无死区负 `resid_x` 热调）：

- **宿主机回归**：8 组 C 测试 34/34 全通过，Python 协议测试 5/5 通过。
- **最终五预设产物**（两套片内应用均 <= 128 KiB）：
  - `stm32-debug`：`129,672 B`（98.93%），SHA-256 `1ceb65271cc6975a4c6796ac9eaaf0786bac423d9ceff73eab9c54f5302bad29`
  - `stm32-release`：`124,200 B`（94.76%），SHA-256 `31507401f8bdd8f306f796b523116bd03aaf6e447ae78fa20068b91c7203bcd4`
  - `stm32-ram`：`rescue.bin` `124,216 B`（SHA-256 `ad5daff6082c9f23dcffe9e01b63c52c551d493bbb5bda471b146c435e5cc6fa`），`rescue.qspi.bin` `124,232 B`（SHA-256 `b87df926d86838246907d89fa45275d6b5fb12a5c36bb0c08b41e85b170df84f`）
  - `stm32-boot`：`4,320 B`（SHA-256 `b0690a2e7275e48756d85c71b6361d1d692729e6764bc710c9dc287bc37d75cf`，无变更）
- **实板烧录与实车确认**：已将最终 `rescue.qspi.bin` 写入 QSPI 并通过独立回读（`b87df926...`），片内 `0x08000000` 确认运行 `qspi_boot.bin`（`b0690a2e...`），复位确认 `VTOR=0x24000000`、`TIM6_IPR=0x50` 及 AXI SRAM 逐字节一致（`ad5daff6...`）；用户实车场地复测投递复核通过，满足快进合入 `main` 条件。
