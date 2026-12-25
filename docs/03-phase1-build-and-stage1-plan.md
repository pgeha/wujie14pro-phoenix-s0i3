# Phase 1 报告：源码适配、编译审计与 Stage 1 验证方案

日期：2026-12-24  
目标机型：机械革命 无界 14 Pro（同方 `1d05:140b`，Ryzen 7 7840HS / Radeon 780M `1002:15bf` / MT7921K / USB4 `1022:1669` / macOS Tahoe `26.6.2 (25G83)`）

---

## 1. Phase 1 源码改造清单（[PhxS0ix.cpp](../src/phxs0ix-wujie14pro/PhxS0ix.cpp)）

相对上游参考版 `upstream-ref/phxs0ix/PhxS0ix.cpp`（v21.5.0）已完成最小化、安全隔离适配，版本标记为 **`21.5.1`**（`PhxS0ixVariant = wujie14pro-stage1`）：

1. **ACPI FADT 与 GPE 修正**（`FACP-1.aml` + `DSDT.dsl`）：
   - `kPortPm1Sts = 0x0400`、`kPortPm1En = 0x0402`、`kPortPmTmr = 0x0408`、`kPortGpe0Sts = 0x0420`、`kPortGpe0En = 0x0424`。
   - `kDefaultGpeMask = (1u << 0x09u)` = **`0x0200`**（`H_EC._GPE = 0x09`，覆盖 `LID0._Q12` 与 `PWRB._Q14`）。
2. **红线隔离（彻底剥离 EC MMIO / `ECS3` / `ITS0` RSMU 覆写）**：
   - 完全移除 `0xFE0B0400` 物理内存映射与全部 `gEcRamReg` 读写逻辑；绝不映射或写入 `ECF2 @ 0xFE800400`。
   - `gEcMods`、`gLps0`、`gRsmuAuto` 改为只读常量 `0`（sysctl 亦为 `CTLFLAG_RD`）；`applyRsmuProfile()` 直接返回 `-10`；`debug.phxs0ix_rsmu_send` 拒绝 `auto/ac/dc` 及 `0x11..0x20` 功率表写入，仅保留只读 `smn <addr>` peek 与 `0x01`/`0x02` 查询。
   - 移除 `earlyRsmuCall` 与 `ecRestoreCall` 定时器及 `gNoRtcWake == 2` 对 EC RAM 的读取。
   - **修复上游 `probeAcpiEc()` 隐藏缺陷**：原版仅在找到 `ECS3` 方法时才调用 `PMinit()` + `registerPowerDriver()`。现改为只读探测 `H_EC` 后**无条件挂载至 `IOPMrootDomain` PM 树**，确保 `setPowerState(0/1)`、`sawDeepIdleSleep` 与 `gIdleSleepHold` 在无 `ECS3` 的无界 14 Pro 上仍正常工作。
3. **ACPI `_PS3/_PS0` 设备列表扩展**（`kNumAcpiDevs = 12`，`kAcpiDevMask = 0x0FFF`，默认 `gAcpiPs3 = 0`）：
   - 补齐 `XHC2`（`0x100`）、`NHI0`（`0x200`）、`NHI1`（`0x400`）、`ACP`（`0x800`），并将上游未启用的 `I2CA` 替换为本机实际启用的 **`I2CD`**（`0x002`，`AMDI0010` `_UID=3`）。
   - `runPs3Pulse()` 的控制位同步上移至 `0x10000`（hold）/ `0x20000`（`_PS0` only）/ `0x40000`（ASPM on）/ `0x80000`（ASPM restore），避免与新增设备掩码冲突。
4. **PCI BDF 与 D3hot 位图修正**（依据测试机实时 `ioreg`）：
   - 将 `PciSlot::d3Bit` 拓宽为 `uint32_t`。
   - `0x040` 由 Intel AX200 (`8086:2723`) 替换为 **MediaTek MT7921K (`14c3:0608`)** + `GPP6` (`0:2.2`)。
   - 新增 **`0x200`** = USB4 `NHI0/NHI1` (`1022:1669`)、**`0x400`** = `IPU/NPU` (`1022:1502`，挂在 `GP18` 总线 99 而非上游总线 4)。
   - 移除上游硬编码总线 4 的 `CF8/CFC` 探测，改为在 `probePci()` 中按 `1022:1502` 动态读取。
   - `vgaSavePci()` / `vgaRestorePciIfReset()` 已按 `1002:15bf` 与 `0:8.1` 动态匹配，天然兼容无界 14 Pro 的 `GP17` 总线 `98`（`98:0.0`）。
5. **FCH GPIO 唤醒极性保护**（`SSDT-23.dsl`）：
   - 移除强制覆写 `Edge ActiveLow` 的逻辑，保留固件原始极性（`GPIO 0x00` 电源键为 **`Edge ActiveHigh`**）。
   - `gpioDiagSysctl()` 直接展示 `g0`、`g18`（`0x12` GPP6 WLAN）、`g58`（`0x3A` XHC0）、`g59`（`0x3B` XHC1）与 `master`。
6. **XNU `25G83` 编译期 ABI 守卫**：
   - 新增 `static_assert(offsetof(pmDispatch_t, pmCPUHalt) == 0x48, ...)`。

---

## 2. 编译与二进制只读审计结果（`wujie14-mac`）

构建环境：macOS `26.6.2 (25G83)`，`clang/clang++` + `/Users/Shared/MacKernelSDK`（`build.sh` 原样零报错、零警告通过）。

| 检查项 | 实测结果 |
|---|---|
| 产物路径（测试机） | `~/s0i3-lab/src/phxs0ix-wujie14pro/build/PhxS0ix.kext` |
| 产物类型 | `Mach-O 64-bit kext bundle x86_64`（`109 KB`） |
| `Info.plist` 校验 | `plutil -lint`: `OK`（`21.5.1` / `wujie14pro-stage1`） |
| `Contents/MacOS/PhxS0ix` SHA-256 | `ec605ee834df2b4f8be1deb3ebb0290663df9869be577cb439169eb13920e583` |
| `Contents/Info.plist` SHA-256 | `348c895303d2610171584d2f66e5967bab1ee904b1f34099849f137c09833abd` |
| 反汇编 EC MMIO 地址检查 | `0xfe0b0400` in `.text`: **`False`**；`0xfe800400` in `.text`: **`False`** |
| 反汇编显式 `in/out` I/O 端口 | `0x400`, `0x402`, `0x408`, `0x420`, `0x424`（无任何 `0x800/0x802/0x808/0x820/0x824` 端口） |
| 敏感字符串审计 | 仅 9 条全部为只读 `"disabled"` 说明/日志，无激活代码路径 |
| 内核符号解析（vs `/System/Library/Kernels/kernel`） | 共 337 个未定义符号；除 7 个标准 IOKit/libkern/PCI/ACPI 类符号外全部直接命中 `25G83` 内核（`_pmKextRegister`、`_pmUnRegister`、`_sysctl_io_string`、`_registerPrioritySleepWakeInterest` 均已验证存在） |
| 现有守护脚本兼容性 | `/Users/Shared/gpu/phxcppcd.sh` 与 `/usr/local/libexec/phxwake.sh` 均零冲突；GPU 未断电时 `phxwake.sh` 见 `GRBM_STATUS != 0` 会直接安全退出 |

---

## 3. Stage 1 安全部署前检查与操作方案（暂未修改 `disk0s1`）

> [!CAUTION]
> 当前测试机 `diskutil list external` 显示**外置恢复 U 盘未插入**。按安全红线，**在插入并确认恢复 U 盘（原 S4 稳定 EFI）在手之前，不得修改 `disk0s1/EFI/OC/config.plist` 或切换 `hibernatemode`。**

### 3.1 前置备份与准备
1. 插入已校验的 S4 恢复 U 盘（确认**绝不挂载修改它**，仅作应急回退盘）。
2. 在测试机挂载内置 `disk0s1` 并制作 Stage 1 专用备份（只写测试机本地）：
   ```bash
   sudo mkdir -p /Users/Shared/s0i3-stage1-backup
   sudo diskutil mount disk0s1
   sudo cp /Volumes/EFI/EFI/OC/config.plist /Users/Shared/s0i3-stage1-backup/config.plist.s4-baseline
   pmset -g custom > /Users/Shared/s0i3-stage1-backup/pmset-s4-baseline.txt
   ```
3. 拷贝 `PhxS0ix.kext` 与 `SSDT-DEEPIDLE.aml` 至内置 `disk0s1/EFI/OC/`（保留原 `PhxSleepPolicy.kext` 与 `SSDT-S3-S4.aml` 文件在盘上，仅在 `config.plist` 中切换 `Enabled`）：
   - `EFI/OC/Kexts/PhxS0ix.kext` ← `~/s0i3-lab/src/phxs0ix-wujie14pro/build/PhxS0ix.kext`
   - `EFI/OC/ACPI/SSDT-DEEPIDLE.aml` ← 本仓库 `upstream-ref/acpi/SSDT-DEEPIDLE.aml`

### 3.2 Stage 1 最小单变量 `config.plist` 变更
- `ACPI -> Add`:
  - `SSDT-S3-S4.aml`: `Enabled = false`
  - `SSDT-DEEPIDLE.aml`: `Enabled = true`
- `Kernel -> Add`:
  - `PhxSleepPolicy.kext`: `Enabled = false`
  - `PhxS0ix.kext`: `Enabled = true`
- `NVRAM -> boot-args`: **暂不加任何新调优参数**；若首次启动需逃生，在 OpenCore/NVRAM 加 `-phxs0ixoff` 即可彻底跳过 `pmKextRegister`。
- **全部 `PhxS0ix` 保持安全默认值**（验证 Stage 1 不改任何 sysctl）：
  - `debug.phxs0ix_cstate = 0`（MWAIT C1）
  - `debug.phxs0ix_idle_cstate = 0`（运行期股票 `sti; hlt; cli`）
  - `debug.phxs0ix_oshint = 0`、`debug.phxs0ix_hpetfix = 0`、`debug.phxs0ix_d3hot = 0`、`debug.phxs0ix_acpi_ps3 = 0`、`debug.phxs0ix_aspm_l12 = 0`
  - `debug.phx_pm_dcn_s0i3 = 0`、`debug.phx_deep_idle_resume = 1`（现有 B68 默认）
- 系统电源模式切换为非休眠 Deep Idle：
  ```bash
  sudo pmset -a hibernatemode 0
  ```

### 3.3 采集与验收步骤
1. 重启进入内置盘 macOS，等待 ≥ 20 秒让 `lateInit` 完成，采集睡眠前基线：
   ```bash
   bash ~/s0i3-lab/tools/collect-s0i3-diag.sh stage1-pre
   ```
   **必须确认**：
   - `debug.phxs0ix_ready = 1`
   - `debug.phxs0ix_ec_ready = 0`、`debug.phxs0ix_ec_mods = 0`、`debug.phxs0ix_lps0 = 0`、`debug.phxs0ix_rsmu_auto = 0`
   - `debug.phxs0ix_ec_ram = disabled_wujie14pro_no_erax`
   - `debug.phxs0ix_gpe_mask = 512`（`0x0200`）
   - `debug.phxs0ix_bus4_fn1` 为 `1022:1502`（`0x15021022`）
   - `debug.phxs0ix_acpi_found` 确认枚举出 `AZAL/I2CD/HDAU/XHC0/XHC1/XHC2/XHC3/XHC4/NHI1/ACP/NVME`
   - `debug.phxs0ix_pmc_ready = 1`（只读 `idlemask/scr1/scr4` 正常可读）
   - `debug.phxs0ix_cbase`（预期 `0x413`）
2. 执行 **1 轮 15 秒合盖测试** → 开盖（或短按电源键），计时亮屏恢复时间；采集睡眠后快照：
   ```bash
   bash ~/s0i3-lab/tools/collect-s0i3-diag.sh stage1-post1
   ```
3. **Stage 1 验收门控**：
   - `debug.phxs0ix_sleeps >= 1`、`debug.phxs0ix_last_sleep_type == 7`、`debug.phxs0ix_bsp_halts >= 1`；
   - `pm1_sts_wake` / `gpe0_sts_wake` 能准确捕获合盖/开盖（`GPE 0x09` = `0x0200`）或电源键（`PWRBTN_STS` = `0x0100`）；
   - 开盖或短按电源键 **1~2 s 内亮屏**，无黑屏、无闪屏、无 GPU Hang、无 `phx_irq_stat ovf`；
   - **重点外设复查**（连续 3 轮无退化）：
     - MT7921K Wi-Fi（`en0` 连通、`awdl0: active`、无 MCU 超时）
     - MT7921K 蓝牙（`SRS_7922` 存活且可重连）
     - I2C 触控板（指针与多指手势正常，确认是否触发 `i2cwake`）
     - SN6140 扬声器 & `AMDMicrophone` 录音
     - VCN 4.0.2 硬解（`debug.phx_vcn_*` 或播放 4K 视频）
     - 零 Panic、零硬锁死。

### 3.4 秒级回滚至 S4 方案
- **桌面可用时**：
  ```bash
  sudo diskutil mount disk0s1
  sudo cp /Users/Shared/s0i3-stage1-backup/config.plist.s4-baseline /Volumes/EFI/EFI/OC/config.plist
  sudo pmset -a hibernatemode 25
  sudo reboot
  ```
- **黑屏或卡死时**：插上 untouched 的 S4 恢复 U 盘，按开机启动菜单选择 U 盘引导回到稳定 S4 桌面，再执行上述 `config.plist` 与 `hibernatemode 25` 恢复命令。
