# 无界 14 Pro vs 上游无界 14 — S0i3 硬件与 ACPI 精确差异档案

生成日期：2026-12-24  
数据来源：
- 无界 14 Pro 原始 ACPI 二进制（`acpi-dumps/raw/`）与 `iasl-macos` 反编译源码（`acpi-dumps/dsl/`）
- macOS Tahoe `26.6.2 (25G83)` `/System/Library/Kernels/kernel` 只读反汇编
- 上游参考：`upstream-ref/phxs0ix/PhxS0ix.cpp`（v21.5.0）

---

## 1. 核心硬件与寄存器对照表

| 维度 | 上游 `lhdswl`（无界 14 非 Pro） | 本机（无界 14 Pro · 同方 `1d05:140b`） | 证据来源 | `PhxS0ix.cpp` 改动要求 |
|---|---|---|---|---|
| **BIOS S0i3 能力** | `LOW_POWER_S0_IDLE_CAPABLE = True` | **`LOW_POWER_S0_IDLE_CAPABLE = True`**（`Flags = 0x0020C5BD`，INSYDE EDK2） | `acpi-dumps/raw/FACP-1.aml` | 原生支持，无需魔改 BIOS |
| **PM1a_EVT / PM1a_EN** | `0x0800` / `0x0802` | **`0x0400` / `0x0402`** | `FACP-1.aml` | **必改**：`kPortPm1Sts=0x0400`, `kPortPm1En=0x0402` |
| **PM1a_CNT / PM_TMR** | `0x0804` / `0x0808` | **`0x0404` / `0x0408`** | `FACP-1.aml` | **必改**：`kPortPmTmr=0x0408` |
| **GPE0_STS / GPE0_EN** | `0x0820` / `0x0824` | **`0x0420` / `0x0424`**（`GPE0_LEN = 8`） | `FACP-1.aml` | **必改**：`kPortGpe0Sts=0x0420`, `kPortGpe0En=0x0424` |
| **ACPI `_CST` C2 / C3** | `0x0414` / `0x0415` | **`0x0414`**（18 µs）/ **`0x0415`**（350 µs） | `acpi-dumps/dsl/SSDT-5.dsl` | 一致（`gCStateBase = 0x0413` 保持通用） |
| **EC 设备名与 I/O** | `\_SB.PCI0.SBRG.EC0` | **`\_SB.PCI0.LPC0.H_EC`**（`PNP0C09`, `0x62/0x66`） | `DSDT.dsl` L5323 | **必改**：不要查找 `EC0` / `ECS3` |
| **EC `_GPE` 编号** | `0x0B`（bit 11 = `0x0800`） | **`0x09`**（bit 9 = **`0x0200`**） | `DSDT.dsl` L5361 (`Method (_GPE) { Return (0x09) }`) | **必改**：`kDefaultGpeMask = (1u << 0x09u)`（`0x0200`） |
| **合盖 `LID0` 与 EC `PWRB` 事件** | `EC0._Q0D` + `LID0._PRW = 0x0E` | **`H_EC._Q12`** → `Notify (LID0, 0x80)`；**`H_EC._Q14`** → `Notify (PWRB, 0x80)`（均走 `H_EC._GPE = 0x09`） | `DSDT.dsl` L5764, L5974, L5979 | 启用 `GPE 0x09` 即可收合盖/开盖与 EC 电源键中断 |
| **EC 物理 MMIO 映射** | `ERAX @ 0xFE0B0400`（256 B） | **`ECF2 @ 0xFE800400`**（255 B，且字段布局完全不同） | `DSDT.dsl` L5382 | **严禁映射或写入 `0xFE0B0400`**；首期强制关闭 `gEcMods=0`、`gLps0=0`、`gRsmuAuto=0` |
| **FCH GPIO `_AEI` 唤醒** | GPIO `0x00`（Edge ActiveLow） | **GPIO `0x00`（Edge ActiveHigh，PWRB）**；`0x12`=GPP6 WLAN、`0x3A`=XHC0、`0x3B`=XHC1、`0x3D`=AZAL、`0x3E`=ACP | `SSDT-23.dsl` `_AEI` & `_EVT` | 注意电源键极性差异（ActiveHigh），不强制覆写为 ActiveLow |
| **AMD PMC / PEP 设备** | `AMDI0009`（`1022:14e8` SMN） | **`AMDI0009` (`_CID = PNP0D80`)** | `SSDT-16.dsl` L190 | PMC MMIO / `OS_HINT(0x03)` / `MP1_EXT_SCRATCH1/4/5` 完全通用 |
| **无线 / 蓝牙** | Intel AX200 (`8086:2723` / `8087:0029`) | **MediaTek MT7921K** (`14c3:0608` @ `GPP6.WLAN`, USB `0e8d:0608` @ `XHC1.RHUB.PRT2.BUTH`) | `PCIInfo.txt` & `SSDT-16.dsl` | **高优先级实测点**：先测默认唤醒，再逐项验证 D3hot / ASPM L1.2 |
| **USB4 控制器** | 无 `1022:1669` 约束处理 | **有 `1022:1669`**（`SSDT-16/21` 含 `NHI0/1`，实时 PCI 可见 `NHI1 @ 100:0:6`）+ `GP19.XHC2 @ 100:0:0` | `ioreg` & `SSDT-16.dsl` / `SSDT-21.dsl` | **必加**：把 `XHC2`、`NHI0`、`NHI1`、`ACP` 加入 `_PS3` 与 `1022:1669`/`1022:1502` 纳入可控 D3hot 掩码 |
| **PCI 内部总线与活跃 I2C** | `GP17/18/19` = Bus `3/4/5`；`I2CA` | **`GP17/18/19` = Bus `98/99/100`**（`0x62/0x63/0x64`）；活跃 I2C 为 **`I2CD`**（`AMDI0010` `_UID=3`，`DSDT.dsl` L7949） | `ioreg`（2026-12-24 实机）& `DSDT.dsl` | **必改**：移除硬编码 Bus 4 探测（动态匹配 `1022:1502`）；`kAcpiDevs` 使用 `I2CD` 替代 `I2CA` |
| **麦克风 (ACP 6.3)** | 未挂载独立 PDM kext | **`AMDMicrophone.kext` v1.1.1**（`1022:15e2` rev `0x63`） | `AMDMicrophoneDevice.cpp` L381-395 | 已在 `kIOAudioDeviceSleep` 调用 `powerOff()` 关闭 PGFSM，天然兼容 S0i3 |

---

## 2. `SSDT-16.dsl`（`AMDI0009` PEP）S0i3 约束设备清单

无界 14 Pro 固件在 `SSDT-16.dsl` 中声明的 S0i3 约束设备如下（进入真 S0i3 前必须确认对应 IP 不再出现在 `debug.phxs0ix_pmc_live` 的活跃阻塞掩码中）：

- **根桥 / 内部桥**：`GPP0`, `GPP1`（NVMe）, `GPP2`, `GPP5`, `GPP6`（MT7921K WLAN）, `GP17`（APU 核显/音频/USB）, `GP18`（IPU）, `GP19`（USB4 + XHC2/3/4）
- **端点设备**：
  - `GP17.VGA`（`1002:15bf` — 由 `PhxBringup` B68 `AllowGfxOff + dcnS0i3Sleep + PowerDownVcn` 处理）
  - `GP17.AZAL`（`1022:15e3` SN6140 HDA）与 `GP17.HDAU`（`1002:1640` HDMI Audio）
  - `GP17.ACP`（`1022:15e2` — 由 `AMDMicrophone` PGFSM powerOff 处理）
  - `GP17.XHC0`（`1022:15b9`）、`GP17.XHC1`（`1022:15ba`，含 `PRT2.BUTH` MT7921K 蓝牙）
  - `GP18.IPU`（无驱动端点，需确认是否需要 D3hot）
  - **`GP19.XHC2`、`GP19.XHC3`（`1022:15c0`）、`GP19.XHC4`（`1022:15c1`）**
  - **`GP19.NHI0`、`GP19.NHI1`（`1022:1669` USB4 Host Interface — 上游原版遗漏项！）**
  - `GPP1.NVME`（Kingston `2646:5014`）
  - `GPP6.WLAN`（MediaTek MT7921K `14c3:0608`）

---

## 3. macOS Tahoe `26.6.2 (25G83)` XNU 内核 PM ABI 验证记录

只读反汇编 `/System/Library/Kernels/kernel` 结果：
- `_pmKextRegister` (`0xffffff80003efca0`)：首条版本检查指令为 `cmpl $0x66, %edi` → **`PM_DISPATCH_VERSION == 102`**，与 `PhxS0ix.cpp` `static_assert` 一致。
- `_pmCPUHalt` (`0xffffff80003ef3b0`)：通过 `callq *0x48(%rax)` 分发 `pmDispatch_t.pmCPUHalt`，符号 `_xcpm_cpu_halt`、`_xcpm_exit_halt`、`_lapic_interrupt_base` 均完整存在。
- 结论：**无需为了 S0i3 强制升级到 Tahoe 26.7.3，`26.6.2 (25G83)` 即可直接对接 `pmKextRegister(102)`。**
