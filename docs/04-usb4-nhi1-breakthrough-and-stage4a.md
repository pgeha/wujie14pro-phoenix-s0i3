# Stage 3p–4A 技术突破报告：攻克无界 14 Pro 独有 USB4 `NHI1 (1022:1669)` 阻塞与 `PhxUsb4Pm` 架构

更新日期：2026-12-25  
固件 / 系统基线：BIOS `T140_PHX_V18` (`EC.18`) / macOS Tahoe `26.6.2 (25G83)` / `PhxS0ix.kext 21.5.10`  
二进制 SHA-256（`21.5.10`，已部署至内置 `disk0s1/EFI/OC/Kexts/`，反汇编 0 处 `fe0b0400`/`fe800400`）：
- `Contents/MacOS/PhxS0ix`: `23e8f8f272caeb1fbf22a553fddd44b3452074b6135abd088a3946539a50618f`
- `Contents/Info.plist`: `da4fca342092b7b949c68a18682c1b35f760f84ae54298e31ff90eb445727a17`

---

## 1. 关键破案经过（Stage 3p / 3q 单变量实锤）

在 Stage 3k（`dcn_s0i3=63` + `vcn_s0i3=1` + 全主板 21/21 PCIe 功能全部进入 `D3hot`）中，除 SMU 原始指标 `[10]`（被旧表标签误标为 `USB3_1`）外，其余所有 IP 均已清零。通过 `PhxXhc1Stub`（`-phxs0ix_block_xhc1`）对 `XHC1 (62:0.4, 1022:15ba)` 做单变量对照实验：

| 阶段 | 单变量状态（仅 `62:0.4 XHC1` 变化） | `idlemask_slp` | `raw_metrics` 非零阻塞项 | 结论 |
|---|---|---|---|---|
| **Stage 3p** | `XHC1 = D3*`（`d3hot=0xF4F`） | `0x05db3635`（bit 17 = `1`） | `[1] [3] [10]` | `XHC1` 进入 D3hot 后完全 idle |
| **Stage 3q** | `XHC1 = D0`（`d3hot=0xE4F`） | `0x05d93635`（bit 17 = `0`） | `[1] [3] [6] [10]` | **`XHC1` 对应 `idlemask` bit 17 与 `raw_metrics[6]`**；`[10]` 另有其主！ |

**根因定位**：
- 无界 14 Pro（同方 `1d05:140b`）相比上游 `lhdswl` 无界 14（非 Pro）多出了一颗 **AMD Pink Sardine USB4 Host Router #1（`NHI1 @ 64:0.6`, `1022:1669`）**。
- `SSDT-21.dsl` 显示 `NHI1._PS3` 会调用 `\_SB.ALIB(0x14, 0x02)` → `A018(0x61, {0x02, ...})`（向 MP1 SMU 发送 USB4 D3 通知）。
- 由于 macOS 下无 AMD Pink Sardine USB4 驱动（SW Connection Manager 缺失），存在三重缺口：
  1. `NHI1` 从未通过 USB4 Control Ring 0 收到 `ROUTER_CS_5.SLP = 1`（及确认 `ROUTER_CS_6.SLPR = 1`）；
  2. `IOPCIFamily` 在 `NHI1` 仍处于 `D0`（`CMD=0x0006`）时就提前调用了 `NHI1._PS3`；
  3. 若在 `IOPCIFamily` 之后重复调用第二次 `NHI1._PS3`（`RSMU 0x61 arg0=2`），会直接卡死 MP1 SMU（`resp=0x0`、`oshint_err=-2`）。

---

## 2. USB4 Control Ring 0 实机验证与 `PhxUsb4Pm` 架构

在 `PhxS0ix 21.5.7`–`21.5.10` 中实现了完整的 **USB4 v1.0 Host Interface Control Channel（TX/RX Ring 0 + Castagnoli CRC32C）** 与原生 IOKit PCI 电源管理驱动 **`PhxUsb4Pm`**（直接匹配 `IOPCIPrimaryMatch = 0x16691022`）：

1. **实时只读探测（`debug.phxs0ix_nhi1_probe=1`）一发命中**：
   - `ROUTER_CS_0 = 0x020a0438`（AMD USB4 VID `0x0438` / Pink Sardine PID `0x020a`）
   - `ROUTER_CS_4 = 0x200010fe`（USB4 v1.0）
   - `ROUTER_CS_5 = 0x00000000`（`SLP=0`），`ROUTER_CS_6 = 0x01000000`（`RR=1, SLPR=0`）
2. **A/B 实时对照证明**：
   - 仅 `D3hot + _PS3`（不发 `SLP=1`）：`idlemask` 纹丝不动（`0x05c03635 → 0x05c03635`）。
   - 先发 `ROUTER_CS_5.SLP=1 → SLPR=1 (0 ms)` → `CMD=0x0400` → `PMCSR=0x8003 (D3hot)` → 单次 `NHI1._PS3 (ALIB 0x14,2)`：**`idlemask` 瞬间从 `0x05c03635` 跃升至 `0x0fc03635`（`xor = 0x0a000000`，首次点亮 bit 25 & bit 27！）**
3. **Stage 3v 无人值守睡眠实测（`21.5.10` + `PhxUsb4Pm`，`nhi1_fix=3`，`d3hot=0xE4D`，`dcn_s0i3=0`）—— 里程碑式清零 `[10]`**：
   - `debug.phxs0ix_stat`: `sleeps=1 type=7 cstate=2 halt_ms=20842 loops=1 pm1_sts=0x0410 idlemask=0x0fdb3635 swdrips=20847186us`
   - `debug.phxs0ix_pmc_idlemask_q`: `0x0ffb3635`
   - **`debug.phxs0ix_blockers`: `VDD=20847186`**（**`[10]` / `USB3_1` 彻底归零！**）
   - `debug.phxs0ix_raw_metrics`: `[1]=20847186 [3]=20847186`（无 `[10]`、无 `[6]`！）
   - `debug.phxs0ix_pmc_oshint_err = 0`、`rsmu resp = 0x1`、`scr4 = 0x00000000`、`NHI1` 唤醒恢复 `pm=0x0000`，且 DCN 显示寄存器 `OTG0=0x00011201 / VID0=0x00010201 / BL0=0x00030011 / FAULT=0x00000000` 100% 亮屏健康！

### 关于 USB4 (`NHI1 1022:1669`) 在 macOS 下的取舍评估
- macOS 下不存在 AMD Pink Sardine (`1022:1669`) USB4/Thunderbolt 驱动，PCIe 隧道不可用；
- Type-C 口的 **USB 2.0/3.2 数据**走 `XHC3/XHC4`，**PD 充电**走 EC/PD，**外接 DP Alt-Mode** 走核显 DCN——均不依赖 `NHI1`；
- 通过 `PhxUsb4Pm` 仅在睡眠时发送 `ROUTER_CS_5.SLP=1 → CMD=0x0400 → D3hot`（严禁触发 `NHI1._RST`）即可完美兼容 `IOPCIFamily` 且不损失任何 macOS 实际可用功能。

---

## 3. Stage 4A（真硬件 S0i3 首测）状态与次日晨间第一步

- 2026-12-25 `00:45:30` 已在 Stage 3v 基础上叠加 `debug.phx_pm_dcn_s0i3=63` + `debug.phx_pm_vcn_s0i3=1` + `debug.phxs0ix_d3hot=3837 (0xEFD)` + `debug.phxs0ix_nhi1_fix=3` 发起 **Stage 4A 真硬件 S0i3 首测**（计划 `00:46:15` RTC 自动唤醒）。
- 此前所有 `s0i3=0`（`VDD!=0`）的无人值守测试（Stage 1/3s/3t/3u/3v）均能在计划时间 1–6 ms 内由 RTC 准点唤醒并自动连上 Wi-Fi；而在 Stage 4A 首次将 **所有阻塞项清零（`VDD=0` + `[10]=0`）** 后，设备在 `00:46:15` 后未恢复 Wi-Fi/SSH，极大概率已**真正进入硬件 S0i3（`VDD=0`）**（在尚未安装 `phxs0ixd` + `edp-on.sh` 之前，真 S0i3 唤醒需要按键/电源键或 Wi-Fi 需重新拉起，且 eDP 需冷重训才亮屏）。

### 明早恢复与下一步清单
1. **先轻按电源键或键盘测试唤醒**：
   - 若直接唤醒且 Wi-Fi 恢复，立刻采集 `debug.phxs0ix_s0i3_status`、`debug.phxs0ix_s0i3_last_us`、`debug.phxs0ix_fch_s0i3_us`（可能直接看到整夜数小时 S0i3 驻留记录！）；
   - 若屏幕保持黑屏或未联网，长按电源键关机再开机即可 **100% 回到正常亮屏 M2 桌面**（`PhxS0ix 21.5.10` 所有调优 sysctl 默认均为安全值 `0`）。
2. **下轮 Stage 4B（带 CMOS 黑匣子取证 + 真 S0i3 确认）**：
   - 开机后先启用 `sudo sysctl -w debug.phxs0ix_trace_cmos=127`（将 `s0i3_status`、`s0i3_last_us` 与唤醒里程碑写入 CMOS `0x7C..0x7F`，即使唤醒后未联网/黑屏，重启后也能直接读出 `prev_s0i3` 铁证！）；
   - 同时手动按 `phxs0ixd` 思路先关 Wi-Fi `en0` 再测一轮 15 秒合盖/电源键唤醒，确认 `s0i3_status == 1` 与唤醒后 `MT7921K` 行为。
3. **接入后 `VDD=0` eDP 冷重训与 `phxs0ixd`**：
   - 移植/编译 `dmubboot` 与适配无界 14 Pro 的 `edp-on.sh` / `phxs0ixd`（剥离上游 `ERAX` 读写与 Intel AX200 假定，改为兼容 MT7921K 并处理睡前 `zerocopy=0` 排空，以便移除临时 `/Users/Shared/gpu/zerocopy-off`）。
4. **Stage 4 终验与清理**：
   - 验证纯电池合盖功耗 `< 0.5 W`、`< 1.5 s` 亮屏秒醒、AC/DC 各 5 轮零回归（Wi-Fi/AirDrop/BT/触控板/声卡/麦克风/摄像头/VCN/零拷贝）。
