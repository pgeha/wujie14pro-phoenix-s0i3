# 无界 14 Pro S0i3 分阶段移植计划与安全门控

## 安全红线（每次实验必须遵守）

1. **恢复 U 盘不动**：恢复 U 盘（`disk6s1`）始终保持当前已验证的 **S4 稳定 EFI**，任何 S0i3 实验若黑屏或卡死，直接插 U 盘即可 100% 回到 S4 桌面。
2. **保留逃生开关**：
   - `PhxS0ix` 支持 `boot-args` `-phxs0ixoff`（彻底关闭 `pmKextRegister`）与 `-phxs0ix_no_idle`（关闭运行期 `MachineIdle`）。
   - S0i3 与 S4 互斥：测试 S0i3 时临时在 `config.plist` 中禁用 `PhxSleepPolicy.kext` 和 `SSDT-S3-S4.aml`，启用 `SSDT-DEEPIDLE.aml` 与 `PhxS0ix.kext`，并执行 `sudo pmset -a hibernatemode 0`；回退 S4 时恢复原 `config.plist` 与 `hibernatemode 25` 即可。
3. **禁止盲写未知 EC MMIO**：在未彻底反编译确认 `ECF2 @ 0xFE800400` 字段含义之前，严禁对任何 EC RAM 物理地址执行写操作（彻底剥离原版 `0xFE0B0400` 映射代码）。

---

## 四阶段研发路线

### Stage 0：离线审计与代码清理（当前已完成审计，待改写源码）
在 `src/phxs0ix-wujie14pro/PhxS0ix.cpp` 实施以下最小改造并编译通过：
1. FADT 端口改为 `0x0400 / 0x0402 / 0x0408 / 0x0420 / 0x0424`（后续可升级为动态解析）。
2. `kDefaultGpeMask` 改为 `(1u << 0x09u)`（`0x0200` = `H_EC._GPE`）。
3. 彻底移除或默认硬禁用 `ERAX 0xFE0B0400`、`EC0.ECS3(5/6)`、`ITS0/P3TA` RSMU 电池表写入逻辑（避免误写同方 EC）。
4. 扩展 `kAcpiDevs`（`_PS3/_PS0` 列表），补入 **`XHC2`、`NHI0`、`NHI1`**（USB4 `1022:1669`），并在 `discoverPci()` 中将 `1022:1669` 与 `1022:1502`（无驱动端点）纳入可控 D3hot 掩码。
5. 移除对 `gGpioWake` 强制 `ActiveLow` 的假设（兼容无界 14 Pro GPIO `0x00` `ActiveHigh`）。

### Stage 1：安全基线 Deep Idle（`gCStateMode=0` MWAIT C1，`gOsHint=0`）
- **目标**：只验证 XNU `IOPMSystemSleepType == 7`（Deep Idle）的完整挂起/唤醒闭环，不追求低功耗。
- **验收标准**：
  - 合盖后正常息屏进入 Deep Idle（`debug.phxs0ix_sleeps` 递增、`lastSleepType == 7`）；
  - 开盖或短按电源键 **1~2 秒内亮屏恢复桌面**，无闪屏、无黑屏、无 GPU Hang；
  - 重点检查 **MT7921K Wi-Fi（`en0`/`awdl0`）、MT7921K 蓝牙（`SRS_7922`）、I2C 触控板、SN6140 扬声器、`AMDMicrophone`、VCN 4.0.2** 在不经过断电 S4 的情况下唤醒后是否全部存活且零 Panic。

### Stage 2：CPU 深度 C-State（`gCStateMode=2` CC6 `0x0415`，`gPc6En=1`）
- **目标**：验证 Zen 4 硬件 CC6 + PC6 进入与退出稳定性。
- **验收标准**：
  - 连续 3 轮合盖/开盖秒醒零冻结；
  - 可选单变量测试运行期 `gIdleMode=3`（自适应 C2/CC6），用 `WujieBar` 观察电池待机功耗下降幅度。

### Stage 3：AMD PMC `OS_HINT` + 逐项清零阻塞 IP（`gOsHint=1`）
- **目标**：读取 `debug.phxs0ix_pmc_live` 与 `debug.phxs0ix_raw_metrics` 的 21 个 IP `timecondition_notmet`，找出真正阻挡硬件 S0i3 的设备。
- **重点排查顺序**：
  1. `DISPLAY` / `GFX` / `VCN`：开启 `debug.phx_pm_dcn_s0i3=127`、`debug.phx_pm_vcn_s0i3=1`、`debug.phx_pm_gfxoff=1`、`debug.phx_deep_idle_resume=1`（已有 `PhxBringup` B68 完整支持）。
  2. `USB4_0` / `USB4_1` / `USB3_*`：通过 `_PS3` 与 PCI D3hot 处理 `NHI0/NHI1/XHC0..4`。
  3. `ACP`：确认 `AMDMicrophone` 的 PGFSM `powerOff()` 是否足以清空 `ACP` 阻塞位。
  4. `NBIO` / PCIe（NVMe `2646:5014` & **MT7921K `14c3:0608`**）：
     - 先查 `debug.phxs0ix_pcie_aspm` 看 Kingston NVMe 和 MT7921K 的 L1SS 能力；
     - 单独测试 `gAspmL12=1` 下 MT7921K 是否会引发唤醒掉线或 `AirportMtkWlan` MCU 超时（若触发，再针对 `MtkMwx.cpp` 补 S0ix 恢复路径）。

### Stage 4：真硬件 S0i3 达标验收
- **达标红线**：
  - `debug.phxs0ix_s0i3_status == 1` 且 `s0i3_last_us` 占比 > 95%；
  - 纯电池合盖功耗 `< 0.5 W`（连续睡眠 10 分钟掉电 ≤ 1%）；
  - 唤醒时间 `< 1.5 s`；
  - 插电（AC）与电池（DC）各连续 5 轮合盖唤醒零硬锁死、零 Panic、Wi-Fi/AirDrop/蓝牙/触控板/声卡/麦克风/VCN 硬解 100% 可用。
