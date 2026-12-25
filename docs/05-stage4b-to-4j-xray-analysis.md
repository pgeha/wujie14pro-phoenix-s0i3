# Stage 4B–4J X 光深度诊断与单变量排除报告

更新日期：2026-12-25  
固件 / 系统基线：BIOS `T140_PHX_V18` (`EC.18`, SMU `76.30.0` / `0x044C1E00`) / macOS Tahoe `26.6.2 (25G83)`  
当前部署内核扩展：**`PhxS0ix.kext 21.5.11`**（已部署至内置 `/dev/disk0s1`，`plutil -lint: OK`，`otool -tV` 0 处 `fe0b0400`/`fe800400`）  
- `Contents/MacOS/PhxS0ix` SHA-256：`1ce6383677712b4b899866255da8691e9082ef0aa6af9c8d8e50a3dd13e991c2`
- `Contents/Info.plist` SHA-256：`31d76a2b7f59601325ebd7067e2ac1d529b67d0c123aa074fa6211fca461d85e`

---

## 1. Stage 4A–4J 完整对照实验矩阵

| 阶段 | 关键变量变化 | 睡眠时长 | `idlemask_q` | `scr1_q` | `blockers` | `raw_metrics` 非零项 | RAPL 封装功耗 | `s0i3_status` |
|---|---|---|---|---|---|---|---|---|
| **Stage 4A** | `dcn_s0i3=63`, `vcn_s0i3=1`, `d3hot=0xEFD`, `nhi1_fix=3`, `cstate=2` | 25.8 min | `0x0ffb3e35` | `0xff000201` | `none` | `[1]` (100%) | 未测 | `0` |
| **Stage 4B** | `d3hot=0xEFF`（全主板 21/21 PCIe 全部 `D3*`） | 7.8 min | `0x0ffb3e35` | `0xff000201` | `none` | `[1]` (100%) | 未测 | `0` |
| **Stage 4C** | `cstate=4`（`maskLVT + 0x415`），RTC 自动唤醒 | 22.5 s | `0x0ffb3e35` | `0xff00020f` | `none` | `[1]` (100%) | 未测 | `0` |
| **Stage 4D** | `cstate=3`（`WBINVD + 0x415`）+ `acpi_ps3=0x883`（`AZAL\|I2CD\|NVME\|ACP`） | 5.1 s | `0x0ffb3e35` | `0xff00020f` | `none` | `[1]` (100%) | 未测 | `0` |
| **Stage 4E** | 睡前 `networksetup -setairportpower en0 off` + `phx_pm_ms=0` | 5.7 s | `0x0ffb3e35` | `0xff000202` | `none` | `[1]` (100%) | 未测 | `0` |
| **Stage 4F** | `PhxS0ix 21.5.11` 全量 X 光取证基线（`cstate=2`, `d3hot=0xEFF`, `dcn_s0i3=63`） | 26.8 s | `0x0ffb3e35` | `0xff00020f` | `none` | `[1]` (100%) | **`2 mW`** | `0` |
| **Stage 4G** | 启用 `PhxBringup` B68 隐藏位 `dcn_s0i3=255`（`0x80` DOMAIN0/1 PG）+ `bm_fix=3` | 11.0 s | `0x0ffb3e35` | `0xff000206` | `none` | `[1]` (100%) | **`5 mW`** | `0` |
| **Stage 4H** | `dcn_s0i3=255` + `d3hot=0xE4F`（不强行 D3hot `VGA/GP17`） | 21.1 s | `0x0ffb3e35` | `0xff000203` | `none` | `[1]` (100%) | **`4 mW`** | `0` |
| **Stage 4I** | 手动将 `DMCUB` 置入停机复位（`0x36b6=0x1800c6`, `0x36b7=1`）+ `dcn_s0i3=255` | 20.3 s | `0x0ffb3e35` | `0xff000201` | `none` | `[1]` (100%) | **`4 mW`** | `0` |
| **Stage 4J** | `cstate=1`（`0x414`）+ `acpi_ps3=0x883`（ACP/AZAL PGFSM OFF）+ `DMCUB` 复位 + `dcn_s0i3=255` | 计划 40 s | 待唤醒/CMOS 取证 | 待取证 | 待取证 | 待取证 | 待取证 | **未在 09:31:32 自动恢复网络**（已开 `trace_cmos=127` 黑匣子） |

---

## 2. Stage 4F–4I 获得的 5 项硬核底层实锤

1. **CPU 16/16 核心已 100% 进入深度硬件 CC6/PC6（平均仅 2–5 mW）**：
   - `debug.phxs0ix_cpu_diag` 实测（Stage 4F, 26.8 s）：
     - `rapl(esu=16 d=4143 pkg_uj=63217 avg_mw=2)`（整个 CPU 封装 26.8 秒仅消耗 `0.063 J` = **`2 mW`**）；
     - `bsp(mp=87704 ap=31934 cfg=0x484848 misc=0x104004b92 lvt=0x100dd tm=0/0)`（活动时间仅 `0.000086%`）；
     - `aps(n=15 mp_max=56886 ap_max=44267 cfg_xor=0x0 misc_and=0x104004b92 tm_max=0 lvt_unm=0x0)`（15 个 AP 配置完全一致，零 LAPIC 定时器残留）；
     - `pm1_cnt(live=0x0001 q=0x0001 a=0x0001)`（`BM_RLD=0`，无总线主控重载阻塞）。
2. **FCH AOAC（`0xFED81E40..0x7E`）全部干净**：
   - `debug.phxs0ix_aoac_diag` 证实 `I2CD`（`d8`）在 `onQuiesce` 自动断电，其余 `FUR0..4` / `I2CA..C` / `I3CA..D` 均保持断电（`ADDS=0`）。
3. **发现 `PhxBringup` B68 `dcnS0i3Sleep()` 隐藏位**：
   - 只读反汇编 `PhxBringup::dcnS0i3Sleep` 证实除文档中的 `0x01..0x20 (63)` 外，还包含：
     - `0x40 (64)`：当 `DMCUB_SCRATCH0 (0x36a3)` bit 0 (`dal_fw`) = 1 时，向 `0x36b8` 写入 `0x10080000`（`DMUB_GPINT__SLEEP`）；因当前运行 GOP 固件（`0x36a3 = 0x2`），该位被跳过；
     - `0x80 (128)`：对 DCN `DOMAIN0/1_PG_CONFIG (0x3540 / 0x3542)` 执行硬件断电门控并轮询 `PG_STATUS`。
4. **验证 `SSDT-26.dsl` ACP/AZAL PGFSM 下电路径**：
   - 实时脉冲 `AZAL._PS3 + ACP._PS3`（`ps3_pulse=0x10801`）可将 SMN `0x0900E790`（`mmRSMU_PGFSM_STATUS_ACP`）从 `0x0` 精准拉至 `0xA`（PGFSM OFF），`ps3_pulse=0x20801` 精准恢复 `0x0`。
5. **经验反推 Phoenix `table_version == 3`（SMU `76.30.0`）指标布局与 `idlemask` 对应**：
   - `MAX_NUM_METRICS == 16`（`[0..15]` 为 `lastcapture`，`[16..31]` 为 `totaltime` 镜像）；
   - 已通过单变量实验锚定的槽位：`[0]=DISPLAY`、`[3]=VDD`（`idlemask` bit 11）、`[6]=XHC1`（bit 17）、`[10]=USB4_1/NHI1`（bits 25/27）；`VCN` 对应 `idlemask` bit 5；
   - 当前唯一 100% 非零阻塞槽位为 **`raw_metrics[1]`**（`active_ips = 0x001FE779` 中 bit 1 为 `0`，对应 Linux `soc15_ip_blk` 中索引 `1` = `CPU`）。

---

## 3. Stage 4J 唤醒/重启后的第一时间检查清单

Stage 4J（`cstate=1` + `acpi_ps3=0x883` + `DMCUB` 复位 + `dcn_s0i3=255` + `trace_cmos=127` + `trace_awake=1`）在计划时间 `09:31:32` 后未自动恢复 SSH。轻按电源键唤醒或重启后，**第一时间读取 CMOS 黑匣子**：

```bash
sysctl debug.phxs0ix_prev_trace debug.phxs0ix_prev_aux debug.phxs0ix_prev_s0i3 debug.phxs0ix_prev_imlo debug.phxs0ix_prev_pmrd debug.phxs0ix_prev_pmcap debug.phxs0ix_stat debug.phxs0ix_s0i3_status debug.phxs0ix_raw_metrics
```

- 若 `prev_s0i3 & 0x01`（或 `s0i3_status == 1`）：**实锤 Stage 4J 已成功进入真硬件 S0i3！** 立即单变量拆解是 `cstate=1` 还是 `acpi_ps3=0x883 + DMCUB 复位` 触发的突破；
- 若 `prev_trace` 停在 `0xA5`（`BSP halt`）或 `0xA6/0xA7/0xA9`（唤醒阶段）：可精确判定是 `cstate=1` 无法被 RTC 唤醒还是 `NVME._PS3` / `ACP._PS3` 叠加 `DMCUB` 复位导致唤醒挂起；
- 若重启回桌面：所有调优 sysctl 默认均为安全 `0`，`/var/db/phxboot.pending` 不存在，100% 正常回到 M2 亮屏桌面。
