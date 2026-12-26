# Mechrevo Wujie 14 Pro — AMD Phoenix (Ryzen 7 7840HS / Radeon 780M) True Hardware S0i3 Bring-Up on macOS

> **Deep hardware reverse-engineering, Linux-vs-macOS register ground-truth analysis, and full Modern Standby (S0i3) implementation for Tongfang `1d05:140b` (Mechrevo Wujie 14 Pro) running macOS Tahoe 26.6.2 (`25G83`).**

[![Platform](https://img.shields.io/badge/CPU-Ryzen%207%207840HS%20(Phoenix)-orange)](#target-hardware)
[![GPU](https://img.shields.io/badge/iGPU-Radeon%20780M%20(GC%2011.0.1)-red)](#key-hardware-breakthroughs)
[![S0i3](https://img.shields.io/badge/Hardware%20S0i3-12h%20Overnight%200%25%20Drop-brightgreen)](#verified-results)
[![Relay](https://img.shields.io/badge/Standby%20Relay-S0i3%20%E2%86%94%20S4%20Verified-blueviolet)](docs/07-s0i3-s4-standby-relay.md)
[![macOS](https://img.shields.io/badge/macOS-Tahoe%2026.6.2%20(25G83)-blue)](#target-hardware)

---

## Overview / 项目简介

Bringing up **true hardware S0i3 (Modern Standby / `VDD = 0`)** on an AMD Phoenix APU under macOS requires every single SoC IP block (CPU CC6/PC6, GFX11 GFXOFF, DCN 3.1.4, VCN 4.0.2, USB4 NHI1, IPU, XHC0–4, PCIe endpoints) to satisfy SMU `76.27.0` (`smu_program = 4`) idle constraints simultaneously—and then cleanly re-initialize a cold-powered-down DCN 3.1.4 eDP pipeline, Metal GPU, VCN, and peripherals within ~2 seconds on wake.

This repository documents the complete hardware investigation and open-sources the Wujie 14 Pro adaptation of `PhxS0ix.kext`, `phxs0ixd`, `phxcppcd.sh`, decompiled Tongfang ACPI tables, and sanitized Linux-vs-macOS register dumps that achieved:

- **True Hardware S0i3 (`debug.phxs0ix_s0i3_status = 1`)** with **96.6%–99.65% hardware residency** (exact microsecond agreement between SMU `timein_s0i3_lastcapture` and FCH S0i3 counter; `4 mW` RAPL package power; verified **12 h 5 m overnight on pure battery with `71% → 71%` (0% drop)** and zero spurious wakes).
- **Automatic S0i3 ↔ S4 Standby Relay (`wujie14pro-s0i3-s4-v2`)**: dynamic `IOPMInstallSystemSleepPolicyHandler` keeps short lid-close sleep in zero-write True S0i3 (~2 s instant wake), automatically hands off via silent DarkWake RTC to **ACPI S4 Hibernate (0.00 W power-off)** after a configurable battery timeout (default 3 h) or low-battery threshold (default 15%), persists `IOHibernateRTCVariables` to NVRAM `/options`, re-evaluates `PNP0C09._REG(3, 1)` on S4 resume, and cleanly re-arms S0i3 for the next cycle (see [07-s0i3-s4-standby-relay.md](docs/07-s0i3-s4-standby-relay.md)).
- **One-register hardware GFXOFF fix (`SDMA0_F32_CNTL.HALT`)**: drops macOS desktop idle Radeon 780M power from `99% busy / 2700 MHz / 11–12 W` down to **`0% busy / 800 MHz / ~1.5 W`** (total battery lit desktop power **4.19 W**) and unblocks SMU `idlemask` bit 7 (`GFXOFF`).
- **USB4 `NHI1 (1022:1669)` `PhxUsb4Pm` driver**: sends USB4 Control Ring 0 `ROUTER_CS_5.SLP=1 → SLPR=1` before `IOPCIFamily` D3hot + single `NHI1._PS3`, clearing `idlemask` bit 25.
- **Zero EC MMIO hazards**: strictly eliminates upstream Wujie 14 `0xFE0B0400 (ERAX)` writes, blind `0xFE800400 (ECF2)` writes, nonexistent `ECS3` calls, and `ITS0/P3TA` RSMU power-table overrides (verified via `otool -tV` binary audit).
- **~2 s Cold eDP Retrain & Full Subsystem Recovery**: built-in `2880x1800@120Hz` eDP (`UNIPHY_A`), DCN 3.1.4 VMID=15 Zero-Copy (`phxfb_zerocopy=1`), Metal (`mtlprobe 4096/4096`), VCN 4.0.2, MMHUB 3.0.1, MediaTek MT7921K Wi-Fi + Bluetooth (`AirportMtkWlan/Bt v2.4.7`, AirDrop intact), camera, audio, touchpad, and physical lid/power-button wake.

---

## Key Hardware Breakthroughs / 核心硬件逆向发现

### 1. Root Cause of Blocked GFXOFF on macOS: `regSDMA0_F32_CNTL` (`0x0f89a`) Stuck in `HALT = 1`
By booting Arch Linux (`linux 7.x`, `amd-pmc` + `amdgpu`) on the exact same laptop to capture a working S0i3 register baseline ([linux-ground-truth-20261225.txt](logs/linux-ground-truth-20261225.txt), [linux-gfx-truth-20261225.txt](logs/linux-gfx-truth-20261225.txt)) and diffing full `RLC / IMU / GRBM / GC_CG / SDMA0` MMIO registers against macOS ([linux-rlc-gpm-dump-20261225.txt](logs/linux-rlc-gpm-dump-20261225.txt) vs [macos-rlc-imu-dump-20261225.txt](logs/macos-rlc-imu-dump-20261225.txt)), we isolated the single bit deadlocking Radeon 780M power gating on macOS:

| Register (dword offset) | macOS (before fix) | Linux Ground Truth / macOS (after fix) | Meaning |
|---|---|---|---|
| `regSDMA0_F32_CNTL` (`0x0f89a`) | `0x08084001` (**`HALT=1`**) | `0x08084000` (**`HALT=0`**) | Halted SDMA0 microcontroller blocks GFX CGCG/PG handshake |
| `regSDMA0_STATUS_REG` (`0x01285`) | `0x46dee557` (missing `0x800`) | `0x46deed57` (**`CGCG_FENCE=1`**) | SDMA0 signals idle fence to RLC |
| `RLC_GPM_INT_DISABLE_TH0` (`0x0ec4b`) | `0x00000000` | `0xffffffff` | RLC dynamic power gating active |
| `RLC_GPM_STAT` (`0x0ee6b`) | `0x00b40016` | `0x000c001a` | RLC exits busy deadlock |
| `SMU idlemask` bit 7 (`GFXOFF`) | `0` (S0i3 100% blocked) | **`1` (GFXOFF active)** | Radeon 780M drops from `99%/2700 MHz` → **`0%/800 MHz (~1.5 W)`** |

Clearing bit 0 (`phxctl wreg 0xf89a 0x08084000`) immediately unlocks hardware `GFXOFF` both for normal macOS desktop idle and for S0i3 entry.

### 2. USB4 `NHI1 (64:00.6, 1022:1669)` Sleep Handshake (`PhxUsb4Pm`)
Unlike upstream Wujie 14, the Tongfang `1d05:140b` Wujie 14 Pro exposes AMD Pink Sardine USB4 `NHI1 (1022:1669)` which holds SMU `idlemask` bit 25 (`0x02000000`) unless the USB4 Connection Manager puts the host router to sleep first. `PhxUsb4Pm` (inside [PhxS0ix.cpp](src/PhxS0ix/PhxS0ix.cpp)) opens Control Ring 0, issues `ROUTER_CS_5.SLP=1`, polls `ROUTER_CS_6.SLPR=1` (`slpr_ms = 0`), sets `CMD=0x0400 + D3hot`, and lets `IOPCIFamily` invoke `NHI1._PS3` (`ALIB 0x14,2`) exactly once in hardware order.

### 3. Tongfang `1d05:140b` Hardware & ACPI Safety Divergence
- **EC MMIO & ACPI**: Upstream Wujie 14 uses `ERAX @ 0xFE0B0400` and `H_EC.ECS3`; Wujie 14 Pro uses `ECF2 @ 0xFE800400` with **no `ECS3` method** and `_GPE = 0x09` (`0x0200`). `PhxS0ix.cpp` maps zero EC MMIO and audits `otool -tV` for 0 references to `0xFE0B0400`/`0xFE800400`.
- **GPIO 0 Power Button Wake**: Mirrors Linux `pinctrl-amd.c` (`Clearing debounce for GPIO #0 during suspend`) while preserving Wujie 14 Pro's `ActiveHigh` polarity (`SSDT-23._AEI`), paired with `H_EC GPE 0x09` (`0x200`) for lid open and IOKit `AppleClamshellState` in `phxs0ixd.c`.
- **DCN 3.1.4 eDP Cold Retrain**: Uses the laptop's own 12 KB VBIOS (`113-PHXGENERIC-001`, extracted from `VFCT` at offset `0x68`) + `dcn_3_1_4_dmcub.bin` + live-captured 4 GB UMA DCN globals (`FB=0x8000..0x80ff/+0x7a0`) to retrain UNIPHY_A 4-lane 5.40 Gbps eDP in ~2 s after `VDD=0`.

---

## Verified Results / 实机验证汇总

| Test Case | Power | Trigger | `s0i3_status` | Hardware Residency (SMU = FCH) | Wake & Subsystems | Log |
|---|---|---|---:|---|---|---|
| Stage 5I | AC | Manual `pmset sleepnow` | **1** | `8,340,547 us` (94.0%), RAPL `4 mW` | First True S0i3 on macOS + RTC wake | [stage5i-s0i3-20261225.txt](logs/stage5i-s0i3-20261225.txt) |
| Stage 6C | AC | `edpsuspend` + `dcn_s0i3=127` + `edp-on.sh` | **1** | `17,448,548 us` (97.1%) | **2 s lit wake**, Metal `4096/4096`, VCN/MMHUB/Wi-Fi/BT/Cam/Audio/TP/USB4 all OK | [stage6c-full-s0i3-edp-metal-20261225.txt](logs/stage6c-full-s0i3-edp-metal-20261225.txt) |
| Step 5A | AC | Cold boot + pure `local.phxs0ixd` | **1** | `19,116,853 us` (97.4%) / `14,425,477 us` (96.6%) | Fully automatic ~2 s lit wake, `VCN=1`, `MMVM=1`, `busy=0`, Metal `4096/4096` | [step5a-ac-daemon-s0i3-20261225.txt](logs/step5a-ac-daemon-s0i3-20261225.txt) |
| Step 5B | AC | DCN Zero-Copy (`phxfb_zerocopy=1`) | **1** | `16,965,821 us` (97.1%) | Zero-Copy drained & restored (`FAULT=0x0`, `zc_faults=0`), Metal `4096/4096` | [step5b-zerocopy-s0i3-20261225.txt](logs/step5b-zerocopy-s0i3-20261225.txt) |
| Step 5C | **Battery** | **Real physical lid close/open (2m 17s)** | **1** | **`136,527,284 us` (99.65%)**, `idlemask=0x3fdbbeb5` | GPE9 + GPIO0 wake, `darkWakePromote` lit wake, **4.19 W lit desktop**, Metal `4096/4096` | [step5c-pure-battery-real-lid-s0i3-20261225.txt](logs/step5c-pure-battery-real-lid-s0i3-20261225.txt) |
| Overnight | **Battery** | **12 h 5 m unattended overnight lid sleep** | **1** | **`43,502,637 ms` (12 h 5 m)**, `loops=1`, `blockers=none` | **Battery `71% → 71%` (0% drop over 12 h!)**, instant lid-open wake | [07-s0i3-s4-standby-relay.md](docs/07-s0i3-s4-standby-relay.md) |
| MTK v2.4.7 | AC | Official `AirportMtkWlan/Bt v2.4.7` Full Suite (S0i3 only) | **1** | `11,113,496 us` (95.7%) | Wi-Fi `802.11ax` + AirDrop + BT `SRS_7922` (`State: On`) + Zero-Copy + Metal intact (for S0i3↔S4 relay use `v2.4.2-s4fix`) | [mtk247-full-wifi-bt-s0i3-20261225.txt](logs/mtk247-full-wifi-bt-s0i3-20261225.txt) |
| **S0i3 ↔ S4 Relay** | **AC / Batt** | **Short S0i3 → 45 s RTC S4 Handoff → Power-Button S4 Resume → Post-S4 S0i3** | **1 → S4 → S0i3** | **`27,081 ms` S0i3 → `policy=4/mode=25` S4 (`16G`) → `10,395 ms` post-S4 S0i3 (`4 mW`)** | Zero-write short S0i3, silent DarkWake handoff, `PNP0C09._REG(3,1)` + 6 s `phxwake.sh`, BT `On` (`v2.4.2-s4fix`), Metal `4096/4096`, zero white screen (`phxfb_wake_deflash=0`) | [07-s0i3-s4-standby-relay.md](docs/07-s0i3-s4-standby-relay.md) |

---

## Target Hardware / 目标硬件规格

| Component | Details |
|---|---|
| Laptop / ODM | Mechrevo Wujie 14 Pro — Tongfang `1d05:140b` |
| BIOS / EC / SMU | `T140_PHX_V18` / `EC.18` / SMU `76.27.0` (`0x044C1B00`, `smu_program = 4`) |
| CPU / iGPU | AMD Ryzen 7 7840HS (Phoenix) / Radeon 780M (`1002:15bf`, GC 11.0.1, DCN 3.1.4, VCN 4.0.2, 4 GB UMA) |
| Panel | Built-in `2880x1800@120Hz` eDP (`UNIPHY_A / DIG0 / DP0`, 4-lane HBR2 5.40 Gbps) |
| Wireless | MediaTek MT7921K Wi-Fi 6 (`14c3:0608`) + Bluetooth (`0e8d:0608`, `AirportMtkWlan/Bt v2.4.7`) |
| Storage / USB4 | Kingston NVMe (`2646:5014`) / AMD Pink Sardine USB4 `NHI1 (1022:1669)` |
| OS & GPU Stack | macOS Tahoe `26.6.2 (25G83)` + `PhxBringup` (B68) / `PhxAccel` / `NVMTL` |

---

## Repository Layout / 仓库结构

```text
.
├── README.md                                  # Overview, key discoveries, verified results
├── LICENSE                                    # MIT License & upstream credits
├── docs/
│   ├── 01-hardware-acpi-diff.md               # Tongfang 1d05:140b vs upstream Wujie 14 ACPI/EC/USB4 diff
│   ├── 02-porting-plan-and-safety-gates.md    # Staged bring-up plan, safety red lines, rollback gates
│   ├── 03-phase1-build-and-stage1-plan.md     # Phase 1 adaptation, MacKernelSDK build & otool audit
│   ├── 04-usb4-nhi1-breakthrough-and-stage4a.md # USB4 NHI1 (1022:1669) Control Ring 0 & PhxUsb4Pm analysis
│   ├── 05-stage4b-to-4j-xray-analysis.md      # CC6/PC6 (2-5 mW), FCH AOAC, and SMU metrics X-ray
│   ├── 06-sdma0-gfxoff-and-full-s0i3-bringup.md # Linux ground truth, SDMA0 0x0f89a root cause & full S0i3 bring-up
│   └── 07-s0i3-s4-standby-relay.md            # True S0i3 <-> S4 Standby Relay kernel policy, daemon & live verification
├── src/
│   ├── PhxS0ix/                               # Wujie 14 Pro PhxS0ix.kext (PhxS0ix.cpp, Info.plist, kmod_info.c, build.sh)
│   └── phxs0ixd/                              # Wujie 14 Pro daemons & scripts (phxs0ixd.c, phxcppcd.sh, phxwake.sh, plist)
├── acpi-dsl/                                  # Decompiled Tongfang 1d05:140b ACPI .dsl tables (sanitized, no raw .aml)
├── logs/                                      # Sanitized Linux ground-truth dumps, register diffs & macOS S0i3 logs
└── tools/
    └── collect-s0i3-diag.sh                   # Read-only S0i3 telemetry & peripheral health collector
```

---

## Building & Auditing `PhxS0ix.kext`

```bash
cd src/PhxS0ix
bash ./build.sh /path/to/MacKernelSDK

# Mandatory red-line binary audit: must report 0 matches
otool -tV build/PhxS0ix.kext/Contents/MacOS/PhxS0ix | grep -iE 'fe0b0400|fe800400'
```

## Phoenix `idlemask` Bit Reference (`SMU 76.27.0`, `program=4`, empirically verified)

- **Bit 5 (`0x00000020`)**: `DISPLAY` (DCN 3.1.4)
- **Bit 7 (`0x00000080`)**: `GFXOFF` (GC 11.0.1 — unlocked by `0x0f89a = 0x08084000`)
- **Bit 10 (`0x00000400`)**: `IPU` (`63:00.1`, `1022:1502`)
- **Bit 11 (`0x00000800`)**: `VCN` (`4.0.2`, `smu 0x06 0`)
- **Bit 15 (`0x00008000`)**: AC/PD state (`1` on pure battery, `0` on AC — does not block S0i3)
- **Bit 17 (`0x00020000`)**: `XHC1`
- **Bit 19 (`0x00080000`)**: `XHC3`
- **Bit 20 (`0x00100000`)**: `XHC4`
- **Bit 25 (`0x02000000`)**: `NHI1` (`64:00.6`, `1022:1669`) / `00:04.1`

---

## Credits & Acknowledgments / 致谢

- [lhdswl/mechrevo-wujie14-macos-tahoe](https://github.com/lhdswl/mechrevo-wujie14-macos-tahoe) — upstream `PhxS0ix`, `PhxBringup`, `dmubboot`, and `edp-on.sh` architecture.
- [luuumi-dev/nullarc](https://github.com/luuumi-dev/nullarc) & [QiRanChenk/nullarc](https://github.com/QiRanChenk/nullarc) — AMD Phoenix native Metal / RADV / VCN macOS graphics stack.
- [Arxusion/AirportMtkWlan](https://github.com/Arxusion/AirportMtkWlan) — MediaTek MT7921K native Wi-Fi 6, AWDL/AirDrop, and Bluetooth driver suite (`v2.4.7`).
- Linux kernel `drivers/platform/x86/amd/pmc`, `drivers/gpu/drm/amd/amdgpu`, and `drivers/pinctrl/pinctrl-amd.c` — invaluable ground-truth reference for AMD Phoenix SMU, RLC/SDMA0, and GPIO suspend semantics.

## Disclaimer / 免责声明

This repository is intended for hardware research and educational purposes on **Mechrevo Wujie 14 Pro (Tongfang `1d05:140b`)**. Do **not** blindly apply EC MMIO offsets, VBIOS images, or D3hot masks across different OEM boards. Always keep an independent recovery EFI before modifying kernel extensions.
