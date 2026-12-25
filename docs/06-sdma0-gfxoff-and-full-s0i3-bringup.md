# 06. Linux Ground Truth, `SDMA0_F32_CNTL.HALT` Root Cause, and Full True S0i3 Bring-Up

> This report documents the decisive breakthrough phase (Stages 5A–6C and Step 5) that took Mechrevo Wujie 14 Pro (Tongfang `1d05:140b`, Ryzen 7 7840HS / Radeon 780M, SMU `76.27.0`) from permanent `s0i3_status = 0` to **99.65% pure-battery True Hardware S0i3 residency with ~2 s cold eDP retrain, DCN Zero-Copy, Metal, VCN 4.0.2, and MT7921K Wi-Fi/BT v2.4.7 intact**.

---

## 1. Establishing Arch Linux Ground Truth

After Stage 4 proved all 16 CPU threads entered CC6/PC6 (`2–5 mW` RAPL), all 21 PCIe devices entered D3hot, and USB4 `NHI1` cleared bit 25 via `PhxUsb4Pm`, macOS still refused S0i3 with `SMU idlemask` bit 7 (`0x80`) stuck at `0`.

To eliminate guesswork, we booted an Arch Linux live environment (`linux 7.x`) on the **exact same Wujie 14 Pro** and ran controlled S0i3 experiments:

1. **Pure-Battery S0i3 Success** ([linux-ground-truth-20261225.txt](../logs/linux-ground-truth-20261225.txt)):
   - `s0i3_last_entry_status = 1`, `timein_s0i3_lastcapture = 15,112,xxx us`
   - `ent = 407,957 us`, `res = 114,641 us`, `idlemask = 0x3ffbbeb5`
   - Noted `pinctrl-amd` kernel log: `Clearing debounce for GPIO #0 during suspend`.
   - Noted `raw_metrics[15]` (`USB4_0 = 4920182592902266880`) is SMU `76.27.0` telemetry noise even on a successful Linux S0i3 entry (table version 3 uses a 15-IP stride).
2. **AC + `GFXOFF` A/B Isolation** ([linux-gfx-truth-20261225.txt](../logs/linux-gfx-truth-20261225.txt)):
   - **AC + `GFXOFF = 1`**: `S0i3 Success` (`7.86 s`, GPU Load `0%`, `800 MHz`, `4.16–4.81 W`). Proved AC power (`idlemask` bit 15 = `0`) does **not** block S0i3!
   - **AC + `GFXOFF = 0`**: **`S0i3 Fail`, `idlemask` bit 7 = `0`** — an exact 1-to-1 reproduction of our macOS failure signature!

---

## 2. Full GPU Register Diff: Discovering the `SDMA0_F32_CNTL.HALT` Deadlock

We dumped the complete live `RLC`, `IMU`, `GRBM`, `GC_CG`, `MP1`, `SMUIO`, `SDMA0`, and `DMUB` register blocks on Linux ([linux-rlc-gpm-dump-20261225.txt](../logs/linux-rlc-gpm-dump-20261225.txt), [linux-extra-truth-20261225.txt](../logs/linux-extra-truth-20261225.txt)) and compared them dword-for-dword against macOS ([macos-rlc-imu-dump-20261225.txt](../logs/macos-rlc-imu-dump-20261225.txt)).

### Key Diff Findings

| Register | Offset (dword) | Linux (`GFXOFF=1`) | macOS (before fix) | macOS (after `wreg 0xf89a 0x08084000`) |
|---|---:|---:|---:|---:|
| `regSDMA0_F32_CNTL` | `0x0f89a` | `0x08084000` (`HALT=0`) | `0x08084001` (`HALT=1`) | **`0x08084000`** |
| `regSDMA0_STATUS_REG` | `0x01285` | `0x46deed57` (`CGCG_FENCE=1`) | `0x46dee557` (`CGCG_FENCE=0`) | **`0x46deed57`** |
| `RLC_GPM_INT_DISABLE_TH0` | `0x0ec4b` | `0xffffffff` | `0x00000000` | **`0xffffffff`** |
| `RLC_GPM_INT_DISABLE_TH1` | `0x0ec6e` | `0xffffffff` | `0x00000000` | **`0xffffffff`** |
| `RLC_DYN_PG_STATUS` | `0x0e0a9` | `0x00000000` | `0x00000007` | **`0x00000000`** |
| `RLC_GPM_STAT` | `0x0ee6b` | `0x000c001a` | `0x00b40016` | **`0x000c001a`** |
| `SMU idlemask` | `SCRATCH5` | bit 7 = `1` | bit 7 = `0` | **bit 7 = `1` (`0x05c03eb5`)** |
| `debug.phx_pm_busy` | sysctl | `0%` (`800 MHz`) | `99%` (`2700 MHz`, `11–12 W`) | **`0%` (`800 MHz`, `1.47–1.56 W`)** |

### Why One Bit Blocked Both Desktop Power Saving and S0i3
On macOS, `PhxBringup` / `mesboot` leaves the SDMA0 F32 microcontroller halted (`regSDMA0_F32_CNTL` bit 0 = `1`). On GC 11.0.1 (Phoenix), a halted SDMA0 never asserts `CGCG_FENCE` (bit 11 = `0x800` in `regSDMA0_STATUS_REG`), which prevents the RLC GPM firmware from entering dynamic clock/power gating (`RLC_DYN_PG_STATUS = 0x7`) and locks `GFX_IMU_DPM_ACC` at `99.6%` busy. As a result, PMFW never allows `GFXOFF` (`idlemask` bit 7 stays `0`), permanently blocking S0i3 and wasting ~10 W on an idle desktop.

Writing a single register—`phxctl wreg 0xf89a 0x08084000`—immediately unhalted SDMA0, flipped every single RLC/IMU register to match Linux, unlocked hardware `GFXOFF`, and dropped idle GPU power by ~10 W.

---

## 3. First True Hardware S0i3 & Solving the Pre-Sleep Hang

With `GFXOFF` unlocked, early S0i3 attempts (Stages 5D–5H) hung at `prev_trace = 0xA5 (kTrBspHaltIn)`. Isolating variables via Stage 5G (`oshint=0` + `GFXOFF=1`, [stage5g-oshint0-gfxoff-20261225.txt](../logs/stage5g-oshint0-gfxoff-20261225.txt)) and Stage 5I ([stage5i-s0i3-20261225.txt](../logs/stage5i-s0i3-20261225.txt)) proved two requirements:

1. **Pause periodic GPU PM polling before sleep (`debug.phx_pm_ms = 0`)**: prevents `PhxBringup` from touching GC/SMU registers mid-quiesce while `GFXOFF` and `OS_HINT=1` are active; restored to `250` on wake.
2. **Scoped `debug.phxs0ix_d3hot = 3649 (0xE41)`**: transitions driverless/audio (`0x1`), MT7921K + GPP6 (`0x40`), `NHI1` (`0x200`), `IPU` (`0x400`), and `GP12` (`0x800`) to D3hot while leaving VGA/PSP/NVMe-RP under native macOS power management.

**Stage 5I Milestone** ([stage5i-s0i3-20261225.txt](../logs/stage5i-s0i3-20261225.txt)):
- `debug.phxs0ix_s0i3_status = 1`
- `debug.phxs0ix_s0i3_last_us = 8,340,547 us` = `debug.phxs0ix_fch_s0i3_us` (**94.0% residency**)
- `ent = 401,382 us`, `res = 127,972 us`, **`RAPL avg_mw = 4 mW`**, `blockers = none`

---

## 4. Cold DCN 3.1.4 eDP Retrain, Metal & VCN Recovery (Stage 6)

Because real hardware S0i3 cuts `VDD = 0`, DCN 3.1.4 powers down completely (`OTG0 = 0x300`, `BL0 = 0x0`, `UVD_POWER_STATUS = 0x1`).

1. **Live Pipe 0 Verification**: Dumping all ~190 live awake Pipe 0 registers on Wujie 14 Pro confirmed identical `2880x1800@120Hz` timings (`689.01 MHz`, `3040x1889`, `PWM_PERIOD = 0x000c0fa0`) to upstream `plan_edp_{pre,post,plane}.txt`, while `dmubboot edpsave` dynamically captured Wujie 14 Pro's 4 GB UMA DCN aperture (`DCN_VM_FB_LOCATION = 0x8000..0x80ff`, `FB_OFFSET = 0x7a0`, `HBM = 0x7a0..0x89f`).
2. **Native VBIOS Extraction**: Extracted Wujie 14 Pro's own 12,288-byte VBIOS (`113-PHXGENERIC-001`, header `55 AA 18 ...`) from ACPI `VFCT` at offset `0x68`.
3. **Full DCN S0i3 Handshake (`debug.phx_pm_dcn_s0i3 = 127`)**: Once `edp-on.sh` loads `dcn_3_1_4_dmcub.bin` and sends `AllowZstatesEntry(0)` / `SetDisplayIdleOptimizations(0)` during wake, subsequent sleeps require `debug.phx_pm_dcn_s0i3 = 127` + `dmubboot edpsuspend` (DMUB D3) so SMU clears `DISPLAY` (bit 5) again.

**Stage 6C Full Bring-Up** ([stage6c-full-s0i3-edp-metal-20261225.txt](../logs/stage6c-full-s0i3-edp-metal-20261225.txt)):
- `s0i3_status = 1`, `17,448,548 us` (**97.1% residency**), `blockers = none`
- `edp-on.sh` lit the panel in **2 seconds** (`OTG0=0x00011201`, `VID0=0x00010201`, `LINK=0x00000110`, `BL0=0x00030011`, `FAULT=0x00000000`)
- `mtlprobe 4096/4096 correct`, `debug.phxvcn = 1`, `debug.phxmmvm = 1`, Wi-Fi, Bluetooth, Camera, Audio, Touchpad, and USB4 `NHI1` all healthy.

---

## 5. Production Daemon Integration & Multi-Cycle Validation (Step 5)

- **Kernel (`src/PhxS0ix/PhxS0ix.cpp`, `wujie14pro-s0i3-v1`)**:
  - Clears GPIO 0 debounce bits `[7:0]` during suspend (matching Linux `pinctrl-amd.c`) while preserving `ActiveHigh` polarity.
  - Adds `PM1_STS`/`GPE0_STS` wake-escape guard in `amdPmCPUHalt` and IF=0-safe `idlemask_q` CMOS trace.
  - Verified `0` references to `0xFE0B0400`/`0xFE800400` across 12,256 instructions via `otool -tV`.
- **User-space Daemons (`src/phxs0ixd/phxs0ixd.c` & `phxcppcd.sh`)**:
  - `phxs0ixd.c`: zero EC MMIO; checks lid state via IOKit `IOPMrootDomain` `AppleClamshellState`; does not toggle MT7921K Wi-Fi power; automates `0xf89a=0x08084000`, `phx_pm_ms=0`, Zero-Copy drain, `edpsave`/`edpsuspend`, `darkWakePromote`, and `edp-on.sh`.
  - `phxcppcd.sh`: auto-unlocks `0xf89a=0x08084000` and arms S0i3 sysctls only when `PhxS0ix.kext` is loaded and `/var/db/phxboot.pending` is absent (100% transparent if booted from an S4 recovery USB).

### End-to-End Validation Highlights
- **Pure-Battery Real Physical Lid Close/Open** ([step5c-pure-battery-real-lid-s0i3-20261225.txt](../logs/step5c-pure-battery-real-lid-s0i3-20261225.txt)):
  - **136.53 s / 137.01 s = 99.65% hardware S0i3 residency** (`idlemask = 0x3fdbbeb5`, `blockers = none`).
  - Both `H_EC GPE 0x09` (`0x200`) and `GPIO 0` (`wp0 = 0x28153b00`) captured wake; `darkWakePromote` + `edp-on.sh` lit the desktop automatically with Zero-Copy (`phxfb_zerocopy=1`, `FAULT=0x0`), VCN, MMHUB, and Metal `4096/4096` intact.
  - Post-wake lit desktop battery draw: **4.19 W** (`-240 mA @ 17.472 V`).
- **MediaTek MT7921K `AirportMtkWlan/Bt v2.4.7` Full Suite** ([mtk247-full-wifi-bt-s0i3-20261225.txt](../logs/mtk247-full-wifi-bt-s0i3-20261225.txt)):
  - Both Wi-Fi 6 (`802.11ax 5GHz 80MHz` + AirDrop) and Bluetooth (`SRS_7922`, `State: On`, `HCI Revision:2515`) survived True Hardware S0i3 (`11.11 s`, 95.7% residency) cleanly without any local driver patches.
