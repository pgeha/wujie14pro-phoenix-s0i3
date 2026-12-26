# 07 — True Hardware S0i3 ↔ S4 Standby Relay (`wujie14pro-s0i3-s4-v2`)

> **Zero-write short lid sleep (True S0i3, ~2 s instant wake) with automatic DarkWake RTC handoff to ACPI S4 Hibernate (0.00 W power-off) after a configurable timeout or low-battery threshold, plus seamless S4 → S0i3 bidirectional re-arming.**

---

## 1. Motivation: Why Not Stock macOS `hibernatemode 3 + standby 1`?

Stock macOS Safe Sleep (`hibernatemode 3`) writes the entire 32 GB RAM image to `/var/vm/sleepimage` on **every** lid close, adding ~15–25 s of SSD wear and latency even for a 2-minute walk between meetings.

Instead, `PhxS0ix.kext (wujie14pro-s0i3-s4-v2)` + `phxs0ixd` implements a **zero-write S0i3 → S4 Standby Relay**:

1. **Normal lid close (`hibernatemode = 0`, `sleepType = 7`)**: enters **True Hardware S0i3** with **zero disk writes** and **~2–3 s instant lit wake** if reopened before the relay deadline (verified overnight for **12 h 5 m** on pure battery: `43,502,637 ms`, `loops = 1`, `s0i3_status = 1`, `blockers = none`, battery **`71% → 71%`**).
2. **Automatic S4 handoff (timeout or low SoC)**: on battery (configurable via `/Users/Shared/gpu/ctl/s4-relay-delay`, default `10800 s` = 3 h; `s4-relay-batt`, default `15%`; `s4-relay-ac`, default `0`), `phxs0ixd` schedules a hardware RTC `kIOPMAutoWake`. If the lid is still closed when the RTC fires, `phxs0ixd` keeps the screen **100% OFF**, waits for `kIOMessageSystemHasPoweredOn` and `PhxBringup` warm resume, switches to `hibernatemode 25` + `debug.phxs0ix_s4_armed = 1` + `debug.phxfb_wake_deflash = 0`, and transitions cleanly to **ACPI S4 Hibernate (`sleepType = 4`, 0.00 W complete power-off)**.
3. **Power-button S4 resume → S0i3 re-armed**: OpenCore (`HibernateMode = Auto`, `HibernateSkipsPicker = True`) resumes `/var/vm/sleepimage`, `PhxS0ix` re-evaluates `PNP0C09._REG(3, 1)` (+2000 ms) to restore EC/battery/lid, `/usr/local/libexec/phxwake.sh` cold-reloads GPU/Metal/VCN/I2C and unlocks GFXOFF (`0x0f89a = 0x08084000`), and `phxs0ixd` skips `edp-on.sh`, waits for `phxwake.sh` to exit, and restores S0i3 readiness (`hibernatemode 0`, `dcn_s0i3 = 127`, `vcn_s0i3 = 1`, `phx_pm_ms = 250`).

---

## 2. Kernel Implementation (`PhxS0ix.kext` `21.6.0` / `wujie14pro-s0i3-s4-v2`)

### 2.1 Dynamic Sleep Policy (`IOPMInstallSystemSleepPolicyHandler`, Tahoe `25G83` ABI)
Registered immediately inside `PhxS0ix::start()` (first-come wins in `IOPMrootDomain`):

```cpp
struct PhxSleepPolicyVars {
    uint8_t  pad[0x28];
    uint32_t hibernateMode; // offset 0x28 on Tahoe 25G83
};
struct PhxSleepPolicyParams {
    uint16_t version;       // +0x00: must be 2
    uint16_t reserved;      // +0x02: 0
    uint32_t sleepType;     // +0x04: 7 = kIOPMSleepTypeDeepIdle (S0i3), 4 = kIOPMSleepTypeHibernate (S4)
    uint8_t  rest[0x38];    // total 0x40 bytes
};
```

- Returns `7` (S0i3) when `debug.phxs0ix_s4_armed == 0` and `hibernateMode == 0`.
- Returns `4` (S4 Hibernate) when `debug.phxs0ix_s4_armed != 0` or `hibernateMode == 25` (or odd mode with `debug.phxs0ix_s4_honor_mode = 1`).
- Automatically clears `debug.phxs0ix_s4_armed = 0` on wake (`setPowerState(1)`).

### 2.2 Mandatory S4 Hardware Hooks
1. **NVRAM Hibernate Key Persistence (`setPowerState(0)` when `st == 4 || st == 5 || st == 3`)**: copies `IOPMrootDomain`'s `IOHibernateRTCVariables` (`OSData`) to `IODTNVRAM` at `/options` (`gIODTPlane`) so OpenCore/`boot.efi` can decrypt `/var/vm/sleepimage` after complete power-off (`debug.phxs0ix_s4_key_writes`). Zero NVRAM writes occur during S0i3 (`st == 7`).
2. **Post-S4 EC Re-Registration (`setPowerState(1)` when `sawS4Sleep == true`)**: schedules a `+2000 ms` `thread_call` that locates `PNP0C09` (`IOACPIPlatformDevice`) and evaluates `_REG(3, 1)` (`debug.phxs0ix_ec_reg_cnt`, `debug.phxs0ix_ec_reg_last`, `debug.phxs0ix_ec_reg_now`), restoring EC EmbeddedControl OpRegion notifications (battery/lid/power button).
3. **USB4 `NHI1` S4 Isolation**: `PhxS0ix::nhi1Usb4PmSleepHook()` checks `IOPMSystemSleepType == 7` and returns immediately on S4 so native `IOPCIFamily` handles S4 power-off cleanly.
4. **Mandatory Red-Line Audit**: `otool -tV` verified `12,700` instructions with **0** references to `0xFE0B0400` or `0xFE800400`.

---

## 3. User-Space Coordination (`phxs0ixd`, `phxcppcd.sh`, `phxwake.sh`)

### Control Knobs (`/Users/Shared/gpu/ctl/`)
| File | Default | Description |
|---|---:|---|
| `sleep-mode` | `s0i3` | `s0i3` (True S0i3 + S4 relay) \| `s4` (direct S4) \| `shallow` \| `display` |
| `s4-relay-delay` | `10800` | Seconds in S0i3 before automatic S4 handoff (`10800` = 3 h; `0` = disabled) |
| `s4-relay-batt` | `15` | Battery percentage threshold for immediate S4 handoff (`0` = disabled) |
| `s4-relay-ac` | `0` | `0` = battery-only relay (stays in S0i3 on AC); `1` = also relay on AC |

### Critical Bring-Up Race Conditions Solved
1. **Do NOT call `pmset sleepnow` before `kIOMessageSystemHasPoweredOn`**: triggering `sleepnow` inside `darkwake_timer_cb` ~1 s before `HasPoweredOn` caused `powerd` to ignore `sleepnow` and prematurely cleared `debug.phx_deep_idle_resume = 0` before `PhxBringup` finished waking. `phxs0ixd` now arms a pending flag in `darkwake_timer_cb`, waits for `HasPoweredOn` (up to 75 s fallback for slow `en0` wake) + `PhxBringup` warm-wake completion + 1.5 s `powerd` settle before transitioning to S4.
2. **Prevent `phxwake.sh` false trigger on S0i3**: added `debug.phxs0ix_policy_last_type = 7` early-exit guard at the top of `/usr/local/libexec/phxwake.sh`, plus post-S4 GFXOFF unlock (`$P wreg 0xf89a 0x08084000`).
3. **Post-S4 White Screen (`0x03ab3 = 0x000f1002` / `0x063d4 = 0x00030010`)**: caused by `PhxAMDFB` `debug.phxfb_wake_deflash = 1` interacting with S4 cold `phxwake.sh` reload. Persisting `debug.phxfb_wake_deflash = 0` restored clean desktop immediately (`0x03ab3 = 0x000e1000`, `0x063d4 = 0x00030011`).
4. **`phxs0ixd` vs `phxwake.sh` & `phxcppcd.sh` Lock Ordering**: `/Users/Shared/gpu/.run/s4-handoff-active` prevents `phxcppcd.sh` from touching GPU/sleep knobs during S4 handoff and cold reload; `s4_resume_cleanup_thread()` waits until both `GRBM_STATUS != 0` and `phxwake.sh` exits before re-arming S0i3.
5. **MediaTek MT7921K S4 + S0i3 Compatibility (`v2.4.2-s4fix` + `debug.phxs0ix_d3hot = 3649`)**: official `AirportMtkWlan/Bt v2.4.7` lacked our local S4 concurrency patch and suffered Bluetooth USB ep0 timeout (`0xe00002d6`) across warm reboots and S4 power-off. Using S4-race-patched `AirportMtkWlan/Bt v2.4.2-s4fix` with **`debug.phxs0ix_d3hot = 3649` (`0x0E41`, INCLUDING bit `0x0040` for MT7921K `2:0.0` + `GPP6` `0:2.2`)** is **essential**:
   - Without bit `0x0040` (`d3hot = 3585`), `2:0.0(14c3:0608)` and `0:2.2` remain in `D0` across True S0i3 without PCIe config/BAR/MSI save-restore, causing `v2.4.2-s4fix` to suffer 2× 20 s MCU timeouts (`en0 DidChangeState(1)` = **44.1 s**, `WakeTime` = **57.0 s**) and `airportd` auto-join timeout.
   - With bit `0x0040` restored (`d3hot = 3649`), `PhxS0ix::pciSleep()` / `pciWake()` (which only run during S0i3 `type = 7`, never during S4 `type = 4`) cleanly transition `2:0.0` + `0:2.2` through `D3hot` and restore them to `D0` before driver resume — cutting `WakeTime` from **57.0 s → 1.00–1.46 s** with **0 MCU timeouts, 0 firmware reloads, instant native Wi-Fi reconnect, and Bluetooth (`SRS_7922 On`) intact**.
6. **Early eDP Lit Wake (`earlyLitWake`) Safety Net**: `phxs0ixd` also spawns `s0i3_early_lit_wake_thread()` directly inside `darkWakePromote` on physical lid-open (`user_wake && lid_open`), lighting eDP in ~2–3 s as soon as `PhxBringup` resumes (`debug.phx_deep_idle_wakes` increments) and using an atomic `gEdpLitForWake` guard so the subsequent `HasPoweredOn` skips duplicate `edp-on.sh`.

---

## 4. Live Verification Summary (2026-12-26)

| Verification Stage | Observed Result |
|---|---|
| **Overnight Pure-Battery S0i3** | **12 h 5 m** (`43,502,637 ms`, `loops = 1`, `s0i3_status = 1`, `blockers = none`), battery **`71% → 71%` (0% drop)**, instant lid-open wake |
| **Test 1 — Short S0i3 (< relay timeout)** | `IOPMSchedulePowerEvent` armed on sleep & canceled on wake (`kr = 0x0`), **zero** `/var/vm/sleepimage` write, ~2 s lit wake |
| **Test 2 — Automatic S0i3 → 45 s S4 Relay → Power-Button Resume** | True S0i3 `27,081 ms` (`s0i3 = 1`, `d3hot = 3585`, `blockers = none`) → RTC `pm1_sts = 0x0400` silent DarkWake handoff (screen OFF) → `policy_last_type = 4`, `policy_last_mode = 25`, `s4_sleeps = 1`, `s4_key_writes = 1`, `16G /var/vm/sleepimage` written, 0.00 W power-off → OpenCore S4 resume (`NVRAM hibernation is 1 / Success / 44`), `PNP0C09._REG(3,1) = 0x0`, `phxwake.sh` cold GPU reload in 6 s, Wi-Fi + AirDrop + BT (`SRS_7922 On`) + Touchpad (`i2cwake_resets = 1`) + Mic (`AMDMicrophone`) + VCN + Metal (`4096/4096`) + `0xf89a = 0x08084000` all healthy, zero white screen (`phxfb_wake_deflash = 0`) |
| **Test 3 — Bidirectional Loop (Post-S4 → Back to S0i3)** | Same session (`uptime 16 mins`, zero reboot), `sleeps = 2 → 3` (`halt_ms = 10,395 ms`, `RAPL = 4 mW`, `blockers = none`), 3 s lit wake on lid open, `/var/vm/sleepimage` mtime **unchanged** (zero disk write), Metal `4096/4096`, BT `On`, `0xf89a = 0x08084000` |
| **Test 4 — `d3hot` Bit `0x0040` A/B/A Verification (`v1.1.2`)** | Controlled A/B/A on `AirportMtkWlan/Bt v2.4.2-s4fix`: `d3hot = 3585` → `WakeTime 57.021 s` (`en0 44.15 s`, 2× MCU timeout); `d3hot = 3649` (`2:0.0=D3*`, `0:2.2=D3*`) → **`WakeTime 1.001–1.460 s`**, `s0i3 = 1` (`44.90 s / 45.39 s` = 98.9%, `idlemask = 0x3fdbbeb5`), **0 MCU timeouts, 0 FW reloads, instant native Wi-Fi auto-reconnect**, BT `SRS_7922 On` |
