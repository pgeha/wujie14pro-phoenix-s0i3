#!/usr/bin/env bash
# Read-only S0i3 / Deep Idle diagnostic snapshot for WUJIE 14 Pro (Tahoe 26.6.2 / 25G83).
# Does NOT modify any sysctl, pmset, NVRAM, or EFI state.
set -euo pipefail

TAG="${1:-snap}"
STAMP="$(date '+%Y%m%d-%H%M%S')"
OUT_DIR="${HOME}/s0i3-lab/logs"
mkdir -p "$OUT_DIR"
OUT="${OUT_DIR}/${STAMP}-${TAG}.txt"

{
  echo "=== WUJIE 14 Pro S0i3 Snapshot ($TAG @ $STAMP) ==="
  sw_vers
  uname -a
  echo
  echo "--- boot-args ---"
  nvram boot-args 2>/dev/null || true
  echo
  echo "--- pmset -g custom ---"
  pmset -g custom || true
  echo
  echo "--- Relevant loaded kexts ---"
  kextstat | grep -E "Phx|Wujie|AMD|Mtk|Voodoo|SimpleHDA|AppleALC|Blue" || true
  echo
  echo "--- debug.phxs0ix_* ---"
  sysctl -a 2>/dev/null | grep '^debug\.phxs0ix_' | sort || echo "(PhxS0ix not loaded)"
  echo
  echo "--- debug.phx_* / phxsleep_* / i2cwake_* ---"
  sysctl -a 2>/dev/null | grep -E '^debug\.(phxsleep_|phx_deep_idle|phx_last_sleep|phx_pm_dcn_s0i3|phx_pm_vcn_s0i3|phx_pm_gfxoff|phx_pm_cg|phx_pm_gc_s0i3|phx_pm_vmid|phx_wake_|phx_prev_wake|phx_irq_stat|phxfb_wake|phxfb_zerocopy|phx_cppc|i2cwake_)' | sort || true
  echo
  echo "--- Network / Wi-Fi / AWDL / BT ---"
  ifconfig en0 2>/dev/null | head -n 6 || true
  ifconfig awdl0 2>/dev/null | head -n 6 || true
  system_profiler SPBluetoothDataType 2>/dev/null | head -n 25 || true
  echo
  echo "--- Audio / Mic / Touchpad ---"
  system_profiler SPAudioDataType 2>/dev/null | grep -E ":$|Default|Manufacturer|Transport" | head -n 30 || true
  ioreg -rc VoodooI2CHIDDevice -d1 2>/dev/null | grep -E '^\+-o|"Product"|"Manufacturer"|"IOPowerManagement"' | head -n 20 || true
  echo
  echo "--- Recent sleep/wake pmset log ---"
  pmset -g log 2>/dev/null | grep -E "Entering Sleep|Wake from|DarkWake|SleepType|Lid" | tail -n 25 || true
  echo
  echo "--- /var/log/phxwake.log (tail) ---"
  tail -n 20 /var/log/phxwake.log 2>/dev/null || echo "(no phxwake.log)"
} | tee "$OUT"

echo
echo "Saved: $OUT"
