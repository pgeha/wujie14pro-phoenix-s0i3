#!/bin/bash
# local.phxcppcd (Wujie 14 Pro True S0i3 + S4-recovery-safe edition):
# Lightweight root power & GPU control bridge for WujieBar.app + PhxCPPC + PhxBringup + PhxAccel + VCN 4.0.2 + PhxS0ix.
# Automatically applies Wujie 14 Pro True S0i3 policy ONLY when PhxS0ix.kext is loaded and /var/db/phxboot.pending is clear.
# Unlocks Radeon 780M hardware GFXOFF by clearing SDMA0_F32_CNTL.HALT (0x0f89a = 0x08084000).
# Deliberately omits Wujie-14-only ERAX EC MMIO / Intel AX200 ASPM / EC0-RSMU overrides.
set -u

G="/Users/Shared/gpu"
CTL="${G}/ctl"
RUN_DIR="${G}/.run"
OFF="${G}/cppc-off"
STATUS_FILE="${G}/cppc-status"
PHXCTL="${G}/phxctl/phxctl"
AC_EPP=128
BATT_EPP=208

mkdir -p "$CTL" "$RUN_DIR"
chmod 755 "$RUN_DIR" 2>/dev/null || true
CTL_OWNER="$(stat -f '%Su' /dev/console 2>/dev/null || true)"
[[ -z "$CTL_OWNER" || "$CTL_OWNER" == "root" ]] && CTL_OWNER="$(id -un 501 2>/dev/null || echo root)"
if id "$CTL_OWNER" >/dev/null 2>&1; then
  chown "${CTL_OWNER}:staff" "$CTL" 2>/dev/null || true
  chmod 750 "$CTL" 2>/dev/null || true
fi

write_atomic() {
  local path="$1" val="$2" mode="${3:-644}" tmp
  tmp="$(mktemp "${G}/.phxcppcd.XXXXXX")" || return 1
  printf '%s\n' "$val" > "$tmp"
  chmod "$mode" "$tmp" 2>/dev/null || true
  mv -f "$tmp" "$path"
}

for ((i=0; i<60; i++)); do
  if sysctl -n debug.phx_cppc_supported >/dev/null 2>&1; then
    break
  fi
  sleep 2
done

cppc_ok="$(sysctl -n debug.phx_cppc_supported 2>/dev/null || echo 0)"
[[ "$cppc_ok" != "1" ]] && write_atomic "$STATUS_FILE" "unsupported or PhxCPPC not loaded"

last_epp=""
last_boost=""
last_gfxoff=""
last_gpucap=""
last_zc=""
last_irq=""
last_surf_sync=""
last_vcn=""
last_av1_cap=""
last_sleep_mode=""
prev_ts=""
prev_sleeps=""
tick=0
src=""

while :; do
  if [[ $((tick % 3)) -eq 0 || -z "$src" ]]; then
    if pmset -g ps 2>/dev/null | head -n 1 | grep -q "AC Power"; then
      src="ac"
    else
      src="batt"
    fi
  fi

  now_ts="$(date +%s)"
  top_sleeps="$(sysctl -n debug.phxs0ix_sleeps 2>/dev/null || echo 0)"
  woke=0
  if [[ ( -n "$prev_ts" && $((now_ts - prev_ts)) -gt 12 ) || ( -n "$prev_sleeps" && "$top_sleeps" != "$prev_sleeps" ) ]]; then
    woke=1
    sleep 3
    now_ts="$(date +%s)"
    top_sleeps="$(sysctl -n debug.phxs0ix_sleeps 2>/dev/null || echo "$top_sleeps")"
  fi
  prev_ts="$now_ts"
  prev_sleeps="$top_sleeps"

  # 1. CPU CPPC / EPP
  if [[ "$cppc_ok" == "1" && ! -e "$OFF" ]]; then
    m="auto"; v=""
    if [[ -r "${CTL}/cppc-mode" ]]; then
      read -r m v < "${CTL}/cppc-mode" || true
    fi
    case "$m" in
      epp)
        if [[ "$v" =~ ^[0-9]+$ ]]; then
          epp=$((10#$v)); [[ "$epp" -gt 255 ]] && epp=255
        else
          epp="$AC_EPP"
        fi
        mode="epp"
        ;;
      *)
        mode="auto"
        [[ "$src" == "ac" ]] && epp="$AC_EPP" || epp="$BATT_EPP"
        ;;
    esac
    if [[ "$epp" != "$last_epp" || "$woke" -eq 1 ]]; then
      sysctl -w debug.phx_cppc_enable=1 >/dev/null 2>&1 || true
      sysctl -w debug.phx_cppc_max=-2 debug.phx_cppc_min=-2 "debug.phx_cppc_epp=${epp}" >/dev/null 2>&1 || true
      sysctl -w debug.phx_cppc_apply=1 >/dev/null 2>&1 || true
      write_atomic "$STATUS_FILE" "${mode} epp=${epp} src=${src} updated=$(date '+%H:%M:%S')"
      last_epp="$epp"
    fi

    boost_req=""
    [[ -r "${CTL}/cppc-boost" ]] && read -r boost_req < "${CTL}/cppc-boost" || true
    if [[ "$boost_req" == "0" || "$boost_req" == "1" ]]; then
      if [[ "$boost_req" != "$last_boost" || "$woke" -eq 1 ]]; then
        sysctl -w "debug.phx_cppc_boost=${boost_req}" >/dev/null 2>&1 || true
        last_boost="$boost_req"
      fi
    fi
  fi

  # Wait until GPU accelerator is claimed before applying GPU knobs (skip during S4 handoff/reload)
  iop_ok="$(sysctl -n debug.nvaccel_iop_ok 2>/dev/null || echo 0)"
  if [[ "${iop_ok:-0}" -gt 0 && ! -e "${RUN_DIR}/s4-handoff-active" ]]; then
    # 2. DCN 3.1.4 Hardware Zero-Copy (respect hardware fault trip and edp-on.sh lock)
    zc_faults="$(sysctl -n debug.phxfb_zc_faults 2>/dev/null || echo 0)"
    if [[ "${zc_faults:-0}" -gt 0 ]]; then
      cur_zc_chk="$(sysctl -n debug.phxfb_zerocopy 2>/dev/null || echo 0)"
      [[ "$cur_zc_chk" == "1" ]] && sysctl -w debug.phxfb_zerocopy=0 >/dev/null 2>&1 || true
      last_zc="0"
    elif [[ ! -d "${RUN_DIR}/hdmid.lock" ]]; then
      zc_req="1"
      [[ -e "${G}/zerocopy-off" ]] && zc_req="0"
      if [[ -r "${CTL}/zerocopy" ]]; then
        read -r zc_tmp < "${CTL}/zerocopy" || true
        [[ "$zc_tmp" == "0" || "$zc_tmp" == "1" ]] && zc_req="$zc_tmp"
      fi
      if [[ "$zc_req" != "$last_zc" ]]; then
        [[ "$zc_req" == "0" ]] && touch "${G}/zerocopy-off" || rm -f "${G}/zerocopy-off"
        sysctl -w "debug.phxfb_zerocopy=${zc_req}" >/dev/null 2>&1 || true
        last_zc="$zc_req"
      fi
    fi

    # 3. IH v6.0 Hardware MSI Fence Interrupts
    irq_req="1"
    if [[ -r "${CTL}/irq-fence" ]]; then
      read -r irq_tmp < "${CTL}/irq-fence" || true
      [[ "$irq_tmp" == "0" || "$irq_tmp" == "1" ]] && irq_req="$irq_tmp"
    fi
    if [[ "$irq_req" != "$last_irq" || "$woke" -eq 1 ]]; then
      sysctl -w "debug.phx_irq_fence=${irq_req}" >/dev/null 2>&1 || true
      last_irq="$irq_req"
    fi

    # 4. GFXOFF / Clock Gating + SDMA0_F32_CNTL.HALT=0 unlock (skip while VCN bring-up or edp-on.sh lock active)
    if [[ ! -e /var/db/vcnboot.pending && ! -d "${RUN_DIR}/hdmid.lock" ]]; then
      go_req="1"
      [[ -e "${G}/gfxoff-off" ]] && go_req="0"
      if [[ -r "${CTL}/gfxoff" ]]; then
        read -r go_tmp < "${CTL}/gfxoff" || true
        [[ "$go_tmp" == "0" || "$go_tmp" == "1" ]] && go_req="$go_tmp"
      fi
      if [[ "$go_req" != "$last_gfxoff" || "$woke" -eq 1 ]]; then
        if [[ "$go_req" == "1" ]]; then
          rm -f "${G}/gfxoff-off"
          sysctl -w debug.phx_pm_cg=1 debug.phx_pm_gfxoff=1 >/dev/null 2>&1 || true
          if [[ -x "$PHXCTL" && ! -e /var/db/phxboot.pending ]]; then
            "$PHXCTL" wreg 0xf89a 0x08084000 >/dev/null 2>&1 || true
          fi
        else
          touch "${G}/gfxoff-off"
          sysctl -w debug.phx_pm_gfxoff=0 >/dev/null 2>&1 || true
        fi
        last_gfxoff="$go_req"
      fi
    fi

    # 5. GPU Frequency / Power Profile
    cap_req="auto"
    if [[ -r "${CTL}/gpu-cap" ]]; then
      read -r cap_tmp < "${CTL}/gpu-cap" || true
      case "$cap_tmp" in auto|eco|silent|max) cap_req="$cap_tmp" ;; esac
    fi
    if [[ "$cap_req" != "$last_gpucap" || "$woke" -eq 1 ]]; then
      case "$cap_req" in
        silent) sysctl -w debug.phx_pm_mode=1 debug.phx_pm_gfx_max=800 >/dev/null 2>&1 || true ;;
        eco)    sysctl -w debug.phx_pm_mode=2 debug.phx_pm_gfx_max=1200 >/dev/null 2>&1 || true ;;
        max)    sysctl -w debug.phx_pm_mode=0 debug.phx_pm_gfx_max=2700 >/dev/null 2>&1 || true ;;
        *)      sysctl -w debug.phx_pm_mode=0 debug.phx_pm_gfx_max=0 >/dev/null 2>&1 || true ;;
      esac
      last_gpucap="$cap_req"
    fi

    # 6. Surface sync toggle
    ss_req=""
    if [[ -r "${CTL}/surf-sync" ]]; then
      read -r ss_tmp < "${CTL}/surf-sync" || true
      [[ "$ss_tmp" == "0" || "$ss_tmp" == "1" ]] && ss_req="$ss_tmp"
    fi
    if [[ -n "$ss_req" && ( "$ss_req" != "$last_surf_sync" || "$woke" -eq 1 ) ]]; then
      gpu_on=$((1 - ss_req))
      sysctl -w "debug.nvaccel_surface_gpu_on=${gpu_on}" >/dev/null 2>&1 || true
      last_surf_sync="$ss_req"
    fi

    # 7. VCN VideoToolbox mode (full / decode / off)
    vcn_req=""
    if [[ -r "${CTL}/vcn" ]]; then
      read -r vcn_tmp < "${CTL}/vcn" || true
      case "$vcn_tmp" in full|decode|off) vcn_req="$vcn_tmp" ;; esac
    fi
    if [[ -n "$vcn_req" && "$vcn_req" != "$last_vcn" ]]; then
      case "$vcn_req" in
        full)   rm -f /Library/GPUBundles/phxva-off /Library/GPUBundles/phxva-no-enc ;;
        decode) rm -f /Library/GPUBundles/phxva-off; touch /Library/GPUBundles/phxva-no-enc ;;
        off)    touch /Library/GPUBundles/phxva-off ;;
      esac
      killall VTDecoderXPCService VTEncoderXPCService 2>/dev/null || true
      last_vcn="$vcn_req"
    fi

    # 8. AV1 hardware capability toggle
    av1_req="1"
    [[ -e "${G}/av1-hw-off" ]] && av1_req="0"
    if [[ "$av1_req" != "$last_av1_cap" || "$woke" -eq 1 ]]; then
      sysctl -w "debug.phx_av1_cap=${av1_req}" >/dev/null 2>&1 || true
      last_av1_cap="$av1_req"
    fi
  fi

  # 9. Wujie 14 Pro True S0i3 Sleep Mode Policy (+ S0i3->S4 Standby Relay coordination)
  # NEVER arm while /var/db/phxboot.pending (90s boot canary) exists, while S4 handoff is active,
  # or when PhxS0ix.kext is absent (S4 recovery USB).
  if [[ ! -e /var/db/phxboot.pending && ! -e "${RUN_DIR}/s4-handoff-active" ]] && sysctl -n debug.phxs0ix_ready >/dev/null 2>&1; then
    sleep_req=""
    if [[ -r "${CTL}/sleep-mode" ]]; then
      read -r sleep_req < "${CTL}/sleep-mode" || true
    fi
    case "$sleep_req" in
      s0i3|s4|shallow|display) ;;
      *)
        sleep_req="s0i3"
        write_atomic "${CTL}/sleep-mode" "$sleep_req" 644
        chown "${CTL_OWNER}:staff" "${CTL}/sleep-mode" 2>/dev/null || true
        ;;
    esac
    if [[ "$sleep_req" != "$last_sleep_mode" || "$woke" -eq 1 ]]; then
      case "$sleep_req" in
        s0i3)
          sysctl -w \
            debug.phx_deep_idle_resume=1 \
            debug.phxfb_wake_deflash=0 \
            debug.phxs0ix_s4_armed=0 \
            debug.phxs0ix_cstate=2 \
            debug.phxs0ix_oshint=1 \
            debug.phxs0ix_hpetfix=1 \
            debug.phxs0ix_gpe_only=1 \
            debug.phxs0ix_gpe_mask=512 \
            debug.phxs0ix_gpe_clear=1 \
            debug.phxs0ix_ec_drain=1 \
            debug.phxs0ix_gpio_wake=5 \
            debug.phxs0ix_gpio_pin=0 \
            debug.phxs0ix_pwrbtn=1 \
            debug.phxs0ix_trace_cmos=127 \
            debug.phxs0ix_trace_awake=0 \
            debug.phx_wake_cmos=0 \
            debug.phxs0ix_d3hot=3585 \
            debug.phxs0ix_nhi1_fix=3 \
            debug.phxs0ix_pc6_en=0 \
            debug.phxs0ix_aspm_l12=0 \
            debug.phxs0ix_acpi_ps3=0 \
            debug.phx_pm_dcn_s0i3=127 \
            debug.phx_pm_vcn_s0i3=1 >/dev/null 2>&1 || true
          if [[ ! -e "${RUN_DIR}/s0i3-test-active" && ! -e "${G}/allow-rtc-wake" && ! -e "${RUN_DIR}/s4-relay-armed" ]]; then
            sysctl -w debug.phxs0ix_no_rtc_wake=1 >/dev/null 2>&1 || true
          fi
          pmset -a disablesleep 0 hibernatemode 0 standby 0 autopoweroff 0 tcpkeepalive 0 proximitywake 0 womp 0 >/dev/null 2>&1 || true
          if [[ -x "$PHXCTL" && ! -e "${G}/gfxoff-off" && ! -d "${RUN_DIR}/hdmid.lock" ]]; then
            "$PHXCTL" wreg 0xf89a 0x08084000 >/dev/null 2>&1 || true
          fi
          ;;
        s4)
          sysctl -w \
            debug.phx_deep_idle_resume=0 \
            debug.phx_pm_dcn_s0i3=0 \
            debug.phx_pm_vcn_s0i3=0 \
            debug.phxs0ix_s4_armed=1 \
            debug.phxs0ix_no_rtc_wake=1 >/dev/null 2>&1 || true
          pmset -a disablesleep 0 hibernatemode 25 standby 0 autopoweroff 0 tcpkeepalive 0 proximitywake 0 womp 0 >/dev/null 2>&1 || true
          ;;
        shallow)
          sysctl -w \
            debug.phx_deep_idle_resume=1 \
            debug.phxs0ix_cstate=2 \
            debug.phxs0ix_oshint=0 \
            debug.phxs0ix_hpetfix=1 \
            debug.phxs0ix_gpe_only=1 \
            debug.phxs0ix_gpe_mask=512 \
            debug.phxs0ix_gpe_clear=1 \
            debug.phxs0ix_ec_drain=1 \
            debug.phxs0ix_gpio_wake=5 \
            debug.phxs0ix_gpio_pin=0 \
            debug.phxs0ix_pwrbtn=1 \
            debug.phxs0ix_trace_cmos=127 \
            debug.phxs0ix_trace_awake=0 \
            debug.phx_wake_cmos=0 \
            debug.phxs0ix_d3hot=0 \
            debug.phxs0ix_nhi1_fix=0 \
            debug.phxs0ix_pc6_en=0 \
            debug.phxs0ix_aspm_l12=0 \
            debug.phxs0ix_acpi_ps3=0 \
            debug.phx_pm_dcn_s0i3=0 \
            debug.phx_pm_vcn_s0i3=0 >/dev/null 2>&1 || true
          pmset -a disablesleep 0 hibernatemode 0 standby 0 autopoweroff 0 tcpkeepalive 0 proximitywake 0 womp 0 >/dev/null 2>&1 || true
          ;;
        display)
          sysctl -w debug.phx_pm_dcn_s0i3=0 debug.phx_pm_vcn_s0i3=0 debug.phxs0ix_d3hot=0 debug.phxs0ix_gpe_only=1 >/dev/null 2>&1 || true
          pmset -a disablesleep 1 tcpkeepalive 0 proximitywake 0 womp 0 >/dev/null 2>&1 || true
          ;;
      esac
      last_sleep_mode="$sleep_req"
    fi
  fi

  tick=$((tick + 1))
  sleep 2
done
