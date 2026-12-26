/*
 * phxs0ixd.c — Persistent root IOKit System Power daemon for Mechrevo WUJIE 14 Pro
 * True Hardware S0i3 + Automatic S0i3 -> S4 Standby Relay.
 *
 * Adapted for WUJIE 14 Pro (Tongfang 1d05:140b, Ryzen 7 7840HS, Radeon 780M, MT7921K Wi-Fi):
 *   - ZERO EC MMIO (ERAX / ECF2) dependencies; uses IOKit IOPMrootDomain AppleClamshellState for lid check.
 *   - Does NOT toggle MT7921K Wi-Fi power (MT7921K survives True S0i3 natively with instant reconnect).
 *   - Unlocks hardware GFXOFF via SDMA0_F32_CNTL (0x0f89a = 0x08084000) before sleep and after wake.
 *   - Pauses debug.phx_pm_ms=0 before sleep and restores it on wake.
 *   - Watches /Users/Shared/gpu/ctl/sleep-mode (s0i3 | s4 | shallow | display; default s0i3).
 *   - Automatic S0i3 -> S4 Standby Relay (zero /var/vm/sleepimage writes on short lid closes):
 *       /Users/Shared/gpu/ctl/s4-relay-delay : seconds in S0i3 before S4 handoff (default 10800 = 3h, 0 = off)
 *       /Users/Shared/gpu/ctl/s4-relay-batt  : battery % threshold for immediate S4 handoff (default 15, 0 = off)
 *       /Users/Shared/gpu/ctl/s4-relay-ac    : 0 = battery only (default), 1 = also relay on AC
 *
 * Build on WUJIE 14 Pro:
 *   clang -O2 -Wall -Wextra -arch x86_64 -framework IOKit -framework CoreFoundation -o phxs0ixd phxs0ixd.c
 */
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/ps/IOPSKeys.h>
#include <IOKit/ps/IOPowerSources.h>
#include <IOKit/pwr_mgt/IOPMLib.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

extern char **environ;

#define CTL_DIR            "/Users/Shared/gpu/ctl"
#define MODE_FILE          "/Users/Shared/gpu/ctl/sleep-mode"
#define RELAY_DELAY_FILE   "/Users/Shared/gpu/ctl/s4-relay-delay"
#define RELAY_BATT_FILE    "/Users/Shared/gpu/ctl/s4-relay-batt"
#define RELAY_AC_FILE      "/Users/Shared/gpu/ctl/s4-relay-ac"
#define RUN_DIR            "/Users/Shared/gpu/.run"
#define TEST_LOCK_FILE     "/Users/Shared/gpu/.run/s0i3-test-active"
#define S4_HANDOFF_LOCK    "/Users/Shared/gpu/.run/s4-handoff-active"
#define S4_RELAY_MARK      "/Users/Shared/gpu/.run/s4-relay-armed"
#define PHXCTL_BIN         "/Users/Shared/gpu/phxctl/phxctl"
#define DMUBBOOT_BIN       "/Users/Shared/gpu/hdmi/dmubboot"
#define EDP_GLOBALS        "/Users/Shared/gpu/hdmi/edp_globals.txt"
#define EDP_ON_SH          "/Users/Shared/gpu/hdmi/edp-on.sh"
#define LOG_FILE           "/Users/Shared/gpu/phxs0ixd.log"
#define RELAY_EVENT_ID     CFSTR("phxs0ixd-s4-relay")

static io_connect_t gRootPort = 0;
static int gDidS0i3Sleep = 0;
static int gDidS4Sleep = 0;
static int gEdpLitForWake = 0;
static int gS4RelayTriggered = 0;
static time_t gS4RelayTriggerAt = 0;
static int gS4HandoffPending = 0;
static int gS4ResumeCleanupBusy = 0;
static int gPrevS4Sleeps = 0;
static time_t gS4Deadline = 0;
static time_t gS4HandoffStart = 0;
static CFDateRef gScheduledWakeDate = NULL;
static int gPrevGpuWakes = 0;
static int gPrevSleeps = 0;
static IOPMAssertionID gPromoteAid = 0;
static int gPromoteTicks = 0;
static int gZcWas = 0;
static int gMmvmWas = 1;
static char gSavedDuty[32] = "0xc0008ca0";
static int gDutyTicks = 0;
static int gDutyValid = 0;
static int gPmMsWas = 0;
static pthread_mutex_t gLogLock = PTHREAD_MUTEX_INITIALIZER;
static volatile sig_atomic_t gStopSig = 0;
static int gSigPipe[2] = { -1, -1 };

static int read_reg_hex(const char *reg, char *out, size_t outsz);
static int run_cmd(char *const argv[]);
static int sysctl_get_int(const char *name, int fallback);
static int sysctl_set_int(const char *name, int val);

static void log_msg(const char *fmt, ...) {
    pthread_mutex_lock(&gLogLock);
    int fd = open(LOG_FILE, O_WRONLY | O_CREAT | O_APPEND | O_NOFOLLOW, 0644);
    FILE *fp = (fd >= 0) ? fdopen(fd, "a") : NULL;
    if (!fp) {
        if (fd >= 0) close(fd);
        pthread_mutex_unlock(&gLogLock);
        return;
    }
    time_t now = time(NULL);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    char tbuf[32];
    strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S", &tm_now);
    fprintf(fp, "[%s] ", tbuf);
    va_list ap;
    va_start(ap, fmt);
    vfprintf(fp, fmt, ap);
    va_end(ap);
    fputc('\n', fp);
    fclose(fp);
    pthread_mutex_unlock(&gLogLock);
}

static void touch_flag_file(const char *path) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW, 0644);
    if (fd >= 0) close(fd);
}

static int sysctl_get_int(const char *name, int fallback) {
    int val = fallback;
    size_t sz = sizeof(val);
    if (sysctlbyname(name, &val, &sz, NULL, 0) != 0)
        return fallback;
    return val;
}

static int sysctl_set_int(const char *name, int val) {
    return sysctlbyname(name, NULL, NULL, &val, sizeof(val));
}

static int sysctl_get_str(const char *name, char *buf, size_t sz) {
    if (!buf || sz == 0) return -1;
    buf[0] = '\0';
    size_t len = sz - 1;
    if (sysctlbyname(name, buf, &len, NULL, 0) != 0)
        return -1;
    if (len >= sz) len = sz - 1;
    buf[len] = '\0';
    return 0;
}

static int run_cmd(char *const argv[]) {
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, LOG_FILE, O_WRONLY | O_CREAT | O_APPEND | O_NOFOLLOW, 0644);
    posix_spawn_file_actions_adddup2(&fa, STDOUT_FILENO, STDERR_FILENO);

    pid_t pid = 0;
    int sp_rc = posix_spawn(&pid, argv[0], &fa, NULL, argv, environ);
    posix_spawn_file_actions_destroy(&fa);
    if (sp_rc != 0) return -1;

    int status = 0;
    while (waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) return -1;
    }
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

static int read_reg_hex(const char *reg, char *out, size_t outsz) {
    out[0] = '\0';
    char cmd[160];
    snprintf(cmd, sizeof(cmd), "%s regs %s 2>/dev/null", PHXCTL_BIN, reg);
    FILE *fp = popen(cmd, "r");
    if (!fp) return -1;
    char line[128];
    int ok = -1;
    while (fgets(line, sizeof(line), fp)) {
        char addr[32], val[32];
        if (sscanf(line, "%31s %31s", addr, val) == 2 &&
            strncmp(addr, "0x", 2) == 0 && strncmp(val, "0x", 2) == 0) {
            snprintf(out, outsz, "%s", val);
            ok = 0;
            break;
        }
    }
    pclose(fp);
    return ok;
}

static void ensure_sdma0_unhalt(void) {
    char val[32];
    if (read_reg_hex("0xf89a", val, sizeof(val)) == 0 && strcmp(val, "0x08084000") == 0)
        return;
    char *const argv[] = { PHXCTL_BIN, "wreg", "0xf89a", "0x08084000", NULL };
    (void)run_cmd(argv);
}

static int read_ctl_int(const char *path, int fallback) {
    FILE *fp = fopen(path, "r");
    if (!fp) return fallback;
    char tmp[64];
    int out = fallback;
    if (fgets(tmp, sizeof(tmp), fp)) {
        char *endp = NULL;
        long v = strtol(tmp, &endp, 10);
        if (endp != tmp)
            out = (int)v;
    }
    fclose(fp);
    return out;
}

/* Reads AC/battery state via IOKit PowerSources. *out_soc is 0..100 or -1 if unavailable. */
static void read_power_info(int *out_on_ac, int *out_soc) {
    if (out_on_ac) *out_on_ac = 0;
    if (out_soc) *out_soc = -1;

    CFTypeRef blob = IOPSCopyPowerSourcesInfo();
    if (!blob) return;

    CFStringRef psType = IOPSGetProvidingPowerSourceType(blob);
    if (psType && CFStringCompare(psType, CFSTR(kIOPSACPowerValue), 0) == kCFCompareEqualTo) {
        if (out_on_ac) *out_on_ac = 1;
    }

    CFArrayRef list = IOPSCopyPowerSourcesList(blob);
    if (list) {
        CFIndex n = CFArrayGetCount(list);
        for (CFIndex i = 0; i < n; i++) {
            CFDictionaryRef desc = IOPSGetPowerSourceDescription(blob, CFArrayGetValueAtIndex(list, i));
            if (!desc) continue;
            CFNumberRef curNum = (CFNumberRef)CFDictionaryGetValue(desc, CFSTR(kIOPSCurrentCapacityKey));
            CFNumberRef maxNum = (CFNumberRef)CFDictionaryGetValue(desc, CFSTR(kIOPSMaxCapacityKey));
            int cur = 0, max = 0;
            if (curNum && maxNum &&
                CFNumberGetValue(curNum, kCFNumberIntType, &cur) &&
                CFNumberGetValue(maxNum, kCFNumberIntType, &max) && max > 0) {
                int pct = (cur * 100) / max;
                if (pct < 0) pct = 0;
                if (pct > 100) pct = 100;
                if (out_soc) *out_soc = pct;
                break;
            }
        }
        CFRelease(list);
    }
    CFRelease(blob);
}

static void cancel_s4_rtc_wake(const char *why) {
    if (gScheduledWakeDate != NULL) {
        IOReturn kr = IOPMCancelScheduledPowerEvent(gScheduledWakeDate, RELAY_EVENT_ID, CFSTR(kIOPMAutoWake));
        CFRelease(gScheduledWakeDate);
        gScheduledWakeDate = NULL;
        log_msg("s4Relay: canceled RTC wake (%s, kr=0x%x)", why ? why : "?", (unsigned)kr);
    }
    unlink(S4_RELAY_MARK);
}

static int schedule_s4_rtc_wake(time_t target_epoch, const char *why) {
    cancel_s4_rtc_wake("reschedule");
    CFAbsoluteTime cf_t = (CFAbsoluteTime)target_epoch - kCFAbsoluteTimeIntervalSince1970;
    CFDateRef dt = CFDateCreate(kCFAllocatorDefault, cf_t);
    if (!dt) return -1;

    IOReturn kr = IOPMSchedulePowerEvent(dt, RELAY_EVENT_ID, CFSTR(kIOPMAutoWake));
    if (kr != kIOReturnSuccess) {
        CFRelease(dt);
        log_msg("s4Relay: IOPMSchedulePowerEvent(%s) failed kr=0x%x", why ? why : "?", (unsigned)kr);
        return -1;
    }
    gScheduledWakeDate = dt;
    touch_flag_file(S4_RELAY_MARK);
    sysctl_set_int("debug.phxs0ix_no_rtc_wake", 0);
    long delta = (long)(target_epoch - time(NULL));
    log_msg("s4Relay: scheduled RTC wake in %lds (%s, no_rtc_wake=0)", delta, why ? why : "?");
    return 0;
}

/* Returns 1 if lid is open (AppleClamshellState == false or unavailable), 0 if closed. */
static int lid_is_open(void) {
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("IOPMrootDomain"));
    if (svc == MACH_PORT_NULL) return 1;
    CFTypeRef prop = IORegistryEntryCreateCFProperty(svc, CFSTR("AppleClamshellState"), kCFAllocatorDefault, 0);
    IOObjectRelease(svc);
    int open = 1;
    if (prop) {
        if (CFGetTypeID(prop) == CFBooleanGetTypeID() && CFBooleanGetValue((CFBooleanRef)prop))
            open = 0;
        CFRelease(prop);
    }
    return open;
}

static uint32_t level_to_duty(uint32_t level) {
    if (level > 1024u) level = 1024u;
    uint64_t frac = ((uint64_t)level * 0x10000ull) / 1024ull;
    if (level && frac < 0x10000ull / 100ull)
        frac = 0x10000ull / 100ull;
    uint64_t prod = frac * 0x0fa0ull;
    uint32_t cnt = (uint32_t)((prod >> 12) & 0xFFFFu) + (uint32_t)((prod >> 11) & 1u);
    if (cnt > 0xFFFFu) cnt = 0xFFFFu;
    return 0xC0000000u | cnt;
}

static int read_iokit_brightness_level(uint32_t *out_level) {
    if (!out_level) return -1;
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("AppleBacklightDisplay"));
    if (svc == MACH_PORT_NULL) return -1;
    CFTypeRef params = IORegistryEntryCreateCFProperty(svc, CFSTR("IODisplayParameters"), kCFAllocatorDefault, 0);
    IOObjectRelease(svc);
    if (!params || CFGetTypeID(params) != CFDictionaryGetTypeID()) {
        if (params) CFRelease(params);
        return -1;
    }
    int rc = -1;
    CFTypeRef bdict = CFDictionaryGetValue((CFDictionaryRef)params, CFSTR("linear-brightness"));
    if (!bdict)
        bdict = CFDictionaryGetValue((CFDictionaryRef)params, CFSTR("brightness"));
    if (bdict && CFGetTypeID(bdict) == CFDictionaryGetTypeID()) {
        CFTypeRef num = CFDictionaryGetValue((CFDictionaryRef)bdict, CFSTR("value"));
        if (num && CFGetTypeID(num) == CFNumberGetTypeID()) {
            SInt32 v = 0;
            if (CFNumberGetValue((CFNumberRef)num, kCFNumberSInt32Type, &v) && v >= 1 && v <= 1024) {
                *out_level = (uint32_t)v;
                rc = 0;
            }
        }
    }
    CFRelease(params);
    return rc;
}

static void sync_live_duty(int allow_mmio) {
    uint32_t lvl = 0;
    if (read_iokit_brightness_level(&lvl) == 0) {
        snprintf(gSavedDuty, sizeof(gSavedDuty), "0x%08x", level_to_duty(lvl));
        gDutyValid = 1;
        return;
    }
    if (allow_mmio) {
        char pwr[32], duty[32];
        if (read_reg_hex("0x63d4", pwr, sizeof(pwr)) == 0 &&
            read_reg_hex("0x63d9", duty, sizeof(duty)) == 0) {
            unsigned long pv = strtoul(pwr, NULL, 16);
            unsigned long dv = strtoul(duty, NULL, 16);
            if ((pv & 1ul) != 0 && (dv & 0x80000000ul) != 0 && (dv & 0xFFFFul) >= 0x0100ul) {
                snprintf(gSavedDuty, sizeof(gSavedDuty), "0x%08lx", dv);
                gDutyValid = 1;
                return;
            }
        }
    }
    if (!gDutyValid) {
        snprintf(gSavedDuty, sizeof(gSavedDuty), "0xc0008ca0");
        gDutyValid = 1;
    }
}

static void release_promote_assertion(void) {
    if (gPromoteAid != 0) {
        IOPMAssertionRelease(gPromoteAid);
        gPromoteAid = 0;
    }
    gPromoteTicks = 0;
}

static void restore_wake_guards(const char *why) {
    ensure_sdma0_unhalt();
    if (gPmMsWas > 0) {
        sysctl_set_int("debug.phx_pm_ms", gPmMsWas);
        log_msg("restoreGuards(%s): debug.phx_pm_ms=%d", why, gPmMsWas);
        gPmMsWas = 0;
    }
}

static void read_sleep_mode(char *buf, size_t sz) {
    snprintf(buf, sz, "s0i3");
    FILE *fp = fopen(MODE_FILE, "r");
    if (!fp) return;
    char tmp[64];
    if (fgets(tmp, sizeof(tmp), fp)) {
        char *p = tmp;
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
        size_t n = strlen(p);
        while (n > 0 && (p[n - 1] == ' ' || p[n - 1] == '\t' || p[n - 1] == '\r' || p[n - 1] == '\n'))
            p[--n] = '\0';
        if (strcmp(p, "s0i3") == 0 || strcmp(p, "s4") == 0 ||
            strcmp(p, "shallow") == 0 || strcmp(p, "display") == 0)
            snprintf(buf, sz, "%s", p);
    }
    fclose(fp);
}

static void restore_s0i3_readiness(const char *why) {
    char mode[32];
    read_sleep_mode(mode, sizeof(mode));

    sysctl_set_int("debug.phxs0ix_s4_armed", 0);
    if (strcmp(mode, "s4") != 0) {
        sysctl_set_int("debug.phx_deep_idle_resume", 1);
        sysctl_set_int("debug.phx_pm_dcn_s0i3", 127);
        sysctl_set_int("debug.phx_pm_vcn_s0i3", 1);
        sysctl_set_int("debug.phxs0ix_no_rtc_wake", 1);
        sysctl_set_int("debug.phxfb_wake_deflash", 0);
        if (gPmMsWas == 0 && sysctl_get_int("debug.phx_pm_ms", 0) == 0)
            gPmMsWas = 250;
        char *const pm_argv[] = {
            "/usr/bin/pmset", "-a",
            "disablesleep", "0",
            "hibernatemode", "0",
            "standby", "0",
            "autopoweroff", "0",
            "tcpkeepalive", "0",
            "proximitywake", "0",
            "womp", "0",
            NULL
        };
        (void)run_cmd(pm_argv);
    }
    restore_wake_guards(why);
    unlink(S4_HANDOFF_LOCK);
}

static void *s4_handoff_thread(void *arg) {
    const char *why = (const char *)arg;
    IOPMAssertionID prepAid = 0;
    (void)IOPMAssertionCreateWithName(
        kIOPMAssertionTypePreventSystemSleep,
        kIOPMAssertionLevelOn,
        CFSTR("Wujie14ProS4HandoffPrep"),
        &prepAid);

    /* 1. Wait for PhxBringup S0i3 warm resume to finish before changing debug.phx_deep_idle_resume=0 */
    for (int i = 0; i < 60; i++) {
        if (sysctl_get_int("debug.phx_deep_idle_wakes", 0) > gPrevGpuWakes)
            break;
        usleep(50000);
    }
    /* 2. Let powerd exit its wake state machine cleanly before invoking pmset sleepnow */
    usleep(1500000);

    if (lid_is_open()) {
        log_msg("s4Handoff(%s): ABORTED (lid opened before prep) -> lighting eDP", why ? why : "?");
        if (prepAid != 0) IOPMAssertionRelease(prepAid);
        __atomic_store_n(&gS4HandoffPending, 0, __ATOMIC_RELEASE);
        restore_s0i3_readiness("s4-abort-early-lid");
        char zc_arg[8], mmvm_arg[8];
        snprintf(zc_arg, sizeof(zc_arg), "%d", gZcWas);
        snprintf(mmvm_arg, sizeof(mmvm_arg), "%d", gMmvmWas);
        char *const edp_argv[] = { "/bin/bash", EDP_ON_SH, gSavedDuty, zc_arg, mmvm_arg, NULL };
        (void)run_cmd(edp_argv);
        return NULL;
    }

    touch_flag_file(S4_HANDOFF_LOCK);
    sysctl_set_int("debug.phxfb_wake_deflash", 0);
    sysctl_set_int("debug.phx_deep_idle_resume", 0);
    sysctl_set_int("debug.phx_pm_dcn_s0i3", 0);
    sysctl_set_int("debug.phx_pm_vcn_s0i3", 0);
    sysctl_set_int("debug.phx_pm_ms", 0);
    sysctl_set_int("debug.phxs0ix_no_rtc_wake", 1);
    sysctl_set_int("debug.phxs0ix_s4_armed", 1);

    char *const h25_argv[] = { "/usr/bin/pmset", "-a", "hibernatemode", "25", NULL };
    int rc_pm = run_cmd(h25_argv);

    if (prepAid != 0)
        IOPMAssertionRelease(prepAid);

    if (lid_is_open()) {
        log_msg("s4Handoff(%s): ABORTED (lid opened during prep) -> restoring S0i3 & lighting eDP", why ? why : "?");
        __atomic_store_n(&gS4HandoffPending, 0, __ATOMIC_RELEASE);
        restore_s0i3_readiness("s4-abort-lid-open");
        char zc_arg[8], mmvm_arg[8];
        snprintf(zc_arg, sizeof(zc_arg), "%d", gZcWas);
        snprintf(mmvm_arg, sizeof(mmvm_arg), "%d", gMmvmWas);
        char *const edp_argv[] = { "/bin/bash", EDP_ON_SH, gSavedDuty, zc_arg, mmvm_arg, NULL };
        (void)run_cmd(edp_argv);
        return NULL;
    }

    usleep(300000);
    log_msg("s4Handoff(%s): pmset hibernatemode 25 rc=%d, invoking pmset sleepnow (policy_installed=%d)",
            why ? why : "?", rc_pm, sysctl_get_int("debug.phxs0ix_policy_installed", -99));
    char *const slp_argv[] = { "/usr/bin/pmset", "sleepnow", NULL };
    int rc_slp = run_cmd(slp_argv);
    log_msg("s4Handoff(%s): pmset sleepnow rc=%d", why ? why : "?", rc_slp);

    /* Retry once after 4s if powerd did not deliver WillSleep yet and lid is still closed */
    for (int i = 0; i < 8; i++) {
        usleep(500000);
        if (!__atomic_load_n(&gS4HandoffPending, __ATOMIC_ACQUIRE) || lid_is_open())
            return NULL;
    }
    if (__atomic_load_n(&gS4HandoffPending, __ATOMIC_ACQUIRE) && !lid_is_open()) {
        log_msg("s4Handoff(%s): WillSleep not seen after 4s -> retrying pmset sleepnow", why ? why : "?");
        rc_slp = run_cmd(slp_argv);
        log_msg("s4Handoff(%s): retry pmset sleepnow rc=%d", why ? why : "?", rc_slp);
    }
    return NULL;
}

static void trigger_s4_handoff(const char *why) {
    int expected = 0;
    if (!__atomic_compare_exchange_n(&gS4HandoffPending, &expected, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return;

    gS4HandoffStart = time(NULL);
    gS4Deadline = 0;
    cancel_s4_rtc_wake("s4-handoff");
    __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
    touch_flag_file(S4_HANDOFF_LOCK);

    pthread_t tid;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&tid, &attr, s4_handoff_thread, (void *)why) != 0) {
        log_msg("s4Handoff(%s): pthread_create failed errno=%d", why ? why : "?", errno);
        __atomic_store_n(&gS4HandoffPending, 0, __ATOMIC_RELEASE);
        unlink(S4_HANDOFF_LOCK);
    }
    pthread_attr_destroy(&attr);
}

static int phxwake_is_running(void) {
    FILE *fp = popen("/usr/bin/pgrep -f /usr/local/libexec/phxwake.sh 2>/dev/null", "r");
    if (!fp) return 0;
    char buf[32];
    int running = (fgets(buf, sizeof(buf), fp) != NULL && buf[0] >= '0' && buf[0] <= '9');
    pclose(fp);
    return running;
}

static void *s4_resume_cleanup_thread(void *arg) {
    (void)arg;
    /* Give phxwaked 1.5s to spawn /usr/local/libexec/phxwake.sh */
    usleep(1500000);

    char grbm[32] = "0x00000000";
    int waited_ms = 1500;
    for (int i = 0; i < 70; i++) {
        int grbm_up = (read_reg_hex("0x2004", grbm, sizeof(grbm)) == 0 && strcmp(grbm, "0x00000000") != 0);
        int wake_busy = phxwake_is_running();
        if (grbm_up && !wake_busy)
            break;
        usleep(500000);
        waited_ms += 500;
    }
    sleep(1);

    /* Guard against BLON=1, DIGON=0 white-panel state after headless/non-lid S4 resume */
    char pwrseq[32] = "";
    if (read_reg_hex("0x63d4", pwrseq, sizeof(pwrseq)) == 0 && strcmp(pwrseq, "0x00030010") == 0) {
        log_msg("poweredOn(s4): PWRSEQ0=0x00030010 (DIGON=0, BLON=1) -> restoring 0x00030011 + phx_userwake");
        char *const digon_argv[] = { PHXCTL_BIN, "wreg", "0x63d4", "0x00030011", NULL };
        (void)run_cmd(digon_argv);
        char *const uw_argv[] = { "/Users/Shared/gpu/hdmi/phx_userwake", NULL };
        (void)run_cmd(uw_argv);
    }

    restore_s0i3_readiness("s4-resume");
    log_msg("poweredOn(s4): phxwake.sh finished (waited=%dms GRBM=%s iop_ok=%d) | s4_sleeps=%d key_writes=%d ec_reg=%d(rc=0x%x) -> S0i3 re-armed",
            waited_ms, grbm,
            sysctl_get_int("debug.nvaccel_iop_ok", 0),
            sysctl_get_int("debug.phxs0ix_s4_sleeps", 0),
            sysctl_get_int("debug.phxs0ix_s4_key_writes", 0),
            sysctl_get_int("debug.phxs0ix_ec_reg_cnt", 0),
            (unsigned)sysctl_get_int("debug.phxs0ix_ec_reg_last", -1));
    __atomic_store_n(&gS4ResumeCleanupBusy, 0, __ATOMIC_RELEASE);
    return NULL;
}

static void start_s4_resume_cleanup(void) {
    int expected = 0;
    if (!__atomic_compare_exchange_n(&gS4ResumeCleanupBusy, &expected, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return;
    pthread_t tid;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&tid, &attr, s4_resume_cleanup_thread, NULL) != 0) {
        __atomic_store_n(&gS4ResumeCleanupBusy, 0, __ATOMIC_RELEASE);
        restore_s0i3_readiness("s4-resume-fallback");
    }
    pthread_attr_destroy(&attr);
}

static void *s0i3_early_lit_wake_thread(void *arg) {
    (void)arg;
    int waited_ms = 0;
    int cur_wakes = gPrevGpuWakes;
    for (int i = 0; i < 60; i++) {
        cur_wakes = sysctl_get_int("debug.phx_deep_idle_wakes", 0);
        if (cur_wakes > gPrevGpuWakes)
            break;
        usleep(50000);
        waited_ms += 50;
    }

    char zc_arg[8], mmvm_arg[8];
    snprintf(zc_arg, sizeof(zc_arg), "%d", gZcWas);
    snprintf(mmvm_arg, sizeof(mmvm_arg), "%d", gMmvmWas);
    log_msg("earlyLitWake(s0i3): gpu_wakes=%d->%d (waited=%dms) s0i3=%d last_ms=%d wf=%d stage=%d -> running edp-on.sh immediately",
            gPrevGpuWakes, cur_wakes, waited_ms,
            sysctl_get_int("debug.phxs0ix_s0i3_status", -1),
            sysctl_get_int("debug.phxs0ix_s0i3_last_ms", 0),
            sysctl_get_int("debug.phx_wake_flags", 0),
            sysctl_get_int("debug.phx_wake_stage", -1));

    char *const edp_argv[] = { "/bin/bash", EDP_ON_SH, gSavedDuty, zc_arg, mmvm_arg, NULL };
    int rc = run_cmd(edp_argv);

    unlink(S4_HANDOFF_LOCK);
    sysctl_set_int("debug.phxs0ix_no_rtc_wake", 1);
    restore_wake_guards("earlyLitWake");

    log_msg("earlyLitWake(s0i3): edp-on.sh rc=%d phxvcn=%d iop_ok=%d",
            rc, sysctl_get_int("debug.phxvcn", 0), sysctl_get_int("debug.nvaccel_iop_ok", 0));
    return NULL;
}

static void start_s0i3_early_lit_wake(void) {
    int expected = 0;
    if (!__atomic_compare_exchange_n(&gEdpLitForWake, &expected, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return;
    pthread_t tid;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&tid, &attr, s0i3_early_lit_wake_thread, NULL) != 0) {
        log_msg("earlyLitWake(s0i3): pthread_create failed errno=%d", errno);
        __atomic_store_n(&gEdpLitForWake, 0, __ATOMIC_RELEASE);
    }
    pthread_attr_destroy(&attr);
}

static int s4_relay_is_due(time_t now, int *out_on_ac, int *out_soc, const char **out_reason) {
    int on_ac = 0, soc = -1;
    read_power_info(&on_ac, &soc);
    if (out_on_ac) *out_on_ac = on_ac;
    if (out_soc) *out_soc = soc;

    int batt_thr = read_ctl_int(RELAY_BATT_FILE, 15);
    if (!on_ac && batt_thr > 0 && soc >= 0 && soc <= batt_thr) {
        if (out_reason) *out_reason = "low-battery";
        return 1;
    }
    if (gS4Deadline > 0 && now >= gS4Deadline - 3) {
        if (out_reason) *out_reason = "timeout";
        return 1;
    }
    return 0;
}

static void darkwake_timer_cb(CFRunLoopTimerRef timer, void *info) {
    (void)timer;
    (void)info;

    if (gPromoteAid != 0) {
        if (--gPromoteTicks <= 0)
            release_promote_assertion();
    }

    /* Watchdog for an in-flight S4 handoff (prevents stuck black screen if lid reopened or sleep blocked) */
    if (__atomic_load_n(&gS4HandoffPending, __ATOMIC_ACQUIRE)) {
        time_t now = time(NULL);
        long elapsed = (long)(now - gS4HandoffStart);
        if (lid_is_open() && elapsed >= 2) {
            log_msg("s4HandoffWatchdog: lid opened (+%lds) -> aborting S4 handoff & lighting eDP", elapsed);
            __atomic_store_n(&gS4HandoffPending, 0, __ATOMIC_RELEASE);
            restore_s0i3_readiness("s4-watchdog-lid-open");
            char zc_arg[8], mmvm_arg[8];
            snprintf(zc_arg, sizeof(zc_arg), "%d", gZcWas);
            snprintf(mmvm_arg, sizeof(mmvm_arg), "%d", gMmvmWas);
            char *const edp_argv[] = { "/bin/bash", EDP_ON_SH, gSavedDuty, zc_arg, mmvm_arg, NULL };
            (void)run_cmd(edp_argv);
        } else if (elapsed >= 20) {
            log_msg("s4HandoffWatchdog: timed out after %lds without WillSleep -> restoring S0i3 state", elapsed);
            __atomic_store_n(&gS4HandoffPending, 0, __ATOMIC_RELEASE);
            restore_s0i3_readiness("s4-watchdog-timeout");
        }
        return;
    }

    if (!__atomic_load_n(&gDidS0i3Sleep, __ATOMIC_ACQUIRE)) {
        if (++gDutyTicks >= 10) {
            gDutyTicks = 0;
            sync_live_duty(0);
        }
        return;
    }

    if (access(TEST_LOCK_FILE, F_OK) == 0)
        return;

    /* Fallback: if DarkWake armed S4 relay and HasPoweredOn did not arrive within 75s
     * (allowing slow IOKit wake clients like en0 up to ~45-60s), start handoff now */
    if (__atomic_load_n(&gS4RelayTriggered, __ATOMIC_ACQUIRE)) {
        if (lid_is_open()) {
            __atomic_store_n(&gS4RelayTriggered, 0, __ATOMIC_RELEASE);
        } else if (time(NULL) - gS4RelayTriggerAt >= 75) {
            __atomic_store_n(&gS4RelayTriggered, 0, __ATOMIC_RELEASE);
            log_msg("darkWake(s4-relay-fallback): no HasPoweredOn after 75s -> starting S4 handoff");
            trigger_s4_handoff("darkwake-fallback");
        }
        return;
    }

    int cur_sleeps = sysctl_get_int("debug.phxs0ix_sleeps", gPrevSleeps);
    if (cur_sleeps <= gPrevSleeps)
        return;

    int prev = gPrevSleeps;
    gPrevSleeps = cur_sleeps;

    char gbuf[2048];
    unsigned long w0 = 0;
    if (sysctl_get_str("debug.phxs0ix_gpio_diag", gbuf, sizeof(gbuf)) == 0) {
        const char *pw0 = strstr(gbuf, " w0=0x");
        if (pw0) w0 = strtoul(pw0 + 6, NULL, 16);
    }

    char sbuf[512];
    unsigned long pm1_sts = 0, gpe0_sts = 0;
    if (sysctl_get_str("debug.phxs0ix_stat", sbuf, sizeof(sbuf)) == 0) {
        const char *p1 = strstr(sbuf, "pm1_sts=0x");
        if (p1) pm1_sts = strtoul(p1 + 10, NULL, 16);
        const char *pg = strstr(sbuf, "gpe0_sts=0x");
        if (pg) gpe0_sts = strtoul(pg + 11, NULL, 16);
    }

    int lid_open = lid_is_open();
    time_t now = time(NULL);
    int on_ac = 0, soc = -1;
    const char *relay_reason = NULL;

    /* 1. Lid closed + S4 relay due -> arm for HasPoweredOn (do NOT cut phx_deep_idle_resume before GPU wakes!) */
    if (!lid_open && s4_relay_is_due(now, &on_ac, &soc, &relay_reason)) {
        gS4RelayTriggerAt = now;
        __atomic_store_n(&gS4RelayTriggered, 1, __ATOMIC_RELEASE);
        cancel_s4_rtc_wake("darkwake-armed");
        log_msg("darkWake(s4-relay-armed): sleeps=%d->%d reason=%s pm1=0x%04lx gpe0=0x%08lx ac=%d soc=%d%% s0i3=%d(%dms) -> awaiting HasPoweredOn",
                prev, cur_sleeps, relay_reason, pm1_sts, gpe0_sts, on_ac, soc,
                sysctl_get_int("debug.phxs0ix_s0i3_status", -1),
                sysctl_get_int("debug.phxs0ix_s0i3_last_ms", 0));
        return;
    }

    /* 2. User wake with lid open -> promote to FullWake (instant ~2s lit wake) */
    /* WUJIE 14 Pro wake sources: GPIO0 (w0 bit0), PM1 PWRBTN (0x100), H_EC GPE 0x09 (0x200) */
    int user_wake = ((w0 & 1ul) != 0) || ((pm1_sts & 0x100ul) != 0) || ((gpe0_sts & 0x200ul) != 0);
    if (user_wake && lid_open) {
        cancel_s4_rtc_wake("lid-open-promote");
        gS4Deadline = 0;
        io_registry_entry_t wr = IORegistryEntryFromPath(kIOMainPortDefault, "IOService:/IOResources/IODisplayWrangler");
        kern_return_t wkr = KERN_FAILURE;
        if (wr != MACH_PORT_NULL) {
            wkr = IORegistryEntrySetCFProperty(wr, CFSTR("IORequestIdle"), kCFBooleanFalse);
            IOObjectRelease(wr);
        }
        release_promote_assertion();
        IOReturn kr = IOPMAssertionDeclareUserActivity(CFSTR("Wujie14ProS0i3FullWake"), kIOPMUserActiveLocal, &gPromoteAid);
        if (kr == kIOReturnSuccess)
            gPromoteTicks = 16;
        log_msg("darkWakePromote: sleeps=%d->%d w0=0x%08lx pm1=0x%04lx gpe0=0x%08lx lid_open=%d wr=0x%x ua=0x%x -> spawning earlyLitWake",
                prev, cur_sleeps, w0, pm1_sts, gpe0_sts, lid_open, wkr, kr);
        /* Light eDP immediately without waiting 45s for slow IOKit wake clients (e.g. en0 FW reload) */
        start_s0i3_early_lit_wake();
    } else {
        log_msg("darkWake(stay): sleeps=%d->%d w0=0x%08lx pm1=0x%04lx gpe0=0x%08lx lid_open=%d rem=%lds -> keeping screen off",
                prev, cur_sleeps, w0, pm1_sts, gpe0_sts, lid_open,
                gS4Deadline > now ? (long)(gS4Deadline - now) : 0L);
    }
}

static void power_cb(void *refCon, io_service_t service, natural_t msgType, void *msgArg) {
    (void)refCon;
    (void)service;

    switch (msgType) {
    case kIOMessageCanSystemSleep:
        IOAllowPowerChange(gRootPort, (long)msgArg);
        break;

    case kIOMessageSystemWillSleep: {
        if (access(TEST_LOCK_FILE, F_OK) == 0) {
            log_msg("willSleep: %s present, deferring to test script", TEST_LOCK_FILE);
            __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
            IOAllowPowerChange(gRootPort, (long)msgArg);
            break;
        }

        char mode[32];
        read_sleep_mode(mode, sizeof(mode));

        int handoff = __atomic_exchange_n(&gS4HandoffPending, 0, __ATOMIC_ACQ_REL);
        int s4_armed = sysctl_get_int("debug.phxs0ix_s4_armed", 0);

        /* S4 Hibernate path (triggered by S0i3->S4 relay, sleep-mode=s4, or manual s4_armed=1) */
        if (handoff || strcmp(mode, "s4") == 0 || s4_armed != 0) {
            touch_flag_file(S4_HANDOFF_LOCK);
            cancel_s4_rtc_wake("enter-s4");
            gS4Deadline = 0;
            gPrevS4Sleeps = sysctl_get_int("debug.phxs0ix_s4_sleeps", gPrevS4Sleeps);
            __atomic_store_n(&gS4RelayTriggered, 0, __ATOMIC_RELEASE);
            release_promote_assertion();
            int cur_pm_ms = sysctl_get_int("debug.phx_pm_ms", 0);
            if (cur_pm_ms > 0) {
                gPmMsWas = cur_pm_ms;
                sysctl_set_int("debug.phx_pm_ms", 0);
            }
            sysctl_set_int("debug.phxfb_wake_deflash", 0);
            sysctl_set_int("debug.phx_deep_idle_resume", 0);
            sysctl_set_int("debug.phx_pm_dcn_s0i3", 0);
            sysctl_set_int("debug.phx_pm_vcn_s0i3", 0);
            sysctl_set_int("debug.phxs0ix_no_rtc_wake", 1);
            sysctl_set_int("debug.phxs0ix_s4_armed", 1);
            __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&gDidS4Sleep, 1, __ATOMIC_RELEASE);
            log_msg("willSleep(s4): handoff=%d mode=%s s4_armed=%d -> policy=4 (Hibernate), calling IOAllowPowerChange",
                    handoff, mode, s4_armed);
            IOAllowPowerChange(gRootPort, (long)msgArg);
            break;
        }

        if (strcmp(mode, "s0i3") == 0 && sysctl_get_int("debug.phx_deep_idle_resume", 0) == 1) {
            gPrevGpuWakes = sysctl_get_int("debug.phx_deep_idle_wakes", 0);
            gPrevSleeps = sysctl_get_int("debug.phxs0ix_sleeps", 0);
            gPrevS4Sleeps = sysctl_get_int("debug.phxs0ix_s4_sleeps", 0);
            __atomic_store_n(&gEdpLitForWake, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&gS4RelayTriggered, 0, __ATOMIC_RELEASE);
            release_promote_assertion();
            gZcWas = sysctl_get_int("debug.phxfb_zerocopy", 0);
            gMmvmWas = sysctl_get_int("debug.phxmmvm", 1);

            sync_live_duty(1);

            /* Arm S0i3 -> S4 Standby Relay RTC wake if configured & eligible */
            int delay = read_ctl_int(RELAY_DELAY_FILE, 10800);
            int batt_thr = read_ctl_int(RELAY_BATT_FILE, 15);
            int allow_ac = read_ctl_int(RELAY_AC_FILE, 0);
            int on_ac = 0, soc = -1;
            read_power_info(&on_ac, &soc);
            time_t now = time(NULL);

            if (!on_ac && batt_thr > 0 && soc >= 0 && soc <= batt_thr) {
                gS4Deadline = now + 5;
                (void)schedule_s4_rtc_wake(gS4Deadline, "low-battery-quick-relay");
            } else if (delay > 0 && (!on_ac || allow_ac)) {
                if (gS4Deadline <= now)
                    gS4Deadline = now + delay;
                (void)schedule_s4_rtc_wake(gS4Deadline, on_ac ? "ac-relay" : "batt-relay");
            } else {
                cancel_s4_rtc_wake("relay-not-armed");
                gS4Deadline = 0;
                sysctl_set_int("debug.phxs0ix_no_rtc_wake", 1);
            }

            /* 1. Ensure SDMA0_F32_CNTL.HALT=0 so hardware GFXOFF can enter cleanly */
            ensure_sdma0_unhalt();

            /* 2. Pause phx_pm_ms=0 so periodic PM polling never wedges S0i3 entry */
            int cur_pm_ms = sysctl_get_int("debug.phx_pm_ms", 0);
            if (cur_pm_ms > 0) {
                gPmMsWas = cur_pm_ms;
                sysctl_set_int("debug.phx_pm_ms", 0);
            }

            log_msg("willSleep(s0i3): prev_wakes=%d zc=%d mmvm=%d duty=%s pm_ms_was=%d ac=%d soc=%d%% relay_rem=%lds",
                    gPrevGpuWakes, gZcWas, gMmvmWas, gSavedDuty, gPmMsWas, on_ac, soc,
                    gS4Deadline > now ? (long)(gS4Deadline - now) : 0L);

            /* 3. Drain Zero-Copy back to VMID=0 VRAM scanout before sleep */
            if (gZcWas) {
                sysctl_set_int("debug.phxfb_zerocopy", 0);
                usleep(150000);
            }

            /* 4. Snapshot live DCN 3.1.4 globals */
            char *const save_argv[] = { DMUBBOOT_BIN, "edpsave", EDP_GLOBALS, NULL };
            (void)run_cmd(save_argv);

            /* 5. Blank Pipe 0 + DP0/OTG0 off + UNIPHY_A off + DMUB D3 */
            char *const susp_argv[] = { DMUBBOOT_BIN, "edpsuspend", NULL };
            int rc = run_cmd(susp_argv);
            log_msg("willSleep(s0i3): edpsuspend rc=%d, calling IOAllowPowerChange", rc);
            __atomic_store_n(&gDidS0i3Sleep, 1, __ATOMIC_RELEASE);
            __atomic_store_n(&gDidS4Sleep, 0, __ATOMIC_RELEASE);
        } else {
            log_msg("willSleep(mode=%s): fast path, calling IOAllowPowerChange", mode);
            __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&gDidS4Sleep, 0, __ATOMIC_RELEASE);
        }

        IOAllowPowerChange(gRootPort, (long)msgArg);
        break;
    }

    case kIOMessageSystemHasPoweredOn: {
        if (access(TEST_LOCK_FILE, F_OK) == 0) {
            log_msg("poweredOn: %s present, deferring to test script", TEST_LOCK_FILE);
            __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&gDidS4Sleep, 0, __ATOMIC_RELEASE);
            restore_wake_guards("poweredOn-testlock");
            break;
        }

        /* 1. Detect S4 Hibernate Resume ONLY when S4 actually ran (gDidS4Sleep or s4_sleeps incremented) */
        int was_s4 = __atomic_exchange_n(&gDidS4Sleep, 0, __ATOMIC_ACQ_REL);
        int cur_s4_sleeps = sysctl_get_int("debug.phxs0ix_s4_sleeps", gPrevS4Sleeps);
        int s4_kernel_ran = (cur_s4_sleeps > gPrevS4Sleeps);
        gPrevS4Sleeps = cur_s4_sleeps;
        char grbm[32] = "";
        (void)read_reg_hex("0x2004", grbm, sizeof(grbm));
        if (was_s4 || s4_kernel_ran) {
            __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&gS4RelayTriggered, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&gS4HandoffPending, 0, __ATOMIC_RELEASE);
            cancel_s4_rtc_wake("s4-resumed");
            gS4Deadline = 0;
            release_promote_assertion();
            log_msg("poweredOn(s4): was_s4=%d s4_sleeps=%d GRBM_STATUS=%s -> skipping edp-on.sh (phxwake.sh owns cold GPU reload)",
                    was_s4, cur_s4_sleeps, grbm[0] ? grbm : "?");
            start_s4_resume_cleanup();
            break;
        }

        /* 1b. If an S4 handoff is already in-flight, NEVER run fallback edp-on.sh */
        if (__atomic_load_n(&gS4HandoffPending, __ATOMIC_ACQUIRE)) {
            log_msg("poweredOn: S4 handoff in-flight -> keeping screen off");
            break;
        }

        /* 2. S0i3 Wake path */
        if (__atomic_load_n(&gDidS0i3Sleep, __ATOMIC_ACQUIRE)) {
            int lid_open = lid_is_open();
            int relay_armed = __atomic_exchange_n(&gS4RelayTriggered, 0, __ATOMIC_ACQ_REL);
            time_t now = time(NULL);
            int on_ac = 0, soc = -1;
            const char *relay_reason = relay_armed ? "darkwake-armed" : NULL;

            if (!lid_open) {
                if (relay_armed || s4_relay_is_due(now, &on_ac, &soc, &relay_reason)) {
                    log_msg("poweredOn(s0i3->s4-relay): lid closed & relay due (%s, ac=%d soc=%d%%) -> skipping edp-on.sh, starting S4 handoff",
                            relay_reason ? relay_reason : "due", on_ac, soc);
                    trigger_s4_handoff(relay_reason ? relay_reason : "poweredOn-relay");
                } else {
                    log_msg("poweredOn(s0i3-lid-closed): lid still closed (rem=%lds) -> keeping screen off",
                            gS4Deadline > now ? (long)(gS4Deadline - now) : 0L);
                }
                break;
            }

            /* Lid is OPEN: cancel S4 relay and perform instant ~2s S0i3 lit wake (if not already lit by darkWakePromote) */
            __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
            cancel_s4_rtc_wake("s0i3-user-wake");
            gS4Deadline = 0;
            unlink(S4_HANDOFF_LOCK);
            sysctl_set_int("debug.phxs0ix_no_rtc_wake", 1);

            gPrevSleeps = sysctl_get_int("debug.phxs0ix_sleeps", gPrevSleeps);
            release_promote_assertion();

            int expected_lit = 0;
            if (!__atomic_compare_exchange_n(&gEdpLitForWake, &expected_lit, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                log_msg("poweredOn(s0i3): eDP already lit by earlyLitWake, skipping duplicate edp-on.sh");
                restore_wake_guards("poweredOn-already-lit");
                break;
            }
            int waited_ms = 0;
            int cur_wakes = gPrevGpuWakes;
            for (int i = 0; i < 60; i++) {
                cur_wakes = sysctl_get_int("debug.phx_deep_idle_wakes", 0);
                if (cur_wakes > gPrevGpuWakes)
                    break;
                usleep(50000);
                waited_ms += 50;
            }

            char zc_arg[8], mmvm_arg[8];
            snprintf(zc_arg, sizeof(zc_arg), "%d", gZcWas);
            snprintf(mmvm_arg, sizeof(mmvm_arg), "%d", gMmvmWas);
            log_msg("poweredOn(s0i3): gpu_wakes=%d->%d (waited=%dms) s0i3=%d last_ms=%d wf=%d stage=%d -> running edp-on.sh",
                    gPrevGpuWakes, cur_wakes, waited_ms,
                    sysctl_get_int("debug.phxs0ix_s0i3_status", -1),
                    sysctl_get_int("debug.phxs0ix_s0i3_last_ms", 0),
                    sysctl_get_int("debug.phx_wake_flags", 0),
                    sysctl_get_int("debug.phx_wake_stage", -1));

            char *const edp_argv[] = { "/bin/bash", EDP_ON_SH, gSavedDuty, zc_arg, mmvm_arg, NULL };
            int rc = run_cmd(edp_argv);

            restore_wake_guards("poweredOn");

            log_msg("poweredOn(s0i3): edp-on.sh rc=%d phxvcn=%d iop_ok=%d",
                    rc, sysctl_get_int("debug.phxvcn", 0), sysctl_get_int("debug.nvaccel_iop_ok", 0));
        } else {
            char otg0[32];
            if (read_reg_hex("0x5001", otg0, sizeof(otg0)) == 0 && strcmp(otg0, "0x00011201") != 0) {
                log_msg("poweredOn(shallow): OTG0=%s != 0x00011201, running fallback edp-on.sh", otg0);
                char *const edp_argv[] = { "/bin/bash", EDP_ON_SH, gSavedDuty, "0", "1", NULL };
                (void)run_cmd(edp_argv);
            } else {
                log_msg("poweredOn(shallow): instant wake ok (OTG0=%s)", otg0[0] ? otg0 : "?");
            }
            restore_wake_guards("poweredOn-other");
        }
        break;
    }

    default:
        break;
    }
}

static void on_term(int sig) {
    gStopSig = sig;
    if (gSigPipe[1] >= 0) {
        char b = 1;
        (void)write(gSigPipe[1], &b, 1);
    }
}

static void sig_pipe_cb(CFFileDescriptorRef f, CFOptionFlags flags, void *info) {
    (void)f; (void)flags; (void)info;
    char drain[16];
    if (gSigPipe[0] >= 0) {
        while (read(gSigPipe[0], drain, sizeof(drain)) > 0) {}
    }
    CFRunLoopStop(CFRunLoopGetMain());
}

int main(void) {
    mkdir(RUN_DIR, 0755);
    chmod(RUN_DIR, 0755);
    unlink(S4_HANDOFF_LOCK);
    unlink(S4_RELAY_MARK);

    struct stat st;
    if (lstat(LOG_FILE, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > 512 * 1024) {
        truncate(LOG_FILE, 0);
    }

    CFFileDescriptorRef sigFdRef = NULL;
    CFRunLoopSourceRef sigSrc = NULL;
    if (pipe(gSigPipe) == 0) {
        fcntl(gSigPipe[0], F_SETFL, O_NONBLOCK);
        fcntl(gSigPipe[1], F_SETFL, O_NONBLOCK);
        fcntl(gSigPipe[0], F_SETFD, FD_CLOEXEC);
        fcntl(gSigPipe[1], F_SETFD, FD_CLOEXEC);
        sigFdRef = CFFileDescriptorCreate(kCFAllocatorDefault, gSigPipe[0], false, sig_pipe_cb, NULL);
        if (sigFdRef) {
            CFFileDescriptorEnableCallBacks(sigFdRef, kCFFileDescriptorReadCallBack);
            sigSrc = CFFileDescriptorCreateRunLoopSource(kCFAllocatorDefault, sigFdRef, 0);
            if (sigSrc) CFRunLoopAddSource(CFRunLoopGetCurrent(), sigSrc, kCFRunLoopCommonModes);
        }
    }

    signal(SIGTERM, on_term);
    signal(SIGINT, on_term);

    IONotificationPortRef notifyPort = NULL;
    io_object_t notifier = 0;
    gRootPort = IORegisterForSystemPower(NULL, &notifyPort, power_cb, &notifier);
    if (!gRootPort) {
        log_msg("ERROR: IORegisterForSystemPower failed");
        return 1;
    }

    CFRunLoopAddSource(CFRunLoopGetCurrent(),
                       IONotificationPortGetRunLoopSource(notifyPort),
                       kCFRunLoopCommonModes);

    CFRunLoopTimerRef dwTimer = CFRunLoopTimerCreate(
        kCFAllocatorDefault, CFAbsoluteTimeGetCurrent() + 0.5, 0.5, 0, 0, darkwake_timer_cb, NULL);
    if (dwTimer)
        CFRunLoopAddTimer(CFRunLoopGetCurrent(), dwTimer, kCFRunLoopCommonModes);

    sync_live_duty(1);
    char mode[32];
    read_sleep_mode(mode, sizeof(mode));
    int delay = read_ctl_int(RELAY_DELAY_FILE, 10800);
    int batt = read_ctl_int(RELAY_BATT_FILE, 15);
    int allow_ac = read_ctl_int(RELAY_AC_FILE, 0);
    log_msg("phxs0ixd (WUJIE 14 Pro S0i3+S4 Relay) started (pid=%d, mode=%s, duty=%s, relay_delay=%ds, relay_batt=%d%%, relay_ac=%d)",
            (int)getpid(), mode, gSavedDuty, delay, batt, allow_ac);

    CFRunLoopRun();

    if (gStopSig) {
        log_msg("phxs0ixd exiting on signal %d", (int)gStopSig);
        cancel_s4_rtc_wake("term");
        unlink(S4_HANDOFF_LOCK);
        restore_wake_guards("term");
    }

    if (sigSrc) { CFRunLoopSourceInvalidate(sigSrc); CFRelease(sigSrc); }
    if (sigFdRef) { CFFileDescriptorInvalidate(sigFdRef); CFRelease(sigFdRef); }
    if (gSigPipe[0] >= 0) close(gSigPipe[0]);
    if (gSigPipe[1] >= 0) close(gSigPipe[1]);
    if (dwTimer) {
        CFRunLoopTimerInvalidate(dwTimer);
        CFRelease(dwTimer);
    }
    release_promote_assertion();
    IODeregisterForSystemPower(&notifier);
    IOServiceClose(gRootPort);
    IONotificationPortDestroy(notifyPort);
    return 0;
}
