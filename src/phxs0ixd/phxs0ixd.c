/*
 * phxs0ixd.c — Persistent root IOKit System Power daemon for Mechrevo WUJIE 14 Pro True Hardware S0i3.
 *
 * Adapted for WUJIE 14 Pro (Tongfang 1d05:140b, Ryzen 7 7840HS, Radeon 780M, MT7921K Wi-Fi):
 *   - ZERO EC MMIO (ERAX / ECF2) dependencies; uses IOKit IOPMrootDomain AppleClamshellState for lid check.
 *   - Does NOT toggle MT7921K Wi-Fi power (MT7921K survives True S0i3 natively with instant reconnect).
 *   - Unlocks hardware GFXOFF via SDMA0_F32_CNTL (0x0f89a = 0x08084000) before sleep and after wake.
 *   - Pauses debug.phx_pm_ms=0 before sleep and restores it on wake.
 *   - Watches /Users/Shared/gpu/ctl/sleep-mode (s0i3 | shallow | display; default s0i3).
 *
 * Build on WUJIE 14 Pro:
 *   clang -O2 -Wall -Wextra -arch x86_64 -framework IOKit -framework CoreFoundation -o phxs0ixd phxs0ixd.c
 */
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOKitLib.h>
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

#define MODE_FILE      "/Users/Shared/gpu/ctl/sleep-mode"
#define RUN_DIR        "/Users/Shared/gpu/.run"
#define TEST_LOCK_FILE "/Users/Shared/gpu/.run/s0i3-test-active"
#define PHXCTL_BIN     "/Users/Shared/gpu/phxctl/phxctl"
#define DMUBBOOT_BIN   "/Users/Shared/gpu/hdmi/dmubboot"
#define EDP_GLOBALS    "/Users/Shared/gpu/hdmi/edp_globals.txt"
#define EDP_ON_SH      "/Users/Shared/gpu/hdmi/edp-on.sh"
#define LOG_FILE       "/Users/Shared/gpu/phxs0ixd.log"

static io_connect_t gRootPort = 0;
static int gDidS0i3Sleep = 0;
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
        if (strcmp(p, "s0i3") == 0 || strcmp(p, "shallow") == 0 || strcmp(p, "display") == 0)
            snprintf(buf, sz, "%s", p);
    }
    fclose(fp);
}

static void darkwake_timer_cb(CFRunLoopTimerRef timer, void *info) {
    (void)timer;
    (void)info;

    if (gPromoteAid != 0) {
        if (--gPromoteTicks <= 0)
            release_promote_assertion();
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
    /* WUJIE 14 Pro wake sources: GPIO0 (w0 bit0), PM1 PWRBTN (0x100), H_EC GPE 0x09 (0x200) */
    int user_wake = ((w0 & 1ul) != 0) || ((pm1_sts & 0x100ul) != 0) || ((gpe0_sts & 0x200ul) != 0);
    if (user_wake && lid_open) {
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
        log_msg("darkWakePromote: sleeps=%d->%d w0=0x%08lx pm1=0x%04lx gpe0=0x%08lx lid_open=%d wr=0x%x ua=0x%x",
                prev, cur_sleeps, w0, pm1_sts, gpe0_sts, lid_open, wkr, kr);
    } else {
        log_msg("darkWake(stay): sleeps=%d->%d w0=0x%08lx pm1=0x%04lx gpe0=0x%08lx lid_open=%d -> keeping screen off",
                prev, cur_sleeps, w0, pm1_sts, gpe0_sts, lid_open);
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

        if (strcmp(mode, "s0i3") == 0 && sysctl_get_int("debug.phx_deep_idle_resume", 0) == 1) {
            gPrevGpuWakes = sysctl_get_int("debug.phx_deep_idle_wakes", 0);
            gPrevSleeps = sysctl_get_int("debug.phxs0ix_sleeps", 0);
            release_promote_assertion();
            gZcWas = sysctl_get_int("debug.phxfb_zerocopy", 0);
            gMmvmWas = sysctl_get_int("debug.phxmmvm", 1);

            sync_live_duty(1);

            /* 1. Ensure SDMA0_F32_CNTL.HALT=0 so hardware GFXOFF can enter cleanly */
            ensure_sdma0_unhalt();

            /* 2. Pause phx_pm_ms=0 so periodic PM polling never wedges S0i3 entry */
            int cur_pm_ms = sysctl_get_int("debug.phx_pm_ms", 0);
            if (cur_pm_ms > 0) {
                gPmMsWas = cur_pm_ms;
                sysctl_set_int("debug.phx_pm_ms", 0);
            }

            log_msg("willSleep(s0i3): prev_wakes=%d zc=%d mmvm=%d duty=%s pm_ms_was=%d",
                    gPrevGpuWakes, gZcWas, gMmvmWas, gSavedDuty, gPmMsWas);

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
        } else {
            log_msg("willSleep(mode=%s): fast path, calling IOAllowPowerChange", mode);
            __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
        }

        IOAllowPowerChange(gRootPort, (long)msgArg);
        break;
    }

    case kIOMessageSystemHasPoweredOn: {
        if (access(TEST_LOCK_FILE, F_OK) == 0) {
            log_msg("poweredOn: %s present, deferring to test script", TEST_LOCK_FILE);
            __atomic_store_n(&gDidS0i3Sleep, 0, __ATOMIC_RELEASE);
            restore_wake_guards("poweredOn-testlock");
            break;
        }

        if (__atomic_exchange_n(&gDidS0i3Sleep, 0, __ATOMIC_ACQ_REL)) {
            gPrevSleeps = sysctl_get_int("debug.phxs0ix_sleeps", gPrevSleeps);
            release_promote_assertion();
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
            log_msg("poweredOn(s0i3): gpu_wakes=%d->%d (waited=%dms) s0i3=%d last_us=%d wf=%d stage=%d -> running edp-on.sh",
                    gPrevGpuWakes, cur_wakes, waited_ms,
                    sysctl_get_int("debug.phxs0ix_s0i3_status", -1),
                    sysctl_get_int("debug.phxs0ix_s0i3_last_us", 0),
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
    log_msg("phxs0ixd (WUJIE 14 Pro) started (pid=%d, mode=%s, duty=%s)", (int)getpid(), mode, gSavedDuty);

    CFRunLoopRun();

    if (gStopSig) {
        log_msg("phxs0ixd exiting on signal %d", (int)gStopSig);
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
