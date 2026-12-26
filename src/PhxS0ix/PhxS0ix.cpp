//
//  PhxS0ix.cpp — AMD Phoenix (Ryzen 7 7840HS / WUJIE 14 Pro, Tongfang 1d05:140b) S0ix / Deep Idle PM kext.
//
//  Provides:
//    1. Native XNU pmKextRegister(102) callbacks (pmCPUHalt, exitHalt, exitHaltToOff,
//       pmIPIHandler) for AMD CPUs so XNU Deep Idle (IOPMSystemSleepType == 7,
//       acpi_idle_kernel() -> pmCPUHalt(3)) and AP offline/online fast-wake work cleanly
//       without touching normal runtime idle/P-state management (PhxCPPC).
//    2. Live-switchable halt C-state depth via debug.phxs0ix_cstate:
//         0 = MWAIT(0, 1) C1 (Stage 1 safe baseline)
//         1 = ACPI C2 SysIO 0x414 + PM_TMR flush (WUJIE 14 Pro SSDT-5 _CST)
//         2 = ACPI C3/CC6 SysIO 0x415 + PM_TMR flush (Zen 4 hardware CC6)
//    3. Quiesce/Active PM1_EN/GPE0_EN wake arming & wake-source diagnostics
//       (FADT 0x0400/0x0402/0x0408/0x0420/0x0424, PWRBTN + H_EC _GPE 0x09 = 0x0200).
//    4. Opt-in Stage 3/4 AMD Phoenix PMC (AMDI0009 / 1022:14e8 SMN) OS_HINT + S0i3 residency &
//       per-IP blocker telemetry (debug.phxs0ix_oshint, default 0) + HPET comparator fix
//       (debug.phxs0ix_hpetfix, default 0).
//    5. Safety isolation for WUJIE 14 Pro (ECF2 @ 0xFE800400 != upstream ERAX):
//       - Zero EC MMIO mapping or writes (upstream ERAX MMIO and ECS3 hooks stripped/hard-disabled).
//       - WUJIE 14 ITS0/P3TA RSMU battery table writes hard-disabled (gRsmuAuto=0; read-only SMN peek kept).
//       - FCH GPIO wake arming preserves firmware polarity (PWRB GPIO 0x00 is Edge ActiveHigh per SSDT-23).
//       - Added USB4 NHI0/NHI1 (1022:1669), XHC2, ACP, I2CD, IPU (1022:1502), and MT7921K (14c3:0608).
//
//  Boot-arg kill-switch: -phxs0ixoff disables registration completely.
//

#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IONVRAM.h>
#include <IOKit/acpi/IOACPIPlatformDevice.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/OSAtomic.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include <i386/pmCPU.h>
}

// Compile-time ABI guard against Tahoe 26.6.2 (25G83) XNU disassembly of
// _pmKextRegister (cmpl $0x66, %edi) / _pmCPUHalt (callq *0x48(%rax)).
static_assert(PM_DISPATCH_VERSION == 102, "PM_DISPATCH_VERSION mismatch");
static_assert(offsetof(x86_lcpu_t, cpu_num) == 0x44, "x86_lcpu_t.cpu_num offset mismatch");
static_assert(offsetof(x86_lcpu_t, pnum)    == 0x4c, "x86_lcpu_t.pnum offset mismatch");
static_assert(offsetof(x86_lcpu_t, state)   == 0x58, "x86_lcpu_t.state offset mismatch");
static_assert(offsetof(x86_lcpu_t, stopped) == 0x5c, "x86_lcpu_t.stopped offset mismatch");
static_assert(offsetof(pmDispatch_t, MachineIdle) == 0x10, "pmDispatch_t.MachineIdle offset mismatch");
static_assert(offsetof(pmDispatch_t, pmCPUHalt)   == 0x48, "pmDispatch_t.pmCPUHalt offset mismatch");

class PhxS0ix;

namespace {

constexpr uint32_t kMaxCpus         = 64;
constexpr uint32_t kWakeRunning     = 0xAABBCCDDu;
constexpr uint32_t kWakeWaiting     = 0xFFFFFFFFu;
constexpr uint32_t kWakeGo          = 0x31412718u;
constexpr uint32_t kActionPriority  = 100000u;

// WUJIE 14 Pro ACPI FADT (FACP-1.aml) & SSDT-5 _CST constants (empirically verified)
constexpr uint16_t kPortPm1Sts      = 0x0400u;
constexpr uint16_t kPortPm1En       = 0x0402u;
constexpr uint16_t kPortPm1Cnt      = 0x0404u;
constexpr uint16_t kPortPmTmr       = 0x0408u;
constexpr uint16_t kPortGpe0Sts     = 0x0420u;
constexpr uint16_t kPortGpe0En      = 0x0424u;
constexpr uint16_t kPm1PwrBtnBit    = (1u << 8);   // PWRBTN_STS / PWRBTN_EN
constexpr uint16_t kPm1RtcBit       = (1u << 10);  // RTC_STS / RTC_EN (0x0400)
// WUJIE 14 Pro DSDT verified: \_SB.PCI0.LPC0.H_EC._GPE = 0x09 (bit 9 -> 0x0200).
// Both LID0 (_Q12) and EC PWRB (_Q14) arrive via H_EC GPE 0x09; LID0 has no _PRW.
constexpr uint32_t kDefaultGpeMask  = (1u << 0x09u); // 0x0200

// AMD Phoenix (AMD_CPU_ID_PS 1022:14e8) PMC SMN & MMIO registers (Linux drivers/platform/x86/amd/pmc)
constexpr uint32_t kSmnPmcBaseLo    = 0x13B102E8u;
constexpr uint32_t kSmnPmcBaseHi    = 0x13B102ECu;
constexpr uint64_t kPmcBaseOffset   = 0x10000ull;
constexpr uint32_t kPmcMapSize      = 0x01000u;
constexpr uint32_t kPmcRegMsg       = 0x0538u;
constexpr uint32_t kPmcRegRsp       = 0x0980u;
constexpr uint32_t kPmcRegArg       = 0x09BCu;
constexpr uint32_t kPmcRegScr1      = 0x0D04u;     // MP1_EXT_SCRATCH1 (GfxoffStatus/GfxStatus/CpuOff/VddOff/Zstate/Dstate)
constexpr uint32_t kPmcRegScr4      = 0x0D10u;     // MP1_EXT_SCRATCH4 (MsgPortBusy/DfExitPend/Pc6Pend)
constexpr uint32_t kPmcRegScratch   = 0x0D14u;     // MP1_EXT_SCRATCH5 (SMU idlemask, Phoenix / YC)

// AMD Phoenix MP1 RSMU / ALIB SMN mailbox (WUJIE 14 SSDT1::A018 / A168 via PCI 00:00.0 SMN)
constexpr uint32_t kSmnRsmuMsg      = 0x03B10528u; // SSDT1 A153 (MSG)
constexpr uint32_t kSmnRsmuResp     = 0x03B10578u; // SSDT1 A146 (RESP)
constexpr uint32_t kSmnRsmuArg0     = 0x03B10998u; // SSDT1 A147..A152 (ARG0..ARG5)

constexpr uint8_t  kSmuMsgGetVer    = 0x02u;
constexpr uint8_t  kSmuMsgOsHint    = 0x03u;       // MSG_OS_HINT_RN
constexpr uint8_t  kSmuMsgLogHi     = 0x04u;
constexpr uint8_t  kSmuMsgLogLo     = 0x05u;
constexpr uint8_t  kSmuMsgLogStart  = 0x06u;
constexpr uint8_t  kSmuMsgLogReset  = 0x07u;
constexpr uint8_t  kSmuMsgLogDump   = 0x08u;       // SMU_MSG_LOG_DUMP_DATA (flushes smu_metrics to DRAM!)
constexpr uint8_t  kSmuMsgSupConstr = 0x09u;
constexpr uint32_t kPmcResultOk     = 0x01u;
constexpr uint8_t  kLapicPmVec      = 0xDEu;       // _lapic_interrupt_base (0xD0) + 0x0E (LAPIC_PM_INTERRUPT)

struct __attribute__((packed)) AmdSmuMetrics {
    uint32_t table_version;
    uint32_t hint_count;
    uint32_t s0i3_last_entry_status;
    uint32_t timein_s0i2;
    uint64_t timeentering_s0i3_lastcapture;
    uint64_t timeentering_s0i3_totaltime;
    uint64_t timeto_resume_to_os_lastcapture;
    uint64_t timeto_resume_to_os_totaltime;
    uint64_t timein_s0i3_lastcapture;
    uint64_t timein_s0i3_totaltime;
    uint64_t timein_swdrips_lastcapture;
    uint64_t timein_swdrips_totaltime;
    uint64_t timecondition_notmet_lastcapture[32];
    uint64_t timecondition_notmet_totaltime[32];
};

static const char *const kPsIpNames[21] = {
    "DISPLAY", "CPU", "GFX", "VDD", "ACP", "VCN", "ISP", "NBIO",
    "DF", "USB3_0", "USB3_1", "LAPIC", "USB3_2", "USB3_3", "USB3_4",
    "USB4_0", "USB4_1", "MPM", "JPEG", "IPU", "UMSCH"
};

struct alignas(64) CpuWakeSlot {
    volatile uint32_t flag;
    uint32_t lastIdleUs;
    uint64_t idleC1;
    uint64_t idleC2;
    uint64_t idleC3;
    uint64_t idleSkip;
    uint8_t  pad[24];
};
static_assert(sizeof(CpuWakeSlot) == 64, "CpuWakeSlot size");

static CpuWakeSlot  gWake[kMaxCpus];
static pmDispatch_t gPmDispatch;
static pmCallBacks_t gXnuPm;
static volatile bool gPmRegistered = false;

// Tunables (all safe defaults for Stage 1)
static int gCStateMode  = 0;   // 0=MWAIT C1, 1=IO 0x414 C2, 2=IO 0x415 C3/CC6
static int gPwrBtnWake  = 1;   // 1=ensure PM1_EN.PWRBTN_EN during halt
static int gNoRtcWake   = 0;   // 0=off, 1=clear PM1_EN.RTC_EN + PM1_STS.RTC_STS during BSP Deep Idle halt (never touch HPET IRQ8), 2=lid closed only
static int gIdleMode    = 0;   // Runtime MachineIdle C-state: 0=HLT C1 (stock XNU), 1=ACPI C2 (0x414), 2=ACPI C3/CC6 (0x415), 3=Adaptive C2/CC6
static int gIdleC3MinUs = 400; // Mode 3: promote to C3/CC6 when recent per-CPU idle >= this threshold (us)
static int gIdleHoldMs  = 5000;// Post-S0i3 C1 & RSMU grace hold duration (ms, 0..30000)
static int gGpeMask     = static_cast<int>(kDefaultGpeMask); // GPE0_EN bits to arm during halt (default 0x0200 = H_EC _GPE 0x09)
static int gGpeOnly     = 0;   // 1=restrict GPE0_EN strictly to gGpeMask during BSP halt (blocks XHC 0.7s wireless dongle/BT wake)
static int gGpeClear    = 0;   // 1=write-1-clear wantGpe bits in GPE0_STS before enabling GPE0_EN in BSP halt
static int gGpioWake    = 0;   // bit0=arm GPIO pin(s) IntEn|IntMask|WakeS0i3 (preserves firmware polarity; GPIO0 is ActiveHigh on WUJIE 14 Pro), bit1=reserved, bit2=unmask IOAPIC IRQ7
static int gGpioPin     = 0;   // primary FCH GPIO pin to arm (default 0 = PWRB Edge ActiveHigh per SSDT-23._AEI)
static int gGpioPin2    = -1;  // optional secondary FCH GPIO pin (-1 = disabled)
static int gEcDrain     = 0;   // 1=drain pending EC port 0x66 SCI_EVT before BSP halt
static const int gEcMods = 0;  // hard-disabled on WUJIE 14 Pro (ECF2 @ 0xFE800400 != upstream ERAX)
static int gOsHint      = 0;   // 0=off (Stage 1), 1=send AMD PMC OS_HINT=1/0 (Stage 3/4)
static int gHpetFix     = 0;   // 0=off (Stage 1), 1=clear stopped HPET standing matches (Stage 3/4)
static int gD3Hot       = 0;   // 0=off, bitmask for PCIe D3hot during Deep Idle (0x100=any remaining D0 ep, 0x200=NHI0/1, 0x400=IPU, 0x800=GP12)
static int gXhc1Fix     = 0;   // 0=off, bit0=clear XHC1 PME_EN/STS, bit1=force XHC1 U3 suspend, bit2=+PP=0 during sleep, bit3=RO onSleep PORTSC probe of XHC0/XHC1
static int gNhi1Fix     = 0;   // 0=off, bit0=legacy D3hot, bit1=PhxUsb4Pm sends USB4 ROUTER_CS_5.SLP=1->SLPR=1 before IOPCIFamily D3hot+_PS3, bit2=explicit _PS3
static volatile bool gUsb4PmActive = false;
static const int gLps0  = 0;   // hard-disabled on WUJIE 14 Pro (no H_EC.ECS3 method)
static int gPc6En       = 0;   // 0=off, 1=ensure AMD MSR 0xC0010292 bit 32 (PC6En) before CC6 halt
static int gBmFix       = 0;   // 0=off, bit0=clear PM1_CNT.BM_RLD + W1C BM_STS before C3, bit1=mask LAPIC LVT+TMICT=0 on all CPUs
static int gAcpiPs3     = 0;   // 0=off, 12-bit ACPI _PS3/_PS0 mask (see phxs0ix_acpi_ps3 description)
static int gAspmL12     = 0;   // 0=off, 1=enable PCIe ASPM L1+L1.1+L1.2 on L1SS-capable links across sleep, 2=+CLKPM (LnkCtl bit8)
static int gTestMs      = 0;   // >0: BSP self-wakes after N ms (pause loop) to test full suspend/resume without IRQ
static int gTraceCmos   = 0;   // >0 (e.g. 0x7F): single-CPU IF=0 quiesce/halt/active CMOS trace byte
static int gTraceAwake  = 0;   // 0=safe default (no multi-core 0x70/0x71 writes that race AppleRTC); 1=enable awake black-box CMOS writes
static const int gRsmuAuto = 0;// hard-disabled on WUJIE 14 Pro (no ITS0/P3TA battery table override)
static int gNoIdle      = 0;   // 1 if boot-arg -phxs0ix_no_idle left gPmDispatch.MachineIdle = nullptr (v18.1 parity)
static int gS4Armed     = 0;   // 1=select S4 Hibernate (sleepType=4) on next sleep (cleared automatically on wake)
static int gS4HonorMode = 1;   // 1=hibernatemode==25 (or odd hibernateMode) also selects S4 Hibernate (sleepType=4)
static uint8_t gPmrdMask = 0;  // monotonic sleep/wake PMRD milestone bitmask (mirrored to CMOS 0x75 only when gTraceAwake != 0)

// Tahoe 25G83 IOPMInstallSystemSleepPolicyHandler ABI (verified from PhxSleepPolicy.kext disassembly)
struct PhxSleepPolicyVars {
    uint8_t  pad[0x28];
    uint32_t hibernateMode; // offset 0x28
};
struct PhxSleepPolicyParams {
    uint16_t version;       // +0x00: must be 2
    uint16_t reserved;      // +0x02: 0
    uint32_t sleepType;     // +0x04: 7 = DeepIdle (S0i3), 4 = Hibernate (S4)
    uint8_t  rest[0x38];    // total 0x40 bytes
};
static_assert(offsetof(PhxSleepPolicyVars, hibernateMode) == 0x28, "PhxSleepPolicyVars.hibernateMode offset mismatch");
static_assert(sizeof(PhxSleepPolicyParams) == 0x40, "PhxSleepPolicyParams size mismatch");

// Live diagnostics / telemetry
static struct {
    int ready;
    int prevTrace;
    int prevAux;
    int prevS0i3;
    int prevImLo;
    int prevBringup;
    int prevPmrd;
    int prevPmCap;
    int ecReady;
    int ecRc;
    int acpiFound;
    int bootCpuNum;
    int isX2Apic;
    int cStateBase;
    int cStateCfg;
    int msrPmMiscLo;
    int msrPmMiscHi;
    int msrHwcrLo;
    int msrHwcrHi;
    int lapicLvtQ;
    int vgaPmcsr;
    int bus4Fn1Id;
    int sleepCount;
    int lastSleepType;
    int bspHalts;
    volatile SInt32 apHalts;
    volatile SInt32 apWakes;
    volatile SInt32 apLoops;
    int lastHaltMs;
    int lastHaltLoops;
    int totalHaltMs;
    int pm1EnBefore;
    int pm1StsWake;
    int gpe0EnBoot;
    int gpe0EnBefore;
    int gpe0StsWake;
    int pmcReady;
    int pmcSmuVer;
    int pmcIdleMaskBoot;
    int pmcIdleMaskSleep;
    int pmcIdleMaskQuiesce;
    int pmcIdleMaskActive;
    int pmcScr1Boot;
    int pmcScr1Sleep;
    int pmcScr1Quiesce;
    int pmcScr1Active;
    int pmcScr4Boot;
    int pmcScr4Quiesce;
    int pmcScr4Active;
    int pmcActiveIps;
    int pmcOsHintErr;
    int s0i3Status;
    int s0i3HintCount;
    int s0i3LastUs;
    int s0i3LastMs;
    int s0i3TotalUs;
    int fchS0i3Us;
    uint64_t fchS0i3Us64;
    int swDripsLastUs;
    int hpetFixCount;
    int d3HotCount;
    int vgaRestored;
    int rtcBlocked;
    int policyInstalled;
    int policyCalls;
    int policyLastType;
    int policyLastMode;
    int s4Sleeps;
    int s4KeyWrites;
    int ecRegCount;
    int ecRegLast;
} gSt;

static uint64_t gLastHaltTsc = 0;
static uint64_t gTscPerMs    = 3800000ull; // calibrated at lateInit via clock_get_uptime
static bool     gIsX2Apic    = false;
static volatile uint32_t *gLapicReg = nullptr;
static uint16_t gCStateBase  = 0x0413u;    // verified from AMD MSR 0xC0010073 at lateInit

static inline uint64_t readMsr(uint32_t msr) {
    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
    return (static_cast<uint64_t>(hi) << 32) | lo;
}
static inline void writeMsr(uint32_t msr, uint64_t val) {
    __asm__ volatile("wrmsr" :: "a"(static_cast<uint32_t>(val)), "d"(static_cast<uint32_t>(val >> 32)), "c"(msr));
}
static inline uint32_t readLapicReg(uint32_t off) {
    if (gIsX2Apic)
        return static_cast<uint32_t>(readMsr(0x800u + (off >> 4)));
    return gLapicReg ? gLapicReg[off / 4] : 0xFFFFFFFFu;
}
static inline void writeLapicReg(uint32_t off, uint32_t val) {
    if (gIsX2Apic)
        writeMsr(0x800u + (off >> 4), val);
    else if (gLapicReg)
        gLapicReg[off / 4] = val;
}
static inline void ensurePc6Enabled() {
    if (gPc6En) {
        uint64_t v = readMsr(0xC0010292u);
        if ((v & (1ull << 32)) == 0)
            writeMsr(0xC0010292u, v | (1ull << 32));
    }
}
static inline void sendDirectLapicIpi(uint32_t apicId, uint8_t vec) {
    if (gIsX2Apic) {
        __asm__ volatile("mfence" ::: "memory");
        writeMsr(0x830u, (static_cast<uint64_t>(apicId) << 32) | static_cast<uint32_t>(vec));
    } else if (gLapicReg) {
        for (int i = 0; i < 10000 && (gLapicReg[0x300 / 4] & 0x1000u); i++)
            __asm__ volatile("pause");
        gLapicReg[0x310 / 4] = apicId << 24;
        gLapicReg[0x300 / 4] = 0x00004000u | static_cast<uint32_t>(vec); // Fixed, Edge, Assert
    }
}

// Ring log readable via sysctl debug.phxs0ix_stat
static char gLastSummary[1024] = "init";
static char gLastBlockers[1024] = "none";
static char gLastPciD0[1024] = "none";
static char gLastRawMetrics[1024] = "none";
static char gLastRawHex[1024] = "none";
static char gLastAcpiRc[1024] = "none";
static char gLastXhcDiag[1536] = "init";
static char gLastNhi1Diag[1024] = "init";
static volatile uint32_t *gLivePmcReg = nullptr;
static PhxS0ix *gSelf = nullptr;
static volatile uint8_t  *gFchSmiReg  = nullptr; // 0xFED80200..0xFED803FF (SciMap @ +0x40, PM @ +0x100)
static volatile uint32_t *gFchGpioReg = nullptr; // 0xFED81500..0xFED818FF (GPIO0..183, 0xFC=MASTER, 0x2F8/0x2FC=WSTS)
static volatile uint16_t *gFchAoacReg = nullptr; // 0xFED81E00..0xFED81EFF (FCH AOAC read-only, dev[0..31] @ +0x40)
static volatile uint32_t *gIoapicReg  = nullptr; // 0xFEC00000..0xFEC000FF

struct CpuHaltDiag {
    uint64_t mperfDelta;
    uint64_t aperfDelta;
    uint64_t cstateCfg;
    uint64_t pmMisc;
    uint32_t lvtBefore;
    uint32_t tmictBefore;
    uint32_t tmcctBefore;
    uint32_t loops;
};
static CpuHaltDiag gCpuDiag[kMaxCpus]{};
static uint16_t gPm1CntQuiesce = 0;
static uint16_t gPm1CntActive  = 0;
static uint32_t gRaplUnit      = 0;
static uint32_t gRaplPkgDelta  = 0;
static uint16_t gAoacQuiesce[32]{};
static uint32_t gPmcScrQ[8]{};
// EC MMIO mapping intentionally absent on WUJIE 14 Pro (ECF2 != upstream ERAX).

struct RsmuSnap {
    bool valid;
    uint32_t msg, resp, arg[6];
};
static RsmuSnap gRsmuBoot{};
static struct {
    uint32_t msg, arg0, arg1, resp, out0;
    int rc;
    uint32_t okCnt, errCnt, deferCnt;
    uint32_t peekAddr, peekVal;
    uint32_t profileRuns, profileMw, profileP3t;
    char     profileMode[8];
} gRsmuLast{};
static uint32_t gIrq7Quiesce   = 0;
static uint32_t gIrq7HiQuiesce = 0;
static uint32_t gIrq9Quiesce   = 0;
static uint32_t gIrq9HiQuiesce = 0;
static uint8_t  gEcStsQuiesce  = 0;
static uint32_t gEcDrainedCnt  = 0;
static uint8_t  gEcLastCode    = 0;
static uint32_t gGpio0Quiesce  = 0;
static uint32_t gGpio0Wake     = 0;
static uint32_t gWsts0Wake     = 0;
static uint32_t gWsts1Wake     = 0;
static uint32_t gWakePinCount  = 0;
static uint16_t gWakePinIdx[16]{};
static uint32_t gWakePinVal[16]{};

static inline uint32_t ioapicRead(uint32_t reg) {
    if (!gIoapicReg) return 0xFFFFFFFFu;
    gIoapicReg[0] = reg;
    return gIoapicReg[4];
}
static inline void ioapicWrite(uint32_t reg, uint32_t val) {
    if (!gIoapicReg) return;
    gIoapicReg[0] = reg;
    gIoapicReg[4] = val;
}

static inline uint8_t pioInb(uint16_t port) {
    uint8_t v;
    __asm__ volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}
static inline void pioOutb(uint16_t port, uint8_t v) {
    __asm__ volatile("outb %0, %1" :: "a"(v), "Nd"(port));
}
static inline uint16_t pioInw(uint16_t port) {
    uint16_t v;
    __asm__ volatile("inw %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}
static inline void pioOutw(uint16_t port, uint16_t v) {
    __asm__ volatile("outw %0, %1" :: "a"(v), "Nd"(port));
}
static inline uint32_t pioInl(uint16_t port) {
    uint32_t v;
    __asm__ volatile("inl %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}
static inline void pioOutl(uint16_t port, uint32_t v) {
    __asm__ volatile("outl %0, %1" :: "a"(v), "Nd"(port));
}
static inline uint64_t readTsc() {
    uint32_t lo, hi;
    __asm__ volatile("lfence; rdtsc" : "=a"(lo), "=d"(hi));
    return (static_cast<uint64_t>(hi) << 32) | lo;
}
static inline void doMonitor(const volatile void *addr) {
    __asm__ volatile("monitor" :: "a"(addr), "c"(0u), "d"(0u) : "memory");
}
static inline void doMwait(uint32_t hint, uint32_t ext) {
    __asm__ volatile("mwait" :: "a"(hint), "c"(ext) : "memory");
}
static inline uint64_t irqSaveDisable() {
    uint64_t flags;
    __asm__ volatile("pushfq; popq %0; cli" : "=r"(flags) :: "memory");
    return flags;
}
static inline void irqRestore(uint64_t flags) {
    if (flags & 0x200ull)
        __asm__ volatile("sti" ::: "memory");
}
static volatile uint32_t gCmosSpinLock = 0;
static inline uint64_t cmosLock() {
    const uint64_t irq = irqSaveDisable();
    while (__atomic_exchange_n(&gCmosSpinLock, 1u, __ATOMIC_ACQUIRE) != 0u)
        __asm__ volatile("pause");
    return irq;
}
static inline void cmosUnlock(uint64_t irq) {
    __atomic_store_n(&gCmosSpinLock, 0u, __ATOMIC_RELEASE);
    irqRestore(irq);
}
static inline uint8_t cmosRead(uint8_t idx) {
    const uint64_t irq = cmosLock();
    uint8_t v = (idx & 0x80u) ? (pioOutb(0x72u, idx), pioInb(0x73u))
                              : (pioOutb(0x70u, idx), pioInb(0x71u));
    cmosUnlock(irq);
    return v;
}
static inline void cmosWrite(uint8_t idx, uint8_t val) {
    const uint64_t irq = cmosLock();
    if (idx & 0x80u) { pioOutb(0x72u, idx); pioOutb(0x73u, val); }
    else             { pioOutb(0x70u, idx); pioOutb(0x71u, val); }
    cmosUnlock(irq);
}
// Single-CPU IF=0 safe CMOS trace (ONLY for onQuiesce / BSP amdPmCPUHalt / onActive / boot
// when APs are halted and AppleRTC cannot touch ports 0x70/0x71 concurrently).
static inline void traceMarkSync(uint8_t code) {
    const int idx = gTraceCmos;
    if (idx >= 0x38 && idx <= 0xFF)
        cmosWrite(static_cast<uint8_t>(idx), code);
}
static inline void traceAuxSync(uint8_t val) {
    const int idx = gTraceCmos;
    if (idx >= 0x39 && idx <= 0xFF)
        cmosWrite(static_cast<uint8_t>(idx - 1), val);
}
static inline void traceByteSync(int back, uint8_t val) {
    const int idx = gTraceCmos - back;
    if (gTraceCmos >= 0x38 && idx >= 0x38 && idx <= 0xFF)
        cmosWrite(static_cast<uint8_t>(idx), val);
}
// Multi-core awake CMOS trace: gated behind gTraceAwake != 0 so normal runs NEVER race
// AppleRTC::getCurrentDateTime() / AppleRTC::disableAlarm() on Bank 0 ports 0x70/0x71.
static inline void pmrdReset(uint8_t val, bool clearCap) {
    __atomic_store_n(&gPmrdMask, val, __ATOMIC_RELEASE);
    if (gTraceAwake != 0 && gTraceCmos >= 0x38) {
        cmosWrite(0x75u, val);
        if (clearCap)
            cmosWrite(0x74u, 0x00u);
    }
}
static inline void pmrdMarkBit(uint8_t bit) {
    const uint8_t v = __atomic_or_fetch(&gPmrdMask, bit, __ATOMIC_ACQ_REL);
    if (gTraceAwake != 0 && gTraceCmos >= 0x38)
        cmosWrite(0x75u, v);
}
static inline void pmCapMark(uint8_t val) {
    if (gTraceAwake != 0 && gTraceCmos >= 0x38)
        cmosWrite(0x74u, val);
}
static inline void traceMark(uint8_t code) {
    if (gTraceAwake == 0)
        return;
    const int idx = gTraceCmos;
    if (idx >= 0x38 && idx <= 0xFF)
        cmosWrite(static_cast<uint8_t>(idx), code);
}
static inline void traceAux(uint8_t val) {
    if (gTraceAwake == 0)
        return;
    const int idx = gTraceCmos;
    if (idx >= 0x39 && idx <= 0xFF)
        cmosWrite(static_cast<uint8_t>(idx - 1), val);
}
static inline void traceByte(int back, uint8_t val) {
    if (gTraceAwake == 0)
        return;
    const int idx = gTraceCmos - back;
    if (gTraceCmos >= 0x38 && idx >= 0x38 && idx <= 0xFF)
        cmosWrite(static_cast<uint8_t>(idx), val);
}

static volatile bool gQuiesced = false;
static volatile bool gIdleSleepHold = false;
static uint32_t gIdleHoldTrips = 0;

enum : uint8_t {
    kTrBoot       = 0xA0,
    kTrSleepIn    = 0xA1,
    kTrSleepOut   = 0xA2,
    kTrApHalt     = 0xA3,
    kTrQuiesce    = 0xA4,
    kTrQuiesceEnd = 0xE1,
    kTrHaltEnter  = 0xE2,
    kTrHaltBad    = 0xE3,
    kTrHaltNon0   = 0xE4,
    kTrBspHaltIn  = 0xA5,
    kTrBspHaltOut = 0xA6,
    kTrActive     = 0xA7,
    kTrApWake     = 0xA8,
    kTrWakeOut    = 0xA9,
    kTrSetPwrWake     = 0xAA,
    kTrSetPwrWakeDone = 0xAC,
    kTrEcRestoreIn    = 0xAD,
    kTrEcRestoreOut   = 0xAE,
    kTrWakeHbBase     = 0xD0, // 0xD0..0xDF: 10ms..5000ms post-wake CMOS heartbeat (0xDF = +5000ms all clear)
};

// ---------------------------------------------------------------------------
// XNU pmDispatch_t callbacks (invoked with IF=0 during Deep Idle & AP halt)
// ---------------------------------------------------------------------------

static int amdPmIPIHandler(void *) {
    return 1;
}

static uint64_t amdPmMachineIdle(uint64_t) {
    const int mode = __atomic_load_n(&gIdleMode, __ATOMIC_ACQUIRE);
    const bool sleepHold = gQuiesced || __atomic_load_n(&gIdleSleepHold, __ATOMIC_ACQUIRE);
    if (mode <= 0 || sleepHold || gCStateBase < 0x100u) {
        if (!sleepHold && gXnuPm.GetMyLCPU) {
            x86_lcpu_t *lcpu = gXnuPm.GetMyLCPU();
            if (lcpu && lcpu->cpu_num < kMaxCpus)
                gWake[lcpu->cpu_num].idleC1++;
        }
        __asm__ volatile("sti; hlt; cli" ::: "memory");
        return 0;
    }

    if (gXnuPm.InterruptPending && gXnuPm.InterruptPending()) {
        if (gXnuPm.GetMyLCPU) {
            x86_lcpu_t *lcpu = gXnuPm.GetMyLCPU();
            if (lcpu && lcpu->cpu_num < kMaxCpus)
                gWake[lcpu->cpu_num].idleSkip++;
        }
        return 0;
    }

    uint32_t cpu = kMaxCpus;
    if (gXnuPm.GetMyLCPU) {
        x86_lcpu_t *lcpu = gXnuPm.GetMyLCPU();
        if (lcpu && lcpu->cpu_num < kMaxCpus)
            cpu = lcpu->cpu_num;
    }

    bool useC3 = (mode == 2);
    if (mode == 3) {
        const uint32_t minUs = (gIdleC3MinUs > 0) ? static_cast<uint32_t>(gIdleC3MinUs) : 400u;
        useC3 = (cpu < kMaxCpus) && (gWake[cpu].lastIdleUs >= minUs);
    }

    const uint64_t t0 = (mode == 3) ? readTsc() : 0ull;
    const uint16_t port = useC3 ? static_cast<uint16_t>(gCStateBase + 2u)
                                : static_cast<uint16_t>(gCStateBase + 1u);
    (void)pioInb(port);
    (void)pioInb(kPortPmTmr); // ACPI PM_TMR flush (Linux acpi_idle_do_entry)

    if (cpu < kMaxCpus) {
        if (useC3) gWake[cpu].idleC3++;
        else       gWake[cpu].idleC2++;
        if (mode == 3) {
            const uint64_t dt = readTsc() - t0;
            const uint64_t tscPerUs = gTscPerMs / 1000ull;
            const uint32_t us = (tscPerUs > 0) ? static_cast<uint32_t>(dt / tscPerUs) : 0u;
            // Exponential moving average biased toward recent wake cadence (75% new, 25% old)
            gWake[cpu].lastIdleUs = (us * 3u + gWake[cpu].lastIdleUs) >> 2;
        }
    }
    return 0;
}

static void amdPmCPUHalt(void) {
    if (gQuiesced)
        traceMarkSync(kTrHaltEnter);
    if (!gXnuPm.GetMyLCPU) {
        if (gQuiesced) { traceAuxSync(0xF1); traceMarkSync(kTrHaltBad); }
        __asm__ volatile("cli; hlt");
        return;
    }
    x86_lcpu_t *lcpu = gXnuPm.GetMyLCPU();
    if (!lcpu) {
        if (gQuiesced) { traceAuxSync(0xF2); traceMarkSync(kTrHaltBad); }
        __asm__ volatile("cli; hlt");
        return;
    }
    const uint32_t cpu = lcpu->cpu_num;
    if (cpu >= kMaxCpus) {
        if (gQuiesced) { traceAuxSync(static_cast<uint8_t>(cpu & 0xFFu)); traceMarkSync(kTrHaltBad); }
        __asm__ volatile("cli; hlt");
        return;
    }

    if (cpu == 0) {
        // BSP Deep Idle halt (acpi_idle_kernel -> pmCPUHalt(PM_HALT_SLEEP))
        traceMarkSync(kTrBspHaltIn);
        // Re-assert wake enables right before halting in case handleSleepKernelCallback touched PM1_EN/GPE0_EN.
        // Mode 2 (lid-closed only) is unavailable without EC MMIO on WUJIE 14 Pro and safely becomes a no-op.
        const bool blockRtc = (gNoRtcWake == 1);
        const uint16_t savedHaltPm1 = pioInw(kPortPm1En);
        uint16_t wantPm1 = savedHaltPm1;
        if (gPwrBtnWake)
            wantPm1 |= kPm1PwrBtnBit;
        if (blockRtc)
            wantPm1 &= static_cast<uint16_t>(~kPm1RtcBit);
        if (wantPm1 != savedHaltPm1)
            pioOutw(kPortPm1En, wantPm1);
        if (blockRtc) {
            pioOutw(kPortPm1Sts, kPm1RtcBit); // write-1-clear any pending RTC_STS after masking RTC_EN
            gSt.rtcBlocked++;
        }
        gIrq7Quiesce   = ioapicRead(0x1Eu);
        gIrq7HiQuiesce = ioapicRead(0x1Fu);
        gIrq9Quiesce   = ioapicRead(0x22u);
        gIrq9HiQuiesce = ioapicRead(0x23u);
        gEcStsQuiesce = pioInb(0x66u);
        if (gEcDrain != 0) {
            gEcDrainedCnt = 0;
            gEcLastCode = 0;
            for (int d = 0; d < 8 && (pioInb(0x66u) & 0x20u); d++) {
                int t = 0;
                for (; t < 500 && (pioInb(0x66u) & 0x02u); t++)
                    __asm__ volatile("pause");
                if (t >= 500) break;
                pioOutb(0x66u, 0x84u);
                t = 0;
                for (; t < 500 && !(pioInb(0x66u) & 0x01u); t++)
                    __asm__ volatile("pause");
                if (t >= 500) break;
                gEcLastCode = pioInb(0x62u);
                gEcDrainedCnt++;
            }
        }
        const uint32_t savedHaltGpe = pioInl(kPortGpe0En);
        gSt.gpe0EnBefore = static_cast<int>(savedHaltGpe);
        const uint32_t wantGpe = static_cast<uint32_t>(gGpeMask);
        if (gGpeClear != 0 && wantGpe != 0)
            pioOutl(kPortGpe0Sts, wantGpe);
        if (gGpeOnly) {
            if (savedHaltGpe != wantGpe)
                pioOutl(kPortGpe0En, wantGpe);
        } else if (wantGpe) {
            if ((savedHaltGpe & wantGpe) != wantGpe)
                pioOutl(kPortGpe0En, savedHaltGpe | wantGpe);
        }
        const uint64_t t0 = readTsc();
        const int testMs = gTestMs;
        const uint64_t maxTicks = (testMs > 0) ? (static_cast<uint64_t>(testMs) * gTscPerMs) : 0ull;
        uint32_t loops = 0;

        bool armedP1 = false, armedP2 = false, unmaskedIrq7 = false;
        uint32_t savP1 = 0, savP2 = 0, savIrq7 = 0;
        const int p1 = gGpioPin, p2 = gGpioPin2;
        gGpio0Quiesce = gFchGpioReg ? gFchGpioReg[0] : 0xFFFFFFFFu;
        if (gGpioWake != 0 && gFchGpioReg != nullptr) {
            auto armPin = [&](int p, uint32_t &savOut, bool &armedOut) {
                if (p < 0 || p >= 184 || p == 63) return;
                const uint32_t sav = gFchGpioReg[p];
                if (sav == 0xFFFFFFFFu) return;
                savOut = sav;
                // Clear debounce bits [7:0] (Linux pinctrl-amd.c: "Clearing debounce for GPIO #0 during suspend")
                // and preserve firmware trigger/polarity (WUJIE 14 Pro SSDT-23: GPIO 0x00 PWRB is Edge ActiveHigh).
                uint32_t v = (sav & ~0xFFu) | (1u << 11) | (1u << 12) | (1u << 13) | (1u << 28) | (1u << 29);
                gFchGpioReg[p] = v;
                (void)gFchGpioReg[p];
                armedOut = true;
            };
            armPin(p1, savP1, armedP1);
            if (p2 != p1)
                armPin(p2, savP2, armedP2);
            if ((gGpioWake & 4) && gIoapicReg != nullptr) {
                savIrq7 = ioapicRead(0x1Eu);
                if (savIrq7 != 0xFFFFFFFFu && (savIrq7 & (1u << 16))) {
                    ioapicWrite(0x1Eu, savIrq7 & ~(1u << 16));
                    unmaskedIrq7 = true;
                }
            }
        }
        __atomic_store_n(&gWake[0].flag, kWakeWaiting, __ATOMIC_RELEASE);
        lcpu->state   = LCPU_HALT;
        lcpu->stopped = TRUE;

        gCpuDiag[0].cstateCfg   = readMsr(0xC0010296u);
        gCpuDiag[0].pmMisc      = readMsr(0xC0010292u);
        gCpuDiag[0].lvtBefore   = readLapicReg(0x320u);
        gCpuDiag[0].tmictBefore = readLapicReg(0x380u);
        gCpuDiag[0].tmcctBefore = readLapicReg(0x390u);
        const uint64_t bspMperf0 = readMsr(0xE7u);
        const uint64_t bspAperf0 = readMsr(0xE8u);
        gRaplUnit = static_cast<uint32_t>(readMsr(0xC0010299u));
        const uint32_t rapl0 = static_cast<uint32_t>(readMsr(0xC001029Bu));
        const int bmFix = __atomic_load_n(&gBmFix, __ATOMIC_ACQUIRE);
        const uint16_t savedPm1Cnt = pioInw(kPortPm1Cnt);
        if ((bmFix & 1) != 0) {
            if (savedPm1Cnt & 0x0002u)
                pioOutw(kPortPm1Cnt, static_cast<uint16_t>(savedPm1Cnt & ~0x0002u)); // clear BM_RLD
            pioOutw(kPortPm1Sts, 0x0010u); // W1C BM_STS
        }

        for (;;) {
            if (gXnuPm.InterruptPending && gXnuPm.InterruptPending())
                break;
            if (__atomic_load_n(&gWake[0].flag, __ATOMIC_ACQUIRE) != kWakeWaiting)
                break;
            if (loops > 0) {
                const uint16_t pm1Pending = static_cast<uint16_t>(pioInw(kPortPm1Sts) & pioInw(kPortPm1En));
                const uint32_t gpePending = pioInl(kPortGpe0Sts) & pioInl(kPortGpe0En);
                if (pm1Pending != 0u || gpePending != 0u)
                    break;
            }
            if (maxTicks && (readTsc() - t0) >= maxTicks)
                break;
            loops++;
            if (maxTicks) {
                __asm__ volatile("pause");
                continue;
            }
            const int mode = __atomic_load_n(&gCStateMode, __ATOMIC_ACQUIRE);
            if (mode <= 0 || mode == 6) {
                doMonitor(&gWake[0].flag);
                if ((!gXnuPm.InterruptPending || !gXnuPm.InterruptPending()) &&
                    __atomic_load_n(&gWake[0].flag, __ATOMIC_ACQUIRE) == kWakeWaiting) {
                    doMwait((mode == 6) ? 0x20u : 0u, 1u); // C1 or MWAIT hint 0x20
                }
            } else {
                ensurePc6Enabled();
                if ((bmFix & 1) != 0)
                    pioOutw(kPortPm1Sts, 0x0010u); // clear BM_STS right before C3/CC6
                uint32_t savedLvt = 0, savedTmict = 0;
                const bool maskLvt = (mode == 4) || ((bmFix & 2) != 0);
                if (maskLvt) {
                    savedLvt = readLapicReg(0x320u);
                    if (!(savedLvt & 0x10000u))
                        writeLapicReg(0x320u, savedLvt | 0x10000u);
                }
                if ((bmFix & 2) != 0) {
                    savedTmict = readLapicReg(0x380u);
                    if (savedTmict != 0u)
                        writeLapicReg(0x380u, 0u);
                }
                if (mode == 3)
                    __asm__ volatile("wbinvd" ::: "memory");
                const uint16_t port = (mode == 5) ? static_cast<uint16_t>(gCStateBase)
                                    : ((mode == 1) ? static_cast<uint16_t>(gCStateBase + 1u)
                                                   : static_cast<uint16_t>(gCStateBase + 2u));
                (void)pioInb(port);
                (void)pioInb(kPortPmTmr); // ACPI PM_TMR flush (Linux acpi_idle_do_entry)
                if ((bmFix & 2) != 0 && savedTmict != 0u)
                    writeLapicReg(0x380u, savedTmict);
                if (maskLvt && !(savedLvt & 0x10000u))
                    writeLapicReg(0x320u, savedLvt);
            }
        }

        if ((bmFix & 1) != 0 && (savedPm1Cnt & 0x0002u))
            pioOutw(kPortPm1Cnt, savedPm1Cnt);
        gCpuDiag[0].mperfDelta = readMsr(0xE7u) - bspMperf0;
        gCpuDiag[0].aperfDelta = readMsr(0xE8u) - bspAperf0;
        gCpuDiag[0].loops      = loops;
        gRaplPkgDelta = static_cast<uint32_t>(readMsr(0xC001029Bu)) - rapl0;

        if (gFchGpioReg != nullptr) {
            gGpio0Wake = gFchGpioReg[0];
            gWsts0Wake = gFchGpioReg[0x2F8 / 4];
            gWsts1Wake = gFchGpioReg[0x2FC / 4];
            gWakePinCount = 0;
            for (uint32_t i = 0; i < 184u; i++) {
                if (i == 63u) continue;
                const uint32_t v = gFchGpioReg[i];
                if (v != 0xFFFFFFFFu && (v & 0x30000000u)) {
                    if (gWakePinCount < 16u) {
                        gWakePinIdx[gWakePinCount] = static_cast<uint16_t>(i);
                        gWakePinVal[gWakePinCount] = v;
                        gWakePinCount++;
                    }
                }
            }
            if (armedP1) { gFchGpioReg[p1] = savP1 | 0x30000000u; (void)gFchGpioReg[p1]; }
            if (armedP2) { gFchGpioReg[p2] = savP2 | 0x30000000u; (void)gFchGpioReg[p2]; }
            if (armedP1 || armedP2) { gFchGpioReg[63] = gFchGpioReg[63] | (1u << 29); (void)gFchGpioReg[63]; }
        }
        if (unmaskedIrq7)
            ioapicWrite(0x1Eu, savIrq7);
        if (blockRtc)
            pioOutw(kPortPm1Sts, kPm1RtcBit); // clear any RTC_STS latched during sleep; awake PM1_EN keeps RTC_EN=0
        if (gGpeOnly && pioInl(kPortGpe0En) != savedHaltGpe)
            pioOutl(kPortGpe0En, savedHaltGpe);
        __atomic_store_n(&gWake[0].flag, kWakeRunning, __ATOMIC_RELEASE);
        lcpu->state   = LCPU_RUN;
        lcpu->stopped = FALSE;
        traceMarkSync(kTrBspHaltOut);

        const uint64_t dt = readTsc() - t0;
        gLastHaltTsc = dt;
        const int ms = gTscPerMs ? static_cast<int>(dt / gTscPerMs) : 0;
        gSt.bspHalts++;
        gSt.lastHaltMs = ms;
        gSt.lastHaltLoops = static_cast<int>(loops);
        gSt.totalHaltMs += ms;
        return;
    }

    // AP offline halt (cpu_thread_halt -> pmCPUHalt(PM_HALT_NORMAL)).
    // Returning from here jumps directly into _i386_init_slave_fast in _pmCPUHalt.
    if (gQuiesced) {
        traceAux(static_cast<uint8_t>(cpu & 0xFFu));
        traceMark(kTrHaltNon0);
    }
    if (OSIncrementAtomic(&gSt.apHalts) == 0)
        traceMark(kTrApHalt);
    __atomic_store_n(&gWake[cpu].flag, kWakeWaiting, __ATOMIC_RELEASE);
    lcpu->state   = LCPU_HALT;
    lcpu->stopped = TRUE;

    gCpuDiag[cpu].cstateCfg   = readMsr(0xC0010296u);
    gCpuDiag[cpu].pmMisc      = readMsr(0xC0010292u);
    gCpuDiag[cpu].lvtBefore   = readLapicReg(0x320u);
    gCpuDiag[cpu].tmictBefore = readLapicReg(0x380u);
    gCpuDiag[cpu].tmcctBefore = readLapicReg(0x390u);
    const uint64_t apMperf0 = readMsr(0xE7u);
    const uint64_t apAperf0 = readMsr(0xE8u);
    uint32_t apMyLoops = 0;

    for (;;) {
        const uint32_t v = __atomic_load_n(&gWake[cpu].flag, __ATOMIC_ACQUIRE);
        if (v == kWakeGo)
            break;
        if (lcpu->state == LCPU_OFF) {
            for (;;)
                __asm__ volatile("cli; hlt");
        }
        apMyLoops++;
        OSIncrementAtomic(&gSt.apLoops);
        const int mode = __atomic_load_n(&gCStateMode, __ATOMIC_ACQUIRE);
        const int bmFix = __atomic_load_n(&gBmFix, __ATOMIC_ACQUIRE);
        if (mode <= 0 || mode == 6) {
            doMonitor(&gWake[cpu].flag);
            if (__atomic_load_n(&gWake[cpu].flag, __ATOMIC_ACQUIRE) == kWakeWaiting)
                doMwait((mode == 6) ? 0x20u : 0u, 1u);
        } else {
            if (__atomic_load_n(&gWake[cpu].flag, __ATOMIC_ACQUIRE) == kWakeWaiting) {
                ensurePc6Enabled();
                uint32_t savedLvt = 0, savedTmict = 0;
                const bool maskLvt = (mode == 4) || ((bmFix & 2) != 0);
                if (maskLvt) {
                    savedLvt = readLapicReg(0x320u);
                    if (!(savedLvt & 0x10000u))
                        writeLapicReg(0x320u, savedLvt | 0x10000u);
                }
                if ((bmFix & 2) != 0) {
                    savedTmict = readLapicReg(0x380u);
                    if (savedTmict != 0u)
                        writeLapicReg(0x380u, 0u);
                }
                if (mode == 3)
                    __asm__ volatile("wbinvd" ::: "memory");
                const uint16_t port = (mode == 5) ? static_cast<uint16_t>(gCStateBase)
                                    : ((mode == 1) ? static_cast<uint16_t>(gCStateBase + 1u)
                                                   : static_cast<uint16_t>(gCStateBase + 2u));
                (void)pioInb(port);
                (void)pioInb(kPortPmTmr);
                if ((bmFix & 2) != 0 && savedTmict != 0u)
                    writeLapicReg(0x380u, savedTmict);
                if (maskLvt && !(savedLvt & 0x10000u))
                    writeLapicReg(0x320u, savedLvt);
            }
        }
    }

    gCpuDiag[cpu].mperfDelta = readMsr(0xE7u) - apMperf0;
    gCpuDiag[cpu].aperfDelta = readMsr(0xE8u) - apAperf0;
    gCpuDiag[cpu].loops      = apMyLoops;

    __atomic_store_n(&gWake[cpu].flag, kWakeRunning, __ATOMIC_RELEASE);
    lcpu->state   = LCPU_RUN;
    lcpu->stopped = FALSE;
    if (OSIncrementAtomic(&gSt.apWakes) == 0)
        traceMark(kTrApWake);
}

static kern_return_t amdPmExitHalt(x86_lcpu_t *lcpu) {
    if (!lcpu || lcpu->state != LCPU_HALT)
        return KERN_FAILURE;
    const uint32_t cpu = lcpu->cpu_num;
    if (cpu >= kMaxCpus)
        return KERN_FAILURE;

    uint32_t expected = kWakeWaiting;
    if (!__atomic_compare_exchange_n(&gWake[cpu].flag, &expected, kWakeGo,
                                     false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        if (expected != kWakeGo)
            return KERN_FAILURE;
    }

    // IO-read C2/C3 (CC6) does not wake on memory write, and XNU's _cpu_PM_interrupt
    // skips sending IPIs when cpu_running == 0 (offline AP!). Send direct LAPIC PM IPI (0xDE).
    if (__atomic_load_n(&gCStateMode, __ATOMIC_ACQUIRE) >= 1) {
        sendDirectLapicIpi(lcpu->pnum, kLapicPmVec);
    }
    return KERN_SUCCESS;
}

static kern_return_t amdPmExitHaltToOff(x86_lcpu_t *lcpu) {
    if (lcpu)
        lcpu->state = LCPU_OFF;
    return KERN_SUCCESS;
}

// ---------------------------------------------------------------------------
// Sysctls
// ---------------------------------------------------------------------------

static int statSysctl(struct sysctl_oid *, void *arg1, int, struct sysctl_req *req) {
    const char *s = reinterpret_cast<const char *>(arg1);
    return SYSCTL_OUT(req, s, strlen(s) + 1);
}
static int pmcLiveSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int pcieAspmSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int ps3PulseSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int fchSciMapSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int gpioDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int ioapicWakeSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int ecRamSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int ecDumpSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int rsmuStatSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int rsmuSendSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int idleStatSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int xhcDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int xhcPciSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int nhi1DiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int nhi1ProbeSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int ecRegNowSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int cpuDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);
static int aoacDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req);

static IOReturn phxSleepPolicyHandler(void *target, const PhxSleepPolicyVars *vars, PhxSleepPolicyParams *params) {
    (void)target;
    if (!vars || !params)
        return kIOReturnBadArgument;
    bzero(params, sizeof(*params));
    params->version = 2;
    const uint32_t hmode = vars->hibernateMode;
    const bool armed = (__atomic_load_n(&gS4Armed, __ATOMIC_ACQUIRE) != 0);
    const bool honorMode = (__atomic_load_n(&gS4HonorMode, __ATOMIC_ACQUIRE) != 0);
    const bool wantS4 = armed || (honorMode && (hmode == 25u || (hmode & 1u) != 0));
    const uint32_t st = wantS4 ? 4u : 7u; // 4 = kIOPMSleepTypeHibernate (S4), 7 = kIOPMSleepTypeDeepIdle (S0i3)
    params->sleepType = st;
    gSt.policyCalls++;
    gSt.policyLastType = static_cast<int>(st);
    gSt.policyLastMode = static_cast<int>(hmode);
    return kIOReturnSuccess;
}

static int cstateSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    int v = __atomic_load_n(&gCStateMode, __ATOMIC_ACQUIRE);
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr)
        return err;
    if (v < 0 || v > 6)
        return EINVAL;
    __atomic_store_n(&gCStateMode, v, __ATOMIC_RELEASE);
    return 0;
}

SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_cstate, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0, cstateSysctl, "I",
            "Halt C-state: 0=MWAIT C1, 1=IO 0x414 C2, 2=IO 0x415 C3/CC6, 3=WBINVD+0x415, 4=maskLVT+0x415");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_pwrbtn, CTLFLAG_RW | CTLFLAG_LOCKED, &gPwrBtnWake, 0,
           "Ensure PM1_EN.PWRBTN_EN during Deep Idle halt");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_no_rtc_wake, CTLFLAG_RW | CTLFLAG_LOCKED, &gNoRtcWake, 0,
           "Block RTC alarm wakes during BSP Deep Idle halt (0=off, 1=always; 2=no-op without EC MMIO)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_idle_cstate, CTLFLAG_RW | CTLFLAG_LOCKED, &gIdleMode, 0,
           "Runtime MachineIdle C-state: 0=HLT C1 (stock), 1=ACPI C2 0x414, 2=ACPI C3/CC6 0x415, 3=Adaptive C2/CC6");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_idle_c3_min_us, CTLFLAG_RW | CTLFLAG_LOCKED, &gIdleC3MinUs, 0,
           "Adaptive mode 3 threshold (us) to promote from C2 to C3/CC6");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_idle_hold_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &gIdleHoldMs, 0,
           "Post-S0i3 grace hold (ms) keeping MachineIdle in C1 after wake");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_gpe_mask, CTLFLAG_RW | CTLFLAG_LOCKED, &gGpeMask, 0,
           "GPE0_EN wake bitmask to arm during Deep Idle halt (default 0x0200 = H_EC _GPE 0x09)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_gpe_only, CTLFLAG_RW | CTLFLAG_LOCKED, &gGpeOnly, 0,
           "1 restricts GPE0_EN strictly to gpe_mask during BSP halt (prevents XHC USB dongle/BT spurious wakes)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_gpe_clear, CTLFLAG_RW | CTLFLAG_LOCKED, &gGpeClear, 0,
           "1 clears wantGpe bits in GPE0_STS before enabling GPE0_EN in BSP halt");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_gpio_wake, CTLFLAG_RW | CTLFLAG_LOCKED, &gGpioWake, 0,
           "GPIO wake bitmask: 1=arm IntEn|IntMask|WakeS0i3 (preserves firmware polarity), 2=reserved, 4=unmask IOAPIC IRQ7");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_gpio_pin, CTLFLAG_RW | CTLFLAG_LOCKED, &gGpioPin, 0,
           "Primary FCH GPIO pin index to arm during Deep Idle halt (0 = PWRB Edge ActiveHigh)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_gpio_pin2, CTLFLAG_RW | CTLFLAG_LOCKED, &gGpioPin2, 0,
           "Optional secondary FCH GPIO pin index (-1 disabled)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_ec_drain, CTLFLAG_RW | CTLFLAG_LOCKED, &gEcDrain, 0,
           "1 drains pending EC 0x66 SCI_EVT before BSP halt");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_ec_mods, CTLFLAG_RD | CTLFLAG_LOCKED, const_cast<int *>(&gEcMods), 0,
           "Disabled (0) on WUJIE 14 Pro: ECF2 @ 0xFE800400 is unmapped to prevent blind writes");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_oshint, CTLFLAG_RW | CTLFLAG_LOCKED, &gOsHint, 0,
           "Send AMD Phoenix PMC OS_HINT=1/0 across Deep Idle (Stage 3/4)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_hpetfix, CTLFLAG_RW | CTLFLAG_LOCKED, &gHpetFix, 0,
           "Clear stopped HPET standing comparator matches before Deep Idle (Stage 3/4)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_d3hot, CTLFLAG_RW | CTLFLAG_LOCKED, &gD3Hot, 0,
           "D3hot mask: 0x1=driverless(HDAU/14ec) 0x2=GP18/19 0x4=GPP1 0x8=PSP 0x10=VGA(NSR) 0x20=GP17 0x40=MT7921K+GPP6 0x80=VGA(force) 0x100=any-D0-ep 0x200=NHI0/1 0x400=IPU 0x800=GP12");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_xhc1_fix, CTLFLAG_RW | CTLFLAG_LOCKED, &gXhc1Fix, 0,
           "XHC1 (USB3_1 1022:15ba) S0i3 fix: bit0=clear PME_EN/STS, bit1=U3 suspend, bit2=PP=0, bit3=onSleep D0+HCRST+D3hot");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_nhi1_fix, CTLFLAG_RW | CTLFLAG_LOCKED, &gNhi1Fix, 0,
           "NHI1 (USB4_1 1022:1669) S0i3 fix: bit0=D3hot in setPowerState(0), bit1=USB4 ROUTER_CS_5.SLP=1, bit2=explicit NHI1._PS3");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_lps0, CTLFLAG_RD | CTLFLAG_LOCKED, const_cast<int *>(&gLps0), 0,
           "Disabled (0) on WUJIE 14 Pro: H_EC has no ECS3 Modern Standby method");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_pc6_en, CTLFLAG_RW | CTLFLAG_LOCKED, &gPc6En, 0,
           "Ensure AMD MSR 0xC0010292 bit 32 (PC6En) is set before CC6 halt");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_bm_fix, CTLFLAG_RW | CTLFLAG_LOCKED, &gBmFix, 0,
           "C3/CC6 entry fix: bit0=clear PM1_CNT.BM_RLD+BM_STS, bit1=mask LAPIC LVT+TMICT=0 on all CPUs");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_acpi_ps3, CTLFLAG_RW | CTLFLAG_LOCKED, &gAcpiPs3, 0,
           "ACPI _PS3/_PS0 mask: 0x1=AZAL 0x2=I2CD 0x4=HDAU 0x8=XHC0 0x10=XHC1 0x20=XHC3 0x40=XHC4 0x80=NVME 0x100=XHC2 0x200=NHI0 0x400=NHI1 0x800=ACP");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_aspm_l12, CTLFLAG_RW | CTLFLAG_LOCKED, &gAspmL12, 0,
           "Enable PCIe ASPM L1 + L1.1/L1.2 on L1SS-capable links across sleep (0=off, 1=sleep)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_test_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &gTestMs, 0,
           "Dry-run self-wake timeout in ms (>0 exits BSP halt automatically via TSC)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_trace_cmos, CTLFLAG_RW | CTLFLAG_LOCKED, &gTraceCmos, 0,
           "CMOS byte index (0x38..0xFF, 0=off) for single-CPU IF=0 quiesce/halt/active milestone trace");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_trace_awake, CTLFLAG_RW | CTLFLAG_LOCKED, &gTraceAwake, 0,
           "0=no awake multi-core CMOS 0x70/0x71 writes (AppleRTC race-free default), 1=enable awake black-box trace");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_rsmu_auto, CTLFLAG_RD | CTLFLAG_LOCKED, const_cast<int *>(&gRsmuAuto), 0,
           "Disabled (0) on WUJIE 14 Pro: upstream ITS0/P3TA battery table overrides are blocked");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_s4_armed, CTLFLAG_RW | CTLFLAG_LOCKED, &gS4Armed, 0,
           "1=select S4 Hibernate (sleepType=4) on next sleep (auto-cleared on wake)");
SYSCTL_INT(_debug, OID_AUTO, phxs0ix_s4_honor_mode, CTLFLAG_RW | CTLFLAG_LOCKED, &gS4HonorMode, 0,
           "1=hibernatemode==25 (or odd mode) also selects S4 Hibernate (sleepType=4)");

#define S0IX_RO(name, field, desc) \
    SYSCTL_INT(_debug, OID_AUTO, name, CTLFLAG_RD | CTLFLAG_LOCKED, (int *)&gSt.field, 0, desc)

S0IX_RO(phxs0ix_ready,            ready,            "1 if pmKextRegister succeeded");
S0IX_RO(phxs0ix_prev_trace,       prevTrace,        "CMOS trace byte read at boot");
S0IX_RO(phxs0ix_prev_aux,         prevAux,          "CMOS aux byte (idx-1) read at boot");
S0IX_RO(phxs0ix_prev_s0i3,        prevS0i3,         "CMOS S0i3 outcome flags (idx-2) read at boot (bit0=s0i3,bit3=vdd0,bit7=valid)");
S0IX_RO(phxs0ix_prev_imlo,        prevImLo,         "CMOS idlemask_q low byte (idx-3) read at boot");
S0IX_RO(phxs0ix_prev_bringup,     prevBringup,      "CMOS PhxBringup wake byte (0x7B) read at boot");
S0IX_RO(phxs0ix_prev_pmrd,        prevPmrd,         "CMOS PMRD sleep/wake phase bitmask (0x75) read at boot");
S0IX_RO(phxs0ix_prev_pmcap,       prevPmCap,        "CMOS PMRD last capability change byte (0x74) read at boot");
S0IX_RO(phxs0ix_ec_ready,         ecReady,          "0 on WUJIE 14 Pro (H_EC has no ECS3 method)");
S0IX_RO(phxs0ix_ec_rc,            ecRc,             "Last EC0.ECS3(5/6) status (unused on WUJIE 14 Pro)");
S0IX_RO(phxs0ix_acpi_found,       acpiFound,        "Bitmask of discovered ACPI _PS3 devices");
S0IX_RO(phxs0ix_boot_cpu_num,     bootCpuNum,       "GetLCPU(0)->cpu_num at boot");
S0IX_RO(phxs0ix_x2apic,           isX2Apic,         "1 if CPU is in x2APIC mode");
S0IX_RO(phxs0ix_cbase,            cStateBase,       "AMD CStateBaseAddr MSR 0xC0010073");
S0IX_RO(phxs0ix_cstate_cfg,       cStateCfg,        "AMD CStateCfg MSR 0xC0010296 (low 32 bits)");
S0IX_RO(phxs0ix_msr_pm_misc_lo,   msrPmMiscLo,      "AMD PwrMgmtMisc MSR 0xC0010292 low 32 bits");
S0IX_RO(phxs0ix_msr_pm_misc_hi,   msrPmMiscHi,      "AMD PwrMgmtMisc MSR 0xC0010292 high 32 bits (bit0=PC6En)");
S0IX_RO(phxs0ix_msr_hwcr,         msrHwcrLo,        "AMD HWCR MSR 0xC0010015 low 32 bits");
S0IX_RO(phxs0ix_msr_hwcr_hi,      msrHwcrHi,        "AMD HWCR MSR 0xC0010015 high 32 bits");
S0IX_RO(phxs0ix_lapic_lvt_q,      lapicLvtQ,        "LAPIC LVT Timer (0x320) at quiesce (bit16=masked)");
S0IX_RO(phxs0ix_vga_pmcsr,        vgaPmcsr,         "Radeon 780M VGA (1002:15bf) PMCSR at boot (bit3=No_Soft_Reset)");
S0IX_RO(phxs0ix_bus4_fn1,         bus4Fn1Id,        "IPU/NPU (1022:1502) VID:DID behind GP18");
S0IX_RO(phxs0ix_sleeps,           sleepCount,       "Deep Idle sleep cycles");
S0IX_RO(phxs0ix_last_sleep_type,  lastSleepType,    "Last IOPMSystemSleepType");
S0IX_RO(phxs0ix_bsp_halts,        bspHalts,         "BSP Deep Idle halt count");
S0IX_RO(phxs0ix_ap_halts,         apHalts,          "AP halt count");
S0IX_RO(phxs0ix_ap_wakes,         apWakes,          "AP fast-wake count");
S0IX_RO(phxs0ix_ap_loops,         apLoops,          "Total AP halt loop iterations during last sleep");
S0IX_RO(phxs0ix_last_ms,          lastHaltMs,       "Last BSP halt duration (ms)");
S0IX_RO(phxs0ix_last_loops,       lastHaltLoops,    "Last BSP halt loop iterations");
S0IX_RO(phxs0ix_total_ms,         totalHaltMs,      "Total BSP halt duration (ms)");
S0IX_RO(phxs0ix_pm1_en_before,    pm1EnBefore,      "PM1_EN at quiesce");
S0IX_RO(phxs0ix_pm1_sts_wake,     pm1StsWake,       "PM1_STS right after halt");
S0IX_RO(phxs0ix_gpe0_en_boot,     gpe0EnBoot,       "GPE0_EN (32-bit) at boot while awake");
S0IX_RO(phxs0ix_gpe0_en_before,   gpe0EnBefore,     "GPE0_EN (32-bit) at quiesce");
S0IX_RO(phxs0ix_gpe0_sts_wake,    gpe0StsWake,      "GPE0_STS (32-bit) right after halt");
S0IX_RO(phxs0ix_pmc_ready,        pmcReady,         "1 if AMD Phoenix PMC MMIO mapped");
S0IX_RO(phxs0ix_pmc_smu_ver,      pmcSmuVer,        "AMD PMC SMU version (packed)");
S0IX_RO(phxs0ix_pmc_idlemask_boot,pmcIdleMaskBoot,  "PMC scratch 0xD14 idlemask at boot");
S0IX_RO(phxs0ix_pmc_idlemask_slp, pmcIdleMaskSleep, "PMC scratch 0xD14 idlemask at sleep");
S0IX_RO(phxs0ix_pmc_idlemask_q,   pmcIdleMaskQuiesce,"PMC scratch 0xD14 idlemask at quiesce");
S0IX_RO(phxs0ix_pmc_idlemask_act, pmcIdleMaskActive,"PMC scratch 0xD14 idlemask at active (first wake)");
S0IX_RO(phxs0ix_pmc_scr1_boot,    pmcScr1Boot,      "MP1_EXT_SCRATCH1 (0xD04) at boot");
S0IX_RO(phxs0ix_pmc_scr1_slp,     pmcScr1Sleep,     "MP1_EXT_SCRATCH1 (0xD04) at sleep");
S0IX_RO(phxs0ix_pmc_scr1_q,       pmcScr1Quiesce,   "MP1_EXT_SCRATCH1 (0xD04) at quiesce");
S0IX_RO(phxs0ix_pmc_scr1_act,     pmcScr1Active,    "MP1_EXT_SCRATCH1 (0xD04) at active");
S0IX_RO(phxs0ix_pmc_scr4_boot,    pmcScr4Boot,      "MP1_EXT_SCRATCH4 (0xD10) at boot");
S0IX_RO(phxs0ix_pmc_scr4_q,       pmcScr4Quiesce,   "MP1_EXT_SCRATCH4 (0xD10) at quiesce");
S0IX_RO(phxs0ix_pmc_scr4_act,     pmcScr4Active,    "MP1_EXT_SCRATCH4 (0xD10) at active");
S0IX_RO(phxs0ix_pmc_active_ips,   pmcActiveIps,     "SMU_MSG_GET_SUP_CONSTRAINTS bitmask");
S0IX_RO(phxs0ix_pmc_oshint_err,   pmcOsHintErr,     "Last PMC OS_HINT status (0=ok)");
S0IX_RO(phxs0ix_s0i3_status,      s0i3Status,       "smu_metrics.s0i3_last_entry_status");
S0IX_RO(phxs0ix_s0i3_hints,       s0i3HintCount,    "smu_metrics.hint_count");
S0IX_RO(phxs0ix_s0i3_last_us,     s0i3LastUs,       "smu_metrics.timein_s0i3_lastcapture (us)");
S0IX_RO(phxs0ix_s0i3_last_ms,     s0i3LastMs,       "smu_metrics.timein_s0i3_lastcapture (ms, no 35.8-min wrap)");
S0IX_RO(phxs0ix_s0i3_total_us,    s0i3TotalUs,      "smu_metrics.timein_s0i3_totaltime (us)");
S0IX_RO(phxs0ix_fch_s0i3_us,      fchS0i3Us,        "FCH 0xFED81100 S0i3 residency (us)");
S0IX_RO(phxs0ix_swdrips_last_us,  swDripsLastUs,    "smu_metrics.timein_swdrips_lastcapture (us)");
S0IX_RO(phxs0ix_hpet_fixes,       hpetFixCount,     "HPET standing comparators cleared");
S0IX_RO(phxs0ix_d3hot_count,      d3HotCount,       "PCIe devices placed in D3hot");
S0IX_RO(phxs0ix_vga_restored,     vgaRestored,      "Count of S0i3 wakes where 3:0.0/0:8.1 PCI config was reset and restored");
S0IX_RO(phxs0ix_rtc_blocked,      rtcBlocked,       "Count of BSP Deep Idle halts with RTC wake blocked");
S0IX_RO(phxs0ix_policy_installed, policyInstalled,  "1 if PhxS0ix installed IOPMInstallSystemSleepPolicyHandler (-1 if another was first)");
S0IX_RO(phxs0ix_policy_calls,     policyCalls,      "Number of system sleep policy evaluations");
S0IX_RO(phxs0ix_policy_last_type, policyLastType,   "Last sleepType returned by PhxS0ix policy (7=S0i3, 4=S4)");
S0IX_RO(phxs0ix_policy_last_mode, policyLastMode,   "Last hibernateMode observed by PhxS0ix policy");
S0IX_RO(phxs0ix_s4_sleeps,        s4Sleeps,         "Count of S4/Hibernate sleeps observed in setPowerState(0)");
S0IX_RO(phxs0ix_s4_key_writes,    s4KeyWrites,      "Count of IOHibernateRTCVariables writes to NVRAM /options");
S0IX_RO(phxs0ix_ec_reg_cnt,       ecRegCount,       "Count of PNP0C09._REG(3, 1) post-S4 EC re-registrations");
S0IX_RO(phxs0ix_ec_reg_last,      ecRegLast,        "Last IOReturn from PNP0C09._REG(3, 1)");

SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_stat, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            gLastSummary, 0, statSysctl, "A", "Last sleep/wake summary");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_blockers, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            gLastBlockers, 0, statSysctl, "A", "Last S0i3 per-IP blocker times");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_pci_d0, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            gLastPciD0, 0, statSysctl, "A", "PCI devices in D0 at onSleep()");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_raw_metrics, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            gLastRawMetrics, 0, statSysctl, "A", "Raw smu_metrics header and all non-zero [0..31]");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_raw_hex, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            gLastRawHex, 0, statSysctl, "A", "Raw smu_metrics hex dump (header + non-zero 64-bit slots)");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_cpu_diag, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, cpuDiagSysctl, "A", "Per-CPU C3/CC6 MPERF/APERF/RAPL/PM1_CNT/LAPIC diagnostics");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_aoac_diag, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, aoacDiagSysctl, "A", "Read-only FCH AOAC (0xFED81E40..0x7E) live & quiesce device states");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_pmc_live, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, pmcLiveSysctl, "A", "Live MP1_EXT_SCRATCH5/1/4 readout");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_pcie_aspm, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, pcieAspmSysctl, "A", "Live PCIe ASPM L1/L1SS/LTR state on L1SS-capable links");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_acpi_rc, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            gLastAcpiRc, 0, statSysctl, "A", "Last ACPI _PS3/_PS0 pulse or sleep evaluation result");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_ps3_pulse, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            nullptr, 0, ps3PulseSysctl, "I", "Write 12-bit dev mask to live-pulse ACPI _PS3 (+0x10000=hold, +0x20000=_PS0 only, +0x40000=ASPM L1.2 on, +0x80000=ASPM restore)");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_fch_scimap, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, fchSciMapSysctl, "A", "Live FCH::SMI::SciMap[0..63] and FCH::PM[0x60..0x7F] readout");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_gpio_diag, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, gpioDiagSysctl, "A", "Live AMDI0030 FCH GPIO 0xFED81500 and post-wake pin status snapshot");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_ioapic_wake, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, ioapicWakeSysctl, "A", "Live IOAPIC IRQ7/9, PM1/GPE0, and EC 0x66 wake diagnostics");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_ec_ram, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, ecRamSysctl, "A", "Disabled on WUJIE 14 Pro (ECF2 MMIO intentionally unmapped)");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_ec_dump, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, ecDumpSysctl, "A", "Disabled on WUJIE 14 Pro (ECF2 MMIO intentionally unmapped)");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_rsmu_stat, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, rsmuStatSysctl, "A", "AMD Phoenix MP1 RSMU (0x03B10528) boot/live readout via PCI 0:0:0 SMN");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_rsmu_send, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED,
            nullptr, 0, rsmuSendSysctl, "A", "Read-only SMN peek ('smn <addr>') or msg 0x01/0x02 query; power-table writes blocked on WUJIE 14 Pro");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_idle_stat, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, idleStatSysctl, "A", "Runtime MachineIdle C1/C2/C3 entry counters");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_xhc_diag, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, xhcDiagSysctl, "A", "Live + pre-sleep/sleep XHC0/1/3/4 & NHI1 diagnostics");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_xhc_pci, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, xhcPciSysctl, "A", "Live PCI config diff (0x00..0x2FC) across XHC0/1/3/4");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_nhi1_diag, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, nhi1DiagSysctl, "A", "Live + last USB4 NHI1 (1022:1669) BAR0/router diagnostics");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_nhi1_probe, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            nullptr, 0, nhi1ProbeSysctl, "I", "Live NHI1 USB4 probe: 1=RO CS0..6, 2=SLP, 3=SLP+D3+PS3, 4=restore D0+PS0 (+0x10=RST), 5=D3+PS3 only");
SYSCTL_PROC(_debug, OID_AUTO, phxs0ix_ec_reg_now, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            nullptr, 0, ecRegNowSysctl, "I", "Write non-zero to evaluate PNP0C09._REG(3, 1) immediately");

static struct sysctl_oid *const kOids[] = {
    &sysctl__debug_phxs0ix_cstate, &sysctl__debug_phxs0ix_pwrbtn, &sysctl__debug_phxs0ix_no_rtc_wake,
    &sysctl__debug_phxs0ix_idle_cstate, &sysctl__debug_phxs0ix_idle_c3_min_us, &sysctl__debug_phxs0ix_idle_hold_ms, &sysctl__debug_phxs0ix_gpe_mask,
    &sysctl__debug_phxs0ix_gpe_only, &sysctl__debug_phxs0ix_gpe_clear,
    &sysctl__debug_phxs0ix_gpio_wake, &sysctl__debug_phxs0ix_gpio_pin, &sysctl__debug_phxs0ix_gpio_pin2,
    &sysctl__debug_phxs0ix_ec_drain, &sysctl__debug_phxs0ix_ec_mods,
    &sysctl__debug_phxs0ix_oshint, &sysctl__debug_phxs0ix_hpetfix, &sysctl__debug_phxs0ix_d3hot, &sysctl__debug_phxs0ix_xhc1_fix, &sysctl__debug_phxs0ix_nhi1_fix,
    &sysctl__debug_phxs0ix_lps0, &sysctl__debug_phxs0ix_pc6_en, &sysctl__debug_phxs0ix_bm_fix,
    &sysctl__debug_phxs0ix_acpi_ps3, &sysctl__debug_phxs0ix_aspm_l12,
    &sysctl__debug_phxs0ix_test_ms, &sysctl__debug_phxs0ix_trace_cmos, &sysctl__debug_phxs0ix_trace_awake, &sysctl__debug_phxs0ix_rsmu_auto,
    &sysctl__debug_phxs0ix_s4_armed, &sysctl__debug_phxs0ix_s4_honor_mode,
    &sysctl__debug_phxs0ix_ready, &sysctl__debug_phxs0ix_prev_trace, &sysctl__debug_phxs0ix_prev_aux,
    &sysctl__debug_phxs0ix_prev_s0i3, &sysctl__debug_phxs0ix_prev_imlo, &sysctl__debug_phxs0ix_prev_bringup,
    &sysctl__debug_phxs0ix_prev_pmrd, &sysctl__debug_phxs0ix_prev_pmcap,
    &sysctl__debug_phxs0ix_ec_ready, &sysctl__debug_phxs0ix_ec_rc, &sysctl__debug_phxs0ix_acpi_found,
    &sysctl__debug_phxs0ix_boot_cpu_num, &sysctl__debug_phxs0ix_x2apic, &sysctl__debug_phxs0ix_cbase,
    &sysctl__debug_phxs0ix_cstate_cfg, &sysctl__debug_phxs0ix_msr_pm_misc_lo, &sysctl__debug_phxs0ix_msr_pm_misc_hi,
    &sysctl__debug_phxs0ix_msr_hwcr, &sysctl__debug_phxs0ix_msr_hwcr_hi, &sysctl__debug_phxs0ix_lapic_lvt_q,
    &sysctl__debug_phxs0ix_vga_pmcsr, &sysctl__debug_phxs0ix_bus4_fn1,
    &sysctl__debug_phxs0ix_sleeps, &sysctl__debug_phxs0ix_last_sleep_type,
    &sysctl__debug_phxs0ix_bsp_halts, &sysctl__debug_phxs0ix_ap_halts, &sysctl__debug_phxs0ix_ap_wakes,
    &sysctl__debug_phxs0ix_ap_loops,
    &sysctl__debug_phxs0ix_last_ms, &sysctl__debug_phxs0ix_last_loops, &sysctl__debug_phxs0ix_total_ms,
    &sysctl__debug_phxs0ix_pm1_en_before, &sysctl__debug_phxs0ix_pm1_sts_wake,
    &sysctl__debug_phxs0ix_gpe0_en_boot, &sysctl__debug_phxs0ix_gpe0_en_before, &sysctl__debug_phxs0ix_gpe0_sts_wake,
    &sysctl__debug_phxs0ix_pmc_ready, &sysctl__debug_phxs0ix_pmc_smu_ver,
    &sysctl__debug_phxs0ix_pmc_idlemask_boot, &sysctl__debug_phxs0ix_pmc_idlemask_slp,
    &sysctl__debug_phxs0ix_pmc_idlemask_q, &sysctl__debug_phxs0ix_pmc_idlemask_act,
    &sysctl__debug_phxs0ix_pmc_scr1_boot, &sysctl__debug_phxs0ix_pmc_scr1_slp,
    &sysctl__debug_phxs0ix_pmc_scr1_q, &sysctl__debug_phxs0ix_pmc_scr1_act,
    &sysctl__debug_phxs0ix_pmc_scr4_boot, &sysctl__debug_phxs0ix_pmc_scr4_q, &sysctl__debug_phxs0ix_pmc_scr4_act,
    &sysctl__debug_phxs0ix_pmc_active_ips, &sysctl__debug_phxs0ix_pmc_oshint_err,
    &sysctl__debug_phxs0ix_s0i3_status, &sysctl__debug_phxs0ix_s0i3_hints,
    &sysctl__debug_phxs0ix_s0i3_last_us, &sysctl__debug_phxs0ix_s0i3_last_ms, &sysctl__debug_phxs0ix_s0i3_total_us, &sysctl__debug_phxs0ix_fch_s0i3_us,
    &sysctl__debug_phxs0ix_swdrips_last_us, &sysctl__debug_phxs0ix_hpet_fixes, &sysctl__debug_phxs0ix_d3hot_count,
    &sysctl__debug_phxs0ix_vga_restored, &sysctl__debug_phxs0ix_rtc_blocked,
    &sysctl__debug_phxs0ix_policy_installed, &sysctl__debug_phxs0ix_policy_calls,
    &sysctl__debug_phxs0ix_policy_last_type, &sysctl__debug_phxs0ix_policy_last_mode,
    &sysctl__debug_phxs0ix_s4_sleeps, &sysctl__debug_phxs0ix_s4_key_writes,
    &sysctl__debug_phxs0ix_ec_reg_cnt, &sysctl__debug_phxs0ix_ec_reg_last,
    &sysctl__debug_phxs0ix_stat, &sysctl__debug_phxs0ix_blockers, &sysctl__debug_phxs0ix_pci_d0,
    &sysctl__debug_phxs0ix_raw_metrics, &sysctl__debug_phxs0ix_raw_hex,
    &sysctl__debug_phxs0ix_cpu_diag, &sysctl__debug_phxs0ix_aoac_diag,
    &sysctl__debug_phxs0ix_pmc_live, &sysctl__debug_phxs0ix_pcie_aspm,
    &sysctl__debug_phxs0ix_acpi_rc, &sysctl__debug_phxs0ix_ps3_pulse,
    &sysctl__debug_phxs0ix_fch_scimap, &sysctl__debug_phxs0ix_gpio_diag, &sysctl__debug_phxs0ix_ioapic_wake,
    &sysctl__debug_phxs0ix_ec_ram, &sysctl__debug_phxs0ix_ec_dump,
    &sysctl__debug_phxs0ix_rsmu_stat, &sysctl__debug_phxs0ix_rsmu_send,
    &sysctl__debug_phxs0ix_idle_stat, &sysctl__debug_phxs0ix_xhc_diag,
    &sysctl__debug_phxs0ix_xhc_pci, &sysctl__debug_phxs0ix_nhi1_diag,
    &sysctl__debug_phxs0ix_nhi1_probe, &sysctl__debug_phxs0ix_ec_reg_now,
};

} // namespace

// ---------------------------------------------------------------------------
// IOService driver
// ---------------------------------------------------------------------------

class PhxS0ix : public IOService {
    OSDeclareDefaultStructors(PhxS0ix)

public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    IOReturn setPowerState(unsigned long ordinal, IOService *whichDevice) override;
    IOReturn callPlatformFunction(const OSSymbol *functionName, bool waitForFunction,
                                  void *param1, void *param2, void *param3, void *param4) override;
    void formatPcieAspm(char *out, size_t cap);
    void formatXhcDiag(char *out, size_t cap);
    void formatXhcPciDiff(char *out, size_t cap);
    void formatNhi1Diag(char *out, size_t cap);
    void runNhi1Probe(int mode);
    void nhi1Usb4PmSleepHook();
    void nhi1Usb4PmWakeHook();
    void runPs3Pulse(uint32_t mask);
    void runEcReg();
    void formatRsmuStat(char *out, size_t cap);
    int  rsmuSend(uint32_t msg, uint32_t arg0, uint32_t arg1, uint32_t *outResp, uint32_t *outArg0);
    int  applyRsmuProfile(int mode); // disabled on WUJIE 14 Pro (returns -10)
    uint32_t smnPeek(uint32_t addr);

private:
    thread_call_t lateCall{nullptr};
    thread_call_t wakeProbe100ms{nullptr};
    thread_call_t idleHoldCall{nullptr};
    thread_call_t ecRegCall{nullptr};
    IONotifier *pmInterest{nullptr};
    uint32_t wakeHbGen{0};
    bool sysctlsRegistered{false};
    bool pmJoined{false};
    bool sawDeepIdleSleep{false};
    bool sawS4Sleep{false};
    uint32_t acpiPs3Entered{0};
    static constexpr uint32_t kNumAcpiDevs = 12;
    static constexpr uint32_t kAcpiDevMask = (1u << kNumAcpiDevs) - 1u;
    IOACPIPlatformDevice *acpiDevs[kNumAcpiDevs]{}; // 0=AZAL 1=I2CD 2=HDAU 3=XHC0 4=XHC1 5=XHC3 6=XHC4 7=NVME 8=XHC2 9=NHI0 10=NHI1 11=ACP

    // Quiesce/Active temporary state (IF=0)
    bool pwrBtnArmed{false};
    uint32_t gpeAddedMask{0};
    bool inDeepIdle{false};
    bool osHintSent{false};
    bool aspmActive{false};
    volatile uint32_t pulseBusy{0};

    // AMD Phoenix PMC MMIO, FCH SSC (0xFED81100), & SMU metrics DRAM mapping
    IOPCIDevice *rootPciDev{nullptr};
    IOMemoryMap *pmcMap{nullptr};
    volatile uint32_t *pmcReg{nullptr};
    IOMemoryMap *fchMap{nullptr};
    volatile uint32_t *fchReg{nullptr};
    IOMemoryMap *metricsMap{nullptr};
    volatile const uint8_t *metricsVirt{nullptr};
    IOLock *pmcLock{nullptr};

    // HPET MMIO mapping (0xFED00000) & xAPIC MMIO fallback
    IOMemoryMap *hpetMap{nullptr};
    volatile uint32_t *hpetReg{nullptr};
    IOMemoryMap *lapicMap{nullptr};
    IOMemoryMap *fchSmiMap{nullptr};
    IOMemoryMap *fchGpioMap{nullptr};
    IOMemoryMap *fchAoacMap{nullptr};
    IOMemoryMap *ioapicMap{nullptr};

    // Cached PCIe endpoints & bridges for D0 diagnostics, ASPM/L1SS, & opt-in graduated D3hot
    struct PciSlot {
        IOPCIDevice *dev;
        uint8_t bus, devNum, fn, pmCap;
        uint8_t pcieCap, msiCap, msixCap;
        uint16_t l1ssCap, ltrCap;
        uint16_t vid, did;
        uint32_t d3Bit;     // bitmask in debug.phxs0ix_d3hot (0 = never touch)
        bool isBridge;
        bool requireNsr;    // require PMCSR.No_Soft_Reset (bit 3) before D3hot (unless 0x80)
        bool d3Set;
        bool aspmSaved;
        bool vgaSnapSaved;
        uint16_t savedCmd;
        uint32_t savedHdr[16];
        uint16_t savedDevCtl, savedLnkCtl, savedDevCtl2;
        uint32_t savedMsi[6];
        uint16_t savedMsixCtrl;
        uint16_t aspmOrigLnkCtl;
        uint32_t aspmOrigL1ssCtl1;
    };
    static constexpr uint32_t kMaxPci = 48;
    PciSlot pciList[kMaxPci]{};
    uint32_t pciCount{0};

    // XHC0/1/3/4 (15b9/15ba/15c0/15c1) & NHI1 (1669) MMIO/PMCSR diagnostics & opt-in USB3_1 S0i3 fix
    struct XhcSlot {
        IOPCIDevice *dev;
        IOMemoryMap *barMap;
        volatile uint8_t *mmio;
        uint8_t pmCap;
        uint8_t capLen;
        uint8_t maxPorts;
        uint32_t savedBar0;
        uint32_t savedBar1;
        uint16_t savedPmcsr;
        uint16_t savedCmd;
        bool pmcsrModified;
        bool ppCleared;
    };
    static constexpr uint32_t kNumXhc = 4;
    XhcSlot xhc[kNumXhc]{}; // 0=XHC0(15b9), 1=XHC1(15ba), 2=XHC3(15c0), 3=XHC4(15c1)
    IOPCIDevice *nhi1Dev{nullptr};
    IOMemoryMap *nhi1Map{nullptr};
    volatile uint8_t  *nhi1Bar{nullptr}; // BAR0 0x00000..0x3FFFF (full 256KB USB4 NHI BAR0)
    volatile uint32_t *nhi1Reg{nullptr}; // BAR0 + 0x39000 (USB4 FW/misc regs)
    IOBufferMemoryDescriptor *nhi1DmaDesc{nullptr};
    uint8_t *nhi1DmaVirt{nullptr};
    uint64_t nhi1DmaPhys{0};
    uint32_t nhi1SavedBar0{0};
    uint32_t nhi1SavedBar1{0};
    uint16_t nhi1SavedCmd{0};
    uint16_t nhi1SavedPmcsr{0};
    uint8_t nhi1PmCap{0};
    bool nhi1Suspended{false};
    uint16_t nhi1TxHead{0};
    uint16_t nhi1RxHead{0};
    uint16_t nhi1RxTail{0};
    uint8_t  nhi1Seq{0};

    bool nhi1EnsureDma();
    bool nhi1RingOpen();
    void nhi1RingClose();
    bool nhi1CfgXfer(uint8_t eofType, uint16_t dwOff, uint32_t writeVal, uint32_t *readOut, uint32_t *dbgOut);
    bool nhi1Usb4Sleep(char *out, size_t cap);
    void nhi1PrepareSleep();
    void nhi1RestoreWake();

    static void lateInit(thread_call_param_t self, thread_call_param_t);
    static void onWakeProbeTimer(thread_call_param_t self, thread_call_param_t tag);
    static void onIdleHoldExpire(thread_call_param_t self, thread_call_param_t);
    static void onEcRegTimer(thread_call_param_t self, thread_call_param_t);
    static IOReturn onPmInterest(void *target, void *refCon, UInt32 messageType,
                                 IOService *provider, void *messageArgument, vm_size_t argSize);
    void persistHibernateKey();
    void armWakeProbes();
    bool ensureRootPci();
    void probeApicAndCState();
    void probeAcpiEc();
    void probeAcpiPowerDevs();
    void evalAcpiPs3(uint32_t mask, bool toPs3);
    void probePci();
    void xhcPreSleep();
    void xhcPostWake();
    void xhcSleep();
    void xhcWake();
    void vgaSavePci();
    void vgaRestorePciIfReset();
    void aspmSleep();
    void aspmWake();
    void pciSleep();
    void pciWake();
    void probePmc();
    void probeHpet();
    void hpetClearMatches();
    int pmcSendCmd(uint32_t arg, uint32_t *dataOut, uint8_t msg, bool wantData);
    bool pmcSetupMetrics();
    void pmcReadMetrics();
    void onSleep();
    void onWake();
    void onQuiesce();
    void onActive();
};

OSDefineMetaClassAndStructors(PhxS0ix, IOService)

bool PhxS0ix::start(IOService *provider) {
    if (!IOService::start(provider))
        return false;

    uint32_t off = 0;
    if (PE_parse_boot_argn("-phxs0ixoff", &off, sizeof(off))) {
        IOLog("PhxS0ix: disabled by -phxs0ixoff\n");
        return false;
    }
    uint32_t noIdle = 0;
    if (PE_parse_boot_argn("-phxs0ix_no_idle", &noIdle, sizeof(noIdle))) {
        gNoIdle = 1;
        IOLog("PhxS0ix: runtime MachineIdle callback disabled by -phxs0ix_no_idle\n");
    }

    // Optional CMOS trace byte (default: read-only check of 0x74..0x7F; write only when gTraceCmos != 0)
    uint32_t traceArg = 0;
    if (PE_parse_boot_argn("phxs0ixtrace", &traceArg, sizeof(traceArg)) && traceArg >= 0x3Bu && traceArg <= 0xFFu) {
        gTraceCmos = static_cast<int>(traceArg);
        gSt.prevTrace = static_cast<int>(cmosRead(static_cast<uint8_t>(traceArg)));
        gSt.prevAux   = static_cast<int>(cmosRead(static_cast<uint8_t>(traceArg - 1)));
        gSt.prevS0i3  = static_cast<int>(cmosRead(static_cast<uint8_t>(traceArg - 2)));
        gSt.prevImLo    = static_cast<int>(cmosRead(static_cast<uint8_t>(traceArg - 3)));
        gSt.prevBringup = static_cast<int>(cmosRead(0x7Bu));
        gSt.prevPmrd    = static_cast<int>(cmosRead(0x75u));
        gSt.prevPmCap   = static_cast<int>(cmosRead(0x74u));
        traceMarkSync(kTrBoot);
    } else {
        gSt.prevTrace   = static_cast<int>(cmosRead(0x7Fu));
        gSt.prevAux     = static_cast<int>(cmosRead(0x7Eu));
        gSt.prevS0i3    = static_cast<int>(cmosRead(0x7Du));
        gSt.prevImLo    = static_cast<int>(cmosRead(0x7Cu));
        gSt.prevBringup = static_cast<int>(cmosRead(0x7Bu));
        gSt.prevPmrd    = static_cast<int>(cmosRead(0x75u));
        gSt.prevPmCap   = static_cast<int>(cmosRead(0x74u));
    }

    bzero(gWake, sizeof(gWake));
    for (uint32_t i = 0; i < kMaxCpus; i++)
        gWake[i].flag = kWakeRunning;

    pmcLock = IOLockAlloc();

    // Populate halt/wake/IPI callbacks plus runtime MachineIdle (defaults to stock
    // sti; hlt; cli C1 unless debug.phxs0ix_idle_cstate > 0; -phxs0ix_no_idle leaves
    // MachineIdle = nullptr for v18.1 parity); leave P-state slots NULL so PhxCPPC stays untouched.
    bzero(&gPmDispatch, sizeof(gPmDispatch));
    bzero(&gXnuPm, sizeof(gXnuPm));
    if (!gNoIdle)
        gPmDispatch.MachineIdle = amdPmMachineIdle;
    gPmDispatch.pmCPUHalt     = amdPmCPUHalt;
    gPmDispatch.exitHalt      = amdPmExitHalt;
    gPmDispatch.exitHaltToOff = amdPmExitHaltToOff;
    gPmDispatch.pmIPIHandler  = amdPmIPIHandler;

    pmKextRegister(PM_DISPATCH_VERSION, &gPmDispatch, &gXnuPm);
    if (gXnuPm.initComplete)
        gXnuPm.initComplete();
    gPmRegistered = true;
    gSt.ready = 1;

    // Register platform sleep/wake/quiesce/active actions
    setProperty("IOPlatformSleepAction",   static_cast<unsigned long long>(kActionPriority), 32);
    setProperty("IOPlatformWakeAction",    static_cast<unsigned long long>(kActionPriority), 32);
    setProperty("IOPlatformQuiesceAction", static_cast<unsigned long long>(kActionPriority), 32);
    setProperty("IOPlatformActiveAction",  static_cast<unsigned long long>(kActionPriority), 32);
    setProperty("PhxS0ixReady", kOSBooleanTrue);
    setProperty("PhxS0ixVariant", "wujie14pro-s0i3-s4-v2");

    // Install dynamic S0i3/S4 sleep policy handler immediately (first-come wins in IOPMrootDomain).
    {
        IOPMrootDomain *rd = IOService::getPMRootDomain();
        const OSSymbol *sym = OSSymbol::withCString("IOPMInstallSystemSleepPolicyHandler");
        IOReturn prc = kIOReturnNotReady;
        if (rd && sym) {
            prc = rd->callPlatformFunction(sym, false,
                                           reinterpret_cast<void *>(&phxSleepPolicyHandler),
                                           this, nullptr, nullptr);
        }
        OSSafeReleaseNULL(sym);
        gSt.policyInstalled = (prc == kIOReturnSuccess) ? 1 : -1;
        IOLog("PhxS0ix: sleep policy install -> 0x%x (%s)\n",
              static_cast<unsigned>(prc),
              (prc == kIOReturnSuccess) ? "ours" : "another handler was first");
    }

    // Defer sysctl registration & PCI/MMIO probes by 15s (bootloader-injected kext starts before BSD).
    lateCall = thread_call_allocate(&PhxS0ix::lateInit, this);
    wakeProbe100ms = thread_call_allocate(&PhxS0ix::onWakeProbeTimer, this);
    idleHoldCall = thread_call_allocate(&PhxS0ix::onIdleHoldExpire, this);
    ecRegCall = thread_call_allocate(&PhxS0ix::onEcRegTimer, this);
    if (lateCall) {
        uint64_t deadline = 0;
        clock_interval_to_deadline(15000, kMillisecondScale, &deadline);
        thread_call_enter_delayed(lateCall, deadline);
    }

    gSelf = this;
    registerService();
    IOLog("PhxS0ix: registered pmKextRegister(v%u) for AMD Deep Idle (cstate=%d)\n",
          PM_DISPATCH_VERSION, gCStateMode);
    return true;
}

void PhxS0ix::lateInit(thread_call_param_t self, thread_call_param_t) {
    PhxS0ix *me = static_cast<PhxS0ix *>(self);

    // Calibrate TSC ticks per ms over 20 ms
    const uint64_t t0 = readTsc();
    uint64_t ns0 = 0, ns1 = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns0);
    IOSleep(20);
    const uint64_t t1 = readTsc();
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns1);
    if (ns1 > ns0 && t1 > t0) {
        const uint64_t elapsedUs = (ns1 - ns0) / 1000ull;
        if (elapsedUs > 0)
            gTscPerMs = ((t1 - t0) * 1000ull) / elapsedUs;
    }

    if (gXnuPm.GetLCPU) {
        x86_lcpu_t *c0 = gXnuPm.GetLCPU(0);
        gSt.bootCpuNum = c0 ? static_cast<int>(c0->cpu_num) : -1;
    } else {
        gSt.bootCpuNum = -2;
    }

    gSt.gpe0EnBoot = static_cast<int>(pioInl(kPortGpe0En));

    me->probeApicAndCState();
    me->probeAcpiEc();
    me->probeAcpiPowerDevs();
    me->probePci();
    me->probePmc();
    me->probeHpet();

    for (struct sysctl_oid *o : kOids)
        sysctl_register_oid(o);
    me->sysctlsRegistered = true;

    if (!me->pmInterest)
        me->pmInterest = registerPrioritySleepWakeInterest(&PhxS0ix::onPmInterest, me, nullptr);

    snprintf(gLastSummary, sizeof(gLastSummary),
             "ready=1 tsc_khz=%llu x2apic=%d cbase=0x%x pmc=%d idlemask=0x%x hpet=%d",
             static_cast<unsigned long long>(gTscPerMs),
             gIsX2Apic ? 1 : 0, static_cast<unsigned>(gCStateBase),
             gSt.pmcReady, static_cast<unsigned>(gSt.pmcIdleMaskBoot),
             me->hpetReg ? 1 : 0);
    IOLog("PhxS0ix: lateInit done (%s)\n", gLastSummary);
}

void PhxS0ix::probeApicAndCState() {
    const uint64_t apicBase = readMsr(0x1Bu);
    gIsX2Apic = (apicBase & (1ull << 10)) != 0;
    if (!gIsX2Apic) {
        const uint64_t phys = apicBase & 0xFFFFF000ull;
        if (phys) {
            if (IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(phys, 0x1000u, kIODirectionInOut)) {
                lapicMap = md->map(kIOMapInhibitCache);
                md->release();
                if (lapicMap)
                    gLapicReg = reinterpret_cast<volatile uint32_t *>(lapicMap->getVirtualAddress());
            }
        }
    }
    const uint64_t cbase = readMsr(0xC0010073u) & 0xFFFFu;
    if (cbase >= 0x100u && cbase <= 0xFFF0u)
        gCStateBase = static_cast<uint16_t>(cbase);
    gSt.isX2Apic   = gIsX2Apic ? 1 : 0;
    gSt.cStateBase = static_cast<int>(gCStateBase);
    gSt.cStateCfg  = static_cast<int>(readMsr(0xC0010296u) & 0xFFFFFFFFull);
    const uint64_t pmMisc = readMsr(0xC0010292u);
    gSt.msrPmMiscLo = static_cast<int>(pmMisc & 0xFFFFFFFFull);
    gSt.msrPmMiscHi = static_cast<int>((pmMisc >> 32) & 0xFFFFFFFFull);
    const uint64_t hwcr = readMsr(0xC0010015u);
    gSt.msrHwcrLo   = static_cast<int>(hwcr & 0xFFFFFFFFull);
    gSt.msrHwcrHi   = static_cast<int>((hwcr >> 32) & 0xFFFFFFFFull);
}

void PhxS0ix::probeAcpiEc() {
    // WUJIE 14 Pro uses \_SB.PCI0.LPC0.H_EC (_GPE = 0x09) with NO ECS3 method and NO ERAX MMIO.
    // Probe H_EC read-only for diagnostics, and unconditionally join IOPMrootDomain's PM tree so
    // setPowerState(0/1) still fires during Deep Idle (IOPMSystemSleepType == 7).
    bool foundHEc = false;
    bool hasGpe = false;
    OSDictionary *match = IOService::serviceMatching("IOACPIPlatformDevice");
    if (match) {
        if (OSIterator *iter = IOService::getMatchingServices(match)) {
            while (IOService *s = OSDynamicCast(IOService, iter->getNextObject())) {
                IOACPIPlatformDevice *dev = OSDynamicCast(IOACPIPlatformDevice, s);
                if (!dev)
                    continue;
                const char *nm = dev->getName();
                if (nm && strcmp(nm, "H_EC") == 0) {
                    foundHEc = true;
                    hasGpe = (dev->validateObject("_GPE") == kIOReturnSuccess);
                    break;
                }
            }
            iter->release();
        }
        match->release();
    }
    gSt.ecReady = 0; // ECS3 intentionally absent on WUJIE 14 Pro

    if (!pmJoined) {
        PMinit();
        IOService *pmParent = getPMRootDomain();
        if (pmParent) {
            pmParent->joinPMtree(this);
            static IOPMPowerState kPmStates[2] = {
                { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
                { 1, IOPMDeviceUsable, IOPMPowerOn, IOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 }
            };
            registerPowerDriver(this, kPmStates, 2);
            pmJoined = true;
        }
        IOLog("PhxS0ix: H_EC found=%d _GPE=%d (ECS3/ERAX disabled); pmParent=%s\n",
              foundHEc ? 1 : 0, hasGpe ? 1 : 0, pmParent ? pmParent->getName() : "none");
    }
}

void PhxS0ix::probeAcpiPowerDevs() {
    static const char *const kNames[kNumAcpiDevs] = {
        "AZAL", "I2CD", "HDAU", "XHC0", "XHC1", "XHC3", "XHC4", "NVME",
        "XHC2", "NHI0", "NHI1", "ACP"
    };
    const IORegistryPlane *plane = IORegistryEntry::getPlane("IOACPIPlane");
    if (!plane)
        return;
    IORegistryIterator *it = IORegistryIterator::iterateOver(plane, kIORegistryIterateRecursively);
    if (!it)
        return;
    int found = 0;
    while (IORegistryEntry *e = it->getNextObject()) {
        IOACPIPlatformDevice *dev = OSDynamicCast(IOACPIPlatformDevice, e);
        if (!dev)
            continue;
        const char *nm = dev->getName(plane);
        if (!nm)
            continue;
        for (uint32_t i = 0; i < kNumAcpiDevs; i++) {
            if (!acpiDevs[i] && strcmp(nm, kNames[i]) == 0 &&
                dev->validateObject("_PS3") == kIOReturnSuccess) {
                dev->retain();
                acpiDevs[i] = dev;
                found |= (1 << i);
            }
        }
    }
    it->release();
    gSt.acpiFound = found;
    IOLog("PhxS0ix: ACPI _PS3 devices found mask=0x%x\n", static_cast<unsigned>(found));
}

void PhxS0ix::evalAcpiPs3(uint32_t mask, bool toPs3) {
    static const char *const kNames[kNumAcpiDevs] = {
        "AZAL", "I2CD", "HDAU", "XHC0", "XHC1", "XHC3", "XHC4", "NVME",
        "XHC2", "NHI0", "NHI1", "ACP"
    };
    const char *method = toPs3 ? "_PS3" : "_PS0";
    size_t pos = 0;
    if (toPs3) gLastAcpiRc[0] = '\0';
    else pos = strlen(gLastAcpiRc);
    for (uint32_t i = 0; i < kNumAcpiDevs; i++) {
        if (!(mask & (1u << i)) || !acpiDevs[i])
            continue;
        IOReturn r = acpiDevs[i]->evaluateObject(method);
        if (pos + 28 < sizeof(gLastAcpiRc)) {
            int w = snprintf(gLastAcpiRc + pos, sizeof(gLastAcpiRc) - pos, "%s%s.%s=0x%x",
                             pos ? " " : "", kNames[i], method, static_cast<unsigned>(r));
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
}

void PhxS0ix::onEcRegTimer(thread_call_param_t self, thread_call_param_t) {
    if (self)
        static_cast<PhxS0ix *>(self)->runEcReg();
}

void PhxS0ix::persistHibernateKey() {
    IOPMrootDomain *rd = getPMRootDomain();
    OSObject *prop = rd ? rd->copyProperty("IOHibernateRTCVariables") : nullptr;
    OSData *keyData = OSDynamicCast(OSData, prop);
    IORegistryEntry *optEntry = IORegistryEntry::fromPath("/options", gIODTPlane);
    IODTNVRAM *nvram = OSDynamicCast(IODTNVRAM, optEntry);
    if (nvram && keyData && keyData->getLength() > 0) {
        const OSSymbol *sym = OSSymbol::withCString("IOHibernateRTCVariables");
        OSData *copy = OSData::withBytes(keyData->getBytesNoCopy(), keyData->getLength());
        if (sym && copy && nvram->setProperty(sym, copy))
            gSt.s4KeyWrites++;
        OSSafeReleaseNULL(copy);
        OSSafeReleaseNULL(sym);
        IOLog("PhxS0ix: persisted IOHibernateRTCVariables (%u bytes, total=%d)\n",
              static_cast<unsigned>(keyData->getLength()), gSt.s4KeyWrites);
    } else {
        IOLog("PhxS0ix: persistHibernateKey skipped (nvram=%d keyLen=%u)\n",
              nvram ? 1 : 0, keyData ? static_cast<unsigned>(keyData->getLength()) : 0u);
    }
    OSSafeReleaseNULL(optEntry);
    OSSafeReleaseNULL(prop);
}

void PhxS0ix::runEcReg() {
    OSDictionary *match = IOService::nameMatching("PNP0C09");
    if (!match) {
        gSt.ecRegLast = -1;
        return;
    }
    IOService *svc = IOService::copyMatchingService(match);
    match->release();
    if (!svc) {
        gSt.ecRegLast = -1;
        IOLog("PhxS0ix: PNP0C09 not found for _REG(3, 1)\n");
        return;
    }
    IOACPIPlatformDevice *ec = OSDynamicCast(IOACPIPlatformDevice, svc);
    if (ec) {
        OSObject *args[2] = { OSNumber::withNumber(3ULL, 32), OSNumber::withNumber(1ULL, 32) };
        IOReturn rc = static_cast<IOReturn>(-2);
        if (args[0] && args[1])
            rc = ec->evaluateObject("_REG", nullptr, args, 2);
        OSSafeReleaseNULL(args[0]);
        OSSafeReleaseNULL(args[1]);
        gSt.ecRegLast = static_cast<int>(rc);
        gSt.ecRegCount++;
        IOLog("PhxS0ix: %s._REG(3, 1) -> 0x%x (cnt=%d)\n",
              ec->getName(), static_cast<unsigned>(rc), gSt.ecRegCount);
    } else {
        gSt.ecRegLast = -1;
    }
    svc->release();
}

IOReturn PhxS0ix::setPowerState(unsigned long ordinal, IOService *whichDevice) {
    (void)whichDevice;
    if (ordinal == 0) {
        uint32_t st = 0;
        if (IOPMrootDomain *rd = getPMRootDomain()) {
            OSObject *prop = rd->copyProperty("IOPMSystemSleepType");
            if (OSNumber *n = OSDynamicCast(OSNumber, prop))
                st = n->unsigned32BitValue();
            OSSafeReleaseNULL(prop);
        }
        if (st == 7u) {
            if (wakeProbe100ms) {
                __atomic_fetch_add(&wakeHbGen, 1u, __ATOMIC_RELEASE);
                thread_call_cancel(wakeProbe100ms);
            }
            if (idleHoldCall)
                thread_call_cancel(idleHoldCall);
            sawDeepIdleSleep = true;
            __atomic_store_n(&gIdleSleepHold, true, __ATOMIC_RELEASE);
            gIdleHoldTrips++;
            const uint32_t ps3m = static_cast<uint32_t>(gAcpiPs3) & kAcpiDevMask;
            if (ps3m) {
                evalAcpiPs3(ps3m, true);
                acpiPs3Entered = ps3m;
            }
            if (gNhi1Fix && !gUsb4PmActive)
                nhi1PrepareSleep();
            xhcPreSleep();
        } else if (st == 4u || st == 5u || st == 3u) {
            sawS4Sleep = true;
            gSt.s4Sleeps++;
            persistHibernateKey();
        }
    } else {
        __atomic_store_n(&gS4Armed, 0, __ATOMIC_RELEASE);
        if (sawS4Sleep) {
            sawS4Sleep = false;
            if (ecRegCall) {
                uint64_t dl = 0;
                clock_interval_to_deadline(2000, kMillisecondScale, &dl);
                thread_call_enter_delayed(ecRegCall, dl);
            }
        }
        const bool wasDeepIdle = sawDeepIdleSleep;
        if (sawDeepIdleSleep) {
            sawDeepIdleSleep = false;
            traceMark(kTrSetPwrWake);
        }
        if (acpiPs3Entered) {
            evalAcpiPs3(acpiPs3Entered, false);
            acpiPs3Entered = 0;
        }
        if (nhi1Suspended)
            nhi1RestoreWake();
        xhcPostWake();
        if (wasDeepIdle) {
            traceMark(kTrSetPwrWakeDone);
            pmrdMarkBit(0x08u);
            armWakeProbes();
            const int holdMs = (gIdleHoldMs < 0) ? 0 : ((gIdleHoldMs > 30000) ? 30000 : gIdleHoldMs);
            if (holdMs > 0 && idleHoldCall) {
                uint64_t dh = 0;
                clock_interval_to_deadline(static_cast<uint32_t>(holdMs), kMillisecondScale, &dh);
                thread_call_enter_delayed(idleHoldCall, dh);
            } else {
                __atomic_store_n(&gIdleSleepHold, false, __ATOMIC_RELEASE);
            }
        } else if (__atomic_load_n(&gIdleSleepHold, __ATOMIC_ACQUIRE)) {
            if (idleHoldCall) {
                uint64_t d1 = 0;
                clock_interval_to_deadline(1000, kMillisecondScale, &d1);
                thread_call_enter_delayed(idleHoldCall, d1);
            } else {
                __atomic_store_n(&gIdleSleepHold, false, __ATOMIC_RELEASE);
            }
        }
    }
    return IOPMAckImplied;
}

void PhxS0ix::probePci() {
    gSt.bus4Fn1Id = -1; // populated dynamically when 1022:1502 (IPU behind GP18, bus 99 on WUJIE 14 Pro) is discovered

    OSDictionary *match = IOService::serviceMatching("IOPCIDevice");
    if (!match)
        return;
    OSIterator *iter = IOService::getMatchingServices(match);
    match->release();
    if (!iter)
        return;

    while (IOService *s = OSDynamicCast(IOService, iter->getNextObject())) {
        if (pciCount >= kMaxPci)
            break;
        IOPCIDevice *pci = OSDynamicCast(IOPCIDevice, s);
        if (!pci)
            continue;
        UInt8 pmCap = 0;
        if (!pci->findPCICapability(kIOPCIPowerManagementCapability, &pmCap) ||
            pmCap < 0x40u || (pmCap & 3u) != 0 || pmCap > 0xF8u)
            continue;
        const uint8_t bus = pci->getBusNumber();
        const uint8_t dev = pci->getDeviceNumber();
        const uint8_t fn  = pci->getFunctionNumber();
        const uint16_t vid = pci->configRead16(kIOPCIConfigVendorID);
        const uint16_t did = pci->configRead16(kIOPCIConfigDeviceID);
        if (vid == 0xFFFFu)
            continue;
        const uint8_t hdrType = pci->configRead8(kIOPCIConfigHeaderType) & 0x7Fu;
        const bool isBridge = (hdrType == 1u);

        if (vid == 0x1002u && did == 0x15bfu)
            gSt.vgaPmcsr = static_cast<int>(pci->configRead16(pmCap + 4));
        if (vid == 0x1022u && did == 0x1502u)
            gSt.bus4Fn1Id = static_cast<int>((static_cast<uint32_t>(did) << 16) | vid);

        // Graduated opt-in D3hot bitmask (debug.phxs0ix_d3hot) for WUJIE 14 Pro:
        //   0x001: driverless endpoints 98:0.1 (1002:1640 HDAU), 99:0.0 & 100:0.0 (1022:14ec Dummy/XHC2)
        //   0x002: internal bridges 0:8.2 (GP18/IPU) & 0:8.3 (GP19/USB4+XHC)
        //   0x004: NVMe root port 0:1.2 (1022:14ed GPP1)
        //   0x008: AMD PSP 98:0.2 (1022:15c7 APSP)
        //   0x010: Radeon 780M VGA 98:0.0 (1002:15bf) [requires PMCSR.No_Soft_Reset]
        //   0x020: GPU internal bridge 0:8.1 (GP17)    [only when 0x010 or 0x080 also set]
        //   0x040: MediaTek MT7921K WLAN 2:0.0 (14c3:0608) + root port 0:2.2 (1022:14ee GPP6)
        //   0x200: AMD USB4 NHI0/NHI1 (1022:1669, live NHI1 @ 100:0.6)
        //   0x400: AMD IPU/NPU driverless endpoint 99:0.1 (1022:1502)
        uint32_t d3Bit = 0;
        bool reqNsr = false;
        if ((vid == 0x1002u && did == 0x1640u) || (vid == 0x1022u && did == 0x14ecu)) {
            d3Bit = 0x001u;
        } else if (isBridge && bus == 0 && dev == 8 && (fn == 2 || fn == 3)) {
            d3Bit = 0x002u;
        } else if (isBridge && bus == 0 && dev == 1 && fn == 2) {
            d3Bit = 0x004u;
        } else if (vid == 0x1022u && did == 0x15c7u) {
            d3Bit = 0x008u;
        } else if (vid == 0x1002u && did == 0x15bfu) {
            d3Bit = 0x010u;
            reqNsr = true;
        } else if (isBridge && bus == 0 && dev == 8 && fn == 1) {
            d3Bit = 0x020u;
        } else if ((vid == 0x14c3u && did == 0x0608u) || (isBridge && bus == 0 && dev == 2 && fn == 2)) {
            d3Bit = 0x040u;
        } else if (vid == 0x1022u && did == 0x1669u) {
            d3Bit = 0x200u;
        } else if (vid == 0x1022u && did == 0x1502u) {
            d3Bit = 0x400u;
        } else if (isBridge && bus == 0 && dev == 4 && fn == 1) {
            d3Bit = 0x800u;
        }

        if (vid == 0x1022u && (did == 0x15b9u || did == 0x15bau || did == 0x15c0u || did == 0x15c1u)) {
            const uint32_t idx = (did == 0x15b9u) ? 0u : ((did == 0x15bau) ? 1u : ((did == 0x15c0u) ? 2u : 3u));
            if (!xhc[idx].dev) {
                pci->retain();
                xhc[idx].dev = pci;
                xhc[idx].pmCap = static_cast<uint8_t>(pmCap);
                const uint32_t b0 = pci->configRead32(0x10);
                const uint32_t b1 = ((b0 & 0x6u) == 0x4u) ? pci->configRead32(0x14) : 0u;
                xhc[idx].savedBar0 = b0;
                xhc[idx].savedBar1 = b1;
                const uint64_t barPhys = (static_cast<uint64_t>(b1) << 32) | (b0 & ~0xFu);
                if (barPhys >= 0x100000ull && barPhys < 0xFFFFFFFF00000000ull) {
                    if (IOMemoryDescriptor *xmd = IOMemoryDescriptor::withPhysicalAddress(barPhys, 0x1000u, kIODirectionInOut)) {
                        xhc[idx].barMap = xmd->map(kIOMapInhibitCache);
                        xmd->release();
                        if (xhc[idx].barMap) {
                            xhc[idx].mmio = reinterpret_cast<volatile uint8_t *>(xhc[idx].barMap->getVirtualAddress());
                            const uint16_t pmNow = pci->configRead16(pmCap + 4);
                            const uint16_t cmdNow = pci->configRead16(kIOPCIConfigCommand);
                            if ((pmNow & 3u) == 0 && (cmdNow & 2u) != 0) {
                                const uint32_t cap0 = *reinterpret_cast<volatile uint32_t *>(xhc[idx].mmio);
                                const uint32_t hcs1 = *reinterpret_cast<volatile uint32_t *>(xhc[idx].mmio + 4u);
                                const uint8_t cl = static_cast<uint8_t>(cap0 & 0xFFu);
                                uint8_t mp = static_cast<uint8_t>((hcs1 >> 24) & 0xFFu);
                                if (cl >= 0x20u && cl <= 0x80u && mp > 0 && mp <= 16u) {
                                    xhc[idx].capLen = cl;
                                    xhc[idx].maxPorts = mp;
                                }
                            }
                        }
                    }
                }
            }
        } else if (vid == 0x1022u && did == 0x1669u && !nhi1Dev) {
            pci->retain();
            nhi1Dev = pci;
            nhi1PmCap = static_cast<uint8_t>(pmCap);
            const uint32_t b0 = pci->configRead32(0x10);
            const uint32_t b1 = ((b0 & 0x6u) == 0x4u) ? pci->configRead32(0x14) : 0u;
            nhi1SavedBar0 = b0;
            nhi1SavedBar1 = b1;
            const uint64_t barPhys = (static_cast<uint64_t>(b1) << 32) | (b0 & ~0xFu);
            if (barPhys >= 0x100000ull && barPhys < 0xFFFFFFFF00000000ull) {
                if (IOMemoryDescriptor *nmd = IOMemoryDescriptor::withPhysicalAddress(barPhys, 0x40000u, kIODirectionInOut)) {
                    nhi1Map = nmd->map(kIOMapInhibitCache);
                    nmd->release();
                    if (nhi1Map) {
                        nhi1Bar = reinterpret_cast<volatile uint8_t *>(nhi1Map->getVirtualAddress());
                        nhi1Reg = reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x39000u);
                    }
                }
            }
        }

        UInt8 pcieCap = 0, msiCap = 0, msixCap = 0;
        if (!pci->findPCICapability(kIOPCIPCIExpressCapability, &pcieCap) ||
            pcieCap < 0x40u || (pcieCap & 3u) != 0 || pcieCap > 0xD4u) pcieCap = 0;
        if (!pci->findPCICapability(kIOPCIMSICapability, &msiCap) ||
            msiCap < 0x40u || (msiCap & 3u) != 0 || msiCap > 0xE8u) msiCap = 0;
        if (!pci->findPCICapability(0x11u, &msixCap) ||
            msixCap < 0x40u || (msixCap & 3u) != 0 || msixCap > 0xF4u) msixCap = 0;
        uint16_t l1ssCap = 0, ltrCap = 0;
        if (pcieCap) {
            IOByteCount off = 0;
            if (pci->extendedFindPCICapability(static_cast<UInt32>(kIOPCIExpressL1PMSubstatesCapability), &off) &&
                off >= 0x100u && (off & 3u) == 0 && off <= 0xFF0u)
                l1ssCap = static_cast<uint16_t>(off);
            off = 0;
            if (pci->extendedFindPCICapability(static_cast<UInt32>(kIOPCIExpressLatencyTolerenceReportingCapability), &off) &&
                off >= 0x100u && (off & 3u) == 0 && off <= 0xFF8u)
                ltrCap = static_cast<uint16_t>(off);
        }

        pci->retain();
        PciSlot &sl  = pciList[pciCount++];
        sl.dev       = pci;
        sl.bus       = bus;
        sl.devNum    = dev;
        sl.fn        = fn;
        sl.pmCap     = static_cast<uint8_t>(pmCap);
        sl.pcieCap   = static_cast<uint8_t>(pcieCap);
        sl.msiCap    = static_cast<uint8_t>(msiCap);
        sl.msixCap   = static_cast<uint8_t>(msixCap);
        sl.l1ssCap   = l1ssCap;
        sl.ltrCap    = ltrCap;
        sl.vid       = vid;
        sl.did       = did;
        sl.d3Bit     = d3Bit;
        sl.isBridge  = isBridge;
        sl.requireNsr = reqNsr;
        sl.d3Set     = false;
        sl.aspmSaved = false;
        sl.vgaSnapSaved = false;
    }
    iter->release();
}

void PhxS0ix::onWakeProbeTimer(thread_call_param_t self, thread_call_param_t packed) {
    PhxS0ix *me = static_cast<PhxS0ix *>(self);
    if (!me || me->inDeepIdle || gQuiesced || gTraceAwake == 0)
        return;
    const int idx = gTraceCmos;
    if (idx < 0x38 || idx > 0xFF)
        return;
    const uintptr_t raw = reinterpret_cast<uintptr_t>(packed);
    const uint32_t step = static_cast<uint32_t>(raw & 0xFFu);
    const uint32_t gen  = static_cast<uint32_t>((raw >> 8) & 0xFFFFFFu);
    if (step > 15u || gen != (__atomic_load_n(&me->wakeHbGen, __ATOMIC_ACQUIRE) & 0xFFFFFFu))
        return;
    const uint8_t code = static_cast<uint8_t>(kTrWakeHbBase + step);
    const uint8_t cur  = cmosRead(static_cast<uint8_t>(idx));
    // Never overwrite a hang marker inside PhxBringup (0xB1..0xB3/0xB5)
    if (cur == kTrWakeOut || cur == kTrSetPwrWake || cur == kTrSetPwrWakeDone ||
        cur == 0xB4u ||
        (cur >= kTrWakeHbBase && cur <= static_cast<uint8_t>(kTrWakeHbBase + 15u)))
        cmosWrite(static_cast<uint8_t>(idx), code);
    // Cumulative schedule: 10,20,30,40,50,75,100,125,150,200,300,500,1000,2000,3500,5000 ms
    static constexpr uint32_t kStepDeltaMs[16] = {
        10u, 10u, 10u, 10u, 25u, 25u, 25u, 25u, 50u, 100u, 200u, 500u, 1000u, 1500u, 1500u, 0u
    };
    if (step < 15u && me->wakeProbe100ms) {
        uint64_t dl = 0;
        clock_interval_to_deadline(kStepDeltaMs[step], kMillisecondScale, &dl);
        const uintptr_t next = (static_cast<uintptr_t>(gen) << 8) | static_cast<uintptr_t>(step + 1u);
        thread_call_enter1_delayed(me->wakeProbe100ms, reinterpret_cast<thread_call_param_t>(next), dl);
    }
}

void PhxS0ix::onIdleHoldExpire(thread_call_param_t self, thread_call_param_t) {
    PhxS0ix *me = static_cast<PhxS0ix *>(self);
    if (!me || me->inDeepIdle || me->sawDeepIdleSleep || gQuiesced)
        return;
    __atomic_store_n(&gIdleSleepHold, false, __ATOMIC_RELEASE);
}

IOReturn PhxS0ix::onPmInterest(void *target, void *, UInt32 messageType,
                               IOService *, void *messageArgument, vm_size_t argSize) {
    (void)target;
    switch (messageType) {
        case kIOMessageSystemWillSleep:
            pmrdReset(0x01u, true);
            break;
        case kIOMessageSystemWillPowerOn:
            pmrdMarkBit(0x20u);
            break;
        case kIOMessageSystemHasPoweredOn:
            pmrdMarkBit(0x40u);
            break;
        case kIOMessageSystemCapabilityChange:
            if (messageArgument && (argSize == 0 || argSize >= sizeof(IOPMSystemCapabilityChangeParameters))) {
                const auto *p = static_cast<const IOPMSystemCapabilityChangeParameters *>(messageArgument);
                const uint8_t packed = static_cast<uint8_t>(((p->changeFlags & 0x03u) << 6) |
                                                            (p->toCapabilities & 0x3Fu));
                pmCapMark(packed);
                if (p->toCapabilities & kIOPMSystemCapabilityGraphics) {
                    if (p->changeFlags & kIOPMSystemCapabilityWillChange)
                        pmrdMarkBit(0x10u);
                    if (p->changeFlags & kIOPMSystemCapabilityDidChange)
                        pmrdMarkBit(0x80u);
                }
            }
            break;
        default:
            break;
    }
    return kIOReturnSuccess;
}

void PhxS0ix::armWakeProbes() {
    if (gTraceAwake == 0 || gTraceCmos < 0x38 || !wakeProbe100ms)
        return;
    const uint32_t gen = __atomic_add_fetch(&wakeHbGen, 1u, __ATOMIC_ACQ_REL) & 0xFFFFFFu;
    uint64_t d0 = 0;
    clock_interval_to_deadline(10u, kMillisecondScale, &d0);
    const uintptr_t packed = (static_cast<uintptr_t>(gen) << 8) | 0u;
    thread_call_enter1_delayed(wakeProbe100ms, reinterpret_cast<thread_call_param_t>(packed), d0);
}

static inline uint32_t msiWritableDwords(uint16_t msiCtl) {
    const bool is64 = (msiCtl & 0x0080u) != 0;
    const bool pvm  = (msiCtl & 0x0100u) != 0;
    if (is64) return pvm ? 5u : 4u; // +4 AddrLo, +8 AddrHi, +12 Data, (+16 Mask)
    return pvm ? 4u : 3u;           // +4 Addr, +8 Data, (+12 Mask)
}

static void saveMsiRegs(IOPCIDevice *dev, uint8_t msiCap, uint32_t savedMsi[6]) {
    if (!msiCap)
        return;
    savedMsi[0] = dev->configRead32(msiCap);
    const uint32_t nDw = msiWritableDwords(static_cast<uint16_t>(savedMsi[0] >> 16));
    for (uint32_t k = 1; k < nDw; k++)
        savedMsi[k] = dev->configRead32(static_cast<UInt8>(msiCap + k * 4));
}

static bool restoreMsiRegs(IOPCIDevice *dev, uint8_t msiCap, const uint32_t savedMsi[6], bool force) {
    if (!msiCap)
        return false;
    const uint16_t savedCtl = static_cast<uint16_t>(savedMsi[0] >> 16);
    if (!force && (savedCtl & 1u) == 0)
        return false;
    const uint32_t nDw = msiWritableDwords(savedCtl);
    bool diff = force;
    if (!diff) {
        if (dev->configRead16(static_cast<UInt8>(msiCap + 2)) != savedCtl)
            diff = true;
        for (uint32_t k = 1; !diff && k < nDw; k++) {
            if (dev->configRead32(static_cast<UInt8>(msiCap + k * 4)) != savedMsi[k])
                diff = true;
        }
    }
    if (!diff)
        return false;
    dev->configWrite16(static_cast<UInt8>(msiCap + 2), static_cast<uint16_t>(savedCtl & ~1u));
    for (uint32_t k = 1; k < nDw; k++)
        dev->configWrite32(static_cast<UInt8>(msiCap + k * 4), savedMsi[k]);
    dev->configWrite16(static_cast<UInt8>(msiCap + 2), savedCtl);
    return true;
}

void PhxS0ix::vgaSavePci() {
    for (uint32_t i = 0; i < pciCount; i++) {
        PciSlot &sl = pciList[i];
        // Save 0:8.1 (GP17 GPU bridge) and 3:0.0 (Radeon 780M VGA) read-only before sleep
        if (!(sl.d3Bit == 0x10u || sl.d3Bit == 0x20u))
            continue;
        sl.vgaSnapSaved = false;
        const uint16_t cmd = sl.dev->configRead16(kIOPCIConfigCommand);
        if (cmd == 0xFFFFu)
            continue;
        for (uint32_t k = 0; k < 16; k++)
            sl.savedHdr[k] = sl.dev->configRead32(static_cast<UInt8>(k * 4));
        sl.savedCmd = cmd;
        if (sl.pcieCap) {
            sl.savedDevCtl  = sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x08));
            sl.savedLnkCtl  = sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x10));
            sl.savedDevCtl2 = sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x28));
        }
        if (sl.msiCap)
            saveMsiRegs(sl.dev, sl.msiCap, sl.savedMsi);
        if (sl.msixCap)
            sl.savedMsixCtrl = sl.dev->configRead16(static_cast<UInt8>(sl.msixCap + 2));
        sl.vgaSnapSaved = true;
    }
}

void PhxS0ix::vgaRestorePciIfReset() {
    // Pass 0: bridge 0:8.1 first; Pass 1: 3:0.0 VGA second. Only write if hardware actually lost state!
    bool restoredAny = false;
    for (int pass = 0; pass < 2; pass++) {
        const bool wantBridge = (pass == 0);
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.vgaSnapSaved || sl.d3Set || sl.isBridge != wantBridge)
                continue;
            const uint16_t pm = sl.dev->configRead16(sl.pmCap + 4);
            if (pm != 0xFFFFu && (pm & 3u) != 0) {
                sl.dev->configWrite16(sl.pmCap + 4, static_cast<uint16_t>(pm & ~0x8003u));
                IODelay(10000);
                restoredAny = true;
            }
            const uint16_t cmd = sl.dev->configRead16(kIOPCIConfigCommand);
            bool needRestore = (cmd == 0xFFFFu) || ((cmd & 0x0006u) != (sl.savedCmd & 0x0006u));
            if (sl.isBridge) {
                if (sl.dev->configRead32(0x18) != sl.savedHdr[6])
                    needRestore = true;
                if (needRestore) {
                    for (uint32_t k = 6; k <= 15; k++)
                        sl.dev->configWrite32(static_cast<UInt8>(k * 4), sl.savedHdr[k]);
                    sl.dev->configWrite16(kIOPCIConfigCommand, sl.savedCmd);
                    restoredAny = true;
                }
            } else {
                for (uint32_t k = 4; k <= 9; k++) {
                    if (sl.dev->configRead32(static_cast<UInt8>(k * 4)) != sl.savedHdr[k]) {
                        needRestore = true;
                        break;
                    }
                }
                if (needRestore) {
                    sl.dev->configWrite32(0x0C, sl.savedHdr[3]);
                    for (uint32_t k = 4; k <= 9; k++)
                        sl.dev->configWrite32(static_cast<UInt8>(k * 4), sl.savedHdr[k]);
                    sl.dev->configWrite32(0x30, sl.savedHdr[12]);
                    sl.dev->configWrite32(0x3C, sl.savedHdr[15]);
                    if (sl.pcieCap) {
                        sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x08), sl.savedDevCtl);
                        sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x10), sl.savedLnkCtl);
                        sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x28), sl.savedDevCtl2);
                    }
                    if (sl.msiCap)
                        restoreMsiRegs(sl.dev, sl.msiCap, sl.savedMsi, true);
                    if (sl.msixCap)
                        sl.dev->configWrite16(static_cast<UInt8>(sl.msixCap + 2), sl.savedMsixCtrl);
                    sl.dev->configWrite16(kIOPCIConfigCommand, sl.savedCmd);
                    restoredAny = true;
                } else {
                    // Even when BARs survived S0i3, independently verify MSI / MSI-X / PCIe control words
                    if (sl.pcieCap) {
                        if (sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x08)) != sl.savedDevCtl) {
                            sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x08), sl.savedDevCtl);
                            restoredAny = true;
                        }
                        if (sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x28)) != sl.savedDevCtl2) {
                            sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x28), sl.savedDevCtl2);
                            restoredAny = true;
                        }
                    }
                    if (restoreMsiRegs(sl.dev, sl.msiCap, sl.savedMsi, false))
                        restoredAny = true;
                    if (sl.msixCap && (sl.savedMsixCtrl & 0x8000u) != 0) {
                        if (sl.dev->configRead16(static_cast<UInt8>(sl.msixCap + 2)) != sl.savedMsixCtrl) {
                            sl.dev->configWrite16(static_cast<UInt8>(sl.msixCap + 2), sl.savedMsixCtrl);
                            restoredAny = true;
                        }
                    }
                }
            }
            sl.vgaSnapSaved = false;
        }
    }
    if (restoredAny)
        gSt.vgaRestored++;
}

void PhxS0ix::formatPcieAspm(char *out, size_t cap) {
    size_t pos = 0;
    out[0] = '\0';
    for (uint32_t i = 0; i < pciCount; i++) {
        const PciSlot &sl = pciList[i];
        if (!sl.l1ssCap || !sl.pcieCap)
            continue;
        const uint32_t lnkCap  = sl.dev->configRead32(static_cast<IOByteCount>(sl.pcieCap + 0x0C));
        const uint16_t lnkCtl  = sl.dev->configRead16(static_cast<IOByteCount>(sl.pcieCap + 0x10));
        const uint16_t devCtl2 = sl.dev->configRead16(static_cast<IOByteCount>(sl.pcieCap + 0x28));
        const uint32_t c1      = sl.dev->configRead32(static_cast<IOByteCount>(sl.l1ssCap + 8));
        const uint32_t c2      = sl.dev->configRead32(static_cast<IOByteCount>(sl.l1ssCap + 12));
        if (pos + 112 < cap) {
            int w = snprintf(out + pos, cap - pos,
                             "%s%x:%x.%x(%04x:%04x) ASPM=%u CLKPM=%u/%u LTR=%u L1SS=0x%x/0x%x",
                             pos ? "; " : "", sl.bus, sl.devNum, sl.fn, sl.vid, sl.did,
                             lnkCtl & 3u, (lnkCtl >> 8) & 1u, (lnkCap >> 18) & 1u,
                             (devCtl2 >> 10) & 1u, c1, c2);
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
    if (pos == 0)
        snprintf(out, cap, "none");
}

void PhxS0ix::aspmSleep() {
    if (aspmActive)
        return;
    // Follow PCIe r6.0 5.5.4 / Linux aspm.c: clear ASPM L1 (ep first), enable L1.1+L1.2 (port first), set ASPM L1 (port first)
    // Pass 0: save originals & clear ASPM L1 (endpoints first, then ports)
    for (int wantBridge = 0; wantBridge <= 1; wantBridge++) {
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.l1ssCap || !sl.pcieCap || sl.isBridge != (wantBridge != 0))
                continue;
            const uint16_t lnk = sl.dev->configRead16(static_cast<IOByteCount>(sl.pcieCap + 0x10));
            const uint32_t c1  = sl.dev->configRead32(static_cast<IOByteCount>(sl.l1ssCap + 8));
            if (lnk == 0xFFFFu || c1 == 0xFFFFFFFFu)
                continue;
            sl.aspmOrigLnkCtl   = lnk;
            sl.aspmOrigL1ssCtl1 = c1;
            sl.aspmSaved        = true;
            if (lnk & 3u)
                sl.dev->configWrite16(static_cast<IOByteCount>(sl.pcieCap + 0x10), static_cast<uint16_t>(lnk & ~3u));
        }
    }
    // Pass 1: enable PCI-PM L1.1/L1.2 & ASPM L1.1/L1.2 (0x0F) — ports first, then endpoints
    for (int wantBridge = 1; wantBridge >= 0; wantBridge--) {
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.aspmSaved || sl.isBridge != (wantBridge != 0))
                continue;
            const uint32_t capReg = sl.dev->configRead32(static_cast<IOByteCount>(sl.l1ssCap + 4));
            const uint32_t enMask = capReg & 0x0Fu; // only enable substates advertised by L1SubCap[3:0]
            if (enMask)
                sl.dev->configWrite32(static_cast<IOByteCount>(sl.l1ssCap + 8), sl.aspmOrigL1ssCtl1 | enMask);
        }
    }
    // Pass 2: enable ASPM L1 (bit 1) (+ optional CLKPM bit 8 on endpoints when aspm_l12 >= 2) — ports first, then endpoints
    const bool wantClkpm = (gAspmL12 >= 2);
    for (int wantBridge = 1; wantBridge >= 0; wantBridge--) {
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.aspmSaved || sl.isBridge != (wantBridge != 0))
                continue;
            uint16_t newLnk = static_cast<uint16_t>((sl.aspmOrigLnkCtl & ~3u) | 2u);
            if (wantClkpm && !sl.isBridge) {
                const uint32_t lnkCap = sl.dev->configRead32(static_cast<IOByteCount>(sl.pcieCap + 0x0C));
                if (lnkCap != 0xFFFFFFFFu && (lnkCap & (1u << 18)))
                    newLnk |= 0x0100u; // Enable Clock PM (CLKREQ#)
            }
            sl.dev->configWrite16(static_cast<IOByteCount>(sl.pcieCap + 0x10), newLnk);
        }
    }
    aspmActive = true;
}

void PhxS0ix::aspmWake() {
    if (!aspmActive)
        return;
    // PCIe r6.0 §5.5.4: disable ASPM L1 (endpoints first), then restore L1SS on both ends
    // BEFORE re-enabling ASPM L1 on either port or endpoint.
    for (int wantBridge = 0; wantBridge <= 1; wantBridge++) {
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.aspmSaved || sl.isBridge != (wantBridge != 0))
                continue;
            const uint16_t lnk = sl.dev->configRead16(static_cast<IOByteCount>(sl.pcieCap + 0x10));
            if (lnk != 0xFFFFu && (lnk & 3u))
                sl.dev->configWrite16(static_cast<IOByteCount>(sl.pcieCap + 0x10), static_cast<uint16_t>(lnk & ~3u));
        }
    }
    // Pass 1: restore L1SS Ctl1 (ports first, then endpoints) while ASPM L1 is disabled on both ends
    for (int wantBridge = 1; wantBridge >= 0; wantBridge--) {
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.aspmSaved || sl.isBridge != (wantBridge != 0))
                continue;
            sl.dev->configWrite32(static_cast<IOByteCount>(sl.l1ssCap + 8), sl.aspmOrigL1ssCtl1);
        }
    }
    // Pass 2: restore Link Control / ASPM L1 (ports first, then endpoints)
    for (int wantBridge = 1; wantBridge >= 0; wantBridge--) {
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.aspmSaved || sl.isBridge != (wantBridge != 0))
                continue;
            sl.dev->configWrite16(static_cast<IOByteCount>(sl.pcieCap + 0x10), sl.aspmOrigLnkCtl);
            sl.aspmSaved = false;
        }
    }
    aspmActive = false;
}

void PhxS0ix::runPs3Pulse(uint32_t mask) {
    if (__atomic_exchange_n(&pulseBusy, 1u, __ATOMIC_ACQ_REL) != 0u)
        return;
    const uint32_t im0 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    const uint32_t devMask  = mask & kAcpiDevMask;
    const bool hold         = (mask & 0x10000u) != 0;
    const bool ps0Only      = (mask & 0x20000u) != 0;
    const bool doAspmOn     = (mask & 0x40000u) != 0;
    const bool doAspmOf     = (mask & 0x80000u) != 0;

    if (doAspmOn)
        aspmSleep();
    if (devMask) {
        if (ps0Only)
            evalAcpiPs3(devMask, false);
        else
            evalAcpiPs3(devMask, true);
    }
    IOSleep(80);
    const uint32_t im1 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    if (devMask && !hold && !ps0Only) {
        evalAcpiPs3(devMask, false);
        IOSleep(40);
    }
    if (doAspmOf && aspmActive)
        aspmWake();
    const uint32_t im2 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;

    char tail[160];
    snprintf(tail, sizeof(tail), " | im: 0x%08x -> 0x%08x -> 0x%08x (xor=0x%08x)",
             im0, im1, im2, im0 ^ im1);
    const size_t cur = strlen(gLastAcpiRc);
    if (cur + strlen(tail) + 1 < sizeof(gLastAcpiRc))
        strlcat(gLastAcpiRc, tail, sizeof(gLastAcpiRc));
    else
        snprintf(gLastAcpiRc, sizeof(gLastAcpiRc), "mask=0x%x%s", mask, tail);
    IOLog("PhxS0ix: pulse(0x%x): %s\n", mask, gLastAcpiRc);
    __atomic_store_n(&pulseBusy, 0u, __ATOMIC_RELEASE);
}

void PhxS0ix::pciSleep() {
    size_t pos = 0;
    gLastPciD0[0] = '\0';
    int putD3 = 0;
    const uint32_t mask = static_cast<uint32_t>(gD3Hot);

    for (uint32_t i = 0; i < pciCount; i++)
        pciList[i].d3Set = false;

    // Pass 0: endpoints first (snapshot endpoints BEFORE Pass 1 puts bridges in D3hot so
    // devices behind 0:8.1/2/3 like 5:0.3/4 xHCI are never hidden by 0xFFFF reads!)
    for (int pass = 0; pass < 2; pass++) {
        const bool wantBridge = (pass == 1);
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (sl.isBridge != wantBridge)
                continue;
            const bool vgaForce = (sl.d3Bit == 0x10u) && ((mask & 0x80u) != 0);
            const bool anyEp    = (!sl.isBridge) && ((mask & 0x100u) != 0) && (sl.d3Bit != 0x10u);
            if (!((sl.d3Bit && (mask & sl.d3Bit)) || vgaForce || anyEp))
                continue;
            if (sl.d3Bit == 0x20u && !(mask & 0x90u))
                continue; // never D3hot GP17 unless VGA (0x10 or 0x80) is also D3hot
            const uint16_t pm = sl.dev->configRead16(sl.pmCap + 4);
            if (pm == 0xFFFFu || (pm & 3u) != 0)
                continue;
            if (sl.requireNsr && !vgaForce && !(pm & 0x0008u))
                continue; // refuse to D3hot VGA unless No_Soft_Reset or explicit 0x80 force
            for (uint32_t k = 0; k < 16; k++)
                sl.savedHdr[k] = sl.dev->configRead32(static_cast<UInt8>(k * 4));
            sl.savedCmd = sl.dev->configRead16(kIOPCIConfigCommand);
            if (sl.pcieCap) {
                sl.savedDevCtl  = sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x08));
                sl.savedLnkCtl  = sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x10));
                sl.savedDevCtl2 = sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x28));
            }
            if (sl.msiCap)
                saveMsiRegs(sl.dev, sl.msiCap, sl.savedMsi);
            if (sl.msixCap)
                sl.savedMsixCtrl = sl.dev->configRead16(static_cast<UInt8>(sl.msixCap + 2));
            if (!sl.isBridge && (sl.d3Bit == 0x001u || sl.d3Bit == 0x200u || sl.d3Bit == 0x400u || anyEp) &&
                (sl.savedCmd & kIOPCICommandBusMaster)) {
                sl.dev->configWrite16(kIOPCIConfigCommand,
                                      static_cast<uint16_t>(sl.savedCmd & ~kIOPCICommandBusMaster));
            }
            sl.dev->configWrite16(sl.pmCap + 4, static_cast<uint16_t>((pm & ~0x8003u) | 3u));
            IODelay(200);
            sl.d3Set = true;
            putD3++;
        }
        // Snapshot endpoints right after Pass 0 (before Pass 1 puts bridges in D3hot), and bridges after Pass 1
        for (uint32_t i = 0; i < pciCount; i++) {
            const PciSlot &sl = pciList[i];
            if (sl.isBridge != wantBridge)
                continue;
            const uint16_t pm = sl.dev->configRead16(sl.pmCap + 4);
            if (pm == 0xFFFFu)
                continue;
            if ((pm & 3u) == 0 || sl.d3Set) {
                if (pos + 36 < sizeof(gLastPciD0)) {
                    int w = snprintf(gLastPciD0 + pos, sizeof(gLastPciD0) - pos,
                                     "%s%x:%x.%x(%04x:%04x)=D%u%s",
                                     pos ? " " : "", sl.bus, sl.devNum, sl.fn, sl.vid, sl.did,
                                     pm & 3u, sl.d3Set ? "*" : "");
                    if (w > 0) pos += static_cast<size_t>(w);
                }
            }
        }
    }
    gSt.d3HotCount = putD3;
    if (pos == 0)
        snprintf(gLastPciD0, sizeof(gLastPciD0), "all-D3");
}

void PhxS0ix::pciWake() {
    // Pass 0: bridges FIRST; Pass 1: endpoints SECOND
    for (int pass = 0; pass < 2; pass++) {
        const bool wantBridge = (pass == 0);
        bool any = false;
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.d3Set || sl.isBridge != wantBridge)
                continue;
            if (!wantBridge) {
                for (int w = 0; w < 100 && sl.dev->configRead16(0) == 0xFFFFu; w++)
                    IODelay(1000);
            }
            const uint16_t pm = sl.dev->configRead16(sl.pmCap + 4);
            if (pm != 0xFFFFu) {
                sl.dev->configWrite16(sl.pmCap + 4, static_cast<uint16_t>(pm & ~0x8003u));
                any = true;
            }
        }
        if (any)
            IODelay(10000);
        for (uint32_t i = 0; i < pciCount; i++) {
            PciSlot &sl = pciList[i];
            if (!sl.d3Set || sl.isBridge != wantBridge)
                continue;
            if (!sl.isBridge) {
                for (int w = 0; w < 50; w++) {
                    const uint16_t vidNow = sl.dev->configRead16(0);
                    const uint16_t pmNow  = (vidNow != 0xFFFFu) ? sl.dev->configRead16(sl.pmCap + 4) : 0xFFFFu;
                    if (vidNow != 0xFFFFu && pmNow != 0xFFFFu && (pmNow & 3u) == 0u)
                        break;
                    IODelay(1000);
                }
                if (sl.dev->configRead16(0) == 0xFFFFu) {
                    sl.d3Set = false;
                    continue;
                }
            }
            if (sl.isBridge) {
                if (sl.dev->configRead32(0x18) != sl.savedHdr[6]) {
                    for (uint32_t k = 6; k <= 15; k++)
                        sl.dev->configWrite32(static_cast<UInt8>(k * 4), sl.savedHdr[k]);
                }
            } else {
                bool reset = false;
                for (uint32_t k = 4; k <= 9; k++) {
                    if (sl.dev->configRead32(static_cast<UInt8>(k * 4)) != sl.savedHdr[k]) {
                        reset = true;
                        break;
                    }
                }
                if (reset) {
                    sl.dev->configWrite32(0x0C, sl.savedHdr[3]);
                    for (uint32_t k = 4; k <= 9; k++)
                        sl.dev->configWrite32(static_cast<UInt8>(k * 4), sl.savedHdr[k]);
                    sl.dev->configWrite32(0x30, sl.savedHdr[12]);
                    sl.dev->configWrite32(0x3C, sl.savedHdr[15]);
                    if (sl.pcieCap) {
                        sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x08), sl.savedDevCtl);
                        sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x10), sl.savedLnkCtl);
                        sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x28), sl.savedDevCtl2);
                    }
                    if (sl.msiCap)
                        restoreMsiRegs(sl.dev, sl.msiCap, sl.savedMsi, true);
                    if (sl.msixCap)
                        sl.dev->configWrite16(static_cast<UInt8>(sl.msixCap + 2), sl.savedMsixCtrl);
                } else {
                    if (sl.pcieCap) {
                        if (sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x08)) != sl.savedDevCtl)
                            sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x08), sl.savedDevCtl);
                        if (sl.dev->configRead16(static_cast<UInt8>(sl.pcieCap + 0x28)) != sl.savedDevCtl2)
                            sl.dev->configWrite16(static_cast<UInt8>(sl.pcieCap + 0x28), sl.savedDevCtl2);
                    }
                    (void)restoreMsiRegs(sl.dev, sl.msiCap, sl.savedMsi, false);
                    if (sl.msixCap && (sl.savedMsixCtrl & 0x8000u) != 0) {
                        if (sl.dev->configRead16(static_cast<UInt8>(sl.msixCap + 2)) != sl.savedMsixCtrl)
                            sl.dev->configWrite16(static_cast<UInt8>(sl.msixCap + 2), sl.savedMsixCtrl);
                    }
                }
            }
            sl.dev->configWrite16(kIOPCIConfigCommand, sl.savedCmd);
            sl.d3Set = false;
        }
    }
}

bool PhxS0ix::ensureRootPci() {
    // EC MMIO (upstream ERAX 0xFE0B0400 / WUJIE 14 Pro ECF2 0xFE800400) is intentionally NOT mapped.
    // Find & retain AMD Phoenix Root Complex (00:00.0, 1022:14e8) once.
    if (!rootPciDev) {
        OSDictionary *match = IOService::serviceMatching("IOPCIDevice");
        if (match) {
            OSIterator *iter = IOService::getMatchingServices(match);
            match->release();
            if (iter) {
                IOPCIDevice *found = nullptr;
                while (IOService *s = OSDynamicCast(IOService, iter->getNextObject())) {
                    IOPCIDevice *pci = OSDynamicCast(IOPCIDevice, s);
                    if (!pci)
                        continue;
                    if (pci->getBusNumber() == 0 && pci->getDeviceNumber() == 0 && pci->getFunctionNumber() == 0) {
                        uint16_t vid = pci->configRead16(kIOPCIConfigVendorID);
                        uint16_t did = pci->configRead16(kIOPCIConfigDeviceID);
                        if (vid == 0x1022u && did == 0x14e8u) {
                            pci->retain();
                            found = pci;
                            break;
                        }
                    }
                }
                iter->release();
                if (found) {
                    bool installed = false;
                    if (pmcLock) IOLockLock(pmcLock);
                    if (!rootPciDev) {
                        rootPciDev = found;
                        installed = true;
                    }
                    if (pmcLock) IOLockUnlock(pmcLock);
                    if (!installed)
                        found->release();
                }
            }
        }
    }

    // 3. One-time read-only boot snapshot of MP1 RSMU mailbox (0x03B10528/0x03B10578/0x03B10998)
    if (rootPciDev && !gRsmuBoot.valid) {
        bool captured = false;
        if (pmcLock) IOLockLock(pmcLock);
        if (!gRsmuBoot.valid) {
            rootPciDev->configWrite32(0x60, kSmnRsmuMsg);
            gRsmuBoot.msg = rootPciDev->configRead32(0x64);
            rootPciDev->configWrite32(0x60, kSmnRsmuResp);
            gRsmuBoot.resp = rootPciDev->configRead32(0x64);
            for (uint32_t i = 0; i < 6u; i++) {
                rootPciDev->configWrite32(0x60, kSmnRsmuArg0 + i * 4u);
                gRsmuBoot.arg[i] = rootPciDev->configRead32(0x64);
            }
            gRsmuBoot.valid = true;
            captured = true;
        }
        if (pmcLock) IOLockUnlock(pmcLock);
        if (captured) {
            IOLog("PhxS0ix: RSMU boot snap msg=0x%x resp=0x%x arg0=0x%x arg1=0x%x\n",
                  gRsmuBoot.msg, gRsmuBoot.resp, gRsmuBoot.arg[0], gRsmuBoot.arg[1]);
        }
    }
    return rootPciDev != nullptr;
}

void PhxS0ix::probePmc() {
    if (!ensureRootPci()) {
        IOLog("PhxS0ix: AMD Phoenix root complex (1022:14e8) not found\n");
        return;
    }

    // Read AMD PMC MMIO base via SMN index 0x60 / data 0x64
    if (pmcLock) IOLockLock(pmcLock);
    rootPciDev->configWrite32(0x60, kSmnPmcBaseLo);
    const uint32_t lo = rootPciDev->configRead32(0x64) & 0xFFF00000u;
    rootPciDev->configWrite32(0x60, kSmnPmcBaseHi);
    const uint32_t hi = rootPciDev->configRead32(0x64) & 0x0000FFFFu;
    if (pmcLock) IOLockUnlock(pmcLock);
    const uint64_t base = (static_cast<uint64_t>(hi) << 32) | lo;
    if (!base || base == 0xFFFFFFFF00000000ull || lo == 0xFFF00000u) {
        IOLog("PhxS0ix: invalid PMC SMN base lo=0x%x hi=0x%x\n", lo, hi);
        return;
    }

    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
        base + kPmcBaseOffset, kPmcMapSize, kIODirectionInOut);
    if (!md)
        return;
    pmcMap = md->map(kIOMapInhibitCache);
    md->release();
    if (!pmcMap)
        return;

    pmcReg = reinterpret_cast<volatile uint32_t *>(pmcMap->getVirtualAddress());
    const uint32_t idlemask = pmcReg[kPmcRegScratch / 4];
    if (idlemask == 0xFFFFFFFFu) {
        pmcReg = nullptr;
        OSSafeReleaseNULL(pmcMap);
        return;
    }
    gLivePmcReg = pmcReg;
    gSt.pmcReady = 1;
    gSt.pmcIdleMaskBoot = static_cast<int>(idlemask);
    gSt.pmcScr1Boot     = static_cast<int>(pmcReg[kPmcRegScr1 / 4]);
    gSt.pmcScr4Boot     = static_cast<int>(pmcReg[kPmcRegScr4 / 4]);
    setProperty("PhxPMCBase", base + kPmcBaseOffset, 64);
    IOLog("PhxS0ix: mapped AMD Phoenix PMC @ 0x%llx (idlemask=0x%08x)\n",
          static_cast<unsigned long long>(base + kPmcBaseOffset), idlemask);

    // Map FCH SSC (0xFED81100) for hardware 48 MHz S0i3 entry/exit residency counter
    if (IOMemoryDescriptor *fmd = IOMemoryDescriptor::withPhysicalAddress(0xFED81100ull, 0x800u, kIODirectionIn)) {
        fchMap = fmd->map(kIOMapInhibitCache);
        fmd->release();
        if (fchMap)
            fchReg = reinterpret_cast<volatile uint32_t *>(fchMap->getVirtualAddress());
    }
    // Map FCH SMI/PM (0xFED80200..0xFED803FF), FCH GPIO (0xFED81500..0xFED818FF), IOAPIC (0xFEC00000..0xFEC000FF)
    if (IOMemoryDescriptor *smd = IOMemoryDescriptor::withPhysicalAddress(0xFED80200ull, 0x200u, kIODirectionIn)) {
        fchSmiMap = smd->map(kIOMapInhibitCache);
        smd->release();
        if (fchSmiMap)
            gFchSmiReg = reinterpret_cast<volatile uint8_t *>(fchSmiMap->getVirtualAddress());
    }
    if (IOMemoryDescriptor *gmd = IOMemoryDescriptor::withPhysicalAddress(0xFED81500ull, 0x400u, kIODirectionInOut)) {
        fchGpioMap = gmd->map(kIOMapInhibitCache);
        gmd->release();
        if (fchGpioMap)
            gFchGpioReg = reinterpret_cast<volatile uint32_t *>(fchGpioMap->getVirtualAddress());
    }
    if (IOMemoryDescriptor *amd = IOMemoryDescriptor::withPhysicalAddress(0xFED81E00ull, 0x100u, kIODirectionIn)) {
        fchAoacMap = amd->map(kIOMapInhibitCache);
        amd->release();
        if (fchAoacMap)
            gFchAoacReg = reinterpret_cast<volatile uint16_t *>(fchAoacMap->getVirtualAddress());
    }
    if (IOMemoryDescriptor *imd = IOMemoryDescriptor::withPhysicalAddress(0xFEC00000ull, 0x100u, kIODirectionInOut)) {
        ioapicMap = imd->map(kIOMapInhibitCache);
        imd->release();
        if (ioapicMap)
            gIoapicReg = reinterpret_cast<volatile uint32_t *>(ioapicMap->getVirtualAddress());
    }
}

void PhxS0ix::probeHpet() {
    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
        0xFED00000ull, 0x1000u, kIODirectionInOut);
    if (!md)
        return;
    hpetMap = md->map(kIOMapInhibitCache);
    md->release();
    if (!hpetMap)
        return;
    hpetReg = reinterpret_cast<volatile uint32_t *>(hpetMap->getVirtualAddress());
    const uint32_t cap0 = hpetReg[0];
    const uint32_t cap1 = hpetReg[1];
    if (cap0 == 0xFFFFFFFFu || cap1 == 0xFFFFFFFFu || (cap0 & 0xFFu) == 0) {
        hpetReg = nullptr;
        OSSafeReleaseNULL(hpetMap);
    }
}

void PhxS0ix::hpetClearMatches() {
    if (!hpetReg)
        return;
    const uint32_t gcap = hpetReg[0];
    uint32_t ntim = ((gcap >> 8) & 0x1Fu) + 1u;
    if (ntim > 32u) ntim = 32u;
    if (hpetReg[0x10 / 4] & 1u)
        return; // HPET running; do not touch active timers
    const uint32_t cntLo = hpetReg[0xF0 / 4];
    const uint32_t cntHi = hpetReg[0xF4 / 4];
    const uint32_t repl  = (cntLo == 0xFFFFFFFFu) ? 0xFFFFFFFEu : 0xFFFFFFFFu;
    int fixed = 0;
    for (uint32_t t = 0; t < ntim; t++) {
        const uint32_t base = (0x100u + t * 0x20u) / 4u;
        if (base + 3u >= 256u)
            break;
        const uint32_t cfg = hpetReg[base];
        if (cfg & (1u << 2))
            continue; // INT_ENB_CNF set
        const bool is64 = ((cfg & (1u << 5)) != 0) && ((cfg & (1u << 8)) == 0);
        const uint32_t cmpLo = hpetReg[base + 2u];
        const uint32_t cmpHi = is64 ? hpetReg[base + 3u] : 0u;
        if (cmpLo == cntLo && (!is64 || cmpHi == cntHi)) {
            hpetReg[base + 2u] = repl;
            if (is64) hpetReg[base + 3u] = 0xFFFFFFFFu;
            fixed++;
        }
    }
    if (fixed) {
        OSSynchronizeIO();
        gSt.hpetFixCount += fixed;
    }
}

int PhxS0ix::pmcSendCmd(uint32_t arg, uint32_t *dataOut, uint8_t msg, bool wantData) {
    if (!pmcReg || !pmcLock)
        return -1;
    IOLockLock(pmcLock);

    // Wait for prior command to settle
    uint32_t val = 0;
    for (int i = 0; i < 10000; i++) {
        val = pmcReg[kPmcRegRsp / 4];
        if (val != 0) break;
        IODelay(50);
    }
    if (val == 0) {
        IOLockUnlock(pmcLock);
        return -2;
    }

    pmcReg[kPmcRegRsp / 4] = 0;
    pmcReg[kPmcRegArg / 4] = arg;
    OSSynchronizeIO();
    pmcReg[kPmcRegMsg / 4] = msg;
    OSSynchronizeIO();

    val = 0;
    for (int i = 0; i < 10000; i++) {
        val = pmcReg[kPmcRegRsp / 4];
        if (val != 0) break;
        IODelay(50);
    }
    int rc = 0;
    if (val == 0) {
        rc = -3;
    } else if (val == kPmcResultOk) {
        if (wantData && dataOut) {
            IODelay(2500);
            *dataOut = pmcReg[kPmcRegArg / 4];
        }
    } else {
        rc = static_cast<int>(val);
    }
    IOLockUnlock(pmcLock);
    return rc;
}

uint32_t PhxS0ix::smnPeek(uint32_t addr) {
    if (!rootPciDev || !pmcLock)
        return 0xFFFFFFFFu;
    IOLockLock(pmcLock);
    rootPciDev->configWrite32(0x60, addr);
    const uint32_t v = rootPciDev->configRead32(0x64);
    IOLockUnlock(pmcLock);
    gRsmuLast.peekAddr = addr;
    gRsmuLast.peekVal  = v;
    return v;
}

int PhxS0ix::rsmuSend(uint32_t msg, uint32_t arg0, uint32_t arg1, uint32_t *outResp, uint32_t *outArg0) {
    if (!rootPciDev || !pmcLock)
        return -1;
    if (inDeepIdle || sawDeepIdleSleep || gQuiesced || __atomic_load_n(&gIdleSleepHold, __ATOMIC_ACQUIRE)) {
        gRsmuLast.deferCnt++;
        return -5;
    }
    IOLockLock(pmcLock);
    auto rd = [&](uint32_t a) -> uint32_t {
        rootPciDev->configWrite32(0x60, a);
        return rootPciDev->configRead32(0x64);
    };
    auto wr = [&](uint32_t a, uint32_t v) {
        rootPciDev->configWrite32(0x60, a);
        rootPciDev->configWrite32(0x64, v);
    };

    uint32_t resp = 0;
    for (int i = 0; i < 500; i++) {
        resp = rd(kSmnRsmuResp);
        if (resp != 0 && resp != 0xFFFFFFFFu) break;
        IODelay(100);
    }
    if (resp == 0 || resp == 0xFFFFFFFFu) {
        gRsmuLast.msg = msg; gRsmuLast.arg0 = arg0; gRsmuLast.arg1 = arg1;
        gRsmuLast.resp = resp; gRsmuLast.out0 = 0; gRsmuLast.rc = -2;
        gRsmuLast.errCnt++;
        IOLockUnlock(pmcLock);
        IOLog("PhxS0ix: RSMU abort msg=0x%x initial resp=0x%x\n", msg, resp);
        return -2;
    }

    wr(kSmnRsmuResp, 0);
    bool cleared = false;
    for (int i = 0; i < 500; i++) {
        resp = rd(kSmnRsmuResp);
        if (resp == 0) { cleared = true; break; }
        wr(kSmnRsmuResp, 0);
        IODelay(100);
    }
    if (!cleared) {
        gRsmuLast.msg = msg; gRsmuLast.arg0 = arg0; gRsmuLast.arg1 = arg1;
        gRsmuLast.resp = resp; gRsmuLast.out0 = 0; gRsmuLast.rc = -3;
        gRsmuLast.errCnt++;
        IOLockUnlock(pmcLock);
        IOLog("PhxS0ix: RSMU resp did not clear (0x%x)\n", resp);
        return -3;
    }

    wr(kSmnRsmuArg0 + 0u, arg0);
    wr(kSmnRsmuArg0 + 4u, arg1);
    for (uint32_t i = 2u; i < 6u; i++)
        wr(kSmnRsmuArg0 + i * 4u, 0);
    wr(kSmnRsmuMsg, msg);

    resp = 0;
    for (int i = 0; i < 2500; i++) {
        resp = rd(kSmnRsmuResp);
        if (resp != 0) break;
        IODelay(100);
    }
    const uint32_t out0 = rd(kSmnRsmuArg0);
    int rc = (resp == 0) ? -4 : ((resp == 1u) ? 0 : static_cast<int>(resp));
    gRsmuLast.msg = msg; gRsmuLast.arg0 = arg0; gRsmuLast.arg1 = arg1;
    gRsmuLast.resp = resp; gRsmuLast.out0 = out0; gRsmuLast.rc = rc;
    if (rc == 0) gRsmuLast.okCnt++; else gRsmuLast.errCnt++;
    if (outResp) *outResp = resp;
    if (outArg0) *outArg0 = out0;
    IOLockUnlock(pmcLock);
    IOLog("PhxS0ix: RSMU msg=0x%x arg0=%u(0x%x) arg1=0x%x -> resp=0x%x out0=0x%x rc=%d\n",
          msg, arg0, arg0, arg1, resp, out0, rc);
    return rc;
}

int PhxS0ix::applyRsmuProfile(int mode) {
    (void)mode;
    gRsmuLast.deferCnt++;
    IOLog("PhxS0ix: RSMU ITS0/P3TA profile override is disabled on WUJIE 14 Pro\n");
    return -10;
}

void PhxS0ix::formatRsmuStat(char *out, size_t cap) {
    if (!rootPciDev || !pmcLock) {
        snprintf(out, cap, "rootpci_unavailable");
        return;
    }
    IOLockLock(pmcLock);
    auto rd = [&](uint32_t a) -> uint32_t {
        rootPciDev->configWrite32(0x60, a);
        return rootPciDev->configRead32(0x64);
    };
    const uint32_t lmsg  = rd(kSmnRsmuMsg);
    const uint32_t lresp = rd(kSmnRsmuResp);
    const uint32_t la0   = rd(kSmnRsmuArg0);
    const uint32_t la1   = rd(kSmnRsmuArg0 + 4u);
    IOLockUnlock(pmcLock);
    snprintf(out, cap,
             "boot: msg=0x%x resp=0x%x a0=0x%x a1=0x%x | live: msg=0x%x resp=0x%x a0=0x%x a1=0x%x | prof: disabled(wujie14pro) | last: msg=0x%x arg=0x%x(%u) resp=0x%x out=0x%x rc=%d ok=%u err=%u def=%u | peek: 0x%x=0x%x",
             gRsmuBoot.msg, gRsmuBoot.resp, gRsmuBoot.arg[0], gRsmuBoot.arg[1],
             lmsg, lresp, la0, la1,
             gRsmuLast.msg, gRsmuLast.arg0, gRsmuLast.arg0, gRsmuLast.resp, gRsmuLast.out0,
             gRsmuLast.rc, gRsmuLast.okCnt, gRsmuLast.errCnt, gRsmuLast.deferCnt,
             gRsmuLast.peekAddr, gRsmuLast.peekVal);
}

bool PhxS0ix::pmcSetupMetrics() {
    if (!pmcReg)
        return false;
    if (gSt.pmcSmuVer == 0) {
        uint32_t ver = 0;
        if (pmcSendCmd(0, &ver, kSmuMsgGetVer, true) == 0)
            gSt.pmcSmuVer = static_cast<int>(ver);
    }
    if (gSt.pmcActiveIps == 0) {
        uint32_t ips = 0;
        if (pmcSendCmd(0, &ips, kSmuMsgSupConstr, true) == 0)
            gSt.pmcActiveIps = static_cast<int>(ips);
    }
    if (!metricsVirt) {
        uint32_t lo = 0, hi = 0;
        if (pmcSendCmd(0, &lo, kSmuMsgLogLo, true) == 0 &&
            pmcSendCmd(0, &hi, kSmuMsgLogHi, true) == 0) {
            const uint64_t phys = (static_cast<uint64_t>(hi) << 32) | lo;
            if (phys) {
                IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
                    phys, sizeof(AmdSmuMetrics), kIODirectionInOut);
                if (md) {
                    metricsMap = md->map(kIOMapInhibitCache);
                    md->release();
                    if (metricsMap)
                        metricsVirt = reinterpret_cast<volatile const uint8_t *>(metricsMap->getVirtualAddress());
                }
            }
        }
    }
    if (!metricsVirt)
        return false;
    volatile uint32_t *z = const_cast<volatile uint32_t *>(reinterpret_cast<volatile const uint32_t *>(metricsVirt));
    for (size_t i = 0; i < sizeof(AmdSmuMetrics) / 4; i++)
        z[i] = 0;
    OSSynchronizeIO();
    (void)pmcSendCmd(0, nullptr, kSmuMsgLogReset, false);
    (void)pmcSendCmd(0, nullptr, kSmuMsgLogStart, false);
    return true;
}

void PhxS0ix::pmcReadMetrics() {
    if (!metricsVirt)
        return;
    AmdSmuMetrics m;
    bzero(&m, sizeof(m));
    const volatile uint32_t *src = reinterpret_cast<volatile const uint32_t *>(metricsVirt);
    uint32_t *dst = reinterpret_cast<uint32_t *>(&m);
    for (size_t i = 0; i < sizeof(m) / 4; i++)
        dst[i] = src[i];

    gSt.s0i3Status    = static_cast<int>(m.s0i3_last_entry_status);
    gSt.s0i3HintCount = static_cast<int>(m.hint_count);
    gSt.s0i3LastUs    = static_cast<int>(m.timein_s0i3_lastcapture);
    gSt.s0i3LastMs    = static_cast<int>(m.timein_s0i3_lastcapture / 1000ull);
    gSt.s0i3TotalUs   = static_cast<int>(m.timein_s0i3_totaltime);
    gSt.swDripsLastUs = static_cast<int>(m.timein_swdrips_lastcapture);

    size_t pos = 0;
    gLastBlockers[0] = '\0';
    const uint32_t activeMask = static_cast<uint32_t>(gSt.pmcActiveIps);
    // Phoenix table_version == 3 stores 16-entry stride (0..14 real IPs, [15] static, [16..30] totaltime)
    const int maxIps = (m.table_version == 3u) ? 15 : 21;
    for (int i = 0; i < maxIps && pos + 32 < sizeof(gLastBlockers); i++) {
        if (activeMask && !(activeMask & (1u << i)))
            continue;
        if (m.timecondition_notmet_lastcapture[i] > 0) {
            int w = snprintf(gLastBlockers + pos, sizeof(gLastBlockers) - pos,
                             "%s%s=%llu",
                             pos ? " " : "", kPsIpNames[i],
                             static_cast<unsigned long long>(m.timecondition_notmet_lastcapture[i]));
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
    if (pos == 0)
        snprintf(gLastBlockers, sizeof(gLastBlockers), "none");

    // Persist S0i3 outcome flags & idlemask_q low byte to CMOS (idx-2, idx-3) for post-reboot forensics
    uint8_t s0i3Flags = 0x80u;
    if (m.s0i3_last_entry_status != 0)                s0i3Flags |= 0x01u;
    if (m.timein_s0i3_lastcapture > 0)                s0i3Flags |= 0x02u;
    if (gSt.fchS0i3Us64 > 0)                          s0i3Flags |= 0x04u;
    if (m.timecondition_notmet_lastcapture[3] == 0)   s0i3Flags |= 0x08u; // VDD == 0
    if (m.timecondition_notmet_lastcapture[0] == 0)   s0i3Flags |= 0x10u; // DISPLAY == 0
    if (m.timecondition_notmet_lastcapture[5] == 0)   s0i3Flags |= 0x20u; // VCN == 0
    if (gSt.pmcOsHintErr != 0)                        s0i3Flags |= 0x40u;
    traceByte(2, s0i3Flags);
    if (m.timein_s0i3_lastcapture > 0) {
        uint64_t ds = m.timein_s0i3_lastcapture / 100000ull; // 0.1s ticks in real S0i3
        if (ds < 1) ds = 1;
        if (ds > 255) ds = 255;
        traceByte(3, static_cast<uint8_t>(ds));
    } else {
        traceByte(3, static_cast<uint8_t>(gSt.pmcIdleMaskQuiesce & 0xFF));
    }

    // Dump raw smu_metrics header + all non-zero [0..31] entries
    size_t rpos = 0;
    int rw = snprintf(gLastRawMetrics, sizeof(gLastRawMetrics),
                      "ver=%u s0i2=%u ent=%llu res=%llu",
                      m.table_version, m.timein_s0i2,
                      static_cast<unsigned long long>(m.timeentering_s0i3_lastcapture),
                      static_cast<unsigned long long>(m.timeto_resume_to_os_lastcapture));
    if (rw > 0) rpos = static_cast<size_t>(rw);
    for (int i = 0; i < 32 && rpos + 32 < sizeof(gLastRawMetrics); i++) {
        if (m.timecondition_notmet_lastcapture[i] != 0) {
            int w = snprintf(gLastRawMetrics + rpos, sizeof(gLastRawMetrics) - rpos,
                             " [%d]=%llu", i,
                             static_cast<unsigned long long>(m.timecondition_notmet_lastcapture[i]));
            if (w > 0) rpos += static_cast<size_t>(w);
        }
    }

    size_t hpos = 0;
    int hw = snprintf(gLastRawHex, sizeof(gLastRawHex),
                      "hdr: v=%x hc=%x st=%x s2=%x ent=%llx res=%llx s3=%llx sw=%llx |",
                      m.table_version, m.hint_count, m.s0i3_last_entry_status, m.timein_s0i2,
                      static_cast<unsigned long long>(m.timeentering_s0i3_lastcapture),
                      static_cast<unsigned long long>(m.timeto_resume_to_os_lastcapture),
                      static_cast<unsigned long long>(m.timein_s0i3_lastcapture),
                      static_cast<unsigned long long>(m.timein_swdrips_lastcapture));
    if (hw > 0) hpos = static_cast<size_t>(hw);
    for (int i = 0; i < 32 && hpos + 28 < sizeof(gLastRawHex); i++) {
        if (m.timecondition_notmet_lastcapture[i] != 0) {
            int w = snprintf(gLastRawHex + hpos, sizeof(gLastRawHex) - hpos,
                             " [%d]=0x%llx", i,
                             static_cast<unsigned long long>(m.timecondition_notmet_lastcapture[i]));
            if (w > 0) hpos += static_cast<size_t>(w);
        }
    }
    for (int i = 0; i < 32 && hpos + 28 < sizeof(gLastRawHex); i++) {
        if (m.timecondition_notmet_totaltime[i] != 0) {
            int w = snprintf(gLastRawHex + hpos, sizeof(gLastRawHex) - hpos,
                             " t[%d]=0x%llx", i,
                             static_cast<unsigned long long>(m.timecondition_notmet_totaltime[i]));
            if (w > 0) hpos += static_cast<size_t>(w);
        }
    }
}

void PhxS0ix::formatXhcDiag(char *out, size_t cap) {
    static const char *const kXhcLbl[kNumXhc] = { "XHC0", "XHC1", "XHC3", "XHC4" };
    size_t pos = 0;
    out[0] = '\0';
    for (uint32_t idx = 0; idx < kNumXhc; idx++) {
        const XhcSlot &xs = xhc[idx];
        if (!xs.dev)
            continue;
        const uint16_t pm = xs.dev->configRead16(xs.pmCap + 4);
        const uint16_t cmd = xs.dev->configRead16(kIOPCIConfigCommand);
        const uint32_t bar0 = xs.dev->configRead32(0x10);
        if (pos + 72 < cap) {
            int w = snprintf(out + pos, cap - pos, "%s%s(pm=0x%04x cmd=0x%04x b0=0x%x)",
                             pos ? " | " : "", kXhcLbl[idx], pm, cmd, bar0);
            if (w > 0) pos += static_cast<size_t>(w);
        }
        if (xs.mmio && xs.capLen >= 0x20u && (pm & 3u) == 0 && (cmd & 2u) != 0) {
            volatile uint32_t *op = reinterpret_cast<volatile uint32_t *>(xs.mmio + xs.capLen);
            const uint32_t ucmd = op[0];
            const uint32_t usts = op[1];
            if (pos + 40 < cap) {
                int w = snprintf(out + pos, cap - pos, " uc=0x%x us=0x%x", ucmd, usts);
                if (w > 0) pos += static_cast<size_t>(w);
            }
            const uint8_t np = (xs.maxPorts > 8u) ? 8u : xs.maxPorts;
            for (uint8_t p = 0; p < np && pos + 20 < cap; p++) {
                int w = snprintf(out + pos, cap - pos, " p%u=0x%x", p + 1u, op[(0x400u + p * 0x10u) / 4u]);
                if (w > 0) pos += static_cast<size_t>(w);
            }
        }
    }
    if (nhi1Dev && pos + 96 < cap) {
        const uint16_t pm = nhi1Dev->configRead16(nhi1PmCap + 4);
        const uint16_t cmd = nhi1Dev->configRead16(kIOPCIConfigCommand);
        const uint32_t b0 = nhi1Dev->configRead32(0x10);
        int w = snprintf(out + pos, cap - pos, "%sNHI1(pm=0x%04x cmd=0x%04x b0=0x%x)",
                         pos ? " | " : "", pm, cmd, b0);
        if (w > 0) pos += static_cast<size_t>(w);
        if (nhi1Reg && (pm & 3u) == 0 && (cmd & 2u) != 0 && pos + 80 < cap) {
            const uint32_t fwSts = nhi1Reg[0x800u / 4u];
            const uint32_t outCmd = nhi1Reg[0x804u / 4u];
            const uint32_t inDat = nhi1Reg[0x808u / 4u];
            const uint32_t inCmd = nhi1Reg[0x80Cu / 4u];
            w = snprintf(out + pos, cap - pos, " fw=0x%x out=0x%x ind=0x%x inc=0x%x",
                         fwSts, outCmd, inDat, inCmd);
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
    if (gLastXhcDiag[0] && pos + 16 < cap) {
        int w = snprintf(out + pos, cap - pos, " || last: %s", gLastXhcDiag);
        if (w > 0) pos += static_cast<size_t>(w);
    }
    if (pos == 0)
        snprintf(out, cap, "none");
}

void PhxS0ix::xhcPreSleep() {
    size_t pos = 0;
    gLastXhcDiag[0] = '\0';
    const int fix = gXhc1Fix;
    static constexpr uint32_t kPortscPreserve = 0x0E000200u | (0x3u << 14);

    for (uint32_t idx = 0; idx < 2u; idx++) {
        XhcSlot &xs = xhc[idx];
        xs.ppCleared = false;
        if (!xs.dev)
            continue;
        const uint16_t pm = xs.dev->configRead16(xs.pmCap + 4);
        const uint16_t cmd = xs.dev->configRead16(kIOPCIConfigCommand);
        if (pos + 64 < sizeof(gLastXhcDiag)) {
            int w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos,
                             "%spre_XHC%u(pm=0x%04x cmd=0x%04x)", pos ? " | " : "", idx, pm, cmd);
            if (w > 0) pos += static_cast<size_t>(w);
        }
        if (xs.mmio && xs.capLen >= 0x20u && (pm & 3u) == 0 && (cmd & 2u) != 0) {
            volatile uint32_t *op = reinterpret_cast<volatile uint32_t *>(xs.mmio + xs.capLen);
            const uint8_t np = (xs.maxPorts > 8u) ? 8u : xs.maxPorts;
            uint32_t psc[8]{};
            for (uint8_t p = 0; p < np; p++)
                psc[p] = op[(0x400u + p * 0x10u) / 4u];
            if (idx == 1u && (fix & 4)) {
                for (uint8_t p = 0; p < np; p++) {
                    if (psc[p] != 0xFFFFFFFFu && (psc[p] & (1u << 9))) {
                        op[(0x400u + p * 0x10u) / 4u] = psc[p] & (kPortscPreserve & ~(1u << 9));
                        xs.ppCleared = true;
                    }
                }
                if (xs.ppCleared)
                    IOSleep(10);
            } else if (idx == 1u && (fix & 2)) {
                for (uint8_t p = 0; p < np; p++) {
                    const uint32_t v = psc[p];
                    if (v != 0xFFFFFFFFu && (v & 1u) && (((v >> 5) & 0xFu) != 3u))
                        op[(0x400u + p * 0x10u) / 4u] = (v & kPortscPreserve) | (3u << 5) | (1u << 16);
                }
                IOSleep(15);
            }
            if (pos + 40 < sizeof(gLastXhcDiag)) {
                int w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos,
                                 " uc=0x%x us=0x%x", op[0], op[1]);
                if (w > 0) pos += static_cast<size_t>(w);
            }
            for (uint8_t p = 0; p < np && pos + 28 < sizeof(gLastXhcDiag); p++) {
                const uint32_t after = op[(0x400u + p * 0x10u) / 4u];
                int w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos, " p%u=0x%x", p + 1u, psc[p]);
                if (w > 0) pos += static_cast<size_t>(w);
                if (after != psc[p] && pos + 16 < sizeof(gLastXhcDiag)) {
                    w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos, "->0x%x", after);
                    if (w > 0) pos += static_cast<size_t>(w);
                }
            }
        }
    }
}

void PhxS0ix::xhcPostWake() {
    static constexpr uint32_t kPortscPreserve = 0x0E000200u | (0x3u << 14);
    XhcSlot &xs = xhc[1];
    if (!xs.dev || !xs.ppCleared || !xs.mmio || xs.capLen < 0x20u || xs.maxPorts == 0)
        return;
    for (int w = 0; w < 20; w++) {
        const uint16_t pm = xs.dev->configRead16(xs.pmCap + 4);
        const uint16_t cmd = xs.dev->configRead16(kIOPCIConfigCommand);
        if ((pm & 3u) == 0 && (cmd & 2u) != 0)
            break;
        IOSleep(10);
    }
    const uint16_t pm = xs.dev->configRead16(xs.pmCap + 4);
    const uint16_t cmd = xs.dev->configRead16(kIOPCIConfigCommand);
    if ((pm & 3u) == 0 && (cmd & 2u) != 0) {
        volatile uint32_t *op = reinterpret_cast<volatile uint32_t *>(xs.mmio + xs.capLen);
        const uint8_t np = (xs.maxPorts > 8u) ? 8u : xs.maxPorts;
        for (uint8_t p = 0; p < np; p++) {
            const uint32_t v = op[(0x400u + p * 0x10u) / 4u];
            if (v != 0xFFFFFFFFu && !(v & (1u << 9)))
                op[(0x400u + p * 0x10u) / 4u] = (v & kPortscPreserve) | (1u << 9);
        }
    }
    xs.ppCleared = false;
}

void PhxS0ix::xhcSleep() {
    static const char *const kXhcLbl[kNumXhc] = { "XHC0", "XHC1", "XHC3", "XHC4" };
    static constexpr uint32_t kPortscPreserve = 0x0E000200u | (0x3u << 14);
    const int fix = gXhc1Fix;
    size_t pos = strlen(gLastXhcDiag);
    const uint32_t im0 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    if (pos + 24 < sizeof(gLastXhcDiag)) {
        int w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos, "%sim0=0x%08x", pos ? " " : "", im0);
        if (w > 0) pos += static_cast<size_t>(w);
    }
    for (uint32_t idx = 0; idx < kNumXhc; idx++) {
        XhcSlot &xs = xhc[idx];
        xs.pmcsrModified = false;
        if (!xs.dev)
            continue;
        const uint16_t pmOrig = xs.dev->configRead16(xs.pmCap + 4);
        xs.savedPmcsr = pmOrig;
        if (idx == 1u && (fix & 8) && pmOrig != 0xFFFFu && xs.mmio && xs.capLen >= 0x20u &&
            (xs.savedBar0 & ~0xFu) >= 0x100000u) {
            // Bring XHC1 D3hot -> D0, restore BAR0/MEM, cleanly HALT + HCRST + clear W1C (+ optional PP=0), return to D3hot(PME_EN=0)
            xs.dev->configWrite16(xs.pmCap + 4, 0x8000u);
            IODelay(10000);
            xs.dev->configWrite32(0x10, xs.savedBar0);
            if ((xs.savedBar0 & 0x6u) == 0x4u)
                xs.dev->configWrite32(0x14, xs.savedBar1);
            xs.dev->configWrite16(kIOPCIConfigCommand, 0x0402u); // MEM=1, BME=0, INTx_DIS=1
            IODelay(1000);
            const uint32_t cap0 = *reinterpret_cast<volatile uint32_t *>(xs.mmio);
            if (cap0 != 0xFFFFFFFFu && (cap0 & 0xFFu) == xs.capLen) {
                volatile uint32_t *op = reinterpret_cast<volatile uint32_t *>(xs.mmio + xs.capLen);
                const uint32_t uc0 = op[0];
                const uint32_t us0 = op[1];
                op[0] = uc0 & ~1u; // clear Run/Stop
                OSSynchronizeIO();
                for (int w = 0; w < 200 && !(op[1] & 1u); w++) IODelay(100);
                op[0] = (op[0] & ~1u) | 2u; // HCRST
                OSSynchronizeIO();
                for (int w = 0; w < 500 && ((op[0] & 2u) || (op[1] & (1u << 11))); w++) IODelay(100);
                const uint8_t np = (xs.maxPorts > 8u) ? 8u : xs.maxPorts;
                for (uint8_t p = 0; p < np; p++) {
                    const uint32_t pv = op[(0x400u + p * 0x10u) / 4u];
                    if (pv != 0xFFFFFFFFu) {
                        uint32_t nv = (pv & kPortscPreserve) | 0x00FE0000u; // W1C all status change bits
                        if (fix & 4) nv &= ~(1u << 9); // PP=0
                        op[(0x400u + p * 0x10u) / 4u] = nv;
                    }
                }
                op[1] = 0x0000001Cu; // W1C HSE/EINT/PCD
                OSSynchronizeIO();
                IODelay(2000);
                const uint32_t uc1 = op[0];
                const uint32_t us1 = op[1];
                const uint32_t p1 = (np >= 1u) ? op[0x400u / 4u] : 0u;
                const uint32_t p2 = (np >= 2u) ? op[0x410u / 4u] : 0u;
                if (pos + 96 < sizeof(gLastXhcDiag)) {
                    int w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos,
                                     " rst(uc=0x%x->0x%x us=0x%x->0x%x p1=0x%x p2=0x%x)",
                                     uc0, uc1, us0, us1, p1, p2);
                    if (w > 0) pos += static_cast<size_t>(w);
                }
            } else if (pos + 28 < sizeof(gLastXhcDiag)) {
                int w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos, " rst(cap=0x%x)", cap0);
                if (w > 0) pos += static_cast<size_t>(w);
            }
            xs.dev->configWrite16(kIOPCIConfigCommand, 0x0400u); // MEM=0
            xs.dev->configWrite16(xs.pmCap + 4, 0x8003u);       // D3hot, PME_EN=0, W1C PME_STS
            IODelay(10000);
            xs.pmcsrModified = true;
        } else if (idx == 1u && (fix & 1) && pmOrig != 0xFFFFu && (pmOrig & 3u) == 3u) {
            xs.dev->configWrite16(xs.pmCap + 4, static_cast<uint16_t>((pmOrig & ~0x0103u) | 0x8003u));
            IODelay(200);
            xs.pmcsrModified = true;
        }
        const uint16_t pmNow = xs.dev->configRead16(xs.pmCap + 4);
        if (pos + 36 < sizeof(gLastXhcDiag)) {
            int w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos,
                             " %s=0x%04x->0x%04x", kXhcLbl[idx], pmOrig, pmNow);
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
    const uint32_t im1 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    if (pos + 24 < sizeof(gLastXhcDiag)) {
        int w = snprintf(gLastXhcDiag + pos, sizeof(gLastXhcDiag) - pos, " im1=0x%08x", im1);
        if (w > 0) pos += static_cast<size_t>(w);
    }
}

void PhxS0ix::formatXhcPciDiff(char *out, size_t cap) {
    size_t pos = 0;
    out[0] = '\0';
    if (!xhc[0].dev || !xhc[1].dev || !xhc[2].dev || !xhc[3].dev) {
        snprintf(out, cap, "missing_xhc");
        return;
    }
    for (uint32_t off = 0; off < 0x300u && pos + 56 < cap; off += 4u) {
        const uint32_t v0 = xhc[0].dev->extendedConfigRead32(off);
        const uint32_t v1 = xhc[1].dev->extendedConfigRead32(off);
        const uint32_t v3 = xhc[2].dev->extendedConfigRead32(off);
        const uint32_t v4 = xhc[3].dev->extendedConfigRead32(off);
        if (v1 != v0 || v1 != v3 || v1 != v4) {
            const bool uniq = (v1 != v0 && v1 != v3 && v1 != v4);
            int w = snprintf(out + pos, cap - pos, "%s%s0x%03x:%x/%x/%x/%x",
                             pos ? " " : "", uniq ? "*" : "", off, v0, v1, v3, v4);
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
    if (pos == 0)
        snprintf(out, cap, "identical");
}

void PhxS0ix::xhcWake() {
    XhcSlot &xs = xhc[1];
    if (xs.dev && xs.pmcsrModified) {
        xs.dev->configWrite16(xs.pmCap + 4, xs.savedPmcsr);
        xs.pmcsrModified = false;
    }
}

namespace {
struct __attribute__((packed)) NhiRingDesc {
    uint64_t phys;
    uint32_t meta; // [11:0]=length, [15:12]=eof, [19:16]=sof, [31:20]=flags (0x2=DONE, 0x4=POSTED)
    uint32_t time;
};
static_assert(sizeof(NhiRingDesc) == 16, "NhiRingDesc size");

static inline uint32_t nhiCrc32cBe(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0x82F63B78u) : (crc >> 1);
    }
    return __builtin_bswap32(~crc);
}
} // namespace

bool PhxS0ix::nhi1EnsureDma() {
    if (nhi1DmaDesc && nhi1DmaVirt && nhi1DmaPhys)
        return true;
    IOBufferMemoryDescriptor *md = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, 4096u, 0x00000000FFFFF000ull);
    if (!md)
        return false;
    if (md->prepare() != kIOReturnSuccess) {
        md->release();
        return false;
    }
    const IOPhysicalAddress pa = md->getPhysicalAddress();
    void *va = md->getBytesNoCopy();
    if (!pa || !va) {
        md->complete();
        md->release();
        return false;
    }
    bzero(va, 4096u);
    nhi1DmaDesc = md;
    nhi1DmaVirt = static_cast<uint8_t *>(va);
    nhi1DmaPhys = static_cast<uint64_t>(pa);
    return true;
}

bool PhxS0ix::nhi1RingOpen() {
    if (!nhi1Dev || !nhi1Bar || !nhi1EnsureDma())
        return false;
    const uint16_t pm = nhi1Dev->configRead16(nhi1PmCap + 4);
    if ((pm & 3u) != 0)
        return false;
    const uint16_t cmd = nhi1Dev->configRead16(kIOPCIConfigCommand);
    if ((cmd & 0x0006u) != 0x0006u)
        nhi1Dev->configWrite16(kIOPCIConfigCommand, static_cast<uint16_t>(cmd | 0x0006u));
    auto wr32 = [&](uint32_t off, uint32_t v) {
        *reinterpret_cast<volatile uint32_t *>(nhi1Bar + off) = v;
    };
    auto wr16 = [&](uint32_t off, uint16_t v) {
        *reinterpret_cast<volatile uint16_t *>(nhi1Bar + off) = v;
    };
    // Stop TX0/RX0 before reconfiguring
    wr32(0x19800u, 0u);
    wr32(0x29800u, 0u);
    OSSynchronizeIO();
    IODelay(500);

    bzero(nhi1DmaVirt, 4096u);
    const uint64_t txRingPa = nhi1DmaPhys + 0x000u;
    const uint64_t rxRingPa = nhi1DmaPhys + 0x100u;
    static constexpr uint32_t kRingSize = 16u;
    static constexpr uint32_t kRxBufSz  = 128u;

    // TX Ring 0
    wr32(0x00000u, static_cast<uint32_t>(txRingPa));
    wr32(0x00004u, static_cast<uint32_t>(txRingPa >> 32));
    wr32(0x00008u, 0u);
    wr32(0x0000Cu, kRingSize);
    wr32(0x19804u, 0u);
    wr32(0x19800u, 0xC0000000u); // RING_FLAG_ENABLE | RING_FLAG_RAW

    // RX Ring 0
    wr32(0x08000u, static_cast<uint32_t>(rxRingPa));
    wr32(0x08004u, static_cast<uint32_t>(rxRingPa >> 32));
    wr32(0x08008u, 0u);
    wr32(0x0800Cu, (kRxBufSz << 16) | kRingSize);
    wr32(0x29804u, 0u);
    wr32(0x29800u, 0xC0000000u); // RING_FLAG_ENABLE | RING_FLAG_RAW
    OSSynchronizeIO();

    volatile NhiRingDesc *rxD = reinterpret_cast<volatile NhiRingDesc *>(nhi1DmaVirt + 0x100u);
    for (uint32_t i = 0; i < 8u; i++) {
        rxD[i].phys = nhi1DmaPhys + 0x400u + i * kRxBufSz;
        rxD[i].time = 0u;
        rxD[i].meta = (0x4u << 20); // RING_DESC_POSTED
    }
    OSSynchronizeIO();
    wr16(0x08008u, 8u); // RX cons = 8
    OSSynchronizeIO();
    nhi1TxHead = 0u;
    nhi1RxHead = 8u;
    nhi1RxTail = 0u;
    IODelay(200);
    return true;
}

void PhxS0ix::nhi1RingClose() {
    if (!nhi1Bar)
        return;
    *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x19800u) = 0u;
    *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x29800u) = 0u;
    OSSynchronizeIO();
    IODelay(1000);
}

bool PhxS0ix::nhi1CfgXfer(uint8_t eofType, uint16_t dwOff, uint32_t writeVal, uint32_t *readOut, uint32_t *dbgOut) {
    if (!nhi1Bar || !nhi1DmaVirt)
        return false;
    static constexpr uint32_t kRingSize = 16u;
    static constexpr uint32_t kRxBufSz  = 128u;
    const uint8_t seq = (nhi1Seq++) & 3u;
    uint32_t *txPkt = reinterpret_cast<uint32_t *>(nhi1DmaVirt + 0x200u);
    txPkt[0] = 0u; // route_hi = 0 (Host Router)
    txPkt[1] = 0u; // route_lo = 0
    const uint32_t addrHost = (static_cast<uint32_t>(dwOff) & 0x1FFFu) |
                              (1u << 13) |   // length = 1 dword
                              (0u << 19) |   // port = 0
                              (2u << 25) |   // TB_CFG_SWITCH = 2
                              (static_cast<uint32_t>(seq) << 27);
    txPkt[2] = __builtin_bswap32(addrHost);
    uint32_t txLen = 16u;
    if (eofType == 2u) {
        txPkt[3] = __builtin_bswap32(writeVal);
        txPkt[4] = nhiCrc32cBe(reinterpret_cast<const uint8_t *>(txPkt), 16u);
        txLen = 20u;
    } else {
        txPkt[3] = nhiCrc32cBe(reinterpret_cast<const uint8_t *>(txPkt), 12u);
        txLen = 16u;
    }

    volatile NhiRingDesc *txD = reinterpret_cast<volatile NhiRingDesc *>(nhi1DmaVirt + 0x000u);
    volatile NhiRingDesc *rxD = reinterpret_cast<volatile NhiRingDesc *>(nhi1DmaVirt + 0x100u);
    const uint16_t ti = nhi1TxHead;
    txD[ti].phys = nhi1DmaPhys + 0x200u;
    txD[ti].time = 0u;
    txD[ti].meta = (txLen & 0xFFFu) | (static_cast<uint32_t>(eofType & 0xFu) << 12) | (0x4u << 20);
    OSSynchronizeIO();
    nhi1TxHead = static_cast<uint16_t>((ti + 1u) % kRingSize);
    *reinterpret_cast<volatile uint16_t *>(nhi1Bar + 0x0000Au) = nhi1TxHead;
    OSSynchronizeIO();

    // Poll RX ring up to 40 ms (draining any unsolicited notifications)
    for (int w = 0; w < 400; w++) {
        const uint32_t m = rxD[nhi1RxTail].meta;
        if (m & (0x2u << 20)) { // RING_DESC_COMPLETED
            const uint32_t rlen = m & 0xFFFu;
            const uint32_t reof = (m >> 12) & 0xFu;
            const uint32_t *rxPkt = reinterpret_cast<const uint32_t *>(nhi1DmaVirt + 0x400u + nhi1RxTail * kRxBufSz);
            const uint32_t val = (rlen >= 16u) ? __builtin_bswap32(rxPkt[3]) : 0xDEAD0000u;
            if (dbgOut)
                *dbgOut = (reof << 24) | (rlen & 0xFFFFu);
            // Advance tail & replenish RX descriptor
            const uint16_t doneIdx = nhi1RxTail;
            nhi1RxTail = static_cast<uint16_t>((nhi1RxTail + 1u) % kRingSize);
            rxD[nhi1RxHead].phys = nhi1DmaPhys + 0x400u + doneIdx * kRxBufSz;
            rxD[nhi1RxHead].time = 0u;
            rxD[nhi1RxHead].meta = (0x4u << 20);
            OSSynchronizeIO();
            nhi1RxHead = static_cast<uint16_t>((nhi1RxHead + 1u) % kRingSize);
            *reinterpret_cast<volatile uint16_t *>(nhi1Bar + 0x08008u) = nhi1RxHead;
            OSSynchronizeIO();
            if (reof == eofType) {
                if (readOut)
                    *readOut = val;
                return true;
            }
            continue;
        }
        IODelay(100);
    }
    if (dbgOut) {
        const uint32_t txPc = *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x00008u);
        const uint32_t rxPc = *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x08008u);
        *dbgOut = ((txPc & 0xFFFFu) << 16) | (rxPc >> 16);
    }
    return false;
}

bool PhxS0ix::nhi1Usb4Sleep(char *out, size_t cap) {
    if (!nhi1RingOpen()) {
        snprintf(out, cap, "ring_open_fail");
        return false;
    }
    uint32_t cs0 = 0, cs5 = 0, cs6 = 0, dbg = 0;
    const bool r0 = nhi1CfgXfer(1u, 0u, 0u, &cs0, &dbg);
    const bool r5 = nhi1CfgXfer(1u, 5u, 0u, &cs5, &dbg);
    const bool r6 = nhi1CfgXfer(1u, 6u, 0u, &cs6, &dbg);
    if (!r0 || !r5 || !r6) {
        nhi1RingClose();
        snprintf(out, cap, "rd_fail(r0=%d r5=%d r6=%d cs0=0x%x dbg=0x%x)", r0, r5, r6, cs0, dbg);
        return false;
    }
    // USB4 ROUTER_CS_5: set SLP (bit 0) = 1, clear WOP/WOU/WOD (bits 1..3), preserve CV & rest
    const uint32_t cs5New = (cs5 & ~0x0000000Eu) | 0x00000001u;
    const bool w5 = nhi1CfgXfer(2u, 5u, cs5New, nullptr, &dbg);
    uint32_t cs6After = cs6;
    int slprMs = -1;
    if (w5) {
        for (int i = 0; i < 100; i++) {
            uint32_t v = 0;
            if (nhi1CfgXfer(1u, 6u, 0u, &v, &dbg)) {
                cs6After = v;
                if (v & 1u) { // ROUTER_CS_6_SLPR
                    slprMs = i;
                    break;
                }
            }
            IODelay(1000);
        }
    }
    nhi1RingClose();
    snprintf(out, cap, "cs0=0x%08x cs5=0x%08x->0x%08x(w=%d) cs6=0x%08x->0x%08x slpr_ms=%d",
             cs0, cs5, cs5New, w5 ? 1 : 0, cs6, cs6After, slprMs);
    return w5 && (slprMs >= 0);
}

void PhxS0ix::nhi1Usb4PmSleepHook() {
    if (!nhi1Dev)
        return;
    uint32_t st = 0;
    if (IOPMrootDomain *rd = getPMRootDomain()) {
        OSObject *prop = rd->copyProperty("IOPMSystemSleepType");
        if (OSNumber *n = OSDynamicCast(OSNumber, prop))
            st = n->unsigned32BitValue();
        OSSafeReleaseNULL(prop);
    }
    if (st != 7u) {
        IOLog("PhxS0ix: usb4pm_slp skipped (sleepType=%u != 7)\n", static_cast<unsigned>(st));
        return;
    }
    const uint32_t im0 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    const uint16_t pm0 = nhi1Dev->configRead16(nhi1PmCap + 4);
    const uint16_t cmd0 = nhi1Dev->configRead16(kIOPCIConfigCommand);
    nhi1SavedPmcsr = pm0;
    nhi1SavedCmd   = cmd0;
    char slpBuf[256] = "skip";
    if ((gNhi1Fix & 2) && (pm0 & 3u) == 0)
        (void)nhi1Usb4Sleep(slpBuf, sizeof(slpBuf));
    const uint32_t im1 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    if ((gNhi1Fix & 1) && (pm0 & 3u) == 0) {
        nhi1Dev->configWrite16(kIOPCIConfigCommand, static_cast<uint16_t>((cmd0 & ~0x0007u) | 0x0400u));
        nhi1Dev->configWrite16(nhi1PmCap + 4, 0x8003u); // D3hot BEFORE IOPCIFamily calls NHI1._PS3!
        IODelay(5000);
        nhi1Suspended = true;
    }
    const uint32_t im2 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    snprintf(gLastNhi1Diag, sizeof(gLastNhi1Diag),
             "usb4pm_slp(fix=0x%x pm0=0x%04x cmd0=0x%04x): %s | im: 0x%08x->0x%08x->0x%08x",
             gNhi1Fix, pm0, cmd0, slpBuf, im0, im1, im2);
    IOLog("PhxS0ix: %s\n", gLastNhi1Diag);
}

void PhxS0ix::nhi1Usb4PmWakeHook() {
    if (!nhi1Dev)
        return;
    if (nhi1Suspended)
        nhi1RestoreWake();
    const uint16_t pm1 = nhi1Dev->configRead16(nhi1PmCap + 4);
    const uint16_t cmd1 = nhi1Dev->configRead16(kIOPCIConfigCommand);
    const uint32_t im1 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    char tail[112];
    snprintf(tail, sizeof(tail), " | wake(pm=0x%04x cmd=0x%04x im=0x%08x)", pm1, cmd1, im1);
    if (strlen(gLastNhi1Diag) + strlen(tail) + 1 < sizeof(gLastNhi1Diag))
        strlcat(gLastNhi1Diag, tail, sizeof(gLastNhi1Diag));
}

void PhxS0ix::nhi1PrepareSleep() {
    if (!nhi1Dev)
        return;
    const int fix = gNhi1Fix;
    const uint32_t im0 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    nhi1SavedPmcsr = nhi1Dev->configRead16(nhi1PmCap + 4);
    nhi1SavedCmd   = nhi1Dev->configRead16(kIOPCIConfigCommand);
    char slpBuf[256] = "skip";
    if ((fix & 2) && (nhi1SavedPmcsr & 3u) == 0)
        (void)nhi1Usb4Sleep(slpBuf, sizeof(slpBuf));
    const uint32_t im1 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    IOReturn ps3Rc = kIOReturnNotFound;
    if (fix & 1) {
        nhi1Dev->configWrite16(kIOPCIConfigCommand, static_cast<uint16_t>((nhi1SavedCmd & ~0x0007u) | 0x0400u));
        nhi1Dev->configWrite16(nhi1PmCap + 4, 0x8003u); // D3hot, PME_EN=0, W1C PME_STS
        IODelay(2000);
    }
    if ((fix & 4) && acpiDevs[10]) { // explicit NHI1._PS3 (only when opt-in bit2 set; IOPCIFamily already calls _PS3)
        ps3Rc = acpiDevs[10]->evaluateObject("_PS3");
        IODelay(2000);
    }
    const uint32_t im2 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    nhi1Suspended = true;
    snprintf(gLastNhi1Diag, sizeof(gLastNhi1Diag),
             "sleep(fix=0x%x): %s | ps3=0x%x | im: 0x%08x->0x%08x->0x%08x (xor=0x%08x)",
             fix, slpBuf, static_cast<unsigned>(ps3Rc), im0, im1, im2, im0 ^ im2);
}

void PhxS0ix::nhi1RestoreWake() {
    if (!nhi1Dev)
        return;
    const int fix = gNhi1Fix;
    if (fix & 1) {
        if ((fix & 4) && acpiDevs[10])
            (void)acpiDevs[10]->evaluateObject("_PS0");
        nhi1Dev->configWrite16(nhi1PmCap + 4, 0x8000u);
        IODelay(2000);
        if ((nhi1SavedBar0 & ~0xFu) >= 0x100000u) {
            nhi1Dev->configWrite32(0x10, nhi1SavedBar0);
            if ((nhi1SavedBar0 & 0x6u) == 0x4u)
                nhi1Dev->configWrite32(0x14, nhi1SavedBar1);
        }
        nhi1Dev->configWrite16(kIOPCIConfigCommand, nhi1SavedCmd ? nhi1SavedCmd : 0x0006u);
    }
    nhi1Suspended = false;
}

void PhxS0ix::formatNhi1Diag(char *out, size_t cap) {
    if (!nhi1Dev) {
        snprintf(out, cap, "no_nhi1");
        return;
    }
    const uint16_t pm  = nhi1Dev->configRead16(nhi1PmCap + 4);
    const uint16_t cmd = nhi1Dev->configRead16(kIOPCIConfigCommand);
    const uint32_t b0  = nhi1Dev->configRead32(0x10);
    if (nhi1Bar && (pm & 3u) == 0 && (cmd & 2u) != 0) {
        const uint32_t hop  = *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x39640u);
        const uint32_t fw   = *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x39800u);
        const uint32_t misc = *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x39864u);
        const uint32_t txo  = *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x19800u);
        const uint32_t rxo  = *reinterpret_cast<volatile uint32_t *>(nhi1Bar + 0x29800u);
        snprintf(out, cap,
                 "live(pm=0x%04x cmd=0x%04x b0=0x%x hop=0x%x fw=0x%x misc=0x%x txo=0x%x rxo=0x%x) || %s",
                 pm, cmd, b0, hop, fw, misc, txo, rxo, gLastNhi1Diag);
    } else {
        snprintf(out, cap, "live(pm=0x%04x cmd=0x%04x b0=0x%x) || %s", pm, cmd, b0, gLastNhi1Diag);
    }
}

void PhxS0ix::runNhi1Probe(int mode) {
    if (!nhi1Dev) {
        snprintf(gLastNhi1Diag, sizeof(gLastNhi1Diag), "probe(%d): no_nhi1", mode);
        return;
    }
    const uint32_t im0 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
    if (mode == 1) {
        if (!nhi1RingOpen()) {
            snprintf(gLastNhi1Diag, sizeof(gLastNhi1Diag), "probe(1): ring_open_fail im=0x%08x", im0);
            return;
        }
        uint32_t v[5]{}, d[5]{};
        static const uint16_t kOff[5] = { 0u, 1u, 4u, 5u, 6u };
        bool ok[5]{};
        for (int i = 0; i < 5; i++)
            ok[i] = nhi1CfgXfer(1u, kOff[i], 0u, &v[i], &d[i]);
        nhi1RingClose();
        const uint32_t im1 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
        snprintf(gLastNhi1Diag, sizeof(gLastNhi1Diag),
                 "probe(1): cs0=0x%x(%d) cs1=0x%x(%d) cs4=0x%x(%d) cs5=0x%x(%d) cs6=0x%x(%d) d0=0x%x im=0x%08x->0x%08x",
                 v[0], ok[0], v[1], ok[1], v[2], ok[2], v[3], ok[3], v[4], ok[4], d[0], im0, im1);
    } else if (mode == 2 || mode == 3 || mode == 5) {
        nhi1SavedPmcsr = nhi1Dev->configRead16(nhi1PmCap + 4);
        nhi1SavedCmd   = nhi1Dev->configRead16(kIOPCIConfigCommand);
        char slpBuf[256] = "skip";
        if (mode == 2 || mode == 3)
            (void)nhi1Usb4Sleep(slpBuf, sizeof(slpBuf));
        const uint32_t im1 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
        IOReturn ps3Rc = kIOReturnNotFound;
        if (mode == 3 || mode == 5) {
            nhi1Dev->configWrite16(kIOPCIConfigCommand, static_cast<uint16_t>((nhi1SavedCmd & ~0x0007u) | 0x0400u));
            nhi1Dev->configWrite16(nhi1PmCap + 4, 0x8003u);
            IOSleep(5);
            if (acpiDevs[10])
                ps3Rc = acpiDevs[10]->evaluateObject("_PS3");
            IOSleep(20);
        }
        const uint32_t im2 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
        snprintf(gLastNhi1Diag, sizeof(gLastNhi1Diag),
                 "probe(%d): %s | ps3=0x%x | im: 0x%08x->0x%08x->0x%08x (xor=0x%08x)",
                 mode, slpBuf, static_cast<unsigned>(ps3Rc), im0, im1, im2, im0 ^ im2);
    } else if ((mode & 0xF) == 4) {
        IOReturn ps0Rc = kIOReturnNotFound, rstRc = kIOReturnNotFound;
        if (acpiDevs[10])
            ps0Rc = acpiDevs[10]->evaluateObject("_PS0");
        nhi1Dev->configWrite16(nhi1PmCap + 4, 0x8000u);
        IOSleep(5);
        if ((nhi1SavedBar0 & ~0xFu) >= 0x100000u) {
            nhi1Dev->configWrite32(0x10, nhi1SavedBar0);
            if ((nhi1SavedBar0 & 0x6u) == 0x4u)
                nhi1Dev->configWrite32(0x14, nhi1SavedBar1);
        }
        nhi1Dev->configWrite16(kIOPCIConfigCommand, nhi1SavedCmd ? nhi1SavedCmd : 0x0006u);
        if ((mode & 0x10) && acpiDevs[10] && acpiDevs[10]->validateObject("_RST") == kIOReturnSuccess)
            rstRc = acpiDevs[10]->evaluateObject("_RST");
        IOSleep(10);
        const uint32_t im1 = pmcReg ? pmcReg[kPmcRegScratch / 4] : 0u;
        snprintf(gLastNhi1Diag, sizeof(gLastNhi1Diag),
                 "probe(0x%x): ps0=0x%x rst=0x%x | im: 0x%08x->0x%08x (xor=0x%08x)",
                 mode, static_cast<unsigned>(ps0Rc), static_cast<unsigned>(rstRc), im0, im1, im0 ^ im1);
    }
}

void PhxS0ix::onSleep() {
    traceMark(kTrSleepIn);
    uint32_t st = 0;
    if (IOPMrootDomain *rd = getPMRootDomain()) {
        OSObject *prop = rd->copyProperty("IOPMSystemSleepType");
        if (OSNumber *n = OSDynamicCast(OSNumber, prop))
            st = n->unsigned32BitValue();
        OSSafeReleaseNULL(prop);
    }
    gSt.lastSleepType = static_cast<int>(st);
    inDeepIdle = (st == 7u);
    osHintSent = false;
    if (!inDeepIdle) {
        traceMark(static_cast<uint8_t>(0xB0u | (st & 0x0Fu)));
        return;
    }

    gSt.sleepCount++;
    gSt.apLoops = 0;
    // Reset wake phase bits (2..7) in CMOS 0x75 on every Deep Idle sleep so prev_pmrd is never stale.
    const uint8_t keepWillSleep = static_cast<uint8_t>(__atomic_load_n(&gPmrdMask, __ATOMIC_ACQUIRE) & 0x01u);
    pmrdReset(static_cast<uint8_t>(keepWillSleep | 0x02u), keepWillSleep == 0u);
    if (wakeProbe100ms) {
        __atomic_fetch_add(&wakeHbGen, 1u, __ATOMIC_RELEASE);
        thread_call_cancel(wakeProbe100ms);
    }
    if (idleHoldCall)
        thread_call_cancel(idleHoldCall);
    __atomic_store_n(&gIdleSleepHold, true, __ATOMIC_RELEASE);
    vgaSavePci();
    if (gAspmL12)
        aspmSleep();
    xhcSleep();
    pciSleep();
    IODelay(2000);
    if (pmcReg) {
        gSt.pmcIdleMaskSleep = static_cast<int>(pmcReg[kPmcRegScratch / 4]);
        gSt.pmcScr1Sleep     = static_cast<int>(pmcReg[kPmcRegScr1 / 4]);
    }

    if (gHpetFix)
        hpetClearMatches();

    if (gOsHint && pmcReg) {
        (void)pmcSetupMetrics();
        int rc = pmcSendCmd(1u, nullptr, kSmuMsgOsHint, false);
        gSt.pmcOsHintErr = rc;
        if (rc == 0)
            osHintSent = true;
    }
    traceMark(kTrSleepOut);
}

void PhxS0ix::onQuiesce() {
    // Runs on BSP with IF=0 right before pmCPUHalt(PM_HALT_SLEEP)
    pwrBtnArmed = false;
    gpeAddedMask = 0;
    if (!inDeepIdle)
        return;
    traceMarkSync(kTrQuiesce);
    gSt.lapicLvtQ = static_cast<int>(readLapicReg(0x320u));
    gPm1CntQuiesce = pioInw(kPortPm1Cnt);
    if (gFchAoacReg) {
        for (uint32_t i = 0; i < 32u; i++)
            gAoacQuiesce[i] = gFchAoacReg[0x20u + i];
    }
    if (pmcReg) {
        gSt.pmcIdleMaskQuiesce = static_cast<int>(pmcReg[kPmcRegScratch / 4]);
        gSt.pmcScr1Quiesce     = static_cast<int>(pmcReg[kPmcRegScr1 / 4]);
        gSt.pmcScr4Quiesce     = static_cast<int>(pmcReg[kPmcRegScr4 / 4]);
        for (uint32_t s = 0; s < 8u; s++)
            gPmcScrQ[s] = pmcReg[(0x0D00u + s * 4u) / 4];
        traceByteSync(3, static_cast<uint8_t>(gSt.pmcIdleMaskQuiesce & 0xFF));
    }

    const uint16_t pm1En = pioInw(kPortPm1En);
    gSt.pm1EnBefore = static_cast<int>(pm1En);
    if (gPwrBtnWake && !(pm1En & kPm1PwrBtnBit)) {
        pioOutw(kPortPm1Sts, kPm1PwrBtnBit); // clear stale PWRBTN_STS
        pioOutw(kPortPm1En, static_cast<uint16_t>(pm1En | kPm1PwrBtnBit));
        pwrBtnArmed = true;
    }

    const uint32_t gpeEn = pioInl(kPortGpe0En);
    gSt.gpe0EnBefore = static_cast<int>(gpeEn);
    const uint32_t wantMask = static_cast<uint32_t>(gGpeMask);
    const uint32_t addMask  = wantMask & ~gpeEn;
    if (addMask) {
        pioOutl(kPortGpe0En, gpeEn | addMask);
        gpeAddedMask = addMask;
    }
    gQuiesced = true;
    traceAuxSync(static_cast<uint8_t>(gSt.apHalts & 0xFF));
    traceMarkSync(kTrQuiesceEnd);
}

void PhxS0ix::onActive() {
    // Runs on BSP with IF=0 right after pmCPUHalt(PM_HALT_SLEEP) returns
    gQuiesced = false;
    if (!inDeepIdle)
        return;
    if (pmcReg) {
        gSt.pmcIdleMaskActive = static_cast<int>(pmcReg[kPmcRegScratch / 4]);
        gSt.pmcScr1Active     = static_cast<int>(pmcReg[kPmcRegScr1 / 4]);
        gSt.pmcScr4Active     = static_cast<int>(pmcReg[kPmcRegScr4 / 4]);
    }

    gSt.pm1StsWake  = static_cast<int>(pioInw(kPortPm1Sts));
    gSt.gpe0StsWake = static_cast<int>(pioInl(kPortGpe0Sts));
    gPm1CntActive   = pioInw(kPortPm1Cnt);

    if (pwrBtnArmed) {
        const uint16_t pm1En = pioInw(kPortPm1En);
        pioOutw(kPortPm1En, static_cast<uint16_t>(pm1En & ~kPm1PwrBtnBit));
        pwrBtnArmed = false;
    }
    if (gpeAddedMask) {
        const uint32_t cur = pioInl(kPortGpe0En);
        pioOutl(kPortGpe0En, cur & ~gpeAddedMask);
        gpeAddedMask = 0;
    }
    traceMarkSync(kTrActive);
}

void PhxS0ix::onWake() {
    if (!inDeepIdle)
        return;
    if (osHintSent && pmcReg) {
        int rc = pmcSendCmd(0u, nullptr, kSmuMsgOsHint, false);
        if (rc != 0)
            gSt.pmcOsHintErr = rc;
        (void)pmcSendCmd(0u, nullptr, kSmuMsgLogDump, false);
        IODelay(2500);
        if (fchReg) {
            const uint64_t entry = (static_cast<uint64_t>(fchReg[0x34 / 4]) << 32) | fchReg[0x30 / 4];
            const uint64_t exitT = (static_cast<uint64_t>(fchReg[0x3C / 4]) << 32) | fchReg[0x38 / 4];
            const uint64_t us64  = (exitT > entry) ? ((exitT - entry) / 48ull) : 0ull;
            gSt.fchS0i3Us64 = us64;
            gSt.fchS0i3Us   = static_cast<int>(us64);
        }
        pmcReadMetrics();
        osHintSent = false;
    }
    pciWake();
    xhcWake();
    if (nhi1Suspended)
        nhi1RestoreWake();
    vgaRestorePciIfReset();
    if (gAspmL12)
        aspmWake();
    inDeepIdle = false;
    for (uint32_t i = 0; i < kMaxCpus; i++)
        gWake[i].lastIdleUs = 0;
    if (idleHoldCall) {
        const int holdMs = (gIdleHoldMs < 0) ? 0 : ((gIdleHoldMs > 30000) ? 30000 : gIdleHoldMs);
        uint64_t dh = 0;
        clock_interval_to_deadline(static_cast<uint32_t>(holdMs + 3000), kMillisecondScale, &dh);
        thread_call_enter_delayed(idleHoldCall, dh);
    }
    traceMark(kTrWakeOut);
    pmrdMarkBit(0x04u);
    armWakeProbes();

    snprintf(gLastSummary, sizeof(gLastSummary),
             "sleeps=%d type=%d cstate=%d halt_ms=%d loops=%d pm1_sts=0x%04x gpe0_sts=0x%08x idlemask=0x%08x s0i3=%d(%dus) swdrips=%dus",
             gSt.sleepCount, gSt.lastSleepType, gCStateMode, gSt.lastHaltMs, gSt.lastHaltLoops,
             gSt.pm1StsWake & 0xFFFF, gSt.gpe0StsWake, gSt.pmcIdleMaskSleep,
             gSt.s0i3Status, gSt.s0i3LastUs, gSt.swDripsLastUs);
    IOLog("PhxS0ix: wake: %s\n", gLastSummary);
}

IOReturn PhxS0ix::callPlatformFunction(const OSSymbol *functionName, bool waitForFunction,
                                       void *param1, void *param2, void *param3, void *param4) {
    if (functionName) {
        if (functionName->isEqualTo("IOPlatformSleepAction"))   { onSleep();   return kIOReturnSuccess; }
        if (functionName->isEqualTo("IOPlatformWakeAction"))    { onWake();    return kIOReturnSuccess; }
        if (functionName->isEqualTo("IOPlatformQuiesceAction")) { onQuiesce(); return kIOReturnSuccess; }
        if (functionName->isEqualTo("IOPlatformActiveAction"))  { onActive();  return kIOReturnSuccess; }
    }
    return IOService::callPlatformFunction(functionName, waitForFunction, param1, param2, param3, param4);
}

void PhxS0ix::stop(IOService *provider) {
    if (lateCall) {
        thread_call_cancel_wait(lateCall);
        thread_call_free(lateCall);
        lateCall = nullptr;
    }
    if (wakeProbe100ms) {
        __atomic_fetch_add(&wakeHbGen, 1u, __ATOMIC_RELEASE);
        thread_call_cancel_wait(wakeProbe100ms);
        thread_call_free(wakeProbe100ms);
        wakeProbe100ms = nullptr;
    }
    if (idleHoldCall) {
        thread_call_cancel_wait(idleHoldCall);
        thread_call_free(idleHoldCall);
        idleHoldCall = nullptr;
    }
    if (ecRegCall) {
        thread_call_cancel_wait(ecRegCall);
        thread_call_free(ecRegCall);
        ecRegCall = nullptr;
    }
    __atomic_store_n(&gIdleSleepHold, false, __ATOMIC_RELEASE);
    if (pmInterest) {
        pmInterest->remove();
        pmInterest = nullptr;
    }
    if (sysctlsRegistered) {
        for (struct sysctl_oid *o : kOids)
            sysctl_unregister_oid(o);
        sysctlsRegistered = false;
    }
    if (gPmRegistered) {
        pmUnRegister(&gPmDispatch);
        gPmRegistered = false;
        gSt.ready = 0;
    }
    if (pmJoined) {
        PMstop();
        pmJoined = false;
    }
    IOService::stop(provider);
}

void PhxS0ix::free() {
    gSelf = nullptr;
    gLivePmcReg = nullptr;
    for (uint32_t i = 0; i < kNumAcpiDevs; i++)
        OSSafeReleaseNULL(acpiDevs[i]);
    for (uint32_t i = 0; i < kNumXhc; i++) {
        xhc[i].mmio = nullptr;
        OSSafeReleaseNULL(xhc[i].barMap);
        OSSafeReleaseNULL(xhc[i].dev);
    }
    nhi1Reg = nullptr;
    nhi1Bar = nullptr;
    if (nhi1DmaDesc) {
        nhi1DmaDesc->complete();
        OSSafeReleaseNULL(nhi1DmaDesc);
    }
    nhi1DmaVirt = nullptr;
    nhi1DmaPhys = 0;
    OSSafeReleaseNULL(nhi1Map);
    OSSafeReleaseNULL(nhi1Dev);
    for (uint32_t i = 0; i < pciCount; i++)
        OSSafeReleaseNULL(pciList[i].dev);
    pciCount = 0;
    metricsVirt = nullptr;
    OSSafeReleaseNULL(metricsMap);
    OSSafeReleaseNULL(rootPciDev);
    fchReg = nullptr;
    OSSafeReleaseNULL(fchMap);
    pmcReg = nullptr;
    OSSafeReleaseNULL(pmcMap);
    hpetReg = nullptr;
    OSSafeReleaseNULL(hpetMap);
    gFchSmiReg = nullptr;
    OSSafeReleaseNULL(fchSmiMap);
    gFchGpioReg = nullptr;
    OSSafeReleaseNULL(fchGpioMap);
    gFchAoacReg = nullptr;
    OSSafeReleaseNULL(fchAoacMap);
    gIoapicReg = nullptr;
    OSSafeReleaseNULL(ioapicMap);
    gLapicReg = nullptr;
    OSSafeReleaseNULL(lapicMap);
    if (pmcLock) {
        IOLockFree(pmcLock);
        pmcLock = nullptr;
    }
    IOService::free();
}

namespace {

static int pmcLiveSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[384];
    volatile uint32_t *r = gLivePmcReg;
    if (!r) {
        snprintf(buf, sizeof(buf), "pmc_unmapped");
    } else {
        const uint32_t im = r[kPmcRegScratch / 4];
        const uint32_t s1 = r[kPmcRegScr1 / 4];
        const uint32_t s4 = r[kPmcRegScr4 / 4];
        snprintf(buf, sizeof(buf),
                 "idlemask=0x%08x scr1=0x%08x scr4=0x%08x | live0..7: %08x %08x %08x %08x %08x %08x %08x %08x | q0..7: %08x %08x %08x %08x %08x %08x %08x %08x",
                 im, s1, s4,
                 r[0xD00/4], r[0xD04/4], r[0xD08/4], r[0xD0C/4], r[0xD10/4], r[0xD14/4], r[0xD18/4], r[0xD1C/4],
                 gPmcScrQ[0], gPmcScrQ[1], gPmcScrQ[2], gPmcScrQ[3], gPmcScrQ[4], gPmcScrQ[5], gPmcScrQ[6], gPmcScrQ[7]);
    }
    return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

static int pcieAspmSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[1024];
    buf[0] = '\0';
    if (gSelf)
        gSelf->formatPcieAspm(buf, sizeof(buf));
    else
        snprintf(buf, sizeof(buf), "not_ready");
    return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

static int ps3PulseSysctl(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
    (void)oidp; (void)arg1; (void)arg2;
    int val = 0;
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err || !req->newptr)
        return err;
    if (gSelf && val != 0)
        gSelf->runPs3Pulse(static_cast<uint32_t>(val));
    return 0;
}

static int fchSciMapSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[1024];
    volatile uint8_t *r = gFchSmiReg;
    if (!r) {
        snprintf(buf, sizeof(buf), "fch_smi_unmapped");
        return SYSCTL_OUT(req, buf, strlen(buf) + 1);
    }
    size_t pos = 0;
    for (uint32_t i = 0; i < 64u && pos + 16 < sizeof(buf); i++) {
        const uint8_t m = r[0x40u + i];
        int w = snprintf(buf + pos, sizeof(buf) - pos, "%s%u:%u", pos ? " " : "", i, m & 0x1Fu);
        if (w > 0) pos += static_cast<size_t>(w);
    }
    const volatile uint32_t *pm = reinterpret_cast<const volatile uint32_t *>(r + 0x160u);
    for (uint32_t j = 0; j < 8u && pos + 20 < sizeof(buf); j++) {
        int w = snprintf(buf + pos, sizeof(buf) - pos, " pm%02x=%08x", 0x60u + j * 4u, pm[j]);
        if (w > 0) pos += static_cast<size_t>(w);
    }
    return SYSCTL_OUT(req, buf, pos + 1);
}

static int gpioDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[1536];
    volatile uint32_t *g = gFchGpioReg;
    if (!g) {
        snprintf(buf, sizeof(buf), "fch_gpio_unmapped");
        return SYSCTL_OUT(req, buf, strlen(buf) + 1);
    }
    size_t pos = 0;
    int w = snprintf(buf, sizeof(buf),
                     "g0=0x%08x g18=0x%08x g58=0x%08x g59=0x%08x master=0x%08x wsts0=0x%08x wsts1=0x%08x",
                     g[0], g[18], g[58], g[59], g[63], g[0x2F8 / 4], g[0x2FC / 4]);
    if (w > 0) pos = static_cast<size_t>(w);
    for (uint32_t i = 0; i < 184u && pos + 24 < sizeof(buf); i++) {
        if (i == 63u) continue;
        const uint32_t v = g[i];
        if (v != 0xFFFFFFFFu && (v & 0x3000E800u)) {
            w = snprintf(buf + pos, sizeof(buf) - pos, " p%u=0x%08x", i, v);
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
    if (pos + 80 < sizeof(buf)) {
        w = snprintf(buf + pos, sizeof(buf) - pos,
                     " | wake: g0_q=0x%08x g0_w=0x%08x w0=0x%08x w1=0x%08x n=%u",
                     gGpio0Quiesce, gGpio0Wake, gWsts0Wake, gWsts1Wake, gWakePinCount);
        if (w > 0) pos += static_cast<size_t>(w);
    }
    for (uint32_t k = 0; k < gWakePinCount && k < 16u && pos + 24 < sizeof(buf); k++) {
        w = snprintf(buf + pos, sizeof(buf) - pos, " wp%u=0x%08x", gWakePinIdx[k], gWakePinVal[k]);
        if (w > 0) pos += static_cast<size_t>(w);
    }
    return SYSCTL_OUT(req, buf, pos + 1);
}

static int ioapicWakeSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[512];
    // Never write live IOAPIC IOREGSEL (0xFEC00000) at runtime: AppleAPICInterruptController
    // owns IOREGSEL/IOWIN concurrently. Report the quiesce-captured IRQ7/IRQ9 snapshots only.
    const uint16_t pm1Sts = pioInw(kPortPm1Sts), pm1En = pioInw(kPortPm1En);
    const uint32_t gpeSts = pioInl(kPortGpe0Sts), gpeEn = pioInl(kPortGpe0En);
    const uint8_t  ecSts  = pioInb(0x66u);
    int w = snprintf(buf, sizeof(buf),
                     "irq7_q=0x%08x_%08x irq9_q=0x%08x_%08x pm1_sts=0x%04x pm1_en=0x%04x gpe0_sts=0x%08x gpe0_en=0x%08x ec66=0x%02x | q: irq7=0x%08x irq9=0x%08x ec66=0x%02x drained=%u(0x%02x)",
                     gIrq7Quiesce, gIrq7HiQuiesce, gIrq9Quiesce, gIrq9HiQuiesce,
                     pm1Sts, pm1En, gpeSts, gpeEn, ecSts,
                     gIrq7Quiesce, gIrq9Quiesce, gEcStsQuiesce, gEcDrainedCnt, gEcLastCode);
    const size_t len = (w > 0 && static_cast<size_t>(w) < sizeof(buf)) ? static_cast<size_t>(w) : strlen(buf);
    return SYSCTL_OUT(req, buf, len + 1);
}

static int ecRamSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    static const char kMsg[] = "disabled_wujie14pro_no_erax";
    return SYSCTL_OUT(req, kMsg, sizeof(kMsg));
}

static int ecDumpSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    static const char kMsg[] = "disabled_wujie14pro_no_erax";
    return SYSCTL_OUT(req, kMsg, sizeof(kMsg));
}

static bool parseU32Tok(const char *&p, uint32_t &out) {
    while (*p == ' ' || *p == '\t' || *p == ',' || *p == '\n' || *p == '\r') p++;
    if (!*p) return false;
    uint32_t base = 10u;
    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
        base = 16u;
        p += 2;
    }
    uint32_t v = 0;
    bool any = false;
    while (*p) {
        uint32_t d = 99u;
        if (*p >= '0' && *p <= '9') d = static_cast<uint32_t>(*p - '0');
        else if (base == 16u && *p >= 'a' && *p <= 'f') d = static_cast<uint32_t>(*p - 'a' + 10);
        else if (base == 16u && *p >= 'A' && *p <= 'F') d = static_cast<uint32_t>(*p - 'A' + 10);
        else break;
        v = v * base + d;
        any = true;
        p++;
    }
    if (!any) return false;
    out = v;
    return true;
}

static int rsmuStatSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[512];
    if (gSelf)
        gSelf->formatRsmuStat(buf, sizeof(buf));
    else
        snprintf(buf, sizeof(buf), "not_ready");
    return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

static bool rsmuMsgAllowed(uint32_t msg) {
    // Only read-only/probe commands allowed on WUJIE 14 Pro; ITS0/P3TA power-table writes blocked.
    switch (msg) {
    case 0x01u: // TestMessage
    case 0x02u: // GetSmuVersion
        return true;
    default:
        return false;
    }
}

static int rsmuSendSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char cmd[96] = "idle";
    int changed = 0;
    int err = sysctl_io_string(req, cmd, sizeof(cmd), 0, &changed);
    if (err || !changed || !gSelf)
        return err;
    const char *p = cmd;
    while (*p == ' ' || *p == '\t') p++;
    if ((strncmp(p, "auto", 4) == 0 && (p[4] == '\0' || p[4] == ' ' || p[4] == '\n')) ||
        (strncmp(p, "ac", 2) == 0 && (p[2] == '\0' || p[2] == ' ' || p[2] == '\n')) ||
        (strncmp(p, "dc", 2) == 0 && (p[2] == '\0' || p[2] == ' ' || p[2] == '\n'))) {
        return ENOTSUP;
    }
    if (p[0] == 's' && p[1] == 'm' && p[2] == 'n' && (p[3] == ' ' || p[3] == '\t')) {
        p += 3;
        uint32_t addr = 0;
        if (!parseU32Tok(p, addr) || (addr & 3u) != 0)
            return EINVAL;
        (void)gSelf->smnPeek(addr);
        return 0;
    }
    uint32_t msg = 0, arg0 = 0, arg1 = 0;
    if (!parseU32Tok(p, msg))
        return EINVAL;
    if (!rsmuMsgAllowed(msg))
        return EPERM;
    (void)parseU32Tok(p, arg0);
    (void)parseU32Tok(p, arg1);
    uint32_t resp = 0, out0 = 0;
    const int rc = gSelf->rsmuSend(msg, arg0, arg1, &resp, &out0);
    return (rc == -5) ? EBUSY : 0;
}

static int idleStatSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[256];
    uint64_t c1 = 0, c2 = 0, c3 = 0, skip = 0;
    for (uint32_t i = 0; i < kMaxCpus; i++) {
        c1   += gWake[i].idleC1;
        c2   += gWake[i].idleC2;
        c3   += gWake[i].idleC3;
        skip += gWake[i].idleSkip;
    }
    const uint64_t tot = c1 + c2 + c3;
    const uint64_t pct = tot ? ((c3 * 100ull) / tot) : 0ull;
    int w = snprintf(buf, sizeof(buf),
                     "no_idle=%d mode=%d c3_min_us=%d hold=%d trips=%u c1=%llu c2=%llu c3=%llu skip=%llu c3_pct=%llu%%",
                     gNoIdle, gIdleMode, gIdleC3MinUs,
                     __atomic_load_n(&gIdleSleepHold, __ATOMIC_ACQUIRE) ? 1 : 0,
                     gIdleHoldTrips, c1, c2, c3, skip, pct);
    const size_t len = (w > 0 && static_cast<size_t>(w) < sizeof(buf)) ? static_cast<size_t>(w) : strlen(buf);
    return SYSCTL_OUT(req, buf, len + 1);
}

static int xhcDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[2048];
    buf[0] = '\0';
    if (gSelf)
        gSelf->formatXhcDiag(buf, sizeof(buf));
    else
        snprintf(buf, sizeof(buf), "not_ready");
    return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

static int xhcPciSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[2048];
    buf[0] = '\0';
    if (gSelf)
        gSelf->formatXhcPciDiff(buf, sizeof(buf));
    else
        snprintf(buf, sizeof(buf), "not_ready");
    return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

static int nhi1DiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[1536];
    buf[0] = '\0';
    if (gSelf)
        gSelf->formatNhi1Diag(buf, sizeof(buf));
    else
        snprintf(buf, sizeof(buf), "not_ready");
    return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

static int nhi1ProbeSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    int v = 0;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr || !gSelf)
        return err;
    if (v != 0)
        gSelf->runNhi1Probe(v);
    return 0;
}

static int ecRegNowSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    int v = 0;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr || !gSelf)
        return err;
    if (v != 0)
        gSelf->runEcReg();
    return 0;
}

static int cpuDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[1536];
    const uint16_t pm1CntLive = pioInw(kPortPm1Cnt);
    const uint32_t esu = (gRaplUnit >> 8) & 0x1Fu;
    uint64_t pkgUj = 0;
    uint64_t pkgMw = 0;
    if (esu > 0 && esu < 31u && gRaplPkgDelta > 0) {
        pkgUj = (static_cast<uint64_t>(gRaplPkgDelta) * 1000000ull) >> esu;
        if (gSt.lastHaltMs > 0)
            pkgMw = pkgUj / static_cast<uint64_t>(gSt.lastHaltMs);
    }
    uint64_t apMperfMax = 0, apAperfMax = 0;
    uint64_t cfgXor = 0, miscAnd = ~0ull;
    uint32_t apCnt = 0, apTmictMax = 0, apLvtUnmasked = 0;
    for (uint32_t c = 1; c < 16u; c++) {
        if (gCpuDiag[c].loops == 0 && gCpuDiag[c].cstateCfg == 0)
            continue;
        apCnt++;
        if (gCpuDiag[c].mperfDelta > apMperfMax) apMperfMax = gCpuDiag[c].mperfDelta;
        if (gCpuDiag[c].aperfDelta > apAperfMax) apAperfMax = gCpuDiag[c].aperfDelta;
        cfgXor |= (gCpuDiag[c].cstateCfg ^ gCpuDiag[0].cstateCfg);
        miscAnd &= gCpuDiag[c].pmMisc;
        if (gCpuDiag[c].tmictBefore > apTmictMax) apTmictMax = gCpuDiag[c].tmictBefore;
        if (!(gCpuDiag[c].lvtBefore & 0x10000u)) apLvtUnmasked |= (1u << c);
    }
    uint32_t pm00 = 0, pm04 = 0, pm08 = 0, pm0c = 0, pm80 = 0, pm90 = 0;
    if (gFchSmiReg) {
        const volatile uint32_t *pm = reinterpret_cast<const volatile uint32_t *>(gFchSmiReg + 0x100u);
        pm00 = pm[0x00 / 4]; pm04 = pm[0x04 / 4]; pm08 = pm[0x08 / 4]; pm0c = pm[0x0C / 4];
        pm80 = pm[0x80 / 4]; pm90 = pm[0x90 / 4];
    }
    int w = snprintf(buf, sizeof(buf),
                     "pm1_cnt(live=0x%04x q=0x%04x a=0x%04x) | rapl(esu=%u d=%u pkg_uj=%llu avg_mw=%llu) | "
                     "bsp(mp=%llu ap=%llu cfg=0x%llx misc=0x%llx lvt=0x%x tm=%u/%u) | "
                     "aps(n=%u mp_max=%llu ap_max=%llu cfg_xor=0x%llx misc_and=0x%llx tm_max=%u lvt_unm=0x%x) | "
                     "fchpm(00=%08x 04=%08x 08=%08x 0c=%08x 80=%08x 90=%08x)",
                     pm1CntLive, gPm1CntQuiesce, gPm1CntActive,
                     esu, gRaplPkgDelta, static_cast<unsigned long long>(pkgUj), static_cast<unsigned long long>(pkgMw),
                     static_cast<unsigned long long>(gCpuDiag[0].mperfDelta),
                     static_cast<unsigned long long>(gCpuDiag[0].aperfDelta),
                     static_cast<unsigned long long>(gCpuDiag[0].cstateCfg),
                     static_cast<unsigned long long>(gCpuDiag[0].pmMisc),
                     gCpuDiag[0].lvtBefore, gCpuDiag[0].tmictBefore, gCpuDiag[0].tmcctBefore,
                     apCnt, static_cast<unsigned long long>(apMperfMax), static_cast<unsigned long long>(apAperfMax),
                     static_cast<unsigned long long>(cfgXor), static_cast<unsigned long long>(miscAnd),
                     apTmictMax, apLvtUnmasked,
                     pm00, pm04, pm08, pm0c, pm80, pm90);
    const size_t len = (w > 0 && static_cast<size_t>(w) < sizeof(buf)) ? static_cast<size_t>(w) : strlen(buf);
    return SYSCTL_OUT(req, buf, len + 1);
}

static int aoacDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[1536];
    if (!gFchAoacReg) {
        snprintf(buf, sizeof(buf), "aoac_unmapped");
        return SYSCTL_OUT(req, buf, strlen(buf) + 1);
    }
    size_t pos = 0;
    int w = snprintf(buf, sizeof(buf), "live_on:");
    if (w > 0) pos = static_cast<size_t>(w);
    for (uint32_t i = 0; i < 32u && pos + 20 < sizeof(buf); i++) {
        const uint16_t v = gFchAoacReg[0x20u + i];
        if ((v & 0x0700u) != 0) {
            w = snprintf(buf + pos, sizeof(buf) - pos, " d%u=0x%04x", i, v);
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
    w = snprintf(buf + pos, sizeof(buf) - pos, " | q_on:");
    if (w > 0) pos += static_cast<size_t>(w);
    for (uint32_t i = 0; i < 32u && pos + 20 < sizeof(buf); i++) {
        const uint16_t v = gAoacQuiesce[i];
        if ((v & 0x0700u) != 0) {
            w = snprintf(buf + pos, sizeof(buf) - pos, " d%u=0x%04x", i, v);
            if (w > 0) pos += static_cast<size_t>(w);
        }
    }
    return SYSCTL_OUT(req, buf, pos + 1);
}

} // namespace

// Opt-in diagnostic stub: when boot-arg "-phxs0ix_block_xhc1" is set, claims XHC1 (1022:15ba)
// before AppleUSBXHCIPCI without touching its MMIO so S0i3 testing can isolate driver vs BIOS.
class PhxXhc1Stub : public IOService {
    OSDeclareDefaultStructors(PhxXhc1Stub)
public:
    IOService *probe(IOService *provider, SInt32 *score) override {
        uint32_t blk = 0;
        if (!PE_parse_boot_argn("-phxs0ix_block_xhc1", &blk, sizeof(blk)))
            return nullptr;
        if (score) *score = 100000;
        return IOService::probe(provider, score);
    }
    bool start(IOService *provider) override {
        if (!IOService::start(provider))
            return false;
        IOLog("PhxXhc1Stub: claimed XHC1 (1022:15ba) untouched for S0i3 isolation test\n");
        return true;
    }
};
OSDefineMetaClassAndStructors(PhxXhc1Stub, IOService)

// Minimal IOKit PM driver for AMD Pink Sardine USB4 NHI1 (1022:1669):
// Ensures USB4 ROUTER_CS_5.SLP=1 -> SLPR=1 runs BEFORE IOPCIFamily transitions NHI1 to D3hot
// and invokes ACPI NHI1._PS3 (ALIB 0x14,2 -> RSMU 0x61) exactly once in hardware order.
class PhxUsb4Pm : public IOService {
    OSDeclareDefaultStructors(PhxUsb4Pm)
private:
    IOPCIDevice *pci{nullptr};
    bool pmJoined{false};
public:
    IOService *probe(IOService *provider, SInt32 *score) override {
        uint32_t off = 0;
        if (PE_parse_boot_argn("-phxs0ixoff", &off, sizeof(off)))
            return nullptr;
        if (score) *score = 10000;
        return IOService::probe(provider, score);
    }
    bool start(IOService *provider) override {
        if (!IOService::start(provider))
            return false;
        pci = OSDynamicCast(IOPCIDevice, provider);
        if (!pci)
            return false;
        pci->enablePCIPowerManagement(kPCIPMCSPowerStateD3);
        PMinit();
        provider->joinPMtree(this);
        static IOPMPowerState kPmStates[2] = {
            { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
            { 1, IOPMDeviceUsable, IOPMPowerOn, IOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 }
        };
        registerPowerDriver(this, kPmStates, 2);
        pmJoined = true;
        gUsb4PmActive = true;
        registerService();
        IOLog("PhxUsb4Pm: attached to USB4 NHI1 (1022:1669) with D3 PM enabled\n");
        return true;
    }
    IOReturn setPowerState(unsigned long ordinal, IOService *whichDevice) override {
        (void)whichDevice;
        if (ordinal == 0) {
            if (gSelf)
                gSelf->nhi1Usb4PmSleepHook();
        } else {
            if (gSelf)
                gSelf->nhi1Usb4PmWakeHook();
        }
        return IOPMAckImplied;
    }
    void stop(IOService *provider) override {
        gUsb4PmActive = false;
        if (pmJoined) {
            PMstop();
            pmJoined = false;
        }
        pci = nullptr;
        IOService::stop(provider);
    }
};
OSDefineMetaClassAndStructors(PhxUsb4Pm, IOService)
