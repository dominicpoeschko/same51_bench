// same51_bench clean_start: the SAM E5x image started the way a bootloader starts it - a jump into its own reset vector,
// no reset - with core state a reset would have cleared (samd21_bench clean_start is the D21 twin, test_examples
// 127_clean_start the RP one). The start after each jump checks from main that Startup put everything back. Then the
// park of GCLK0, which a jump never reaches on an image at address 0 (the restart comes first), called from main on
// the three states it is for. Judges itself: SAMCLEAN|DONE|ok=..|failed=..
//
// What it shows
//   - Kvasir::Startup::Sam::restartIfNotFromReset() (chip_atsam_common StartUp.hpp, FirstInitStep) with the E5x's
//     Kvasir::Startup::Sam::StartTraits::looksLikeAfterReset() (chip_atsame51 Start.hpp): this image turns on TC0's bus clock (APBAMASK
//     bit 14, DS60001507N 15.8.7), so after a jump APBAMASK is not its reset value and the chip resets itself once
//     (SysResetReq); the next start reports `restartedAfterJump()`. Every jump check below runs after that restart:
//     the jump's marker in the NVIC is gone (a reset clears it), the tour record in .noInit is not
//   - the naked reset entry (Kvasir_SDK StartUp.hpp) and the core package's cleanCore(): SysTick stopped,
//     PendSV/SysTick pending cleared, CONTROL.SPSEL 0
//   - StartTraits::parkMainClock() (chip_atsame51 Start.hpp): GCLK0 back onto the DFLL48M in open loop, from GCLK0 on
//     OSCULP32K with the DFLL on demand and unrequested (step 4: the DFLL is off then, and DFLLRDY only rises once
//     ONDEMAND is cleared), and from GCLK0 on a DFLL in closed loop (step 5: errata 2.8.2, DFLLRDY not before fine
//     lock - the park goes back to open loop first), and from GCLK0 on the DFLL in open loop but divided (step 6:
//     GENCTRL0 /4, MCLK CPUDIV /2, NVMCTRL AUTOWS off - what an earlier image may leave; the park writes GENCTRL0 /1,
//     CPUDIV back to 1 and AUTOWS on, DS60001507N 14.8.3, 15.8.5, 25.8.1)
//
// Steps: 0 SysTick running with TICKINT and a 100-cycle reload, PRIMASK clear; 1 PendSV pending (no handler: the
// unhandled-interrupt panic if taken); 2 CONTROL.SPSEL = 1 with PSP in a buffer of its own; 3 PRIMASK set and IRQ 132
// (ICM, unused here; Table 10-1) enabled and pending; 4 park from OSCULP32K; 5 park from closed loop; 6 park from a
// divided open loop.
#include "HWConfig.hpp"
//
#include <array>
#include <chrono>
#include <cstdint>
#include <kvasir/Register/Register.hpp>
#include <kvasir/Runtime/BootReport.hpp>
#include <kvasir/Runtime/FaultHandler.hpp>
#include <kvasir/Runtime/StackProtector.hpp>
#include <kvasir/StartUp/StartUp.hpp>
#include <kvasir/Util/Periodic.hpp>
#include <string_view>

using StackProtector = Kvasir::StackProtector<>;
using FaultHandler   = Kvasir::Fault::HandlerFor<>;

namespace {
// TC0's bus clock on: the difference a jump leaves behind (no TC0 driver needs it)
struct ApbMark {
    static constexpr auto initStepPeripheryConfig
      = list(set(Kvasir::Peripheral::MCLK::Registers<>::APBAMASK::tc0_));
};
}   // namespace

using Startup = Kvasir::Startup::Startup<HW::ClockSettings,
                                         Clock,
                                         FaultHandler,
                                         HW::ComBackend,
                                         Kvasir::Boot::Report<>,
                                         StackProtector,
                                         ApbMark,
                                         HW::LedPinConfig>;

namespace {
constexpr unsigned spareIrq
  = 132;   // ICM (Table 10-1, chip/Interrupt.hpp): in no Startup list here

// Armv7-M ARM DDI0403E B3.3 (SysTick), B3.2.4 (ICSR), B3.4 (NVIC): the core package's generated registers
using SystCsr = Kvasir::Peripheral::SYSTICK::Registers<>::CSR;
using SystRvr = Kvasir::Peripheral::SYSTICK::Registers<>::RVR;
using SystCvr = Kvasir::Peripheral::SYSTICK::Registers<>::CVR;
using Icsr    = Kvasir::Peripheral::SCB::Registers<>::ICSR;
using Iser    = Kvasir::Peripheral::NVIC::Registers<>::ISER<spareIrq / 32U>;
using Ispr    = Kvasir::Peripheral::NVIC::Registers<>::ISPR<spareIrq / 32U>;
// the jump's marker: IRQ 132's priority, 0 after any reset (DDI0403E B3.4.9)
using MarkerPri = Kvasir::Peripheral::NVIC::Registers<>::IPR<spareIrq / 4U>::PRI<spareIrq % 4U>;
// PRI is bits 7:5 here (three priority bits)
constexpr std::uint32_t markerLevel = 2U;

using GC   = Kvasir::Peripheral::GCLK::Registers<>;
using Osc  = Kvasir::Peripheral::OSCCTRL::Registers<>;
using Mclk = Kvasir::Peripheral::MCLK::Registers<>;
using Nvmc = Kvasir::Peripheral::NVMCTRL::Registers<>;

template<typename Reg>
std::uint32_t rd() {
    return Kvasir::Register::readWhole(Reg::FULLREGISTER);
}

template<typename Reg>
void wr(std::uint32_t v) {
    Kvasir::Register::writeWhole(Reg::FULLREGISTER, v);
}

std::uint32_t addressOf(void (*f)()) {
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(f));
}

std::uint32_t control() {
    std::uint32_t v{};
    asm volatile("mrs %0, control" : "=r"(v));
    return v;
}

// a one-bit field reads 1 (enum-typed fields included)
template<typename Field>
bool readsOne(Field f) {
    return static_cast<std::uint32_t>(get<0>(apply(read(f)))) != 0;
}

bool jumpMarked() { return get<0>(apply(read(MarkerPri::pri))) == markerLevel; }

void markJump(bool on) { apply(write(MarkerPri::pri, on ? markerLevel : 0U)); }

// GENCTRL0.SRC (14.8.3): 0x06 DFLL48M, 0x04 OSCULP32K
std::uint32_t gclk0SrcField() {
    return static_cast<std::uint32_t>(get<0>(apply(read(GC::GENCTRL<0>::src))));
}

void waitGclk0() {
    Kvasir::Register::waitUntil<Kvasir::Chip::Sam::SyncBound>(
      [] { return !Kvasir::GCLK::gclk0Syncing(); });
}

constexpr std::array<std::string_view, 7> stepName{
  "SysTick running, PRIMASK clear",
  "PendSV pending",
  "CONTROL.SPSEL = 1",
  "PRIMASK, IRQ 132 pending",
  "park: GCLK0 on OSCULP32K, DFLL on demand",
  "park: GCLK0 on the DFLL in closed loop",
  "park: GCLK0 on the DFLL /4, CPUDIV /2, AUTOWS off"};
constexpr unsigned jumpSteps = 4;

struct Tour {
    static constexpr std::uint32_t magicValue  = 0xC1EA'5E51U;
    static constexpr std::uint32_t expectValue = 0x5E1F'0E51U;
    std::uint32_t                  magic;
    std::uint32_t                  expect;
    std::uint32_t                  step;
    std::uint32_t                  ok;
    std::uint32_t                  failed;
    std::uint32_t                  sourceBefore;   // GCLK0's source right before the jump
};

[[gnu::section(".noInit")]] Tour volatile tour;
[[gnu::section(".noInit")]] alignas(8) std::array<std::uint32_t,
                                                  256> processStack;

[[noreturn]] void jumpToSelf(std::uint32_t control,
                             std::uint32_t psp) {
    auto const* v = reinterpret_cast<std::uint32_t const*>(addressOf(&_LINKER_vectors_start_));
    asm volatile(
      ".syntax unified   \n"
      "msr psp, %[psp]   \n"
      "msr control, %[c] \n"
      "isb               \n"
      "msr msp, %[sp]    \n"
      "bx %[entry]       \n"
      :
      : [psp] "r"(psp), [c] "r"(control), [sp] "r"(v[0]), [entry] "r"(v[1])
      : "memory");
    __builtin_unreachable();
}

[[noreturn]] void dirtyAndJump(unsigned step) {
    std::uint32_t ctrl = 0;
    std::uint32_t psp  = 0;
    asm volatile("cpsid i" ::: "memory");
    switch(step) {
    case 0:
        wr<SystRvr>(100);
        wr<SystCvr>(0);
        apply(set(SystCsr::enable), set(SystCsr::tickint), set(SystCsr::clksource));
        asm volatile("cpsie i" ::: "memory");
        break;
    case 1: apply(set(Icsr::pendsvset)); break;
    case 2:
        ctrl = 1U << 1;
        psp  = static_cast<std::uint32_t>(
          reinterpret_cast<std::uintptr_t>(processStack.data() + processStack.size()));
        break;
    case 3:
        apply(set(Iser::SETENA<spareIrq % 32U>::setena));
        apply(set(Ispr::SETPEND<spareIrq % 32U>::setpend));
        break;
    default: break;
    }
    jumpToSelf(ctrl, psp);
}

void count(bool good) {
    if(good) {
        tour.ok = tour.ok + 1;
    } else {
        tour.failed = tour.failed + 1;
    }
}

void checkJump(unsigned step) {
    std::uint32_t const c         = control();
    std::uint32_t const src       = gclk0SrcField();
    bool const          restarted = Kvasir::Startup::Sam::restartedAfterJump();
    // CONTROL.nPRIV and SPSEL; FPCA (bit 2) is the FPU's business
    bool good = restarted && (c & 0x3U) == 0 && tour.sourceBefore == 6U && src == 6U;
    switch(step) {
    case 0:
        good = good && readsOne(SystCsr::enable) && readsOne(SystCsr::tickint)
            && readsOne(SystCsr::clksource) && rd<SystRvr>() != 100U;
        break;
    case 1: good = good && !readsOne(Icsr::pendsvset); break;
    case 3:
        good = good && !readsOne(Ispr::SETPEND<spareIrq % 32U>::setpend)
            && !readsOne(Iser::SETENA<spareIrq % 32U>::setena);
        break;
    default: break;
    }
    count(good);
    UC_LOG_I(
      "SAMCLEAN|CHECK|{}|{}|reached main|restarted={} CONTROL={:#x} GCLK0 source before {:#x} now "
      "{:#x}|{}",
      step,
      stepName[step],
      restarted,
      c,
      tour.sourceBefore,
      src,
      std::string_view{good ? "ok" : "FAIL"});
}

// After a park: GCLK0 on the DFLL, the DFLL enabled, on demand again (its reset state), in open loop, ready
void checkPark(unsigned step,
               bool     setUp) {
    std::uint32_t const src        = gclk0SrcField();
    bool const          enabled    = readsOne(Osc::DFLLCTRLA::enable);
    bool const          onDemand   = readsOne(Osc::DFLLCTRLA::ondemand);
    bool const          closedLoop = readsOne(Osc::DFLLCTRLB::mode);
    bool const          ready      = readsOne(Osc::STATUS::dfllrdy);
    bool const          good = setUp && src == 6U && enabled && onDemand && !closedLoop && ready;
    count(good);
    UC_LOG_I(
      "SAMCLEAN|CHECK|{}|{}|set up={} GCLK0 source {:#x} DFLL enable={} ondemand={} closed loop={} "
      "ready={}|{}",
      step,
      stepName[step],
      setUp,
      src,
      enabled,
      onDemand,
      closedLoop,
      ready,
      std::string_view{good ? "ok" : "FAIL"});
}

// step 4: the D21's OSC8M trap on the E5x - GCLK0 off the DFLL, which then (ONDEMAND = 1, nobody requesting it) stops
bool parkFromUlp32k() {
    using namespace Kvasir::GCLK;
    apply(set(Osc::DFLLCTRLA::ondemand));
    apply(GenericClockGenerator<0, GeneratorSource::osculp32k, 1>::enable());
    waitGclk0();
    bool const setUp = gclk0SrcField() == 4U;
    Kvasir::Startup::Sam::StartTraits::parkMainClock();
    return setUp;
}

// step 5: closed loop on a 32 kHz reference - generator 2 from OSCULP32K into PCHCTRL0 (GCLK_DFLL48M_REF, Table
// 14-9), DFLLMUL.MUL 1465 (48 MHz / 32768 Hz, the solver's DFLL::closedLoop), small steps, then DFLLCTRLB.MODE
// (28.6.4.1)
bool parkFromClosedLoop() {
    using namespace Kvasir::GCLK;
    namespace R = Kvasir::Register;
    constexpr auto mul
      = Kvasir::DFLL::closedLoop<Kvasir::ClockLimits::E5x::dfll48m>(32'768, 48'000'000).mul;
    static_assert(mul == 1465);
    apply(GenericClockGenerator<2, GeneratorSource::osculp32k, 1>::enable());
    apply(PeripheralChannelController<2, Peripheral::dfll48>::enable());
    apply(Osc::DFLLMUL::overrideDefaults(write(Osc::DFLLMUL::mul, R::value<mul>()),
                                         write(Osc::DFLLMUL::cstep, R::value<1U>()),
                                         write(Osc::DFLLMUL::fstep, R::value<1U>())));
    R::waitUntil<Kvasir::Chip::Sam::SyncBound>(R::isClear(Osc::DFLLSYNC::dfllmul));
    apply(set(Osc::DFLLCTRLB::mode));
    R::waitUntil<Kvasir::Chip::Sam::SyncBound>(R::isClear(Osc::DFLLSYNC::dfllctrlb));
    auto const until = Clock::now() + std::chrono::milliseconds{20};
    while(Clock::now() < until) {}
    bool const setUp = readsOne(Osc::DFLLCTRLB::mode) && gclk0SrcField() == 6U;
    Kvasir::Startup::Sam::StartTraits::parkMainClock();
    return setUp;
}

// GENCTRL0 DIVSEL/DIV (14.8.3: DIVSEL 0 with DIV 0 or 1 is undivided) and MCLK CPUDIV (15.8.5)
std::uint32_t gclk0Div() {
    return static_cast<std::uint32_t>(get<0>(apply(read(GC::GENCTRL<0>::div))));
}

bool gclk0Undivided() {
    return get<0>(apply(read(GC::GENCTRL<0>::divsel))) == GC::GENCTRL<0>::DIVSELVal::div1
        && gclk0Div() <= 1U;
}

std::uint32_t cpuDiv() {
    return static_cast<std::uint32_t>(get<0>(apply(read(Mclk::CPUDIV::div))));
}

// step 6: still the DFLL in open loop (the state step 5's park left), but divided - GENCTRL0 /4 and CPUDIV /2, 6 MHz
// for the CPU - and AUTOWS off: RWS alone then, whatever the tree left; 0 WS holds up to 19 MHz (Table 54-38, md
// l.86622). CPUDIV first (24 MHz, AUTOWS still on), INTFLAG.CKRDY waited for (15.6.2.5, md l.6959).
bool parkFromDivided() {
    using namespace Kvasir::GCLK;
    namespace R = Kvasir::Register;
    apply(write(Mclk::CPUDIV::div, R::value<Mclk::CPUDIV::DIVVal, Mclk::CPUDIV::DIVVal::div2>()));
    R::waitUntil<Kvasir::Chip::Sam::SyncBound>(R::isSet(Mclk::INTFLAG::ckrdy));
    apply(GenericClockGenerator<0, GeneratorSource::dfll, 4>::enable());
    waitGclk0();
    apply(clear(Nvmc::CTRLA::autows));
    bool const setUp = gclk0SrcField() == 6U && !gclk0Undivided() && gclk0Div() == 4U
                    && cpuDiv() == 2U && !readsOne(Nvmc::CTRLA::autows);
    Kvasir::Startup::Sam::StartTraits::parkMainClock();
    bool const restored = gclk0Undivided() && cpuDiv() == 1U && readsOne(Nvmc::CTRLA::autows);
    UC_LOG_I("SAMCLEAN|UNDIVIDED|GENCTRL0 DIV {} CPUDIV {} AUTOWS {}|{}",
             gclk0Div(),
             cpuDiv(),
             readsOne(Nvmc::CTRLA::autows),
             std::string_view{restored ? "ok" : "FAIL"});
    return setUp && restored;
}
}   // namespace

int main() {
    // the boot line (version, reset cause, what the run before ended in) came from Boot::Report before main
    // the jump's own marker, or - the image restarts after a jump (above) - the restart's
    bool const tourStart = tour.magic == Tour::magicValue && tour.expect == Tour::expectValue
                        && (jumpMarked() || Kvasir::Startup::Sam::restartedAfterJump());
    tour.expect          = 0;
    markJump(false);
    if(!tourStart) {
        tour.magic  = Tour::magicValue;
        tour.ok     = 0;
        tour.failed = 0;
        tour.step   = 0;
        UC_LOG_I("same51_bench clean_start on {}: {} jump steps, {} park steps",
                 HW::Board::name,
                 jumpSteps,
                 stepName.size() - jumpSteps);
    } else {
        checkJump(tour.step);
        tour.step = tour.step + 1;
    }
    if(tour.step < jumpSteps) {
        UC_LOG_I("SAMCLEAN|STEP|{}|{} -> jump", tour.step, stepName[tour.step]);
        auto const until = Clock::now() + std::chrono::milliseconds{100};
        while(Clock::now() < until) {}
        tour.sourceBefore = gclk0SrcField();
        tour.expect       = Tour::expectValue;
        markJump(true);
        dirtyAndJump(tour.step);
    }

    UC_LOG_I("SAMCLEAN|STEP|4|{}", stepName[4]);
    checkPark(4, parkFromUlp32k());
    UC_LOG_I("SAMCLEAN|STEP|5|{}", stepName[5]);
    checkPark(5, parkFromClosedLoop());
    UC_LOG_I("SAMCLEAN|STEP|6|{}", stepName[6]);
    checkPark(6, parkFromDivided());
    UC_LOG_I("SAMCLEAN|DONE|ok={}|failed={}", tour.ok, tour.failed);
    tour.magic = 0;

    Kvasir::Every<Clock> blink{std::chrono::milliseconds{500}};
    while(true) {
        if(blink.due()) { apply(toggle(HW::Board::led{})); }
        Startup::run<Kvasir::Hook::MainLoop>();
    }
}

template struct Kvasir::Startup::Start<Startup>;
