// same51_bench dpll: the E5x FDPLL200M building block (chip_atsame51 Dpll.hpp) with errata 2.13.1's workaround
// (DS80000748T, revisions A and D: LBYPASS = 1, WUF = 1, CLKRDY, then a 10 ms settle before a generator takes the DPLL).
// Judges itself: DPLL|DONE|ok=..|failed=..
//
// What it shows
//   - the clock tree smart_hive runs: XOSC0 (8 MHz crystal) -> FDPLL0 at 120 MHz -> GCLK0, set up in
//     ClockSettings::coreClockInit() (HWConfig.hpp, SAME51_BENCH_CORE_ON_DPLL) by chip_atsame51's Tree
//     (chip/ClockTree.hpp: Kvasir::DPLL::configure<0, ...>(), the bounded CLKRDY wait, Kvasir::DPLL::settle<0>());
//     clock_tree_main.cpp shows the Tree itself
//   - that the options reached the chip: DPLL0CTRLB.LBYPASS and WUF read back 1 (DS60001507N 28.8.14)
//   - FDPLL1 configured at run time (100 MHz from the same crystal, the solver's setting): the cycles from ENABLE to CLKRDY and the cost of
//     settle<1>(), counted by the DWT cycle counter at 120 MHz
//   - both clocks counted by FREQM (chapter 30) against XOSC0 / 8 = 1 MHz on generator 3: f = VALUE / REFNUM x 1 MHz
//     (30.6.1), REFNUM 100 (VALUE stays below 2^24 up to 167 MHz). GCLK0 straight from generator 0, FDPLL1 through
//     generator 4. Pass: within 0.1 % (10 counts of 120000 / 8000 - the reference is the crystal)
#define SAME51_BENCH_CORE_ON_DPLL 1
#include "HWConfig.hpp"
//
#include <chrono>
#include <cortex_common/Debug.hpp>
#include <cstdint>
#include <kvasir/Runtime/BootReport.hpp>
#include <kvasir/Runtime/FaultHandler.hpp>
#include <kvasir/Runtime/StackProtector.hpp>
#include <kvasir/StartUp/StartUp.hpp>
#include <kvasir/Util/Periodic.hpp>
#include <string_view>

using StackProtector = Kvasir::StackProtector<>;
using FaultHandler   = Kvasir::Fault::HandlerFor<>;

namespace {
using Freqm = Kvasir::Peripheral::FREQM::Registers<>;
using Osc   = Kvasir::Peripheral::OSCCTRL::Registers<>;

// FDPLL1: 100 MHz from the 8 MHz crystal, inside the DCO's 96..200 MHz (Table 54-53); the solver picks DIV and LDR
constexpr auto          dpll1  = Kvasir::DPLL::fromXosc<HW::Board::crystalHz, 100'000'000>();
constexpr std::uint32_t refHz  = 1'000'000;
constexpr std::uint32_t refNum = 100;

// FREQM's bus clock (APBAMASK.FREQM, reset 0, 15.8.7), GCLK_FREQM_REF = generator 3 (XOSC0 / 8), GCLK_FREQM_MSR
// switched per measurement
struct FreqmClocks {
    static constexpr auto powerClockEnable
      = list(typename Kvasir::PM::Enable<Freqm::baseAddr>::action{});
};

struct ClockSettings : HW::ClockSettings {
    static void peripheryClockInit() {
        using namespace Kvasir::GCLK;
        HW::ClockSettings::peripheryClockInit();
        apply(
          GenericClockGenerator<3, GeneratorSource::xosc0, HW::Board::crystalHz / refHz>::enable(),
          PeripheralChannelController<3, Peripheral::freqmRef>::enable());
    }
};
}   // namespace

using Startup = Kvasir::Startup::Startup<ClockSettings,
                                         Clock,
                                         FaultHandler,
                                         HW::ComBackend,
                                         Kvasir::Boot::Report<>,
                                         StackProtector,
                                         FreqmClocks,
                                         HW::LedPinConfig>;

namespace {
namespace R = Kvasir::Register;

template<typename Field>
bool readsOne(Field f) {
    return static_cast<std::uint32_t>(get<0>(apply(read(f)))) != 0;
}

// one FREQM measurement of GCLK_FREQM_MSR (PCHCTRL5) from generator Gen, in Hz; 0 on overflow or no end
template<unsigned Gen>
std::uint32_t measure() {
    using namespace Kvasir::GCLK;
    apply(Freqm::CTRLA::overrideDefaults(clear(Freqm::CTRLA::enable)));
    R::waitUntil<Kvasir::Chip::Sam::SyncBound>(R::isClear(Freqm::SYNCBUSY::enable));
    // a channel changes its generator only while disabled, CHEN read back each way (14.6.3.3)
    using Msr
      = Kvasir::Peripheral::GCLK::Registers<>::PCHCTRL<static_cast<unsigned>(Peripheral::freqmMsr)>;
    apply(clear(Msr::chen));
    R::waitUntil<Kvasir::Chip::Sam::SyncBound>(R::isClear(Msr::chen));
    apply(PeripheralChannelController<Gen, Peripheral::freqmMsr>::enable());
    R::waitUntil<Kvasir::Chip::Sam::SyncBound>(R::isSet(Msr::chen));
    apply(
      Freqm::CFGA::overrideDefaults(write(Freqm::CFGA::refnum, R::value<std::uint16_t, refNum>())));
    apply(reset(Freqm::STATUS::ovf));
    apply(Freqm::CTRLA::overrideDefaults(set(Freqm::CTRLA::enable)));
    R::waitUntil<Kvasir::Chip::Sam::SyncBound>(R::isClear(Freqm::SYNCBUSY::enable));
    apply(set(Freqm::CTRLB::start));
    // REFNUM periods of 1 MHz: 100 us, bounded at 10 ms
    auto const done
      = R::waitUntil<Kvasir::Register::MicrosecondsBound<10'000>, R::OnTimeout::Report>(
        R::isClear(Freqm::STATUS::busy));
    if(!done || readsOne(Freqm::STATUS::ovf)) { return 0; }
    auto const value = get<0>(apply(read(Freqm::_VALUE::_value)));
    return static_cast<std::uint32_t>(std::uint64_t{value} * refHz / refNum);
}

bool near(std::uint32_t got,
          std::uint64_t want) {
    auto const diff = got > want ? got - want : want - got;
    return diff * 1000 <= want;
}
}   // namespace

int main() {
    // the boot line (version, reset cause, what the run before ended in) came from Boot::Report before main
    UC_LOG_I(
      "same51_bench dpll on {}: FDPLL0 {} Hz (DIV {}, LDR {}), FDPLL1 {} Hz (DIV {}, LDR {}, GCLK "
      "/{})",
      HW::Board::name,
      HW::clockSpeedValue,
      HW::ClockSettings::Tree::dpll.div,
      HW::ClockSettings::Tree::dpll.ldr,
      100'000'000,
      dpll1.div,
      dpll1.ldr,
      dpll1.gclkDiv);
    std::uint32_t ok     = 0;
    std::uint32_t failed = 0;
    auto const    tally  = [&](bool good) {
        if(good) {
            ++ok;
        } else {
            ++failed;
        }
        return std::string_view{good ? "ok" : "FAIL"};
    };

    using D0           = Osc::DPLL<0>;
    bool const lbypass = readsOne(D0::CTRLB::lbypass);
    bool const wuf     = readsOne(D0::CTRLB::wuf);
    bool const ready0  = readsOne(D0::STATUS::clkrdy);
    bool const lock0   = readsOne(D0::STATUS::lock);
    UC_LOG_I("DPLL|CHECK|0|DPLL0CTRLB LBYPASS={} WUF={}, CLKRDY={} LOCK={}|{}",
             lbypass,
             wuf,
             ready0,
             lock0,
             tally(lbypass && wuf && ready0));

    auto const core = measure<0>();
    UC_LOG_I("DPLL|CHECK|1|GCLK0 {} Hz by FREQM, want {}|{}",
             core,
             HW::clockSpeedValue,
             tally(near(core, HW::clockSpeedValue)));

    // FDPLL1 at run time, timed
    using namespace Kvasir::GCLK;
    Kvasir::Core::Debug::enableCycleCounter();
    auto const t0 = Kvasir::Core::Debug::cycleCount();
    apply(Kvasir::DPLL::configure<1, dpll1>());
    auto const ready = R::waitUntil<Kvasir::Chip::DpllReadyBound, R::OnTimeout::Report>(
      R::isSet(Osc::DPLL<1>::STATUS::clkrdy));
    auto const t1 = Kvasir::Core::Debug::cycleCount();
    Kvasir::DPLL::settle<1>();
    auto const t2 = Kvasir::Core::Debug::cycleCount();
    apply(GenericClockGenerator<4, GeneratorSource::dpll1, dpll1.gclkDiv>::enable());
    constexpr auto cyclesPerUs = static_cast<std::uint32_t>(HW::clockSpeedValue / 1'000'000);
    bool const     settled     = (t2 - t1) / cyclesPerUs >= 10'000;
    UC_LOG_I("DPLL|CHECK|2|FDPLL1 CLKRDY after {} cycles ({} us, {} polls), settle {} us|{}",
             t1 - t0,
             (t1 - t0) / cyclesPerUs,
             ready.polls,
             (t2 - t1) / cyclesPerUs,
             tally(static_cast<bool>(ready) && settled));

    auto const f1   = measure<4>();
    auto const want = dpll1.achieved.num / dpll1.achieved.den;
    UC_LOG_I("DPLL|CHECK|3|FDPLL1 / {} = {} Hz by FREQM, want {}|{}",
             dpll1.gclkDiv,
             f1,
             want,
             tally(near(f1, want)));

    UC_LOG_I("DPLL|DONE|ok={}|failed={}", ok, failed);

    Kvasir::Every<Clock> blink{std::chrono::milliseconds{500}};
    while(true) {
        if(blink.due()) { apply(toggle(HW::Board::led{})); }
        Startup::run<Kvasir::Hook::MainLoop>();
    }
}

template struct Kvasir::Startup::Start<Startup>;
