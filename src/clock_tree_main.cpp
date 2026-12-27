// same51_bench clock_tree: chip_atsame51's core clock Tree (chip/ClockTree.hpp) with both of its explicit options.
// Judges itself: TREE|DONE|ok=..|failed=..
//
// What it shows
//   - Kvasir::Clocks::Sam::Tree<{...}> of kind xoscFdpll at 120 MHz: XOSC0 (8 MHz crystal, STARTUP 0xE) -> FDPLL0 ->
//     GCLK0, from ClockSettings::coreClockInit() = Tree::coreClockInit(), with an FDPLL setting of the firmware's own
//     (`.dpll = DPLL::checkedSetting<8 MHz, DIV 2, LDR 89>()`, smart_hive's numbers, not the solver's DIV 1 / LDR 59)
//     and the flash wait states written to NVMCTRL.CTRLA.RWS from Table 54-39 (`.flash = {.automatic = false}`: 5 at
//     120 MHz above 2.7 V) instead of AUTOWS
//   - that the tree reached the chip: DPLL0CTRLB LBYPASS/WUF (errata 2.13.1) and DIV, DPLL0RATIO LDR, CTRLA AUTOWS 0 /
//     RWS 5, CMCC SR.CSTS 1 (the cache on: DS60001507N 11.10.4) read back
//   - GCLK0 counted by FREQM against the crystal (XOSC0 / 8 = 1 MHz on generator 3, REFNUM 100, as in dpll_main):
//     within 0.1 %
//   - the Tree's refusals are must-fail cases of chip_atsame51 (tests/conformance/tree_must_fail.cpp, ctest)
#define SAME51_BENCH_CORE_ON_DPLL 1
#include "HWConfig.hpp"
//
#include <chrono>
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
namespace S = Kvasir::Clocks::Sam;
using Freqm = Kvasir::Peripheral::FREQM::Registers<>;
using Osc   = Kvasir::Peripheral::OSCCTRL::Registers<>;

constexpr std::uint32_t refHz  = 1'000'000;
constexpr std::uint32_t refNum = 100;

using Tree = S::Tree<{.cpu    = HW::clockSpeedValue,
                      .source = {.hz = HW::Board::crystalHz},
                      .dpll   = Kvasir::DPLL::checkedSetting<HW::Board::crystalHz, 2, 89>(),
                      .xosc   = {.startup = 0xE},
                      .flash  = {.automatic = false}}>;
static_assert(Tree::dpll.div == 2 && Tree::dpll.ldr == 89 && Tree::waitStates == 5);

// FREQM's bus clock (APBAMASK.FREQM, reset 0, 15.8.7), GCLK_FREQM_REF = generator 3 (XOSC0 / 8)
struct FreqmClocks {
    static constexpr auto powerClockEnable
      = list(typename Kvasir::PM::Enable<Freqm::baseAddr>::action{});
};

struct ClockSettings {
    using Provides = Tree::Provides;

    static void coreClockInit() { Tree::coreClockInit(); }

    static void peripheryClockInit() {
        using namespace Kvasir::GCLK;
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
std::uint32_t readField(Field f) {
    return static_cast<std::uint32_t>(get<0>(apply(read(f))));
}

// one FREQM measurement of GCLK_FREQM_MSR from generator 0, in Hz; 0 on overflow or no end (dpll_main's measure<0>)
std::uint32_t measureGclk0() {
    using namespace Kvasir::GCLK;
    apply(Freqm::CTRLA::overrideDefaults(clear(Freqm::CTRLA::enable)));
    R::waitUntil<Kvasir::Chip::Sam::SyncBound>(R::isClear(Freqm::SYNCBUSY::enable));
    using Msr
      = Kvasir::Peripheral::GCLK::Registers<>::PCHCTRL<static_cast<unsigned>(Peripheral::freqmMsr)>;
    apply(PeripheralChannelController<0, Peripheral::freqmMsr>::enable());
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
    if(!done || readField(Freqm::STATUS::ovf) != 0) { return 0; }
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
      "same51_bench clock_tree on {}: Tree xoscFdpll {} Hz, FDPLL0 DIV {} LDR {} (.dpll), RWS {}",
      HW::Board::name,
      HW::clockSpeedValue,
      Tree::dpll.div,
      Tree::dpll.ldr,
      Tree::waitStates);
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
    auto const lbypass = readField(D0::CTRLB::lbypass);
    auto const wuf     = readField(D0::CTRLB::wuf);
    auto const div     = readField(D0::CTRLB::div);
    auto const ldr     = readField(D0::RATIO::ldr);
    UC_LOG_I("TREE|CHECK|0|DPLL0CTRLB LBYPASS={} WUF={} DIV={}, DPLL0RATIO LDR={}|{}",
             lbypass,
             wuf,
             div,
             ldr,
             tally(lbypass == 1 && wuf == 1 && div == Tree::dpll.div && ldr == Tree::dpll.ldr));

    using NVM         = Kvasir::Peripheral::NVMCTRL::Registers<>;
    auto const autows = readField(NVM::CTRLA::autows);
    auto const rws    = readField(NVM::CTRLA::rws);
    auto const csts   = readField(Kvasir::Peripheral::CMCC::Registers<>::SR::csts);
    UC_LOG_I("TREE|CHECK|1|NVMCTRL.CTRLA AUTOWS={} RWS={}, CMCC SR.CSTS={}|{}",
             autows,
             rws,
             csts,
             tally(autows == 0 && rws == Tree::waitStates && csts == 1));

    auto const core = measureGclk0();
    UC_LOG_I("TREE|CHECK|2|GCLK0 {} Hz by FREQM, want {}|{}",
             core,
             HW::clockSpeedValue,
             tally(near(core, HW::clockSpeedValue)));

    UC_LOG_I("TREE|DONE|ok={}|failed={}", ok, failed);

    Kvasir::Every<Clock> blink{std::chrono::milliseconds{500}};
    while(true) {
        if(blink.due()) { apply(toggle(HW::Board::led{})); }
        Startup::run<Kvasir::Hook::MainLoop>();
    }
}

template struct Kvasir::Startup::Start<Startup>;
