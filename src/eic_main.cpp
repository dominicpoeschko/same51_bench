// same51_bench eic: the SAM EIC lines as Startup sub-interrupts (chip/atsam_common/EIC.hpp ExtInt, the generated
// dispatchers of kvasir/StartUp/SharedIsr.hpp) on the E5x, with the pad -> EXTINT rule of chip/EIC_Traits.hpp.
//
// The edges come from the pins' own pulls: an input with PINCFG.PULLEN takes its pull direction from PORT.OUT
// (DS60001507N Table 32-2, l.36643; OUT, l.37180), so toggling OUT moves the level and the EIC sees an edge. Line A
// (PA27, EXTINT11 on the E5x - the D21/C21 table would say 15) counts both edges, line B (PB22, EXTINT6) rising edges
// only. On the E5x each line has a vector of its own (Table 10-1). Each line must count exactly its own edges:
// `EIC|DONE|<a>|<a expected>|<b>|<b expected>`.
//
// Afterwards the main loop serves a panic request: write 1 (assert) to `panicRequest` through the printer's control
// socket, then `kvasir_bench.py crash`.
#include "HWConfig.hpp"
//
#include <atomic>
#include <cassert>
#include <chip/atsam_common/EIC.hpp>
#include <chrono>
#include <cstdint>
#include <kvasir/Runtime/BootReport.hpp>
#include <kvasir/Runtime/FaultHandler.hpp>
#include <kvasir/Runtime/StackProtector.hpp>
#include <kvasir/StartUp/StartUp.hpp>
#include <kvasir/Util/Periodic.hpp>

using StackProtector = Kvasir::StackProtector<>;
using FaultHandler   = Kvasir::Fault::HandlerFor<>;

namespace {
using PinA = decltype(makePinLocation(Kvasir::Io::portA, Kvasir::Io::pin27));
using PinB = decltype(makePinLocation(Kvasir::Io::portB, Kvasir::Io::pin22));

std::atomic<std::uint32_t> edgesA{};
std::atomic<std::uint32_t> edgesB{};

void onA() { edgesA.fetch_add(1, std::memory_order_relaxed); }

void onB() { edgesB.fetch_add(1, std::memory_order_relaxed); }

constexpr int eicPriority = 2;

// filter off: the majority filter would only add GCLK_EIC periods of latency
using LineA = Kvasir::EIC::ExtInt<PinA,
                                  Kvasir::EIC::InterruptType::edgeBoth,
                                  &onA,
                                  eicPriority,
                                  Kvasir::Io::PullConfiguration::pullUp,
                                  false>;
using LineB = Kvasir::EIC::ExtInt<PinB,
                                  Kvasir::EIC::InterruptType::edgeRise,
                                  &onB,
                                  eicPriority,
                                  Kvasir::Io::PullConfiguration::pullUp,
                                  false>;
// DS60001507N Table 6-1 (l.1418, l.1403): PA27 is EXTINT[11], PB22 EXTINT[6]
static_assert(LineA::line == 11 && LineB::line == 6);

// GCLK_EIC (edge detection needs it, 23.5.3): DFLL48M / 512 = 93.75 kHz on generator 3
struct ClockSettings : HW::ClockSettings {
    static void peripheryClockInit() {
        using namespace Kvasir::GCLK;
        HW::ClockSettings::peripheryClockInit();
        apply(GenericClockGenerator<3, GeneratorSource::dfll, 512>::enable(),
              PeripheralChannelController<3, Peripheral::eic>::enable());
    }
};

// written over the probe: 1 = assert(false)
[[gnu::used]] std::uint32_t volatile panicRequest{};
}   // namespace

using Startup = Kvasir::Startup::Startup<ClockSettings,
                                         Clock,
                                         FaultHandler,
                                         HW::ComBackend,
                                         Kvasir::Boot::Report<>,
                                         StackProtector,
                                         Kvasir::EIC::EicBase,
                                         LineA,
                                         LineB,
                                         HW::LedPinConfig>;

namespace {
// lets the pull move the pad and the EIC take the edge; also covers errata 2.12.1 (no edge in the first three
// GCLK_EIC cycles after the enable, 32 us here)
void settle() {
    auto const until = Clock::now() + std::chrono::microseconds{200};
    while(Clock::now() < until) {}
}
}   // namespace

int main() {
    // the boot line (version, reset cause, what the run before ended in) came from Boot::Report before main
    UC_LOG_I("same51_bench eic on {}: EXTINT{} both edges, EXTINT{} rising",
             HW::Board::name,
             LineA::line,
             LineB::line);
    settle();
    // a flag the enable raised (the D21/C21 errata's spurious edge) would have counted by now
    auto const atBoot = edgesA.load() + edgesB.load();
    edgesA            = 0;
    edgesB            = 0;

    constexpr std::uint32_t togglesA = 1000;
    constexpr std::uint32_t togglesB = 600;   // starts high (pull-up): every second toggle rises
    for(std::uint32_t i = 0; i != togglesA; ++i) {
        apply(toggle(PinA{}));
        settle();
        if(i < togglesB) {
            apply(toggle(PinB{}));
            settle();
        }
        Startup::run<Kvasir::Hook::MainLoop>();
    }
    auto const a = edgesA.load();
    auto const b = edgesB.load();
    UC_LOG_I("EIC|DONE|{}|{}|{}|{}|at boot {}", a, togglesA, b, togglesB / 2, atBoot);

    Kvasir::Every<Clock> blink{std::chrono::milliseconds{500}};
    while(true) {
        if(blink.due()) { apply(toggle(HW::Board::led{})); }
        if(panicRequest == 1) { assert(false && "panic requested over the probe"); }
        Startup::run<Kvasir::Hook::MainLoop>();
    }
}

template struct Kvasir::Startup::Start<Startup>;
