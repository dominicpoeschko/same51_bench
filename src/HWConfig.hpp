#pragma once
// The bench's clock tree, log backend and LED. Two trees: by default GCLK0 stays where a reset leaves it, on the
// DFLL48M in open loop (GENCTRL0 reset SRC 6, DS60001507N 14.8.3; 48 MHz). A main that defines
// SAME51_BENCH_CORE_ON_DPLL before including this header runs at 120 MHz from XOSC0 through FDPLL0 instead - the
// smart_hive tree, both from chip/ClockTree.hpp.

// uc_log.hpp reads kvasir_config.hpp (log sink, log clock) before anything else; every other header in
// any order.
#include "boards/SmartHive.hpp"
#include "chip/chip.hpp"
#include "uc_log/uc_log.hpp"

using Clock = HW::SystickClock;

namespace HW {
using ComBackend = uc_log::ComBackend<uc_log::Tag::User>;

// The core clock is chip_atsame51's Tree (chip/ClockTree.hpp): by default the DFLL48M in open loop as a reset leaves
// it, AUTOWS and the CMCC on; under SAME51_BENCH_CORE_ON_DPLL XOSC0 (8 MHz crystal, STARTUP 0xE = 16384 OSCULP32K
// cycles, ~0.5 s: DS60001507N Table 28-6; IMULT 3, IPTAT 2 from Table 28-7) -> FDPLL0 at 120 MHz on the solver's
// setting (8 MHz / (2 (1 + 1)) = 2 MHz x 60, chip/DpllSetting.hpp) with errata 2.13.1's LBYPASS, WUF and settle.
struct ClockSettings {
#ifdef SAME51_BENCH_CORE_ON_DPLL
    using Tree = Kvasir::Clocks::Sam::Tree<
      {.cpu = clockSpeedValue, .source = {.hz = Board::crystalHz}, .xosc = {.startup = 0xE}}>;
    static_assert(Tree::dpll.div == 1 && Tree::dpll.ldr == 59 && Tree::dpll.gclkDiv == 1);
#else
    using Tree = Kvasir::Clocks::Sam::Tree<{.cpu  = clockSpeedValue,
                                            .kind = Kvasir::Clocks::Sam::Source::dfllOpenLoop}>;
#endif
    // what SysTick claims: the CPU's clock (120 MHz on the DPLL, else the DFLL's 48 MHz: kvasir_config.hpp)
    using Provides = Tree::Provides;

    static void coreClockInit() { Tree::coreClockInit(); }

    static void peripheryClockInit() {}
};

struct LedPinConfig {
    static constexpr auto initStepPinConfig = list(makeOutput(Board::led{}));
};

}   // namespace HW
