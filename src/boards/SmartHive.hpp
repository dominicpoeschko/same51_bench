#pragma once
// The smart_hive node boards (scale and frame): an ATSAME51J18A with an 8 MHz crystal on XOSC0 (PA14/PA15), CAN0 on
// PA24/PA25 to a transceiver, the LED on PB01 (smart_hive/README.md "Hardware"). The bench mains use pads smart_hive
// leaves unused; whether the boards wire anything to them is unchecked until the board run.
#include "chip/atsam_common/Io.hpp"

#include <cstdint>
#include <string_view>

namespace HW { namespace Board {
    inline constexpr std::string_view name = "smart_hive node board (ATSAME51J18A)";

    inline constexpr std::uint64_t crystalHz = 8'000'000;

    using led = decltype(makePinLocation(Kvasir::Io::portB, Kvasir::Io::pin1));
}}   // namespace HW::Board
