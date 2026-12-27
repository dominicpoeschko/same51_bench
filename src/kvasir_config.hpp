#pragma once
// The image's config header: what the libraries look up by uc_log::Tag::User - the log sink and the log clock, both
// complete. uc_log/uc_log.hpp includes it first (UC_LOG_CONFIG_HEADER, set by target_configure_kvasir for
// src/kvasir_config.hpp), so every TU that logs sees the same specialisations before any log line. Never include
// uc_log/uc_log.hpp here, directly or through another header (that is a named #error). A main that defines
// SAME51_BENCH_CORE_ON_DPLL before its first include gets the 120 MHz clock (HWConfig.hpp).

#include "chip/atsam_common/DebuggerPresent.hpp"
#include "uc_log/LogClock.hpp"
#include "uc_log/RttLog.hpp"

namespace uc_log {
template<>
struct ComBackend<uc_log::Tag::User>
  : public uc_log::RttLog<Kvasir::Chip::DebuggerPresent, uc_log::Rings<1024, 256>> {};
}   // namespace uc_log

#include <kvasir/Log/SystickLogClock.hpp>

namespace HW {
#ifdef SAME51_BENCH_CORE_ON_DPLL
inline constexpr auto clockSpeedValue = 120'000'000;
#else
inline constexpr auto clockSpeedValue = 48'000'000;
#endif

using SystickClock = Kvasir::Log::SystickLogClock<clockSpeedValue, 20>;
}   // namespace HW

namespace uc_log {
template<>
struct LogClock<uc_log::Tag::User> : public HW::SystickClock {};
}   // namespace uc_log
