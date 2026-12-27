#pragma once
// The image's config header: what the libraries look up by uc_log::Tag::User - the log sink and the log clock, both
// complete. uc_log/uc_log.hpp includes it first (UC_LOG_CONFIG_HEADER, set by target_configure_kvasir for
// src/kvasir_config.hpp), so every TU that logs sees the same specialisations before any log line. Never include
// uc_log/uc_log.hpp here, directly or through another header (that is a named #error).

#include "chip/rp_common/DebuggerPresent.hpp"

#include <uc_log/LogClock.hpp>
#include <uc_log/RttLog.hpp>

namespace uc_log {
static constexpr auto rttBufferSize = 16384;

// A record from an ISR is written with interrupts masked (IsrPolicy::MaskedRecord), so ISRs at
// different priority levels share the ISR buffer; Startup refuses that mix of levels otherwise.
template<>
struct ComBackend<uc_log::Tag::User>
  : public uc_log::RttLog<Kvasir::Chip::DebuggerPresent,
                          uc_log::Rings<rttBufferSize>,
                          uc_log::IsrPolicy::MaskedRecord> {};
}   // namespace uc_log

#include <chip/rp_common/PinConfig.hpp>

// Kvasir::Chip::part: from the chip package (chip_rp2350, KVASIR_RP2350_MPU=RP2350A, the default)

#include <kvasir/Log/SystickLogClock.hpp>

namespace HW {
static constexpr auto clockSpeedValue = 200'000'000;

using SystickClock = Kvasir::Log::SystickLogClock<clockSpeedValue>;
}   // namespace HW

namespace uc_log {
template<>
struct LogClock<uc_log::Tag::User> : public HW::SystickClock {};
}   // namespace uc_log
