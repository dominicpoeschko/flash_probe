#pragma once
#include "HWConfig.hpp"
///

#include <chip/rp_common/ClockOutput.hpp>
#include <kvasir/Runtime/Standard.hpp>
#include <kvasir/StartUp/RamVectorTable.hpp>
#include <kvasir/StartUp/StartUp.hpp>

using Clock = HW::SystickClock;
// the fault handler, the stack protector, a boot-loop guard and the boot report (kvasir/Runtime/Standard.hpp)
using Runtime = Kvasir::Runtime::Standard<Clock>;

// The clk_sys resus under test (main.cpp step 7): the chip layer's handler, which needs the
// vector table in RAM.
struct ResusConfig {
    static constexpr auto timeout     = 255;
    static constexpr auto isrPriority = 1;
};

using RamVectors = Kvasir::Startup::RamVectorTable<>;
using Resus      = Kvasir::Clocks::Resus<HW::ClockSettings, Clock, ResusConfig>;

using Startup = Kvasir::Startup::
  Startup<HW::ClockSettings, Clock, HW::ComBackend, Runtime, HW::PinConfig, RamVectors, Resus>;
