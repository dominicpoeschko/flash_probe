// flash_probe: what mode the RP2350's QMI runs the QSPI flash in, what the flash could do,
// and what each of the bootrom's XIP read modes and a hand-rolled EBh continuous quad mode
// deliver on this board. Everything is logged over RTT; nothing is changed permanently
// (a reset puts the bootrom's own configuration back).
//
// Order of the run, so a crash in the log tells which step did it:
//   1. registers as the bootrom + clock_config's flashInit() left them
//   2. flash identity in direct mode (JEDEC id, status 1..3, SFDP), which as a side effect
//      re-runs the BOOTRAM XIP setup function -> registers dumped again
//   3. throughput of the XIP path as it is (reference checksum taken here)
//   4. the bootrom's flash_select_xip_read_mode for 03h / 0Bh / BBh / EBh
//   5. EBh continuous read (what pico-sdk's boot2 does), quad address + data, no command byte
//   6. clkdiv / rxdelay margin sweep in that mode, from RAM with interrupts off
//   7. the clock block's monitors: the frequency counter over every source (after step 1),
//      and Clocks::Resus against the system PLL killed - two trials per boot, four boots,
//      phased through a watchdog scratch register
#include "ApplicationConfig.hpp"
#include "kvasir/Util/BusAddress.hpp"
//
#include <array>
#include <atomic>
#include <chip/rp_common/ClockOutput.hpp>
#include <chip/rp_common/Qmi.hpp>
#include <chip/rp_common/Xip.hpp>
#include <chrono>
#include <cmake_git_version/version.hpp>
#include <core/Barrier.hpp>
#include <cstddef>
#include <cstdint>
#include <kvasir/Register/Memory.hpp>
#include <kvasir/Register/Register.hpp>
#include <kvasir/StartUp/StartUp.hpp>
#include <peripherals/BOOTRAM.hpp>
#include <peripherals/POWMAN.hpp>
#include <peripherals/WATCHDOG.hpp>
#include <string_view>

namespace {
using Regs = Kvasir::Qmi::Regs;

constexpr std::uint32_t xipCached  = 0x1000'0000U;   // XIP_BASE
constexpr std::uint32_t xipNoCache = 0x1400'0000U;   // XIP_NOCACHE_NOALLOC_BASE
// BOOTRAM_BASE: the boot ROM's XIP setup function sits at its base (memory, read word by word)
constexpr std::uint32_t bootRam = Kvasir::Peripheral::BOOTRAM::Registers<>::baseAddr;

constexpr std::uint32_t benchOffset = 0x0010'0000U;   // 1 MiB in, well past the image
constexpr std::size_t   benchBytes  = 32U * 1024U;
constexpr std::size_t   benchWords  = benchBytes / 4U;

using Timing = Regs::M0_TIMING;
using Rfmt   = Regs::M0_RFMT;
using Rcmd   = Regs::M0_RCMD;

constexpr std::uint32_t bits(std::uint32_t v,
                             unsigned      hi,
                             unsigned      lo) {
    return (v >> lo) & ((1U << (hi - lo + 1U)) - 1U);
}

constexpr std::uint32_t widthBits(std::uint32_t w) {
    return w == 0 ? 1U : w == 1 ? 2U : w == 2 ? 4U : 0U;
}

std::string_view widthName(std::uint32_t w) {
    return w == 0 ? "1-bit" : w == 1 ? "2-bit" : w == 2 ? "4-bit" : "?";
}

// a register's whole word through its generated type (Register::readWhole / writeWhole, always inlined);
// inlined themselves too, since fcMeasureRaw runs from RAM (gcc keeps them out of line in flash otherwise)
template<typename Reg>
[[KVASIR_RAM_FUNC_INLINE_ATTRIBUTES]] inline std::uint32_t rd() {
    return Kvasir::Register::readWhole(Reg::FULLREGISTER);
}

template<typename Reg>
[[KVASIR_RAM_FUNC_INLINE_ATTRIBUTES]] inline void wr(std::uint32_t v) {
    Kvasir::Register::writeWhole(Reg::FULLREGISTER, v);
}

// a word of memory (boot RAM, flash through XIP): not a register
std::uint32_t memWord(std::uint32_t addr) { return Kvasir::Memory::load<std::uint32_t>(addr); }

// -------------------------------------------------------------------------------------------
// Register dump
// -------------------------------------------------------------------------------------------
void dumpQmi(std::string_view when) {
    auto const timing = rd<Timing>();
    auto const rfmt   = rd<Rfmt>();
    auto const rcmd   = rd<Rcmd>();
    auto const wfmt   = rd<Regs::M0_WFMT>();
    auto const wcmd   = rd<Regs::M0_WCMD>();

    auto const clkdiv = Kvasir::Register::extract(Timing::clkdiv, timing) == 0
                        ? 256U
                        : Kvasir::Register::extract(Timing::clkdiv, timing);
    UC_LOG_I(
      "[{}] M0_TIMING {:#010x}: clkdiv {} -> SCK {} kHz (clk_sys {} MHz), rxdelay {}, "
      "cooldown {}, pagebreak {}, select_setup {}, select_hold {}, max_select {}, "
      "min_deselect {}",
      when,
      timing,
      clkdiv,
      HW::clockSpeedValue / clkdiv / 1000U,
      HW::clockSpeedValue / 1'000'000U,
      Kvasir::Register::extract(Timing::rxdelay, timing),
      Kvasir::Register::extract(Timing::cooldown, timing),
      Kvasir::Register::extract(Timing::pagebreak, timing),
      Kvasir::Register::extract(Timing::select_setup, timing),
      Kvasir::Register::extract(Timing::select_hold, timing),
      Kvasir::Register::extract(Timing::max_select, timing),
      Kvasir::Register::extract(Timing::min_deselect, timing));

    auto const prefixLen = Kvasir::Register::extract(Rfmt::prefix_len, rfmt) ? 8U : 0U;
    auto const suffixLen = Kvasir::Register::extract(Rfmt::suffix_len, rfmt) == 2 ? 8U : 0U;
    auto const dummyLen  = Kvasir::Register::extract(Rfmt::dummy_len, rfmt) * 4U;
    auto const addrW     = Kvasir::Register::extract(Rfmt::addr_width, rfmt);
    auto const dataW     = Kvasir::Register::extract(Rfmt::data_width, rfmt);
    UC_LOG_I(
      "[{}] M0_RFMT {:#010x}: prefix {} {} bits, addr {}, suffix {} {} bits, dummy {} {} "
      "bits, data {}, dtr {}",
      when,
      rfmt,
      widthName(Kvasir::Register::extract(Rfmt::prefix_width, rfmt)),
      prefixLen,
      widthName(addrW),
      widthName(Kvasir::Register::extract(Rfmt::suffix_width, rfmt)),
      suffixLen,
      widthName(Kvasir::Register::extract(Rfmt::dummy_width, rfmt)),
      dummyLen,
      widthName(dataW),
      Kvasir::Register::extract(Rfmt::dtr, rfmt));
    UC_LOG_I("[{}] M0_RCMD {:#06x}: prefix (command) {:#04x}, suffix (mode bits) {:#04x}",
             when,
             rcmd & 0xFFFFU,
             Kvasir::Register::extract(Rcmd::prefix, rcmd),
             Kvasir::Register::extract(Rcmd::suffix, rcmd));
    UC_LOG_I("[{}] M0_WFMT {:#010x} M0_WCMD {:#06x} (write path, only the bootrom uses it)",
             when,
             wfmt,
             wcmd & 0xFFFFU);

    // SCK cycles a fresh random 32-bit read costs, and a sequential one (CS held, cooldown).
    auto const prefixClk
      = prefixLen / widthBits(Kvasir::Register::extract(Rfmt::prefix_width, rfmt));
    auto const addrClk = 24U / widthBits(addrW);
    auto const suffixClk
      = suffixLen == 0 ? 0U : 8U / widthBits(Kvasir::Register::extract(Rfmt::suffix_width, rfmt));
    auto const dummyClk
      = dummyLen == 0 ? 0U
                      : dummyLen / widthBits(Kvasir::Register::extract(Rfmt::dummy_width, rfmt));
    auto const dataClk = 32U / widthBits(dataW);
    UC_LOG_I(
      "[{}] -> a word costs {} SCK cycles random ({} cmd + {} addr + {} mode + {} dummy "
      "+ {} data), {} sequential",
      when,
      prefixClk + addrClk + suffixClk + dummyClk + dataClk,
      prefixClk,
      addrClk,
      suffixClk,
      dummyClk,
      dataClk,
      dataClk);
    UC_LOG_I(
      "[{}] XIP_CTRL {:#010x} (bit0 cache enable), BOOTRAM[0..3] {:#010x} {:#010x} "
      "{:#010x} {:#010x}",
      when,
      rd<Kvasir::Xip::Ctrl::CTRL>(),
      memWord(bootRam),
      memWord(bootRam + 4),
      memWord(bootRam + 8),
      memWord(bootRam + 12));
}

// -------------------------------------------------------------------------------------------
// Flash identity (direct mode)
// -------------------------------------------------------------------------------------------
void identifyFlash() {
    auto const id = Kvasir::Qmi::jedecId();
    UC_LOG_I("JEDEC id: manufacturer {:#04x} type {:#04x} capacity {:#04x} -> {} MiB",
             id.manufacturer,
             id.type,
             id.capacity,
             id.bytes() / (1024U * 1024U));

    auto const rd = [](std::uint8_t cmd) {
        std::byte tx[2]{std::byte{cmd}};   // not const: Qmi::direct reads it with XIP off (Qmi.hpp)
        std::byte rx[2]{};
        Kvasir::Qmi::direct(tx, rx);
        return static_cast<std::uint8_t>(rx[1]);
    };
    auto const sr1 = rd(0x05);
    auto const sr2 = rd(0x35);
    auto const sr3 = rd(0x15);
    UC_LOG_I(
      "status: SR1 {:#04x} SR2 {:#04x} SR3 {:#04x} -> QE (SR2 bit 1) {}, "
      "driver strength (SR3 bits 6:5) {}",
      sr1,
      sr2,
      sr3,
      std::string_view{(sr2 & 0x02U) != 0 ? "SET: quad allowed" : "CLEAR: quad NOT enabled"},
      bits(sr3, 6, 5));
    UC_LOG_I("unique id: {:#018x}", Kvasir::Qmi::uniqueId());

    // SFDP (5Ah, 24-bit address, one dummy byte): the header and the first parameter header.
    std::array<std::byte, 5 + 16> tx{std::byte{0x5A}};
    std::array<std::byte, 5 + 16> rx{};
    Kvasir::Qmi::direct(tx, rx);
    auto const b = [&](std::size_t i) { return static_cast<std::uint32_t>(rx[5 + i]); };
    if(b(0) != 'S' || b(1) != 'F' || b(2) != 'D' || b(3) != 'P') {
        UC_LOG_I("SFDP: no signature ({:#04x} {:#04x} {:#04x} {:#04x})", b(0), b(1), b(2), b(3));
        return;
    }
    auto const ptpLen = b(11);
    auto const ptp    = b(12) | (b(13) << 8) | (b(14) << 16);
    UC_LOG_I("SFDP {}.{}, {} parameter header(s); basic table rev {}.{}, {} dwords at {:#08x}",
             b(5),
             b(4),
             b(6) + 1,
             b(10),
             b(9),
             ptpLen,
             ptp);

    std::array<std::byte, 5 + 16 * 4> ttx{std::byte{0x5A},
                                          static_cast<std::byte>(ptp >> 16),
                                          static_cast<std::byte>(ptp >> 8),
                                          static_cast<std::byte>(ptp)};
    std::array<std::byte, 5 + 16 * 4> trx{};
    Kvasir::Qmi::direct(ttx, trx);
    auto const dw = [&](std::size_t n) {
        std::uint32_t v = 0;
        for(std::size_t i = 0; i < 4; ++i) {
            v |= static_cast<std::uint32_t>(trx[5 + (n - 1) * 4 + i]) << (8 * i);
        }
        return v;
    };
    auto const d1 = dw(1);
    UC_LOG_I(
      "SFDP dword1 {:#010x}: fast read 1-1-2 {}, 1-2-2 {}, 1-4-4 {}, 1-1-4 {}, DTR {}, "
      "address bytes code {}",
      d1,
      bits(d1, 16, 16),
      bits(d1, 20, 20),
      bits(d1, 21, 21),
      bits(d1, 22, 22),
      bits(d1, 19, 19),
      bits(d1, 18, 17));
    auto const d3 = dw(3);
    UC_LOG_I(
      "SFDP dword3 {:#010x}: 1-4-4 read opcode {:#04x} with {} mode + {} dummy clocks; "
      "1-1-4 opcode {:#04x} with {} mode + {} dummy clocks",
      d3,
      bits(d3, 15, 8),
      bits(d3, 7, 5),
      bits(d3, 4, 0),
      bits(d3, 31, 24),
      bits(d3, 23, 21),
      bits(d3, 20, 16));
    auto const d4 = dw(4);
    UC_LOG_I(
      "SFDP dword4 {:#010x}: 1-1-2 opcode {:#04x} ({} mode + {} dummy), 1-2-2 opcode "
      "{:#04x} ({} mode + {} dummy)",
      d4,
      bits(d4, 15, 8),
      bits(d4, 7, 5),
      bits(d4, 4, 0),
      bits(d4, 31, 24),
      bits(d4, 23, 21),
      bits(d4, 20, 16));
    if(ptpLen >= 16) {
        auto const d15 = dw(15);
        auto const d16 = dw(16);
        UC_LOG_I(
          "SFDP dword15 {:#010x}: quad enable requirement (QER) {}, 0-4-4 (continuous) "
          "supported {}, entry method {:#04x}, exit method {:#04x}",
          d15,
          bits(d15, 22, 20),
          bits(d15, 4, 4),
          bits(d15, 8, 4) >> 1,
          bits(d15, 3, 0));
        UC_LOG_I("SFDP dword16 {:#010x}", d16);
    }
}

// -------------------------------------------------------------------------------------------
// Throughput and integrity
// -------------------------------------------------------------------------------------------
// Words<T>: one load per word, element by element off a pointer made once (Register/Memory.hpp) - the timed loop is
// the volatile-pointer loop it was, one ldr per word. The address comes in as an integer: the call sites' constants
// then fold as the pointers' did (a Words argument is passed as a coerced word, and bench() grew by 16 B).
using XipWords = Kvasir::Memory::Words<std::uint32_t>;

[[gnu::noinline]] std::uint32_t sumWords(std::uintptr_t address,
                                         std::size_t    words,
                                         std::size_t    stride) {
    XipWords const p{address};
    std::uint32_t  acc = 0;
    for(std::size_t i = 0; i < words; ++i) { acc += p.load(i * stride); }
    return acc;
}

// The same loop, but in RAM: usable while the XIP path is in an unproven configuration.
[[KVASIR_RAM_FUNC_ATTRIBUTES]] std::uint32_t sumWordsRam(std::uintptr_t address,
                                                         std::size_t    words) {
    KVASIR_RAM_FUNC_MARK();
    XipWords const p{address};
    std::uint32_t  acc = 0;
    for(std::size_t i = 0; i < words; ++i) { acc += p.load(i); }
    return acc;
}

std::uint32_t referenceSum = 0;

std::uint32_t micros(Clock::time_point a,
                     Clock::time_point b) {
    return static_cast<std::uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(b - a).count());
}

void bench(std::string_view when) {
    std::uintptr_t const seq = xipNoCache + benchOffset;

    auto const t0    = Clock::now();
    auto const sum   = sumWords(seq, benchWords, 1);
    auto const t1    = Clock::now();
    auto const seqUs = micros(t0, t1);

    // 512 words 4 KiB apart: every one a fresh command sequence.
    constexpr std::size_t randWords = 512;
    auto const            t2        = Clock::now();
    (void)sumWords(seq, randWords, 1024);
    auto const t3     = Clock::now();
    auto const randUs = micros(t2, t3);

    // Through the cache: a second pass over 8 KiB after a first one that fills it.
    std::uintptr_t const cached = xipCached + benchOffset;
    (void)sumWords(cached, 2048, 1);
    Kvasir::Xip::resetCounters();
    auto const t4 = Clock::now();
    (void)sumWords(cached, 2048, 1);
    auto const t5       = Clock::now();
    auto const cacheUs  = micros(t4, t5);
    auto const counters = Kvasir::Xip::counters();

    if(referenceSum == 0) { referenceSum = sum; }
    UC_LOG_I(
      "[{}] bench: {} KiB sequential uncached in {} us = {} kB/s ({} ns/word); "
      "512 random words in {} us = {} ns each; 8 KiB cached pass {} us "
      "(cache hit {} permille); checksum {:#010x} {}",
      when,
      benchBytes / 1024U,
      seqUs,
      seqUs == 0 ? 0U : static_cast<std::uint32_t>(benchBytes * 1000ULL / seqUs),
      seqUs * 1000U / benchWords,
      randUs,
      randUs * 1000U / randWords,
      cacheUs,
      counters.hitPermille(),
      sum,
      std::string_view{sum == referenceSum ? "OK" : "MISMATCH"});
}

// -------------------------------------------------------------------------------------------
// Mode switches. All in RAM with interrupts off: while the read format changes, nothing may
// fetch from flash, and the Systick ISR lives there.
// -------------------------------------------------------------------------------------------
struct RomFlash {
    using Fn0                = void (*)();
    using Fn2                = void (*)(std::uint32_t,
                                        std::uint32_t);
    Fn0 connectInternalFlash = Kvasir::RomFunctions::getRomFunctionPointer<'I', 'F', Fn0>();
    Fn0 exitXip              = Kvasir::RomFunctions::getRomFunctionPointer<'E', 'X', Fn0>();
    Fn0 flushCache           = Kvasir::RomFunctions::getRomFunctionPointer<'F', 'C', Fn0>();
    Fn2 selectXipReadMode    = Kvasir::RomFunctions::getRomFunctionPointer<'X', 'M', Fn2>();
};

// The bootrom's flash_select_xip_read_mode: 0 = 03h serial, 1 = 0Bh serial, 2 = BBh dual,
// 3 = EBh quad. It leaves the flash in plain SPI (exit sequence first) and programs the QMI.
[[KVASIR_RAM_FUNC_ATTRIBUTES]] void romSelectMode(RomFlash const& rom,
                                                  std::uint32_t   mode,
                                                  std::uint32_t   clkdiv) {
    KVASIR_RAM_FUNC_MARK();
    rom.connectInternalFlash();
    rom.exitXip();
    rom.selectXipReadMode(mode, clkdiv);
    rom.flushCache();
}

// What pico-sdk's boot2 (boot2_w25q080) does on the RP2350: EBh, 1-4-4, 8 mode bits 0xA0
// (M5:4 = 1,0 -> continuous read), 4 dummy clocks; the first fetch carries the command,
// after it the flash stays in continuous mode and the command byte is dropped.
[[KVASIR_RAM_FUNC_ATTRIBUTES]] void enterQuadContinuous(RomFlash const& rom) {
    KVASIR_RAM_FUNC_MARK();
    using Kvasir::Register::readWhole;
    using Kvasir::Register::writeWhole;
    auto const saved = readWhole(Timing::FULLREGISTER);
    rom.connectInternalFlash();
    rom.exitXip();   // resets M0_TIMING to the ROM's safe clkdiv 12
    writeWhole(Timing::FULLREGISTER, saved);
    // every field of both registers named: one store each
    apply(write(Rfmt::PREFIX_WIDTHValC::s),
          write(Rfmt::ADDR_WIDTHValC::q),
          write(Rfmt::SUFFIX_WIDTHValC::q),
          write(Rfmt::DUMMY_WIDTHValC::q),
          write(Rfmt::DATA_WIDTHValC::q),
          write(Rfmt::PREFIX_LENValC::_8),
          write(Rfmt::SUFFIX_LENValC::_8),
          write(Rfmt::DUMMY_LENValC::_16),   // 4 quad clocks
          clear(Rfmt::dtr));
    apply(write(Rcmd::prefix, Kvasir::Register::value<std::uint32_t, 0xEBU>()),
          write(Rcmd::suffix, Kvasir::Register::value<std::uint32_t, 0xA0U>()));
    (void)Kvasir::Memory::load<std::uint32_t>(xipNoCache);   // the one with EBh: memory
    apply(write(Rfmt::PREFIX_LENValC::none));                // and no more
    rom.flushCache();
}

// Set clkdiv/rxdelay, read the bench region from RAM, put the old timing back. Returns the
// checksum; a mismatch means the flash cannot be read at that setting.
[[KVASIR_RAM_FUNC_ATTRIBUTES]] std::uint32_t tryTiming(RomFlash const& rom,
                                                       std::uint32_t   clkdiv,
                                                       std::uint32_t   rxdelay) {
    KVASIR_RAM_FUNC_MARK();
    using namespace Kvasir::Register;
    auto const saved = readWhole(Timing::FULLREGISTER);   // the whole word, put back below
    apply(write(Timing::clkdiv, clkdiv), write(Timing::rxdelay, rxdelay));
    rom.flushCache();
    auto const sum = sumWordsRam(xipNoCache + benchOffset, benchWords);
    writeWhole(Timing::FULLREGISTER, saved);
    rom.flushCache();
    return sum;
}

// -------------------------------------------------------------------------------------------
// The clock block's two monitors: the frequency counter and the clk_sys resus
// -------------------------------------------------------------------------------------------
using Clk = Kvasir::Peripheral::CLOCKS::Registers<>;

using FcRef       = Clk::FC0_REF_KHZ;
using FcMin       = Clk::FC0_MIN_KHZ;
using FcMax       = Clk::FC0_MAX_KHZ;
using FcDelay     = Clk::FC0_DELAY;
using FcInterval  = Clk::FC0_INTERVAL;
using FcSrc       = Clk::FC0_SRC;
using FcStatus    = Clk::FC0_STATUS;
using FcResultReg = Clk::FC0_RESULT;
// A watchdog scratch register survives a reset: which phase of the experiment this boot runs.
using ScratchPhase = Kvasir::Peripheral::WATCHDOG::Registers<>::SCRATCH0;
using ChipReset    = Kvasir::Peripheral::POWMAN::Registers<>::CHIP_RESET;

constexpr std::array<std::string_view, 17> fcSources{"null",
                                                     "pll_sys",
                                                     "pll_usb",
                                                     "rosc",
                                                     "rosc_ph",
                                                     "xosc",
                                                     "gpin0",
                                                     "gpin1",
                                                     "clk_ref",
                                                     "clk_sys",
                                                     "clk_peri",
                                                     "clk_usb",
                                                     "clk_adc",
                                                     "clk_hstx",
                                                     "lposc",
                                                     "otp_clk2fc",
                                                     "pll_usb_dft"};

struct FcResult {
    std::uint32_t khz;      // integer kHz
    std::uint32_t frac32;   // 1/32 kHz
    std::uint32_t status;
    std::uint32_t micros;   // SysTick time the call took
};

// One measurement, blocking: the counter counts edges of `src` for 2^interval reference
// microseconds (clk_ref = the crystal here). min/max only feed the PASS/FAIL flags.
// Usable from RAM (register pokes only), so the resus handler can call it.
[[KVASIR_RAM_FUNC_ATTRIBUTES]] FcResult fcMeasureRaw(std::uint32_t src,
                                                     std::uint32_t interval,
                                                     std::uint32_t minKhz,
                                                     std::uint32_t maxKhz) {
    KVASIR_RAM_FUNC_MARK();
    while(get<0>(apply(read(FcStatus::running))) != 0) {}   // running (it runs even for src null)
    wr<FcRef>(HW::crystalSpeed / 1000U);
    wr<FcMin>(minKhz);
    wr<FcMax>(maxKhz);
    wr<FcDelay>(1);
    wr<FcInterval>(interval);
    wr<FcSrc>(src);                                                          // starts it
    while(get<0>(apply(read(FcStatus::done))) == 0) {}                       // done
    auto const r = apply(read(FcResultReg::khz), read(FcResultReg::frac));   // one load
    return {get<0>(r), get<1>(r), rd<FcStatus>(), 0};
}

FcResult fcMeasure(std::uint32_t src,
                   std::uint32_t interval = 8,
                   std::uint32_t minKhz   = 0,
                   std::uint32_t maxKhz   = 0x1FF'FFFFU) {
    auto const t0 = Clock::now();
    auto       r  = fcMeasureRaw(src, interval, minKhz, maxKhz);
    r.micros      = static_cast<std::uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0).count());
    return r;
}

std::string_view fcFlags(std::uint32_t st) {
    if(st & FcStatus::died.mask) { return "DIED"; }
    if(st & FcStatus::fail.mask) {
        return (st & FcStatus::fast.mask) ? "FAIL fast"
             : (st & FcStatus::slow.mask) ? "FAIL slow"
                                          : "FAIL";
    }
    if(st & FcStatus::pass.mask) { return "pass"; }
    return "done";
}

void clocksProbe() {
    UC_LOG_I("--- frequency counter FC0, reference clk_ref = xosc {} kHz, interval 2^8 us ---",
             HW::crystalSpeed / 1000U);
    for(std::uint32_t src = 1; src < fcSources.size(); ++src) {
        auto const r = fcMeasure(src);
        UC_LOG_I("fc0 {:>12} = {:>7}.{:02} kHz  {:<9} status {:#010x}  {} us",
                 fcSources[src],
                 r.khz,
                 (r.frac32 * 100U) / 32U,
                 fcFlags(r.status),
                 r.status,
                 r.micros);
    }
    for(std::uint32_t interval : {6U, 8U, 10U, 12U, 15U}) {
        auto const r = fcMeasure(9, interval);   // clk_sys
        UC_LOG_I("fc0 clk_sys interval 2^{} us: {}.{:02} kHz in {} us",
                 interval,
                 r.khz,
                 (r.frac32 * 100U) / 32U,
                 r.micros);
    }
    {
        auto const ok  = fcMeasure(9,
                                   8,
                                   HW::clockSpeedValue / 1000U - 1000U,
                                   HW::clockSpeedValue / 1000U + 1000U);
        auto const bad = fcMeasure(9, 8, 100'000U, 150'000U);
        UC_LOG_I(
          "fc0 pass/fail: clk_sys within +-1 MHz -> {} ({:#010x}); against 100..150 MHz -> {} "
          "({:#010x})",
          fcFlags(ok.status),
          ok.status,
          fcFlags(bad.status),
          bad.status);
    }
}

// The resus trials: the chip layer's Clocks::Resus (ApplicationConfig.hpp, with the SDK's
// RamVectorTable) against the system PLL powered down from software. The history of how
// that handler was arrived at is in README.md.
void killPll() {
    using PLL = Kvasir::Peripheral::PLL::Registers<0>;
    apply(set(PLL::PWR::pd), set(PLL::PWR::vcopd), set(PLL::PWR::postdivpd), set(PLL::PWR::dsmpd));
}

void resusTrial(std::string_view what) {
    auto const before = Resus::report().events;
    UC_LOG_I("resus trial: {} (if the log ends here, the handler died)", what);
    auto const t0 = Clock::now();
    killPll();
    std::uint32_t spins = 0;
    while(Resus::report().events == before && spins < 4'000'000U) { ++spins; }
    auto const took  = Clock::now() - t0;
    auto const r     = Resus::report();
    auto const after = fcMeasure(9);
    auto const delta = r.events - before;
    UC_LOG_I("resus trial: {} -> events {} (total {}, before {}) after {} spins, {} of SysTick",
             what,
             delta,
             r.events,
             before,
             spins,
             std::chrono::duration_cast<std::chrono::microseconds>(took));
    UC_LOG_I(
      "resus trial: handler found clk_sys {} kHz, {} kHz after its repair, repaired={}, stage {}",
      r.khzBefore,
      r.khzAfter,
      r.repaired,
      r.stage);
    UC_LOG_I("resus trial: now clk_sys {} kHz, M0_TIMING {:#010x}, resussed={}",
             after.khz,
             rd<Timing>(),
             Resus::resuscitated());
}

void stackCheck(std::string_view step) {
    auto const& s  = Runtime::StackProtector::sentinel;
    bool        ok = true;
    for(auto const v : s) { ok = ok && v == Runtime::StackProtector::sentinelVal; }
    UC_LOG_I("stack sentinel after {}: {} ({:#010x} {:#010x} {:#010x} {:#010x} ...)",
             step,
             std::string_view{ok ? "intact" : "OVERWRITTEN"},
             s[0],
             s[1],
             s[2],
             s[3]);
    if(!ok) { Runtime::StackProtector::runtimeInit(); }
}

template<typename F>
void withXipQuiet(F&& f) {
    Kvasir::Core::IrqGuard const guard{};
    Kvasir::Core::dsb();
    Kvasir::Core::isb();
    f();
    Kvasir::Core::dsb();
    Kvasir::Core::isb();
}
}   // namespace

int main() {
    UC_LOG_I("flash_probe {} on the Feather RP2350, clk_sys {} MHz",
             CMakeGitVersion::fullVersion,
             HW::clockSpeedValue / 1'000'000U);
    UC_LOG_I("reset cause: {} (CHIP_RESET {:#010x})", Kvasir::PM::resetCause(), rd<ChipReset>());

    // Two resus trials per boot: the phase lives in a watchdog scratch register, so a trial
    // that kills the chip is still visible as the boot that follows it.
    auto const phase = rd<ScratchPhase>();
    UC_LOG_I("experiment phase {}, vector table in RAM: {}", phase, RamVectors::active());
    wr<ScratchPhase>(phase + 1U);
    if(phase >= 1) {
        if(phase <= 3) {
            UC_LOG_I("--- phase {}: Clocks::Resus against the system PLL powered down ---", phase);
            resusTrial("system PLL powered down");
            resusTrial("system PLL powered down again");
            bench("after the trials");
            stackCheck("trials");
            UC_LOG_I("done (phase {})", phase);
        } else {
            UC_LOG_I("experiment complete; next reset starts at phase 0");
            wr<ScratchPhase>(0);
        }
        while(true) {
            Runtime::StackProtector::turn();
            Runtime::Guard::turn();   // the boot guard: a run this long is healthy
            Startup::runChipEntries<
              Kvasir::Hook::MainLoop>();   // RP: the degraded boot's switch-up
            Resus::turn();                 // a failed repair of the clock is retried
            asm volatile("wfi" ::: "memory");
        }
    }

    // 1. as booted
    dumpQmi("boot");
    stackCheck("boot");

    // 1b. what the frequency counter says the clock tree does
    clocksProbe();

    // 2. identity; direct mode re-runs the BOOTRAM XIP setup function afterwards
    identifyFlash();
    dumpQmi("after direct mode (BOOTRAM setup function re-run)");
    stackCheck("direct mode");

    // 3. the XIP path as it is
    bench("as booted");

    RomFlash const rom{};
    UC_LOG_I(
      "rom: connect_internal_flash {:#010x} flash_exit_xip {:#010x} flash_flush_cache "
      "{:#010x} flash_select_xip_read_mode {:#010x}",
      Kvasir::busAddress(rom.connectInternalFlash),
      Kvasir::busAddress(rom.exitXip),
      Kvasir::busAddress(rom.flushCache),
      Kvasir::busAddress(rom.selectXipReadMode));

    // 4. the bootrom's menu, at the divider flashInit chose
    auto const                                       clkdiv = get<0>(apply(read(Timing::clkdiv)));
    static constexpr std::array<std::string_view, 4> romModes{"rom 03h serial",
                                                              "rom 0Bh serial",
                                                              "rom BBh dual",
                                                              "rom EBh quad"};
    // 03h is rated 50 MHz on the W25Q64JV (the fast-read commands 133 MHz): its own divider.
    constexpr std::uint32_t clkdiv03h = (HW::clockSpeedValue + 50'000'000 - 1) / 50'000'000;
    for(std::uint32_t mode = 0; mode < romModes.size(); ++mode) {
        auto const div = mode == 0 ? (clkdiv03h > clkdiv ? clkdiv03h : clkdiv) : clkdiv;
        UC_LOG_I("--- flash_select_xip_read_mode({}, clkdiv {}) ---", mode, div);
        withXipQuiet([&] { romSelectMode(rom, mode, div); });
        dumpQmi(romModes[mode]);
        bench(romModes[mode]);
        stackCheck(romModes[mode]);
    }

    // 5. continuous quad by hand
    UC_LOG_I("--- EBh continuous quad (boot2 style), clkdiv {} ---", clkdiv);
    withXipQuiet([&] { enterQuadContinuous(rom); });
    dumpQmi("EBh continuous");
    bench("EBh continuous");
    stackCheck("EBh continuous");

    // 5b. what a later direct-mode access (any flash write, Qmi::status()) does to that:
    //     Flash::XipDisabler::enable() re-runs the BOOTRAM setup function.
    UC_LOG_I("--- direct mode from continuous mode: status {:#04x} ---", Kvasir::Qmi::status());
    dumpQmi("after direct mode again");
    bench("after direct mode again");
    stackCheck("direct mode again");
    withXipQuiet([&] { enterQuadContinuous(rom); });

    // 6. margin: which clkdiv / rxdelay pairs still read correctly in that mode
    for(std::uint32_t div = 4; div >= 1; --div) {
        for(std::uint32_t rx = 0; rx <= 5; ++rx) {
            std::uint32_t sum = 0;
            withXipQuiet([&] { sum = tryTiming(rom, div, rx); });
            UC_LOG_I("margin: clkdiv {} (SCK {} kHz) rxdelay {} -> {:#010x} {}",
                     div,
                     HW::clockSpeedValue / div / 1000U,
                     rx,
                     sum,
                     std::string_view{sum == referenceSum ? "OK" : "BAD"});
        }
    }
    stackCheck("margin sweep");
    dumpQmi("end");

    // 7. resus: clk_sys forced to clk_ref, the handler brings the PLL back
    UC_LOG_I("--- resus: Clocks::Resus against the system PLL powered down ---");
    HW::ClockSettings::
      peripheryClockInit();   // the project's timing back (the sweep left the ROM's)
    dumpQmi("before the resus trials");
    resusTrial("system PLL powered down");
    resusTrial("system PLL powered down again");
    bench("after resus");
    stackCheck("resus");
    UC_LOG_I("done (phase 0)");

    // A loop of only turn() has no side effect, so clang may fold it into the assert
    // (forward progress rule; the sentinel is not volatile). The wfi is the side effect.
    while(true) {
        Runtime::StackProtector::turn();
        Runtime::Guard::turn();   // the boot guard: a run this long is healthy
        Startup::runChipEntries<Kvasir::Hook::MainLoop>();   // RP: the degraded boot's switch-up
        Resus::turn();   // a failed repair of the clock is retried
        asm volatile("wfi" ::: "memory");
    }
}

template struct Kvasir::Startup::Start<Startup>;
