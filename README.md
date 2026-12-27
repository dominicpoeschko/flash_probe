# flash_probe

What the RP2350's QMI runs the QSPI flash in, what the flash could do, and what each
of the bootrom's XIP read modes delivers. One firmware, one run, everything over RTT.
Made for the Adafruit Feather RP2350 bench (`just probe=<J-Link> flash release_log`),
works on any RP2350 board built with the tree's chip_rp2350.

    just build release_log
    just flash release_log
    just log release_log          # or run uc_log_printer yourself, see i2c_testing/devcycle.sh

The run takes 110 ms; the printer buffers its .rttlog and flushes on SIGINT. The resus
trials at the end are phased: every reset runs the next one (phase in WATCHDOG.SCRATCH0),
four boots of two trials each, `just reset` four times walks through all of them.

## What every project gets now (chip_rp2350, 2026-09-14)

`clock_config.hpp` and the boot-ROM/XIP headers (today `XipControl.hpp`) in the shared chip layer:

- `flashInit()` (before the PLL, from flash, on ROSC) only writes the divider (4), the
  one M0_TIMING field the QMI allows on the fly.
- `peripheryClockInit()` (after `.data` is in RAM, interrupts still off) runs
  `XipReadMode::apply()` from RAM: the final timing from `detail::flashTiming<clk_sys,
  MaxFlashFreq = 100 MHz>()` (clkdiv = ceil(clk_sys / 100 MHz), min 2; rxdelay =
  round(7.5 ns * 2 * clk_sys); min_deselect 2; cooldown 1) and, if the bootrom left the
  QMI in EBh quad, the switch to continuous read (mode bits 0xA0, no command byte).
- `Flash::XipDisabler::enable()` re-applies both after every direct-mode access.
- A project wanting another ceiling passes `MaxFlashFreq` to both `coreClockInit` and
  `peripheryClockInit`.

Why the split: with clkdiv 2 the next bit arrives half an SCK period after the sample
edge. At 200 MHz that is 2.5 ns and the flash's ~9 ns output delay keeps the old bit
there, so rxdelay 3 is right; on the ring oscillator the same rxdelay 3 samples the new
bit and the boot HardFaults before main (measured). The divider is the only field that
is safe to change while executing from flash, so the rest waits for RAM.

## Results, Feather RP2350 (W25Q64JV, JEDEC ef 40 17, 8 MiB, QE factory-set, 133 MHz rated)

As booted, after the change:

| clk_sys | SCK     | M0_TIMING    | mode                       | sequential | random word |
|---------|---------|--------------|----------------------------|------------|-------------|
| 150 MHz | 75 MHz  | `0x40002202` | EBh continuous, rxdelay 2  | 22.9 MB/s  | 394 ns      |
| 200 MHz | 100 MHz | `0x40002302` | EBh continuous, rxdelay 3  | 30.7 MB/s  | 271 ns      |

Before the change (150 MHz, bootrom's EBh with command byte, `0x40000202`): 22.9 MB/s,
500 ns. Five resets at 200 MHz: five clean boots, every checksum OK.

The bootrom's modes at 200 MHz clk_sys (03h at its 50 MHz limit, the rest at 100 MHz):

| mode                          | SCK/word random | sequential | random    |
|-------------------------------|-----------------|------------|-----------|
| rom 03h serial, 50 MHz        | 64              | 5.8 MB/s   | 1380 ns   |
| rom 0Bh serial                | 72              | 10.7 MB/s  | 818 ns    |
| rom BBh dual                  | 40              | 18.9 MB/s  | 496 ns    |
| rom EBh quad                  | 28              | 30.5 MB/s  | 375 ns    |
| EBh continuous                | 20              | 30.6 MB/s  | 294 ns    |

Margin sweep, EBh continuous, checksum of 32 KiB read from RAM:

| clk_sys / SCK      | rxdelay 0 | 1   | 2   | 3   | 4   | 5   |
|--------------------|-----------|-----|-----|-----|-----|-----|
| 150 / 75 MHz       | BAD       | OK  | OK  | OK  | -   | -   |
| 200 / 100 MHz      | BAD       | BAD | OK  | OK  | OK  | BAD |
| 200 / 66 MHz       | BAD       | OK  | OK  | OK  | OK  | OK  |
| 200 / 200 MHz      | BAD       | BAD | BAD | OK  | BAD | BAD |

(150 MHz SCK at clk_sys 150 read OK at rxdelay 2 only; 200 MHz SCK at rxdelay 3 only.
Both are above the flash's 133 MHz rating and have no margin: not used.)

## Projects (2026-09-14)

rp2350_template and i2c_testing moved from 150 to 200 MHz clk_sys (100 MHz flash);
defender_display was already at 200 MHz, wiznet_playground runs 250 MHz (divider 3, 83 MHz,
rxdelay 4, not measured on hardware yet). i2c_testing ran its bench 40 s at 200 MHz on the
Feather, defender_display 42 s with its self-tests passing on the board behind the EDU probe.

## Can the image definition or OTP make the bootrom do this? No.

Checked against the pico-sdk headers and the RP2350 bootrom source
(github.com/raspberrypi/pico-bootrom-rp2350, `varm_flash_boot.c`, `varm_generic_flash.c`,
`varm_launch_image.c`, `varm_misc.S`):

- The picobin block items are IMAGE_TYPE, VECTOR_TABLE, ENTRY_POINT, ROLLING_WINDOW_DELTA,
  LOAD_MAP, HASH_DEF, VERSION, SIGNATURE, PARTITION_TABLE, HASH_VALUE, SALT, NEXT_BLOCK_OFFSET.
  None describes the flash, a read mode, or a divider.
- OTP has FLASH_DEVINFO (chip-select sizes, CS1 GPIO, D8h erase support), BOOT_FLAGS0
  FLASH_IO_VOLTAGE_1V8, DISABLE_FLASH_BOOT and FLASH_PARTITION_SLOT_SIZE. Nothing about mode
  or speed.
- Flash boot searches for a valid block loop starting at mode 3 (EBh quad) and clkdiv 3,
  stepping down through BBh, 0Bh, 03h, then doubling the divider up to 24. Whatever
  combination first yields a valid image is what the image is launched in. That is why the
  QMI is in EBh quad at boot on this board: the bootrom tried it and it read correctly.
- The bootrom's mode table has mode bits 0x00 in every entry ("no continuous read"), its
  timing is fixed (rxdelay 2, min_deselect 7, pagebreak 1024), and the divider it picks
  is relative to the ring oscillator it boots on, so it cannot know the final clk_sys.
- At launch it copies a 12-byte default XIP setup function into BOOTRAM followed by the
  (mode, clkdiv) it found; the comment says user code "may overwrite [it] to install a
  better XIP setup function". That slot is the one hook: pico-sdk's boot2 lives there.
  `Flash::XipDisabler::enable()` calls that slot and then re-applies our mode, which is
  equivalent without having to write a position-independent 64-word function.

## The bootrom

`flash_select_xip_read_mode` (ROM table `XM`, at 0x4f5 in this ROM) takes
(mode, clkdiv), modes 0 = 03h, 1 = 0Bh, 2 = BBh dual, 3 = EBh quad. It needs
`connect_internal_flash` + `flash_exit_xip` first and `flash_flush_cache` after, all
from RAM with interrupts off. It sets the whole M0_TIMING (its own pagebreak and
min_deselect), never the continuous-read mode bits. The BOOTRAM XIP setup function at
0x400E0000 (what `Flash::XipDisabler::enable()` calls) restores exactly mode 3, so a
hand-rolled continuous mode is undone by the next direct-mode access.

## The clock block's monitors (2026-09-14)

The RP2350 (and the RP2040) has two of them in CLOCKS: a frequency counter and the
clk_sys resuscitation. Both measured on the Feather with this firmware (steps 1b and 7).

### Frequency counter FC0

Registers FC0_REF_KHZ (the reference, clk_ref, in kHz), FC0_INTERVAL (counts for
0.98 us * 2^n), FC0_DELAY (settling, clk_ref periods), FC0_MIN_KHZ / FC0_MAX_KHZ (only
feed the PASS / FAIL flags), FC0_SRC (writing it starts the count), FC0_STATUS (RUNNING,
DONE, PASS, FAIL, SLOW, FAST, DIED), FC0_RESULT (kHz in bits 29:5, 1/32 kHz in 4:0). It
runs even with source null, so wait for RUNNING to clear before starting one. Register
pokes only: it works from RAM with interrupts off, and inside the resus handler at 12 MHz.

| source        | kHz       | status        | time  |
|---------------|-----------|---------------|-------|
| pll_sys       | 200000.00 | pass          | 252 us |
| pll_usb       |  48000.00 | pass          | 251 us |
| rosc          |  11092.00 | pass          |        |
| rosc_ph       |  11092.00 | pass          |        |
| xosc          |  12000.00 | pass          |        |
| gpin0, gpin1  |      0.00 | pass (no DIED)|        |
| clk_ref       |  12004.00 | pass          |        |
| clk_sys       | 200000.00 | pass          |        |
| clk_peri      | 200000.00 | pass          |        |
| clk_usb       |  48000.00 | pass          |        |
| clk_adc       |  48000.00 | pass          |        |
| clk_hstx      |      0.00 | pass          |        |
| lposc         |     32.00 | pass          | 296 us |
| otp_clk2fc    |      0.00 | pass          |        |
| pll_usb_dft   |      0.00 | pass          |        |

Interval against cost and resolution, on clk_sys: 2^6 -> 63 us (200000.00), 2^8 -> 251 us,
2^10 -> 1.0 ms, 2^12 -> 4.0 ms, 2^15 -> 32 ms (200000.06). The pass/fail window works:
199..201 MHz -> PASS, 100..150 MHz -> FAIL + FAST. A stopped source reads 0 with PASS,
not DIED (DIED is for a clock that stops during the count).

What it cannot see: the reference is clk_ref, i.e. the crystal, so a wrong crystal shows
as every ratio being right. What it can see: the PLL ratios, the ring oscillator (11.09 MHz
on this chip, which is what the pre-PLL flash divider has to survive), the LPOSC (32.00 kHz
here, the AON timer's tick in the low-power states), the GPIN inputs, and whether clk_sys
is really at clockSpeedValue - which the resus handler below needs to know.

### clk_sys resus

CLK_SYS_RESUS_CTRL: TIMEOUT (clk_ref cycles without clk_sys, 255 = 21 us at 12 MHz),
ENABLE, FRCE, CLEAR; CLK_SYS_RESUS_STATUS.RESUSSED; interrupt `clocks` (IRQ 30), the only
bit in CLOCKS INTR. When clk_sys stops (the PLL powered down, a source switched off) the
block forces the clk_sys mux to clk_ref, sets RESUSSED and raises the interrupt. The forcing
stays until CLEAR is pulsed; CLEAR re-arms the detector.

Measured, with the system PLL powered down from software (what a brown-out on its supply
would do), one trial variant per boot:

| vector table | handler                                                     | result                                   |
|--------------|-------------------------------------------------------------|------------------------------------------|
| RAM          | RAM; clk_ref-safe QMI timing first, clk_sys explicitly on clk_ref, CLEAR, coreClockInit, verify (mux on aux, FC0 within 1 %), peripheryClockInit | 14 of 14 recovered: clk_sys 200000 kHz after, bench and stack intact |
| RAM          | as above but straight into flash code at the 200 MHz timing (what `Clocks::Resus<..., &coreClockInit>` does today) | dead at the first flash fetch (stage 4)  |
| flash        | the safe RAM handler                                        | dead at the vector fetch (stage 0)       |
| RAM          | safe handler, but CLEAR after the PLL rebuild (the order `Clocks::Resus` uses) | 1 of 2 died after the handler had completed - one sample, not understood |

The handler sees clk_sys at 12008 kHz (clk_ref) and the QMI still at the project's
`0x40002302`. At 12 MHz that timing samples 125 ns after the edge, past the 92 ns the bit
is there (see the rxdelay rule above), so every flash fetch is garbage until the handler
writes clkdiv 2 / rxdelay 1. Recovery, PLL kill to the log line, is about a millisecond,
half of it the two frequency measurements.

Three more things the trials showed:

- **A resus survives a core reset.** SYSRESETREQ does not reset the clocks block. The next
  boot runs with clk_sys forced to clk_ref, coreClockInit's PLL switch has no effect, and
  the fast flash timing peripheryClockInit applies kills the boot before main - on every
  reset, until CLEAR is written from the debugger or a power cycle. The probe's
  `ClockSettings::coreClockInit()` now releases a pending resus first; the chip layer
  should.
- **FRCE is a level, not a pulse.** Set-and-clear does nothing; held for 100 us it
  triggers the resus, but CLEAR does not end a forced resus, clk_sys stays on clk_ref, and
  the return into flash code at the fast timing locks the chip up. Useless for a self-test.
- **Pinning the vector table in the XIP cache does not help.** A pinned line is
  cache-as-SRAM: it is not filled from flash, the first interrupt jumped into garbage.
  The vector table has to be in RAM (VTOR).

## Implemented (2026-09-14, same day)

The plan below was carried out; what it turned into:

- **Kvasir_SDK `kvasir/StartUp/RamVectorTable.hpp`**: `Startup::RamVectorTable<>`, a
  Startup-list peripheral that copies the table VTOR points at into a 512-byte aligned RAM
  array in `preEnableRuntimeInit()` and points VTOR at it. Provides `RamVectorTableTag`.
- **chip_rp2350 `clock_config.hpp`**: `coreClockInit()` releases a pending resus after it
  has put clk_sys on clk_ref (the debugger-reset trap above). `XipControl.hpp`:
  `XipReadMode::TimingAtClkRef` (clkdiv 4, rxdelay 2, the boot's own pre-PLL timing) and
  `currentTiming()`.
- **chip_rp2350 `ClockOutput.hpp`**: `Clocks::FrequencyCounter<ClkRefHz>` (`measure`,
  `check`, RAM-safe `measureRaw`) and the reworked `Clocks::Resus<ClockSettings, Config>`:
  RAM handler, claims the RAM vector table, takes clk_sys / clk_ref from the ClockSettings'
  `Provides`, `report()` with events / failed / kHz before and after / stage, optional
  `Config::onResus(bool repaired)`.
- **test_examples**: 43_clock_resus rewritten on the new API and run on the Feather at
  150 MHz (3 of 3 events repaired, 150000 kHz after); new 44_frequency_counter (the sweep,
  the interval cost, the pass window). Both build warning-free for the Feather and the Pico.
- **i2c_testing**: `RamVectors` and `Resus` in the Startup list, a boot line with clk_sys /
  clk_peri / rosc from the counter, a warning line in the status block once an event
  happened. Bench: the PLL powered down three times from the debugger (`w4 0x40050004
  0x2D`) with the bus running - 3 events, 0 failed repairs, the bus carried on.
- **flash_probe**: step 7 now drives the chip layer's Resus, two trials per boot for four
  boots: 10 of 10 events repaired at 200 MHz, bench and stack intact after each.

Two more things the implementation found, both now in the handler:

- **A timing right only at 12 MHz is not enough.** The first version wrote clkdiv 2 /
  rxdelay 1 (fine at clk_ref) and the handler's flash code ran through the PLL switch on
  it. The trials passed once, then the chip jumped to 0x040110D2: a literal pool word read
  from the XIP cache a nibble shifted (0x1000213D in flash). The handler now writes the
  boot's pre-PLL timing, clkdiv 4 / rxdelay 2, which the margin sweep shows reads clean at
  200 MHz at every rxdelay 0..5 and which every boot already runs through the switch.
- **The cache has to be dropped.** With that timing the poisoned literal turned up on the
  first trial instead: the fetch in flight when the PLL collapsed completes with shifted
  data, and that line is served from the cache after the repair. The handler now calls the
  bootrom's flash_flush_cache right after the safe timing, before anything runs from
  flash again. 10 of 10 since, with the same code path that failed 1 of 1 without it.

## The plan (as written before the implementation)

What the two are worth to us: the resus turns a dead system PLL (supply glitch, a stray
write to PLL_SYS, a source switched off by mistake) into a millisecond of 12 MHz and a
log line instead of a hang - but only with the three fixes below; as it stands
`Clocks::Resus` and example 43 lock the chip up at 200 MHz and were never run on hardware.
The frequency counter is cheap, exact and already needed by the resus repair; on its own
it gives every project a one-line boot self-check and a real 44th example. The watchdog
stays the backstop: an XOSC failure takes clk_ref with it, and neither monitor can act
without clk_ref.

1. **Chip layer: release a pending resus at boot** (`clock_config.hpp` coreClockInit,
   before the PLL work; RP2040 has the same registers). Read RESUSSED; if set, put
   CLK_SYS on clk_ref and pulse CLEAR. Small, independent, do first - it is what makes a
   board with the resus enabled survive a debugger reset after an event.
2. **Chip layer: the clk_ref-safe flash timing** as a constant next to
   `detail::flashTiming`: clkdiv 2, rxdelay 1, min_deselect 2, cooldown 1 (window at 12 MHz
   is rxdelay 0..2). `XipReadMode::apply()` already takes a timing; nothing else changes.
3. **`Clocks::Resus` rework** (`ClockOutput.hpp`), template on the project's ClockSettings
   instead of a bare callback:
   - `onIsr` in RAM (`KVASIR_RAM_FUNC_ATTRIBUTES`), in this order: safe timing, CLK_SYS
     src = clk_ref and wait for CLK_SYS_SELECTED, CLEAR, `ClockSettings::coreClockInit()`
     (flash, now readable), verify with the frequency counter (clk_sys within 1 % of
     clockSpeedValue and the mux on aux), then `ClockSettings::peripheryClockInit()` for the
     fast timing; on a failed verify stay on the slow timing and report it.
   - An event counter and the measured before/after frequencies for the log; an optional
     user callback after the repair (not inside the critical part).
   - `static_assert` or a Startup resource that the vector table is in RAM (item 4).
   - Timeout stays 255 clk_ref cycles.
4. **Kvasir SDK: the vector table in RAM for the boot core.** `NvicVectorTable` and the
   512-byte alignment helper exist for the secondary core; add a Startup option that copies
   `.core_vectors` to an aligned RAM array in `initMemory()` and writes VTOR before
   interrupts are enabled. 272 bytes of RAM (68 vectors). Side benefit for every interrupt:
   the vector fetch never waits on a flash random word (271 ns at 100 MHz) again.
5. **`Clocks::FrequencyCounter`** (new, next to Output / Resus): `measure(Source,
   interval) -> {kHz, frac32, flags}`, `check(Source, minKhz, maxKhz) -> bool`, RAM-safe,
   the enum mapped like `Clocks::Source`. Uses: the resus verify (item 3); a boot log line
   in i2c_testing and defender_display (`clk_sys 200000 kHz, rosc 11092, lposc 32`);
   an opt-in `Provides` self-check in `DefaultClockSettings` that asserts clk_sys and
   clk_usb after the PLL switch (251 us of boot); and ROSC / LPOSC calibration the day a
   project sleeps on them (Powman::AonTimer on the LPOSC drifts ~2 %/deg without it).
6. **test_examples**: fix 43_clock_resus on top of items 1-4 and run it on the Feather
   (it has no rttlog in the tree); new 44_frequency_counter, the sweep above with the
   pass/fail window; README rows.
7. **Verification**: flash_probe's phased trials again (they are the regression test for
   the chip change), 43 at 150 and 200 MHz, ten PLL kills on the i2c_testing bench with
   the bus running (the I2C engine must survive a millisecond at 12 MHz: its timeouts
   count SysTick, which slows down with clk_sys), defender_display's self-tests with the
   resus armed.

Not planned: FRCE-based self-tests (level semantics, see above); anything for an XOSC
failure (no detector on the chip, clk_ref and the watchdog tick die with it; keeping
clk_ref on the ROSC would trade that for drifting timers); resus on wiznet_playground's
250 MHz until its flash timing has been measured.
