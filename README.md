# same51_bench

Bench firmware for the **ATSAME51J18A** (chip_atsame51): each main shows one piece of the chip package or of the
shared SAM layer (chip_atsam_common) on the chip and judges itself in its log, like samd21_bench does for the SAM D21.
The board is a smart_hive node board (scale or frame: 8 MHz crystal on XOSC0, LED on PB01; `src/boards/SmartHive.hpp`).

    just                 # the recipes, with examples
    just build-all       # every main in every variant, warning-free
    just flash eic && just log eic

Targets are `<main>_<variant>`, variants `debug release release_log sanitize`. Judge a main with `_sanitize` and
`kvasir_bench.py ub <build> <main>_sanitize` afterwards. Dependencies (Kvasir SDK, chip_atsame51, kvasir_devices) are
sibling checkouts, or `$KVASIR_ROOT` / `$CHIP_ROOT` / `$KVASIR_DEVICES_ROOT`; with none, CMakeLists.txt clones all three
with FetchContent. The image sits at flash address 0 (no bootloader).

**Status:** built, not run - no E51 board was on a probe when these were written. The expected logs below are what the
mains print when they pass; the board run is owed (kvasir_work `plans/refactor_analysis/sam_board_runs.md`).

## clean_start

### What it shows

A start that is no reset - a jump into the image's own reset vector, as a bootloader or a debugger makes it - and
what the start code does about it on the E5x:

- `Kvasir::Startup::Sam::restartIfNotFromReset()` (chip_atsam_common `StartUp.hpp`) with the E5x's
  `Kvasir::Startup::Sam::StartTraits::looksLikeAfterReset()` (chip_atsame51 `Start.hpp`: APBA/C/D masks at their reset values, the APBB
  peripheral bits clear, GCLK0 on the DFLL48M). The main turns on TC0's bus clock, so every jump looks "not reset"
  and the chip resets itself once; the start after it reports `boot: restarted after a jump`.
- The naked reset entry and the core's `cleanCore()`: SysTick stopped, PendSV and SysTick pending cleared,
  CONTROL.SPSEL 0, an enabled pending IRQ (132, ICM) cleared - four steps, one jump each.
- `StartTraits::parkMainClock()` (chip_atsame51 `Start.hpp`), which a jump never reaches at address 0 (the restart
  comes first), called from main on its three cases: GCLK0 on OSCULP32K with the DFLL on demand and unrequested (the
  DFLL is off; DFLLRDY rises only after ONDEMAND is cleared), GCLK0 on the DFLL in closed loop on a 32 kHz
  reference (errata 2.8.2: no DFLLRDY before fine lock; the park goes back to open loop), and GCLK0 on the DFLL in
  open loop but divided - GENCTRL0 /4, MCLK CPUDIV /2, NVMCTRL AUTOWS off (the park writes GENCTRL0 /1, CPUDIV 1
  and AUTOWS on again: the `UNDIVIDED` line). After each: GCLK0 on the DFLL, DFLL enabled, on demand, open loop,
  ready.

### Expected log

Owed, board run at the end. When it passes:

    boot: same51_bench(...) reset cause: syst
    same51_bench clean_start on smart_hive node board (ATSAME51J18A): 4 jump steps, 3 park steps
    SAMCLEAN|STEP|0|SysTick running, PRIMASK clear -> jump
    boot: ... reset cause: syst
    boot: restarted after a jump: ...
    SAMCLEAN|CHECK|0|SysTick running, PRIMASK clear|reached main|restarted=true CONTROL=0x0 GCLK0 source before 0x6 now 0x6|ok
    ... steps 1-3 the same ...
    SAMCLEAN|CHECK|4|park: GCLK0 on OSCULP32K, DFLL on demand|set up=true GCLK0 source 0x6 DFLL enable=true ondemand=true closed loop=false ready=true|ok
    SAMCLEAN|CHECK|5|park: GCLK0 on the DFLL in closed loop|set up=true GCLK0 source 0x6 ... closed loop=false ready=true|ok
    SAMCLEAN|STEP|6|park: GCLK0 on the DFLL /4, CPUDIV /2, AUTOWS off
    SAMCLEAN|UNDIVIDED|GENCTRL0 DIV 1 CPUDIV 1 AUTOWS true|ok
    SAMCLEAN|CHECK|6|park: GCLK0 on the DFLL /4, CPUDIV /2, AUTOWS off|set up=true GCLK0 source 0x6 ... ready=true|ok
    SAMCLEAN|DONE|ok=7|failed=0

## eic

### What it shows

Two EXTINT lines as Startup sub-interrupts (chip_atsam_common `EIC.hpp` `ExtInt`, one vector per line on the E5x) with
the pad rule of chip_atsame51 `EIC_Traits.hpp`: PA27 is EXTINT11 on the E5x, where the D21/C21 table says 15
(`static_assert` in the main). Line A (PA27) counts both edges, line B (PB22, EXTINT6) rising edges. The edges come from
the pins' own pulls (PINCFG.PULLEN, the direction from PORT.OUT): toggling OUT moves the level, nothing is wired. The
pads are ones smart_hive leaves unused; an external pull or a driver on either makes the counts wrong. `at boot` is
the number of edges counted before the first toggle: a spurious flag at EIC enable (the D21/C21 errata; unknown on the
E5x) would show there. Afterwards writing 1 to `panicRequest` through the printer raises a panic (`kvasir_bench.py
crash` names `eic_main.cpp`).

### Expected log

Owed, board run at the end. When it passes:

    boot: same51_bench(...) reset cause: syst
    same51_bench eic on smart_hive node board (ATSAME51J18A): EXTINT11 both edges, EXTINT6 rising
    EIC|DONE|1000|1000|300|300|at boot 0

## dpll

### What it shows

The FDPLL200M block of chip_atsame51 (`Dpll.hpp`) with errata 2.13.1's workaround (LBYPASS = 1, WUF = 1, CLKRDY, then
the 10 ms `settle()` before a generator takes the DPLL), as smart_hive uses it: XOSC0 -> FDPLL0 at 120 MHz -> GCLK0 in
`ClockSettings::coreClockInit()`, which is chip_atsame51's `Clocks::Sam::Tree` (`chip/ClockTree.hpp`, the solver's
DIV 1 / LDR 59; the Tree itself and its options: `clock_tree` below). The main reads LBYPASS/WUF back from DPLL0CTRLB, counts GCLK0 with FREQM against the
crystal (XOSC0 / 8 = 1 MHz, REFNUM 100), sets up FDPLL1 at run time (100 MHz) and logs the cycles from ENABLE to
CLKRDY and the cost of the settle, then counts FDPLL1 the same way. Pass: both frequencies within 0.1 %, the settle at
least 10 ms.

### Expected log

Owed, board run at the end. When it passes (the numbers in `<>` are measured):

    boot: same51_bench(...) reset cause: syst
    same51_bench dpll on smart_hive node board (ATSAME51J18A): FDPLL0 120000000 Hz (DIV 1, LDR 59), FDPLL1 100000000 Hz (DIV 1, LDR 49, GCLK /1)
    DPLL|CHECK|0|DPLL0CTRLB LBYPASS=true WUF=true, CLKRDY=true LOCK=<true or false>|ok
    DPLL|CHECK|1|GCLK0 <~120000000> Hz by FREQM, want 120000000|ok
    DPLL|CHECK|2|FDPLL1 CLKRDY after <n> cycles (<n> us, <n> polls), settle <>= 10000> us|ok
    DPLL|CHECK|3|FDPLL1 / 1 = <~100000000> Hz by FREQM, want 100000000|ok
    DPLL|DONE|ok=4|failed=0

The board run also reads DSU.DID (0x41002018): DID.REVISION says whether errata 2.13.1 applies to the part at all
(revisions A = 0x0 and D = 0x3 affected, F = 0x5 and G = 0x6 not; DS80000748T Table 1 and page 34).

## clock_tree

### What it shows

chip_atsame51's core clock Tree (`chip/ClockTree.hpp`, `Kvasir::Clocks::Sam::Tree<{...}>` over chip_atsam_common's
skeleton, as on the D21 and C21) of kind `xoscFdpll` at 120 MHz, with both of its explicit options:

- `.dpll = DPLL::checkedSetting<8 MHz, 2, 89>()` - an FDPLL setting of the firmware's own (smart_hive's DIV 2 /
  LDR 89; the solver would take DIV 1 / LDR 59), checked against Table 54-53 and against the crystal;
- `.flash = {.automatic = false}` - NVMCTRL.CTRLA.RWS from Table 54-39 (5 at 120 MHz above 2.7 V) with AUTOWS 0,
  instead of the default AUTOWS.

The start runs in `ClockSettings::coreClockInit() = Tree::coreClockInit()` in smart_hive's order: XOSC0 (STARTUP 0xE),
XOSCRDY, FDPLL0 with LBYPASS + WUF, CLKRDY, errata 2.13.1's settle, the flash, the CMCC, GCLK0. The main reads back
DPLL0CTRLB (LBYPASS, WUF, DIV), DPLL0RATIO.LDR, CTRLA (AUTOWS, RWS) and CMCC SR.CSTS (DS60001507N 11.10.4), and counts
GCLK0 with FREQM against XOSC0 / 8 as `dpll` does. Pass: every value as configured, GCLK0 within 0.1 %.

The Tree's refusals (f_CPU 121 MHz, the D21's `dfllUsbRecovery`, a `.dpll` outside Table 54-53 or made for another
crystal, ...) are must-fail cases of chip_atsame51 now (`tests/conformance/tree_must_fail.cpp`, its conformance
tree's ctest), not switches of this main.

### Expected log

Owed, board run at the end. When it passes (the numbers in `<>` are measured):

    boot: same51_bench(...) reset cause: syst
    same51_bench clock_tree on smart_hive node board (ATSAME51J18A): Tree xoscFdpll 120000000 Hz, FDPLL0 DIV 2 LDR 89 (.dpll), RWS 5
    TREE|CHECK|0|DPLL0CTRLB LBYPASS=1 WUF=1 DIV=2, DPLL0RATIO LDR=89|ok
    TREE|CHECK|1|NVMCTRL.CTRLA AUTOWS=0 RWS=5, CMCC SR.CSTS=1|ok
    TREE|CHECK|2|GCLK0 <~120000000> Hz by FREQM, want 120000000|ok
    TREE|DONE|ok=3|failed=0

## crc

### What it shows

The DMAC's CRC engine (chip_atsam_common `DMAC.hpp`, `Kvasir::DmaCrc`) on the E5x, fed by the CPU through CRCDATAIN -
no DMA channel - as the image's engine set: `crc_main.cpp` names `Kvasir::DmaCrc::Dmac` in the hook
`Kvasir::Crc::ImageEngines<Kvasir::Tag::User>` (`kvasir/Runtime/CrcImageEngine.hpp`), so `Kvasir::Crc::ImageEngine<P>`
- what smart_hive's calibration cells take - runs on the DMAC for the CRCs it computes and on the software for every
other (`DmacCrcModes.hpp`). The core at 120 MHz on FDPLL0, smart_hive's clock. samd21_bench's `crc` is the same main
on the D21; three things only an E5x shows, and smart_hive's scale relies on all three:

- `CRC|CHECK`: all 13 `Kvasir::Crc` presets on "123456789", `ImageEngine` = the bitwise software = the catalogue's
  check value, the line naming the engine that ran (`dmac` / `software`);
- `CRC|SIZES`: the three DMAC CRCs over every size 1..4096 of a 4 KiB pattern against the software, a fresh engine per
  size and one engine read after each byte. The E5x sets CRCSTATUS.CRCBUSY at every CRCDATAIN write (DS60001507N
  22.8.5), so `finish()` always reads the running register's "actual content" and turns it into the CRC-32 in software
  (`busy reads` = 4096 in every line) - the path smart_hive's cells take, which the D21 run may never show;
- `CRC|BUSY`: the flag on the I/O interface as 22.8.5 describes it - clear after the engine's start, set by the first
  write, still set 1 ms later with nothing written (only a written one clears it), clear after the written one. The I/O
  paragraph also says "New data can be written only when CRCBUSY flag is not set" (22.6.3.8): with the flag as
  described, a wait for it before each write would never end, so the driver does not wait (`DMAC.hpp` cites why). A
  `MISMATCH` here with `1 ms later false` means the hardware clears the flag itself: then the wait is a real pace, and
  the driver must wait on it before each write;
- `CRC|PACE`: CRCDATAIN written four times in a row with nothing between (the bytes in registers first; the
  disassembly of `backToBack` shows four `strb` in a row) over the 4 KiB, against the software. The engine needs
  (CRCBEAT+1) cycles a write (22.8.3), one for a byte; the driver's loop has a load between two stores. The D21/C21
  errata say consecutive writes may corrupt the CRC (the driver's NOP there); the E5x errata (DS80000748T) have no such
  entry, and this line says whether the silicon agrees;
- `CRC|CALC`: `calcCrc<crc16/crc32>`, the one-shot path of smart_hive's CAN frames, on "123456789" and the 4 KiB;
- `CRC|WIDE`: `calcCrc<crc16/crc32>` over 16- and 32-bit CRCDATAIN beats (one word, the 4 KiB) against the software
  over the same bytes. A wide write keeps the engine busy 2 cycles, a word 4 ("a 32-bit data ... takes four cycles",
  22.6.3.8; CRCDATAIN's (CRCBEAT+1) says 3 - the larger is taken), so each is followed by a DSB and that many NOPs
  (`DmacCrcModes.hpp` `crcDataInPace`, host-tested in `dmac_crc_modes`). The byte order of a wide beat is in no sheet:
  the core's (little endian) is assumed - a `MISMATCH` with `CRC|CALC` ok may be that order rather than the pace;
- `CRCBE`: core cycles (DWT_CYCCNT at 120 MHz, the median of 3, the counter's own cost taken off) of the DMAC
  (`ImageEngine::compute`: start, bytes, read) and of the software with no table, 16 (the default) and 256 entries at
  1 .. 4096 B from RAM and from flash (CMCC on); `CRCBE|BREAK` the first size from which the DMAC is faster at that
  size and every larger one; `CRCBE|WIDE` `calcCrc`'s CRC-32 over the 4 KiB in byte, halfword and word beats - what the
  pace costs.

The first line names the die revision (DSU.DID). `just flash crc` then `just log crc`; judge with `crc_sanitize`
(`kvasir_bench.py ub` = 0), take the cycles from `crc_release_log`.

### Expected log

Owed, board run at the end. When it passes (`x` = whatever the board gives, every line `ok`):

    boot: same51_bench(...) reset cause: syst
    same51_bench crc on smart_hive node board (ATSAME51J18A): the DMAC's CRC engine as the image's (Kvasir::DmaCrc::Dmac) vs Kvasir::Crc::Engine at 120000000 Hz, die revision x
    CRC|CHECK|CRC-8/SMBUS|software|crc=0x000000f4|software=0x000000f4|check=0x000000f4|ok
    ...
    CRC|CHECK|CRC-16/XMODEM|dmac|crc=0x000031c3|software=0x000031c3|check=0x000031c3|ok
    CRC|CHECK|CRC-16/IBM-3740|dmac|crc=0x000029b1|software=0x000029b1|check=0x000029b1|ok
    CRC|CHECK|CRC-32/ISO-HDLC|dmac|crc=0xcbf43926|software=0xcbf43926|check=0xcbf43926|ok
    ...
    CRC|SIZES|CRC-32/ISO-HDLC|one engine a size|1..4096 B|busy reads=4096|mismatch=0|ok
    CRC|SIZES|CRC-32/ISO-HDLC|one engine read after each byte|1..4096 B|busy reads=4096|mismatch=0|ok
    ... (CRC-16/XMODEM, CRC-16/IBM-3740 the same)
    CRC|BUSY|after start false|after a write true|1 ms later true|after a written one false|datasheet false true true false|ok
    CRC|PACE|CRC-32/ISO-HDLC|4096 B in stores four in a row|dmac=0x........|software=0x........|ok
    CRC|CALC|crc16|check|dmac=0x29b1|software=0x29b1|ok
    CRC|CALC|crc32|check|dmac=0xcbf43926|software=0xcbf43926|ok
    CRC|CALC|crc16|4KiB|dmac=0x....|software=0x....|ok
    CRC|CALC|crc32|4KiB|dmac=0x........|software=0x........|ok
    CRC|WIDE|crc16|16-bit beats|one word|4 B|dmac=0x....|software=0x....|ok
    CRC|WIDE|crc32|16-bit beats|one word|4 B|dmac=0x........|software=0x........|ok
    ... (32-bit beats; the 4 KiB in 16- and 32-bit beats)
    CRCBE|DWT_CYCCNT|median of 3|measurement overhead x cycles taken off|ram at 0x2000...., flash at 0x....
    CRCBE|CRC-32/ISO-HDLC|ram|1 B|sw0=x|sw16=x|sw256=x|dmac=x|jitter=x|crc=0x...|ok
    ... (12 sizes x CRC-32 / CRC-16 x ram / flash)
    CRCBE|BREAK|CRC-32/ISO-HDLC|ram|dmac from: sw0 x B, sw16 x B, sw256 x B
    ...
    CRCBE|WIDE|crc32 calcCrc|ram|4096 B|bytes=x|halfwords=x|words=x|crc=0x........|ok
    CRC|DONE|ok=82|fail=0

A CRC-16 `MISMATCH` (CRC-32 ok) in `CRC|SIZES` / `CRC|CALC` means the engine takes CRC-16's bytes LSB first:
`dmacComputes` must leave CRC-16 to the software, and smart_hive's CAN CRC was never CRC-16/IBM-3740. A CRC-32
`CRC|SIZES` mismatch with `CRC|CALC|crc32` ok means the running register does not read as 22.8.4 says (`finish()` must
end the generation instead). `busy reads` below 4096 contradicts 22.8.5 and `CRC|BUSY` says how.

## License

MIT, see [LICENSE](LICENSE).
