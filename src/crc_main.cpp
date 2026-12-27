// same51_bench crc: the DMAC's CRC engine on the E5x (chip_atsam_common DMAC.hpp, Kvasir::DmaCrc) against the SDK's
// software (kvasir/Util/Crc.hpp, Kvasir::Crc::Engine), as the image's engine set: this image names Kvasir::DmaCrc::Dmac
// in the hook Kvasir::Crc::ImageEngines (kvasir/Runtime/CrcImageEngine.hpp), so Kvasir::Crc::ImageEngine<P> - what
// smart_hive's calibration cells take - runs on the DMAC for the CRCs it computes (DmacCrcModes.hpp: CRC-32/ISO-HDLC,
// CRC-16/XMODEM, CRC-16/IBM-3740) and on the software for every other. The core at 120 MHz on FDPLL0, smart_hive's
// clock. Every line judges itself (ok / MISMATCH), then CRC|DONE|ok=..|fail=..
//
// What it shows (samd21_bench `crc` is the same main on the D21; the E5x differs in three places the D21 run cannot show)
//   CRC|CHECK  every Kvasir::Crc preset on "123456789": ImageEngine = the bitwise software = the catalogue's value
//   CRC|SIZES  the three DMAC CRCs over every size 1..4096 of a 4 KiB pattern against the software's CRC of the same
//              prefix, two ways: one engine a size (compute), and one engine fed a byte at a time and read after each
//              byte (finish() leaves it running); `busy reads` = the reads that saw CRCSTATUS.CRCBUSY set. The E5x
//              sets it at every CRCDATAIN write (DS60001507N 22.8.5 md l.17598), so every read here takes the
//              running register's path of the CRC-32 read rule (bit-reversed and complemented in software) - the
//              path smart_hive's cells always take, which the D21 may never take
//   CRC|BUSY   CRCBUSY on the I/O interface as 22.8.5 describes it (md l.17594-17600): clear after the engine's start,
//              set by the first write, still set 1 ms later with nothing written (only a written one clears it), clear
//              after the written one. A flag the hardware cleared by itself would read clear 1 ms later: then the I/O
//              paragraph's "New data can be written only when CRCBUSY flag is not set" (22.6.3.8 md l.16564) would be
//              a pace to wait for before each write, which the driver does not do (DMAC.hpp says why)
//   CRC|PACE   CRCDATAIN written in consecutive instructions - four byte stores in a row, nothing between - over the
//              4 KiB against the software: the engine needs (CRCBEAT+1) cycles a write (22.8.3 md l.17525), one for a
//              byte; the driver's loop has a load between two stores, this has none. The D21/C21 errata say such
//              writes may corrupt the CRC there (the driver's NOP); the E5x errata (DS80000748T) have no such entry
//   CRC|CALC   calcCrc, the one-shot path of smart_hive's CAN frames (CRC-16 and CRC-32, seed all ones), on
//              "123456789" and the 4 KiB
//   CRC|WIDE   calcCrc over 16- and 32-bit CRCDATAIN beats (one word, the 4 KiB) against the software over the same
//              bytes: each such write paced by a DSB and a NOP for each cycle it keeps the engine busy (2, and 4 for a
//              word: DmacCrcModes.hpp crcDataInPace); the byte order of a wide beat is in no sheet - the core's
//              (little endian) is assumed, so a MISMATCH here may be that order rather than the pace
//   CRCBE      core cycles (DWT_CYCCNT, median of 3, the counter's own cost taken off) of the DMAC and the software
//              with no table, 16 and 256 entries at 1 .. 4096 B from RAM and from flash; CRCBE|BREAK the first size
//              from which the DMAC is faster at that size and every larger one; CRCBE|WIDE calcCrc's CRC-32 over the
//              4 KiB in byte, halfword and word beats (what the pace costs)
#define SAME51_BENCH_CORE_ON_DPLL 1
#include "HWConfig.hpp"
//
#include <chip/atsam_common/DMAC.hpp>
#include <kvasir/Runtime/CrcImageEngine.hpp>
#include <kvasir/Util/Crc.hpp>

// The image's engine set, before anything that instantiates a Kvasir::Crc::ImageEngine.
template<>
struct Kvasir::Crc::ImageEngines<Kvasir::Tag::User> {
    using type = Kvasir::DmaCrc::Dmac;
};

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Runtime/BootReport.hpp>
#include <kvasir/Runtime/FaultHandler.hpp>
#include <kvasir/Runtime/LoopProfiler.hpp>
#include <kvasir/Runtime/StackProtector.hpp>
#include <kvasir/StartUp/StartUp.hpp>
#include <kvasir/Util/Periodic.hpp>
#include <span>
#include <string_view>
#include <type_traits>

using StackProtector = Kvasir::StackProtector<>;
using FaultHandler   = Kvasir::Fault::HandlerFor<>;
// DWT_CYCCNT, switched on by its Startup entry
using Cycles = Kvasir::Profile::DwtCyclesAt<HW::clockSpeedValue>;

using Startup = Kvasir::Startup::Startup<HW::ClockSettings,
                                         Clock,
                                         FaultHandler,
                                         HW::ComBackend,
                                         Kvasir::Boot::Report<>,
                                         StackProtector,
                                         Cycles,
                                         HW::LedPinConfig>;

namespace {
namespace P   = Kvasir::Crc::Presets;
namespace Crc = Kvasir::Crc;
using Dmac    = Kvasir::Peripheral::DMAC::Registers<>;

// Which engine the image's set gives P: the DMAC's, or the software at the default table size.
template<auto Params>
inline constexpr bool onDmac
  = std::is_same_v<typename Crc::ImageEngine<Params>::Selected, Kvasir::DmaCrc::DmacEngine<Params>>;

static_assert(onDmac<P::crc32IsoHdlc> && onDmac<P::crc16Xmodem> && onDmac<P::crc16Ibm3740>);
static_assert(!onDmac<P::crc16Kermit> && !onDmac<P::crc16X25> && !onDmac<P::crc32Bzip2>
              && !onDmac<P::crc32Mpeg2> && !onDmac<P::crc32c> && !onDmac<P::crc8Smbus>);
static_assert(std::is_same_v<Crc::ImageEngine<P::crc16Kermit>::Selected,
                             Crc::Engine<P::crc16Kermit,
                                         16>>);

constexpr std::string_view checkInput = "123456789";
constexpr std::size_t      bufferSize = 4096;

// xorshift32 bytes: no run of one value, the same in RAM and in flash
constexpr std::array<std::byte,
                     bufferSize>
pseudoRandom() {
    std::array<std::byte, bufferSize> b{};
    std::uint32_t                     x = 0x2545'F491U;
    for(auto& v : b) {
        x ^= x << 13U;
        x ^= x >> 17U;
        x ^= x << 5U;
        v = static_cast<std::byte>(x >> 24U);
    }
    return b;
}

alignas(4) constexpr std::array<std::byte,
                                bufferSize> flashData = pseudoRandom();
alignas(4) std::array<std::byte,
                      bufferSize> buffer{};   // .bss, filled from flashData in main()

int ok   = 0;
int fail = 0;

void judge(bool same) { (same ? ok : fail) += 1; }

constexpr std::string_view verdict(bool same) {
    return same ? std::string_view{"ok"} : std::string_view{"MISMATCH"};
}

// The pointer and the size as the optimiser cannot know them: no CRC over the constexpr bytes is folded at compile
// time (ImageEngine::compute is the software in a constant expression), and no call is specialised for one size.
std::span<std::byte const> opaque(std::span<std::byte const> s) {
    auto const* p = s.data();
    std::size_t n = s.size();
    asm volatile("" : "+r"(p), "+r"(n));
    return {p, n};
}

void settle(std::chrono::milliseconds time = std::chrono::milliseconds{5}) {
    // lets the printer empty the RTT buffer between lines, so no line is dropped and no read of it falls into the
    // next timing (the probe's reads share the bus with the core)
    auto const end = Clock::now() + time;
    while(Clock::now() < end) {}
}

// CRCSTATUS.CRCBUSY now (nothing writes the engine between its last write and this read)
bool crcBusy() { return 1 == apply(read(Dmac::CRCSTATUS::crcbusy)); }

// ---- CRC|CHECK ---------------------------------------------------------------------------------------------------

template<auto Params>
void check(std::string_view name) {
    auto const data = opaque(std::as_bytes(std::span{checkInput}));
    auto const got  = static_cast<std::uint32_t>(Crc::ImageEngine<Params>::compute(data));
    auto const want = static_cast<std::uint32_t>(Crc::Engine<Params, 0>::compute(data));
    bool const same = got == want && want == static_cast<std::uint32_t>(Params.check);
    judge(same);
    UC_LOG_I("CRC|CHECK|{}|{}|crc={:#010x}|software={:#010x}|check={:#010x}|{}",
             name,
             onDmac<Params> ? std::string_view{"dmac"} : std::string_view{"software"},
             got,
             want,
             static_cast<std::uint32_t>(Params.check),
             verdict(same));
    settle();
}

// ---- CRC|SIZES ---------------------------------------------------------------------------------------------------

struct Mismatches {
    std::uint32_t count{};
    std::size_t   first{};   // the first size that differed
    std::uint32_t got{};
    std::uint32_t want{};

    void add(std::size_t   n,
             std::uint32_t g,
             std::uint32_t w) {
        if(g == w) { return; }
        if(count++ == 0) {
            first = n;
            got   = g;
            want  = w;
        }
    }
};

void reportSizes(std::string_view  name,
                 std::string_view  how,
                 Mismatches const& m,
                 std::uint32_t     busyReads) {
    judge(m.count == 0);
    UC_LOG_I("CRC|SIZES|{}|{}|1..{} B|busy reads={}|mismatch={}|{}",
             name,
             how,
             bufferSize,
             busyReads,
             m.count,
             verdict(m.count == 0));
    if(m.count != 0) {
        UC_LOG_W("CRC|SIZES|{}|{}|first at {} B: dmac={:#010x}|software={:#010x}",
                 name,
                 how,
                 m.first,
                 m.got,
                 m.want);
    }
    settle();
}

template<auto Params>
void sizes(std::string_view name) {
    static_assert(onDmac<Params>);
    using Image    = Crc::ImageEngine<Params>;
    using Software = Crc::Engine<Params, 16>;
    auto const all = opaque(std::span<std::byte const>{buffer});

    {   // one DMAC engine for each size: its start, its bytes, its read
        Software      reference;
        Mismatches    m;
        std::uint32_t busyReads{};
        for(std::size_t n = 1; n <= all.size(); ++n) {
            reference.update(all.subspan(n - 1, 1));
            auto const got = static_cast<std::uint32_t>(Image::compute(all.first(n)));
            busyReads += crcBusy() ? 1U : 0U;
            m.add(n, got, static_cast<std::uint32_t>(reference.finish()));
        }
        reportSizes(name, "one engine a size", m, busyReads);
    }
    {   // one DMAC engine for all of them, read after every byte and left running (finish() does not end it)
        Software      reference;
        Image         engine;
        Mismatches    m;
        std::uint32_t busyReads{};
        for(std::size_t n = 1; n <= all.size(); ++n) {
            reference.update(all.subspan(n - 1, 1));
            engine.update(all.subspan(n - 1, 1));
            auto const got = static_cast<std::uint32_t>(engine.finish());
            busyReads += crcBusy() ? 1U : 0U;
            m.add(n, got, static_cast<std::uint32_t>(reference.finish()));
        }
        reportSizes(name, "one engine read after each byte", m, busyReads);
    }
}

// ---- CRC|BUSY ----------------------------------------------------------------------------------------------------

void busy() {
    std::array<bool, 4> seen{};
    {
        Kvasir::DmaCrc::DmacEngine<P::crc32IsoHdlc> engine;
        seen[0] = crcBusy();   // started, nothing written
        engine.update(opaque(std::as_bytes(std::span{checkInput})).first(1));
        seen[1] = crcBusy();   // one byte written
        settle(std::chrono::milliseconds{1});
        seen[2] = crcBusy();   // 1 ms later, nothing written since
        apply(set(Dmac::CRCSTATUS::crcbusy));
        seen[3] = crcBusy();   // a one written to it
    }
    constexpr std::array<bool, 4> described{false, true, true, false};
    bool const                    same = seen == described;
    judge(same);
    UC_LOG_I(
      "CRC|BUSY|after start {}|after a write {}|1 ms later {}|after a written one {}|datasheet {} "
      "{} {} {}|{}",
      seen[0],
      seen[1],
      seen[2],
      seen[3],
      described[0],
      described[1],
      described[2],
      described[3],
      verdict(same));
    settle();
}

// ---- CRC|PACE ----------------------------------------------------------------------------------------------------

// CRC-32 of `data` (a multiple of 4 bytes) with four CRCDATAIN stores in a row: the bytes go into registers first (the
// empty asm), then four 8-bit field-API writes with nothing between them - the disassembly shows four strb in a row.
[[gnu::noinline]] std::uint32_t backToBack(std::span<std::byte const> data) {
    using DataIn = Dmac::CRCDATAIN;
    Kvasir::DmaCrc::DmacEngine<P::crc32IsoHdlc> engine;
    for(std::size_t i = 0; i + 4 <= data.size(); i += 4) {
        auto b0 = std::to_integer<std::uint8_t>(data[i]);
        auto b1 = std::to_integer<std::uint8_t>(data[i + 1]);
        auto b2 = std::to_integer<std::uint8_t>(data[i + 2]);
        auto b3 = std::to_integer<std::uint8_t>(data[i + 3]);
        asm volatile("" : "+r"(b0), "+r"(b1), "+r"(b2), "+r"(b3));
        Kvasir::Register::writeLane<std::uint8_t, 0>(DataIn::FULLREGISTER, b0);
        Kvasir::Register::writeLane<std::uint8_t, 0>(DataIn::FULLREGISTER, b1);
        Kvasir::Register::writeLane<std::uint8_t, 0>(DataIn::FULLREGISTER, b2);
        Kvasir::Register::writeLane<std::uint8_t, 0>(DataIn::FULLREGISTER, b3);
    }
    return engine.finish();
}

void pace() {
    auto const all  = opaque(std::span<std::byte const>{buffer});
    auto const got  = backToBack(all);
    auto const want = Crc::Engine<P::crc32IsoHdlc, 16>::compute(all);
    bool const same = got == want;
    judge(same);
    UC_LOG_I(
      "CRC|PACE|CRC-32/ISO-HDLC|{} B in stores four in a row|dmac={:#010x}|software={:#010x}|{}",
      all.size(),
      got,
      want,
      verdict(same));
    settle();
}

// ---- CRC|CALC ----------------------------------------------------------------------------------------------------

void calc(std::string_view           what,
          std::span<std::byte const> data) {
    using Kvasir::DmaCrc::CrcType;
    auto const c16  = Kvasir::DmaCrc::calcCrc<CrcType::crc16>(data.begin(), data.end());
    auto const s16  = Crc::Engine<P::crc16Ibm3740, 16>::compute(data);
    auto const c32  = Kvasir::DmaCrc::calcCrc<CrcType::crc32>(data.begin(), data.end());
    auto const s32  = Crc::Engine<P::crc32IsoHdlc, 16>::compute(data);
    bool const ok16 = c16 == s16;
    bool const ok32 = c32 == s32;
    judge(ok16);
    judge(ok32);
    UC_LOG_I("CRC|CALC|crc16|{}|dmac={:#06x}|software={:#06x}|{}", what, c16, s16, verdict(ok16));
    settle();
    UC_LOG_I("CRC|CALC|crc32|{}|dmac={:#010x}|software={:#010x}|{}", what, c32, s32, verdict(ok32));
    settle();
}

// ---- CRC|WIDE ----------------------------------------------------------------------------------------------------

// The bytes of a span as T in the core's (little endian) order, one T a step: what calcCrc writes as one 16- or 32-bit
// CRCDATAIN beat.
template<typename T>
struct Wide {
    std::byte const* p;

    T operator*() const {
        std::array<std::byte, sizeof(T)> b{};
        for(std::size_t i = 0; i != sizeof(T); ++i) { b[i] = p[i]; }
        return std::bit_cast<T>(b);
    }

    Wide& operator++() {
        p += sizeof(T);
        return *this;
    }

    bool operator!=(Wide const& o) const { return p != o.p; }
};

template<typename T>
std::size_t wholeBeats(std::span<std::byte const> data) {
    return data.size() - data.size() % sizeof(T);
}

// calcCrc over 16- or 32-bit beats, each write paced (DSB + a NOP a busy cycle: DmacCrcModes.hpp crcDataInPace),
// against the software over the same bytes - the byte order of a wide beat is in no sheet: the core's order is assumed
template<typename T>
void wide(std::string_view           what,
          std::span<std::byte const> data) {
    using Kvasir::DmaCrc::CrcType;
    auto const    n = wholeBeats<T>(data);
    Wide<T> const first{data.data()};
    Wide<T> const last{data.data() + n};
    auto const    c16  = Kvasir::DmaCrc::calcCrc<CrcType::crc16>(first, last);
    auto const    s16  = Crc::Engine<P::crc16Ibm3740, 16>::compute(data.first(n));
    auto const    c32  = Kvasir::DmaCrc::calcCrc<CrcType::crc32>(first, last);
    auto const    s32  = Crc::Engine<P::crc32IsoHdlc, 16>::compute(data.first(n));
    bool const    ok16 = c16 == s16;
    bool const    ok32 = c32 == s32;
    judge(ok16);
    judge(ok32);
    UC_LOG_I("CRC|WIDE|crc16|{}-bit beats|{}|{} B|dmac={:#06x}|software={:#06x}|{}",
             8 * sizeof(T),
             what,
             n,
             c16,
             s16,
             verdict(ok16));
    settle();
    UC_LOG_I("CRC|WIDE|crc32|{}-bit beats|{}|{} B|dmac={:#010x}|software={:#010x}|{}",
             8 * sizeof(T),
             what,
             n,
             c32,
             s32,
             verdict(ok32));
    settle();
}

// ---- CRCBE: cycles -----------------------------------------------------------------------------------------------

constexpr std::array<std::size_t, 12> breakSizes{1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 4096};
static_assert(breakSizes.back() <= bufferSize);
constexpr std::size_t repeats = 3;

struct Timing {
    std::uint32_t median;
    std::uint32_t spread;   // slowest - fastest of the repeats
};

// Core cycles of `f`, the median of `Repeats` back-to-back runs, minus `overhead` (two reads of the counter).
template<typename F>
Timing cyclesOf(F const&      f,
                std::uint32_t overhead) {
    std::array<std::uint32_t, repeats> t{};
    for(auto& v : t) {
        std::uint32_t const t0 = Cycles::now();
        asm volatile("" ::: "memory");
        f();
        asm volatile("" ::: "memory");
        v = Cycles::now() - t0;
    }
    // no std::sort: libc++ keeps its unsigned-int sort out of line, in the part of the library not built here
    static_assert(repeats == 3);
    std::uint32_t const median
      = std::max(std::min(t[0], t[1]), std::min(std::max(t[0], t[1]), t[2]));
    std::uint32_t const spread = std::max({t[0], t[1], t[2]}) - std::min({t[0], t[1], t[2]});
    return {median > overhead ? median - overhead : 0U, spread};
}

template<auto        Params,
         std::size_t Table>
[[gnu::noinline]] std::uint32_t software(std::span<std::byte const> data) {
    return static_cast<std::uint32_t>(Crc::Engine<Params, Table>::compute(data));
}

// what a library's CRC costs in this image: Kvasir::Crc::ImageEngine, here the DMAC (its start, the bytes, the read)
template<auto Params>
[[gnu::noinline]] std::uint32_t dmac(std::span<std::byte const> data) {
    return static_cast<std::uint32_t>(Crc::ImageEngine<Params>::compute(data));
}

using Column = std::array<std::uint32_t, breakSizes.size()>;

// The first size from which the DMAC is faster at that size and every larger one, 0 if never.
std::size_t firstFaster(Column const& hw,
                        Column const& sw) {
    std::size_t from = 0;
    for(std::size_t i = breakSizes.size(); i-- > 0;) {
        if(hw[i] >= sw[i]) { break; }
        from = breakSizes[i];
    }
    return from;
}

template<auto Params>
void breakEven(std::string_view           name,
               std::string_view           source,
               std::span<std::byte const> all,
               std::uint32_t              overhead) {
    static_assert(onDmac<Params>);
    Column sw0{};
    Column sw16{};
    Column sw256{};
    Column hw{};
    for(std::size_t i = 0; i < breakSizes.size(); ++i) {
        auto const    data = opaque(all.first(breakSizes[i]));
        std::uint32_t c0{};
        std::uint32_t c16{};
        std::uint32_t c256{};
        std::uint32_t ch{};
        auto const    t0   = cyclesOf([&] { c0 = software<Params, 0>(data); }, overhead);
        auto const    t16  = cyclesOf([&] { c16 = software<Params, 16>(data); }, overhead);
        auto const    t256 = cyclesOf([&] { c256 = software<Params, 256>(data); }, overhead);
        auto const    th   = cyclesOf([&] { ch = dmac<Params>(data); }, overhead);
        sw0[i]             = t0.median;
        sw16[i]            = t16.median;
        sw256[i]           = t256.median;
        hw[i]              = th.median;
        bool const same    = c0 == c16 && c16 == c256 && c16 == ch;
        judge(same);
        UC_LOG_I("CRCBE|{}|{}|{} B|sw0={}|sw16={}|sw256={}|dmac={}|jitter={}|crc={:#x}|{}",
                 name,
                 source,
                 breakSizes[i],
                 t0.median,
                 t16.median,
                 t256.median,
                 th.median,
                 std::max({t0.spread, t16.spread, t256.spread, th.spread}),
                 c16,
                 verdict(same));
        if(!same) {
            UC_LOG_W("CRCBE|{}|{}|{} B|sw0={:#x}|sw256={:#x}|dmac={:#x}",
                     name,
                     source,
                     breakSizes[i],
                     c0,
                     c256,
                     ch);
        }
        settle();
    }
    UC_LOG_I("CRCBE|BREAK|{}|{}|dmac from: sw0 {} B, sw16 {} B, sw256 {} B",
             name,
             source,
             firstFaster(hw, sw0),
             firstFaster(hw, sw16),
             firstFaster(hw, sw256));
    settle();
}

template<typename T>
[[gnu::noinline]] std::uint32_t calcWide(std::span<std::byte const> data) {
    auto const n = wholeBeats<T>(data);
    return Kvasir::DmaCrc::calcCrc<Kvasir::DmaCrc::CrcType::crc32>(Wide<T>{data.data()},
                                                                   Wide<T>{data.data() + n});
}

// what the pace costs: calcCrc's CRC-32 over the 4 KiB in RAM in byte, halfword and word beats
void wideCycles(std::uint32_t overhead) {
    auto const    data = opaque(std::span<std::byte const>{buffer});
    std::uint32_t c8{};
    std::uint32_t c16{};
    std::uint32_t c32{};
    auto const    t8   = cyclesOf([&] { c8 = calcWide<std::uint8_t>(data); }, overhead);
    auto const    t16  = cyclesOf([&] { c16 = calcWide<std::uint16_t>(data); }, overhead);
    auto const    t32  = cyclesOf([&] { c32 = calcWide<std::uint32_t>(data); }, overhead);
    bool const    same = c8 == c16 && c16 == c32;
    judge(same);
    UC_LOG_I("CRCBE|WIDE|crc32 calcCrc|ram|{} B|bytes={}|halfwords={}|words={}|crc={:#010x}|{}",
             data.size(),
             t8.median,
             t16.median,
             t32.median,
             c8,
             verdict(same));
    settle();
}
}   // namespace

int main() {
    using Did = Kvasir::Peripheral::DSU::Registers<>::DID;
    // DSU.DID.REVISION (DS60001507N 12.13, md l.5157): the die revision the errata sheet (DS80000748T) is read by
    constexpr std::string_view letters = "ABCDEFGHIJKLMNOP";
    auto const revision = static_cast<std::uint32_t>(get<0>(apply(read(Did::revision))));
    UC_LOG_I(
      "same51_bench crc on {}: the DMAC's CRC engine as the image's (Kvasir::DmaCrc::Dmac) vs "
      "Kvasir::Crc::Engine at {} Hz, die revision {}",
      HW::Board::name,
      HW::clockSpeedValue,
      letters.substr(revision & 0xFU, 1));

    buffer = flashData;
    settle(std::chrono::milliseconds{50});

    check<P::crc8Smbus>("CRC-8/SMBUS");
    check<P::crc8MaximDow>("CRC-8/MAXIM-DOW");
    check<P::crc8Nrsc5>("CRC-8/NRSC-5");
    check<P::crc8Htu21d>("CRC-8/HTU21D");
    check<P::crc7Mmc>("CRC-7/MMC");
    check<P::crc16Xmodem>("CRC-16/XMODEM");
    check<P::crc16Ibm3740>("CRC-16/IBM-3740");
    check<P::crc16Kermit>("CRC-16/KERMIT");
    check<P::crc16X25>("CRC-16/X-25");
    check<P::crc32IsoHdlc>("CRC-32/ISO-HDLC");
    check<P::crc32Bzip2>("CRC-32/BZIP2");
    check<P::crc32Mpeg2>("CRC-32/MPEG-2");
    check<P::crc32c>("CRC-32C");

    sizes<P::crc32IsoHdlc>("CRC-32/ISO-HDLC");
    sizes<P::crc16Xmodem>("CRC-16/XMODEM");
    sizes<P::crc16Ibm3740>("CRC-16/IBM-3740");

    busy();
    pace();

    calc("check", opaque(std::as_bytes(std::span{checkInput})));
    calc("4KiB", opaque(std::span<std::byte const>{buffer}));

    wide<std::uint16_t>("one word", opaque(std::span<std::byte const>{buffer}.first(4)));
    wide<std::uint32_t>("one word", opaque(std::span<std::byte const>{buffer}.first(4)));
    wide<std::uint16_t>("4KiB", opaque(std::span<std::byte const>{buffer}));
    wide<std::uint32_t>("4KiB", opaque(std::span<std::byte const>{buffer}));

    // the lines above first: the printer still reading them would share the bus with the timings
    settle(std::chrono::milliseconds{200});
    std::uint32_t const overhead = cyclesOf([] {}, 0).median;
    UC_LOG_I(
      "CRCBE|{}|median of {}|measurement overhead {} cycles taken off|ram at {:#x}, flash at {:#x}",
      Cycles::name,
      repeats,
      overhead,
      std::bit_cast<std::uint32_t>(buffer.data()),
      std::bit_cast<std::uint32_t>(flashData.data()));
    settle();
    breakEven<P::crc32IsoHdlc>("CRC-32/ISO-HDLC", "ram", buffer, overhead);
    breakEven<P::crc32IsoHdlc>("CRC-32/ISO-HDLC", "flash", flashData, overhead);
    breakEven<P::crc16Ibm3740>("CRC-16/IBM-3740", "ram", buffer, overhead);
    breakEven<P::crc16Ibm3740>("CRC-16/IBM-3740", "flash", flashData, overhead);
    wideCycles(overhead);

    UC_LOG_I("CRC|DONE|ok={}|fail={}", ok, fail);

    Kvasir::Every<Clock> blink{std::chrono::milliseconds{500}};
    while(true) {
        if(blink.due()) { apply(toggle(HW::Board::led{})); }
        Startup::run<Kvasir::Hook::MainLoop>();
    }
}

template struct Kvasir::Startup::Start<Startup>;
