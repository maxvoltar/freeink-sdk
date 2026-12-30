// Seeed Sticky with the SSD2677 panel: CMD 0x70 probe, stock init table, OTP
// waveform latch per mode, full refresh old == new, rows bottom-to-top, fast
// refresh keeping the rails on.
#include <SPI.h>  // stub: counts shared-bus restarts
#include <esp_heap_caps.h>

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include <vector>
#define private public
#include "FreeInkDisplay.h"
#include "src/driver/Ssd1677Driver.h"
#include "src/driver/Ssd2677Driver.h"
#include "src/lut/Ssd1677Luts.h"
#include "src/lut/Ssd2677Luts.h"
#undef private

using namespace freeink;
using Bytes = std::vector<uint8_t>;

static const Bytes* lastData(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command) return &i->bytes;
  return nullptr;
}

static int count(const EpdBus& bus, uint8_t command) {
  int n = 0;
  for (const auto& w : bus.writes) n += w.command == command;
  return n;
}

// The drive a pixel gets in each pass: net frames to black (+) or white (-),
// and all driven frames, read back from the uploaded table and the planes.
struct Drive { int net = 0, frames = 0; };

static std::vector<Drive> pixelDrives(const EpdBus& bus, bool ssd1677, unsigned x, unsigned y) {
  bool lutRefresh = false;  // SSD1677: not a power-on
  const Bytes* lut = nullptr;
  const Bytes *red = nullptr, *bw = nullptr, *data = nullptr;
  std::vector<Drive> drives;
  for (const auto& w : bus.writes) {
    if (w.command == (ssd1677 ? 0x32 : 0x20)) lut = &w.bytes;
    if (w.command == 0x26) red = &w.bytes;
    if (w.command == 0x24) bw = &w.bytes;
    if (w.command == 0x10) data = &w.bytes;
    if (w.command == 0x22) lutRefresh = w.bytes == Bytes({0xCC});
    if (w.command != (ssd1677 ? 0x20 : 0x12) || (ssd1677 && !lutRefresh)) continue;
    Drive d;
    const auto add = [&d](int sign, int frames) { d.net += sign * frames; d.frames += sign ? frames : 0; };
    if (ssd1677) {
      const size_t at = y * 100 + x / 8;  // rows are streamed top first
      const auto bit = [&](const Bytes* p) { return (*p)[at] >> (7 - x % 8) & 1; };
      const unsigned row = bit(red) * 2 + bit(bw);
      for (unsigned g = 0; g < 10; ++g)
        for (unsigned p = 0; p < 4; ++p) {
          const unsigned level = (*lut)[row * 10 + g] >> (6 - p * 2) & 3;
          add(level == 1 ? 1 : level == 2 ? -1 : 0, (*lut)[50 + g * 5 + p] * ((*lut)[50 + g * 5 + 4] + 1));
        }
    } else {
      const unsigned code = (*data)[(479 - y) * 200 + x / 4] >> (6 - x % 4 * 2) & 3;
      const auto count6 = [](uint8_t raw) {
        const uint8_t v = ~raw;
        return (v >> 4 & 1) | (v >> 7 & 1) << 1 | (v >> 6 & 1) << 2 | (v >> 1 & 1) << 3 | (v & 1) << 4 | (v >> 3 & 1) << 5;
      };
      for (unsigned g = 0; g < 8; ++g) {
        const uint8_t* e = lut->data() + 7 + (code + 1) * 88 + g * 11;
        for (unsigned p = 0; p < 8; ++p) {
          static constexpr int white[] = {5, 3, 1, 7}, black[] = {2, 0, 6, 4};
          const uint8_t level = ~e[1 + p / 4];
          add((level >> black[p % 4] & 1) - (level >> white[p % 4] & 1), count6(e[3 + p]) * count6(e[0]));
        }
      }
    }
    drives.push_back(d);
  }
  return drives;
}

// Held gray frames: only pixels whose tone changes are driven.
template <class Driver>
static void testHeldGray(Driver& d, bool ssd1677) {
  EpdBus bus;
  d.begin(bus);
  assert(d.grayscaleCapabilities(GrayscaleMode::Held).encoding == GrayscaleEncoding::AbsolutePlanes);
  assert(!d.grayscaleCapabilities(GrayscaleMode::Direct).supported());
  const auto show = [&](const Bytes& p0, const Bytes& p1) {
    d.beginGrayscale(bus, p0.data(), GrayscaleMode::Held, RefreshMode::Fast, false);
    d.copyGrayscaleLsb(bus, p0.data());
    d.copyGrayscaleMsb(bus, p1.data());
    d.displayGray(bus, p0.data(), false, nullptr, true);
  };
  // Tones as (plane0, plane1): 0 black, 1 light, 2 dark, 3 white.
  const auto set = [](Bytes& p0, Bytes& p1, unsigned x, unsigned y, unsigned tone) {
    const uint8_t bit = 0x80 >> (x % 8);
    uint8_t &a = p0[y * 100 + x / 8], &b = p1[y * 100 + x / 8];
    a = tone & 2 ? a | bit : a & ~bit;
    b = tone & 1 ? b | bit : b & ~bit;
  };
  const Bytes white(48000, 0xFF);
  // Row 8: the 16 (old, new) pairs as single pixels. From row 100: the same as solid blocks.
  Bytes a0 = white, a1 = white, b0 = white, b1 = white, s0 = white, s1 = white, t0 = white, t1 = white;
  for (unsigned i = 0; i < 16; ++i) {
    set(a0, a1, 8 + i * 3, 8, i / 4);
    set(b0, b1, 8 + i * 3, 8, i % 4);
    for (unsigned y = 100; y < 124; ++y)
      for (unsigned x = 0; x < 24; ++x) {
        set(s0, s1, i * 32 + x, y, i / 4);
        set(t0, t1, i * 32 + x, y, i % 4);
      }
  }

  // Unknown tones: nothing may be drawn.
  assert(d.grayChangePercent(a0.data(), a1.data()) == -1);
  bus.clear();
  show(a0, a1);
  assert(count(bus, ssd1677 ? 0x20 : 0x12) == 0);

  const int toWhite = -24, toBlack = ssd1677 ? 17 : 24;
  const int light = ssd1677 ? -9 : -4, dark = ssd1677 ? -6 : -3;
  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  assert(d.grayChangePercent(white.data(), white.data()) == 0);
  bus.clear();
  show(white, white);
  assert(bus.writes.empty() && "no change, no refresh");

  // Black and white alone take one pass.
  Bytes half = white;
  half[4000] = 0;
  show(half, half);
  assert(pixelDrives(bus, ssd1677, 0, 40).size() == 1 && pixelDrives(bus, ssd1677, 0, 40)[0].net == toBlack);

  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  show(a0, a1);
  bus.clear();
  show(b0, b1);
  for (unsigned i = 0; i < 16; ++i) {
    const unsigned from = i / 4, to = i % 4;
    const auto p = pixelDrives(bus, ssd1677, 8 + i * 3, 8);
    assert(p.size() == 2);
    if (from == to) {
      assert(!p[0].frames && !p[1].frames && "an unchanged tone is not driven");
      continue;
    }
    assert(p[0].net == (to == 3 ? toWhite : from == 3 ? toBlack : 4) && p[0].frames == std::abs(p[0].net));
    assert(p[1].net == (to == 1 ? light : to == 2 ? dark : 0));
  }
  for (const auto& p : pixelDrives(bus, ssd1677, 700, 400)) assert(!p.frames);

  // Solid parts that go from one ink tone to another are wiped: white, then black.
  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  show(s0, s1);
  bus.clear();
  show(t0, t1);
  for (unsigned i = 0; i < 16; ++i) {
    const unsigned from = i / 4, to = i % 4;
    const auto p = pixelDrives(bus, ssd1677, i * 32 + 12, 112);
    assert(p.size() == 2);
    if (from == to) {
      assert(!p[0].frames && !p[1].frames);
      continue;
    }
    const bool wiped = from != 3 && to != 3;
    assert(p[0].net == (wiped ? toWhite + toBlack : to == 3 ? toWhite : toBlack));
    assert(p[0].frames == (wiped ? toBlack - toWhite : std::abs(p[0].net)));
    assert(p[1].net == (to == 1 ? light : to == 2 ? dark : 0));
  }
  // The driver ends on the frame's black and white base, grays as black.
  Bytes base(48000);
  for (size_t i = 0; i < base.size(); ++i) base[i] = t0[i] & t1[i];
  if constexpr (std::is_same_v<Driver, Ssd1677Driver>) {
    assert(*lastData(bus, 0x24) == base && *lastData(bus, 0x26) == base);
  } else {
    assert(!memcmp(d._old, base.data(), base.size()) && d._grayPending);
  }

  // A black and white frame over grays drives every gray, also one that turns black.
  // The old plane is its complement there.
  const Bytes black(48000, 0);
  for (const Bytes* target : {&black, &white}) {
    d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
    show(t0, t1);
    bus.clear();
    d.display(bus, target->data(), nullptr, RefreshMode::Fast, false);
    const unsigned now = target == &white;
    for (unsigned i = 0; i < 16; ++i) {
      const unsigned tone = i % 4, x = i * 32 + 12;
      unsigned old;
      if (ssd1677) {
        const Bytes* red = nullptr;  // the plane at the refresh, before the baseline is written again
        for (const auto& w : bus.writes) {
          if (w.command == 0x26) red = &w.bytes;
          if (w.command == 0x20) break;
        }
        old = (*red)[112 * 100 + x / 8] >> (7 - x % 8) & 1;
      } else {
        old = (*lastData(bus, 0x10))[(479 - 112) * 200 + x / 4] >> (7 - x % 4 * 2) & 1;
      }
      assert(old == (tone == 0 ? 0u : tone == 3 ? 1u : 1 - now));
    }
  }
  assert(d.grayChangePercent(white.data(), white.data()) == 0);

  // A menu over a book page keeps the page's tones known.
  d.setReaderRefresh(true);
  Bytes lsb(48000, 0), msb(48000, 0), page = white;
  page[0] = 0x1F;
  lsb[0] = 0x18;
  msb[0] = 0x08;
  d.beginGrayscale(bus, page.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
  d.copyGrayscaleLsb(bus, lsb.data());
  d.copyGrayscaleMsb(bus, msb.data());
  d.displayGray(bus, page.data(), false, nullptr, false);
  d.cleanupGrayscaleBuffers(bus, page.data());
  d.setReaderRefresh(false);
  assert(d.grayChangePercent(t0.data(), t1.data()) > 0);
  bus.clear();
  show(t0, t1);
  assert(pixelDrives(bus, ssd1677, 0, 0).size() == 2 && d.grayChangePercent(t0.data(), t1.data()) == 0);

  // A resync, a sleep or a new start leaves the tones unknown.
  d.requestResync(1);
  assert(d.grayChangePercent(t0.data(), t1.data()) == -1);
  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  d.deepSleep(bus);
  assert(d.grayChangePercent(white.data(), white.data()) == -1);
  d.begin(bus);
  assert(d.grayChangePercent(white.data(), white.data()) == -1);
  printf("Sticky %s: held grays passed\n", ssd1677 ? "SSD1677" : "SSD2677");
}

int main(int argc, char** argv) {
  const bool originalPanel = argc > 1 && !strcmp(argv[1], "ssd1677");
  // An SSD2677 answers CMD 0x70 with 0x07 first; the probe restarts the shared
  // SPI bus on its existing pins (incl. the SD card's MISO) afterwards.
  static const uint8_t rev[3] = {0x07, 0x01, 0x01};
  if (!originalPanel) memcpy(fakePanelRev, rev, 3);
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  assert(display.getControllerName() == nullptr && fakePanelCommand == -1 && fakeSpiRestarts == 0);
  display.selectDriver();
  const char* expected = originalPanel ? "SSD1677" : "SSD2677";
  assert(!strcmp(display.getControllerName(), expected));
  assert(fakePanelCommand == 0x70 && fakeSpiRestarts == 1);
  // The board profile still says SSD1677; diagnostics must follow the selected driver.
  assert(BoardConfig::ACTIVE.displayController == BoardConfig::DisplayController::SSD1677);
  assert(!strcmp(display.getControllerName(), expected) && fakeSpiRestarts == 1);
  if (argc > 1 && !strcmp(argv[argc - 1], "held")) {
    if (originalPanel) testHeldGray(static_cast<Ssd1677Driver&>(ssd1677Driver()), true);
    else testHeldGray(static_cast<Ssd2677Driver&>(ssd2677Driver()), false);
    return 0;
  }
  if (originalPanel && argc > 2) {
    // Reader pages take one combined activation with the Sticky text table.
    auto& d = static_cast<Ssd1677Driver&>(ssd1677Driver());
    EpdBus bus;
    d.begin(bus);
    Bytes base(48000, 0xFF), lsb(48000, 0), msb(48000, 0);
    base[0] = 0x1F;
    lsb[0] = 0x18;
    msb[0] = 0x08;
    d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
    d.setReaderRefresh(true);
    assert(d.grayscaleCapabilities(GrayscaleMode::Overlay).base == GrayscaleBase::Combined);
    bus.clear();
    d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
    d.copyGrayscaleLsb(bus, lsb.data());
    d.copyGrayscaleMsb(bus, msb.data());
    assert(bus.writes.empty());
    d.displayGray(bus, base.data(), true, nullptr, false);
    assert(*lastData(bus, 0x32) == Bytes(lut_sticky_text, lut_sticky_text + 105));
    assert(*lastData(bus, 0x2C) == Bytes({lut_sticky_text[109]}) && d._textAa.onPanel() && !d._isScreenOn);
    d.cleanupGrayscaleBuffers(bus, base.data());
    d.setReaderRefresh(false);
    bus.clear();
    d.display(bus, base.data(), nullptr, RefreshMode::Fast, false);
    assert(*lastData(bus, 0x22) == Bytes({0xFF}) && "back to the vendor partial sequence");
    std::puts("Sticky SSD1677: one-pass text AA passed");
    return 0;
  }
  if (originalPanel) {
    std::puts("Sticky SSD1677: detected controller identity passed");
    return 0;
  }
  assert(stickyHasSsd2677());

  auto& s = ssd2677Driver();
  assert(s.busyPolarity() == BusyPolarity::ActiveLowReady);

  EpdBus bus;
  fakeHeapCapsFail = argc > 1 && !strcmp(argv[1], "no-old-plane");
  s.begin(bus);
  if (argc > 1 && !strcmp(argv[1], "textaa")) {
    auto& t = static_cast<Ssd2677Driver&>(s);
    Bytes base(48000, 0xFF), lsb(48000, 0), msb(48000, 0), next(48000, 0xFF);
    const size_t row0 = 479 * 200;  // rows go out bottom-to-top
    base[0] = 0x1F;  // 3 px black
    lsb[0] = 0x18;   // then 2 px gray
    msb[0] = 0x08;
    t.display(bus, base.data(), nullptr, RefreshMode::Full, false);
    t.display(bus, base.data(), nullptr, RefreshMode::Fast, false);  // leaves an OTP waveform latched
    t.setReaderRefresh(true);
    assert(t.grayscaleCapabilities(GrayscaleMode::Overlay).base == GrayscaleBase::Combined);
    for (int page = 0; page < 2; ++page) {
      bus.clear();
      t.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
      t.copyGrayscaleLsb(bus, lsb.data());
      t.copyGrayscaleMsb(bus, msb.data());
      assert(bus.writes.empty() && "no separate B/W base");
      t.displayGray(bus, base.data(), false, nullptr, false);
      // Reset + init only when an OTP waveform was latched; never an OTP latch here.
      assert(count(bus, 0x00) == (page == 0) && count(bus, 0xE6) == 0 && count(bus, 0x12) == 1);
      assert(*lastData(bus, 0x20) == Bytes(lut_picco_se0400_text, lut_picco_se0400_text + 535));
      assert(bus.writes.back().command == 0x02 && "text page powers off");
      // 3 px black (00), 2 px gray (01), 3 px white: driven (11) on the first
      // page, held (10) once the previous page left them white.
      const Bytes* data = lastData(bus, 0x10);
      const uint8_t white = page == 0 ? 0xFF : 0xAA;
      assert(data && (*data)[row0] == 0x01 && (*data)[row0 + 1] == (0x40 | (white & 0x3F)) && (*data)[0] == white);
    }
    t.cleanupGrayscaleBuffers(bus, base.data());
    t.setReaderRefresh(false);
    bus.clear();
    t.display(bus, next.data(), nullptr, RefreshMode::Fast, false);
    assert(count(bus, 0x00) == 1 && *lastData(bus, 0xE6) == Bytes({0x19}) && "re-init, then the OTP partial");
    const Bytes* data = lastData(bus, 0x10);
    assert(data && (*data)[row0] == 0x55 && (*data)[row0 + 1] == 0x7F && "black and gray both driven white");
    std::puts("Sticky SSD2677: one-pass text AA passed");
    return 0;
  }
  // Wait after reset, panel setting and the final E9 command, exactly once
  // each. A second wait after E9 looks for a new BUSY pulse for 100 ms even
  // though no command was sent. AA reinitializes twice per steady-state turn.
  assert(bus.busyWaitWriteCounts == std::vector<size_t>({0, 1, 10}));
  if (fakeHeapCapsFail) {
    assert(static_cast<Ssd2677Driver&>(s)._old == nullptr);
    // Both black and the following white frame must use the full waveform
    // when there is no previous plane for a differential update.
    for (uint8_t color : {uint8_t{0x00}, uint8_t{0xFF}}) {
      Bytes page(48000, color);
      bus.clear();
      s.display(bus, page.data(), nullptr, RefreshMode::Fast, false);
      assert(*lastData(bus, 0xE6) == Bytes({0xEE}));
      assert(*lastData(bus, 0x10) == Bytes(96000, color));
      assert(count(bus, 0x02) == 1 && "fallback powers off after full refresh");
    }
    std::puts("Sticky SSD2677: previous-plane allocation failure uses full refresh");
    return 0;
  }
  assert(*lastData(bus, 0x00) == Bytes({0x2F, 0x0E}));
  assert(*lastData(bus, 0x61) == Bytes({0x03, 0x20, 0x02, 0xA8}));
  assert(*lastData(bus, 0x30) == Bytes({0x08}) && *lastData(bus, 0xE9) == Bytes({0x01}));
  assert(count(bus, 0x83) == 0 && count(bus, 0x20) == 0 && "no window, no LUT upload");

  // First paint is forced FULL: OTP full waveform latched, old == new, power off.
  Bytes page(48000, 0xFF);
  page[0] = 0x0F;  // row 0: left 4 px black, right 4 px white
  bus.clear();
  s.display(bus, page.data(), nullptr, RefreshMode::Fast, false);
  assert(*lastData(bus, 0xE0) == Bytes({0x12}) && *lastData(bus, 0xE6) == Bytes({0xEE}) && count(bus, 0xA5) == 1);
  assert(count(bus, 0x20) == 0);
  const Bytes* data = lastData(bus, 0x10);
  assert(data && data->size() == 96000);
  const size_t row0 = static_cast<size_t>(479) * 100 * 2;  // rows go bottom-to-top
  assert((*data)[row0] == 0x00 && (*data)[row0 + 1] == 0xFF && "full: (0,0)x4 then (1,1)x4");
  assert((*data)[0] == 0xFF && "the bottom row (white) is sent first");
  assert(*lastData(bus, 0x12) == Bytes({0x00}) && count(bus, 0x02) == 1 && "full powers off");

  // Fast: the waveform changes, so stock re-runs init before latching it; data
  // diffs against the retained old plane; the rails stay on.
  Bytes white(48000, 0xFF);
  bus.clear();
  s.display(bus, white.data(), nullptr, RefreshMode::Fast, false);
  assert(count(bus, 0x00) == 1 && "waveform change re-inits the panel");
  assert(*lastData(bus, 0xE6) == Bytes({0x19}));
  data = lastData(bus, 0x10);
  assert((*data)[row0] == 0x55 && (*data)[row0 + 1] == 0xFF && "fast: (old 0, new 1)x4 then (1,1)x4");
  assert(count(bus, 0x02) == 0 && "fast keeps the rails on");

  // Another fast frame: same waveform, no re-init.
  bus.clear();
  s.display(bus, white.data(), nullptr, RefreshMode::Fast, false);
  assert(count(bus, 0x00) == 0 && *lastData(bus, 0xE6) == Bytes({0x19}));

  // Absolute gray (stock gray4): no B/W base; the OTP gray waveform gets the
  // level index per pixel (00 black, 01 dark, 10 light, 11 white), then power
  // off; the next B/W frame is a full refresh.
  assert(s.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
  assert(!s.grayscaleCapabilities(GrayscaleMode::Direct).supported());
  Bytes lsb(48000, 0xFF), msb(48000, 0xFF);
  lsb[0] = 0x5F;  // px 0-3: black 0, dark 1, light 0, white 1
  msb[0] = 0x3F;  // px 0-3: black 0, dark 0, light 1, white 1
  bus.clear();
  s.beginGrayscale(bus, white.data(), GrayscaleMode::Absolute, RefreshMode::Fast, false);
  assert(bus.writes.empty() && "no base refresh");
  s.copyGrayscaleLsb(bus, lsb.data());
  s.copyGrayscaleMsb(bus, msb.data());
  assert(*lastData(bus, 0xE6) == Bytes({0xFA}));
  data = lastData(bus, 0x10);
  assert(data && (*data)[row0] == 0x1B && (*data)[row0 + 1] == 0xFF && "00 01 10 11 then white");
  s.displayGray(bus, white.data(), false, nullptr, true);
  assert(count(bus, 0x12) == 1 && bus.writes.back().command == 0x02 && "gray refresh powers off");
  bus.clear();
  s.display(bus, white.data(), nullptr, RefreshMode::Fast, false);
  assert(*lastData(bus, 0xE6) == Bytes({0xEE}) && "B/W after a gray image is a full refresh");

  // AA (overlay): the base re-inks black pixels using the fast OTP waveform, then the masks
  // (MSB high, LSB low, dark pixels LSB-only, like the Picco) are nudged gray with the uploaded AA
  // waveform; the next frame re-runs init before latching its OTP waveform.
  assert(s.grayscaleCapabilities(GrayscaleMode::Overlay).supported());
  Bytes lsbMask(48000, 0x00), msbMask(48000, 0x00);
  lsbMask[0] = 0xF0;  // px 0-3 dark
  msbMask[0] = 0xCC;  // px 0,1,4,5 gray
  // Top four pixels: B->B, B->W, W->B, W->W. Check the reversed panel row
  // independently from the blank row at the start of the transfer.
  page[0] = 0x3F;
  s.display(bus, page.data(), nullptr, RefreshMode::Fast, false);
  page[0] = 0x5F;
  bus.clear();
  s.beginGrayscale(bus, page.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
  assert(count(bus, 0x12) == 1 && *lastData(bus, 0xE6) == Bytes({0x19}) && "overlay base is a fast B/W refresh");
  data = lastData(bus, 0x10);
  assert(data && (*data)[row0] == 0x9B && (*data)[row0 + 1] == 0xFF && (*data)[0] == 0xFF);
  assert(count(bus, 0x02) == 0 && "fast overlay base keeps the rails on");
  bus.clear();
  s.copyGrayscaleLsb(bus, lsbMask.data());
  s.copyGrayscaleMsb(bus, msbMask.data());
  assert(bus.busyWaitWriteCounts == std::vector<size_t>({0, 1, 10}));
  assert(count(bus, 0x00) == 1 && count(bus, 0xE6) == 0 && *lastData(bus, 0xE0) == Bytes({0x10}) &&
         "masks go out after a fresh init, no OTP latch");
  data = lastData(bus, 0x10);
  assert(data && (*data)[row0] == 0x55 && (*data)[row0 + 1] == 0xA0 && "px (msb,lsb) = 01 01 01 01 | 10 10 00 00");
  s.displayGray(bus, white.data(), false, nullptr, false);
  const Bytes* lut = lastData(bus, 0x20);
  assert(lut && *lut == Bytes(lut_picco_se0400_gray, lut_picco_se0400_gray + 535));
  assert(count(bus, 0x12) == 1);
  bus.clear();
  s.display(bus, white.data(), nullptr, RefreshMode::Fast, false);
  assert(count(bus, 0x00) == 1 && *lastData(bus, 0xE6) == Bytes({0x19}) && "next frame re-inits after the AA LUT");
  data = lastData(bus, 0x10);
  assert(data && (*data)[row0] == 0x77 && "ordinary fast erase uses the actual retained base");
  // The next base still waits after reset/initialization, OTP latch and power
  // on, and still performs its refresh. Only the duplicate init wait is gone.
  assert(bus.busyWaitWriteCounts == std::vector<size_t>({0, 1, 10, 13, 15}));
  assert(bus.waits == 6);

  // Deep sleep: the rails are on after a fast frame, so they go off first.
  bus.clear();
  s.display(bus, white.data(), nullptr, RefreshMode::Fast, false);
  bus.clear();
  s.deepSleep(bus);
  assert(bus.writes.size() >= 2 && bus.writes.front().command == 0x02 && *lastData(bus, 0x07) == Bytes({0xA5}));
  std::printf("Sticky SSD2677: probe, init, OTP latch, packing, row order, power, gray4 and AA passed\n");
  return 0;
}
