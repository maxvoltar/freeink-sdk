// Held gray checks shared by the SSD1677 and SSD2677 boards. Include after the drivers.
#pragma once
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include <vector>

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

static std::vector<Drive> pixelDrives(const EpdBus& bus, bool ssd1677, bool bottomUp, unsigned x, unsigned y) {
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
      const unsigned code = (*data)[(bottomUp ? 479 - y : y) * 200 + x / 4] >> (6 - x % 4 * 2) & 3;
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

struct HeldPanel {
  const char* name;
  bool ssd1677;
  int toBlack, light, dark;  // net frames of the base's black and of the two lifts
  bool bottomUp = true;      // SSD2677: the Sticky's row order
};

// Held gray frames: only pixels whose tone changes are driven.
template <class Driver>
static void testHeldGray(Driver& d, const HeldPanel& panel) {
  const bool ssd1677 = panel.ssd1677;
  const auto drives = [&](const EpdBus& bus, unsigned x, unsigned y) {
    return pixelDrives(bus, ssd1677, panel.bottomUp, x, y);
  };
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

  const int toWhite = -24, toBlack = panel.toBlack, light = panel.light, dark = panel.dark;
  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  assert(d.grayChangePercent(white.data(), white.data()) == 0);
  bus.clear();
  show(white, white);
  assert(bus.writes.empty() && "no change, no refresh");

  // Black and white alone take one pass.
  Bytes half = white;
  half[4000] = 0;
  show(half, half);
  assert(drives(bus, 0, 40).size() == 1 && drives(bus, 0, 40)[0].net == toBlack);

  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  show(a0, a1);
  bus.clear();
  show(b0, b1);
  for (unsigned i = 0; i < 16; ++i) {
    const unsigned from = i / 4, to = i % 4;
    const auto p = drives(bus, 8 + i * 3, 8);
    assert(p.size() == 2);
    if (from == to) {
      assert(!p[0].frames && !p[1].frames && "an unchanged tone is not driven");
      continue;
    }
    assert(p[0].net == (to == 3 ? toWhite : from == 3 ? toBlack : 4) && p[0].frames == std::abs(p[0].net));
    assert(p[1].net == (to == 1 ? light : to == 2 ? dark : 0));
  }
  for (const auto& p : drives(bus, 700, 400)) assert(!p.frames);

  // Solid parts that go from one ink tone to another are wiped: white, then black.
  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  show(s0, s1);
  bus.clear();
  show(t0, t1);
  for (unsigned i = 0; i < 16; ++i) {
    const unsigned from = i / 4, to = i % 4;
    const auto p = drives(bus, i * 32 + 12, 112);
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
        old = (*lastData(bus, 0x10))[(panel.bottomUp ? 479 - 112 : 112) * 200 + x / 4] >> (7 - x % 4 * 2) & 1;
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
  assert(drives(bus, 0, 0).size() == 2 && d.grayChangePercent(t0.data(), t1.data()) == 0);

  // A resync, a sleep or a new start leaves the tones unknown.
  d.requestResync(1);
  assert(d.grayChangePercent(t0.data(), t1.data()) == -1);
  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  d.deepSleep(bus);
  assert(d.grayChangePercent(white.data(), white.data()) == -1);
  d.begin(bus);
  assert(d.grayChangePercent(white.data(), white.data()) == -1);
  std::printf("%s: held grays passed\n", panel.name);
}
