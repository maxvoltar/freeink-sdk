// M5 Paper Mono: menu frames with its one gray drive only the pixels that change.
#include <esp_heap_caps.h>

#include <cassert>
#include <cstdio>
#include <vector>

#define private public
#include "src/driver/PaperMonoDriver.h"
#undef private

using namespace freeink;
using Bytes = std::vector<uint8_t>;

static unsigned activations(const EpdBus& bus) {
  unsigned n = 0;
  for (const auto& w : bus.writes) n += w.command == 0x20;
  return n;
}
static const Bytes& plane(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command) return i->bytes;
  assert(false);
  return bus.writes.front().bytes;
}
static unsigned driven(const EpdBus& bus) {
  unsigned n = 0;
  const Bytes &a = plane(bus, 0x24), &b = plane(bus, 0x26);
  for (size_t i = 0; i < a.size(); ++i) n += __builtin_popcount(a[i] | b[i]);
  return n;
}

int main() {
  PaperMonoDriver d;
  EpdBus bus;
  d.begin(bus);
  const Bytes none(48000, 0);
  Bytes base(48000, 0xFF), gray(48000, 0);
  const auto show = [&](RefreshMode mode) {
    bus.clear();
    d.displayGrayscaleBase(bus, base.data(), mode, false);
    d.copyGrayscaleLsb(bus, none.data());
    d.copyGrayscaleMsb(bus, gray.data());
    d.displayGray(bus, base.data(), false, nullptr, false);
    d.cleanupGrayscaleBuffers(bus, base.data());
  };
  base[100] = 0x0F;  // 4 px black, of which 2 become gray
  gray[100] = 0x30;

  // The first frame after a start cleans in black and white, then adds the gray.
  assert(d._bootCleanPaints > 0);
  show(RefreshMode::Full);
  assert(activations(bus) >= 2 && driven(bus) == 2);
  assert(d._glassNonWhite[100] == 0xF0 && d._glassBlack[100] == 0xC0);

  // The same frame again is not drawn. A change drives its own pixels only.
  show(RefreshMode::Fast);
  assert(activations(bus) == 0);
  base[200] = 0x7F;
  show(RefreshMode::Fast);
  assert(activations(bus) == 1 && driven(bus) == 1);
  gray[100] = 0;  // gray to black
  show(RefreshMode::Fast);
  assert(activations(bus) == 1 && driven(bus) == 2 && d._glassBlack[100] == 0xF0);

  // A picture or a sleep screen (not a fast frame) and a book page drive all their ink.
  show(RefreshMode::Half);
  assert(activations(bus) == 0);
  gray[100] = 0x10;
  show(RefreshMode::Half);
  assert(activations(bus) == 1 && driven(bus) == 5);
  d.setReaderRefresh(true);
  gray[100] = 0x30;
  show(RefreshMode::Fast);
  assert(activations(bus) == 1 && driven(bus) == 5);
  std::puts("Paper Mono: menu frames in one gray passed");
}
