// Metalio E-Ink 4 (SSD1677): held grays, and its two-step clean over them.
#include <esp_heap_caps.h>

#define private public
#include "FreeInkDisplay.h"
#include "src/driver/Ssd1677Driver.h"
#include "src/lut/Ssd1677Luts.h"
#undef private

#include "held_gray_check.h"

int main() {
  auto& d = static_cast<Ssd1677Driver&>(ssd1677Driver());
  testHeldGray(d, {"Metalio E-Ink 4", true, 17, -9, -6});

  // The clean goes to black first. Grays count as white there, so that they are driven.
  EpdBus bus;
  d.begin(bus);
  const Bytes white(48000, 0xFF);
  Bytes p0 = white, p1 = white;
  p0[0] = 0x0F;  // 2 px black, 2 light, 2 dark, 2 white
  p1[0] = 0x33;
  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  d.beginGrayscale(bus, p0.data(), GrayscaleMode::Held, RefreshMode::Fast, false);
  d.copyGrayscaleLsb(bus, p0.data());
  d.copyGrayscaleMsb(bus, p1.data());
  d.displayGray(bus, p0.data(), false, nullptr, true);
  bus.clear();
  d.display(bus, white.data(), nullptr, RefreshMode::Half, false);
  for (const auto& w : bus.writes) {
    if (w.command != 0x26) continue;
    assert(w.bytes[0] == 0x3F && w.bytes[1] == 0xFF);
    break;
  }
  assert(d.grayChangePercent(white.data(), white.data()) == 0);
  std::puts("Metalio E-Ink 4: clean over held grays passed");
}
