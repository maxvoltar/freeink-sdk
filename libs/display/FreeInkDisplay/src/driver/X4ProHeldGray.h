#pragma once

#include <BoardConfig.h>

#include <cstdint>
#include <cstdlib>
#include <cstring>
#if defined(BOARD_HAS_PSRAM)
#include <esp_heap_caps.h>
#endif

#include "PanelDriver.h"
#include "X4ProTextAa.h"

namespace freeink {

// The tones on the glass, for held gray passes (GrayscaleMode::Held): a driver
// compares the new frame with them and drives only the pixels that change.
//
// Five planes in PSRAM: the shown frame and the one being uploaded, each as
// absolute plane0 and plane1 (black 00, dark 10, light 01, white 11), and the
// soft edges. The two pairs swap after a refresh.
class X4ProHeldGray {
 public:
  X4ProHeldGray() = default;
  ~X4ProHeldGray() { free(_planes); }
  X4ProHeldGray(const X4ProHeldGray&) = delete;
  X4ProHeldGray& operator=(const X4ProHeldGray&) = delete;

  // Without the memory there are no held passes, and hosts use the overlay path.
  void allocate(bool enabled, uint16_t widthBytes, uint16_t height) {
    _wb = widthBytes;
    _size = static_cast<uint32_t>(widthBytes) * height;
#if defined(BOARD_HAS_PSRAM)
    if (enabled && !_planes)
      _planes = static_cast<uint8_t*>(heap_caps_malloc(_size * 5, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
#endif
    (void)enabled;
    forget();
    cancel();
  }
  // Constant false in builds whose drivers have no held passes, so the rest compiles away there.
  bool ready() const {
#if FREEINK_HELD_GRAY
    return _planes != nullptr;
#else
    return false;
#endif
  }

  // Something else is about to be drawn: the shown pair no longer matches.
  void forget() { _shownValid = false; }
  bool known() const { return _shownValid; }

  // A held pass: begin(), stage() both planes, then complete().
  void begin() {
    _active = true;
    _staged = 0;
  }
  void cancel() { _active = false; }
  bool active() const { return ready() && _active; }
  bool complete() const { return _staged == 3; }
  void stage(unsigned plane, const uint8_t* data) {
    if (!data || !ready()) return;
    memcpy(next(plane), data, _size);
    _staged |= static_cast<uint8_t>(1u << plane);
  }

  // The staged planes have reached the glass in another way (Direct).
  void shown() {
    if (!ready()) return;
    memset(soft(), 0, _size);
    _shownFirst = !_shownFirst;
    _shownValid = true;
    _overPage = false;
  }
  // The glass shows this black and white frame.
  void showsFrame(const uint8_t* bw) {
    memset(soft(), 0, _size);
    memcpy(shownPlane(0), bw, _size);
    memcpy(shownPlane(1), bw, _size);
    _shownValid = true;
    _overPage = false;
  }
  // The glass shows this book page. Its soft edges count as ink, as in the frame
  // of a menu over it.
  void showsPage(const X4ProTextAa& page) {
    const uint8_t* const base = page.base();
    const uint8_t* const ink = page.ink();
    uint8_t* const edges = soft();
    uint8_t* const shown0 = shownPlane(0);
    for (uint32_t i = 0; i < _size; i++) {
      edges[i] = base[i] & ink[i];
      shown0[i] = static_cast<uint8_t>(~ink[i]);
    }
    memcpy(shownPlane(1), shown0, _size);
    _shownValid = _overPage = true;
  }

  // The glass shows a book page whose soft edges a separate pass drew: its black and
  // white base and a mask of the edges.
  void showsOverlay(const uint8_t* base, const uint8_t* edges) {
    for (uint32_t i = 0; i < _size; i++) shownPlane(0)[i] = static_cast<uint8_t>(base[i] & ~edges[i]);
    memcpy(shownPlane(1), shownPlane(0), _size);
    memcpy(soft(), edges, _size);
    _shownValid = true;
    _overPage = false;
  }

  // Share of the pixels whose tone differs from the shown frame, rounded up.
  int changePercent(const uint8_t* plane0, const uint8_t* plane1) const {
    uint32_t changed = 0;
    const uint8_t* const shown0 = shownPlane(0);
    const uint8_t* const shown1 = shownPlane(1);
    for (uint32_t i = 0; i < _size; i++) {
      const uint8_t d = static_cast<uint8_t>((shown0[i] ^ plane0[i]) | (shown1[i] ^ plane1[i]));
      if (d) changed += static_cast<uint32_t>(__builtin_popcount(d));
    }
    const uint32_t pixels = _size * 8;
    return static_cast<int>((changed * 100 + pixels - 1) / pixels);
  }

  // What a driver sends for the staged frame, one bit a pixel.
  //   Base0, Base1: (old, new) of the first waveform. (1,1) = not driven,
  //     (0,1) = to white, (1,0) = white to ink, (0,0) = one ink tone to another.
  //   Tone0, Tone1: the planes themselves, 0 where a pixel is not driven.
  //   Solid, NotWhite: (0,0) = not driven, (0,1) = gray, (1,0) = white, (1,1) = black.
  //   White: the black and white base, grays as black.
  //   Gray, Dark, Light: the pixels that become that tone, for overlay masks.
  enum class Bits : uint8_t { Base0, Base1, Tone0, Tone1, Solid, NotWhite, White, Gray, Dark, Light };

  // One row, starting at byte `at` of the frame.
  __attribute__((noinline)) void row(Bits bits, uint32_t at, uint8_t* out) const {
    const View v = view();
    for (uint32_t i = at; i < at + _wb; i++) {
      const uint8_t white = v.next0[i] & v.next1[i];
      uint8_t value = white;
      if (bits != Bits::White) {
        const uint8_t driven = v.driven(i);
        const uint8_t wasWhite = v.shown0[i] & v.shown1[i];
        switch (bits) {
          case Bits::Base0: value = static_cast<uint8_t>(~driven | ((wasWhite | v.soft[i]) & ~white)); break;
          case Bits::Base1: value = static_cast<uint8_t>(~driven | (white & ~wasWhite)); break;
          case Bits::Tone0: value = driven & v.next0[i]; break;
          case Bits::Tone1: value = driven & v.next1[i]; break;
          case Bits::Solid: value = static_cast<uint8_t>(driven & ~(v.next0[i] ^ v.next1[i])); break;
          case Bits::NotWhite: value = static_cast<uint8_t>(driven & ~white); break;
          case Bits::Gray: value = static_cast<uint8_t>(driven & (v.next0[i] ^ v.next1[i])); break;
          case Bits::Dark: value = static_cast<uint8_t>(driven & v.next0[i] & ~v.next1[i]); break;
          case Bits::Light: value = static_cast<uint8_t>(driven & ~v.next0[i] & v.next1[i]); break;
          case Bits::White: break;
        }
      }
      *out++ = value;
    }
  }

  struct Changes {
    bool any = false;
    bool grays = false;  // some changed pixel ends in a gray
    // Solid parts go from one ink tone to another: they need a base waveform that wipes
    // them first. A push to black alone leaves the old picture readable in them.
    bool wipe = false;
    // A gray area turns into the dots of a dimmed page. While the paper around a dot is
    // still being whitened, the dot comes out smaller than one on resting paper, and the
    // area stays visible in the dots. The base must end all its white before any black.
    // The same when a dithered picture (a book cover) replaces solid ink, such as a menu that closes.
    bool dots = false;
  };
  Changes changes() const {
    // Runs of 8 such pixels, in the whole frame. The soft edges of one letter make
    // hardly any, so a key press keeps the shorter frame.
    static constexpr uint32_t kWipeFrom = 16;
    // Bytes of dots, 1 pixel in 4 (GfxRenderer::veilDots in Kaft; at night the tiles turn
    // solid black, which is the wipe). Text makes a few by chance; one tile makes about 2000.
    static constexpr uint32_t kDotsFrom = 500;
    Changes out;
    uint32_t solid = 0, dotted = 0, dithered = 0;
    const View v = view();
    for (uint32_t i = 0; i < v.size; i++) {
      const uint8_t d = v.driven(i);
      if (!d) continue;
      out.any = true;
      out.grays |= (d & (v.next0[i] ^ v.next1[i])) != 0;
      const uint8_t white = static_cast<uint8_t>((v.shown0[i] & v.shown1[i]) | v.soft[i] | (v.next0[i] & v.next1[i]));
      const uint8_t ink = static_cast<uint8_t>(d & ~white);  // one ink tone to another
      solid += ink == 0xFF;
      const uint8_t dot = static_cast<uint8_t>(ink & ~(v.next0[i] | v.next1[i]));  // now black
      dotted += dot == 0x88 || dot == 0x22;
      dithered += ink && (repeats(v.next0[i]) || repeats(v.next1[i])) &&
                  !repeats(v.shown0[i]) && !repeats(v.shown1[i]);
    }
    out.wipe = solid >= kWipeFrom;
    out.dots = dotted >= kDotsFrom || dithered >= kDotsFrom;
    return out;
  }
  // The held pass is done. The next book page then holds what stays.
  void commit(X4ProTextAa& page) {
    const View v = view();
    uint8_t* const edges = soft();
    for (uint32_t i = 0; i < v.size; i++) edges[i] &= static_cast<uint8_t>(~v.driven(i));
    page.recordFrame(v.next0, v.next1, edges, _overPage);
    _shownFirst = !_shownFirst;
  }
  // For a black and white frame right after grays: does the glass hold any, and an old
  // plane that starts each gray, a page's soft edges included, opposite its target in fb
  // (null = all black), so that it is driven there.
  bool showsGrays() const {
    if (!ready() || !_shownValid) return false;
    for (uint32_t i = 0; i < _size; i++)
      if (shownPlane(0)[i] != shownPlane(1)[i]) return true;
    return false;
  }
  void oldRow(const uint8_t* fb, uint32_t offset, uint8_t* out) const {
    for (uint32_t i = 0; i < _wb; i++) {
      const uint8_t plane0 = shownPlane(0)[offset + i], plane1 = shownPlane(1)[offset + i];
      const uint8_t gray = static_cast<uint8_t>((plane0 ^ plane1) | soft()[offset + i]);
      out[i] = static_cast<uint8_t>((plane0 & plane1) | (fb ? ~fb[offset + i] & gray : gray));
    }
  }
  // The shown frame as its black and white base (grays as black) and a mask of its grays.
  void writeShown(uint8_t* base, uint8_t* gray) const {
    for (uint32_t i = 0; i < _size; i++) {
      const uint8_t plane0 = shownPlane(0)[i], plane1 = shownPlane(1)[i];
      base[i] = plane0 & plane1;
      gray[i] = static_cast<uint8_t>((plane0 ^ plane1) | soft()[i]);
    }
  }

 private:
  // The dither of a picture repeats every 4 pixels. Letters rarely do.
  static bool repeats(uint8_t bits) {
    const uint8_t half = bits & 0x0F;
    return half != 0 && half != 0x0F && half == bits >> 4;
  }

  uint8_t* shownPlane(unsigned plane) const { return _planes + _size * ((_shownFirst ? 0 : 2) + plane); }
  uint8_t* next(unsigned plane) const { return _planes + _size * ((_shownFirst ? 2 : 0) + plane); }
  // A book page's soft edges, recorded as black but still gray on the glass.
  uint8_t* soft() const { return _planes + _size * 4; }

  // The planes by address, so that loops over a frame do not work them out per byte.
  struct View {
    const uint8_t *shown0, *shown1, *next0, *next1, *soft;
    uint32_t size, wb;
    uint8_t changed(uint32_t i) const {
      return static_cast<uint8_t>((shown0[i] ^ next0[i]) | (shown1[i] ^ next1[i]));
    }
    // The pixels to drive. A soft edge stays as it is while nothing around it moves:
    // that is the page showing through. Next to a change it is under something new.
    // The side of a letter runs along the bytes, so the rows beside it count too.
    uint8_t driven(uint32_t i) const {
      const uint8_t d = changed(i);
      if (!soft[i]) return d;
      const bool near = d || (i >= wb && changed(i - wb)) || (i + wb < size && changed(i + wb)) ||
                        (i >= 2 * wb && changed(i - 2 * wb)) || (i + 2 * wb < size && changed(i + 2 * wb));
      return static_cast<uint8_t>(near ? d | soft[i] : 0);
    }
  };
  View view() const { return {shownPlane(0), shownPlane(1), next(0), next(1), soft(), _size, _wb}; }

  uint8_t* _planes = nullptr;
  uint32_t _size = 0;
  uint16_t _wb = 0;
  bool _shownFirst = true;   // which pair holds the shown frame
  bool _shownValid = false;  // the shown pair matches the glass
  bool _overPage = false;    // the shown frame started as a book page
  bool _active = false;
  uint8_t _staged = 0;
};

}  // namespace freeink
