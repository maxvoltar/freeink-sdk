#include "EpdiyDriver.h"

#include <BoardConfig.h>

#if FREEINK_DRIVER_EPDIY
#include "EpdiyJoin.h"

#include <MetalioPlusEpdBoard.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

// Use the firmware serial logger when available; IDF logs may use another console.
#if __has_include(<Logging.h>)
#include <Logging.h>
#else
#define LOG_INF ESP_LOGI
#define LOG_ERR ESP_LOGE
#endif

#include <algorithm>
#include <utility>
#include <atomic>
#include <cstring>

extern "C" {
#include <epd_display.h>
#include <epd_highlevel.h>
#include <epdiy.h>
#include <waveforms/my_waveform.h>
// EPDiy's built-in waveform that drives no pixel (epd_internals.h).
extern const EpdWaveform epdiy_NULL;
}
#endif

namespace freeink {

#if FREEINK_DRIVER_EPDIY
namespace {

constexpr const char* TAG = "epdiy_drv";

EpdiyHighlevelState g_hl;
bool g_started = false;
bool g_resyncPending = false;
// The glass still holds whatever was on it before begin() (the sleep cover, or
// the last frame before a restart), and a differential frame never drives the
// pixels that stay white. So the first frame after begin() drives every pixel
// whatever the wake reason; skipInitialResync() does not cancel it.
bool g_firstFrameAllPixels = false;
// True from begin() until a frame succeeds: the glass holds a frame this boot
// did not draw.
bool g_glassFromBeforeBoot = false;
// False after a failed draw: the glass then differs from the front buffer, so
// an unchanged next frame must still be drawn.
bool g_glassMatchesFront = false;
// True while the glass holds a Du frame's snapped black/white approximation
// of grey targets (the short DU table has no intermediate levels). The next
// 16-level request must then converge instead of skipping as "already shown";
// any successful whole-panel pass clears it, and with it the strict
// g_glassMatchesFront mismatch below.
bool g_grayApprox = false;
// A grayscale base staged by displayGrayscaleBase() and not drawn yet, and the
// refresh mode it asked for.
bool g_basePending = false;
RefreshMode g_baseMode = RefreshMode::Fast;

// The TPS65185 rails stay up this long after a frame, so frames in quick
// succession (typing, list scrolling) skip the ~85 ms power-up. EPDiy advises
// against holding VCOM on the glass, so the hold is kept short.
constexpr uint64_t kPowerHoldUs = 1000 * 1000;
// After a quick frame (quickNextFrame): the pauses inside a word are longer, and
// the frame that completes it comes 2 s later.
constexpr uint64_t kTypingPowerHoldUs = 3000 * 1000;
bool g_powered = false;
esp_timer_handle_t g_powerOffTimer = nullptr;
SemaphoreHandle_t g_powerLock = nullptr;

void powerOffLocked() {
  if (g_powerOffTimer) esp_timer_stop(g_powerOffTimer);
  if (g_powered) epd_poweroff();
  g_powered = false;
}

void powerOffTimerFired(void*) {
  // A frame in progress holds the lock and re-arms the timer when it ends.
  if (xSemaphoreTake(g_powerLock, 0) != pdTRUE) return;
  powerOffLocked();
  xSemaphoreGive(g_powerLock);
}

// One 1-bpp byte (MSB = leftmost pixel, set = white) as four 4-bpp bytes.
// EPDiy stores the even pixel in the low nibble.
uint32_t g_expand[256];

void buildExpandTable() {
  for (int b = 0; b < 256; ++b) {
    uint32_t out = 0;
    for (int pair = 0; pair < 4; ++pair) {
      const uint8_t even = (b & (0x80 >> (2 * pair))) ? 0x0F : 0x00;
      const uint8_t odd = (b & (0x40 >> (2 * pair))) ? 0xF0 : 0x00;
      out |= static_cast<uint32_t>(even | odd) << (8 * pair);
    }
    g_expand[b] = out;
  }
}

// True while the front buffer holds a quick frame that left pixels at their old
// tone (deferSlowPixels). Every new frame starts by clearing it.
std::atomic<bool> g_slowPixelsLeft{false};
// The 16-level image being planned follows such a quick frame.
bool g_afterQuickFrame = false;
// The next pass leaves out the top-up for pixels that stay white or black: the
// quick frame before it gave one. Set by planGray16(), used up by drawFront().
bool g_skipTopUps = false;

// Returns how many 8-pixel groups differ from the frame EPDiy last drew. The
// front buffer still holds that frame until it is overwritten here.
uint32_t expandFrame(const uint8_t* fb, bool inverted = false) {
  const PanelGeometry geom = epdiyDriver().geometry();
  auto* front = reinterpret_cast<uint32_t*>(epd_hl_get_framebuffer(&g_hl));
  const uint32_t total = geom.bufferSize;
  uint32_t changed = 0;
  g_slowPixelsLeft = false;
  for (uint32_t i = 0; i < total; ++i) {
    const uint32_t next = g_expand[fb[i] ^ (inverted ? 0xFF : 0)];
    changed += front[i] != next;
    front[i] = next;
  }
  return changed;
}

// Overlay grey levels on EPDiy's 0 (black) .. 15 (white) scale, and the two
// 1-bpp selector planes the facade sends (PSRAM, allocated on first use).
// A flatbed scan of a 16-level ramp drawn with MY_WAVEFORM's GC16 put level 3
// at about 22% of the way from black to the paper, 5 at 40%, 7 at 62% and 10 at
// 86%. With 0x5/0xA the light grey nearly matched the paper and text looked
// aliased. 3 and 5 are slightly bold; 4 and 7 would split the range evenly, but
// the difference needs a magnifier.
constexpr uint8_t kGrayDark = 0x3;
constexpr uint8_t kGrayLight = 0x5;
// Pictures (setOverlayFullTone): their two grays are dithered for a third and
// two thirds of the way from black to the paper, which the scan puts at levels
// 4 and 8. Text's 3 and 5 leave a picture dark, with nothing between 40% and
// the paper.
constexpr uint8_t kPictureDark = 0x4;
constexpr uint8_t kPictureLight = 0x8;
bool g_pictureTones = false;
uint8_t* g_lsb = nullptr;
uint8_t* g_msb = nullptr;

uint8_t* planeBuffer(GrayPlane plane) {
  uint8_t*& buf = plane == GrayPlane::Lsb ? g_lsb : g_msb;
  if (!buf) {
    buf = static_cast<uint8_t*>(heap_caps_calloc(epdiyDriver().geometry().bufferSize, 1, MALLOC_CAP_SPIRAM));
    if (!buf) LOG_ERR(TAG, "grey plane allocation failed");
  }
  return buf;
}

// Paint the planes' grey pixels over the B/W base the last display() left in
// the front buffer. The facade's framebuffer holds the last plane by now, not
// the page (see LgfxEpdDriver's overlayCanvasGray), so it is not used.
// Returns false when the planes select no pixel.
bool overlayGray() {
  if (!g_lsb || !g_msb) return false;
  bool any = false;
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = epdiyDriver().geometry().bufferSize;
  const uint8_t dark = g_pictureTones ? kPictureDark : kGrayDark;
  const uint8_t light = g_pictureTones ? kPictureLight : kGrayLight;
  for (uint32_t i = 0; i < total; ++i) {
    const uint8_t l = g_lsb[i];
    const uint8_t m = g_msb[i];
    if ((l | m) == 0) continue;
    any = true;
    uint8_t* px = front + i * 4;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      const uint8_t mask = 0x80 >> bit;
      if (((l | m) & mask) == 0) continue;
      const uint8_t level = (m & mask) && !(l & mask) ? light : dark;
      uint8_t& pair = px[bit / 2];
      pair = (bit & 1) ? static_cast<uint8_t>((pair & 0x0F) | (level << 4)) : static_cast<uint8_t>((pair & 0xF0) | level);
    }
  }
  return any;
}

// A 16-level image's ink (0 white .. 15 darkest, even steps) to the waveform
// level that shows it, interpolated from the ramp scan above (levels 3/5/7/10
// at 22/40/62/86% of the way from black to the paper).
constexpr uint8_t kInkLevel[16] = {15, 13, 10, 9, 8, 8, 7, 6, 6, 5, 4, 4, 3, 2, 1, 0};

// Changed 8-pixel groups at or below this fraction of the panel take the DU
// small-change pass; larger changes keep the whole-panel passes, where DU
// left ghosts.
constexpr uint32_t kLargeChangeDivisor = 4;

// 16-level images are drawn with the calibration table (setGray16Levels),
// built from these numbers.
bool g_tuned = false;
uint8_t g_tunedPaths[16][3] = {};
// The glass holds ink from an every-pixel pass of the built-in table. It is
// driven deeper than the calibration table's clearing reaches, so the next
// calibrated frame starts from a clear.
bool g_deepInk = false;
// The glass holds a frame of a built-in table (every pixel or changed pixels);
// its ink is deeper than the calibration table's clearing reaches.
bool g_builtinInk = false;

#ifdef MY_WAVEFORM_HAS_TUNED
// The calibration table clears every changed pixel to white before drawing it.
// For a black pixel turning into a gray that is itself drawn black first, that
// shows the old ink twice: gone, back, then gray. Such a pixel only needs the
// gray's pull. Rewrites those transitions in the table just built.
void pullBlackToGray(const my_tuned_level_t (&levels)[16]) {
  const EpdWaveformPhases* table = my_waveform_tuned()->mode_data[0]->range_data[0];
  // Built in PSRAM by my_waveform_tuned_set(); epdiy only hands it out const.
  uint8_t* luts = const_cast<uint8_t*>(table->luts);
  // [phase][to][from / 4], two bits per source level, black (0) in the top two.
  const auto fromBlack = [luts](int phase, int to) -> uint8_t& { return luts[phase * 64 + to * 4]; };
  constexpr uint8_t kWhitePush = 0x80;
  // The clearing stage ends with the last white push of black to white.
  int clearEnd = table->phases;
  while (clearEnd > 0 && (fromBlack(clearEnd - 1, 15) & 0xC0) != kWhitePush) --clearEnd;
  for (int to = 1; to < 15; ++to) {
    const int pull = levels[to].pull;
    if (pull == 0 || pull > clearEnd || levels[to].black < levels[0].black) continue;
    for (int f = 0; f < table->phases; ++f) {
      const bool push = f >= clearEnd - pull && f < clearEnd;
      fromBlack(f, to) = static_cast<uint8_t>((fromBlack(f, to) & 0x3F) | (push ? kWhitePush : 0));
    }
  }
}

// The calibration table gives a pixel that stays black a top-up in every frame.
// Over the frames of a menu opening and closing, that makes the text it only
// dimmed heavier than the text it covered, which is drawn once. White gets one
// too. This takes a top-up out of the table for one draw; endHeldTopUp() puts it back.
constexpr int kMaxTunedPhases = 64;  // MY_TUNED_MAX_PHASES

struct TopUp {
  uint8_t offset;  // of the table's [to][from / 4] byte within a phase
  uint8_t mask;    // of [from] in that byte
};
constexpr TopUp kBlackTopUp = {0, 0xC0};
constexpr TopUp kWhiteTopUp = {15 * 4 + 3, 0x03};

struct HeldTopUp {
  bool active = false;
  uint8_t steps[kMaxTunedPhases];
};

void beginHeldTopUp(HeldTopUp& held, const TopUp& topUp) {
  const EpdWaveformPhases* table = my_waveform_tuned()->mode_data[0]->range_data[0];
  if (table->phases > kMaxTunedPhases) return;
  // Built in PSRAM by my_waveform_tuned_set(); epdiy only hands it out const.
  uint8_t* luts = const_cast<uint8_t*>(table->luts);
  for (int f = 0; f < table->phases; ++f) {
    uint8_t& steps = luts[f * 64 + topUp.offset];
    held.steps[f] = steps;
    steps &= static_cast<uint8_t>(~topUp.mask);
  }
  held.active = true;
}

// The pairs that the table still drives after its clearing stage.
struct SlowPairs {
  int8_t last[16][16];  // the last phase that drives each [to][from] pair, -1 = none
  int firstStage = -1;
  SlowPairs() {
    const EpdWaveformPhases* table = my_waveform_tuned()->mode_data[0]->range_data[0];
    for (int to = 0; to < 16; ++to) {
      for (int from = 0; from < 16; ++from) {
        last[to][from] = -1;
        for (int f = table->phases - 1; f >= 0; --f) {
          if ((table->luts[f * 64 + to * 4 + from / 4] >> (6 - 2 * (from % 4))) & 3) {
            last[to][from] = static_cast<int8_t>(f);
            break;
          }
        }
        if ((from == 15 || to == 15 || to == 0) && last[to][from] > firstStage) firstStage = last[to][from];
      }
    }
  }
  bool operator()(const int to, const int from) const { return last[to][from] > firstStage; }
};

uint32_t maxSlowPixels() {
  // Tune here: a 64th of the panel. A key press has a few hundred such pixels.
  constexpr uint32_t kMaxDeferredDivisor = 64;
  return static_cast<uint32_t>(epd_width()) * epd_height() / kMaxDeferredDivisor;
}

// Quick frames. The table draws a pixel that starts or ends white, or ends
// black, inside its clearing stage; only a change to a gray from another gray,
// or from black to some grays, needs the second stage, which doubles the frame.
// A quick frame leaves those few pixels (soft edges) at the tone they have: EPDiy then drops the second
// stage, and every pixel it does draw gets its usual pushes. The front buffer
// keeps the gray that is on the glass, so the next ordinary frame draws them.
// Returns false, with nothing changed, when more than a sliver would wait.
bool deferSlowPixels() {
  const SlowPairs isSlow;
  uint8_t* const front = g_hl.front_fb;
  const uint8_t* const back = g_hl.back_fb;
  const uint32_t bytes = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
  const uint32_t limit = maxSlowPixels();
  uint32_t slow = 0;
  const auto eachSlow = [&](const auto& visit) {
    for (uint32_t i = 0; i < bytes; i += 4) {
      uint32_t a, b;
      memcpy(&a, front + i, 4);
      memcpy(&b, back + i, 4);
      if (a == b) continue;
      for (uint32_t k = i; k < i + 4; ++k) {
        const uint8_t to = front[k], from = back[k];
        if (isSlow(to & 0x0F, from & 0x0F)) visit(k, 0x0F);
        if (isSlow(to >> 4, from >> 4)) visit(k, 0xF0);
      }
      if (slow > limit) return;
    }
  };
  eachSlow([&](uint32_t, uint8_t) { ++slow; });
  if (slow > limit) return false;
  if (slow > 0) {
    eachSlow([&](const uint32_t k, const uint8_t mask) {
      front[k] = static_cast<uint8_t>((front[k] & ~mask) | (back[k] & mask));
    });
  }
  g_slowPixelsLeft = slow > 0;
  return true;
}

void endHeldTopUp(const HeldTopUp& held, const TopUp& topUp) {
  if (!held.active) return;
  const EpdWaveformPhases* table = my_waveform_tuned()->mode_data[0]->range_data[0];
  uint8_t* luts = const_cast<uint8_t*>(table->luts);
  for (int f = 0; f < table->phases; ++f) luts[f * 64 + topUp.offset] = held.steps[f];
}
#endif

// Map a 16-level image into EPDiy's front buffer (see displayGray16Image),
// counting changed 2-pixel bytes and whether any changed pixel holds a
// non-endpoint level, which a Du pass would snap to black or white.
uint32_t mapGray16Image(const uint8_t* levels, bool& approx, bool inverted = false) {
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = epdiyDriver().geometry().bufferSize * 4;
  uint32_t changed = 0;
  approx = false;
  g_afterQuickFrame = g_slowPixelsLeft.exchange(false);
  if (g_tuned) {
    // Level 15 - ink with the nibbles swapped is ~byte with the nibbles
    // swapped, four bytes at a time (upstream's bulk path).
    uint32_t* frontWords = reinterpret_cast<uint32_t*>(front);
    for (uint32_t i = 0; i < total / 4; ++i) {
      uint32_t word;
      memcpy(&word, levels + i * 4, 4);
      if (!inverted) word = ~word;
      const uint32_t next = ((word >> 4) & 0x0F0F0F0Fu) | ((word << 4) & 0xF0F0F0F0u);
      const uint32_t diff = frontWords[i] ^ next;
      if (diff) {
        for (uint32_t b = 0; b < 4; ++b) {
          if (!((diff >> (b * 8)) & 0xFF)) continue;
          ++changed;  // a changed byte is one pixel pair the DU pass would drive
          const uint8_t n = static_cast<uint8_t>(next >> (b * 8));
          approx = approx || ((n & 0x0F) > 0 && (n & 0x0F) < 15) || ((n >> 4) > 0 && (n >> 4) < 15);
        }
      }
      frontWords[i] = next;
    }
    return changed;
  }
  for (uint32_t i = 0; i < total; ++i) {
    const uint8_t ink = levels[i] ^ (inverted ? 0xFF : 0);
    const uint8_t left = ink >> 4, right = ink & 0x0F;
    const uint8_t next = static_cast<uint8_t>(kInkLevel[left] | (kInkLevel[right] << 4));
    if (front[i] != next) {
      changed++;
      approx = approx || (left > 0 && left < 15) || (right > 0 && right < 15);
    }
    front[i] = next;
  }
  return changed;
}

// How a frame reaches the glass.
enum class Draw : uint8_t {
  Gc16Reinforced,  // trimmed transitions with gentle black/white same-color reinforcement
  Gc16All,      // every pixel, unchanged ones included: each is driven through black and back
  Gc16Clean,    // every pixel to white with the full table, then every pixel from white
  Tuned,        // calibration table: changed pixels cleared to white, then driven to their level
  TunedQuick,   // the same, without the pixels that need its second stage (deferSlowPixels)
  TunedHold,    // as Tuned, without the top-up for pixels that stay black
  TunedQuickHold,  // both: a menu over a book page
  TunedClean,   // one black/white clear cycle, then every pixel from white with the calibration table
  TunedCleanFromFront,  // one black/white clear cycle, then every pixel from white, except that a pixel
                        // turning white is cleared from its recorded level
  Du,           // changed pixels driven straight to black/white, unchanged black and white topped up: a few
                // frames, grey lands as its nearest tone
  Gc16Area,     // the full table on every pixel of g_area, unchanged ones included (the sleep clock's minute)
};

bool isQuick(const Draw how) { return how == Draw::TunedQuick || how == Draw::TunedQuickHold; }

// Set by epdiyGc16AreaNextFrame(): the next frame drives every pixel of g_area with the full table.
bool g_gc16AreaOnce = false;
EpdRect g_area = {};

bool planArea(Draw& how) {
  if (!g_gc16AreaOnce) return false;
  g_gc16AreaOnce = false;
  g_resyncPending = false;
  g_firstFrameAllPixels = false;
  how = Draw::Gc16Area;
  return true;
}

// Set by holdInkNextFrame(), for the next 16-level image only.
bool g_holdInkOnce = false;
// Set by quickNextFrame(), for the next 16-level image only.
bool g_quickOnce = false;

// Around g_area, black next to a pixel that is pushed to white and back ends a little lighter: a thin
// light line along the area's edge (seen on the reader's dark sleep clock). So the resting black just
// outside gets a few black pushes with the area's last ones, and resting white a few white ones.
// Tune here.
constexpr int kAreaRimPixels = 2;
constexpr int kAreaRimPushes = 4;
// Difference bytes (to << 4 | from) that stand for the rim while the area is drawn. A real pixel
// with one of them is driven as black (white) that stays the same instead.
constexpr uint8_t kRimBlack = 0x01, kRimWhite = 0xFE;

// The two bits a phase holds for a difference byte.
uint8_t& stepsOf(uint8_t* phase, const uint8_t code) { return phase[(code >> 4) * 4 + (code & 0x0F) / 4]; }
int stepShift(const uint8_t code) { return 6 - 2 * (code & 3); }

// While it lives, the full table drives kRimBlack and kRimWhite with the last pushes of black and
// white that stay the same.
class RimSteps {
 public:
  RimSteps() : table_(tableOf()), luts_(const_cast<uint8_t*>(table_->luts)) {
    // Built in RAM by my_waveform_init(); epdiy only hands it out const.
    for (int side = 0; side < 2; ++side) {
      const uint8_t rim = side ? kRimWhite : kRimBlack, same = side ? 0xFF : 0x00;
      const int push = side ? 2 : 1;
      int left = kAreaRimPushes;
      for (int f = table_->phases - 1; f >= 0; --f) {
        uint8_t* const phase = luts_ + f * 64;
        uint8_t& steps = stepsOf(phase, rim);
        saved_[side][f] = steps;
        const bool drive = left > 0 && ((stepsOf(phase, same) >> stepShift(same)) & 3) == push;
        if (drive) --left;
        steps = static_cast<uint8_t>((steps & ~(3 << stepShift(rim))) | (drive ? push << stepShift(rim) : 0));
      }
    }
  }
  ~RimSteps() {
    for (int f = 0; f < table_->phases; ++f) {
      stepsOf(luts_ + f * 64, kRimBlack) = saved_[0][f];
      stepsOf(luts_ + f * 64, kRimWhite) = saved_[1][f];
    }
  }
  RimSteps(const RimSteps&) = delete;
  RimSteps& operator=(const RimSteps&) = delete;

 private:
  static constexpr int kMaxPhases = 64;
  static const EpdWaveformPhases* tableOf() {
    for (int i = 0; i < MY_WAVEFORM.num_modes; ++i) {
      if (MY_WAVEFORM.mode_data[i]->type == MODE_GC16) return MY_WAVEFORM.mode_data[i]->range_data[0];
    }
    return MY_WAVEFORM.mode_data[0]->range_data[0];
  }
  const EpdWaveformPhases* table_;
  uint8_t* luts_;
  uint8_t saved_[2][kMaxPhases];
};

// Every pixel of g_area from what the glass shows, as epd_hl_update_screen_full() does for the
// whole panel: a pixel that stays the same still gets the table's clearing pulses.
enum EpdDrawError updateAreaFull(const int temperature) {
  const int width = epd_width(), height = epd_height();
  const int columnBytes = width / 2;
  epd_difference_image_cropped(g_hl.front_fb, g_hl.back_fb, epd_full_screen(), g_hl.difference_fb, g_hl.dirty_lines,
                               g_hl.dirty_columns);
  const int left = g_area.x, right = g_area.x + g_area.width;
  const int top = g_area.y, bottom = g_area.y + g_area.height;
  // The area and its rim; columns go by two pixels.
  const int fromByte = std::max(0, (left - kAreaRimPixels) / 2);
  const int toByte = std::min(columnBytes, (right + kAreaRimPixels + 1) / 2);
  const int fromLine = std::max(0, top - kAreaRimPixels), toLine = std::min(height, bottom + kAreaRimPixels);
  for (int y = fromLine; y < toLine; ++y) {
    uint8_t* const line = g_hl.difference_fb + static_cast<size_t>(width) * y;
    for (int x = fromByte * 2; x < toByte * 2; ++x) {
      uint8_t& code = line[x];
      if (code == kRimBlack) code = 0x00;
      if (code == kRimWhite) code = 0xFF;
      if (y >= top && y < bottom && x >= left && x < right) continue;
      if (code == 0x00) code = kRimBlack;
      if (code == 0xFF) code = kRimWhite;
    }
  }
  for (int y = 0; y < height; ++y) g_hl.dirty_lines[y] = y >= fromLine && y < toLine;
  memset(g_hl.dirty_columns, 0, columnBytes);
  if (toByte > fromByte) memset(g_hl.dirty_columns + fromByte, 0xFF, toByte - fromByte);
  const RimSteps rim;
  const enum EpdDrawError err =
      epd_draw_base(epd_full_screen(), g_hl.difference_fb, epd_full_screen(),
                    static_cast<EpdDrawMode>(MODE_PACKING_1PPB_DIFFERENCE | MODE_GC16),
                    temperature, g_hl.dirty_lines, g_hl.dirty_columns, g_hl.waveform, NULL);
  if (err == EPD_DRAW_SUCCESS) memcpy(g_hl.back_fb, g_hl.front_fb, static_cast<size_t>(columnBytes) * height);
  return err;
}

// Which pass a B/W request wants. `changed` counts 8-pixel groups of `total`;
// false when the glass already shows the frame and nothing needs driving.
// Full and Half drive every pixel (driving only the changed ones left traces
// of earlier frames); a small Fast change takes DU on the changed pixels.
bool planDraw(const RefreshMode mode, const uint32_t changed, const uint32_t total, Draw& how) {
  if (planArea(how)) return true;
  how = mode == RefreshMode::Fast ? Draw::Gc16Reinforced : Draw::Gc16All;
  if (g_firstFrameAllPixels || g_resyncPending) {
    how = g_firstFrameAllPixels ? Draw::Gc16Clean : Draw::Gc16All;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
    return true;
  }
  if (mode != RefreshMode::Fast) return true;
  if (changed == 0 && g_glassMatchesFront) return false;  // nothing to drive
  if (changed <= total / kLargeChangeDivisor) {
    // A keypress or a list move changes a sliver of the screen; DU drives
    // those pixels in a few frames instead of sweeping the whole panel.
    how = Draw::Du;
  }
  return true;
}

// Which pass a 16-level image wants. `changed` counts 2-pixel bytes; false
// when the glass already shows the image. A window pass that snapped grey
// (g_grayApprox) does not count as shown: the whole-panel pass redraws it.
// Small changes take no DU here: DU snaps grey to black or white until a later
// whole-panel pass, so light greys go missing in the meantime, and its black is
// deeper than the table's, which leaves visible patches.
bool planGray16(const bool fast, const uint32_t changed, const bool inverted, Draw& how) {
  const bool holdInk = g_holdInkOnce;
  g_holdInkOnce = false;
  const bool quick = g_quickOnce;
  g_quickOnce = false;
  if (planArea(how)) return true;
  // With the calibration table a clean (not fast) image is drawn from a
  // cleared screen, so its levels are the table's own.
  how = g_tuned ? (fast ? Draw::Tuned : Draw::TunedClean) : (fast ? Draw::Gc16Reinforced : Draw::Gc16All);
  if (g_firstFrameAllPixels) {
    how = g_tuned ? Draw::TunedClean : Draw::Gc16Clean;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
  } else if (g_resyncPending) {
    how = Draw::Gc16All;
    g_resyncPending = false;
  } else if (g_tuned && g_builtinInk) {
    // Builtin-table ink (an every-pixel or changed-pixels frame) sits deeper
    // than the calibration table's clearing reaches: clear it from the
    // recorded level when the glass matches, else from a cleared screen.
    how = g_glassMatchesFront ? Draw::TunedCleanFromFront : Draw::TunedClean;
  } else if (g_tuned && !fast && (g_grayApprox || (g_glassMatchesFront && !g_glassFromBeforeBoot))) {
    // The clear cycle drives every pixel alike, so old ink stays a little
    // darker than the paper around it. Where the new image is white, give it
    // the clearing frames for its recorded level too.
    how = Draw::TunedCleanFromFront;
  } else if (fast && changed == 0 && g_glassMatchesFront && !g_grayApprox) {
    return false;  // already on the glass
  }
  // Inverted, black is the background, which keeps its top-up.
  if (how == Draw::Tuned && holdInk && !inverted) how = Draw::TunedHold;
#ifdef MY_WAVEFORM_HAS_TUNED
  if ((how == Draw::Tuned || how == Draw::TunedHold) && quick && my_waveform_tuned() && deferSlowPixels()) {
    how = how == Draw::TunedHold ? Draw::TunedQuickHold : Draw::TunedQuick;
  }
  g_skipTopUps = g_afterQuickFrame && (how == Draw::Tuned || how == Draw::TunedHold);
#endif
  return true;
}

// Lets a quick frame join a quick one that is still being drawn (EpdiyJoin.h).
// Null = no memory: the second frame waits for the first.
EpdiyJoin* g_join = nullptr;

// Deferred refresh (see the member displayStart/displayFinish): wait out a
// pass in flight; queuePass (below) stages the next one for the worker task.
void waitPass();

#ifdef MY_WAVEFORM_HAS_TUNED
// epd_hl_update_screen_full() with the calibration table, one phase per call to
// EPDiy, so that a change can join between two phases.
enum EpdDrawError drawJoinable(const int temperature) {
  epd_difference_image_cropped(g_hl.front_fb, g_hl.back_fb, epd_full_screen(), g_hl.difference_fb, g_hl.dirty_lines,
                               g_hl.dirty_columns);
  bool present[256] = {};
  const uint32_t bytes = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
  uint32_t lastTo = 0, lastFrom = 0;
  for (uint32_t i = 0; i < bytes; i += 4) {
    uint32_t to, from;
    memcpy(&to, g_hl.front_fb + i, 4);
    memcpy(&from, g_hl.back_fb + i, 4);
    if (i > 0 && to == lastTo && from == lastFrom) continue;  // most of a screen is flat
    lastTo = to;
    lastFrom = from;
    for (uint32_t p = 0; p < 8; ++p) present[((to >> (4 * p)) & 15) << 4 | ((from >> (4 * p)) & 15)] = true;
  }
  g_join->open(my_waveform_tuned()->mode_data[0]->range_data[0], present);
  EpdWaveformPhases phase = {.phases = 1, .luts = nullptr, .phase_times = nullptr};
  const EpdWaveformPhases* range[] = {&phase};
  const EpdWaveformMode mode = {.type = MODE_GC16, .temp_ranges = 1, .range_data = range};
  const EpdWaveformMode* modes[] = {&mode};
  EpdWaveform waveform = *my_waveform_tuned();  // for its temperature range
  waveform.num_modes = 1;
  waveform.num_temp_ranges = 1;
  waveform.mode_data = modes;
  // EPDiy logs a few lines per call, here per phase.
  constexpr const char* kTags[] = {"epd_path", "epdiy", "EpdStack"};
  esp_log_level_t levels[3];
  for (int i = 0; i < 3; ++i) {
    levels[i] = esp_log_level_get(kTags[i]);
    esp_log_level_set(kTags[i], ESP_LOG_WARN);
  }
  enum EpdDrawError err = EPD_DRAW_SUCCESS;
  int drawn = 0;
  for (; err == EPD_DRAW_SUCCESS && (phase.luts = g_join->nextPhase(drawn)) != nullptr; ++drawn) {
    err = epd_draw_base(epd_full_screen(), g_hl.difference_fb, epd_full_screen(),
                        static_cast<EpdDrawMode>(MODE_PACKING_1PPB_DIFFERENCE | MODE_GC16), temperature, nullptr,
                        nullptr, &waveform, nullptr);
  }
  g_join->scanDone();
  LOG_INF(TAG, "joinable pass: %d phases", drawn);
  for (int i = 0; i < 3; ++i) esp_log_level_set(kTags[i], levels[i]);
  if (err == EPD_DRAW_SUCCESS) memcpy(g_hl.back_fb, g_hl.front_fb, bytes);
  return err;
}
#endif

bool drawFront(Draw how, const bool grayApprox = false) {
  const bool clean = how == Draw::Gc16Clean || how == Draw::TunedClean || how == Draw::TunedCleanFromFront;
  const bool quick = isQuick(how);
  if (g_powerLock) xSemaphoreTake(g_powerLock, portMAX_DELAY);
  const int64_t startUs = esp_timer_get_time();
  if (g_powerOffTimer) esp_timer_stop(g_powerOffTimer);
  if (!g_powered) {
    epd_poweron();
    g_powered = true;
  }
  const int64_t poweredUs = esp_timer_get_time();
  if (!metalioplus::panelPowerGood()) {
    LOG_ERR(TAG, "panel power failed; frame not drawn");
    powerOffLocked();
    g_resyncPending = true;
    if (clean) g_firstFrameAllPixels = true;
    g_glassMatchesFront = false;
    if (g_powerLock) xSemaphoreGive(g_powerLock);
    return false;
  }
  const int temperature = static_cast<int>(epd_ambient_temperature());
  // The trimmed table reinforces same-color endpoints; cleanup keeps the full erase/redraw table.
  const EpdWaveform* fast = my_waveform_fast();
  // The stock DU mode sweeps 20 phases (~420 ms measured); the short DU table
  // drives the same black/white endpoints in 8, which interactive edits need.
  const EpdWaveform* shortDu = my_waveform_short_du();
  const EpdWaveform* waveform = how == Draw::Du && shortDu
                                     ? shortDu
                                     : how == Draw::Gc16Reinforced && fast ? fast : &MY_WAVEFORM;
#ifdef MY_WAVEFORM_HAS_TUNED
  const bool held = how == Draw::TunedHold || how == Draw::TunedQuickHold;
  if ((how == Draw::Tuned || quick || held || how == Draw::TunedClean || how == Draw::TunedCleanFromFront) &&
      my_waveform_tuned())
    waveform = my_waveform_tuned();
  const bool skipTopUps = std::exchange(g_skipTopUps, false);
  HeldTopUp heldBlack, heldWhite;
  if ((held || skipTopUps) && my_waveform_tuned()) beginHeldTopUp(heldBlack, kBlackTopUp);
  if (skipTopUps && my_waveform_tuned()) beginHeldTopUp(heldWhite, kWhiteTopUp);
#endif
  epd_hl_waveform(&g_hl, waveform);
  // Drive every pixel to white with the full GC16 table, keeping the frame.
  const auto whitePass = [&]() -> enum EpdDrawError {
    const uint32_t n = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
    uint8_t* frame = static_cast<uint8_t*>(heap_caps_malloc(n, MALLOC_CAP_SPIRAM));
    if (!frame) return EPD_DRAW_FAILED_ALLOC;
    memcpy(frame, g_hl.front_fb, n);
    memset(g_hl.front_fb, 0xFF, n);
    epd_hl_waveform(&g_hl, &MY_WAVEFORM);
    const enum EpdDrawError err = epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature);
    epd_hl_waveform(&g_hl, waveform);
    memcpy(g_hl.front_fb, frame, n);
    heap_caps_free(frame);
    return err;
  };
  const auto run = [&]() -> enum EpdDrawError {
    switch (how) {
      case Draw::TunedQuick:
      case Draw::TunedQuickHold:
#ifdef MY_WAVEFORM_HAS_TUNED
        // Only a pass that queuePass() announced; its redraw after a fault is not.
        if (g_join && g_join->expected() && my_waveform_tuned()) return drawJoinable(temperature);
#endif
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::Tuned:
      case Draw::TunedHold:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::TunedClean: {
        // The frame from before the boot (the sleep cover) showed through a
        // clear cycle alone (Metalio E-Ink4-Plus, 12/2026), so it gets the
        // full table's white pass first, as a boot through the splash does.
        if (g_glassFromBeforeBoot) {
          const enum EpdDrawError whiteErr = whitePass();
          if (whiteErr != EPD_DRAW_SUCCESS) return whiteErr;
        }
        const enum EpdDrawError cleared = epd_clear_once_checked();
        return cleared == EPD_DRAW_SUCCESS ? epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature) : cleared;
      }
      case Draw::TunedCleanFromFront: {
        const enum EpdDrawError cleared = epd_clear_once_checked();
        if (cleared != EPD_DRAW_SUCCESS) return cleared;
        // The clear cycle left the glass near white, so a pixel with ink to
        // show is drawn from white; one turning white keeps its recorded level
        // as the start, so old ink gets the table's clearing frames as well.
        const uint8_t* fr = g_hl.front_fb;
        uint8_t* bk = g_hl.back_fb;
        const uint32_t n = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
        for (uint32_t i = 0; i < n; ++i) {
          const uint8_t keepLow = (fr[i] & 0x0F) == 0x0F ? (bk[i] & 0x0F) : 0x0F;
          const uint8_t keepHigh = (fr[i] & 0xF0) == 0xF0 ? (bk[i] & 0xF0) : 0xF0;
          bk[i] = keepHigh | keepLow;
        }
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      }
      case Draw::Du:
        // Every pixel, so the short table's same-color top-ups reach the ones
        // that did not change: each scanned frame darkens undriven white a
        // little, most along the panel's edges, and the changed-pixels update
        // left that to build up (measured on the Metalio E-Ink4-Plus, 12/2026).
        return epd_hl_update_screen_full(&g_hl, MODE_DU, temperature);
      case Draw::Gc16Reinforced:
        // Only the trimmed table has gentle diagonals; retain differential fallback on allocation failure.
        return fast ? epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature)
                    : epd_hl_update_screen(&g_hl, MODE_GC16, temperature);
      case Draw::Gc16All:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::Gc16Area:
        return updateAreaFull(temperature);
      case Draw::Gc16Clean: {
        // Drive every pixel to white with the full GC16 table first, as the
        // boot splash does, then draw the frame from white.
        const enum EpdDrawError whiteErr = whitePass();
        if (whiteErr != EPD_DRAW_SUCCESS) return whiteErr;
        return epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature);
      }
    }
    return EPD_DRAW_SUCCESS;
  };
  enum EpdDrawError err = run();
  const int64_t drawnUs = esp_timer_get_time();
  if (err != EPD_DRAW_SUCCESS && quick && g_join && g_join->joined()) {
    // A joined pixel can be on its way back to its old tone: half driven, and yet
    // the same in both buffers. Clear the screen and draw every pixel.
    how = Draw::TunedClean;
    g_resyncPending = true;  // unless the redraw below succeeds
  }
  if (err & EPD_DRAW_EMPTY_LINE_QUEUE) {
    // A line-stream fault aborts the waveform partway, leaving pixels half
    // driven. EPDiy only records a frame as drawn when it succeeds, so running
    // it again drives the same pixels from their recorded level to the target.
    //
    // At full speed the redraw faults on the same rows again: the 64K pixel-pair
    // table is in PSRAM, and a busy picture drawn over another (many different
    // pairs) misses the cache until the line producers fall behind the scan,
    // about 640 of 688 rows in (Metalio E-Ink4-Plus, 12/2026). Redraw it with a
    // 20% slower scan: the producers keep up, and each phase lasts a little
    // longer (about 13.7 ms against the 12 ms minimum).
    LOG_ERR(TAG, "line stream fault; redrawing frame with a slower scan");
    const int busMHz = epd_get_display()->bus_speed;
    epd_set_lcd_pixel_clock_MHz(busMHz * 4 / 5);
    err = run();
    epd_set_lcd_pixel_clock_MHz(busMHz);
    // Still failing: drive every pixel on the next frame.
    g_resyncPending = err != EPD_DRAW_SUCCESS;
    if (err != EPD_DRAW_SUCCESS) {
      if (clean) g_firstFrameAllPixels = true;
    }
  }
#ifdef MY_WAVEFORM_HAS_TUNED
  endHeldTopUp(heldBlack, kBlackTopUp);
  endHeldTopUp(heldWhite, kWhiteTopUp);
#endif
  // No memory for the white pass: nothing was drawn, so the next frame still
  // owes the clean pass.
  if (err == EPD_DRAW_FAILED_ALLOC && clean) g_firstFrameAllPixels = true;
  // The rails drop some time after the last frame (see kPowerHoldUs).
  const uint64_t holdUs = quick ? kTypingPowerHoldUs : kPowerHoldUs;
  if (!g_powerOffTimer || esp_timer_start_once(g_powerOffTimer, holdUs) != ESP_OK) powerOffLocked();
  static const char* const kDrawNames[] = {"GC16 reinforced", "GC16 all", "GC16 clean", "tuned", "tuned quick",
                                           "tuned hold", "tuned quick hold", "tuned clean", "tuned clean from front", "DU", "GC16 area"};
  const int64_t endUs = esp_timer_get_time();
  const char* waveName = how == Draw::Du ? "short" : how == Draw::Gc16Reinforced && fast ? "trimmed" : "full";
  LOG_INF(TAG, "%s frame: %lld ms (power on %lld, waveform %lld) waveform=%s skipped=%d+%d result=0x%x",
          kDrawNames[static_cast<uint8_t>(how)],
          static_cast<long long>((endUs - startUs) / 1000),
          static_cast<long long>((poweredUs - startUs) / 1000), static_cast<long long>((drawnUs - poweredUs) / 1000),
          waveName, epd_last_leading_skip(), epd_last_trailing_skip(),
          static_cast<unsigned>(err));
  g_glassMatchesFront = err == EPD_DRAW_SUCCESS;
  // A Du frame that snapped grey targets to their nearest tone left the
  // glass approximating the front buffer; record that (a later unchanged
  // request then converges instead of skipping) and keep the match false.
  if (err == EPD_DRAW_SUCCESS) g_grayApprox = how == Draw::Du && grayApprox;
  if (g_grayApprox) g_glassMatchesFront = false;
  if (err == EPD_DRAW_SUCCESS) {
    g_glassFromBeforeBoot = false;
    g_deepInk = how == Draw::Gc16All || how == Draw::Gc16Clean;
    g_builtinInk = how == Draw::Gc16All || how == Draw::Gc16Clean || how == Draw::Gc16Reinforced;
  }
  if (err != EPD_DRAW_SUCCESS) LOG_ERR(TAG, "EPDiy update failed: 0x%x", static_cast<unsigned>(err));
  if (g_powerLock) xSemaphoreGive(g_powerLock);
  return err == EPD_DRAW_SUCCESS;
}

// One pass in flight at a time: the displayStart()/displayGray16ImageStart()
// entries stage the frame into EPDiy's front buffer inline and hand the
// waveform to this pinned worker, so the UI loop keeps polling input while the
// panel scans; displayFinish() drains the flight. The facade serializes
// display calls, so this task's queue has a single producer.
// The rails' hold/drop is the driver's power-off timer's job (see kPowerHoldUs).
constexpr int kPassStackSize = 5120;
constexpr int kPassTimeoutMs = 10000;
TaskHandle_t g_passTask = nullptr;
SemaphoreHandle_t g_passDone = nullptr;
bool g_passInFlight = false;
std::atomic<bool> g_passRunning{false};  // the worker is drawing; needs the CPU at full speed
Draw g_queuedDraw = Draw::Gc16All;
bool g_queuedGrayApprox = false;
void epdiyPassTask(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const bool drawn = drawFront(g_queuedDraw, g_queuedGrayApprox);
    if (g_join) g_join->close();
    if (!drawn) g_slowPixelsLeft = true;  // the caller has gone on: ask for the frame again
    g_passRunning = false;
    xSemaphoreGive(g_passDone);
  }
}

bool ensurePassTask() {
  if (g_passTask) return true;
  g_passDone = xSemaphoreCreateBinary();
  if (!g_passDone) return false;
  // Stack in PSRAM, as EPDiy's epd_prep workers have theirs: internal DMA memory
  // is what Wi-Fi needs to join, and 4 KB less of it made joins time out.
  if (xTaskCreatePinnedToCoreWithCaps(epdiyPassTask, "epdiy_pass", kPassStackSize, nullptr, 2, &g_passTask, 0,
                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS &&
      xTaskCreatePinnedToCore(epdiyPassTask, "epdiy_pass", kPassStackSize, nullptr, 2, &g_passTask, 0) != pdPASS) {
    vSemaphoreDelete(g_passDone);
    g_passDone = nullptr;
    return false;
  }
  return true;
}

// Only the display caller owns this flag. Consume one completion for each queued pass
// before reusing its waveform or framebuffer, even when the worker finished early.
void waitPass() {
  if (!g_passInFlight) return;
  while (xSemaphoreTake(g_passDone, pdMS_TO_TICKS(kPassTimeoutMs)) != pdTRUE) {
    LOG_ERR(TAG, "waiting for deferred pass");
  }
  g_passInFlight = false;
}

// Hand a planned pass to the worker. False (and nothing drawn) when the task
// could not be created; callers then fall back to the blocking path.
bool queuePass(Draw how, bool grayApprox) {
  if (!ensurePassTask()) return false;
  g_queuedDraw = how;
  g_queuedGrayApprox = grayApprox;
  g_passInFlight = true;
  if (g_join && isQuick(how)) g_join->expect();
  g_passRunning = true;
  xTaskNotifyGive(g_passTask);
  return true;
}

#ifdef MY_WAVEFORM_HAS_TUNED
// Add a quick 16-level image to the quick pass in flight. The changes start at
// its next phase; a pixel still being driven finishes that first. False, with
// nothing changed, when it has to wait for a pass of its own.
bool joinQuickPass(const uint8_t* levels, const bool holdInk) {
  if (!g_passInFlight || !g_join || !isQuick(g_queuedDraw) || !g_tuned || g_gc16AreaOnce || g_resyncPending) {
    return false;
  }
  if (!g_join->begin()) return false;
  // Only this task writes these two while a pass runs. The front buffer holds
  // what every pixel is going to, the difference image how.
  uint8_t* const front = g_hl.front_fb;
  uint8_t* const codes = g_hl.difference_fb;
  const uint32_t bytes = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
  const uint32_t limit = maxSlowPixels();
  const SlowPairs isSlow;
  uint32_t slow = 0, changed = 0;
  uint32_t begin = 0, end = bytes;
  // Calls visit(front byte index, pixel 0/1 in it, new tone) for what must move.
  const auto eachChange = [&](const auto& visit) {
    slow = changed = 0;
    for (uint32_t i = begin; i < end && slow <= limit; i += 4) {
      uint32_t word, old;
      memcpy(&word, levels + i, 4);
      memcpy(&old, front + i, 4);
      word = ~word;  // as mapGray16Image() maps the calibrated levels
      const uint32_t next = ((word >> 4) & 0x0F0F0F0Fu) | ((word << 4) & 0xF0F0F0F0u);
      if (next == old) continue;
      for (uint32_t p = 0; p < 8; ++p) {
        const uint8_t to = (next >> (4 * p)) & 0x0F, from = (old >> (4 * p)) & 0x0F;
        if (to == from) continue;
        if (isSlow(to, from)) {
          ++slow;
          continue;
        }
        ++changed;
        visit(i + p / 2, p & 1, to);
      }
    }
  };
  uint32_t first = bytes, last = 0;
  eachChange([&](const uint32_t i, const uint32_t odd, const uint8_t to) {
    first = std::min(first, i);
    last = i;
    g_join->want(codes[2 * i + odd], to);
  });
  const bool fits = slow <= limit && (changed == 0 || g_join->assign());
  if (!fits || changed == 0) {
    if (fits) g_slowPixelsLeft = slow > 0;
    g_join->cancel();
    return fits;
  }
  g_slowPixelsLeft = slow > 0;  // before the pass may end and report a failure
  begin = first & ~3u;  // a key changes a small band
  end = last + 1;
  eachChange([&](const uint32_t i, const uint32_t odd, const uint8_t to) {
    codes[2 * i + odd] = g_join->code(codes[2 * i + odd], to);
    front[i] = odd ? static_cast<uint8_t>((front[i] & 0x0F) | (to << 4)) : static_cast<uint8_t>((front[i] & 0xF0) | to);
  });
  g_join->commit(/*topUpBlack=*/!holdInk);
  LOG_INF(TAG, "quick frame joined: %u pixels", static_cast<unsigned>(changed));
  return true;
}
#endif

}  // namespace

void epdiyGc16AreaNextFrame(int x, int y, int width, int height) {
  waitPass();
  g_area.x = x;
  g_area.y = y;
  g_area.width = width;
  g_area.height = height;
  g_gc16AreaOnce = true;
}

// The glass shows this 16-level image (the sleep clock's wake: the panel kept it, EPDiy did not).
void epdiyGlassGray16(const uint8_t* levels) {
  waitPass();
  if (!g_started || !levels) return;
  bool approx = false;
  mapGray16Image(levels, approx);
  memcpy(g_hl.back_fb, epd_hl_get_framebuffer(&g_hl), static_cast<size_t>(epdiyDriver().geometry().bufferSize) * 4);
  g_firstFrameAllPixels = false;
  g_resyncPending = false;
  g_glassMatchesFront = true;
}

PanelGeometry EpdiyDriver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

// TPS65185 kick-back measurement: frames with EPDiy's NULL waveform scan the
// gates without driving any pixel while the chip samples the VCOM pin. Readings
// outside the range count as failures (0).
static int measureVcomMv() {
  constexpr int kMinMv = 500;
  constexpr int kMaxMv = 3500;
  constexpr int kMaxFrames = 60;
  int mv = 0;
  epd_hl_waveform(&g_hl, &epdiy_NULL);
  epd_poweron();
  if (metalioplus::panelPowerGood() && metalioplus::vcomKickbackStart()) {
    uint8_t* fb = epd_hl_get_framebuffer(&g_hl);
    const size_t n = static_cast<size_t>(epd_width()) * epd_height() / 2;
    for (int i = 0; i < kMaxFrames && mv == 0; ++i) {
      memset(fb, (i & 1) ? 0xFF : 0x00, n);
      epd_hl_update_screen(&g_hl, MODE_DU, 25);
      mv = metalioplus::vcomKickbackRead();
    }
    metalioplus::vcomKickbackStop();
  }
  epd_poweroff();
  epd_hl_waveform(&g_hl, &MY_WAVEFORM);
  LOG_INF(TAG, "VCOM kick-back read %d mV", mv);
  return mv >= kMinMv && mv <= kMaxMv ? mv : 0;
}

void EpdiyDriver::begin(EpdBus& bus) {
  (void)bus;
  if (g_started) return;
  g_started = true;
  buildExpandTable();
  g_powerLock = xSemaphoreCreateMutex();
  const esp_timer_create_args_t timerArgs = {.callback = powerOffTimerFired, .name = "epd_power_off"};
  if (g_powerLock) esp_timer_create(&timerArgs, &g_powerOffTimer);
  // EPD_LUT_64K selects the S31 pixel-pair lookup; the 1K lookup underruns the
  // LCD stream on this panel (see libs/display/Epdiy/NOTICE.md).
  epd_init(&metalioplus::epdBoard(), &E0470A14_AF, EPD_LUT_64K);
  epd_set_vcom(metalioplus::DEFAULT_VCOM_MV);
  epd_set_rotation(EPD_ROT_LANDSCAPE);
  my_waveform_init();
  g_hl = epd_hl_init(&MY_WAVEFORM);
  // Measured on every boot, before phase skipping is on: the
  // measurement needs every (empty) phase clocked through the panel.
  const int vcomMv = measureVcomMv();
  if (vcomMv > 0) epd_set_vcom(vcomMv);
  LOG_INF(TAG, "VCOM -%d mV%s", vcomMv > 0 ? vcomMv : metalioplus::DEFAULT_VCOM_MV, vcomMv > 0 ? " (measured)" : "");
  // Skip leading phases only when none of the selected transitions drive a pixel.
  epd_set_leading_skip(true);
  // The glass is not cleared here: the first frame starts with a clear cycle
  // (see g_firstFrameAllPixels), since the glass may still show the image
  // from before the boot.
  epd_hl_set_all_white(&g_hl);
  if (!ensurePassTask()) LOG_ERR(TAG, "pass task unavailable; refreshes stay blocking");
  if (g_passTask) g_join = EpdiyJoin::create();
  g_firstFrameAllPixels = true;
  g_glassFromBeforeBoot = true;
}

void EpdiyDriver::requestResync(uint8_t settlePasses) {
  // One full GC16 pass already drives every pixel to its target here.
  (void)settlePasses;
  waitPass();
  g_resyncPending = true;
}

void EpdiyDriver::skipInitialResync() {
  waitPass();
  g_resyncPending = false;
}

void EpdiyDriver::setGlassFrame(EpdBus& bus, const uint8_t* bw, bool inverted) {
  (void)bus;
  waitPass();
  if (!g_started || !bw) return;
  expandFrame(bw, inverted);
  memcpy(g_hl.back_fb, epd_hl_get_framebuffer(&g_hl), static_cast<size_t>(geometry().bufferSize) * 4);
  g_firstFrameAllPixels = false;
  g_resyncPending = true;
  g_glassMatchesFront = true;
}

void EpdiyDriver::deepSleep(EpdBus& bus) {
  (void)bus;
  // Redraw the completed sleep image on every pixel, unless it already was.
  waitPass();
  // A frame of the calibration table stays as it is: its levels mean other
  // tones to the built-in table, and the redraw flashes a screen that was meant
  // to change only a little (an icon added to the last screen).
  if (g_started && g_glassMatchesFront && g_builtinInk && !g_deepInk) drawFront(Draw::Gc16All);
  if (!g_started) return;
  if (g_powerLock) xSemaphoreTake(g_powerLock, portMAX_DELAY);
  powerOffLocked();
  if (g_powerLock) xSemaphoreGive(g_powerLock);
}

void EpdiyDriver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;
  (void)turnOff;  // the timer drops the rails after the hold window
  waitPass();
  if (!g_started || !fb) return;
  const uint32_t changed = expandFrame(fb);
  g_basePending = false;  // a plain frame replaces any staged grayscale base
  Draw how;
  if (!planDraw(mode, changed, geometry().bufferSize, how)) return;
  drawFront(how);
}

bool EpdiyDriver::supportsAsyncDisplay() const { return g_passTask != nullptr; }

bool EpdiyDriver::displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)prev;
  // A turnOff caller expects the frame complete when the call returns, so it
  // stays on the blocking path.
  if (turnOff) {
    display(bus, fb, prev, mode, turnOff);
    return false;
  }
  waitPass();
  if (!g_started || !fb) return false;
  const uint32_t changed = expandFrame(fb);
  g_basePending = false;  // a plain frame replaces any staged grayscale base
  Draw how;
  if (!planDraw(mode, changed, geometry().bufferSize, how)) return false;
  if (queuePass(how, /*grayApprox=*/false)) return true;
  drawFront(how);  // no worker: complete inline, as a false return promises
  return false;
}

void EpdiyDriver::displayFinish(EpdBus& bus, const uint8_t* fb) {
  (void)bus;
  (void)fb;  // EPDiy keeps its own front buffer; the host frame is not re-read
  waitPass();
}

void EpdiyDriver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
  uint8_t* dst = planeBuffer(GrayPlane::Lsb);
  if (dst && lsb) memcpy(dst, lsb, geometry().bufferSize);
}

void EpdiyDriver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
  uint8_t* dst = planeBuffer(GrayPlane::Msb);
  if (dst && msb) memcpy(dst, msb, geometry().bufferSize);
}

void EpdiyDriver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                           uint16_t numRows) {
  (void)bus;
  uint8_t* dst = planeBuffer(plane);
  if (!dst || !rows) return;
  const PanelGeometry geom = geometry();
  memcpy(dst + static_cast<uint32_t>(yStart) * geom.widthBytes, rows, static_cast<size_t>(numRows) * geom.widthBytes);
}

void EpdiyDriver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                              bool factoryMode) {
  (void)bus;
  (void)fb;
  (void)turnOff;
  (void)lut;
  (void)factoryMode;
  waitPass();
  if (!g_started) return;
  const bool grey = overlayGray();
  if (!grey && !g_basePending) return;
  // One waveform for the staged base and grey pixels, using the base refresh mode.
  Draw how = Draw::Gc16Reinforced;
  if (g_basePending) {
    if (g_baseMode != RefreshMode::Fast || g_resyncPending) how = Draw::Gc16All;
    if (g_firstFrameAllPixels) how = Draw::Gc16Clean;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
    g_basePending = false;
  }
  drawFront(how);
}

void EpdiyDriver::setOverlayFullTone(bool fullTone) { g_pictureTones = fullTone; }

void EpdiyDriver::displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
  (void)bus;
  (void)turnOff;
  waitPass();
  if (!g_started || !fb) return;
  expandFrame(fb);
  g_basePending = true;
  g_baseMode = fallback;
  // Until displayGray() draws it, the glass no longer matches the front buffer.
  g_glassMatchesFront = false;
}

bool EpdiyDriver::setGray16Levels(EpdBus& bus, const uint8_t (*paths)[3]) {
  (void)bus;
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started) return false;
  waitPass();  // never rebuild a table a queued pass may read
  if (!paths) {
    g_tuned = false;
    return true;
  }
  // The image's level l is EPDiy level 15 - l.
  my_tuned_level_t levels[16];
  for (int ink = 0; ink < 16; ++ink) levels[15 - ink] = {paths[ink][0], paths[ink][1], paths[ink][2]};
  if (my_waveform_tuned_set(levels) == 0) return false;
  pullBlackToGray(levels);
  memcpy(g_tunedPaths, paths, sizeof(g_tunedPaths));
  g_tuned = true;
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::getGray16Levels(uint8_t (*paths)[3]) const {
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started || !paths) return false;
  if (!g_tuned) {
    my_tuned_level_t levels[16];
    my_waveform_tuned_defaults(levels);
    for (int ink = 0; ink < 16; ++ink) {
      paths[ink][0] = levels[15 - ink].black;
      paths[ink][1] = levels[15 - ink].pull;
      paths[ink][2] = levels[15 - ink].clear;
    }
    return true;
  }
  memcpy(paths, g_tunedPaths, sizeof(g_tunedPaths));
  return true;
#else
  (void)paths;
  return false;
#endif
}

// Only the display caller reads these two flags, so a pass in flight may go on.
void EpdiyDriver::holdInkNextFrame() {
  g_holdInkOnce = true;
}

bool EpdiyDriver::quickNextFrame() {
  g_quickOnce = g_tuned;
  return g_tuned;
}

bool EpdiyDriver::refreshBusy(EpdBus& bus) const {
  (void)bus;
  return g_passRunning;
}

bool EpdiyDriver::slowPixelsLeft() const { return g_slowPixelsLeft; }

bool EpdiyDriver::displayGray16Image(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, bool inverted) {
  (void)bus;
  (void)turnOff;  // the rails are always dropped after a frame
  waitPass();
  if (!g_started || !levels) return false;
  bool approx = false;
  const uint32_t changed = mapGray16Image(levels, approx, inverted);
  g_basePending = false;  // the image replaces any staged grayscale base
  Draw how;
  if (!planGray16(fast, changed, inverted, how)) return true;
  const bool duApprox = how == Draw::Du && approx;
  // The renderer falls back to its B/W frame on false, which would draw over a
  // gray image the glass already shows exactly or as an accepted approximation.
  const bool shown = drawFront(how, duApprox);
  return shown && (g_glassMatchesFront || duApprox);
}

bool EpdiyDriver::joinGray16Image(const uint8_t* levels, const bool fast) {
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started || !levels || !fast || !g_quickOnce || !joinQuickPass(levels, g_holdInkOnce)) return false;
  g_quickOnce = g_holdInkOnce = false;
  return true;
#else
  (void)levels;
  (void)fast;
  return false;
#endif
}

bool EpdiyDriver::displayGray16ImageStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, bool* consumed) {
  (void)bus;
  // The power-off timer drops the rails after every frame (see the blocking
  // variant), so turnOff needs no caller-side sequencing and never blocks
  // deferral.
  (void)turnOff;
  waitPass();
  if (!g_started || !levels) {
    if (consumed) *consumed = false;
    return false;
  }
  bool approx = false;
  const uint32_t changed = mapGray16Image(levels, approx);
  g_basePending = false;  // the image replaces any staged grayscale base
  Draw how;
  if (!planGray16(fast, changed, /*inverted=*/false, how)) {
    if (consumed) *consumed = true;  // the glass already shows it
    return false;
  }
  const bool duApprox = how == Draw::Du && approx;
  if (queuePass(how, duApprox)) {
    if (consumed) *consumed = true;
    return true;
  }
  const bool shown = drawFront(how, duApprox);  // no worker: complete inline, as a false return promises
  if (consumed) *consumed = shown && (g_glassMatchesFront || duApprox);
  return false;
}

PanelDriver& epdiyDriver() {
  static EpdiyDriver instance;
  return instance;
}

#endif  // FREEINK_DRIVER_EPDIY

}  // namespace freeink
