#pragma once

// Joinable passes for the EPDiy driver. A pass normally draws one change, and
// the next change waits for its end. In a joinable pass every byte of EPDiy's
// difference image is a code with its own list of drive steps, so pixels can be
// given a new target while the pass runs: resting ones start at the next phase,
// moving ones finish what they are doing and then go on. Every change is driven
// complete and in order; only the top-up of a resting pixel can repeat or drop.
//
// One task runs the pass, one phase at a time (nextPhase); one other task joins
// it (begin .. commit). The joiner writes the difference image itself. The pass
// keeps scanning meanwhile and waits only where it would otherwise end.

#include <cstdint>

#include <BoardConfig.h>

#if FREEINK_DRIVER_EPDIY
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

extern "C" {
#include <epdiy.h>
}

namespace freeink {

class EpdiyJoin {
 public:
  static constexpr int kMaxPhases = 96;  // a change that might make the pass longer is refused

  // nullptr without memory (about 15 KB of PSRAM).
  static EpdiyJoin* create();

  // The caller of the pass, before handing it over: begin() then waits for it to
  // open instead of missing it. close(): the draw is over, also if it never opened.
  void expect() { setState(State::Expected); }
  void close() { setState(State::Closed); }
  bool expected() const { return state_ == State::Expected; }
  // Whether a change joined the pass, until close().
  bool joined() const { return joined_; }

  // The pass. present[to << 4 | from]: the pairs in the difference image.
  void open(const EpdWaveformPhases* table, const bool present[256]);
  // The steps of phase k, or nullptr when the pass is done. Waits for a joiner
  // when the phases are used up. 64 bytes, laid out as one phase of a waveform.
  const uint8_t* nextPhase(int k);
  // The scan has ended or failed: waits for a joiner, which may still be writing
  // the buffers that a redraw would read.
  void scanDone();

  // The joiner. After a begin() that returned true, end with commit() or
  // cancel(); the pass cannot end before.
  bool begin();
  // A pixel with this difference byte should go to the tone `to`, which is not
  // the one it is going to already.
  void want(uint8_t code, uint8_t to) { wanted_[code << 4 | to] = kWanted; }
  // Gives every wanted change a code. False: too many, or the pass got too long;
  // cancel then. Returns once the new codes may be written.
  bool assign();
  // The difference byte to write for such a pixel.
  uint8_t code(uint8_t code, uint8_t to) const { return code_[code << 4 | to]; }
  // Starts the changes. topUpBlack: pixels that stay black get the table's top-up.
  void commit(bool topUpBlack);
  void cancel();

 private:
  enum class State : uint8_t { Closed, Expected, Open };
  static constexpr int kChanges = 256 * 16;  // [code << 4 | to]
  static constexpr uint8_t kWanted = 1, kHasCode = 2, kSharesCode = 3;

  void setState(State state);
  uint8_t canonical(uint8_t code) const;
  void endJoin();
  bool hasRoom() const { return phases_ + hold_ + table_->phases <= kMaxPhases; }

  SemaphoreHandle_t lock_;  // guards the fields up to phases_
  State state_;
  bool joining_;   // between begin() and commit()/cancel()
  bool joined_;    // a commit() since the pass opened
  bool parked_;    // the pass is not scanning and waits for the joiner
  int nextPhase_;  // the first phase whose steps are not in use yet
  int phases_;

  // Written by the pass when it opens and by the joiner after that.
  const EpdWaveformPhases* table_;
  int hold_;           // closing phases without drive
  bool used_[256];
  uint8_t to_[256];    // the tone a code ends at
  int8_t last_[256];   // its last phase with drive, top-ups not counted; -1 = none
  uint8_t wanted_[kChanges];
  uint8_t code_[kChanges];
  uint8_t steps_[kMaxPhases * 64];
};

}  // namespace freeink
#endif
