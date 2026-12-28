#include "EpdiyJoin.h"

#if FREEINK_DRIVER_EPDIY
#include <esp_heap_caps.h>
#include <freertos/task.h>

#include <algorithm>
#include <cstring>
#include <new>

namespace freeink {
namespace {

uint8_t getStep(const uint8_t* luts, const int phase, const uint8_t code) {
  return (luts[phase * 64 + code / 4] >> (6 - 2 * (code % 4))) & 3;
}

void setStep(uint8_t* luts, const int phase, const uint8_t code, const uint8_t step) {
  uint8_t& b = luts[phase * 64 + code / 4];
  const int shift = 6 - 2 * (code % 4);
  b = static_cast<uint8_t>((b & ~(3 << shift)) | (step << shift));
}

uint8_t pairOf(const uint8_t to, const uint8_t from) { return static_cast<uint8_t>(to << 4 | from); }

struct Guard {
  explicit Guard(SemaphoreHandle_t lock) : lock(lock) { xSemaphoreTake(lock, portMAX_DELAY); }
  ~Guard() { xSemaphoreGive(lock); }
  Guard(const Guard&) = delete;
  Guard& operator=(const Guard&) = delete;
  SemaphoreHandle_t lock;
};

}  // namespace

EpdiyJoin* EpdiyJoin::create() {
  void* memory = heap_caps_calloc(1, sizeof(EpdiyJoin), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!memory) return nullptr;
  auto* join = new (memory) EpdiyJoin();
  join->lock_ = xSemaphoreCreateMutex();
  if (!join->lock_) {
    heap_caps_free(memory);
    return nullptr;
  }
  return join;
}

void EpdiyJoin::setState(const State state) {
  const Guard guard(lock_);
  joined_ = false;
  state_ = state;
}

void EpdiyJoin::open(const EpdWaveformPhases* table, const bool present[256]) {
  const Guard guard(lock_);
  table_ = table;
  memset(steps_, 0, sizeof(steps_));
  memset(wanted_, 0, sizeof(wanted_));
  // As EPDiy does for a pass of its own: from the first phase that any pair on
  // screen uses to the last, plus the table's closing phases without drive.
  int first = table->phases, last = -1, lastOfTable = -1;
  for (int c = 0; c < 256; ++c) {
    const bool resting = (c >> 4) == (c & 15);
    used_[c] = present[c] || resting;
    to_[c] = static_cast<uint8_t>(c >> 4);
    last_[c] = -1;
    for (int f = 0; f < table->phases; ++f) {
      if (!getStep(table->luts, f, static_cast<uint8_t>(c))) continue;
      lastOfTable = std::max(lastOfTable, f);
      if (!present[c]) continue;
      first = std::min(first, f);
      last = std::max(last, f);
    }
  }
  hold_ = table->phases - 1 - lastOfTable;
  phases_ = last < 0 ? 1 : std::min(last + 1 + hold_ - first, kMaxPhases);
  for (int c = 0; c < 256; ++c) {
    if (!used_[c]) continue;
    for (int f = first; f < table->phases && f - first < phases_; ++f) {
      const uint8_t step = getStep(table->luts, f, static_cast<uint8_t>(c));
      if (!step) continue;
      setStep(steps_, f - first, static_cast<uint8_t>(c), step);
      if ((c >> 4) != (c & 15)) last_[c] = static_cast<int8_t>(f - first);
    }
  }
  nextPhase_ = 0;
  joining_ = joined_ = false;
  parked_ = false;
  state_ = State::Open;
}

const uint8_t* EpdiyJoin::nextPhase(const int k) {
  for (;;) {
    {
      const Guard guard(lock_);
      if (k < phases_) {
        parked_ = false;
        nextPhase_ = k + 1;
        return steps_ + k * 64;
      }
      if (!joining_) {
        state_ = State::Closed;
        return nullptr;
      }
      parked_ = true;
    }
    vTaskDelay(1);
  }
}

void EpdiyJoin::scanDone() {
  for (;;) {
    {
      const Guard guard(lock_);
      parked_ = true;
      if (!joining_) {
        state_ = State::Closed;
        return;
      }
    }
    vTaskDelay(1);
  }
}

bool EpdiyJoin::begin() {
  for (;;) {
    {
      const Guard guard(lock_);
      if (state_ == State::Open && hasRoom()) joining_ = true;
      if (state_ != State::Expected) return joining_;
    }
    vTaskDelay(1);
  }
}

// A pixel that has arrived is the same as one that never moved.
uint8_t EpdiyJoin::canonical(const uint8_t code) const {
  return last_[code] < nextPhase_ ? pairOf(to_[code], to_[code]) : code;
}

// The pass moves on while codes are given out, so what counts as arrived is
// decided once per code, under the lock.
bool EpdiyJoin::assign() {
  int phase;
  {
    const Guard guard(lock_);
    phase = nextPhase_;
    if (!hasRoom()) return false;
    int next = 0;  // the next code that may be free
    for (int w = 0; w < kChanges; ++w) {
      if (!wanted_[w]) continue;
      const uint8_t from = canonical(static_cast<uint8_t>(w >> 4));
      const int key = from << 4 | (w & 15);
      if (wanted_[key] != kHasCode) {
        while (next < 256 && used_[next]) ++next;
        if (next == 256) return false;
        // The same steps as before for now, so a pixel may switch to it at any moment.
        const uint8_t n = static_cast<uint8_t>(next++);
        for (int f = 0; f < phases_; ++f) setStep(steps_, f, n, getStep(steps_, f, from));
        last_[n] = last_[from];
        wanted_[key] = kHasCode;
        code_[key] = n;
      }
      if (key != w) {
        wanted_[w] = kSharesCode;
        code_[w] = code_[key];
      }
    }
  }
  // The running phase may have read its steps before the new codes were in them.
  for (;;) {
    {
      const Guard guard(lock_);
      if (parked_ || nextPhase_ > phase) return true;
    }
    vTaskDelay(1);
  }
}

void EpdiyJoin::endJoin() {
  memset(wanted_, 0, sizeof(wanted_));
  joining_ = false;
}

void EpdiyJoin::cancel() {
  const Guard guard(lock_);
  // Codes given out but written to no pixel: a later change may get them.
  for (int key = 0; key < kChanges; ++key) {
    if (wanted_[key] != kHasCode) continue;
    for (int f = 0; f < phases_; ++f) setStep(steps_, f, code_[key], 0);
  }
  endJoin();
}

void EpdiyJoin::commit(const bool topUpBlack) {
  const Guard guard(lock_);
  const int start = std::min(nextPhase_, phases_);
  // Leave out the leading phases that none of the changes uses.
  int skip = table_->phases;
  for (int key = 0; key < kChanges; ++key) {
    if (wanted_[key] != kHasCode) continue;
    const uint8_t pair = pairOf(key & 15, to_[key >> 4]);
    for (int f = 0; f < skip; ++f) {
      if (getStep(table_->luts, f, pair)) skip = f;
    }
  }
  // What rests now gets the table's top-up for its tone, as in a pass of its own.
  for (int c = 0; c < 256; ++c) {
    const uint8_t tone = to_[c];
    if (!used_[c] || last_[c] >= start || (tone == 0 && !topUpBlack)) continue;
    for (int f = skip; f < table_->phases; ++f) {
      const uint8_t step = getStep(table_->luts, f, pairOf(tone, tone));
      if (step) setStep(steps_, start + f - skip, static_cast<uint8_t>(c), step);
    }
  }
  int end = phases_;
  for (int key = 0; key < kChanges; ++key) {
    if (wanted_[key] != kHasCode) continue;
    const uint8_t n = code_[key];
    int at = start;
    if (last_[n] >= start) {
      at = last_[n] + 1 + hold_;
    } else {
      for (int f = start; f < phases_; ++f) setStep(steps_, f, n, 0);  // a top-up still to come
    }
    const uint8_t pair = pairOf(key & 15, to_[key >> 4]);
    for (int f = skip; f < table_->phases; ++f) {
      const uint8_t step = getStep(table_->luts, f, pair);
      if (!step) continue;
      setStep(steps_, at + f - skip, n, step);
      last_[n] = static_cast<int8_t>(at + f - skip);
    }
    end = std::max(end, last_[n] + 1 + hold_);
    used_[n] = true;
    to_[n] = key & 15;
  }
  phases_ = end;
  joined_ = true;
  endJoin();
}

}  // namespace freeink
#endif  // FREEINK_DRIVER_EPDIY
