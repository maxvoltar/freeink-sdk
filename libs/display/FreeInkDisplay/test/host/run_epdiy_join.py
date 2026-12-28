#!/usr/bin/env python3
"""Joins changes to a running pass from a second thread and checks the drive of every pixel."""
from pathlib import Path
import subprocess, tempfile

src = Path(__file__).resolve().parents[2] / 'src/driver'
stubs = {
    'esp_heap_caps.h': '''#pragma once
#include <stdlib.h>
#define MALLOC_CAP_SPIRAM 0
#define MALLOC_CAP_8BIT 0
#define heap_caps_calloc(n,s,c) calloc(n,s)
#define heap_caps_free free
''',
    'freertos/FreeRTOS.h': '#pragma once\n#define portMAX_DELAY 0\n',
    'freertos/semphr.h': '''#pragma once
#include <pthread.h>
#include <stdlib.h>
typedef pthread_mutex_t* SemaphoreHandle_t;
static inline SemaphoreHandle_t xSemaphoreCreateMutex(void){SemaphoreHandle_t m=(SemaphoreHandle_t)malloc(sizeof *m);pthread_mutex_init(m,0);return m;}
#define xSemaphoreTake(m,t) pthread_mutex_lock(m)
#define xSemaphoreGive(m) pthread_mutex_unlock(m)
''',
    'freertos/task.h': '#pragma once\n#include <unistd.h>\n#define vTaskDelay(n) usleep(50)\n',
    'BoardConfig.h': '#pragma once\n#define FREEINK_DRIVER_EPDIY 1\n',
    'epdiy.h': '''#pragma once
#include <stdint.h>
typedef struct {int phases; const uint8_t* luts; const int* phase_times;} EpdWaveformPhases;
''',
}
code = r'''
#include <atomic>
#include <cassert>
#include <cstdio>
#include "EpdiyJoin.cpp"
using namespace freeink;

enum {PHASES = 27, PIXELS = 600, STEPS = 128, MOVES = 40};
static uint8_t luts[PHASES * 64];
static const EpdWaveformPhases table = {PHASES, luts, 0};
static std::atomic<uint8_t> diff[PIXELS];
static uint8_t target[PIXELS];               // the front buffer
static uint8_t drive[PIXELS][STEPS];
static uint8_t moves[PIXELS][MOVES][2];      // {from, to} in order
static int moveCount[PIXELS], scanned;
static EpdiyJoin* join;
static unsigned seed;
static int rnd(int n) {seed = seed * 1103515245u + 12345u; return (int)((seed >> 16) % (unsigned)n);}

static void makeTable(int topUps) {
  memset(luts, 0, sizeof luts);
  for (int to = 0; to < 16; ++to) for (int from = 0; from < 16; ++from) {
    const uint8_t pair = (uint8_t)(to << 4 | from);
    if (to == from) {
      if (topUps && (to == 0 || to == 15)) setStep(luts, 10, pair, to ? 2 : 1);
      continue;
    }
    const int first = 1 + rnd(4), last = first + 3 + rnd(18);
    for (int f = first; f <= last; ++f) setStep(luts, f, pair, (uint8_t)(f == first || f == last ? 1 + rnd(2) : rnd(3)));
  }
}

static void* pass(void* arg) {
  (void)arg;
  bool present[256] = {};
  for (int i = 0; i < PIXELS; ++i) present[diff[i]] = true;
  join->open(&table, present);
  const uint8_t* steps;
  for (int k = 0; (steps = join->nextPhase(k)); ++k) {
    uint8_t row[64];
    memcpy(row, steps, 64);
    for (int i = 0; i < PIXELS; ++i) {
      drive[i][k] = getStep(row, 0, diff[i]);
      if (i % 200 == 0) usleep(30);
    }
    scanned = k + 1;
  }
  join->scanDone();
  return 0;
}

static int joinOnce(int topUps) {
  if (!join->begin()) return 0;
  uint8_t next[PIXELS];
  const int tones[4] = {0, 15, rnd(16), rnd(16)};
  const int from = rnd(PIXELS), count = rnd(PIXELS);
  int changed = 0;
  for (int i = 0; i < PIXELS; ++i) {
    next[i] = (uint8_t)((i + PIXELS - from) % PIXELS < count ? tones[(i / 7) % 4] : target[i]);
    if (next[i] != target[i]) {join->want(diff[i], next[i]); ++changed;}
  }
  if (!changed || !join->assign()) {join->cancel(); return 0;}
  for (int i = 0; i < PIXELS; ++i) {
    if (next[i] == target[i]) continue;
    diff[i] = join->code(diff[i], next[i]);
    moves[i][moveCount[i]][0] = target[i];
    moves[i][moveCount[i]++][1] = next[i];
    target[i] = next[i];
    if (i % 100 == 0) usleep(40);
  }
  join->commit(topUps);
  return 1;
}

static int trimmed(int to, int from, uint8_t* out) {
  int first = -1, last = -1;
  for (int f = 0; f < PHASES; ++f) if (getStep(luts, f, (uint8_t)(to << 4 | from))) {if (first < 0) first = f; last = f;}
  for (int f = first; f <= last; ++f) out[f - first] = getStep(luts, f, (uint8_t)(to << 4 | from));
  return last - first + 1;
}

int main(void) {
  int joined = 0, refused = 0, longest = 0;
  join = EpdiyJoin::create();
  assert(!join->begin());
  for (int round = 0; round < 150; ++round) {
    seed = (unsigned)round * 7919 + 1;
    const int topUps = round % 3 == 0;
    makeTable(topUps);
    memset(drive, 0, sizeof drive);
    memset(moveCount, 0, sizeof moveCount);
    for (int i = 0; i < PIXELS; ++i) {
      const int from = i % 3 ? 15 : 4, to = i % 5 ? from : rnd(3) * 7;
      diff[i] = (uint8_t)(to << 4 | from);
      target[i] = (uint8_t)to;
      if (to != from) {moves[i][0][0] = (uint8_t)from; moves[i][0][1] = (uint8_t)to; moveCount[i] = 1;}
    }
    join->expect();
    pthread_t t;
    pthread_create(&t, 0, pass, 0);
    int joins = 0;
    for (int n = 0; n < 6; ++n) {
      const int ok = joinOnce(topUps);
      joins += ok; refused += !ok;
      usleep((unsigned)rnd(4000));
    }
    pthread_join(t, 0);
    join->close();
    assert(!join->begin() && scanned <= EpdiyJoin::kMaxPhases);
    joined += joins;
    if (scanned > longest) longest = scanned;
    for (int i = 0; i < PIXELS; ++i) {
      if (topUps) {  // resting pixels: at most one top-up per frame, and the right one
        if (moveCount[i]) continue;
        int pushes = 0;
        for (int k = 0; k < STEPS; ++k) {pushes += drive[i][k] != 0; assert(!drive[i][k] || drive[i][k] == 2);}
        assert(target[i] == 15 ? pushes >= 1 && pushes <= 1 + joins : pushes == 0);
        continue;
      }
      int k = 0;
      for (int m = 0; m < moveCount[i]; ++m) {
        uint8_t want[PHASES];
        const int n = trimmed(moves[i][m][1], moves[i][m][0], want);
        while (k < STEPS && !drive[i][k]) ++k;
        assert(k + n <= STEPS && !memcmp(drive[i] + k, want, (size_t)n));
        k += n;
      }
      for (; k < STEPS; ++k) assert(!drive[i][k]);
    }
  }
  assert(joined > 100);
  printf("Joined passes: every pixel got each change complete and in order (%d joins, %d refused, longest %d phases)\n",
         joined, refused, longest);
  return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='epd-join-') as tmp:
    p = Path(tmp)
    for name, text in stubs.items():
        (p / name).parent.mkdir(exist_ok=True)
        (p / name).write_text(text)
    for name in ('EpdiyJoin.h', 'EpdiyJoin.cpp'):
        (p / name).write_text((src / name).read_text())
    (p / 'test.cpp').write_text(code)
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-g', '-fsanitize=address,undefined', '-I', tmp,
                    str(p / 'test.cpp'), '-o', str(p / 'test'), '-lpthread'], check=True)
    subprocess.run([str(p / 'test')], check=True)
