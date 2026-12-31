#!/usr/bin/env python3
"""Check production EPDiy refresh selection without panel hardware."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[2]
source=(root/'src/driver/EpdiyDriver.cpp').read_text()
# The namespace block from kInkLevel to its close: level tables, the gray16
# mapping, the shared planners, drawFront and the deferred-pass machinery.
ns=source[source.index('constexpr uint8_t kInkLevel'):source.index('}  // namespace')]
# The test panel is 128 pixels: let four of them wait in a quick frame.
assert 'kMaxDeferredDivisor = 64;' in ns
ns=ns.replace('kMaxDeferredDivisor = 64;','kMaxDeferredDivisor = 32;')
a=source.index('void EpdiyDriver::display(')
b=source.index('void EpdiyDriver::copyGrayscaleLsb(',a)
g=source.index('void EpdiyDriver::holdInkNextFrame(')
gray=source[g:source.index('PanelDriver& epdiyDriver()',g)]
code=r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <cstdlib>
#include <algorithm>
#include <utility>
#define MALLOC_CAP_SPIRAM 0
#define MALLOC_CAP_8BIT 0
static bool failAlloc;
static void* heap_caps_malloc(size_t n,int){return failAlloc?nullptr:malloc(n);}
static void heap_caps_free(void* p){free(p);}
struct EpdBus {};
struct PanelGeometry { uint16_t width; uint16_t height; uint16_t widthBytes; uint32_t bufferSize; };
enum class RefreshMode {Full,Half,Fast};
// Waveform tables: only the calibration table's steps are read or rewritten here.
struct EpdWaveformPhases {int phases; const uint8_t* luts; const int* phase_times;};
struct EpdWaveformMode {uint8_t type,temp_ranges; const EpdWaveformPhases* const* range_data;};
struct EpdWaveform {uint8_t num_modes,num_temp_ranges; const EpdWaveformMode* const* mode_data;};
struct my_tuned_level_t {uint8_t black,pull,clear;};
static uint8_t tunedSteps[32*64];
static const EpdWaveformPhases tunedPhases{32,tunedSteps,nullptr};
static const EpdWaveformPhases* tunedRanges[]={&tunedPhases};
static const EpdWaveformMode tunedMode{0,1,tunedRanges};
static const EpdWaveformMode* tunedModes[]={&tunedMode};
static EpdWaveform MY_WAVEFORM,fastWave,shortDWave,tunedWave{1,1,tunedModes};
static std::string calls;
static const EpdWaveform* selected;
static int lastMode;  // MODE_GC16 / MODE_DU of the last panel call
static bool g_started=true,g_basePending,g_resyncPending,g_firstFrameAllPixels,g_glassFromBeforeBoot,g_glassMatchesFront=true,g_grayApprox,g_afterQuickFrame,g_skipTopUps;
static std::atomic<bool> g_slowPixelsLeft{false};
static unsigned changed;
static uint32_t expandFrame(const uint8_t*) {return changed;}
enum EpdDrawError {EPD_DRAW_SUCCESS=0, EPD_DRAW_EMPTY_LINE_QUEUE=1, FAILED=2, EPD_DRAW_FAILED_ALLOC=0x10};
static EpdDrawError drawError=EPD_DRAW_SUCCESS;
#define LOG_INF(tag, ...) ((void)std::printf(__VA_ARGS__))
#define LOG_ERR(tag, ...) ((void)0)
static int64_t fakeNowUs=0;
static int64_t esp_timer_get_time(){return fakeNowUs;}
// Upstream's rails hold power kPowerHoldUs after every frame. The timer never
// fires on the host, so '-' only appears via powerOffLocked (a failed draw);
// the first frame powers up and the rest ride the held rails.
using esp_timer_handle_t=void*;
static esp_timer_handle_t g_powerOffTimer=(void*)3;
static void esp_timer_stop(esp_timer_handle_t){}
constexpr int ESP_OK=0;
static int esp_timer_start_once(esp_timer_handle_t,uint64_t){return ESP_OK;}
static bool g_powered=false;
static void powerOffLocked(){if(g_powered)calls+='-';g_powered=false;}
static constexpr uint64_t kPowerHoldUs=1000*1000,kTypingPowerHoldUs=3000*1000;
typedef int TickType_t;
static void epd_poweron(){calls+='+';}
static bool powerGood=true;
namespace metalioplus {bool panelPowerGood(){return powerGood;}}
static int epd_ambient_temperature(){return 25;}
static const EpdWaveform* my_waveform_fast(){return &fastWave;}
static const EpdWaveform* my_waveform_short_du(){return &shortDWave;}
static const EpdWaveform* my_waveform_tuned(){return &tunedWave;}
#define MY_WAVEFORM_HAS_TUNED 1
static void epd_hl_waveform(void*,const EpdWaveform* wave){selected=wave;}
static constexpr int MODE_GC16=0,MODE_DU=1,MODE_PACKING_1PPB_DIFFERENCE=0;
using EpdDrawMode=int;
struct EpdRect {int x,y,width,height;};
static EpdRect epd_full_screen(){return {0,0,16,8};}
static void epd_difference_image_cropped(...){}
static EpdDrawError epd_draw_base(...){calls+='A';return drawError;}
struct Display {int bus_speed;};
static Display* epd_get_display(){static Display d{40};return &d;}
static void epd_set_lcd_pixel_clock_MHz(int){}
static EpdDrawError epd_hl_update_screen(void*,int mode,int){calls+='D';lastMode=mode;return drawError;}
// DU runs through the every-pixel update too; 'D' marks it by its mode.
static uint8_t drawnFrom[64],drawnSteps[32*64];
static EpdDrawError epd_hl_update_screen_full(void*,int mode,int);
static EpdDrawError epd_hl_update_screen_from_white(void*,int mode,int){assert(selected);calls+='R';lastMode=mode;return drawError;}
static EpdDrawError epd_clear_once_checked(){calls+='C';return EPD_DRAW_SUCCESS;}
static int epd_last_leading_skip(){return 0;}
static int epd_last_trailing_skip(){return 0;}
static int epd_width(){return 16;}
static int epd_height(){return 8;}
static uint8_t frontFb[64];
static uint8_t backFb[64];  // EPDiy's second plane: the clean-from-front rewrite targets it
static uint8_t* epd_hl_get_framebuffer(void*) {return frontFb;}
struct Hl {uint8_t* front_fb; uint8_t* back_fb; uint8_t* difference_fb; bool* dirty_lines; uint8_t* dirty_columns; const EpdWaveform* waveform;};
static uint8_t dirtyColumns[8];static bool dirtyLines[8];
static uint8_t diffFb[128];  // one code per pixel, even pixel first
static Hl g_hl{frontFb,backFb,diffFb,dirtyLines,dirtyColumns,nullptr};
static EpdDrawError epd_hl_update_screen_full(void*,int mode,int){
 calls+=mode==MODE_DU?'D':'F';lastMode=mode;memcpy(drawnFrom,backFb,sizeof(drawnFrom));memcpy(drawnSteps,tunedSteps,sizeof(drawnSteps));return drawError;}
// FreeRTOS stubs: the pass task never runs on the host, so the tests drive
// the worker's half of the protocol by hand through completeQueuedPass(),
// which gives one completion token per queued draw.
using TaskHandle_t=void*; using SemaphoreHandle_t=void*; using BaseType_t=int; using UBaseType_t=unsigned;
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY 0
#define pdMS_TO_TICKS(x) (x)
static int taskCreateOk=1;
static int delayedCompletion=0;
static int semTokens=0;  // binary semaphore: a give with a token pending is lost
static SemaphoreHandle_t xSemaphoreCreateBinary(){return (void*)2;}
static void vSemaphoreDelete(SemaphoreHandle_t){}
static BaseType_t xSemaphoreTake(SemaphoreHandle_t h,int){if(h==(void*)1)return 1;  // g_powerLock: always held
 if(delayedCompletion && --delayedCompletion==0) ++semTokens;
 if(semTokens<=0)return 0;
 --semTokens;return 1;}
static void xSemaphoreGive(SemaphoreHandle_t h){if(h==(void*)1)return;if(semTokens<1)++semTokens;}
static void completeQueuedPass(){xSemaphoreGive((void*)2);}
static void xTaskNotifyGive(TaskHandle_t){}
static int ulTaskNotifyTake(int,int){return 0;}
static BaseType_t xTaskCreatePinnedToCoreWithCaps(void(*)(void*),const char*,int,void*,UBaseType_t,TaskHandle_t* out,UBaseType_t,int){if(taskCreateOk)*out=(void*)1;return taskCreateOk;}
static BaseType_t xTaskCreatePinnedToCore(void(*)(void*),const char*,int,void*,UBaseType_t,TaskHandle_t* out,UBaseType_t){if(taskCreateOk)*out=(void*)1;return taskCreateOk;}
// The pass's side of a join has its own test (run_epdiy_join.py).
struct EpdiyJoin {
 bool isOpen=false,joining=false,fits=true,topUp=false,hasJoined=false;int wants=0,announced=0,opened=0;
 static EpdiyJoin* create(){return nullptr;}
 void expect(){++announced;isOpen=true;}
 void close(){isOpen=hasJoined=false;}
 bool expected() const {return isOpen;}
 bool joined() const {return hasJoined;}
 void open(const EpdWaveformPhases*,const bool* present){++opened;assert(present[0xFF]);}
 const uint8_t* nextPhase(int k){return k<5?tunedSteps+k*64:nullptr;}
 void scanDone(){isOpen=false;}
 bool begin(){assert(!joining);joining=isOpen;wants=0;return isOpen;}
 void want(uint8_t code,uint8_t to){assert(joining && code>>4!=to);++wants;}
 bool assign(){assert(wants);return fits;}
 uint8_t code(uint8_t code,uint8_t to) const {return static_cast<uint8_t>(to<<4|code>>4);}
 void commit(bool top){assert(joining);joining=false;topUp=top;}
 void cancel(){assert(joining);joining=false;}
};
using esp_log_level_t=int;
constexpr int ESP_LOG_WARN=2;
static esp_log_level_t esp_log_level_get(const char*){return 3;}
static void esp_log_level_set(const char*,int){}
static SemaphoreHandle_t g_powerLock=(void*)1;  // mutex: take always succeeds on the host
struct Geometry {uint32_t bufferSize;};
struct EpdiyDriver {
 PanelGeometry geometry() const {return {16,8,8,16};}
 bool supportsAsyncDisplay() const;
 void display(EpdBus&,const uint8_t*,const uint8_t*,RefreshMode,bool);
 bool displayStart(EpdBus&,const uint8_t*,const uint8_t*,RefreshMode,bool);
 void displayFinish(EpdBus&,const uint8_t*);
 bool displayGray16Image(EpdBus&,const uint8_t*,bool,bool,bool=false);
 void holdInkNextFrame();
 bool quickNextFrame();bool slowPixelsLeft() const;bool refreshBusy(EpdBus&) const;
 bool displayGray16ImageStart(EpdBus&,const uint8_t*,bool,bool,bool*);
 bool joinGray16Image(const uint8_t*,bool);
};
static EpdiyDriver& epdiyDriver(){static EpdiyDriver d;return d;}
'''+ns+source[a:b]+gray+r'''
int main() {
 EpdBus bus; EpdiyDriver driver; uint8_t fb=0;
 auto clear=[&]() {calls.clear();selected=nullptr;lastMode=-1;};
 auto run=[&](RefreshMode mode) {clear();driver.display(bus,&fb,nullptr,mode,false);};
 // Blocking B/W path (worker creation disabled): DU on the short table for
 // small fast changes, reinforced GC16 above the quarter-screen threshold.
 taskCreateOk=0;g_passTask=0;g_passInFlight=false;
 changed=1;run(RefreshMode::Fast);assert(calls=="+D" && lastMode==MODE_DU && selected==&shortDWave);
 changed=4;run(RefreshMode::Fast);assert(calls=="D" && lastMode==MODE_DU && selected==&shortDWave);
 for(unsigned n : {5u,100000u}) {changed=n;run(RefreshMode::Fast);assert(calls=="F" && lastMode==MODE_GC16 && selected==&fastWave);}
 changed=0;run(RefreshMode::Fast);assert(calls=="");
 g_glassMatchesFront=false;changed=1;run(RefreshMode::Fast);assert(calls=="D");
 g_glassMatchesFront=true;
 // Half and Full drive every pixel through the built-in wave.
 run(RefreshMode::Half);assert(calls=="F" && selected==&MY_WAVEFORM);
 run(RefreshMode::Full);assert(calls=="F" && selected==&MY_WAVEFORM);
 // The first frame after boot drives the glass to white, then draws from
 // white: the glass may still show the image from before the boot.
 g_firstFrameAllPixels=true;changed=1;run(RefreshMode::Fast);assert(calls=="RR" && selected==&MY_WAVEFORM && !g_firstFrameAllPixels);
 powerGood=false;g_firstFrameAllPixels=true;run(RefreshMode::Fast);assert(g_firstFrameAllPixels && g_resyncPending);
 powerGood=true;run(RefreshMode::Fast);assert(calls=="+RR" && !g_firstFrameAllPixels);
 g_resyncPending=true;changed=1;run(RefreshMode::Fast);assert(calls=="F" && selected==&MY_WAVEFORM && !g_resyncPending);
 g_basePending=true;changed=1;run(RefreshMode::Fast);assert(!g_basePending);
 g_started=false;changed=1;run(RefreshMode::Fast);assert(calls=="");
 g_started=true;
 // Deferred B/W path: small fast changes queue a Du pass and return true;
 // nothing-at-all and power-down requests complete inline instead.
 taskCreateOk=1;g_passTask=0;g_passInFlight=false;
 clear();changed=1;assert(driver.displayStart(bus,&fb,nullptr,RefreshMode::Fast,false));
 assert(calls=="" && g_passInFlight && g_queuedDraw==Draw::Du && !g_queuedGrayApprox);
 completeQueuedPass();
 clear();changed=100000;assert(driver.displayStart(bus,&fb,nullptr,RefreshMode::Fast,false));
 assert(calls=="" && g_queuedDraw==Draw::Gc16Reinforced);
 completeQueuedPass();
 clear();changed=0;g_glassMatchesFront=true;assert(!driver.displayStart(bus,&fb,nullptr,RefreshMode::Fast,false));
 assert(calls=="" && !g_passInFlight);
 driver.displayFinish(bus,&fb);  // no flight pending: the worker's completions ran by hand
 clear();changed=1;assert(!driver.displayStart(bus,&fb,nullptr,RefreshMode::Fast,true));
 assert(calls=="D");  // a turnOff request completes inline, never deferred
 // No worker at all: the start falls back to the inline blocking draw.
 taskCreateOk=0;g_passTask=0;g_passInFlight=false;
 clear();changed=1;assert(!driver.displayStart(bus,&fb,nullptr,RefreshMode::Fast,false) && calls=="D");
 // 16-level images, blocking path.
 taskCreateOk=0;g_passTask=0;g_passInFlight=false;
 uint8_t image[64]={0xB1,0xF0};  // ink 11,1 then 15,0; the rest white
 g_started=false;clear();assert(!driver.displayGray16Image(bus,image,true,false) && calls=="");
 g_started=true;g_glassMatchesFront=true;
 g_basePending=true;calls.clear();
 assert(driver.displayGray16Image(bus,image,true,false) && calls=="F" && selected==&MY_WAVEFORM && !g_basePending);
 assert(frontFb[0]==0xD4 && frontFb[1]==0xF0 && frontFb[2]==0xFF);
 assert(!driver.displayGray16Image(bus,nullptr,true,false) && calls=="F");
 // fast: an unchanged image draws nothing at all.
 calls.clear();assert(driver.displayGray16Image(bus,image,true,true) && calls=="");
 // A small fast change takes the whole-panel pass, never DU.
 image[3]=0x08;calls.clear();
 assert(driver.displayGray16Image(bus,image,true,true) && calls=="F");
 assert(frontFb[3]==0x6F && selected==&fastWave && !g_grayApprox && g_glassMatchesFront);
 calls.clear();assert(driver.displayGray16Image(bus,image,true,true) && calls=="");  // now a true no-op
 g_glassMatchesFront=false;calls.clear();assert(driver.displayGray16Image(bus,image,true,true) && calls=="F");
 g_resyncPending=true;calls.clear();assert(driver.displayGray16Image(bus,image,true,true) && calls=="F" && selected==&MY_WAVEFORM && !g_resyncPending);
 drawError=FAILED;calls.clear();assert(!driver.displayGray16Image(bus,image,true,false));drawError=EPD_DRAW_SUCCESS;
 // Calibration table in use: the tuned mapping, tuned for small and large
 // changes alike (no DU for 16-level images).
 // The B/W frames above left built-in ink on the glass, so the first
 // calibrated image clears from the recorded level, not the small-change path.
 g_tuned=true;g_glassMatchesFront=true;uint8_t direct[64]={0xB1,0xF0};
 calls.clear();assert(driver.displayGray16Image(bus,direct,true,true) && calls=="CF");
 assert(frontFb[0]==0xE4 && frontFb[1]==0xF0 && frontFb[2]==0xFF);
 for(int i=10;i<26;++i) direct[i]=0x21;  // 16 changed bytes: a small change
 calls.clear();assert(driver.displayGray16Image(bus,direct,true,true) && calls=="F" && selected==&tunedWave);
 for(int i=30;i<47;++i) direct[i]=0x21;  // 17 more: a large change
 calls.clear();assert(driver.displayGray16Image(bus,direct,true,true) && calls=="F" && selected==&tunedWave);
 // A clean image after a known one: the clear cycle, then old ink that turns
 // white is cleared from its recorded level and the rest is drawn from white.
 memcpy(backFb,frontFb,sizeof(backFb));direct[1]=0;calls.clear();
 assert(driver.displayGray16Image(bus,direct,true,false) && calls=="CF" && selected==&tunedWave);
 assert(drawnFrom[1]==0xF0 && frontFb[1]==0xFF && drawnFrom[0]==0xFF && frontFb[0]==0xE4 && drawnFrom[2]==0xFF);
 // Unless the glass still holds a frame from before the boot: that gets the white pass.
 g_glassFromBeforeBoot=true;calls.clear();
 assert(driver.displayGray16Image(bus,direct,true,false) && calls=="RCR" && !g_glassFromBeforeBoot);
 // Or a frame that failed: its record may be wrong.
 g_glassMatchesFront=false;calls.clear();assert(driver.displayGray16Image(bus,direct,true,false) && calls=="CR");
 g_resyncPending=true;calls.clear();assert(driver.displayGray16Image(bus,direct,true,true) && calls=="F" && selected==&MY_WAVEFORM && !g_resyncPending);
 // Builtin-table ink (an every-pixel or changed-pixels frame) sits deeper than
 // the calibration table's clearing reaches: the next image clears it from the
 // recorded level when the glass matches, or from a cleared screen otherwise.
 g_builtinInk=true;g_glassMatchesFront=true;calls.clear();
 assert(driver.displayGray16Image(bus,direct,true,true) && calls=="CF");
 g_glassMatchesFront=false;calls.clear();assert(driver.displayGray16Image(bus,direct,true,false) && calls=="CR");
 g_builtinInk=false;g_glassMatchesFront=true;g_grayApprox=false;calls.clear();
 assert(driver.displayGray16Image(bus,direct,true,true) && calls=="");
 // The first frame under calibration takes the table's own clean pass (clear
 // once, then from white), not the built-in wave.
 g_firstFrameAllPixels=true;calls.clear();
 assert(driver.displayGray16Image(bus,direct,true,true) && calls=="CR" && !g_firstFrameAllPixels);
 // The frame from before the boot gets the full table's white pass ahead of the clear cycle.
 g_firstFrameAllPixels=g_glassFromBeforeBoot=true;calls.clear();
 assert(driver.displayGray16Image(bus,direct,true,true) && calls=="RCR" && !g_glassFromBeforeBoot);
 // No memory for the white pass: the frame fails and stays owed its cleanup.
 g_firstFrameAllPixels=g_glassFromBeforeBoot=true;failAlloc=true;calls.clear();
 assert(!driver.displayGray16Image(bus,direct,true,true) && calls=="" && g_glassFromBeforeBoot && g_firstFrameAllPixels);
 failAlloc=false;assert(driver.displayGray16Image(bus,direct,true,true) && calls=="RCR");
 // A completed pass and a late worker each contribute exactly one completion.
 semTokens=0;g_passTask=(void*)1;g_passInFlight=false;
 clear();changed=1;
 assert(driver.displayStart(bus,&fb,nullptr,RefreshMode::Fast,false));  // pass A queued
 completeQueuedPass();  // A completes with no waiter: its token stays given
 g_resyncPending=false;
 assert(driver.displayStart(bus,&fb,nullptr,RefreshMode::Fast,false));  // pass B queued
 delayedCompletion=2;
 driver.displayFinish(bus,&fb);
 assert(!delayedCompletion && !semTokens && !g_passInFlight);
 g_resyncPending=false;g_glassMatchesFront=true;g_passInFlight=false;
 // Inline gray draw with no worker: the consumed flag reports whether the
 // image reached the glass, so the facade's async entry can return false on
 // failure and the caller falls back instead of keeping a stale screen.
 taskCreateOk=0;g_passTask=0;g_passInFlight=false;
 uint8_t inlineImg[64];memcpy(inlineImg,direct,sizeof(inlineImg));inlineImg[9]=0x21;  // a gray byte changes
 drawError=FAILED;bool consumed=false;
 assert(!driver.displayGray16ImageStart(bus,inlineImg,true,true,&consumed) && !consumed);
 drawError=EPD_DRAW_SUCCESS;consumed=false;inlineImg[10]=0x21;
 assert(!driver.displayGray16ImageStart(bus,inlineImg,true,true,&consumed) && consumed);
 // 16-level deferred start: small changes queue the tuned pass too.
 taskCreateOk=1;g_passTask=0;g_passInFlight=false;g_tuned=true;
 uint8_t queued[64];memcpy(queued,direct,sizeof(queued));queued[5]=0x21;  // one gray byte changes
 calls.clear();
 assert(driver.displayGray16ImageStart(bus,queued,true,true,&consumed));
 assert(consumed && calls=="" && g_passInFlight && g_queuedDraw==Draw::Tuned && !g_queuedGrayApprox);
 completeQueuedPass();
 calls.clear();memset(queued,0x00,sizeof(queued));  // every byte changes: whole-panel tuned
 assert(driver.displayGray16ImageStart(bus,queued,true,true,&consumed));
 assert(consumed && calls=="" && g_passInFlight && g_queuedDraw==Draw::Tuned && !g_queuedGrayApprox);
 completeQueuedPass();
 const uint8_t readOnly[64]={0x21};
 assert(driver.displayGray16Image(bus,readOnly,true,false,true) && frontFb[0]==0x12);
 // Held ink: the draw gets the table without the black-to-black steps, every
 // pixel keeps its recorded start, and the table is put back after it.
 taskCreateOk=0;g_passTask=0;g_passInFlight=false;waitPass();
 for(int f=0;f<32;++f)tunedSteps[f*64]=0xE4;
 uint8_t before[sizeof(tunedSteps)];memcpy(before,tunedSteps,sizeof(before));
 uint8_t ink[64]={0xFF,0xE5,0x00,0xF0};
 assert(driver.displayGray16Image(bus,ink,true,true) && drawnSteps[0]==0xE4);
 memcpy(backFb,frontFb,sizeof(backFb));
 ink[40]=0x10;driver.holdInkNextFrame();calls.clear();
 assert(driver.displayGray16Image(bus,ink,true,true) && calls=="F" && selected==&tunedWave);
 assert(!memcmp(drawnFrom,backFb,sizeof(backFb)));
 for(int f=0;f<32;++f) assert(drawnSteps[f*64]==0x24);
 assert(!memcmp(tunedSteps,before,sizeof(before)));
 // Once only, and not for an inverted image.
 ink[41]=0x10;assert(driver.displayGray16Image(bus,ink,true,true) && drawnSteps[0]==0xE4);
 driver.holdInkNextFrame();assert(driver.displayGray16Image(bus,ink,true,true,true) && drawnSteps[0]==0xE4);
 // Quick frames. A table that drives gray to another gray late (phase 20) and
 // everything else early (phase 3): the late pixels keep the gray on the glass.
 memset(tunedSteps,0,sizeof(tunedSteps));
 const auto step=[&](int f,int to,int from,int drive){tunedSteps[f*64+to*4+from/4]|=drive<<(6-2*(from%4));};
 for(int to=0;to<16;++to)for(int from=0;from<16;++from){
  if(to==from)continue;
  step(3,to,from,to>from?2:1);
  if(from!=15&&to!=15&&to!=0)step(20,to,from,1);
 }
 uint8_t keys[64]={};keys[0]=0x35;keys[1]=0x30;
 assert(driver.displayGray16Image(bus,keys,true,true) && frontFb[0]==0xAC && frontFb[1]==0xFC);
 memcpy(backFb,frontFb,sizeof(backFb));
 uint8_t pressed[64]={};pressed[0]=0xF7;pressed[1]=0x02;pressed[2]=0xF0;  // 3>15 5>7 3>0 0>2 0>15
 taskCreateOk=1;g_passTask=0;g_passInFlight=false;
 assert(driver.quickNextFrame());
 assert(driver.displayGray16ImageStart(bus,pressed,true,true,&consumed) && g_queuedDraw==Draw::TunedQuick);
 completeQueuedPass();
 // Only 5>7 waits; its old gray is what the front buffer records.
 assert(frontFb[0]==0xA0 && frontFb[1]==0xDF && frontFb[2]==0xF0);
 assert(driver.slowPixelsLeft());
 memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
 // The same image as an ordinary frame brings it along, and only then is it free.
 // It tops up neither black nor white again; the frame after it does.
 assert(driver.displayGray16ImageStart(bus,pressed,true,true,&consumed) && g_queuedDraw==Draw::Tuned && frontFb[0]==0x80);
 assert(!driver.slowPixelsLeft());
 memcpy(before,tunedSteps,sizeof(before));tunedSteps[0]|=0x40;tunedSteps[63]|=0x02;
 assert(drawFront(g_queuedDraw) && !(drawnSteps[0]&0xC0) && !(drawnSteps[63]&3) && (tunedSteps[0]&0x40) && (tunedSteps[63]&3)==2);
 assert(drawFront(Draw::Tuned) && (drawnSteps[0]&0x40) && (drawnSteps[63]&3)==2);
 memcpy(tunedSteps,before,sizeof(before));
 completeQueuedPass();waitPass();memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
 assert(!driver.displayGray16ImageStart(bus,pressed,true,true,&consumed) && consumed);
 // A menu over a page: quick and held together. Black gets no top-up, the slow
 // pixel waits, and the held frame that follows draws only that pixel.
 pressed[0]=0xF3;  // 7>3, slow
 pressed[4]=0xF0;
 memcpy(before,tunedSteps,sizeof(before));for(int f=0;f<4;++f){tunedSteps[f*64]|=0x40;tunedSteps[f*64+63]|=0x02;}
 assert(driver.quickNextFrame());driver.holdInkNextFrame();
 assert(driver.displayGray16Image(bus,pressed,true,true) && !(drawnSteps[0]&0xC0) && (tunedSteps[0]&0x40) && (drawnSteps[63]&3)==2);
 assert(frontFb[0]==0x80 && frontFb[4]==0xF0 && driver.slowPixelsLeft());
 memcpy(tunedSteps,before,sizeof(before));memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
 driver.holdInkNextFrame();
 assert(driver.displayGray16ImageStart(bus,pressed,true,true,&consumed) && g_queuedDraw==Draw::TunedHold);
 assert(frontFb[0]==0xC0 && !driver.slowPixelsLeft());
 completeQueuedPass();waitPass();memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
 // A quick frame with nothing slow leaves nothing behind.
 pressed[5]=0xF0;assert(driver.quickNextFrame());
 assert(driver.displayGray16ImageStart(bus,pressed,true,true,&consumed) && !driver.slowPixelsLeft());
 completeQueuedPass();waitPass();memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
 // More than a sliver would wait: an ordinary frame, with nothing left out.
 for(int i=20;i<24;++i)pressed[i]=0x55;
 memset(backFb+20,0xCC,4);
 assert(driver.quickNextFrame() && driver.displayGray16ImageStart(bus,pressed,true,true,&consumed));
 assert(g_queuedDraw==Draw::Tuned && frontFb[20]==0xAA);
 completeQueuedPass();waitPass();
 // Joining: a quick image goes into the quick pass in flight, without waiting.
 memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
 EpdiyJoin pass;g_join=&pass;
 const auto recode=[&](){for(int i=0;i<128;++i){const auto tone=[&](const uint8_t* fb){return (fb[i/2]>>(i&1?4:0))&15;};
  diffFb[i]=static_cast<uint8_t>(tone(frontFb)<<4|tone(backFb));}};
 uint8_t first[64];memcpy(first,pressed,sizeof(first));first[40]=0xF0;  // 0>15 on pixel 80
 assert(driver.quickNextFrame() && driver.displayGray16ImageStart(bus,first,true,true,&consumed));
 assert(g_queuedDraw==Draw::TunedQuick && pass.announced==1);recode();
 uint8_t second[64];memcpy(second,first,sizeof(second));
 second[40]=0x00;second[41]=0x0F;  // the pixel in flight back to white, and a new one
 assert(!driver.joinGray16Image(second,true));  // not asked to be quick
 assert(driver.quickNextFrame() && !driver.joinGray16Image(second,false));
 pass.fits=false;const uint8_t inFlight=frontFb[40];
 assert(!driver.joinGray16Image(second,true) && frontFb[40]==inFlight && !pass.joining);
 pass.fits=true;driver.holdInkNextFrame();
 assert(driver.joinGray16Image(second,true) && pass.wants==2 && !pass.topUp && !pass.joining);
 assert(frontFb[40]==0xFF && diffFb[80]==0xF0 && frontFb[41]==0x0F && diffFb[83]==0x0F);
 assert(!g_quickOnce && !g_holdInkOnce && g_passInFlight && !driver.slowPixelsLeft());
 // A gray to another gray waits, as in a quick frame of its own.
 second[20]=0x35;second[42]=0xF0;
 assert(driver.quickNextFrame() && driver.joinGray16Image(second,true) && pass.wants==1 && pass.topUp);
 assert(frontFb[20]==0xAA && frontFb[42]==0xF0 && driver.slowPixelsLeft());
 // Nothing else to change: done without a new code.
 assert(driver.quickNextFrame() && driver.joinGray16Image(second,true) && pass.wants==0 && driver.slowPixelsLeft());
 // The pass has ended: the frame waits for its own.
 pass.close();assert(driver.quickNextFrame() && !driver.joinGray16Image(second,true));
 completeQueuedPass();waitPass();memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
 assert(driver.quickNextFrame() && driver.displayGray16ImageStart(bus,first,true,true,&consumed));
 completeQueuedPass();waitPass();memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
 // A queued pass goes to EPDiy one phase at a time and ends in the record of the glass.
 const auto queue=[&](int i){first[i]=0xF0;calls.clear();
  assert(driver.quickNextFrame() && driver.displayGray16ImageStart(bus,first,true,true,&consumed) && driver.refreshBusy(bus));};
 const auto settle=[&](){completeQueuedPass();waitPass();memcpy(backFb,frontFb,sizeof(backFb));g_glassMatchesFront=true;
  g_builtinInk=g_resyncPending=false;drawError=EPD_DRAW_SUCCESS;};
 queue(43);assert(drawFront(g_queuedDraw));
 assert(calls=="AAAAA" && pass.opened==1 && !memcmp(backFb,frontFb,sizeof(backFb)));settle();
 // A line fault: the redraw is an ordinary quick frame, but once a change has
 // joined, only a cleared screen is a sure start.
 queue(44);drawError=EPD_DRAW_EMPTY_LINE_QUEUE;assert(!drawFront(g_queuedDraw));
 assert(calls=="AF" && selected==&tunedWave && g_resyncPending && memcmp(backFb,frontFb,sizeof(backFb)));settle();
 queue(45);pass.hasJoined=true;drawError=EPD_DRAW_EMPTY_LINE_QUEUE;assert(!drawFront(g_queuedDraw));
 assert(calls=="ACR" && selected==&tunedWave && g_resyncPending);settle();pass.close();
 // A frame that the caller waits for has nothing to join it: the ordinary call.
 first[46]=0xF0;calls.clear();
 assert(driver.quickNextFrame() && driver.displayGray16Image(bus,first,true,true) && calls=="F" && pass.opened==3);
 memcpy(backFb,frontFb,sizeof(backFb));
 g_quickOnce=false;g_join=nullptr;
 memcpy(pressed,first,sizeof(first));
 // One shot, and not without the calibration table.
 memcpy(backFb,frontFb,sizeof(backFb));pressed[3]=0xF0;
 assert(driver.displayGray16ImageStart(bus,pressed,true,true,&consumed) && g_queuedDraw==Draw::Tuned);
 completeQueuedPass();waitPass();
 taskCreateOk=0;g_passTask=0;
 g_tuned=false;
 assert(!driver.quickNextFrame());
 assert(driver.displayGray16Image(bus,readOnly,true,false,true) && frontFb[0]==(kInkLevel[13] | (kInkLevel[14]<<4)));
 puts("EPDiy refresh policy: DU small changes, deferred start/finish, gray16 snap convergence, thresholds and cleanup passed");
}
'''
code='#include <atomic>\n#include <initializer_list>\n'+code
with tempfile.TemporaryDirectory(prefix='epdiy-policy-') as tmp:
 p=Path(tmp);(p/'test.cpp').write_text(code)
 subprocess.run(['c++','-std=c++17','-Wall','-Wextra','-Werror','-fsanitize=address,undefined',str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
