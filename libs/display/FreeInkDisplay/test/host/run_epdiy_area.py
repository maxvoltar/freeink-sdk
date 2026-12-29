#!/usr/bin/env python3
"""Check the drive of every pixel in an area frame (epdiyGc16AreaNextFrame) with the real waveform."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[2]
waves=root.parent/'epdiy/src/waveforms'
s=(root/'src/driver/EpdiyDriver.cpp').read_text()
a=s.index('// Around g_area, black next to')
b=s.index('// Which pass a B/W request wants.',a)
code=r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
extern "C" {
#include "my_waveform.h"
}
struct EpdRect {int x,y,width,height;};  // epdiy.h needs ESP-IDF
enum EpdDrawError {EPD_DRAW_SUCCESS=0,EPD_DRAW_EMPTY_LINE_QUEUE=8};
enum EpdDrawMode {MODE_GC16=2,MODE_PACKING_1PPB_DIFFERENCE=0x100};
constexpr int W=32,H=16;
static uint8_t front[W*H/2],back[W*H/2],codes[W*H],columns[W/2];
static bool lines[H];
struct Hl {uint8_t *front_fb,*back_fb,*difference_fb;bool* dirty_lines;uint8_t* dirty_columns;const EpdWaveform* waveform;};
static Hl g_hl{front,back,codes,lines,columns,&MY_WAVEFORM};
static EpdRect g_area;
static int epd_width(){return W;}
static int epd_height(){return H;}
static EpdRect epd_full_screen(){return {0,0,W,H};}
static uint8_t tone(const uint8_t* fb,int x,int y){const uint8_t b=fb[(y*W+x)/2];return x&1?b>>4:b&15;}
static void set(uint8_t* fb,int x,int y,int t){uint8_t& b=fb[(y*W+x)/2];b=x&1?(b&0x0F)|t<<4:(b&0xF0)|t;}
static EpdRect epd_difference_image_cropped(const uint8_t* to,const uint8_t* from,EpdRect,uint8_t* out,bool*,uint8_t*){
 for(int y=0;y<H;++y)for(int x=0;x<W;++x)out[y*W+x]=tone(to,x,y)<<4|tone(from,x,y);
 return {0,0,W,H};}
static std::string drive[H][W];
static std::string steps(uint8_t c){  // of a pair in the full table
 const EpdWaveformPhases* t=MY_WAVEFORM.mode_data[1]->range_data[0];std::string s;
 for(int f=0;f<t->phases;++f)s+=".BW?"[t->luts[f*64+(c>>4)*4+(c&15)/4]>>(6-2*(c&3))&3];
 return s;}
static EpdDrawError result=EPD_DRAW_SUCCESS;
static EpdDrawError epd_draw_base(EpdRect,const uint8_t* data,EpdRect,EpdDrawMode,int,const bool* l,const uint8_t* c,const EpdWaveform*,const EpdRect*){
 for(int y=0;y<H;++y)for(int x=0;x<W;++x)
  drive[y][x]=l[y]&&(c[x/2]>>(4*(x&1))&15)?steps(data[y*W+x]):"";
 return result;}
'''+s[a:b]+r'''
static int count(const std::string& s,char c){return static_cast<int>(std::count(s.begin(),s.end(),c));}
static void check(int paper,EpdRect area){
 g_area=area;
 const std::string rest=steps(paper?0xFF:0x00);
 for(int y=0;y<H;++y)for(int x=0;x<W;++x){set(front,x,y,paper);set(back,x,y,paper);}
 const int cx=area.x+area.width/2,cy=area.y+area.height/2;
 set(front,cx,cy,15-paper);                                   // changes
 set(back,cx+1,cy,paper?14:1);                                // has the rim's difference byte
 updateAreaFull(25);
 const char push=paper?'W':'B',other=paper?'B':'W';
 for(int y=0;y<H;++y)for(int x=0;x<W;++x){
  const std::string& d=drive[y][x];
  const int dx=std::max({area.x-x,x-(area.x+area.width-1),0}),dy=std::max({area.y-y,y-(area.y+area.height-1),0});
  const int away=std::max(dx,dy);
  if(x==cx&&y==cy)assert(d==steps(paper?0x0F:0xF0));
  else if(away==0)assert(d==rest);                            // full clearing pulses
  else if(away<=kAreaRimPixels){
   assert(count(d,push)==kAreaRimPushes&&count(d,other)==0);
   assert(d.rfind(push)==rest.rfind(push));                   // ends with the area
  }else if(away>kAreaRimPixels+1)assert(count(d,push)+count(d,other)==0);
  else assert(count(d,other)==0);                             // columns go by two pixels
 }
 assert(memcmp(front,back,sizeof(front))==0);
}
int main(){
 my_waveform_init();
 std::vector<std::string> before;for(int c=0;c<256;++c)before.push_back(steps(c));
 for(int paper:{0,15})for(EpdRect r:{EpdRect{8,4,12,7},EpdRect{9,5,11,6},EpdRect{0,0,10,6},EpdRect{21,9,11,7},EpdRect{0,0,W,H}})check(paper,r);
 for(int c=0;c<256;++c)assert(steps(c)==before[c]);           // the table is as it was
 set(front,3,3,0);set(back,3,3,15);result=EPD_DRAW_EMPTY_LINE_QUEUE;
 assert(updateAreaFull(25)==EPD_DRAW_EMPTY_LINE_QUEUE&&tone(back,3,3)==15);  // a failed frame is not recorded
 for(int c=0;c<256;++c)assert(steps(c)==before[c]);
 puts("Area frame: full table inside, a few same-color pushes on its rim, nothing beyond; table restored");
}
'''
stub='#pragma once\n#define ESP_LOGI(...)\n#define ESP_LOGE(...)\n#define ESP_LOGW(...)\n'
heap='#pragma once\n#include <stdlib.h>\n#define MALLOC_CAP_SPIRAM 0\n#define MALLOC_CAP_8BIT 0\n#define MALLOC_CAP_INTERNAL 0\n#define heap_caps_malloc(n,c) malloc(n)\n#define heap_caps_calloc(a,b,c) calloc(a,b)\n#define heap_caps_free free\n'
with tempfile.TemporaryDirectory(prefix='epdiy-area-') as tmp:
 p=Path(tmp)
 (p/'esp_log.h').write_text(stub);(p/'esp_heap_caps.h').write_text(heap);(p/'test.cpp').write_text(code)
 flags=['-g','-fsanitize=address,undefined','-I'+tmp,'-I'+str(waves),'-I'+str(waves.parent)]
 objects=[]
 for c in ('my_waveform.c','my_waveform_trim.c'):
  objects.append(str(p/(c+'.o')))
  subprocess.run(['cc','-w',*flags,'-c',str(waves/c),'-o',objects[-1]],check=True)
 subprocess.run(['c++','-std=c++17','-Wall','-Wextra',*flags,str(p/'test.cpp'),*objects,'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
