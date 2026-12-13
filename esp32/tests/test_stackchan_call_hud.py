# Copyright (c) Meta Platforms, Inc. and affiliates.
# SPDX-License-Identifier: Apache-2.0
"""Call-only mute/End API, actual native/video input and HUD; synthetic data only."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
MUSE = ROOT / "components/muse"


def function(text, name):
    match = re.search(r"^(?:static )?[\w *]+\b" + re.escape(name) + r"\([^;{]*\)\s*\{", text, re.M)
    if not match:
        raise AssertionError(name)
    pos, depth = match.end(), 1
    while depth:
        depth += (text[pos] == "{") - (text[pos] == "}")
        pos += 1
    return text[match.start():pos]


TOUCH_FAKES = r'''#include <stdatomic.h>
typedef void *TaskHandle_t;
static TaskHandle_t xTaskGetCurrentTaskHandle(void){return (TaskHandle_t)1;}
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
/* The panel bridge (muse_stackchan_panel_mark/_seen): refreshes LVGL hands over, finished or dropped. */
typedef struct {uint32_t refresh,lost;} muse_stackchan_panel_mark_t;
static uint32_t g_refr_issued,g_refr_shown,g_lost;
static muse_stackchan_panel_mark_t muse_stackchan_panel_mark(void){return (muse_stackchan_panel_mark_t){g_refr_issued+1,g_lost};}
static int muse_stackchan_panel_seen(muse_stackchan_panel_mark_t m){
 if(g_lost!=m.lost)return -1;
 return (int32_t)(g_refr_shown-m.refresh)>=0?1:0;}
static void flushed(void){g_refr_shown=++g_refr_issued;}   /* that refresh's flushes all on the panel */
static void dropped(void){++g_refr_issued;++g_lost;}         /* ...one of them never got there */
/* muse_stackchan_panel_epoch: moved as video takes the panel and as LVGL gets it back. */
static uint32_t g_panel_epoch;
static uint32_t muse_stackchan_panel_epoch(void){return g_panel_epoch;}
static void handoff(void){g_panel_epoch+=2;}
'''

HEADER = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include "muse_stackchan_call_hud.h"
#include "muse_video_fit.h"
#define CONFIG_MUSE_GADGET_BLE_AUDIO 1
#define CONFIG_MUSE_VIDEO 1
#define MUSE_MODE_OFF 8
static atomic_uint s_local_context,s_local_reads;
uint32_t muse_call_generation(void);
bool muse_call_mic_enabled(void);
static bool owner=true,locked,asleep,drawing,flip;
static volatile bool s_card;
static int phase=3,nudges,ends,depth,moves,legacy,shows,pokes,reads;
static int64_t now=100000;
static bool muse_call_owner_active(void){return owner&&phase!=0;}
static bool muse_passcode_locked(void){return locked;}
static bool muse_state_asleep(void){return asleep;}
static int muse_state_mode(void*p){(void)p;return 0;}
static void muse_state_nudge(void){nudges++;}
static int call_phase(void){return phase;}
#define MUSE_CALL_NONE 0
static int64_t now_us(void){return now;}
typedef enum {MUSE_TOUCH_SAMPLE_UNKNOWN,MUSE_TOUCH_SAMPLE_PHYSICAL,MUSE_TOUCH_SAMPLE_SYNTHETIC} muse_touch_sample_t;
@TOUCH_FAKES@
@TOUCH@
static muse_touch_sample_t kind=MUSE_TOUCH_SAMPLE_PHYSICAL,lift_kind=MUSE_TOUCH_SAMPLE_PHYSICAL;
typedef struct{bool hidden;uint32_t color;}lv_obj_t;
static lv_obj_t mic_obj,end_obj,slash_obj;
#define LV_OBJ_FLAG_HIDDEN 1
static void lv_obj_set_flag(lv_obj_t*p,int f,bool v){assert(f==1);p->hidden=v;}
static bool lv_obj_has_flag(lv_obj_t*p,int f){assert(f==1);return p->hidden;}
static void lv_obj_set_style_bg_color(lv_obj_t*p,uint32_t c,int sel){(void)sel;p->color=c;}
static uint32_t lv_color_hex(uint32_t v){return v;}
static void lv_obj_move_foreground(lv_obj_t*p){(void)p;}
static void*lv_obj_get_parent(lv_obj_t*p){(void)p;return NULL;}
static uint32_t lv_obj_get_child_count(void*p){(void)p;return 2;}
static int32_t lv_obj_get_index(lv_obj_t*p){return p==&end_obj;}   /* Mic, then End on top */
static void lv_obj_invalidate(lv_obj_t*p){(void)p;}
typedef struct{int16_t x,y,w,h;}muse_board_win_t;
static uint32_t published;   /* the HUD epoch of the whole picture on the panel, 0: none (muse_video's publication) */
static int flips;   /* call changes landed while End waited for the call-control lock */
static bool mg_ble_call_control_lock(void){assert(!depth);depth++;if(flip){atomic_fetch_add(&s_local_context,2);flips++;}return true;}
static void mg_ble_call_control_unlock(void){assert(depth==1);depth--;}
static void muse_call_end_touch(const char*w,int x,int y,uint32_t ms){(void)w;(void)x;(void)y;(void)ms;assert(depth==1);ends++;phase=0;}
static bool inject_compare(atomic_uint*p,unsigned*old,unsigned next){if(flip)atomic_fetch_add(p,2);return atomic_compare_exchange_strong(p,old,next);}
#undef atomic_compare_exchange_strong
#define atomic_compare_exchange_strong inject_compare
static struct{int width;}board={320},*muse_board=&board;
static long long s_controls_until_us;
static void *s_ctl;
static int64_t s_shown_down_us;
static struct{bool early,was_up;}s_touch_t;
static bool controls_shown(void){return false;}
static void show_controls(void){shows++;}
static void ctl_sync(void){}
static bool muse_call_touch_down(void*t,int64_t at,long long*u,bool was,bool talks){(void)t;(void)at;(void)u;(void)was;(void)talks;return false;}
static void muse_call_touch_held(void*t,int64_t at,long long*u){(void)t;(void)at;(void)u;}
static bool muse_swipe_past_slop(int x,int y){return abs(x)>8||abs(y)>8;}
static int muse_call_swipe_steps(int x,int y){(void)x;return y/10;}
static void volume_step(int n,const char*w){(void)n;(void)w;moves++;}
typedef int muse_call_lift_t;
#define MUSE_CALL_LIFT_TAP 1
static int muse_call_touch_up(void*t,int64_t at,long long*u,bool moved){(void)t;(void)at;(void)u;return moved?0:1;}
static void tap(int x,int y,bool was){(void)x;(void)y;(void)was;legacy++;}
#define ESP_LOGI(tag,...) ((void)(tag))
static const char *TAG="test",*XY_TAG="test";
typedef struct{int x,y;}lv_point_t;
typedef void lv_indev_t;
typedef struct{int code;void*data;}lv_event_t;
static void*lv_event_get_user_data(lv_event_t*e){return e->data;}
typedef struct{int state;lv_point_t point;}lv_indev_data_t;
typedef void(*lv_indev_read_cb_t)(lv_indev_t*,lv_indev_data_t*);
#define LV_EVENT_PRESSED 1
#define LV_EVENT_RELEASED 2
#define LV_INDEV_STATE_PRESSED 1
static bool sample_down;
static lv_point_t point={36,36};
static lv_indev_t *s_touch=(void*)1;
static void read_touch(lv_indev_t*i,lv_indev_data_t*d){(void)i;reads++;d->state=sample_down;d->point=point;note_sample(read_begin(),sample_down?kind:lift_kind,sample_down);}
static bool muse_touch_read_direct(bool*down,int32_t*x,int32_t*y){lv_indev_data_t d={0};read_touch(NULL,&d);*down=d.state;*x=d.point.x;*y=d.point.y;return true;}   /* muse_touch.c's, through the board's read */
static void lv_indev_get_point(lv_indev_t*i,lv_point_t*p){(void)i;*p=point;}
static int lv_event_get_code(lv_event_t*e){return e->code;}
static bool face_touch_ok(void){return true;}
static bool press_talks(int x,int y){(void)x;(void)y;return false;}
static bool muse_video_drawing(void){return drawing;}
static void muse_state_poke(void){pokes++;}
/* The picture on the panel and where it is (muse_video's presentation). */
static muse_board_win_t pic={0,0,320,240};
static bool muse_video_call_shown_overlay(uint32_t*gen,muse_board_win_t*win){*gen=published;*win=pic;return published!=0;}
/* video_overlay_rects' other overlays: none on show here. */
#define MUSE_CALL_CTL_H 128
#define MUSE_CALL_END_Y1 128
#define MUSE_CALL_CTL_W 260
#define LEAN_SPRITES 1
static int s_ctl_x,s_ctl_y,s_nspr;
typedef struct{int x,y,w,h;}sprite_t;
static sprite_t s_spr[1];
static int volume_now(void){return 90;}
static int64_t s_hint_until_us;
static const char*s_hint_text;
static int s_vfront=-1;
static bool s_vstats_on;
static muse_board_win_t s_vbox;
static uint32_t s_vstats_flips;
typedef int lv_font_t;
static bool muse_home_bench_mark(int*x,int*y,const lv_font_t**f,uint32_t*rgb){(void)x;(void)y;(void)f;(void)rgb;return false;}
static int lv_font_get_line_height(const lv_font_t*f){(void)f;return 14;}
'''

CASES = r'''
/* LVGL reads, then sends the event; a frame syncs and draws the HUD buttons, then LVGL's next read sees no finger. */
static void native_tap(int x,int y){point=(lv_point_t){x,y};note_sample(read_begin(),kind,true);lv_event_t e={LV_EVENT_PRESSED,NULL};on_touch(&e);now+=100000;
 note_sample(read_begin(),lift_kind,false);e.code=LV_EVENT_RELEASED;on_touch(&e);}
static void frame(void){drawing=false;stackchan_controls_sync();lv_event_t e={0,NULL};stackchan_hud_drawn(&e);e.data=(void*)1;stackchan_hud_drawn(&e);
 flushed();stackchan_controls_sync();note_sample(read_begin(),MUSE_TOUCH_SAMPLE_PHYSICAL,false);}   /* drawn, on the panel, seen by the next sync */
/* One checked panel read and its event, straight into the production handlers. */
static void down(int x,int y){note_sample(read_begin(),MUSE_TOUCH_SAMPLE_PHYSICAL,true);press_down(x,y,false,true);}
static void move(int x,int y){note_sample(read_begin(),MUSE_TOUCH_SAMPLE_PHYSICAL,true);press_move(x,y);}
static void up(int x,int y){note_sample(read_begin(),MUSE_TOUCH_SAMPLE_PHYSICAL,false);press_up(x,y);}
/* The overlay's state as the show task reads it before a draw (muse_video_set_overlay_rects). */
static uint32_t hud_gen(void){uint32_t g=0;(void)video_overlay_rects(NULL,0,&g);return g;}
/* Where the show task puts a call picture of w x h on this panel (muse_video.c's muse_video_fit inputs: the board's
 * frame_x_align, the S3's decoder maximum, one band, the fill converter's widest). */
static muse_board_win_t fitted(int w,int h){
 muse_video_fit_in_t in={.panel_w=320,.panel_h=240,.x_align=FRAME_X_ALIGN,.max_src=MAX_SRC,.bands=1,.pic_w=w,.pic_h=h,
                         .fill_max_src=FILL_MAX_SRC};
 muse_video_fit_t f;assert(muse_video_fit(&in,&f));
 return (muse_board_win_t){(int16_t)f.x,(int16_t)f.y,(int16_t)f.out_w,(int16_t)f.out_h};}
/* A whole picture drawn with the HUD as it is now, then polls: no finger, down, up. */
static void video_tap(int x,int y){drawing=true;published=hud_gen();point=(lv_point_t){x,y};sample_down=false;poll_video_touch();
 sample_down=true;poll_video_touch();now+=100000;sample_down=false;poll_video_touch();}
int main(int argc,char**argv){assert(argc==2);(void)argv;
 s_call_mic=&mic_obj;s_call_end=&end_obj;s_call_mic_slash=&slash_obj;mic_obj.hidden=end_obj.hidden=true;   /* as built */
 if(!strcmp(argv[1],"api")){
  phase=0;assert(!muse_call_mic_enabled());local_context_phase(true);phase=1;assert(muse_call_mic_enabled());
  uint32_t gen=muse_call_generation();assert(muse_call_mic_set_enabled(false,gen,true)&&!muse_call_mic_enabled()&&nudges==1);
  assert(!muse_call_mic_set_enabled(true,gen,true));gen=muse_call_generation();local_context_phase(false);phase=2;assert(!muse_call_mic_enabled());
  gen=muse_call_generation();assert(muse_call_mic_set_enabled(false,gen,true)&&muse_call_generation()==gen&&nudges==1);
  assert(muse_call_mic_set_enabled(true,gen,true)&&muse_call_mic_enabled()&&nudges==2);
  /* A muted call ends (set_phase keeps the mute: its Mic never reads on on the way out); the next call's Mic starts on. */
  gen=muse_call_generation();assert(muse_call_mic_set_enabled(false,gen,true));
  local_context_phase(false);assert(!muse_call_mic_enabled());phase=0;assert(!muse_call_mic_enabled());
  local_context_phase(true);phase=3;assert(muse_call_mic_enabled());
  gen=muse_call_generation();assert(!muse_call_mic_set_enabled(false,gen,false));locked=true;assert(!muse_call_mic_set_enabled(false,gen,true));locked=false;
  s_card=true;assert(!muse_call_mic_set_enabled(false,gen,true));s_card=false;asleep=true;assert(!muse_call_mic_set_enabled(false,gen,true));asleep=false;
  owner=false;assert(!muse_call_mic_set_enabled(false,gen,true));owner=true;flip=true;assert(!muse_call_mic_set_enabled(false,gen,true)&&muse_call_mic_enabled());
 }
 else if(!strcmp(argv[1],"native")){frame();native_tap(36,36);assert(!muse_call_mic_enabled()&&nudges==1&&!ends&&!moves&&!legacy);
  stackchan_controls_sync();native_tap(36,36);assert(nudges==1);   /* the mute moved the generation: not until the HUD is drawn again */
  frame();native_tap(36,36);assert(muse_call_mic_enabled()&&nudges==2);frame();native_tap(284,36);assert(ends==1&&!phase&&!depth);}
 else if(!strcmp(argv[1],"video")){video_tap(36,36);assert(!muse_call_mic_enabled()&&nudges==1&&!legacy);video_tap(36,36);assert(muse_call_mic_enabled()&&nudges==2);video_tap(284,36);assert(ends==1&&!phase&&!depth);}
 else if(!strcmp(argv[1],"origin")){
  kind=lift_kind=MUSE_TOUCH_SAMPLE_SYNTHETIC;frame();native_tap(36,36);native_tap(284,36);video_tap(36,36);video_tap(284,36);
  kind=MUSE_TOUCH_SAMPLE_PHYSICAL;lift_kind=MUSE_TOUCH_SAMPLE_UNKNOWN;frame();native_tap(36,36);native_tap(284,36);video_tap(36,36);video_tap(284,36);   /* a failed read is no lift */
  lift_kind=MUSE_TOUCH_SAMPLE_SYNTHETIC;frame();native_tap(36,36);video_tap(284,36);assert(muse_call_mic_enabled()&&!nudges&&!ends&&!legacy);}
 else if(!strcmp(argv[1],"shown")){
  /* Direct video: a picture without this HUD (none yet, or drawn before a mute) never takes a HUD tap. */
  drawing=true;published=0;point=(lv_point_t){284,36};sample_down=false;poll_video_touch();sample_down=true;poll_video_touch();sample_down=false;poll_video_touch();assert(!ends);
  published=hud_gen();uint32_t old=published;uint32_t gen=muse_call_generation();assert(muse_call_mic_set_enabled(false,gen,true)&&nudges==1);
  published=old;point=(lv_point_t){36,36};sample_down=false;poll_video_touch();sample_down=true;poll_video_touch();sample_down=false;poll_video_touch();assert(!muse_call_mic_enabled()&&nudges==1);
  video_tap(36,36);assert(muse_call_mic_enabled()&&nudges==2);}
 else if(!strcmp(argv[1],"held")){
  /* A finger down behind a cover, still down when the call's HUD shows again, never acts at its lift. */
  drawing=true;published=hud_gen();point=(lv_point_t){284,36};sample_down=false;poll_video_touch();
  locked=true;sample_down=true;poll_video_touch();locked=false;published=hud_gen();poll_video_touch();sample_down=false;poll_video_touch();assert(!ends);
  sample_down=true;poll_video_touch();sample_down=false;poll_video_touch();assert(ends==1);}
 else if(!strcmp(argv[1],"guards")){drawing=true;phase=0;video_tap(36,36);assert(!reads&&!pokes&&!ends&&!nudges);phase=3;locked=true;video_tap(284,36);assert(!reads&&!pokes&&!ends);locked=false;asleep=true;video_tap(36,36);assert(!reads&&!pokes&&!nudges);}
 else if(!strcmp(argv[1],"window")){
  /* Every size a phone may send, up to the 240 x 240 maximum: the show task fills the panel with it (or extends its
   * edges), so its window covers Mic and End, drawn whole, and a tap on each acts (240 x 240, the suggested 160 x 120,
   * 120 x 120 and two strips tapped). A window that left the HUD uncovered (no call picture's) would take no tap. */
  muse_board_win_t hud;uint32_t g;assert(video_overlay_rects(&hud,1,&g)==1);
  for(int w=2;w<=MAX_SRC;w+=2)for(int h=4;h<=MAX_SRC;h+=2){
   muse_board_win_t win=fitted(w,h);
   assert(win.x<=hud.x&&win.y<=hud.y&&win.x+win.w>=hud.x+hud.w&&win.y+win.h>=hud.y+hud.h);}
  static const int tapped[][2]={{240,240},{160,120},{120,120},{240,96},{96,240}};
  for(size_t i=0;i<sizeof(tapped)/sizeof(tapped[0]);i++){
   pic=fitted(tapped[i][0],tapped[i][1]);bool on=muse_call_mic_enabled();int n=nudges;
   video_tap(36,36);assert(muse_call_mic_enabled()==!on&&nudges==n+1);}
  pic=(muse_board_win_t){40,0,240,240};int n=nudges;video_tap(36,36);video_tap(284,36);assert(nudges==n&&!ends);
  pic=fitted(240,240);video_tap(284,36);assert(ends==1&&!depth);}
 else if(!strcmp(argv[1],"card_video")){
  /* A card that asks for a press, under the call's video (hidden and disarmed there): Mic and End stay on the video and
   * act; with the video gone the card shows, and the HUD gives way to it. */
  s_card=true;video_tap(36,36);assert(!muse_call_mic_enabled()&&nudges==1);video_tap(284,36);assert(ends==1&&!phase&&!depth);
  phase=3;drawing=false;stackchan_controls_sync();assert(mic_obj.hidden&&end_obj.hidden&&!stackchan_end_shown());}
 else if(!strcmp(argv[1],"unproven")){
  /* A central's unproven call view: End shows and ends it, natively and over its video; Mic stays the owner's. */
  owner=false;frame();assert(mic_obj.hidden&&!end_obj.hidden);native_tap(36,36);assert(!nudges);native_tap(284,36);assert(ends==1&&!depth);
  phase=3;video_tap(36,36);assert(!nudges);video_tap(284,36);assert(ends==2);}
 else if(!strcmp(argv[1],"panel")){
  /* Native HUD: a button drawn into a buffer acts only once that drawing is on the panel; a dropped one is drawn again. */
  drawing=false;stackchan_controls_sync();lv_event_t e={0,(void*)1};stackchan_hud_drawn(&e);stackchan_controls_sync();
  note_sample(read_begin(),MUSE_TOUCH_SAMPLE_PHYSICAL,false);native_tap(284,36);assert(!ends);
  dropped();stackchan_controls_sync();assert(s_hud_arm[1].pending&&!s_hud_arm[1].armed);note_sample(read_begin(),MUSE_TOUCH_SAMPLE_PHYSICAL,false);native_tap(284,36);assert(!ends);
  stackchan_hud_drawn(&e);flushed();native_tap(284,36);assert(!ends);   /* on the panel at the touch-down, not yet seen: not that touch */
  native_tap(284,36);assert(ends==1&&!depth);}
 else if(!strcmp(argv[1],"face_counter")){
  /* Touch reads past 2^31 (years of a lit screen): a tap on the call face still reaches the call's controls. */
  atomic_store(&s_reads,0x80000100u);local_context_phase(false);note_sample(read_begin(),MUSE_TOUCH_SAMPLE_PHYSICAL,false);
  native_tap(160,150);assert(legacy==1&&!ends&&!nudges);}
 else if(!strcmp(argv[1],"generation")){
  /* Each press is admitted (armed, checked down) before the call changes under it. */
  frame();down(36,36);assert(s_press.down);local_context_revoke();up(36,36);assert(!nudges&&muse_call_mic_enabled());
  frame();down(284,36);assert(s_press.down);local_context_phase(true);up(284,36);assert(!ends);
  frame();down(284,36);assert(s_press.down);flip=true;up(284,36);assert(flips==1&&!ends&&!depth);   /* changed while End waited for the lock */
  /* A new call before the HUD's next sync: the End drawn for the last one takes no press for the new one. */
  flip=false;frame();local_context_phase(true);down(284,36);assert(!s_press.down);up(284,36);assert(!ends);
  frame();down(284,36);assert(s_press.down);up(284,36);assert(ends==1);}   /* drawn for it: it acts */
 else if(!strcmp(argv[1],"handoff")){
  /* A native HUD contact that spans video taking the panel and giving it back (LVGL's pointer keeps the press through
   * the pause and reports its lift after) acts on nothing at its lift; a fresh one does. */
  frame();down(36,36);assert(s_press.down);handoff();up(36,36);assert(!nudges&&muse_call_mic_enabled());
  frame();down(284,36);assert(s_press.down);handoff();up(284,36);assert(!ends);
  /* A contact that began while video had the panel is new to LVGL: the HUD drawn before the handoff takes no press;
   * drawn again since, it does. */
  frame();handoff();native_tap(36,36);assert(!nudges&&muse_call_mic_enabled());
  frame();native_tap(36,36);assert(nudges==1&&!muse_call_mic_enabled());
  frame();native_tap(284,36);assert(ends==1&&!depth);}
 else if(!strcmp(argv[1],"swipe")){
  frame();down(36,36);assert(s_press.down);move(36,56);up(36,36);assert(!nudges&&!moves&&!legacy);
  frame();down(284,36);assert(s_press.down);up(200,36);assert(!ends&&!moves&&!legacy);}
 else return 2;
 return 0;
}
'''


class CallControls(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix="stackchan-call-controls-")
        cls.addClassCleanup(cls.tmp.cleanup)
        d = Path(cls.tmp.name)
        text = (MUSE / "muse_call.c").read_text()
        names = ("muse_call_generation", "local_context_revoke", "local_context_phase",
                 "muse_call_mic_enabled", "muse_call_mic_set_enabled")
        body = text[text.index("static volatile unsigned s_card_seq;"):text.index("#endif", text.index("static uint32_t stackchan_hud_epoch(void)")) + 6] + "\n"
        body += "\n".join(function(text, n) for n in names)
        hud = text.index("static lv_obj_t *s_call_mic, *s_call_end, *s_call_mic_slash;")
        body += "\n" + text[hud:text.index("static void stackchan_controls_sync(void)")] + function(text, "stackchan_controls_sync")
        start = text.index("static struct {", text.index("/* ---- touch: taps"))
        end = text.index("} s_press;", start) + len("} s_press;")
        body += "\n" + text[start:end]
        body += "\n" + "\n".join(function(text, n) for n in ("rect_union", "video_overlay_rects"))
        valid = text.index("static struct { bool armed; uint32_t gen, at; } s_vhud;")
        body += "\n" + text[valid:text.index("#endif", valid)]
        body += "\n" + "\n".join(function(text, n) for n in ("end_pressed_call", "press_down", "press_move", "press_up", "on_touch", "poll_video_touch"))
        touch = (MUSE / "muse_touch.c").read_text()
        start = touch.index("typedef struct {\n    TaskHandle_t task;")
        stop = touch.index("\n", touch.index("static atomic_uint s_reads;"))
        state = touch[start:stop] + "\n" + "\n".join(function(touch, n) for n in ("reader", "read_begin", "note_sample", "muse_touch_reads", "muse_touch_contact_fresh"))
        # The fit's inputs as the firmware gives them: the board's frame_x_align, the S3's decoder maximum and the fill
        # converter's widest picture.
        board = (MUSE / "boards/board_m5stack_stackchan.c").read_text()
        video = (MUSE / "muse_video.c").read_text()
        yuv = (MUSE / "muse_yuv.h").read_text()
        fit = "#define FRAME_X_ALIGN %s\n#define MAX_SRC %s\n#define FILL_MAX_SRC %s\n" % (
            re.search(r"\.frame_x_align = (\d+),", board).group(1),
            re.search(r"#if\s+CONFIG_IDF_TARGET_ESP32S3\n#define MAX_SRC (\d+)", video).group(1),
            re.search(r"^#define MUSE_YUV_FILL_MAX_SRC (\d+)", yuv, re.M).group(1))
        (d / "h.c").write_text(fit + HEADER.replace("@TOUCH_FAKES@", TOUCH_FAKES).replace("@TOUCH@", state) + body + CASES)
        cls.exes = {}
        for target in (1,):
            exe = d / str(target)
            result = subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-unused-variable", *sanitizer_flags("-fno-sanitize-recover=undefined"), "-I", str(MUSE), "-DCONFIG_MUSE_BOARD_M5STACK_STACKCHAN=" + str(target), str(d / "h.c"), str(MUSE / "muse_video_fit.c"), "-o", str(exe)], capture_output=True, text=True)
            if result.returncode:
                raise AssertionError(result.stdout + result.stderr)
            cls.exes[target] = exe

    def run_case(self, name, target=1):
        result = subprocess.run([str(self.exes[target]), name], capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_atomic_api_default_mute_progression_replacement_and_guards(self): self.run_case("api")
    def test_actual_native_input_toggles_call_mic_and_ends(self): self.run_case("native")
    def test_actual_video_input_ends_without_lvgl_visibility(self): self.run_case("video")
    def test_synthetic_or_failed_reads_cannot_mute_unmute_or_end(self): self.run_case("origin")
    def test_video_hud_acts_only_over_a_picture_drawn_with_it(self): self.run_case("shown")
    def test_video_hud_acts_over_every_call_picture_size(self): self.run_case("window")
    def test_native_hud_acts_only_once_its_drawing_is_on_the_panel(self): self.run_case("panel")
    def test_a_finger_held_through_a_cover_never_acts_at_its_lift(self): self.run_case("held")
    def test_unproven_call_view_has_end_but_not_mic(self): self.run_case("unproven")
    def test_locked_covered_asleep_video_does_not_read_or_act(self): self.run_case("guards")
    def test_a_card_under_the_video_leaves_mic_and_end_on_it(self): self.run_case("card_video")
    def test_stale_press_and_change_while_waiting_for_end_lock_are_rejected(self): self.run_case("generation")
    def test_a_native_press_spanning_a_video_handoff_never_acts(self): self.run_case("handoff")
    def test_control_swipe_never_becomes_mute_end_or_volume(self): self.run_case("swipe")
    def test_call_face_tap_survives_a_touch_count_past_2_31(self): self.run_case("face_counter")


class CallHudPixels(unittest.TestCase):
    def test_actual_native_and_video_rendering_and_overlay_generation(self):
        text = (MUSE / "muse_call.c").read_text()
        body = text[text.index("static volatile unsigned s_card_seq;"):text.index("#endif", text.index("static uint32_t stackchan_hud_epoch(void)")) + 6] + "\n"
        hud = text.index("static lv_obj_t *s_call_mic, *s_call_end, *s_call_mic_slash;")
        body += text[hud:text.index("static void stackchan_controls_sync(void)")]
        body += "\n".join(function(text, n) for n in ("stackchan_controls_sync", "stackchan_video_icon", "video_overlay", "rect_union", "video_overlay_rects"))
        header = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "muse_stackchan_call_hud.h"
#define CONFIG_MUSE_BOARD_M5STACK_STACKCHAN 1
#define CONFIG_MUSE_GADGET_BLE_AUDIO 1
#define CONFIG_MUSE_VIDEO 1
#define LV_OBJ_FLAG_HIDDEN 1
#define LV_COLOR_FORMAT_A8 1
static bool owner=true,asleep,locked,on=true,drawing,transient,bench;
static volatile bool s_card;
static int phase=1,fronts,icons;
static unsigned generation;
static bool muse_call_owner_active(void){return owner&&phase!=0;}
static int call_phase(void){return phase;}
#define MUSE_CALL_NONE 0
static uint32_t muse_call_generation(void){return generation;}
static uint32_t muse_touch_reads(void){return 0;}
typedef struct{uint32_t refresh,lost;}muse_stackchan_panel_mark_t;
static muse_stackchan_panel_mark_t muse_stackchan_panel_mark(void){return (muse_stackchan_panel_mark_t){1,0};}
static int muse_stackchan_panel_seen(muse_stackchan_panel_mark_t m){(void)m;return 1;}
static uint32_t muse_stackchan_panel_epoch(void){return 0;}
typedef struct{void*data;}lv_event_t;
static void*lv_event_get_user_data(lv_event_t*e){return e->data;}
static bool muse_passcode_locked(void){return locked;}
static bool muse_state_asleep(void){return asleep;}
static bool muse_call_mic_enabled(void){return on&&muse_call_owner_active();}
static bool muse_video_drawing(void){return drawing;}
typedef struct{bool hidden;uint32_t color;}lv_obj_t;
static lv_obj_t mic={true,0},end={true,0},slash;
static void lv_obj_set_flag(lv_obj_t*p,int flag,bool v){assert(p&&flag==1);p->hidden=v;}
static bool lv_obj_has_flag(lv_obj_t*p,int flag){assert(p&&flag==1);return p->hidden;}
static void lv_obj_invalidate(lv_obj_t*p){(void)p;}
static void lv_obj_set_style_bg_color(lv_obj_t*p,uint32_t color,int sel){(void)sel;p->color=color;}
static uint32_t lv_color_hex(uint32_t v){return v;}
static void lv_obj_move_foreground(lv_obj_t*p){assert(p==&mic||p==&end);fronts++;}
static void*lv_obj_get_parent(lv_obj_t*p){(void)p;return NULL;}
static uint32_t lv_obj_get_child_count(void*p){(void)p;return 2;}
static int32_t lv_obj_get_index(lv_obj_t*p){return p==&end;}   /* Mic, then End on top */
static struct{int width;}board={320},*muse_board=&board;
typedef int muse_icon_t;
#define MUSE_ICON_MIC 0
#define MUSE_ICON_CALL_END 1
typedef struct{struct{int cf,w,h,stride;}header;const uint8_t*data;}lv_image_dsc_t;
static uint8_t mask=255;
static const lv_image_dsc_t* muse_icon(int icon,int px){static lv_image_dsc_t d={{1,1,1,1},&mask};assert(px==28);icons|=1<<icon;return &d;}
static void controls_overlay(uint8_t*d,int st,int x,int y,int w,int r){(void)d;(void)st;(void)x;(void)y;(void)w;(void)r;}
#define vstats_overlay controls_overlay
#define bench_overlay controls_overlay
typedef struct{int16_t x,y,w,h;}muse_board_win_t;
static bool controls_shown(void){return transient;}
#define MUSE_CALL_CTL_H 128
#define MUSE_CALL_END_Y1 128
#define MUSE_CALL_CTL_W 260
#define LEAN_SPRITES 1
static int s_ctl_x=25,s_ctl_y=80,s_nspr;
typedef struct{int x,y,w,h;}sprite_t;
static sprite_t s_spr[1];
static int volume_now(void){return 90;}
static int64_t now_us(void){return 0;}
static int64_t s_hint_until_us;
static const char*s_hint_text;
static int s_vfront=-1;
static bool s_vstats_on;
static muse_board_win_t s_vbox={120,100,80,80};
static uint32_t s_vstats_flips;
typedef int lv_font_t;
static bool muse_home_bench_mark(int*x,int*y,const lv_font_t**f,uint32_t*rgb){static lv_font_t font;*x=8;*y=210;*f=&font;*rgb=0;return bench;}
static int lv_font_get_line_height(const lv_font_t*f){(void)f;return 14;}
'''
        cases = r'''
int main(void){uint8_t p[320*80*2];muse_board_win_t r[4];uint32_t gen,muted,hidden;s_call_mic=&mic;s_call_end=&end;s_call_mic_slash=&slash;
 for(phase=1;phase<=3;phase++){drawing=false;stackchan_controls_sync();assert(!mic.hidden&&!end.hidden&&slash.hidden&&mic.color==0x1d7954);}
 phase=3;drawing=true;stackchan_controls_sync();assert(mic.hidden&&end.hidden);
 memset(p,0,sizeof p);video_overlay(p,640,0,0,320,80);assert(icons==3&&p[(35*320+283)*2]==255);
 assert(video_overlay_rects(r,4,&gen)==1&&r[0].x==8&&r[0].y==8&&r[0].w==304&&r[0].h==56);
 on=false;generation++;stackchan_controls_sync();assert(!slash.hidden);assert(video_overlay_rects(r,4,&muted)==1&&muted!=gen);
 memset(p,0,sizeof p);video_overlay(p,640,0,0,320,80);assert(p[(35*320+35)*2]==0xf9&&p[(35*320+35)*2+1]==0xa6);
 drawing=false;stackchan_controls_sync();assert(!mic.hidden&&!end.hidden&&!slash.hidden);
 transient=true;s_vstats_on=true;s_vfront=0;bench=true;assert(video_overlay_rects(r,4,&gen)==4);
 transient=false;s_vstats_on=false;bench=false;owner=false;stackchan_controls_sync();assert(mic.hidden&&!end.hidden);   /* unproven: End only */
 uint32_t unproven;assert(video_overlay_rects(r,4,&unproven)==1&&r[0].x==256&&r[0].w==56&&unproven!=muted);
 memset(p,0,sizeof p);video_overlay(p,640,0,0,320,80);for(int y=0;y<80;y++)for(int x=0;x<256;x++)assert(!p[(y*320+x)*2]&&!p[(y*320+x)*2+1]);
 assert(p[(35*320+283)*2]==255);
 s_card=true;s_card_seq++;s_card=false;s_card_seq++;uint32_t again;video_overlay_rects(r,4,&again);assert(again!=unproven);   /* a card up and down is a new HUD epoch */
 phase=0;stackchan_controls_sync();assert(video_overlay_rects(r,4,&hidden)==0&&hidden!=muted);phase=3;
 owner=true;memset(p,0,sizeof p);phase=0;video_overlay(p,640,0,0,320,80);for(unsigned i=0;i<sizeof p;i++)assert(!p[i]);phase=3;
 owner=true;locked=true;stackchan_controls_sync();assert(mic.hidden&&end.hidden);locked=false;s_card=true;stackchan_controls_sync();assert(mic.hidden&&end.hidden);
 s_card=false;asleep=true;stackchan_controls_sync();assert(mic.hidden&&end.hidden);asleep=false;phase=0;stackchan_controls_sync();assert(mic.hidden&&end.hidden);return 0;}
'''
        with tempfile.TemporaryDirectory(prefix="stackchan-hud-render-") as tmp:
            d = Path(tmp)
            (d / "h.c").write_text(header + body + cases)
            exe = d / "test"
            result = subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", *sanitizer_flags("-fno-sanitize-recover=undefined"), "-I", str(MUSE), str(d / "h.c"), "-o", str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_actual_hud_state_clipping_and_material_mask(self):
        source = r'''
#include <assert.h>
#include <string.h>
#include "muse_stackchan_call_hud.h"
int main(void){unsigned char p[320*80*2],off[320*80*2],clip[80*8*2];memset(p,0,sizeof p);memset(off,0,sizeof off);
 muse_stackchan_call_hud_paint(p,640,0,0,320,80,320,true,false);
 muse_stackchan_call_hud_paint(off,640,0,0,320,80,320,false,false);
 muse_stackchan_call_hud_paint(off,640,0,0,320,80,320,false,true);
 int changed=0;for(int y=0;y<80;y++)for(int x=0;x<320;x++){
  unsigned v=(unsigned)p[(y*320+x)*2]<<8|p[(y*320+x)*2+1];
  if(v){changed++;assert(muse_stackchan_call_hit(x,y,320));assert(v==0x1bca||v==0xb968);}}
 assert(changed>4000);assert(muse_stackchan_call_hit(8,8,320)==MUSE_STACKCHAN_CALL_HIT_MIC);
 assert(muse_stackchan_call_hit(311,63,320)==MUSE_STACKCHAN_CALL_HIT_END);
 assert(!muse_stackchan_call_hit(64,8,320)&&!muse_stackchan_call_hit(312,8,320));
 assert(memcmp(p,off,sizeof p));for(int y=0;y<80;y++)assert(!memcmp(p+(y*320+256)*2,off+(y*320+256)*2,128));
 memset(clip,0,sizeof clip);muse_stackchan_call_hud_paint(clip,160,16,24,20,8,320,true,false);
 for(int y=0;y<8;y++){assert(!memcmp(clip+y*160,p+((y+24)*320+16)*2,40));for(int c=40;c<160;c++)assert(!clip[y*160+c]);}
 unsigned char mask=255;muse_stackchan_call_icon_paint(p,640,0,0,320,80,8,&mask,1,1,1);assert(p[(35*320+35)*2]==255&&p[(35*320+35)*2+1]==255);
 return 0;}
'''
        with tempfile.TemporaryDirectory(prefix="stackchan-call-hud-") as tmp:
            d = Path(tmp)
            (d / "h.c").write_text(source)
            exe = d / "test"
            result = subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror", *sanitizer_flags("-fno-sanitize-recover=undefined"), "-I", str(MUSE), str(d / "h.c"), "-o", str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

if __name__ == "__main__":
    unittest.main()
