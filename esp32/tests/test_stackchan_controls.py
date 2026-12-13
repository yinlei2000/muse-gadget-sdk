# Copyright (c) Meta Platforms, Inc. and affiliates.
# SPDX-License-Identifier: Apache-2.0
"""Actual Stack-Chan screen controls with synthetic LVGL events, never device input."""
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from host_sanitizers import sanitizer_flags
ROOT=Path(__file__).resolve().parents[1];MUSE=ROOT/'components/muse'
TOUCH_FAKES=r'''#include <stdatomic.h>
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
'''
HEADER=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "muse_handsfree_core.h"
#define CONFIG_MUSE_BOARD_M5STACK_STACKCHAN 1
#define CONFIG_MUSE_GADGET_BLE_LIVE_CALL 1
#define CONFIG_MUSE_VIDEO 1
#define ESP_LOGI(tag,...) ((void)(tag), (void)printf(__VA_ARGS__))
typedef enum {LV_EVENT_PRESSED,LV_EVENT_PRESSING,LV_EVENT_PRESS_LOST,LV_EVENT_CLICKED,LV_EVENT_RELEASED,LV_EVENT_DRAW_POST_END,
              LV_EVENT_REFR_START,LV_EVENT_ALL} lv_event_code_t;
typedef enum {MUSE_TOUCH_SAMPLE_UNKNOWN,MUSE_TOUCH_SAMPLE_PHYSICAL,MUSE_TOUCH_SAMPLE_SYNTHETIC} muse_touch_sample_t;
@TOUCH_FAKES@
@TOUCH_STATE@
typedef struct {void *data;lv_event_code_t code;} lv_event_t;
static void (*g_refresh)(lv_event_t*);
typedef enum {MUSE_ICON_MIC,MUSE_ICON_CALL,MUSE_ICON_CALL_END} muse_icon_t;
typedef struct obj {int w,h,x,y,flags,align;uint32_t color;char text[32];muse_icon_t icon;struct obj *parent;} lv_obj_t;
typedef struct {int unused;} lv_display_t;typedef struct {int unused;} lv_font_t;static lv_display_t g_disp;
#define LV_OBJ_FLAG_HIDDEN 1
#define LV_OBJ_FLAG_CLICKABLE 2
#define LV_OBJ_FLAG_SCROLLABLE 4
#define LV_ALIGN_TOP_RIGHT 1
#define LV_ALIGN_TOP_LEFT 2
#define LV_RADIUS_CIRCLE 100
#define LV_OPA_COVER 255
#define LV_TEXT_ALIGN_CENTER 1
static lv_font_t lv_font_unscii_8;
static const lv_font_t *muse_lang_label_font(const char *t,const lv_font_t *f){(void)t;return f;}
static lv_display_t *lv_obj_get_display(lv_obj_t *o){(void)o;return &g_disp;}
static void lv_display_add_event_cb(lv_display_t *d,void(*fn)(lv_event_t*),lv_event_code_t c,void *u){assert(d==&g_disp&&c==LV_EVENT_REFR_START&&!u);g_refresh=fn;}
static void lv_obj_invalidate(lv_obj_t *o){(void)o;}
static const char *lv_label_get_text(lv_obj_t *o){return o->text;}
static bool g_face=true,g_sleep,g_card,g_update,g_menu,g_lock,g_cover,g_image,g_video,g_swipe,g_on,g_call,g_ready=true;
static bool g_incoming;   /* a proven call-state change waiting on the call-control lock */
static unsigned g_start,g_end,g_call_generation,g_locks;

static uint32_t muse_call_generation(void){return g_call_generation;}
static muse_hf_phase_t g_phase=MUSE_HF_OFF;
static lv_obj_t *g_objs[32];static unsigned g_n;
static bool muse_ui_face_active(void){return g_face;}
static bool g_aligned=true;   /* the face tile exactly in view: false while a swipe moves it */
static bool muse_ui_face_aligned(void){return g_aligned;}
static bool muse_state_asleep(void){return g_sleep;}
static bool muse_ui_card_shown(void){return g_card;}
static bool muse_ui_update_prompt_shown(void){return g_update;}
static bool muse_menu_is_open(void){return g_menu;}
static bool muse_passcode_locked(void){return g_lock;}
static bool muse_passcode_ui_covering(void){return g_cover;}
static bool muse_passcode_ui_locked_face(void){return g_lock;}
static bool muse_ui_image_shown(void){return g_image;}
static bool muse_video_is_open(void){return g_video;}
static bool mg_ble_call_control_lock(void){g_locks++;if(g_incoming){g_incoming=false;g_call=!g_call;g_call_generation++;}return true;}
static void mg_ble_call_control_unlock(void){assert(g_locks);g_locks--;}
static const char *muse_lang_menu(const char *en){return en;}
static bool muse_ui_touch_swiped(void){return g_swipe;}
static bool muse_handsfree_enabled(void){return g_on;}
static muse_hf_phase_t muse_handsfree_phase(void){return g_phase;}
static uint32_t g_lease=7;   /* the capture lease: a re-proof or readiness lost and back moves it */
static void (*g_in_lookup)(void);   /* runs once inside the next lease look-up: what lands while it waits for the BLE lock */
static uint32_t mg_voice_handsfree_lease(void){void (*run)(void)=g_in_lookup;g_in_lookup=NULL;if(run)run();return g_ready?g_lease:0;}
static uint32_t mg_voice_handsfree_epoch(void){return g_lease;}   /* moves whenever a lease ends, read without the lock */
static bool muse_handsfree_set_enabled(bool on,bool real,uint32_t lease){
 if(on&&(!real||!lease||lease!=mg_voice_handsfree_lease())){return false;}g_on=on;g_phase=on?MUSE_HF_ARMED:MUSE_HF_OFF;return true;}
static void muse_handsfree_visible(bool visible){if(!visible)muse_handsfree_set_enabled(false,false,0);}
static bool muse_call_active(void){return g_call;}
static bool muse_call_supported(void){return true;}
static bool muse_call_available(void){return g_ready;}
static void muse_call_start_from(const char *why){assert(strstr(why,"touch"));g_start++;g_call=true;}
static void muse_call_end_from(const char *why){assert(strstr(why,"touch"));g_end++;g_call=false;}
static const char *g_hint;   /* the last hint shown */
static void muse_state_set_hint(const char *s){g_hint=s;}
static lv_event_code_t lv_event_get_code(lv_event_t *e){return e->code;}
static void *lv_event_get_user_data(lv_event_t *e){return e->data;}
static uint32_t lv_color_hex(uint32_t color){return color;}
static lv_obj_t *lv_obj_create(lv_obj_t *p){assert(g_n<32);lv_obj_t *o=calloc(1,sizeof(*o));assert(o);o->parent=p;o->flags=6;g_objs[g_n++]=o;return o;}
static lv_obj_t *lv_label_create(lv_obj_t *p){return lv_obj_create(p);}
static void lv_obj_remove_style_all(lv_obj_t *o){(void)o;}
static void lv_obj_set_size(lv_obj_t *o,int w,int h){o->w=w;o->h=h;}
static void lv_obj_set_width(lv_obj_t *o,int w){o->w=w;}
static void lv_obj_set_style_radius(lv_obj_t *o,int r,int part){(void)o;(void)r;(void)part;}
static void lv_obj_set_style_bg_opa(lv_obj_t *o,int v,int p){(void)o;(void)v;(void)p;}
static void lv_obj_set_style_bg_color(lv_obj_t *o,uint32_t c,int p){(void)p;o->color=c;}
static void lv_obj_set_style_text_color(lv_obj_t *o,uint32_t c,int p){(void)o;(void)c;(void)p;}
static void lv_obj_set_style_text_font(lv_obj_t *o,const lv_font_t *f,int p){(void)o;(void)f;(void)p;}
static void lv_obj_set_style_text_align(lv_obj_t *o,int a,int p){(void)o;(void)a;(void)p;}
static void lv_obj_remove_flag(lv_obj_t *o,int flag){o->flags&=~flag;}
static void lv_obj_add_flag(lv_obj_t *o,int flag){o->flags|=flag;}
static void lv_obj_set_flag(lv_obj_t *o,int flag,bool on){if(on)lv_obj_add_flag(o,flag);else lv_obj_remove_flag(o,flag);}
static void lv_obj_align(lv_obj_t *o,int a,int x,int y){o->align=a;o->x=a==LV_ALIGN_TOP_RIGHT?320-o->w+x:x;o->y=y;}
static void lv_obj_add_event_cb(lv_obj_t *o,void(*fn)(lv_event_t*),int c,void *d){(void)o;(void)fn;(void)c;(void)d;}
static lv_obj_t *muse_icon_create(lv_obj_t *p,muse_icon_t i,int px,uint32_t c){lv_obj_t *o=lv_obj_create(p);o->icon=i;o->w=o->h=px;o->color=c;o->flags=0;return o;}
static void muse_icon_set(lv_obj_t *o,muse_icon_t i,int px,uint32_t c){o->icon=i;o->w=o->h=px;o->color=c;}
static void lv_label_set_text(lv_obj_t *o,const char *s){assert(strlen(s)<sizeof(o->text));strcpy(o->text,s);}
void muse_stackchan_controls_tick(void);
'''
CASES=r'''
@TOUCH_FUNCTIONS@
static void event(unsigned id,lv_event_code_t code){lv_event_t e={.data=id?(void*)1:NULL,.code=code};on_control(&e);}
static void read(muse_touch_sample_t kind,bool down){note_sample(read_begin(),kind,down);}
static void draw_only(void){event(0,LV_EVENT_DRAW_POST_END);event(1,LV_EVENT_DRAW_POST_END);}
/* Drawn and on the panel, seen by the next tick, then LVGL's next read sees no finger. */
static void draw(void){draw_only();flushed();muse_stackchan_controls_tick();read(MUSE_TOUCH_SAMPLE_PHYSICAL,false);}
static void ready(void){muse_stackchan_controls_tick();draw();}
static void press(unsigned id,muse_touch_sample_t kind){read(kind,true);event(id,LV_EVENT_PRESSED);}
static void lift(unsigned id,muse_touch_sample_t kind){read(kind,false);event(id,LV_EVENT_RELEASED);event(id,LV_EVENT_CLICKED);}
static void click(unsigned id){press(id,MUSE_TOUCH_SAMPLE_PHYSICAL);lift(id,MUSE_TOUCH_SAMPLE_PHYSICAL);}
static void refresh(void){lv_event_t e={.code=LV_EVENT_REFR_START};assert(g_refresh);g_refresh(&e);}
static void next_lease(void){g_lease++;}
static void lose_ready(void){g_ready=false;g_lease++;}   /* readiness lost ends the lease */
int main(int argc,char **argv){assert(argc==2);lv_obj_t root={.w=320,.h=240};muse_stackchan_controls_build(&root);ready();
 if(!strcmp(argv[1],"injected")){press(0,MUSE_TOUCH_SAMPLE_SYNTHETIC);lift(0,MUSE_TOUCH_SAMPLE_SYNTHETIC);press(1,MUSE_TOUCH_SAMPLE_SYNTHETIC);lift(1,MUSE_TOUCH_SAMPLE_SYNTHETIC);assert(!g_on&&!g_start);}
 else if(!strcmp(argv[1],"mixed")){
  press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);lift(0,MUSE_TOUCH_SAMPLE_SYNTHETIC);assert(!g_on);          /* scripted lift of a real down */
  read(MUSE_TOUCH_SAMPLE_PHYSICAL,false);press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);lift(0,MUSE_TOUCH_SAMPLE_UNKNOWN);assert(!g_on);   /* a failed read is no lift */
  read(MUSE_TOUCH_SAMPLE_PHYSICAL,false);press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);read(MUSE_TOUCH_SAMPLE_UNKNOWN,true);event(0,LV_EVENT_PRESSING);
  lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);                                                /* an unknown read mid-contact */
  read(MUSE_TOUCH_SAMPLE_UNKNOWN,false);press(1,MUSE_TOUCH_SAMPLE_PHYSICAL);lift(1,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_start);   /* down after an unknown "lift" */
  read(MUSE_TOUCH_SAMPLE_PHYSICAL,true);read(MUSE_TOUCH_SAMPLE_PHYSICAL,false);   /* a finger the next draw arms over */
  click(0);assert(g_on);}
 else if(!strcmp(argv[1],"held")){
  g_card=true;muse_stackchan_controls_tick();press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);   /* a finger down on the card */
  g_card=false;muse_stackchan_controls_tick();draw_only();flushed();muse_stackchan_controls_tick();   /* armed under the held finger */
  read(MUSE_TOUCH_SAMPLE_PHYSICAL,true);event(0,LV_EVENT_PRESSED);
  lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);
  g_face=false;muse_stackchan_controls_tick();g_face=true;muse_stackchan_controls_tick();
  press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);   /* shown again but not yet drawn */
  draw();click(0);assert(g_on);}
 else if(!strcmp(argv[1],"orphan")){event(0,LV_EVENT_CLICKED);event(1,LV_EVENT_CLICKED);assert(!g_on&&!g_start);}
 else if(!strcmp(argv[1],"swipe")){press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);g_swipe=true;event(0,LV_EVENT_PRESSING);g_swipe=false;lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);}
 else if(!strcmp(argv[1],"lost")){press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);event(0,LV_EVENT_PRESS_LOST);lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);}
 else if(!strcmp(argv[1],"card")){press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);g_card=true;lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);click(1);assert(!g_on&&!g_start);}
 else if(!strcmp(argv[1],"hidden")){click(0);assert(g_on);g_face=false;muse_stackchan_controls_tick();assert(!g_on&&(s_mic->flags&LV_OBJ_FLAG_HIDDEN)&&(s_call->flags&LV_OBJ_FLAG_HIDDEN));}
 else if(!strcmp(argv[1],"covered")){
  /* A cover drawn this frame revokes HOME before the frame reaches the panel, ahead of the next tick. */
  bool *covers[]={&g_menu,&g_image,&g_update,&g_video};
  for(unsigned i=0;i<4;i++){muse_stackchan_controls_tick();draw();click(0);assert(g_on);*covers[i]=true;refresh();assert(!g_on);
   press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);muse_stackchan_controls_tick();assert(s_mic->flags&LV_OBJ_FLAG_HIDDEN);*covers[i]=false;}
  /* A cover only a frame's refresh saw, gone by the next tick: both controls act again once drawn again. */
  muse_stackchan_controls_tick();draw();g_menu=true;refresh();g_menu=false;
  muse_stackchan_controls_tick();draw();click(0);assert(g_on);click(1);assert(g_start==1);}
 else if(!strcmp(argv[1],"displaced")){
  /* HOME still the selected tile but moved off its place (a swipe under way): listening ends at the next frame, and
   * back in place the controls act only after a new drawing. */
  click(0);assert(g_on);muse_stackchan_controls_tick();draw();g_aligned=false;refresh();assert(!g_on);
  muse_stackchan_controls_tick();assert(s_mic->flags&LV_OBJ_FLAG_HIDDEN);
  g_aligned=true;muse_stackchan_controls_tick();click(0);assert(!g_on);
  draw();click(0);assert(g_on);}
 else if(!strcmp(argv[1],"handoff")){
  /* Video takes the panel before LVGL's refresh or tick saw it open (both stopped then): the handoff ends listening
   * and disarms HOME, so neither a tap before a new drawing nor a contact begun before the handoff acts. */
  click(0);assert(g_on);muse_stackchan_controls_tick();draw();
  g_video=true;muse_stackchan_controls_covered();assert(!g_on);g_video=false;
  click(0);assert(!g_on);
  muse_stackchan_controls_tick();draw();press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);
  g_video=true;muse_stackchan_controls_covered();g_video=false;lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);
  muse_stackchan_controls_tick();draw();click(0);assert(g_on);}
 else if(!strcmp(argv[1],"call")){click(0);click(1);assert(g_start==1&&g_call&&!g_on);muse_stackchan_controls_tick();assert(s_call_icon->icon==MUSE_ICON_CALL_END&&!strcmp(s_call_text->text,"End"));
  click(1);assert(g_end==0);draw();g_ready=false;click(1);assert(g_end==1&&!g_call&&!g_locks);}
 else if(!strcmp(argv[1],"rapid_calls")){g_call=true;muse_stackchan_controls_tick();draw();press(1,MUSE_TOUCH_SAMPLE_PHYSICAL);g_call=false;g_call_generation++;g_call=true;g_call_generation++;lift(1,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(g_call&&!g_end);g_call=false;muse_stackchan_controls_tick();draw();press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);g_call=true;g_call_generation++;g_call=false;g_call_generation++;lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on&&!g_start);}
 else if(!strcmp(argv[1],"call_race")){
  /* A proven call change that lands while the lift waits for the call-control lock: Call never becomes End. */
  press(1,MUSE_TOUCH_SAMPLE_PHYSICAL);g_incoming=true;lift(1,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(g_call&&!g_start&&!g_end&&!g_locks);
  muse_stackchan_controls_tick();draw();press(1,MUSE_TOUCH_SAMPLE_PHYSICAL);g_incoming=true;lift(1,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_call&&!g_start&&!g_end);}
 else if(!strcmp(argv[1],"stale_render")){
  /* A call arrives after Call was drawn and before the next tick: a tap on the drawn Call never ends it. */
  g_call=true;g_call_generation++;click(1);assert(g_call&&!g_end&&!g_start);
  muse_stackchan_controls_tick();click(1);assert(!g_end);   /* End set, not yet drawn */
  draw();click(1);assert(g_end==1&&!g_call);
  /* ...and one that ends and is replaced between ticks: End drawn for the old call never ends the new one. */
  g_call=true;g_call_generation++;muse_stackchan_controls_tick();draw();g_call_generation+=2;click(1);assert(g_call&&g_end==1);
  muse_stackchan_controls_tick();draw();click(1);assert(g_end==2);}
 else if(!strcmp(argv[1],"panel")){
  /* A control acts only once its drawing is on the panel: not while its flush is on its way, never from a dropped one. */
  g_face=false;muse_stackchan_controls_tick();g_face=true;muse_stackchan_controls_tick();draw_only();muse_stackchan_controls_tick();
  read(MUSE_TOUCH_SAMPLE_PHYSICAL,false);click(0);assert(!g_on);                          /* drawn into a buffer, not yet sent */
  dropped();muse_stackchan_controls_tick();read(MUSE_TOUCH_SAMPLE_PHYSICAL,false);click(0);assert(!g_on);   /* never got there */
  flushed();muse_stackchan_controls_tick();click(0);assert(!g_on);                        /* a later refresh is no redraw of it */
  draw();click(0);assert(g_on);                                                            /* drawn again, on the panel */
  /* On the panel by the time of the touch-down but not yet seen: armed there, so that touch never counts. */
  muse_stackchan_controls_tick();draw_only();flushed();click(0);assert(g_on);click(0);assert(!g_on);}
 else if(!strcmp(argv[1],"mic_drawn")){
  /* Listening drawn On, then revoked before the next tick: a tap on that "On" never turns it back on. */
  click(0);assert(g_on);muse_stackchan_controls_tick();draw();muse_handsfree_set_enabled(false,false,0);click(0);assert(!g_on);
  click(0);assert(!g_on);muse_stackchan_controls_tick();click(0);assert(!g_on);draw();click(0);assert(g_on);}
 else if(!strcmp(argv[1],"lease")){
  /* A contact that spans a new capture lease (a re-proof, both ends ready) never opts in at its lift: one the lease
   * moved under while its touch-down's look-up waited for the BLE lock (the lift's look-up sees that new lease too)... */
  g_in_lookup=next_lease;press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);
  /* ...or before its lift... */
  press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);g_lease++;lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);
  click(0);assert(g_on);   /* ...a new one, begun under it, does */
  /* Off stays unconditional. */
  muse_stackchan_controls_tick();draw();press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);g_lease++;lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on);}
 else if(!strcmp(argv[1],"app_hint")){
  /* A refused opt-in asks for the app only when its touch-down's look-up found no lease with the epoch steady (the
   * app away, or its push-to-talk off)... */
  g_ready=false;click(0);assert(!g_on&&g_hint&&!strcmp(g_hint,"Muse app: connect, push-to-talk on"));
  /* ...never when the lease ended during that look-up, the app ready again by the lift... */
  g_ready=true;g_hint=NULL;g_in_lookup=lose_ready;press(0,MUSE_TOUCH_SAMPLE_PHYSICAL);g_ready=true;
  lift(0,MUSE_TOUCH_SAMPLE_PHYSICAL);assert(!g_on&&!g_hint);
  /* ...nor when a new lease replaced it during the look-up. */
  g_in_lookup=next_lease;click(0);assert(!g_on&&!g_hint);
  click(0);assert(g_on);}
 else if(!strcmp(argv[1],"touch_sink")){assert(touch_shareable());g_call=true;assert(!touch_shareable());g_call=false;assert(touch_shareable());}
 else return 2;
 for(unsigned i=0;i<g_n;i++)free(g_objs[i]);
 return 0;}
'''
class StackChanControls(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cc=shlex.split(os.environ.get('CC','cc'))
        if not shutil.which(cc[0]):raise unittest.SkipTest('C compiler unavailable')
        tmp=tempfile.TemporaryDirectory(prefix='stackchan-controls-');cls.addClassCleanup(tmp.cleanup);d=Path(tmp.name)
        source=(MUSE/'muse_stackchan_controls.c').read_text();source='\n'.join(l for l in source.splitlines() if not l.startswith('#include'))
        from test_stackchan_ble import function
        share=function((MUSE/'muse_ui.c').read_text(),'touch_shareable')
        touch=(MUSE/'muse_touch.c').read_text()
        start=touch.index('typedef struct {\n    TaskHandle_t task;')
        stop=touch.index('\n',touch.index('static atomic_uint s_reads;'))
        state=touch[start:stop]+'\n'+'\n'.join(function(touch,n) for n in ('reader','read_begin','note_sample','muse_touch_reads','muse_touch_contact_fresh'))
        header=HEADER.replace('@TOUCH_FAKES@',TOUCH_FAKES).replace('@TOUCH_STATE@',state)
        (d/'h.c').write_text(header+source+share+CASES.replace('@TOUCH_FUNCTIONS@',''));cls.exe=d/'test'
        r=subprocess.run([*cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-function',*sanitizer_flags('-fno-sanitize-recover=undefined'),'-g','-I',str(MUSE),str(d/'h.c'),'-o',str(cls.exe)],capture_output=True,text=True)
        if r.returncode:raise AssertionError(r.stdout+r.stderr)
    def case(self,name):
        r=subprocess.run([str(self.exe),name],capture_output=True,text=True,timeout=30);self.assertEqual(r.returncode,0,r.stdout+r.stderr)
    def test_injected_touches_never_enable_listening_or_call(self):self.case('injected')
    def test_synthetic_or_failed_reads_never_complete_a_real_down(self):self.case('mixed')
    def test_a_finger_down_before_the_controls_were_drawn_never_acts(self):self.case('held')
    def test_covers_revoke_listening_before_the_next_tick(self):self.case('covered')
    def test_a_panel_handoff_disarms_home_without_a_refresh_or_tick(self):self.case('handoff')
    def test_call_change_under_the_call_lock_never_turns_call_into_end(self):self.case('call_race')
    def test_call_or_end_acts_as_drawn_not_as_the_live_call_state(self):self.case('stale_render')
    def test_controls_act_only_once_their_drawing_is_on_the_panel(self):self.case('panel')
    def test_mic_acts_as_drawn_not_as_the_live_listening_state(self):self.case('mic_drawn')
    def test_a_mic_contact_spanning_a_new_lease_never_opts_in(self):self.case('lease')
    def test_only_a_steady_look_up_without_a_lease_asks_for_the_app(self):self.case('app_hint')
    def test_click_without_matching_down_is_ignored(self):self.case('orphan')
    def test_swipe_cancels(self):self.case('swipe')
    def test_lost_press_cancels(self):self.case('lost')
    def test_card_appearing_during_press_blocks_action(self):self.case('card')
    def test_hidden_screen_revokes_listening(self):self.case('hidden')
    def test_a_swipe_off_home_revokes_listening_from_its_first_movement(self):self.case('displaced')
    def test_call_start_end_reuse_sdk_and_revoke_listening(self):self.case('call')
    def test_call_touch_is_not_shared_with_remote_home_ui(self):self.case('touch_sink')
    def test_rapid_call_generations_reject_stale_mic_and_end_clicks_without_ticks(self):self.case('rapid_calls')
if __name__=='__main__':unittest.main()
