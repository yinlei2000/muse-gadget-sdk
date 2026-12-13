# Copyright (c) Meta Platforms, Inc. and affiliates.
# SPDX-License-Identifier: Apache-2.0
"""Actual local hands-free controller/core. No device, network, account or personal audio."""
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
ROOT=Path(__file__).resolve().parents[1]
MUSE=ROOT/'components/muse'

HEADER=r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "muse_handsfree_core.h"
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
#define ESP_LOGI(tag,...) ((void)(tag))
#define IRAM_ATTR
#define CONFIG_MUSE_HANDSFREE_VAD 1
#define CONFIG_MUSE_VIDEO 1
typedef enum {MUSE_MODE_IDLE,MUSE_MODE_LISTENING,MUSE_MODE_SPEAKING,MUSE_MODE_THINKING,MUSE_MODE_OFF} muse_mode_t;
typedef enum {MUSE_CALL_NONE,MUSE_CALL_ASKED,MUSE_CALL_CONNECTING,MUSE_CALL_LIVE} muse_call_phase_t;
static int64_t g_us=1000000;
static bool g_sleep,g_lock,g_call,g_audible,g_ring,g_own,g_nomem,g_ready=true,g_cancel_send;
static uint32_t g_epoch=7,g_call_epoch;
static unsigned g_alloc,g_sends;
static size_t g_sent_frames;
static float g_level;
static muse_mode_t g_mode=MUSE_MODE_IDLE;
static int64_t esp_timer_get_time(void){return g_us;}
static bool g_video;
static bool muse_video_is_open(void){return g_video;}
/* What muse_call.c's card code, compiled below, reads and calls: the card (muse_call_card), the call's phase, the
 * HUD state a card drops and the panel's width; and the call's video: LVGL paused for it, and what it presents
 * (muse_video.c's own muse_video_call_shown_overlay, compiled below, over the show task's atomics). */
#define CONFIG_MUSE_BOARD_M5STACK_STACKCHAN 1
#define CONFIG_MUSE_GADGET_BLE_AUDIO 1
#define VIDEO_PUBLISH_GUARD 1
#include "muse_stackchan_call_hud.h"
static volatile bool s_card;
static volatile unsigned s_card_seq;
static int64_t s_controls_until_us,s_hint_until_us;
static struct{bool down;}s_press;
static void ctl_sync(void){}
static muse_call_phase_t call_phase(void){return g_call?MUSE_CALL_LIVE:MUSE_CALL_NONE;}
typedef struct{int16_t x,y,w,h;}muse_board_win_t;
static struct{int width;}g_board={320},*muse_board=&g_board;
static bool g_drawing;
static bool muse_video_drawing(void){return g_drawing;}
static atomic_uint s_pres_epoch=1,s_pres_shown,s_pres_ovl,s_pres_ovl_pub,s_pres_win_x,s_pres_win_y;
static bool s_call,s_ui;
void muse_handsfree_call_covered(void);
static bool muse_state_asleep(void){return g_sleep;}
static bool muse_passcode_locked(void){return g_lock;}
static bool g_owner=true,g_cancel_call,g_muted;
static bool muse_call_owner_active(void){return g_call&&g_owner;}
static bool muse_call_mic_enabled(void){return g_call&&g_owner&&!g_muted;}
static bool muse_call_active(void){return g_call;}
static uint32_t muse_call_generation(void){return g_call_epoch;}
static muse_call_phase_t muse_call_phase(int *unused){(void)unused;return g_call?MUSE_CALL_LIVE:MUSE_CALL_NONE;}
static muse_mode_t muse_state_mode(float *unused){(void)unused;return g_mode;}
static void muse_state_set_mode(muse_mode_t mode){g_mode=mode;}
static void muse_state_set_level(float level){g_level=level;}
static void muse_state_set_own_turn(bool on){g_own=on;}
static void muse_state_set_hint(const char *hint){(void)hint;}
static void muse_mic_ring_set(bool on){g_ring=on;}
static bool mg_voice_speaker_active(void){return g_audible;}
static void (*g_in_lease)(void),(*g_in_free)(void);   /* runs once in the next lease read or free: a tap landing there */
static void hook(void (**f)(void)){void (*run)(void)=*f;*f=NULL;if(run)run();}
static uint32_t mg_voice_handsfree_lease(void){hook(&g_in_lease);return g_ready?g_epoch:0;}
static uint32_t mg_voice_call_capture_lease(void){return g_ready&&g_call&&g_owner?g_epoch:0;}
static size_t heap_caps_get_free_size(unsigned caps){(void)caps;return g_nomem?0:2*1024*1024;}
static size_t heap_caps_get_largest_free_block(unsigned caps){(void)caps;return g_nomem?0:2*1024*1024;}
static void *heap_caps_malloc(size_t n,unsigned caps){(void)caps;void *p=malloc(n);if(p)g_alloc++;return p;}
static void hf_free(void *p){if(p){assert(g_alloc);g_alloc--;free(p);}hook(&g_in_free);}
#define free(p) hf_free(p)
static unsigned g_cancelled;
static uint32_t g_cancel_gen;   /* the generation the last cancel named */
static bool (*g_cancel_owner)(uint32_t),(*g_send_owner)(uint32_t);   /* the predicates the last cancel and send named */
static void mg_voice_handsfree_cancel(bool(*owner)(uint32_t),uint32_t gen){assert(owner);g_cancel_owner=owner;g_cancel_gen=gen;g_cancelled++;}
bool muse_handsfree_set_enabled(bool on,bool real,uint32_t lease);
static bool mg_voice_handsfree_send(const int16_t *p,size_t n,uint32_t lease,bool(*valid)(uint32_t),uint32_t gen){
    assert(p&&n&&lease==g_epoch);g_send_owner=valid;if(g_cancel_send)muse_handsfree_set_enabled(false,false,0);
    if(g_cancel_call){g_call=false;g_call_epoch++;}
    if(!valid(gen))return false;
    g_sends++;g_sent_frames=n;return true;
}
'''
CASES=r'''
static void audio(int amplitude){int16_t p[320];for(int i=0;i<320;i++)p[i]=(int16_t)amplitude;g_us+=20000;muse_handsfree_audio(p,320);}
static void arm(void){muse_handsfree_visible(true);muse_handsfree_motion_quiet(true);assert(muse_handsfree_set_enabled(true,true,g_epoch));for(int i=0;i<30;i++)audio(0);assert(muse_handsfree_phase()==MUSE_HF_ARMED);}
static void arm_call(void){g_call=true;g_mode=MUSE_MODE_SPEAKING;muse_handsfree_visible(false);muse_handsfree_motion_quiet(true);for(int i=0;i<30;i++)audio(0);assert(!muse_handsfree_enabled()&&muse_handsfree_call_mic()&&muse_handsfree_phase()==MUSE_HF_ARMED&&g_ring);}
static void speech(void){for(int i=0;i<4;i++)audio(1000);assert(muse_handsfree_phase()==MUSE_HF_RECORDING);for(int i=0;i<40;i++)audio(1000);}
static void endpoint(void){for(int i=0;i<35;i++)audio(0);assert(muse_handsfree_ready());}
static void off(void){muse_handsfree_set_enabled(false,false,0);muse_handsfree_poll();assert(!muse_handsfree_enabled()&&muse_handsfree_phase()==MUSE_HF_OFF&&!g_alloc);}
static void tap(void){assert(muse_handsfree_set_enabled(true,true,g_epoch));}
/* The show task presenting a whole picture of the call over x0..x1 of the panel, its overlay unchanged by the draw
 * (muse_video.c's publication), and video giving the panel back (pause_lvgl: LVGL runs again, the picture is taken
 * away, and the panel's bridge hands LVGL the panel). */
static void present_at(unsigned x0,unsigned x1){g_drawing=true;s_call=true;unsigned e=atomic_load(&s_pres_epoch);
 atomic_store(&s_pres_win_x,x0<<16|x1);atomic_store(&s_pres_win_y,240u);atomic_store(&s_pres_ovl_pub,e);atomic_store(&s_pres_shown,e);}
static void present(void){present_at(0,320);}
static void yield(void){g_drawing=false;atomic_fetch_add(&s_pres_epoch,1);muse_call_panel_back();}
#define MUSE_BTN_TALK_PRESS 1u
#define MUSE_PRESS_KEY 0
/* The talk key's press hook (glue_press, which waits for the BLE lock): what a pump holding that lock sees by then. */
static uint32_t g_hook_gen;static bool g_hook_ran,g_hook_current,g_hook_on;
static void muse_input_press(int src){(void)src;g_hook_ran=true;g_hook_current=current(g_hook_gen);g_hook_on=muse_handsfree_enabled();}
@TALK_KEY@
int main(int argc,char **argv){assert(argc==2);
 if(!strcmp(argv[1],"off")){for(int i=0;i<100;i++)audio(2000);assert(!g_sends&&!g_alloc&&!g_ring&&!muse_handsfree_enabled());}
 else if(!strcmp(argv[1],"local")){muse_handsfree_visible(true);assert(!muse_handsfree_set_enabled(true,false,g_epoch));
  assert(!muse_handsfree_set_enabled(true,true,g_epoch+1));   /* a touch begun under another lease */
  g_ready=false;assert(!muse_handsfree_set_enabled(true,true,g_epoch));assert(!g_alloc);}
 else if(!strcmp(argv[1],"utterance")){arm();speech();assert(!g_sends&&g_ring&&g_own);endpoint();assert(!g_sends);assert(muse_handsfree_send());assert(g_sends==1&&g_sent_frames>320*40&&muse_handsfree_phase()==MUSE_HF_WAITING);assert(!g_ring&&!g_own);off();}
 else if(!strcmp(argv[1],"during_send")){arm();speech();endpoint();g_cancel_send=true;assert(!muse_handsfree_send());muse_handsfree_poll();assert(!g_sends&&!g_alloc&&!g_ring);}
 else if(!strcmp(argv[1],"proof")){arm();speech();g_epoch++;audio(1000);assert(!muse_handsfree_enabled()&&!g_sends&&!g_alloc);g_ready=true;audio(1000);assert(!muse_handsfree_enabled());}
 else if(!strcmp(argv[1],"loss")){arm();speech();g_ready=false;audio(1000);assert(!muse_handsfree_enabled()&&!g_sends&&!g_alloc);}
 else if(!strcmp(argv[1],"sleep")){arm();speech();g_sleep=true;muse_handsfree_poll();assert(!muse_handsfree_enabled()&&!g_sends&&!g_alloc);}
 else if(!strcmp(argv[1],"hidden")){arm();speech();assert(g_ring&&g_own);muse_handsfree_visible(false);muse_handsfree_poll();
  assert(!muse_handsfree_enabled()&&!g_sends&&!g_alloc&&!g_ring&&!g_own);}
 else if(!strcmp(argv[1],"motion")){muse_handsfree_visible(true);assert(muse_handsfree_set_enabled(true,true,g_epoch));for(int i=0;i<60;i++)audio(2000);assert(muse_handsfree_phase()==MUSE_HF_SUPPRESSED&&!g_sends&&!g_ring);off();}
 else if(!strcmp(argv[1],"gap")){arm();speech();g_us+=400000;audio(1000);assert(!muse_handsfree_ready()&&!g_sends&&!g_ring);
  /* ...and one while armed: the pre-roll heard before it (100s here) never leads the next take. */
  for(int i=0;i<30;i++){audio(0);}assert(muse_handsfree_phase()==MUSE_HF_ARMED);
  for(int i=0;i<20;i++){audio(100);}g_us+=400000;audio(0);assert(muse_handsfree_phase()==MUSE_HF_SUPPRESSED&&!g_ring);
  for(int i=0;i<30;i++){audio(0);}speech();assert(s_frames>0);for(size_t i=0;i<s_frames;i++){assert(s_stage[i]!=100);}
  /* ...and a mic DMA overflow between two reads on time: the take under way goes too. */
  muse_handsfree_mic_gap();audio(1000);assert(!muse_handsfree_ready()&&!s_frames&&!g_ring&&muse_handsfree_phase()==MUSE_HF_SUPPRESSED);off();}
 else if(!strcmp(argv[1],"max")){
  /* A full pre-roll and a BEGIN read 1 ms late: the take's last read finds the stage full. It ends there and is sent
   * at mg_voice_handsfree_send's limit, not discarded. */
  arm();for(int i=0;i<20;i++)audio(0);for(int i=0;i<3;i++)audio(1000);g_us+=1000;audio(1000);g_us-=1000;
  assert(muse_handsfree_phase()==MUSE_HF_RECORDING);
  for(int i=0;i<800&&!muse_handsfree_ready();i++)audio(1000);
  assert(muse_handsfree_ready());assert(muse_handsfree_send());assert(g_sent_frames==16u*15400u);off();}
 else if(!strcmp(argv[1],"memory")){g_nomem=true;muse_handsfree_visible(true);assert(muse_handsfree_set_enabled(true,true,g_epoch));muse_handsfree_poll();assert(!g_alloc&&!muse_handsfree_enabled()&&!g_sends);}
 else if(!strcmp(argv[1],"other_ring")){g_ring=true;g_mode=MUSE_MODE_SPEAKING;g_level=.7f;muse_handsfree_poll();assert(g_ring&&g_level==.7f);}
 else if(!strcmp(argv[1],"call_toggle")){arm_call();assert(!muse_handsfree_set_enabled(true,true,g_epoch));assert(muse_handsfree_set_enabled(false,true,0));muse_handsfree_visible(false);muse_handsfree_poll();assert(muse_handsfree_call_mic()&&!muse_handsfree_enabled());speech();endpoint();assert(muse_handsfree_send());g_call=false;g_call_epoch++;muse_handsfree_poll();assert(!g_alloc&&!g_ring);}
 else if(!strcmp(argv[1],"long_reply")){
  /* A reply that starts in time and still plays at the 30 s mark: HOME waits for its end and tail, then listens on. */
  arm();speech();endpoint();assert(muse_handsfree_send());g_audible=true;audio(0);g_us+=30000000;audio(0);
  assert(muse_handsfree_enabled()&&muse_handsfree_phase()==MUSE_HF_WAITING);
  g_audible=false;for(int i=0;i<60;i++){audio(0);}assert(muse_handsfree_enabled()&&muse_handsfree_phase()==MUSE_HF_ARMED);off();}
 else if(!strcmp(argv[1],"call_cut")){
  /* A phone call starts during a HOME take and ends with no reply: the take's own turn and LISTENING go back. */
  arm();speech();assert(g_own&&g_mode==MUSE_MODE_LISTENING);
  g_call=true;g_call_epoch++;muse_handsfree_poll();g_call=false;g_call_epoch++;muse_handsfree_poll();
  assert(!g_own&&g_mode==MUSE_MODE_IDLE&&!g_ring&&!g_alloc&&!g_sends);}
 else if(!strcmp(argv[1],"call_unproven")){g_call=true;g_owner=false;muse_handsfree_motion_quiet(true);for(int i=0;i<60;i++)audio(1000);assert(!g_alloc&&!g_sends&&!g_ring&&!muse_handsfree_call_mic());}
 else if(!strcmp(argv[1],"call_send_end")){arm_call();speech();endpoint();g_cancel_call=true;assert(!muse_handsfree_send());muse_handsfree_poll();assert(!g_sends&&!g_alloc&&!g_ring);}
 else if(!strcmp(argv[1],"call_timeout")){arm_call();speech();endpoint();assert(muse_handsfree_send());g_us+=31000000;audio(0);assert(muse_handsfree_call_mic()&&muse_handsfree_phase()==MUSE_HF_SUPPRESSED);for(int i=0;i<30;i++)audio(0);speech();endpoint();assert(muse_handsfree_send()&&g_sends==2);g_call=false;g_call_epoch++;muse_handsfree_poll();assert(!g_alloc&&!g_ring);}
 else if(!strcmp(argv[1],"call_reproof")){arm_call();speech();g_ready=false;muse_handsfree_poll();assert(!g_alloc&&!g_sends&&!g_ring);g_epoch++;g_ready=true;for(int i=0;i<30;i++)audio(0);assert(muse_handsfree_call_mic()&&!muse_handsfree_enabled());g_call=false;g_call_epoch++;muse_handsfree_poll();assert(!g_alloc);}
 else if(!strcmp(argv[1],"call_preempt")){
  /* The input task's press moves the generation first; the voice task's preempt still cancels the drain it sent. */
  arm_call();speech();endpoint();assert(muse_handsfree_send());uint32_t old=s_seen;assert(current(old));
  muse_handsfree_pressed();assert(!current(old));muse_handsfree_preempt();
  assert(g_cancelled==1&&g_cancel_gen==old&&g_cancel_owner==g_send_owner&&!g_ring);
  muse_handsfree_poll();assert(muse_handsfree_call_mic()&&!current(old));g_call=false;g_call_epoch++;muse_handsfree_poll();assert(!g_alloc);}
 else if(!strcmp(argv[1],"stale_revoke")){
  /* A real tap that lands while a pass reads HOME off fails that pass's revocation and is kept... */
  muse_handsfree_visible(true);muse_handsfree_motion_quiet(true);g_in_lease=tap;muse_handsfree_poll();assert(muse_handsfree_enabled());
  for(int i=0;i<30;i++){audio(0);}assert(muse_handsfree_phase()==MUSE_HF_ARMED);
  /* ...and one that lands during a revocation's cleanup (a new lease mid-take) is kept and starts afresh: the take
   * recording before it never goes on under it. */
  speech();g_epoch++;g_in_free=tap;muse_handsfree_poll();assert(muse_handsfree_enabled()&&!g_sends);
  for(int i=0;i<40;i++){audio(0);}assert(!muse_handsfree_ready()&&muse_handsfree_phase()==MUSE_HF_ARMED&&!g_sends);off();}
 else if(!strcmp(argv[1],"press_order")){
  /* The input task's checked press revokes HOME and the staged take before its press hook can wait on the BLE lock. */
  arm();speech();endpoint();g_hook_gen=s_seen;assert(current(g_hook_gen));talk_key(MUSE_BTN_TALK_PRESS);
  assert(g_hook_ran&&!g_hook_current&&!g_hook_on);muse_handsfree_poll();assert(!g_alloc);}
 else if(!strcmp(argv[1],"press_at_lift")){
  /* A PWR press while the lift's lease look-up waits for the BLE lock is newer than the lift: HOME stays off. A tap
   * after it turns HOME on. */
  muse_handsfree_visible(true);muse_handsfree_motion_quiet(true);g_in_lease=muse_handsfree_pressed;
  assert(!muse_handsfree_set_enabled(true,true,g_epoch));muse_handsfree_poll();assert(!muse_handsfree_enabled()&&!g_alloc);
  tap();assert(muse_handsfree_enabled());off();}
 else if(!strcmp(argv[1],"video")){arm();speech();g_video=true;audio(1000);assert(!muse_handsfree_enabled()&&!g_sends&&!g_alloc&&!g_ring);g_video=false;audio(1000);assert(!muse_handsfree_enabled());}
 else if(!strcmp(argv[1],"call_muted")){arm_call();speech();uint32_t old=s_seen;g_muted=true;g_call_epoch++;muse_handsfree_poll();assert(!current(old)&&!g_alloc&&!g_ring&&!muse_handsfree_call_mic());g_muted=false;g_call_epoch++;for(int i=0;i<30;i++)audio(0);assert(muse_handsfree_call_mic()&&!current(old));speech();endpoint();assert(muse_handsfree_send());g_call=false;g_call_epoch++;muse_handsfree_poll();assert(!g_alloc);}
 else if(!strcmp(argv[1],"call_card")){
  /* A card in the place of Mic and End pauses call capture as sleep does: a take already handed over fails its owner
   * check at once (its send stops at the next slice, its drain at the next pump), a staged one goes unsent, and speech
   * under the card keeps nothing... */
  arm_call();speech();endpoint();uint32_t old=s_seen;assert(current(old));s_card=true;assert(!current(old)&&!muse_handsfree_call_mic());
  assert(!muse_handsfree_send()&&!g_sends&&!g_alloc&&!g_ring&&muse_handsfree_phase()==MUSE_HF_OFF);
  for(int i=0;i<60;i++){audio(1000);}assert(!g_alloc&&!g_sends);
  /* ...and once the card goes, the call listens again with no tap, in a new generation. */
  s_card=false;for(int i=0;i<30;i++){audio(0);}
  assert(muse_handsfree_call_mic()&&muse_handsfree_phase()==MUSE_HF_ARMED&&g_ring&&!current(old));
  speech();endpoint();assert(muse_handsfree_send()&&g_sends==1);g_call=false;g_call_epoch++;muse_handsfree_poll();assert(!g_alloc);}
 else if(!strcmp(argv[1],"call_card_video")){
  /* A card up while the call's video has the panel: capture waits for a whole picture of the call presented with Mic
   * and End drawn on it, all of their row inside it; none yet, one that leaves their row off it, or a stream that isn't
   * the call's keeps it paused... */
  g_call=true;g_mode=MUSE_MODE_SPEAKING;muse_handsfree_motion_quiet(true);s_card=true;g_drawing=true;s_call=true;
  for(int i=0;i<30;i++){audio(0);}assert(!muse_handsfree_call_mic()&&!g_alloc&&!g_ring);
  present_at(40,280);for(int i=0;i<30;i++){audio(0);}assert(!muse_handsfree_call_mic()&&!g_alloc&&!g_ring);
  s_ui=true;present();for(int i=0;i<30;i++){audio(0);}assert(!muse_handsfree_call_mic()&&!g_alloc&&!g_ring);
  /* ...with one on the panel the call listens on under the card and its take goes... */
  s_ui=false;present();for(int i=0;i<30;i++){audio(0);}
  assert(muse_handsfree_call_mic()&&muse_handsfree_phase()==MUSE_HF_ARMED&&g_ring);speech();endpoint();
  assert(muse_handsfree_send()&&g_sends==1);
  /* ...until the video stops drawing over it: the card takes their place and capture pauses, the take's drain too. */
  uint32_t old=s_seen;assert(current(old));g_drawing=false;assert(!current(old));
  audio(0);assert(!g_alloc&&!g_ring&&!muse_handsfree_call_mic());g_call=false;g_call_epoch++;muse_handsfree_poll();assert(!g_alloc);}
 else if(!strcmp(argv[1],"call_card_blink")){
  /* A card that comes up over the call's view and goes again before the voice task looks still ends the take: a staged
   * one goes unsent, and the next one starts afresh... */
  arm_call();speech();endpoint();uint32_t old=s_seen;muse_call_card(true);muse_call_card(false);
  assert(!current(old)&&!muse_handsfree_send()&&!g_sends);
  for(int i=0;i<30;i++){audio(0);}assert(muse_handsfree_call_mic()&&muse_handsfree_phase()==MUSE_HF_ARMED&&g_ring);
  /* ...one handed over stops at its next slice or pump... */
  speech();endpoint();assert(muse_handsfree_send()&&g_sends==1);old=s_seen;assert(current(old));
  muse_call_card(true);muse_call_card(false);assert(!current(old)&&muse_handsfree_call_mic());
  /* ...and under a card the call's video draws over, video that gives the panel back and takes it again with a new
   * picture before the voice task looks ends the take the same way. */
  muse_call_card(true);present();for(int i=0;i<30;i++){audio(0);}speech();endpoint();old=s_seen;
  yield();present();assert(!current(old)&&!muse_handsfree_send()&&g_sends==1);
  for(int i=0;i<30;i++){audio(0);}speech();endpoint();assert(muse_handsfree_send()&&g_sends==2);
  g_call=false;g_call_epoch++;muse_handsfree_poll();assert(!g_alloc);}
 else return 2;
 return 0;}
'''

def body(text,head):
    """The function that starts at head, through its closing brace."""
    start=text.index(head);end=text.index('{',start)+1;depth=1
    while depth:depth+=(text[end]=='{')-(text[end]=='}');end+=1
    return text[start:end]

class HandsFreeController(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cc=shlex.split(os.environ.get('CC','cc'))
        if not shutil.which(cc[0]):raise unittest.SkipTest('C compiler unavailable')
        tmp=tempfile.TemporaryDirectory(prefix='handsfree-');cls.addClassCleanup(tmp.cleanup)
        d=Path(tmp.name);source=(MUSE/'muse_handsfree.c').read_text()
        # Only replace platform includes; compile every production state/body.
        source='\n'.join(l for l in source.splitlines() if not l.startswith('#include'))
        # The input task's checked talk-key press, as muse_input.c runs it.
        inp=(MUSE/'muse_input.c').read_text();start=inp.index('if (own & MUSE_BTN_TALK_PRESS) {')
        end=inp.index('{',start)+1;depth=1
        while depth:depth+=(inp[end]=='{')-(inp[end]=='}');end+=1
        press='static void talk_key(unsigned own){\n'+inp[start:end]+'\n}\n'
        # What a call picture presents (muse_video.c), and a card's pause and edge as muse_call.c decides them.
        video=(MUSE/'muse_video.c').read_text();call=(MUSE/'muse_call.c').read_text()
        parts=[body(video,'bool muse_video_call_shown_overlay(uint32_t *gen, muse_board_win_t *win)\n{')]
        parts+=[body(call,head+'\n{') for head in ('bool muse_call_card_pauses_capture(void)',
            'static void stackchan_card_check(void)','void muse_call_panel_back(void)','void muse_call_card(bool up)')]
        (d/'h.c').write_text(HEADER+'\n'.join(parts)+'\n'+source+CASES.replace('@TALK_KEY@',press));cls.exe=d/'test'
        result=subprocess.run([*cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-function',
            *sanitizer_flags('-fno-sanitize-recover=undefined'),'-g','-I',str(MUSE),str(d/'h.c'),str(MUSE/'muse_handsfree_core.c'),
            '-o',str(cls.exe)],capture_output=True,text=True)
        if result.returncode:raise AssertionError(result.stdout+result.stderr)
    def case(self,name):
        r=subprocess.run([str(self.exe),name],capture_output=True,text=True,timeout=30)
        self.assertEqual(r.returncode,0,r.stdout+r.stderr)
    def test_default_off_retains_and_sends_no_audio(self):self.case('off')
    def test_on_requires_real_local_touch_and_ready_proof(self):self.case('local')
    def test_complete_speech_is_staged_before_finite_send(self):self.case('utterance')
    def test_off_at_commit_invalidates_generation(self):self.case('during_send')
    def test_a_tap_at_a_stale_revocation_is_kept(self):self.case('stale_revoke')
    def test_reproof_revokes_even_if_ready_again_between_ticks(self):self.case('proof')
    def test_link_or_proof_loss_revokes(self):self.case('loss')
    def test_sleep_reclaims_audio_before_voice_task_rests(self):self.case('sleep')
    def test_hidden_screen_revokes(self):self.case('hidden')
    def test_gate_waits_for_motion_acknowledgment(self):self.case('motion')
    def test_read_gap_drops_incomplete_audio(self):self.case('gap')
    def test_maximum_capture_is_bounded(self):self.case('max')
    def test_allocation_failure_returns_off(self):self.case('memory')
    def test_call_mute_revokes_then_unmute_arms_a_new_generation(self):self.case('call_muted')
    def test_physical_ptt_preemption_revokes_call_capture_generation(self):self.case('call_preempt')
    def test_a_checked_press_revokes_before_its_hook_waits_for_ble(self):self.case('press_order')
    def test_a_press_while_the_lift_waits_for_its_lease_leaves_home_off(self):self.case('press_at_lift')
    def test_call_capture_is_independent_of_home_off_and_hidden_face(self):self.case('call_toggle')
    def test_a_card_over_mic_and_end_pauses_call_capture_until_it_goes(self):self.case('call_card')
    def test_a_card_that_comes_and_goes_between_checks_still_ends_the_take(self):self.case('call_card_blink')
    def test_under_a_card_call_capture_waits_for_a_call_picture_with_mic_and_end(self):self.case('call_card_video')
    def test_unproven_call_cannot_auto_capture(self):self.case('call_unproven')
    def test_a_call_cutting_a_home_take_short_gives_its_turn_back(self):self.case('call_cut')
    def test_call_end_during_send_cancels_before_output(self):self.case('call_send_end')
    def test_call_reply_timeout_rearms_without_a_home_tap(self):self.case('call_timeout')
    def test_a_reply_heard_in_time_plays_out_past_the_deadline(self):self.case('long_reply')
    def test_video_covering_home_revokes_without_a_ui_tick(self):self.case('video')
    def test_call_proof_loss_clears_audio_before_new_lease(self):self.case('call_reproof')
    def test_off_does_not_clear_another_mic_ring_or_playback_level(self):self.case('other_ring')

if __name__=='__main__':unittest.main()
