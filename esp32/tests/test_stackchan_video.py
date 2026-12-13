# Copyright (c) Meta Platforms, Inc. and affiliates.
# SPDX-License-Identifier: Apache-2.0
"""Actual Stack-Chan video bridge with a synthetic asynchronous panel; no device/media."""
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

FAKES = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef int esp_err_t;
typedef unsigned TickType_t;
typedef int BaseType_t;
typedef void *SemaphoreHandle_t;
typedef void *esp_lcd_panel_handle_t;
typedef struct esp_lcd_panel_io_t esp_lcd_panel_io_t;
struct esp_lcd_panel_io_t { esp_err_t (*rx_param)(esp_lcd_panel_io_t *io, int lcd_cmd, void *param, size_t param_size); };
typedef esp_lcd_panel_io_t *esp_lcd_panel_io_handle_t;
typedef struct { esp_lcd_panel_io_handle_t io; } *esp_lcd_touch_handle_t;
typedef void lv_display_t;
typedef void lv_indev_t;
typedef struct { int x1,y1,x2,y2; } lv_area_t;
typedef struct { int unused; } esp_lcd_panel_io_event_data_t;
typedef struct { bool (*on_color_trans_done)(esp_lcd_panel_io_handle_t,esp_lcd_panel_io_event_data_t *,void *); } esp_lcd_panel_io_callbacks_t;
typedef struct { int max_transfer_sz; } bsp_display_config_t;
typedef struct { int lvgl_port_cfg,buffer_size; bool double_buffer; } bsp_display_cfg_t;
typedef struct {void *io_handle,*panel_handle;int buffer_size,hres,vres;bool double_buffer;struct{bool buff_dma,buff_spiram,swap_bytes;}flags;}lvgl_port_display_cfg_t;
typedef struct {void *disp;esp_lcd_touch_handle_t handle;}lvgl_port_touch_cfg_t;
typedef struct { uint16_t x,y,strength; uint8_t track_id; } esp_lcd_touch_point_data_t;
typedef enum { LV_INDEV_STATE_RELEASED, LV_INDEV_STATE_PRESSED } lv_indev_state_t;
typedef struct { struct { int32_t x,y; } point; lv_indev_state_t state; } lv_indev_data_t;
typedef enum {MUSE_LVGL_HOLD_SCREEN=1,MUSE_LVGL_HOLD_VIDEO=2}muse_lvgl_holder_t;
typedef struct { uint32_t refresh, lost; } muse_stackchan_panel_mark_t;
typedef enum { LV_EVENT_RENDER_START = 40, LV_EVENT_RENDER_READY } lv_event_code_t;
typedef struct { lv_event_code_t code; } lv_event_t;
#define BSP_LCD_H_RES 320
#define BSP_LCD_V_RES 240
#define CONFIG_BSP_LCD_DRAW_BUF_HEIGHT 10
#define CONFIG_ESP_LCD_TOUCH_MAX_POINTS 1
#define MUSE_LVGL_PAUSE_MS 500
#define MALLOC_CAP_INTERNAL 1
#define MALLOC_CAP_DMA 2
#define MALLOC_CAP_8BIT 4
#define ESP_OK 0
#define ESP_ERR_INVALID_STATE -1
#define ESP_ERR_TIMEOUT -2
#define ESP_ERR_NOT_FINISHED 0x10C
#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(n) (n)
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(p) ((void)(p))
#define portEXIT_CRITICAL(p) ((void)(p))
#define portENTER_CRITICAL_ISR(p) ((void)(p))
#define portEXIT_CRITICAL_ISR(p) ((void)(p))
#define ESP_LOGE(tag,...) ((void)(tag), (void)snprintf(NULL,0,__VA_ARGS__))
#define ESP_LOGI(tag,...) ((void)(tag), (void)snprintf(NULL,0,__VA_ARGS__))
static unsigned ticks,done_count,draws,ready,resumes,stops,failed,restarts,invalidates,params,waits,peak;
static bool lock_ok=true,complete=true,draw_error,inline_done,param_error;
static unsigned fail_at;
static struct { const uint8_t *pixels;size_t bytes;uint8_t first;bool video; } pending[2];
static unsigned npending,video_calls,completed,filled_while_pending;
static size_t allocated,total_bytes;
static uint8_t columns[4],lines[4];
static bool(*done_cb)(esp_lcd_panel_io_handle_t,esp_lcd_panel_io_event_data_t *,void *);
/* Construction: each step fails on request, every live resource counted. */
enum { STEP_GATE=1,STEP_DONE,STEP_TOUCH_LOCK,STEP_PIXELS,STEP_PORT,STEP_LOCK,STEP_PANEL,STEP_ON,STEP_DISP,STEP_CB,STEP_EVENTS,STEP_TOUCH,STEP_INDEV,STEP_LAST };
static int fail_step,live,port_live,locked_depth,panel_live,disp_live,indev_live,touch_live,touch_io_live,sems_live;
static bool cb_set,deinit_requested;
static int sem_mem[3];
static unsigned sems_made;
static bool video_buffer(const void *p);
static SemaphoreHandle_t make_sem(int step){if(fail_step==step)return NULL;sems_live++;return &sem_mem[sems_made++%3];}
static SemaphoreHandle_t xSemaphoreCreateMutex(void){return make_sem(sems_made==0?STEP_GATE:STEP_TOUCH_LOCK);}
static SemaphoreHandle_t xSemaphoreCreateCounting(unsigned max,unsigned init){assert(max==3&&!init);return make_sem(STEP_DONE);}
static void vSemaphoreDelete(SemaphoreHandle_t s){assert(s&&sems_live>0);sems_live--;}
static void finish_dma(void){assert(npending);if(pending[0].video){for(size_t i=0;i<pending[0].bytes;i++)assert(pending[0].pixels[i]==pending[0].first);total_bytes+=pending[0].bytes;completed++;}npending--;memmove(pending,pending+1,npending*sizeof pending[0]);done_cb(NULL,NULL,NULL);}
static bool touch_busy;
static int xSemaphoreTake(SemaphoreHandle_t s,TickType_t wait){
 if(s==&sem_mem[0])return 1;
 if(s==&sem_mem[2]){if(touch_busy){ticks+=wait;return 0;}return 1;}
 waits++;
 if(done_count){done_count--;return 1;}
 if(complete&&npending){finish_dma();assert(done_count);done_count--;return 1;}
 ticks+=wait;return 0;
}
static int xSemaphoreGive(SemaphoreHandle_t s){(void)s;return 1;}
static unsigned isr_yields;
static bool wake_task;
#define portYIELD_FROM_ISR() (isr_yields++)
static int xSemaphoreGiveFromISR(SemaphoreHandle_t s,BaseType_t *wake){assert(s==&sem_mem[1]);if(done_count<3)done_count++;*wake=wake_task;return 1;}
static TickType_t xTaskGetTickCount(void){return ticks;}
static void *heap_caps_aligned_alloc(size_t align,size_t n,int caps){(void)caps;allocated=n;if(fail_step==STEP_PIXELS)return NULL;void*p=NULL;assert(posix_memalign(&p,align,n)==0);live++;return p;}
static void heap_caps_free(void *p){if(p){assert(live>0);live--;}free(p);}
static bool lvgl_port_lock(unsigned ms){(void)ms;if(fail_step==STEP_LOCK||!lock_ok)return false;locked_depth++;return true;}
static void lvgl_port_unlock(void){assert(locked_depth>0);locked_depth--;}
static int lvgl_port_stop(void){stops++;return 0;}
static int lvgl_port_resume(void){resumes++;return 0;}
static int lvgl_port_init(const void *p){(void)p;if(fail_step==STEP_PORT)return -1;port_live++;return 0;}
static int lvgl_port_deinit(void){assert(port_live&&!locked_depth);port_live--;deinit_requested=true;return 0;}
static void lv_display_flush_ready(void*p){(void)p;ready++;}
static void lv_draw_sw_rgb565_swap(void*p,size_t n){uint8_t*b=p;for(size_t i=0;i<n;i++){uint8_t t=b[2*i];b[2*i]=b[2*i+1];b[2*i+1]=t;}}
static size_t lv_area_get_size(const lv_area_t*a){return(size_t)(a->x2-a->x1+1)*(a->y2-a->y1+1);}
static const char *esp_err_to_name(int e){(void)e;return"fake";}
static void muse_restart_failure_soon(void){restarts++;}
static void muse_video_draw_failed(void){failed++;}
static bool muse_mic_ring_on(void){return false;}
static void muse_mic_ring_apply_as(bool on,uint8_t*p,int stride,int x,int y,int w,int rows){(void)on;(void)p;(void)stride;(void)x;(void)y;(void)w;(void)rows;}
static void muse_turn_dot_apply(uint8_t*p,int stride,int x,int y,int w,int rows){(void)p;(void)stride;(void)x;(void)y;(void)w;(void)rows;}
static void *lv_screen_active(void){return(void*)3;}
static void lv_obj_invalidate(void*p){(void)p;invalidates++;}
static int esp_lcd_panel_io_tx_param(void*io,int cmd,const void*data,size_t n){assert(io&&!npending&&n==4);params++;assert(cmd==0x2a||cmd==0x2b);memcpy(cmd==0x2a?columns:lines,data,4);return param_error?-1:0;}
/* IDF v6.0.3: a refused color transfer (an error return) never gets its done callback. */
static int esp_lcd_panel_io_tx_color(void*io,int cmd,const void*px,size_t n){
 assert(io&&n>0&&n<=5120&&npending<2);bool video=video_buffer(px);
 if(cmd==0x2c){assert(!npending);if(video)video_calls=0;}else assert(cmd==-1&&video&&video_calls);if(video)video_calls++;
 if(draw_error||(video&&fail_at&&video_calls==fail_at))return-1;
 for(unsigned i=0;i<npending;i++)assert(pending[i].pixels!=px);
 draws++;pending[npending++]=(typeof(pending[0])){px,n,*(const uint8_t*)px,video};if(npending>peak)peak=npending;
 if(inline_done){finish_dma();}
 return 0;
}
static int bsp_display_new(const bsp_display_config_t*c,void**panel,esp_lcd_panel_io_handle_t*io){assert(c->max_transfer_sz==6400&&locked_depth);*panel=(void*)0xbad;*io=(void*)0xbad;if(fail_step==STEP_PANEL)return -1;panel_live++;*panel=(void*)1;*io=(void*)2;return 0;}
static void bsp_display_delete(void){assert(panel_live&&!cb_set&&!disp_live);panel_live--;}
static int esp_lcd_panel_disp_on_off(void*p,bool on){assert(p==(void*)1&&on);return fail_step==STEP_ON?-1:0;}
static void *lvgl_port_add_disp(const lvgl_port_display_cfg_t*c){assert(!c->flags.swap_bytes&&c->hres==320&&c->vres==240&&locked_depth);if(fail_step==STEP_DISP)return NULL;disp_live++;return(void*)3;}
/* LVGL's display events: RENDER_START/READY around each refresh's rendering; they go with the display. */
static void(*render_cb[2])(lv_event_t*);
static int events_live;
static lv_event_t *lv_display_add_event_cb(void*d,void(*cb)(lv_event_t*),lv_event_code_t code,void*ud){(void)ud;assert(d==(void*)3&&disp_live&&locked_depth);if(fail_step==STEP_EVENTS)return NULL;render_cb[code==LV_EVENT_RENDER_READY]=cb;events_live++;static lv_event_t dsc;return &dsc;}
static lv_event_code_t lv_event_get_code(lv_event_t*e){return e->code;}
static void render(bool on){lv_event_t e={on?LV_EVENT_RENDER_START:LV_EVENT_RENDER_READY};render_cb[!on](&e);}
static bool flush_last=true;   /* lv_display_flush_is_last: this flush ends its refresh */
static bool lv_display_flush_is_last(void*d){assert(d==(void*)3);return flush_last;}
static int lvgl_port_remove_disp(void*d){assert(d==(void*)3&&disp_live&&locked_depth);disp_live--;events_live=0;return 0;}
static int esp_lcd_panel_io_register_event_callbacks(void*p,const esp_lcd_panel_io_callbacks_t*c,void*ctx){assert(p==(void*)2);(void)ctx;if(c->on_color_trans_done&&fail_step==STEP_CB)return -1;done_cb=c->on_color_trans_done;cb_set=done_cb!=NULL;return 0;}
static void lv_display_set_flush_cb(void*d,void(*cb)(void*,const lv_area_t*,uint8_t*)){(void)d;(void)cb;}
static struct { esp_lcd_panel_io_handle_t io; } touch_mem;
/* The FT5x06 1.1.1 through esp_lcd_touch 1.2.1, on its own I2C panel IO: a read takes the point count (0x02, one
 * byte) through the IO's rx_param and keeps no points for 0 or over 5, else that many, clamped to the build's maximum;
 * a get hands over and clears what it read. touch_points: the fingers the controller reports at the next read;
 * touch_junk: a corrupt count it sends instead. */
static int touch_read_err,touch_get_err,touch_points,status_true,status_false,touch_reads;
static uint8_t touch_junk,touch_kept;
static uint16_t touch_x=11,touch_y=22;
static int touch_bus_rx(esp_lcd_panel_io_t*io,int cmd,void*param,size_t n){(void)io;assert(cmd==0x02&&n==1);if(touch_read_err)return touch_read_err;*(uint8_t*)param=touch_junk?touch_junk:(uint8_t)touch_points;return 0;}
static esp_lcd_panel_io_t touch_io_mem={touch_bus_rx};
static int esp_lcd_touch_read_data(esp_lcd_touch_handle_t tp){assert(tp==(void*)&touch_mem);touch_reads++;uint8_t c=0;int err=tp->io->rx_param(tp->io,0x02,&c,1);touch_points=0;touch_junk=0;if(!err&&c&&c<=5)touch_kept=c<CONFIG_ESP_LCD_TOUCH_MAX_POINTS?c:CONFIG_ESP_LCD_TOUCH_MAX_POINTS;return err;}
static int esp_lcd_touch_get_data(esp_lcd_touch_handle_t tp,esp_lcd_touch_point_data_t*d,uint8_t*n,uint8_t max){assert(tp==(void*)&touch_mem&&max==1);if(touch_get_err)return touch_get_err;*n=touch_kept<max?touch_kept:max;if(*n){d[0].x=touch_x;d[0].y=touch_y;}touch_kept=0;return 0;}
static int bsp_touch_new(const void*c,esp_lcd_touch_handle_t*tp){(void)c;if(fail_step==STEP_TOUCH)return -1;touch_live++;touch_io_live++;touch_mem.io=&touch_io_mem;*tp=(void*)&touch_mem;return 0;}
static int esp_lcd_touch_del(esp_lcd_touch_handle_t tp){assert(tp==(void*)&touch_mem&&touch_live);touch_live--;return 0;}
static int esp_lcd_panel_io_del(void*io){assert(io==&touch_io_mem&&touch_io_live);touch_io_live--;return 0;}
static void(*indev_cb)(lv_indev_t*,lv_indev_data_t*);
static void *lvgl_port_add_touch(const lvgl_port_touch_cfg_t*c){assert(c->handle&&locked_depth);if(fail_step==STEP_INDEV)return NULL;indev_live++;return(void*)5;}
static int lvgl_port_remove_touch(void*t){assert(t==(void*)5&&indev_live&&locked_depth);indev_live--;return 0;}
static void lv_indev_set_read_cb(void*t,void(*cb)(lv_indev_t*,lv_indev_data_t*)){assert(t==(void*)5&&locked_depth);indev_cb=cb;}
static void muse_touch_read_status(bool ok){if(ok)status_true++;else status_false++;}
static bool draw_current=true;   /* muse_video_draw_current: the picture's call and stream still on */
static bool muse_video_draw_current(void){return draw_current;}
/* A dropped flush's word to the prompts (muse_board_win.h). */
#include <stdatomic.h>
static int display_faults;
static void muse_display_fault(void){display_faults++;}
/* The prompts' showings dropped as LVGL's frames stop reaching the panel (muse_ui.c's state: the LVGL lock held). */
static int prompts_covered;
static void muse_ui_prompts_covered(void){assert(locked_depth>0);prompts_covered++;}
/* The word to the call that LVGL has the panel again (muse_call.c), defined with the cases. */
static void muse_call_panel_back(void);
'''
CASES = r'''
/* Each word: under LVGL's lock with the bridge open again, and before LVGL resumes (resumes then). */
static unsigned panel_backs,resumes_at_back;
static void muse_call_panel_back(void){assert(locked_depth>0&&!s_paused&&!s_stopped);panel_backs++;resumes_at_back=resumes;}
static bool video_buffer(const void *p){return s_pixels&&(const uint8_t*)p>=s_pixels&&(const uint8_t*)p<s_pixels+10240;}
static unsigned fills;
static void fill_rows(uint8_t*p,int stride,int row,int rows,void*ctx){(void)ctx;fills++;assert(((uintptr_t)p&15)==0);for(unsigned i=0;i<npending;i++)assert(pending[i].pixels!=p);if(npending)filled_while_pending++;memset(p,row+1,(size_t)stride*rows);}
static void assert_nothing_left(void){
 assert(!live&&!sems_live&&!port_live&&!locked_depth&&!panel_live&&!disp_live&&!indev_live&&!touch_live&&!touch_io_live&&!cb_set&&!events_live);
 assert(!s_ready&&s_retired&&!s_gate&&!s_done&&!s_touch_lock&&!s_pixels&&!s_panel&&!s_io&&!s_display&&!s_tp);
}
int main(int argc,char**argv){assert(argc==2);bsp_display_cfg_t c={.buffer_size=3200,.double_buffer=true};lv_indev_t*t=(void*)9;
 if(!strncmp(argv[1],"unwind:",7)){fail_step=atoi(argv[1]+7);assert(fail_step>0&&fail_step<STEP_LAST);
  assert(!muse_stackchan_video_display(&c,&t)&&!t);assert_nothing_left();assert(deinit_requested==(fail_step>STEP_PORT));
  assert(!muse_lvgl_hold(MUSE_LVGL_HOLD_SCREEN,true)&&muse_lvgl_hold_stopped());   /* nothing left that renders */
#if CONFIG_MUSE_VIDEO
  muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);assert(!draws&&!fills&&failed==1);
#endif
  return 0;}
 /* Without video no DMA pieces are taken: the bridge is the checked touch and panel alone. */
 assert(muse_stackchan_video_display(&c,&t)&&t==(void*)5&&allocated==(BRIDGE_VIDEO?10240u:0u)&&indev_cb&&!s_retired&&!locked_depth);
 assert(live==(BRIDGE_VIDEO?1:0)&&sems_live==3&&port_live==1&&panel_live==1&&disp_live==1&&indev_live==1&&touch_live==1&&cb_set&&events_live==2&&!muse_lvgl_hold_stopped());
 if(0){}
#if CONFIG_MUSE_VIDEO
 else if(!strcmp(argv[1],"frame")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);assert(s_stopped);muse_stackchan_video_frame(0,0,320,18,8,fill_rows,NULL);assert(draws==3&&!npending&&!failed&&completed==3&&total_bytes==320*18*2&&peak==2&&filled_while_pending==2&&params==2);assert(!memcmp(columns,(uint8_t[]){0,0,1,63},4)&&!memcmp(lines,(uint8_t[]){0,0,0,17},4));muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);assert(resumes==1&&!s_paused&&invalidates==1);}
 else if(!strcmp(argv[1],"frames_and_resume")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);done_count=3;muse_stackchan_video_frame(0,0,320,24,8,fill_rows,NULL);assert(completed==3&&!npending&&params==2);muse_stackchan_video_frame(16,18,32,44,8,fill_rows,NULL);assert(completed==7&&!npending&&params==4&&peak==2&&s_video_sent==s_video_done);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);assert(resumes==1);uint8_t b[16]={1,2};lv_area_t a={0,0,3,1};flush((void*)3,&a,b);assert(npending==1&&s_wire==WIRE_LVGL&&!ready);finish_dma();assert(ready==1&&!npending&&s_wire==WIRE_IDLE);}
#endif
 else if(!strcmp(argv[1],"flush")){uint8_t b[16]={1,2};lv_area_t a={0,0,3,1};flush((void*)3,&a,b);assert(npending==1&&pending[0].pixels==b&&!pending[0].video&&!ready&&b[0]==2&&b[1]==1&&params==2);assert(!memcmp(columns,(uint8_t[]){0,0,0,3},4)&&!memcmp(lines,(uint8_t[]){0,0,0,1},4)&&pending[0].bytes==16);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);assert(!npending&&ready==1&&s_stopped&&prompts_covered==1);flush((void*)3,&a,b);assert(ready==2&&draws==1);}
 else if(!strcmp(argv[1],"flush_color_refused")){uint8_t b[16]={0};lv_area_t a={0,0,3,1};draw_error=true;flush((void*)3,&a,b);
  /* No callback will come: the buffer stays LVGL's, the wire reserved, a safe restart asked. */
  assert(!ready&&!npending&&!draws&&s_wire==WIRE_LVGL&&s_broken&&restarts==1);draw_error=false;flush((void*)3,&a,b);assert(!ready&&!draws);
  muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);assert(!muse_lvgl_hold_stopped()&&!ready);
#if CONFIG_MUSE_VIDEO
  muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);assert(!draws&&failed==1);
#endif
  }
 else if(!strcmp(argv[1],"flush_window_refused")){uint8_t b[16]={0};lv_area_t a={0,0,3,1};param_error=true;flush((void*)3,&a,b);
  /* Nothing queued (tx_param is polled after draining): LVGL's buffer goes straight back. */
  assert(ready==1&&!npending&&!draws&&s_wire==WIRE_IDLE&&!s_broken&&!restarts);}
#if CONFIG_MUSE_VIDEO
 else if(!strcmp(argv[1],"holders")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);assert(muse_stackchan_panel_epoch()==1);muse_lvgl_hold(MUSE_LVGL_HOLD_SCREEN,true);muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);assert(!draws&&failed==1);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);assert(!resumes&&s_stopped&&muse_stackchan_panel_epoch()==1&&!panel_backs);muse_lvgl_hold(MUSE_LVGL_HOLD_SCREEN,false);assert(resumes==1);
  assert(panel_backs==1&&!resumes_at_back);   /* the call hears of it once, before LVGL draws again */
  assert(prompts_covered==1);   /* once, as LVGL's frames stopped reaching the panel; nothing at the resume */
  assert(muse_stackchan_panel_epoch()==2);   /* moved as the panel left LVGL and as it came back: a press kept is spent */
  muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);assert(prompts_covered==2);}
 else if(!strcmp(argv[1],"pause_refused")){lock_ok=false;muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);assert(!s_stopped&&!prompts_covered&&!muse_stackchan_panel_epoch());muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);assert(!draws&&failed==1);}
 else if(!strcmp(argv[1],"draw_error")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);draw_error=true;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);assert(!draws&&!npending&&failed==1&&s_broken&&restarts==1);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);assert(!resumes);}
 else if(!strcmp(argv[1],"param_error")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);param_error=true;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);assert(!draws&&!npending&&failed==1&&!s_broken);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);assert(resumes==1);}
 else if(!strcmp(argv[1],"timeout")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);complete=false;muse_stackchan_video_frame(0,0,320,24,8,fill_rows,NULL);assert(draws==2&&npending==2&&pending[0].pixels==s_pixels&&pending[1].pixels==s_pixels+5120&&s_broken&&restarts==1&&failed==1);assert(fills==2&&s_video_sent-s_video_done==2);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);assert(!resumes);muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);assert(draws==2&&npending==2);finish_dma();assert(npending==1&&s_wire==WIRE_VIDEO);finish_dma();assert(!npending&&s_wire==WIRE_IDLE);done_cb(NULL,NULL,NULL);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);assert(draws==2&&!resumes&&s_broken&&!ready);}
 else if(!strcmp(argv[1],"partial_error")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);fail_at=2;muse_stackchan_video_frame(0,0,320,24,8,fill_rows,NULL);assert(draws==1&&npending==1&&s_broken&&s_video_sent==2&&s_video_done==0&&failed==1);finish_dma();assert(s_video_done==1&&s_wire==WIRE_VIDEO);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);assert(!resumes);}
#endif
 else if(!strcmp(argv[1],"broken_lvgl")){uint8_t b[16]={0};lv_area_t a={0,0,3,1};flush((void*)3,&a,b);complete=false;muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);assert(s_broken&&npending==1&&pending[0].pixels==b&&!ready&&s_wire==WIRE_LVGL);flush((void*)3,&a,b);assert(!ready&&npending==1&&draws==1);finish_dma();assert(ready==1&&!npending);}
#if CONFIG_MUSE_VIDEO
 else if(!strcmp(argv[1],"not_ready")){s_ready=false;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);s_ready=true;uint8_t*px=s_pixels;s_pixels=NULL;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);s_pixels=px;void*panel=s_panel;s_panel=NULL;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);s_panel=panel;void*done=s_done;s_done=NULL;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);s_done=done;void*display=s_display;s_display=NULL;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);s_display=display;void*gate=s_gate;s_gate=NULL;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);s_gate=gate;void*io=s_io;s_io=NULL;muse_stackchan_video_frame(0,0,2,2,8,fill_rows,NULL);s_io=io;assert(failed==7&&!draws&&!fills&&!npending);}
 else if(!strcmp(argv[1],"stale")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);draw_current=false;muse_stackchan_video_frame(0,0,320,24,8,fill_rows,NULL);
  /* Its call or stream changed after it was chosen: not a pixel, no failure, the gate given back. */
  assert(!draws&&!fills&&!failed&&!npending&&s_wire==WIRE_IDLE);draw_current=true;muse_stackchan_video_frame(0,0,320,24,8,fill_rows,NULL);assert(draws==3&&!failed);}
 else if(!strcmp(argv[1],"bounds")){muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);muse_stackchan_video_frame(-1,0,2,2,8,fill_rows,NULL);assert(!draws&&failed==1);}
#endif
 else if(!strcmp(argv[1],"panel")){uint8_t b[16]={0};lv_area_t a={0,0,3,1};
  /* A control drawn in a refresh is shown only once that refresh's last LVGL transfer has finished. */
  render(true);muse_stackchan_panel_mark_t m=muse_stackchan_panel_mark();assert(m.refresh);
  flush_last=false;flush((void*)3,&a,b);assert(muse_stackchan_panel_seen(m)==0);finish_dma();assert(muse_stackchan_panel_seen(m)==0);
  flush_last=true;flush((void*)3,&a,b);render(false);assert(muse_stackchan_panel_seen(m)==0&&npending==1);
  finish_dma();assert(muse_stackchan_panel_seen(m)==1&&ready==2);
  /* Inline completion, as IDF may call back before tx_color returns. */
  inline_done=true;render(true);muse_stackchan_panel_mark_t m2=muse_stackchan_panel_mark();flush((void*)3,&a,b);render(false);inline_done=false;
  assert(m2.refresh==m.refresh+1&&muse_stackchan_panel_seen(m2)==1);
  /* A draw event outside rendering (a snapshot) puts nothing on screen. */
  muse_stackchan_panel_mark_t none=muse_stackchan_panel_mark();assert(!none.refresh&&muse_stackchan_panel_seen(none)==-1);
  /* Window refused: LVGL's buffer goes back with nothing drawn; the control must be drawn again. */
  render(true);muse_stackchan_panel_mark_t m3=muse_stackchan_panel_mark();param_error=true;flush((void*)3,&a,b);param_error=false;render(false);
  assert(ready==4&&muse_stackchan_panel_seen(m3)==-1&&muse_stackchan_panel_seen(m)==-1&&display_faults==1);   /* a prompt in it re-asks */
  /* A flush of the same refresh dropped before the control was even drawn spoils it too. */
  render(true);flush_last=false;param_error=true;flush((void*)3,&a,b);param_error=false;
  muse_stackchan_panel_mark_t m7=muse_stackchan_panel_mark();flush_last=true;flush((void*)3,&a,b);render(false);finish_dma();
  assert(muse_stackchan_panel_seen(m7)==-1);
  /* Its redraw in the next refresh counts again. */
  render(true);muse_stackchan_panel_mark_t m4=muse_stackchan_panel_mark();flush((void*)3,&a,b);render(false);finish_dma();assert(muse_stackchan_panel_seen(m4)==1);
  /* A flush dropped while video holds the panel: the control drawn into it is not on screen. */
  render(true);muse_stackchan_panel_mark_t m5=muse_stackchan_panel_mark();muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);flush((void*)3,&a,b);render(false);
  assert(muse_stackchan_panel_seen(m5)==-1);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,false);
  /* A colour transfer refused: never shown, whatever completes later. */
  render(true);muse_stackchan_panel_mark_t m6=muse_stackchan_panel_mark();draw_error=true;flush((void*)3,&a,b);draw_error=false;render(false);
  assert(muse_stackchan_panel_seen(m6)==-1&&s_broken);
  assert(display_faults==4);}   /* every dropped flush above: the window twice, the video hold, the colour transfer */
 else if(!strcmp(argv[1],"panel_pending")){uint8_t b[16]={0};lv_area_t a={0,0,3,1};
  /* Never acknowledged: never shown. */
  render(true);muse_stackchan_panel_mark_t m=muse_stackchan_panel_mark();flush((void*)3,&a,b);render(false);complete=false;
  assert(muse_stackchan_panel_seen(m)==0);muse_lvgl_hold(MUSE_LVGL_HOLD_VIDEO,true);assert(s_broken&&muse_stackchan_panel_seen(m)==0);}
 else if(!strcmp(argv[1],"touch")){lv_indev_data_t d={{0,0},LV_INDEV_STATE_PRESSED};
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_PRESSED&&d.point.x==11&&d.point.y==22&&status_true==1&&!status_false);
  indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_true==2);   /* a checked lift */
  touch_points=1;touch_read_err=-1;d.state=LV_INDEV_STATE_PRESSED;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==1);touch_read_err=0;
  touch_get_err=-1;d.state=LV_INDEV_STATE_PRESSED;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==2);touch_get_err=0;
  int reads=touch_reads;touch_busy=true;d.state=LV_INDEV_STATE_PRESSED;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==3&&touch_reads==reads);touch_busy=false;
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_PRESSED&&status_true==3);
  assert(status_true+status_false==6);   /* one status per controller read, never inferred */
  /* A press a failed read cuts short is lost: the finger still down when reads work again is that press, so each
   * of those reads is a failed one too (no touch, no lift), until a read that works shows no finger. */
  indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_true==4);   /* lifted */
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_PRESSED&&status_true==5);
  touch_read_err=-1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==4);touch_read_err=0;
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==5&&status_true==5);
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==6);
  indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_true==6);   /* a checked lift ends it */
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_PRESSED&&status_true==7);   /* a new press */
  /* A read that can't take the lock mid-press cuts it short too. */
  touch_busy=true;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==7);touch_busy=false;
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==8);
  indev_cb(NULL,&d);touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_PRESSED&&status_true==9);
  /* A failed read with no finger down loses nothing: the next touch is a new press. */
  indev_cb(NULL,&d);touch_read_err=-1;indev_cb(NULL,&d);touch_read_err=0;
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_PRESSED&&status_true==11&&status_false==9);}
 else if(!strcmp(argv[1],"touch_corrupt")){lv_indev_data_t d={{0,0},LV_INDEV_STATE_RELEASED};
  /* A point count the FT6336U can't send is a failed read, judged by its frame (muse_lcd_touch_fetch): 3 to 5, which
   * the driver takes as fingers, is no touch; over 5, which it takes as no points, is no lift. */
  touch_junk=3;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==1&&!status_true);
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_PRESSED&&status_true==1);   /* a new press */
  touch_junk=0xFF;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==2);   /* cut short, no lift */
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_false==3&&status_true==1);   /* its finger */
  indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_RELEASED&&status_true==2);   /* a lift that worked ends it */
  touch_points=1;indev_cb(NULL,&d);assert(d.state==LV_INDEV_STATE_PRESSED&&status_true==3);}
 else { return 2; }
 return 0;
}
'''

class VideoBridge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix="stackchan-video-")
        cls.addClassCleanup(cls.tmp.cleanup)
        d = Path(cls.tmp.name)
        source = (MUSE / "muse_stackchan_video.c").read_text()
        source = "\n".join(line for line in source.splitlines() if not line.startswith("#include"))
        (d / "h.c").write_text(FAKES + touch_report() + source + CASES)
        cls.exe = {}
        # With video, and a BLE audio build without it (sdkconfig.h leaves the option undefined); both with listening,
        # whose call capture hears of each handback.
        for video, defines in ((True, ["-DCONFIG_MUSE_VIDEO=1", "-DCONFIG_MUSE_HANDSFREE_VAD=1"]),
                               (False, ["-DCONFIG_MUSE_HANDSFREE_VAD=1"])):
            exe = d / ("video" if video else "no_video")
            result = subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=gnu11", "-Wall", "-Wextra",
                                     "-Werror", "-Wno-unused-function", *defines,
                                     *sanitizer_flags("-fno-sanitize-recover=undefined"), str(d / "h.c"), "-o",
                                     str(exe)], capture_output=True, text=True)
            if result.returncode:
                raise AssertionError(result.stdout + result.stderr)
            cls.exe[video] = exe

    def run_cases(self, video, cases):
        for case in cases:
            with self.subTest(video=video, case=case):
                result = subprocess.run([str(self.exe[video]), case], capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_bridge_cases(self):
        cases = ["frame", "frames_and_resume", "flush", "flush_color_refused",
                 "flush_window_refused", "holders", "pause_refused", "draw_error", "param_error", "partial_error",
                 "timeout", "bounds", "stale", "broken_lvgl", "not_ready", "touch", "touch_corrupt", "panel",
                 "panel_pending"]
        cases += [f"unwind:{step}" for step in range(1, 14)]   # every construction step failing in turn
        self.run_cases(True, cases)

    def test_bridge_without_video(self):
        cases = ["flush", "flush_color_refused", "flush_window_refused", "broken_lvgl", "touch", "touch_corrupt",
                 "panel", "panel_pending"]
        cases += [f"unwind:{step}" for step in range(1, 14) if step != 4]   # 4: the DMA pieces, not taken here
        self.run_cases(False, cases)

def touch_report():
    """muse_lcd_touch_report.h past its includes: the frame judge the bridge's touch read goes through."""
    text = (MUSE / "boards/muse_lcd_touch_report.h").read_text()
    return text[text.index("typedef enum {"):]


def c_function(text, name):
    match = re.search(r"^(?:static )?[\w *]+\b" + name + r"\([^;{]*\)\s*\{", text, re.M)
    if not match:
        raise AssertionError(name)
    pos, depth = match.end(), 1
    while depth:
        depth += (text[pos] == "{") - (text[pos] == "}")
        pos += 1
    return text[match.start():pos]


VISIBLE_HEADER = r"""
#include <assert.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#define VIDEO_PUBLISH_GUARD 1
#define ESP_LOGI(tag, ...) ((void)(tag))
#define ESP_LOGW(tag, ...) ((void)(tag))
#define MALLOC_CAP_INTERNAL 1
#define MG_LCT_T9_SHOWN 9
/* The show task's mark once a picture is published, before its word to the call (commit_call_picture): a hook. */
static void (*on_commit)(void);
static void commit_hook(void) { if (on_commit) { void (*f)(void) = on_commit; on_commit = NULL; f(); } }
#define LCT_MARK(n) (t9++, commit_hook())
static const char *TAG = "video";
typedef void *TaskHandle_t;
typedef enum { MUSE_VIDEO_CALL_NONE, MUSE_VIDEO_CALL_CALLING, MUSE_VIDEO_CALL_LIVE } muse_video_call_t;
enum { MUSE_VIDEO_CONTENT_VIDEO, MUSE_VIDEO_CONTENT_UI };
typedef struct { int codec, bands; volatile uint32_t head, tail; } ring_t;
typedef ring_t muse_vstream_t;   /* muse_vstream.h's ring, as far as these read it */
#define MUSE_VIDEO_FRAME_HEADER_LEN 8
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
/* A one-shot hook at the next critical section's end: another task's step right after it. */
static void (*on_mux_exit)(void);
static void mux_exit(void) { if (on_mux_exit) { void (*f)(void) = on_mux_exit; on_mux_exit = NULL; f(); } }
#define portEXIT_CRITICAL(m) ((void)(m), mux_exit())
typedef struct { const char *name; ring_t *ring; void (*stop)(void); void (*request)(bool want); } muse_video_transport_t;
typedef struct { int codec, width, height, tiles, content, playout_ms; } muse_video_params_t;
static bool s_open, s_view, s_streaming, s_redraw, s_paused, s_hold, s_cover, s_call, s_call_cover, s_call_stalled;
static bool s_ui, s_ui_up = true, s_ext_reset, s_wake_req, s_shown32_ok;
static const char *s_call_fail;
static int s_refusals, s_last_k = -1, s_dropped, s_shown, t9, depth, stops, notified, holds;
static uint32_t s_gen, s_shown32;
static uint16_t s_last_number;
static int64_t s_last_shown_t, s_call_shown_t, s_call_stop_t;
static const muse_video_transport_t *s_tp;
static const muse_video_transport_t *s_transports[1];
static int s_ntransports;
static muse_video_params_t s_params;
static TaskHandle_t s_band_task, s_dec_task = (TaskHandle_t)1;
static struct { int w, h, reach; int64_t t0; uint32_t start_free, start_largest, low, lowest_ever0; } s_vl;
typedef struct { uint32_t stream_gen, call_life, number32; uint16_t number; bool failed; const void *pic; } picture_t;
static picture_t done_sl;
static void (*on_lock)(void);   /* what another task does while the show task waits for the lock */
static void (*on_draw)(void);   /* ... and while it draws */
static void (*on_stop)(void);   /* ... and inside a transport's stop */
static uint32_t ovl_now;        /* the overlay rectangles' gen now */
typedef struct { int16_t x, y, w, h; } muse_board_win_t;
static int s_win_x1, s_win_y1, s_win_x2 = 320, s_win_y2 = 240;   /* where the show task draws the picture */
#define VD_ORECT_MAX 10
static int vd_overlays(muse_board_win_t *r, uint8_t *kind, uint32_t *sgen, uint32_t *ogen)
{ (void)r; (void)kind; *sgen = 0; *ogen = ovl_now; return 0; }
bool muse_video_call_visible(void);
bool muse_video_call_shown_overlay(uint32_t *gen, muse_board_win_t *win);
void muse_video_close(void);
static int64_t esp_timer_get_time(void) { return 42; }
/* The video view's LVGL objects (muse_video_tick): hidden or not, and their text. muse_ui.c's tick returns before
 * muse_call_tick (the call's own screen: End, Mic) whenever muse_video_tick says the view is up. */
#include <stdio.h>
typedef struct { bool hidden; char text[48]; } lv_obj_t;
#define LV_OBJ_FLAG_HIDDEN 1
static lv_obj_t root_obj = { .hidden = true }, title_obj, caption_obj, screen_obj;
static lv_obj_t *s_root, *s_title = &title_obj, *s_caption = &caption_obj;
static int64_t s_awake_tick;
static void build(void) { s_root = &root_obj; }
static bool lv_obj_has_flag(const lv_obj_t *o, int f) { (void)f; return o->hidden; }
static void lv_obj_set_flag(lv_obj_t *o, int f, bool on) { (void)f; o->hidden = on; }
static void lv_obj_move_foreground(lv_obj_t *o) { (void)o; }
static const char *lv_label_get_text(const lv_obj_t *o) { return o->text; }
static void lv_label_set_text(lv_obj_t *o, const char *t) { snprintf(o->text, sizeof(o->text), "%s", t); }
static void lv_obj_invalidate(lv_obj_t *o) { (void)o; }
static lv_obj_t *lv_screen_active(void) { return &screen_obj; }
static bool muse_video_has_client(void) { return true; }
bool muse_video_tick(void);
static bool ui_reaches_call_controls(void) { return !muse_video_tick() && root_obj.hidden; }
static uint32_t heap_caps_get_free_size(int caps) { (void)caps; return 1; }
static uint32_t heap_caps_get_largest_free_block(int caps) { (void)caps; return 1; }
static uint32_t heap_caps_get_minimum_free_size(int caps) { (void)caps; return 1; }
static bool muse_state_asleep(void) { return false; }
static bool muse_video_supported(void) { return true; }
static bool start_tasks_locked(void) { return true; }
static bool start_band_task(void) { return true; }
static void xTaskNotifyGive(TaskHandle_t t) { (void)t; notified++; }
/* Giving the panel back to LVGL: the call's picture already stopped counting. */
static bool acked = true;       /* the bridge acknowledges a render pause */
static void muse_lvgl_hold(int who, bool on)
{ (void)who; if (!on) assert(!muse_video_call_visible() && !muse_video_call_shown_overlay(NULL, NULL)); holds += on ? 1 : -1; }
static bool muse_lvgl_hold_stopped(void) { return holds > 0 && acked; }
#define MUSE_LVGL_HOLD_VIDEO 2
static void task_lock(void) { assert(!depth); depth++; if (on_lock) { void (*f)(void) = on_lock; on_lock = NULL; f(); } }
static void task_unlock(void) { assert(depth == 1); depth--; }
static void notify_video(void) { notified++; }
static void transport_stop(void) { stops++; if (on_stop) { void (*f)(void) = on_stop; on_stop = NULL; f(); } }
static ring_t ring;
static const muse_video_transport_t tp = { "ble", &ring, transport_stop, NULL };
static const muse_video_params_t vp = { 1, 160, 120, 1, MUSE_VIDEO_CONTENT_VIDEO, 0 };
/* ring_check's side: the decoder's two picture slots (both free: the decoder idle), the mic ring, the board's draw. */
#define PIECE_ROWS 8
#define pdTRUE 1
typedef int SemaphoreHandle_t;
typedef struct { bool pic, done, failed; uint16_t number; uint32_t stream_gen, call_life; } slot_t;
typedef struct { slot_t *s; int out_w, out_h, x, y; } fill_arg_t;
static int slots_free = 2, draws;
static int xSemaphoreTake(SemaphoreHandle_t s, int wait) { (void)s; (void)wait; if (!slots_free) return 0; slots_free--; return pdTRUE; }
static void xSemaphoreGive(SemaphoreHandle_t s) { (void)s; slots_free++; }
static int uxSemaphoreGetCount(SemaphoreHandle_t s) { (void)s; return slots_free; }
static SemaphoreHandle_t s_slots;
static slot_t s_slot[2];
static fill_arg_t s_last_arg;
static uint32_t s_dec_index, s_shown_dec_index, s_ring_gen_shown, ring_gen = 1;
static uint32_t muse_mic_ring_generation(void) { return ring_gen; }
static bool muse_mic_ring_on(void) { return true; }
bool muse_video_draw_current(void);
static void (*on_board)(void);   /* what lands while the board waits for the panel, before its check */
static void fill_piece(uint8_t *p, int stride, int row, int rows, void *arg) { (void)p; (void)stride; (void)row; (void)rows; (void)arg; }
static void draw_frame(int x1, int y1, int x2, int y2, int rows, void (*fill)(uint8_t *, int, int, int, void *), void *arg)
{
    (void)x1; (void)y1; (void)x2; (void)y2; (void)rows; (void)fill; (void)arg;
    if (on_board) { void (*f)(void) = on_board; on_board = NULL; f(); }
    if (!muse_video_draw_current()) return;   /* the board draws nothing for another call or stream */
    draws++;
    if (on_draw) { void (*f)(void) = on_draw; on_draw = NULL; f(); }
}
static const struct { void (*draw_frame)(int, int, int, int, int, void (*)(uint8_t *, int, int, int, void *), void *); }
    board = { draw_frame }, *muse_board = &board;
"""

VISIBLE_CASES = r"""
static int retired;
/* The decode task: a frame of the stream that's on, its bytes starting at ring position first. */
static picture_t admit(uint32_t first) {
    picture_t p = { .stream_gen = s_gen, .pic = &p };
    p.call_life = frame_life(s_gen, first);
    return p;
}
static picture_t admitted_now(uint32_t gen) {   /* bytes that arrived after every boundary so far */
    picture_t p = { .stream_gen = gen, .pic = &p, .call_life = call_life() };
    return p;
}
static void claim_pic(picture_t pic, bool decode_failed) {   /* the show task: bind, draw, publish */
    picture_t *sl = &pic;
    for (int once = 0; once < 1; once++) {
@BIND@
        if (!drawable) { retired++; continue; }   /* given back undrawn */
        uint32_t ogen = ovl_now, ogen2;
        /* The board's draw: what lands before its check, then nothing for another call or stream (draw_frame). */
        if (on_board) { void (*f)(void) = on_board; on_board = NULL; f(); }
        if (muse_video_draw_current() && on_draw) { void (*f)(void) = on_draw; on_draw = NULL; f(); }
        ogen2 = ovl_now;
@OVERLAY@
        done_sl = *sl;
        done_sl.failed = decode_failed;   /* the progressive decode's final result */
@PUBLISH@
    }
    assert(!depth);
}
/* The show task with no frame for a while: whether it gives the screen back (call_hold, stalled: its own reckoning). */
static bool gives_back(bool call_hold, bool stalled) {
@GIVE@
        return true;
    }
    return false;
}
static void claim_as(uint32_t gen, bool decode_failed) { claim_pic(admitted_now(gen), decode_failed); }
static void claim(uint32_t gen) { claim_as(gen, false); }
static void cover_blink(void) { muse_video_set_cover(true); muse_video_set_cover(false); }
static void stall(void) { pause_lvgl(true); pause_lvgl(false); }
static void stop_and_restart(void) { muse_video_end(&tp); assert(begin_locked(&tp, &vp)); }
static void restart(void) { assert(begin_locked(&tp, &vp)); }
static void call_again(void) { muse_video_call(MUSE_VIDEO_CALL_NONE); muse_video_call(MUSE_VIDEO_CALL_LIVE); }
static void calling_again(void) { muse_video_call(MUSE_VIDEO_CALL_NONE); muse_video_call(MUSE_VIDEO_CALL_CALLING); }
static void claim_current(void) { claim_pic(admit(ring.head), false); }
static void fault(void) { muse_video_draw_failed(); assert(!muse_video_call_visible()); }
static void fault_then_new_stream(void) { fault(); restart(); }
static void begin_refused(void) { task_lock(); assert(!begin_locked(&tp, &vp)); task_unlock(); }
static void overlay_changes(void) { ovl_now++; }
static void stop_video(void) { muse_video_end(&tp); }
static void start_call(void) { muse_video_call(MUSE_VIDEO_CALL_LIVE); }
static void cache_picture(uint32_t gen) {   /* the picture just drawn, as the frame path keeps it for ring_check */
    s_slot[0] = (slot_t){ .pic = true, .done = true, .number = 5, .stream_gen = gen, .call_life = call_life() };
    s_last_arg = (fill_arg_t){ .s = &s_slot[0], .out_w = 320, .out_h = 240 };
    s_last_k = 0;
    s_shown_dec_index = s_dec_index;
    s_ring_gen_shown = ring_gen;
}
int main(void) {
    s_transports[0] = &tp;
    s_ntransports = 1;
    uint32_t g;
    muse_video_call(MUSE_VIDEO_CALL_CALLING);
    assert(begin_locked(&tp, &vp) && s_streaming && s_open);
    uint32_t gen = s_gen;
    assert(!muse_video_call_visible());                     /* before the first picture */
    claim(gen + 1);                                         /* not this stream's: never drawn */
    assert(!muse_video_call_visible() && !s_shown && !t9 && s_call_cover && s_last_k == -1 && retired == 1);
    claim(gen);
    assert(muse_video_call_visible() && s_shown == 1 && t9 == 1 && !s_call_cover && s_shown32_ok);
    muse_video_call(MUSE_VIDEO_CALL_LIVE);                  /* calling to live: the same call */
    assert(muse_video_call_visible());
    int was = retired;
    claim(gen - 1);                                         /* a late picture of an older stream: never drawn over it */
    assert(muse_video_call_visible() && s_shown == 1 && retired == was + 1);
    claim(gen);
    assert(muse_video_call_visible() && s_shown == 2);
    assert(muse_video_call_shown_overlay(&g, NULL));
    muse_video_set_hold(true);                              /* locked */
    assert(!muse_video_call_visible() && !muse_video_call_shown_overlay(&g, NULL));
    claim(gen);
    assert(!muse_video_call_visible() && s_shown == 2);
    muse_video_set_hold(false);
    assert(!muse_video_call_visible());                     /* until a picture is drawn again */
    claim(gen);
    assert(muse_video_call_visible() && s_shown == 3);
    on_lock = cover_blink;                                  /* a keypad up and down while the show task checks */
    claim(gen);
    assert(!muse_video_call_visible() && s_shown == 3);
    claim(gen);
    assert(muse_video_call_visible() && s_shown == 4);
    on_draw = cover_blink;                                  /* ... or while it draws: bound before the draw */
    claim(gen);
    assert(!muse_video_call_visible() && s_shown == 4 && !s_shown32_ok);
    claim(gen);
    assert(muse_video_call_visible());
    on_lock = stall;                                        /* the view gives the screen back meanwhile */
    claim(gen);
    assert(!muse_video_call_visible() && !muse_video_call_shown_overlay(&g, NULL) && holds == 0);
    claim(gen);
    assert(muse_video_call_visible());
    on_draw = stall;
    claim(gen);
    assert(!muse_video_call_visible() && holds == 0);
    claim(gen);
    on_draw = call_again;                                   /* a call ends and another starts mid-draw */
    claim(gen);
    assert(!muse_video_call_visible() && !muse_video_call_shown_overlay(&g, NULL) && s_call);   /* not the new call's */
    claim(gen);
    assert(muse_video_call_visible());
    int dropped = s_dropped, shown = s_shown;
    pause_lvgl(true);                                       /* the show task holds the panel */
    claim_as(gen, true);                                    /* drawn as rows came, then the decode failed */
    assert(!muse_video_call_visible() && s_shown == shown && s_dropped == dropped + 1 && !s_shown32_ok);
    assert(!muse_video_call_shown_overlay(&g, NULL));
    /* Mic and End are painted on it and count for nothing: a picture on its way carries them, and with none the next
     * quiet pass gives the panel to the call's own at once, also when a newer stream of the call begins first (the
     * failed picture stays on the panel until that stream draws one). */
    slots_free = 1;
    assert(!held_controls_stale());
    slots_free = 2;
    assert(held_controls_stale());
    restart();                                              /* the phone restarts its video before that pass */
    gen = s_gen;
    assert(held_controls_stale() && gives_back(false, true));
    pause_lvgl(false);
    assert(ui_reaches_call_controls());
    claim(gen);                                             /* a later picture presents again */
    assert(muse_video_call_visible() && muse_video_call_shown_overlay(&g, NULL) && !held_controls_stale());
    /* A picture the board never drew marks nothing, though its decode failed: a newer stream lands before the board
     * holds the panel, and the picture presented keeps its controls. */
    on_board = restart;
    claim_as(gen, true);
    assert(!on_board && s_gen == gen + 1 && muse_video_call_shown_overlay(&g, NULL) && !held_controls_stale());
    gen = s_gen;
    on_lock = stop_and_restart;                             /* a new stream begins meanwhile */
    claim(gen);
    assert(!muse_video_call_visible() && s_gen == gen + 1 && s_shown == 0);
    gen = s_gen;
    claim(gen);
    assert(muse_video_call_visible());
    on_lock = restart;                                      /* a new stream replaces this one meanwhile */
    claim(gen);
    assert(!muse_video_call_visible() && s_gen == gen + 1);
    gen = s_gen;
    claim(gen);
    assert(muse_video_call_visible());
    on_draw = fault_then_new_stream;                        /* the old frame fails after its replacement began */
    claim(gen);
    assert(!muse_video_call_visible() && s_gen == gen + 1 && s_open && s_streaming && stops == 0 && !s_retiring);
    gen = s_gen;
    claim(gen);
    assert(muse_video_call_visible());
    s_draw_gen = s_gen;                                     /* the top of a pass: a repaint for this stream fails */
    muse_video_draw_failed();
    assert(!muse_video_call_visible() && !muse_video_call_shown_overlay(&g, NULL));
    restart();                                              /* a new stream begins before the next picture */
    gen = s_gen;
    claim(gen);                                             /* its picture: the old fault closes nothing new */
    assert(muse_video_call_visible() && s_open && s_streaming && stops == 0 && !s_draw_fault);
    on_draw = fault;                                        /* this stream's own frame fails */
    on_stop = begin_refused;                                /* no new stream while it closes */
    claim(gen);
    assert(!muse_video_call_visible() && !s_open && !s_streaming && stops == 1 && !on_stop && !s_retiring);
    assert(begin_locked(&tp, &vp));                         /* and one may start once it has */
    gen = s_gen;
    claim(gen);
    assert(muse_video_call_visible());
    ovl_now = 5;                                            /* the call's controls, as the picture shows them */
    claim(gen);
    muse_board_win_t w;
    assert(muse_video_call_shown_overlay(&g, &w) && g == 5 && w.x == 0 && w.y == 0 && w.w == 320 && w.h == 240);
    on_draw = overlay_changes;                              /* a picture drawn while they changed: unknown */
    claim(gen);
    assert(muse_video_call_visible() && !muse_video_call_shown_overlay(&g, NULL));
    claim(gen);
    assert(muse_video_call_shown_overlay(&g, NULL) && g == 6);
    muse_video_set_cover(true);
    assert(!muse_video_call_shown_overlay(&g, NULL));
    muse_video_set_cover(false);
    claim(gen);
    assert(muse_video_call_shown_overlay(&g, NULL) && g == 6);
    s_ui = true;                                            /* a UI stream is not the call's video */
    assert(!muse_video_call_visible() && !muse_video_call_shown_overlay(&g, NULL));
    s_ui = false;
    ovl_now = 7;
    assert(!held_controls_stale());                         /* moving video: its next picture carries the change */
    claim(gen);
    muse_video_end(&tp);                                    /* the client stops its video */
    /* Its last picture stays up (the show task holds it), and so do the controls drawn on it: no longer moving
     * video, but Mic and End on it still count. A change of them can't be drawn there: Muse takes its place. */
    assert(!muse_video_call_visible() && muse_video_call_shown_overlay(&g, &w) && g == 7 && w.w == 320);
    assert(!held_controls_stale());
    ovl_now = 8;
    assert(held_controls_stale());
    ovl_now = 7;
    claim(gen);                                             /* decoded before the stop, drawn after it */
    assert(!muse_video_call_visible() && muse_video_call_shown_overlay(&g, NULL) && g == 7);
    assert(begin_locked(&tp, &vp));                         /* a new stream of the call: a size change */
    assert(muse_video_call_shown_overlay(&g, NULL) && !held_controls_stale());   /* the old picture until its first */
    gen = s_gen;
    s_win_x1 = 40;
    s_win_x2 = 280;
    claim(gen);                                             /* narrower: the place its controls are drawn in */
    assert(muse_video_call_visible() && muse_video_call_shown_overlay(&g, &w) && w.x == 40 && w.w == 240);
    s_win_x1 = 0;
    s_win_x2 = 320;
    on_draw = stop_video;                                   /* the phone stops its video during a draw */
    claim(gen);
    assert(!muse_video_call_visible() && muse_video_call_shown_overlay(&g, &w) && w.w == 320);   /* drawn whole */
    claim_as(gen, true);                                    /* drawn over it, then its decode failed */
    assert(!muse_video_call_shown_overlay(&g, NULL) && held_controls_stale());   /* its controls count for nothing */
    assert(begin_locked(&tp, &vp));
    gen = s_gen;
    claim(gen);
    assert(muse_video_call_visible() && muse_video_call_shown_overlay(&g, NULL));
    muse_video_close();                                     /* the view closes */
    assert(!muse_video_call_visible() && !muse_video_call_shown_overlay(&g, NULL) && !s_open && stops == 2);
    claim(gen);
    assert(!muse_video_call_visible());
    assert(begin_locked(&tp, &vp));
    gen = s_gen;
    claim(gen);
    assert(muse_video_call_visible());
    /* A queued frame of the old call can't earn the next call's picture: a call ends and another
     * starts before the old stream's deferred close (the newer call voids it), and the frame,
     * whose bytes arrived before, is drawn only after. */
    ring.head = 1000;
    picture_t old = admit(900);
    uint32_t f;
    assert(muse_video_shown32(&f));                         /* the A/V anchor's picture, the old call's */
    muse_video_call(MUSE_VIDEO_CALL_NONE);
    assert(!muse_video_shown32(&f));                        /* never the next call's */
    ring.head = 1100;
    muse_video_call(MUSE_VIDEO_CALL_CALLING);
    muse_video_call(MUSE_VIDEO_CALL_LIVE);
    int was_retired = retired;
    claim_pic(old, false);
    assert(retired == was_retired + 1 && !muse_video_call_visible() && s_streaming && s_gen == gen);
    assert(!muse_video_shown32(&f));
    picture_t late = admit(1050);                           /* arrived before the new call, decoded after */
    claim_pic(late, false);
    assert(retired == was_retired + 2 && !muse_video_call_visible());
    picture_t fresh = admit(1100);                          /* this call's own bytes, same stream */
    fresh.number32 = 77;
    claim_pic(fresh, false);
    assert(muse_video_call_visible() && muse_video_shown32(&f) && f == 77);
    picture_t bound = admit(1200);
    on_draw = call_again;                                   /* a boundary after the bind: refused at publish */
    claim_pic(bound, false);
    assert(!muse_video_call_visible());
    claim_pic(admit(ring.head), false);
    assert(muse_video_call_visible());
    /* A frame popped from this stream, then another stream replaces it and a call boundary passes before the frame
     * is stamped: stamped now, it carries the new call's lifetime, and it still never reaches the panel. */
    uint32_t popped_gen = s_gen;
    restart();
    call_again();
    bool was_paused = s_paused;
    pause_lvgl(true);                                       /* the old call's picture holds the screen */
    assert(call_changed_unshown() && gives_back(false, false));   /* and gives it back: no picture of this call yet */
    assert(s_call && !s_call_cover && call_view_yields());  /* NONE to LIVE: the view steps aside for the call's End */
    assert(ui_reaches_call_controls());                     /* the UI's tick reaches muse_call_tick */
    picture_t popped = { .stream_gen = popped_gen, .pic = &popped, .call_life = frame_life(popped_gen, ring.head) };
    assert(popped.call_life == call_life());                /* the lifetime alone would admit it */
    was_retired = retired;
    claim_pic(popped, false);
    assert(retired == was_retired + 1 && !muse_video_call_visible() && call_changed_unshown());
    claim_pic(admit(ring.head), false);                     /* the replacement's own picture */
    assert(muse_video_call_visible() && !call_changed_unshown() && !gives_back(false, false) && !call_view_yields());
    assert(muse_video_tick() && !root_obj.hidden);          /* the call's own picture: the view is up again */
    /* A call ends and another rings while a picture of the old one commits (published, its word to the call not yet
     * given): the new call keeps its handback, its calling screen and its stall clock. */
    on_commit = calling_again;
    claim_pic(admit(ring.head), false);
    assert(!muse_video_call_visible() && call_changed_unshown() && gives_back(false, false) && s_call_cover &&
           !s_call_shown_t && !muse_video_shown32(&f));     /* nor its A/V anchor's picture */
    assert(call_view_yields());
    claim_pic(admit(ring.head), false);                     /* the new call's own picture */
    assert(muse_video_call_visible() && !call_changed_unshown() && !s_call_cover && s_call_shown_t &&
           !call_view_yields());
    muse_video_call(MUSE_VIDEO_CALL_LIVE);
    /* A call's start resets its own state in one step with its new lifetime (call_life_begin): a current picture
     * that finishes right after keeps what it set, calling then live as well as straight to live. */
    muse_video_call(MUSE_VIDEO_CALL_NONE);
    muse_video_call(MUSE_VIDEO_CALL_CALLING);
    assert(s_call_cover && call_view_yields() && !s_call_shown_t && ui_reaches_call_controls());
    claim_pic(admit(ring.head), false);
    assert(!s_call_cover && !call_view_yields() && s_call_shown_t && muse_video_call_visible() && muse_video_tick());
    muse_video_call(MUSE_VIDEO_CALL_LIVE);                  /* the same call */
    assert(!call_view_yields() && s_call_shown_t && muse_video_call_visible());
    muse_video_call(MUSE_VIDEO_CALL_NONE);
    muse_video_call(MUSE_VIDEO_CALL_LIVE);
    assert(!s_call_cover && call_view_yields() && !s_call_shown_t && ui_reaches_call_controls());
    claim_pic(admit(ring.head), false);
    assert(!call_view_yields() && s_call_shown_t && muse_video_call_visible() && muse_video_tick());
    /* The call task stops right after the call's new lifetime is set, and a current picture is published then:
     * nothing the call task does after revokes it. */
    muse_video_call(MUSE_VIDEO_CALL_NONE);
    on_mux_exit = claim_current;                            /* at the end of call_life_begin's step */
    muse_video_call(MUSE_VIDEO_CALL_LIVE);
    assert(!on_mux_exit && muse_video_call_visible() && !call_view_yields() && s_call_shown_t && !s_call_cover &&
           muse_video_tick());
    muse_video_call(MUSE_VIDEO_CALL_NONE);
    on_mux_exit = claim_current;                            /* ...and a call that starts calling */
    muse_video_call(MUSE_VIDEO_CALL_CALLING);
    assert(!on_mux_exit && muse_video_call_visible() && !call_view_yields() && s_call_shown_t && !s_call_cover &&
           muse_video_tick());
    muse_video_call(MUSE_VIDEO_CALL_LIVE);
    pause_lvgl(was_paused);
    gen = s_gen;
    /* Input moves to the video's polls only once the bridge acknowledges the pause. */
    acked = false;
    muse_video_end(&tp);
    pause_lvgl(true);
    assert(s_paused && !muse_video_drawing());
    acked = true;
    assert(muse_video_drawing());
    pause_lvgl(false);
    assert(!muse_video_drawing() && holds == 0);
    assert(begin_locked(&tp, &vp));
    gen = s_gen;
    claim(gen);
    assert(muse_video_call_visible());
    muse_video_call(MUSE_VIDEO_CALL_NONE);                  /* the call ends */
    assert(!muse_video_call_visible() && !muse_video_call_shown_overlay(&g, NULL));
    uint32_t ended_life = muse_video_call_life();           /* its deferred End's, asked for as it ended */
    claim(gen);
    assert(!muse_video_call_visible());                     /* video outside a call */
    muse_video_call(MUSE_VIDEO_CALL_LIVE);
    assert(!muse_video_call_visible());                     /* a new call: its own picture first */
    /* The ended call's deferred End lands after a new call started on the same surviving stream (taken just before
     * the start voided it): the new call keeps the stream. */
    int was_stops = stops;
    uint32_t ended = s_gen;
    muse_video_close_gen(ended, ended_life);
    assert(s_open && s_streaming && stops == was_stops && !s_retiring);
    muse_video_call(MUSE_VIDEO_CALL_NONE);
    ended_life = muse_video_call_life();
    on_lock = start_call;                                   /* ...or a call starts as the close takes the lock */
    muse_video_close_gen(ended, ended_life);
    assert(s_call && s_open && s_streaming && stops == was_stops && !s_retiring);
    /* A call's own deferred End, no call since, closes its own stream, reserved as a failed draw's retirement is: no
     * stream begins while its close runs, and once another stream replaced it the same close closes nothing. */
    muse_video_call(MUSE_VIDEO_CALL_NONE);
    ended_life = muse_video_call_life();
    on_stop = begin_refused;
    muse_video_close_gen(ended, ended_life);
    assert(!s_open && !s_streaming && stops == was_stops + 1 && !on_stop && !s_retiring);
    assert(begin_locked(&tp, &vp) && s_gen == ended + 1);
    muse_video_close_gen(ended, ended_life);
    assert(s_open && s_streaming && stops == was_stops + 1);
    muse_video_call(MUSE_VIDEO_CALL_LIVE);
    /* The mic ring, or the call's controls (a mute, with or without a push-to-talk hold), change over a still
     * picture of this call and stream with no picture after it: ring_check draws it again with them, and the
     * controls on the panel count (the HUD arms on muse_video_call_shown_overlay's gen), the picture's clock, count
     * and A/V anchor its own. */
    gen = s_gen;
    pause_lvgl(true);
    ovl_now = 20;
    claim(gen);
    cache_picture(gen);
    int64_t clock = s_call_shown_t;
    int count = s_shown;
    uint32_t anchor;
    assert(muse_video_shown32(&anchor) && muse_video_call_shown_overlay(&g, &w) && g == 20);
    ring_check();
    assert(draws == 0);                                     /* nothing changed: nothing drawn */
    ovl_now = 21;                                           /* a mute */
    assert(muse_video_call_shown_overlay(&g, NULL) && g == 20 && !held_controls_stale());   /* moving: no stall */
    ring_check();
    assert(draws == 1 && slots_free == 2 && s_draw_gen == gen && s_draw_life == call_life());
    assert(muse_video_call_shown_overlay(&g, &w) && g == 21 && w.x == 0 && w.w == 320 && w.h == 240);
    assert(muse_video_call_visible() && s_call_shown_t == clock && s_shown == count && muse_video_shown32(&f) &&
           f == anchor);
    ring_check();
    assert(draws == 1);                                     /* once */
    ring_gen++;                                             /* the ring alone: a hold's capture ends */
    ring_check();
    assert(draws == 2 && muse_video_call_shown_overlay(&g, NULL) && g == 21);
    on_draw = overlay_changes;                              /* the controls change during the redraw: a mix */
    ring_gen++;
    ring_check();
    assert(draws == 3 && !muse_video_call_shown_overlay(&g, NULL));
    ring_check();                                           /* drawn again whole, as they are */
    assert(draws == 4 && muse_video_call_shown_overlay(&g, NULL) && g == 22);
    slots_free = 1;                                         /* a picture on its way carries them */
    ovl_now = 23;
    ring_check();
    assert(draws == 4 && slots_free == 1);
    slots_free = 2;
    on_draw = cover_blink;                                  /* taken away during the redraw: bound before it */
    ring_check();
    assert(draws == 5 && !muse_video_call_shown_overlay(&g, NULL));
    ovl_now = 24;
    ring_check();                                           /* nothing presented: nothing to carry */
    assert(draws == 5);
    claim(gen);
    cache_picture(gen);
    /* A decode after it failed (its stream waits for a keyframe), both buffers free again: ring_check can't draw the
     * picture again, so a mute hands the panel to the call's own controls at once. A picture on its way carries them. */
    s_dec_index++;
    ovl_now = 25;
    ring_check();
    assert(draws == 5 && muse_video_call_shown_overlay(&g, NULL) && g == 24 && held_controls_stale());
    slots_free = 1;
    assert(!held_controls_stale());
    slots_free = 2;
    assert(gives_back(false, true));
    pause_lvgl(false);
    assert(ui_reaches_call_controls());
    pause_lvgl(true);
    claim(gen);                                             /* the keyframe's picture, with the controls as they are */
    cache_picture(gen);
    assert(muse_video_call_shown_overlay(&g, NULL) && g == 25 && !held_controls_stale());
    ovl_now = 26;
    on_board = restart;                                     /* a newer stream before the board holds the panel */
    ring_check();
    /* Nothing drawn, and the picture on the panel stays presented with its controls out of date: the call's own take
     * the panel at once. */
    assert(draws == 5 && muse_video_call_shown_overlay(&g, NULL) && g == 25 && held_controls_stale());
    assert(gives_back(false, true));
    pause_lvgl(false);
    assert(ui_reaches_call_controls());
    pause_lvgl(true);
    gen = s_gen;
    claim(gen);
    cache_picture(gen);
    ovl_now = 27;
    on_board = call_again;                                  /* ...or a call's end and start */
    ring_check();
    assert(draws == 5 && !muse_video_call_shown_overlay(&g, NULL));
    ring_gen++;                                             /* the cached picture is the old call's: never drawn */
    ring_check();
    assert(draws == 5);
    claim_pic(admit(ring.head), false);
    cache_picture(gen);
    restart();                                              /* ...and an older stream's, once a newer one is on */
    ring_gen++;
    ring_check();
    assert(draws == 5);
    gen = s_gen;
    claim(gen);
    cache_picture(gen);
    /* The same on the frame path: a mute, then a newer stream lands before the board holds the panel for the next
     * picture. Nothing is drawn, and the picture on the panel stays presented with its controls out of date. */
    ovl_now = 28;
    on_board = restart;
    claim(gen);
    assert(!on_board && s_gen == gen + 1 && muse_video_call_shown_overlay(&g, NULL) && g == 27 &&
           held_controls_stale());
    assert(gives_back(false, true));
    pause_lvgl(false);
    assert(ui_reaches_call_controls());
    pause_lvgl(true);
    gen = s_gen;
    claim(gen);
    cache_picture(gen);
    on_draw = fault;                                        /* a failed redraw: its own stream's, nothing counted */
    ring_gen++;
    ring_check();
    assert(draws == 6 && s_draw_fault && s_fault_gen == gen && !muse_video_call_shown_overlay(&g, NULL));
    draw_fault_retire();
    assert(!s_open && !s_draw_fault);
    /* The phone stops the call's video and the mic ring changes before the hold ends (ring_check can't draw the
     * stopped stream's picture): the show task gives the panel back, and the call's own view takes it at its first
     * tick, Mic and End, with a card waiting under the video armed there (update_chrome), never the video view's
     * blank screen until the hold would have ended. */
    assert(begin_locked(&tp, &vp));
    gen = s_gen;
    claim(gen);
    assert(muse_video_tick() && !root_obj.hidden);          /* the call's picture: the view is up */
    muse_video_end(&tp);
    assert(!gives_back(true, false) && muse_video_tick());  /* held, as the hold lasts */
    assert(gives_back(false, false));                       /* the ring changed: the hold ends */
    pause_lvgl(false);
    assert(ui_reaches_call_controls() && !muse_video_covers_ui() && !s_call_stalled);
    pause_lvgl(true);                                       /* a picture takes the panel again */
    assert(begin_locked(&tp, &vp));
    gen = s_gen;
    claim(gen);
    assert(muse_video_tick() && !root_obj.hidden);
    return 0;
}
"""


def snippet(text, begin, end):
    start = text.index(begin)
    return text[start:text.index(end, start) + len(end)]


class VisiblePicture(unittest.TestCase):
    def test_the_call_shows_as_visible_only_from_a_claimed_picture_until_something_takes_it_away(self):
        text = (MUSE / "muse_video.c").read_text()
        guard = text.index("static bool picture_may_publish(")
        state = text.index("static atomic_uint s_vis_epoch")
        parts = [
            text[state:text.index("#else\nstatic inline void visible_drop", state)],
            c_function(text[guard:], "picture_may_publish"),
            c_function(text[guard:], "picture_may_present"),
            c_function(text, "held"),
            c_function(text, "muse_video_call_visible"),
            c_function(text, "muse_video_drawing"),
            c_function(text, "muse_video_call_shown_overlay"),
            c_function(text, "muse_video_shown32"),
            c_function(text, "pause_lvgl"),
            c_function(text, "muse_video_set_hold"),
            c_function(text, "muse_video_set_cover"),
            c_function(text, "muse_video_end"),
            c_function(text, "call_life_begin"),
            c_function(text, "muse_video_call"),
            c_function(text, "commit_call_picture"),
            c_function(text, "call_view_yields"),
            c_function(text, "muse_video_tick"),
            c_function(text, "muse_video_draw_failed"),
            c_function(text, "muse_video_close"),
            c_function(text, "retire_gen"),
            c_function(text, "draw_fault_retire"),
            c_function(text, "muse_video_call_life"),
            c_function(text, "muse_video_close_gen"),
            c_function(text, "overlay_gen"),
            c_function(text, "presented_controls_stale"),
            c_function(text, "redraw_present"),
            c_function(text, "late_fail_held"),
            c_function(text, "held_controls_stale"),
            c_function(text, "muse_video_draw_current"),
            c_function(text, "muse_video_covers_ui"),
            c_function(text, "ring_check"),
            "static bool begin_locked(const muse_video_transport_t *t, const muse_video_params_t *vp);\n",
            c_function(text, "begin_locked"),
        ]
        bind = snippet(text, "#if VIDEO_PUBLISH_GUARD\n        /* Bound to its context",
                       "        drawable = drawable && same_call && sl->stream_gen == s_gen;\n#endif\n")
        overlay = snippet(text, "#if VIDEO_PUBLISH_GUARD\n            ovl_gen = ogen;", "#endif\n")
        start = text.index("#if VIDEO_PUBLISH_GUARD\n        /* draw_frame is void")
        publish = text[start:text.index("        static int64_t last_shown;", start)]   # the claim, to its unlock
        give = snippet(text, "            bool yield = !s_ui && call_changed_unshown();", "{\n")   # the show task's quiet-time release
        cases = (VISIBLE_CASES.replace("@BIND@", bind).replace("@OVERLAY@", overlay).replace("@PUBLISH@", publish)
                 .replace("@GIVE@", give))
        code = VISIBLE_HEADER + "\n".join(parts) + cases
        with tempfile.TemporaryDirectory(prefix="stackchan-visible-") as tmp:
            d = Path(tmp)
            (d / "h.c").write_text(code)
            exe = d / "test"
            result = subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=gnu11", "-Wall", "-Wextra",
                                     "-Werror", "-Wno-unused-function", "-Wno-unused-parameter",
                                     *sanitizer_flags("-fno-sanitize-recover=undefined"), str(d / "h.c"), "-o",
                                     str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


START_CASES = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "muse_vstream.h"
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
/* A one-shot hook at the next critical section's end: another task's step right after it. */
static void (*on_mux_exit)(void);
static void mux_exit(void) { if (on_mux_exit) { void (*f)(void) = on_mux_exit; on_mux_exit = NULL; f(); } }
#define portEXIT_CRITICAL(m) ((void)(m), mux_exit())
static uint32_t s_call_life = 2, s_life_gen = 7, s_life_at = 3;   /* a call boundary at ring position 3, stream 7 on */
static portMUX_TYPE s_life_mux = portMUX_INITIALIZER_UNLOCKED;
@FUNCTIONS@
int main(void) {
    static uint8_t buf[1024], au[512];
    muse_vstream_t vs;
    muse_vstream_init(&vs, buf, sizeof(buf), 512);
    muse_vstream_start(&vs);
    /* Five bytes of no frame (the old call's damaged tail), the boundary inside them, then a whole keyframe. */
    static const uint8_t junk[5] = { 1, 2, 3, 4, 5 };
    static const uint8_t frame[16] = { MUSE_VIDEO_FRAME_MAGIC, MUSE_VIDEO_FRAME_KEY, 9, 0, 8, 0, 0, 0,
                                       0, 0, 0, 1, 0x65, 0x88, 0x84, 0 };
    muse_vstream_write(&vs, junk, sizeof(junk));
    muse_vstream_write(&vs, frame, sizeof(frame));
    muse_vframe_t fr;
    int32_t n = muse_vstream_pop(&vs, au, sizeof(au), &fr);
    assert(n == 8 && fr.number == 9 && fr.after_gap);
    assert(frame_start(&vs, n) == 5);
    assert(frame_life(7, frame_start(&vs, n)) == 2);   /* the new call's, though the search began before the boundary */
    assert(frame_life(7, 0) == 1);                     /* bytes that did start before it: the old call's */
    puts("PASS frame start");
    return 0;
}
"""


class FrameStart(unittest.TestCase):
    def test_a_frame_found_after_a_resync_belongs_to_the_call_its_bytes_arrived_in(self):
        text = (MUSE / "muse_video.c").read_text()
        code = START_CASES.replace("@FUNCTIONS@", c_function(text, "frame_start") + "\n" + c_function(text, "frame_life"))
        with tempfile.TemporaryDirectory(prefix="stackchan-start-") as tmp:
            d = Path(tmp)
            (d / "h.c").write_text(code)
            exe = d / "test"
            vstream = MUSE.parent / "muse_vstream"
            result = subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=gnu11", "-Wall", "-Wextra",
                                     "-Werror", *sanitizer_flags("-fno-sanitize-recover=undefined"), "-I",
                                     str(vstream / "include"), str(d / "h.c"), str(vstream / "muse_vstream.c"), "-o",
                                     str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("PASS frame start", result.stdout)


BOUNDARY_CASES = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "muse_vdec.h"
#include "muse_vgate.h"
#include "muse_vstream.h"
@FUNCTIONS@
/* The clip in access units ([SPS PPS] and one slice each), and one buffer the decoder edits, as the board's. */
static uint8_t clip[256 * 1024], au[64 * 1024];
static uint32_t off[64], len[64];
static int nau;
static bool slice_at(const uint8_t *d, uint32_t i) { return (d[i + 3] & 0x1f) == 1 || (d[i + 3] & 0x1f) == 5; }
static void split(uint32_t n)
{
    uint32_t start = 0;
    bool slice = false;
    for (uint32_t i = 0; i + 3 < n; i++) {
        if (clip[i] || clip[i + 1] || clip[i + 2] != 1) continue;
        uint32_t s = i > 0 && clip[i - 1] == 0 ? i - 1 : i;
        if (((clip[i + 3] & 0x1f) == 7 || slice_at(clip, i)) && slice) {
            off[nau] = start;
            len[nau++] = s - start;
            start = s;
            slice = false;
        }
        slice = slice || slice_at(clip, i);
        i += 2;
    }
    off[nau] = start;
    len[nau++] = n - start;
}
static muse_vdec_result_t decode(muse_vdec_t *d, int k, muse_pic_t *p)
{
    memcpy(au, clip + off[k], len[k]);
    return muse_vdec_decode(d, au, len[k], p);
}
static bool same_picture(const muse_pic_t *a, const muse_pic_t *b)
{
    if (a->w != b->w || a->h != b->h) return false;
    for (int y = 0; y < a->h; y++) {
        if (memcmp(a->y + y * a->y_stride, b->y + y * b->y_stride, (size_t)a->w)) return false;
        if (y % 2 == 0 && (memcmp(a->u + y / 2 * a->c_stride, b->u + y / 2 * b->c_stride, (size_t)a->w / 2) ||
                           memcmp(a->v + y / 2 * a->c_stride, b->v + y / 2 * b->c_stride, (size_t)a->w / 2))) return false;
    }
    return true;
}
/* The decode task's step for frame k of the surviving stream, flagged a keyframe or not: after a call boundary (fresh,
 * until a picture), a keyframe counts only if frame_independent says so; then the gate, then the decoder. Returns
 * the decoder's result, or 2 if the gate dropped it. */
static muse_vgate_t gate;
static bool fresh;
static uint16_t number;
static int step(muse_vdec_t *d, int k, bool flagged, muse_pic_t *p)
{
    bool key = flagged && (!fresh || frame_independent(MUSE_VIDEO_CODEC_H264, clip + off[k], (int32_t)len[k], false));
    bool ask;
    if (!muse_vgate_take(&gate, (int32_t)len[k], key, false, number++, 0, &ask)) return 2;
    muse_vdec_result_t rc = decode(d, k, p);
    (void)muse_vgate_result(&gate, rc != MUSE_VDEC_ERROR, rc == MUSE_VDEC_PICTURE, key, 0, &ask);
    if (rc == MUSE_VDEC_PICTURE) fresh = false;
    return rc;
}
int main(int argc, char **argv)
{
    assert(argc == 2);
    FILE *f = fopen(argv[1], "rb");
    assert(f);
    uint32_t n = (uint32_t)fread(clip, 1, sizeof(clip), f);
    fclose(f);
    split(n);
    assert(nau >= 10);
    for (int k = 0; k < 10; k++) assert(muse_vdec_h264_idr(clip + off[k], len[k]) == (k == 0 || k == 8));
    muse_vdec_t *a = muse_vdec_open(MUSE_VIDEO_CODEC_H264, 208, 208);   /* the stream that outlives a call */
    muse_vdec_t *b = muse_vdec_open(MUSE_VIDEO_CODEC_H264, 208, 208);   /* a decoder new at the keyframe */
    muse_vdec_t *c = muse_vdec_open(MUSE_VIDEO_CODEC_H264, 208, 208);   /* the decoder, trusting the flag */
    assert(a && b && c);
    muse_pic_t pa, pb, pc;
    muse_vgate_start(&gate);
    for (int k = 0; k < 4; k++) {                    /* the old call's pictures */
        assert(step(a, k, k == 0, &pa) == MUSE_VDEC_PICTURE);
        assert(decode(c, k, &pc) == MUSE_VDEC_PICTURE);
    }
    /* A call ends and another starts on the same stream; the first frame after it is a P frame flagged a keyframe:
     * the decoder would make a picture of it from the old call's (c), the boundary waits for an IDR picture. */
    muse_vgate_lost(&gate);
    fresh = true;
    assert(decode(c, 4, &pc) == MUSE_VDEC_PICTURE);
    assert(step(a, 4, true, &pa) == 2 && fresh);
    for (int k = 5; k < 8; k++) assert(step(a, k, false, &pa) == 2);
    assert(step(a, 8, true, &pa) == MUSE_VDEC_PICTURE && !fresh);   /* the new call's first picture: the IDR's */
    assert(decode(b, 8, &pb) == MUSE_VDEC_PICTURE && same_picture(&pa, &pb));
    assert(step(a, 9, false, &pa) == MUSE_VDEC_PICTURE);            /* and the next predicts from it alone */
    assert(decode(b, 9, &pb) == MUSE_VDEC_PICTURE && same_picture(&pa, &pb));
    /* Two bands: each one an IDR picture, the bottom band's first byte its NAL header when it comes without a start
     * code; a P band, or a length past the frame, isn't. */
    static uint8_t two[64 * 1024];
    uint32_t idr = len[8], s = 0;
    while (clip[off[8] + s] || clip[off[8] + s + 1] || clip[off[8] + s + 2] != 1 || (clip[off[8] + s + 3] & 0x1f) != 5) s++;
    uint32_t bare = idr - s - 3;                     /* the IDR slice's NAL unit without its start code */
    memcpy(two, &idr, 4);
    memcpy(two + 4, clip + off[8], idr);
    memcpy(two + 4 + idr, clip + off[8] + s + 3, bare);
    assert(frame_independent(MUSE_VIDEO_CODEC_H264, two, (int32_t)(4 + idr + bare), true));
    memcpy(two + 4 + idr, clip + off[9], len[9]);
    assert(!frame_independent(MUSE_VIDEO_CODEC_H264, two, (int32_t)(4 + idr + len[9]), true));
    memcpy(two + 4 + idr, clip + off[8] + s + 3, bare);
    uint32_t past = idr + bare + 1;
    memcpy(two, &past, 4);
    assert(!frame_independent(MUSE_VIDEO_CODEC_H264, two, (int32_t)(4 + idr + bare), true));
    assert(frame_independent(MUSE_VIDEO_CODEC_VP8, clip + off[9], (int32_t)len[9], false));   /* the ring checks VP8's */
    muse_vdec_close(a);
    muse_vdec_close(b);
    muse_vdec_close(c);
    puts("PASS call boundary keyframe");
    return 0;
}
"""


class CallBoundaryKeyframe(unittest.TestCase):
    def test_a_calls_first_picture_on_a_surviving_h264_stream_is_an_idr_by_the_decoders_reading(self):
        text = (MUSE / "muse_video.c").read_text()
        code = BOUNDARY_CASES.replace("@FUNCTIONS@", c_function(text, "frame_independent"))
        tiny = ROOT.parent / "xplat/tinyh264/src"
        clip = ROOT / "tests/vectors/h264/testsrc2_208.264"
        cc = shlex.split(os.environ.get("CC", "cc"))
        with tempfile.TemporaryDirectory(prefix="stackchan-boundary-") as tmp:
            d = Path(tmp)
            (d / "h.c").write_text(code)
            common = ["-std=gnu11", "-D_DEFAULT_SOURCE", "-O1", "-g", "-I", str(MUSE), "-I", str(tiny), "-I",
                      str(MUSE.parent / "muse_vstream/include")]
            # The vendored decoder left-shifts negative values as written: unchecked, as test_tinyh264_knobs builds it.
            tiny_san = sanitizer_flags("-fno-sanitize=shift-base", "-fno-sanitize-recover=undefined")
            objs = []
            for i, src in enumerate(sorted(tiny.glob("*.c"))):   # vendored: its own style
                obj = d / f"t{i}.o"
                result = subprocess.run([*cc, *common, *tiny_san, "-w", "-c", str(src), "-o", str(obj)],
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                objs.append(str(obj))
            exe = d / "test"
            result = subprocess.run([*cc, *common, *sanitizer_flags("-fno-sanitize-recover=undefined"), "-Wall",
                                     "-Werror", "-Wno-unused-function", str(d / "h.c"), str(MUSE / "muse_vdec.c"),
                                     str(MUSE / "muse_vdec_same.c"), *objs, "-lm", "-o", str(exe)],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(exe), str(clip)], capture_output=True, text=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("PASS call boundary keyframe", result.stdout)


if __name__ == "__main__":
    unittest.main()
