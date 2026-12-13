/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * M5Stack Stack-Chan (CoreS3 + Stack-Chan motorized base).
 * Core unit: 320x240 ILI9342C LCD, FT6336U touch, AW88298 speaker, ES7210 dual mic,
 * AXP2101 PMU and AW9523B IO expander (via espressif/m5stack_core_s3 BSP).
 * Stack-Chan base (M5Stack's firmware: https://github.com/m5stack/StackChan, firmware/main/hal/):
 * - Servo power (VM_EN) on pin 0 of the base's PY32L020 IO expander (py32_init()).
 * - 2x Feetech SCS0009 serial bus servos (Yaw ID 1, Pitch ID 2) over UART1 (1 Mbps,
 *   GPIO 6 TX, GPIO 7 RX), with safe pitch limits and runtime stall protection.
 * - 12x WS2812C RGB LEDs driven by the base PY32L020 MCU at I2C address 0x6F.
 * The pitch stall protection (pitch_check_stall()) is adapted from M5Stack's
 * firmware/main/hal/hal_servo.cpp at 28b9f0c8; its MIT notice is retained in
 * devices/licenses/StackChan.txt.
 */

#include "bsp/esp-bsp.h"
#include "bsp/touch.h"   /* bsp_touch_new(): esp-bsp.h doesn't include it */
#include "esp_check.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#if CONFIG_MUSE_GADGET_BLE_AUDIO
#include "esp_codec_dev_defaults.h"
#include "muse_audio_dma.h"
#endif

#include <math.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "muse_board.h"
#include "muse_audio.h"
#include "muse_battery_policy.h"   /* MUSE_BATTERY_SHUTDOWN_HYSTERESIS_PCT: the low-battery cut's own check */
#include "muse_mem.h"
#include "muse_pmu.h"
#include "muse_press_order.h"
#include "muse_state.h"
#include "muse_stackchan_video.h"   /* MUSE_STACKCHAN_BRIDGE: the panel bridge (video, the checked touch reads) */
#if MUSE_STACKCHAN_BRIDGE
#include "muse_lvgl_hold.h"
#include "muse_settings.h"
#else
#include "muse_lcd_touch_read.h"   /* the stock profile's touch_read */
#endif
#if CONFIG_MUSE_GADGET_BLE_LIVE_CALL
#include "muse_call.h"
#endif
#if CONFIG_MUSE_HANDSFREE_VAD
#include "esp_attr.h"
#include "muse_handsfree.h"
#endif

#define TAG "stackchan"

#define PMU_KEY_EVERY 2         /* poll the PMU over I2C every 20 ms */
/* A press is reported only while, with its read, its clear and the hold-off update all done, no longer than
 * this has passed since the last complete read began; an edge read later may be older (an input task held up:
 * muse_board_t.keys_stale), and counts for no press. A re-press the press order holds back one read
 * (muse_pmu_key_order) goes out at the next complete read that passes this. */
#define KEY_FRESH_MS 250

/* Servo UART settings (matches M5Stack StackChan hal_servo.cpp: UART1, 1 Mbps, TX=G6, RX=G7) */
#define SCS_UART_NUM           UART_NUM_1
#define SCS_BAUD_RATE          1000000
#define SCS_TX_PIN             GPIO_NUM_6
#define SCS_RX_PIN             GPIO_NUM_7
#define SCS_TX_DONE_MS         10   /* a torque frame pair's wait to leave the UART (16 bytes at 1 Mbps) */

#define SERVO_ID_YAW           1
#define SERVO_ID_PITCH         2

/*
 * Servo raw position limits (0..1000, ~0.3125 deg/step).
 * M5Stack hal_servo.cpp & docs.m5stack.com/en/StackChan:
 * - Yaw:   defaultZeroPos=460, raw [0, 1000]
 * - Pitch: defaultZeroPos=620, angleLimit=[30, 870] (0.1 deg -> raw [629, 898]);
 *          recommended safe vertical range is 5..85 deg -> raw [636, 892].
 * Keep pitch strictly within [636, 880] so the head never hits the base.
 */
#define YAW_CENTER             460
#define YAW_MIN                200
#define YAW_MAX                720
#define PITCH_CENTER           690
#define PITCH_MIN              636
#define PITCH_MAX              880

/* Idle settles in the center for this many motion loops (40 ms each, ~1.4 s) before it lets go of torque */
#define IDLE_SETTLE_LOOPS      35

/* Feetech SCSCL registers & instructions */
#define SCS_INST_READ          0x02
#define SCS_INST_WRITE         0x03
#define SCSCL_TORQUE_ENABLE    40
#define SCSCL_GOAL_POSITION_L  42
#define SCSCL_PRESENT_POS_L    56
#define SCSCL_FEEDBACK_LEN     15  /* regs 56..70: pos, speed, load, volt, temp, ..., current */

/* Pitch stall protection thresholds (matching M5Stack hal_servo.cpp) */
#define STALL_MIN_TARGET_DELTA_RAW  8
#define STALL_MAX_POS_DELTA_RAW     1
#define STALL_CURRENT_RISE_THRESH   80
#define STALL_LOAD_RISE_THRESH      150
#define STALL_CURRENT_ABS_THRESH    350
#define STALL_LOAD_ABS_THRESH       650
#define STALL_CONFIRM_SAMPLES       2

/* PY32L020 Base IO Expander I2C Address and Registers */
#define PY32_I2C_ADDR          0x6F
#define PY32_REG_VERSION       0x02
#define PY32_REG_GPIO_M_L      0x03
#define PY32_REG_GPIO_M_H      0x04
#define PY32_REG_GPIO_O_L      0x05
#define PY32_REG_GPIO_O_H      0x06
#define PY32_REG_GPIO_PU_L     0x09
#define PY32_REG_GPIO_PU_H     0x0A
#define PY32_REG_GPIO_DRV_L    0x13
#define PY32_REG_GPIO_DRV_H    0x14
#define PY32_REG_LED_CFG       0x24
#define PY32_REG_LED_RAM_START 0x30
#define PY32_LED_COUNT         12
#define PY32_BOOT_TIMEOUT_MS   1200
#define PY32_BOOT_RETRY_MS     150

#define MOTION_STOP_WAIT_MS    500   /* power_off's wait for the motion task: its start-up centring and a loop */
#define AUDIO_OFF_WAIT_MS      1000  /* the bridge power-off's wait for the audio lock to close the codecs */
/* Low-battery shutdown by the AXP2101's gauge: strictly below this, on
 * battery, for MUSE_BATTERY_SHUTDOWN_READINGS good readings in a row. */
#define BATTERY_OFF_BELOW_PCT  5

typedef struct {
    int runtime_min;
    int runtime_max;
    int last_pos;
    int last_current_abs;
    int last_load_abs;
    int last_dir;
    int confirm_count;
    bool valid;
} pitch_stall_t;

static esp_codec_dev_handle_t s_spk, s_mic;
static bool s_pmu = false;
static bool s_servos_ready = false;
/* Nothing writes the servo bus this boot (no motion task, or no UART), and
 * the base's servo power was cut and read back off (base_power_off). */
static bool s_base_off;
static i2c_master_dev_handle_t s_py32_dev = NULL;
static TaskHandle_t s_motion_task = NULL;
/* A power-off asks the motion task to stop with one word, s_motion_req: 0
 * for none, else that request's own generation (s_motion_gen, never 0). The
 * task acknowledges the exact word it loaded as it parks (s_motion_ack) and
 * stays parked while the word isn't 0: the servo bus and the base's LEDs then
 * have one writer, the power-off. The acknowledgement is the task's, between
 * its writes; it says nothing of where the servos physically are. */
static atomic_uint s_motion_req, s_motion_ack;
/* The request word whose power-off released torque and turned the LEDs off:
 * the motion task takes those as off only for the word it parked on. */
static atomic_uint s_motion_released;
static unsigned s_motion_gen;   /* the power-offs' (input task) */
#if !CONFIG_MUSE_GADGET_BLE_AUDIO
/* The power key's reads (poll_buttons(), under the input task's poll lock:
 * the input task's polls, or a prompt's arming). s_keys_stale: the PMU's key
 * latch holds edges of unknown age until stale_keys_drain() empties it
 * (muse_board_t.keys_stale, a failed read or one too long after the last).
 * s_key_read_us: when the last complete read (read, and cleared) began;
 * 0: none yet. s_stale_release_sent: a release reported since it went
 * stale. s_keys_stale_asked: keys_stale() (under the input task's poll
 * lock), taken at the next poll that reads the key. The BLE profiles' queued
 * reader has its own (key_poll). */
static bool s_keys_stale, s_stale_release_sent;
static atomic_bool s_keys_stale_asked;
static int64_t s_key_read_us;
/* The PMU's hold-to-off follows the power key (key_hold_sync()):
 * s_hold_wanted, off while PWR is down (a talk can outlast it) and on while
 * it's up; s_hold_applied, what the PMU last took: 1 on, 0 off, -1 not known
 * (a write that failed, or none yet). The queued reader has its own
 * (s_key_hold_applied). */
static bool s_hold_wanted = true;
static int s_hold_applied = -1;
#endif
#if MUSE_STACKCHAN_BRIDGE
/* A person's power-off closed the codecs (muse_audio_power): if its cut
 * fails, power_off opens them the same way. Input task. */
static bool s_off_audio;

/* Those codecs open again, as muse_audio opens them, once the audio lock comes
 * within AUDIO_OFF_WAIT_MS; a holder that keeps it longer leaves them for the
 * next try, the input task's next poll (poll_buttons), never holding the
 * input task up past that wait. */
static void audio_reopen(void)
{
    if (s_off_audio && muse_audio_power_within(true, AUDIO_OFF_WAIT_MS)) {
        s_off_audio = false;
    }
}
#endif
static pitch_stall_t s_pitch_stall = {
    .runtime_min = PITCH_MIN,
    .runtime_max = PITCH_MAX,
};

/* -------------------------------------------------------------------------
 * Feetech SCS0009 Serial Bus Servo Driver (with Pitch Stall Protection)
 * ------------------------------------------------------------------------- */

static int clamp_int(int val, int min_val, int max_val)
{
    return val < min_val ? min_val : (val > max_val ? max_val : val);
}

static void scs_uart_init(void)
{
    const uart_config_t uart_cfg = {
        .baud_rate = SCS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(SCS_UART_NUM, 256, 256, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "UART driver install failed: %s", esp_err_to_name(err));
        return;
    }

    err = uart_param_config(SCS_UART_NUM, &uart_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART param config failed: %s", esp_err_to_name(err));
        uart_driver_delete(SCS_UART_NUM);
        return;
    }

    err = uart_set_pin(SCS_UART_NUM, SCS_TX_PIN, SCS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART set pin failed: %s", esp_err_to_name(err));
        uart_driver_delete(SCS_UART_NUM);
        return;
    }

    s_servos_ready = true;
    ESP_LOGI(TAG, "Servos UART1 initialized on TX=%d, RX=%d @ %d baud", SCS_TX_PIN, SCS_RX_PIN, SCS_BAUD_RATE);
}

/* Every goal position goes out here, and each servo's stays inside its fixed
 * window whoever asked for it: the head never reaches the base. */
static void scs_write_pos(uint8_t id, uint16_t pos, uint16_t time, uint16_t speed)
{
    if (!s_servos_ready) {
        return;
    }
    if (id == SERVO_ID_PITCH) {
        pos = (uint16_t)clamp_int(pos, PITCH_MIN, PITCH_MAX);
    } else if (id == SERVO_ID_YAW) {
        pos = (uint16_t)clamp_int(pos, YAW_MIN, YAW_MAX);
    }

    uint8_t buf[13];
    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = 9;   /* Length: 6 data bytes + 1 MemAddr + 1 Fun + 1 Checksum */
    buf[4] = SCS_INST_WRITE;
    buf[5] = SCSCL_GOAL_POSITION_L;
    buf[6] = (uint8_t)((pos >> 8) & 0xFF);
    buf[7] = (uint8_t)(pos & 0xFF);
    buf[8] = (uint8_t)((time >> 8) & 0xFF);
    buf[9] = (uint8_t)(time & 0xFF);
    buf[10] = (uint8_t)((speed >> 8) & 0xFF);
    buf[11] = (uint8_t)(speed & 0xFF);

    uint8_t sum = 0;
    for (int i = 2; i <= 11; i++) {
        sum += buf[i];
    }
    buf[12] = (uint8_t)(~sum);

    uart_write_bytes(SCS_UART_NUM, (const char *)buf, sizeof(buf));
}

/* True once the UART took the whole frame (not that it has left, nor that the servo took it). */
static bool scs_set_torque(uint8_t id, bool enable)
{
    if (!s_servos_ready) {
        return false;
    }

    uint8_t buf[8];
    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = 4;   /* Length */
    buf[4] = SCS_INST_WRITE;
    buf[5] = SCSCL_TORQUE_ENABLE;
    buf[6] = enable ? 1 : 0;
    buf[7] = (uint8_t)(~(id + 4 + SCS_INST_WRITE + SCSCL_TORQUE_ENABLE + (enable ? 1 : 0)));

    return uart_write_bytes(SCS_UART_NUM, (const char *)buf, sizeof(buf)) == (int)sizeof(buf);
}

/* Read SCSCL feedback registers 56..70 (position, load, current). Returns true on valid reply. */
static bool scs_read_feedback(uint8_t id, int *pos_out, int *load_abs_out, int *current_abs_out)
{
    if (!s_servos_ready || !s_py32_dev) {
        return false;
    }

    uint8_t req[8];
    req[0] = 0xFF;
    req[1] = 0xFF;
    req[2] = id;
    req[3] = 4;
    req[4] = SCS_INST_READ;
    req[5] = SCSCL_PRESENT_POS_L;
    req[6] = SCSCL_FEEDBACK_LEN;
    req[7] = (uint8_t)(~(id + 4 + SCS_INST_READ + SCSCL_PRESENT_POS_L + SCSCL_FEEDBACK_LEN));

    uart_flush_input(SCS_UART_NUM);
    uart_write_bytes(SCS_UART_NUM, (const char *)req, sizeof(req));
    uart_wait_tx_done(SCS_UART_NUM, pdMS_TO_TICKS(10));

    /* Read up to 48 bytes (covers optional 8-byte half-duplex TX echo + 21-byte reply). */
    uint8_t rx[48];
    int total = 0;
    int64_t deadline = esp_timer_get_time() + 12000; /* 12 ms */
    while (total < (int)sizeof(rx) && esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(SCS_UART_NUM, rx + total, sizeof(rx) - total, pdMS_TO_TICKS(2));
        if (n > 0) {
            total += n;
            /* Stop early once a complete status frame is in the buffer. */
            if (total >= 6 + SCSCL_FEEDBACK_LEN) {
                for (int i = 0; i <= total - (6 + SCSCL_FEEDBACK_LEN); i++) {
                    if (rx[i] == 0xFF && rx[i + 1] == 0xFF && rx[i + 2] == id &&
                        rx[i + 3] == SCSCL_FEEDBACK_LEN + 2) {
                        uint8_t sum = 0;
                        for (int k = 2; k < 5 + SCSCL_FEEDBACK_LEN; k++) {
                            sum += rx[i + k];
                        }
                        if ((uint8_t)(~sum) == rx[i + 5 + SCSCL_FEEDBACK_LEN]) {
                            const uint8_t *m = &rx[i + 5];
                            int pos = ((int)m[0] << 8) | m[1];
                            int load = ((int)m[4] << 8) | m[5];
                            int cur = ((int)m[13] << 8) | m[14];
                            if (pos < 0 || pos > 1000) {
                                return false;
                            }
                            *pos_out = pos;
                            *load_abs_out = load & 0x3FF;     /* bit 10 is direction sign */
                            *current_abs_out = cur & 0x7FFF;  /* bit 15 is direction sign */
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}

static void pitch_stall_reset(void)
{
    s_pitch_stall.valid = false;
    s_pitch_stall.last_dir = 0;
    s_pitch_stall.confirm_count = 0;
}

/* Check pitch servo feedback for mechanical stall; returns true if stalled and held in place. */
static bool pitch_check_stall(int target_raw_pos)
{
    int current_pos = 0, load_abs = 0, current_abs = 0;
    /* Only a position inside the fixed window can become a limit, as in the
     * vendor's firmware: the head moved outside it by hand (torque off) is
     * driven back in, not held there. */
    if (!scs_read_feedback(SERVO_ID_PITCH, &current_pos, &load_abs, &current_abs) ||
        current_pos < PITCH_MIN || current_pos > PITCH_MAX) {
        pitch_stall_reset();
        return false;
    }

    int target_delta = target_raw_pos - current_pos;
    if (abs(target_delta) < STALL_MIN_TARGET_DELTA_RAW) {
        pitch_stall_reset();
        return false;
    }

    int dir = target_delta > 0 ? 1 : -1;
    if (s_pitch_stall.valid && dir == s_pitch_stall.last_dir) {
        int pos_delta = abs(current_pos - s_pitch_stall.last_pos);
        bool stuck = pos_delta <= STALL_MAX_POS_DELTA_RAW;
        bool cur_spike = current_abs >= STALL_CURRENT_ABS_THRESH ||
                         (current_abs - s_pitch_stall.last_current_abs) >= STALL_CURRENT_RISE_THRESH;
        bool load_spike = load_abs >= STALL_LOAD_ABS_THRESH ||
                          (load_abs - s_pitch_stall.last_load_abs) >= STALL_LOAD_RISE_THRESH;
        if (stuck && (cur_spike || load_spike)) {
            s_pitch_stall.confirm_count++;
        } else if (pos_delta > STALL_MAX_POS_DELTA_RAW) {
            s_pitch_stall.confirm_count = 0;
        }
    } else {
        s_pitch_stall.confirm_count = 0;
    }

    s_pitch_stall.last_pos = current_pos;
    s_pitch_stall.last_current_abs = current_abs;
    s_pitch_stall.last_load_abs = load_abs;
    s_pitch_stall.last_dir = dir;
    s_pitch_stall.valid = true;

    if (s_pitch_stall.confirm_count < STALL_CONFIRM_SAMPLES) {
        return false;
    }

    if (dir > 0 && current_pos < s_pitch_stall.runtime_max) {
        s_pitch_stall.runtime_max = current_pos;
    } else if (dir < 0 && current_pos > s_pitch_stall.runtime_min) {
        s_pitch_stall.runtime_min = current_pos;
    }
    pitch_stall_reset();
    scs_write_pos(SERVO_ID_PITCH, (uint16_t)current_pos, 20, 0);
    ESP_LOGW(TAG, "Pitch stall detected at raw=%d (dir=%d, cur=%d, load=%d); clamped to [%d, %d]",
             current_pos, dir, current_abs, load_abs,
             s_pitch_stall.runtime_min, s_pitch_stall.runtime_max);
    return true;
}

/* -------------------------------------------------------------------------
 * PY32L020 Base IO Expander & WS2812C LED Driver
 * ------------------------------------------------------------------------- */

static esp_err_t py32_write_reg(uint8_t reg, const uint8_t *data, size_t len)
{
    if (!s_py32_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t buf[68];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_NO_MEM;
    }
    buf[0] = reg;
    memcpy(buf + 1, data, len);
    return i2c_master_transmit(s_py32_dev, buf, len + 1, 50);
}

static esp_err_t py32_write_reg8(uint8_t reg, uint8_t val)
{
    return py32_write_reg(reg, &val, 1);
}

static bool py32_read_reg8(uint8_t reg, uint8_t *val_out)
{
    if (!s_py32_dev) {
        return false;
    }
    return i2c_master_transmit_receive(s_py32_dev, &reg, 1, val_out, 1, 50) == ESP_OK;
}

static void py32_set_bit(uint8_t reg, uint8_t mask, bool high)
{
    uint8_t val = 0;
    if (!py32_read_reg8(reg, &val)) {
        val = 0;
    }
    if (high) {
        val |= mask;
    } else {
        val &= (uint8_t)(~mask);
    }
    py32_write_reg8(reg, val);
}

static void stackchan_set_leds_rgb(uint8_t r, uint8_t g, uint8_t b);

static void py32_init(i2c_master_bus_handle_t bus)
{
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PY32_I2C_ADDR,
        .scl_speed_hz = 100000,
    };

    if (i2c_master_bus_add_device(bus, &dev_cfg, &s_py32_dev) != ESP_OK) {
        ESP_LOGW(TAG, "PY32 base IO expander add device failed");
        s_py32_dev = NULL;
        return;
    }

    /* PY32 MCU on the robot base may boot slowly; retry version read for ~1.2 s (as M5Stack does). */
    uint8_t version = 0;
    bool found = false;
    int64_t deadline = esp_timer_get_time() + (int64_t)PY32_BOOT_TIMEOUT_MS * 1000;
    while (true) {
        if (py32_read_reg8(PY32_REG_VERSION, &version) && version != 0x00 && version != 0xFF) {
            found = true;
            break;
        }
        if (esp_timer_get_time() >= deadline) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(PY32_BOOT_RETRY_MS));
    }

    if (!found) {
        ESP_LOGI(TAG, "PY32 base not responding at 0x%02X after %d ms (standalone CoreS3)",
                 PY32_I2C_ADDR, PY32_BOOT_TIMEOUT_MS);
        i2c_master_bus_rm_device(s_py32_dev);
        s_py32_dev = NULL;
        return;
    }

    /* Configure Pin 0 (VM_EN - Servo motor power) as output, pull-up, High */
    py32_set_bit(PY32_REG_GPIO_M_L, 0x01, true);   /* Pin 0 output */
    py32_set_bit(PY32_REG_GPIO_PU_L, 0x01, true);  /* Pull-up */
    py32_set_bit(PY32_REG_GPIO_O_L, 0x01, true);   /* High -> enable servo power */
    vTaskDelay(pdMS_TO_TICKS(200));

    /* Configure Pin 13 (RGB LED) as output, pull-up, push-pull */
    py32_set_bit(PY32_REG_GPIO_M_H, 0x20, true);   /* Pin 13 (bit 5 of high reg) */
    py32_set_bit(PY32_REG_GPIO_PU_H, 0x20, true);
    py32_set_bit(PY32_REG_GPIO_DRV_H, 0x20, false);/* Push-pull */

    /* Set LED count to 12 and clear */
    py32_write_reg8(PY32_REG_LED_CFG, PY32_LED_COUNT & 0x3F);
    vTaskDelay(pdMS_TO_TICKS(50));
    stackchan_set_leds_rgb(0, 0, 0);

    ESP_LOGI(TAG, "PY32 base IO expander initialized (ver=0x%02X, servo power on, 12 LEDs ready)", version);
}

static void stackchan_set_leds_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_py32_dev) {
        return;
    }
    /* Convert RGB888 to RGB565 */
    uint16_t c565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
    uint8_t ram[PY32_LED_COUNT * 2];
    for (int i = 0; i < PY32_LED_COUNT; i++) {
        ram[i * 2] = (uint8_t)(c565 & 0xFF);
        ram[i * 2 + 1] = (uint8_t)((c565 >> 8) & 0xFF);
    }
    py32_write_reg(PY32_REG_LED_RAM_START, ram, sizeof(ram));
    /* Trigger refresh: bit 6 of REG_LED_CFG */
    py32_write_reg8(PY32_REG_LED_CFG, (PY32_LED_COUNT & 0x3F) | (1 << 6));
}

/* Between the motion task's writes: parked while a power-off holds the servo
 * bus and the LEDs (s_motion_req). It acknowledges each request word it loads
 * and goes on only once the word is 0. Returns the last word it parked on;
 * 0: it didn't park. */
static unsigned motion_park(void)
{
    unsigned req = atomic_load(&s_motion_req), parked = 0;
    while (req) {
        parked = req;
        atomic_store(&s_motion_ack, req);   /* this word, the one it parks on */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   /* the power-off writes now; it wakes us if it fails */
        req = atomic_load(&s_motion_req);
    }
    return parked;
}

/* -------------------------------------------------------------------------
 * Background Motion & Expressive State Animation Task
 * ------------------------------------------------------------------------- */

/* Torque off on both servos and the LEDs off, for a conversation the
 * microphone listens through: true once the UART took both torque frames
 * whole and sent them (SCS_TX_DONE_MS at most). That's the bus, not a reading
 * of where the servos are or whether they took it. */
static bool servos_quiet(void)
{
    bool sent = scs_set_torque(SERVO_ID_YAW, false);
    sent = scs_set_torque(SERVO_ID_PITCH, false) && sent;
    stackchan_set_leds_rgb(0, 0, 0);
    return sent && uart_wait_tx_done(SCS_UART_NUM, pdMS_TO_TICKS(SCS_TX_DONE_MS)) == ESP_OK;
}

/* One normal actuator writer. An owner's call takes motion out of the
 * mode-derived patterns; an unproven call-view report cannot move torque. */
static bool stackchan_conversation_quiet(void)
{
    bool quiet = false;
#if CONFIG_MUSE_GADGET_BLE_LIVE_CALL
    quiet = muse_call_owner_active();
#endif
#if CONFIG_MUSE_HANDSFREE_VAD
    quiet = quiet || muse_handsfree_enabled();
#endif
    return quiet;
}

static void stackchan_motion_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Stack-Chan motion & LED task started (power-save enabled)");

    /* Center only on an ordinary awake startup, never late into a call,
     * hands-free opt-in or shutdown that began while the 300 ms elapsed. */
    vTaskDelay(pdMS_TO_TICKS(300));
    bool torque_active = false;
    bool quiet = false;   /* controller torque may survive an ESP reset: not established yet */
    if (!atomic_load(&s_motion_req) && !muse_state_asleep() && muse_state_mode(NULL) != MUSE_MODE_OFF &&
        !stackchan_conversation_quiet()) {
        scs_set_torque(SERVO_ID_YAW, true);
        scs_set_torque(SERVO_ID_PITCH, true);
        scs_write_pos(SERVO_ID_YAW, YAW_CENTER, 60, 0);
        scs_write_pos(SERVO_ID_PITCH, PITCH_CENTER, 60, 0);
        stackchan_set_leds_rgb(0, 30, 45);
        torque_active = true;
        quiet = false;
    }

    uint32_t tick = 0;
    muse_mode_t prev_mode = MUSE_MODE_BOOT;
    uint32_t idle_settle_ticks = 0;
    bool quiet_sent = false;   /* this conversation's torque-off went out (servos_quiet), nothing written since */
    bool low_pct = false;   /* the last percentage's verdict (20 % or less), kept across a reading without one */

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(40)); /* 25 Hz loop */
        unsigned parked = motion_park();
        if (parked && atomic_load(&s_motion_released) == parked) {
            quiet = true;   /* the power-off released torque and turned the LEDs off */
            torque_active = false;
        }   /* else nothing was written for it: the task's own state stands */
        if (parked) {
            quiet_sent = false;   /* a power-off held the bus: a conversation sends its own torque-off again */
        }
        tick++;

        float secs_in_mode = 0.0f;
        muse_mode_t mode = muse_state_mode(&secs_in_mode);

        /* Check battery power on every loop, asleep or not, so a low percentage read while the screen is
         * dark still keeps torque off when it wakes. */
        muse_power_t power = muse_state_power();
        bool on_battery = !power.usb;
        if (!on_battery || power.battery_pct >= 0) {
            low_pct = on_battery && power.battery_pct <= 20;
        }   /* else no percentage (the gauge off, or its control unread): the last one's verdict stands */

        /* Asleep (the screen dark) or powered off: torque and LEDs off once,
         * then no servo or LED writes until it wakes. */
        if (mode == MUSE_MODE_OFF || muse_state_asleep()) {
            if (!quiet) {
                scs_set_torque(SERVO_ID_YAW, false);
                scs_set_torque(SERVO_ID_PITCH, false);
                stackchan_set_leds_rgb(0, 0, 0);
                pitch_stall_reset();
                torque_active = false;
                quiet = true;
            }
            continue;
        }
        /* Call ownership and hands-free opt-in both override all idle,
         * listening/thinking/speaking goals. Never center on call entry. The
         * microphone counts the head as quiet only once the torque-off went
         * out (sent again each loop until it does) or the servos' power is
         * off (s_base_off). */
        if (stackchan_conversation_quiet()) {
            if (!quiet_sent) {
                quiet_sent = s_base_off || servos_quiet();
                pitch_stall_reset();
                torque_active = false;
                quiet = true;
            }
            idle_settle_ticks = 0;
#if CONFIG_MUSE_HANDSFREE_VAD
            muse_handsfree_motion_quiet(quiet_sent);
#endif
            continue;
        }
        quiet_sent = false;
#if CONFIG_MUSE_HANDSFREE_VAD
        muse_handsfree_motion_quiet(false);
#endif
        bool woke = quiet;   /* as on a mode change: the mode takes torque back */
        quiet = false;
        float level = muse_state_level();
        float t = (float)(esp_timer_get_time() % 31415926) / 1000000.0f;

        bool low_battery = on_battery && (low_pct || (power.battery_mv > 0 && power.battery_mv <= 3500));

        /* Low battery safety guard: release servo torque and turn off LEDs to protect battery cell */
        if (low_battery && torque_active) {
            ESP_LOGW(TAG, "Battery LOW (%d%%, %d mV): releasing servo torque",
                     power.battery_pct, power.battery_mv);
            scs_set_torque(SERVO_ID_YAW, false);
            scs_set_torque(SERVO_ID_PITCH, false);
            stackchan_set_leds_rgb(0, 0, 0);
            pitch_stall_reset();
            torque_active = false;
        }

        if (mode != prev_mode || woke) {
            ESP_LOGD(TAG, "Mode changed: %d -> %d", prev_mode, mode);

            /* Re-enable torque when leaving idle into an active state */
            if (mode != MUSE_MODE_IDLE && mode != MUSE_MODE_OFF && !low_battery) {
                if (!torque_active) {
                    scs_set_torque(SERVO_ID_YAW, true);
                    scs_set_torque(SERVO_ID_PITCH, true);
                    pitch_stall_reset();
                    torque_active = true;
                }
            }
            idle_settle_ticks = 0;
            prev_mode = mode;
        }

        int target_yaw = YAW_CENTER;
        int target_pitch = PITCH_CENTER;

        switch (mode) {
        case MUSE_MODE_BOOT: {
            target_yaw = YAW_CENTER;
            target_pitch = PITCH_CENTER;
            float pulse = 0.5f + 0.5f * sinf(t * 4.0f);
            stackchan_set_leds_rgb((uint8_t)(40 * pulse), (uint8_t)(30 * pulse), (uint8_t)(5 * pulse));
            break;
        }

        case MUSE_MODE_IDLE: {
            target_pitch = PITCH_CENTER;
            target_yaw = YAW_CENTER;
            bool settle = false;   /* this loop ends the settle */
            if (idle_settle_ticks <= IDLE_SETTLE_LOOPS) {
                settle = ++idle_settle_ticks > IDLE_SETTLE_LOOPS;   /* it stops one past the settle: no wrap */
            }

            /* Settled in center after IDLE_SETTLE_LOOPS (~1.4s): release servo torque if it's on (saves ~500mA!)
             * and turn off the LEDs once either way. The head then stays still until the mode leaves idle. */
            if (idle_settle_ticks > IDLE_SETTLE_LOOPS && torque_active) {
                scs_set_torque(SERVO_ID_YAW, false);
                scs_set_torque(SERVO_ID_PITCH, false);
                pitch_stall_reset();
                torque_active = false;
            }
            if (settle) {
                stackchan_set_leds_rgb(0, 0, 0); /* LEDs off in idle saves ~80mA */
            }
            break;
        }

        case MUSE_MODE_LISTENING: {
            if (low_battery) {
                stackchan_set_leds_rgb(0, 0, 0);
                break;
            }
            /* Attentive posture: tilt head slightly up towards user (higher raw = tilt up) */
            float attentive_nod = sinf(t * 2.5f) * 6.0f;
            target_pitch = PITCH_CENTER + 25 + (int)attentive_nod;
            target_yaw = YAW_CENTER;

            /* Soft glowing blue LEDs indicating active listening */
            float pulse = 0.6f + 0.4f * sinf(t * 3.5f);
            stackchan_set_leds_rgb(0, (uint8_t)(25 * pulse), (uint8_t)(90 * pulse));
            break;
        }

        case MUSE_MODE_THINKING: {
            if (low_battery) {
                stackchan_set_leds_rgb(0, 0, 0);
                break;
            }
            /* Curious tilted posture while reasoning / thinking */
            float tilt = sinf(t * 2.8f) * 25.0f;
            float nod = cosf(t * 2.8f) * 12.0f;
            target_yaw = YAW_CENTER + (int)tilt;
            target_pitch = PITCH_CENTER + 20 + (int)nod;

            /* Soft purple / magenta shimmer */
            float pulse = 0.5f + 0.5f * sinf(t * 4.0f);
            stackchan_set_leds_rgb((uint8_t)(70 * pulse), (uint8_t)(15 * pulse), (uint8_t)(75 * pulse));
            break;
        }

        case MUSE_MODE_SPEAKING: {
            if (low_battery) {
                stackchan_set_leds_rgb(0, 0, 0);
                break;
            }
            /* Expressive conversational micro-movements synced with voice level */
            float nod = sinf(t * 7.5f) * (10.0f + 22.0f * level);
            float tilt = sinf(t * 3.2f) * (12.0f + 28.0f * level);
            target_pitch = PITCH_CENTER + 10 + (int)nod;
            target_yaw = YAW_CENTER + (int)tilt;

            /* Cheerful friendly turquoise LEDs reacting to speech level */
            uint8_t brightness = (uint8_t)(35 + 75.0f * level);
            stackchan_set_leds_rgb(0, brightness, (uint8_t)(brightness * 0.75f));
            break;
        }

        default:
            target_yaw = YAW_CENTER;
            target_pitch = PITCH_CENTER;
            stackchan_set_leds_rgb(0, 0, 0);
            break;
        }

        /* Apply safety clamps (including runtime pitch stall limits) */
        target_yaw = clamp_int(target_yaw, YAW_MIN, YAW_MAX);
        target_pitch = clamp_int(target_pitch, s_pitch_stall.runtime_min, s_pitch_stall.runtime_max);

        /* Update servo positions smoothly only when torque is active and not low battery */
        if (torque_active && !low_battery && (tick % 2 == 0)) {
            scs_write_pos(SERVO_ID_YAW, (uint16_t)target_yaw, 35, 0);
            if (!pitch_check_stall(target_pitch)) {
                scs_write_pos(SERVO_ID_PITCH, (uint16_t)target_pitch, 35, 0);
            }
        }
    }
}

/* -------------------------------------------------------------------------
 * Muse Board Interface Implementation
 * ------------------------------------------------------------------------- */

#if CONFIG_MUSE_GADGET_BLE_AUDIO
/* PWR only reaches the AXP2101, as a latch of its edges: no time of their
 * own, and no level the ESP can read. The boot-guard watcher and the input
 * task share the latch: a SAFE-key read must not steal a talk press. GPIO0
 * is the audio MCLK, never a raw recovery button on this board. Pairing and
 * update prompts take no PWR press as consent (pairing_on_screen, below). */
#define KEY_PENDING_CAP 16
#define KEY_FRESH_US ((int64_t)KEY_FRESH_MS * 1000)
static SemaphoreHandle_t s_key_lock;
static atomic_bool s_key_down, s_key_known, s_key_fault, s_key_stale_asked;
static atomic_uint s_key_seen_ms;   /* when a read of the latch last succeeded (ms since start-up) */
static struct { unsigned edge; int64_t at_us; } s_key_pending[KEY_PENDING_CAP];
static unsigned s_key_head, s_key_count;
/* With the key lock, the input task's side: s_key_input_down, a press it was
 * given is down; s_key_overflow, it takes no press until a lone release is
 * read; s_key_release_needed, it's owed a release. They never change what
 * the SAFE watcher reads. */
static bool s_key_input_down, s_key_overflow, s_key_release_needed;
/* With the key lock. s_key_witnessed: s_key_down is the key's level, shown by
 * a single edge read since start-up (initialization clears the latch, so a
 * key held through it reads as up until it's let go); s_key_known: that, and
 * a read succeeded within KEY_FRESH_MS (a read that fails, or can't take the
 * lock, leaves the latch for the next one: the level stands that long, then
 * is unknown).
 * s_key_stale: the latch's edges are of unknown age (keys_stale, a failed
 * read or clear, or a read too long after the last complete one) until it
 * reads empty. s_key_read_us: when the last complete read (read, and
 * cleared) began, or the drain's empty readback; 0: none yet.
 * s_key_consumed_us: the input task's last read; the watcher queues edges
 * only while that's recent (no input task in SAFE or before it starts, and
 * a press waiting longer would be dropped anyway). */
static bool s_key_witnessed, s_key_stale;
static int64_t s_key_read_us, s_key_consumed_us;
/* With the key lock: what the PMU's hold-to-off last took (key_level), 1 on,
 * 0 off, -1 not known (a write that failed). */
static int s_key_hold_applied = -1;

static esp_err_t key_init(void)
{
    if (s_pmu) {
        return ESP_OK;
    }
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "i2c init");
    s_key_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_key_lock, ESP_ERR_NO_MEM, TAG, "power-key lock");
    esp_err_t err = muse_pmu_init(bsp_i2c_get_handle(), true);
    /* Initial policy precedes readiness. Later changes hold the key lock. */
    if (err == ESP_OK) {
        err = muse_pmu_set_key_shutdown(true);
    }
    if (err != ESP_OK) {
        vSemaphoreDelete(s_key_lock);
        s_key_lock = NULL;
        return err;
    }
    s_key_hold_applied = 1;
    s_pmu = true;
    return ESP_OK;
}

/* An unknown observation: the queue goes, an input press still down is owed
 * its release, and no press counts until a lone release is read. */
static void key_discard(void)
{
    s_key_head = s_key_count = 0;
    s_key_release_needed = s_key_input_down;
    s_key_overflow = true;
}

/* The latch's edges are of unknown age: the queue goes, and no press counts
 * until it drains (key_drain). An input press still down is owed its release
 * unless the key is known held, and whenever its release was seen, queued or
 * in this read (seen: what the read latched; 0 for none), or is already owed
 * (one the watcher read and couldn't queue): a press latched after that
 * release leaves PWR down, and is none. */
static void key_stale_begin(unsigned seen)
{
    bool released = seen & MUSE_PMU_KEY_RELEASE;
    for (unsigned i = 0; i < s_key_count; i++) {
        released |= s_key_pending[(s_key_head + i) % KEY_PENDING_CAP].edge == MUSE_BTN_TALK_RELEASE;
    }
    s_key_head = s_key_count = 0;
    s_key_release_needed = s_key_input_down && (s_key_release_needed || released ||
                                                !(s_key_witnessed && atomic_load(&s_key_down)));
    s_key_stale = true;
}

/* since: the start of the last complete read before the one that saw edge,
 * the earliest it can have happened. */
static void key_enqueue(unsigned edge, int64_t since)
{
    if (s_key_overflow) {
        return;
    }
    if (s_key_count == KEY_PENDING_CAP) {
        key_discard();
        ESP_LOGW(TAG, "power-key input overflow: waiting for release");
        return;
    }
    unsigned tail = (s_key_head + s_key_count) % KEY_PENDING_CAP;
    s_key_pending[tail].edge = edge;
    s_key_pending[tail].at_us = since;
    s_key_count++;
}

/* A read's edges move the key's level and the PMU's hold-off (its long-press
 * power-off stays off while the key is down). A press and a release latched
 * together are one of each, in the order the level before them implies (the
 * reads are far quicker than a press): the level stays, unknown if it was;
 * but with a short press latched too, the key was let go and clicked
 * (muse_pmu_key_order's rule): it ends up. The hold-off is written at each
 * edge, and a write that failed is tried again at every read after, an empty
 * one's too, until one succeeds (s_key_hold_applied); no edge comes of it. */
static void key_level(unsigned key)
{
    bool press = key & MUSE_PMU_KEY_PRESS, release = key & MUSE_PMU_KEY_RELEASE;
    if (press != release) {
        atomic_store(&s_key_down, press);
        s_key_witnessed = true;
    } else if (press && (key & MUSE_PMU_KEY_CLICK)) {
        atomic_store(&s_key_down, false);
    }
    int want = !atomic_load(&s_key_down);
    if (press || release || s_key_hold_applied != want) {
        s_key_hold_applied = muse_pmu_set_key_shutdown(want) == ESP_OK ? want : -1;
    }
}

/* The stale latch: a complete read (read and cleared), then a complete read
 * that finds it empty, which starts the next fresh read's window; until both
 * succeed it stays stale and no press is reported. What each read saw moves
 * the level as any edge does, its clear failed or not, and a release among
 * them ends an input press still down, even with PWR down again after it;
 * but a press among them is none: the key goes up and down again for the
 * next one. Returns whether the latch was read. */
static bool key_drain(void)
{
    unsigned key = 0, again = 0;
    int64_t at = 0;
    esp_err_t err = muse_pmu_poll_key_witnessed(&key, NULL);
    bool read = err == ESP_OK || key;
    key_level(key);
    if (err == ESP_OK) {
        at = esp_timer_get_time();
        err = muse_pmu_poll_key_witnessed(&again, NULL);
        key_level(again);
        if (err == ESP_OK && again) {
            err = ESP_ERR_INVALID_STATE;   /* latched since the first read: not empty yet */
        }
    }
    if (((key | again) & MUSE_PMU_KEY_RELEASE) && s_key_input_down) {
        s_key_release_needed = true;
    }
    if (err == ESP_OK) {
        s_key_stale = false;
        s_key_read_us = at;
    }
    return read;
}

/* One read of the latch; consume: the input task's, which takes the next
 * edge. Only with the key lock: the watcher reads it too. */
static unsigned key_poll(bool consume)
{
    if (!s_pmu) {
        atomic_store(&s_key_known, false);
        return 0;
    }
    if (xSemaphoreTake(s_key_lock, pdMS_TO_TICKS(60)) != pdTRUE) {
        atomic_store(&s_key_fault, true);   /* discard only once the lock is ours */
        uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (ms - atomic_load(&s_key_seen_ms) > KEY_FRESH_MS) {
            atomic_store(&s_key_known, false);
        }
        return 0;
    }
    if (atomic_exchange(&s_key_fault, false)) {
        key_discard();
    }
    if (atomic_exchange(&s_key_stale_asked, false)) {
        key_stale_begin(0);
    }
    int64_t now = esp_timer_get_time();
    if (consume) {
        s_key_consumed_us = now;
    }
    bool queue = s_key_consumed_us && now - s_key_consumed_us <= KEY_FRESH_US;
    unsigned key = 0;
    bool read;
    esp_err_t err = ESP_OK;
    if (s_key_stale) {
        read = key_drain();
    } else if ((err = muse_pmu_poll_key_witnessed(&key, NULL)) != ESP_OK || !s_key_read_us ||
               esp_timer_get_time() - s_key_read_us > KEY_FRESH_US) {
        /* A failed read or clear, or edges that may be older than a press may
         * be (the first read since start-up, or one too long after the last
         * complete one): drained first, so none of them counts as a press. */
        read = err == ESP_OK || key;
        key_level(key);
        key_stale_begin(key);
    } else {
        /* Its edges began after the last complete read did: that's how old
         * they may be, however late they're reported. */
        int64_t since = s_key_read_us;
        read = true;
        s_key_read_us = now;
        bool press = key & MUSE_PMU_KEY_PRESS, release = key & MUSE_PMU_KEY_RELEASE;
        if (queue && press && release) {
            /* One chronological edge per poll; never infer order from a
             * rejected input press. Down, with a short press latched: let go
             * and clicked, so the click's release follows (key_level). */
            bool down = atomic_load(&s_key_down);
            key_enqueue(down ? MUSE_BTN_TALK_RELEASE : MUSE_BTN_TALK_PRESS, since);
            key_enqueue(down ? MUSE_BTN_TALK_PRESS : MUSE_BTN_TALK_RELEASE, since);
            if (down && (key & MUSE_PMU_KEY_CLICK)) {
                key_enqueue(MUSE_BTN_TALK_RELEASE, since);
            }
        } else if (queue && (press || release)) {
            key_enqueue(press ? MUSE_BTN_TALK_PRESS : MUSE_BTN_TALK_RELEASE, since);
        }
        if (!queue && release && s_key_input_down) {
            /* A release the watcher read and couldn't queue (the input task late): the input's press still ends,
             * once, whatever the level does after it (a new press it couldn't queue is none). */
            s_key_release_needed = true;
        }
        key_level(key);
        /* A combined latch is not an unambiguous release after a fault. */
        if (s_key_overflow && release && !press) {
            s_key_overflow = false;
        }
    }
    uint32_t ms = (uint32_t)(now / 1000);
    if (read) {
        atomic_store(&s_key_seen_ms, ms);
    }
    atomic_store(&s_key_known, s_key_witnessed && ms - atomic_load(&s_key_seen_ms) <= KEY_FRESH_MS);
    if (consume && s_key_input_down && !s_key_count && s_key_witnessed && !atomic_load(&s_key_down)) {
        s_key_release_needed = true;   /* let go while no edge was queued for it (a watcher's read) */
    }
    unsigned edges = 0;
    if (consume && s_key_release_needed) {
        s_key_release_needed = false;
        s_key_input_down = false;
        edges = MUSE_BTN_TALK_RELEASE;
    } else if (consume && !s_key_overflow && !s_key_stale && s_key_count) {
        unsigned edge = s_key_pending[s_key_head].edge;
        /* Read after every blocking PMU call above (the read, its clear, the
         * hold-off): the press's age as it would be reported. */
        int64_t at = s_key_pending[s_key_head].at_us, t = esp_timer_get_time();
        if (edge == MUSE_BTN_TALK_PRESS && (at <= 0 || at > t || t - at > KEY_FRESH_US)) {
            /* It may have begun more than KEY_FRESH_MS ago: no press, and the
             * latch drains first. A press the key let go of still ends. */
            key_stale_begin(0);
            if (s_key_release_needed) {
                s_key_release_needed = false;
                s_key_input_down = false;
                edges = MUSE_BTN_TALK_RELEASE;
            }
        } else {
            s_key_head = (s_key_head + 1) % KEY_PENDING_CAP;
            s_key_count--;
            edges = edge;
            s_key_input_down = edge == MUSE_BTN_TALK_PRESS;
        }
    }
    xSemaphoreGive(s_key_lock);
    return edges;
}

/* The boot guard's SAFE key: the level the last single edge showed, whatever
 * the input task's side drops or waits for. A key held since before start-up
 * reads as not down until it's let go and pressed again (the guard counts a
 * press only after the key was seen up). */
static bool safe_key(void)
{
    (void)key_poll(false);
    return atomic_load(&s_key_known) && atomic_load(&s_key_down);
}

/* The base's servo power (PY32 output 0) off, read back off: in SAFE, and in
 * a boot with no servo writer. ESP_ERR_NOT_FOUND: no base answered. */
static esp_err_t base_power_off(void)
{
    /* Independent of the PMU/key lock: either can fail while the base still
     * holds torque. Never call py32_init here (it enables motor power). */
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "base i2c");
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    esp_err_t err;
    int64_t deadline = esp_timer_get_time() + (int64_t)PY32_BOOT_TIMEOUT_MS * 1000;
    for (;;) {
        err = i2c_master_probe(bus, PY32_I2C_ADDR, 50);
        if (err == ESP_OK) {
            break;
        }
        if (esp_timer_get_time() >= deadline) {
            return err;   /* absence is reported only after the base's readiness window */
        }
        vTaskDelay(pdMS_TO_TICKS(PY32_BOOT_RETRY_MS));
    }
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PY32_I2C_ADDR,
        .scl_speed_hz = 100000,
    };
    i2c_master_dev_handle_t base = NULL;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &cfg, &base), TAG, "base");
    for (unsigned attempt = 0; attempt < 3; attempt++) {
        uint8_t reg = PY32_REG_GPIO_O_L, value, after;
        err = i2c_master_transmit_receive(base, &reg, 1, &value, 1, 50);
        if (err == ESP_OK) {
            uint8_t off[] = { reg, (uint8_t)(value & ~0x01u) };
            err = i2c_master_transmit(base, off, sizeof(off), 50);
            if (err == ESP_OK) {
                err = i2c_master_transmit_receive(base, &reg, 1, &after, 1, 50);
                if (err == ESP_OK && !(after & 0x01u)) {
                    i2c_master_bus_rm_device(base);
                    ESP_LOGI(TAG, "servo power off, read back");
                    return ESP_OK;
                }
                if (err == ESP_OK) {
                    err = ESP_FAIL;   /* it acknowledged the write but stayed on */
                }
            }
        }
        if (attempt < 2) {
            vTaskDelay(pdMS_TO_TICKS(25));
        }
    }
    i2c_master_bus_rm_device(base);
    return err;
}

static esp_err_t safe_early(void)
{
    esp_err_t err = base_power_off();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SAFE servo power-off unverified: %s", esp_err_to_name(err));
    }
    return err == ESP_ERR_NOT_FOUND ? ESP_OK : err;
}

static esp_err_t safe_init(void)
{
    esp_err_t key_err = key_init();
    esp_err_t base_err = base_power_off();   /* attempted even when the key failed */
    if (key_err != ESP_OK) {
        ESP_LOGW(TAG, "SAFE power key unavailable: %s", esp_err_to_name(key_err));
    }
    if (base_err == ESP_ERR_NOT_FOUND) {
        ESP_LOGW(TAG, "SAFE base not detected: servo power-off unverified");
    } else if (base_err != ESP_OK) {
        ESP_LOGW(TAG, "SAFE servo power-off unverified: %s", esp_err_to_name(base_err));
    }
    if (key_err != ESP_OK) {
        return key_err;
    }
    return base_err == ESP_ERR_NOT_FOUND ? ESP_OK : base_err;
}
#endif
#if !CONFIG_MUSE_GADGET_BLE_AUDIO
static void key_hold_sync(void);
#endif

static esp_err_t init(void)
{
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "i2c init");

    /* Initialize AXP2101 PMU first for power sensing and power key */
#if CONFIG_MUSE_GADGET_BLE_AUDIO
    esp_err_t err = key_init();
#else
    esp_err_t err = muse_pmu_init(bsp_i2c_get_handle(), true);
#endif
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PMU unavailable (%s): no talk button or battery status", esp_err_to_name(err));
    } else {
        s_pmu = true;
#if !CONFIG_MUSE_GADGET_BLE_AUDIO
        key_hold_sync();   /* the hold-to-off on (PWR up); a write that fails is tried again from the first read */
#endif
    }

    /* Initialize PY32L020 Base IO Expander & WS2812C LEDs (with boot retry) */
    py32_init(bsp_i2c_get_handle());

    /* Initialize Servos UART (1 Mbps, GPIO 6 TX / GPIO 7 RX) */
    scs_uart_init();

    /* Spawn background motion & LED task */
    BaseType_t res = xTaskCreateWithCaps(stackchan_motion_task, "stk_act", 4096, NULL, 2, &s_motion_task, MUSE_BIG_CAPS);
    if (res != pdPASS) {
        res = xTaskCreate(stackchan_motion_task, "stk_act", 4096, NULL, 2, &s_motion_task);
        if (res != pdPASS) {
            ESP_LOGW(TAG, "Failed to create Stack-Chan motion task");
        }
    }
#if CONFIG_MUSE_GADGET_BLE_AUDIO
    if (!s_motion_task || !s_servos_ready) {
        /* Nothing writes the servo bus this boot: the servos' power goes, as
         * in SAFE. The head counts as quiet once that reads back off, or when
         * no base answers its probe within the readiness window: no reply is
         * taken as no base. That is an assumption, not a reading or an
         * interlock: a base that never answers looks the same. */
        esp_err_t off = base_power_off();
        s_base_off = off == ESP_OK || off == ESP_ERR_NOT_FOUND;
        if (!s_base_off) {
            ESP_LOGW(TAG, "no servo writer and servo power-off unverified (%s): the head isn't counted as quiet",
                     esp_err_to_name(off));
        }
    }
#endif
#if CONFIG_MUSE_HANDSFREE_VAD
    muse_handsfree_motion_quiet(!s_motion_task && s_base_off);   /* the motion task says so once it runs */
#endif

    return ESP_OK;
}

#if !MUSE_STACKCHAN_BRIDGE
/* LVGL's read of the BSP's touch panel (muse_lcd_indev_read: a failed read is no lift and no release). */
static esp_lcd_touch_handle_t s_touch;

static void touch_read(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    muse_lcd_indev_read(s_touch, data);
}
#endif

/* The BLE-audio profiles: the panel bridge (muse_stackchan_video.c), whose
 * touch reads are checked. The stock profile: the steps of the BSP's
 * bsp_display_start_with_config(), through its public calls, so the board
 * holds the touch panel's handle for touch_read. Two 6.4 KB internal DMA
 * buffers, not the BSP's default full-height one; its LVGL port supplies
 * byte swapping and the panel/touch orientation. */
static lv_display_t *display_start(lv_indev_t **touch)
{
#if MUSE_STACKCHAN_BRIDGE
    bsp_display_cfg_t cfg = {
        .lvgl_port_cfg = ESP_LVGL_PORT_INIT_CONFIG(),
        .buffer_size = BSP_LCD_H_RES * CONFIG_BSP_LCD_DRAW_BUF_HEIGHT,
        .double_buffer = true,
        .flags = { .buff_dma = true, .buff_spiram = false },
    };
    cfg.lvgl_port_cfg.task_affinity = MUSE_UI_CORE;
    cfg.lvgl_port_cfg.task_priority = MUSE_UI_PRIORITY;
    cfg.lvgl_port_cfg.task_stack = 10240;
    /* The panel bridge: its touch reads are checked, which the BLE-audio
     * profiles' Confirm and controls take (with or without video). */
    return muse_stackchan_video_display(&cfg, touch);
#else
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_affinity = MUSE_UI_CORE;
    port_cfg.task_priority = MUSE_UI_PRIORITY;
    port_cfg.task_stack = 10240;
    if (lvgl_port_init(&port_cfg) != ESP_OK) {
        return NULL;
    }
    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_io_handle_t io;
    const bsp_display_config_t panel_cfg = {
        .max_transfer_sz = BSP_LCD_H_RES * CONFIG_BSP_LCD_DRAW_BUF_HEIGHT * sizeof(uint16_t),
    };
    if (bsp_display_new(&panel_cfg, &panel, &io) != ESP_OK) {
        return NULL;
    }
    esp_lcd_panel_disp_on_off(panel, true);
    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = BSP_LCD_H_RES * CONFIG_BSP_LCD_DRAW_BUF_HEIGHT,
        .double_buffer = true,
        .hres = BSP_LCD_H_RES,
        .vres = BSP_LCD_V_RES,
        .flags = { .buff_dma = true, .buff_spiram = false, .swap_bytes = BSP_LCD_BIGENDIAN ? true : false },
    };
    lv_display_t *disp = lvgl_port_add_disp(&disp_cfg);
    if (!disp || bsp_touch_new(NULL, &s_touch) != ESP_OK) {
        return NULL;
    }
    const lvgl_port_touch_cfg_t touch_cfg = { .disp = disp, .handle = s_touch };
    *touch = lvgl_port_add_touch(&touch_cfg);
    if (!*touch) {
        return NULL;
    }
    lvgl_port_lock(0);
    lv_indev_set_read_cb(*touch, touch_read);
    lvgl_port_unlock();
    return disp;
#endif
}

static bool display_lock(int timeout_ms)
{
    return bsp_display_lock(timeout_ms < 0 ? 0 : (uint32_t)timeout_ms);
}

static void set_brightness(int pct)
{
    /* One write. With CONFIG_BSP_ERROR_CHECK (the default) a level the PMU refuses aborts in the BSP; an error
     * returned here is its LDO-enable step's, after the level was written. */
    esp_err_t err = bsp_display_brightness_set(pct);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "backlight %d%%: %s", pct, esp_err_to_name(err));
    }
}

#if CONFIG_MUSE_GADGET_BLE_AUDIO && CONFIG_MUSE_HANDSFREE_VAD
/* The mic's DMA queue was full: its oldest buffer, which no read took, is gone. */
static bool IRAM_ATTR mic_overflow(i2s_chan_handle_t handle, i2s_event_data_t *event, void *ctx)
{
    (void)handle;
    (void)event;
    (void)ctx;
    muse_handsfree_mic_gap();
    return false;
}
#endif

static esp_err_t audio_init(esp_codec_dev_handle_t *spk, esp_codec_dev_handle_t *mic)
{
    const i2s_std_config_t cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MUSE_AUDIO_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = BSP_I2S_MCLK,
            .bclk = BSP_I2S_SCLK,
            .ws = BSP_I2S_LCLK,
            .dout = BSP_I2S_DOUT,
            .din = BSP_I2S_DSIN,
        },
    };
#if CONFIG_MUSE_GADGET_BLE_AUDIO
    /* BSP 4.1.0 hides its channels and fixes DMA at 6 x 240 (90 ms).
     * BLE live replies require 3 x 160 (30 ms) and a TX callback attached
     * before enable for barge-in. Keep its pin map, feature/rail setup and
     * AW88298 / ES7210 codec configuration, not a copy of the BSP driver. */
    esp_err_t ret = ESP_FAIL;
    i2s_chan_handle_t tx = NULL, rx = NULL;
    bool tx_on = false, rx_on = false, attached = false;
    bool speaker_power = false, mic_power = false;
    const audio_codec_data_if_t *data_if = NULL;
    const audio_codec_ctrl_if_t *dac_ctrl = NULL, *adc_ctrl = NULL;
    const audio_codec_gpio_if_t *gpio_if = NULL;
    const audio_codec_if_t *dac = NULL, *adc = NULL;
    esp_codec_dev_handle_t out = NULL, in = NULL;
    *spk = *mic = NULL;

    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(CONFIG_BSP_I2S_NUM, I2S_ROLE_MASTER);
    chan.auto_clear = true;
    chan.dma_desc_num = MUSE_AUDIO_DMA_LIVE_DESC;
    chan.dma_frame_num = MUSE_AUDIO_DMA_LIVE_FRAMES;
    ESP_GOTO_ON_ERROR(i2s_new_channel(&chan, &tx, &rx), err, TAG, "i2s channels");
    ESP_GOTO_ON_ERROR(i2s_channel_init_std_mode(tx, &cfg), err, TAG, "i2s tx");
    ESP_GOTO_ON_ERROR(i2s_channel_init_std_mode(rx, &cfg), err, TAG, "i2s rx");
#if CONFIG_MUSE_HANDSFREE_VAD
    /* The driver reports dropped mic audio only here; hands-free counts it as
     * a gap (ESP-IDF takes callbacks only before enable). */
    const i2s_event_callbacks_t mic_cbs = { .on_recv_q_ovf = mic_overflow };
    ESP_GOTO_ON_ERROR(i2s_channel_register_event_callback(rx, &mic_cbs, NULL), err, TAG, "mic overflow");
#endif
    ESP_GOTO_ON_ERROR(muse_audio_attach_tx(tx), err, TAG, "speaker clear");
    attached = true;
    ESP_GOTO_ON_ERROR(i2s_channel_enable(tx), err, TAG, "i2s tx on");
    tx_on = true;
    ESP_GOTO_ON_ERROR(i2s_channel_enable(rx), err, TAG, "i2s rx on");
    rx_on = true;

    speaker_power = true;
    ESP_GOTO_ON_ERROR(bsp_feature_enable(BSP_FEATURE_SPEAKER, true), err, TAG, "speaker power");
    mic_power = true;
    ESP_GOTO_ON_ERROR(bsp_feature_enable(BSP_FEATURE_MIC, true), err, TAG, "mic power");
    audio_codec_i2s_cfg_t data_cfg = { .port = CONFIG_BSP_I2S_NUM, .rx_handle = rx, .tx_handle = tx };
    data_if = audio_codec_new_i2s_data(&data_cfg);
    audio_codec_i2c_cfg_t dac_cfg = {
        .port = BSP_I2C_NUM, .addr = AW88298_CODEC_DEFAULT_ADDR, .bus_handle = bsp_i2c_get_handle(),
    };
    audio_codec_i2c_cfg_t adc_cfg = {
        .port = BSP_I2C_NUM, .addr = ES7210_CODEC_DEFAULT_ADDR, .bus_handle = bsp_i2c_get_handle(),
    };
    dac_ctrl = audio_codec_new_i2c_ctrl(&dac_cfg);
    adc_ctrl = audio_codec_new_i2c_ctrl(&adc_cfg);
    gpio_if = audio_codec_new_gpio();
    ESP_GOTO_ON_FALSE(data_if && dac_ctrl && adc_ctrl && gpio_if, ESP_ERR_NO_MEM, err, TAG, "codec interfaces");

    aw88298_codec_cfg_t dac_codec = { .ctrl_if = dac_ctrl, .gpio_if = gpio_if, .hw_gain.pa_gain = 15 };
    es7210_codec_cfg_t adc_codec = { .ctrl_if = adc_ctrl };
    dac = aw88298_codec_new(&dac_codec);
    adc = es7210_codec_new(&adc_codec);
    ESP_GOTO_ON_FALSE(dac && adc, ESP_FAIL, err, TAG, "audio codecs");
    esp_codec_dev_cfg_t out_cfg = { .dev_type = ESP_CODEC_DEV_TYPE_OUT, .codec_if = dac, .data_if = data_if };
    esp_codec_dev_cfg_t in_cfg = { .dev_type = ESP_CODEC_DEV_TYPE_IN, .codec_if = adc, .data_if = data_if };
    out = esp_codec_dev_new(&out_cfg);
    in = esp_codec_dev_new(&in_cfg);
    ESP_GOTO_ON_FALSE(out && in, ESP_ERR_NO_MEM, err, TAG, "audio devices");
    *spk = s_spk = out;
    *mic = s_mic = in;
    return ESP_OK;

err:
    /* No handles escape a failed init that returns: a later attempt starts with
     * no channels, codec interfaces or clear-ring allocation left from this
     * one. With CONFIG_BSP_ERROR_CHECK (the default) a rail write the PMU
     * refuses aborts in the BSP instead of returning here. Nothing is left to
     * open, so never ESP_ERR_NO_MEM, which muse_audio_init takes as codecs
     * that exist and open once there's memory: ESP_FAIL instead. */
    if (out) esp_codec_dev_delete(out);
    if (in) esp_codec_dev_delete(in);
    if (dac) audio_codec_delete_codec_if(dac);
    if (adc) audio_codec_delete_codec_if(adc);
    if (data_if) audio_codec_delete_data_if(data_if);
    if (dac_ctrl) audio_codec_delete_ctrl_if(dac_ctrl);
    if (adc_ctrl) audio_codec_delete_ctrl_if(adc_ctrl);
    if (gpio_if) audio_codec_delete_gpio_if(gpio_if);
    if (rx_on) i2s_channel_disable(rx);
    if (tx_on) i2s_channel_disable(tx);
    if (rx) i2s_del_channel(rx);
    if (tx) i2s_del_channel(tx);
    if (attached) muse_audio_detach_tx();
    if (mic_power) bsp_feature_enable(BSP_FEATURE_MIC, false);
    if (speaker_power) bsp_feature_enable(BSP_FEATURE_SPEAKER, false);
    return ret == ESP_ERR_NO_MEM ? ESP_FAIL : ret;
#else
    /* The original Wi-Fi profile keeps the BSP's audio path unchanged. */
    ESP_RETURN_ON_ERROR(bsp_audio_init(&cfg), TAG, "duplex audio init");
    *spk = s_spk = bsp_audio_codec_speaker_init();
    *mic = s_mic = bsp_audio_codec_microphone_init();
    return *spk && *mic ? ESP_OK : ESP_FAIL;
#endif
}

static void set_mic_gain(esp_codec_dev_handle_t mic, int db)
{
    db = (db / 3) * 3;
    esp_codec_dev_set_in_gain(mic, db == 33 ? 34.5f : (float)db);
}

/* muse_board_t.keys_stale, under the input task's poll lock (no
 * poll_buttons() runs meanwhile). The queued reader takes it under its key
 * lock at its next read (key_poll); the plain one at its next poll that reads
 * the key. */
static void keys_stale(void)
{
#if CONFIG_MUSE_GADGET_BLE_AUDIO
    atomic_store(&s_key_stale_asked, true);
#else
    atomic_store(&s_keys_stale_asked, true);
#endif
}

#if !CONFIG_MUSE_GADGET_BLE_AUDIO
static void stale_keys_begin(void)
{
    s_keys_stale = true;
    s_stale_release_sent = false;
}

/* The hold-off follows the key, as for any edge a read saw: off at a lone
 * press, on at a lone release. Both edges with a short press latched while it
 * was down are a let-go and a click (muse_pmu_key_order): up after them, so
 * the hold-off comes back on; a re-press still down leaves it as it was. */
static void key_hold_follows(unsigned key)
{
    static bool down;   /* PWR's level by the edges the reads saw */
    bool press = key & MUSE_PMU_KEY_PRESS, release = key & MUSE_PMU_KEY_RELEASE;
    if (press != release) {
        down = press;
        s_hold_wanted = release;
    } else if (press && down && (key & MUSE_PMU_KEY_CLICK)) {
        down = false;
        s_hold_wanted = true;
    }
}

/* The PMU takes the wanted hold-off unless it already has it (I2C: it may
 * take a while, or time out). A write that fails leaves it not known, and
 * each read after tries again, an empty latch's too, until one succeeds; no
 * key edge comes of it. */
static void key_hold_sync(void)
{
    if (s_hold_applied != s_hold_wanted) {
        s_hold_applied = muse_pmu_set_key_shutdown(s_hold_wanted) == ESP_OK ? s_hold_wanted : -1;
    }
}

/* What one read saw while the latch is stale (its hold-off already
 * followed): a press is no press now (the key goes up and down again for the
 * next one); a release ends what it ends, reported once, even when the clear
 * after its read failed. */
static unsigned stale_edges(unsigned key)
{
    bool release = key & MUSE_PMU_KEY_RELEASE;
    if (!release || s_stale_release_sent) {
        return 0;
    }
    s_stale_release_sent = true;
    return MUSE_BTN_TALK_RELEASE;
}

/* Empties the PMU's key latch of edges of unknown age: a complete read (read
 * and cleared), then a complete read that finds it empty, which starts the
 * next fresh read's window. Until both succeed it stays stale. */
static unsigned stale_keys_drain(void)
{
    static bool logged;
    unsigned key = 0, again = 0;
    int64_t at = 0;
    esp_err_t err = muse_pmu_poll_key_witnessed(&key, NULL);
    if (err == ESP_OK) {
        at = esp_timer_get_time();
        err = muse_pmu_poll_key_witnessed(&again, NULL);
        if (err == ESP_OK && again) {
            err = ESP_ERR_INVALID_STATE;   /* latched since the first read: not empty yet */
        }
    }
    key_hold_follows(key);
    key_hold_follows(again);
    key_hold_sync();
    muse_pmu_key_order_drop(key);
    muse_pmu_key_order_drop(again);
    unsigned ev = stale_edges(key);
    ev |= stale_edges(again);
    if (err == ESP_OK) {
        s_keys_stale = logged = false;
        s_key_read_us = at;
    } else if (!logged) {
        logged = true;
        ESP_LOGW(TAG, "power key's latch not emptied yet (%s): no press counts", esp_err_to_name(err));
    }
    return ev;
}
#endif

static unsigned poll_buttons(void)
{
    static unsigned tick;
#if MUSE_STACKCHAN_BRIDGE
    audio_reopen();   /* a failed power-off's codecs, if the audio lock kept them closed */
#endif
#if CONFIG_MUSE_GADGET_BLE_AUDIO
    if (!s_pmu || !muse_pmu_key_due(&tick, PMU_KEY_EVERY)) {
        return 0;
    }
    unsigned edges = key_poll(true);
    if (edges & MUSE_BTN_TALK_PRESS) {
        /* A queued press has no showing of its own: no up evidence, so it confirms no prompt
         * (pairing_on_screen, below). */
        muse_input_press_seen_up(0);
    }
    return edges;
#else
    static bool held, click_down;   /* PWR down at the last read; a click's release, due at this poll */
    unsigned ev = click_down ? MUSE_BTN_TALK_RELEASE : 0;
    click_down = false;
    if (!s_pmu || !muse_pmu_key_due(&tick, PMU_KEY_EVERY)) {
        return ev;
    }
    if (atomic_exchange(&s_keys_stale_asked, false)) {
        stale_keys_begin();
    }
    if (s_keys_stale) {
        ev |= stale_keys_drain();
        held = held && !(ev & MUSE_BTN_TALK_RELEASE);
        return ev;
    }
    int64_t at = esp_timer_get_time();
    unsigned seen = 0;
    uint32_t up_seq = 0;
    esp_err_t err = muse_pmu_poll_key_witnessed(&seen, &up_seq);
    key_hold_follows(seen);
    key_hold_sync();
    /* The last step before a press goes out, after everything here that may block: a failed read or clear, or
     * edges that may be older than a press may be by now, are drained first, so none of them counts as a
     * press. */
    if (err != ESP_OK || !s_key_read_us || esp_timer_get_time() - s_key_read_us > (int64_t)KEY_FRESH_MS * 1000) {
        stale_keys_begin();
        muse_pmu_key_order_drop(seen);
        ev |= stale_edges(seen);
        held = held && !(ev & MUSE_BTN_TALK_RELEASE);
        return ev;
    }
    s_key_read_us = at;
    /* In order, each press saying where PWR was last seen up (a press held back one read is reported at the next
     * complete, fresh read). The hold-off has followed the edges the read saw (key_hold_follows, above). */
    unsigned key = muse_pmu_key_order(seen, up_seq);
    bool press = key & MUSE_PMU_KEY_PRESS, release = key & MUSE_PMU_KEY_RELEASE;
    if (press && release) {
        /* Both edges in one read: a click from up (a press and its release, a tap); held at the last read, its
         * release, a new press and that one's release too (a new press still down comes at the next read:
         * muse_pmu_key_order). Either way PWR counts as up after it: held, the new press takes the turn
         * (talk_button's order) and lets it go at the next poll, so a turn never stays open with PWR up (one
         * still held talks again at its next press). */
        ev |= MUSE_BTN_TALK_PRESS | MUSE_BTN_TALK_RELEASE;
        click_down = held;
        held = false;
    } else if (press || release) {
        held = press;
        ev |= press ? MUSE_BTN_TALK_PRESS : MUSE_BTN_TALK_RELEASE;
    }
    return ev;
#endif
}

static esp_err_t read_power(muse_power_t *out)
{
    /* The percentage only while the gauge reads back on: it decides the low-battery shutdown. */
    return s_pmu ? muse_pmu_read_power_gauged(out) : ESP_ERR_INVALID_STATE;
}

/* A power-off's last writes before the PMU's: torque off, the LEDs off, for
 * the request it holds the motion task with (s_motion_released). */
static void motion_release(void)
{
    scs_set_torque(SERVO_ID_YAW, false);
    scs_set_torque(SERVO_ID_PITCH, false);
    stackchan_set_leds_rgb(0, 0, 0);
    atomic_store(&s_motion_released, atomic_load(&s_motion_req));
}

static esp_err_t power_off_now(void)
{
    ESP_RETURN_ON_ERROR(bsp_display_backlight_off(), TAG, "backlight off");
#if MUSE_STACKCHAN_BRIDGE
    /* The bridge's render stop, acknowledged (with or without video). */
    muse_lvgl_hold(MUSE_LVGL_HOLD_SCREEN, true);
    ESP_RETURN_ON_FALSE(muse_lvgl_hold_stopped(), ESP_ERR_TIMEOUT, TAG, "display render stop");
    /* The codecs close as muse_audio closes them to rest, under the lock its
     * reads and writes take, so a cut that fails can open them the same way.
     * A holder that keeps the lock fails the power-off, never holds it up. */
    ESP_RETURN_ON_FALSE(muse_audio_power_within(false, AUDIO_OFF_WAIT_MS), ESP_ERR_TIMEOUT, TAG, "codecs close");
    s_off_audio = true;
#else
    bsp_display_lock(0);
    esp_err_t err = lvgl_port_stop();
    bsp_display_unlock();
    ESP_RETURN_ON_ERROR(err, TAG, "display stop");
    if (s_spk) {
        esp_codec_dev_close(s_spk);
    }
    if (s_mic) {
        esp_codec_dev_close(s_mic);
    }
#endif
    motion_release();
    return muse_pmu_power_off();
}

/* A new stop request, published: its word (never 0). */
static unsigned motion_request(void)
{
    if (!++s_motion_gen) {
        ++s_motion_gen;
    }
    atomic_store(&s_motion_req, s_motion_gen);
    return s_motion_gen;
}

/* The motion task stops between writes first, so a power-off's own servo
 * and LED writes are the last ones. True once it has acknowledged this
 * request's word within MOTION_STOP_WAIT_MS of asking (esp_timer, read before
 * the request goes out); an older word's acknowledgement, or one seen only
 * after the deadline, is no stop. */
static bool motion_pause(void)
{
    if (!s_motion_task) {
        return true;
    }
    int64_t deadline = esp_timer_get_time() + (int64_t)MOTION_STOP_WAIT_MS * 1000;
    unsigned req = motion_request();
    for (;;) {
        bool acked = atomic_load(&s_motion_ack) == req;
        if (esp_timer_get_time() > deadline) {
            return false;
        }
        if (acked) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* Not powered off after all: the motion task carries on. */
static void motion_resume(void)
{
    atomic_store(&s_motion_req, 0);
    if (s_motion_task) {
        xTaskNotifyGive(s_motion_task);
    }
}

static esp_err_t power_off(void)
{
    ESP_RETURN_ON_FALSE(s_pmu, ESP_ERR_INVALID_STATE, TAG, "no PMU");
    (void)motion_pause();   /* a person asked: it goes ahead after the wait either way */
    esp_err_t err = power_off_now();
    motion_resume();   /* only reached if it didn't power off */
#if MUSE_STACKCHAN_BRIDGE
    /* A power-off that returned an error (with CONFIG_BSP_ERROR_CHECK, the
     * default, a backlight write the PMU refuses aborts in the BSP instead):
     * only what power_off_now took down comes back, through its owners: the
     * codecs if it closed them (wanted open: the power-off woke the screen
     * for its goodbye, and the voice task rests them again as it does; an
     * audio lock held past the wait leaves them to audio_reopen's next
     * try), then the panel and its backlight. Ended calls stay ended. The
     * motion task knows from the request word whether torque was released. */
    audio_reopen();
    muse_lvgl_hold(MUSE_LVGL_HOLD_SCREEN, false);   /* a failed manual cut must not strand the render holder */
    set_brightness(muse_settings_brightness());   /* as the UI sets it */
#endif
    return err;
}

/* muse_board_t.power_off_low_battery: the display, codecs and Muse stay as
 * they are until the AXP2101 cuts, and it cuts only while it still reads no
 * VBUS and a battery the rechecks keep the shutdown for (below
 * BATTERY_OFF_BELOW_PCT + MUSE_BATTERY_SHUTDOWN_HYSTERESIS_PCT), so a cut it
 * calls off needs nothing put back. A motion task that hasn't stopped calls
 * it off too, with nothing written. */
static esp_err_t power_off_low_battery(void)
{
    ESP_RETURN_ON_FALSE(s_pmu, ESP_ERR_INVALID_STATE, TAG, "no PMU");
    esp_err_t err = ESP_ERR_TIMEOUT;
    if (motion_pause()) {
        motion_release();
        err = muse_pmu_power_off_if_battery_below(BATTERY_OFF_BELOW_PCT + MUSE_BATTERY_SHUTDOWN_HYSTERESIS_PCT);
    }
    motion_resume();   /* only reached if it didn't power off */
    return err;
}

/* SAFE mode (muse_board_t.safe_display_off): the backlight off on the AXP2101. */
static void safe_display_off(void)
{
    if (bsp_i2c_init() == ESP_OK) {
        bsp_display_backlight_off();   /* the AXP2101's backlight LDO off (the BSP opens the PMU itself) */
    }
}

static const muse_board_t s_board = {
    .name = "M5Stack Stack-Chan",
    .width = BSP_LCD_H_RES,
    .height = BSP_LCD_V_RES,
    .round = false,
    .touch = true,
    .diagonal_in = 2.0f,
    .talk_button = "power",
    .talk_hint = { LV_ALIGN_TOP_LEFT, 8, 8 },
    .touch_talk = true,
#if CONFIG_MUSE_GADGET_BLE_AUDIO
    /* PWR's press can't be placed against a prompt's showing (key_poll): it
     * confirms no pairing or update; the prompt's on-screen Confirm does. */
    .pairing_on_screen = true,
#endif
    .frame_ms = 40,
    .init = init,
    .display_start = display_start,
    .display_lock = display_lock,
    .display_unlock = bsp_display_unlock,
    .set_brightness = set_brightness,
#if MUSE_STACKCHAN_BRIDGE && CONFIG_MUSE_VIDEO
    .draw_frame = muse_stackchan_video_frame,
    .frame_x_align = 2,
#endif
#if CONFIG_MUSE_GADGET_BLE_AUDIO
    .safe_init = safe_init,
    .safe_key_init = key_init,
    .safe_early = safe_early,
    .safe_key = safe_key,
#endif
    .safe_display_off = safe_display_off,
    .audio_init = audio_init,
#if CONFIG_MUSE_GADGET_BLE_AUDIO
    .i2s_dma_desc = MUSE_AUDIO_DMA_LIVE_DESC,
    .i2s_dma_frames = MUSE_AUDIO_DMA_LIVE_FRAMES,
    .i2s_ready_at_init = true,
#endif
    .mic_slot = -1,
    .set_mic_gain = set_mic_gain,
    .poll_buttons = poll_buttons,
    .read_power = read_power,
    .charged = MUSE_CHARGED_DONE,   /* the AXP2101's charge-done state */
    .screen_on_external_power = true,
    .power_off = power_off,
    .power_off_low_battery = power_off_low_battery,
    .battery_shutdown_below_pct = BATTERY_OFF_BELOW_PCT,
    .keys_stale = keys_stale,
};

const muse_board_t *muse_board_get(void)
{
    return &s_board;
}
