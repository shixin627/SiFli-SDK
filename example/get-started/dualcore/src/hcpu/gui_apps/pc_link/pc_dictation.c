/**
 * @file pc_dictation.c
 * @brief Lite watch OS: hold the touchpad's mic button, speak, and the text goes
 *        into whatever field has the focus on the computer.
 *
 * The Skaiwalk desktop app does the work; the watch only listens and confirms.
 *   1. Finger down on the mic button → {"dict":1}; the mic opens and every frame
 *      streams to the desktop on the PC-link audio characteristic (IMA ADPCM,
 *      16 kHz, each packet self-contained — see ble_pc_link_svc.c).
 *   2. Finger up → {"dict":0}; the desktop finishes its streaming ASR. Partial
 *      text comes back as {"dt":"…","fin":0} while the user talks, the final one
 *      as {"dt":"…","fin":1} ({"dt":"","err":"…"} when it failed).
 *   3. The wearer reads it on the watch and taps Type it → {"dict":2} (the
 *      desktop types its copy into the focused field) or Cancel → {"dict":3}.
 * Nothing reaches the computer without that tap (founder 2026-12-08: confirm on
 * the watch before typing). No phone in the loop, no classic Bluetooth.
 *
 * Threads: the audio thread calls pc_dictation_streaming / _audio_feed; the BLE
 * task calls pc_dictation_post_json; everything else is the GUI thread.
 */
#include <rtthread.h>
#include <rthw.h>
#include <string.h>
#include <cJSON.h>
#include "lvgl.h"
#include "pc_link.h"
#include "bloc_peripheral.h"
#include "bloc_v2t.h"
#include "ui_helper.h"
#include "lv_ext_resource_manager.h"

#define DBG_TAG "pc_dict"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

#define DICT_POLL_MS 100
/* Warm-up buzz: while the mic warms up (~0.4 s, nothing recorded yet) the
   motor plays pulses that grow longer, telling the user to keep holding
   (founder 2026-12-08). It stops the moment the mic is live or the finger
   lifts. Length, not duty, is what the hand feels as strength. */
#define DICT_RAMP_MS 60          /* one pulse per step */
#define DICT_RAMP_FIRST_US 3000
#define DICT_RAMP_STEP_US 2500
#define DICT_RAMP_MAX_US 16000
#define DICT_RAMP_LIMIT_MS 1500  /* the mic never came up: stop buzzing anyway */
#define DICT_MAX_HOLD_MS 60000 /* a stuck finger never streams forever */
#define DICT_FINAL_TIMEOUT_MS 10000
#define DICT_MSG_MS 1500
#define DICT_TEXT_MAX 1024
/* A release only ends the recording once the finger has stayed off this long.
   The panel reports a RELEASED 75-310 ms into a hold the wearer never let go of
   (first real-hw runs, 2026-12-08: 7 of 8 holds) — the start vibration's noise
   on the touch panel. A touch back on the button within it continues. */
#define DICT_RELEASE_GRACE_MS 250

LV_IMG_DECLARE(icon_mic);
extern void motor_pattern_tap(void);
extern void motor_pattern_unlocked(void);
extern void motor_pattern_pulse_us(uint32_t period_us);
extern void motor_pattern_stop(void);

typedef enum
{
    DICT_IDLE = 0,
    DICT_LISTEN, /* finger on the button, mic streaming */
    DICT_WAIT,   /* released, waiting for the final text */
    DICT_RESULT, /* final text shown with Type it / Cancel */
    DICT_MSG,    /* a short message, then closes itself */
} dict_state_t;

static dict_state_t s_state;
static uint32_t s_state_tick;
static bool s_releasing;       /* LISTEN: the finger left, waiting out the grace */
static uint32_t s_release_tick;
static char s_text[DICT_TEXT_MAX];

/* UI */
static lv_obj_t *s_btn;        /* on the touchpad */
static lv_obj_t *s_panel;      /* on lv_layer_top() while not idle */
static lv_obj_t *s_dot;
static lv_obj_t *s_status;
static lv_obj_t *s_label;
static lv_obj_t *s_send;
static lv_obj_t *s_cancel;
static lv_timer_t *s_timer;
static lv_timer_t *s_ramp;
static uint32_t s_ramp_us; /* next pulse length; 0 = not ramping */
static uint32_t s_ramp_tick;

/* BLE task -> GUI */
static char *s_rx_pending;

/* audio thread */
static volatile bool s_streaming;
static volatile bool s_heard; /* first frame went out: the mic is live */
static uint8_t s_seq;
static int16_t s_prev;
static int8_t s_index;
static uint32_t s_tx_drop;
static uint8_t s_pkt[4 + 256];

/* -------------------------------------------------------------------------- */
/* audio (audio thread)                                                       */
/* -------------------------------------------------------------------------- */

static const int16_t k_step[89] = {
    7,     8,     9,     10,    11,    12,    13,    14,    16,    17,    19,    21,    23,
    25,    28,    31,    34,    37,    41,    45,    50,    55,    60,    66,    73,    80,
    88,    97,    107,   118,   130,   143,   157,   173,   190,   209,   230,   253,   279,
    307,   337,   371,   408,   449,   494,   544,   598,   658,   724,   796,   876,   963,
    1060,  1166,  1282,  1411,  1552,  1707,  1878,  2066,  2272,  2499,  2749,  3024,  3327,
    3660,  4026,  4428,  4871,  5358,  5894,  6484,  7132,  7845,  8630,  9493,  10442, 11487,
    12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};
static const int8_t k_index[16] = {-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8};

/* Standard IMA ADPCM, one sample -> one nibble. The desktop decoder mirrors it. */
static uint8_t ima_encode(int16_t sample)
{
    int step = k_step[s_index];
    int diff = sample - s_prev;
    uint8_t code = 0;
    if (diff < 0)
    {
        code = 8;
        diff = -diff;
    }
    int vpdiff = step >> 3;
    if (diff >= step)
    {
        code |= 4;
        diff -= step;
        vpdiff += step;
    }
    step >>= 1;
    if (diff >= step)
    {
        code |= 2;
        diff -= step;
        vpdiff += step;
    }
    step >>= 1;
    if (diff >= step)
    {
        code |= 1;
        vpdiff += step;
    }
    int pred = (code & 8) ? s_prev - vpdiff : s_prev + vpdiff;
    if (pred > 32767)
        pred = 32767;
    else if (pred < -32768)
        pred = -32768;
    s_prev = (int16_t)pred;
    int idx = s_index + k_index[code];
    s_index = (int8_t)(idx < 0 ? 0 : (idx > 88 ? 88 : idx));
    return code;
}

bool pc_dictation_streaming(void)
{
    return s_streaming;
}

/* One captured block (16 kHz mono PCM16 LE). Split to fit the link's MTU; each
   packet carries the encoder state it starts from, so a dropped one costs only
   its own few milliseconds. */
void pc_dictation_audio_feed(const uint8_t *pcm, uint32_t bytes)
{
    if (!s_streaming || pcm == NULL)
        return;
    uint32_t payload = ble_pc_link_max_payload();
    if (payload > sizeof(s_pkt))
        payload = sizeof(s_pkt);
    if (payload < 4 + 8)
        return;
    uint32_t per_pkt = (payload - 4) * 2; /* samples */
    uint32_t total = bytes / 2;
    uint32_t i = 0;
    while (i < total && s_streaming)
    {
        uint32_t n = total - i;
        if (n > per_pkt)
            n = per_pkt;
        s_pkt[0] = s_seq++;
        s_pkt[1] = (uint8_t)(s_prev & 0xFF);
        s_pkt[2] = (uint8_t)((uint16_t)s_prev >> 8);
        s_pkt[3] = (uint8_t)s_index;
        uint8_t *out = s_pkt + 4;
        for (uint32_t k = 0; k < n; k++)
        {
            const uint8_t *p = pcm + 2 * (i + k);
            uint8_t code = ima_encode((int16_t)(p[0] | (p[1] << 8)));
            if (k & 1)
                out[k / 2] |= (uint8_t)(code << 4);
            else
                out[k / 2] = code;
        }
        uint16_t len = (uint16_t)(4 + (n + 1) / 2);
        bool sent = false;
        for (int tries = 0; tries < 3 && !sent; tries++)
        {
            sent = ble_pc_link_send_audio(s_pkt, len);
            if (!sent)
                rt_thread_mdelay(5); /* TX queue full: give the radio a moment */
        }
        if (!sent && (++s_tx_drop & 0x0F) == 1)
            LOG_W("audio packet dropped (%u)", s_tx_drop);
        i += n;
    }
    s_heard = true;
}

static void mic_on(void)
{
    s_seq = 0;
    s_prev = 0;
    s_index = 0;
    s_tx_drop = 0;
    s_heard = false;
    s_streaming = true;
    peripheral_provider.subscribe_audio_mic_sensor(true);
}

static void mic_off(void)
{
    if (!s_streaming)
        return;
    s_streaming = false;
    peripheral_provider.subscribe_audio_mic_sensor(false);
    LOG_I("mic off (%u packets, %u dropped)", s_seq, s_tx_drop);
}

/* -------------------------------------------------------------------------- */
/* desktop -> watch (BLE task)                                                */
/* -------------------------------------------------------------------------- */

void pc_dictation_post_json(const uint8_t *json, uint16_t len)
{
    if (json == NULL || len == 0)
        return;
    char *buf = (char *)rt_malloc((rt_size_t)len + 1);
    if (buf == NULL)
        return;
    memcpy(buf, json, len);
    buf[len] = '\0';
    rt_base_t level = rt_hw_interrupt_disable();
    char *old = s_rx_pending;
    s_rx_pending = buf;
    rt_hw_interrupt_enable(level);
    if (old != NULL)
        rt_free(old); /* only the newest text matters */
}

/* -------------------------------------------------------------------------- */
/* panel (GUI thread)                                                         */
/* -------------------------------------------------------------------------- */

static void panel_close(void);
static void ramp_stop(void);

static void dot_anim_cb(void *obj, int32_t v)
{
    lv_obj_set_style_bg_opa((lv_obj_t *)obj, (lv_opa_t)v, 0);
}

static void dot_pulse(bool on)
{
    if (!s_dot)
        return;
    lv_anim_del(s_dot, dot_anim_cb);
    if (!on)
    {
        lv_obj_set_style_bg_opa(s_dot, LV_OPA_40, 0);
        return;
    }
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, s_dot);
    lv_anim_set_exec_cb(&a, dot_anim_cb);
    lv_anim_set_values(&a, LV_OPA_COVER, LV_OPA_30);
    lv_anim_set_time(&a, 600);
    lv_anim_set_playback_time(&a, 600);
    lv_anim_set_repeat_count(&a, LV_ANIM_REPEAT_INFINITE);
    lv_anim_start(&a);
}

static void set_status(const char *text)
{
    if (s_status)
        lv_label_set_text(s_status, text ? text : "");
}

static void set_text(const char *text)
{
    if (s_label)
        lv_label_set_text(s_label, text ? text : "");
}

static void show_buttons(bool on)
{
    lv_obj_t *const b[2] = {s_send, s_cancel};
    for (int i = 0; i < 2; i++)
    {
        if (!b[i])
            continue;
        if (on)
            lv_obj_clear_flag(b[i], LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_add_flag(b[i], LV_OBJ_FLAG_HIDDEN);
    }
}

static void enter(dict_state_t st)
{
    s_state = st;
    s_state_tick = lv_tick_get();
}

static void show_msg(const char *msg)
{
    dot_pulse(false);
    show_buttons(false);
    set_status(msg);
    enter(DICT_MSG);
}

static void send_cb(lv_event_t *e)
{
    (void)e;
    if (s_state != DICT_RESULT)
        return;
    ble_pc_link_send("{\"dict\":2}");
    motor_pattern_tap();
    LOG_I("type it (%d bytes)", (int)strlen(s_text));
    panel_close();
}

static void cancel_cb(lv_event_t *e)
{
    (void)e;
    if (s_state != DICT_RESULT)
        return;
    ble_pc_link_send("{\"dict\":3}");
    panel_close();
}

static lv_obj_t *pill(lv_obj_t *parent, const char *text, bool primary, lv_event_cb_t cb)
{
    lv_obj_t *b = lv_obj_create(parent);
    lv_obj_remove_style_all(b);
    lv_obj_set_size(b, 150, 68);
    lv_obj_set_style_radius(b, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(b, primary ? lv_color_white() : lv_color_hex(0x3A3A3C), 0);
    lv_obj_set_style_bg_color(b, primary ? lv_color_hex(0xC7C7CC) : lv_color_hex(0x2C2C2E),
                              LV_STATE_PRESSED);
    lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(b, cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_t *l = lv_label_create(b);
    lv_obj_set_style_text_font(l, LV_EXT_FONT_GET(get_system_font_size(0)), 0);
    lv_obj_set_style_text_color(l, primary ? lv_color_black() : lv_color_white(), 0);
    lv_label_set_text(l, text);
    lv_obj_center(l);
    lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN);
    return b;
}

static void panel_open(void)
{
    if (s_panel)
        return;
    s_panel = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_panel);
    lv_obj_set_size(s_panel, LV_HOR_RES_MAX, LV_VER_RES_MAX);
    lv_obj_set_pos(s_panel, 0, 0);
    lv_obj_set_style_bg_color(s_panel, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_panel, LV_OPA_90, 0);
    lv_obj_clear_flag(s_panel, LV_OBJ_FLAG_SCROLLABLE);
    /* Not clickable: the finger that opened it is still on the mic button
       underneath and must keep it (its release ends the recording). Once the
       buttons show, they take the taps; a tap elsewhere does nothing. */
    lv_obj_clear_flag(s_panel, LV_OBJ_FLAG_CLICKABLE);

    s_dot = lv_obj_create(s_panel);
    lv_obj_remove_style_all(s_dot);
    lv_obj_set_size(s_dot, 22, 22);
    lv_obj_set_style_radius(s_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_dot, lv_color_hex(0xFF3B30), 0);
    lv_obj_set_style_bg_opa(s_dot, LV_OPA_40, 0);
    lv_obj_align(s_dot, LV_ALIGN_CENTER, 0, -150);
    lv_obj_clear_flag(s_dot, LV_OBJ_FLAG_CLICKABLE);

    s_status = lv_label_create(s_panel);
    lv_obj_set_style_text_font(s_status, LV_EXT_FONT_GET(get_system_font_size(-1)), 0);
    lv_obj_set_style_text_color(s_status, lv_color_hex(0x8E8E93), 0);
    lv_obj_align(s_status, LV_ALIGN_CENTER, 0, -115);
    lv_label_set_text(s_status, "");

    s_label = lv_label_create(s_panel);
    lv_obj_set_style_text_font(s_label, LV_EXT_FONT_GET(get_system_font_size(0)), 0);
    lv_obj_set_style_text_color(s_label, lv_color_white(), 0);
    lv_obj_set_style_text_align(s_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_size(s_label, 340, 170);
    lv_label_set_long_mode(s_label, LV_LABEL_LONG_DOT);
    lv_obj_align(s_label, LV_ALIGN_CENTER, 0, -5);
    lv_label_set_text(s_label, "");

    s_send = pill(s_panel, LV_EXT_STR_GET_BY_KEY(pc_dict_send, "Type it"), true, send_cb);
    lv_obj_align(s_send, LV_ALIGN_CENTER, 82, 130);
    s_cancel = pill(s_panel, LV_EXT_STR_GET_BY_KEY(pc_dict_cancel, "Cancel"), false, cancel_cb);
    lv_obj_align(s_cancel, LV_ALIGN_CENTER, -82, 130);
}

static void panel_close(void)
{
    ramp_stop();
    mic_off();
    if (s_dot)
        lv_anim_del(s_dot, dot_anim_cb);
    if (s_panel && lv_obj_is_valid(s_panel))
        lv_obj_del(s_panel);
    s_panel = s_dot = s_status = s_label = s_send = s_cancel = NULL;
    s_text[0] = '\0';
    enter(DICT_IDLE);
    if (s_timer)
        lv_timer_pause(s_timer);
}

/* The newest desktop message, if any. */
static void apply_rx(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    char *buf = s_rx_pending;
    s_rx_pending = NULL;
    rt_hw_interrupt_enable(level);
    if (buf == NULL)
        return;
    cJSON *root = cJSON_Parse(buf);
    rt_free(buf);
    if (root == NULL)
        return;
    if (s_state == DICT_LISTEN || s_state == DICT_WAIT)
    {
        cJSON *dt = cJSON_GetObjectItem(root, "dt");
        cJSON *fin = cJSON_GetObjectItem(root, "fin");
        cJSON *err = cJSON_GetObjectItem(root, "err");
        if (cJSON_IsString(err) && err->valuestring[0])
        {
            LOG_W("desktop: %s", err->valuestring);
            if (s_state == DICT_LISTEN)
                mic_off();
            show_msg(LV_EXT_STR_GET_BY_KEY(pc_dict_failed, "Transcription failed"));
        }
        else if (cJSON_IsString(dt))
        {
            rt_strncpy(s_text, dt->valuestring, sizeof(s_text) - 1);
            s_text[sizeof(s_text) - 1] = '\0';
            set_text(s_text);
            /* The final text only counts once the finger is up. */
            if (s_state == DICT_WAIT && cJSON_IsNumber(fin) && fin->valueint)
            {
                dot_pulse(false);
                if (s_text[0])
                {
                    set_status("");
                    show_buttons(true);
                    enter(DICT_RESULT);
                }
                else
                {
                    show_msg(LV_EXT_STR_GET_BY_KEY(pc_dict_empty, "Didn't catch that"));
                }
            }
        }
    }
    cJSON_Delete(root);
}

static void finger_up(void)
{
    if (s_state != DICT_LISTEN)
        return;
    s_releasing = false;
    ramp_stop();
    mic_off();
    if (!s_heard)
    {
        /* Let go before the mic was live (~0.4 s warm-up): nothing was recorded,
           so say how it works instead of "Didn't catch that" (founder
           2026-12-08: a tap on the mic showed "Didn't catch that"). */
        ble_pc_link_send("{\"dict\":3}");
        if (s_panel)
            lv_obj_add_flag(s_panel, LV_OBJ_FLAG_CLICKABLE);
        show_msg(LV_EXT_STR_GET_BY_KEY(pc_dict_hold, "Hold to talk"));
        return;
    }
    ble_pc_link_send("{\"dict\":0}");
    /* Finger up: from now on the panel takes every tap, so one that misses the
       buttons never falls through to the touchpad and clicks the computer. */
    if (s_panel)
        lv_obj_add_flag(s_panel, LV_OBJ_FLAG_CLICKABLE);
    dot_pulse(false);
    set_status(LV_EXT_STR_GET_BY_KEY(pc_dict_working, "Transcribing..."));
    enter(DICT_WAIT);
}

static void timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_state == DICT_IDLE)
    {
        lv_timer_pause(s_timer);
        return;
    }
    /* The desktop app (or the whole computer link) went away. */
    if (!ble_pc_link_app_ready())
    {
        LOG_W("desktop app gone");
        panel_close();
        return;
    }
    apply_rx();
    uint32_t el = lv_tick_elaps(s_state_tick);
    switch (s_state)
    {
    case DICT_LISTEN:
        if (s_releasing && lv_tick_elaps(s_release_tick) >= DICT_RELEASE_GRACE_MS)
        {
            finger_up();
            break;
        }
        if (s_heard && s_dot && !lv_anim_get(s_dot, dot_anim_cb))
        {
            /* The mic warms up for ~0.4 s before frames flow: say "listening"
               only once it really is. */
            set_status(LV_EXT_STR_GET_BY_KEY(pc_dict_listening, "Listening..."));
            dot_pulse(true);
        }
        if (el >= DICT_MAX_HOLD_MS)
            finger_up();
        break;
    case DICT_WAIT:
        if (el >= DICT_FINAL_TIMEOUT_MS)
        {
            ble_pc_link_send("{\"dict\":3}");
            show_msg(LV_EXT_STR_GET_BY_KEY(pc_dict_failed, "Transcription failed"));
        }
        break;
    case DICT_MSG:
        if (el >= DICT_MSG_MS)
            panel_close();
        break;
    default:
        break;
    }
}

static void ramp_stop(void)
{
    if (s_ramp)
    {
        lv_timer_del(s_ramp);
        s_ramp = NULL;
    }
    if (s_ramp_us)
    {
        s_ramp_us = 0;
        motor_pattern_stop(); /* cut a pulse still playing */
    }
}

static void ramp_cb(lv_timer_t *t)
{
    (void)t;
    if (s_state != DICT_LISTEN || s_heard ||
        lv_tick_elaps(s_ramp_tick) >= DICT_RAMP_LIMIT_MS)
    {
        ramp_stop();
        return;
    }
    if (s_releasing)
        return; /* finger off (maybe only vibration noise): hold the buzz */
    motor_pattern_pulse_us(s_ramp_us);
    if (s_ramp_us < DICT_RAMP_MAX_US)
        s_ramp_us += DICT_RAMP_STEP_US;
}

static void ramp_start(void)
{
    ramp_stop();
    s_ramp_us = DICT_RAMP_FIRST_US;
    s_ramp_tick = lv_tick_get();
    ramp_cb(NULL); /* first pulse now, as the press feedback */
    if (s_ramp_us)
        s_ramp = lv_timer_create(ramp_cb, DICT_RAMP_MS, NULL);
}

static void finger_down(void)
{
    if (s_state == DICT_LISTEN)
    {
        s_releasing = false; /* back on within the grace: the same recording goes on */
        return;
    }
    if (s_state != DICT_IDLE && s_state != DICT_RESULT)
        return;
    if (s_state == DICT_RESULT)
    {
        /* Holding again re-records: the old text is dropped. */
        ble_pc_link_send("{\"dict\":3}");
        panel_close();
    }
    if (!ble_pc_link_app_ready() || voice_provider.audio_subscribed)
    {
        motor_pattern_unlocked(); /* no desktop app, or the mic is busy */
        return;
    }
    if (!ble_pc_link_send("{\"dict\":1}"))
        return;
    /* 64 kbit/s of audio needs the computer link's fast interval; the touchpad
       asks for it when it opens, but a hold can start before that (or from the
       desktop's dtest) — on the slow default most packets were dropped. */
    pc_link_request_pointer_link();
    s_text[0] = '\0';
    panel_open();
    set_status("…");
    enter(DICT_LISTEN);
    s_releasing = false;
    mic_on();
    ramp_start();
    if (s_timer == NULL)
        s_timer = lv_timer_create(timer_cb, DICT_POLL_MS, NULL);
    lv_timer_resume(s_timer);
    LOG_I("hold: mic on (payload %u)", ble_pc_link_max_payload());
}

/* Button events go to the desktop log too ({"dbg":…}): this watch has no
   serial console, and a hold that ends early is only diagnosable from there. */
static uint32_t s_press_tick;
static void btn_trace(const char *what)
{
    char json[64];
    rt_snprintf(json, sizeof(json), "{\"dbg\":\"btn %s +%ums st%d\"}", what,
                (unsigned)lv_tick_elaps(s_press_tick), (int)s_state);
    ble_pc_link_send(json);
}

static void btn_event_cb(lv_event_t *e)
{
    switch (lv_event_get_code(e))
    {
    case LV_EVENT_PRESSED:
        s_press_tick = lv_tick_get();
        finger_down();
        break;
    case LV_EVENT_RELEASED:
    case LV_EVENT_PRESS_LOST:
        btn_trace(lv_event_get_code(e) == LV_EVENT_RELEASED ? "released" : "press_lost");
        if (s_state == DICT_LISTEN && !s_releasing)
        {
            s_releasing = true; /* timer_cb ends it after the grace */
            s_release_tick = lv_tick_get();
            if (s_ramp_us)
                motor_pattern_stop(); /* let go mid-warm-up: quiet at once */
        }
        break;
    default:
        break;
    }
}

/* -------------------------------------------------------------------------- */
/* public (GUI thread)                                                        */
/* -------------------------------------------------------------------------- */

void pc_dictation_btn_create(lv_obj_t *parent)
{
    if (parent == NULL)
        return;
    s_btn = lv_obj_create(parent);
    lv_obj_remove_style_all(s_btn);
    lv_obj_set_size(s_btn, 56, 56);
    lv_obj_align(s_btn, LV_ALIGN_RIGHT_MID, -34, 0);
    lv_obj_set_style_radius(s_btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_btn, lv_color_hex(0x333333), 0);
    lv_obj_set_style_bg_color(s_btn, lv_color_hex(0xFF3B30), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(s_btn, LV_OPA_60, 0);
    lv_obj_set_style_bg_opa(s_btn, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_clear_flag(s_btn, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_btn, LV_OBJ_FLAG_CLICKABLE);
    /* The finger may slide while talking: never hand the press to a scroller.
       PRESS_LOCK: LVGL re-searches the object under a held finger on every read
       unless the pressed one is locked, and the panel this press raises on
       lv_layer_top() then took it over — PRESS_LOST 100-180 ms into every hold,
       before the mic had sent a single frame (first real-hw test, 2026-12-08). */
    lv_obj_clear_flag(s_btn, LV_OBJ_FLAG_SCROLL_CHAIN | LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_flag(s_btn, LV_OBJ_FLAG_PRESS_LOCK);
    lv_obj_set_ext_click_area(s_btn, 8);
    lv_obj_add_event_cb(s_btn, btn_event_cb, LV_EVENT_ALL, NULL);
    lv_obj_t *img = lv_img_create(s_btn);
    lv_img_set_src(img, &icon_mic);
    lv_obj_center(img);
    lv_obj_clear_flag(img, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_btn, LV_OBJ_FLAG_HIDDEN);
}

void pc_dictation_btn_destroy(void)
{
    /* The button goes with the mouse layer; a recording in flight ends with it. */
    if (s_state == DICT_LISTEN)
        finger_up();
    s_btn = NULL;
}

void pc_dictation_btn_sync(bool touchpad_clear)
{
    if (s_btn == NULL || !lv_obj_is_valid(s_btn))
        return;
    /* Never hide it under a held finger. */
    bool want = s_state == DICT_LISTEN || (touchpad_clear && ble_pc_link_app_ready());
    bool hidden = lv_obj_has_flag(s_btn, LV_OBJ_FLAG_HIDDEN);
    if (want && hidden)
    {
        lv_obj_clear_flag(s_btn, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_btn);
    }
    else if (!want && !hidden)
    {
        lv_obj_add_flag(s_btn, LV_OBJ_FLAG_HIDDEN);
    }
}

bool pc_dictation_busy(void)
{
    return s_state != DICT_IDLE;
}

void pc_dictation_test_json(const char *json)
{
    cJSON *root = cJSON_Parse(json);
    cJSON *n = root ? cJSON_GetObjectItem(root, "dtest") : NULL;
    int cmd = cJSON_IsNumber(n) ? n->valueint : -1;
    cJSON_Delete(root);
    LOG_I("desktop test %d (state %d)", cmd, (int)s_state);
    switch (cmd)
    {
    case 1:
        finger_down();
        break;
    case 0:
        finger_up();
        break;
    case 2:
        send_cb(NULL);
        break;
    case 3:
        cancel_cb(NULL);
        break;
    default:
        break;
    }
}
