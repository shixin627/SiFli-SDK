/**
 * @file pc_link.c
 * @brief Lite watch OS: computer link — connection identity, pairing, the
 *        multitask gesture and the computer's window list. See pc_link.h.
 */
#include <rtthread.h>
#include <rthw.h>
#include <stdlib.h>
#include <string.h>
#include <cJSON.h>
#include "lvgl.h"
#include "pc_link.h"
#include "ble_hid.h"
#include "ui_handler.h"
#include "watch_global_data.h"

#define DBG_TAG "pc_link"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* HID Keyboard page usages used by the multitask gesture. */
#define HID_USAGE_LCTRL 0xE0
#define HID_USAGE_LGUI 0xE3
#define HID_USAGE_TAB 0x2B
#define HID_USAGE_ESC 0x29
#define HID_USAGE_UP 0x52
#define HID_USAGE_LSHIFT 0xE1
#define HID_USAGE_LALT 0xE2
#define HID_KEY_GAP_MS 30

#ifndef BSP_USING_PC_SIMULATOR
extern uint8_t get_main_phonepeer_conn_idx(void);
extern bool ble_app_link_is_up(uint8_t conn_idx);
extern bool ble_app_link_is_phone(uint8_t conn_idx);
extern bool ble_app_phone_addr_known(void);
extern void ble_app_second_link_allow(bool on);
extern void ble_app_pc_pairing_stop(void);
extern void ble_app_pc_pairing_start(void);
extern void ble_app_pc_pairing_done(void);
#endif

/* -------------------------------------------------------------------------- */
/* link                                                                       */
/* -------------------------------------------------------------------------- */

#ifdef BSP_USING_PC_SIMULATOR
/* Sim: `pc_fake 1|2|3` pretends a computer is linked on conn 1 (UI only).
   1 = plus three fake windows, 3 = seven (wheel wrap-around), 2 = nothing
   synced, 0 = off. */
static bool s_sim_pc;
static void pc_fake(int argc, char **argv)
{
    s_sim_pc = argc > 1 && (argv[1][0] == '1' || argv[1][0] == '2' || argv[1][0] == '3');
    rt_kprintf("pc_fake %d\n", s_sim_pc);
    if (s_sim_pc && argv[1][0] == '1')
    {
        static const char fake[] = "{\"name\":\"Sim PC\",\"os\":\"win\",\"t\":["
                               "[\"README.md - VS Code\",\"Code\"],"
                               "[\"Inbox - Outlook\",\"Outlook\"],"
                               "[\"Skaiwalk\",\"Chrome\"]]}";
        pc_link_post_tasks_json((const uint8_t *)fake, sizeof(fake) - 1);
    }
    if (s_sim_pc && argv[1][0] == '3')
    {
        static const char fake7[] = "{\"name\":\"Sim PC\",\"os\":\"win\",\"t\":["
                                    "[\"README.md - VS Code\",\"Code\"],"
                                    "[\"Inbox - Outlook\",\"Outlook\"],"
                                    "[\"Skaiwalk - Pull request #42\",\"Chrome\"],"
                                    "[\"Q4 plan.xlsx\",\"Excel\"],"
                                    "[\"會議記錄\",\"印象筆記\"],"
                                    "[\"Terminal\",\"Windows Terminal\"],"
                                    "[\"Spotify Premium\",\"Spotify\"]]}";
        pc_link_post_tasks_json((const uint8_t *)fake7, sizeof(fake7) - 1);
    }
}
MSH_CMD_EXPORT(pc_fake, sim: fake a connected computer);

/* Sim: `pc_np [title [artist [0|1]]]` = the desktop app's now-playing ({"np"});
   no title = nothing playing. */
static void pc_np(int argc, char **argv)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *np = cJSON_AddObjectToObject(root, "np");
    if (argc > 1)
    {
        cJSON_AddStringToObject(np, "t", argv[1]);
        cJSON_AddStringToObject(np, "a", argc > 2 ? argv[2] : "");
        cJSON_AddNumberToObject(np, "p", argc > 3 ? atoi(argv[3]) : 1);
    }
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (json)
    {
        pc_link_post_now_playing_json((const uint8_t *)json, (uint16_t)strlen(json));
        cJSON_free(json);
    }
}
MSH_CMD_EXPORT(pc_np, sim: fake the computer now-playing);
#endif

uint8_t pc_link_conn_idx(void)
{
#ifdef BSP_USING_PC_SIMULATOR
    if (s_sim_pc)
        return 1;
#else
    /* The computer is an up link that is not the phone and either wrote a HID
       CCCD this session, or — once the phone's address is known — has a
       different peer address. The CCCD alone is not enough: a bonded Windows
       host does not rewrite it after the watch reboots (2026-12-05: computer
       linked, watch said "not connected"). Before the phone has logged in this
       boot an unsubscribed link could still be the phone, so it is not
       claimed until then. */
    uint8_t phone = get_main_phonepeer_conn_idx();
    uint8_t subs = ble_hid_subscriber_mask();
    for (uint8_t i = 0; i < 8; i++)
    {
        if (i == phone || !ble_app_link_is_up(i))
            continue;
        if (subs & (1u << i))
            return i;
        if (ble_app_phone_addr_known() && !ble_app_link_is_phone(i))
            return i;
    }
#endif
    return 0xFF;
}

bool pc_link_connected(void)
{
    return pc_link_conn_idx() != 0xFF;
}

#if !defined(BSP_USING_PC_SIMULATOR) && defined(RT_USING_FINSH)
/* Real hw (console builds): why is / isn't a computer recognised? */
static void pc_diag(void)
{
    extern void ble_app_link_dump(void);
    ble_app_link_dump();
    rt_kprintf("hid sub_mask=0x%02x hid_conn=%d -> pc conn=%d\n", ble_hid_subscriber_mask(),
               ble_hid_get_conn_idx(), pc_link_conn_idx());
}
MSH_CMD_EXPORT(pc_diag, dump phone / computer link detection);
#endif

bool pc_link_select_hid_target(void)
{
    uint8_t idx = pc_link_conn_idx();
    if (idx == 0xFF)
        return false;
    /* Direct BLE HID to the computer — never the phone-relayed mouse route. */
    ble_hid_mouse_set_app_route(false);
    ble_hid_mouse_set_web_route(false);
    ble_hid_set_conn_idx(idx);
#ifndef BSP_USING_PC_SIMULATOR
    ble_hid_assume_subscribed(idx);
#endif
    return true;
}

/* Last time something wanted the computer link fast (touchpad, air mouse, dictation).
   Written by the GUI thread and the pc_link worker; read by the worker. */
static volatile rt_tick_t s_ptr_want_tick;

void pc_link_request_pointer_link(void)
{
    s_ptr_want_tick = rt_tick_get();
#ifndef BSP_USING_PC_SIMULATOR
    extern void ble_app_link_request_pointer_params(uint8_t conn_idx);
    uint8_t idx = pc_link_conn_idx();
    if (idx != 0xFF)
        ble_app_link_request_pointer_params(idx);
#endif
}

/* "PC link 15.00ms lat4 max 45.00 upd 2" for the Development page, so a laggy
   cursor can be checked against the interval the computer is using right then. */
void pc_link_param_text(char *buf, size_t cap)
{
    uint8_t idx = pc_link_conn_idx();
    if (idx == 0xFF)
    {
        rt_snprintf(buf, cap, "PC link: not connected");
        return;
    }
#ifdef BSP_USING_PC_SIMULATOR
    rt_snprintf(buf, cap, "PC link: sim (conn %d)", idx);
#else
    extern bool ble_app_link_param_info(uint8_t conn_idx, uint16_t *intv, uint16_t *lat,
                                        uint16_t *intv_max, uint8_t *updates);
    uint16_t iv, lat, mx;
    uint8_t upd;
    if (!ble_app_link_param_info(idx, &iv, &lat, &mx, &upd))
    {
        rt_snprintf(buf, cap, "PC link: down");
        return;
    }
    /* Units of 1.25 ms -> ms with two decimals. */
    rt_snprintf(buf, cap, "PC link %d.%02dms lat%d\nmax %d.%02dms upd %d", iv * 125 / 100,
                iv * 125 % 100, lat, mx * 125 / 100, mx * 125 % 100, upd);
#endif
}

/* Pairing state, GUI thread only. Pairing advertising backs off on its own
   (fast 10 s, then medium), but the UI toggle should not pretend to pair
   forever: PC_PAIR_TIMEOUT_MS after a start it is stopped for real. A computer
   connecting ends it too. */
#define PC_PAIR_TIMEOUT_MS (3 * 60 * 1000)
static bool s_pairing;
static uint32_t s_pair_tick;

void pc_link_pair_start(void)
{
    s_pairing = true;
    s_pair_tick = lv_tick_get();
#ifndef BSP_USING_PC_SIMULATOR
    LOG_I("pair computer: advertising");
    ble_app_pc_pairing_start();
#endif
}

void pc_link_pair_stop(void)
{
    if (!s_pairing)
        return;
    s_pairing = false;
#ifndef BSP_USING_PC_SIMULATOR
    LOG_I("pair computer: stopped");
    ble_app_pc_pairing_stop();
#endif
}

bool pc_link_pairing(void)
{
    if (!s_pairing)
        return false;
    if (pc_link_connected())
    {
        s_pairing = false;
#ifndef BSP_USING_PC_SIMULATOR
        ble_app_pc_pairing_done(); /* advertising back to its normal pace */
#endif
        return false;
    }
    if (lv_tick_elaps(s_pair_tick) >= PC_PAIR_TIMEOUT_MS)
    {
        pc_link_pair_stop();
        return false;
    }
    return true;
}

/* -------------------------------------------------------------------------- */
/* multitask gesture — worker thread (each key combo blocks ~150 ms)          */
/* -------------------------------------------------------------------------- */

enum
{
    PC_CMD_MT_ENTER = 1,
    PC_CMD_MT_EXIT,
    PC_CMD_SW_BEGIN, /* hold Alt (Cmd on Mac) + Tab = app switcher, 2nd app selected */
    PC_CMD_SW_NEXT,  /* Tab */
    PC_CMD_SW_PREV,  /* Shift+Tab */
    PC_CMD_SW_END,   /* release Alt/Cmd = switch to the selected app */
};

static void key_tap(uint8_t usage)
{
    BLE_HID_Keyboard_Key(usage, true);
    rt_thread_mdelay(HID_KEY_GAP_MS);
    BLE_HID_Keyboard_Key(usage, false);
    rt_thread_mdelay(HID_KEY_GAP_MS);
}

static rt_mq_t s_mq = RT_NULL;
static volatile bool s_mt_open;   /* we opened the multitask view */
static volatile bool s_mt_picked; /* a window was picked while it was open */
/* Per link: the BLE task reads the peer's Device Information (macOS answers
   "Apple Inc.", Windows has none) — see ble_pc_link_svc.c. Byte-sized, so the
   worker reads it without a lock. */
static volatile uint8_t s_peer_os[8];

void pc_link_set_peer_os(uint8_t conn_idx, pc_os_t os)
{
    if (conn_idx < sizeof(s_peer_os))
        s_peer_os[conn_idx] = (uint8_t)os;
}

static pc_os_t pc_link_os(void)
{
    uint8_t idx = pc_link_conn_idx();
    return idx < sizeof(s_peer_os) ? (pc_os_t)s_peer_os[idx] : PC_OS_WINDOWS;
}
static uint8_t s_sw_mod;          /* worker: modifier held by the app switcher */
static bool s_sw_active;          /* GUI: an app-switch drag is in progress */

/* The computer link's interval is whatever the computer picked (Windows: 45 ms,
   latency 2, measured 2026-12-07) until the watch asks. Asking only when the
   touchpad opened left the first strokes of every connection on 45 ms (cursor
   gaps > 50 ms), so the worker asks once the computer has been linked for
   PC_PTR_SETTLE_MS (encryption / HID setup done), and keeps checking: if the
   interval goes back up later the request goes out again (rate-limited in
   ble_app_link_request_pointer_params).
   Holding 15 ms for as long as the computer stays linked kept the watch radio
   waking every 75 ms all day — screen off, touchpad closed. So the worker keeps
   it fast only while something drives the computer (mouse mode, dictation), and
   PC_PTR_IDLE_MS after the last of that asks once for the idle parameters
   (45-60 ms, ble_app_link_request_idle_params). Opening the touchpad asks for
   15 ms again before the mouse layer comes up (pc_touchpad mouse_enter); the
   first stroke can still land on the slow interval for the ~0.5 s the update
   takes — the price of not holding it fast while idle. */
#define PC_PTR_POLL_MS 1000
#define PC_PTR_SETTLE_MS 2000
#define PC_PTR_IDLE_MS 30000

bool pc_link_pointer_busy(void)
{
    extern bool app_control_get_mouse_mode(void);
    return app_control_get_mouse_mode() && pc_link_connected();
}

/* KEY_POINTER_BUSY to the phone on every change, and once more after the phone
   (re)logs in — it treats a disconnect as "not busy". Worker thread: never the
   BLE task (commu_send_* may block on the TX queue). */
static void pc_link_pointer_busy_poll(void)
{
#ifndef BSP_USING_PC_SIMULATOR
    extern void commu_send_pointer_busy(bool on);
    static int8_t s_sent = -1;
    static bool s_phone_was_up;
    bool phone_up = SkaiWatchSys.connected_to_phone;
    if (!phone_up)
    {
        s_phone_was_up = false;
        s_sent = -1;
        return;
    }
    bool busy = pc_link_pointer_busy();
    if (!s_phone_was_up || s_sent != (int8_t)busy)
    {
        s_phone_was_up = true;
        s_sent = (int8_t)busy;
        commu_send_pointer_busy(busy);
    }
#endif
}

static void pc_link_pointer_link_poll(void)
{
#ifndef BSP_USING_PC_SIMULATOR
    static uint8_t s_idx = 0xFF;
    static rt_tick_t s_since;
    uint8_t idx = pc_link_conn_idx();
    if (idx != s_idx)
    {
        s_idx = idx;
        s_since = rt_tick_get();
        return;
    }
    if (idx == 0xFF || rt_tick_get() - s_since < rt_tick_from_millisecond(PC_PTR_SETTLE_MS))
        return;
    extern bool app_control_get_mouse_mode(void);
    extern void ble_app_link_request_idle_params(uint8_t conn_idx);
    if (app_control_get_mouse_mode() || pc_dictation_busy())
        pc_link_request_pointer_link();
    else if (rt_tick_get() - s_ptr_want_tick >= rt_tick_from_millisecond(PC_PTR_IDLE_MS))
        ble_app_link_request_idle_params(idx);
#endif
}

static void pc_link_worker(void *param)
{
    (void)param;
    uint8_t cmd;
    rt_tick_t last_poll = rt_tick_get();
    while (1)
    {
        rt_err_t got = rt_mq_recv(s_mq, &cmd, sizeof(cmd), rt_tick_from_millisecond(PC_PTR_POLL_MS));
        /* Polls run every PC_PTR_POLL_MS even while commands keep arriving. */
        if (rt_tick_get() - last_poll >= rt_tick_from_millisecond(PC_PTR_POLL_MS))
        {
            last_poll = rt_tick_get();
            pc_link_pointer_link_poll();
            pc_link_pointer_busy_poll();
        }
        if (got != RT_EOK)
            continue;
        if (!pc_link_select_hid_target())
        {
            LOG_W("multitask cmd %d: no computer connected", cmd);
            continue;
        }
        if (cmd == PC_CMD_MT_ENTER)
        {
            /* TODO(stage 2): a Windows Precision Touchpad descriptor would let
               us stream a real three-finger swipe that follows the finger;
               until then the system shortcut opens the same view. */
            if (pc_link_os() == PC_OS_MAC)
                BLE_HID_Keyboard_Combo(HID_USAGE_LCTRL, HID_USAGE_UP); /* Mission Control */
            else
                BLE_HID_Keyboard_Combo(HID_USAGE_LGUI, HID_USAGE_TAB);
        }
        else if (cmd == PC_CMD_MT_EXIT)
        {
            BLE_HID_Keyboard_Combo(0, HID_USAGE_ESC);
        }
        else if (cmd == PC_CMD_SW_BEGIN)
        {
            s_sw_mod = (pc_link_os() == PC_OS_MAC) ? HID_USAGE_LGUI : HID_USAGE_LALT;
            BLE_HID_Keyboard_Key(s_sw_mod, true);
            rt_thread_mdelay(HID_KEY_GAP_MS);
            key_tap(HID_USAGE_TAB);
        }
        else if (cmd == PC_CMD_SW_NEXT && s_sw_mod)
        {
            key_tap(HID_USAGE_TAB);
        }
        else if (cmd == PC_CMD_SW_PREV && s_sw_mod)
        {
            BLE_HID_Keyboard_Key(HID_USAGE_LSHIFT, true);
            rt_thread_mdelay(HID_KEY_GAP_MS);
            key_tap(HID_USAGE_TAB);
            BLE_HID_Keyboard_Key(HID_USAGE_LSHIFT, false);
        }
        else if (cmd == PC_CMD_SW_END && s_sw_mod)
        {
            BLE_HID_Keyboard_Key(s_sw_mod, false);
            s_sw_mod = 0;
        }
    }
}

static void pc_link_post(uint8_t cmd)
{
    if (s_mq == RT_NULL)
        return;
    if (rt_mq_send(s_mq, &cmd, sizeof(cmd)) != RT_EOK)
        LOG_W("cmd %d dropped (queue full)", cmd);
}

void pc_link_multitask_enter(void)
{
    if (!pc_link_connected())
        return;
    s_mt_open = true;
    s_mt_picked = false;
    pc_link_post(PC_CMD_MT_ENTER);
}

/* ---- app switcher (bottom bar drag in the trackpad) ---------------------- */

bool pc_link_app_switch_begin(void)
{
    if (s_sw_active || !pc_link_connected())
        return false;
    s_sw_active = true;
    pc_link_post(PC_CMD_SW_BEGIN);
    return true;
}

void pc_link_app_switch_step(int dir)
{
    if (s_sw_active && dir != 0)
        pc_link_post(dir > 0 ? PC_CMD_SW_NEXT : PC_CMD_SW_PREV);
}

void pc_link_app_switch_end(void)
{
    if (!s_sw_active)
        return;
    s_sw_active = false;
    pc_link_post(PC_CMD_SW_END);
}

/* Any left button going down on the computer while its multitask view is open:
   the view closes itself on that click (a window was clicked, or the backdrop),
   so leaving must not send another Esc into whatever is now in front. Called
   from the HID send path (ble_hid.c), possibly off the GUI thread: one flag. */
void pc_link_pointer_pressed(void)
{
    if (s_mt_open)
        s_mt_picked = true;
}

bool pc_link_multitask_dismissed(void)
{
    return s_mt_open && s_mt_picked;
}

bool pc_link_multitask_open(void)
{
    return s_mt_open && !s_mt_picked;
}

void pc_link_multitask_exit(void)
{
    if (!s_mt_open)
        return;
    s_mt_open = false;
    if (s_mt_picked)
        return; /* the desktop closed the view when it activated the window */
    pc_link_post(PC_CMD_MT_EXIT);
}

/* -------------------------------------------------------------------------- */
/* window list                                                                */
/* -------------------------------------------------------------------------- */

static pc_task_t s_tasks[PC_TASKS_MAX];
static int s_task_count;
static char s_name[32];
static void (*s_listener)(void);

int pc_link_task_count(void) { return s_task_count; }

const pc_task_t *pc_link_task(int index)
{
    return (index >= 0 && index < s_task_count) ? &s_tasks[index] : NULL;
}

const char *pc_link_name(void) { return s_name; }

void pc_link_set_tasks_listener(void (*cb)(void)) { s_listener = cb; }


/* Copy a JSON string, cut on a UTF-8 character boundary (half a character
   at the end would draw as garbage). */
static void copy_str(char *dst, size_t cap, const cJSON *j)
{
    const char *src = cJSON_IsString(j) ? j->valuestring : "";
    size_t n = strlen(src);
    if (n >= cap)
    {
        n = cap - 1;
        while (n > 0 && ((uint8_t)src[n] & 0xC0) == 0x80)
            n--; /* src[n] starts the cut-off part: back up to a lead byte */
    }
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static void pc_link_set_tasks_json(const char *json)
{
    cJSON *root = cJSON_Parse(json);
    cJSON *list = root ? cJSON_GetObjectItem(root, "t") : NULL;
    if (!cJSON_IsObject(root) || !cJSON_IsArray(list))
    {
        LOG_W("pc tasks: malformed payload");
        cJSON_Delete(root);
        return;
    }
    copy_str(s_name, sizeof(s_name), cJSON_GetObjectItem(root, "name"));
    {
        /* The desktop app knows its own OS for sure; it overrides the guess. */
        cJSON *os = cJSON_GetObjectItem(root, "os");
        if (cJSON_IsString(os))
            pc_link_set_peer_os(pc_link_conn_idx(),
                                strcmp(os->valuestring, "mac") == 0 ? PC_OS_MAC : PC_OS_WINDOWS);
    }
    s_task_count = 0;
    cJSON *row = NULL;
    cJSON_ArrayForEach(row, list)
    {
        if (s_task_count >= PC_TASKS_MAX)
            break;
        if (!cJSON_IsArray(row))
            continue;
        pc_task_t *t = &s_tasks[s_task_count++];
        copy_str(t->title, sizeof(t->title), cJSON_GetArrayItem(row, 0));
        copy_str(t->app, sizeof(t->app), cJSON_GetArrayItem(row, 1));
    }
    cJSON_Delete(root);
    LOG_I("pc tasks: %d windows from '%s'", s_task_count, s_name);
    if (s_listener)
        s_listener();
}

/* Single-slot handoffs, BLE task → GUI thread: only the newest list (and the
   newest now-playing) matters, so one that arrives before the GUI took the
   previous one replaces it. Two slots so a song change never drops a list. */
static char *s_tasks_pending;
static char *s_np_pending;

static void post_slot(char **slot, const uint8_t *json, uint16_t len)
{
    if (json == NULL || len == 0)
        return;
    char *buf = (char *)rt_malloc((rt_size_t)len + 1);
    if (buf == NULL)
        return;
    memcpy(buf, json, len);
    buf[len] = '\0';
    rt_base_t level = rt_hw_interrupt_disable();
    char *old = *slot;
    *slot = buf;
    rt_hw_interrupt_enable(level);
    if (old != NULL)
        rt_free(old);
    lvgl_msg_t msg;
    msg.type = LVGL_MSG_TYPE_PC_TASKS_RAW;
    lvgl_send_msg(msg);
}

static char *take_slot(char **slot)
{
    rt_base_t level = rt_hw_interrupt_disable();
    char *buf = *slot;
    *slot = NULL;
    rt_hw_interrupt_enable(level);
    return buf;
}

void pc_link_post_tasks_json(const uint8_t *json, uint16_t len)
{
    post_slot(&s_tasks_pending, json, len);
}

void pc_link_post_now_playing_json(const uint8_t *json, uint16_t len)
{
    post_slot(&s_np_pending, json, len);
}

/* {"np":{"t":"title","a":"artist","p":1,"v":40}} ("v" = system volume) — anything missing reads as empty /
   paused, so {"np":{}} (or a malformed one) folds the header away. */
static void pc_link_apply_now_playing(const char *json)
{
    cJSON *root = cJSON_Parse(json);
    cJSON *np = root ? cJSON_GetObjectItem(root, "np") : NULL;
    cJSON *t = cJSON_IsObject(np) ? cJSON_GetObjectItem(np, "t") : NULL;
    cJSON *a = cJSON_IsObject(np) ? cJSON_GetObjectItem(np, "a") : NULL;
    cJSON *p = cJSON_IsObject(np) ? cJSON_GetObjectItem(np, "p") : NULL;
    char title[64], artist[64]; /* = hid_mouse's header cache */
    copy_str(title, sizeof(title), t);
    copy_str(artist, sizeof(artist), a);
    bool playing = (cJSON_IsNumber(p) && p->valueint != 0) || cJSON_IsTrue(p);
    LOG_I("pc now playing: '%s' / '%s' %s", title, artist, playing ? "playing" : "paused");
    hid_mouse_pc_media_set(title, artist, playing);
    cJSON *v = cJSON_IsObject(np) ? cJSON_GetObjectItem(np, "v") : NULL;
    if (cJSON_IsNumber(v))
        hid_mouse_pc_volume_set(v->valueint);
    if (root)
        cJSON_Delete(root);
}

void pc_link_apply_pending_tasks(void)
{
    char *np = take_slot(&s_np_pending);
    if (np != NULL)
    {
        pc_link_apply_now_playing(np);
        rt_free(np);
    }
    char *buf = take_slot(&s_tasks_pending);
    if (buf == NULL)
        return;
    if (strncmp(buf, "{\"dtest\"", 8) == 0)
        pc_dictation_test_json(buf); /* desktop-driven dictation test (pc_dictation.c) */
    else
        pc_link_set_tasks_json(buf);
    rt_free(buf);
}

/* The desktop app talks to the watch directly over the PC-link GATT service it
   subscribed to (ble_pc_link_svc.c, ADR-0022 §5) — no phone in between. Without
   the app running the request goes nowhere and the page keeps its "open the
   desktop app" line. */

bool pc_link_send_volume(int percent)
{
    char json[16];
    rt_snprintf(json, sizeof(json), "{\"vol\":%d}", percent);
    return ble_pc_link_send(json);
}

void pc_link_request_tasks(void)
{
    ble_pc_link_send("{\"req\":1}");
}

void pc_link_pick_task(int index)
{
    if (index < 0 || index >= s_task_count)
        return;
    if (s_mt_open)
        s_mt_picked = true;
    char json[24];
    rt_snprintf(json, sizeof(json), "{\"pick\":%d}", index);
    ble_pc_link_send(json);
}

/* -------------------------------------------------------------------------- */

static int pc_link_init(void)
{
    s_mq = rt_mq_create("pc_link", sizeof(uint8_t), 16, RT_IPC_FLAG_FIFO);
    rt_thread_t tid = rt_thread_create("pc_link", pc_link_worker, RT_NULL, 1024,
                                       20, RT_THREAD_TICK_DEFAULT);
    if (s_mq == RT_NULL || tid == RT_NULL)
    {
        LOG_E("init failed");
        return -RT_ENOMEM;
    }
    rt_thread_startup(tid);
#ifndef BSP_USING_PC_SIMULATOR
    /* The lite OS keeps a slot open for the computer next to the phone. */
    ble_app_second_link_allow(true);
#endif
    return RT_EOK;
}
INIT_APP_EXPORT(pc_link_init);
