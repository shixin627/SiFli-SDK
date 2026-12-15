/*
 * face_widget — the widget strip under the earth face's skyline (lite OS, ADR-0023,
 * templates / actions / wire v2 per ADR-0024).
 *
 * Threads: face_widget_post_json() / face_widget_phone_caps() run on the BLE side;
 * everything else runs on the GUI thread (the post hands the payload over through a
 * single slot + LVGL_MSG_TYPE_FACE_WIDGET_RAW, like pc_link's task list). The timer
 * alarm runs on the soft-timer thread and only buzzes.
 *
 * The current cards are kept in FW_FILE so the strip survives a reboot or a dropped
 * phone; a card older than its "stale" seconds is dimmed.
 */
#include <rtthread.h>
#include <rthw.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <cJSON.h>
#include "lvgl.h"
#include "face_widget.h"
#include "face_widget_icons.h"
#include "pc_link.h" /* TP_LATENCY_BENCH */
#include "ui_handler.h"
#include "ui_helper.h"
#include "lv_ext_resource_manager.h"
#include "watch_global_data.h"
#include "skai/skai_haptic.h"
#ifndef BSP_USING_PC_SIMULATOR
#include <dfs_posix.h>
#include "communicate_task.h"
#endif

#define DBG_TAG "face_wgt"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ---- limits (the phone trims; the watch still never trusts the input) ---- */
#define FW_MAX_CARDS 6
#define FW_JSON_MAX 1024
#define FW_ID_MAX 15     /* bytes, [A-Za-z0-9_.-] */
#define FW_TITLE_CP 24   /* code points */
#define FW_SUB_CP 32
#define FW_AT_CP 8
#define FW_MAX_GAUGES 3
#define FW_GAUGE_LBL_CP 4
#define FW_MAX_ACTS 4
#define FW_ACT_LBL_CP 6
#define FW_CARD_ITEMS 2   /* list rows drawn on the card */
#define FW_DETAIL_ITEMS 12 /* rows on the detail page */
#define FW_ITEM_GROUP_CP 8 /* check list: the group a row sits under ("aisle") */
#define FW_ITEM_CP 24
#define FW_ITEM_ACC_CP 8
/* Bench switch (like TP_LATENCY_BENCH): 1 = when no widget data exists, show the
   demo cards at boot without saving them — the watch build has no MSH, so this is
   how the strip is checked on hardware without the phone. Must be 0 in anything
   that is committed / released. */
#ifndef FACE_WIDGET_DEMO
#define FACE_WIDGET_DEMO 0
#endif

#define FW_FILE "/widgets.json"
#define FW_FILE_TMP "/widgets.tmp"
#define FW_FILE_MAX 16384 /* sanity bound; a full strip serialises to well under this */

/* ---- refresh requests ---- */
#define FW_REQ_AGE_S 300     /* ask only when our data is older than this */
#define FW_REQ_GAP_S 60      /* and never more often than this */
#define FW_MENU_IDLE_MS 10000 /* an untouched action menu closes itself */
#define FW_DETAIL_IDLE_MS 30000 /* and so does a detail page */

/* ---- geometry: below the skyline of a 466x466 round screen. Card y 352..424:
   the bottom edge's straight part (x +-116) and its rounded corners stay inside
   the circle (half-chord ~133 px at y 424; corner tip ~230 px from the centre). ---- */
#define FW_CARD_W 280
#define FW_CARD_H 72
#define FW_CARD_R 24 /* the notification card's 80 px corner at 252 px tall, scaled */
#define FW_DOTS_H 12
#define FW_STRIP_BOTTOM 30 /* screen bottom -> strip bottom */
#define FW_HIT_MARGIN 8
#define FW_ICON_D 44
#define FW_BAR_H 3
#define FW_GAUGE_D 42
#define FW_HEAD_ICON 16 /* list header: the tile shrunk to one text line */

/* ---- the notification card's glass look (message_widget_bg, 442x252), measured
   from its alpha: a white overlay — 1 px rim at ~63 %, an inner glow fading from
   ~24 % to the ~3 % fill over ~15 px. The bitmap only scales uniformly (it would be
   148 px tall at this width), so the look is rebuilt from styles: the rim + thin
   inset bands that step the glow down. Each band's opa = measured alpha minus the
   fill it sits on; 2 px steps — 4 px steps read as a second frame, not a glow. */
#define FW_GLASS_FILL_OPA 8
#define FW_GLASS_RIM_OPA 160
static const struct
{
    uint8_t inset, width, opa;
} s_glow[] = {
    {1, 2, 49},  /* px 1-2   (60, 55)     */
    {3, 2, 39},  /* px 3-4   (50, 45)     */
    {5, 2, 29},  /* px 5-6   (40, 35)     */
    {7, 2, 22},  /* px 7-8   (31, 28)     */
    {9, 2, 15},  /* px 9-10  (25, 22)     */
    {11, 3, 9},  /* px 11-13 (19, 17, 14) */
};

/* Wire "t" values (ADR-0024 §2). Unknown ones are skipped. */
typedef enum
{
    FW_T_STAT = 0,
    FW_T_EVENT,
    FW_T_STATUS,
    FW_T_TIMER,
    FW_T_GAUGE,
    FW_T_MEDIA,
    FW_T_LIST,
    FW_T_CHECK,
} fw_type_t;

static const char *const s_type_names[] = {"stat",  "event", "status", "timer",
                                           "gauge", "media", "list",   "check"};

typedef enum
{
    FW_ICON_GENERIC = 0,
    FW_ICON_GITHUB,
    FW_ICON_CALENDAR,
    FW_ICON_CHECK,
    FW_ICON_X,
    FW_ICON_DOT,
    FW_ICON_TIMER,
    FW_ICON_MUSIC,
    FW_ICON_WEATHER,
    FW_ICON_CPU,
    FW_ICON_LINEAR,
    FW_ICON_JIRA,
    FW_ICON_TODOIST,
    FW_ICON_UNREAD,
} fw_icon_t;

static const char *const s_icon_names[] = {"",      "github", "calendar", "check",   "x",
                                           "dot",   "timer",  "music",    "weather", "cpu",
                                           "linear", "jira",  "todoist",  "unread"};

typedef struct
{
    char label[FW_GAUGE_LBL_CP * 4 + 1];
    uint16_t permille; /* 0..1000 */
    uint8_t color;
} fw_gauge_t;

typedef struct
{
    char id[FW_ID_MAX + 1];
    char label[FW_ACT_LBL_CP * 4 + 1];
} fw_act_t;

/* One list row (Widget.List.Item): title + a short right-side accessory. */
typedef struct
{
    char id[FW_ID_MAX + 1];
    char title[FW_ITEM_CP * 4 + 1];
    char acc[FW_ITEM_ACC_CP * 4 + 1];
    char group[FW_ITEM_GROUP_CP * 4 + 1];
    uint8_t color;
    bool done; /* check list */
} fw_item_t;

typedef struct
{
    char id[FW_ID_MAX + 1];
    uint8_t type;  /* fw_type_t */
    uint8_t icon;  /* fw_icon_t */
    uint8_t color; /* palette index */
    bool tap_phone; /* v1 "tap":"phone" */
    bool playing;   /* media */
    uint8_t n_gauge;
    uint8_t n_act;
    uint8_t n_item;
    char title[FW_TITLE_CP * 4 + 1];
    char sub[FW_SUB_CP * 4 + 1];
    char at[FW_AT_CP * 4 + 1];
    uint32_t start;   /* event: epoch s (phone clock); 0 = none */
    uint32_t end;     /* event end / timer: running until (phone clock), 0 = not running */
    uint32_t dur;     /* timer: preset s; media: track length s */
    uint32_t left;    /* timer: s left while paused (0 = not paused) */
    uint32_t pos;     /* media: position s at `obs` */
    uint32_t obs;     /* media: phone epoch when `pos` was observed */
    uint32_t stale_s; /* 0 = never stale */
    fw_gauge_t gauge[FW_MAX_GAUGES];
    fw_act_t act[FW_MAX_ACTS];
    fw_item_t item[FW_CARD_ITEMS];
} fw_card_t;

/* ---- data (GUI thread) ---- */
static fw_card_t s_cards[FW_MAX_CARDS];
static fw_card_t s_tmp[FW_MAX_CARDS]; /* parse scratch: too big for the stack */
static uint8_t s_count;
static uint32_t s_seq;      /* seq of the last full payload; 0 after a put/del */
static bool s_have;         /* a payload was received / loaded */
static uint32_t s_rx_time;  /* watch time() when it arrived */
static int32_t s_clock_off; /* phone epoch - watch time() */
static uint32_t s_last_req;
static bool s_loaded;       /* FW_FILE read once */

/* ---- BLE -> GUI ---- */
static char *s_pending;
static volatile bool s_phone_caps;

/* ---- UI (GUI thread) ---- */
static lv_obj_t *s_parent; /* the face background we live in */
static lv_obj_t *s_strip;
static lv_obj_t *s_track;
static lv_obj_t *s_card[FW_MAX_CARDS];
static lv_obj_t *s_sub_lbl[FW_MAX_CARDS];
static lv_obj_t *s_bar[FW_MAX_CARDS]; /* timer / media progress fill */
static lv_obj_t *s_dot[FW_MAX_CARDS];
static lv_timer_t *s_ticker;          /* 1 Hz while a timer runs / media plays */
static uint8_t s_page;
static lv_coord_t s_drag_base;
static lv_coord_t s_drag_dx; /* last drag offset seen */
static lv_coord_t s_drag_vx; /* its change over the last indev read (flick speed) */

/* ---- action menu (GUI thread) ---- */
static lv_obj_t *s_menu;
static lv_timer_t *s_menu_timer;
static char s_menu_card[FW_ID_MAX + 1];

/* ---- detail page (GUI thread): the full list behind a list card ---- */
static lv_obj_t *s_detail;
static lv_obj_t *s_detail_list;
static lv_obj_t *s_detail_note;
static lv_obj_t *s_detail_close;
static lv_timer_t *s_detail_timer;
static char s_detail_card[FW_ID_MAX + 1];
static fw_item_t s_detail_items[FW_DETAIL_ITEMS];
static uint8_t s_detail_n;
static bool s_detail_check; /* rows toggle instead of opening */
static uint8_t s_detail_color;
static uint16_t s_toggles_sent; /* check rows ticked / unticked on the watch (bench) */

/* ---- timer alarm (soft timer thread) ---- */
static struct rt_timer s_alarm;
static bool s_alarm_inited;

static const uint32_t s_palette[8] = {
    0x8E8E93, /* 0 gray   */
    0xFF453A, /* 1 red    */
    0x30D158, /* 2 green  */
    0xFF9F0A, /* 3 orange */
    0x0A84FF, /* 4 blue   */
    0xBF5AF2, /* 5 purple */
    0x40C8E0, /* 6 teal   */
    0xFFD60A, /* 7 yellow */
};

static uint32_t watch_now(void)
{
    return (uint32_t)time(NULL);
}

/* Now on the phone's clock: every epoch in a payload is the phone's. */
static int64_t phone_now(void)
{
    return (int64_t)watch_now() + s_clock_off;
}

/* ======================================================================== */
/* Parsing                                                                  */
/* ======================================================================== */

/* Copy at most max_cp UTF-8 code points (and cap-1 bytes) without splitting one. */
static void utf8_copy(char *dst, size_t cap, const char *src, size_t max_cp)
{
    size_t o = 0, cp = 0;
    if (src != NULL)
    {
        const unsigned char *s = (const unsigned char *)src;
        while (*s && cp < max_cp)
        {
            size_t n = *s < 0x80 ? 1 : (*s & 0xE0) == 0xC0 ? 2 : (*s & 0xF0) == 0xE0 ? 3 :
                                   (*s & 0xF8) == 0xF0     ? 4 : 0;
            if (n == 0 || o + n >= cap)
                break;
            for (size_t k = 1; k < n; k++)
                if ((s[k] & 0xC0) != 0x80)
                    goto done; /* truncated / invalid sequence */
            memcpy(dst + o, s, n);
            o += n;
            s += n;
            cp++;
        }
    }
done:
    dst[o] = '\0';
}

static const char *json_str(const cJSON *obj, const char *name)
{
    const cJSON *it = cJSON_GetObjectItem(obj, name);
    return cJSON_IsString(it) ? it->valuestring : NULL;
}

static uint32_t json_u32(const cJSON *obj, const char *name)
{
    const cJSON *it = cJSON_GetObjectItem(obj, name);
    if (!cJSON_IsNumber(it) || it->valuedouble < 0 || it->valuedouble > 4294967295.0)
        return 0;
    return (uint32_t)it->valuedouble;
}

/* 0..1 -> 0..1000; anything else clamps. */
static uint16_t json_permille(const cJSON *obj, const char *name)
{
    const cJSON *it = cJSON_GetObjectItem(obj, name);
    if (!cJSON_IsNumber(it) || !(it->valuedouble > 0))
        return 0;
    return it->valuedouble >= 1.0 ? 1000 : (uint16_t)(it->valuedouble * 1000.0 + 0.5);
}

static bool id_ok(const char *id)
{
    size_t n = id ? strlen(id) : 0;
    if (n == 0 || n > FW_ID_MAX)
        return false;
    for (size_t i = 0; i < n; i++)
    {
        char c = id[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
              c == '_' || c == '.' || c == '-'))
            return false;
    }
    return true;
}

static int name_index(const char *s, const char *const *names, int count)
{
    if (s != NULL)
        for (int i = 0; i < count; i++)
            if (strcmp(s, names[i]) == 0)
                return i;
    return -1;
}

#define ARRAY_LEN(a) ((int)(sizeof(a) / sizeof((a)[0])))

/* An "items" array -> out[] (at most max rows; rows need an id). */
static uint8_t parse_items(const cJSON *arr, fw_item_t *out, uint8_t max)
{
    uint8_t n = 0;
    const cJSON *it = NULL;
    cJSON_ArrayForEach(it, arr)
    {
        if (n >= max)
            break;
        const char *iid = json_str(it, "id");
        if (!cJSON_IsObject(it) || !id_ok(iid))
            continue;
        fw_item_t *o = &out[n++];
        memset(o, 0, sizeof(*o));
        strcpy(o->id, iid);
        utf8_copy(o->title, sizeof(o->title), json_str(it, "t"), FW_ITEM_CP);
        utf8_copy(o->acc, sizeof(o->acc), json_str(it, "a"), FW_ITEM_ACC_CP);
        o->color = (uint8_t)(json_u32(it, "c") & 7u);
        utf8_copy(o->group, sizeof(o->group), json_str(it, "g"), FW_ITEM_GROUP_CP);
        o->done = json_u32(it, "d") != 0;
    }
    return n;
}

/* One card object -> `c`. False = not a card we can draw (skipped). */
static bool parse_card(const cJSON *w, fw_card_t *c)
{
    const char *id = json_str(w, "id");
    int t = name_index(json_str(w, "t"), s_type_names, ARRAY_LEN(s_type_names));
    if (!cJSON_IsObject(w) || t < 0 || !id_ok(id))
        return false;
    memset(c, 0, sizeof(*c));
    c->type = (uint8_t)t;
    strcpy(c->id, id); /* id_ok: <= FW_ID_MAX */
    int icon = name_index(json_str(w, "icon"), s_icon_names, ARRAY_LEN(s_icon_names));
    c->icon = (uint8_t)(icon < 0 ? FW_ICON_GENERIC : icon);
    c->color = (uint8_t)(json_u32(w, "c") & 7u);
    const char *tap = json_str(w, "tap");
    c->tap_phone = tap != NULL && strcmp(tap, "phone") == 0;
    utf8_copy(c->title, sizeof(c->title), json_str(w, "title"), FW_TITLE_CP);
    utf8_copy(c->sub, sizeof(c->sub), json_str(w, "sub"), FW_SUB_CP);
    utf8_copy(c->at, sizeof(c->at), json_str(w, "at"), FW_AT_CP);
    c->start = json_u32(w, "start");
    c->end = json_u32(w, "end");
    c->dur = json_u32(w, "dur");
    c->left = json_u32(w, "left");
    c->pos = json_u32(w, "pos");
    c->obs = json_u32(w, "obs");
    c->playing = cJSON_IsTrue(cJSON_GetObjectItem(w, "play")) || json_u32(w, "play") != 0;
    c->stale_s = json_u32(w, "stale");

    const cJSON *g = NULL;
    cJSON_ArrayForEach(g, cJSON_GetObjectItem(w, "g"))
    {
        if (c->n_gauge >= FW_MAX_GAUGES)
            break;
        if (!cJSON_IsObject(g))
            continue;
        fw_gauge_t *o = &c->gauge[c->n_gauge++];
        utf8_copy(o->label, sizeof(o->label), json_str(g, "l"), FW_GAUGE_LBL_CP);
        o->permille = json_permille(g, "f");
        o->color = (uint8_t)(json_u32(g, "c") & 7u);
    }
    const cJSON *a = NULL;
    cJSON_ArrayForEach(a, cJSON_GetObjectItem(w, "act"))
    {
        if (c->n_act >= FW_MAX_ACTS)
            break;
        const char *aid = json_str(a, "id");
        if (!cJSON_IsObject(a) || !id_ok(aid))
            continue;
        fw_act_t *o = &c->act[c->n_act++];
        strcpy(o->id, aid);
        utf8_copy(o->label, sizeof(o->label), json_str(a, "label"), FW_ACT_LBL_CP);
        if (o->label[0] == '\0')
            strcpy(o->label, o->id);
    }
    c->n_item = parse_items(cJSON_GetObjectItem(w, "items"), c->item, FW_CARD_ITEMS);
    if (c->type == FW_T_GAUGE && c->n_gauge == 0)
        return false;
    if (c->type == FW_T_TIMER && c->dur == 0)
        return false;
    return true;
}

/* The "w" array -> out[]. False = shape wrong. */
static bool parse_cards(const cJSON *list, fw_card_t *out, uint8_t *count)
{
    if (!cJSON_IsArray(list))
        return false;
    uint8_t n = 0;
    const cJSON *w = NULL;
    cJSON_ArrayForEach(w, list)
    {
        if (n >= FW_MAX_CARDS)
            break;
        if (parse_card(w, &out[n]))
            n++;
    }
    *count = n;
    return true;
}

static int find_card(const char *id)
{
    for (int i = 0; i < s_count; i++)
        if (strcmp(s_cards[i].id, id) == 0)
            return i;
    return -1;
}

/* A timer runs on the watch: the phone's copy only carries the preset, so a card
   that comes back with the same id and preset keeps its running / paused state. */
static void keep_timer_state(fw_card_t *incoming)
{
    if (incoming->type != FW_T_TIMER || incoming->end != 0 || incoming->left != 0)
        return;
    int i = find_card(incoming->id);
    if (i >= 0 && s_cards[i].type == FW_T_TIMER && s_cards[i].dur == incoming->dur)
    {
        incoming->end = s_cards[i].end;
        incoming->left = s_cards[i].left;
    }
}

/* ======================================================================== */
/* Persistence: {"rx":<watch time>,"off":<clock offset>,"p":{"v":2,..,"w":[]}} */
/* ======================================================================== */

static void add_u32(cJSON *o, const char *name, uint32_t v)
{
    if (v != 0)
        cJSON_AddNumberToObject(o, name, (double)v);
}

static void add_str(cJSON *o, const char *name, const char *v)
{
    if (v[0] != '\0')
        cJSON_AddStringToObject(o, name, v);
}

static cJSON *card_to_json(const fw_card_t *c)
{
    cJSON *w = cJSON_CreateObject();
    if (w == NULL)
        return NULL;
    cJSON_AddStringToObject(w, "id", c->id);
    cJSON_AddStringToObject(w, "t", s_type_names[c->type]);
    add_str(w, "icon", s_icon_names[c->icon]);
    add_u32(w, "c", c->color);
    if (c->tap_phone)
        cJSON_AddStringToObject(w, "tap", "phone");
    add_str(w, "title", c->title);
    add_str(w, "sub", c->sub);
    add_str(w, "at", c->at);
    add_u32(w, "start", c->start);
    add_u32(w, "end", c->end);
    add_u32(w, "dur", c->dur);
    add_u32(w, "left", c->left);
    add_u32(w, "pos", c->pos);
    add_u32(w, "obs", c->obs);
    if (c->playing)
        cJSON_AddNumberToObject(w, "play", 1);
    add_u32(w, "stale", c->stale_s);
    if (c->n_gauge)
    {
        cJSON *arr = cJSON_AddArrayToObject(w, "g");
        for (uint8_t i = 0; arr && i < c->n_gauge; i++)
        {
            cJSON *g = cJSON_CreateObject();
            if (g == NULL)
                break;
            cJSON_AddStringToObject(g, "l", c->gauge[i].label);
            cJSON_AddNumberToObject(g, "f", c->gauge[i].permille / 1000.0);
            add_u32(g, "c", c->gauge[i].color);
            cJSON_AddItemToArray(arr, g);
        }
    }
    if (c->n_item)
    {
        cJSON *arr = cJSON_AddArrayToObject(w, "items");
        for (uint8_t i = 0; arr && i < c->n_item; i++)
        {
            cJSON *it = cJSON_CreateObject();
            if (it == NULL)
                break;
            cJSON_AddStringToObject(it, "id", c->item[i].id);
            cJSON_AddStringToObject(it, "t", c->item[i].title);
            add_str(it, "a", c->item[i].acc);
            add_u32(it, "c", c->item[i].color);
            add_str(it, "g", c->item[i].group);
            add_u32(it, "d", c->item[i].done ? 1u : 0u);
            cJSON_AddItemToArray(arr, it);
        }
    }
    if (c->n_act)
    {
        cJSON *arr = cJSON_AddArrayToObject(w, "act");
        for (uint8_t i = 0; arr && i < c->n_act; i++)
        {
            cJSON *a = cJSON_CreateObject();
            if (a == NULL)
                break;
            cJSON_AddStringToObject(a, "id", c->act[i].id);
            cJSON_AddStringToObject(a, "label", c->act[i].label);
            cJSON_AddItemToArray(arr, a);
        }
    }
    return w;
}

static void save_state(void)
{
#if !defined(BSP_USING_PC_SIMULATOR) && !FACE_WIDGET_DEMO
    cJSON *root = cJSON_CreateObject();
    cJSON *p = root ? cJSON_AddObjectToObject(root, "p") : NULL;
    cJSON *list = p ? cJSON_AddArrayToObject(p, "w") : NULL;
    if (list == NULL)
    {
        cJSON_Delete(root);
        return;
    }
    cJSON_AddNumberToObject(root, "rx", (double)s_rx_time);
    cJSON_AddNumberToObject(root, "off", (double)s_clock_off);
    cJSON_AddNumberToObject(p, "v", 2);
    cJSON_AddNumberToObject(p, "seq", (double)s_seq);
    for (uint8_t i = 0; i < s_count; i++)
    {
        cJSON *w = card_to_json(&s_cards[i]);
        if (w != NULL)
            cJSON_AddItemToArray(list, w);
    }
    char *text = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (text == NULL)
    {
        LOG_W("save: out of memory");
        return;
    }
    int fd = open(FW_FILE_TMP, O_WRONLY | O_CREAT | O_TRUNC | O_BINARY, 0666);
    size_t n = strlen(text);
    bool ok = fd >= 0 && write(fd, text, n) == (int)n;
    if (fd >= 0)
        close(fd);
    cJSON_free(text);
    if (!ok)
    {
        LOG_W("save: write failed");
        unlink(FW_FILE_TMP);
        return;
    }
    unlink(FW_FILE); /* FatFs rename does not replace */
    if (rename(FW_FILE_TMP, FW_FILE) != 0)
        LOG_W("save: rename failed");
#endif
}

static void load_file(void)
{
#ifndef BSP_USING_PC_SIMULATOR
    int fd = open(FW_FILE, O_RDONLY | O_BINARY);
    if (fd < 0)
        return; /* nothing saved yet */
    /* The saved state re-serialises up to 6 full cards (several KB once escaped), and
       save_state() writes it uncapped: read it whole, or a full strip is truncated,
       fails to parse and every card is lost on reboot. */
    off_t size = lseek(fd, 0, SEEK_END);
    if (size <= 0 || size > FW_FILE_MAX || lseek(fd, 0, SEEK_SET) != 0)
    {
        close(fd);
        LOG_W("saved file size %d, ignored", (int)size);
        return;
    }
    char *buf = (char *)rt_malloc((rt_size_t)size + 1);
    if (buf == NULL)
    {
        close(fd);
        return;
    }
    int n = read(fd, buf, (size_t)size);
    close(fd);
    if (n != (int)size)
    {
        rt_free(buf);
        return;
    }
    buf[n] = '\0';
    cJSON *root = cJSON_Parse(buf);
    rt_free(buf);
    const cJSON *p = cJSON_GetObjectItem(root, "p");
    uint8_t count;
    if (root != NULL && parse_cards(cJSON_GetObjectItem(p, "w"), s_tmp, &count))
    {
        memcpy(s_cards, s_tmp, sizeof(s_cards));
        s_count = count;
        s_seq = json_u32(p, "seq");
        s_rx_time = json_u32(root, "rx");
        const cJSON *off = cJSON_GetObjectItem(root, "off");
        s_clock_off = cJSON_IsNumber(off) ? (int32_t)off->valuedouble : 0;
        s_have = true;
        LOG_I("loaded %d card(s), seq %u", count, (unsigned)s_seq);
    }
    else
    {
        LOG_W("saved file unreadable, ignored");
    }
    cJSON_Delete(root);
#endif
}

/* ======================================================================== */
/* Timer                                                                    */
/* ======================================================================== */

/* Seconds left on a timer card (dur when idle, 0 when done). */
static int64_t timer_left(const fw_card_t *c)
{
    if (c->end != 0)
    {
        int64_t d = (int64_t)c->end - phone_now();
        return d > 0 ? d : 0;
    }
    return c->left != 0 ? c->left : c->dur;
}

static bool timer_running(const fw_card_t *c)
{
    return c->type == FW_T_TIMER && c->end != 0 && timer_left(c) > 0;
}

static void alarm_fire(void *arg)
{
    (void)arg;
    /* Soft-timer thread. The face redraws "時間到" itself on its next tick. */
    skai_haptic_vibrate(2); /* alert */
    LOG_I("timer done");
}

/* Arm the buzz for the soonest running timer (the GUI may be asleep then). */
static void alarm_rearm(void)
{
    if (!s_alarm_inited)
    {
        rt_timer_init(&s_alarm, "fw_alarm", alarm_fire, RT_NULL, 1,
                      RT_TIMER_FLAG_ONE_SHOT | RT_TIMER_FLAG_SOFT_TIMER);
        s_alarm_inited = true;
    }
    rt_timer_stop(&s_alarm);
    int64_t soonest = 0;
    for (uint8_t i = 0; i < s_count; i++)
        if (timer_running(&s_cards[i]))
        {
            int64_t left = timer_left(&s_cards[i]);
            if (soonest == 0 || left < soonest)
                soonest = left;
        }
    if (soonest > 0)
    {
        rt_tick_t ticks = (rt_tick_t)(soonest * RT_TICK_PER_SECOND);
        rt_timer_control(&s_alarm, RT_TIMER_CTRL_SET_TIME, &ticks);
        rt_timer_start(&s_alarm);
    }
}

/* ======================================================================== */
/* Phone events                                                             */
/* ======================================================================== */

static void send_json(const char *json)
{
#ifndef BSP_USING_PC_SIMULATOR
    if (SkaiWatchSys.connected_to_phone)
        commu_send_widget_json(json);
#else
    LOG_I("-> phone %s", json);
#endif
}

static void send_act(const fw_card_t *c, const char *act_id)
{
    LOG_I("act '%s' on '%s'", act_id, c->id);
    char json[96];
    if (c->type == FW_T_TIMER)
        rt_snprintf(json, sizeof(json), "{\"act\":\"%s\",\"w\":\"%s\",\"end\":%u}", act_id, c->id,
                    (unsigned)c->end);
    else
        rt_snprintf(json, sizeof(json), "{\"act\":\"%s\",\"w\":\"%s\"}", act_id, c->id);
    send_json(json);
}

/* ======================================================================== */
/* Drawing                                                                  */
/* ======================================================================== */

static bool strip_alive(void)
{
    return s_strip != NULL && lv_obj_is_valid(s_strip);
}

static const char *icon_text(const fw_card_t *c)
{
    switch (c->icon)
    {
    case FW_ICON_GITHUB:
        return "GH";
    case FW_ICON_CALENDAR:
        return "日";
    case FW_ICON_CHECK:
        return "OK";
    case FW_ICON_X:
        return "!";
    case FW_ICON_TIMER:
        return "時";
    case FW_ICON_MUSIC:
        return c->playing ? "播" : "停";
    case FW_ICON_WEATHER:
        return "天";
    case FW_ICON_CPU:
        return "電";
    default:
        return "";
    }
}

/* Second line of an event card: a countdown the watch keeps current itself. */
static void event_text(const fw_card_t *c, char *buf, size_t cap)
{
    if (c->start == 0)
    {
        rt_snprintf(buf, cap, "%s", c->sub);
        return;
    }
    int64_t now = phone_now();
    int64_t d = (int64_t)c->start - now;
    if (c->end != 0 && now >= (int64_t)c->end)
        rt_snprintf(buf, cap, "已結束");
    else if (d <= 0)
        rt_snprintf(buf, cap, "進行中");
    else if (d < 60)
        rt_snprintf(buf, cap, "即將開始");
    else if (d < 3600)
        rt_snprintf(buf, cap, "%d 分後", (int)((d + 59) / 60));
    else if (c->at[0] != '\0')
        rt_snprintf(buf, cap, "%s", c->at);
    else
        rt_snprintf(buf, cap, "%d 小時後", (int)(d / 3600));
}

static void clock_text(char *buf, size_t cap, int64_t s)
{
    if (s < 0)
        s = 0;
    if (s >= 3600)
        rt_snprintf(buf, cap, "%d:%02d:%02d", (int)(s / 3600), (int)(s / 60 % 60), (int)(s % 60));
    else
        rt_snprintf(buf, cap, "%d:%02d", (int)(s / 60), (int)(s % 60));
}

static void timer_text(const fw_card_t *c, char *buf, size_t cap)
{
    char t[16];
    int64_t left = timer_left(c);
    clock_text(t, sizeof(t), left);
    if (c->end != 0 && left == 0)
        rt_snprintf(buf, cap, "時間到");
    else if (c->end != 0)
        rt_snprintf(buf, cap, "%s", t);
    else if (c->left != 0)
        rt_snprintf(buf, cap, "%s  已暫停", t);
    else
        rt_snprintf(buf, cap, "%s  點一下開始", t);
}

/* Media position now: the watch advances it between updates (like Widget.Media). */
static int64_t media_pos(const fw_card_t *c)
{
    int64_t p = c->pos;
    if (c->playing && c->obs != 0)
        p += phone_now() - (int64_t)c->obs;
    if (p < 0)
        p = 0;
    if (c->dur != 0 && p > (int64_t)c->dur)
        p = c->dur;
    return p;
}

/* Progress 0..1000 for the bar; -1 = no bar. */
static int bar_permille(const fw_card_t *c)
{
    if (c->type == FW_T_TIMER && c->dur != 0)
        return (int)((c->dur - (uint32_t)timer_left(c)) * 1000 / c->dur);
    if (c->type == FW_T_MEDIA && c->dur != 0)
        return (int)(media_pos(c) * 1000 / c->dur);
    return -1;
}

static bool card_stale(const fw_card_t *c)
{
    /* A watch-run timer is never stale: it does not depend on the phone. */
    return c->type != FW_T_TIMER && c->stale_s != 0 && watch_now() - s_rx_time > c->stale_s;
}

static bool needs_ticker(void)
{
    for (uint8_t i = 0; i < s_count; i++)
        if ((s_cards[i].type == FW_T_TIMER && s_cards[i].end != 0) ||
            (s_cards[i].type == FW_T_MEDIA && s_cards[i].playing))
            return true;
    return false;
}

/* Only touch what changed: every invalidation is a full-frame flush on this panel. */
static void refresh_dynamic(void)
{
    if (!strip_alive())
        return;
    char buf[FW_SUB_CP * 4 + 1];
    for (uint8_t i = 0; i < s_count; i++)
    {
        const fw_card_t *c = &s_cards[i];
        if (lv_obj_is_valid(s_sub_lbl[i]) &&
            (c->type == FW_T_EVENT || c->type == FW_T_TIMER))
        {
            if (c->type == FW_T_EVENT)
                event_text(c, buf, sizeof(buf));
            else
                timer_text(c, buf, sizeof(buf));
            if (strcmp(lv_label_get_text(s_sub_lbl[i]), buf) != 0)
                lv_label_set_text(s_sub_lbl[i], buf);
        }
        int pm = bar_permille(c);
        if (pm >= 0 && s_bar[i] != NULL && lv_obj_is_valid(s_bar[i]))
        {
            lv_coord_t w = (lv_coord_t)((FW_CARD_W - 2 * FW_CARD_R) * pm / 1000);
            if (lv_obj_get_width(s_bar[i]) != w)
                lv_obj_set_width(s_bar[i], w);
        }
        if (lv_obj_is_valid(s_card[i]))
        {
            lv_opa_t opa = card_stale(c) ? LV_OPA_50 : LV_OPA_COVER;
            if (lv_obj_get_style_opa(s_card[i], LV_PART_MAIN) != opa)
                lv_obj_set_style_opa(s_card[i], opa, 0);
        }
    }
}

static void ticker_cb(lv_timer_t *t)
{
    (void)t;
    /* Hidden (another screen on top): nothing to redraw. */
    if (strip_alive() && lv_obj_is_visible(s_strip))
        refresh_dynamic();
}

static void ticker_update(void)
{
    bool want = strip_alive() && needs_ticker();
    if (want && s_ticker == NULL)
        s_ticker = lv_timer_create(ticker_cb, 1000, NULL);
    else if (!want && s_ticker != NULL)
    {
        lv_timer_del(s_ticker);
        s_ticker = NULL;
    }
}

static void dots_update(void)
{
    for (uint8_t i = 0; i < s_count; i++)
        if (s_dot[i] != NULL && lv_obj_is_valid(s_dot[i]))
            lv_obj_set_style_bg_opa(s_dot[i], i == s_page ? LV_OPA_COVER : LV_OPA_40, 0);
}

static lv_obj_t *plain_obj(lv_obj_t *parent)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    /* The face swipe catcher owns every press on the face; nothing here clicks. */
    lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    return o;
}

static lv_obj_t *text_label(lv_obj_t *parent, int font_delta, uint32_t color, lv_coord_t w)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, LV_EXT_FONT_GET(get_system_font_size(font_delta)), 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
    if (w > 0)
    {
        /* One line: LONG_DOT only cuts a label whose height is fixed too. */
        const lv_font_t *f = lv_obj_get_style_text_font(l, LV_PART_MAIN);
        lv_obj_set_size(l, w, lv_font_get_line_height(f));
    }
    return l;
}

static void build_glass(lv_obj_t *card)
{
    lv_obj_set_style_radius(card, FW_CARD_R, 0);
    lv_obj_set_style_bg_color(card, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(card, FW_GLASS_FILL_OPA, 0);
    lv_obj_set_style_border_color(card, lv_color_white(), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_border_opa(card, FW_GLASS_RIM_OPA, 0);
    for (int g = 0; g < ARRAY_LEN(s_glow); g++)
    {
        lv_obj_t *band = plain_obj(card);
        lv_coord_t in = s_glow[g].inset;
        lv_obj_set_size(band, FW_CARD_W - 2 * in, FW_CARD_H - 2 * in);
        lv_obj_center(band);
        lv_obj_set_style_radius(band, FW_CARD_R - in, 0);
        lv_obj_set_style_border_color(band, lv_color_white(), 0);
        lv_obj_set_style_border_width(band, s_glow[g].width, 0);
        lv_obj_set_style_border_opa(band, s_glow[g].opa, 0);
    }
}

/* Up to three rings across the card (Widget.Gauges). */
static void build_gauges(lv_obj_t *card, const fw_card_t *c)
{
    lv_coord_t slot = (lv_coord_t)((FW_CARD_W - 2 * FW_CARD_R) / c->n_gauge);
    for (uint8_t i = 0; i < c->n_gauge; i++)
    {
        const fw_gauge_t *g = &c->gauge[i];
        lv_coord_t cx = (lv_coord_t)(FW_CARD_R + slot * i + slot / 2);
        lv_obj_t *arc = lv_arc_create(card);
        lv_obj_remove_style(arc, NULL, LV_PART_KNOB);
        lv_obj_clear_flag(arc, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_size(arc, FW_GAUGE_D, FW_GAUGE_D);
        lv_obj_set_pos(arc, cx - FW_GAUGE_D / 2, 5);
        lv_arc_set_bg_angles(arc, 0, 360);
        lv_arc_set_rotation(arc, 270);
        lv_arc_set_range(arc, 0, 1000);
        lv_arc_set_value(arc, g->permille);
        lv_obj_set_style_arc_width(arc, 4, LV_PART_MAIN);
        lv_obj_set_style_arc_width(arc, 4, LV_PART_INDICATOR);
        lv_obj_set_style_arc_color(arc, lv_color_hex(0x3A3A3C), LV_PART_MAIN);
        lv_obj_set_style_arc_color(arc, lv_color_hex(s_palette[g->color]), LV_PART_INDICATOR);
        lv_obj_set_style_pad_all(arc, 0, 0);

        char pct[8];
        rt_snprintf(pct, sizeof(pct), "%d", (g->permille + 5) / 10);
        lv_obj_t *v = text_label(arc, -6, 0xFFFFFF, 0);
        lv_label_set_text(v, pct);
        lv_obj_center(v);

        lv_obj_t *l = text_label(card, -6, 0xB0B0B0, slot - 4);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(l, g->label);
        lv_obj_set_pos(l, cx - (slot - 4) / 2, FW_GAUGE_D + 7);
    }
}

/* Widget.List on the card: a small header, then up to two rows (dot, title, accessory). */
static void build_list(lv_obj_t *card, const fw_card_t *c)
{
    const lv_coord_t x0 = FW_CARD_R, w = FW_CARD_W - 2 * FW_CARD_R;
    /* The service tile, shrunk to the header line (LVGL scales the 44 px tile). */
    lv_coord_t head_x = x0;
    const lv_img_dsc_t *tile = face_widget_icon(s_icon_names[c->icon]);
    if (tile != NULL)
    {
        lv_obj_t *img = lv_img_create(card);
        lv_obj_clear_flag(img, LV_OBJ_FLAG_CLICKABLE);
        lv_img_set_src(img, tile);
        lv_img_set_pivot(img, 0, 0);
        lv_img_set_zoom(img, (uint16_t)(256 * FW_HEAD_ICON / FW_ICON_D));
        lv_img_set_antialias(img, true);
        lv_obj_set_pos(img, x0, 6);
        head_x += FW_HEAD_ICON + 6;
    }
    lv_obj_t *head = text_label(card, -6, 0xB0B0B0, w - (head_x - x0));
    lv_label_set_text(head, c->title);
    lv_obj_set_pos(head, head_x, 5);
    if (c->n_item == 0)
    {
        lv_obj_t *empty = text_label(card, -4, 0xFFFFFF, w);
        lv_label_set_text(empty, c->sub);
        lv_obj_set_pos(empty, x0, 32);
        return;
    }
    for (uint8_t r = 0; r < c->n_item; r++)
    {
        const fw_item_t *it = &c->item[r];
        lv_coord_t y = (lv_coord_t)(25 + r * 21);
        lv_obj_t *dot = plain_obj(card);
        lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
        if (c->type == FW_T_CHECK)
        {
            /* An open checkbox: the card shows what is still to do. */
            lv_obj_set_size(dot, 10, 10);
            lv_obj_set_pos(dot, x0 - 2, y + 6);
            lv_obj_set_style_border_color(dot, lv_color_hex(s_palette[c->color]), 0);
            lv_obj_set_style_border_width(dot, 2, 0);
            lv_obj_set_style_border_opa(dot, LV_OPA_COVER, 0);
        }
        else
        {
            lv_obj_set_size(dot, 6, 6);
            lv_obj_set_pos(dot, x0, y + 8);
            lv_obj_set_style_bg_color(dot, lv_color_hex(s_palette[it->color]), 0);
            lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
        }
        lv_obj_t *acc = text_label(card, -6, 0xB0B0B0, 0);
        lv_label_set_text(acc, it->acc);
        lv_obj_update_layout(acc);
        lv_coord_t aw = it->acc[0] ? lv_obj_get_width(acc) : 0;
        lv_obj_set_pos(acc, x0 + w - aw, y + 2);
        lv_obj_t *t = text_label(card, -4, 0xFFFFFF, w - 12 - aw - (aw ? 6 : 0));
        lv_label_set_text(t, it->title);
        lv_obj_set_pos(t, x0 + 12, y);
    }
}

static void build_card(uint8_t i)
{
    const fw_card_t *c = &s_cards[i];
    lv_obj_t *card = plain_obj(s_track);
    lv_obj_set_size(card, FW_CARD_W, FW_CARD_H);
    lv_obj_set_pos(card, (lv_coord_t)(i * FW_CARD_W), 0);
    build_glass(card);
    s_card[i] = card;

    if (c->type == FW_T_GAUGE)
    {
        build_gauges(card, c);
        return;
    }
    if (c->type == FW_T_LIST || c->type == FW_T_CHECK)
    {
        build_list(card, c);
        return;
    }

    /* The service's app tile (Raycast style); unknown names keep the coloured circle. */
    const lv_img_dsc_t *tile = face_widget_icon(s_icon_names[c->icon]);
    if (tile != NULL)
    {
        lv_obj_t *img = lv_img_create(card);
        lv_obj_clear_flag(img, LV_OBJ_FLAG_CLICKABLE);
        lv_img_set_src(img, tile);
        lv_obj_align(img, LV_ALIGN_LEFT_MID, (FW_CARD_H - FW_ICON_D) / 2, 0);
    }
    else
    {
        lv_obj_t *icon = plain_obj(card);
        lv_obj_set_size(icon, FW_ICON_D, FW_ICON_D);
        lv_obj_align(icon, LV_ALIGN_LEFT_MID, (FW_CARD_H - FW_ICON_D) / 2, 0);
        lv_obj_set_style_radius(icon, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(icon, lv_color_hex(s_palette[c->color]), 0);
        lv_obj_set_style_bg_opa(icon, LV_OPA_COVER, 0);
        const char *glyph = icon_text(c);
        if (glyph[0] != '\0')
        {
            lv_obj_t *g = text_label(icon, -4, 0xFFFFFF, 0);
            lv_label_set_text(g, glyph);
            lv_obj_center(g);
        }
    }

    lv_coord_t text_x = (FW_CARD_H - FW_ICON_D) / 2 + FW_ICON_D + 12;
    lv_coord_t text_w = FW_CARD_W - text_x - FW_CARD_R;

    lv_obj_t *title = text_label(card, -2, 0xFFFFFF, text_w);
    lv_label_set_text(title, c->title);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, text_x, 10);

    lv_obj_t *sub = text_label(card, -4, 0xB0B0B0, text_w);
    char buf[FW_SUB_CP * 4 + 1];
    if (c->type == FW_T_EVENT)
        event_text(c, buf, sizeof(buf));
    else if (c->type == FW_T_TIMER)
        timer_text(c, buf, sizeof(buf));
    else
        rt_snprintf(buf, sizeof(buf), "%s", c->sub);
    lv_label_set_text(sub, buf);
    lv_obj_align(sub, LV_ALIGN_BOTTOM_LEFT, text_x, -10);
    s_sub_lbl[i] = sub;

    if (bar_permille(c) >= 0)
    {
        /* Progress along the bottom edge, inside the rounded corners. */
        lv_obj_t *track = plain_obj(card);
        lv_obj_set_size(track, FW_CARD_W - 2 * FW_CARD_R, FW_BAR_H);
        lv_obj_align(track, LV_ALIGN_BOTTOM_MID, 0, -3);
        lv_obj_set_style_radius(track, FW_BAR_H, 0);
        lv_obj_set_style_bg_color(track, lv_color_white(), 0);
        lv_obj_set_style_bg_opa(track, LV_OPA_20, 0);
        lv_obj_t *fill = plain_obj(track);
        lv_obj_set_size(fill, 0, FW_BAR_H);
        lv_obj_set_style_radius(fill, FW_BAR_H, 0);
        lv_obj_set_style_bg_color(fill, lv_color_hex(s_palette[c->color]), 0);
        lv_obj_set_style_bg_opa(fill, LV_OPA_COVER, 0);
        s_bar[i] = fill;
    }
}

static void ui_forget(void)
{
    s_strip = NULL;
    s_track = NULL;
    memset(s_card, 0, sizeof(s_card));
    memset(s_sub_lbl, 0, sizeof(s_sub_lbl));
    memset(s_bar, 0, sizeof(s_bar));
    memset(s_dot, 0, sizeof(s_dot));
}

static void ui_clear(void)
{
    if (strip_alive())
        lv_obj_del(s_strip); /* children and their animations go with it */
    ui_forget();
}

static void ui_build(void)
{
    ui_clear();
    if (s_parent != NULL && lv_obj_is_valid(s_parent) && s_count != 0)
    {
        if (s_page >= s_count)
            s_page = 0;

        s_strip = plain_obj(s_parent);
        lv_obj_set_size(s_strip, FW_CARD_W, FW_CARD_H + FW_DOTS_H);
        lv_obj_align(s_strip, LV_ALIGN_BOTTOM_MID, 0, -FW_STRIP_BOTTOM);

        s_track = plain_obj(s_strip);
        lv_obj_set_size(s_track, (lv_coord_t)(s_count * FW_CARD_W), FW_CARD_H);
        lv_obj_set_pos(s_track, (lv_coord_t)(-(int)s_page * FW_CARD_W), 0);
        for (uint8_t i = 0; i < s_count; i++)
            build_card(i);

        if (s_count > 1)
        {
            const lv_coord_t d = 6, gap = 8;
            lv_coord_t w = (lv_coord_t)(s_count * d + (s_count - 1) * gap);
            lv_coord_t x0 = (FW_CARD_W - w) / 2;
            for (uint8_t i = 0; i < s_count; i++)
            {
                lv_obj_t *dot = plain_obj(s_strip);
                lv_obj_set_size(dot, d, d);
                lv_obj_set_pos(dot, (lv_coord_t)(x0 + i * (d + gap)),
                               FW_CARD_H + (FW_DOTS_H - d) / 2);
                lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
                lv_obj_set_style_bg_color(dot, lv_color_white(), 0);
                s_dot[i] = dot;
            }
            dots_update();
        }
        refresh_dynamic();
    }
    ticker_update();
}

/* Cards changed (payload or a local timer action): persist, re-arm, redraw. */
static void cards_changed(void)
{
    save_state();
    alarm_rearm();
    ui_build();
}

/* ======================================================================== */
/* Action menu (long press)                                                 */
/* ======================================================================== */

#define FW_LOCAL_RESET "reset" /* timer: handled on the watch */

static void menu_close(void)
{
    if (s_menu_timer != NULL)
    {
        lv_timer_del(s_menu_timer);
        s_menu_timer = NULL;
    }
    if (s_menu != NULL && lv_obj_is_valid(s_menu))
        lv_obj_del(s_menu);
    s_menu = NULL;
}

static void menu_idle_cb(lv_timer_t *t)
{
    (void)t;
    s_menu_timer = NULL; /* one-shot: LVGL deletes it after this call */
    menu_close();
}

static void timer_reset(fw_card_t *c)
{
    c->end = 0;
    c->left = 0;
}

static void menu_item_cb(lv_event_t *e)
{
    const char *act = (const char *)lv_event_get_user_data(e);
    char act_id[FW_ID_MAX + 1];
    rt_snprintf(act_id, sizeof(act_id), "%s", act); /* menu_close frees nothing, but be safe */
    menu_close();
    int i = find_card(s_menu_card);
    if (i < 0)
        return;
    fw_card_t *c = &s_cards[i];
    if (c->type == FW_T_TIMER && strcmp(act_id, FW_LOCAL_RESET) == 0)
    {
        timer_reset(c);
        send_act(c, FW_LOCAL_RESET);
        cards_changed();
        return;
    }
    send_act(c, act_id);
}

static void menu_backdrop_cb(lv_event_t *e)
{
    if (lv_event_get_target(e) == lv_event_get_current_target(e))
        menu_close();
}

static void menu_add(lv_obj_t *list, const char *label, const char *act_id)
{
    lv_obj_t *btn = lv_obj_create(list);
    lv_obj_remove_style_all(btn);
    lv_obj_set_size(btn, 220, 52);
    lv_obj_set_style_radius(btn, 26, 0);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x2C2C2E), 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x48484A), LV_STATE_PRESSED);
    lv_obj_clear_flag(btn, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(btn, menu_item_cb, LV_EVENT_CLICKED, (void *)act_id);
    lv_obj_t *l = text_label(btn, -2, 0xFFFFFF, 0);
    lv_label_set_text(l, label);
    lv_obj_center(l);
}

static void menu_open(const fw_card_t *c)
{
    menu_close();
    rt_snprintf(s_menu_card, sizeof(s_menu_card), "%s", c->id);

    s_menu = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_menu);
    lv_obj_set_size(s_menu, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_style_bg_color(s_menu, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_menu, LV_OPA_80, 0);
    lv_obj_add_flag(s_menu, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(s_menu, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(s_menu, menu_backdrop_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_set_flex_flow(s_menu, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_menu, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(s_menu, 12, 0);

    lv_obj_t *title = text_label(s_menu, -2, 0xB0B0B0, 260);
    lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(title, c->title);

    /* The ids live in s_cards, which only changes on the GUI thread — but a payload
       may replace the card while the menu is open, so the callback re-finds the card
       by s_menu_card and the menu is closed on every payload. */
    if (c->type == FW_T_TIMER)
        menu_add(s_menu, "重設", FW_LOCAL_RESET);
    for (uint8_t i = 0; i < c->n_act; i++)
        menu_add(s_menu, c->act[i].label, c->act[i].id);

    s_menu_timer = lv_timer_create(menu_idle_cb, FW_MENU_IDLE_MS, NULL);
    lv_timer_set_repeat_count(s_menu_timer, 1);
}

/* ======================================================================== */
/* Detail page: the full list behind a list card (ADR-0024 §2)              */
/* ======================================================================== */

static void detail_close(void)
{
    if (s_detail_timer != NULL)
    {
        lv_timer_del(s_detail_timer);
        s_detail_timer = NULL;
    }
    if (s_detail != NULL && lv_obj_is_valid(s_detail))
        lv_obj_del(s_detail);
    s_detail = NULL;
    s_detail_list = NULL;
    s_detail_note = NULL;
    s_detail_close = NULL;
}

static void detail_idle_cb(lv_timer_t *t)
{
    (void)t;
    s_detail_timer = NULL; /* one-shot */
    detail_close();
}

static void detail_touched(void)
{
    if (s_detail_timer != NULL)
        lv_timer_reset(s_detail_timer);
}

static void detail_row_cb(lv_event_t *e)
{
    uintptr_t r = (uintptr_t)lv_event_get_user_data(e);
    if (r >= s_detail_n)
        return;
    if (s_detail_check)
    {
        /* Tick on the watch right away; the phone keeps the list and re-sends the card. */
        fw_item_t *it = &s_detail_items[r];
        it->done = !it->done;
        char json[96];
        rt_snprintf(json, sizeof(json), "{\"act\":\"toggle\",\"w\":\"%s\",\"i\":\"%s\",\"d\":%d}",
                    s_detail_card, it->id, it->done ? 1 : 0);
        send_json(json);
        s_toggles_sent++;
        lv_obj_t *row = lv_event_get_target(e);
        lv_obj_t *box = lv_obj_get_child(row, 0);
        lv_obj_t *t = lv_obj_get_child(row, 2);
        if (box != NULL)
            lv_obj_set_style_bg_opa(box, it->done ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        if (t != NULL)
            lv_obj_set_style_text_opa(t, it->done ? LV_OPA_50 : LV_OPA_COVER, 0);
        detail_touched();
        return;
    }
    char json[96];
    rt_snprintf(json, sizeof(json), "{\"act\":\"open\",\"w\":\"%s\",\"i\":\"%s\"}", s_detail_card,
                s_detail_items[r].id);
    LOG_I("detail open '%s' / '%s'", s_detail_card, s_detail_items[r].id);
    send_json(json);
    if (s_detail_note != NULL && lv_obj_is_valid(s_detail_note))
        lv_label_set_text(s_detail_note, "已在手機打開");
    detail_touched();
}

static void detail_close_cb(lv_event_t *e)
{
    (void)e;
    detail_close();
}

static void detail_scroll_cb(lv_event_t *e)
{
    (void)e;
    detail_touched();
}

/* (Re)draw the rows from s_detail_items. */
static void detail_fill(const char *note)
{
    if (s_detail_list == NULL || !lv_obj_is_valid(s_detail_list))
        return;
    lv_obj_clean(s_detail_list);
    for (uint8_t r = 0; r < s_detail_n; r++)
    {
        const fw_item_t *it = &s_detail_items[r];
        if (it->group[0] != '\0' && (r == 0 || strcmp(it->group, s_detail_items[r - 1].group) != 0))
        {
            /* A group heading ("aisle") above its first row. */
            lv_obj_t *h = text_label(s_detail_list, -6, 0x8E8E93, 300);
            lv_label_set_text(h, it->group);
        }
        lv_obj_t *row = lv_obj_create(s_detail_list);
        lv_obj_remove_style_all(row);
        lv_obj_set_size(row, 320, 56);
        lv_obj_set_style_radius(row, 16, 0);
        lv_obj_set_style_bg_color(row, lv_color_hex(0x1C1C1E), 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(row, lv_color_hex(0x3A3A3C), LV_STATE_PRESSED);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(row, LV_OBJ_FLAG_SCROLL_ON_FOCUS);
        lv_obj_add_event_cb(row, detail_row_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)r);

        /* Child 0 = the marker, 1 = the accessory, 2 = the title (detail_row_cb relies on it). */
        lv_obj_t *dot = plain_obj(row);
        lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
        if (s_detail_check)
        {
            lv_obj_set_size(dot, 18, 18);
            lv_obj_align(dot, LV_ALIGN_LEFT_MID, 10, 0);
            lv_obj_set_style_border_color(dot, lv_color_hex(s_palette[s_detail_color]), 0);
            lv_obj_set_style_border_width(dot, 2, 0);
            lv_obj_set_style_border_opa(dot, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(dot, lv_color_hex(s_palette[s_detail_color]), 0);
            lv_obj_set_style_bg_opa(dot, it->done ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        }
        else
        {
            lv_obj_set_size(dot, 8, 8);
            lv_obj_align(dot, LV_ALIGN_LEFT_MID, 14, 0);
            lv_obj_set_style_bg_color(dot, lv_color_hex(s_palette[it->color]), 0);
            lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
        }

        lv_obj_t *acc = text_label(row, -4, 0xB0B0B0, 0);
        lv_label_set_text(acc, it->acc);
        lv_obj_align(acc, LV_ALIGN_RIGHT_MID, -14, 0);
        lv_obj_update_layout(acc);
        lv_coord_t aw = it->acc[0] ? lv_obj_get_width(acc) + 8 : 0;

        lv_obj_t *t = text_label(row, -2, 0xFFFFFF, 320 - 36 - 14 - aw);
        lv_label_set_text(t, it->title);
        lv_obj_align(t, LV_ALIGN_LEFT_MID, 36, 0);
        if (s_detail_check && it->done)
            lv_obj_set_style_text_opa(t, LV_OPA_50, 0);
    }
    if (s_detail_note != NULL && lv_obj_is_valid(s_detail_note))
        lv_label_set_text(s_detail_note, note ? note : "");
}

static void detail_open(const fw_card_t *c)
{
    detail_close();
    rt_snprintf(s_detail_card, sizeof(s_detail_card), "%s", c->id);
    /* Show what the card already has; the phone sends the full list on request. */
    memset(s_detail_items, 0, sizeof(s_detail_items));
    memcpy(s_detail_items, c->item, sizeof(c->item));
    s_detail_n = c->n_item;
    s_detail_check = c->type == FW_T_CHECK;
    s_detail_color = c->color;

    s_detail = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_detail);
    lv_obj_set_size(s_detail, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_style_bg_color(s_detail, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_detail, LV_OPA_COVER, 0);
    lv_obj_add_flag(s_detail, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(s_detail, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title = text_label(s_detail, -2, 0xFFFFFF, 300);
    lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(title, c->title);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 44);

    s_detail_list = lv_obj_create(s_detail);
    lv_obj_remove_style_all(s_detail_list);
    lv_obj_set_size(s_detail_list, 330, 290);
    lv_obj_align(s_detail_list, LV_ALIGN_TOP_MID, 0, 84);
    lv_obj_set_flex_flow(s_detail_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_detail_list, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(s_detail_list, 8, 0);
    lv_obj_set_scroll_dir(s_detail_list, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(s_detail_list, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_event_cb(s_detail_list, detail_scroll_cb, LV_EVENT_SCROLL, NULL);

    s_detail_note = text_label(s_detail, -6, 0x8E8E93, 300);
    lv_obj_set_style_text_align(s_detail_note, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(s_detail_note, LV_ALIGN_BOTTOM_MID, 0, -62);

    lv_obj_t *close = lv_obj_create(s_detail);
    lv_obj_remove_style_all(close);
    lv_obj_set_size(close, 120, 40);
    lv_obj_align(close, LV_ALIGN_BOTTOM_MID, 0, -14);
    lv_obj_set_style_radius(close, 20, 0);
    lv_obj_set_style_bg_color(close, lv_color_hex(0x2C2C2E), 0);
    lv_obj_set_style_bg_opa(close, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(close, lv_color_hex(0x48484A), LV_STATE_PRESSED);
    lv_obj_add_event_cb(close, detail_close_cb, LV_EVENT_CLICKED, NULL);
    s_detail_close = close;
    lv_obj_t *cl = text_label(close, -4, 0xFFFFFF, 0);
    lv_label_set_text(cl, "關閉");
    lv_obj_center(cl);

    bool online = true;
#ifndef BSP_USING_PC_SIMULATOR
    online = s_phone_caps && SkaiWatchSys.connected_to_phone;
#endif
    detail_fill(online ? "更新中…" : (s_detail_n ? "" : c->sub));
    s_detail_timer = lv_timer_create(detail_idle_cb, FW_DETAIL_IDLE_MS, NULL);
    lv_timer_set_repeat_count(s_detail_timer, 1);

    if (online)
    {
        char json[48];
        rt_snprintf(json, sizeof(json), "{\"detail\":\"%s\"}", c->id);
        send_json(json);
    }
}

/* op "detail": the phone's full list for the open page (ignored if it is not open). */
static void apply_detail(const cJSON *root)
{
    const char *id = json_str(root, "id");
    if (s_detail == NULL || !lv_obj_is_valid(s_detail) || id == NULL ||
        strcmp(id, s_detail_card) != 0)
        return;
    s_detail_n = parse_items(cJSON_GetObjectItem(root, "items"), s_detail_items, FW_DETAIL_ITEMS);
    const char *note = json_str(root, "note");
    char buf[FW_SUB_CP * 4 + 1];
    utf8_copy(buf, sizeof(buf), note, FW_SUB_CP);
    detail_fill(buf);
    LOG_I("detail '%s': %d row(s)", id, s_detail_n);
}

/* ======================================================================== */
/* BLE -> GUI                                                               */
/* ======================================================================== */

void face_widget_phone_caps(bool supported)
{
    s_phone_caps = supported;
}

void face_widget_post_json(const uint8_t *json, uint16_t len)
{
    if (json == NULL || len == 0 || len > FW_JSON_MAX)
    {
        LOG_W("payload dropped: length %u", (unsigned)len);
        return;
    }
    char *buf = (char *)rt_malloc((rt_size_t)len + 1);
    if (buf == NULL)
        return;
    memcpy(buf, json, len);
    buf[len] = '\0';
    rt_base_t level = rt_hw_interrupt_disable();
    char *old = s_pending;
    s_pending = buf;
    rt_hw_interrupt_enable(level);
    if (old != NULL)
        rt_free(old);
    lvgl_msg_t msg;
    msg.type = LVGL_MSG_TYPE_FACE_WIDGET_RAW;
    lvgl_send_msg(msg);
}

/* op "put": replace the cards with the same id, append new ones. */
static void apply_put(uint8_t n)
{
    for (uint8_t k = 0; k < n; k++)
    {
        fw_card_t *in = &s_tmp[k];
        keep_timer_state(in);
        int i = find_card(in->id);
        if (i >= 0)
            s_cards[i] = *in;
        else if (s_count < FW_MAX_CARDS)
            s_cards[s_count++] = *in;
        else
            LOG_W("put '%s': strip full", in->id);
    }
}

static void apply_del(const char *id)
{
    int i = id_ok(id) ? find_card(id) : -1;
    if (i < 0)
        return;
    memmove(&s_cards[i], &s_cards[i + 1], (size_t)(s_count - i - 1) * sizeof(s_cards[0]));
    s_count--;
}

void face_widget_apply_pending(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    char *buf = s_pending;
    s_pending = NULL;
    rt_hw_interrupt_enable(level);
    if (buf == NULL)
        return;
    if (!s_loaded)
    {
        /* Load first so the file's seq does not win over this newer payload later. */
        s_loaded = true;
        load_file();
    }

    cJSON *root = cJSON_Parse(buf);
    rt_free(buf);
    const char *op = json_str(root, "op");
    if (op != NULL && strcmp(op, "detail") == 0)
    {
        apply_detail(root); /* a page answer, not a change to the cards */
        cJSON_Delete(root);
        return;
    }
    uint8_t count = 0;
    bool del = op != NULL && strcmp(op, "del") == 0;
    if (root == NULL || !cJSON_IsObject(root) ||
        (!del && !parse_cards(cJSON_GetObjectItem(root, "w"), s_tmp, &count)))
    {
        LOG_W("bad payload, kept the current cards");
        cJSON_Delete(root);
        return;
    }

    s_rx_time = watch_now();
    uint32_t now = json_u32(root, "now");
    if (now != 0)
        s_clock_off = (int32_t)((int64_t)now - (int64_t)s_rx_time);
    bool had = s_have;
    s_have = true;
    menu_close(); /* its card may be about to change */

    if (del)
    {
        apply_del(json_str(root, "id"));
        s_seq = 0; /* no longer the phone's last full payload */
        LOG_I("del -> %d card(s)", s_count);
    }
    else if (op != NULL && strcmp(op, "put") == 0)
    {
        apply_put(count);
        s_seq = 0;
        LOG_I("put %d -> %d card(s)", count, s_count);
    }
    else
    {
        uint32_t seq = json_u32(root, "seq");
        if (had && seq != 0 && seq == s_seq)
        {
            /* Re-sent unchanged (reconnect / our request): only freshness changed. */
            LOG_D("seq %u unchanged", (unsigned)seq);
            cJSON_Delete(root);
            refresh_dynamic();
            return;
        }
        for (uint8_t k = 0; k < count; k++)
            keep_timer_state(&s_tmp[k]);
        memcpy(s_cards, s_tmp, sizeof(s_cards));
        s_count = count;
        s_seq = seq;
        s_page = 0;
        LOG_I("%d card(s), seq %u, clock offset %d s", count, (unsigned)seq, (int)s_clock_off);
    }
    cJSON_Delete(root);
    cards_changed();
}

/* ======================================================================== */
/* Face lifecycle                                                           */
/* ======================================================================== */

#if FACE_WIDGET_DEMO || defined(RT_USING_FINSH)
static void demo_post(void);
#endif

void face_widget_attach(lv_obj_t *face_bg)
{
    if (!s_loaded)
    {
        s_loaded = true;
        load_file();
        alarm_rearm();
#if FACE_WIDGET_DEMO
        if (!s_have)
            demo_post(); /* applied on the next ui_handler pass */
#endif
    }
    menu_close();
    detail_close();
    s_parent = face_bg;
    ui_forget(); /* any old strip went with the previous face */
    ui_build();
}

void face_widget_detach(void)
{
    /* The face deletes its background (and our strip with it). */
    menu_close();
    detail_close();
    s_parent = NULL;
    ui_forget();
    ticker_update();
}

void face_widget_on_resume(void)
{
    menu_close(); /* a menu or page left open across screen-off is stale */
    detail_close();
    refresh_dynamic();
#ifndef BSP_USING_PC_SIMULATOR
    if (!s_phone_caps || !SkaiWatchSys.connected_to_phone)
        return;
    uint32_t now = watch_now();
    if (s_have && now - s_rx_time < FW_REQ_AGE_S)
        return;
    if (s_last_req != 0 && now - s_last_req < FW_REQ_GAP_S)
        return;
    s_last_req = now ? now : 1;
    LOG_I("request refresh (have seq %u)", (unsigned)s_seq);
    commu_send_widget_req(s_seq);
#endif
}

void face_widget_minute_tick(void)
{
    refresh_dynamic();
}

/* ======================================================================== */
/* Gestures                                                                 */
/* ======================================================================== */

bool face_widget_hit(const lv_point_t *p)
{
    /* lv_obj_is_visible: also false when the face is paused / hidden / off screen,
       so an invisible strip never takes a tap away from the touchpad. */
    if (!strip_alive() || s_count == 0 || !lv_obj_is_visible(s_strip))
        return false;
    lv_area_t a;
    lv_obj_get_coords(s_strip, &a);
    return p->x >= a.x1 - FW_HIT_MARGIN && p->x <= a.x2 + FW_HIT_MARGIN &&
           p->y >= a.y1 - FW_HIT_MARGIN && p->y <= a.y2 + FW_HIT_MARGIN;
}

static void anim_x_cb(void *obj, int32_t v)
{
    lv_obj_set_x((lv_obj_t *)obj, (lv_coord_t)v);
}

void face_widget_drag_begin(void)
{
    if (s_track == NULL || !lv_obj_is_valid(s_track))
        return;
    lv_anim_del(s_track, anim_x_cb);
    s_drag_base = (lv_coord_t)(-(int)s_page * FW_CARD_W);
    s_drag_dx = 0;
    s_drag_vx = 0;
}

void face_widget_drag_update(lv_coord_t dx)
{
    if (s_track == NULL || !lv_obj_is_valid(s_track))
        return;
    s_drag_vx = (lv_coord_t)(dx - s_drag_dx); /* px per indev read */
    s_drag_dx = dx;
    /* Rubber band past either end. */
    bool at_edge = (dx > 0 && s_page == 0) || (dx < 0 && s_page + 1 >= s_count);
    lv_obj_set_x(s_track, (lv_coord_t)(s_drag_base + (at_edge ? dx / 3 : dx)));
}

void face_widget_drag_end(void)
{
    if (s_track == NULL || !lv_obj_is_valid(s_track))
        return;
    lv_coord_t dx = s_drag_dx, vx = s_drag_vx;
    int target = s_page;
    if ((dx < -FW_CARD_W / 4 || vx < -8) && s_page + 1 < s_count)
        target++;
    else if ((dx > FW_CARD_W / 4 || vx > 8) && s_page > 0)
        target--;
    s_page = (uint8_t)target;
    dots_update();

    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, s_track);
    lv_anim_set_exec_cb(&a, anim_x_cb);
    lv_anim_set_values(&a, lv_obj_get_x(s_track), -target * FW_CARD_W);
    lv_anim_set_time(&a, 180);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
    lv_anim_start(&a);
}

/* Tap on a timer: start -> pause -> resume; once it rang, back to the preset. */
static void timer_tap(fw_card_t *c)
{
    int64_t now = phone_now();
    const char *act;
    if (c->end != 0 && timer_left(c) == 0)
    {
        timer_reset(c);
        act = FW_LOCAL_RESET;
    }
    else if (c->end != 0)
    {
        c->left = (uint32_t)timer_left(c);
        c->end = 0;
        act = "pause";
    }
    else
    {
        uint32_t left = c->left != 0 ? c->left : c->dur;
        c->end = (uint32_t)(now + left);
        c->left = 0;
        act = "start";
    }
    send_act(c, act);
    cards_changed();
}

void face_widget_tap(void)
{
    if (s_page >= s_count)
        return;
    fw_card_t *c = &s_cards[s_page];
    LOG_I("tap '%s'", c->id);
    if (c->type == FW_T_TIMER)
    {
        timer_tap(c);
        return;
    }
    if (c->type == FW_T_LIST || c->type == FW_T_CHECK)
    {
        detail_open(c); /* its actions stay on the long press */
        return;
    }
    if (c->n_act > 0)
    {
        send_act(c, c->act[0].id); /* first action = primary, as in Raycast */
        return;
    }
#ifndef BSP_USING_PC_SIMULATOR
    if (c->tap_phone && SkaiWatchSys.connected_to_phone)
        commu_send_widget_tap(c->id); /* v1 */
#endif
}

void face_widget_long_press(void)
{
    if (s_page >= s_count)
        return;
    const fw_card_t *c = &s_cards[s_page];
    if (c->type != FW_T_TIMER && c->n_act == 0)
        return; /* nothing to offer */
    LOG_I("menu '%s'", c->id);
    menu_open(c);
}

#if TP_LATENCY_BENCH
/* ======================================================================== */
/* Real-watch simulated-touch bench (tp_bench.c 'w'): read-only probes      */
/* ======================================================================== */

int face_widget_bench_page(void)
{
    return strip_alive() ? s_page : -1;
}

/* The first check list card on the strip, or -1. */
int face_widget_bench_check_page(void)
{
    for (uint8_t i = 0; i < s_count; i++)
        if (s_cards[i].type == FW_T_CHECK)
            return i;
    return -1;
}

bool face_widget_bench_detail_open(void)
{
    return s_detail != NULL && lv_obj_is_valid(s_detail);
}

int face_widget_bench_detail_rows(void)
{
    return face_widget_bench_detail_open() ? s_detail_n : -1;
}

/* 1 ticked, 0 not, -1 no such row. */
int face_widget_bench_row_done(int r)
{
    return (face_widget_bench_detail_open() && r >= 0 && r < s_detail_n) ? s_detail_items[r].done : -1;
}

static bool center_of(lv_obj_t *o, lv_point_t *p)
{
    if (o == NULL || !lv_obj_is_valid(o))
        return false;
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    p->x = (lv_coord_t)((a.x1 + a.x2) / 2);
    p->y = (lv_coord_t)((a.y1 + a.y2) / 2);
    return true;
}

/* Screen centre of detail row r (group headings are skipped: rows are the clickable children). */
bool face_widget_bench_row_point(int r, lv_point_t *p)
{
    if (!face_widget_bench_detail_open() || s_detail_list == NULL)
        return false;
    int k = 0;
    for (uint32_t i = 0; i < lv_obj_get_child_cnt(s_detail_list); i++)
    {
        lv_obj_t *c = lv_obj_get_child(s_detail_list, (int32_t)i);
        if (!lv_obj_has_flag(c, LV_OBJ_FLAG_CLICKABLE))
            continue;
        if (k++ == r)
            return center_of(c, p);
    }
    return false;
}

bool face_widget_bench_close_point(lv_point_t *p)
{
    return center_of(s_detail_close, p);
}

bool face_widget_bench_strip_point(lv_point_t *p)
{
    if (!strip_alive() || !center_of(s_strip, p))
        return false;
    p->y -= FW_DOTS_H / 2; /* the card, not the dots under it */
    return true;
}

int face_widget_bench_toggles(void)
{
    return s_toggles_sent;
}
#endif /* TP_LATENCY_BENCH */

/* ======================================================================== */
/* MSH: fake payloads for the PC sim / bench                                */
/* ======================================================================== */

#if FACE_WIDGET_DEMO || defined(RT_USING_FINSH)
static void demo_post(void)
{
    uint32_t now = watch_now();
    char json[FW_JSON_MAX];
    int n = rt_snprintf(
        json, sizeof(json),
        "{\"v\":2,\"seq\":%u,\"now\":%u,\"w\":["
        "{\"id\":\"cal\",\"t\":\"event\",\"icon\":\"calendar\",\"c\":4,"
        "\"title\":\"Design review\",\"start\":%u,\"end\":%u,\"at\":\"15:00\",\"stale\":3600,"
        "\"act\":[{\"id\":\"join\",\"label\":\"加入會議\"},{\"id\":\"open\",\"label\":\"在手機打開\"}]},"
        "{\"id\":\"pomo\",\"t\":\"timer\",\"icon\":\"timer\",\"c\":1,\"title\":\"番茄鐘\","
        "\"dur\":1500},"
        "{\"id\":\"pc\",\"t\":\"gauge\",\"g\":[{\"l\":\"CPU\",\"f\":0.42,\"c\":2},"
        "{\"l\":\"記憶體\",\"f\":0.71,\"c\":3},{\"l\":\"磁碟\",\"f\":0.9,\"c\":1}],\"stale\":120},"
        "{\"id\":\"np\",\"t\":\"media\",\"icon\":\"music\",\"c\":2,\"title\":\"Blinding Lights\","
        "\"sub\":\"The Weeknd\",\"dur\":200,\"pos\":40,\"obs\":%u,\"play\":1,"
        "\"act\":[{\"id\":\"toggle\",\"label\":\"播放/暫停\"},{\"id\":\"next\",\"label\":\"下一首\"}]},"
        "{\"id\":\"wx\",\"t\":\"stat\",\"icon\":\"weather\",\"c\":6,\"title\":\"23° 多雲\","
        "\"sub\":\"台北  降雨 20%%\",\"stale\":3600},"
        "{\"id\":\"gh\",\"t\":\"list\",\"icon\":\"github\",\"title\":\"GitHub · 3 待審\",\"sub\":\"沒有待審的 PR\","
        "\"items\":[{\"id\":\"p56\",\"t\":\"Fix BLE reconnect\",\"a\":\"#56\",\"c\":2},"
        "{\"id\":\"p57\",\"t\":\"Widget P2a templates\",\"a\":\"#57\",\"c\":3}]}]}",
        (unsigned)(s_seq + 1), (unsigned)now, (unsigned)(now + 25 * 60), (unsigned)(now + 85 * 60),
        (unsigned)now);
    if (n > 0 && n < (int)sizeof(json))
        face_widget_post_json((const uint8_t *)json, (uint16_t)n);
    else
        LOG_W("demo payload too long (%d)", n);
}
#endif

#ifdef RT_USING_FINSH
static int fw_demo(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    demo_post();
    return 0;
}
MSH_CMD_EXPORT(fw_demo, face widget strip: load the demo cards);

static int fw_clear(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    char json[48];
    int n = rt_snprintf(json, sizeof(json), "{\"v\":2,\"seq\":%u,\"w\":[]}",
                        (unsigned)(s_seq + 1));
    face_widget_post_json((const uint8_t *)json, (uint16_t)n);
    return 0;
}
MSH_CMD_EXPORT(fw_clear, face widget strip: remove all cards);

/* fw_put <id> <title>  /  fw_del <id> — exercise the v2 single-card ops (msh eats
   quotes, so the card is built here: a stat card with that title). */
static int fw_put(int argc, char **argv)
{
    if (argc < 3 || !id_ok(argv[1]) || strpbrk(argv[2], "\"\\") != NULL)
    {
        rt_kprintf("usage: fw_put <id> <title>\n");
        return -1;
    }
    char json[160];
    int n = rt_snprintf(json, sizeof(json),
                        "{\"v\":2,\"op\":\"put\",\"w\":[{\"id\":\"%s\",\"t\":\"stat\",\"c\":5,"
                        "\"title\":\"%s\",\"sub\":\"put\"}]}",
                        argv[1], argv[2]);
    if (n > 0 && n < (int)sizeof(json))
        face_widget_post_json((const uint8_t *)json, (uint16_t)n);
    return 0;
}
MSH_CMD_EXPORT(fw_put, face widget strip: upsert one stat card);

static int fw_del(int argc, char **argv)
{
    if (argc < 2 || !id_ok(argv[1]))
    {
        rt_kprintf("usage: fw_del <id>\n");
        return -1;
    }
    char json[64];
    int n = rt_snprintf(json, sizeof(json), "{\"v\":2,\"op\":\"del\",\"id\":\"%s\"}", argv[1]);
    face_widget_post_json((const uint8_t *)json, (uint16_t)n);
    return 0;
}
MSH_CMD_EXPORT(fw_del, face widget strip: remove one card);

/* fw_detail <id> — answer an open detail page like the phone would (5 rows). */
static int fw_detail(int argc, char **argv)
{
    if (argc < 2 || !id_ok(argv[1]))
    {
        rt_kprintf("usage: fw_detail <id>\n");
        return -1;
    }
    char json[768];
    int n;
    if (strncmp(argv[1], "ai", 2) == 0)
        n = rt_snprintf(json, sizeof(json),
                        "{\"v\":2,\"op\":\"detail\",\"id\":\"%s\",\"note\":\"\",\"items\":["
                        "{\"id\":\"i0\",\"t\":\"牛奶\",\"g\":\"乳製品\"},"
                        "{\"id\":\"i1\",\"t\":\"雞蛋\",\"g\":\"乳製品\",\"d\":1},"
                        "{\"id\":\"i2\",\"t\":\"香蕉\",\"g\":\"蔬果\"},"
                        "{\"id\":\"i3\",\"t\":\"番茄\",\"g\":\"蔬果\"},"
                        "{\"id\":\"i4\",\"t\":\"吐司\",\"g\":\"麵包\"}]}",
                        argv[1]);
    else
        n = rt_snprintf(json, sizeof(json),
                        "{\"v\":2,\"op\":\"detail\",\"id\":\"%s\",\"note\":\"剛剛更新\",\"items\":["
                        "{\"id\":\"p56\",\"t\":\"Fix BLE reconnect\",\"a\":\"#56\",\"c\":2},"
                        "{\"id\":\"p57\",\"t\":\"Widget P2a templates\",\"a\":\"#57\",\"c\":3},"
                        "{\"id\":\"p58\",\"t\":\"PMU calibration on LCPU\",\"a\":\"#58\",\"c\":1},"
                        "{\"id\":\"p59\",\"t\":\"Idle link params\",\"a\":\"#59\",\"c\":4},"
                        "{\"id\":\"p60\",\"t\":\"一個很長很長的中文標題會被截斷顯示\",\"a\":\"#60\"}]}",
                        argv[1]);
    if (n > 0 && n < (int)sizeof(json))
        face_widget_post_json((const uint8_t *)json, (uint16_t)n);
    return 0;
}
MSH_CMD_EXPORT(fw_detail, face widget strip: fake a phone detail answer);

/* fw_check — an AI-made check list card, as the phone would put it. */
static int fw_check(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    static const char json[] =
        "{\"v\":2,\"op\":\"put\",\"w\":[{\"id\":\"ai1\",\"t\":\"check\",\"icon\":\"check\","
        "\"c\":2,\"title\":\"買菜清單 · 1/5\",\"sub\":\"全部買齊了\",\"items\":["
        "{\"id\":\"i0\",\"t\":\"牛奶\",\"g\":\"乳製品\"},{\"id\":\"i2\",\"t\":\"香蕉\",\"g\":\"蔬果\"}]}]}";
    face_widget_post_json((const uint8_t *)json, (uint16_t)(sizeof(json) - 1));
    return 0;
}
MSH_CMD_EXPORT(fw_check, face widget strip: put an AI check list card);

/* Taps, long presses and paging touch LVGL, so drive them through the touch sim
   (touch_tap / touch_press / touch_swipe on the strip), never from this thread. */

static int fw_state(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rt_kprintf("have=%d cards=%d page=%d seq=%u age=%us off=%ds caps=%d strip=%d ticker=%d\n",
               s_have, s_count, s_page, (unsigned)s_seq, (unsigned)(watch_now() - s_rx_time),
               (int)s_clock_off, s_phone_caps, strip_alive(), s_ticker != NULL);
    for (uint8_t i = 0; i < s_count; i++)
        rt_kprintf("  [%d] %s t=%s '%s' / '%s' end=%u left=%u acts=%d\n", i, s_cards[i].id,
                   s_type_names[s_cards[i].type], s_cards[i].title, s_cards[i].sub,
                   (unsigned)s_cards[i].end, (unsigned)s_cards[i].left, s_cards[i].n_act);
    return 0;
}
MSH_CMD_EXPORT(fw_state, face widget strip: dump state);
#endif
