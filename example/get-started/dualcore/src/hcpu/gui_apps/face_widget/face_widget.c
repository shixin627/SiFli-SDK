/*
 * face_widget — the widget strip under the earth face's skyline (lite OS, ADR-0023).
 *
 * Threads: face_widget_post_json() / face_widget_phone_caps() run on the BLE side;
 * everything else runs on the GUI thread (the post hands the payload over through a
 * single slot + LVGL_MSG_TYPE_FACE_WIDGET_RAW, like pc_link's task list).
 *
 * The last payload is kept in FW_FILE so the strip survives a reboot or a dropped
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
#include "ui_handler.h"
#include "ui_helper.h"
#include "lv_ext_resource_manager.h"
#include "watch_global_data.h"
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
/* Bench switch (like TP_LATENCY_BENCH): 1 = when no widget data exists, show the
   three demo cards at boot without saving them — the watch build has no MSH, so
   this is how the strip is checked on hardware before the phone side exists.
   Must be 0 in anything that is committed / released. */
#ifndef FACE_WIDGET_DEMO
#define FACE_WIDGET_DEMO 0
#endif

#define FW_FILE "/widgets.json"
#define FW_FILE_TMP "/widgets.tmp"

/* ---- refresh requests ---- */
#define FW_REQ_AGE_S 300     /* ask only when our data is older than this */
#define FW_REQ_GAP_S 60      /* and never more often than this */

/* ---- geometry: below the skyline of a 466x466 round screen. Card y 352..424:
   the bottom edge's straight part (x +-116) and its rounded corners stay inside
   the circle (half-chord ~133 px at y 424; corner tip ~230 px from the centre).
   TODO(hw): check against the earth picture's skyline on the watch. ---- */
#define FW_CARD_W 280
#define FW_CARD_H 72
#define FW_CARD_R 24 /* the notification card's 80 px corner at 252 px tall, scaled */
#define FW_DOTS_H 12
#define FW_STRIP_BOTTOM 30 /* screen bottom -> strip bottom */
#define FW_HIT_MARGIN 8
#define FW_ICON_D 44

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

typedef enum
{
    FW_T_STAT = 0,
    FW_T_EVENT,
} fw_type_t;

typedef enum
{
    FW_ICON_GENERIC = 0,
    FW_ICON_GITHUB,
    FW_ICON_CALENDAR,
    FW_ICON_CHECK,
    FW_ICON_X,
    FW_ICON_DOT,
} fw_icon_t;

typedef struct
{
    char id[FW_ID_MAX + 1];
    uint8_t type;  /* fw_type_t */
    uint8_t icon;  /* fw_icon_t */
    uint8_t color; /* palette index */
    bool tap_phone;
    char title[FW_TITLE_CP * 4 + 1];
    char sub[FW_SUB_CP * 4 + 1];
    char at[FW_AT_CP * 4 + 1];
    uint32_t start; /* epoch s (phone clock); 0 = none */
    uint32_t end;
    uint32_t stale_s; /* 0 = never stale */
} fw_card_t;

/* ---- data (GUI thread) ---- */
static fw_card_t s_cards[FW_MAX_CARDS];
static uint8_t s_count;
static uint32_t s_seq;
static bool s_have;        /* a payload was received / loaded */
static uint32_t s_rx_time; /* watch time() when it arrived */
static int32_t s_clock_off; /* phone epoch - watch time() */
static uint32_t s_last_req;
static bool s_loaded;      /* FW_FILE read once */

/* ---- BLE -> GUI ---- */
static char *s_pending;
static volatile bool s_phone_caps;

/* ---- UI (GUI thread) ---- */
static lv_obj_t *s_parent; /* the face background we live in */
static lv_obj_t *s_strip;
static lv_obj_t *s_track;
static lv_obj_t *s_card[FW_MAX_CARDS];
static lv_obj_t *s_sub_lbl[FW_MAX_CARDS];
static lv_obj_t *s_dot[FW_MAX_CARDS];
static uint8_t s_page;
static lv_coord_t s_drag_base;
static lv_coord_t s_drag_dx; /* last drag offset seen */
static lv_coord_t s_drag_vx; /* its change over the last indev read (flick speed) */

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

static uint8_t icon_from(const char *s)
{
    if (s == NULL)
        return FW_ICON_GENERIC;
    if (strcmp(s, "github") == 0)
        return FW_ICON_GITHUB;
    if (strcmp(s, "calendar") == 0)
        return FW_ICON_CALENDAR;
    if (strcmp(s, "check") == 0)
        return FW_ICON_CHECK;
    if (strcmp(s, "x") == 0)
        return FW_ICON_X;
    if (strcmp(s, "dot") == 0)
        return FW_ICON_DOT;
    return FW_ICON_GENERIC;
}

/* Fill `out` from one payload object ({"v","seq","now","w"}). False = shape wrong,
   keep what we have. Unknown card types are skipped (forward compatible). */
static bool parse_payload(const cJSON *root, fw_card_t *out, uint8_t *count, uint32_t *seq,
                          uint32_t *phone_now)
{
    const cJSON *list = cJSON_GetObjectItem(root, "w");
    if (!cJSON_IsObject(root) || !cJSON_IsArray(list))
        return false;
    *seq = json_u32(root, "seq");
    *phone_now = json_u32(root, "now");
    uint8_t n = 0;
    const cJSON *w = NULL;
    cJSON_ArrayForEach(w, list)
    {
        if (n >= FW_MAX_CARDS)
            break;
        const char *t = json_str(w, "t");
        const char *id = json_str(w, "id");
        if (!cJSON_IsObject(w) || t == NULL || !id_ok(id))
            continue;
        fw_card_t *c = &out[n];
        memset(c, 0, sizeof(*c));
        if (strcmp(t, "stat") == 0)
            c->type = FW_T_STAT;
        else if (strcmp(t, "event") == 0)
            c->type = FW_T_EVENT;
        else
            continue;
        strcpy(c->id, id); /* id_ok: <= FW_ID_MAX */
        c->icon = icon_from(json_str(w, "icon"));
        c->color = (uint8_t)(json_u32(w, "c") & 7u);
        const char *tap = json_str(w, "tap");
        c->tap_phone = tap != NULL && strcmp(tap, "phone") == 0;
        utf8_copy(c->title, sizeof(c->title), json_str(w, "title"), FW_TITLE_CP);
        utf8_copy(c->sub, sizeof(c->sub), json_str(w, "sub"), FW_SUB_CP);
        utf8_copy(c->at, sizeof(c->at), json_str(w, "at"), FW_AT_CP);
        c->start = json_u32(w, "start");
        c->end = json_u32(w, "end");
        c->stale_s = json_u32(w, "stale");
        n++;
    }
    *count = n;
    return true;
}

/* ======================================================================== */
/* Persistence: {"rx":<watch time>,"off":<clock offset>,"p":<payload>}      */
/* ======================================================================== */

static void save_file(const char *payload)
{
#ifndef BSP_USING_PC_SIMULATOR
    int fd = open(FW_FILE_TMP, O_WRONLY | O_CREAT | O_TRUNC | O_BINARY, 0666);
    if (fd < 0)
    {
        LOG_W("save: open failed");
        return;
    }
    char head[48];
    int hn = rt_snprintf(head, sizeof(head), "{\"rx\":%u,\"off\":%d,\"p\":", (unsigned)s_rx_time,
                         (int)s_clock_off);
    size_t pn = strlen(payload);
    bool ok = write(fd, head, hn) == hn && write(fd, payload, pn) == (int)pn &&
              write(fd, "}", 1) == 1;
    close(fd);
    if (!ok)
    {
        LOG_W("save: write failed");
        unlink(FW_FILE_TMP);
        return;
    }
    unlink(FW_FILE); /* FatFs rename does not replace */
    if (rename(FW_FILE_TMP, FW_FILE) != 0)
        LOG_W("save: rename failed");
#else
    (void)payload;
#endif
}

static void load_file(void)
{
#ifndef BSP_USING_PC_SIMULATOR
    int fd = open(FW_FILE, O_RDONLY | O_BINARY);
    if (fd < 0)
        return; /* nothing saved yet */
    const size_t cap = FW_JSON_MAX + 64;
    char *buf = (char *)rt_malloc(cap + 1);
    if (buf == NULL)
    {
        close(fd);
        return;
    }
    int n = read(fd, buf, cap);
    close(fd);
    if (n <= 0)
    {
        rt_free(buf);
        return;
    }
    buf[n] = '\0';
    cJSON *root = cJSON_Parse(buf);
    rt_free(buf);
    uint32_t seq, phone_now;
    uint8_t count;
    static fw_card_t tmp[FW_MAX_CARDS];
    if (root != NULL && parse_payload(cJSON_GetObjectItem(root, "p"), tmp, &count, &seq, &phone_now))
    {
        memcpy(s_cards, tmp, sizeof(s_cards));
        s_count = count;
        s_seq = seq;
        s_rx_time = json_u32(root, "rx");
        const cJSON *off = cJSON_GetObjectItem(root, "off");
        s_clock_off = cJSON_IsNumber(off) ? (int32_t)off->valuedouble : 0;
        s_have = true;
        LOG_I("loaded %d card(s), seq %u", count, (unsigned)seq);
    }
    else
    {
        LOG_W("saved file unreadable, ignored");
    }
    cJSON_Delete(root);
#endif
}

/* ======================================================================== */
/* Drawing                                                                  */
/* ======================================================================== */

static bool strip_alive(void)
{
    return s_strip != NULL && lv_obj_is_valid(s_strip);
}

static const char *icon_text(uint8_t icon)
{
    switch (icon)
    {
    case FW_ICON_GITHUB:
        return "GH";
    case FW_ICON_CALENDAR:
        return "日";
    case FW_ICON_CHECK:
        return "OK";
    case FW_ICON_X:
        return "!";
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
    int64_t now = (int64_t)watch_now() + s_clock_off;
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

static bool card_stale(const fw_card_t *c)
{
    return c->stale_s != 0 && watch_now() - s_rx_time > c->stale_s;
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
        if (c->type == FW_T_EVENT && lv_obj_is_valid(s_sub_lbl[i]))
        {
            event_text(c, buf, sizeof(buf));
            if (strcmp(lv_label_get_text(s_sub_lbl[i]), buf) != 0)
                lv_label_set_text(s_sub_lbl[i], buf);
        }
        if (lv_obj_is_valid(s_card[i]))
        {
            lv_opa_t opa = card_stale(c) ? LV_OPA_50 : LV_OPA_COVER;
            if (lv_obj_get_style_opa(s_card[i], LV_PART_MAIN) != opa)
                lv_obj_set_style_opa(s_card[i], opa, 0);
        }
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

static void build_card(uint8_t i)
{
    const fw_card_t *c = &s_cards[i];
    lv_obj_t *card = plain_obj(s_track);
    lv_obj_set_size(card, FW_CARD_W, FW_CARD_H);
    lv_obj_set_pos(card, (lv_coord_t)(i * FW_CARD_W), 0);
    lv_obj_set_style_radius(card, FW_CARD_R, 0);
    lv_obj_set_style_bg_color(card, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(card, FW_GLASS_FILL_OPA, 0);
    lv_obj_set_style_border_color(card, lv_color_white(), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_border_opa(card, FW_GLASS_RIM_OPA, 0);
    for (size_t g = 0; g < sizeof(s_glow) / sizeof(s_glow[0]); g++)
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
    s_card[i] = card;

    lv_obj_t *icon = plain_obj(card);
    lv_obj_set_size(icon, FW_ICON_D, FW_ICON_D);
    lv_obj_align(icon, LV_ALIGN_LEFT_MID, (FW_CARD_H - FW_ICON_D) / 2, 0);
    lv_obj_set_style_radius(icon, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(icon, lv_color_hex(s_palette[c->color]), 0);
    lv_obj_set_style_bg_opa(icon, LV_OPA_COVER, 0);
    const char *glyph = icon_text(c->icon);
    if (glyph[0] != '\0')
    {
        lv_obj_t *g = lv_label_create(icon);
        lv_obj_set_style_text_font(g, LV_EXT_FONT_GET(get_system_font_size(-4)), 0);
        lv_obj_set_style_text_color(g, lv_color_white(), 0);
        lv_label_set_text(g, glyph);
        lv_obj_center(g);
    }

    lv_coord_t text_x = (FW_CARD_H - FW_ICON_D) / 2 + FW_ICON_D + 12;
    lv_coord_t text_w = FW_CARD_W - text_x - FW_CARD_R;

    lv_obj_t *title = lv_label_create(card);
    lv_obj_set_style_text_font(title, LV_EXT_FONT_GET(get_system_font_size(-2)), 0);
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_label_set_long_mode(title, LV_LABEL_LONG_DOT);
    lv_obj_set_width(title, text_w);
    lv_label_set_text(title, c->title);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, text_x, 10);

    lv_obj_t *sub = lv_label_create(card);
    lv_obj_set_style_text_font(sub, LV_EXT_FONT_GET(get_system_font_size(-4)), 0);
    lv_obj_set_style_text_color(sub, lv_color_hex(0xB0B0B0), 0);
    lv_label_set_long_mode(sub, LV_LABEL_LONG_DOT);
    lv_obj_set_width(sub, text_w);
    if (c->type == FW_T_EVENT)
    {
        char buf[FW_SUB_CP * 4 + 1];
        event_text(c, buf, sizeof(buf));
        lv_label_set_text(sub, buf);
    }
    else
    {
        lv_label_set_text(sub, c->sub);
    }
    lv_obj_align(sub, LV_ALIGN_BOTTOM_LEFT, text_x, -10);
    s_sub_lbl[i] = sub;
}

static void ui_clear(void)
{
    if (strip_alive())
        lv_obj_del(s_strip); /* children and their animations go with it */
    s_strip = NULL;
    s_track = NULL;
    memset(s_card, 0, sizeof(s_card));
    memset(s_sub_lbl, 0, sizeof(s_sub_lbl));
    memset(s_dot, 0, sizeof(s_dot));
}

static void ui_build(void)
{
    ui_clear();
    if (s_parent == NULL || !lv_obj_is_valid(s_parent) || s_count == 0)
        return;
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
            lv_obj_set_pos(dot, (lv_coord_t)(x0 + i * (d + gap)), FW_CARD_H + (FW_DOTS_H - d) / 2);
            lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_color(dot, lv_color_white(), 0);
            s_dot[i] = dot;
        }
        dots_update();
    }
    refresh_dynamic();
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
    static fw_card_t tmp[FW_MAX_CARDS];
    uint8_t count = 0;
    uint32_t seq = 0, phone_now = 0;
    if (root == NULL || !parse_payload(root, tmp, &count, &seq, &phone_now))
    {
        LOG_W("bad payload, kept the current cards");
        cJSON_Delete(root);
        rt_free(buf);
        return;
    }
    cJSON_Delete(root);

    s_rx_time = watch_now();
    if (phone_now != 0)
        s_clock_off = (int32_t)((int64_t)phone_now - (int64_t)s_rx_time);
    bool same = s_have && seq != 0 && seq == s_seq;
    s_have = true;
    if (same)
    {
        /* Re-sent unchanged (reconnect / our request): only freshness changed. */
        LOG_D("seq %u unchanged", (unsigned)seq);
        refresh_dynamic();
        rt_free(buf);
        return;
    }
    memcpy(s_cards, tmp, sizeof(s_cards));
    s_count = count;
    s_seq = seq;
    s_page = 0;
    LOG_I("%d card(s), seq %u, clock offset %d s", count, (unsigned)seq, (int)s_clock_off);
#if !FACE_WIDGET_DEMO
    save_file(buf);
#endif
    rt_free(buf);
    ui_build();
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
#if FACE_WIDGET_DEMO
        if (!s_have)
            demo_post(); /* applied on the next ui_handler pass */
#endif
    }
    s_parent = face_bg;
    s_strip = NULL; /* any old strip went with the previous face */
    ui_build();
}

void face_widget_detach(void)
{
    /* The face deletes its background (and our strip with it). */
    s_parent = NULL;
    s_strip = NULL;
    s_track = NULL;
    memset(s_card, 0, sizeof(s_card));
    memset(s_sub_lbl, 0, sizeof(s_sub_lbl));
    memset(s_dot, 0, sizeof(s_dot));
}

void face_widget_on_resume(void)
{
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

void face_widget_tap(void)
{
    if (s_page >= s_count)
        return;
    const fw_card_t *c = &s_cards[s_page];
    LOG_I("tap '%s'%s", c->id, c->tap_phone ? " -> phone" : "");
#ifndef BSP_USING_PC_SIMULATOR
    if (c->tap_phone && SkaiWatchSys.connected_to_phone)
        commu_send_widget_tap(c->id);
#endif
}

/* ======================================================================== */
/* MSH: fake payloads for the PC sim / bench                                */
/* ======================================================================== */

#if FACE_WIDGET_DEMO || defined(RT_USING_FINSH)
static void demo_post(void)
{
    uint32_t now = watch_now();
    char json[768];
    int n = rt_snprintf(json, sizeof(json),
                        "{\"v\":1,\"seq\":%u,\"now\":%u,\"w\":["
                        "{\"id\":\"cal\",\"t\":\"event\",\"icon\":\"calendar\",\"c\":4,"
                        "\"title\":\"Design review\",\"start\":%u,\"end\":%u,\"at\":\"15:00\","
                        "\"stale\":3600},"
                        "{\"id\":\"gh\",\"t\":\"stat\",\"icon\":\"github\",\"c\":2,"
                        "\"title\":\"3 PR 待審\",\"sub\":\"main CI OK\",\"stale\":900,"
                        "\"tap\":\"phone\"},"
                        "{\"id\":\"ci\",\"t\":\"stat\",\"icon\":\"x\",\"c\":1,"
                        "\"title\":\"CI failed\",\"sub\":\"SiFli-SDK lite\"}]}",
                        (unsigned)(s_seq + 1), (unsigned)now, (unsigned)(now + 25 * 60),
                        (unsigned)(now + 85 * 60));
    face_widget_post_json((const uint8_t *)json, (uint16_t)n);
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
MSH_CMD_EXPORT(fw_demo, face widget strip: load 3 demo cards);

static int fw_clear(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    char json[48];
    int n = rt_snprintf(json, sizeof(json), "{\"v\":1,\"seq\":%u,\"w\":[]}",
                        (unsigned)(s_seq + 1));
    face_widget_post_json((const uint8_t *)json, (uint16_t)n);
    return 0;
}
MSH_CMD_EXPORT(fw_clear, face widget strip: remove all cards);

static int fw_state(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rt_kprintf("have=%d cards=%d page=%d seq=%u age=%us off=%ds caps=%d strip=%d\n", s_have,
               s_count, s_page, (unsigned)s_seq, (unsigned)(watch_now() - s_rx_time),
               (int)s_clock_off, s_phone_caps, strip_alive());
    for (uint8_t i = 0; i < s_count; i++)
        rt_kprintf("  [%d] %s t=%d '%s' / '%s' start=%u stale=%u\n", i, s_cards[i].id,
                   s_cards[i].type, s_cards[i].title, s_cards[i].sub, (unsigned)s_cards[i].start,
                   (unsigned)s_cards[i].stale_s);
    return 0;
}
MSH_CMD_EXPORT(fw_state, face widget strip: dump state);
#endif
