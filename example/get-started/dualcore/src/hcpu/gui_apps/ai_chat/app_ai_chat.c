/**
 ******************************************************************************
 * @file   app_ai_chat.c
 * @brief  訂閱制 AI 平台 app — 見 app_ai_chat.h。
 ******************************************************************************
 */
#include <rtthread.h>
#include <string.h>
#include "lvgl.h"
#include "lv_ext_resource_manager.h"
#include "ui_helper.h"
#include "watch_global_data.h"
#include "lv_chat_page.h"
#include "app_ai_chat.h"

#define DBG_TAG "app.ai_chat"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

typedef struct
{
    uint8_t bit;       /* WATCH_AI_PROVIDER_* */
    const char *id;    /* KEY_CONV_OPEN id / KEY_CONV_STATE sid */
    const char *title; /* 聊天室標題 */
    const char *mark;  /* 圖示上的字 —— 刻意不放官方 logo 圖檔:沒資源成本,也不碰商標素材 */
    uint32_t color;    /* 圖示底色 */
} ai_provider_t;

/* 順序 = app 清單上的畫圖順序;與 WATCH_AI_PROVIDER_* bit 順序一致。 */
static const ai_provider_t s_providers[AI_CHAT_PROVIDER_COUNT] = {
    {WATCH_AI_PROVIDER_CHATGPT, "ai:chatgpt", "ChatGPT", "GPT", 0x10A37F},
    {WATCH_AI_PROVIDER_CLAUDE, "ai:claude", "Claude", "Claude", 0xD97757},
    {WATCH_AI_PROVIDER_GEMINI, "ai:gemini", "Gemini", "Gemini", 0x4C7BF4},
};

int ai_chat_bound_providers(uint8_t *out, int max)
{
    uint8_t mask = watch_ai_providers_get();
    int n = 0;
    for (uint8_t i = 0; i < AI_CHAT_PROVIDER_COUNT && n < max; i++)
    {
        if (mask & s_providers[i].bit)
            out[n++] = i;
    }
    return n;
}

lv_obj_t *ai_chat_create_icon(lv_obj_t *parent, uint8_t provider, lv_coord_t diameter)
{
    if (provider >= AI_CHAT_PROVIDER_COUNT)
        return NULL;
    const ai_provider_t *p = &s_providers[provider];

    lv_obj_t *disc = lv_obj_create(parent);
    lv_obj_remove_style_all(disc);
    lv_obj_set_size(disc, diameter, diameter);
    lv_obj_set_style_radius(disc, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(disc, lv_color_hex(p->color), 0);
    lv_obj_set_style_bg_opa(disc, LV_OPA_COVER, 0);
    lv_obj_clear_flag(disc, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_center(disc);

    lv_obj_t *lbl = lv_label_create(disc);
    lv_label_set_text(lbl, p->mark);
    lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl, LV_EXT_FONT_GET(get_system_font_size(0)), 0);
    lv_obj_center(lbl);
    return disc;
}

/* chat_page_open_as_app 是非同步的(app ONSTART 建好房才回呼),所以要記住開哪一個。 */
static uint8_t s_open_provider;

static void ai_chat_after_open(void)
{
    extern bool commu_send_conv_open(const char *title, const char *id, uint8_t index);
    const ai_provider_t *p = &s_providers[s_open_provider];
    /* 先綁房的 sid(也順便補畫上次的轉錄),再請手機推狀態 —— 晚到的別房狀態會被丟掉。 */
    chat_page_try_restore(p->id);
    commu_send_conv_open(p->title, p->id, 0);
    LOG_I("[ai-chat] opened %s", p->id);
}

void ai_chat_open(uint8_t provider)
{
    if (provider >= AI_CHAT_PROVIDER_COUNT)
        return;
    s_open_provider = provider;
    /* AI 回覆用平鋪全寬文字(Hermes 畫風),長答案在圓錶上比氣泡好讀。 */
    chat_page_set_style_hermes(true);
    chat_page_open_as_app(s_providers[provider].title, NULL, ai_chat_after_open);
}

#ifdef RT_USING_FINSH
#include <stdlib.h>
/* 開發用:不接手機也能試圖示。`ai_prov 7` = 三個都綁、`ai_prov 0` = 全解除(會寫進 prefs)。 */
static int ai_prov(int argc, char **argv)
{
    if (argc >= 2)
        watch_ai_providers_set((uint8_t)strtoul(argv[1], NULL, 0));
    rt_kprintf("ai providers mask=0x%02x\n", (unsigned)watch_ai_providers_get());
    return 0;
}
MSH_CMD_EXPORT(ai_prov, ai_prov [mask] - bound AI platforms bit0 chatgpt bit1 claude bit2 gemini);
#endif
