/**
 ******************************************************************************
 * @file   app_ai_chat.h
 * @brief  訂閱制 AI 平台 app(ChatGPT / Claude / Gemini)。
 *
 * 每個「在手機 app 綁定過」的平台在 app 清單上各自一顆圖示(SKAI_LINK KEY_AI_PROVIDERS
 * 0x31 → watch_ai_providers_get())。點圖示 = 開既有的聊天室 app(APP_ID_CHAT),
 * conv id 固定 "ai:<provider>":手機負責執行(ChatGPT 手機直跑、Claude/Gemini 轉桌面官方
 * CLI),手錶只是那條對話的鏡像,不新增任何聊天協議。
 ******************************************************************************
 */
#ifndef APP_AI_CHAT_H
#define APP_AI_CHAT_H

#include "lvgl.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define AI_CHAT_PROVIDER_COUNT 3

    /* 目前已綁定的平台,依固定順序(ChatGPT, Claude, Gemini)把 provider index 填進 out。
       回傳筆數(0..AI_CHAT_PROVIDER_COUNT)。任何 thread 都可呼叫(只讀一個 byte)。 */
    int ai_chat_bound_providers(uint8_t *out, int max);

    /* 在 parent 置中畫一顆平台圖示(圓底 + 平台名),直徑 diameter。不需要圖檔資源。
       LVGL thread。 */
    lv_obj_t *ai_chat_create_icon(lv_obj_t *parent, uint8_t provider, lv_coord_t diameter);

    /* 開該平台的手錶對話(聊天室 app + KEY_CONV_OPEN "ai:<provider>")。LVGL thread。 */
    void ai_chat_open(uint8_t provider);

#ifdef __cplusplus
}
#endif

#endif /* APP_AI_CHAT_H */
