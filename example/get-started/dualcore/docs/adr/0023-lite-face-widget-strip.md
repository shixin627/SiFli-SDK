# ADR-0023 — Lite 錶盤 widget 列：手機取資料、手錶照樣板畫、左右滑翻頁

- **Status**: proposed (2026-12-14),branch `feat/watch-lite-pc-touchpad`;尚未實作
- **Agent**: Claude
- **Scope**: 手錶 lite OS(`APP_WATCH_LITE_OS`)+ SkaiLink 手機 app。手機端本 ADR 只定介面與職責,
  實作細節由 SkaiLink 那邊另行確認(撰寫時未讀到手機 repo)。
- **Trigger**: founder 2026-12-14:「在錶盤下方地球天際線下方的區域做 widget 釘選,手機上拿
  GitHub / Calendar 權限顯示最新狀態,手機 app 上布置 widget 布局,手錶 widget 左右滑可以翻動。」

## Context

1. **空間很小**。螢幕 466×466 圓形;地球圖 `LV_ALIGN_BOTTOM_MID, 0, -30`
   (`app_clock_earth_digita.c:462`)。天際線以下到圓邊的弦長約:y≈400 時 ~320 px、
   y≈430 時 ~250 px(由圓形幾何推算,實際以地球圖素材的天際線高度為準,**待上機量**)。
   只放得下「圖示 + 1~2 行字」,不能放清單。
2. **錶盤手勢已經很滿**(lite,ADR-0022 §2–3):
   - 錶盤 tile 只開 `LV_DIR_TOP | LV_DIR_BOTTOM`(`app_clock_status_bar.c:2044`),
     **左右滑沒人用** → 可以拿來翻 widget。
   - 全螢幕 `face_swipe_catcher`(`app_clock_main.c`)已經做方向鎖定與路由
     (`s_face_swipe_route`),**單擊錶盤 = 開電腦觸控板**(`9886cb016`,RELEASED + `tap_candidate`
     → `pc_touchpad_show()`)。
3. **手錶沒有網路**;所有雲端資料一定經手機。BLE 也同時服務電腦觸控板(雙連線),
   大量傳輸會跟游標搶 radio(`KEY_POINTER_BUSY` 0x36)。
4. **耗電**:SDK 每次重畫都是整個畫面刷新(局部刷新停用,`lv_lcd.c`);governor 平時 1 Hz。
   熄屏時 GUI 執行緒暫停。剛做完電腦連線閒置放寬(15 ms → 45–60 ms),不能因為 widget
   又把 radio 或 HCPU 叫醒得更頻繁。
5. **檔案系統很緊**(ADR-0010:`/` 只有 ~5.8 MB),持久化要小。

## 決策

### 1. 職責切分:手機是「資料 + 排版決策」,手錶是「樣板渲染器」

- **手機**負責:OAuth / 系統權限、抓資料、挑要顯示的字、截斷長度、決定順序、決定多久算過期。
  token 永遠只在手機的 Keychain / Keystore,**不進手錶、不進 BLE**。
- **手錶**只認識固定幾種樣板與內建圖示,收到什麼畫什麼;不解析 GitHub / 行事曆語意。
- 好處:新增資料來源(天氣、股價、桌面 app…)只改手機,手錶韌體不用重發;手錶程式小、
  好測、好省電。

### 2. 樣板(v1 只做三種)

| `t` | 版面 | 用途 |
|---|---|---|
| `stat` | 圖示 + 大字 `title`(數字/短詞)+ 小字 `sub` | GitHub「3 PR 待審 / main CI ✓」 |
| `event` | 圖示 + `title` + 手錶**自己算**的相對時間(「12 分後」「進行中」) | 下一個行程 |
| `text2` | 圖示 + 兩行字 | 其他通用 |

- 圖示是手錶內建的一組字串 enum(`github`、`calendar`、`check`、`x`、`dot`、`generic`…),
  不認得的一律畫 `generic`(前向相容)。**不傳圖片**:一張 300×80 RGB565 = 48 KB,
  會跟觸控板搶 radio。
- 強調色 `c` 用調色盤索引(0–7),不用任意 RGB —— 統一視覺,也避免手機傳出在 AMOLED 上
  刺眼或看不見的顏色。
- `event` 的倒數由手錶在**亮屏時、跟分鐘數字同一次重畫**時更新,不另外排計時器,也不需要
  手機每分鐘推送。

### 3. BLE 協定(skailink 群組,同一個 commit 改 `communicate_parse_skailink.h/.c` 與手機
`WatchProtocol.kt/.swift`)

**`KEY_WIDGETS = 0x37`,phone→watch(DOWNLINK)**,UTF-8 JSON,整份覆蓋(不做差分):

```json
{"v":1,"seq":42,"now":1765698000,"w":[
  {"id":"gh","t":"stat","icon":"github","c":2,"title":"3 PR","sub":"main CI ✓",
   "stale":900,"tap":"detail",
   "items":[{"title":"fix: ble reconnect","sub":"SiFli-SDK #55"}]},
  {"id":"cal","t":"event","icon":"calendar","c":4,"title":"Design review",
   "start":1765700000,"end":1765703600,"at":"15:00","stale":3600,"tap":"phone"}
]}
```

- `now`:手機送出當下的 epoch 秒。手錶 RTC 由 `KEY_TIME_SETTINGS` 以**當地時間欄位**設定,
  `time()` 不一定是真實 epoch;手錶在收到時記下 `now - time()` 的差,之後用它換算倒數
  (存進 `/widgets.json`,重開機後仍可用)。沒有 `now` 時差值視為 0。
- `at`:手機排好的開始時間字串(時區由手機處理)。距開始超過 60 分鐘的行程顯示它,
  60 分鐘內顯示手錶自算的「N 分後 / 即將開始 / 進行中 / 已結束」。

- `seq`:手機每次內容變動 +1;手錶用它去重,並在請求時回報自己手上的版本。
- `w` 的陣列順序就是翻頁順序(= 手機布局編輯器的順序)。`"w":[]` = 清空,widget 列隱藏。
- `start` / `end`:Unix epoch 秒(手機時鐘);手錶用 RTC + `now` 換算出的差值算相對時間。
- `stale`:秒;資料超過這麼久沒更新,手錶把卡片淡化並加「n 分前」。
- `tap`:`detail`(手錶開詳細頁,畫 `items` 最多 3 筆)/ `phone`(送 tap 事件給手機)/ `none`。
  P1 只實作 `phone`;`detail` 與 `items` 在 P3,P1 收到時當成 `none`。
- 上限:最多 6 張卡、整份 ≤ 1 KB;字串由手機截斷(`title` ≤ 24 字元、`sub` ≤ 32 字元)。
  手錶照樣做長度防護,超過就截斷,不信任輸入。
- 不認得的欄位略過、不認得的 `t` 整張跳過(前向相容)。

**`KEY_WIDGET_EVENT = 0x38`,watch→phone(UPLINK)**:

- `{"req":1,"seq":41}`:請手機更新。只在 **亮屏 且 資料超過 5 分鐘 且 距上次請求 ≥ 60 s** 時送。
- `{"tap":"cal"}`:使用者點了 `tap:"phone"` 的卡。

**能力協商**:沿用 `SET_PHONE_OS` byte 1 的 capability bits(bit 0 = 清單回復、bit 1 = 通知回覆),
新增 **bit 2 = widgets**。手機沒宣告就不送 `req`;手錶也不會顯示 widget 列(沒有資料)。

### 4. 手錶端

- **模組**:新目錄 `gui_apps/face_widget/`,只在 lite 編(SConscript `depend = APP_WATCH_LITE_OS`)。
  介面比照 `pc_touchpad_attach()`:`face_widget_attach(face_container)` / `face_widget_detach()`,
  錶盤自己決定要不要掛。**v1 只掛地球錶盤**。
- **資料流**:BLE 執行緒收到 0x37 → 複製到 pending 槽 → `lvgl_send_msg` 交給 GUI 執行緒解析 cJSON
  並重建卡片(比照 `pc_link_post_tasks_json` / `pc_link_apply_pending_tasks` 的作法,
  不在 BLE 執行緒碰 LVGL)。
- **持久化**:最後一份原始 JSON 寫進 `/widgets.json`(≤ 1 KB),只有 `seq` 變了才寫。
  開機或錶盤建立時讀回,斷線、重開機照樣顯示(加上過期淡化)。
- **手勢**(整合進既有 `face_swipe_catcher`,**不**另開巢狀 scrollable / tileview,避免跟外層
  tileview 搶手勢):
  - 按下點落在 widget 區且方向鎖定為**水平** → 新路由「widget 翻頁」:卡片跟手指走,放開依
    位移/速度決定翻到下一張或彈回,兩端不循環(有頁點提示)。
  - 落在 widget 區但方向是**垂直** → 照舊走既有路由(通知 / 多工頁)。
  - 落在 widget 區的**單擊** → widget 的 `tap` 行為,**不開觸控板**;widget 區以外的單擊照舊開觸控板。
  - 沒有資料時 widget 區不存在,整個錶盤行為跟現在完全一樣。
- **重畫時機**:只在 資料變了 / 翻頁 / `event` 卡可見時的分鐘重畫。翻頁動畫期間 governor 本來
  就會切 60 Hz,動畫結束回 1 Hz。熄屏時什麼都不做。
- **詳細頁**:`tap:"detail"` 開一個全螢幕清單頁(最多 3 筆 `items`),返回手勢回錶盤。

### 5. 手機端(SkaiLink,職責與建議,實作細節由手機端確認)

- **行事曆**:讀**系統行事曆**(iOS EventKit / Android `CalendarContract` + `READ_CALENDAR`),
  不做 Google OAuth。Google / Outlook / iCloud 只要加在手機上都讀得到。提供「隱藏行程標題」
  選項(手錶螢幕別人看得到)。
- **GitHub**:OAuth App **device flow**(不需要在 app 內放 client secret)。
  - 「待我 review 的 PR」:Search API `is:open is:pr review-requested:@me`。
  - 「釘選 repo 的 CI」:Checks / combined status API。
  - 「未讀通知數」:Notifications API。**待確認**:Notifications API 對 token 類型有限制
    (據了解不支援 GitHub App 的 token、需要 classic OAuth scope `notifications`),
    存取私有 repo 的 CI 需要 `repo` scope —— 權限範圍要在手機端定案前查清楚,能少給就少給。
  - 一律用 conditional request(ETag / `If-None-Match`),遵守 `X-Poll-Interval`。
- **布局編輯器**:列出可用 widget(行事曆、GitHub 各子項…)→ 勾選、拖曳排序、每張選強調色;
  旁邊有圓形遮罩的手錶比例預覽。存檔即推一份 0x37。
- **何時推**:(a) 內容雜湊變了且 app 在前景;(b) 收到手錶 `req`;(c) 每次 BLE 連上補推一次。
  iOS 背景定時抓資料不可靠,所以主要靠 (b):手錶亮屏送的 BLE 事件會把背景的 iOS app 叫醒。
  **待確認**:手機 app 在 iOS / Android 背景收到 BLE 事件後,是否有足夠時間打 GitHub API
  (Android 若已有常駐前景服務就沒問題)。

### 6. 耗電預算

- radio:手機只在內容變了才推(每次 ≤ 1 KB,幾個封包);手錶的 `req` 最多每 5 分鐘一次、
  只在亮屏。對比電腦連線閒置時每 300 ms 一次的連線事件,可忽略。
- HCPU:熄屏零成本;亮屏只多「資料變了 / 翻頁」的重畫,`event` 倒數併在既有的分鐘重畫。
- flash:`/widgets.json` 只在 `seq` 變時寫,≤ 1 KB。

## 考慮過但不採用

| 方案 | 不採用的原因 |
|---|---|
| 手錶自己連網抓 | 手錶沒有網路;token 也不該進手錶 |
| 手機畫好圖片傳給手錶 | 每張 ~48 KB,跟觸控板搶 radio,也吃 PSRAM / flash;樣板就夠用 |
| 手錶內用巢狀 LVGL tileview / scrollable 做翻頁 | 會跟外層 tileview 與錶盤 catcher 搶手勢;lite 已經在 catcher 做方向鎖定,加一條路由最穩 |
| 差分更新(只送變動的卡) | 整份 ≤ 1 KB,差分省不了多少,卻多一堆狀態同步的 bug 機會 |
| v1 就做所有錶盤 | 每個錶盤下方可用空間不同,先在地球錶盤驗證手感與耗電 |

## 分階段

1. **P1 手錶 MVP + 行事曆**:協定 0x37/0x38 與 capability bit、`face_widget` 模組(`stat`、`event`)、
   catcher 新路由、`/widgets.json`;手機讀系統行事曆推下一個行程。不需要任何 OAuth。
   **驗收**:實機左右翻頁不誤觸觸控板、上下滑照舊、斷線重開機後仍顯示並正確淡化、
   熄屏待機電流與改動前無差異。
2. **P2 GitHub**:手機 device flow + 三個 GitHub 子 widget;手錶亮屏 `req`。
   **驗收**:亮屏後幾秒內看到最新狀態;5 分鐘內重複亮屏不重複請求。
3. **P3 完善**:手機布局編輯器 + 預覽、`text2`、詳細頁、桌面 app 當第二資料來源(同 schema)、
   評估其他錶盤是否接上。

## 驗證計畫

- **PC sim**:用 MSH 命令灌假 0x37 payload(比照 `pc_dictation_test_json`),驗證排版、截斷、
  不認得的 `t` / 欄位、空陣列、壞 JSON。
- **實機模擬觸控**(`docs/real-hw-touch-test.md`):在 widget 區反覆水平滑、垂直滑、單擊,確認路由
  不串線、不洩漏記憶體。
- **耗電**:熄屏連著手機 + 電腦,改動前後各量一晚的掉電量。

## 待 founder 決定

1. widget 區只在地球錶盤,還是之後所有錶盤都要?(本 ADR 先做地球錶盤)
2. 點卡片的預設行為:手錶詳細頁,還是在手機打開對應內容?(本 ADR 由手機逐張指定 `tap`)
3. GitHub 要給哪些權限(是否需要私有 repo 的 CI)?
4. 行事曆要不要預設隱藏行程標題?
