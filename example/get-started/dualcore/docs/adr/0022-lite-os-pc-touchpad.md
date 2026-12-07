# ADR-0022 — Lite 手錶 OS:只留手機連線 + 同時連一台電腦當觸控板

- **Status**: accepted (2026-12-05),branch `feat/watch-lite-pc-touchpad`;真機雙連線 E2E 待驗
- **Agent**: Claude
- **Trigger**: founder 要一個極簡版:app 只留 QR code / 設定;控制中心併進上拉通知欄;
  左側 instruction 列表、下方設備頁移除;手錶同時連一支手機 + 一台電腦;錶盤一碰就浮出觸控板
  控制電腦;下方頁 = 電腦的 multitask 視窗列表;手勢只留「轉手腕拉通知欄」與「返回」。

## 決策

### 1. 一個 Kconfig 開關 `APP_WATCH_LITE_OS`(`project/hcpu/Kconfig.proj`,本 branch default y)

- `gui_apps/SConscript` 的 `lite_skip` 直接不編 16 個 app 目錄。`speech` / `interact` / `test`
  保留:它們是 bloc / 協定 / 自檢的基礎設施,不是使用者 app。
- **不**去 gate `APP_ID_*`:那些 ID 被 instruction list、media、alarm_client、skai_pkg 大量引用,
  gate 掉會連鎖破編譯。改用 `pc_link/lite_os_stubs.c` 把共用模組會呼叫到的 app 入口做成
  「app 沒開」的 no-op,保留原簽名。
- `lv_app_list_layout.c` 整檔在 lite 下編掉(它 include 已不存在的 app header)。
- 反過來,lite 專用的程式只在 lite 編:`gui_apps/pc_link/` 整個目錄 `depend = APP_WATCH_LITE_OS`,
  `hcpu/SConscript` 在非 lite 移除 `ble_pc_link_svc.c`,其餘呼叫點用 `#ifdef` 包起來 ——
  完整版不多一條 thread / 一個 GATT 服務,也不因 lite 專用宣告而編不過。
- instruction list / session pager 在 lite **完全不編**(`app_layout/SConscript` 移除
  `instruction_list.c`、`lv_instruction_list_layout.c`、`lv_session_pager.c`,約 15k 行,
  main.bin -142 KB)。錶盤、滑鼠核心、BLE parser、語音路徑仍會呼叫的入口由
  `pc_link/instruction_list_stubs.c` 一律回「沒有清單」:手機 actions 推送與桌面 session 清單
  在入口丟棄(手機推送不等 ack,不會重送),conv state 一律交給聊天室。`lv_left_cards.c`
  保留,多工頁用它畫卡。

### 2. 錶盤四邊

| 方向 | 原本 | Lite |
|---|---|---|
| 上拉 (1,0) | 通知欄 | 內層橫向 tileview:左 = 通知、右 = 控制中心 |
| 右 (2,1) | 控制中心 | 不可達 |
| 左 (0,1) | instruction / session 列表 | 不可達,兩個模組都不編 |
| 下 (1,2) | 設備頁 | 電腦 multitask 視窗列表 (`pc_tasks_page.c`) |

HOME tile 的 dir 收成 TOP|BOTTOM。進入下方頁時,電腦打開 multitask 檢視
(Windows Win+Tab / macOS Ctrl+↑);離開時送 ESC,但如果剛選了一個視窗就**不**送,
因為桌面在切換視窗時已經自己把檢視關了。

### 3. 碰錶盤 = 原版滑鼠模式觸控板 (`pc_touchpad.c`)

- 有連電腦:手指**一碰**錶盤(PRESSED,不等放開;founder 2026-12-05)就進**原版滑鼠模式**
  (`clock_main_mouse_mode_enter()` → `lv_top_panel_mouse_enter()` → hid_mouse:觸控板 +
  滾輪環),跟完整版從下方停車格進去的是同一層,進場的 heap 釋放(R32/R38)也共用。
  founder 2026-12-05:要的是「周圍是滾輪的那個板」,不是另做一張浮層。
- 同一根手指直接接手:錶盤 catcher 在 PRESSED 裡 `lv_indev_reset(indev, NULL)`,下一輪
  LVGL 以同一個觸點重新 hit-test,落在剛蓋上來的觸控板。這顆「召喚」按壓
  (`hid_mouse_lite_summon_press()`,300 ms 內有效)在觸控板只移游標 —— 不點、不 arm 長按
  拖曳、不進滾輪環,免得叫觸控板順手點到電腦。代價:連著電腦時錶盤中央的上下滑不再拉頁
  (通知 / 視窗列表走邊緣熱區、觸控板底部 bar)。
- 長按觸控板:按住不動滿 0.7 s **當下**就送右鍵 + 小震,不等放開(lite;founder 2026-12-05)。
  之後這一按手指滑只移游標(在右鍵選單裡移動)、放開不點。代價:lite 沒有「長按後拖曳 /
  長按後手腕體感拖曳」。
- 點一下 = 放開**當下**就送左鍵(lite,`ble_hid.c` `BLE_HID_Mouse_Touch_Release`;founder
  2026-12-05「快速點擊一下會有延遲」)。完整版要等 300 ms 看有沒有第二下(double-tap-hold
  拖曳),那段等待就是延遲。lite 不做觸控拖曳:點兩下 = 兩顆 click,電腦自己判成雙擊;
  按住後滑動只移游標。拖曳只走壓感重壓(FSR,`bloc_control.c`,有裝才有)。
- 從**左緣**(左弧滾輪區)起手往右滑 = 返回(lite;founder 2026-12-05):重新啟用 2026-07-02
  停掉的 back-hint 流程,但只認左弧起手(當年停用是因為中央往右也會進、攔游標)。跟手出
  「‹」hint,放開過 80 px 送 HID consumer AC Back(Windows 瀏覽器 / 檔案總管上一頁)。
- **體感(飛鼠)要 `_at_home == false` 才跑**:`bloc_motion_tracking` 在 `is_at_home()` 就
  early return,丟掉每一幀 IMU。完整版進滑鼠模式時 tileview settle 會重算 `_at_home`;lite 的
  觸控板直接蓋在錶盤上、錶盤 1 s tick 也停了,`_at_home` 會一直是 1 → 按住傾斜移游標、
  長按後手腕拖曳、頂部按住飛鼠全部失效(2026-12-05 查出)。`pc_touchpad.c` 進 / 出滑鼠模式時
  主動 `check_is_at_home()`。翻 0 的副作用只有關錶盤左緣 reveal(lite 本來就沒用到)。
- 底部 bar(lite,`lite_appsw_cb`,先過 slop 的方向贏):
  - **左右拖 = 電腦 app 切換器**:按住 Alt(Mac: Cmd)+ Tab,每 50 px 一格(往左 Shift+Tab),
    放開 = 放掉修飾鍵切過去。bar 即時顯示選中的 app(電腦視窗清單有就用名稱,否則「App n」);
    hid_mouse 40 ms poll 的 `devbar_update_name()` 在切換中讓開。鍵盤 report 走
    `BLE_HID_Keyboard_Key()`,序列在 pc_link worker thread(每鍵間隔 30 ms)。觸控板收起時
    `hid_mouse_lite_appsw_cancel()` 一定放掉修飾鍵。
  - **往上拉 = 拉出跟錶盤下方 (1,2) 同一張電腦視窗列表**(`pc_tasks_overlay_pull`),跟手;
    放開過 90 px 打開(同樣送 multitask_enter),否則縮回。實作是把 `pc_tasks_page` 本體暫時
    reparent 到 `lv_layer_top()`(黑底),不另建一份。收回 = 列表頂端往下拉過 110 px,或選一個
    視窗(`pc_link_pick_task`),**都回觸控板,不回錶盤**;觸控板退出 / 錶盤 app stop 時
    立刻收回原 tile(tile 已不在就刪掉,不留在 top layer)。
- 控制目標:`hid_mouse_clear_active_device()` + `pc_link_select_hid_target()`,BLE HID 直連
  電腦,不走手機中繼。hid_mouse 的設備列刷新會把 HID 指回 bonded active device(手機),
  所以每 500 ms 重新指回電腦。底部 bar 顯示電腦名(沒有就「電腦」)。
- 退出:15 秒沒觸控(`lv_disp_get_inactive_time`)、電腦斷線、開別的 app;頂部下拉 =
  直接進通知頁(settle 離開錶盤格時收掉滑鼠模式)。lite 的 (1,2) 是電腦視窗列表,
  不能當完整版那種「跟手拉回錶盤」的底,所以 `panel_reveal_cb` 在 lite 改成 async 退出。
- 沒連電腦:只浮出 3 秒的「電腦未連線 / 控制中心 > 配對電腦」提示(毛玻璃底)。
- 錶盤下方 (1,2) 電腦視窗頁(`pc_tasks_page.c`,founder 2026-12-05):
  - 沒連電腦 = 一顆白底黑字膠囊「配對電腦」:點一下開始配對廣播(`pc_link_pair_start` →
    FAST 廣播 + backoff),膠囊變「停止配對」、下方一行灰字教使用者去電腦藍牙新增;再點一下
    `pc_link_pair_stop` → `ble_app_pc_pairing_stop`(連著手機回 SLOW,否則回一般 backoff)。
    電腦連上或 3 分鐘逾時自動結束(1 s lv_timer 查 `pc_link_pairing()`)。控制中心的
    「配對電腦」走同一個 `pc_link_pair_start`。
  - 有連、清單空 = 只一行「請在電腦開啟 Skaiwalk 桌面 app」(原本另有「No windows synced
    yet」標題疊在上面,拿掉)。
  - 有視窗 = 套 instruction list 的整頁卡片模板(founder 2026-12-06):一個視窗一張
    `lv_left_cards` 卡,大標題 = app 名、說明 = 視窗標題,底色依 app 名雜湊挑 instruction list
    的同一組色板(同 app 永遠同色),翻頁時背景跟著換色。右緣是泡泡輪盤(app 首字 + 同色,
    與圓屏同心,中央最大、往上下縮小變淡):卡片翻頁時輪盤連續跟轉;在右緣弧帶
    (`arc_scroll` detached 模式)上下撥 = **無限循環**,最後一個之後接回第一個,跨首尾那一下
    卡片不做動畫。卡片本身的上下滑仍有頭有尾,第一張再往下拉 = 回錶盤(觸控板上的 overlay
    則是收回觸控板)。點卡 / 點中央泡泡 = 切到那個視窗,點旁邊的泡泡 = 轉到它。
  這張浮層**不能用物件級 `lv_obj_set_style_opa()`**:LVGL 8.3 會走 simple layer 中介圖層,
  這塊硬體不支援,第一次在真機上畫出來就當機(2026-12-05);改逐項 bg/img/text opa。
- 長按:lite 不 arm「長按 + 搖晃開滑鼠 app」,否則放開被擋、觸控板叫不出來(2026-12-05 真機)。

### 4. 雙 BLE 連線(推翻 ADR-0008 的「單一主連線」,僅限 lite)

- `ble_app_second_link_allow(true)` 後,連線改用 per-link mask(最多 2 條)。
  只要有空的 slot,手機連著時也會繼續用 2 s 慢速廣播,讓電腦連得進來。
  沒開這個開關時,完全走原本的單連線路徑。
- **電腦的判定方式** = 連線是 up、不是 `phone_device_idx`,且(本次開機寫過 HID CCCD,**或**
  手機位址已知且這條的對方位址不是手機)。只看「另一條連線」不夠:手機在 login 前,
  它的連線會被誤認成電腦,所以手機位址未知時仍要求 CCCD。
- **CCCD 不會重寫**(2026-12-05 真機):已綁定的 Windows 在手錶重開後重連時**不會**再寫 HID
  CCCD(規格上是 server 要記住,我們只放 RAM)→ 電腦連著卻判成「未連線」、報告也全被
  `is_mouse_config_on` 擋掉。選電腦當 HID 目標時 `ble_hid_assume_subscribed()` 補回。
- **手機那條** = 送 login/bond 進來的連線(`ble_app_set_cbk` 記下的 `s_custom_rx_conn`),
  不再取 `env->conn_idx`(最後連上的那條):刷機重開後手機與電腦同時重連,電腦晚一步連上
  時舊寫法會把電腦當手機。
- 真機驗證(2026-12-05,除錯版 `pc_diag`):手錶重開 → 電腦 14 s 內以 LE 自動重連、沿用綁定加密、
  **未**重寫 CCCD;手機約 20 s 後連上、login 後被正確認成手機,判定出電腦 conn 0。
  **已知缺口**:本次開機手機還沒 login 前,不寫 CCCD 的電腦不被認(避免把手機當電腦),
  手機沒連上就叫不出觸控板。若 Windows 的綁定與手錶對不上(早期多次配對留下的),
  電腦永遠不會用 LE 重連 —— Windows 藍牙設定移除後「控制中心 > 配對電腦」重配即可。
  除錯:console 版(proj.conf 開 FINSH)下 `pc_diag` 印出各連線位址 / 手機 idx / HID 訂閱。
- `ble_hid` 的 CCCD 旗標原本是全域的。改成 per-connection 訂閱 mask,只有最後一條訂閱連線
  斷掉時才清旗標。手機斷線不會再把電腦的 HID 一起清掉。

### 5. 電腦視窗列表:桌面 app 經 BLE 直連手錶(HID 帶不了資料)

手錶本來就以 BLE HID 連著電腦,所以 Skaiwalk 桌面 app 在**同一條連線**上開手錶的
PC-link GATT 服務(`hcpu/ble_pc_link_svc.c`,只負責傳輸;清單狀態在 `pc_link.c`),不經手機、不經雲端 relay(founder 2026-12-06:「不需透過
relay」;第一版走手機中繼,實測挑錯電腦、relay primary 被別台搶走就整段斷)。

| 特徵 | UUID(Windows/Android 寫法) | 方向 | 內容 |
|---|---|---|---|
| 服務 | `00004350-0000-1000-454c-42494c464953` | | |
| write | `00004350-0000-1100-…` | 桌面→手錶 | `{"name","os":"win","t":[[title,app],…]}`,分段:第 1 byte = flags(bit0 首段、bit1 末段),其後 UTF-8;上限 4 KB |
| notify | `00004350-0000-1200-…` | 手錶→桌面 | `{"req":1}` = 進視窗頁要清單;`{"pick":<列>}` = 點了那列 |

- 另開服務而不共用手機的 SkaiLink 服務:訂閱那個服務會把「手機已連線」設起來,電腦不能碰。
- 服務要求加密連線(`SVC_AUTH UNAUTH`);電腦為了 HID 本來就配對過。
- 桌面端(SkaiLink `windows-native` `WatchPcLink`):每 5 秒找「已配對且連著、有這個服務」的
  裝置並訂閱 notify;`req` → `PcWindowList`(啟動器切換器同一套 EnumWindows,Z-order,
  最多 16 列,標題依韌體緩衝在字元邊界截斷);`pick` → 把該視窗帶到前景(最小化先還原)
  再回一份新清單。列號 ↔ 視窗由桌面記住最後送出的那份。
- 收到的 JSON 走 `pc_link_post_tasks_json()`(單槽,只留最新一份)→ GUI thread
  `pc_link_apply_pending_tasks()` 解析並重畫視窗頁。
- Windows 會快取已配對裝置的 GATT 表、不會自己重讀:手錶刷入這個服務後桌面 app 看不到它
  (uncached 查詢回 0x80070016)。所以每條加密連線都送一次只涵蓋本服務範圍的 Service
  Changed indication,讓電腦重讀這幾個 attribute;手機用不到這段,不受影響。
- 原本的手機 key 0x32/0x33/0x34 保留不用(enum 值留著不重用)。

### 5a. 大版本號 0 = lite(founder 2026-12-05)

`watch_global_data.h`:`APP_WATCH_LITE_OS` 時 `VERSION_MAJOR 0`,完整版 1。`update_info.py`
依 `build_sf32lb56-watch_hcpu/rtconfig.h` 選對的那一個寫進 info.json。OTA 不跨大版本:SkaiLink
(Android `FirmwareUpdateService.checkForUpdate`、iOS `WatchOtaUpdateChecker.checkOutcome`)
在頂層 `skaiwatch/29/info.json` 的大版本跟錶不同時,改列版本資料夾、只挑同大版本最新的一個;
沒有就不提示。所以 lite 錶不會被推完整版、完整版也不會被推 lite;lite 版只放
`skaiwatch/29/0.x.y/`,**不要動頂層 info.json**。開發者卡片(Firmware Versions)仍可手動刷任何版本。

### 5b. 不做配戴偵測(founder 2026-12-05)

`bloc_system_perception` 每分鐘(開機即一次)送 LCPU `set_wear_detect_enable(false)` = ADR-0015
的 bypass:一律視為配戴中(充電中除外),不再為判定開 PPG 探測。錶盤上方的配戴紅點不建、
設定頁「佩戴偵測」開關不建。代價:錶放桌上也算戴著 —— 背景心率 / 睡眠會在桌上照跑。

### 6. 手勢只留轉手腕 + 返回

- `gesture_recognition_task` 的 thread 在 lite 下不啟動:不載 TFLite tap/release model,
  也不吃 model RAM。`gesture_sem` 維持 NULL,而所有 producer 本來就會檢查它。
- `bloc_motion_tracking` 的 stage-1 擷取(100 Hz 切窗)在 lite 下也跳過。
- `gesture_handler` 在 lite 下只放行 `GESTURE_EVENT_WRIST_PRONATION`(拉通知欄)和
  `GESTURE_EVENT_BACK`。LCPU 的 PPG tap 路徑仍會回報 press/tap/release,在這裡一律丟掉。

## 取捨 / 已知風險

- **三指平滑上滑沒做**:要宣告 Windows Precision Touchpad 的 HID descriptor 和 feature report,
  才能串流多指 contact。目前只送一次快捷鍵。這是 stage 2。
- ~~`set_main_phonepeer_addr` 用「最後連上的那條」可能抓錯~~:已改用送 login/bond 的連線
  (`s_custom_rx_conn`,見 §4)。
- 手機連著時仍會慢速廣播(2 s),有一點待機功耗代價。
- instruction list 和 session pager 仍然會被建立,只是走不到,還佔著 heap。之後可以再清。
- main.bin 從 2.51 MB 降到 2.12 MB。
