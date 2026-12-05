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

### 2. 錶盤四邊

| 方向 | 原本 | Lite |
|---|---|---|
| 上拉 (1,0) | 通知欄 | 內層橫向 tileview:左 = 通知、右 = 控制中心 |
| 右 (2,1) | 控制中心 | 不可達 |
| 左 (0,1) | instruction / session 列表 | 不可達,instruction bar 強制隱藏 |
| 下 (1,2) | 設備頁 | 電腦 multitask 視窗列表 (`pc_tasks_page.c`) |

HOME tile 的 dir 收成 TOP|BOTTOM。進入下方頁時,電腦打開 multitask 檢視
(Windows Win+Tab / macOS Ctrl+↑);離開時送 ESC,但如果剛選了一個視窗就**不**送,
因為桌面在切換視窗時已經自己把檢視關了。

### 3. 觸控板疊在錶盤上 (`pc_touchpad.c`)

- 背景用錶盤同一張毛玻璃圖(`clock_main_blur_img_src()`)。手指**按下**錶盤就浮出(不等放開):
  真機的「碰一下」常超過 LVGL 長按門檻,舊版等 RELEASED 才叫,被長按(搖晃開滑鼠)路徑吃掉,
  觸控板永遠不出來(2026-12-05 真機回報)。lite 不 arm 長按搖晃(沒有滑鼠 app)。
  橫向拖曳鎖成 route 4,同一次按壓直接開始移動游標;垂直拉頁(route 3)鎖定時收回觸控板。
- 15 秒沒有觸控就淡出回錶盤。沒連電腦時 3 秒就收,並顯示「控制中心 > 配對電腦」。
- 狀態列的邊緣觸發區留在最上層,所以從上、下緣拉頁面不會被觸控板吃掉。

### 4. 雙 BLE 連線(推翻 ADR-0008 的「單一主連線」,僅限 lite)

- `ble_app_second_link_allow(true)` 後,連線改用 per-link mask(最多 2 條)。
  只要有空的 slot,手機連著時也會繼續用 2 s 慢速廣播,讓電腦連得進來。
  沒開這個開關時,完全走原本的單連線路徑。
- **電腦的判定方式** = 連線是 up、有訂閱 HID CCCD、而且不是 `phone_device_idx` 的那條。
  只看「另一條連線」不夠:手機在 login 前,它的連線會被誤認成電腦。
- `ble_hid` 的 CCCD 旗標原本是全域的。改成 per-connection 訂閱 mask,只有最後一條訂閱連線
  斷掉時才清旗標。手機斷線不會再把電腦的 HID 一起清掉。

### 5. 電腦視窗列表走手機中繼(HID 帶不了資料)

| Key | 方向 | Payload |
|---|---|---|
| 0x32 `KEY_PC_TASKS` | phone→watch | `{"device","name","os":"win\|mac","t":[[title,app],...]}`(最多 16 筆) |
| 0x33 `KEY_PC_TASK_PICK` | watch→phone | `{"device","i"}` |
| 0x34 `KEY_PC_TASKS_REQ` | watch→phone | `{}` |

列表的資料來源是桌面 agent,由手機轉送。這一段**還沒做**:要改 SkaiLink 的
`communicate_protocol.dart` 和桌面端。

### 6. 手勢只留轉手腕 + 返回

- `gesture_recognition_task` 的 thread 在 lite 下不啟動:不載 TFLite tap/release model,
  也不吃 model RAM。`gesture_sem` 維持 NULL,而所有 producer 本來就會檢查它。
- `bloc_motion_tracking` 的 stage-1 擷取(100 Hz 切窗)在 lite 下也跳過。
- `gesture_handler` 在 lite 下只放行 `GESTURE_EVENT_WRIST_PRONATION`(拉通知欄)和
  `GESTURE_EVENT_BACK`。LCPU 的 PPG tap 路徑仍會回報 press/tap/release,在這裡一律丟掉。

## 取捨 / 已知風險

- **三指平滑上滑沒做**:要宣告 Windows Precision Touchpad 的 HID descriptor 和 feature report,
  才能串流多指 contact。目前只送一次快捷鍵。這是 stage 2。
- `g_app_env.conn_idx` 記的是「最後連上的那條」。如果電腦剛好在手機連上、但手機還沒 login 的
  這段空檔連進來,`set_main_phonepeer_addr` 可能抓錯。實務上 login 在連線後 1 秒內完成。
- 手機連著時仍會慢速廣播(2 s),有一點待機功耗代價。
- instruction list 和 session pager 仍然會被建立,只是走不到,還佔著 heap。之後可以再清。
- main.bin 從 2.51 MB 降到 2.12 MB。
