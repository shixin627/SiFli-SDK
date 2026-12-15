# 實機模擬觸控測試

在**真手錶**上由韌體自己產生手指動作,走和真人一樣的路徑(LVGL indev → 頁面 →
BLE HID),電腦經藍牙下指令並讀回狀態。不用人滑、可重複幾十次、有數字可比對。

適合:觸控流程(單擊 / 滑動開頁)、繪圖路徑的記憶體洩漏、反覆操作才出現的當機。
PC 模擬器([`pc-sim.md`](pc-sim.md))沒有真的 GPU、PSRAM 與觸控晶片,抓不到這類問題。

## 怎麼跑

1. `src/hcpu/gui_apps/pc_link/pc_link.h`:`#define TP_LATENCY_BENCH 1`。
2. 編譯、刷機,等手錶開機並連上這台電腦(Windows 已配對 Skaiwalk Air)。
3. 在 `project/hcpu` 執行:

```powershell
powershell -ExecutionPolicy Bypass -File _ui_stress.ps1
```

`-StatusOnly` 只讀一次狀態,`-Rounds 3` 連跑三輪。一輪約 2 分鐘:拉下 / 收起通知欄
60 次,再單擊錶盤一次。測觸控板延遲用 `_tp_diag.ps1`。

測錶盤 widget 的勾選清單用 `_widget_check.ps1`(`-Rounds 3`):手錶自己把 widget 列滑到
第一張勾選清單卡、點開詳細頁、把第一列勾起再取消、關閉頁面,每輪約 10 秒。錶盤上要先有
一張勾選清單卡(在手機 app 用 AI 做一個)。通過條件:`opened=1`、第一列 `0->1->0`
(或 `1->0->1`)、`toggles sent=2`、`closed=1`。手機端可用
`adb logcat | grep "widget act 'toggle'"` 確認收到兩次。
參考值(2026-12-15,0.1.207 + bench):3 / 3 通過,手機每輪收到 2 次 toggle 並重推卡片。

4. **測完改回 `TP_LATENCY_BENCH 0`,重編並刷回正式版。** `release_lite.py` 會擋下
   開著測試模式的發版。

## 看結果

| 欄位 | 意思 | 通過條件 |
|---|---|---|
| `opened` / `closed` | 通知欄拉開 / 收回錶盤的次數 | 都等於 `cycle`(60) |
| `tap` | 最後單擊:1 = 觸控板開了,0 = 沒開,-1 = 還沒跑 | 1(電腦要連著) |
| `psram free` | 圖片記憶體剩餘 | 上下浮動可以,**持續往下掉 = 洩漏** |
| `heap used` | 系統 heap 用量 | 同上,不可持續上升 |
| `deferred max` | 等待歸還的圖片緩衝最大數量 | 不可一路增加 |

藍牙呼叫中途逾時或斷線,多半是手錶當機重開,去看 `/logs` 的當機紀錄。
參考值(2026-12-12,0.1.202):`psram free` 約 1,850,000,測完回到 1,840,000 以上。

## 寫測試的規則

- **先讓測試失敗一次。** 用還沒修的程式跑,確認它抓得到問題,再換修正後的程式跑。
- **模擬輸入要和驅動一致。** FT3168 在手指放開時一律回報 (0, 0),模擬手指也必須如此。
  2026-12-12 模擬手指放開時帶了正確座標,單擊測試通過,真手指卻完全沒反應。
- 因此頁面程式**不可在 `LV_EVENT_RELEASED` 讀座標**,要用最後一次 `PRESSING` 的位置。
- 收起頁面要從螢幕底邊往上滑;從中間滑,有通知時會變成翻卡片。
- 模擬測試不能取代真人試用:它只有一根手指、路徑筆直、力道固定。

## 加新的測試

韌體端在 `src/hcpu/gui_apps/pc_link/tp_bench.c`:在 `tp_bench_cmd()` 加一個指令字元,
照 `ui_stress_read()` 的寫法做狀態機,並在 `tp_bench_status()` 的 JSON 加欄位。JSON 上限
512 bytes,由 `src/hcpu/ble_pc_link_svc.c` 的診斷服務送出。電腦端照 `_ui_stress.ps1`
送指令、輪詢狀態。全部包在 `TP_LATENCY_BENCH` 內,正式版不會編入。
