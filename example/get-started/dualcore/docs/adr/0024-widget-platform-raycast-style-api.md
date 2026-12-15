# ADR-0024 — Widget 平台：熱門功能清單、Raycast 式樣板 API、開放給開發者與 AI agent

- **Status**: accepted (2026-12-15)，延伸 ADR-0023（widget 列 P1 已上線：lite 0.1.204、Android 1.2.7）。
  **P2a 已實作**：韌體新增 `timer`／`status`／`gauge`／`media` 樣板、`act` 動作與長按選單、v2 `op:put/del`；
  手機新增計時器、天氣、正在播放與「加入會議」。
  **P2b 已實作**：韌體 `list` 樣板（卡片 2 列）與詳細頁（最多 8 列，`{"detail":id}` ↔ `op:"detail"`，
  點一列回報 `{"act":"open","w":..,"i":..}`）；手機 GitHub／Linear／Jira／Todoist 清單與未讀訊息數。
  與 §1 的差異：四個服務先用使用者貼上的個人 API token（加密存在手機），不是 OAuth。
  `chart`、P2c、P3 尚未開始。
  與本文差異：`timer` 只做倒數（沒有碼表 `start`）；`stat` 沒有 `frac` 進度環；空白狀態 `empty` 未實作。
- **Agent**: Claude
- **Scope**: 手錶 lite OS（`face_widget`）＋ SkaiLink 手機／桌面 app ＋ Skaiwalk 雲端。手錶端定樣板與
  wire 格式；手機、桌面、雲端只定介面與職責，實作細節由 SkaiLink 那邊確認。
- **Trigger**: founder 2026-12-15：「我需要 Raycast Store 最熱門前十頁中的功能，仿照 Raycast 的接口
  去設計；也希望有開放 API 讓開發者可以自行設計或是委託 AI agent 設計客製化 widget。」
- **參考來源**（2026-12-15 讀取）：
  - Raycast Store Most Popular 第 1–10 頁（前 100 名）：<https://www.raycast.com/store/popular#list>
  - Raycast Widget API：<https://developers.raycast.com/api-reference/widget>、
    `widgets/lifecycle`、`information/manifest`、`widgets/create-your-first-widget`

## Context

1. **P1 已有的東西**（ADR-0023，`c6123f276`）：
   - 手錶只照樣板畫，有 `stat`、`event` 兩種，卡片 280×72，最多 6 張，左右滑翻頁。
   - 資料由手機用 skailink `0x37` 整份推給手錶，JSON 不超過 1024 B。手錶用 `0x38` 回報更新請求和點擊。
   - 手機端只有一個資料來源：系統行事曆的下一個行程。
2. **Raycast widget 的模型**（我們要仿的）：
   - widget 是一個函式，回傳 7 種樣板之一：`Charts`、`Gauges`、`List`、`Media`、`Stats`、`Status`、`Timer`。
     標題和圖示來自 manifest，不是 props；排版交給宿主。
   - manifest（`package.json` 的 `widgets[]`）宣告 `name`、`title`、`description`、`icon`、
     `interval`（背景更新間隔，最短 10 秒）和 `preferences`。
   - 每次執行都從頭跑，資料暫存在 Cache／LocalStorage。最後一張完整的卡會存到磁碟，重開後先顯示；
     超過 30 秒沒完成就算失敗。
   - 每個樣板最多 12 項。每一項有 `id`，可以帶 actions，點擊執行第一個 action。
     widget 自己不能彈 UI；OAuth 只能從 action 開始。
   - `Timer` 和 `Media` 由宿主自己推進時鐘，不用重新 render。這點和我們的 `event` 倒數一樣。
3. **手錶的硬限制**（不能照抄 Raycast）：
   - **空間**：一張卡只有 280×72，Raycast 的 12 欄尺寸、12 項清單都放不下。
   - **BLE**：一次推送 1 KB；radio 要和電腦觸控板共用。
   - **耗電**：熄屏時完全不做事，也不輪詢；任何更新都只能由手機推過來，或在亮屏時請求。
   - **沒有網路，也沒有任意程式**：手錶不跑第三方程式，只畫樣板。QuickJS 留給未來的第三方 app，
     不用在 widget。
4. **SkaiLink 沒有能跑第三方程式的沙盒**。`hermes-ui` 是網頁 UI，不是 JS 引擎。桌面 app 是原生
   Windows／macOS 程式。所以「讓開發者寫程式碼」不能假設手機上有 Node 或 React 執行環境。

## 決策

### 1. 從 Raycast 前 100 名挑出適合手錶的功能

前 100 名裡，大部分是「要打字、要看大螢幕、要操作電腦畫面」的工具，例如 Color Picker、Translate、
OCR、Lorem、Base64、瀏覽器分頁搜尋。這些不適合做成手錶 widget。適合的是「一眼看懂的狀態，加上至多
一個動作」。依資料從哪裡來分成三類：

| 優先 | widget | 對應的 Raycast 熱門擴充（名次） | 資料來源 | 樣板 | 點擊／動作 |
|---|---|---|---|---|---|
| **P2a** | 下一個行程＋加入會議 | Google Calendar (41)、Zoom (26)、Google Meet (92)、Quick Event (74) | 手機系統行事曆（已有） | `event` | 點擊：在手機開會議連結 |
| **P2a** | 計時器／番茄鐘 | Timers (21)、Pomodoro (27) | **手錶本身**（不需手機） | `timer` | 點擊：暫停／繼續；長按：重設 |
| **P2a** | 天氣 | Weather (78) | 手機定位＋天氣 API | `stat` | 點擊：在手機開預報 |
| **P2a** | 正在播放 | Spotify Player (5)、Music (32)、Spotify Controls (80) | 手機媒體 session，或電腦的正在播放（已有，`pc_link`） | `media` | 播放／暫停、下一首 |
| **P2b** | GitHub：待我 review 的 PR、CI 狀態 | GitHub (14) | 手機 OAuth（ADR-0023 §5） | `stat` / `list` | 點擊：在手機開 PR |
| **P2b** | Linear／Jira：指派給我的 issue | Linear (7)、Jira (44) | 手機 OAuth | `list` | 點擊：在手機開 issue |
| **P2b** | 待辦：下一件事 | Todoist (33)、Apple Reminders (22)、Things (87) | 手機 OAuth（Todoist）／iOS EventKit | `list` | 長按：完成這件 |
| **P2b** | 未讀數 | Slack (8)、Gmail (84)、WhatsApp (56) | 手機（通知計數或 OAuth） | `stat` | 點擊：在手機開 app |
| **P2c** | 電腦狀態：CPU／記憶體／磁碟 | System Monitor (23)、Kill Process (1) | **桌面 app**（`pc_link`） | `gauge` | 點擊：在電腦開工作管理員 |
| **P2c** | 電腦保持喚醒 | Coffee (17)、Amphetamine (97) | 桌面 app | `status` | 點擊：開／關 |
| **P2c** | 切換音訊裝置 | Set Audio Device (39) | 桌面 app | `status` | 長按選單：選裝置 |
| **P2c** | 網路：速度、IP | Speedtest (15)、MyIP (63) | 桌面 app 或手機 | `stat` | 點擊：重測 |
| **P2c** | Docker 容器 | Docker (57) | 桌面 app | `stat` / `list` | 點擊：在電腦開 Docker |
| 不做 | 密碼、2FA 驗證碼 | 1Password (11)、Bitwarden (47)、2FA Code Finder (88) | — | — | 驗證碼顯示在錶面上任何人都看得到；之後若要做，要加手錶解鎖與 opt-in |
| 不做 | AI 對話 | ChatGPT (12)、Claude (89)、Gemini (35) | — | — | 已有手錶 AI app（`watch-ai-provider-apps`），不重複做成 widget |

前 100 名沒有視窗管理類，這類也不需要考慮。

### 2. 樣板擴充成 7 種，名稱和欄位對齊 Raycast

手錶只認樣板，**不認資料來源**。新增資料來源只要改手機或桌面，不用動韌體。`t` 欄位和 Raycast 的
對應如下。每種樣板都要能在一張 280×72 的卡裡畫完，所以「每項上限」遠比 Raycast 小：

| `t` | 對應 Raycast | 卡片上畫什麼 | 每張卡上限 | 手錶自己推進？ |
|---|---|---|---|---|
| `stat`（已有） | `Widget.Stats` | 大字數值＋說明；可選 `frac`（0–1）畫進度環 | 1 個數值 | 否 |
| `event`（已有） | — | 標題＋「N 分後／進行中」 | 1 個行程 | 是（倒數） |
| `timer` | `Widget.Timer` | 標題＋`m:ss`（超過一小時改 `h:mm:ss`）＋進度條；`end`=倒數、`start`=碼表、`paused` | 1 | 是 |
| `gauge` | `Widget.Gauges` | 最多 3 個小環並排，各有短標籤與 `frac` | 3 | 否 |
| `list` | `Widget.List`（`rows`） | 最多 2 行：圖示＋標題＋右側一個短 accessory | 2（完整清單見詳細頁） | 否 |
| `status` | `Widget.Status` | 一行狀態＋一行說明，左側圖示著色表示狀態 | 1 | 否 |
| `chart` | `Widget.Charts` | 迷你折線（sparkline）＋目前值 | 1 條線，最多 24 點 | 否 |
| `media` | `Widget.Media` | 曲名／歌手＋進度條＋播放鍵 | 1 | 是（`pos`＋`obs`＋`play`） |

**共用欄位**：

- `id`：沿用 ADR-0023 的規則。
- `icon`：只能用手錶內建圖示，傳名稱而不是圖片，例如 `calendar`、`github`、`timer`、`cpu`。
  手錶不認得的名稱就顯示字首。
- `c`：色票 0..7，對應 Raycast `Color.*` 裡的 8 種。
- `stale`：資料多少秒後算過期。過期的卡變半透明，對應 Raycast 的 `isStale`。
- `act`：動作清單（見 §4）。

**空白狀態**：對應 Raycast 的 `Widget.EmptyState`。每張卡可帶 `empty:{title,sub}`，例如「沒有待審的 PR」
或「請在手機完成登入」；沒有內容時就畫這兩行，而不是讓卡片消失。

**詳細頁**（ADR-0023 P3 提前做）：在卡片上點擊或上滑，開一個全螢幕頁面，顯示這張卡的完整資料：
`list` 最多 8 行、`gauge` 最多 6 個、`chart` 畫大圖。詳細頁的資料由手機在使用者打開時才送，平常
不佔推送的 1 KB。

### 3. wire 格式 v2：向下相容，可以只更新單張卡

- 仍然走 `0x37`、`0x38`，JSON 加上 `"v":2`。手錶遇到 `v:1` 照舊處理。
  遇到不認得的 `t` 就略過那一張（P1 已經是這樣）。
- **只更新單張卡**：`{"v":2,"op":"put","w":[{…一張卡…}]}` 只換掉同 `id` 的那張；
  `{"v":2,"op":"del","id":"gh"}` 刪除一張；沒寫 `op` 就和 v1 一樣，整份覆蓋。
  這樣 GitHub 每次更新只要送一張卡（約 150 B），不用重送全部 6 張。
- **卡片順序與數量**：仍由手機決定。`op:"put"` 遇到新的 `id` 會加在最後；要調整順序，就送整份。
- **詳細頁**：手錶用 `0x38` 送 `{"detail":"gh"}`，手機回 `0x37` `{"v":2,"op":"detail","id":"gh","items":[…]}`，
  上限仍是 1 KB。手錶只放在記憶體，不寫檔。
- **上限不變**：單次推送 1 KB、最多 6 張卡。之後如果要放寬，要先在實機量 BLE 重組緩衝區和
  pointer busy 的影響，不在本 ADR 範圍。

### 4. 動作：點擊＝第一個動作，長按＝動作選單

和 Raycast 一樣，第一個動作是主要動作。手錶上的操作是：點擊執行第一個；長按打開選單，最多 4 個，
用 `act[].label` 顯示。

```json
"act":[{"id":"open","label":"在手機打開"},{"id":"done","label":"完成"}]
```

- 手錶不執行動作，只回報 `0x38` `{"act":"done","w":"todo"}`。
- 由該卡的提供者執行：手機開網址或 app、呼叫 API（例如 Todoist 完成任務）、轉給桌面 app
  （經 `pc_link`）、或轉給開發者的 webhook（§5）。
- 手機要在 30 秒內回送更新後的卡片，這是 Raycast action 的逾時時間。超過時間沒回，手錶顯示「沒有回應」。
- `timer` 的暫停、繼續、重設由手錶自己處理，不經過手機，所以手機斷線時也能用。

Raycast 的 `Action.Push`、`Action.SubmitForm` 這類需要輸入或換頁的動作，widget 一律不支援。這和
Raycast widget 的限制一樣。

### 5. 開放給開發者：三層，都產生同一份 v2 卡片 JSON

**原則**：手錶和手機都不跑第三方程式碼。第三方只做兩件事：「產生卡片 JSON」，以及「接收動作
webhook」。這樣不需要在手機上做沙盒，也沒有程式注入的風險。

**第 1 層：Recipe（宣告式，不寫程式，AI 最容易產生）**

一份 JSON manifest，由手機執行：照 `interval` 抓 HTTP，用 JSONPath 取欄位，填進樣板。
格式刻意和 Raycast manifest 對齊：

```json
{
  "name": "btc-price",
  "title": "BTC Price",
  "description": "Bitcoin spot price in USD",
  "icon": "chart",
  "interval": "15m",
  "preferences": [{"name": "currency", "type": "dropdown", "data": ["USD", "TWD"], "default": "USD"}],
  "permissions": {"hosts": ["api.coinbase.com"]},
  "source": {"url": "https://api.coinbase.com/v2/prices/BTC-{{currency}}/spot"},
  "template": {"t": "stat", "title": "BTC", "value": "$.data.amount", "sub": "{{currency}}"},
  "actions": [{"id": "open", "label": "在手機打開", "type": "url", "url": "https://www.coinbase.com/price/bitcoin"}]
}
```

- `interval`：最短 **5 分鐘**。Raycast 最短是 10 秒，但手機背景抓取和手錶耗電都承受不了。
  亮屏時由手錶請求更新（ADR-0023 的 req），不另外加快。
- `permissions.hosts`：只能連到宣告的網域，安裝時要讓使用者看見。
- secret：Raycast 的 `password` 偏好設定，存在手機的 Keystore／Keychain，以 `{{secret:name}}` 引用。
  secret 不會出現在 manifest，也不會送到手錶。
- 需要 OAuth 的來源，改用 SkaiLink 已經接好的連線（GitHub、Google 等），以 `"auth":"github"` 引用。
  第三方 recipe 不自己做 OAuth。

**第 2 層：Push API（開發者自己的伺服器，任何語言）**

- 使用者在手機上「新增自訂 widget」後，拿到一組只屬於這個 widget 的 token。
- 開發者用 `POST https://api.skaiwalk.com/v1/widgets/{widget_id}/card` 送一張 v2 卡片。
  雲端轉給手機，手機再轉給手錶。
- 這一層適合 CI 狀態、家裡的感測器、自己的服務。可以從 GitHub Actions cron、Cloudflare Worker、
  Home Assistant 等任何地方送。
- 動作會以 webhook 送回開發者登記的 URL，並附上 HMAC 簽章：`POST {callback} {"act":"done","w":"…"}`。
- token 只能寫這一個 widget，隨時可以撤銷；雲端有頻率限制，同一個 widget 每分鐘最多 1 次，
  超過就合併，只送最新一張。

**第 3 層：TypeScript SDK（仿 Raycast 寫法，編譯成上面兩種）**

```tsx
import { Widget, Color } from "@skaiwalk/widget";

export default async function PrReview({ fetch, prefs }) {
  const prs = await fetch(`https://api.github.com/search/issues?q=review-requested:@me+is:open`);
  return (
    <Widget.Stats isLoading={false}>
      <Widget.Stats.Item id="prs" title="待審 PR" value={String(prs.total_count)} color={Color.Orange} />
      <Widget.EmptyState title="沒有待審的 PR" />
    </Widget.Stats>
  );
}
```

- 元件名稱、props、`isLoading`、`EmptyState`、item `id`、actions 都沿用 Raycast 的寫法，熟悉 Raycast 的開發者可以直接上手。
- `skaiwalk widget build` 會檢查各樣板的上限：超過的項目會被丟掉並警告，這點和 Raycast 一樣；
  並把元件轉成 v2 JSON。
- `skaiwalk widget deploy` 把它部署成第 2 層的推送程式（Cloudflare Worker／GitHub Action 範本），
  或在能轉成第 1 層的情況下輸出 recipe。
- **不在手機上執行 TSX**。之後如果需要讓 widget 程式在手機上跑，另立 ADR 評估要嵌入哪個 JS 沙盒。

### 6. 委託 AI agent 設計 widget

我們不讓 agent 寫手錶或手機的程式碼，而是讓它產出上面三層的其中一種，再經過檢查、預覽、安裝：

1. **規格**：公開 `widget.schema.json`（v2 卡片＋recipe manifest 的 JSON Schema），以及本 ADR 的
   上限表和樣板截圖。agent 依這些產生內容，不用猜。
2. **MCP server `skaiwalk-widgets`**，提供以下工具：
   - `list_templates`：樣板、欄位與上限。
   - `validate`：用 schema 檢查，並驗證上限與 `hosts`。
   - `preview`：用 PC 模擬器裡同一份 `face_widget.c` 把卡片畫成 PNG，看到的就是錶上的樣子。
   - `install`：送到使用者手機的「待確認」清單，由使用者在手機上按安裝。
   - `push_test`：送一張測試卡到手錶。
3. **App 內入口**：在 SkaiLink「錶盤小工具」頁加「請 AI 幫我做」。使用者描述需求，例如「台積電股價」
   或「我的 Vercel 部署狀態」。Skai agent（ADR-0100，見 SkaiLink repo）產生 recipe，手機顯示預覽和
   權限，使用者確認後安裝。
4. **安全邊界**：
   - agent 產出的內容一律經過 `validate` 檢查。
   - 使用者沒在手機上確認之前不會生效；安裝時要讓使用者看到 `permissions.hosts` 和要用的 secret 名稱。
   - agent 永遠拿不到 secret 的值。

### 7. 第一方 widget 也用同一套

§1 的 P2 清單全部以 recipe 或手機／桌面內建的 provider 實作，都產生同一份 v2 JSON。這樣開放的 API
就是我們自己天天在用的 API，不會變成一套沒人維護的第二路徑。

## 考慮過但不採用

- **手錶上跑 QuickJS widget**：每次更新都要喚醒 HCPU 跑 JS，還要處理網路（手錶沒有網路）。耗電和
  記憶體都不划算，QuickJS 留給未來的 app。
- **照抄 Raycast 的尺寸（3–12 欄）**：錶面只有一張卡的位置。改用「卡片＋詳細頁」兩層，取代多種尺寸。
- **手機嵌入 JS 沙盒跑第三方 TSX**：要處理沙盒、更新、背景執行限制（iOS 尤其嚴格），成本最高。
  先用 recipe 加 push 涵蓋大部分需求，真的不夠再評估。
- **第三方直接發 BLE 給手錶**：會繞過手機的權限與頻率控管，也會和觸控板搶 radio。

## 分階段

1. **P2a（韌體＋手機）**：
   - 韌體：新增 `timer`、`status`、`media`、`gauge` 樣板；長按動作選單；v2 單張更新。
   - 手機：計時器、天氣、正在播放三個 provider；加入會議的動作。
   - 驗收：PC 模擬器每種樣板都有截圖；實機上番茄鐘在手機斷線時照常倒數；長按選單能執行動作，
     並在 30 秒內看到更新。
2. **P2b（手機）**：
   - GitHub、Linear、Jira、Todoist 的 OAuth provider。
   - `list` 樣板和詳細頁。
3. **P2c（桌面 app）**：在 `pc_link` 加 widget 通道，做電腦狀態、保持喚醒、音訊裝置三個 provider。
4. **P3（開放）**：
   - recipe 執行器、Push API 與 webhook、`@skaiwalk/widget` SDK 與 CLI。
   - `widget.schema.json`、MCP server、App 內「請 AI 幫我做」。
5. 每一階段都要：PC 模擬器截圖、實機外觀與手勢、熄屏時電流和 0.1.204 一樣、BLE 推送不影響觸控板延遲。

## 驗證計畫

- **韌體**：每種樣板在 PC 模擬器都要有截圖，包括字串超長截斷、空白狀態、過期淡化。
- **協定**：v1 和 v2 混用時要能正常顯示；`op:"put"` 遇到沒看過的 `id` 要加在最後；
  不認得的 `t` 要略過；超過 1 KB 的推送整筆丟掉。
- **耗電**：熄屏時開著 6 張卡（含 `timer`），電流要和不開 widget 時相同。
- **安全**：recipe 連到沒宣告的網域要被擋；secret 不能出現在 log、BLE 封包或手錶檔案裡；
  token 撤銷後 Push API 要回 401。

## 待 founder 決定

1. P2a 的四個 provider（行程加入會議、計時器、天氣、正在播放）順序要不要調整？
2. 密碼和 2FA 驗證碼要不要做成需要解鎖的 widget，還是完全不做？
3. Push API 和 webhook 要放在現有的 Skaiwalk 雲端（SkaiLink `infra/`），還是另開服務？
4. 開放 API 要不要收費或限制數量（例如免費 3 個自訂 widget）？
5. 第三方 widget 要不要上架商店，還是先只開放「開發者模式」自己裝？
