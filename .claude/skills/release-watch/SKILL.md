---
name: release-watch
description: >
  Trigger the watch firmware release via GitHub Actions on the bench PC
  (self-hosted runner): RELEASE mode + version → Keil build → package →
  flash the watch → 板級篩檢（UART）→ BLE 配號與連線測試 → 上傳阿里雲 OSS.
  Use when the user
  says "發布手錶韌體", "release 1.2.3", "跑發布流程", "出一版", "release
  watch firmware", or wants the release_gui.py flow run from CI instead of
  clicking through the Tk window. Also the lite OS release (branch
  feat/watch-lite-pc-touchpad, version 0.1.x) — "發 lite", "lite 上 OSS" —
  which does NOT use the workflow: see "Lite OS release" below.
---

# Watch release via GitHub Actions

Headless equivalent of `release_gui.py`. Same code path — the workflow only
calls [`release_ci.py`](../../../example/get-started/dualcore/project/hcpu/release_ci.py),
which imports `release_gui` and sequences its functions.

## Trigger

Every input has a default, so a plain release needs no arguments at all — the
version comes from OSS:

```bash
gh workflow run watch-release.yml --repo shixin627/SiFli-SDK
```

Inputs: `ref`（留空 = 本次 workflow 的 commit；正式發布建議指定完整 SHA）、
`version` (**留空 = 讀 OSS `skaiwatch/<board>/info.json` 的版號 +1**),
`board` (`sf32lb56-watch` 量產 / `sf32lb56w-watch` 開發機), `notes`,
`with_watchface`, `flash` (預設 true；`-f flash=false` = 只編譯打包),
`flash_port` (default COM4), `hcpu_port` (default COM3), `skip_hwtest`,
`upload`.

**重跑一次失敗的發布時，不要把上一次的 `-f version=` 一起複製過來。** 那是
已經發布出去的版號，再發一次就覆蓋掉線上那版。1.1.129 就這樣被重發過一次：
本機 `info.json` 和 header 剛好也停在 1.1.129，看起來就像「現在的版號」。留空
讓它自己 +1，或明確指定下一號。`release_ci.py` 現在會在編譯前擋下不高於 OSS
已發布版號的 `--version`（僅在 `--upload` 時檢查），但別靠它來想版號。

An unpublished infrastructure retry may reuse its intended version only if
the failed job stopped before any upload and an authenticated OSS metadata
read still shows the previous version. The 2026-11-07 path-length failure
met both conditions: OSS still held 1.1.180, so retrying 1.1.181 was safe.
Never reuse a version that has already been published.

**A failed flash wedges the watch, and a wedged watch lies about which port is
which.** After `DownLoadUart fail`, the next attempt fails too — sometimes on
the *other* port, and `EnterDebugMode success` can even appear on the HCPU port.
So never diagnose port order from a failed run: power-cycle the watch first,
then test once. The bench wiring is 燒錄 COM4 / 指令 COM3 (confirmed by
flashing from `release_gui.bat`).

Never express "build only" by blanking `flash_port` — `gh` drops empty `-f`
values and the workflow default (COM4) takes over, i.e. it flashes anyway.
Use `-f flash=false`.

Flashing and OSS upload change hardware / publish externally — **confirm both
with the user before triggering**.

Then follow the run:

```bash
gh run watch --repo shixin627/SiFli-SDK $(gh run list --repo shixin627/SiFli-SDK --workflow=watch-release.yml -L1 --json databaseId -q '.[0].databaseId')
```

Failures: read the step log with `gh run view --log-failed`. Build errors are
also in `_watch_build.log`, flashing errors in
`build_<board>_hcpu\ImgBurn.log` — both are attached to the run as artifacts.

## What it does not do

- **No bench-tree reset or dirty-source release.** `actions/checkout` checks
  out `ref` (or the workflow commit) under `GITHUB_WORKSPACE/watch-release-src`.
  Only `middleware/bluetooth` is initialized at its committed gitlink; the
  unused, unavailable `tools/SiliconSchema` submodule is not fetched. The job
  records the resolved source SHA and rejects a dirty checkout before build.
  Existing developer working trees and their uncommitted work are untouched.
- **No credential copy.** SiFli env and Keil remain installed on the runner.
  Supply OSS settings through its existing environment; `OSS_CREDENTIALS_FILE`
  can point to an existing credential file outside the checkout. Never put
  credentials in source, logs or release artifacts.
- **No `set_build_mode.py dev` afterwards.** RELEASE-mode edits stay inside
  the disposable Actions checkout; the developer tree's build mode is untouched.
- **No metadata before its archive.** Upload `watchOS.zip` first, then publish
  `info.json`. An archive-upload failure leaves the previous release discoverable.
- **No RSSI gate.** The BLE step assigns a new MAC and verifies advertising +
  GATT, but signal strength is not a pass/fail criterion — the threshold is
  pinned to -100 dBm. The calibrated 治具 threshold stays in `release_gui.py`.
- **The BLE step writes a new MAC on every flashed run.** That is intended for
  bench/產線 use; it is not something to run against a watch already in a
  user's hands.

## The bench runner

`C:\actions-runner-sifli` — runner `skaiwalk-watch-bench`, labels
`self-hosted, Windows, X64, watch-bench`. (`C:\actions-runner` is a separate
runner bound to `shixin627/SkaiLink`; one runner serves one repo.)

A runner registered only to `SkaiLink` cannot receive this repository's jobs,
even with matching labels. An independently registered ephemeral runner with
the `watch-bench` label can run one release on a toolchain-equipped Windows
machine without changing an existing runner service. Set its external OSS
environment before starting it.

Use a short Windows runner root, such as `C:\sifli-ci`. Deep user/profile/scratch
roots can exceed Windows path limits in the bootloader build directories even
when the source checkout succeeds.

Installed as a Windows service, start type Automatic, running as
`DESKTOP-QNDMPS1\skaiwalk` — **not** the default NETWORK SERVICE account, which
cannot reach the Keil licence or `C:\dev\env_latest`. Nothing to start by hand,
and it survives a reboot.

```bash
powershell -Command "Get-Service actions.runner.shixin627-SiFli-SDK.skaiwalk-watch-bench"
```

BLE works from this service despite it running in session 0 — verified end to
end (advertising + GATT read), so there is no reason to move it back to a
desktop session. If the runner shows `offline`, the service is stopped; a
dispatched workflow will just queue forever.

`workflow_dispatch` only appears once `watch-release.yml` is on the default
branch, so commit and push it before the first trigger.

## Lite OS release (`feat/watch-lite-pc-touchpad`, version 0.1.x)

Lite is a separate, never-merged branch, released **locally from this checkout**,
not through `watch-release.yml`: no bench flash, no BLE MAC provisioning, and
**never** the board-level `info.json`. Production watches read
`skaiwatch/29/info.json` (the 1.1.x line); lite only lands in its own version
folder `skaiwatch/29/0.1.<rev>/`, so it never replaces the production update.

The checkout already sits in RELEASE mode (`set_build_mode.py status` → RELEASE,
board 29). Do **not** run `set_build_mode.py release --version 0.1.x`: the header
has two conditional `VERSION_MAJOR` lines (0 for lite, 1 otherwise) and the tool
rewrites MAJOR. Lite gets major 0 from `APP_WATCH_LITE_OS`; only bump the revision.

All paths are under `example/get-started/dualcore`.

0. Check `src/hcpu/gui_apps/pc_link/pc_link.h` has `#define TP_LATENCY_BENCH 0`
   (1 is the latency-test build with an extra diag GATT service).
1. Read the published version first so you never reuse one:
   `python -c "import oss_upload as o; c=o.load_credentials(); print(o.get_object(c,'skaiwatch/29/0.1.<rev>/info.json'))"`
   must print `None` for the new rev. Bump only the revision, with `sed`
   (PowerShell `Set-Content` adds a BOM):
   `sed -i 's/^#define VERSION_REVISION <old>/#define VERSION_REVISION <new>/' src/modules/model/watch_global_data.h`
2. Build, package, info.json, zip — the same steps CI runs, from `project/hcpu`:
   ```
   PYTHONUTF8=1 python -c "import release_ci as rc; print(rc.step_build('sf32lb56-watch', 'DEV lite OS (feat/watch-lite-pc-touchpad)：<這版的變更>；非正式版', False))"
   ```
   Must print `0`. Then `cmp watchOS/sys/hcpu.bin build_sf32lb56-watch_hcpu/main.bin`
   and `grep version info.json` → `0.1.<new>`.
3. Upload to the version folder only, verify, and confirm production is untouched
   (from `project/hcpu`):
   ```python
   import hashlib, json, oss_upload as o
   c = o.load_credentials()
   prod = json.loads(o.get_object(c, "skaiwatch/29/info.json"))["version"]
   for n in ("watchOS.zip", "info.json"):
       k = "skaiwatch/29/0.1.<new>/" + n
       o.put_object(c, k, n)
       assert hashlib.md5(open(n, "rb").read()).digest() == hashlib.md5(o.get_object(c, k)).digest()
   assert json.loads(o.get_object(c, "skaiwatch/29/info.json"))["version"] == prod
   ```
   Never call `release_ci.step_upload()` or `oss_upload.info_json_key()` for lite:
   both write the board-level `info.json`.
4. Commit only the header: `chore(watch): 版號升至 x.1.<new>（lite 0.1.<new> 上 OSS）`
   (not `pc_console.log`, `tools/Impeller/*`, `tools/SifliTrace/SifliTrace.ini`),
   and push `feat/watch-lite-pc-touchpad` once the user has asked for the release.
   Never merge or PR it into `main`.

Uploading publishes externally: the user's own request to release lite is the
go-ahead; otherwise ask first. 0.1.189 and 0.1.190 (2026-12-08) were released
this way.
