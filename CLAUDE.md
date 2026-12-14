# SiFli-SDK — Skaiwalk monorepo submodule

`C:\skaiwalk` monorepo 的 submodule（SiFli 廠商 SDK 的 fork）。sub-repo session 不繼承 root 的 slash commands / skills，需手動載入。

## 本 repo 專屬 skill（手動讀）
- `.claude/skills/dualcore-ipc/SKILL.md` — HCPU/LCPU data_service IPC pattern（跨核傳資料前必讀）
- `.claude/skills/pc-sim-dev/SKILL.md` — Win32 LVGL PC 模擬器開發 / 除錯流程

## 紀律
改完 code 由 agent 自己編譯、刷機到實機驗證，再總結並列出動了哪些檔（刷機走 COM7）。完整規範見 monorepo root `C:\skaiwalk\CLAUDE.md`。
