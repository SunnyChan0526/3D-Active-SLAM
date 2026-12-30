# 文件索引

最上層放會持續更新的文件；測試報告放在 `reports/`，依測試方式分資料夾，檔名結尾是測試日期。

## 持續更新的文件

| 文件 | 內容 | 什麼時候看 |
| --- | --- | --- |
| [SYSTEM_OVERVIEW.md](SYSTEM_OVERVIEW.md) | 系統是什麼、怎麼跑、已知限制 | 換電腦或開新對話時先讀 |
| [FLIGHT_STAGE_PLAN.md](FLIGHT_STAGE_PLAN.md) | 飛行測試的四個階段、每個階段的過關條件、**目前的下一步**、每次飛行的紀錄表 | 現在（12 月起）的主要待辦 |
| [HANDHELD_PORTING_ROADMAP.md](HANDHELD_PORTING_ROADMAP.md) | 手持測試與移植到 Jetson 期間（11 月）的路線圖：baseline、效能、移植、模擬驗證 | 查手持階段和論文主軸的待辦 |
| [RELATED_PAPERS.md](RELATED_PAPERS.md) | 相關論文與閱讀順序 | 寫論文、找參考做法 |

## 測試報告

### 飛行（`reports/flight/`）

依時間排列，每份報告開頭都有上一輪、下一輪的連結。

| 日期 | 報告 | 重點 |
| --- | --- | --- |
| 2026-12-09 | [FCU_ODOM_FLIGHT_TEST_REPORT_20261209.md](reports/flight/FCU_ODOM_FLIGHT_TEST_REPORT_20261209.md) | 第一次無 VINS 手動飛行 |
| 2026-12-10 | [FCU_ODOM_FLIGHT_TEST_REPORT_20261210.md](reports/flight/FCU_ODOM_FLIGHT_TEST_REPORT_20261210.md) | 第一次產生 SLC 目標 |
| 2026-12-16 | [FCU_ODOM_FLIGHT_TEST_REPORT_20261216.md](reports/flight/FCU_ODOM_FLIGHT_TEST_REPORT_20261216.md) | 照「每次飛行前」檢查起飛 |
| 2026-12-23 | [FCU_ODOM_FLIGHT_TEST_REPORT_20261223.md](reports/flight/FCU_ODOM_FLIGHT_TEST_REPORT_20261223.md) | 三趟飛行；卡頓修正、landmark 重複 |
| 2026-12-23 之後 | [CHANGES_AFTER_FLIGHT_20261223.md](reports/flight/CHANGES_AFTER_FLIGHT_20261223.md) | 12-23 之後的修改、重播結果、GPS 漂移造成重複 landmark |
| 2026-12-29 | [GPS_DRIFT_ANALYSIS_20261229.md](reports/flight/GPS_DRIFT_ANALYSIS_20261229.md) | 所有 GPS 飛行 bag 的位置漂移比對：每次都漂，1 分鐘 1–4 m |

12-22 的飛行沒有獨立報告，摘要在 [FLIGHT_STAGE_PLAN.md](FLIGHT_STAGE_PLAN.md) 最後的紀錄表。

### 手持（`reports/handheld/`）

| 日期 | 報告 | 重點 |
| --- | --- | --- |
| 2026-11-19 | [HANDHELD_SLC_TEST_REPORT_20261119.md](reports/handheld/HANDHELD_SLC_TEST_REPORT_20261119.md) | 手持迴環已能觸發，但修正方向錯；地標變準與安全檢查 |

## 其他說明文件

操作說明放在對應的程式旁邊，不在這個資料夾：`setup/*.md`（例如 `GROUND_TRUTH_PROTOCOL.md`、`JETSON_HOST_SETUP.md`）、`docker/README.md`、根目錄的 `UPSTREAM.md`。

## 新增文件時

- 飛行報告：`reports/flight/FCU_ODOM_FLIGHT_TEST_REPORT_<YYYYMMDD>.md`，飛完後的修改紀錄：`reports/flight/CHANGES_AFTER_FLIGHT_<YYYYMMDD>.md`，並在 [FLIGHT_STAGE_PLAN.md](FLIGHT_STAGE_PLAN.md) 的紀錄表加一列。
- 跨多次飛行的分析：`reports/flight/<主題>_ANALYSIS_<YYYYMMDD>.md`。
- 手持報告：`reports/handheld/HANDHELD_<主題>_TEST_REPORT_<YYYYMMDD>.md`。
- 新增後在上面的表格加一列。
