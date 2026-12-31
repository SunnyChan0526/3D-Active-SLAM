# ActiveSLAM (D435i handheld / UAV active semantic SLAM)

Monorepo containing the three catkin workspaces' sources plus setup/run scripts.

| Path | Catkin workspace (symlinked as `src/<name>`) |
|---|---|
| `src/kr_3d_active_ms_slam` | `~/active_ms_slam_ws` |
| `src/VINS-Fusion` | `~/vins_ws` |
| `src/realsense-ros` | `~/realsense_ws` |
| `setup/` | install / build / start / diagnose scripts and notes |

Upstream origins and base commits: see [UPSTREAM.md](UPSTREAM.md).
System overview and how to run: [docs/SYSTEM_OVERVIEW.md](docs/SYSTEM_OVERVIEW.md).
Flight test plan and current next steps: [docs/FLIGHT_STAGE_PLAN.md](docs/FLIGHT_STAGE_PLAN.md).
Handheld / porting roadmap: [docs/HANDHELD_PORTING_ROADMAP.md](docs/HANDHELD_PORTING_ROADMAP.md).
Related papers and reading order: [docs/RELATED_PAPERS.md](docs/RELATED_PAPERS.md).
UAV active SLAM paper comparison (2021–2026): [docs/UAV_ACTIVE_SLAM_COMPARISON.md](docs/UAV_ACTIVE_SLAM_COMPARISON.md).
Index of all docs and test reports: [docs/README.md](docs/README.md).
Docker (Ubuntu 22.04 or any Linux host): see [docker/README.md](docker/README.md).
New-machine setup (native 20.04): see [new_ubuntu_migration.md](new_ubuntu_migration.md) and
[local_migration_status.txt](local_migration_status.txt).

## 工作進度與規劃

一個 stage 一個分支，做完就合併回 `main`，並在合併點打 tag。`main` 永遠是最新、能用的版本。
詳細計畫和每個階段的過關條件在 [docs/FLIGHT_STAGE_PLAN.md](docs/FLIGHT_STAGE_PLAN.md)；這裡只放總覽。

| Stage | 內容 | 狀態 | 分支 → PR | Tag |
|---|---|---|---|---|
| 0 | 飛行前準備：手持 pipeline（SLC、閉環）、Docker／Jetson 環境、ground truth 工具 | ✅ | `docker` → [#14](https://github.com/SunnyChan0526/3D-Active-SLAM/pull/14) | `stage-0-prep` |
| — | ArduPilot bridge＋SITL（階段 4 的控制部分，VINS 自主飛行用） | ✅ SITL 測過 | `claude/flight-ardupilot` → [#13](https://github.com/SunnyChan0526/3D-Active-SLAM/pull/13) | `ardupilot-bridge` |
| 1 | 手動飛行，GPS 定位，照規劃點飛 | 🟡 進行中（8 條過關條件 4 條 ✅） | `claude/fcu-odom-flight` → [#15](https://github.com/SunnyChan0526/3D-Active-SLAM/pull/15)；`stage/1-manual-flight` → [#18](https://github.com/SunnyChan0526/3D-Active-SLAM/pull/18)（中途合併：bag 重播自主規劃器、飛行錄 VINS 資料） | `stage-1-wip` |
| 2a | GPS 自主飛行 launch＋SITL 測試 | ✅ 探索 6/6、安全行為全過 | `claude/stage2a-gps-sitl` → [#16](https://github.com/SunnyChan0526/3D-Active-SLAM/pull/16) | `stage-2a` |
| 2b | 實機自主飛行（GPS）：懸停 → 單點 → 短程探索 | ⏸ 延後，等氣壓計（12-31 SITL：改送法躲不掉高度漂移） | — | — |
| 3 | 換成 VINS 定位（仍手動飛） | 🟡 下一步（12-31 決定先於 2b）：錄影和離線重播工具好了，等減震座、Kalibr 和有 VINS 資料的飛行 | `stage/3-vins` | — |
| 4 | 自主飛行（VINS 定位） | ⬜ | — | — |

接下來：階段 1 剩下的地面測試和手動飛行（`docs/FLIGHT_STAGE_PLAN.md` 步驟 2、3，飛行時同時錄 VINS 資料），再做階段 3（相機減震座、Kalibr、VINS 離線重播 → 線上旁跑 → 規劃改用 VINS）。2b 等氣壓計解決再做；原因見計畫文件總覽下的「順序調整」。

### 分支怎麼開
1. 新的 stage 從 `main` 開分支：`stage/<編號>-<名稱>`，例如 `stage/1-manual-flight`、`stage/2b-gps-flight`。
2. 做完、測試通過 → 開 PR 到 `main`，用 merge commit 合併（不 squash），在合併點打 tag `stage-<編號>`。
3. 更新上面的進度表和 `docs/FLIGHT_STAGE_PLAN.md`。

不在主線上的分支：`claude/yoloe-traffic-cone`（YOLOE 交通錐實驗，沒有合併）。

## Fresh clone

```bash
git clone git@github.com:SunnyChan0526/3D-Active-SLAM.git ~/Desktop/ActiveSLAM_move2Laptop
cd ~/Desktop/ActiveSLAM_move2Laptop
./scripts/download_models.sh          # yolov8x-seg.pt (not stored in git)
mkdir -p ~/active_ms_slam_ws/src ~/vins_ws/src ~/realsense_ws/src
ln -s $PWD/src/kr_3d_active_ms_slam ~/active_ms_slam_ws/src/
ln -s $PWD/src/VINS-Fusion          ~/vins_ws/src/
ln -s $PWD/src/realsense-ros        ~/realsense_ws/src/
```

Not in git: model weights, rosbags, build/devel/logs, `setup/` run data and `*.log`.

Safety: the handheld and mapping launches keep `fsm/planning_only=true`. Fly autonomously (`setup/fcu_odom_autonomous.launch`) only at the stage that allows it in [docs/FLIGHT_STAGE_PLAN.md](docs/FLIGHT_STAGE_PLAN.md), with a safety pilot.
