# 飛行測試階段規劃：從手動照規劃點飛，到自主飛行加 VINS

> 建立：2026-12-16（分支 `claude/fcu-odom-flight`）
> 每個階段列出「要驗證什麼」、「進下一階段前至少要達成的條件」，以及「退回上一階段的條件」。
> 數字是建議值，第一次跑完各階段後依實際資料調整，調整時在這裡記下原因。
> 搭配：[FCU_ODOM_FLIGHT_TEST_REPORT_20261210.md](FCU_ODOM_FLIGHT_TEST_REPORT_20261210.md)（目前最新的飛行報告）、`kr_ardupilot_bridge/README.md` 的「Open items before autonomous flight」。

## 總覽

| 階段 | 誰在飛 | 定位來源（規劃／建圖用） | 飛控 EKF 用什麼 | 狀態 |
|---|---|---|---|---|
| 1 | 人（遙控器） | GPS（`fcu_odom_as_vins.py`） | GPS | **進行中** |
| 2 | 規劃器（GUIDED） | GPS | GPS | 還沒有這個 launch（見階段 2） |
| 3 | 人 | 先 GPS、VINS 旁跑比對，再換成 VINS | GPS | VINS 已在手持測試跑過，還沒上飛機 |
| 4 | 規劃器 | VINS | VINS（vision pose）＋ GPS | `setup/flight_ardupilot.launch` 已有，只在 SITL 測過控制部分 |

原則：
- 一次只換一件事：控制權（人 → 規劃器）和定位來源（GPS → VINS）不在同一階段一起換。
- 每一趟都要能回答「這趟有沒有通過」。飛完寫報告（沿用 `docs/FCU_ODOM_FLIGHT_TEST_REPORT_*.md` 格式），並用 `setup/flight_runs/summarise_fcu_odom.py` 產生數字。
- 任何一趟出現「退回條件」，先停下來找原因，不往下一階段推。

---

## 每次飛行前（所有階段共用）

起飛前全部打勾才解鎖：
- [ ] **GPS 穩定**：衛星 ≥ 12、eph ≤ 1.0 m，飛機放著不動 30 秒內位置變化 ≤ 1 m（水平）／1.5 m（高度）。
  2026-12-16 在大樓間的場地：衛星 12、eph 0.78，但 30 秒內跳 25 m，這種情況**不飛**，換場地。
- [ ] **相機**：彩色約 15 Hz、深度約 30 Hz，畫面有在動（12-10 出現過彩色畫面卡住，要停下重開）。
- [ ] **YOLO 伺服器**：`activeslam-yolo-gpu` 在跑。
- [ ] **錄 bag**：`setup/flight_runs/` 出現新的 `.bag.active`。
- [ ] **筆電**（有用的話）：`laptop_rviz.sh <ip> --check` 通過。
- [ ] **電源**：電池電壓、Jetson 供電穩定（12-10 曾經斷電，bag 要事後修復）。
- [ ] **遙控器**：模式開關（STABILIZE／ALT_HOLD／LOITER，階段 2、4 再加 GUIDED）、失控保護與 RTL 設定都確認過。
- [ ] 用飛行模式啟動（`start_fcu_flight.sh`，**不要**加 `--handheld`），原點在解鎖時鎖定。

---

## 階段 1｜手動飛行，照規劃點飛（GPS 定位）

**要驗證：** 規劃器給的目標合理、地圖正確、方向提示好用、語意 loop closure 的整條鏈有在動、筆電觀看可用。

### 進階段 2 前至少要達成
1. **飛行次數**：至少 3 趟有效飛行，每趟 ≥ 5 分鐘，中途沒有節點掛掉或相機卡住。
2. **定位在地圖範圍內**：每趟解鎖後，SLAM 位置在地圖範圍內的時間 ≥ 90%（12-10 是 56%）。
3. **規劃目標品質**：
   - 解鎖後 10 秒內出現第一個目標；之後有目標的時間 ≥ 80%（「目前沒有可用探索目標」只出現在真的探索完的時候）。
   - 目標高度都在 1.5～3.0 m 帶內；沒有目標落在障礙物或地圖外。
   - 照著方向提示飛，**至少 80% 的目標能在 30 秒內到達**（提示顯示「已到達」）。到不了的要記下原因（目標不合理、提示方向錯、GPS 跳）。
4. **方向提示正確**：提示的「前後左右」和飛手看到的機頭方向一致，至少一趟全程確認過。
5. **地圖**：繞回同一個地方時，同一個物體沒有明顯重影或錯位超過 1～2 m。
6. **語意鏈**：在有椅子、桌子或電視的場地，至少一趟出現：物件偵測 → landmark → `loop_closure_submap` 候選 → 紫色（SLC）目標，並飛到該目標。
   GPS 沒有漂移，loop closure 在這階段**不會**真的修正位置，只確認流程有通。
7. **筆電觀看**：飛行中 RViz 延遲 ≤ 1 秒、可以看。若做不到，決定好降頻設定（地圖 1 Hz、影像 5 Hz 或關 depth），並測過一次。
8. **（選做，為階段 3 準備）** 至少 1 趟加錄紅外線影像和 IMU（VINS 離線重播用），路線包含轉彎、加減速、繞回原點。

### 退回／暫停條件
- 相機或節點在飛行中掛掉 → 先查原因，修好再飛。
- GPS 位置在空中跳動 > 3 m → 該趟作廢，換場地。

---

## 階段 2｜自主飛行（GPS 定位）

**要驗證：** 規劃器 → 軌跡追蹤 → `ardupilot_bridge` → GUIDED 這條控制鏈，在定位穩定（GPS）的情況下能安全執行。

### 開始前要先做的開發（目前沒有）
- 新增一個 launch：`fcu_odom_mapping.launch` 的感測與規劃部分 ＋ `kr_ardupilot_bridge/launch/control.launch`（trackers、`tracker_services.py`、bridge），規劃器 `planning_only:=false`。
  - EKF 繼續用 GPS，bridge **不送** `vision_pose`（GPS 模式下送假 VINS 回 EKF 會形成迴圈）。
  - bridge 的 vision 新鮮度檢查改看 `fcu_odom_as_vins` 的輸出。
- GPS 誤差約 1～2 m，避障安全距離要加大，或只在空曠場地、遠離障礙物時自主飛。

### 2a｜SITL（不上飛機）
1. 用 SITL ＋ 假影像（或錄好的 bag）跑完整流程，**至少 3 次完整探索**沒有出錯。
2. 以下安全行為都測過且符合 README「Safety behaviour」：
   - 切出 GUIDED 立刻停止送指令，飛控接手。
   - 定位或指令過期（> 0.3 s / 0.2 s）→ 不送指令，飛控停在原地。
   - 目標超出 geofence 或跳太遠（> 1 m）→ 拒絕。
   - 規劃器關掉或當掉 → 飛機懸停。
3. 速度上限生效（bridge `max_speed` 0.5～0.6 m/s）。

### 2b｜實機
依序做，每一小步都過了才做下一步：
1. **GUIDED 懸停**：手動起飛到 2 m，切 GUIDED，呼叫 `hover`，懸停 1 分鐘，位置變化 ≤ 1 m。
2. **單點移動**：小 geofence（±3 m、高度 1.5～3 m），給一個 2 m 外的目標，飛到且停穩。
3. **短程自主探索**：空曠場地，限速 0.5 m/s，飛手手在模式開關上。
   - 至少 3 趟，每趟 ≥ 3 分鐘自主，**沒有非預期的人為接手**。
   - 實際位置與軌跡指令的誤差中位數 ≤ 0.5 m（GPS 下的估計值）。
   - 沒有任何指令超出 geofence。
4. 實機測一次「切出 GUIDED 立刻接手」。

### 退回條件
- 任何一次飛手非預期接手 → 查清楚原因（規劃、追蹤、GPS），修正後從 2b-1 重新來。
- 指令超出 geofence 而 bridge 沒擋下 → 回 2a。

---

## 階段 3｜換成 VINS（仍手動飛行）

**要驗證：** VINS 在這台飛機上的精度與穩定性；語意 loop closure 真的能修正漂移。飛控 EKF 這階段**仍用 GPS**，VINS 只給規劃／建圖用，GPS 當作參考答案。

### 3a｜離線重播（用階段 1 加錄的資料）
1. 硬體前置：機上相機–IMU 的 Kalibr 標定、相機減震座（README open item 3）。
2. 至少 2 段飛行資料，VINS 重播：
   - 每段都初始化成功、全程不發散。
   - 對齊 GPS 後，漂移 ≤ 飛行距離的 2%（例如飛 200 m，終點誤差 ≤ 4 m）。
   - 用 Orin NX 上的實際延遲（`setup/vins_replay_tests/latency_replay.sh`），odometry 延遲中位數 ≤ 0.1 s。

### 3b｜線上旁跑
1. 飛行時 VINS 即時跑，但規劃仍用 GPS。至少 2 趟：
   - VINS 不發散、延遲符合 3a。
   - Jetson CPU 不會讓相機、語意或規劃掉幀（掉幀時記下）。

### 3c｜規劃改用 VINS（`flight_ardupilot.launch` 的感測部分，仍手動飛）
1. 至少 3 趟手動照規劃點飛，達到階段 1 的第 2～5 條。
2. **loop closure 有效**：至少 1 趟觸發語意 loop closure，修正後 SLAM 位置和 GPS 的誤差**變小**（記下修正前後的數字）。有修正變大的情況要查是否誤配。

### 退回條件
- VINS 在飛行中發散 → 回 3a 查原因（標定、震動、曝光、特徵點數）。
- loop closure 修正讓誤差變大 → 停在 3c 查比對（誤配、相似物體）。

---

## 階段 4｜自主飛行（VINS 定位）

**前提：** 階段 2 和階段 3 都通過。

### 開始前
- README「Open items before autonomous flight」第 1 項：VINS → EKF3 在實機上依序做完（不裝槳搬著走 → 拉繩低空 LOITER → GUIDED）。
- VINS 失效時的保護：VINS 斷掉或發散 → EKF failsafe 觸發，飛手接手。這個要在不裝槳時測過。
- geofence 仍以 GPS 為準。

### 通過條件（研究目標的飛行）
1. 照階段 2b 的順序再做一次（懸停 → 單點 → 短程探索），這次 EKF 用 VINS。
2. 至少 3 趟完整自主探索，沒有非預期接手。
3. 至少 1 趟自主飛到 SLC 目標並觸發 loop closure，修正後的誤差（對 GPS）變小。

---

## 紀錄
| 日期 | 階段 | 結果 | 報告 |
|---|---|---|---|
| 2026-12-09 | 1 | 首次無 VINS 飛行；規劃器未自動開啟（之後加了 `planner_enable_on_arm.py`） | [FCU_ODOM_FLIGHT_TEST_REPORT.md](FCU_ODOM_FLIGHT_TEST_REPORT.md) |
| 2026-12-10 | 1 | 位置在地圖內 56%；SLC 目標高度問題（加了 1.5～3.0 m 高度帶）；彩色畫面卡住、斷電 | [FCU_ODOM_FLIGHT_TEST_REPORT_20261210.md](FCU_ODOM_FLIGHT_TEST_REPORT_20261210.md) |
| 2026-12-16 | 1 | 地面測試：場地 GPS 30 秒跳 25 m，未飛；加了 `--handheld` 模式 | — |
