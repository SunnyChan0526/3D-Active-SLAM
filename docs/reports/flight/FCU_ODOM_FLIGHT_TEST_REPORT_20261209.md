# 無 VINS 手動飛行測試報告

2026-12-09

下一輪：[2026-12-10 報告](FCU_ODOM_FLIGHT_TEST_REPORT_20261210.md)

## 摘要

今天在戶外用飛控自己的 GPS 定位代替 VINS，讓 Active SLAM 整套（SLAM、物體辨識、點雲、規劃器）跟著手動飛行一起跑。系統不送任何指令給飛控，全程由遙控器手動飛。

最後一輪（18:24）是第一次完整成功的飛行：解鎖時設定原點有效，飛了約 4 分鐘、126 m，最高 3.7 m，SLAM 和物體辨識都在跑，沒有節點當掉。但有 17% 的時間飛出地圖範圍，規劃器也一直沒有啟動（隔天發現並修正），也沒有產生任何 SLC 候選點。

測完後做了兩項修改，下一輪飛行驗證：飛行地圖左右放寬到 ±15 m；bag 多錄 SLC 流程每一段的 topic，以便看出 SLC 卡在哪一步。

## 測試環境與方法

| 項目 | 設定 |
| --- | --- |
| 機上電腦 | Jetson Orin NX，D435i 相機 |
| 飛控 | Holybro Durandal，ArduPilot Copter，GPS + 羅盤（`VISO_TYPE 0`） |
| GPS | fix type 3，15–16 顆衛星 |
| 飛行模式 | LOITER，遙控器手動飛 |
| 啟動方式 | `setup/fcu_odom_mapping.launch`，branch `claude/fcu-odom-flight` |
| 定位來源 | `fcu_odom_as_vins.py`：把 `/mavros/local_position/odom` 轉成 VINS 格式（相機光學座標系，原點在起飛點） |
| 地圖設定 | `mapper_flight.yaml`：x ±8 m、y −3～30 m、高度 4 m 以內（測試當時） |
| SLC 分層高度 | `slc_floor_height 10`（整趟視為同一層） |

每輪的 bag 和 log 放在 `setup/flight_runs/`（不進 git），用 `summarise_fcu_odom.py <bag>` 產生下表的數字。

## 各輪結果

| 輪次 | 錄製時間 | 解鎖 | 定位（轉成 VINS 格式後） | 在地圖範圍內 | 結果 |
| --- | --- | --- | --- | --- | --- |
| 16:08 | 262 s | 第 189–233 秒，44 s | 路徑 55 m；x −34～−29、y 18～22 m | 0% | 原點錯位，整趟都在地圖外 |
| 18:12 | 159 s | 未解鎖 | 未發布 | — | 無飛行資料 |
| 18:15 | 327 s | 未解鎖 | 未發布 | — | 無飛行資料 |
| 18:24 | 528 s | 第 211–445 秒，234 s | 路徑 126 m；x −10.7～10.7、y −1.1～9.6、z 0～3.7 m | 83% | 第一次完整成功 |

### 16:08：原點錯位

這一輪的原點設在程式啟動時的位置，而不是起飛點。飛控開機後 EKF 還在收斂，位置會跳動，所以啟動時記下的原點離實際起飛點約 35 m。整趟飛行都落在地圖外，log 有 8705 次 `outside map boundary`，規劃器的地圖完全沒有更新。

**修正：** `fcu_odom_as_vins.py` 改成解鎖前不發布任何位置，第一次解鎖後的第一筆位置才當原點（`~origin_on_arm`，預設開啟）。在 SITL 驗證過：解鎖前 0 筆，解鎖時為 (0, 0, 0)，起飛 2 m 後 z = 1.99。

### 18:12 與 18:15：未解鎖

Jetson 上的 Durandal 兩輪都沒有解鎖，所以照設計沒有發布任何位置，也就沒有 SLAM 或地圖的資料。18:12 那輪飛控的位置移動了約 160 m，高度一直在地面附近，像是被拿著移動。原因未確認，可能是飛的是另一台機，或是在程式啟動前就飛完了。

### 18:24：第一次完整成功

- **原點：** 解鎖那一刻設定，起點為 (0, 0, 0)，修正有效。
- **飛行：** 解鎖 234 s，路徑 126 m，最高 3.7 m。
- **SLAM：** 有在跑，`high_freq_odom` 1585 筆，加入了 1565 個里程計因子。
- **物體辨識：** `rgb_sem_segmentation` 處理了 596 幀，約每秒 2.5 幀。
- **路標：** log 中有 709 次 `fail to fetch landmark idx`，表示有建立路標，但這輪沒有錄路標 topic，數量不明。
- **穩定性：** 14 個節點全程沒有當掉。

**問題 1：飛出地圖。** 左右飛到 ±10.7 m，超過地圖的 ±8 m，有 17% 的時間在地圖外（1851 次 `outside map boundary`），這段時間規劃器的地圖沒有更新。

**問題 2：規劃器沒有啟動。** 規劃器的自動模式要呼叫 `/exploration_node/handheld_enable` 才會開始，手持模式由啟動腳本自動呼叫，但 `fcu_odom_mapping.launch` 沒有，所以今天每一輪規劃器都沒有產生目標。（2026-12-10 發現並修正，見下方。）

**問題 3：沒有 SLC 候選點。** `/factor_graph_atl/loop_closure_submap` 一筆都沒有。這輪沒錄物體偵測和路標的 topic，分不出是戶外沒有模型認得的物體、路標太少而無法分群（每群至少 4 個），還是其他原因。

## 測試後的修改

1. **飛行地圖放寬：** `mapper_flight.yaml` 的 x 從 ±8 m 改成 ±15 m（`map_*_boundary_x`、`box_*_x`），手持用的 `mapper_sunny.yaml` 不變。
2. **bag 多錄 SLC 流程：** 依資料流順序加錄下列 topic（不錄點雲，避免 bag 過大）：

   | 階段 | topic | 發布節點 |
   | --- | --- | --- |
   | 物體 → 立方體框 | `/car_cuboids`、`/car_cuboids_body` | process_cloud_node |
   | 距離方位量測 | `/semantic_range_bearing_measurements` | process_cloud_node |
   | SLAM 路標 | `/factor_graph_atl/optimized_point_landmarks` | active_slam_input_node |
   | SLAM 軌跡 | `/factor_graph_atl/optimized_trajectory_with_pose_inds` | active_slam_input_node |
   | SLC 候選點（原本就有） | `/factor_graph_atl/loop_closure_submap` | loop_closure_submap_node |

3. **RViz 加 RGB 影像窗格**（`real_robot.rviz`，顯示 `/camera/color/image_raw`）。
4. **解鎖時自動啟動規劃器**（2026-12-10）：新增 `planner_enable_on_arm.py`，解鎖時開啟規劃器的自動模式、上鎖時暫停（`auto_enable_planner:=true`，預設開啟）。用 SITL 當飛控、接實機相機測過：解鎖前規劃器沒有動作，解鎖後 2 秒內開始產生路線，上鎖後約 5 秒暫停。方向提示要另開終端機執行 `setup/handheld_direction_guide.py`。

修改後接實機飛控與相機啟動過一次（不錄 bag）：地圖參數確認為 ±15 m，上表每個 topic 都有節點在發布，14 個節點正常。尚未實際飛行驗證。

## 下一輪要確認的事

- 整趟都在地圖範圍內，規劃器的地圖有持續更新。
- 解鎖後規劃器有自動啟動、產生目標，方向提示能跟著目標更新。
- 依上表逐段檢查 SLC 卡在哪裡：有沒有立方體框 → 有沒有距離方位量測 → 路標數量 → 有沒有候選點。
- 起飛前確認飛的是裝有這台 Jetson 和 Durandal 的那台機，並在解鎖前把機頭對準要飛的方向（解鎖時的相機前方就是地圖 +y）。
- 慢速飛（約 1 m/s 以內），繞一圈回到起點附近，讓 SLC 有機會出現。
