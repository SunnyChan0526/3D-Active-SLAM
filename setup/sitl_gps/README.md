# 階段 2a｜GPS 自主飛行的 SITL 測試

[FLIGHT_STAGE_PLAN.md](../../docs/FLIGHT_STAGE_PLAN.md) 的階段 2a：用 ArduCopter SITL 跑 `setup/fcu_odom_autonomous.launch`（GPS 定位、規劃器自主飛），不上飛機。

## 架構

```
ArduCopter SITL（GPS，起飛方向 30°）
  └─ MAVROS ─ /mavros/local_position/odom ─ fcu_odom_as_vins.py ─ /vins_estimator/odometry（假 VINS）
                                                  │                     │
                                                  │ ~origin             ├─ fake_depth_camera.py → 深度影像（world.yaml 的房間）
                                                  ▼                     └─ 規劃器 / trackers
  ArduPilot GUIDED ◀─ ardupilot_bridge（frame:=fcu_origin，換回飛控座標）◀─ position_cmd
```

- **沒有彩色影像和物件偵測**：這裡測的是控制鏈和安全行為，不是語意。
- 假深度相機用飛機的位置把 `world.yaml` 的方塊畫成 640×480 深度影像，內參和 `mapper_flight.yaml` 一樣。
- 起飛方向 30°（不是正北），所以規劃器的座標和飛控的 ENU 差一個旋轉；bridge 沒換座標的話，飛機會飛到錯的地方。`camera_offset` 故意設成 `[0.10, 0, 0.05]`，連相機偏移的換算也一起測。

## 檔案

| 檔案 | 用途 |
|---|---|
| `start_sitl.sh` | 啟動 SITL 容器（`ardupilot-sitl:copter-4.5`），`stop` 關掉 |
| `sitl_gps.parm` | SITL 參數：`SYSID_MYGCS 1`（讓測試能用 RC override 當搖桿）、`WPNAV_SPEED 60` |
| `gps_sitl.launch` | `fcu_odom_autonomous.launch` ＋ 假深度相機 ＋ RViz（`sitl.rviz`，多了房間和飛機位置） |
| `world.yaml` | 模擬房間：x −6～6、y −2～10、高 3 m，4 個障礙物 |
| `mapper_sitl.yaml` | 地圖範圍縮成牆內（x ±5.9、y −1.9～9.9），高度上限 2.6 m（見下面「發現的問題」第 5、9 條） |
| `safety_test.py` | 安全行為，三個情境：`frame`、`speed`、`vision` |
| `explore_test.py` | 一次完整探索；`--kill-planner-after S` 測規劃器當掉 |
| `run_suite.sh` | 每個情境都重開 SITL 和整個 stack，再跑測試 |
| `../../src/.../kr_ardupilot_bridge/test/sitl/fake_depth_camera.py` | 假深度相機（放在套件裡，roslaunch 才找得到） |

## 執行

在主機（不是容器裡）：
```bash
setup/sitl_gps/run_suite.sh                    # 全部：frame speed vision explore1-3 plannerkill，約 40 分鐘
setup/sitl_gps/run_suite.sh frame explore1     # 只跑指定的
tail -F setup/sitl_gps/runs/current_stack.log  # 另一個終端機看 stack 的輸出
```
- 結果在 `setup/sitl_gps/runs/<時間>/`：每個情境的測試輸出 `<名稱>.log`、stack 輸出 `<名稱>_stack.log`、`summary.txt`；bag 在 `setup/sitl_gps/runs/`（不進 git）。
- 每個情境都要重開 stack：trackers_manager 的安全機制觸發後會一直鎖住（見下面第 3 條），規劃器的地圖也不會清掉。
- 測試扮演飛手：GUIDED、解鎖、起飛、切 LOITER、LAND 都由測試用 MAVROS 下指令。實機上這些由飛手在遙控器上做，launch 不會做。

## 測什麼

| 情境 | 檢查 | 對應 2a |
|---|---|---|
| `frame` | hover 前不送指令；收到原點；hover 穩定；規劃器座標的三個目標在兩個座標系都到位；切 LOITER 立刻停送、飛機不動；切回 GUIDED 繼續送；目標超出 geofence 時停在邊界 | 2a-2 切出 GUIDED、geofence |
| `speed` | tracker 要求 1.0 m/s 時 setpoint ≤ 0.6 m/s，超速只是短暫的；殺掉 trackers_manager → 停送、懸停；離飛機 2 m 的指令被擋（跳太遠）、0.4 m 的照飛 | 2a-2 指令過期、跳太遠；2a-3 速度 |
| `vision` | 殺掉 fcu_odom_as_vins（規劃器沒有 GPS 位置）→ 停送、懸停 | 2a-2 定位過期 |
| `explore1-3` | 探索到沒有 frontier；沒有 EMERGENCY_STOP；離障礙物 ≥ 0.3 m；不出 geofence；setpoint ≤ 0.6 m/s；地速超過 0.7 m/s 的時間 < 5% | 2a-1 三次完整探索 |
| `plannerkill` | 探索 60 秒時殺掉 exploration_node → 懸停 | 2a-2 規劃器當掉 |

## 結果（2026-12-29）

| 項目 | 結果 |
|---|---|
| `frame` | 13/13 通過：起飛方向 30° 時三個目標誤差 0.03–0.06 m；切 LOITER 後 0 個 setpoint、飛機移動 0.01 m；geofence 停在 x 5.47（邊界 5.5） |
| `speed` | 12/12 通過：setpoint 最高 0.60 m/s；指令中斷後 1 秒停送、懸停漂移 0.01 m；2 m 的跳動被擋 |
| `vision` | 7/7 通過：GPS 位置中斷後 1 秒停送、懸停漂移 0.01 m |
| `plannerkill` | 4/4 通過：規劃器被殺後懸停漂移 0.03 m |
| `explore1-3` | **還沒連續 3 次通過**。每一輪都找到新問題並修改（下面第 4–11 條），最後一輪 explore1 的觀測點選在柱子旁 0.39 m，接著卡在原地旋轉，飛機慢慢靠到 0.08 m |

還沒解決的（探索）：
- 規劃器有時把觀測點選在 `inflation_xy` 以內（可能是障礙物當時還沒看到，或看到的面不完整），之後進出都貼著障礙物。
- 卡在看不到的 frontier 時一直原地旋轉；中間偶爾執行的短軌跡會讓懸停點重設，飛機仍會慢慢移動。
- SITL 房間 12 × 12 m、4 個障礙物，比 2b 計畫的「空曠場地」擠很多。

## 發現的問題（2026-12-29，都已修改）

1. **GPS 模式的座標**：規劃器在 `fcu_odom_as_vins` 的座標（原點在起飛點、x 是起飛時相機的右方），bridge 卻直接送到飛控的 local ENU。修改：`fcu_odom_as_vins` 發布 `~origin`，bridge 加 `frame:=fcu_origin` 換回飛控座標（`logic.vins_to_fcu`）。SITL 起飛方向 30° 時，三個目標的誤差 0.03–0.06 m。
2. **擋下指令後飛機沒有停**：bridge 停送後，ArduPilot 會照最後一個 setpoint 的速度繼續移動目標點約 3 秒（`GUID_TIMEOUT`），geofence 擋下後飛機還衝出 1.7 m。修改：bridge 停送時先送 1 秒「最後目標、速度 0」，再停；離開 GUIDED 時忘掉這個目標，切回來不會飛回舊點。
3. **trackers_manager 自己的安全機制會鎖住**：指令和位置差超過 0.7 m 時切到 stopping policy，之後拒絕所有切換（`hover` 也不行），要重開 stack。這比 bridge 的 1 m 跳太遠檢查先觸發。飛手接手（LOITER）後如果飛離 0.7 m 以上，回到 GUIDED 也不能再自主飛：**實機上接手後就降落、重開**。
4. **規劃器在 drone 模式會當掉**（exploration_node segfault，`getPathForRefinedTour`）：drone 模式每個 FSM tick 都送新的 COP 請求，舊請求的結果被套到新的 frontier 上，索引超出範圍。手持模式早已修過（request id、驗證、加鎖），drone 模式沒有。修改：兩種模式都加鎖、丟掉舊結果、驗證 tour；drone 模式一次只送一個請求；`getPathForRefinedTour` 加邊界檢查。
5. **探索不會結束（高處）**：最後 10 個 frontier 都在天花板下那層（z 3.1 m），D435 垂直視角 ±29°，在 1.0–2.0 m 高度飛時，靠牆和柱子上方那層永遠看不到。SITL 的地圖高度上限改成 2.6 m。實機的 `mapper_flight.yaml` 也一樣（上限 4 m、目標 0.8–2.0 m），規劃器可能一直追看不到的 frontier；實機自主飛行前要決定上限。
6. **規劃器的速度上限沒有用**：軌跡最佳化（GCOPTER）只讀 `gcopter_real_robot.yaml` 的 `MaxVelMag: 1.0`，`max_vel:=0.5` 只管別的部分，軌跡速度到 1.0 m/s，飛機地速到 1.08 m/s。修改：`real_robot_planning_sunny.launch` 把 `max_vel` 傳給 `MaxVelMag`（預設 1.0，和原本一樣）。
7. **軌跡離障礙物太近、太低**：軌跡最佳化（GCOPTER）不用地圖的 `inflation_xy`，而是拿原始佔據格再膨脹 `DilateRadius`（`gcopter_real_robot.yaml` 0.2 m）。依障礙物邊界落在格子的哪裡，實際只剩 0–0.25 m：SITL 裡軌跡離箱子 0.09 m（飛機 0.05 m，等於擦撞），也曾規劃到離地 0.31 m（低於 geofence 0.5 m，bridge 擋下後 tracker 的 0.7 m 機制鎖住，探索中斷）。修改：`fcu_odom_autonomous.launch` 加 `obstacle_margin` 0.75，同時設給 `DilateRadius` 和選觀測點用的 `inflation_xy`（只加大一邊時，規劃器會選在另一邊的邊界內的觀測點，進出都貼著障礙物），另外在起飛高度以下加一個 no-flight zone 當地板（相機平視、看不到地面時也有）。手動／手持的 launch 不受影響。
8. **`WPNAV_SPEED` 管不到 GUIDED 的速度**：位置＋速度 setpoint 時，目標點跑在前面，位置修正會加到前饋速度上（`WPNAV_SPEED 60` 時仍到 1.03 m/s）。真正的上限是規劃器的速度（第 6 條）加上 tracker 的 0.7 m 安全機制。
9. **地圖範圍超出牆外**（只有 SITL）：牆後的格子永遠看不到，被箱子和桌子擋住的兩段牆一直是 frontier，飛機在兩段之間來回、探索不會結束。SITL 的地圖範圍改成牆內。另外 `world.yaml` 的面都在 0.25 m 的倍數上，原本地圖原點也是，每個面剛好落在格子邊界，射線終點在兩側跳來跳去、把另一側清空，面時有時無（規劃器把觀測點放在離箱子 0.14 m 處）；地圖原點改偏 0.1 m。實機也一樣：地圖範圍（`box_*`）超過能飛的範圍時，範圍外看不到的地方會一直留著 frontier。
10. **GCOPTER 會交出不合格的軌跡**：速度和走廊限制只是懲罰項，L-BFGS 沒收斂也照樣接受，曾出現 1.12 m/s（上限 0.5）和穿過膨脹後地板、降到 0.5 m 的軌跡。修改：`gcopter/planner.hpp` 最佳化後檢查，最大速度超過上限 1.3 倍、或離開起點後深入膨脹區超過 2 格（0.2 m）的軌跡不送出（規劃失敗，FSM 重新規劃）。走廊的面本來就通過膨脹格的表面點，合格的軌跡也會在膨脹區內一格左右；第一版不留餘量，柱子旁的軌跡全被擋下，探索卡住。
11. **原地旋轉會慢慢飄走**：INIT_ROTATE 每一步都把當下的位置當懸停點，每步的小偏差累積下來；卡在看不到的 frontier 時原地轉了約 90 次，飛機飄了 0.55 m 撞上桌子。修改：連續旋轉共用第一步的懸停點（`ms_exploration_fsm.cpp` 的 `rotateAnchor()`），執行軌跡或離開 0.5 m 以上才換新的。實機上 GPS 靜止時也會漂，這個修改也讓飛機不會跟著估計值一起走。

## 還沒測（SITL 測不到）

- GPS 的誤差和跳動（SITL 的 GPS 很準）。
- 真的相機、物件偵測和 SLC（這裡沒有彩色影像）。
- 飛手真的用遙控器接手（這裡用 RC override 代替）。
- 風、震動、氣壓計高度漂移。
