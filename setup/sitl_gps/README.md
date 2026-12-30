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
| `mapper_sitl.yaml` | 地圖大小；規劃範圍（`box_*`）由 `fcu_odom_autonomous.launch` 依 geofence 設定（geofence 外 0.9 m，那一圈是 no-flight zone，見第 12 條） |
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
| `explore1-3` | 探索到沒有 frontier；沒有 EMERGENCY_STOP；不會在同一處（0.5 m 內）停超過 120 s（放棄所有 frontier 也算「結束」，要靠這條抓）；離障礙物 ≥ 0.3 m；不出 geofence；setpoint ≤ 0.6 m/s；地速超過 0.7 m/s 的時間 < 5% | 2a-1 三次完整探索 |
| `plannerkill` | 探索 60 秒時殺掉 exploration_node → 懸停 | 2a-2 規劃器當掉 |

## 結果（2026-12-29）

| 項目 | 結果 |
|---|---|
| `frame` | 13/13 通過：起飛方向 30° 時三個目標誤差 0.03–0.06 m；切 LOITER 後 0 個 setpoint、飛機移動 0.01 m；geofence 停在 x 5.47（邊界 5.5） |
| `speed` | 12/12 通過：setpoint 最高 0.60 m/s；指令中斷後 1 秒停送、懸停漂移 0.01 m；2 m 的跳動被擋 |
| `vision` | 7/7 通過：GPS 位置中斷後 1 秒停送、懸停漂移 0.01 m |
| `plannerkill` | 4/4 通過：規劃器被殺後懸停漂移 0.03 m |
| 12-30 重跑 | 改完規劃器後重跑安全行為（`runs/20261230_165930`）：frame 13/13、speed 12/12、vision 7/7、plannerkill 4/4 全部通過；geofence 停在 x 5.45、規劃器被殺後懸停漂移 0.11 m |
| `explore1-3` | 12-30（`runs/20261230_161926`，最後的設定）：**連續 3 次 10/10 通過**。時間 209／93／144 s；離障礙物最近 0.48／0.96／0.61 m；同一處停最久 80／22／13 s；地速最高 0.62 m/s；0 次 bridge 擋下；放棄的觀測點 6／0／0 個。同樣設定再跑一組（`runs/20261230_164535`）：**又是 3 次 10/10**，時間 173／176／156 s，最近 0.53／0.79／0.76 m，同一處停最久 23／21／20 s，緊急停止 6／1／3 次（都恢復） |

注意：
- 「沒有 EMERGENCY_STOP」這條抓不到短暫的緊急停止：測試每秒看一次 FSM 狀態，緊急停止只持續一瞬間。上面那 3 次裡 explore2 有 3 次、explore3 有 1 次緊急停止（碰撞檢查看到前方有障礙物、停下、重新規劃），都恢復了。要嚴格檢查得改成看 `Emergency Stop` 的 log。
- 同一套設定之前跑的幾輪也找到過問題（見第 18–22 條），每修一個才重跑；最後這組是修完全部之後第一次跑。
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

12. **目標選在 geofence 外**：規劃器只知道地圖範圍，不知道 geofence。12-29 最後一輪 470 個目標有 98 個在 geofence 外，bridge 擋下後 tracker 繼續跑、差到 0.7 m 就鎖住（第 3 條）。實機的 `mapper_flight.yaml` 範圍（x ±15、y −3～30）比 geofence（x ±5、y −2～8）大更多。修改：`fcu_odom_autonomous.launch` 把規劃範圍設成 geofence 往外 `fence_ring` 0.9 m，那一圈（前後左右上）和地板都設成 no-flight zone（一直算障礙物、不產生 frontier）。選目標、路徑搜尋、GCOPTER、碰撞檢查都自動留在 geofence 內，探索也會在 geofence 邊結束。代價：飛機離 geofence 邊至少 `obstacle_margin`。
13. **目標選在還沒看到的障礙物旁**：觀測點離已知障礙物要 `inflation_xy`，離未知空間只要 `min_candidate_clearance` 0.6（換成格子只剩 0.5 m）；柱子還沒看到的面算未知，觀測點選在離柱子 0.62 m。修改：`min_candidate_clearance` = `inflation_xy` + 0.1。
14. **進入安全距離後出不來**：路徑搜尋（A*）不走膨脹區，軌跡碰撞檢查從飛機目前位置開始檢查；飛機一旦在安全距離內，每條路都找不到、每條軌跡第一點就算碰撞，一直取消、原地旋轉，飛機從 0.39 m 慢慢靠到 0.08 m。修改：A* 從膨脹區內出發時，可以在膨脹區內走（只避開真正的障礙物）直到出去；碰撞檢查也一樣，軌跡還在出發時的膨脹區內只檢查真正的障礙物，出去後再進來才算碰撞。
15. **沒有放棄 frontier 的機制**：`dormant` 只在 frontier 剛建立、完全找不到觀測點時才用。修改：同一個目標因規劃失敗被跳過 `frontier/give_up_attempts`（2）次，附近 `give_up_radius`（0.5 m）的觀測點都不再用，沒有觀測點的 frontier 移到 dormant（地圖變了會重新找）。
16. **各處安全距離不一致**：路徑搜尋和碰撞檢查用 local 地圖的 `inflation_xy`（mapper 預設 0.4），GCOPTER 用 `DilateRadius` 0.75；搜尋交出離柱子 0.4–0.75 m 的路，GCOPTER 跟不上、結果被擋下，飛機停在原地 6 分鐘後把所有 frontier 放棄、回報「探索完成」。修改：global／local 的 `inflation_xy` 都設成 `obstacle_margin` + 0.1；測試加上「不會在同一處停超過 120 s」。
17. **第 10 條的檢查太嚴**：寫的是「深入 2 格」，但 GCOPTER 用的是 0.1 m 的地圖，只容許 0.2 m；最佳化常在角落切進 0.1–0.2 m，離柱子 0.7 m 的軌跡也被擋。修改：容許 0.35 m（軌跡仍離障礙物至少 0.4 m）。

18. **高度範圍頂到天花板的安全距離**：觀測點高度上限 2.0 m，但 geofence 頂 2.6 m 的 no-flight zone 被 GCOPTER 往下膨脹到 1.85 m；觀測點只檢查水平方向的安全距離，2.0 m 的目標被接受，飛機停在 z 2.06 m 時每條軌跡都被擋（209 s）。修改：高度上限自動限制在 geofence 頂 − `inflation_xy` − 0.15（SITL 1.6 m、實機 2.5 m 的 geofence → 1.5 m）。
19. **路徑搜尋沒有垂直的安全距離**：local 地圖 `inflation_z` 0，路徑從桌子上方 0.4 m 飛過，GCOPTER（三個方向都膨脹）的結果被擋（143 s）。修改：local `inflation_z` = `inflation_xy`。
20. **GCOPTER 的膨脹是方的**：在障礙物角落，膨脹區對角方向到 0.75 × 1.4 ≈ 1.06 m；第 17 條的檢查看「在膨脹區裡多深」，離柱子角落真正 0.7 m 的軌跡也被擋（177 s）。修改：檢查改成量到真正障礙物的距離，至少 `DilateRadius` − 0.35 = 0.4 m。另外把 GCOPTER 的走廊懲罰權重（`ChiVec` 第一項）從 1e4 提高到 1e5（`corridor_weight`），單獨試的時候效果不明顯，但保留。
21. **no-flight zone 沒有安全距離**：zone 只在啟動時標成障礙物，膨脹只在相機看到障礙物時才做（zone 裡的格子跳過），所以觀測點、路徑搜尋、碰撞檢查都可以貼著 zone 邊（目標選在 x 5.18，geofence 5.5；飛機到過 5.39）。地板那塊從一開始就有這個問題，只靠 GCOPTER 擋。修改：`getInflateOccupancy` 把 zone 往外 `inflation_xy` 以內都算障礙物（三個方向）。
22. **原地旋轉的指令沒送成功就一直等**：緊急停止後，旋轉的目標送出去了，但 trackers_manager 沒有切到 line tracker（`Failed to activate tracker`），規劃器卻當作「旋轉中」，等「旋轉完成」等了 800 s。修改：切換失敗就重送；旋轉超過 15 s 沒完成就放棄、重新規劃。

## 還沒測（SITL 測不到）

- GPS 的誤差和跳動（SITL 的 GPS 很準）。
- 真的相機、物件偵測和 SLC（這裡沒有彩色影像）。
- 飛手真的用遙控器接手（這裡用 RC override 代替）。
- 風、震動、氣壓計高度漂移。
