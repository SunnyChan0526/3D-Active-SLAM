# Kalibr 標定：D435i 相機與 IMU（階段 3 前置）

[FLIGHT_STAGE_PLAN.md](../../docs/FLIGHT_STAGE_PLAN.md) 步驟 6：相機裝上飛機後，標定紅外線相機和相機內建 IMU 的相對位置（外參）與時間差，更新 VINS 設定。

## 為什麼要做

VINS 設定檔 `src/VINS-Fusion/config/realsense_d435i_sunny/realsense_stereo_imu_config.yaml` 目前：

| 參數 | 現在的值 | 問題 |
|---|---|---|
| `body_T_cam0`（左紅外線相機相對 IMU） | 單位矩陣 | 假設相機和 IMU 在同一點、同方向，只是近似 |
| `body_T_cam1`（右紅外線相機） | 只有 5 cm 基線 | 同上 |
| `td`（相機和 IMU 的時間差） | 0 | 沒量過 |

IMU 在 D435i 裡面，跟相機一起動，所以**裝上飛機不會改變外參**；在飛機上做，是為了用飛行時的相機設定（紅外線 640×480、30 Hz、IMU 用 `linear_interpolation` 合併）標定。

內參（焦距、主點）用相機出廠的值，影像已經是校正過的（`image_rect_raw`），通常不用改。步驟 4 會檢查一次。

## 要準備的東西

1. **標定板（Aprilgrid）**：用 Kalibr 產生 PDF，**A3、100% 比例**印出，貼在平整的硬板上（不能彎）：
   ```
   rosrun kalibr kalibr_create_target_pdf --type apriltag --nx 6 --ny 6 --tsize 0.035 --tspace 0.3
   ```
   印好後**用尺量一個黑色方塊的邊長**，填進 [`aprilgrid.yaml`](aprilgrid.yaml) 的 `tagSize`（公尺）。這個值錯了，算出來的距離會整個縮放。
2. **跑 Kalibr 的電腦**：建議用筆電（x86），Kalibr 官方有 Docker：
   ```
   git clone https://github.com/ethz-asl/kalibr.git && cd kalibr
   docker build -t kalibr -f Dockerfile_ros1_20_04 .
   ```
3. **飛機**：相機裝在最後要飛的位置、鎖緊；**拆螺旋槳**；Jetson 接好相機（USB 3）。如果減震座還沒做好，等做好再標定：裝法變了，相機的位置可能不同（雖然外參不受影響，但最好用最後的裝法）。
4. **場地**：光線充足、均勻（紅外線相機在投射器關掉時要靠環境光）；不要正對窗戶或燈。

## 步驟

### 1. 錄相機標定的 bag（約 60 秒）
先關掉其他用相機的程式（飛行 launch、手持測試）。在 Jetson：
```
docker/run.sh setup/kalibr/record.sh cameras
```
腳本會：啟動相機（和飛行一樣的紅外線與 IMU 設定，不開彩色和深度）、**關掉紅外線投射器**（光點會讓標定板偵測失敗）、檢查頻率（紅外線約 30 Hz、IMU ≥ 200 Hz），按 Enter 後倒數 3 秒開始錄。

一個人拿標定板、另一個人拿飛機，或把標定板固定在牆上、拿著飛機動：
- 標定板要**完整出現在左右兩張影像**裡，距離 0.5～1.5 m。
- **慢慢動**（影像不能糊），讓標定板跑到畫面四個角和中間，傾斜到約 45°。

### 2. 錄 IMU 標定的 bag（約 90 秒）
```
docker/run.sh setup/kalibr/record.sh imu
```
同時會在 `setup/kalibr/runs/imu.yaml` 寫入量到的 IMU 頻率和雜訊參數（D435i 常用的值）。

標定板固定在牆上或桌上，**拿著飛機**動：
- 標定板一直在畫面裡。
- 動作要平順但要有變化：先繞三個軸各來回轉幾次（左右擺頭、上下點頭、側傾），再上下、左右、前後移動各幾次。
- 不要撞到、不要停太久，也不要快到影像糊掉。

bag 存在 `setup/kalibr/runs/`（不進 git），每段約 1～1.5 GB。

### 3. 把檔案搬到筆電
把 `cameras_*.bag`、`imu_*.bag`、`imu.yaml`、`aprilgrid.yaml` 放進筆電上的同一個資料夾，例如 `~/kalibr_data/`，改名成 `cameras.bag`、`imu.bag` 比較好打。

```
docker run -it -e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v ~/kalibr_data:/data kalibr
# 進到容器後：
source devel/setup.bash
```

### 4. 相機標定（確認內參和基線）
```
rosrun kalibr kalibr_calibrate_cameras --target /data/aprilgrid.yaml \
  --models pinhole-radtan pinhole-radtan \
  --topics /camera/infra1/image_rect_raw /camera/infra2/image_rect_raw \
  --bag /data/cameras.bag --bag-freq 10.0
```
產生 `/data/cameras-camchain.yaml` 和 PDF 報告。檢查：
- 重投影誤差（reprojection error）在 0.5 px 以內。
- 焦距和出廠值（`left.yaml`：fx = fy ≈ 387.5）差 1% 以內；左右相機的距離約 0.050 m。
- 畸變係數接近 0（影像已經校正過）。

不符合的話：先看是不是 `tagSize` 量錯、標定板不平、影像糊掉，重錄。

**也可以跳過這步**，直接用出廠值產生 camchain（在 Jetson 的容器裡）：
```
python3 setup/kalibr/kalibr_to_vins.py factory-camchain \
  src/VINS-Fusion/config/realsense_d435i_sunny/realsense_stereo_imu_config.yaml setup/kalibr/runs/factory-camchain.yaml
```

### 5. 相機–IMU 標定
```
rosrun kalibr kalibr_calibrate_imu_camera --target /data/aprilgrid.yaml \
  --imu /data/imu.yaml --cam /data/cameras-camchain.yaml --bag /data/imu.bag
```
產生 `/data/cameras-camchain-imucam.yaml`（`imu` bag 的名字會接在前面）、`results-imucam-*.txt` 和 PDF 報告。需要幾分鐘到十幾分鐘。

### 6. 檢查結果
報告裡：
- 重投影誤差：大部分 < 1 px。
- 陀螺儀、加速度計的誤差圖沒有明顯的規律（例如一直偏一邊）。
- `T_cam_imu`：IMU 在相機裡面，所以**每台相機離 IMU 應該在幾公分以內、方向差 5° 以內**。差很多通常是標定板沒動夠、`tagSize` 錯或 bag 有問題。
- `timeshift_cam_imu`：通常在 ±30 ms 以內。

### 7. 套用到 VINS 設定
把 `cameras-camchain-imucam.yaml` 搬回 Jetson（例如 `setup/kalibr/runs/`），在容器裡：
```
python3 setup/kalibr/kalibr_to_vins.py apply setup/kalibr/runs/cameras-camchain-imucam.yaml \
  src/VINS-Fusion/config/realsense_d435i_sunny/realsense_stereo_imu_config.yaml \
  src/VINS-Fusion/config/realsense_d435i_sunny/realsense_stereo_imu_config_kalibr.yaml
```
會寫出新的設定檔（`body_T_cam0`、`body_T_cam1`、`td` 換成標定值），印出新舊值，並檢查上面第 6 步的範圍；有問題時印 `WARNING` 並回傳 1。**原本的設定檔不會被改**。新檔要放在同一個資料夾（它用相對路徑讀 `left.yaml`、`right.yaml`）。

### 8. 用飛行資料比較新舊設定，再換掉
有 VINS 資料的飛行 bag 之後（`record_vins`，12-31 起預設錄），同一段各跑一次：
```
setup/flight_vins_replay.sh <bag> /tmp/vins_old
VINS_CONFIG=$PWD/src/VINS-Fusion/config/realsense_d435i_sunny/realsense_stereo_imu_config_kalibr.yaml \
  setup/flight_vins_replay.sh <bag> /tmp/vins_kalibr
```
比較兩個資料夾的 `compare.txt`（漂移、跳點）。新的比較好（或至少不差）就把它覆蓋成 `realsense_stereo_imu_config.yaml` 並 commit，飛行和手持的 launch 都讀這個檔名。

## 選做：IMU 雜訊（Allan variance）
`imu.yaml` 的雜訊參數是 D435i 常用的值，已經放大過。想更準：飛機放著完全不動，錄 `/camera/imu` 2～3 小時，用 [allan_variance_ros](https://github.com/ori-drs/allan_variance_ros) 算，再填進 `imu.yaml`（Kalibr 建議把算出的值再放大幾倍），然後重跑第 5 步。VINS 設定檔裡的 `acc_n` 等是另一組（給 VINS 用，已經比實際大很多），不用跟著改。

## 注意
- **投射器**：標定時一定關掉。但飛行時投射器是開著的（深度要用），手持 VINS 測試預設卻是關掉的（`record_isolated_vins_test.sh`）。所以飛行時的 VINS 條件和之前的手持測試不同，3a 要特別看光點有沒有讓 VINS 變差。
- **震動**：Kalibr 不處理震動；減震座要另外做。
- **bag 讀不了**：bag 用 lz4 壓縮，Kalibr 的 Docker 應該能讀；不行的話先 `rosbag decompress <bag>`。
