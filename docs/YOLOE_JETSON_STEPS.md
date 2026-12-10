# YOLOE 三角錐：Jetson 上的部署與驗證步驟

2026-12-10。branch `claude/yoloe-traffic-cone`。

目的：COCO 的 YOLOv8x-seg 沒有三角錐類別，戶外飛行幾乎沒有路標，SLC 湊不到每群 4 個。改用 YOLOE 分割模型，把三角錐（label 4）加進路標。程式碼與設定已改好（見 `docker/README.md` 的 YOLOE 段落），剩下的都在 Jetson 上做。

## 預估時間

| 步驟 | 時間 |
| --- | --- |
| 1. 模型放到 Jetson、切 branch | 5–10 分鐘 |
| 2. 重新 build GPU YOLO 伺服器 | 20–60 分鐘 |
| 3. 用新模型啟動、看速度 | 5 分鐘 |
| 4. 接相機實測三角錐是否變成路標 | 1–2 小時 |

順利約 2–3 小時；build 卡在依賴問題可能拖到一天。SLC 是否因三角錐觸發，要等下一次實際飛行。

## 1. 模型與 branch

模型 `yoloe-11l-seg-activeslam.pt`（約 71 MB）已把 chair、dining table、tv、traffic cone 四個類別寫死在檔案裡，執行時不需要 CLIP。不進 git，另外複製：

```bash
cp yoloe-11l-seg-activeslam.pt \
   src/kr_3d_active_ms_slam/semantic_detection/rgb_sem_segmentation/models/
git fetch origin claude/yoloe-traffic-cone
git checkout claude/yoloe-traffic-cone
```

沒有這個檔案時，可在有網路的筆電上自己產生：`python3 scripts/make_yoloe_model.py`（需要新版 ultralytics 與 CLIP，見 `docker/README.md`）。

## 2. 重新 build GPU 伺服器

```bash
docker/yolo_gpu.sh build
```

ultralytics 從 8.0.38 升到 8.4.231。映像名稱不變，build 完會取代舊映像；舊的 `yolov8x-seg.pt` 在新版上仍可用（已在筆電上測過）。

可能出問題的地方：

- **polars**：arm64 + Python 3.10 若沒有預編好的套件，會從原始碼編譯，可能要 1 小時以上或失敗。
- **torch 2.4（底層映像內建）與 ultralytics 8.4.231**：尚未在 Jetson 上測過相容性。
- 不要加 `--build-arg WITH_CLIP=1`：用寫好類別的模型就不需要 CLIP，而且 CLIP 在 arm64 上沒測過。

build 失敗時保留完整錯誤訊息再處理。

## 3. 用新模型啟動

```bash
ACTIVESLAM_YOLO_MODEL=yoloe-11l-seg-activeslam.pt docker/yolo_gpu.sh start
docker logs activeslam-yolo-gpu 2>&1 | grep -E 'Model|CUDA available|Warm-up|Listening'
```

確認：

- `Model ...: 4 classes ['chair', 'dining table', 'tv', 'traffic cone']`
- `CUDA available: True`
- `Warm-up done: XX ms/frame`。原本 YOLOv8x 約 100 ms/frame；明顯更慢時改用小模型（`python3 scripts/make_yoloe_model.py --base yoloe-11s-seg.pt --out yoloe-11s-seg-activeslam.pt`，再用新檔名啟動）。

`docker/yolo_gpu.sh start` 不設 `ACTIVESLAM_YOLO_MODEL` 時仍用 `yolov8x-seg.pt`，可隨時切回。

## 4. 實測三角錐是否變成路標

**注意：12/9 的飛行 bag 沒有錄相機影像，不能拿來重跑 YOLO。**要接相機實測，或使用有錄 `/camera/color/image_raw` 與 `/camera/aligned_depth_to_color/image_raw` 的手持 bag。

場景：三角錐與椅子各 2–3 個，距離相機 1.5–4 m（超過 6.5 m 的深度會被濾掉），彼此間隔 1 m 以上，不要排成一列。

用平常的手持流程啟動（`docker/run.sh` 在 Jetson 上會自動設 `ACTIVESLAM_YOLO_SERVER=127.0.0.1:8765`，`detect.py` 就會走 GPU 伺服器），然後檢查：

1. **detect.py 走的是伺服器**：log 有 `Semantic YOLO: using GPU server at 127.0.0.1:8765`。若看到 `falling back to local YOLO`，代表伺服器沒連上，這時用的是舊 YOLOv8，認不出三角錐。
2. **三角錐被當成物體**：`process_cloud_node` 的 log 有 `[OBJ-CLASSES] instances per label: 1=..., 2=..., 3=..., 4=N`，相機對著三角錐時 `4=` 應大於 0。
3. **有產生立方體框**：`rostopic echo /car_cuboids` 有三角錐位置的框（物體要被穩定追蹤 1.5 s 以上才會出現）。
4. **進入 SLAM**：`/factor_graph_atl/optimized_point_landmarks` 的路標數量隨三角錐增加。

晚上要另外測一次，影片截圖上遠處的三角錐信心值偏低。

## 筆電 CPU 預測試結果（參考）

兩次都是 Jetson 上 RViz 的螢幕錄影，從 `rgb` 面板裁出相機畫面，每 2 秒取一幀。這仍是 RViz 縮放後再錄影的畫面，不等於原始相機影像。兩個模型都用 ultralytics 8.4.231 的預設設定（輸入 640、門檻 0.25），在 Apple M1 CPU 上跑。

### 12/9 夜間飛行

資料：12/9 飛行時 RViz 的螢幕錄影（2704×1756、60 fps、4 分 26 秒，夜間）。相機畫面裁出 754×560，共 132 幀。比原本的手機翻拍清楚。

**三角錐（YOLOE-11l；COCO 的 YOLOv8x-seg 沒有這個類別，認不出來）**

132 幀中，有 71 幀至少一個三角錐的信心值 ≥ 0.25。信心值主要取決於三角錐在畫面中的大小（以 560 px 高的畫面計）：

| 三角錐框高 | 偵測數 | 信心值中位數 | ≥ 0.25 |
| --- | --- | --- | --- |
| ≥ 80 px（近） | 54 | 0.69（最高 0.89） | 42 |
| 40–80 px | 77 | 0.19 | 30 |
| < 40 px（遠） | 27 | 0.18 | 11 |

- 近距離、畫面清楚時穩定在 0.6–0.89。
- 中遠距離不穩定：同樣大小的三角錐，信心值從 0.05 到 0.7 都有，也有整個漏掉的幀。
- 套在藍色塑膠凳裡的三角錐認不出來。
- 抽查 22 幀的標註圖，沒看到把其他東西誤認成三角錐的情況。

**椅子**

- 辦公椅（側面、近距離）：兩個模型差不多。YOLOE 0.48–0.64，YOLOv8x 0.56–0.83。背面或晃動模糊時兩者都會漏掉。
- 藍色塑膠凳：YOLOv8x 在最後 13 幀中有 11 幀當成 chair（多數 0.4–0.7）；YOLOE 只有 1 幀（0.40），其他都低於門檻。**改用 YOLOE 後，這張凳子大多不會再成為路標。**

**速度**

YOLOE-11l 每幀約 0.30 s，YOLOv8x-seg 約 0.51 s。之前的 0.75 s / 1.7 s 是在另一台機器上量的，絕對值不能直接比，但 YOLOE 都比較快。

**標註對照圖**（12/9，每 12 秒取一幀，共 22 幀；綠框 ≥ 0.25 會保留，黃框 0.10–0.25 會被濾掉）

YOLOE-11l：

![YOLOE-11l 預測試標註](images/yoloe_pretest_yoloe.jpg)

YOLOv8x-seg（COCO）：圖中的 car、person、umbrella 等誤判不在 `detect.py` 的類別對照表（chair、dining table、tv、traffic cone）裡，不會變成路標。

![YOLOv8x-seg 預測試標註](images/yoloe_pretest_yolov8x.jpg)

### 12/10 傍晚飛行

資料：`flight1210.mov`（2704×1756、60 fps、7 分 36 秒，傍晚、天色比 12/9 亮）。相機畫面裁出 518×386，比 12/9 小；共 228 幀。場上有三角錐、木椅、藍色電競椅、辦公椅，沒有塑膠凳。

**三角錐（YOLOE-11l；YOLOv8x-seg 依然認不出來）**

228 幀中，有 103 幀至少一個三角錐的信心值 ≥ 0.25（以 386 px 高的畫面計）：

| 三角錐框高 | 偵測數 | 信心值中位數 | ≥ 0.25 |
| --- | --- | --- | --- |
| ≥ 55 px（近） | 108 | 0.39（最高 0.90） | 81 |
| 28–55 px | 85 | 0.18 | 27 |
| < 28 px（遠） | 69 | 0.11 | 13 |

- 近距離清楚時約 0.4–0.88。
- 中遠距離跟 12/9 一樣不穩定，天色較亮也沒有明顯改善。
- 被木椅擋住一部分的三角錐常漏掉。

**椅子**

| | 有椅子 ≥ 0.25 的幀數 | 信心值中位數 |
| --- | --- | --- |
| YOLOE-11l | 101 | 0.51 |
| YOLOv8x-seg | 88 | 0.73 |

- 木椅：兩者都認得。YOLOv8x 信心值較高（0.84–0.94），YOLOE 約 0.48–0.81。YOLOv8x 偶爾把木椅認成 bench，那幀就不會變成路標。
- 白色辦公椅逆光或晃動模糊時，兩者都漏掉；藍色電競椅、深色辦公椅兩者都認得。
- 抽查 23 幀的標註圖，沒看到 YOLOE 把其他東西誤認成三角錐或椅子。

**速度**：YOLOE-11l 每幀約 0.31 s，YOLOv8x-seg 約 0.51 s，與 12/9 一致。

**標註對照圖**（12/10，每 20 秒取一幀，共 23 幀；綠框 ≥ 0.25 會保留，黃框 0.10–0.25 會被濾掉）

YOLOE-11l：

![YOLOE-11l 12/10 預測試標註](images/yoloe_pretest1210_yoloe.jpg)

YOLOv8x-seg（COCO）：

![YOLOv8x-seg 12/10 預測試標註](images/yoloe_pretest1210_yolov8x.jpg)

### 小結

兩次結果一致：YOLOE 能讓近處三角錐變成路標，這是 COCO 模型做不到的；中遠處三角錐的信心值仍低且不穩定。椅子方面，YOLOE 的信心值比 YOLOv8x 低一些，塑膠凳大多認不出來。

晚上要另外在 Jetson 上接相機實測：遠處三角錐和塑膠凳的結果，在原始解析度下可能會比較好。
