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

用 12/9 飛行的螢幕翻拍影片截圖（畫質差），YOLOE-11l：

- 1.5–4 m 內的三角錐信心值 0.7–0.8；COCO 模型完全認不出三角錐。
- 遠處小三角錐不穩定（0.18–0.30）。
- 辦公椅認得出來；藍色塑膠凳信心值偏低，會被 0.2–0.25 的門檻濾掉。
- CPU 每幀約 0.75 s（YOLOv8x-seg 約 1.7 s）。
