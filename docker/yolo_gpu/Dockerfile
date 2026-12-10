# Jetson (JetPack 6 / L4T r36.4) GPU YOLO server. See docker/yolo_gpu.sh.
# Base image ships CUDA 12.6, cuDNN, CUDA-enabled torch 2.4.0 and OpenCV.
FROM dustynv/l4t-pytorch:r36.4.0

# The base image points pip at a Jetson mirror; use PyPI for the pure-Python
# packages. --no-deps keeps the CUDA torch/torchvision/OpenCV from the base.
ENV PIP_INDEX_URL=https://pypi.org/simple \
    PIP_TRUSTED_HOST=

# ultralytics 8.4.231 (was 8.0.38) runs both yolov8x-seg.pt and YOLOE-seg models.
# YOLOE models made by scripts/make_yoloe_model.py have the class names baked in
# and need no CLIP here. Only yolo_server.py --classes needs the text encoder:
# build with --build-arg WITH_CLIP=1 (pulls git+ultralytics/CLIP, ftfy, regex;
# untested on arm64, and the first run downloads mobileclip_blt.ts, ~570 MB).
# Risk on arm64 / Python 3.10: polars must have an aarch64 wheel (it does on
# PyPI); if pip falls back to a source build, pin an older polars.
ARG WITH_CLIP=0
RUN pip3 install --no-cache-dir --no-deps 'ultralytics==8.4.231' \
    && pip3 install --no-cache-dir 'ultralytics-thop>=2.2.4' 'polars>=0.20.0' 'psutil' 'pillow' 'requests' \
       'pyyaml' 'tqdm' 'pandas' 'matplotlib' 'scipy' \
    && if [ "$WITH_CLIP" = "1" ]; then pip3 install --no-cache-dir ftfy regex \
         && pip3 install --no-cache-dir --no-deps 'git+https://github.com/ultralytics/CLIP.git'; fi \
    && python3 -c "import torch, ultralytics; from ultralytics import YOLO; print('ultralytics', ultralytics.__version__, 'torch', torch.__version__)"

COPY yolo_server.py /opt/yolo_server.py
EXPOSE 8765
CMD ["python3", "/opt/yolo_server.py"]
