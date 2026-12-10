#!/usr/bin/env python3
"""Bake a fixed vocabulary into a YOLOE segmentation model.

Run once on any machine with a recent ultralytics and internet (a laptop is
fine): it downloads the YOLOE weights and the MobileCLIP text encoder
(~570 MB), embeds the class names, and saves a .pt that loads with plain
YOLO(...) and needs no CLIP at run time. Copy the result into
src/kr_3d_active_ms_slam/semantic_detection/rgb_sem_segmentation/models/.

  pip install -U ultralytics "git+https://github.com/ultralytics/CLIP.git"
  python3 scripts/make_yoloe_model.py                       # defaults below
  python3 scripts/make_yoloe_model.py --base yoloe-11s-seg.pt --out yoloe-11s-seg-activeslam.pt

Class order matters only for names; detect.py maps class *names* to labels
(chair=1, dining table=2, tv=3, traffic cone=4).
"""
import argparse

from ultralytics import YOLOE

DEFAULT_CLASSES = "chair,dining table,tv,traffic cone"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default="yoloe-11l-seg.pt", help="YOLOE seg weights (auto-downloaded)")
    ap.add_argument("--classes", default=DEFAULT_CLASSES, help="comma-separated class names")
    ap.add_argument("--out", default="yoloe-11l-seg-activeslam.pt")
    args = ap.parse_args()

    names = [c.strip() for c in args.classes.split(",") if c.strip()]
    model = YOLOE(args.base)
    model.set_classes(names, model.get_text_pe(names))
    model.save(args.out)
    print(f"Saved {args.out} with classes {model.names}")


if __name__ == "__main__":
    main()
