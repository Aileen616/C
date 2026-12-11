"""从原始红框采集分组生成完整、单边出画和遮挡样本，微调 320px YOLOv8n。"""
import argparse
import json
import random
from pathlib import Path

from PIL import Image, ImageEnhance
from ultralytics import YOLO


NAMES = ["full", "missing_top", "missing_bottom", "missing_left", "missing_right"]
W, H = 640, 480


def save(root, split, name, frame, label=None, box=None):
    square = Image.new("RGB", (W, W), (128, 128, 128))
    square.paste(frame)
    square.save(root / "images" / split / (name + ".jpg"), quality=94)
    target = ""
    if box:
        x, y, r, b = box
        target = f"{label} {(x+r)/(2*W):.6f} {(y+b)/(2*W):.6f} {(r-x)/W:.6f} {(b-y)/W:.6f}\n"
    (root / "labels" / split / (name + ".txt")).write_text(target)


def variant(image, box, side, clipped, rng):
    x, y, r, b = box
    scale = rng.uniform(0.73, 1.10)
    w, h = round((r-x)*scale), round((b-y)*scale)
    left, top = rng.randint(18, W-w-18), rng.randint(12, H-h-12)
    fraction = rng.uniform(.44, .78) if clipped else rng.uniform(.48, .90)
    visible = round((h if side in (1, 2) else w) * fraction)
    if clipped:
        if side == 1: top = visible-h
        if side == 2: top = H-visible
        if side == 3: left = visible-w
        if side == 4: left = W-visible
    # Extend the floor around the translated camera view with real floor texture.
    floor = image.crop((36, 105, 147, 245)).resize((W, H))
    frame = floor.copy()
    frame.paste(image.resize((round(W*scale), round(H*scale))),
                (left-round(x*scale), top-round(y*scale)))
    rect = [left, top, left+w, top+h]
    if side and not clipped:
        cover = [left-12, top-12, left+w+12, top+h+12]
        if side == 1: rect[1] = cover[3] = top+h-visible
        if side == 2: rect[3] = cover[1] = top+visible
        if side == 3: rect[0] = cover[2] = left+w-visible
        if side == 4: rect[2] = cover[0] = left+visible
        patch = floor.crop(tuple(cover))
        frame.paste(ImageEnhance.Brightness(patch).enhance(rng.uniform(.35, 1.35)), cover[:2])
    return frame, (max(0, rect[0]), max(0, rect[1]), min(W, rect[2]), min(H, rect[3]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path, help="包含 drop-zone-data/manifest.json 和原始采集的目录")
    parser.add_argument("--epochs", type=int, default=36)
    args = parser.parse_args()
    work = args.work.resolve()
    root = work / "drop-visibility-data"
    rng = random.Random(230)
    for split in ("train", "val"):
        for kind in ("images", "labels"):
            (root / kind / split).mkdir(parents=True, exist_ok=True)
    records = json.loads((work / "drop-zone-data/manifest.json").read_text())
    for item in records:
        split, name, box = item["split"], item["name"], item["box"]
        frame = Image.open(work / item["source"]).convert("RGB")
        save(root, split, name, frame, 0, box)
        if not box:
            continue
        for side in range(5):
            for clipped in ([False, True] if side else [False]):
                view, visible = variant(frame, box, side, clipped, rng)
                save(root, split, f"{name}-{NAMES[side]}-{'crop' if clipped else 'cover'}",
                     view, side, visible)
    yaml = root / "data.yaml"
    yaml.write_text(f"path: {json.dumps(root.as_posix())}\ntrain: images/train\nval: images/val\n"
                    f"names: {json.dumps(NAMES)}\n")
    model = YOLO(work / "runs/drop-zone-320/weights/best.pt")
    model.train(data=str(yaml), project=str(work / "runs"), name="drop-visibility", imgsz=320,
                epochs=args.epochs, batch=12, workers=0, seed=230, optimizer="AdamW",
                lr0=.0015, mosaic=0, fliplr=0, flipud=0, degrees=3, scale=.04, translate=.015,
                hsv_h=.008, hsv_s=.25, hsv_v=.25, amp=False, plots=False)
    YOLO(model.trainer.best).export(format="onnx", imgsz=320, opset=13, simplify=False)


if __name__ == "__main__":
    main()
