"""按原始机位分组，生成 5% 至 100% 红框可见区域并微调 YOLOv8n。"""
import argparse
import json
import random
import tempfile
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


def variant(image, box, side, clipped, fraction, rng, corner=0):
    x, y, r, b = box
    scale = rng.uniform(0.83, min(1.10, (H-24)/(b-y), (W-36)/(r-x)))
    w, h = round((r-x)*scale), round((b-y)*scale)
    left, top = rng.randint(18, W-w-18), rng.randint(12, H-h-12)
    # 角落出画时，先标记上下方向，车移回后再处理左右方向。
    if corner:
        fraction = fraction ** .5
        width = round(w * fraction)
        left = width-w if corner == 3 else W-width
    visible = round((h if side in (1, 2) else w) * fraction)
    if clipped:
        if side == 1: top = visible-h
        if side == 2: top = H-visible
        if side == 3: left = visible-w
        if side == 4: left = W-visible
    # 从框外取地面，避免将红边放大后重复贴到背景。
    if x > 80:
        patch = (0, 105, x-10, 245)
    elif r < W-10:
        patch = (r+10, 105, W, 245)
    else:
        patch = (x+w//3, y+h//3, x+2*w//3, y+2*h//3)
    floor = image.crop(patch).resize((W, H))
    frame = floor.copy()
    frame.paste(image.resize((round(W*scale), round(H*scale))),
                (left-round(x*scale), top-round(y*scale)))
    rect = [left, top, left+w, top+h]
    if side and not clipped:
        cover = [max(0, left-20), max(0, top-20), min(W, left+w+20), min(H, top+h+20)]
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
    parser.add_argument("--epochs", type=int, default=20)
    parser.add_argument("--extra", type=Path, help="额外实拍清单，source 相对于 work，label 为缺边类别")
    parser.add_argument("--prepare-only", action="store_true")
    args = parser.parse_args()
    work = args.work.resolve()
    root = work / "drop-range-data"
    # 更换实拍清单后，上一轮多出的图片不能混入本轮训练。
    if root.exists():
        root = Path(tempfile.mkdtemp(prefix="drop-range-data-", dir=work))
    print(f"Dataset: {root}")
    rng = random.Random(230)
    for split in ("train", "val"):
        for kind in ("images", "labels"):
            (root / kind / split).mkdir(parents=True, exist_ok=True)
    records = json.loads((work / "drop-zone-data/manifest.json").read_text())
    if args.extra:
        records.extend(json.loads(args.extra.read_text(encoding="utf-8")))
    sources = {"train": [], "val": []}
    for item in records:
        split, name, box = item["split"], item["name"], item["box"]
        frame = Image.open(work / item["source"]).convert("RGB")
        label = item.get("label", 0)
        save(root, split, name, frame, label, box)
        if box and not label and item.get("augment", True):
            sources[split].append((frame, box))

    for split, views in sources.items():
        for i in range(len(views)):
            frame, box = views[i]
            view, visible = variant(frame, box, 0, False, 1, rng)
            save(root, split, f"full-{i}", view, 0, visible)
        # 分层取样，保证上下左右各自覆盖细红带、半框和接近完整的框。
        levels = list(range(5, 100, 5))
        if split == "train":
            levels += [5, 7, 10, 12, 15, 20, 30, 55, 75]
        for side in range(1, 5):
            for i, percent in enumerate(levels):
                for clipped in (True, False):
                    frame, box = rng.choice(views)
                    view, visible = variant(frame, box, side, clipped, percent/100, rng)
                    kind = "crop" if clipped else "cover"
                    save(root, split, f"{NAMES[side]}-{kind}-{percent:03d}-{i}", view, side, visible)
        for side in (1, 2):
            for corner in (3, 4):
                for percent in (5, 10, 15, 25, 40, 60, 80):
                    frame, box = rng.choice(views)
                    view, visible = variant(frame, box, side, True, percent/100, rng, corner)
                    save(root, split, f"{NAMES[side]}-corner-{percent:03d}-{corner}", view, side, visible)
    yaml = root / "data.yaml"
    yaml.write_text(f"path: {json.dumps(root.as_posix())}\ntrain: images/train\nval: images/val\n"
                    f"names: {json.dumps(NAMES)}\n")
    if args.prepare_only:
        return
    model = YOLO(work / "runs/drop-visibility/weights/best.pt")
    model.train(data=str(yaml), project=str(work / "runs"), name="drop-range", imgsz=320,
                epochs=args.epochs, batch=12, workers=0, seed=230, optimizer="AdamW",
                lr0=.001, mosaic=0, fliplr=0, flipud=0, degrees=0, scale=0, translate=0,
                hsv_h=.008, hsv_s=.25, hsv_v=.25, amp=False, plots=False)
    YOLO(model.trainer.best).export(format="onnx", imgsz=320, opset=13, simplify=False)


if __name__ == "__main__":
    main()
