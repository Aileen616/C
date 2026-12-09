"""Extract the reviewed frames listed in trial_frames.json into a YOLO dataset."""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

import av


ROOT = Path(__file__).resolve().parents[2]
MANIFEST = Path(__file__).with_name("trial_frames.json")


def yolo_label(box, width, height):
    if box is None:
        return ""
    x1, y1, x2, y2 = box
    if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
        raise ValueError(f"Box {box} is outside a {width}x{height} frame")
    center_x, center_y = (x1 + x2) / (2 * width), (y1 + y2) / (2 * height)
    return f"0 {center_x:.7f} {center_y:.7f} {(x2-x1)/width:.7f} {(y2-y1)/height:.7f}\n"


def extract_recording(path, annotations):
    with av.open(str(path)) as video:
        stream = video.streams.video[0]
        frames = iter(video.decode(stream))
        frame = next(frames)
        for seconds, box in annotations:
            while frame.time is None or frame.time < seconds - 1e-7:
                frame = next(frames, None)
                if frame is None:
                    raise ValueError(f"{path.name} ends before {seconds:.3f}s")
            if not math.isclose(frame.time, seconds, abs_tol=0.002):
                raise ValueError(f"{path.name}: expected frame at {seconds:.3f}s, got {frame.time:.3f}s")
            yield seconds, box, frame.to_image().convert("RGB")


def prepare(source, output):
    recordings = json.loads(MANIFEST.read_text(encoding="utf-8"))
    if output.exists():
        raise ValueError(f"Dataset directory already exists: {output}. Choose a new --output.")
    source_names, hashes, samples = set(), set(), []
    counts = Counter()
    for recording in recordings:
        relative_path = recording["file"]
        split = recording["split"]
        annotations = recording["frames"]
        if split not in {"train", "val"} or relative_path in source_names:
            raise ValueError(f"Invalid split or repeated recording: {relative_path}")
        source_names.add(relative_path)
        if not all(a[0] < b[0] for a, b in zip(annotations, annotations[1:])):
            raise ValueError(f"Timestamps must increase in {relative_path}")
        path = source / relative_path
        for seconds, box, image in extract_recording(path, annotations):
            fingerprint = hashlib.sha256(image.tobytes()).digest()
            if fingerprint in hashes:
                continue
            hashes.add(fingerprint)
            label = yolo_label(box, *image.size)
            name = f"{path.stem}-{round(seconds * 1000):06d}"
            samples.append((split, name, image, label))
            counts[split, "positive" if box is not None else "negative"] += 1

    if any(not counts[split, kind] for split in ("train", "val") for kind in ("positive", "negative")):
        raise ValueError("Both splits require positive and negative frames")
    for split in ("train", "val"):
        for kind in ("images", "labels"):
            (output / kind / split).mkdir(parents=True)
        print(f"{split}: {counts[split, 'positive']} positive, {counts[split, 'negative']} negative")
    for split, name, image, label in samples:
        image.save(output / "images" / split / f"{name}.jpg", quality=95)
        (output / "labels" / split / f"{name}.txt").write_text(label, encoding="utf-8")
    config = output / "data.yaml"
    config.write_text(
        f"path: {json.dumps(output.as_posix(), ensure_ascii=False)}\n"
        "train: images/train\nval: images/val\nnames:\n  0: block_top\n",
        encoding="utf-8",
    )
    print(config)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=ROOT / "build" / "telemetry")
    parser.add_argument("--output", type=Path, default=ROOT / "build" / "k230-yolo" / "trial-data")
    args = parser.parse_args()
    prepare(args.source.resolve(), args.output.resolve())
