"""Compile the 320×320 YOLOv8 ONNX model for CanMV nncase 2.9.0."""

import argparse
from pathlib import Path

import nncase
import numpy as np
from PIL import Image


SIZE = 320
INPUT_SHAPE = [1, 3, SIZE, SIZE]


def calibration_tensor(path):
    with Image.open(path) as source:
        image = source.convert("RGB")
    # Match the CanMV YOLOv8 video preprocessing, including the pad color.
    scale = SIZE / max(image.size)
    width, height = (int(dimension * scale) for dimension in image.size)
    padded = Image.new("RGB", (SIZE, SIZE), (128, 128, 128))
    padded.paste(image.resize((width, height), Image.Resampling.BILINEAR), (0, 0))
    chw = np.asarray(padded, dtype=np.uint8).transpose(2, 0, 1)
    return [np.ascontiguousarray(chw[np.newaxis, ...])]


def compile_model(model, calibration, output):
    images = sorted(path for path in calibration.iterdir() if path.suffix.lower() in {".jpg", ".jpeg", ".png"})
    if not images:
        raise ValueError(f"No calibration images in {calibration}")
    options = nncase.CompileOptions()
    options.target = "k230"
    options.preprocess = True
    options.input_shape = INPUT_SHAPE
    options.input_type = "uint8"
    options.input_range = [0, 1]
    options.input_layout = "NCHW"
    options.swapRB = False
    options.mean = [0, 0, 0]
    options.std = [1, 1, 1]
    compiler = nncase.Compiler(options)
    compiler.import_onnx(model.read_bytes(), nncase.ImportOptions())

    ptq = nncase.PTQTensorOptions()
    ptq.samples_count = len(images)
    ptq.calibrate_method = "NoClip"
    ptq.quant_type = "uint8"
    ptq.w_quant_type = "int16"
    ptq.set_tensor_data([calibration_tensor(path) for path in images])
    compiler.use_ptq(ptq)
    compiler.compile()
    output.write_bytes(compiler.gencode_tobytes())
    print(f"Compiled {output} using {len(images)} calibration images")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("calibration", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    compile_model(args.model, args.calibration, args.output)
