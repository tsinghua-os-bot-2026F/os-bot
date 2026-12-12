"""Prepare YOLO images/labels from source/<capture-batch>/{name.jpg,name.txt}."""

import argparse
import hashlib
import json
import math
import random
import shutil
from pathlib import Path


def labels(path):
    rows = []
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        category, *coords = line.split()
        values = list(map(float, coords))
        if (
            category not in ("0", "1")
            or len(values) != 4
            or not all(math.isfinite(v) for v in values)
        ):
            raise ValueError(f"invalid annotation in {path}")
        x, y, w, h = values
        if (
            min(w, h) <= 0
            or min(x - w / 2, y - h / 2) < -0.00001
            or max(x + w / 2, y + h / 2) > 1.00001
        ):
            raise ValueError(f"box extends outside image in {path}")
        rows.append((int(category), *values))
    return rows


def prepare(source, output, seed=42):
    from PIL import Image

    groups = {}
    seen = set()
    for image in sorted(
        p
        for p in source.glob("*/*")
        if p.is_file() and p.suffix.lower() in {".jpg", ".jpeg"}
    ):
        with Image.open(image) as frame:
            w, h = frame.size
            if w < 320 or h < 240 or w % 2 != 0 or h % 2 != 0:
                raise ValueError(f"{image} has unsupported dimensions {w}x{h}")
        digest = hashlib.sha256(image.read_bytes()).digest()
        if digest in seen:
            raise ValueError(f"duplicate frame {image}")
        seen.add(digest)
        groups.setdefault(image.parent.name, []).append(
            (image, labels(image.with_suffix(".txt")))
        )
    if len(seen) < 200 or len(groups) < 2:
        raise ValueError(
            f"need at least 200 real frames in multiple capture batches, found {len(seen)} in {len(groups)}"
        )
    randomizer = random.Random(seed)
    names = list(groups)
    best = None
    for _ in range(500):
        randomizer.shuffle(names)
        count = 0
        for index, name in enumerate(names[:-1], start=1):
            count += len(groups[name])
            error = abs(count - len(seen) * 0.2)
            if len(seen) - count < 100 or (best and error >= best[0]):
                continue
            validation = set(names[:index])

            def coverage(split):
                return {
                    cls
                    for name in split
                    for _, rows in groups[name]
                    for cls in ([row[0] for row in rows] or [-1])
                }

            if coverage(validation) == {-1, 0, 1} and coverage(
                set(names) - validation
            ) == {-1, 0, 1}:
                best = error, validation
    if best is None:
        raise ValueError(
            "could not split batches with >=100 train frames and ball/bucket/negative coverage in both splits"
        )
    if output.exists():
        raise ValueError(f"choose a new output directory: {output}")
    output.mkdir(parents=True)
    calibration = []
    train_count = 0
    for name, items in sorted(groups.items()):
        split = "val" if name in best[1] else "train"
        bucket = []
        for image, _ in items:
            target = output / "images" / split / name / image.name
            label = output / "labels" / split / name / image.with_suffix(".txt").name
            for path in (target, label):
                path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(image, target)
            shutil.copyfile(image.with_suffix(".txt"), label)
            bucket.append(target)
        if split == "train":
            train_count += len(bucket)
            randomizer.shuffle(bucket)
            calibration.append(bucket)
    calib_dir = output / "calib"
    calib_dir.mkdir()
    calib_count = min(120, train_count)
    for index in range(calib_count):
        calibration = [pool for pool in calibration if pool]
        pool = calibration.pop(0)
        image = pool.pop()
        shutil.copyfile(image, calib_dir / f"{index:03d}.jpg")
        calibration.append(pool)
    (output / "data.yaml").write_text(
        "path: "
        + json.dumps(str(output.resolve()))
        + "\ntrain: images/train\nval: images/val\nnames: [tennis_ball, bucket]\n"
    )
    (output / "split.json").write_text(
        json.dumps(
            {name: ("val" if name in best[1] else "train") for name in groups}, indent=2
        )
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    prepare(args.source, args.output)
