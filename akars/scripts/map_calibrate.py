import argparse
import csv
import json
import math
import statistics
from pathlib import Path


def rows(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            values = {name: float(value) for name, value in row.items()}
            if not all(math.isfinite(value) for value in values.values()):
                raise ValueError("nonfinite calibration sample")
            yield values


def wheels(samples, ppr):
    straight = [row for row in samples if abs(row["distance_mm"]) >= 300 and abs(row["angle_deg"]) <= 1]
    turns = [row for row in samples if abs(row["angle_deg"]) >= 60 and abs(row["distance_mm"]) <= 5]
    if len(straight) < 3 or len(turns) < 3 or ppr <= 0:
        raise ValueError("need three or more straight samples and three or more turns")
    for group, key in ((straight, "distance_mm"), (turns, "angle_deg")):
        if not min(row[key] for row in group) < 0 < max(row[key] for row in group):
            raise ValueError(f"need both directions for {key}")
    factors = []
    for key in ("left_ticks", "right_ticks"):
        if any(row[key] == 0 for row in straight):
            raise ValueError("a wheel counter did not change")
        estimates = [row["distance_mm"] / row[key] for row in straight]
        factor = statistics.median(estimates)
        if not factor or any(abs(value / factor - 1) > 0.08 for value in estimates):
            raise ValueError(f"inconsistent {key} scale or direction")
        factors.append(factor)
    left, right = factors
    bases = [(row["right_ticks"] * right - row["left_ticks"] * left) / math.radians(row["angle_deg"]) for row in turns]
    base = statistics.median(bases)
    if not 30 <= base <= 600 or any(abs(value / base - 1) > 0.08 for value in bases):
        raise ValueError("check rotation sign and wheel slip")
    scale = (abs(left) + abs(right)) / 2
    return {"chassis": {"wheel_diameter_mm": scale * ppr / math.pi, "wheel_base_mm": base,
                        "encoder_left_sign": 1 if left > 0 else -1, "encoder_right_sign": 1 if right > 0 else -1},
            "localization": {"left_scale": abs(left) / scale, "right_scale": abs(right) / scale},
            "motor": {"ppr": ppr}}


def camera_intrinsics(images, cols, rows_count, square):
    import cv2
    import numpy as np
    grid = np.zeros((cols * rows_count, 3), np.float32)
    grid[:, :2] = np.mgrid[0:cols, 0:rows_count].T.reshape(-1, 2) * square
    corners = []
    size = None
    for path in images:
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None or (size and image.shape[::-1] != size):
            raise ValueError(f"bad image or inconsistent resolution: {path}")
        size = image.shape[::-1]
        found, points = cv2.findChessboardCornersSB(image, (cols, rows_count))
        if found:
            corners.append(points)
    if len(corners) < 8:
        raise ValueError("need at least eight readable, varied chessboard views")
    rms, matrix, distortion, _, _ = cv2.calibrateCamera([grid] * len(corners), corners, size, None, None)
    if not math.isfinite(rms) or rms > 1.5:
        raise ValueError(f"poor camera reprojection RMS {rms:.3f}px")
    print(f"camera views={len(corners)} reprojection_rms={rms:.3f}px")
    return {"image_width": float(size[0]), "image_height": float(size[1]), "fx": float(matrix[0, 0]),
            "fy": float(matrix[1, 1]), "cx": float(matrix[0, 2]), "cy": float(matrix[1, 2]),
            "distortion": distortion.ravel()[:5].tolist()}


def ground(samples, params):
    import cv2
    import numpy as np
    if len(samples) < 9:
        raise ValueError("need at least nine non-collinear ground samples")
    matrix = np.array([[params["fx"], 0., params["cx"]], [0., params["fy"], params["cy"]], [0., 0., 1.]])
    pixels = np.array([[entry["u"], entry["v"]] for entry in samples], np.float64)
    pixels = cv2.undistortPoints(pixels.reshape(-1, 1, 2), matrix, np.array(params["distortion"], np.float64), P=matrix)
    yaw = math.radians(params["yaw_deg"])
    points = np.array([[entry["forward_mm"] - params["forward_mm"], entry["left_mm"] - params["left_mm"]] for entry in samples])
    projected = points @ np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    transform, inliers = cv2.findHomography(pixels, projected, cv2.RANSAC, 35.)
    if transform is None or not np.isfinite(transform).all() or inliers.mean() < 0.85:
        raise ValueError("ground projection rejected, check pixel and axle coordinates")
    predicted = cv2.perspectiveTransform(pixels, transform).reshape(-1, 2)
    errors = np.linalg.norm(predicted - projected, axis=1)
    print(f"ground inliers={inliers.sum()}/{len(samples)} median_error_mm={np.median(errors):.1f}")
    return transform.ravel().tolist()


def render(template, sections):
    current = None
    output = []
    seen = set()
    for line in template.splitlines():
        if line.startswith("["):
            current = line.strip("[] ")
        key = line.partition("=")[0].strip()
        if key in sections.get(current, {}):
            line = f"{key} = {json.dumps(sections[current][key], allow_nan=False)}"
            seen.add((current, key))
        output.append(line)
    expected = {(name, key) for name, entries in sections.items() for key in entries}
    if seen != expected:
        raise ValueError(f"missing keys in template {expected - seen}")
    return "\n".join(output) + "\n"


def main():
    parser = argparse.ArgumentParser(description="Fit AKA-00 wheel and ground measurements without enabling motion")
    parser.add_argument("--wheels", type=Path, required=True)
    parser.add_argument("--ground", type=Path, required=True)
    parser.add_argument("--camera", type=Path, required=True)
    parser.add_argument("--boards", type=Path)
    parser.add_argument("--cols", type=int, default=9)
    parser.add_argument("--rows", type=int, default=6)
    parser.add_argument("--square-mm", type=float, default=20.)
    parser.add_argument("--ppr", type=int, default=4680)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    sections = wheels(list(rows(args.wheels)), args.ppr)
    camera = json.loads(args.camera.read_text(encoding="utf-8-sig"))
    if args.boards:
        camera.update(camera_intrinsics(sorted(args.boards.glob("*.jpg")), args.cols, args.rows, args.square_mm))
    required = {"fx", "fy", "cx", "cy", "distortion", "height_mm", "pitch_deg", "yaw_deg", "left_mm", "forward_mm", "ball_diameter_mm",
                "bucket_diameter_mm", "bucket_height_mm", "deposit_rim_mm", "claw_mask", "image_width", "image_height"}
    if not required.issubset(camera):
        raise ValueError(f"missing measured camera inputs {required - camera.keys()}")
    if len(camera["distortion"]) != 5 or len(camera["claw_mask"]) != 4 or min(camera["fx"], camera["fy"]) <= 0:
        raise ValueError("invalid intrinsic parameters or claw mask")
    camera["ground_h"] = ground(list(rows(args.ground)), camera)
    camera["calibrated"] = False
    sections["camera"] = camera
    sections["localization"]["calibrated"] = False
    root = Path(__file__).resolve().parents[1] / "profiles"
    args.out.mkdir(parents=True, exist_ok=True)
    if any((args.out / name).exists() for name in ("04-map-observe.toml", "05-map-smart.toml")):
        raise FileExistsError("choose a fresh output directory to preserve existing profiles")
    for name in ("04-map-observe.toml", "05-map-smart.toml"):
        text = render((root / name).read_text(encoding="utf-8"), sections)
        with (args.out / name).open("x", encoding="utf-8", newline="\n") as stream:
            stream.write(text)
    print("Fitted profiles written with calibration flags off. Validate on held-out measurements before enabling smart control.")


if __name__ == "__main__":
    main()
