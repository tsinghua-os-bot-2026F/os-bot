"""AKA-00 9x6 board. Inputs use the front edge. Robot coordinates use the axle."""
import csv
import json
import math
from datetime import datetime
from pathlib import Path
import tomllib

import cv2
import numpy as np

import map_calibrate

ROOT = Path(__file__).resolve().parents[1]
SIZE = (640, 360)
BOARD = (9, 6)
VIEWS = [
    "正中，离镜头约 40 cm，纸面正对镜头",
    "移到左上，保留整个棋盘和一圈白边",
    "移到右上，保留整个棋盘和一圈白边",
    "移到左下，保留整个棋盘和一圈白边",
    "移到右下，保留整个棋盘和一圈白边",
    "回到中间，左边缘朝镜头转约 25°",
    "回到中间，右边缘朝镜头转约 25°",
    "回到中间，上边缘朝镜头倾约 25°",
    "回到中间，下边缘朝镜头倾约 25°",
    "移到画面偏左，右边缘朝镜头转约 30°",
    "移到画面偏右，左边缘朝镜头转约 30°",
    "移到画面偏上，下边缘朝镜头倾约 20°",
    "移到画面偏下，上边缘朝镜头倾约 20°",
    "靠近到约 30 cm，棋盘尽量大且完整",
    "退到约 55 cm，纸在画面内顺时针转约 20°",
    "退到约 65 cm，纸在画面内逆时针转约 20°",
]
FIT = [(d, y) for d, side in [(450, 120), (650, 200), (850, 280)] for y in (0, side, -side)]
CHECK = [(550, 150), (550, -150), (1000, 0)]
PLACES = FIT + CHECK
N = len(VIEWS)
TOTAL = N + len(PLACES)
PROFILES = ("06-p0.toml", "07-p1.toml")


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def save_json(path, obj):
    new = path.with_suffix(".part")
    new.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    new.replace(path)


def save_png(path, image):
    ok, data = cv2.imencode(".png", image)
    if not ok:
        raise ValueError("无法编码照片")
    path.write_bytes(data.tobytes())


def settings(line, bottom):
    if not 88 <= line <= 106 or not 48 <= bottom <= 62:
        raise ValueError("请复核标尺与纸底到下排内角点的距离，单位为毫米。建议按实际大小重新打印。")
    profiles = {name: (ROOT / "profiles" / name).read_text(encoding="utf-8-sig") for name in PROFILES}
    current = [tomllib.loads(p)["camera"] for p in profiles.values()]
    ref = read_json(ROOT / "calibration/aka00-20261213.json")["measured"]
    if current[0] != current[1] or any(current[0][k] != v for k, v in ref["camera"].items()):
        raise ValueError("两档相机参数或安装尺寸已变化，请先复核相机位置。")
    return dict(line_mm=line, square_mm=line / 5., bottom_mm=bottom, camera=current[0],
                front_mm=ref["front_edge_forward_mm"], profiles=profiles)


def detect(gray):
    if gray.shape != SIZE[::-1]:
        raise ValueError("需要小车相机 640×360 原图。")
    ok, raw = cv2.findChessboardCornersSB(gray, BOARD, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    pts = raw.reshape(6, 9, 2)
    if pts[-1, :, 1].mean() < pts[0, :, 1].mean():
        pts = pts[::-1]
    if pts[:, -1, 0].mean() < pts[:, 0, 0].mean():
        pts = pts[:, ::-1]
    return np.ascontiguousarray(pts.reshape(-1, 2))


def grid(square):
    x, y = np.mgrid[0:9, 0:6].T.reshape(-1, 2).T
    return np.column_stack((x - 4, y - 5, np.zeros_like(x))).astype(np.float32) * square


def quality(pts, previous, floor):
    if pts is None:
        return "未找到 54 个内角点。请露出整块棋盘，避免反光。"
    p = pts.reshape(6, 9, 2)
    dx, dy = np.diff(p, axis=1), np.diff(p, axis=0)
    if min(np.linalg.norm(a, axis=2).min() for a in (dx, dy)) < 6:
        return "格子太小或倾斜过多，请靠近或转回一些。"
    if dx[:, :, 0].min() <= 0 or dy[:, :, 1].min() <= 0:
        return "请横放，标题朝上。"
    outer = np.array([p[0, 0] - dx[0, 0] - dy[0, 0], p[0, -1] + dx[0, -1] - dy[0, -1],
                      p[-1, 0] - dx[-1, 0] + dy[-1, 0], p[-1, -1] + dx[-1, -1] + dy[-1, -1]])
    if np.any(outer < 3) or np.any(outer > np.array(SIZE) - 4):
        return "棋盘太靠边，请稍往画面里移，四周保留白边。"
    if floor and abs(np.degrees(np.arctan2(dx[:, :, 1].mean(), dx[:, :, 0].mean()))) > 9:
        return "请让纸底贴地，棋盘横向保持水平。"
    for ref in previous:
        delta = pts - ref
        # Rotating the board about its centre may barely move its centroid.
        shift = np.linalg.norm(delta.mean(axis=0))
        shape_change = np.linalg.norm(delta.std(axis=0))
        if shift < (5 if floor else 12) and shape_change < (1.5 if floor else 2.5):
            return "与已存照片重复，请按当前提示换位置或角度。"
    return ""


def matrix(camera):
    return np.array([[camera["fx"], 0., camera["cx"]], [0., camera["fy"], camera["cy"]], [0., 0., 1.]])


def undistort(points, camera):
    k = matrix(camera)
    return cv2.undistortPoints(np.asarray(points, np.float64).reshape(-1, 1, 2), k,
                               np.array(camera["distortion"]), P=k).reshape(-1, 2)


def project(h, pts):
    hom = np.column_stack([pts, np.ones(len(pts))]) @ np.asarray(h).reshape(3, 3).T
    if not np.isfinite(hom).all() or np.any(abs(hom[:, 2]) < 1e-8):
        raise ValueError("投影退化，请重新核对标定板姿态。")
    return hom[:, :2] / hom[:, 2:]


def fit_lens(views, setup):
    if len(views) != N:
        raise ValueError("内参照片数量不足。")
    all_pts = np.vstack(views)
    if np.any(np.ptp(all_pts, axis=0) < [405, 210]):
        raise ValueError("棋盘覆盖不足，请重拍四个角落，尽量贴近画面边缘。")
    obj = grid(setup["square_mm"])
    # With 640x360 wide-angle images, constrain k2/k3 to avoid collinear high-order edge divergence.
    rms, k, d, rv, tv = cv2.calibrateCamera([obj] * N, views, SIZE, None, None,
                                            flags=cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_K2)
    errors = []
    for pts, r, t in zip(views, rv, tv):
        predicted = cv2.projectPoints(obj, r, t, k, d)[0].reshape(-1, 2)
        errors.append(float(np.sqrt(np.mean(((pts - predicted) ** 2).sum(axis=1)))))
    fx, fy, cx, cy = map(float, (k[0, 0], k[1, 1], k[0, 2], k[1, 2]))
    if not np.isfinite([rms, *errors, *d.ravel()]).all() or rms > 1.0 or max(errors) > 1.5:
        raise ValueError(f"内参重投影误差偏大，RMS {rms:.2f} px。请重拍第 {np.argmax(errors)+1} 张。")
    if not (230 < fx < 950 and 230 < fy < 950 and .85 < fx / fy < 1.15
            and 210 < cx < 430 and 80 < cy < 280):
        raise ValueError("焦距或主点异常，请重拍倾斜的几张，纸面保持平整。")
    normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rv])
    if np.any(np.ptp(normals[:, :2], axis=0) < .43):
        raise ValueError("纸面倾斜变化不足，请重拍第 6～9 张，分别向左右和上下倾斜。")
    params = dict(image_width=640., image_height=360., fx=fx, fy=fy, cx=cx, cy=cy,
                  distortion=d.ravel().tolist())
    probe = np.mgrid[5:636:30, 5:356:25].T.reshape(-1, 2)
    ideal = (undistort(probe, params) - [cx, cy]) / [fx, fy]
    back = cv2.projectPoints(np.column_stack((ideal, np.ones(len(ideal)))), np.zeros(3), np.zeros(3), k, d)[0]
    if not np.isfinite(back).all() or np.linalg.norm(back.reshape(-1, 2) - probe, axis=1).max() > 2.:
        raise ValueError("边缘去畸变不稳定，请增加四角的清晰视图并检查纸面平整度。")
    return dict(camera=params, rms_px=rms, per_view_rms_px=errors)


def check_place(points, place, setup, lens):
    """Give placement feedback without using holdout predictions to tune the fit."""
    cam = lens["camera"]
    k, dist = matrix(cam), np.asarray(cam["distortion"])
    ok, r, t = cv2.solvePnP(grid(setup["square_mm"]), points, k, dist)
    if not ok:
        return "纸面姿态不明确，请重新摆放。"
    d, y = place
    rot = cv2.Rodrigues(r)[0]
    centre = (t.ravel() + rot[:, 1] * setup["bottom_mm"])
    if abs(centre[2] - d) > .18 * d + 15 or abs(centre[0] + y) > .12 * d + 20:
        return "距离或左右位置可能放错，请核对前沿、中心线和纸底中点。"
    if abs(rot[2, 0]) > .38 or abs(rot[2, 1]) > .38:
        return "纸面有明显倾斜。纸底横边应与车轴平行，板面垂直地面。"
    return ""


def floor_pixel(pts, setup, camera):
    # The last row lies above the floor. Extrapolate in the *undistorted* plane
    # and re-distort once so ground.csv has the raw pixels expected by map_calibrate.
    h, _ = cv2.findHomography(grid(setup["square_mm"])[:, :2], undistort(pts, camera), 0)
    if h is None:
        raise ValueError("无法确定纸底落地点，请重拍。")
    uv = project(h, [[0., setup["bottom_mm"]]])[0]
    k = matrix(camera)
    ray = np.linalg.solve(k, [*uv, 1.])
    raw = cv2.projectPoints(ray[None], np.zeros(3), np.zeros(3), k, np.array(camera["distortion"]))[0]
    u, v = map(float, raw.ravel())
    if not (0 < u < SIZE[0] and 0 < v < SIZE[1]):
        raise ValueError("纸底落地点超出画面，请重新检查摆位。")
    return u, v


def ground_row(pts, place, setup, camera):
    u, v = floor_pixel(pts, setup, camera)
    return dict(u=u, v=v, forward_mm=place[0] + setup["front_mm"], left_mm=place[1])


def predict(rows, camera):
    xy = undistort([[row["u"], row["v"]] for row in rows], camera)
    local = project(camera["ground_h"], xy)
    theta = math.radians(camera["yaw_deg"])
    c, s = math.cos(theta), math.sin(theta)
    return local @ np.array([[c, s], [-s, c]]) + [camera["forward_mm"], camera["left_mm"]]


def fit_floor(views, setup, lens):
    camera = dict(setup["camera"], **lens["camera"])
    # OpenCV world coordinates are right, down, forward, with origin at the axle on the floor.
    # Use all corners to estimate orientation and check the previously measured mount.
    grid3 = grid(setup["square_mm"])
    obj = np.vstack([grid3 + [-side, -setup["bottom_mm"], d + setup["front_mm"]] for d, side in FIT])
    pts = np.vstack(views).astype(np.float64)
    k, dist = matrix(camera), np.array(camera["distortion"])
    ret = cv2.solvePnPGeneric(obj, pts, k, dist, flags=cv2.SOLVEPNP_SQPNP)
    if not ret[1]:
        raise ValueError("无法拟合相机安装角，请核对纸底与地面摆位。")
    best = None
    for rv, tv in zip(ret[1], ret[2]):
        ok, r, t = cv2.solvePnP(obj, pts, k, dist, rv.copy(), tv.copy(), True, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            r, t = rv, tv
        predicted = cv2.projectPoints(obj, r, t, k, dist)[0].reshape(-1, 2)
        errors = np.linalg.norm(predicted - pts, axis=1).reshape(len(FIT), -1).mean(axis=1)
        if np.isfinite(errors).all() and (best is None or float(errors.max()) < best[0]):
            best = (float(errors.max()), r, t, errors)
    if best is None:
        raise ValueError("无法拟合相机安装角，请核对纸底与地面摆位。")
    _, r, t, errors = best
    rot = cv2.Rodrigues(r)[0]
    mount = (-rot.T @ t).ravel()
    camera.update(yaw_deg=math.degrees(math.atan2(-rot[2, 0], rot[2, 2])),
                  pitch_deg=math.degrees(math.asin(rot[2, 1])), calibrated=False)
    measured = [-camera["left_mm"], -camera["height_mm"], camera["forward_mm"]]
    if (not np.isfinite(errors).all() or max(errors) > 13 or
            np.any(abs(mount - measured) > [30., 18., 45.]) or
            abs(camera["yaw_deg"]) > 15 or abs(camera["pitch_deg"]) > 20):
        raise ValueError(f"竖板姿态或量距不一致，请检查安装位置、纸底高度及地面第 {np.argmax(errors)+1} 张。")
    rows = [ground_row(p, place, setup, camera) for p, place in zip(views, FIT)]
    try:
        camera["ground_h"] = map_calibrate.ground(rows, camera)
    except ValueError as err:
        raise ValueError("地面拟合失败，请复核垂直度、纸底到内角点距离和左右摆位。") from err
    diff = predict(rows, camera) - [[row["forward_mm"], row["left_mm"]] for row in rows]
    err = np.linalg.norm(diff, axis=1)
    if not np.isfinite(err).all() or max(err) > 55:
        raise ValueError(f"地面第 {np.argmax(err)+1} 张偏差 {max(err):.0f} mm，请重拍。")
    return dict(camera=camera, train_rows=rows, fit_error_mm=err.tolist(), reprojection_px=errors.tolist(),
                mount_check_mm=dict(forward=mount[2], left=-mount[0], height=-mount[1]))


def validate(views, setup, fitted):
    cam = fitted["camera"]
    rows = [ground_row(p, place, setup, cam) for p, place in zip(views, CHECK)]
    result = []
    for (d, y), row, (x1, y1) in zip(CHECK, rows, predict(rows, cam)):
        x = row["forward_mm"]
        error = math.hypot(x1 - x, y1 - y)
        bearing = math.degrees(math.atan2(y1, x1) - math.atan2(y, x))
        result.append(dict(front_mm=d, left_mm=y, measured_front_mm=x1 - setup["front_mm"],
                           measured_left_mm=y1, error_mm=error, bearing_error_deg=bearing,
                           passed=error <= 80 and abs(bearing) <= 5))
    return result


def save_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def export(folder, setup, lens, fitted, checks):
    passed = len(checks) == len(CHECK) and all(row["passed"] for row in checks)
    save_csv(folder / "ground.csv", fitted["train_rows"])
    save_csv(folder / "validation.csv", checks)
    if passed:
        cam = fitted["camera"]
        save_json(folder / "camera.json", cam)
        for name, template in setup["profiles"].items():
            text = map_calibrate.render(template, {"camera": cam})
            if tomllib.loads(text)["camera"] != cam:
                raise ValueError("配置输出校验失败。")
            (folder / name).write_text(text, encoding="utf-8", newline="\n")
    save_json(folder / "report.json", dict(passed=passed, lens=lens, floor=fitted, validation=checks))
    return passed


class Session:
    """Only saved samples take part in a fit. A retake keeps previous files."""
    def __init__(self, folder, setup=None):
        self.folder = Path(folder)
        self.file = self.folder / "session.json"
        if setup is not None:
            self.folder.mkdir(parents=True, exist_ok=False)
            self.data = dict(version=1, setup=setup, frames={}, complete=False)
            save_json(self.file, self.data)
        else:
            self.data = read_json(self.file)
            if self.data["version"] != 1:
                raise ValueError("记录版本不匹配。")
        self.setup = self.data["setup"]
        self.points = {int(i): np.array(v["corners"], np.float32) for i, v in self.data["frames"].items()}
        self.lens = self.fitted = self.checks = None
        self.result = None

    @property
    def next(self):
        return next((i for i in range(TOTAL) if i not in self.points), TOTAL)

    def check(self, index, pts):
        previous = [p for i, p in self.points.items() if i != index and (i < N) == (index < N)]
        issue = quality(pts, previous, index >= N)
        if not issue and index >= N and self.lens:
            return check_place(pts, PLACES[index - N], self.setup, self.lens)
        return issue

    def capture(self, index, raw, pts):
        if not 0 <= index <= self.next or index >= TOTAL:
            raise ValueError("请按顺序拍照。")
        issue = self.check(index, pts)
        if issue:
            raise ValueError(issue)
        token = datetime.now().strftime("%H%M%S-%f")
        name = f"{index + 1:02d}-{token}.png"
        save_png(self.folder / name, raw)
        self.points[index] = pts.copy()
        self.data["frames"][str(index)] = dict(image=name, corners=pts.tolist(),
            pose=VIEWS[index] if index < N else PLACES[index - N])
        self.data.update(complete=False, latest_result=None)
        save_json(self.file, self.data)
        if index < N:
            self.lens = None
        if index < N + len(FIT):
            self.fitted = None
        self.checks = self.result = None
        self.calculate()

    def calculate(self):
        if self.next >= N and not self.lens:
            self.lens = fit_lens([self.points[i] for i in range(N)], self.setup)
            save_json(self.folder / "intrinsics.json", self.lens)
        if self.next >= N + len(FIT) and not self.fitted:
            self.fitted = fit_floor([self.points[N+i] for i in range(len(FIT))], self.setup, self.lens)
            save_json(self.folder / "floor-fit.json", self.fitted)
        if self.next == TOTAL and self.result is None:
            self.checks = validate([self.points[i] for i in range(N+len(FIT), TOTAL)], self.setup, self.fitted)
            if self.data["complete"]:
                self.result = self.folder / self.data["latest_result"]
                return
            folder = self.folder / datetime.now().strftime("result-%H%M%S-%f")
            folder.mkdir()
            export(folder, self.setup, self.lens, self.fitted, self.checks)
            self.result = folder
            self.data.update(complete=True, latest_result=folder.name)
            save_json(self.file, self.data)
