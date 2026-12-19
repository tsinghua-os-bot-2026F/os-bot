"""Build and independently re-read a spare-card image with the in-tree akars."""
import argparse
import hashlib
import os
from pathlib import Path
import runpy
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import tomllib

SCRIPTS = Path(__file__).resolve().parent
KERNEL = SCRIPTS.parent
APP = KERNEL.parent / "akars"
CHECK = runpy.run_path(str(SCRIPTS / "verify-akars-image.py"))
CARD = runpy.run_path(str(KERNEL / "camera-board-test/make-test-image.py"))
HOOK = "/usr/bin/starry-run-case-tests"
MODEL = "/root/yolov8n_tennis_v4.cvimodel"


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run(*args):
    subprocess.run(args, check=True)


def install(root, name, source, mode, replace=True):
    if any(c in str(source) for c in ('"', '\n', '\r')):
        raise ValueError("Unsupported debugfs pathname")
    commands = [f"rm {name}"] if replace else []
    commands += [f'write "{source}" {name}', f"set_inode_field {name} mode 0100{mode:o}"]
    for command in commands:
        run("debugfs", "-w", "-R", command, root)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["selfcheck", "hunt", "field"], required=True)
    parser.add_argument("--app", type=Path)
    parser.add_argument("--output-dir", type=Path, default=KERNEL)
    args = parser.parse_args()
    args.output_dir.mkdir(exist_ok=True, parents=True)
    image = args.output_dir / f"chenlongos-jpu-v3-r4-akars-{args.mode}.img"
    if image.exists() or image.is_symlink():
        parser.error(f"Output already exists. Choose a separate --output-dir: {image}")
    field = args.mode == "field"
    if args.app is None:
        args.app = APP / ("target/field/akars" if field else "target/r4/akars")
    test = args.mode != "hunt"
    variant = ("sd-export-" if test else "") + "jpu-v3-r4"
    kernel = CARD["BUILDS"] / f"starryos-{variant}.uimg"
    config = APP / "profiles/01-safe-baseline.toml"
    cfg = tomllib.loads(config.read_text(encoding="utf-8"))
    if cfg["chassis"].get("lock_exposure") or cfg["chassis"].get("camera_mmap"):
        parser.error("r4 baseline must use automatic exposure and copy-based capture")
    if field and (not cfg["arm"]["grab_verify"] or any(cfg["chassis"][key] for key in (
            "use_encoder_odom", "latest_frame", "async_tpu", "multi_ball", "arena_map"))):
        parser.error("Field baseline requires synchronous vision and grab verification")
    elf = args.app.read_bytes()
    if (elf[:6] != b"\x7fELF\x02\x01" or struct.unpack_from("<H", elf, 18)[0] != 243
            or b"/lib/ld-musl-riscv64v0p7_xthead.so.1\0" not in elf
            or b"[selfcheck]" not in elf or b"CVI_NN_ForwardAsync" not in elf):
        parser.error("Expected the current akars RISC-V executable with selfcheck and async TPU")
    if field and not all(marker in elf for marker in (b"over_250ms=", b"handoff_us,raw_area", b"first_inference_us=")):
        parser.error("Rebuild the field binary with latency and alignment diagnostics")
    model = APP / Path(MODEL).name
    if digest(model) != CHECK["ORIGINAL_FILES"][MODEL][0]:
        parser.error("Unexpected repository v4 model digest")
    with TemporaryDirectory(dir=image.parent, prefix=".r4-") as work:
        temp = Path(work)
        partial = temp / "card.img"
        root = temp / "root.ext4"
        run(sys.executable, "-B", SCRIPTS / "make-akars-image.py", "--kernel", kernel,
            "--output", partial)
        run(sys.executable, "-B", SCRIPTS / "verify-akars-image.py", partial,
            "--base", CARD["OFFICIAL"], "--kernel", kernel)
        _, offset, length = CARD["partitions"](partial)
        with partial.open("rb") as source:
            prefix = hashlib.sha256(source.read(offset)).digest()
            root.write_bytes(source.read(length))
            tail = source.read()
        files = {"/root/akars": (args.app, 0o755), "/root/akars.toml": (config, 0o644)}
        if test:
            exporter = temp / "camera-export"
            run("riscv64-linux-musl-gcc", "-std=c11", "-Os", "-Wall", "-Wextra", "-Werror",
                "-static", "-s", "-o", exporter, KERNEL / "camera-board-test/camera-export.c")
            files[HOOK] = (SCRIPTS / ("akars-field.sh" if field else "akars-selfcheck.sh"), 0o755)
            files["/root/camera-export"] = (exporter, 0o755)
        if field:
            files["/root/save-run.sh"] = (SCRIPTS / "save-run.sh", 0o755)
            files["/root/run.sh"] = (APP / "scripts/round4-chenlongos-init", 0o755)
            files["/etc/init.d/chenlongos-akars"] = (APP / "scripts/round4-chenlongos-akars.init", 0o755)
            for name in (HOOK, "/root/run.sh", "/root/save-run.sh", "/etc/init.d/chenlongos-akars"):
                script = files[name][0]
                if b"\r" in script.read_bytes():
                    parser.error(f"Expected LF line endings: {script}")
                run("sh", "-n", script)
            alias = "/root/active.cvimodel"
            run("debugfs", "-w", "-R", f"symlink {alias} {model.name}", root)
            link = subprocess.check_output(["debugfs", "-R", f"stat {alias}", root], text=True)
            if f'Fast link dest: "{model.name}"' not in link:
                raise ValueError("Missing active model link")
            manifest = temp / "payload.sha256"
            manifest.write_text("".join(f"{digest(source)}  {name}\n" for name, source in (
                ("/root/akars", args.app), ("/root/akars.toml", config), (MODEL, model))))
            files["/root/payload.sha256"] = (manifest, 0o644)
        expected = CHECK["ORIGINAL_FILES"].copy()
        for name, (source, mode) in files.items():
            install(root, name, source.resolve(), mode, name in expected)
            readback = temp / ("dump-" + Path(name).name)
            run("debugfs", "-R", f'dump {name} "{readback}"', root)
            if readback.read_bytes() != source.read_bytes():
                raise ValueError(f"debugfs readback mismatch for {name}")
            expected[name] = (digest(source), mode)
        run("e2fsck", "-fn", root)
        if root.stat().st_size != length:
            raise ValueError("ext4 size changed")
        with partial.open("r+b") as dst, root.open("rb") as source:
            dst.seek(offset)
            shutil.copyfileobj(source, dst)
        with partial.open("rb") as src:
            if hashlib.sha256(src.read(offset)).digest() != prefix:
                raise ValueError("Verified boot region changed")
            src.seek(offset + length)
            if src.read() != tail:
                raise ValueError("Unexpected data after rootfs")
            fs = CHECK["Ext4"](src, offset)
            for name, (wanted, mode) in expected.items():
                actual, size, installed_mode = fs.file_sha256(name)
                if (actual, installed_mode) != (wanted, 0o100000 | mode):
                    raise ValueError(f"Incorrect payload or permissions: {name} {actual} {size} {installed_mode:o}")
                print(f"verified {actual} {installed_mode:o} {size} {name}")
        # Publish only after both filesystem and independent file checks pass.
        os.link(partial, image)
    print(f"PASS {args.mode} {digest(image)} {image}")


if __name__ == "__main__":
    main()
