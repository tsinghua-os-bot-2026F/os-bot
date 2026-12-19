"""Create a spare-card image from the verified ChenLongOS 0.1.0 release."""

import argparse
import hashlib
import os
import shutil
import struct
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parent.parent
TOOLS = ROOT / ".build-tools"
BUILDS = Path(os.environ.get("CAMERA_OUTPUT_DIR", ROOT / "sg2002-camera-builds")).resolve()
OFFICIAL = TOOLS / "chenlongos-0.1.0.img"
IMAGE = ROOT / "camera-board-test" / "chenlongos-camera-test.img"
AUTOTEST_BUILDS = {
    "profile-baseline": ("chenlongos-camera-autotest-v2.img", "starryos-sd-export.uimg"),
    "dma-reuse": ("chenlongos-camera-autotest-dma-reuse-v2.img", "starryos-sd-export-dma-reuse.uimg"),
    "uvc-eoi": ("chenlongos-camera-autotest-uvc-eoi-v2.img", "starryos-sd-export-uvc-eoi.uimg"),
    "jpu-v3": ("chenlongos-camera-autotest-v3.img", "starryos-sd-export-jpu-v3.uimg"),
    "jpu-v3-r2": ("chenlongos-camera-autotest-v3-r2.img", "starryos-sd-export-jpu-v3-r2.uimg"),
    "jpu-v3-r3": ("chenlongos-camera-autotest-v3-r3.img", "starryos-sd-export-jpu-v3-r3.uimg"),
    "jpu-v3-r4": ("chenlongos-camera-autotest-v3-r4.img", "starryos-sd-export-jpu-v3-r4.uimg"),
}
EXPECTED_SHA = "fa6af9e723714eda1065e06be6feff5455d02f45f9b90f082987564723098640"
KERNELS = {
    "BASE.UIMG": "starryos-lab-baseline.uimg",
    "DMA.UIMG": "starryos-dma-reuse.uimg",
    "UVC.UIMG": "starryos-uvc-eoi.uimg",
}


def sha256(path):
    with path.open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def partitions(path):
    with path.open("rb") as image:
        mbr = image.read(512)
    if mbr[-2:] != b"\x55\xaa" or mbr[450] not in (0x0B, 0x0C) or mbr[466] != 0x83:
        raise ValueError("Unexpected release partition table")
    fat_lba, fat_sectors = struct.unpack_from("<II", mbr, 454)
    ext_lba, ext_sectors = struct.unpack_from("<II", mbr, 470)
    if not (0 < fat_lba < fat_lba + fat_sectors <= ext_lba < ext_lba + ext_sectors):
        raise ValueError("Invalid partition ranges")
    if (ext_lba + ext_sectors) * 512 > path.stat().st_size:
        raise ValueError("Rootfs extends beyond the release image")
    return fat_lba * 512, ext_lba * 512, ext_sectors * 512


def run(*args):
    return subprocess.run(args, check=True, capture_output=True).stdout


def write_rootfs_files(image, offset, length, files, replace=()):
    with TemporaryDirectory(dir=TOOLS) as scratch:
        rootfs = Path(scratch) / "rootfs.ext4"
        copied_file = Path(scratch) / "verified-output"
        with image.open("rb") as source:
            source.seek(offset)
            rootfs.write_bytes(source.read(length))
        for destination, source in files.items():
            if destination in replace:
                run("debugfs", "-w", "-R", f"rm {destination}", rootfs)
            run("debugfs", "-w", "-R", f'write "{source}" {destination}', rootfs)
            run("debugfs", "-w", "-R", f"set_inode_field {destination} mode 0100755", rootfs)
            status = run("debugfs", "-R", f"stat {destination}", rootfs)
            if b"Mode:  0755" not in status and b"Mode: 0755" not in status:
                raise ValueError(f"Mode verification failed for {destination}: {status!r}")
            run("debugfs", "-R", f'dump {destination} "{copied_file}"', rootfs)
            if source.read_bytes() != copied_file.read_bytes():
                raise ValueError(f"Content verification failed for {destination}")
            copied_file.unlink()
        run("e2fsck", "-fn", rootfs)
        if rootfs.stat().st_size != length:
            raise ValueError("Rootfs partition length changed")
        with image.open("r+b") as target, rootfs.open("rb") as source:
            target.seek(offset)
            shutil.copyfileobj(source, target)


def install_autotest(partial, fat, root_offset, root_size, mtools, variant):
    compiler = "riscv64-linux-musl-gcc"
    with TemporaryDirectory(dir=TOOLS) as scratch_dir:
        scratch = Path(scratch_dir)
        hook = "/usr/bin/starry-run-case-tests"
        files = {hook: IMAGE.parent / "camera-autotest.sh"}
        for name in ("capture-bench", "camera-export"):
            binary = scratch / name
            run(compiler, "-std=c11", "-Os", "-Wall", "-Wextra", "-Werror", "-static", "-s",
                "-o", binary, IMAGE.parent / f"{name}.c")
            files[f"/root/{name}"] = binary
        marker = scratch / "AUTOTEST.TAG"
        marker.write_bytes(f"AKA-00-SG2002 camera {variant}\r\n".encode("ascii"))
        readme = scratch / "README.TXT"
        readme.write_bytes(
            ("AKA-00 / SG2002 自动取帧测试\r\n"
             f"本镜像内核版本为 {variant}。START.TXT 和 READY.TXT 会记录此版本。\r\n"
             "开机自动预热 256 次并测量 1024 次，采样限时 180 秒。\r\n"
             "测试结束后程序会尝试关机。若指示灯仍亮，通电满 5 分钟后再断电。\r\n"
             "断电后取卡，在 Windows 的 BOOT 分区打开编号最大的 RUN 目录。\r\n"
             "READY.TXT 记录结果，FRAMES.CSV 是逐帧数据，TEST.TXT 是采集摘要。\r\n"
             "CAMERA.LOG 是 JPU/UVC 和取帧统计，KERNEL.LOG 是内核日志快照。\r\n"
             "KBOOT.LOG 是开始采样前的日志。只有 START.TXT 表示流程未完成。\r\n"
             "ERROR.TXT 或 UNMOUNT.TXT 表示写盘或卸载遇到问题。\r\n").encode("utf-8-sig")
        )
        kernel = BUILDS / AUTOTEST_BUILDS[variant][1]
        for name, source in (("starryos.uimg", kernel), ("AUTOTEST.TAG", marker), ("README.TXT", readme)):
            run(mtools / "mcopy", "-o", "-i", fat, source, f"::{name}")
            if run(mtools / "mtype", "-i", fat, f"::{name}") != source.read_bytes():
                raise ValueError(f"FAT copy verification failed for {name}")
        write_rootfs_files(partial, root_offset, root_size, files, replace=(hook,))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--autotest", nargs="?", const="profile-baseline", choices=AUTOTEST_BUILDS,
        help="install the unattended capture test with the selected kernel",
    )
    opts = parser.parse_args()
    image = IMAGE.with_name(AUTOTEST_BUILDS[opts.autotest][0]) if opts.autotest else IMAGE
    if "CAMERA_OUTPUT_DIR" in os.environ:
        image = BUILDS / image.name
    os.environ["PATH"] = os.pathsep.join((
        str(TOOLS / "usr/bin"), str(TOOLS / "riscv64-linux-musl-cross/bin"), os.environ["PATH"],
    ))
    lib = str(TOOLS / "usr/lib/x86_64-linux-gnu")
    os.environ["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (lib, os.getenv("LD_LIBRARY_PATH"))))
    if sha256(OFFICIAL) != EXPECTED_SHA:
        raise ValueError("Unexpected upstream image SHA-256")
    fat_offset, root_offset, root_size = partitions(OFFICIAL)
    partial = image.with_suffix(".partial")
    shutil.copyfile(OFFICIAL, partial)
    fat = f"{partial}@@{fat_offset}"
    mcopy = shutil.which("mcopy")
    if not mcopy:
        raise SystemExit("mtools is required for FAT access")
    mtools = Path(mcopy).parent
    original_boot_files = ["aka-00-sg2002.dtb", "fip.bin", "boot_cmd.txt"]
    if opts.autotest:
        install_autotest(partial, fat, root_offset, root_size, mtools, opts.autotest)
    else:
        for name, filename in KERNELS.items():
            kernel = BUILDS / filename
            run(mtools / "mcopy", "-o", "-i", fat, kernel, f"::{name}")
            if run(mtools / "mtype", "-i", fat, f"::{name}") != kernel.read_bytes():
                raise ValueError(f"FAT copy verification failed for {name}")
        write_rootfs_files(
            partial, root_offset, root_size, {"/root/capture-bench": IMAGE.parent / "capture-bench"}
        )
        original_boot_files.append("starryos.uimg")
    official_fat = f"{OFFICIAL}@@{fat_offset}"
    for name in original_boot_files:
        if run(mtools / "mtype", "-i", fat, f"::{name}") != run(
            mtools / "mtype", "-i", official_fat, f"::{name}"
        ):
            raise ValueError(f"Original boot file changed: {name}")

    with partial.open("rb") as output, OFFICIAL.open("rb") as upstream:
        if output.read(fat_offset) != upstream.read(fat_offset):
            raise ValueError("Data before the BOOT partition changed")
    partial.replace(image)
    print(f"{sha256(image)}  {image.name}")


if __name__ == "__main__":
    try:
        main()
    except subprocess.CalledProcessError as error:
        raise SystemExit(f"{error}\n{error.stdout}\n{error.stderr}") from error
