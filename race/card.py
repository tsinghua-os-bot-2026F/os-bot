from pathlib import Path
import json
import re
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from package import BOOT, FILES, HERE, MARKER, RELEASE, copy, digest, extract, require, run, stage, tools, validate

STAMP = r"[0-9]{8}-[0-9]{6}-[0-9]{3}"
LOGS = ("race.log", "control.csv", "map.csv")


def check_release(package):
    validate(package)
    require((package / "tested.sha256").read_text().strip() == digest(package / "SHA256SUMS"),
            "比赛包未通过模拟启动测试，请重新构建")


def clean_copy(image):
    info = stage.root_info(image)
    if "needs_recovery" in info:
        print("仅在副本上回放 ext4 日志。")
        run("e2fsck", "-p", "-E", "journal_only", image, accepted=(0, 1))
    run("e2fsck", "-fn", image)


def readback(backup, dest):
    with tempfile.TemporaryDirectory(prefix="race-read-") as tmp:
        work = Path(tmp)
        fat, image = stage.split_card(backup, work)
        clean_copy(image)
        out = work / "logs"
        require(any(extract(image, "root/aka00-race-" + variant, out / "race.json")
                    for variant in ("p3", "p2", "p0")), "未找到比赛版标记。原始备份已保留。")
        metadata = json.loads((out / "race.json").read_text())
        for name in LOGS:
            for suffix in ("", ".prev"):
                extract(image, "root/" + name + suffix, out / (name + suffix))
        stage.boot_files(fat, work / "boot")
        for name in BOOT:
            require(digest(work / "boot" / name) == metadata["sha256"][name], f"启动文件不匹配 {name}")
        for name in ("akars", "akars.toml"):
            require(extract(image, "root/" + name, out / name) and
                    digest(out / name) == metadata["sha256"][name], f"程序或配置不匹配 {name}")
        (out / "akars").unlink()
        (out / "backup.sha256").write_text(digest(backup) + "  before.img\n")
        shutil.copytree(out, dest)
        if not (dest / "race.log").exists():
            print("未找到已落盘的运行日志。首次启动前、提前断电或启动失败都有可能。")
        print("比赛读卡完成", dest)


def prepare(job, release=RELEASE):
    backup, ready = job / "before.img", job / "ready.img"
    with tempfile.TemporaryDirectory(prefix="race-write-") as tmp:
        work = Path(tmp)
        package = work / "package"
        for name in (*FILES, "SHA256SUMS", "tested.sha256"):
            copy(release / name, package / name)
        check_release(package)
        fat, old = stage.split_card(backup, work)
        stage.root_info(old)
        stage.update_boot(fat, work, kernel=package / "starryos.uimg", boot_dir=package)
        run("fsck.fat", "-n", fat)
        stage.boot_files(fat, work / "verify")
        for name in BOOT:
            require(digest(work / "verify" / name) == digest(package / name), f"BOOT 校验失败 {name}")
        stage.assemble(backup, ready, fat, package / "rootfs.img")
        (job / "race-original.sha256").write_text(digest(backup) + "\n")


def restore(job, source):
    before, ready = job / "before.img", job / "ready.img"
    original = source / "before.img"
    require(source != job and original.is_file() and not original.is_symlink()
            and original.stat().st_size == before.stat().st_size == 161 * stage.MIB,
            "写卡前的备份无效")
    expected = (source / "race-original.sha256").read_text().strip()
    report = (source / "Backup.log").read_text(encoding="utf-8-sig").splitlines()
    require(report and report[-1].endswith(" VERIFIED")
            and any(line.endswith("SHA-256: " + expected.upper()) for line in report)
            and digest(original) == expected, "写卡备份或校验记录不匹配")
    with before.open("rb") as a, original.open("rb") as b:
        require(a.read(stage.MIB) == b.read(stage.MIB), "原卡与备份的分区表或启动前缀不同")
    with original.open("rb") as src, ready.open("xb") as dst:
        shutil.copyfileobj(src, dst)
    require(digest(ready) == expected, "还原镜像校验失败")


def main(action, stamp, *args):
    require(re.fullmatch(STAMP, stamp), "备份编号无效")
    store = stage.backup_store()
    mode = action.removeprefix("check-")
    require(mode in ("read", "write", "restore"), "未知操作")
    if mode != "restore":
        tools(read_only=mode == "read")
    if action.startswith("check-"):
        if mode == "write":
            check_release(RELEASE)
        return
    job = stage.backup_job(store, stamp)
    if mode == "read":
        readback(job / "before.img", HERE / "readback" / stamp)
    elif mode == "write":
        prepare(job)
    else:
        require(len(args) == 1 and re.fullmatch(STAMP, args[0]), "请指定比赛写卡的备份编号")
        restore(job, stage.backup_job(store, args[0]))


if __name__ == "__main__":
    try:
        main(*sys.argv[1:])
    except (OSError, KeyError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(f"比赛卡处理已中止，原始备份保留。{error}")
