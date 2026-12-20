from pathlib import Path
import json
import os
import shutil
import subprocess
import sys
import tempfile
import tomllib

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "card-tools"))
import stage
from stage import copy, debug, digest, extract, require, run
from wired import environment, TREE_SHA

sys.path.insert(0, str(HERE))
from variant import BUILD, MARKER, MODE, P3, PROFILE, RELEASE, VARIANT, script
MODEL = "tennis384-raw.cvimodel"
BOOT = ("starryos.uimg", "boot.sd", "fip.bin", "aka-00-sg2002.dtb", "boot_cmd.txt")
FILES = (*BOOT, "rootfs.img", "akars", "akars.toml", "race.json")


def tools(read_only=False):
    environment()
    required = ["debugfs", "e2fsck", "mcopy", "mdir"]
    if not read_only:
        required.extend(["fsck.fat", "mkimage", "dumpimage", "fdtget"])
    for name in required:
        require(shutil.which(name), f"缺少 {name}")


def validate_config(path):
    config = tomllib.loads(path.read_text())
    race_recovery = config.pop("race_recovery", None)
    profile = tomllib.loads((ROOT / "akars/profiles" / PROFILE).read_text())
    if not P3:
        profile["arm"]["held_tighten_deg"] = 2.5
        profile["bucket"]["min_area_fullres"] = 400
    require(race_recovery is True and config == profile,
            f"比赛 {MODE} 配置必须匹配当前 {PROFILE} 及受控比赛参数")
    config["race_recovery"] = race_recovery
    require(config.get("race_recovery") is True and config["chassis"]["multi_ball"]
            and not config["bucket"].get("stop_after_deposit", False) and config["bucket"]["chase_bucket"]
            and config["world_map"]["dual_red_buckets"] and config["world_map"]["max_buckets"] == 2
            and config["planner"]["ball_strategy"] == config["planner"]["bucket_strategy"] == "global"
            and config["bucket"]["bucket_color"] == "red" and config["arm"]["grab_verify"]
            and config["planner"].get("carry_guard", False) is P3
            and config["planner"].get("carry_detour", False) is P3
            and config["world_map"]["assist_only"] and not config["world_map"]["observe_only"],
            f"{MODE} 双红桶连续投放配置异常")
    require(config["localization"]["frame_delay_ms"] == 59, "当前版本要求已验证的 59 ms 标定")


def check_kernel(kernel):
    run("bash", ROOT / "kernel/verify-fit.sh", kernel)
    run(sys.executable, "-IB", ROOT / "kernel/verify/check_hybrid.py", kernel)
    data = kernel.read_bytes()
    for token in (f"AKA00 RACE {MODE}".encode(), b"mode=poll-single", b"SDHCI FIFO timeout",
                  b"cvi-camera jpu-v3-", script("init.sh").encode()):
        require(token in data, f"缺少内核特征 {token[:22]!r}")
    for token in (b"wired12", b"aka00_eth", b"aka00_wifi_boot", b"SDIO1 HW init",
                  b"wlan0 device registered", b"STARRY_GROUPED_AUTORUN_INIT", b"aka00-wired"):
        require(token not in data, f"检测到调试功能 {token!r}")


def check_rootfs(image, package):
    run("e2fsck", "-fn", image)
    stage.check_root(image)
    stage.verify_offline(image)
    for name in ("etc/init.d/aka00-wired", "root/warmup.sh", "root/.ash_history"):
        require("File not found" in debug(image, "stat /" + name), f"残留文件 {name}")
    for target in ("/bin/sh", "/bin/sync", "/bin/mv",
                   "/bin/sleep", "/bin/cat"):
        require('busybox"' in debug(image, "stat " + target), f"缺少 BusyBox 命令 {target}")
    with tempfile.TemporaryDirectory() as directory:
        check = Path(directory) / "data"
        for name, expected in (("root/akars", package / "akars"),
                               ("root/akars.toml", package / "akars.toml"),
                               ("usr/bin/chenlongos-init", script("save.sh").encode()),
                               (MARKER, package / "race.json")):
            data = expected if isinstance(expected, bytes) else expected.read_bytes()
            require(extract(image, name, check) and check.read_bytes() == data, f"文件不匹配 {name}")
        require(extract(image, "root/" + MODEL, check) and
                digest(check) == (ROOT / "kernel/src/boot/model.sha256").read_text().split()[0],
                "后备模型校验失败")
    for variant in ("p0", "p2", "p3"):
        if variant != VARIANT:
            require("File not found" in debug(image, "stat /root/aka00-race-" + variant),
                    "根分区存在其他比赛版标记")
    require("Mode:  0755" in debug(image, "stat /root/akars"), "akars 不可执行")


def package_rootfs(package, work):
    rootfs = package / "rootfs.img"
    copy(stage.verified_base(), rootfs)
    require(digest(rootfs) == stage.BASE_SHA, "复制期间离线根分区已变化")
    run("e2fsck", "-fn", rootfs)
    stage.verify_offline(rootfs)
    (work / "save.sh").write_text(script("save.sh"))
    stage.replace_files(rootfs, {
        "root/akars": package / "akars",
        "root/akars.toml": package / "akars.toml",
        "usr/bin/chenlongos-init": work / "save.sh",
    }, work)
    copy(package / "race.json", work / "marker")
    commands = []
    for name in ("root/.ash_history", "root/akars-boot.log", "root/akars-boot.prev.log",
                 "root/log-crawl1.txt", "root/akars.toml.bak", "root/active.cvimodel",
                 "run/akars.log", "run/sync-daemon.pid"):
        if "File not found" not in debug(rootfs, "stat /" + name):
            commands.append("rm /" + name)
    commands += ["symlink /root/active.cvimodel " + MODEL, "write marker /" + MARKER,
                 "set_inode_field /" + MARKER + " mode 0100644"]
    run("debugfs", "-w", "-f", "/dev/stdin", rootfs, cwd=work,
        input=("\n".join(commands) + "\n").encode())
    require(f'Fast link dest: "{MODEL}"' in debug(rootfs, "stat /root/active.cvimodel"), "模型链接错误")
    run("e2fsck", "-fy", rootfs, accepted=(0, 1))
    check_rootfs(rootfs, package)


def validate(package=RELEASE):
    expected = (package / "SHA256SUMS").read_text().splitlines()
    require(expected == [digest(package / name) + "  " + name for name in FILES], "比赛包校验失败")
    require(digest(package / "fip.bin") == stage.VENDOR_FIP and
            digest(package / "aka-00-sg2002.dtb") == TREE_SHA, "Boot 固件与本车不匹配")
    validate_config(package / "akars.toml")
    if P3:
        binary = (package / "akars").read_bytes()
        for token in (b"[p3-race] court origin lost", b"[p3-race] retry bucket=",
                      b"goal_and_clear_sweep", b"[p3-race] verified short exit"):
            require(token in binary, f"P3-race 程序未包含恢复逻辑 {token!r}")
    else:
        binary = (package / "akars").read_bytes()
        require(b"initial left turn complete" not in binary and b"p2_ball_review" in binary,
                "P2-race 程序与当前远球复检版本不匹配")
    meta = json.loads((package / "race.json").read_text())
    require(meta["mode"] == MODE and meta["ball_goal"] == 10 and meta["timeout_s"] is None,
            "比赛任务或时限与启动脚本不符")
    require(meta.get("startup_turn_deg") == 0.0
            and meta.get("held_tighten_deg") == (2.0 if P3 else 2.5),
            "比赛起步转角或持球收紧量不匹配")
    require(meta["sha256"] == {name: digest(package / name) for name in (*BOOT, "akars", "akars.toml")},
            "比赛卡版本记录与实际文件不一致")
    check_kernel(package / "starryos.uimg")
    run(sys.executable, "-IB", ROOT / "kernel/verify/check_vector_elf.py",
        package / "starryos.uimg", package / "akars")
    with tempfile.TemporaryDirectory() as directory:
        fit = stage.vendor_boot(Path(directory), package / "starryos.uimg",
                                package / "aka-00-sg2002.dtb")
        require(digest(fit) == digest(package / "boot.sd"), "boot.sd 与比赛内核不匹配")
    check_rootfs(package / "rootfs.img", package)
    print(f"比赛包校验完成，SG2002，{MODE} 双桶十球，59 ms，上电自动启动，无 SSH。")


def build():
    tools()
    app = BUILD / "app"
    expected = {line.split()[1]: line.split()[0] for line in (app / "SHA256SUMS").read_text().splitlines()}
    board = BUILD / "race"
    kernel = board / "starryos.uimg"
    require((board / "SHA256SUMS").read_text().strip() == digest(kernel) + "  starryos.uimg",
            "内核构建校验失败")
    validate_config(app / f"{VARIANT}-race.toml")
    check_kernel(kernel)
    run("sh", "-n", HERE / "init.sh")
    run("sh", "-n", HERE / "save.sh")
    with tempfile.TemporaryDirectory(prefix="race-package-") as directory:
        work = Path(directory)
        package = work / "release"
        for name in BOOT[2:]:
            copy(stage.BOOT_INPUTS / name, package / name)
        copy(kernel, package / "starryos.uimg")
        copy(stage.vendor_boot(work, kernel, package / "aka-00-sg2002.dtb"), package / "boot.sd")
        for source, name in (("akars", "akars"), (f"{VARIANT}-race.toml", "akars.toml")):
            copy(app / source, package / name)
            require(digest(package / name) == expected[source], f"{MODE} 应用与配置校验失败 {source}")
        metadata = {"mode": MODE, "frame_delay_ms": 59, "timeout_s": None,
                    "application": "rebuilt", "ball_goal": 10,
                    "startup_turn_deg": 0.0,
                    "held_tighten_deg": 2.0 if P3 else 2.5,
                    "sha256": {name: digest(package / name) for name in (*BOOT, "akars", "akars.toml")}}
        (package / "race.json").write_text(json.dumps(metadata, indent=2) + "\n")
        package_rootfs(package, work)
        (package / "SHA256SUMS").write_text("".join(digest(package / name) + "  " + name + "\n" for name in FILES))
        validate(package)
        RELEASE.mkdir(exist_ok=True)
        (RELEASE / "tested.sha256").unlink(missing_ok=True)
        for name in (*FILES, "SHA256SUMS"):
            copy(package / name, RELEASE / (name + ".new"))
            os.replace(RELEASE / (name + ".new"), RELEASE / name)
    print("发布完成", RELEASE)


if __name__ == "__main__":
    if sys.argv[1:] == ["--check-base"]:
        try:
            print("离线根分区校验通过", stage.verified_base())
        except (OSError, ValueError) as exc:
            raise SystemExit(str(exc)) from exc
    elif len(sys.argv) == 1:
        build()
    else:
        raise SystemExit("usage: package.py [--check-base]")
