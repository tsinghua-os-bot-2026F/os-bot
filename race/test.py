from pathlib import Path
import argparse
import os
import selectors
import shutil
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from variant import MARKER, MODE, script
from card import clean_copy, prepare, readback, restore
from package import BUILD, HERE, RELEASE, ROOT, digest, require, stage, tools, validate

sys.path.insert(0, str(ROOT / "workstream-c/verify"))
from hybrid_qemu import put
from storage_qemu import debugfs


def xthead_qemu():
    base = Path.home() / ".cache/aka00-xthead-verify"
    exe = Path(os.environ.get("AKA_XTHEAD_QEMU",
        base / "xuantie-qemu-riscv64-x86_64-linux/bin/qemu-system-riscv64"))
    require(exe.is_file(), "缺少支持 C906FDV 的玄铁 QEMU，请设置 AKA_XTHEAD_QEMU")
    env = os.environ.copy()
    libs = base / "libs"
    search = [str(libs / p) for p in ("usr/lib/x86_64-linux-gnu", "lib/x86_64-linux-gnu", "usr/lib", "lib")]
    env["LD_LIBRARY_PATH"] = os.pathsep.join(search + [p for p in env.get("LD_LIBRARY_PATH", "").split(":") if p])
    return [exe, "-L", "/usr/share/qemu", "-bios", "/usr/share/qemu/opensbi-riscv64-generic-fw_dynamic.bin",
            "-machine", "virt", "-cpu", "c906fdv"], env


def boot(image, label, expected):
    kernel = BUILD / "race-qemu/starryos.bin"
    log = BUILD / f"qemu-{label}.log"
    emulator, env = xthead_qemu()
    args = [*emulator, "-m", "512M",
            "-nographic", "-monitor", "none", "-no-reboot", "-net", "none", "-kernel", kernel,
            "-device", "virtio-blk-pci,drive=disk0", "-drive", f"id=disk0,if=none,format=raw,file={image}"]
    output = bytearray()
    with subprocess.Popen(args, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as vm:
        try:
            deadline = time.monotonic() + 100
            with selectors.DefaultSelector() as events:
                events.register(vm.stdout, selectors.EVENT_READ)
                while time.monotonic() < deadline:
                    if not events.select(1):
                        continue
                    data = os.read(vm.stdout.fileno(), 16384)
                    if not data:
                        break
                    output.extend(data)
                    if expected in output or b"panicked" in output or (
                            b"[race] finished exit=" in output and output.endswith(b"\n")):
                        break
        finally:
            vm.terminate()
            vm.wait(timeout=10)
            log.write_bytes(output)
    require(expected in output and not any(bad in output for bad in
            (b"panicked", b"wired12", b"dropbear", b"wlan0", b"eth0", b"DHCP")), f"启动失败，查看 {log}")
    if label != "idle":
        require(output.count(b"[race] saved") == 1, f"保存失败，查看 {log}")
    clean_copy(image)
    print("QEMU", label, "OK")


def test_boot(work):
    kernel = BUILD / "race-qemu/starryos.bin"
    require((kernel.parent / "SHA256SUMS").read_text().strip() == digest(kernel) + "  starryos.bin"
            and script("init.sh").encode() in kernel.read_bytes(), "模拟内核启动脚本不一致")
    image = work / "test.img"
    shutil.copyfile(RELEASE / "rootfs.img", image)
    print("玄铁 C906FDV 模拟启动，使用发布镜像原车 libc 和 AKARS。")
    boot(image, "akars", b"[race] finished exit=1\r")
    first = debugfs(image, "cat /root/race.log")
    (BUILD / "qemu-hunt.log").write_bytes(first)
    for token in (f"[race] {MODE} start_uptime=".encode(), b"[run] mode=hunt", b"model=/tmp/aka00-384-20411c19.cvimodel",
                  b"config=/root/akars.toml", b"frame_delay_ms=59", b"[motor] failed to open /dev/ttyS1",
                  b"[race] exit=1 ", b"model_ok=true", b"akars_loads=1 "):
        require(token in first, f"模拟执行缺少 {token!r}")
    require(first.count(b"[run] mode=hunt") == 1, "控制器启动次数异常")
    put(image, work, "/root/akars", b"""#!/bin/sh
set -eu
test "$*" = 'hunt /tmp/aka00-384-20411c19.cvimodel --config /root/akars.toml --motor /dev/ttyS1 --arm /dev/ttyS2 --stop-after-deposits 10'
test -s /root/tennis384-raw.cvimodel
echo test-control > "$AKARS_TRACE"
echo test-map > "$AKARS_MAP_TRACE"
echo RACE_ARGS_OK
""")
    boot(image, "success", b"[race] finished exit=0\r")
    second = debugfs(image, "cat /root/race.log")
    require(second.count(b"RACE_ARGS_OK") == 1 and b"[race] exit=0 " in second, "启动参数或退出码不匹配")
    require(debugfs(image, "cat /root/race.log.prev") == first, "上一轮日志未保留")
    for name in ("control", "map"):
        require(debugfs(image, f"cat /root/{name}.csv") == f"test-{name}\n".encode(), f"缺少 {name} 记录")
    debugfs(image, f"rm /{MARKER}", True)
    boot(image, "idle", b"[race] missing race files, idle")
    require(debugfs(image, "cat /root/race.log") == second, "无标记时不应运行")


def test_inode_release(work):
    # Free enough adjacent inodes to trigger e2fsck's block-wide scan if
    # deleted directories retain links or invalid extent headers.
    image = work / "inode-release.img"
    shutil.copyfile(RELEASE / "rootfs.img", image)
    put(image, work, "/root/akars", b"""#!/bin/sh
set -e
cd /root
i=0
while [ "$i" -lt 26 ]; do
    /bin/busybox mkdir "test-$i"
    echo check >"test-$i/a"
    i=$((i+1))
done
echo live > retained
echo new > truncated
: > truncated
i=0
while [ "$i" -lt 26 ]; do
    /bin/busybox rm "test-$i/a"
    /bin/busybox rmdir "test-$i"
    i=$((i+1))
done
/bin/busybox sync
echo DELETE_PROBE_OK
""")
    boot(image, "inode-release", b"[race] finished exit=0\r")
    require(b"DELETE_PROBE_OK" in debugfs(image, "cat /root/race.log"), "删除测试未完成")
    require(debugfs(image, "cat /root/retained") == b"live\n", "保留文件内容错误")
    require(b"Size: 0" in debugfs(image, "stat /root/truncated"), "截断文件长度异常")
    print("删除 26 个文件及其目录后 ext4 完整检查通过，保留文件和截断文件均正常")


def test_card(work, source):
    require(source.is_file() and source.stat().st_size == 161 * stage.MIB, "需要一份 161 MiB 卡备份文件")
    job, revert = work / "job", work / "restore"
    job.mkdir()
    revert.mkdir()
    initial = digest(source)
    shutil.copyfile(source, job / "before.img")
    (job / "Backup.log").write_text(f"TEST SHA-256: {initial.upper()}\nTEST VERIFIED\n")
    prepare(job)
    ready = job / "ready.img"
    readback(ready, work / "read")
    require(digest(work / "read/akars.toml") == digest(RELEASE / "akars.toml"), "读卡配置不一致")
    fat, root = stage.split_card(ready, work)
    require(digest(root) == digest(RELEASE / "rootfs.img"), "根分区不一致")
    for name in ("race.log", "race.log.prev", "control.csv", "map.csv"):
        put(root, work, "/root/" + name, (name + "\n").encode())
    stage.assemble(ready, revert / "before.img", fat, root)
    readback(revert / "before.img", work / "logs")
    for name in ("race.log", "race.log.prev", "control.csv", "map.csv"):
        require((work / "logs" / name).read_text() == name + "\n", "读卡日志不一致")
    previous_root = stage.ROOT
    try:
        stage.ROOT = work / "isolated"
        stage.stage("pull", revert)
        require((revert / "race-only").read_text().strip() == MODE and not stage.ROOT.exists()
                and (revert / "logs/race.log").read_text() == "race.log\n", "通用读卡未隔离比赛版")
    finally:
        stage.ROOT = previous_root
    restore(revert, job)
    require(digest(revert / "ready.img") == digest(source) == initial, "回退失败")
    (job / "race-original.sha256").write_text("0" * 64)
    try:
        restore(revert, job)
    except ValueError:
        pass
    else:
        raise ValueError("损坏的备份摘要未被拒绝")
    print("模拟写入、读取日志、恢复和错误摘要拦截通过", initial)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", type=Path)
    options = parser.parse_args()
    tools()
    start = digest(RELEASE / "SHA256SUMS")
    validate()
    with tempfile.TemporaryDirectory(prefix="race-tests-") as temp:
        work = Path(temp)
        test_boot(work)
        test_inode_release(work)
        require(start == digest(RELEASE / "SHA256SUMS"), "测试期间发布包变动")
        approved = RELEASE / "tested.sha256"
        approved.write_text(start + "\n")
        try:
            if options.image:
                test_card(work, options.image)
            require(start == digest(RELEASE / "SHA256SUMS"), "镜像检查期间发布包变动")
        except BaseException:
            approved.unlink(missing_ok=True)
            raise
    print("PASS", start)


if __name__ == "__main__":
    main()
