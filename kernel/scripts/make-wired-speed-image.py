"""Assemble a private r4 standby or automatic hunt image from files only."""
import argparse
import os
from pathlib import Path
import re
import runpy
import shutil
import sys
import tomllib
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "card-tools"))
import wired
from stage import MIB, boot_files, debug, digest, extract, require, run, update_boot

KERNEL = ROOT / "kernel"
BASE = KERNEL / "chenlongos-jpu-v3-r4-akars-field.img"
BASE_SHA = "7a4cd22dff445b05114e4bdfedeb0acdefea74318a9aad54cd03bc174af6f69d"
APP = ROOT / "akars"
MODEL = "root/yolov8n_tennis_v4.cvimodel"
HOOK = "usr/bin/starry-run-case-tests"
partitions = runpy.run_path(str(KERNEL / "camera-board-test/make-test-image.py"))["partitions"]
Ext4 = runpy.run_path(str(KERNEL / "scripts/verify-akars-image.py"))["Ext4"]


def check_inputs(kernel, client, bins):
    require(digest(BASE) == BASE_SHA, "Unexpected r4 field image")
    require(partitions(BASE) == (MIB, 61 * MIB, 100 * MIB), "Unexpected partition layout")
    markers = (b"wired12", b"cvitek,ethernet", b"aka00_eth", b"mode=poll-single",
               b"SDHCI FIFO timeout", b"cvi-camera jpu-v3-")
    payload = kernel.read_bytes()
    require(all(m in payload for m in markers), "Missing wired, SD or camera support")
    for name, checksum in wired.ASSETS.items():
        require(digest(wired.HERE / "assets" / name) == checksum, name)
    wired.CLIENT = client
    host = wired.HOST / "host_ed25519"
    require(host.is_file() and host.stat().st_mode & 0o077 == 0, "Host key permissions")
    require(digest(wired.HOST / "known_hosts") == digest(client / "aka00_wired_hosts"),
            "Unexpected host pin")
    pub = (client / "aka00_wired_ed25519.pub").read_text().strip()
    require(re.fullmatch(r"ssh-ed25519 [A-Za-z0-9+/=]+(?: [^\r\n]*)?", pub), "Invalid client key")
    for name in ("akars", "akars-before", "bench-before", "bench-after"):
        data = (bins / name).read_bytes()
        require(data[:6] == b"\x7fELF\x02\x01" and data[18:20] == b"\xf3\0", name)
        if name.startswith("akars"):
            require((b"confirmed after " in data) == (name == "akars"), "Check A/B binaries")
    require(digest(bins / "bench-before") != digest(bins / "bench-after"), "Identical benchmarks")


def install(rootfs, work, bins, mode):
    files = wired.contents(work)
    for name in ("akars", "akars-before", "bench-before", "bench-after"):
        files["root/" + name] = (bins / name, "0755")
    init = "chenlongos-hunt-init" if mode == "hunt" else "chenlongos-init"
    files[wired.INIT] = (wired.HERE / init, "0755")
    files["etc/init.d/chenlongos-akars"] = (APP / "scripts/round4-chenlongos-akars.init", "0755")
    for name in (wired.INIT, "etc/init.d/aka00-wired", "etc/init.d/chenlongos-akars"):
        path = work / Path(name).name
        path.write_bytes(files[name][0].read_bytes().replace(b"\r\n", b"\n"))
        run("sh", "-n", path)
        files[name] = (path, "0755")
    hook = files[wired.INIT][0].read_bytes()
    require(b"/etc/init.d/aka00-wired" in hook, "Missing wired service")
    if mode == "hunt":
        require(hook.count(b"exec /bin/sh /etc/init.d/chenlongos-akars start") == 1
                and b"unset AKARS_NO_BUCKET" in hook, "Expected automatic hunt hook")
        require("File not found" in debug(rootfs, "stat /root/disable-hunt"), "Auto-start disabled")
    else:
        require(b"chenlongos-akars" not in hook and b"hunt" not in hook, "Expected standby hook")
    require("File not found" in debug(rootfs, "stat /root/disable-ssh"), "SSH disabled")
    require('Fast link dest: "yolov8n_tennis_v4.cvimodel"' in
            debug(rootfs, "stat /root/active.cvimodel"), "Model symlink")
    expected = {name: (digest(path), mode) for name, (path, mode) in files.items()}
    for name in ("root/akars.toml", MODEL):
        require(extract(rootfs, name, work / "original"), name)
        expected[name] = (digest(work / "original"), "0644")
    profile = APP / "profiles/01-safe-baseline.toml"
    require(expected["root/akars.toml"][0] == digest(profile), "Unexpected settings in base")
    if mode == "hunt":
        config = tomllib.loads(profile.read_text(encoding="utf-8"))
        bucket = config["bucket"]
        require(config["arm"]["grab_verify"] is True and bucket["chase_bucket"] is True
                and bucket["bucket_color"] == "red" and bucket["vision_mode"] == "hsv",
                "Expected verified grasp followed by red bucket search")
    manifest = work / "payload.sha256"
    manifest.write_text("".join(f"{expected[name][0]}  /{name}\n" for name in
                        ("root/akars", "root/akars-before", "root/bench-before", "root/bench-after",
                         "root/akars.toml", MODEL)))
    files["root/payload.sha256"] = (manifest, "0644")
    expected["root/payload.sha256"] = (digest(manifest), "0644")
    commands = ["set_inode_field /root mode 040700", f"rm /{HOOK}",
                f"symlink /{HOOK} chenlongos-init"]
    for folder in ("etc/dropbear", "root/.ssh"):
        commands += [f"mkdir /{folder}", f"set_inode_field /{folder} mode 040700"]
    for i, (name, (source, mode)) in enumerate(files.items()):
        if name in ("root/akars", "root/payload.sha256", "etc/init.d/chenlongos-akars"):
            commands.append(f"rm /{name}")
        shutil.copyfile(source, work / f"input{i}")
        commands += [f"write input{i} /{name}", f"set_inode_field /{name} mode 010{mode}"]
    run("debugfs", "-w", "-f", "/dev/stdin", rootfs, cwd=work,
        input=("\n".join(commands) + "\n").encode())
    require('Fast link dest: "chenlongos-init"' in debug(rootfs, f"stat /{HOOK}"), "Boot hook")
    for folder in ("root", "etc/dropbear", "root/.ssh"):
        require(re.search(r"Mode:\s+0700\b", debug(rootfs, f"stat /{folder}")), folder)
    print(run("e2fsck", "-fn", rootfs).strip())
    return expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("standby", "hunt"), default="standby",
                        help="hunt starts autonomous motion on every boot")
    parser.add_argument("--kernel", type=Path, required=True)
    parser.add_argument("--client", type=Path, required=True, help="Folder containing public key and host pin")
    parser.add_argument("--bins", type=Path, default=APP / "target/speed-check")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    os.umask(0o077)
    output = args.output.absolute()
    checksum = Path(str(output) + ".sha256")
    require(output.suffix == ".img" and not output.exists() and not checksum.exists(),
            "Choose an unused .img output name")
    if args.mode == "hunt":
        print("WARNING: automatic hunt and deposit on boot")
    check_inputs(args.kernel, args.client, args.bins)
    with TemporaryDirectory(prefix="wired-r4-") as folder:
        work = Path(folder)
        fat, rootfs = work / "boot.fat", work / "root.ext4"
        with BASE.open("rb") as src:
            prefix = src.read(MIB)
            fat.write_bytes(src.read(60 * MIB))
            rootfs.write_bytes(src.read(100 * MIB))
            tail = src.read()
        original = work / "firmware"
        boot_files(fat, original)
        require(digest(original / wired.TREE) == wired.TREE_SHA, "Unexpected device tree")
        update_boot(fat, work, args.kernel, original, wired=True)
        print(run("fsck.fat", "-n", fat).strip())
        expected = install(rootfs, work, args.bins, args.mode)
        image = work / "test-card.img"
        with image.open("xb") as card:
            card.write(prefix)
            for part in (fat, rootfs):
                with part.open("rb") as stream:
                    shutil.copyfileobj(stream, card)
            card.write(tail)
        require(partitions(image) == partitions(BASE) and image.stat().st_size == BASE.stat().st_size,
                "Partition layout changed")
        with image.open("rb") as card:
            fs = Ext4(card, 61 * MIB)
            for name, (expected_hash, mode) in expected.items():
                sha, _, bits = fs.file_sha256("/" + name)
                require(sha == expected_hash and bits == (0o100000 | int(mode, 8)),
                        f"Readback failed: /{name} mode={bits:o}")
        print(f"PASS: verified {len(expected)} rootfs files and modes from assembled image")
        output.parent.mkdir(parents=True, exist_ok=True)
        with image.open("rb") as src, output.open("xb") as dest:
            shutil.copyfileobj(src, dest)
        sha = digest(image)
        require(digest(output) == sha, "Copy verification failed")
        with checksum.open("x") as out:
            out.write(f"{sha}  {output.name}\n")
        print(output, sha)


if __name__ == "__main__":
    main()
