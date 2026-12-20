"""Reconstruct the three pinned source trees without overwriting local edits."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import tarfile
from tempfile import TemporaryDirectory
from urllib.request import urlopen


ROOT = Path(__file__).resolve().parent.parent
TG = "88d98bd140358a947dc5baab2d6feb69e27b8e72"
BSP = "222ae7d8ec7da98bd3b393b8528ac7310b1508ae"
FAT = "starry-fatfs-0.4.1-preview.2"
CAMERA = "os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera"
SOURCES = {
    "tgoskits": (
        f"https://codeload.github.com/chenlongos/tgoskits/tar.gz/{TG}",
        "tgoskits-88d98bd14.tar.gz",
        "c184828387e69ec5ef7e197f690799cf383347ca3a3eddef57d7ef34c1d0c02d",
        f"tgoskits-{TG}",
        {
            "camera/profile.rs": f"{CAMERA}/profile.rs",
            "camera/recovery.rs": f"{CAMERA}/recovery.rs",
            "kernel_log.rs": "os/arceos/modules/axlog/src/kernel_log.rs",
            "storage/dma_pages.rs": "os/arceos/modules/axmm/src/dma_pages.rs",
            "storage/journal_format.rs": "components/rsext4/src/jbd2/journal_format.rs",
            "storage/journal_tests.rs": "components/rsext4/src/blockdev/journal_tests.rs",
        },
    ),
    "sg200x-bsp": (
        f"https://codeload.github.com/yfblock/sg200x-bsp/tar.gz/{BSP}",
        "sg200x-bsp-222ae7d8.tar.gz",
        "d83130ec2217c77bea9e6cb10a66f4d9c7b753a09e5e3004ef0407176f6d71d2",
        "vendor/sg200x-bsp",
        {"jpu/wait.rs": "src/jpu/wait.rs"},
    ),
    "starry-fatfs": (
        f"https://static.crates.io/crates/starry-fatfs/{FAT}.crate",
        f"{FAT}.crate",
        "3d994a3a25a5cc4a895b200bd00d8e757515f21f9c21647bd4e9a8e572a326f1",
        "vendor/starry-fatfs",
        {},
    ),
}


def verify(path, expected):
    with path.open("rb") as src:
        digest = hashlib.file_digest(src, "sha256").hexdigest()
    if digest != expected:
        raise SystemExit(f"SHA-256 mismatch for {path}: {digest}")


def archive(cache, url, filename, digest, offline):
    cached = cache / filename
    if not cached.exists():
        if offline:
            raise SystemExit(f"Missing offline input: {cached}")
        cache.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=cache) as tmp:
            partial = Path(tmp) / filename
            with urlopen(url, timeout=90) as src, partial.open("xb") as dst:
                shutil.copyfileobj(src, dst)
            verify(partial, digest)
            partial.rename(cached)
    verify(cached, digest)
    return cached


def prepare(args):
    pending = []
    with TemporaryDirectory(dir=ROOT, prefix=".prepare-") as temp:
        for name, (url, filename, digest, directory, modules) in SOURCES.items():
            source = archive(args.cache, url, filename, digest, args.offline)
            unpack = Path(temp) / name
            with tarfile.open(source, "r:gz") as tar:
                tar.extractall(unpack, filter="data")
            (tree,) = unpack.iterdir()
            patch = ROOT / "patches" / f"{name}.patch"
            subprocess.run(["patch", "--batch", "--forward", "--fuzz=0", "-p1", "-i", patch],
                           cwd=tree, check=True)
            changed = [line[6:] for line in patch.read_text(encoding="utf-8").splitlines()
                       if line.startswith("+++ b/")]
            for local, rel in modules.items():
                dst = tree / rel
                dst.parent.mkdir(parents=True, exist_ok=True)
                if dst.exists():
                    raise SystemExit(f"Unexpected upstream module: {rel}")
                shutil.copyfile(ROOT / "src" / local, dst)
                changed.append(rel)
            dest = ROOT / directory
            if dest.exists():
                for rel in changed:
                    current = dest / rel
                    if not current.is_file() or current.read_bytes() != (tree / rel).read_bytes():
                        raise SystemExit(f"Local source differs: {current}. Keep your changes and "
                                         "prepare in a fresh checkout, or move this tree aside.")
                print(f"Verified {len(changed)} modified files in {directory}")
            else:
                pending.append((tree, dest))
        # Do not publish any source tree until all archives and patches have passed.
        for tree, dest in pending:
            dest.parent.mkdir(exist_ok=True)
            tree.rename(dest)
            print(f"Prepared {dest.relative_to(ROOT)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--offline", action="store_true", help="never download missing archives")
    parser.add_argument("--cache", type=Path, default=ROOT / ".build-tools")
    parser.add_argument("--source", choices=("tgoskits", "sg200x-bsp"),
                        help="print the verified upstream archive path for the board build")
    args = parser.parse_args()
    if args.source:
        url, filename, digest = SOURCES[args.source][:3]
        print(archive(args.cache, url, filename, digest, args.offline).resolve())
    else:
        prepare(args)
