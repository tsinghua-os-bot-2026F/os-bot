#!/usr/bin/env python3
"""Build a race-card image: official ChenLongOS rootfs + a StarryOS kernel.

Two modes share one verified base image and one untouched original grab program:

* default -- install a newly built FIT kernel (``starryos-jpu-v3.uimg``) on the
  FAT BOOT partition, leaving the ext4 rootfs byte-for-byte unchanged;
* ``--original`` -- copy the official ChenLongOS 0.1.0 release unchanged, so
  both the kernel and the grab program are exactly the factory/competition
  programs (output is byte-identical to the release image).

Everything the original grab program needs -- /root/akars, /root/akars.toml,
/root/yolov8n_tennis_v4.cvimodel, /root/AKA-00 and the
/etc/init.d/starry-akars boot hook -- stays exactly as shipped in both modes.

Only the standard library is used, so the script runs on Windows (no WSL,
debugfs or mtools required).  FAT32 allocation is done directly on the image:
the old cluster chain is freed, a contiguous run is allocated, the directory
entry is updated and both FAT copies plus the FSInfo sectors are written.
"""

import argparse
import hashlib
import os
import struct
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

SECTOR = 512
BASE_SHA256 = "fa6af9e723714eda1065e06be6feff5455d02f45f9b90f082987564723098640"
KERNEL_NAME = "STARRY~1UIM"  # 8.3 short name of starryos.uimg in the release image
FDT_MAGIC = 0xD00DFEED


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def check_fit(data, name):
    """Reject anything that is not the SG2002 StarryOS FIT image."""
    magic, totalsize = struct.unpack_from(">II", data, 0)
    if magic != FDT_MAGIC:
        raise SystemExit(f"{name}: not a FIT image (magic {magic:#x})")
    if totalsize != len(data):
        raise SystemExit(f"{name}: FIT totalsize {totalsize} != file size {len(data)}")
    for token in (b"StarryOS kernel", b"StarryOS SG2002"):
        if token not in data:
            raise SystemExit(f"{name}: FIT is missing {token!r}")
    if struct.pack(">I", 0x80200000) not in data:
        raise SystemExit(f"{name}: FIT does not reference the 0x80200000 load address")


def partitions(mbr):
    if mbr[510:512] != b"\x55\xaa":
        raise SystemExit("MBR signature missing")
    result = []
    for index in range(4):
        entry = mbr[446 + 16 * index: 446 + 16 * (index + 1)]
        ptype = entry[4]
        start, sectors = struct.unpack_from("<II", entry, 8)
        if ptype and sectors:
            result.append((index + 1, ptype, start, sectors))
    return result


class Fat32:
    """Just enough FAT32 to replace one root-directory file in place."""

    def __init__(self, path, part_start):
        self.path = path
        self.f = path.open("r+b")
        self.base = part_start * SECTOR
        bs = self.read(self.base, SECTOR)
        (self.bps, self.spc, self.resv, self.nfats, self.rootent, self.totsec16,
         self.media, self.fatsz16) = struct.unpack_from("<HBHBHHBH", bs, 11)
        self.totsec32, = struct.unpack_from("<I", bs, 32)
        self.fatsz32, = struct.unpack_from("<I", bs, 36)
        self.root_clus, = struct.unpack_from("<I", bs, 44)
        self.fsinfo_sec, = struct.unpack_from("<H", bs, 48)
        self.backup_boot, = struct.unpack_from("<H", bs, 50)
        self.ext_flags, = struct.unpack_from("<H", bs, 40)
        if self.bps != SECTOR or self.spc != 1:
            raise SystemExit(f"unexpected FAT geometry bps={self.bps} spc={self.spc}")
        if self.ext_flags & 0x80:
            raise SystemExit("FAT mirroring disabled; refusing to guess the active table")
        self.fatsz = self.fatsz32 or self.fatsz16
        self.totsec = self.totsec32 or self.totsec16
        self.fat_start = self.base + self.resv * self.bps
        self.clus_size = self.bps * self.spc
        self.data_start = self.base + (self.resv + self.nfats * self.fatsz) * self.bps
        self.data_sectors = self.totsec - self.resv - self.nfats * self.fatsz
        self.cluster_count = self.data_sectors // self.spc
        self.fat = bytearray(self.read(self.fat_start, self.fatsz * self.bps))

    # -- raw I/O -----------------------------------------------------------
    def read(self, offset, length):
        self.f.seek(offset)
        data = self.f.read(length)
        if len(data) != length:
            raise SystemExit(f"short read at {offset} (wanted {length}, got {len(data)})")
        return data

    def write(self, offset, data):
        self.f.seek(offset)
        self.f.write(data)

    # -- allocation table ---------------------------------------------------
    def fat_get(self, clus):
        return struct.unpack_from("<I", self.fat, clus * 4)[0] & 0x0FFFFFFF

    def fat_set(self, clus, value):
        struct.pack_into("<I", self.fat, clus * 4, value & 0x0FFFFFFF)

    def chain(self, start):
        out, clus, seen = [], start, set()
        while 2 <= clus < 0x0FFFFFF8:
            if clus >= self.cluster_count + 2:
                raise SystemExit(f"cluster {clus} out of range")
            if clus in seen:
                raise SystemExit(f"cycle at cluster {clus}")
            seen.add(clus)
            out.append(clus)
            clus = self.fat_get(clus)
        return out

    def cluster_offset(self, clus):
        return self.data_start + (clus - 2) * self.clus_size

    def read_file(self, start, size):
        data = b"".join(self.read(self.cluster_offset(c), self.clus_size) for c in self.chain(start))
        if len(data) < size:
            raise SystemExit(f"file truncated: {len(data)} < {size}")
        return data[:size]

    def write_file(self, name, payload):
        entry, entries = self.find_root_entry(name)
        if entry is None:
            raise SystemExit(f"{name} not found on the BOOT partition")
        old = {"entry": entry, "chain": self.chain(entry["start"]), "size": entry["size"]}
        for clus in old["chain"]:
            self.fat_set(clus, 0)
        needed = (len(payload) + self.clus_size - 1) // self.clus_size
        start = self.allocate_contiguous(needed)
        for index, clus in enumerate(range(start, start + needed)):
            chunk = payload[index * self.clus_size:(index + 1) * self.clus_size]
            self.write(self.cluster_offset(clus), chunk.ljust(self.clus_size, b"\0"))
        raw = bytearray(self.read(entry["dir_offset"], 32))
        struct.pack_into("<H", raw, 20, (start >> 16) & 0xFFFF)
        struct.pack_into("<H", raw, 26, start & 0xFFFF)
        struct.pack_into("<I", raw, 28, len(payload))
        self.write(entry["dir_offset"], raw)
        return old, start, needed

    def find_root_entry(self, name):
        entries = self.list_root()
        matches = [entry for entry in entries if entry["short"] == name]
        if len(matches) > 1:
            raise SystemExit(f"duplicate directory entries for {name}")
        return (matches[0] if matches else None), entries

    def list_root(self):
        entries = []
        for clus in self.chain(self.root_clus):
            raw = self.read(self.cluster_offset(clus), self.clus_size)
            for offset in range(0, len(raw) - 31, 32):
                entry = raw[offset:offset + 32]
                if entry[0] == 0:
                    return entries
                if entry[0] == 0xE5 or entry[11] == 0x0F:
                    continue
                short = entry[0:8].decode("latin-1").rstrip() + entry[8:11].decode("latin-1").rstrip()
                start = (struct.unpack_from("<H", entry, 20)[0] << 16) | struct.unpack_from("<H", entry, 26)[0]
                entries.append(dict(short=short, attr=entry[11], start=start,
                                    size=struct.unpack_from("<I", entry, 28)[0],
                                    dir_offset=self.cluster_offset(clus) + offset))
        return entries

    def allocate_contiguous(self, count):
        run_start, run = None, 0
        for clus in range(2, self.cluster_count + 2):
            if self.fat_get(clus) == 0:
                if run == 0:
                    run_start = clus
                run += 1
                if run == count:
                    for c in range(run_start, run_start + count):
                        self.fat_set(c, c + 1 if c < run_start + count - 1 else 0x0FFFFFFF)
                    return run_start
            else:
                run = 0
        raise SystemExit(f"no contiguous run of {count} clusters on the BOOT partition")

    def first_free(self):
        for clus in range(2, self.cluster_count + 2):
            if self.fat_get(clus) == 0:
                return clus
        return 0xFFFFFFFF

    def write_fsinfo(self):
        free = sum(1 for clus in range(2, self.cluster_count + 2) if self.fat_get(clus) == 0)
        next_free = self.first_free()
        for sector in (self.fsinfo_sec, self.backup_boot + self.fsinfo_sec):
            offset = self.base + sector * SECTOR
            info = bytearray(self.read(offset, SECTOR))
            if struct.unpack_from("<I", info, 0)[0] != 0x41615252:
                raise SystemExit(f"sector {sector}: FSInfo lead signature missing")
            struct.pack_into("<I", info, 488, free)
            struct.pack_into("<I", info, 492, next_free)
            struct.pack_into("<I", info, 496, 0)
            self.write(offset, info)
        return free

    def flush(self):
        table = bytes(self.fat)
        for copy in range(self.nfats):
            self.write(self.fat_start + copy * self.fatsz * self.bps, table)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    root = Path(__file__).resolve().parent.parent
    parser.add_argument("--base", type=Path, default=root / ".build-tools" / "chenlongos-0.1.0.img",
                        help="official ChenLongOS 0.1.0 whole-card image")
    parser.add_argument("--kernel", type=Path, default=None,
                        help="new FIT kernel to install on the BOOT partition "
                             "(default: sg2002-camera-builds/starryos-jpu-v3.uimg)")
    parser.add_argument("--factory-kernel", type=Path, default=root.parent / "starryos.uimg",
                        help="repo copy of the official kernel, used to verify the base image")
    parser.add_argument("--original", action="store_true",
                        help="copy the official release unchanged: factory kernel and factory akars")
    parser.add_argument("--output", type=Path, default=None, help="whole-card image to write")
    opts = parser.parse_args()

    if opts.original and opts.kernel is not None:
        raise SystemExit("--original copies the official release unchanged; do not pass --kernel")
    kernel_path = None if opts.original else (
        opts.kernel or root / "sg2002-camera-builds" / "starryos-jpu-v3.uimg")
    output = opts.output or root / ("chenlongos-original-0.1.0.img" if opts.original
                                    else "chenlongos-jpu-v3-akars.img")

    inputs = [(opts.base, "base image"), (opts.factory_kernel, "factory kernel")]
    if kernel_path is not None:
        inputs.append((kernel_path, "kernel"))
    for path, label in inputs:
        if not path.is_file():
            raise SystemExit(f"{label} not found: {path}")
        if output.exists() and output.samefile(path):
            raise SystemExit(f"output would overwrite {label}: {path}")

    # Keep the temporary file on the output volume for atomic publication.
    with TemporaryDirectory(dir=output.parent, prefix=".akars-image-") as scratch:
        return build(opts, kernel_path, output, Path(scratch) / "card.img")


def build(opts, kernel_path, output, partial):

    base_sha = sha256_file(opts.base)
    if base_sha != BASE_SHA256:
        raise SystemExit(f"unexpected base image SHA-256: {base_sha}")

    with opts.base.open("rb") as handle:
        parts = partitions(handle.read(SECTOR))
    boot = [part for part in parts if part[1] in (0x0B, 0x0C)]
    rootfs = [part for part in parts if part[1] == 0x83]
    if len(boot) != 1 or len(rootfs) != 1:
        raise SystemExit(f"unexpected partition layout: {parts}")
    boot_start, boot_sectors = boot[0][2], boot[0][3]
    root_start, root_sectors = rootfs[0][2], rootfs[0][3]
    if not (0 < boot_start < boot_start + boot_sectors <= root_start
            < root_start + root_sectors) or (root_start + root_sectors) * SECTOR > opts.base.stat().st_size:
        raise SystemExit(f"invalid partition ranges: {parts}")

    with opts.base.open("rb") as source, partial.open("xb") as target:
        while chunk := source.read(1 << 20):
            target.write(chunk)

    volume = Fat32(partial, boot_start)
    clus_size = volume.clus_size
    entries = volume.list_root()
    old_entry = volume.find_root_entry(KERNEL_NAME)[0]
    if old_entry is None:
        raise SystemExit(f"{KERNEL_NAME} missing from the BOOT partition")
    factory = opts.factory_kernel.read_bytes()
    check_fit(factory, opts.factory_kernel.name)
    factory_on_card = volume.read_file(old_entry["start"], old_entry["size"])
    if factory_on_card != factory:
        raise SystemExit("BOOT kernel does not match the repo copy of the original kernel")
    other_files = {entry["short"]: sha256_bytes(volume.read_file(entry["start"], entry["size"]))
                   for entry in entries if entry["short"] != KERNEL_NAME and not entry["attr"] & 0x18}
    boot_summary = ", ".join(f"{entry['short']}({entry['size']}B)"
                             for entry in entries if not entry["attr"] & 0x18)

    if opts.original:
        volume.f.close()
        if sha256_file(partial) != base_sha:
            raise SystemExit("copy differs from the official release")
        if partial.stat().st_size != opts.base.stat().st_size:
            raise SystemExit("image size changed")
        os.replace(partial, output)
        print(f"base      {base_sha}  {opts.base.name}")
        print(f"kernel    {sha256_bytes(factory_on_card)}  factory starryos.uimg, unchanged")
        print("rootfs    unchanged; original /root/akars, akars.toml, v4 model and AKA-00 kept")
        print(f"BOOT      {boot_summary}")
        print(f"output    {sha256_file(output)}  {output.name}  ({output.stat().st_size} bytes)")
        print("mode      official 0.1.0 release copied byte-for-byte (factory kernel + factory akars)")
        return 0

    kernel = kernel_path.read_bytes()
    check_fit(kernel, kernel_path.name)
    kernel_sha = sha256_bytes(kernel)

    old, start, needed = volume.write_file(KERNEL_NAME, kernel)
    free = volume.write_fsinfo()
    volume.flush()
    volume.f.close()

    # ---- verify the written image -----------------------------------------
    check = Fat32(partial, boot_start)
    regular = {entry["short"]: entry for entry in check.list_root() if not entry["attr"] & 0x18}
    if set(regular) != set(other_files) | {KERNEL_NAME}:
        raise SystemExit(f"BOOT directory changed: {sorted(regular)}")
    got = check.read_file(regular[KERNEL_NAME]["start"], regular[KERNEL_NAME]["size"])
    if sha256_bytes(got) != kernel_sha:
        raise SystemExit("BOOT kernel readback mismatch")
    for name, digest in other_files.items():
        if sha256_bytes(check.read_file(regular[name]["start"], regular[name]["size"])) != digest:
            raise SystemExit(f"BOOT file changed: {name}")
    if len(check.chain(start)) != needed:
        raise SystemExit("allocated chain is broken")
    check.f.close()

    with opts.base.open("rb") as before, partial.open("rb") as after:
        if before.read(boot_start * SECTOR) != after.read(boot_start * SECTOR):
            raise SystemExit("data before the BOOT partition changed")
        before.seek(root_start * SECTOR)
        after.seek(root_start * SECTOR)
        length = root_sectors * SECTOR
        while length:
            size = min(1 << 20, length)
            if before.read(size) != after.read(size):
                raise SystemExit("rootfs partition changed")
            length -= size
        before.seek((root_start + root_sectors) * SECTOR)
        after.seek((root_start + root_sectors) * SECTOR)
        if before.read() != after.read():
            raise SystemExit("card tail changed")

    if partial.stat().st_size != opts.base.stat().st_size:
        raise SystemExit("image size changed")
    os.replace(partial, output)

    print(f"base      {base_sha}  {opts.base.name}")
    print(f"kernel    {kernel_sha}  {kernel_path.name}  ({len(kernel)} bytes)")
    print("rootfs    unchanged; original /root/akars, akars.toml, v4 model and AKA-00 kept")
    print(f"BOOT      starryos.uimg ({KERNEL_NAME}): {old_entry['size']} -> {len(kernel)} bytes, "
          f"clusters {old['entry']['start']}..{old['entry']['start'] + len(old['chain']) - 1} "
          f"-> {start}..{start + needed - 1}")
    print(f"free      {free} clusters ({free * clus_size // 1024} KiB)")
    print(f"output    {sha256_file(output)}  {output.name}  ({output.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
