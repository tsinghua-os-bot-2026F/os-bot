#!/usr/bin/env python3
"""Verify a built race-card image without touching the card or the network.

Checks, in order:
  1. whole-card layout matches the official ChenLongOS 0.1.0 release;
  2. the FAT32 BOOT partition is self-consistent (every chain valid, no cluster
     owned twice, both FAT copies identical, FSInfo free count exact);
  3. starryos.uimg is the expected FIT kernel and reads back byte-exact;
  4. the original grab program in the ext4 rootfs is untouched
     (/root/akars, akars.toml, yolov8n_tennis_v4.cvimodel, AKA-00, boot hooks);
  5. the ext4 partition bytes are identical to the official release.

Only the standard library is used.  Exit code 0 means every check passed.
"""

import hashlib
import struct
import sys
from pathlib import Path

SECTOR = 512
EOC = 0x0FFFFFF8
BADC = 0x0FFFFFF7
BASE_SHA256 = "fa6af9e723714eda1065e06be6feff5455d02f45f9b90f082987564723098640"
# Hashes of the untouched original program in the official ChenLongOS 0.1.0 release.
ORIGINAL_FILES = {
    "/root/akars": ("e4e1dcd5444b1b0423168e7ca3edb4ce5f1260b42fb47f565063f624d81bfc0c", 0o755),
    "/root/akars.toml": ("5af5d7dbdd0164f02759685a786b086d31fd1dafc83d86533c73d311b876a261", 0o644),
    "/root/yolov8n_tennis_v4.cvimodel": ("72d72d2586756f722a69a9e5cecc1586507153acb1c57f906c937328ae418d0d", 0o644),
    "/root/AKA-00/aka-capp": ("968cd7c6058189ea2977b45fe1715cc40f0f10bbb75a535000a82215f5df225d", 0o755),
    "/etc/init.d/starry-akars": ("21860157769938aa98b8d3752d1c33429378825f14df8e9eed2ce4101821b243", 0o755),
    "/usr/bin/starry-run-case-tests": ("ccb1be91eeb1790b2496f487c2bba5ee41248c7edd5d8f7413d90c01e55f83ad", 0o755),
}


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def digest(data):
    return hashlib.sha256(data).hexdigest()


class Fat32:
    def __init__(self, handle, base):
        self.f = handle
        self.base = base
        bs = self.read(base, SECTOR)
        (self.bps, self.spc, self.resv, self.nfats, self.rootent, self.totsec16,
         self.media, self.fatsz16) = struct.unpack_from("<HBHBHHBH", bs, 11)
        self.totsec32, = struct.unpack_from("<I", bs, 32)
        self.fatsz32, = struct.unpack_from("<I", bs, 36)
        self.root_clus, = struct.unpack_from("<I", bs, 44)
        self.fsinfo_sec, = struct.unpack_from("<H", bs, 48)
        self.backup_boot, = struct.unpack_from("<H", bs, 50)
        self.fatsz = self.fatsz32 or self.fatsz16
        self.totsec = self.totsec32 or self.totsec16
        self.fat_start = self.base + self.resv * self.bps
        self.clus_size = self.bps * self.spc
        self.data_start = self.base + (self.resv + self.nfats * self.fatsz) * self.bps
        self.data_sectors = self.totsec - self.resv - self.nfats * self.fatsz
        self.cluster_count = self.data_sectors // self.spc
        self.fats = [bytearray(self.read(self.fat_start + i * self.fatsz * self.bps, self.fatsz * self.bps))
                     for i in range(self.nfats)]

    def read(self, offset, length):
        self.f.seek(offset)
        return self.f.read(length)

    def fat_next(self, clus, copy=0):
        return struct.unpack_from("<I", self.fats[copy], clus * 4)[0] & 0x0FFFFFFF

    def chain(self, start, copy=0):
        out, clus, seen = [], start, set()
        while 2 <= clus < EOC:
            if clus >= self.cluster_count + 2:
                raise SystemExit(f"FAT: cluster {clus} outside the data area")
            if clus in seen:
                raise SystemExit(f"FAT: cycle at cluster {clus}")
            if clus == BADC:
                raise SystemExit(f"FAT: bad cluster {clus} in chain")
            seen.add(clus)
            out.append(clus)
            clus = self.fat_next(clus, copy)
        return out

    def cluster_offset(self, clus):
        return self.data_start + (clus - 2) * self.clus_size

    def read_file(self, start, size):
        data = b"".join(self.read(self.cluster_offset(c), self.clus_size) for c in self.chain(start))
        return data[:size]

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
                                    size=struct.unpack_from("<I", entry, 28)[0]))
        return entries


class Ext4:
    def __init__(self, handle, base):
        self.f = handle
        self.base = base
        sb = self.read(base + 1024, 1024)
        (self.inodes_count, blocks_lo, _r, self.free_blocks, self.free_inodes, self.first_block,
         self.log_block_size, _lc, self.blocks_per_group, _cpg, self.inodes_per_group,
         *_rest) = struct.unpack_from("<13I5H", sb, 0)
        self.magic, = struct.unpack_from("<H", sb, 56)
        if self.magic != 0xEF53:
            raise SystemExit(f"ext4: bad magic {self.magic:#x}")
        self.inode_size, = struct.unpack_from("<H", sb, 88)
        self.feature_incompat, = struct.unpack_from("<I", sb, 96)
        self.desc_size = struct.unpack_from("<H", sb, 254)[0] if self.feature_incompat & 0x80 else 32
        self.block_size = 1024 << self.log_block_size
        self.blocks_count = blocks_lo | (struct.unpack_from("<I", sb, 0x150)[0] << 32)
        self.gdt = self.base + (self.first_block + 1) * self.block_size

    def read(self, offset, length):
        self.f.seek(offset)
        return self.f.read(length)

    def group_desc(self, group):
        raw = self.read(self.gdt + group * self.desc_size, self.desc_size)
        lo = struct.unpack_from("<III", raw, 0)
        hi = struct.unpack_from("<III", raw, 32) if self.desc_size >= 64 else (0, 0, 0)
        return [lo[i] | (hi[i] << 32) for i in range(3)]

    def inode(self, ino):
        group = (ino - 1) // self.inodes_per_group
        index = (ino - 1) % self.inodes_per_group
        _bm, _im, table = self.group_desc(group)
        raw = self.read(self.base + table * self.block_size + index * self.inode_size, self.inode_size)
        mode, _uid, size_lo = struct.unpack_from("<HHI", raw, 0)
        _gid, links, _blocks, flags = struct.unpack_from("<HHII", raw, 24)
        size_hi, = struct.unpack_from("<I", raw, 108)
        return dict(mode=mode, size=size_lo | (size_hi << 32), links=links,
                    flags=flags, iblock=raw[40:100])

    def data(self, node):
        if node["flags"] & 0x80000:
            # debugfs can leave holes in zero-filled ELF pages, and a fragmented
            # file can have an extent index in the inode rather than leaf records.
            if node["size"] > self.blocks_count * self.block_size:
                raise ValueError("ext4: unexpected file size")
            out = bytearray(node["size"])
            stack, visited = [(node["iblock"], None)], set()
            while stack:
                data, parent = stack.pop()
                magic, entries, capacity, depth = struct.unpack_from("<HHHH", data)
                if (magic != 0xF30A or depth > 5 or entries > capacity
                        or 12 + capacity * 12 > len(data)
                        or (parent is not None and depth != parent - 1)):
                    raise ValueError("ext4: invalid extent header")
                for i in range(entries):
                    pos = 12 + i * 12
                    if depth:
                        _, lo, hi = struct.unpack_from("<IIH", data, pos)
                        block = lo | (hi << 32)
                        if block in visited or not 0 < block < self.blocks_count:
                            raise ValueError("ext4: invalid extent index")
                        visited.add(block)
                        child = self.read(self.base + block * self.block_size, self.block_size)
                        stack.append((child, depth))
                        continue
                    logical, count, hi, lo = struct.unpack_from("<IHHI", data, pos)
                    physical = lo | (hi << 32)
                    if count > 32768:  # Unwritten extents read as zeroes.
                        continue
                    if not count or not physical or physical + count > self.blocks_count:
                        raise ValueError("ext4: invalid extent")
                    start = logical * self.block_size
                    size = min(count * self.block_size, len(out) - start)
                    if size > 0:
                        part = self.read(self.base + physical * self.block_size, size)
                        if len(part) != size:
                            raise ValueError("ext4: truncated extent")
                        out[start:start + size] = part
            return bytes(out)
        out = bytearray()
        for i in range(12):
            block, = struct.unpack_from("<I", node["iblock"], i * 4)
            if block == 0:
                break
            out.extend(self.read(self.base + block * self.block_size, self.block_size))
        return bytes(out[:node["size"]])

    def resolve(self, path):
        ino = 2
        for part in [p for p in path.split("/") if p]:
            found, off = None, 0
            raw = self.data(self.inode(ino))
            while off + 8 <= len(raw):
                d_ino, rec_len, name_len, _ftype = struct.unpack_from("<IHBB", raw, off)
                if rec_len == 0:
                    break
                if raw[off + 8: off + 8 + name_len].decode("utf-8", "replace") == part:
                    found = d_ino
                    break
                off += rec_len
            if found is None:
                raise SystemExit(f"ext4: {path} not found ({part})")
            ino = found
        return ino

    def list_dir(self, ino):
        raw = self.data(self.inode(ino))
        out, off = [], 0
        while off + 8 <= len(raw):
            d_ino, rec_len, name_len, ftype = struct.unpack_from("<IHBB", raw, off)
            if rec_len == 0:
                break
            name = raw[off + 8: off + 8 + name_len].decode("utf-8", "replace")
            if d_ino and name not in (".", ".."):
                out.append((name, d_ino, ftype))
            off += rec_len
        return out

    def file_sha256(self, path):
        node = self.inode(self.resolve(path))
        return digest(self.data(node)), node["size"], node["mode"]


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("image", type=Path, help="whole-card image to check")
    parser.add_argument("--kernel", type=Path, help="expected FIT kernel file")
    parser.add_argument("--base", type=Path, help="official release image to compare partitions with")
    opts = parser.parse_args()
    path, kernel_path, base = opts.image, opts.kernel, opts.base
    for source in (path, kernel_path, base):
        if source is not None and not source.is_file():
            parser.error(f"file not found: {source}")
    if base is not None and sha256_file(base) != BASE_SHA256:
        parser.error(f"expected the official ChenLongOS 0.1.0 base image: {base}")
    problems = []

    def expect(condition, message):
        print(("  ok   " if condition else "  FAIL ") + message)
        if not condition:
            problems.append(message)

    print(f"image {path}  {path.stat().st_size} bytes  sha256 {sha256_file(path)}")
    handle = path.open("rb")
    mbr = handle.read(SECTOR)
    parts = []
    for index in range(4):
        entry = mbr[446 + 16 * index: 446 + 16 * (index + 1)]
        start, sectors = struct.unpack_from("<II", entry, 8)
        if entry[4] and sectors:
            parts.append((entry[4], start, sectors))
    print("partitions: " + ", ".join(f"type={p[0]:#04x} lba={p[1]} sectors={p[2]}" for p in parts))
    boot = [p for p in parts if p[0] in (0x0B, 0x0C)][0]
    root = [p for p in parts if p[0] == 0x83][0]
    expect(len(parts) == 2 and boot[0] in (0x0B, 0x0C) and root[0] == 0x83, "two partitions: FAT boot + ext4 rootfs")

    print("FAT32 BOOT:")
    fat = Fat32(handle, boot[1] * SECTOR)
    expect(fat.bps == 512 and fat.spc == 1, f"geometry bps={fat.bps} spc={fat.spc}")
    expect(fat.fats[0] == fat.fats[1], "both FAT copies are identical")
    entries = fat.list_root()
    names = [e["short"] for e in entries]
    print("  entries: " + ", ".join(f"{e['short']}({e['size']}B)" for e in entries))
    expect(len(names) == len(set(names)), "no duplicate directory entries")
    owners = {}
    for entry in entries:
        try:
            chain = fat.chain(entry["start"]) if entry["size"] else []
        except SystemExit as error:
            problems.append(str(error))
            print(f"  FAIL {entry['short']}: {error}")
            continue
        needed = (entry["size"] + fat.clus_size - 1) // fat.clus_size
        expect(len(chain) == needed, f"{entry['short']}: chain length {len(chain)} == {needed} clusters")
        for clus in chain:
            if clus in owners:
                expect(False, f"cluster {clus} owned by {owners[clus]} and {entry['short']}")
            owners[clus] = entry["short"]
    free = sum(1 for c in range(2, fat.cluster_count + 2) if fat.fat_next(c) == 0)
    info = fat.read(fat.base + fat.fsinfo_sec * SECTOR, SECTOR)
    stated, = struct.unpack_from("<I", info, 488)
    expect(stated == free, f"FSInfo free clusters {stated} == counted {free}")
    used = len(owners) + len(fat.chain(fat.root_clus))
    expect(used + free == fat.cluster_count, f"cross-linked/free accounting {used}+{free} == {fat.cluster_count}")

    kernel_entry = {e["short"]: e for e in entries}["STARRY~1UIM"]
    kernel = fat.read_file(kernel_entry["start"], kernel_entry["size"])
    if kernel_path is not None:
        expected = kernel_path.read_bytes()
        expect(kernel == expected, f"starryos.uimg is {kernel_path.name} ({len(expected)} bytes)")
    expect(kernel[:4] == b"\xd0\x0d\xfe\xed", "starryos.uimg is a FIT image")
    expect(struct.unpack_from(">I", kernel, 4)[0] == len(kernel), "FIT totalsize matches file size")
    expect(b"StarryOS kernel" in kernel and struct.pack(">I", 0x80200000) in kernel,
           "FIT loads StarryOS kernel at 0x80200000")
    print(f"  starryos.uimg sha256 {digest(kernel)}")

    print("ext4 rootfs:")
    ext = Ext4(handle, root[1] * SECTOR)
    expect(ext.magic == 0xEF53, f"ext4 superblock (block_size={ext.block_size}, inode_size={ext.inode_size})")
    for name, (wanted, wanted_mode) in ORIGINAL_FILES.items():
        sha, size, mode = ext.file_sha256(name)
        wanted_mode = 0o100000 | wanted_mode
        print(f"  {name}: {size} bytes mode {mode:o} sha256 {sha}")
        expect(sha == wanted, f"{name}: original bytes unchanged")
        expect(mode == wanted_mode, f"{name}: mode {oct(wanted_mode)} kept")

    handle.seek(root[1] * SECTOR)
    root_digest = hashlib.sha256()
    remaining = root[2] * SECTOR
    while remaining:
        chunk = handle.read(min(1 << 20, remaining))
        root_digest.update(chunk)
        remaining -= len(chunk)
    print(f"rootfs partition sha256 {root_digest.hexdigest()}")
    if base is not None:
        with base.open("rb") as reference:
            reference.seek(0)
            handle.seek(0)
            expect(reference.read(boot[1] * SECTOR) == handle.read(boot[1] * SECTOR),
                   "everything before the BOOT partition is unchanged")
            handle.seek(root[1] * SECTOR)
            reference.seek(root[1] * SECTOR)
            remaining = root[2] * SECTOR
            same = True
            while remaining:
                size = min(1 << 20, remaining)
                same = same and reference.read(size) == handle.read(size)
                remaining -= size
            expect(same, "rootfs partition is byte-identical to the official release")
            handle.seek((root[1] + root[2]) * SECTOR)
            reference.seek((root[1] + root[2]) * SECTOR)
            expect(reference.read() == handle.read(), "card tail is unchanged")
    handle.close()

    print("RESULT: " + ("PASS" if not problems else f"{len(problems)} problem(s)"))
    for problem in problems:
        print(f"  - {problem}")
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
