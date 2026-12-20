"""Prepare files and partition images in WSL. Never open a block device."""
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import tomllib


ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / 'akars'
BOOT_INPUTS = ROOT / 'card-tools/boot'
BASE_SHA = '3cbff0279a1a6bb3a1999dbdeabc44885ebe51a5c8b928d24d1b71e5193b798d'
MIB = 1024 * 1024
BOOT = ('starryos.uimg', 'starryos.uimg.orig', 'aka-00-sg2002.dtb', 'boot_cmd.txt', 'fip.bin')
VENDOR_FIP = '5346919fba5e9ce3fff3b18e1f4246214b8a343bd90833646e2719323577e934'
VENDOR_CONFIG = 'config-cv1812cp_hd05085a_sd'
FACTORY_AP = ('S97akaap', 'init_ap_web.sh', 'aka-capp', 'init.sh', 'stop.sh', 'https_init.sh')
RETIRED_FILES = (
    'etc/init.d/aka00-ssh', 'usr/sbin/dropbear', 'usr/bin/scp', 'usr/libexec/sftp-server',
    'usr/bin/ssh', 'usr/sbin/sshd', 'usr/bin/sftp', 'usr/sbin/hostapd', 'etc/hostapd.conf',
    'etc/init.d/S97akaap', 'etc/init.d/S98apstart', 'etc/init.d/S99webstart',
    'etc/dropbear', 'root/.ssh', 'usr/bin/wifi_switch', 'usr/sbin/wpa_cli', 'usr/sbin/wpa_supplicant',
    'usr/libexec/dropbear.LICENSE', 'usr/libexec/openssh.LICENCE', 'run/aka00-ssh.pid',
    'root/wifi-kernel.log', 'root/wifi-ssh.log', 'root/wifi-ssh.prev.log', 'root/disable-ssh',
)
MODEL = 'root/yolov8n_tennis_v4.cvimodel'
RECOVERABLE = {'/root/akars.toml', '/bin/run-parts', '/lib/libatomic.so.1.2.0',
               '/root/AKA-00/tools/ws_joystick_test.py'}
EDITABLE = {
    'root/akars': '0755', 'root/akars.toml': '0644', 'root/run.sh': '0755',
    'root/switch-mode.sh': '0755', 'etc/init.d/chenlongos-akars': '0755',
    'usr/bin/chenlongos-init': '0755', MODEL: '0644',
    **{f'root/tennis{width}-raw.cvimodel': '0644' for width in (320, 384, 512)},
    **{f'root/profiles/{name}.toml': '0644' for name in (
        '01-safe-baseline', '02-prelim-fast', '03-finals-10ball', 'race-card')},
    'root/akars-p2.toml': '0644',
}
LOGS = {
    'root/wired.log': 'wired.log', 'root/wired.prev.log': 'wired.prev.log',
    'root/akars-boot.log': 'akars-boot.log', 'root/akars-boot.prev.log': 'akars-boot.prev.log',
    'root/akars-selfcheck.log': 'akars-selfcheck.log', 'root/log-crawl1.txt': 'root_log-crawl1.txt',
    'root/akars.log': 'root_akars.log', 'run/akars.log': 'run_akars.log',
    'root/akars.toml': 'akars.toml', 'root/run.sh': 'run.sh',
    'etc/init.d/chenlongos-akars': 'chenlongos-akars',
}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(path):
    with path.open('rb') as source:
        return hashlib.file_digest(source, 'sha256').hexdigest()


def local_dir():
    return ROOT / 'card-tools/local'


def verified_base():
    source = Path(os.environ.get('AKA00_ROOTFS') or local_dir() / 'aka00-rootfs.img').expanduser()
    require(source.is_file(), f'缺少离线根分区 {source}。请设置 AKA00_ROOTFS 指向原有 100 MiB 底板。预期 SHA-256 {BASE_SHA}')
    require(digest(source) == BASE_SHA, f'离线根分区不匹配。预期 SHA-256 {BASE_SHA}')
    return source


def copy(source, dest):
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, dest)
    require(digest(dest) == digest(source), f'文件复制校验失败：{dest}')


def run(*args, accepted=(0,), **kwargs):
    result = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, **kwargs)
    text = result.stdout.decode(errors='replace')
    if result.returncode not in accepted:
        raise RuntimeError(f'{args[0]} 执行失败：{text[-1400:]}')
    return text


def backup_store():
    configured = Path(__file__).with_name('backup-dir.txt').read_text().strip()
    store = Path(run('wslpath', '-u', configured).strip())
    require(store.name == 'card-backups' and store.is_dir() and store.resolve() == store
            and os.access(store, os.R_OK | os.W_OK), f'WSL 无法使用备份目录 {store}')
    return store


def backup_job(store, stamp):
    job = store / stamp
    require(job.is_dir() and job.resolve() == job and job.parent == store, '备份路径错误')
    return job


def debug(image, command):
    return run('debugfs', '-R', command, image)


def extract(image, name, dest):
    info = debug(image, f'stat /{name}')
    if 'File not found' in info or 'Type: symlink' in info:
        return False
    size = re.search(r'\bSize:\s+(\d+)', info)
    require('Type: regular' in info and size, f'无法读取 /{name}：{info}')
    require(int(size[1]) <= image.stat().st_size, f'/{name} 文件长度异常，拒绝提取。')
    data = subprocess.check_output(['debugfs', '-R', f'cat /{name}', image], stderr=subprocess.PIPE)
    require(len(data) == int(size[1]), f'提取 /{name} 长度不符')
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_bytes(data)
    return True


def boot_files(fat, dest):
    dest.mkdir(parents=True, exist_ok=True)
    names = run('mdir', '-b', '-i', fat, '::/').splitlines()
    for name in (*BOOT, 'boot.sd'):
        if name in ('starryos.uimg.orig', 'boot.sd') and f'::/{name}' not in names:
            continue
        run('mcopy', '-o', '-i', fat, f'::/{name}', dest / name)
        require((dest / name).stat().st_size, f'空启动文件：{name}')


def split_card(backup, work):
    require(backup.is_file() and backup.stat().st_size == 161 * MIB, '备份大小错误')
    fat, rootfs = work / 'fat.img', work / 'rootfs.img'
    with backup.open('rb') as source:
        source.seek(MIB)
        fat.write_bytes(source.read(60 * MIB))
        rootfs.write_bytes(source.read(100 * MIB))
    return fat, rootfs


def root_info(image):
    require(image.is_file() and image.stat().st_size == 100 * MIB, f'根分区必须为 100 MiB：{image}')
    info = debug(image, 'stats')
    require('58c9ae05-a49e-44cf-a8a1-63719470bb11' in info, '不是本车的 ext4 文件系统')
    return info


def check_root(image):
    root_info(image)
    for name in ('root/akars', 'root/akars.toml', 'usr/bin/chenlongos-init', MODEL):
        info = debug(image, f'stat /{name}')
        require('File not found' not in info, f'镜像缺少 /{name}')
        require('Type: regular' in info, f'镜像无法读取 /{name}：{info.strip()}')


def verified_reference(job, work):
    for previous in sorted(job.parent.iterdir(), reverse=True):
        if previous.name >= job.name or not re.fullmatch(r'\d{8}-\d{6}-\d{3}', previous.name):
            continue
        log = previous / 'Write.log'
        if not log.is_file():
            continue
        match = re.search(r'回读 SHA-256: ([A-Fa-f0-9]{64})\s+\d\d:\d\d:\d\d VERIFIED\s*\Z', log.read_text())
        require(match, f'上次写卡记录 {previous.name} 未通过回读校验，不能使用更早的镜像恢复。')
        ready = previous / 'ready.img'
        require(ready.is_file() and ready.stat().st_size == 161 * MIB, f'缺少上次刷卡镜像：{ready}')
        data = ready.read_bytes()
        require(hashlib.sha256(data).hexdigest() == match[1].lower(), '上次刷卡镜像与回读哈希不一致。')
        with (job / 'before.img').open('rb') as original:
            require(data[:MIB] == original.read(MIB), '上次刷卡镜像与本卡分区表不一致。')
        reference = work / 'verified.img'
        reference.write_bytes(memoryview(data)[61 * MIB:])
        root_info(reference)
        run('e2fsck', '-fn', reference)
        return reference, previous.name
    raise ValueError('没有找到已通过写卡回读校验的历史镜像，无法安全恢复 ext4 元数据。')


def restore_inode(image, reference, number):
    target = f'<{number}>'
    require('Inode checksum does not match' in debug(image, f'stat {target}'), f'inode {number} 不是已知校验异常。')
    expected = debug(reference, f'ncheck {number}').splitlines()
    found = run('debugfs', '-n', '-R', f'ncheck {number}', image).splitlines()
    paths = [line for line in expected if re.match(rf'^{number}\s+/', line)]
    require(found == expected and len(paths) == 1, f'inode {number} 路径不同或存在硬链接。')
    name = paths[0].split(maxsplit=1)[1]
    require(name in RECOVERABLE, f'{name} 不在允许恢复的文件清单内。')
    mapping = debug(reference, f'imap {target}')
    location = re.search(r'located at block (\d+), offset (0x[0-9a-fA-F]+)', mapping)
    require(location and mapping == debug(image, f'imap {target}'), f'{name} 的 inode 位置不一致。')
    offset = int(location[1]) * 4096 + int(location[2], 16)
    info = debug(reference, f'stat {target}')
    require(offset % 256 == 0 and 0 < offset <= image.stat().st_size - 256, f'{name} 的 inode 偏移异常。')
    with reference.open('rb') as verified, image.open('r+b') as scratch:
        verified.seek(offset)
        scratch.seek(offset)
        good, damaged = verified.read(256), scratch.read(256)
        require(len(good) == len(damaged) == 256 and good[:8] == damaged[:8] and good[16:64] == damaged[16:64],
                f'{name} 的类型、长度、修改时间或数据位置有变化，不能恢复。')
        size = int.from_bytes(good[4:8], 'little')
        if name == '/bin/run-parts':
            require('Type: symlink' in info and 'Fast link dest: "busybox"' in info and size == 7,
                    'run-parts 不是已知的 busybox 符号链接。')
        else:
            extent = re.search(r'EXTENTS:\s+\(0(?:-\d+)?\):(\d+)(?:-(\d+))?\s*\Z', info)
            require('Type: regular' in info and extent and 'File ACL: 0' in info,
                    f'{name} 的数据布局不支持自动恢复。')
            first = int(extent[1])
            count = int(extent[2] or first) - first + 1
            require(count == (size + 4095) // 4096 and 0 < first < first + count <= image.stat().st_size // 4096,
                    f'{name} 数据范围异常。')
            verified.seek(first * 4096)
            scratch.seek(first * 4096)
            require(verified.read(count * 4096) == scratch.read(count * 4096), f'{name} 数据块已改变，拒绝套用旧元数据。')
        scratch.seek(offset)
        scratch.write(good)
    return name


def checked_root(old, work, job):
    image = old
    if 'needs_recovery' in root_info(old):
        print('在临时副本上回放 ext4 日志，保留原始镜像。')
        image = work / 'recovered.img'
        copy(old, image)
        run('e2fsck', '-p', '-E', 'journal_only', image, accepted=(0, 1))
    result = subprocess.run(['e2fsck', '-fn', image], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if result.returncode == 0:
        check_root(image)
        return image, False
    report = job / 'ext4-check.log'
    text = result.stdout.decode(errors='replace')
    report.write_text(text)
    print(f'ext4 完整检查发现异常，检查记录：{report}')
    numbers = re.findall(r'^Inode (\d+) passes checks, but checksum does not match inode\.', text, re.M)
    require(result.returncode in (4, 12) and 1 <= len(numbers) <= len(RECOVERABLE),
            '异常类型或数量超出自动恢复范围，原始备份已保留。')
    reference, stamp = verified_reference(job, work)
    for source in (image, reference):
        stats = root_info(source)
        require(re.search(r'^Block size:\s+4096$', stats, re.M) and re.search(r'^Inode size:\s+256$', stats, re.M),
                '不是受支持的 4096 字节块、256 字节 inode 布局。')
    if image == old:
        image = work / 'recovered.img'
        copy(old, image)
    with report.open('a') as record:
        record.write(f'\n参照已回读验证的镜像：{stamp}/ready.img\n')
        for number in numbers:
            name = restore_inode(image, reference, number)
            message = f'临时副本已恢复 inode {number}：{name}'
            print(message)
            record.write(message + '\n')
        record.write(run('e2fsck', '-fn', image))
        check_root(image)
        record.write(f'已通过完整检查，恢复后根分区 SHA-256: {digest(image)}\n')
    print('恢复副本已通过完整检查。原卡仍有元数据异常，before.img 未改动。')
    return image, True


def export_logs(image, dest):
    dest.mkdir(parents=True, exist_ok=True)
    for path, name in LOGS.items():
        extract(image, path, dest / name)
    for name in ('akars-boot.log', 'run_akars.log', 'root_akars.log'):
        if (dest / name).is_file():
            copy(dest / name, dest / 'akars.log')
            print(f'本次导出日志：{name}')
            break
    else:
        print('卡中没有本次启动日志，不会沿用电脑上旧的 akars.log。')


def archive_local(source, dest):
    require(not source.is_symlink(), f'备份源不能是符号链接 {source}')
    if source.is_dir():
        dest.mkdir(parents=True)
        for child in source.iterdir():
            archive_local(child, dest / child.name)
    else:
        copy(source, dest)


def publish(staged, job):
    previous = staged / 'rollback'
    targets = [Path(name) for name in ('aka00-rootfs.img', 'root', 'boot')]
    targets += [Path('logs') / name for name in (*LOGS.values(), 'akars.log')]
    archive = job / 'local-before'
    archive.mkdir()
    for relative in targets:
        dest = local_dir() / relative
        require(dest.resolve() == dest, f'目标不能是符号链接 {dest}')
        if dest.exists():
            archive_local(dest, archive / relative)
    moved, installed = [], []
    try:
        for relative in targets:
            dest = local_dir() / relative
            require(not dest.is_symlink(), f'目标不能是符号链接：{dest}')
            if dest.exists():
                old = previous / relative
                old.parent.mkdir(parents=True, exist_ok=True)
                dest.rename(old)
                moved.append(relative)
            source = staged / relative
            if source.exists():
                dest.parent.mkdir(parents=True, exist_ok=True)
                source.rename(dest)
                installed.append(relative)
    except BaseException:
        for relative in reversed(installed):
            (local_dir() / relative).rename(staged / relative)
        for relative in reversed(moved):
            (previous / relative).rename(local_dir() / relative)
        raise


def pull(fat, rootfs, image, job, staged):
    boot_files(fat, staged / 'boot')
    copy(rootfs, staged / 'aka00-rootfs.img')
    tree = staged / 'root'
    baseline = {}
    for name in EDITABLE:
        if extract(image, name, tree / name):
            baseline[name] = digest(tree / name)
    (tree / 'original.json').write_text(json.dumps(baseline, indent=2) + '\n')
    shutil.copytree(job / 'logs', staged / 'logs')
    publish(staged, job)


def replace_files(image, changes, work):
    if not changes:
        return
    commands = []
    for index, (name, source) in enumerate(changes.items()):
        data = source.read_bytes()
        require(data, f'空文件：{name}')
        if name == 'root/akars':
            require(data[:5] == b'\x7fELF\x02' and data[18:20] == b'\xf3\0', 'akars 不是 RISC-V 64 位程序')
        elif name.endswith('.cvimodel'):
            require(data.startswith(b'CviModel'), f'模型头错误：{name}')
        else:
            data = data.replace(b'\r\n', b'\n')
        path = work / f'new{index}'
        path.write_bytes(data)
        if name.endswith('.toml'):
            tomllib.loads(data.decode('utf-8'))
        elif name != 'root/akars' and EDITABLE[name] == '0755':
            run('sh', '-n', path)
        require('Type: regular' in debug(image, f'stat /{name}'), f'本地镜像中不存在常规文件 /{name}')
        commands.extend([f'rm /{name}', f'write new{index} /{name}',
                         f'set_inode_field /{name} mode 010{EDITABLE[name]}', f'dump /{name} check{index}'])
    run('debugfs', '-w', '-f', '/dev/stdin', image, cwd=work, input=('\n'.join(commands) + '\n').encode())
    for index, name in enumerate(changes):
        require(digest(work / f'new{index}') == digest(work / f'check{index}'), f'写入校验失败：{name}')
        require(re.search(r'Mode:\s+' + EDITABLE[name], debug(image, f'stat /{name}')), f'权限校验失败：{name}')
        print(f'更新 /{name}')


def snapshot(work, old):
    tree = local_dir() / 'root'
    manifest = tree / 'original.json'
    require(manifest.is_file(), '请先运行 01-卡到OS，获得可编辑的 card-tools/local/root 副本。')
    baseline = json.loads(manifest.read_text())
    require(baseline.keys() <= EDITABLE.keys() and 'root/akars' in baseline, '读卡清单无效，请重新读卡。')
    changes = {}
    for name, original in baseline.items():
        path = tree / name
        require(path.is_file(), f'缺少 {path}；不支持通过删除文件来删卡上内容。')
        if digest(path) != original:
            changes[name] = path
    source = local_dir() / 'aka00-rootfs.img'
    if not changes and digest(source) == digest(old):
        return old
    image = work / 'snapshot.img'
    copy(source, image)
    root_info(image)
    run('e2fsck', '-p', image, accepted=(0, 1))
    for name, path in changes.items():
        current = work / 'current'
        require(extract(image, name, current), f'镜像缺少 /{name}')
        require(digest(current) in (baseline[name], digest(path)), f'镜像和 card-tools/local/root 同时改动了 /{name}，请先合并。')
    replace_files(image, changes, work)
    return image


def build(work):
    print('正在交叉编译本地 akars 并打包安全配置…')
    env = os.environ.copy()
    env['PATH'] = f'{Path.home()}/.cargo/bin:' + env['PATH']
    env.setdefault('AKARS_TOOLCHAIN_DIR', str(Path.home() / '.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0'))
    env['AKARS_OUTPUT_DIR'] = str(work / 'build')
    env['CARGO_NET_OFFLINE'] = 'true'
    for script in ('race-cross.sh', 'build-rootfs.sh'):
        run('bash', f'scripts/{script}', cwd=APP, env=env)
    image = work / 'build/aka00-offline.ext4'
    local = APP / 'models' / Path(MODEL).name
    if local.is_file() and extract(image, MODEL, work / 'model') and digest(local) != digest(work / 'model'):
        replace_files(image, {MODEL: local}, work)
    return image


def remove_factory_ap(image, work):
    stock = Path(os.environ.get('AKA00_FACTORY_ROOTFS') or local_dir() / 'aka00-rootfs.orig.img').expanduser()
    commands = []
    for filename in FACTORY_AP:
        name = 'root/AKA-00/' + filename
        if 'File not found' in debug(image, f'stat /{name}'):
            continue
        if not commands:
            require(stock.is_file() and digest(stock) == '3ae3b80bbebc60388f6ac5fbe9651722036b6b3f7b2c609948dbab172b196026',
                    '需要原厂对照镜像来确认旧热点组件。请设置 AKA00_FACTORY_ROOTFS 或提供 card-tools/local/aka00-rootfs.orig.img。')
        require(extract(stock, name, work / 'factory-file') and extract(image, name, work / 'legacy-file')
                and digest(work / 'factory-file') == digest(work / 'legacy-file'),
                f'/{name} 已定制，保留原始备份并停止自动清理。')
        commands.append('rm /' + name)
    if not commands:
        return image
    cleaned = work / 'offline.img'
    copy(image, cleaned)
    run('debugfs', '-w', '-f', '/dev/stdin', cleaned, input=('\n'.join(commands) + '\n').encode())
    run('e2fsck', '-fp', '-E', 'discard', cleaned, accepted=(0, 1))
    run('e2fsck', '-fn', cleaned)
    check_root(cleaned)
    print(f'已从离线副本清理 {len(commands)} 个原厂热点与备用网页服务文件，原始备份保持不变。')
    return cleaned


def verify_offline(image):
    for name in (*RETIRED_FILES, *('root/AKA-00/' + filename for filename in FACTORY_AP)):
        require('File not found' in debug(image, f'stat /{name}'), f'镜像残留已停用的调试文件 /{name}')
    require('Fast link dest: "chenlongos-init"' in debug(image, 'stat /usr/bin/starry-run-case-tests'),
            '启动入口与本车不一致')
    hook = debug(image, 'cat /usr/bin/chenlongos-init')
    require('#!/bin/sh' in hook and not re.search(r'(?i)wifi|dropbear|aka00-ssh|wpa_supplicant|hostapd|init_ap_web', hook),
            '启动入口包含已停用的调试服务')


def vendor_boot(work, kernel, tree, *, wired=False):
    folder = work / 'vendor'
    folder.mkdir()
    run('dumpimage', '-T', 'flat_dt', '-p', '0', '-o', folder / 'kernel.bin', kernel)
    require(0 < (folder / 'kernel.bin').stat().st_size <= 0x81800000 - 0x80200000, '内核装载区域重叠')
    copy(tree, folder / 'aka-00-sg2002.dtb')
    template = (ROOT / 'card-tools/boot.its').read_text()
    if wired:
        template = template.replace('StarryOS offline', 'StarryOS wired12')
    (folder / 'boot.its').write_text(template)
    epoch = int(run('fdtget', '-t', 'x', kernel, '/', 'timestamp').strip(), 16)
    run('mkimage', '-f', 'boot.its', 'boot.sd', cwd=folder, env=dict(os.environ, SOURCE_DATE_EPOCH=str(epoch)))
    fit = folder / 'boot.sd'
    require(run('fdtget', fit, '/configurations', 'default').strip() == VENDOR_CONFIG, '启动项不匹配')
    for index, (key, source) in enumerate((('kernel', folder / 'kernel.bin'), ('fdt', tree))):
        selected = run('fdtget', fit, '/configurations/' + VENDOR_CONFIG, key).strip()
        node = '/images/' + selected
        if key == 'kernel':
            for field in ('load', 'entry'):
                require(run('fdtget', '-t', 'x', fit, node, field).strip() == '80200000', '内核地址错误')
        output = folder / ('checked-' + key)
        run('dumpimage', '-T', 'flat_dt', '-p', str(index), '-o', output, fit)
        words = run('fdtget', '-t', 'x', fit, node + '/hash-1', 'value').split()
        recorded = ''.join(f'{int(word, 16):08x}' for word in words)
        require(digest(output) == digest(source) == recorded, f'boot.sd 中的 {key} 校验失败')
    return fit


def update_boot(fat, work, kernel, boot_dir, *, wired=False):
    original = work / 'boot-before'
    boot_files(fat, original)
    run('bash', ROOT / 'kernel/verify-fit.sh', kernel)
    payload = kernel.read_bytes()
    markers = (b'AKA00-Debug', b'aka00_wifi_boot', b'SDIO1 HW init', b'wlan0 device registered')
    require(not any(marker in payload for marker in markers), '拒绝写入带热点功能的内核')
    require((b'wired12' in payload) == wired, '有线内核与启动模式不匹配')
    sources = {name: boot_dir / name for name in BOOT}
    sources['starryos.uimg'] = kernel
    if digest(sources['fip.bin']) == VENDOR_FIP:
        sources['boot.sd'] = vendor_boot(work, kernel, sources['aka-00-sg2002.dtb'], wired=wired)
    changed = False
    if 'boot.sd' not in sources and (original / 'boot.sd').exists():
        require(digest(sources['fip.bin']) == '67f3e4c27cb06fbd16247051303cbb5cc1c6f7d22589b7c49d82657378a17971',
                '未知启动固件，无法安全更新 boot.sd')
        run('mdel', '-i', fat, '::/boot.sd')
        changed = True
    for name, source in sources.items():
        if name == 'starryos.uimg.orig' and not source.exists():
            continue
        data = source.read_bytes()
        if name.endswith('.dtb') or name.endswith('.orig'):
            require(data.startswith(bytes.fromhex('d00dfeed')), f'文件头不正确：{name}')
        elif name == 'fip.bin':
            require(data.startswith(b'CVBL01'), 'fip.bin 文件头不正确')
        elif name == 'boot_cmd.txt':
            require(b'starryos.uimg' in data and b'aka-00-sg2002.dtb' in data, '启动命令未引用内核或设备树')
        if not (original / name).exists() or digest(source) != digest(original / name):
            print(f'更新 BOOT/{name}')
            run('mcopy', '-o', '-i', fat, source, f'::/{name}')
            changed = True
    if not changed:
        return
    if run('fsck.fat', '-n', fat, accepted=(0, 1)).find('Leaving filesystem unchanged') >= 0:
        print('启动分区需要检查，正在修复工作副本，原卡备份不变。')
        run('fsck.fat', '-a', fat, accepted=(0, 1))
    run('fsck.fat', '-n', fat)
    verified = work / 'boot-after'
    boot_files(fat, verified)
    for name, source in sources.items():
        if source.exists():
            require(digest(verified / name) == digest(source), f'启动文件校验失败：{name}')


def stage(mode, job):
    backup = job / 'before.img'
    with tempfile.TemporaryDirectory(prefix='aka-card-') as folder:
        work = Path(folder)
        fat, old = split_card(backup, work)
        readable, repaired = checked_root(old, work, job)
        baseline = readable if repaired else old
        race_mode = next((v for v in ('p3', 'p2', 'p0') if mode == 'pull'
                          and extract(readable, 'root/aka00-race-' + v, job / 'logs/race.json')), None)
        if race_mode:
            for name in ('race.log', 'control.csv', 'map.csv', 'race.log.prev', 'control.csv.prev',
                         'map.csv.prev', 'akars.toml'):
                extract(readable, 'root/' + name, job / 'logs' / name)
            (job / 'race-only').write_text('P0\n' if race_mode == 'p0' else race_mode.upper() + '-race\n')
            print('已识别比赛版，保留本机离线镜像。')
            return
        export_logs(readable, job / 'logs')
        if mode == 'pull':
            hook = work / 'startup'
            if extract(readable, 'usr/bin/chenlongos-init', hook) and b'/etc/init.d/aka00-wired' in hook.read_bytes():
                (job / 'wired-only').write_text('wired12\n')
                print('已备份有线版和日志，保留本机离线镜像，调试主机密钥仅保存在原始备份中。')
                return
            cleaned = remove_factory_ap(readable, work)
            verify_offline(cleaned)
            with tempfile.TemporaryDirectory(prefix='.card-pull-', dir=ROOT) as staging:
                pull(fat, baseline if cleaned == readable else cleaned, cleaned, job, Path(staging))
            return
        boot = local_dir() / 'boot'
        update_boot(fat, work, boot / 'starryos.uimg', boot)
        image = build(work) if mode == 'build' else snapshot(work, baseline)
        if image != old:
            check_root(image)
            run('e2fsck', '-fn', image)
            readable = image
        cleaned = remove_factory_ap(readable, work)
        verify_offline(cleaned)
        if cleaned != readable:
            image = cleaned
        require(extract(readable, 'root/akars', work / 'akars'), '缺少可执行文件')
        print(f'待部署 akars SHA-256：{digest(work / "akars")}')
        assemble(backup, job / 'ready.img', fat, image)


def assemble(backup, ready, fat, image):
    require(fat.stat().st_size == 60 * MIB and image.stat().st_size == 100 * MIB, '分区大小异常')
    with backup.open('rb') as source, ready.open('xb') as output:
        prefix = source.read(MIB)
        output.write(prefix)
        for partition in (fat, image):
            with partition.open('rb') as body:
                shutil.copyfileobj(body, output)
        output.flush()
        os.fsync(output.fileno())
    require(ready.stat().st_size == 161 * MIB, '待写入镜像大小异常')
    with ready.open('rb') as result:
        require(result.read(MIB) == prefix, '分区表校验失败')
        for partition in (fat, image):
            actual = hashlib.sha256(result.read(partition.stat().st_size)).hexdigest()
            require(actual == digest(partition), f'待写分区校验失败：{partition.name}')


def main():
    mode, stamp = sys.argv[1:]
    require(mode in ('check', 'check-pull', 'pull', 'snapshot', 'build') and re.fullmatch(r'\d{8}-\d{6}-\d{3}', stamp), '参数错误')
    cache = Path.home() / '.cache/akars-card-tools/usr'
    tools = Path(os.environ.get('WS_C_BUILD', Path.home() / 'workstream-c')) / 'tools/usr'
    os.environ['PATH'] = f'{tools}/bin:{cache}/bin:{cache}/sbin:/usr/sbin:' + os.environ['PATH']
    os.environ['LD_LIBRARY_PATH'] = f'{tools}/lib/x86_64-linux-gnu:' + os.environ.get('LD_LIBRARY_PATH', '')
    os.environ['LC_ALL'] = 'C'
    commands = ('debugfs', 'e2fsck', 'mcopy', 'mdir')
    if mode not in ('check-pull', 'pull'):
        commands += ('mdel', 'fsck.fat', 'mkimage', 'dumpimage', 'fdtget')
    for tool in commands:
        require(shutil.which(tool), f'WSL Ubuntu 缺少 {tool}，请参照刷卡说明准备工具。')
    if mode == 'check':
        inputs = [local_dir() / 'aka00-rootfs.img', *(local_dir() / 'boot' / n for n in BOOT if not n.endswith('.orig'))]
        for path in inputs:
            require(path.is_file(), f'缺少 {path}，请先用 01 读取本车离线卡。')
    store = backup_store()
    if mode not in ('check', 'check-pull'):
        stage(mode, backup_job(store, stamp))


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(f'同步中止：{error}')
