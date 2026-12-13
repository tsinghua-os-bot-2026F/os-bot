import os
from pathlib import Path
import re
import secrets
import shutil
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from stage import (BOOT, EDITABLE, LOGS, ROOT, VENDOR_FIP, assemble, backup_job, backup_store, boot_files,
                   check_root, checked_root, copy, debug, digest, export_logs, extract,
                   remove_factory_ap, replace_files, require, run, split_card, update_boot, vendor_boot, verify_offline)

HERE = ROOT / 'card-tools/wired'
OUT = ROOT / 'workstream-c/out/wired'
HOST = Path.home() / '.local/share/aka00-wired'
CLIENT = ROOT.parents[1] / '.ssh'
INIT = 'usr/bin/chenlongos-init'
TREE = 'aka-00-sg2002.dtb'
TREE_SHA = '15cfedde72d0cdb1d14a60481762b9b6f9adf9de26ae8d892e0dcbc9979951d9'
ASSETS = {
    'usr/sbin/dropbear': 'a1a64615366e9555e884947f4073e51f09ad9bda5fab6d707ecf839ee8c3a734',
    'usr/bin/scp': 'f0d19247ddd2ffe8aef9099ea68a12ca52c0184a7eb27aaf27fa3d221ceb23f2',
    'usr/libexec/sftp-server': '883758a289612c2cb6fe8828cc70f2e68c6dae3f7955539fbb1f33a7f67b9da1',
    'usr/libexec/dropbear.LICENSE': 'a99ce657d790b761c132ee7e0de18edb437ae6361e536d991c6a12f36e770445',
    'usr/libexec/openssh.LICENCE': '5bb5b160726ef5756e4f32fe95b35249c294962419650f48d05134b486d27ccb',
    'etc/passwd': '31a5c5aee3f5327950bbcff806857c436e3bd55b402946226da3fd377e80ad2f',
    'etc/group': 'a9a579ce3fc0bf6fb139edb2b2ca9153a8b32343b5ecd852adb9501ffb847472',
    'etc/shells': 'a769faefd4d6187be0b7f25439217860168d3c8cb5b6b9e09b5943bef9dca8ec',
}


def environment():
    os.umask(0o077)
    tools = Path.home() / 'workstream-c/tools/usr'
    cache = Path.home() / '.cache/akars-card-tools/usr'
    os.environ['PATH'] = f'{tools}/bin:{cache}/bin:{cache}/sbin:/usr/sbin:' + os.environ['PATH']
    os.environ['LD_LIBRARY_PATH'] = f'{tools}/lib/x86_64-linux-gnu:' + os.environ.get('LD_LIBRARY_PATH', '')
    os.environ['LC_ALL'] = 'C'


def kernel_image(r3=False):
    for tool in ('mkimage', 'dumpimage', 'fdtget'):
        require(shutil.which(tool), 'WSL Ubuntu 缺少 ' + tool)
    output = OUT.with_name('wired-r3') if r3 else OUT
    kernel = output / 'starryos.uimg'
    require((output / 'SHA256SUMS').read_text().strip() == digest(kernel) + '  starryos.uimg', '内核摘要错误')
    run('bash', ROOT / 'workstream-c/verify-fit.sh', kernel)
    payload = kernel.read_bytes()
    require((b'cvi-camera jpu-v3-' in payload) == r3, '所选内核与相机版本不符')
    require(all(marker in payload for marker in (b'wired12', b'cvitek,ethernet', b'aka00_eth',
                                                 b'mode=poll-single', b'SDHCI FIFO timeout')), '内核缺少有线或存储支持')
    require(not any(marker in payload for marker in (b'aka00_wifi_boot', b'SDIO1 HW init', b'wlan0 device registered')),
            '有线版不应加载无线网卡')
    return kernel


def package_boot():
    kernel = kernel_image()
    tree = ROOT / TREE
    require(digest(tree) == TREE_SHA, '设备树与本车不匹配')
    with tempfile.TemporaryDirectory(prefix='aka-boot-') as folder:
        boot = vendor_boot(Path(folder), kernel, tree, wired=True)
        copy(boot, OUT / 'boot.sd')
        (OUT / 'boot.txt').write_text(run('dumpimage', '-l', boot))
        (OUT / 'boot.sd.sha256').write_text(digest(boot) + '  boot.sd\n')
        print('wired12 boot.sd', digest(boot))


def check(r3=False):
    kernel = kernel_image(r3)
    for tool in ('debugfs', 'e2fsck', 'mcopy', 'mdir', 'fsck.fat'):
        require(shutil.which(tool), 'WSL Ubuntu 缺少 ' + tool)
    for name, expected in ASSETS.items():
        require(digest(HERE / 'assets' / name) == expected, '有线工具校验失败 ' + name)
    for name in ('chenlongos-init', 'aka00-wired'):
        require(b'\r' not in (HERE / name).read_bytes(), '请按 Linux LF 格式保存 ' + name)
        run('sh', '-n', HERE / name)
    require((CLIENT / 'aka00_wired_ed25519').is_file(), '缺少电脑端 SSH 密钥')
    require((HOST / 'host_ed25519').is_file() and (HOST / 'host_ed25519').stat().st_mode & 0o077 == 0,
            '主机密钥缺失或权限错误')
    require(digest(HOST / 'known_hosts') == digest(CLIENT / 'aka00_wired_hosts'), '主机公钥记录不一致')
    public = (CLIENT / 'aka00_wired_ed25519.pub').read_text().strip()
    require(re.fullmatch(r'ssh-ed25519 [A-Za-z0-9+/=]+(?: [^\r\n]*)?', public), '电脑公钥格式错误')
    print(kernel.parent.name, 'FIT、工具、SSH 配置预检通过')
    return kernel


def contents(work):
    files = {name: (HERE / 'assets' / name, '0755' if name.endswith(('dropbear', 'scp', 'sftp-server')) else '0644')
             for name in ASSETS}
    seed = work / 'fresh-seed'
    seed.write_bytes(secrets.token_bytes(32))
    files.update({
        'etc/dropbear/host_ed25519': (HOST / 'host_ed25519', '0600'),
        'etc/dropbear/seed': (seed, '0600'),
        'root/.ssh/authorized_keys': (CLIENT / 'aka00_wired_ed25519.pub', '0600'),
        'etc/init.d/aka00-wired': (HERE / 'aka00-wired', '0755'),
    })
    return files


def install(image, work):
    files = contents(work)
    before = work / 'previous-init'
    require(extract(image, INIT, before), '缺少启动入口')
    previous = before.read_bytes().replace(b'\r\n', b'\n')
    wired = previous == (HERE / 'chenlongos-init').read_bytes().replace(b'\r\n', b'\n')
    if not wired:
        verify_offline(image)
        require(previous == (ROOT / 'akars/scripts/round4-standby-init').read_bytes().replace(b'\r\n', b'\n'),
                '仅接收本车手动待机版，拒绝覆盖自定义开机脚本。')
    require('Fast link dest: "chenlongos-init"' in debug(image, 'stat /usr/bin/starry-run-case-tests'),
            '启动入口不匹配')
    require('File not found' in debug(image, 'stat /root/disable-ssh'), '卡上手动禁用了 SSH，保留原样。')
    commands = []
    for folder in ('etc/dropbear', 'root/.ssh'):
        stat = debug(image, 'stat /' + folder)
        if 'File not found' in stat:
            commands.extend([f'mkdir /{folder}', f'set_inode_field /{folder} mode 040700'])
        else:
            require(wired and 'Type: directory' in stat and re.search(r'Mode:\s+0700\b', stat), '目录异常 ' + folder)
    for index, (name, (source, mode)) in enumerate(files.items()):
        stat = debug(image, 'stat /' + name)
        if 'File not found' not in stat:
            existing = work / f'existing{index}'
            require(wired and re.search(r'Links:\s+1\b', stat) and extract(image, name, existing), '拒绝覆盖 ' + name)
            if name not in ('etc/dropbear/seed', 'etc/init.d/aka00-wired'):
                require(digest(existing) == digest(source), '卡上已有不同的文件 ' + name)
            commands.append(f'rm /{name}')
        copy(source, work / f'asset{index}')
        commands.extend([f'write asset{index} /{name}', f'set_inode_field /{name} mode 010{mode}'])
    run('debugfs', '-w', '-f', '/dev/stdin', image, cwd=work, input=('\n'.join(commands) + '\n').encode())
    for name, (source, mode) in files.items():
        require(extract(image, name, work / 'verify') and digest(work / 'verify') == digest(source)
                and re.search(r'Mode:\s+' + mode, debug(image, 'stat /' + name)), '文件校验失败 ' + name)
    for folder in ('etc/dropbear', 'root/.ssh'):
        require(re.search(r'Mode:\s+0700\b', debug(image, 'stat /' + folder)), '权限错误 ' + folder)
    replace_files(image, {INIT: HERE / 'chenlongos-init'}, work)
    check_root(image)
    print(run('e2fsck', '-fn', image))


def app_hashes(image, work):
    names = (set(EDITABLE) | set(LOGS)) - {INIT}
    return {name: digest(work / 'item') for name in sorted(names) if extract(image, name, work / 'item')}


def prepare(job, r3):
    kernel = check(r3)
    backup = job / 'before.img'
    require(not (job / 'ready.img').exists(), '候选镜像已经存在')
    with tempfile.TemporaryDirectory(prefix='aka-wired-') as folder:
        work = Path(folder)
        fat, original = split_card(backup, work)
        current, _ = checked_root(original, work, job)
        export_logs(current, job / 'logs')
        boot = work / 'existing'
        boot_files(fat, boot)
        require(digest(boot / 'fip.bin') == VENDOR_FIP and digest(boot / TREE) == TREE_SHA,
                '固件或设备树与本车 v0.6 不匹配')
        require(all((boot / name).is_file() for name in BOOT), '启动文件不完整')
        hashes = app_hashes(current, work)
        require({'root/akars', 'root/akars.toml', 'etc/init.d/chenlongos-akars'} <= hashes.keys(), '卡上缺少应用或配置')
        image = remove_factory_ap(current, work)
        install(image, work)
        require(hashes == app_hashes(image, work), '应用、模型、配置或日志被修改')
        print('保留原卡应用及配置', len(hashes), hashes['root/akars.toml'])
        update_boot(fat, work, kernel, boot, wired=True)
        run('fsck.fat', '-n', fat)
        assemble(backup, job / 'ready.img', fat, image)
        print(kernel.parent.name, 'ready', digest(job / 'ready.img'))


def main():
    if sys.argv[1:] == ['boot']:
        package_boot()
        return
    action, stamp = sys.argv[1:]
    r3 = action.endswith('-r3')
    action = action.removesuffix('-r3')
    require(re.fullmatch(r'\d{8}-\d{6}-\d{3}', stamp) and action in ('check', 'wired'), '参数错误')
    store = backup_store()
    if action == 'check':
        check(r3)
    else:
        prepare(backup_job(store, stamp), r3)


if __name__ == '__main__':
    environment()
    try:
        main()
    except (OSError, ValueError, RuntimeError) as error:
        sys.exit(f'有线版打包中止，{error}')
