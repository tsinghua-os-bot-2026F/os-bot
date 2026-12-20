import os
from pathlib import Path
import re
import secrets
import shutil
import sys
import tempfile
import tomllib

sys.path.insert(0, str(Path(__file__).resolve().parent))
from stage import (BOOT, BOOT_INPUTS, BASE_SHA, verified_base, EDITABLE, LOGS, ROOT, VENDOR_FIP, assemble, backup_job, backup_store, boot_files,
                   check_root, checked_root, copy, debug, digest, export_logs, extract,
                   remove_factory_ap, replace_files, require, root_info, run, split_card, update_boot, vendor_boot, verify_offline)

HERE = ROOT / 'card-tools/wired'
OUT = ROOT / 'kernel/out/wired'
FEEDBACK_APP = ROOT / 'akars/target/perception/akars'
FEEDBACK_PROBE = OUT.with_name('wired-feedback') / 'vector-check'
P0 = ROOT / 'akars/profiles/06-p0.toml'
P3 = ROOT / 'akars/profiles/09-p3.toml'
P2 = ROOT / 'akars/profiles/08-p2.toml'
P2_APP = ROOT / 'akars/target/upload/p2/akars'
P2_FALLBACK = P2
HOST = Path.home() / '.local/share/aka00-wired'
CLIENT = ROOT.parents[1] / '.ssh'
INIT = 'usr/bin/chenlongos-init'
SERVICE = 'etc/init.d/chenlongos-akars'
MODEL_SERVICE = ROOT / 'akars/scripts/chenlongos-akars.init'
KNOWN_SERVICES = {
    'd6a887226a4989e3d1efdf000f6e589f8319d4acc99ee727dbe65a1447f112fd',
    'e768699cc2138afd8eb3b77d2902e201b13388c7f55e80e6effdfe07b7447a4f',
    'e7a0084dea0088cfae918dc3bbb625a62cd13ddc903f23abc5a99916813a45d1',
}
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
    cargo = Path(os.environ.get('CARGO_HOME') or Path.home() / '.cargo') / 'bin'
    os.environ['PATH'] = f'{tools}/bin:{cache}/bin:{cache}/sbin:{cargo}:/usr/sbin:' + os.environ['PATH']
    os.environ['LD_LIBRARY_PATH'] = f'{tools}/lib/x86_64-linux-gnu:' + os.environ.get('LD_LIBRARY_PATH', '')
    os.environ['LC_ALL'] = 'C'


def kernel_image(r3=False, hybrid=False, feedback=False):
    for tool in ('mkimage', 'dumpimage', 'fdtget'):
        require(shutil.which(tool), 'WSL Ubuntu 缺少 ' + tool)
    require(not (r3 and hybrid), '请选择一个有线版本')
    output = OUT.with_name('wired-feedback' if feedback else 'wired-hybrid' if hybrid else 'wired-r3' if r3 else 'wired')
    kernel = output / 'starryos.uimg'
    require(kernel.is_file() and (output / 'SHA256SUMS').is_file(),
            f'缺少 {output.name} 产物，请先运行 bash kernel/build.sh {output.name}')
    require((output / 'SHA256SUMS').read_text().strip() == digest(kernel) + '  starryos.uimg', '内核摘要错误')
    run('bash', ROOT / 'kernel/verify-fit.sh', kernel)
    payload = kernel.read_bytes()
    require((b'cvi-camera jpu-v3-' in payload) == (r3 or hybrid or feedback), '所选内核与相机版本不符')
    require((b'[aka00-hybrid]' in payload) == (hybrid or feedback), '所选内核与混合加载模式不符')
    if hybrid or feedback:
        run(sys.executable, '-IB', ROOT / 'kernel/verify/check_hybrid.py', kernel)
    if feedback:
        require(all(marker in payload for marker in (b'rr_slice_us=1000', b'UVC invalid exposure range',
                                                      b'UVC automatic exposure mode unavailable')),
                '缺少调度或曝光驱动标记')
    require(all(marker in payload for marker in (b'wired12', b'cvitek,ethernet', b'aka00_eth',
                                                 b'mode=poll-single', b'SDHCI FIFO timeout')), '内核缺少有线或存储支持')
    require(not any(marker in payload for marker in (b'aka00_wifi_boot', b'SDIO1 HW init', b'wlan0 device registered')),
            '有线版不应加载无线网卡')
    return kernel


def package_boot(hybrid=False, feedback=False):
    kernel = kernel_image(hybrid=hybrid, feedback=feedback)
    output = kernel.parent
    tree = BOOT_INPUTS / TREE
    require(digest(tree) == TREE_SHA, '设备树与本车不匹配')
    with tempfile.TemporaryDirectory(prefix='aka-boot-') as folder:
        boot = vendor_boot(Path(folder), kernel, tree, wired=True)
        copy(boot, output / 'boot.sd')
        (output / 'boot.txt').write_text(run('dumpimage', '-l', boot))
        (output / 'boot.sd.sha256').write_text(digest(boot) + '  boot.sd\n')
        print(output.name, 'boot.sd', digest(boot))


def check(r3=False, hybrid=False, feedback=False, rebuild=False, profile=False, p3_profile=False, p2_profile=False):
    require(not rebuild or (feedback and hybrid), '重建只支持有线向量修复版')
    require(not profile or (feedback and not rebuild), 'P0 配置更新只支持有线向量保留更新')
    require(not p3_profile or (feedback and not rebuild and not profile), 'P3 配置更新只支持有线向量保留更新')
    require(not p2_profile or (feedback and not rebuild and not profile and not p3_profile),
            'P2 配置更新只支持有线向量保留更新')
    kernel = kernel_image(r3, hybrid, feedback)
    if feedback:
        require(FEEDBACK_APP.is_file(), '缺少配套 AKARS，请先运行 bash akars/scripts/build-perception.sh')
        run(sys.executable, '-IB', ROOT / 'kernel/verify/check_vector_elf.py', kernel, FEEDBACK_APP)
        app = FEEDBACK_APP.read_bytes()
        require(app[:5] == b'\x7fELF\x02' and app[18:20] == b'\xf3\0'
                and all(s in app for s in (b'cam_auto_wb', b'[encoder-summary]', b'braking for fresh encoder samples')),
                '请用 akars/scripts/build-perception.sh 重编含编码器和曝光修复的 akars')
        print('配套 /root/akars SHA-256', digest(FEEDBACK_APP))
        require(FEEDBACK_PROBE.is_file() and FEEDBACK_PROBE.with_suffix('.sha256').is_file()
                and FEEDBACK_PROBE.with_suffix('.sha256').read_text().strip() == digest(FEEDBACK_PROBE) + '  vector-check'
                and b'XTHEAD_PROBE_PASS' in FEEDBACK_PROBE.read_bytes(),
                '向量自检程序缺失或摘要不匹配，请运行 bash race/build.sh p2 生成经过验证的探针')
        print('配套 /root/vector-check SHA-256', digest(FEEDBACK_PROBE))
    if profile or rebuild:
        require(P0.is_file(), f'缺少配置 {P0}')
        config = tomllib.loads(P0.read_text(encoding='utf-8'))
        chassis, bucket, motor, camera = (config[key] for key in ('chassis', 'bucket', 'motor', 'camera'))
        require(chassis['lock_exposure'] is False and chassis['cam_exposure_100us'] == 0
                and config['grab']['settled_width_px'] == 308 and config['grab']['grab_offset_px'] == 64
                and config['grab']['grab_area_max'] == 0.43
                and chassis['far_ball_review'] and chassis['chase_speed_far'] == 85
                and chassis['brake_lookahead_ms'] == 100 and bucket['approach_speed'] == 85
                and bucket['predictive_approach'] and motor['speed_scale'] == 80
                and motor['min_speed'] == 18 and camera['ground_min_down'] == 0.010,
                'P0 配置不含预期的实测迭代设置')
        run('cargo', '+stable', 'run', '--offline', '--locked', '--bin', 'akars', '--',
            'map-check', P0, cwd=ROOT / 'akars')
        print('最新 06-P0 配置 SHA-256', digest(P0))
    if p3_profile:
        require(P3.is_file() and P2_FALLBACK.is_file(), 'P3 源配置或 P2 回退配置缺失')
        config = tomllib.loads(P3.read_text(encoding='utf-8'))
        require(config['planner']['carry_guard'] is True and config['planner']['carry_detour'] is True
                and config['world_map']['dual_red_buckets'] is True
                and config['world_map']['transport_ball_interval'] == 1
                and config['chassis']['lock_exposure'] is False
                and config['chassis']['cam_exposure_100us'] == 0
                and config['grab']['settled_width_px'] == 308
                and config['grab']['grab_area_max'] == 0.43
                and config['camera']['claw_mask'] == [0.28, 0.0, 0.72, 1.0]
                and config['arm']['lift_turn_delay_ms'] == 350
                and config['bucket']['approach_speed'] == 85 and config['bucket']['search_speed'] == 42
                and config['planner']['exit_straight_mm'] == 110.0,
                'P3 配置不满足携球守卫、搜索速度或退桶距离要求')
        p2 = tomllib.loads(P2_FALLBACK.read_text(encoding='utf-8'))
        require(p2['chassis']['lock_exposure'] is False and p2['grab']['settled_width_px'] == 308
                and p2['grab']['grab_area_max'] == 0.43
                and p2['camera']['claw_mask'] == config['camera']['claw_mask'],
                '随卡保留的 P2 回退配置与当前 P2 不一致')
        run('cargo', '+stable', 'run', '--offline', '--locked', '--bin', 'akars', '--',
            'map-check', P3, cwd=ROOT / 'akars')
        print('P3 09-p3 配置检查通过', digest(P3))
    if p2_profile:
        require(P2.is_file() and P2_APP.is_file(), 'P2 配置或当前源码编译的 P2 AKARS 缺失，请先运行 akars/scripts/upload-profile.ps1 P2 -BuildOnly')
        app = P2_APP.read_bytes()
        require(app[:5] == b'\x7fELF\x02' and app[18:20] == b'\xf3\0'
                and all(s in app for s in (b'cam_auto_wb', b'[encoder-summary]', b'braking for fresh encoder samples')),
                'P2 AKARS 架构或编码器/曝光修复标记不匹配，请重新运行 akars/scripts/upload-profile.ps1 P2 -BuildOnly')
        config = tomllib.loads(P2.read_text(encoding='utf-8'))
        require(config['world_map']['dual_red_buckets'] is True
                and config['chassis']['multi_ball'] is True
                and config['planner']['smart_exit'] is True,
                'P2 配置未启用双桶多球全局规划')
        run('cargo', '+stable', 'run', '--offline', '--locked', '--bin', 'akars', '--',
            'map-check', P2, cwd=ROOT / 'akars')
        print('P2 08-p2 配置及当前 AKARS 检查通过', digest(P2_APP), digest(P2))
    if rebuild:
        run('e2fsck', '-fn', verified_base())
        run(sys.executable, '-IB', ROOT / 'akars/scripts/check_p01.py')
        print('重建基线和 P0 配置校验通过', digest(P0))
    for tool in ('debugfs', 'e2fsck', 'mcopy', 'mdir', 'fsck.fat'):
        require(shutil.which(tool), 'WSL Ubuntu 缺少 ' + tool)
    for name, expected in ASSETS.items():
        require(digest(HERE / 'assets' / name) == expected, '有线工具校验失败 ' + name)
    scripts = [HERE / 'chenlongos-init', HERE / 'aka00-wired']
    if hybrid:
        scripts.extend([HERE / 'chenlongos-hybrid', MODEL_SERVICE])
    for script in scripts:
        require(b'\r' not in script.read_bytes(), '请按 Linux LF 格式保存 ' + script.name)
        run('sh', '-n', script)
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


def install(image, work, hybrid=False, feedback=False, profile=False, p3_profile=False, p2_profile=False):
    files = contents(work)
    if feedback:
        files['root/vector-check'] = (FEEDBACK_PROBE, '0755')
    if p3_profile:
        files['root/akars-p2.toml'] = (P2_FALLBACK, '0644')
    before = work / 'previous-init'
    require(extract(image, INIT, before), '缺少启动入口')
    previous = before.read_bytes().replace(b'\r\n', b'\n')
    standard = (HERE / 'chenlongos-init').read_bytes().replace(b'\r\n', b'\n')
    wired = previous in (standard, standard.split(b'if [ -x /root/warmup.sh ]')[0],
                         (HERE / 'chenlongos-hybrid').read_bytes())
    if not wired:
        verify_offline(image)
        standby = (ROOT / 'akars/scripts/standby-init').read_bytes().replace(b'\r\n', b'\n')
        require(previous in (standby, standby.split(b'if [ -x /root/warmup.sh ]')[0]),
                '仅接收本车手动待机版，拒绝覆盖自定义开机脚本。')
    changes = {INIT: HERE / ('chenlongos-hybrid' if hybrid else 'chenlongos-init')}
    if feedback:
        changes['root/akars'] = FEEDBACK_APP
    if p2_profile:
        changes['root/akars'] = P2_APP
        changes['root/akars.toml'] = P2
    if profile:
        changes['root/akars.toml'] = P0
    if p3_profile:
        changes['root/akars.toml'] = P3
    if hybrid:
        service = work / 'previous-service'
        require(extract(image, SERVICE, service) and digest(service) in KNOWN_SERVICES | {digest(MODEL_SERVICE)},
                '控制服务有自定义修改，拒绝覆盖。')
        changes[SERVICE] = MODEL_SERVICE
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
            if name == 'root/vector-check':
                require(b'XTHEAD_PROBE_PASS' in existing.read_bytes(), '卡上已有未知的文件 ' + name)
            elif name not in ('etc/dropbear/seed', 'etc/init.d/aka00-wired'):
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
    replace_files(image, changes, work)
    check_root(image)
    print(run('e2fsck', '-fn', image))


def app_hashes(image, work):
    names = (set(EDITABLE) | set(LOGS)) - {INIT}
    return {name: digest(work / 'item') for name in sorted(names) if extract(image, name, work / 'item')}


def prepare(job, r3=False, hybrid=False, feedback=False, rebuild=False, profile=False, p3_profile=False, p2_profile=False):
    kernel = check(r3, hybrid, feedback, rebuild, profile, p3_profile, p2_profile)
    backup = job / 'before.img'
    require(not (job / 'ready.img').exists(), '候选镜像已经存在')
    with tempfile.TemporaryDirectory(prefix='aka-wired-') as folder:
        work = Path(folder)
        fat, original = split_card(backup, work)
        if rebuild:
            # Only use this path after explicit selection. Never repair the backup.
            root_info(original)
            current = work / 'local-base.img'
            copy(verified_base(), current)
            require(digest(current) == BASE_SHA, '本地根分区已变化')
            require('File not found' in debug(original, 'stat /root/disable-ssh'),
                    '无法确认卡上允许有线调试，已停止重建。')
            replace_files(current, {'root/akars.toml': P0}, work)
            run('debugfs', '-w', '-f', '/dev/stdin', current, input=(
                b'rm /root/active.cvimodel\nsymlink /root/active.cvimodel tennis384-raw.cvimodel\n'))
            require('Fast link dest: "tennis384-raw.cvimodel"' in debug(current, 'stat /root/active.cvimodel')
                    and extract(current, 'root/tennis384-raw.cvimodel', work / 'model')
                    and digest(work / 'model') == (ROOT / 'kernel/src/boot/model.sha256').read_text().split()[0],
                    '重建模型或默认链接错误')
        else:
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
        install(image, work, hybrid, feedback, profile, p3_profile, p2_profile)
        if feedback:
            hashes['root/akars'] = digest(FEEDBACK_APP)
        if p2_profile:
            hashes['root/akars'] = digest(P2_APP)
            hashes['root/akars.toml'] = digest(P2)
        if profile:
            hashes['root/akars.toml'] = digest(P0)
        if p3_profile:
            hashes['root/akars.toml'] = digest(P3)
            hashes['root/akars-p2.toml'] = digest(P2_FALLBACK)
        if hybrid:
            hashes[SERVICE] = digest(MODEL_SERVICE)
        require(hashes == app_hashes(image, work), '应用、模型、配置或日志被修改')
        print('核对卡内文件', len(hashes), 'akars.toml', hashes['root/akars.toml'])
        update_boot(fat, work, kernel, boot, wired=True)
        run('fsck.fat', '-n', fat)
        assemble(backup, job / 'ready.img', fat, image)
        print(kernel.parent.name, 'ready', digest(job / 'ready.img'))


def main():
    if sys.argv[1:] in (['boot'], ['boot-hybrid'], ['boot-feedback']):
        package_boot(hybrid=sys.argv[1] != 'boot', feedback=sys.argv[1] == 'boot-feedback')
        return
    action, stamp = sys.argv[1:]
    p3_profile = action.endswith('-p3-profile')
    if p3_profile:
        action = action.removesuffix('-p3-profile')
    p2_profile = action.endswith('-p2-profile')
    if p2_profile:
        action = action.removesuffix('-p2-profile')
    profile = action.endswith('-profile')
    if profile:
        action = action.removesuffix('-profile')
    r3 = action.endswith('-r3')
    feedback = action.endswith('-feedback')
    hybrid = feedback or action.endswith('-hybrid')
    action = action.removesuffix('-feedback' if feedback else '-r3' if r3 else '-hybrid')
    rebuild = feedback and action.endswith('-rebuild')
    if rebuild:
        action = action.removesuffix('-rebuild')
    require(re.fullmatch(r'\d{8}-\d{6}-\d{3}', stamp) and action in ('check', 'wired'), '参数错误')
    store = backup_store()
    if action == 'check':
        check(r3, hybrid, feedback, rebuild, profile, p3_profile, p2_profile)
    else:
        prepare(backup_job(store, stamp), r3, hybrid, feedback, rebuild, profile, p3_profile, p2_profile)


if __name__ == '__main__':
    environment()
    try:
        main()
    except (OSError, ValueError, RuntimeError) as error:
        sys.exit(f'有线版打包中止，{error}')
