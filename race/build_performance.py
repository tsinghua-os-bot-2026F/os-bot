"""Build in an empty Linux directory from the validated ten-ball journal release."""
import json
import argparse
import os
import tomllib
from pathlib import Path
import sys

base = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(base/'card-tools'))
import stage
from stage import MIB, digest, run

OLD = base/'delivery/aka00-finals-10ball-300s-log'
SOURCE = OLD/(OLD.name+'.img')
NAME = 'aka00-performance-1ball-300s-log'


def single_init(data):
    # Preserve the size of the embedded string in both board and QEMU kernels.
    assert data.count(b'--stop-after-deposits 10 ') == data.count(b'[race] 10 start') == 1
    return data.replace(b'--stop-after-deposits 10 ', b'--stop-after-deposits 1  ').replace(
        b'[race] 10 start', b'[race] 1  start')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--trial-binary', type=Path, help='single-ball v2 RISC-V akars executable')
    parser.add_argument('--v3', action='store_true', help='enable single-ball V3 trial')
    parser.add_argument('--v4', action='store_true', help='enable single-ball V4 trial')
    options = parser.parse_args()
    trial = options.trial_binary
    if (options.v3 or options.v4) and not trial:
        parser.error('trial version requires --trial-binary')
    work = Path.cwd()
    if not __debug__ or any(work.iterdir()):
        raise SystemExit('Run with assertions enabled in an empty working directory')
    assert digest(SOURCE) == '0bc1b7cc44d06bcd471bcf87e8a584c5e59f5efc39a1f612363c323bf772346e'
    fat, fs = Path('fat.img'), Path('rootfs.img')
    with SOURCE.open('rb') as f:
        mbr = f.read(MIB)
        fat.write_bytes(f.read(60*MIB))
        fs.write_bytes(f.read(100*MIB))
        tail = f.read()
    marker = Path('race.json')
    assert stage.extract(fs,'root/aka00-race-10',marker)
    meta = json.loads(marker.read_text())
    assert meta['timeout_s'] == 300 and meta['stop_after_deposits'] == 10
    checks = meta['sha256']
    for name in ('init.sh','save.sh','akars.toml'):
        assert digest(OLD/name) == checks[name]
        stage.copy(OLD/name, Path(name))
    init = Path('init.sh')
    before = init.read_bytes()
    init.write_bytes(single_init(before))
    run('sh','-n',init)
    checks['init.sh'] = digest(init)
    stage.boot_files(fat,work/'boot')
    kernel = Path('starryos.uimg')
    original = work/'boot'/kernel
    assert digest(original) == checks[kernel.name]
    payload = Path('kernel.bin')
    run('dumpimage','-T','flat_dt','-p','0','-o',payload,original)
    data = payload.read_bytes()
    assert data.count(before) == 1
    payload.write_bytes(data.replace(before,init.read_bytes()))
    stage.copy(base/'race/performance.its',Path('kernel.its'))
    epoch = int(run('fdtget','-t','x',original,'/','timestamp').strip(),16)
    run('mkimage','-f','kernel.its',kernel,env=dict(os.environ,SOURCE_DATE_EPOCH=str(epoch)))
    stage.update_boot(fat,work,kernel.resolve(),work/'boot')
    for name in ('boot.sd','starryos.uimg'):
        actual = work/'boot-after'/name
        checks[name] = digest(actual)
        run('dumpimage','-T','flat_dt','-p','0','-o','verified.bin',actual)
        assert digest(Path('verified.bin')) == digest(payload)
        assert digest(payload) in run('dumpimage','-l',actual)
    # Keep the existing marker path used by the journal, init and shutdown scripts.
    meta.update(mode='performance-1ball', stop_after_deposits=1,
                variant='sync-journal-v1-single', base_image_sha256=digest(SOURCE))
    if trial:
        cfg = Path('akars.toml')
        text = cfg.read_text()
        expected = tomllib.loads(text)
        expected['navigation']['initial_scan'] = 'adaptive'
        expected['grab']['single_trial'] = True
        flags = 'single_trial = true\n'
        if options.v3 or options.v4:
            expected['grab']['single_v3'] = True
            flags += 'single_v3 = true\n'
            assert b'single_v3' in trial.read_bytes()
        if options.v4:
            expected['grab']['single_v4'] = True
            flags += 'single_v4 = true\n'
            assert b'single_v4' in trial.read_bytes()
        cfg.write_text(text.replace('initial_scan = "full"', 'initial_scan = "adaptive"')
                       .replace('[grab]\n', '[grab]\n'+flags))
        assert tomllib.loads(cfg.read_text()) == expected
        assert b'single_trial' in trial.read_bytes()
        stage.replace_files(fs, {'root/akars': trial, 'root/akars.toml': cfg},work)
        checks['akars'] = digest(trial)
        checks['akars.toml'] = digest(cfg)
        meta.update(variant='sync-journal-v1-single-v2', profile='08-finals-10ball.toml + single_trial/adaptive')
        if options.v3:
            meta.update(variant='sync-journal-v1-single-v3', profile='08-finals-10ball.toml + single_trial/single_v3/adaptive')
        if options.v4:
            meta.update(variant='sync-journal-v1-single-v4', profile='08-finals-10ball.toml + single_trial/single_v3/single_v4/adaptive')
    marker.write_text(json.dumps(meta,indent=2)+'\n')
    run('debugfs','-w','-f','/dev/stdin',fs,input=(
        b'rm /root/aka00-race-10\nwrite race.json /root/aka00-race-10\n'
        b'set_inode_field /root/aka00-race-10 mode 0100644\n'))
    run('e2fsck','-fy',fs,accepted=(0,1))
    run('e2fsck','-fn',fs)
    stage.verify_offline(fs)
    stage.check_root(fs)
    model = 'tennis384-raw.cvimodel'
    for name, expected in [('root/akars',checks['akars']),('root/akars.toml',checks['akars.toml']),
                           ('root/aka00-race-10',digest(marker)),('usr/bin/chenlongos-init',checks['save.sh']),
                           ('root/'+model,digest(base/'akars/models'/model))]:
        dest = work/('read-'+Path(name).name)
        assert stage.extract(fs,name,dest) and digest(dest) == expected
    out = Path(NAME+('-v4' if options.v4 else '-v3' if options.v3 else '-v2' if trial else '')+'.img')
    with out.open('xb') as f:
        for part in (mbr,fat.read_bytes(),fs.read_bytes(),tail):
            f.write(part)
    assert out.stat().st_size == 164*MIB
    Path('SHA256SUMS.txt').write_text(''.join(f'{digest(p)}  {p}\n' for p in
        (out,Path('akars.toml'),init,Path('save.sh'),marker)))
    print(digest(out),out)


if __name__ == '__main__':
    main()
