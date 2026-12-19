"""Run in an empty Linux directory with bin set to the release RISC-V executable."""
from pathlib import Path
import sys,os,json,tomllib
if not __debug__ or any(Path.cwd().iterdir()):
    raise SystemExit('Use an empty working directory and enable Python assertions')
base=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(base/'card-tools'))
import stage
from stage import run,copy,MIB,digest
old=base/'delivery/aka00-finals-10ball-300s-sync'
src=old/'aka00-finals-10ball-300s-sync.img'
assert digest(src)=='4bf916f8f7c9a4eba43e6ae3d790fb26949b0f432005f85a43e267c4f0f0c5b5'
meta=json.loads((old/'race.json').read_text())
cfg=Path('akars.toml')
copy(base/'akars/profiles/08-finals-10ball.toml',cfg)
actual=tomllib.loads(cfg.read_text())
expected=tomllib.loads((old/'akars.toml').read_text())
for opt in ('latest_frame','camera_mmap','async_tpu'):
    expected['chassis'][opt]=False
assert actual==expected and actual['planner']['time_budget_sec']==300 and not actual['bucket']['stop_after_deposit']
for name in ['init.sh','save.sh']:
    copy(old/name,Path(name))
    assert digest(Path(name))==meta['sha256'][name]
meta['sha256']['akars.toml']=digest(cfg)
binary=Path(os.environ['bin'])
meta['sha256']['akars']=digest(binary)
meta['base_image_sha256']=digest(src)
meta['variant']='sync-journal-v1'
Path('race.json').write_text(json.dumps(meta,indent=2)+'\n')
fs=Path('rootfs.img')
fat=Path('fat.img')
with src.open('rb') as f:
    head=f.read(MIB)
    fat.write_bytes(f.read(60*MIB))
    fs.write_bytes(f.read(100*MIB))
    tail=f.read()
run('fsck.fat','-n',fat)
stage.boot_files(fat,Path('boot'))
for file in ('boot.sd','starryos.uimg'):
    assert digest(Path('boot')/file)==meta['sha256'][file]
    run('dumpimage','-T','flat_dt','-p','0','-o','verified.bin',Path('boot')/file)
    data=Path('verified.bin').read_bytes()
    assert data.count(Path('init.sh').read_bytes())==1 and b'probe10' not in data
    assert b'--stop-after-deposits 10 ' in data and b'timeout -s TERM 300 ' in data
run('e2fsck','-fn',fs)
stage.replace_files(fs,{'root/akars':binary,'root/akars.toml':cfg},Path.cwd())
run('debugfs','-w','-f','/dev/stdin',fs,input=b'rm /root/aka00-race-10\nwrite race.json /root/aka00-race-10\nset_inode_field /root/aka00-race-10 mode 0100644\n')
run('e2fsck','-fy',fs,accepted=(0,1)); run('e2fsck','-fn',fs)
stage.verify_offline(fs); stage.check_root(fs)
for name in ['probe10','CHECK10.LOG','LOOP.LOG']:
    assert 'File not found' in stage.debug(fs,'stat /root/'+name)
for name,sha in [('akars',meta['sha256']['akars']),('akars.toml',digest(cfg)),('aka00-race-10',digest(Path('race.json'))),('tennis384-raw.cvimodel',digest(base/'akars/models/tennis384-raw.cvimodel'))]:
    path=Path.cwd()/('read-'+name)
    assert stage.extract(fs,'root/'+name,path) and digest(path)==sha
out=Path('aka00-finals-10ball-300s-log.img')
with out.open('wb') as f:
    f.write(head);f.write(fat.read_bytes());f.write(fs.read_bytes());f.write(tail)
assert out.stat().st_size==164*MIB
raw=out.read_bytes()
assert raw[:61*MIB]==src.read_bytes()[:61*MIB] and raw[61*MIB:161*MIB]==fs.read_bytes()
Path('ready.img').write_bytes(raw[:161*MIB])
Path('SHA256SUMS.txt').write_text(''.join(f'{digest(p)}  {p}\n' for p in
    (out,cfg,Path('init.sh'),Path('save.sh'),Path('race.json'))))
print('IMG',digest(out),'READY',digest(Path('ready.img')))
