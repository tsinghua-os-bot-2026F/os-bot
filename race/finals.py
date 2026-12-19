"""Offline finals decoder. Only regular image files and exported directories."""
import argparse
import csv
import json
import re
import shutil
import sys
import tempfile
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'card-tools'))
import stage

DETAIL = ('race.log', 'control.csv', 'map.csv')
FIELDS = 'ms seq event phase deposits misses drops lost offset area picture'.split()
TRIM = {'align', 'arc', 'creep', 'retreat'}
MODES = {'performance-1ball': 1, 'finals-10ball': 10}
TITLES = {1: '单球性能测试', 10: '十球比赛', None: '抓球测试'}


def mode(meta):
    goal = MODES.get(meta.get('mode'))
    if not goal or goal != meta.get('stop_after_deposits'):
        raise ValueError('镜像模式与投放上限不匹配')
    return goal


def log_goal(log):
    match = re.search(r'\[race\]\s+(1|10)\s+start_uptime=', log)
    return int(match[1]) if match else None


def extract(src, raw, notes):
    if src.is_dir():
        for name in (*DETAIL, *(n+'.prev' for n in DETAIL), 'round.bin', 'round.prev.bin', 'race.json'):
            if (src/name).is_file():
                shutil.copyfile(src/name, raw/name)
        if (raw/'race.json').is_file():
            return mode(json.loads((raw/'race.json').read_text()))
        return None
    if not src.is_file() or src.stat().st_size not in [n*stage.MIB for n in (100, 161, 164)]:
        raise ValueError('需要单球或十球增强日志镜像、系统区备份或日志目录')
    with tempfile.TemporaryDirectory() as tmp:
        fs = Path(tmp)/'root.img'
        with src.open('rb') as f:
            if src.stat().st_size != 100*stage.MIB:
                f.seek(61*stage.MIB)
            fs.write_bytes(f.read(100*stage.MIB))
        try:
            stage.run('e2fsck', '-p', '-E', 'journal_only', fs, accepted=(0, 1))
            stage.run('e2fsck', '-fn', fs)
        except RuntimeError:
            notes.append('文件系统检查异常，以下为尽力恢复的内容，原始备份未修改。')
        if not stage.extract(fs, 'root/aka00-race-10', raw/'race.json'):
            raise ValueError('未找到兼容的比赛或性能测试标志，已保留备份')
        meta = json.loads((raw/'race.json').read_text())
        goal = mode(meta)
        notes.append(f"镜像 {meta.get('variant','10ball')}，整轮上限 {meta['timeout_s']} 秒。")
        for name in ('akars', 'akars.toml'):
            dest = Path(tmp)/name
            if not stage.extract(fs, 'root/'+name, dest) or stage.digest(dest) != meta['sha256'][name]:
                notes.append(f'警告：{name} 与镜像记录不一致。')
            if name.endswith('toml') and dest.exists():
                shutil.copyfile(dest, raw/name)
        for name in (*DETAIL, *(n+'.prev' for n in DETAIL), 'round.bin', 'round.prev.bin'):
            try:
                stage.extract(fs, 'root/'+name, raw/name)
            except RuntimeError:
                notes.append(f'{name} 提取失败，请保留备份。')
        return goal


def picture(data, path):
    import struct
    import zlib

    def chunk(name, payload):
        return (struct.pack('>I',len(payload)) + name + payload
                + struct.pack('>I',zlib.crc32(name+payload)))

    rgb = bytearray()
    for i, y in enumerate(data[:14400]):
        if i % 160 == 0:
            rgb.append(0)
        u, v = data[14400+i//2]-128, data[21600+i//2]-128
        for c in (y+1.402*v, y-.344*u-.714*v, y+1.772*u):
            rgb.append(max(0,min(255,round(c))))
    path.write_bytes(b'\x89PNG\r\n\x1a\n' +
                     chunk(b'IHDR',struct.pack('>IIBBBBB',160,90,8,2,0,0,0)) +
                     chunk(b'IDAT',zlib.compress(rgb)) + chunk(b'IEND',b''))


def table(path, fields, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fields)
        w.writeheader()
        w.writerows(rows)


LINE = re.compile(rb'(\d+),(\d+),([^,\n]*),([^,\n]*),(-?\d+),(-?\d+),(-?\d+),(-?\d+),'
                  rb'(-?\d*),([^,\n]*),(0|28800)\n')


def decode(path, folder, notes):
    events = []
    with path.open('rb') as f:
        header = re.fullmatch(rb'AKA10v1,(\d+)\n', f.readline(64))
        if not header:
            notes.append('事件文件头残缺。')
            return None, events
        # Only the row shape is checked: an odd event name or area must not
        # discard every later event, and a torn tail cannot end in a full row.
        while line := f.readline(256):
            if not LINE.fullmatch(line):
                notes.append('末尾记录残缺，已保留此前完整事件。')
                break
            row = dict(zip(FIELDS, line.decode().strip().split(',')))
            size = int(row['picture'])
            row['picture'] = ''
            events.append(row)
            if size:
                data = f.read(size)
                if len(data) != size:
                    notes.append('末张缩略图不完整，已保留事件。')
                    break
                if len(events) <= 4096:
                    name = f"{len(events):04}-{row['event']}-{row['seq']}.png"
                    picture(data,folder/name)
                    row['picture'] = name
        table(folder/'events.csv', FIELDS, events)
        return header[1].decode(), events


def rows(path):
    if not path.exists():
        return []
    with path.open(encoding='utf-8-sig',errors='replace') as f:
        return [r for r in csv.DictReader(f) if None not in r and None not in r.values()]


def attempts(events):
    result = []
    last = 0
    begin = stage_ms = active = None
    moves = Counter()
    for e in events:
        ms, k = int(e['ms']), e['event']
        if k == 'start':
            last = ms
        if k in TRIM or k == 'stage':
            if begin is None:
                begin = ms
            if k == 'stage':
                stage_ms = ms
            else:
                moves[k] += 1
        if k in ('cancel','abort','reacquire'):
            stage_ms = begin = None
            moves.clear()
        if k == 'confirm':
            active = dict(attempt=len(result)+1, confirm_ms=ms, seq=e['seq'],
                          trim_ms=ms-begin if begin is not None else '',
                          stage_ms=ms-stage_ms if stage_ms is not None else '',
                          offset=e.get('offset',''), area=e.get('area',''),
                          **{m:moves[m] for m in sorted(TRIM)},
                          result='unknown', verify_ms='', transport_ms='', deposit='', cycle_ms='')
            result.append(active)
            stage_ms = begin = None
            moves.clear()
        if active and k in ('held','miss','drop','deposit'):
            active['result'] = k
            if k in ('held','miss'):
                active['verify_ms'] = ms-active['confirm_ms']
            if k == 'deposit':
                active['deposit'] = e['deposits']
                active['cycle_ms'] = ms-last
                if active['verify_ms'] != '':
                    active['transport_ms'] = ms-active['confirm_ms']-active['verify_ms']
            if k != 'held':
                active = None
        if k == 'deposit':
            last = ms
    return result


def p95(values):
    v = sorted(values)
    return f'{v[(95*len(v)-1)//100]:.1f}' if v else '无数据'


def nums(data, key):
    return [int(r[key]) for r in data if str(r.get(key,'')).isdigit()]


def approach_windows(ctrl):
    """Time each uninterrupted approach from drive-to-brake transitions, including cancellations."""
    brakes = []
    driving = False
    for row in ctrl:
        action = row.get('field_action')
        if not row.get('elapsed_us','').isdigit():
            continue
        if action in ('reacquire', 'abort', 'acquire'):
            brakes.clear()
            driving = False
        elif action == 'drive':
            driving = True
        elif action in ('brake','stage') and driving:
            brakes.append(row)
            driving = False
        elif action == 'confirm':
            if brakes:
                def delta(start):
                    return (int(row['elapsed_us']) - int(start['elapsed_us'])) / 1e6
                yield (row.get('sequence','?'), delta(brakes[0]), delta(brakes[-1]))
            brakes.clear()
            driving = False


def report(folder, events, notes, goal=None):
    log = (folder/'race.log').read_text(errors='replace') if (folder/'race.log').exists() else ''
    actual = log_goal(log)
    if actual and goal and actual != goal:
        notes.append('本轮启动记录与镜像模式不一致，按启动记录单独统计。')
    goal = actual or goal
    ctrl, world = (rows(folder/name) for name in DETAIL[1:])
    summary = re.search(r'\[hunt-summary\] (.*)', log)
    stats = dict(re.findall(r'(\w+)=(\w+)',summary[1])) if summary else {}
    end = re.search(r'\[race\] exit=(\d+)',log)
    if not end:
        notes.append('未见完整退出标记，可能提前断电。以下仅统计已保存记录。')
    else:
        notes.append(f"退出码 {end[1]}，停止原因 {stats.get('reason','请查 race.log')}。")
    has_journal = bool(events)
    if not has_journal:
        events = [dict(ms=int(r['elapsed_us'])//1000, event=r['field_action'],
                       seq=r.get('sequence',''), offset=r.get('offset_px',''), area=r.get('area',''))
                  for r in ctrl if r.get('field_action') in TRIM | {'stage','confirm','cancel','abort','reacquire'}
                  and r.get('elapsed_us','').isdigit()]
        notes.append('无分段事件，按逐帧记录还原微调，缺失的结果留空。')
    counts = Counter(e['event'] for e in events)
    data = attempts(events)
    if data:
        table(folder/'attempts.csv', list(data[0]), data)
    def total(key, fallback):
        return stats.get(key, max(nums(events,key),default=fallback))
    deposits = total('deposits', '未知')
    if goal and deposits != '未知' and int(deposits) > goal:
        notes.append('警告：投放计数超过本轮上限，请检查启动参数和日志是否来自同一轮。')
    if 'deposits' in stats and nums(events,'deposits') and int(deposits) != max(nums(events,'deposits')):
        notes.append('退出汇总与分段计数不一致，以下投放数采用退出汇总。')
    lost = max(nums(events,'lost'),default=0)
    dropped = max(nums(ctrl,'dropped_rows'),default=0)
    stale = stats.get('stale_brakes',counts['stale_frame'] or sum(r.get('state')=='stale_frame' for r in ctrl))
    held = counts['held'] if has_journal else '未知'
    if goal == 1:
        if not dropped:
            for seq, first_stop, last_stop in approach_windows(ctrl):
                notes.append(f'确认帧 {seq}，从首次接近制动计 {first_stop:.3f} 秒，从最后一次接近制动计 {last_stop:.3f} 秒（含后退及预降取消）。')
        reads = [int(v)/1000 for v in re.findall(r'\[carry\].*?read_us=(\d+)',log)]
        if reads:
            notes.append(f'运输验抓串口读取 {len(reads)} 次，P95 为 {p95(reads)} ms，最长 {max(reads):.1f} ms。')
        slow = re.findall(r'\[journal\] slow event=(\w+) seq=(\d+) write_ms=(\d+)',log)
        if slow:
            kind, seq, ms = max(slow,key=lambda entry:int(entry[2]))
            notes.append(f'后台日志写入达到 25 ms 共 {len(slow)} 次，最长 {ms} ms（{kind}，帧 {seq}）。')
        reason = stats.get('reason') or (events[-1]['event'] if has_journal else '')
        if str(deposits) == '1' and reason == 'deposit_limit' and end and end[1] == '0':
            notes.append('单球投放流程完成，程序按投放上限正常退出。')
        elif end and end[1] == '124':
            notes.append('本轮触发整轮超时，未确认按投放上限退出。')
        else:
            notes.append('未确认单球正常收尾，请查看退出日志和最后事件。')
        if data and has_journal and not lost:
            first = data[0]
            outcomes = {'miss':'验抓未通过', 'drop':'运输途中掉球', 'held':'验抓通过，未见投放完成',
                        'deposit':'完成投放流程', 'unknown':'结果未知'}
            notes.append(f"首次抓取{outcomes[first['result']]}，后续重试 {len(data)-1} 次。")
            finished = next((e for e in events if e['event']=='deposit'), None)
            if finished:
                notes.append(f"从程序启动到首次确认抓取 {first['confirm_ms']} ms，到投放流程完成 {finished['ms']} ms。")
    progress = f'{deposits} / {goal}' if goal else str(deposits)
    text = [*notes, f"程序完成投放 {progress}，记录到抓取确认 {len(data)} 次，验抓通过 {held} 次，未通过 {total('misses','未知')} 次，途中掉球 {total('drops','未知')} 次。程序计数不能证明实际入桶。",
            f"微调动作共 {sum(counts[k] for k in TRIM)} 次，取消 {counts['cancel']} 次，重捕 {counts['reacquire']} 次。事件丢弃 {lost}，控制记录丢弃 {dropped}。"]
    if has_journal:
        text.append(f"最后事件 {events[-1]['event']}，时间 {events[-1]['ms']} ms。")
    if data:
        text += ['|尝试|微调 ms|预降到确认 ms|转/弧/进/退|验抓 ms|运输至投放完成 ms|结果|本球周期 ms|',
                 '|---|---|---|---|---|---|---|---|']
        for a in data:
            text.append('|{attempt}|{trim_ms}|{stage_ms}|{align}/{arc}/{creep}/{retreat}|{verify_ms}|{transport_ms}|{result}|{cycle_ms}|'.format(**a))
        text += ['', '微调从最后一次取消或重捕后的首次调整或预降计至确认。周期从上次投放完成或控制程序开始计，包含重试。空白和 unknown 表示证据不足。', '']
    tips = []
    if ctrl:
        text.append('逐帧 P95（ms） '+ '，'.join(f'{label} {p95([v/1000 for v in nums(ctrl,k) if v])}'
                  for label,k in [('采集','capture_us'),('推理','forward_us'),('交付到控制结束','age_us')]))
    if world:
        text.append('地图累计 '+ '，'.join(f'{label} {max(nums(world,k), default="未知")}'
                    for k,label in [('switches','切换目标'),('corrections','修正'),('lost','丢行')]))
    text.append(f"过期制动 {stale}，采集错误 {stats.get('capture_errors',counts['camera_error'])}，推理错误 {stats.get('inference_errors',counts['inference_error']+counts['bucket_inference_error'])}。缺少结束汇总时故障按限频事件或可用帧统计，为下限。")
    if int(stale) or counts['camera_error'] or counts['inference_error'] or any(
            int(stats.get(k,0)) for k in ('capture_errors','inference_errors')):
        tips.append('按事件序号核对采集和推理耗时，先排查卡帧，保留过期制动保护。')
    if max(nums(ctrl,'encoder_failures'),default=0) or counts['stop_unconfirmed']:
        tips.append('检查底盘编码器回包及停车确认，暂缓缩短静止等待。')
    if counts['miss'] or counts['drop'] or int(stats.get('misses',0)) or int(stats.get('drops',0)):
        tips.append('对照 confirm 和 after 图、偏移量及夹爪反馈，分开排查空抓与运输掉球。')
    times = [a for a in data if a['trim_ms'] != '']
    if times:
        a = max(times,key=lambda a:a['trim_ms'])
        tips.append(f"先复查第 {a['attempt']} 次，微调 {a['trim_ms']} ms。按帧号检查偏移是否反复换向、前进后是否回退。")
    if lost or dropped:
        tips.append('存在日志丢行，动作次数或耗时可能不完整。请结合 race.log 和视频复核。')
    if any(a['creep'] and a['retreat'] for a in data):
        tips.append('同一次抓取出现前进和后退，先对照目标面积变化检查是否越过抓取区。')
    cycles = [a for a in data if a['cycle_ms'] != '']
    if len(cycles) > 1:
        a = max(cycles, key=lambda a:a['cycle_ms'])
        tips.append(f"第 {a['deposit']} 次投放周期最长，用时 {a['cycle_ms']} ms。")
        if a['transport_ms'] and a['transport_ms']*2 > a['cycle_ms']:
            tips.append('这一周期过半时间花在验抓后，优先检查寻桶、绕障和投放回退。')
    if not tips:
        tips.append('现有记录不足以支持调整抓球阈值，先核对启动日志和实测入桶数。')
    split = next((i for i,s in enumerate(text) if s.startswith('|')),len(text))
    return '\n\n'.join(text[:split]) + '\n\n' + '\n'.join(text[split:]) + '\n\n' + '\n'.join('- '+s for s in tips)


def analyze(src, out):
    notes = []
    raw = out/'raw'
    raw.mkdir(parents=True)
    goal = extract(src, raw, notes)
    runs = []
    ids = {}
    for filename, label in [('round.bin','current'),('round.prev.bin','previous')]:
        if (raw/filename).exists():
            folder = out/label
            folder.mkdir()
            warnings = []
            ident, events = decode(raw/filename, folder, warnings)
            if ident:
                ids.setdefault(ident, []).append(folder)
            runs.append((folder, events, warnings))
    for suffix, label in [('', 'saved'),('.prev','saved-prev')]:
        if not any((raw/(n+suffix)).exists() for n in DETAIL):
            continue
        path = raw/('race.log'+suffix)
        log = path.read_text(errors='replace') if path.exists() else ''
        match = re.search(r'\[journal\] id=(\d+)', log)
        candidates = ids.get(match[1],[]) if match else []
        if len(candidates)==1 and not (candidates[0]/'race.log').exists():
            folder = candidates[0]
        else:
            folder = out/label
            folder.mkdir()
            runs.append((folder, [], ['独立保存的退出日志，未与分段记录合并。']))
        for name in DETAIL:
            if (raw/(name+suffix)).exists():
                shutil.copyfile(raw/(name+suffix),folder/name)
    if not runs:
        notes.append('未找到运行日志。新镜像尚未运行或启动后未能保存。')
    title_goal = goal
    if not goal and (raw/'race.log').exists():
        title_goal = log_goal((raw/'race.log').read_text(errors='replace'))
    sections = ['# '+TITLES[title_goal]+'复盘', *notes]
    for folder, events, warnings in runs:
        sections += ['## '+folder.name, report(folder,events,warnings,goal)]
    result = '\n\n'.join(sections)+'\n'
    (out/'report.md').write_text(result,encoding='utf-8')
    print(result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('source',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    analyze(args.source,args.output)
