"""P0 wired staging, detached start, and resumable readback. Requires Python 3.11+."""
import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys
import time

from p0_measure import analyze, compare, read_csv

APP = Path(__file__).resolve().parents[1]
BIN = APP / "target/p0-measure/bin"
ROOT = APP / "calibration/field-data/p0-measure"
PENDING = ROOT / "pending.json"
SSH = ["-o", "ConnectTimeout=5", "-o", "BatchMode=yes", "-o", "ConnectionAttempts=1",
       "-F", str(APP.parent / "card-tools/wired/ssh_config")]
HOST = "aka00-wired"
NAMES = ("akars", "06-p0.toml", "p0-board.sh")
KNOWN = {"BUILD","armed","delay","mode","profile.toml","finished","exit_code","running",
         "control.csv","map.csv","motion.csv","commands.csv","samples.csv","run.log"}
MODES = {"base":"A 视觉刹车基线","pickup":"B 仅抓前低速闭环微调","bucket":"C 仅靠桶动态减速",
         "observe":"静态检查","review":"远球复查与短转优化"}
REMOTE = r"/tmp/aka00-p0-[a-zA-Z0-9]{6}"
JOB = REMOTE + r"/run-[a-zA-Z0-9_-]{1,55}"


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def ssh(command, timeout=30):
    proc = subprocess.run(["ssh.exe","-T",*SSH,HOST,command], stdin=subprocess.DEVNULL,
                          capture_output=True, timeout=timeout)
    if proc.returncode:
        raise RuntimeError((proc.stderr + proc.stdout).decode("utf-8","replace").strip() or
                           f"远端命令退出码 {proc.returncode}")
    return proc.stdout


def package(rebuild=False):
    BIN.mkdir(parents=True, exist_ok=True)
    inputs = [APP/x for x in ("Cargo.toml","Cargo.lock","build.rs",".cargo/config.toml",
                               "scripts/race-cross.sh","scripts/env.sh")]
    for pattern in ("*.rs", "*.S"):
        inputs.extend(sorted((APP/"src").rglob(pattern)))
    signature = sha("".join(sha(p.read_bytes()) for p in inputs).encode())
    stamp = BIN/"source.sha256"
    if rebuild or not stamp.exists() or not (BIN/"akars").is_file() or stamp.read_text().strip() != signature:
        print("通过 WSL 构建独立的 P0 测试包。",flush=True)
        subprocess.run(["wsl.exe","-d","Ubuntu","--cd",str(APP),"--exec","bash","-lc",
                        "export AKARS_TOOLCHAIN_DIR=$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0 "
                        "AKARS_OUTPUT_DIR=target/p0-measure/bin CARGO_NET_OFFLINE=true; bash scripts/race-cross.sh"],
                       check=True)
        stamp.write_text(signature,encoding="ascii")
    for source in ("scripts/p0-board.sh","profiles/06-p0.toml"):
        p = APP/source
        (BIN/p.name).write_bytes(p.read_bytes().replace(b"\r\n", b"\n"))
    manifest = "".join(f"{sha((BIN/n).read_bytes())}  {n}\n" for n in NAMES).encode("ascii")
    (BIN/"SHA256SUMS").write_bytes(manifest)
    return sha(manifest)


def stage(digest, package_dir=BIN):
    cache = package_dir/"remote.json"
    require(sha((package_dir/"SHA256SUMS").read_bytes()) == digest, "本地测试包已变化，请重新运行。")
    if cache.exists():
        last = json.loads(cache.read_text())
        if re.fullmatch(REMOTE,last["path"]) and last["digest"] == digest:
            path = last["path"]
            if ssh(f"if [ -f {path}/SHA256SUMS ]; then sha256sum {path}/SHA256SUMS; fi").startswith(digest.encode()):
                ssh(f"cd {path} && sh p0-board.sh check")
                return path
    path = ssh("umask 077; mktemp -d /tmp/aka00-p0-XXXXXX").decode().strip()
    require(re.fullmatch(REMOTE,path),"无法建立独立的车端临时目录。")
    subprocess.run(["scp.exe","-O",*SSH,*[str(package_dir/n) for n in (*NAMES,"SHA256SUMS")],
                    f"{HOST}:{path}/"],stdin=subprocess.DEVNULL,check=True,timeout=70)
    ssh(f"cd {path} && echo '{digest}  SHA256SUMS' | sha256sum -c - && chmod 700 akars && sh p0-board.sh check")
    cache.write_text(json.dumps(dict(digest=digest,path=path)),encoding="ascii")
    return path


def save_pending(info):
    ROOT.mkdir(parents=True,exist_ok=True)
    with PENDING.open("x",encoding="utf8") as f:
        json.dump(info,f,ensure_ascii=False)


def launch(path,mode,delay,setup,digest,*,speed_group=None):
    review = mode in ("review","observe")
    board_mode = "base" if mode == "review" else mode
    rid=dt.datetime.now().strftime("%Y%m%d-%H%M%S-")+mode+"-"+secrets.token_hex(3)
    job=path+"/run-"+rid
    info = dict(job=job,mode=board_mode,setup=setup,digest=digest,review=review)
    if speed_group:
        info["speed_group"] = speed_group
    save_pending(info)
    print("正在发送单轮任务，请保持连接，暂时不要拔线。",flush=True)
    try:
        env = "AKARS_P0_REVIEW=1 " if review else ""
        reply=ssh(f"cd {path} && {env}sh p0-board.sh launch {board_mode} {delay} {rid}").decode().splitlines()
        require(any(line.startswith("ARMED "+job+" ") for line in reply),"车端未返回确认。")
    except Exception:
        print("启动回执异常。任务可能已启动，请保持场地无人，勿再次启动。待停车后使用补取。")
        raise
    if mode=="observe":
        print("车端已接管静态检查。请保持网线连接，等待自动取回。",flush=True)
        return job
    print(f"\n车端已接管 {speed_group or MODES[mode]}。现在可以拔掉网线。", flush=True)
    print(f"车端收到指令后等待 {delay} 秒，再自行启动。请立即撤开，切勿等到倒计时结束。")
    print("断开网线或关闭本窗口不会取消任务。保持供电，异常时用现场电源开关停止。")
    return job


def status(job):
    require(re.fullmatch(JOB,job),"无效的任务路径。")
    return ssh(f"if [ -f {job}/DONE ]; then echo done; elif [ -d {job} ]; then echo busy; else echo missing; fi",
               timeout=12).decode().strip()


def fetch(job,folder):
    require(re.fullmatch(JOB,job),"无效的任务路径。")
    # This board can report st_size=0 even for a readable file. wc and
    # sha256sum read the bytes. Avoid tar/scp for retrieving new tmpfs files.
    indices=ssh(f"cd {job} && cat DIGEST").decode("ascii").splitlines()
    expected={}
    for line in indices:
        m=re.fullmatch(r"([0-9a-f]{64})  ([A-Za-z_.0-9]+)",line)
        require(m and (m[2] in KNOWN or re.fullmatch(r"far_[0-9]{1,10}\.jpg",m[2]))
                and m[2] not in expected,"车端日志清单异常。")
        expected[m[2]]=m[1]
    require({"BUILD","mode","exit_code","profile.toml"} <= expected.keys(),"车端记录缺少必要文件。")
    names=" ".join(expected)
    data=ssh(f'cd {job} || exit 1; for f in {names}; do wc -c < "$f" || exit 1; done; cat {names}',timeout=60)
    lengths=[]
    for _ in expected:
        head,sep,data=data.partition(b"\n")
        require(sep and head.strip().isdigit(),"回读长度无效。")
        lengths.append(int(head))
    require(sum(lengths)==len(data),"回读字节数不匹配，可再次补取。")
    folder.mkdir(parents=True,exist_ok=True)
    for (name,digest),size in zip(expected.items(),lengths):
        block,data=data[:size],data[size:]
        require(sha(block)==digest, f"{name} 哈希不匹配，请补取。")
        dst=folder/name
        if dst.exists():
            require(sha(dst.read_bytes())==digest, f"{dst} 与已保存文件冲突。")
        else:
            dst.write_bytes(block)
    (folder/"DIGEST").write_bytes(("\n".join(indices)+"\n").encode("ascii"))
    return len(indices)


def recover():
    require(PENDING.is_file(),"没有待取回的任务。")
    info=json.loads(PENDING.read_text(encoding="utf-8"))
    job=info["job"]
    print("等待车端完成。请确认已完全停稳、退车结束，再接回网线，保持供电。",flush=True)
    while True:
        try:
            state=status(job)
        except (RuntimeError,subprocess.TimeoutExpired) as exc:
            print("暂时无法连接。",str(exc)[:140])
            if input("接回网线后回车重试，输入 Q 保存待取任务并退出 > ").strip().upper()=="Q":
                return
            continue
        if state=="missing":
            print("车端没有找到本次临时目录。重启或断电会清空日志，未获得本轮测量数据。")
            if input("确认已重启或未启动，输入 RESET 归档此次记录，其他输入退出 > ").strip()=="RESET":
                PENDING.rename(ROOT/(job.split("/")[-1]+".unavailable.json"))
            return
        if state=="done":
            break
        require(state=="busy","车端返回了未知状态。")
        if input("任务尚未完成。待动作结束后按回车刷新，输入 Q 退出 > ").strip().upper()=="Q":
            return
    dest=ROOT/job.split("/")[-1]
    count=fetch(job,dest)
    require((dest/"mode").read_text().strip()==info["mode"] and sha((dest/"BUILD").read_bytes())==info["digest"],
            "版本或分组不一致，请检查目录。")
    print(f"已取回并校验 {count} 个文件，可以断电。\n{dest}",flush=True)
    (dest/"request.json").write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding="utf-8")
    if info.get("review"):
        log_file = dest/"run.log"
        log = log_file.read_text(encoding="utf8",errors="replace") if log_file.exists() else ""
        summary = re.search(r"\[far-ball-summary\] attempts=(\d+) accepted=(\d+)",log)
        if summary:
            print(f"局部复查 {summary[1]} 帧，送交原识别流程 {summary[2]} 帧，保留停稳画面 {len(list(dest.glob('far_*.jpg')))} 张。")
        else:
            print("未收到远球复查统计，请检查本轮日志。")
    if info["mode"]=="observe":
        log=(dest/"run.log").read_text(encoding="utf8",errors="replace")
        print("\n".join(x for x in log.splitlines() if "observe" in x)[-500:])
        require((dest/"exit_code").read_text().strip()=="0" and
                "usable_frames=36 skipped=0 encoder_errors=0 resets=0" in log,"静态采集异常，请检查原始日志。")
        rows=read_csv(dest/"samples.csv")
        print("静态有效序号数",len({r["sequence"] for r in rows}))
        if "ball_frames=0 " in log:
            print("采集正常，但没有任何一帧识别到球。")
        PENDING.unlink()
        return
    if info.get("speed_group"):
        print("按最终结果填。即使进桶，也请在下一项记录重抓、掉球或碰桶。")
    result=input("现场结果  1 进桶  2 夹空  3 掉球  4 未进桶或碰桶  5 中止  回车 未知 > ").strip()
    label={"1":"in","2":"miss","3":"drop","4":"out","5":"aborted"}.get(result,"unknown")
    field=dict(result=label,setup=info["setup"])
    if info.get("speed_group"):
        print("现场异常可连选，如 13 表示挤球和碰桶。")
        while True:
            codes=input("0 无异常  1 挤球  2 重抓  3 碰桶  4 掉球  5 冲过头  6 打滑  7 其他  回车 看不清 > ").strip()
            if not codes or codes == "0" or re.fullmatch("[1-7]+",codes):
                break
        field.update(speed_group=info["speed_group"],events=codes or "?")
    notes=input("可选备注，如电量、轮滑、偏向、录像名或人工量距，直接回车跳过 > ").strip()
    field["notes"]=notes
    (dest/"field.json").write_text(json.dumps(field,
                                               ensure_ascii=False,indent=2), encoding="utf-8")
    PENDING.unlink()
    analyze(dest)
    compare(ROOT)
    print("同版本同摆位对照表",ROOT/"comparison.csv")
    return dest


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("mode",nargs="?",default="menu",choices=["menu","check","fetch",*MODES])
    parser.add_argument("--rebuild",action="store_true")
    args=parser.parse_args()
    mode=args.mode
    if PENDING.exists() or mode=="fetch":
        print("本次只取回已有任务，不启动车辆。")
        recover()
        return
    if mode=="menu":
        print("P0 单球实测，每次只跑一轮。1 和 4 可保存最多 4 张停稳画面。")
        mode={"1":"review","2":"pickup","3":"bucket","4":"observe","5":"check","6":"base"}.get(
            input("1 远球复查与短转优化  2 抓前低速微调  3 靠桶动态减速  4 静态检查  5 只部署  6 原基线  回车退出 > ").strip())
        if not mode:
            return
    print("准备独立的 P0 包，检查有线连接、程序版本和车端空闲状态。",flush=True)
    digest=package(args.rebuild)
    path=stage(digest)
    print(f"已校验 {path}  版本 {digest[:12]}")
    if mode=="check":
        return
    if mode=="observe":
        launch(path,mode,4,"static",digest)
        time.sleep(14)
        recover()
        return
    print(MODES[mode],"。本轮会执行完整抓球、投放和后退。")
    distance = "尽量复现之前约 2.4 米的漏检摆位" if mode=="review" else "球心距车头 1 米"
    print(f"先标好轮位、车头、球位和桶位，{distance}。请预留转弯和后退空间，能随时断电。")
    setup=input("同样摆位用同一编号，默认 S1 > ").strip() or "S1"
    require(re.fullmatch(r"[\w-]{1,32}",setup),"摆位编号请只用文字、数字、下划线或短横线。")
    delay=int(input("车端延时可选 45、60、90 秒，回车默认 45 秒 > ").strip() or 45)
    require(delay in {45,60,90},"无效等待时间。")
    if input(f"准备好后输入 RUN，本轮 {MODES[mode]}，其他输入取消 > ").strip()!="RUN":
        print("已取消，未启动车辆。")
        return
    launch(path,mode,delay,setup,digest)
    input("停稳并完成退车后接回网线，等有线网络恢复，按回车取回数据 > ")
    recover()


if __name__=="__main__":
    try:
        main()
    except (Exception,KeyboardInterrupt) as e:
        print("\n本次未完成。",str(e) or "已退出电脑端。")
        if PENDING.is_file():
            print("待取任务已保留。请勿重复启动车辆，停车后重新双击脚本补取。")
        sys.exit(1)
