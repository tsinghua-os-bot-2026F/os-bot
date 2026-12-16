import os
from pathlib import Path
import re
import shutil
from statistics import median
import struct
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from storage_qemu import boot, debugfs
from check_hybrid import ROOT, check


PIE = r'''
static int value = 23;
static int *volatile references[257] = {[0 ... 256] = &value};
void _start(void) {
    int status = 0;
    for (int index = 0; index < 257; index++) {
        if (references[index] != &value) {
            status = 9;
            break;
        }
    }
    register long result __asm__("a0") = status;
    register long operation __asm__("a7") = 93;
    __asm__ volatile("ecall" : : "r"(result), "r"(operation) : "memory");
    __builtin_unreachable();
}
'''

STANDBY_CONTROLLER = r'''
void _start(void) {
    for (;;) {
        register long operation __asm__("a7") = 124;
        __asm__ volatile("ecall" : : "r"(operation) : "memory");
    }
}
'''

PROBE = '''#!/bin/sh
set -e
trap 'echo HYBRID_FAILED "$?"; echo STORAGE_PROBE_OK' EXIT
service=/etc/init.d/chenlongos-akars
active=/root/active.cvimodel
embedded=/tmp/aka00-384-20411c19.cvimodel
echo STANDBY_PROBE
sh /usr/bin/chenlongos-init
sleep 1
test -f /tmp/ssh-called
test ! -e /tmp/warmup-called
test ! -e /run/akars.pid
if sh "$service" status; then exit 1; fi
cat /proc/aka00_loader
echo DYNAMIC_PROBE
/root/p01/akars map-check /root/p01/06-p0.toml
cat /proc/aka00_loader
/root/p01/akars map-check /root/p01/07-p1.toml
cat /proc/aka00_loader
echo STATIC_PROBE
/root/relocations
echo STATIC_OK
for program in /root/bad-*; do
    if "$program"; then echo "unexpected success $program"; exit 1; fi
    echo "rejected $program"
done
echo MODEL_PROBE
sha256sum "$embedded"
/bin/busybox rm -f "$active"
ln -s yolov8n_tennis_v4.cvimodel "$active"
test "$(sh "$service" model-path)" = "$active"
/bin/busybox rm -f "$active"
ln -s tennis384-raw.cvimodel "$active"
test "$(sh "$service" model-path)" = "$embedded"
test "$(AKARS_PIN_EMBEDDED=1 sh "$service" model-path)" = "$embedded"
test "$(AKARS_MODEL="$active" sh "$service" model-path)" = "$active"
if AKARS_MODEL=/missing sh "$service" model-path; then exit 1; fi
echo MANUAL_PROBE
/bin/busybox rm -f /root/akars-boot.log
sh "$service" start &
first=$!
sh "$service" start &
second=$!
successes=0
if wait "$first"; then successes=$((successes + 1)); fi
if wait "$second"; then successes=$((successes + 1)); fi
test "$successes" -eq 1
test "$(pidof akars)" = "$(cat /run/akars.pid)"
sh "$service" status
grep -Fq "model=$embedded(kernel)" /root/akars-boot.log
if sh "$service" start; then exit 1; fi
AKARS_PIN_EMBEDDED=1 sh "$service" restart
test "$(pidof akars)" = "$(cat /run/akars.pid)"
sh "$service" stop
if sh "$service" status; then exit 1; fi
if pidof akars; then exit 1; fi
echo SINGLE_CONTROLLER_OK
sh "$service" start &
pending=$!
polls=0
until [ -d /tmp/aka00-akars-starting ]; do
    test "$polls" -lt 100
    polls=$((polls + 1))
    sleep 0.01
done
sh "$service" stop
if wait "$pending"; then exit 1; fi
if pidof akars; then exit 1; fi
test ! -d /tmp/aka00-akars-starting
test ! -d /tmp/aka00-akars-stopping
echo CANCEL_START_OK
echo MANUAL_OK
cp /root/relocations /root/akars
/root/akars
echo REPLACED_OK
touch /root/disable-ram-model
test "$(sh "$service" model-path)" = "$active"
/bin/busybox rm -f /root/disable-ram-model
printf X | /bin/busybox dd of=/root/tennis384-raw.cvimodel bs=1 count=1 conv=notrunc 2>/dev/null
test "$(sh "$service" model-path)" = "$active"
cp "$embedded" /root/tennis384-raw.cvimodel
printf X | /bin/busybox dd of="$embedded" bs=1 count=1 conv=notrunc 2>/dev/null
test "$(AKARS_PIN_EMBEDDED=1 sh "$service" model-path)" = "$active"
/bin/busybox rm -f "$embedded"
test "$(sh "$service" model-path)" = "$active"
test ! -e /run/akars.pid
trap - EXIT
echo HYBRID_OK
echo STORAGE_PROBE_OK
while true; do sleep 60; done
'''


def put(image, scratch, destination, data):
    payload = scratch / 'payload'
    payload.write_bytes(data)
    debugfs(image, f'rm {destination}', True)
    debugfs(image, f'write {payload} {destination}', True)
    debugfs(image, f'set_inode_field {destination} mode 0100755', True)
    if debugfs(image, f'cat {destination}') != data:
        raise RuntimeError(f'Failed to install test file {destination}')


def benchmark(kernel, baseline, image, scratch, report):
    script = '''#!/bin/sh
set -e
trap 'echo BENCH_FAILED; echo STORAGE_PROBE_OK' EXIT
for step in cold repeat; do
    read -r start rest < /proc/uptime
    /root/p01/akars map-check /root/p01/06-p0.toml
    read -r finish rest < /proc/uptime
    echo "BENCH $step $start $finish"
done
trap - EXIT
echo STORAGE_PROBE_OK
while true; do sleep 60; done
'''
    put(image, scratch, '/usr/bin/starry-run-case-tests', script.encode())
    times = {'baseline': [], 'hybrid': []}
    targets = [('baseline', baseline), ('hybrid', kernel)]
    for cycle in range(3):
        for name, target in targets:
            copy = scratch / 'cycle.img'
            shutil.copyfile(image, copy)
            log = report / f'{name}-{cycle + 1}.log'
            boot(target, copy, log)
            output = log.read_text(errors='replace')
            stamps = re.findall(r'BENCH (cold|repeat) ([0-9.]+) ([0-9.]+)', output)
            if ([stamp[0] for stamp in stamps] != ['cold', 'repeat'] or 'BENCH_FAILED' in output
                    or output.count('smart_ready=false assist_ready=true') != 2):
                raise RuntimeError(f'Failed benchmark, inspect {log}')
            elapsed = [round(1000 * (float(end) - float(start))) for _, start, end in stamps]
            times[name].append(elapsed)
            print(name, cycle + 1, 'map-check cold/repeat ms', *elapsed, flush=True)
        targets.reverse()
    for name, samples in times.items():
        print(name, 'median cold/repeat ms', *(median(column) for column in zip(*samples)))


def run_test(kernel, source, app, report, baseline=None):
    check(kernel)
    compiler = os.getenv('CC_RISCV', str(Path.home() / 'workstream-c/cross/riscv64-linux-musl-gcc'))
    sysroot = Path(subprocess.check_output([compiler, '-print-sysroot'], text=True).strip())
    libc = sysroot / 'usr/lib64/lp64d/libc.so'
    report.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(prefix='hybrid-qemu-') as folder:
        scratch = Path(folder)
        image = scratch / 'root.img'
        shutil.copyfile(source, image)
        probe = scratch / 'static-pie'
        controller = scratch / 'standby'
        for target, program in [(probe, PIE), (controller, STANDBY_CONTROLLER)]:
            subprocess.run([compiler, '-x', 'c', '-fPIE', '-ffreestanding', '-fno-stack-protector', '-nostdlib',
                            '-pie', '-Wl,--no-dynamic-linker,-e,_start', '-o', target, '-'],
                           input=program, text=True, check=True)
        relocations = subprocess.check_output(['readelf', '-Wr', probe])
        if relocations.count(b'R_RISCV_RELATIVE') < 257:
            raise RuntimeError('Static PIE probe lacks relocation records')
        debugfs(image, 'mkdir /root/p01', True)
        for name in ('06-p0.toml', '07-p1.toml'):
            put(image, scratch, '/root/p01/' + name, (ROOT / 'akars/profiles' / name).read_bytes())
        for destination, path in [('/lib/libc.so', libc), ('/root/p01/akars', app),
                                  ('/root/tennis384-raw.cvimodel', ROOT / 'akars/models/tennis384-raw.cvimodel'),
                                  ('/root/relocations', probe), ('/root/akars', controller),
                                  ('/usr/bin/chenlongos-init', ROOT / 'card-tools/wired/chenlongos-hybrid'),
                                  ('/etc/init.d/chenlongos-akars', ROOT / 'akars/scripts/round4-chenlongos-akars.init')]:
            put(image, scratch, destination, path.read_bytes())
        put(image, scratch, '/etc/init.d/aka00-wired', b'#!/bin/sh\ntouch /tmp/ssh-called\n')
        put(image, scratch, '/root/warmup.sh', b'#!/bin/sh\ntouch /tmp/warmup-called\n')
        if baseline is not None:
            benchmark(kernel, baseline, image, scratch, report)
        put(image, scratch, '/usr/bin/starry-run-case-tests', PROBE.encode())
        put(image, scratch, '/root/bad-short', probe.read_bytes()[:20])
        for name, offset, value in [('entry', 24, 2**64 - 1), ('headers', 32, 2**64 - 8)]:
            data = bytearray(probe.read_bytes())
            struct.pack_into('<Q', data, offset, value)
            put(image, scratch, '/root/bad-' + name, data)
        log = report / 'hybrid.log'
        boot(kernel, image, log)
        output = log.read_text(errors='replace')
        expected = (ROOT / 'kernel/src/boot/model.sha256').read_text().split()[0]
        counters = re.findall(r'akars_loads=(\d+) first_load_us=(\d+) last_load_us=(\d+)', output)
        if ('HYBRID_OK' not in output or 'HYBRID_FAILED' in output or 'STATIC_OK' not in output
                or 'MANUAL_OK' not in output or 'REPLACED_OK' not in output or 'already running' not in output
                or 'SINGLE_CONTROLLER_OK' not in output or 'CANCEL_START_OK' not in output
                or expected not in output or output.count('rejected /root/bad-') != 3
                or output.count('smart_ready=false assist_ready=true') != 2
                or [row[0] for row in counters] != ['0', '1', '2'] or counters[0] != ('0', '0', '0')
                or counters[1][1] != counters[1][2] or counters[1][1] != counters[2][1]
                or '0' in counters[2][1:]
                or 'model_ok=true' not in output or 'syntax error' in output
                or '[aka00-elf]' in output.split('DYNAMIC_PROBE')[0]):
            raise RuntimeError(f'Hybrid regression failed, inspect {log}')
        print('QEMU hybrid passed, P0/P1 kernel load_us', *counters[2][1:], 'log', log)


if __name__ == '__main__':
    run_test(*(Path(value).resolve() for value in sys.argv[1:]))
