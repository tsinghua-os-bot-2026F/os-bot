from pathlib import Path
import sys


sys.path.insert(0, str(Path(__file__).resolve().parent))
from variant import MODE, script


def change(filename, old, new):
    path = Path(filename)
    text = path.read_text()
    if text.count(old) != 1:
        raise ValueError(f"Unexpected source in {filename}: {old[:60]!r}")
    path.write_text(text.replace(old, new))


def prepare(stage, work):
    if stage not in ("race", "race-qemu") or Path.cwd() != (work / "tgoskits").resolve():
        raise ValueError("Use the isolated competition build directory")
    source = Path("os/StarryOS")
    runtime = Path("os/arceos/modules/axruntime/src/lib.rs")
    devices = runtime.with_name("devices.rs")
    text = devices.read_text()
    start = text.index("pub(crate) fn init_net() {")
    end = text.index("\n}", start)
    change(devices, text[start:end], "pub(crate) fn init_net() {\n    register_unix_namespace();")
    change(runtime, '    let log_level = option_env!("AX_LOG").unwrap_or("info");', '    let log_level = "warn";')
    init = script("init.sh")
    (source / "starryos/src/init.sh").write_text(init)
    if stage == "race-qemu":
        # Use the same vector trap path without enabling hardware-only MAE PTEs.
        change(source / "kernel/Cargo.toml",
               'ax-cpu = { workspace = true, features = ["fp-simd"] }',
               'ax-cpu = { workspace = true, features = ["fp-simd", "sg2002-xtheadvector"] }')
        return
    board = source / "configs/board/aka-00-sg2002.toml"
    change(board, '"starry-kernel/sg2002"', '"starry-kernel/sg2002-camera-jpu-v3-r3"')
    text = runtime.read_text()
    banner = text[text.index('    ax_println!("{}", LOGO);'):text.index('    ax_log::init();')]
    change(runtime, banner, f'    ax_println!("AKA00 RACE {MODE}");\n')
    device = source / "kernel/src/pseudofs/dev"
    camera = device / "cvi_usb_camera.rs"
    change(device / "mod.rs", '\nmod cvi_usb_camera;', '\npub(crate) mod cvi_usb_camera;')
    original = camera.read_text()
    start = original.index("        unsafe {\n            enable_usb_clocks_cv181x();")
    end = original.index("        ax_task::sleep(Duration::from_micros(2_000_000));", start)
    power_on = original[start:end]
    change(camera, power_on + "        ax_task::sleep(Duration::from_micros(2_000_000));", """
        let remaining = camera_ready_at().saturating_sub(ax_runtime::hal::time::monotonic_time());
        if !remaining.is_zero() {
            ax_task::sleep(remaining);
        }""".lstrip("\n"))
    change(camera, "impl UsbCameraState {", """
pub(crate) fn camera_ready_at() -> Duration {
    static READY: ax_lazyinit::LazyInit<Duration> = ax_lazyinit::LazyInit::new();
    READY.call_once(|| {
""" + power_on + """        ax_runtime::hal::time::monotonic_time() + Duration::from_secs(2)
    });
    *READY
}

impl UsbCameraState {""")
    change(source / "kernel/src/entry.rs", "    static_keys::global_init();",
           "    static_keys::global_init();\n    pseudofs::dev::cvi_usb_camera::camera_ready_at();")


if __name__ == "__main__":
    prepare(sys.argv[1], Path(sys.argv[2]))
