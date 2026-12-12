"""Run the real wait loop with a stuck PIC_STATUS and a deterministic virtual clock."""
from pathlib import Path
import subprocess

tools = Path(__file__).resolve().parent.parent / ".build-tools"
jpu = tools.parent / "vendor/sg200x-bsp/src/jpu"
decoder = (jpu / "decoder.rs").read_text(encoding="utf-8")
target = tools / "jpu-wait-test"
# Compare the retained legacy entry point with the production v3 policy.
# Only MMIO, logging and pauses are simulated. Both use 4 us per virtual poll.
legacy = decoder[decoder.index("fn poll_decode_done("):]
legacy = legacy.replace("core::hint::spin_loop();", "TICKS.set(TICKS.get() + 1);")
legacy = legacy.replace("log::warn!", "eprintln!")
source = tools / "jpu-wait-regression.rs"
source.write_text("""
#[path = "../vendor/sg200x-bsp/src/jpu/wait.rs"] pub mod wait;
use std::cell::Cell;
thread_local! { static TICKS: Cell<u64> = const { Cell::new(0) }; }
struct Status;
impl Status {
    fn get(&self) -> u32 { 4 }
    fn is_set(&self, _: u32) -> bool { false }
}
struct Registers { pic_status: Status, pic_errmb: Status }
fn jpu_regs_at(_: usize) -> Registers { Registers { pic_status: Status, pic_errmb: Status } }
fn clear_pic_status_at(_: usize, _: u32) {}
mod status_bits { pub const DONE: u32 = 1; pub const ERROR: u32 = 2; }
use status_bits as MJPEG_PIC_STATUS;
#[test]
fn compare_stuck_empty() {
    assert!(poll_decode_done(0).is_err());
    let legacy_us = TICKS.get() * 4 / 1000;
    assert_eq!(legacy_us, 2_000_000);
    let us = Cell::new(0);
    let Err(wait::DecodeError::Timeout { elapsed_us, empty: true, .. }) = wait::poll(
        || wait::Status { raw: 4, empty: true, ..Default::default() },
        || core::time::Duration::from_micros(us.get()),
        || us.set(us.get() + 4)
    ) else { panic!("stuck empty did not time out") };
    println!("virtual clock: legacy={legacy_us} us, v3={elapsed_us} us");
    assert!((16_000..=16_128).contains(&elapsed_us));
}
""" + legacy, encoding="utf-8")

subprocess.run([Path.home() / ".cargo/bin/rustc", "+nightly-2026-05-28",
                "--edition", "2024", "-Dwarnings", "-O", "--test", source, "-o", target], check=True)
raise SystemExit(subprocess.call([target, "--nocapture", "--test-threads=1"]))
