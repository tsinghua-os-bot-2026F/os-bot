#![allow(unexpected_cfgs)]
use akars::{bucket::detect_bucket, camera::PlanarFormat, image_bridge::*};
use std::{
    alloc::{GlobalAlloc, Layout, System},
    hint::black_box,
    sync::atomic::{AtomicUsize, Ordering},
    time::Instant,
};

struct Counting;
static COUNT: AtomicUsize = AtomicUsize::new(0);
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        COUNT.fetch_add(1, Ordering::Relaxed);
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}
#[global_allocator]
static ALLOC: Counting = Counting;
fn bench(label: &str, mut work: impl FnMut()) {
    for _ in 0..20 {
        work();
    }
    let mut samples = [0u64; 300];
    let before = COUNT.load(Ordering::Relaxed);
    for sample in &mut samples {
        let start = Instant::now();
        work();
        *sample = start.elapsed().as_nanos() as u64;
    }
    let allocs = COUNT.load(Ordering::Relaxed) - before;
    samples.sort_unstable();
    println!(
        "{label} allocations/300={allocs} p50_ns={} p95_ns={}",
        samples[149], samples[284]
    );
}
fn main() {
    let mut config = akars::config::Config::default();
    config.bucket.bucket_color = akars::config::BucketColor::Red;
    akars::config::init(config);
    let size = 640 * 360;
    let mut frame = vec![128; size * 2];
    for row in 60..300 {
        for col in 80..240 {
            let pos = row * 320 + col;
            frame[size + pos] = 85;
            frame[size + size / 2 + pos] = 255;
        }
    }
    let mut tensor = vec![0; 640 * 480 * 3 / 2];

    bench("i420", || {
        yuv422p_to_yuv420p_scaled(
            black_box(&frame),
            black_box(&mut tensor),
            640,
            360,
            640,
            480,
        )
        .unwrap();
    });
    let mut vision = akars::bucket::BucketVision::default();
    bench("bucket", || {
        black_box(vision.detect(black_box(&frame), 640, 360, PlanarFormat::I422, 1000, None));
    });
    let mut data = vec![0.1f32; 5 * 6300];
    for index in (3..6300).step_by(733) {
        data[4 * 6300 + index] = 0.75;
        data[index] = index as f32 / 10.;
    }
    let decode =
        |values: &[f32]| akars::detector::parse_yolov8_output(values, [1, 5, 6300, 1], 1, 0.5);
    bench("fp32_output_decode", || {
        #[cfg(round_one)]
        let input = black_box(&data).to_vec();
        #[cfg(not(round_one))]
        let input = black_box(&data);
        black_box(decode(input.as_slice()));
    });
    println!(
        "result {:?} {:?} {:016x}",
        decode(&data),
        detect_bucket(&frame, 640, 360, PlanarFormat::I422, 1000),
        tensor.iter().fold(0xcbf29ce484222325u64, |hash, byte| (hash
            ^ u64::from(*byte))
        .wrapping_mul(0x100000001b3))
    );
    for path in std::env::args().skip(1) {
        let jpg = std::fs::read(&path).unwrap();
        let dims = ImagePreprocessor::new()
            .image_to_tensor(
                &jpg,
                &mut tensor,
                (640, 480),
                akars::tpu::ModelInputFormat::Yuv420Planar,
            )
            .unwrap();
        println!(
            "sample {path} {dims:?} {:016x}",
            tensor.iter().fold(0xcbf29ce484222325u64, |hash, byte| (hash
                ^ u64::from(*byte))
            .wrapping_mul(0x100000001b3))
        );
    }
}
