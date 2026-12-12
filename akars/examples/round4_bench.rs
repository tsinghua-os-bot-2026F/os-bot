use akars::{
    bucket::{self, BucketVision},
    camera::PlanarFormat,
    detector::{parse_yolov8_raw_heads_into, Detection, RawData, RawTensor},
    image_bridge::{ImagePreprocessor, Yuv420Layout},
    tpu::ModelInputFormat,
};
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
    for _ in 0..30 {
        work();
    }
    let mut best_p50 = u64::MAX;
    let mut best_p95 = u64::MAX;
    let before = COUNT.load(Ordering::Relaxed);
    for _ in 0..3 {
        let mut samples = [0u64; 300];
        for sample in &mut samples {
            let start = Instant::now();
            work();
            *sample = start.elapsed().as_nanos() as u64;
        }
        samples.sort_unstable();
        if samples[149] < best_p50 {
            best_p50 = samples[149];
            best_p95 = samples[284];
        }
    }
    let allocs = COUNT.load(Ordering::Relaxed) - before;
    assert_eq!(allocs, 0, "{label} allocated");
    println!(
        "{label:34} allocs/300={allocs:<4} p50={:>7.1} us  p95={:>7.1} us",
        best_p50 as f64 / 1000.0,
        best_p95 as f64 / 1000.0
    );
}

type RawHeads = (
    Vec<i8>,
    Vec<i8>,
    Vec<i8>,
    Vec<i8>,
    Vec<i8>,
    Vec<i8>,
    [usize; 6],
);

fn make_raw6(w: usize, h: usize, stride0: usize, classes: usize) -> RawHeads {
    let (gw0, gh0) = (w / stride0, h / stride0);
    let (gw1, gh1) = (w / 16, h / 16);
    let (gw2, gh2) = (w / 32, h / 32);
    let (n0, n1, n2) = (gw0 * gh0, gw1 * gh1, gw2 * gh2);
    let mut cls0 = vec![-80i8; n0 * classes];
    let mut reg0 = vec![-20i8; 64 * n0];
    let mut cls1 = vec![-80i8; n1 * classes];
    let mut reg1 = vec![-20i8; 64 * n1];
    let mut cls2 = vec![-80i8; n2 * classes];
    let mut reg2 = vec![-20i8; 64 * n2];
    for i in [n0 / 3, n0 / 3 + 1] {
        cls0[i] = 45;
        reg0[i] = 60;
    }
    if classes == 2 {
        cls0[n0 + n0 / 3] = 45;
    }
    cls1[n1 / 2] = 55;
    reg1[n1 / 2] = 60;
    cls2[n2 / 2] = 60;
    reg2[n2 / 2] = 60;
    (
        cls0,
        reg0,
        cls1,
        reg1,
        cls2,
        reg2,
        [gw0, gh0, gw1, gh1, gw2, gh2],
    )
}

fn main() {
    let mut cfg = akars::config::Config::default();
    cfg.bucket.bucket_color = akars::config::BucketColor::Red;
    akars::config::init(cfg);
    bucket::warmup_lut();

    let size = 640 * 360;
    // Background frame (no bucket -> U/V near 105, exercises 8B SWAR skip)
    let mut bg_frame = vec![110u8; size * 2];
    bg_frame[size..].fill(105);

    // Bucket-hit frame (~22% red blob in center)
    let mut hit_frame = bg_frame.clone();
    for row in 60..300 {
        for col in 80..240 {
            let pos = row * 320 + col;
            hit_frame[size + pos] = 85;
            hit_frame[size + size / 2 + pos] = 255;
        }
    }

    let mut pre = ImagePreprocessor::new();
    let mut t640 = vec![0u8; Yuv420Layout::packed(640, 480).total_bytes];
    bench("i420_640x480_cached", || {
        pre.prepare_i422_cached(
            black_box(&hit_frame),
            black_box(&mut t640),
            (640, 360),
            (640, 480),
            ModelInputFormat::Yuv420Planar,
        )
        .unwrap();
    });

    let mut t512 = vec![0u8; Yuv420Layout::packed(512, 288).total_bytes];
    bench("i420_512x288_5to4_cached", || {
        pre.prepare_i422_cached(
            black_box(&hit_frame),
            black_box(&mut t512),
            (640, 360),
            (512, 288),
            ModelInputFormat::Yuv420Planar,
        )
        .unwrap();
    });

    let mut t384 = vec![0u8; Yuv420Layout::cv181x_aligned(384, 224).total_bytes];
    bench("i420_384x224_5to3_aligned", || {
        pre.prepare_i422_cached_aligned(
            black_box(&hit_frame),
            black_box(&mut t384),
            (640, 360),
            (384, 224),
            ModelInputFormat::Yuv420Planar,
            true,
        )
        .unwrap();
    });

    let mut t320 = vec![0u8; Yuv420Layout::cv181x_aligned(320, 192).total_bytes];
    bench("i420_320x192_2to1_aligned", || {
        pre.prepare_i422_cached_aligned(
            black_box(&hit_frame),
            black_box(&mut t320),
            (640, 360),
            (320, 192),
            ModelInputFormat::Yuv420Planar,
            true,
        )
        .unwrap();
    });

    let mut vision = BucketVision::default();
    bench("bucket_swar_lut_empty_i422", || {
        black_box(vision.detect(
            black_box(&bg_frame),
            640,
            360,
            PlanarFormat::I422,
            1000,
            None,
        ));
    });
    bench("bucket_swar_lut_hit_i422", || {
        black_box(vision.detect(
            black_box(&hit_frame),
            640,
            360,
            PlanarFormat::I422,
            1000,
            None,
        ));
    });

    let mut dets: Vec<Detection> = Vec::with_capacity(64);
    for (label, w, h, stride0, classes) in [
        ("decode_raw6_p345_2cls_int8_384", 384usize, 224usize, 8usize, 2usize),
        ("decode_raw6_p345_2cls_int8_320", 320usize, 192usize, 8usize, 2usize),
        ("decode_raw6_int8_512x288_9936", 512usize, 288usize, 4usize, 1usize),
        ("decode_raw6_int8_384x224_5628", 384usize, 224usize, 4usize, 1usize),
        ("decode_raw6_int8_320x192_4140", 320usize, 192usize, 4usize, 1usize),
    ] {
        let (cls0, reg0, cls1, reg1, cls2, reg2, g) = make_raw6(w, h, stride0, classes);
        let heads = [
            RawTensor {
                data: RawData::Int8(&reg0, 0.1),
                shape: [1, 64, g[1] as i32, g[0] as i32],
            },
            RawTensor {
                data: RawData::Int8(&cls0, 0.05),
                shape: [1, classes as i32, g[1] as i32, g[0] as i32],
            },
            RawTensor {
                data: RawData::Int8(&reg1, 0.1),
                shape: [1, 64, g[3] as i32, g[2] as i32],
            },
            RawTensor {
                data: RawData::Int8(&cls1, 0.05),
                shape: [1, classes as i32, g[3] as i32, g[2] as i32],
            },
            RawTensor {
                data: RawData::Int8(&reg2, 0.1),
                shape: [1, 64, g[5] as i32, g[4] as i32],
            },
            RawTensor {
                data: RawData::Int8(&cls2, 0.05),
                shape: [1, classes as i32, g[5] as i32, g[4] as i32],
            },
        ];
        bench(label, || {
            parse_yolov8_raw_heads_into(
                black_box(&heads),
                w as i32,
                h as i32,
                classes as i32,
                0.5,
                &mut dets,
            );
            black_box(&dets);
        });
    }
}
