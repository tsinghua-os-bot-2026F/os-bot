use akars::{
    bucket::{detect_bucket, BucketVision},
    camera::PlanarFormat,
    detector::{
        parse_yolov8_output_into, parse_yolov8_raw_heads_into, parse_yolov8_single_raw_into,
        Detection, RawData, RawTensor,
    },
    image_bridge::{yuv422p_to_yuv420p_scaled, ImagePreprocessor},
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
        "{label:30} allocs/300={allocs:<4} p50={:>7.1} us  p95={:>7.1} us",
        samples[149] as f64 / 1000.0,
        samples[284] as f64 / 1000.0
    );
}

fn main() {
    let mut cfg = akars::config::Config::default();
    cfg.bucket.bucket_color = akars::config::BucketColor::Red;
    akars::config::init(cfg);

    let size = 640 * 360;
    let mut frame = vec![128u8; size * 2];
    for row in 60..300 {
        for col in 80..240 {
            let pos = row * 320 + col;
            frame[size + pos] = 85;
            frame[size + size / 2 + pos] = 255;
        }
    }

    let mut tensor_640 = vec![0u8; 640 * 480 * 3 / 2];
    bench("i420_640x480_uncached", || {
        yuv422p_to_yuv420p_scaled(
            black_box(&frame),
            black_box(&mut tensor_640),
            640,
            360,
            640,
            480,
        )
        .unwrap();
    });

    let mut pre = ImagePreprocessor::new();
    bench("i420_640x480_cached", || {
        pre.prepare_i422_cached(
            black_box(&frame),
            black_box(&mut tensor_640),
            (640, 360),
            (640, 480),
            ModelInputFormat::Yuv420Planar,
        )
        .unwrap();
    });

    let mut tensor_512 = vec![0u8; 512 * 288 * 3 / 2];
    bench("i420_512x288_5to4_fast", || {
        pre.prepare_i422_cached(
            black_box(&frame),
            black_box(&mut tensor_512),
            (640, 360),
            (512, 288),
            ModelInputFormat::Yuv420Planar,
        )
        .unwrap();
    });

    let mut vision = BucketVision::default();
    bench("bucket_lut_fused_i422", || {
        black_box(vision.detect(black_box(&frame), 640, 360, PlanarFormat::I422, 1000, None));
    });

    let mut fp32 = vec![0.1f32; 5 * 6300];
    for index in (3..6300).step_by(733) {
        fp32[4 * 6300 + index] = 0.75;
        fp32[index] = index as f32 / 10.0;
    }
    let mut dets: Vec<Detection> = Vec::with_capacity(64);
    bench("decode_single_fp32_6300", || {
        parse_yolov8_output_into(black_box(&fp32), [1, 5, 6300, 1], 1, 0.5, &mut dets);
        black_box(&dets);
    });

    let int8: Vec<i8> = fp32.iter().map(|&v| (v * 100.0).clamp(-127.0, 127.0) as i8).collect();
    bench("decode_single_int8_6300", || {
        parse_yolov8_single_raw_into(
            RawTensor {
                data: RawData::Int8(black_box(&int8), 0.01),
                shape: [1, 5, 6300, 1],
            },
            1,
            0.5,
            &mut dets,
        );
        black_box(&dets);
    });

    // 512x288 6-head raw DFL (P2 72x128 + P4 18x32 + P5 9x16 = 9936 anchors).
    let (n0, n1, n2) = (72 * 128, 18 * 32, 9 * 16);
    let mut cls0 = vec![-80i8; n0];
    let mut reg0 = vec![-20i8; 64 * n0];
    let mut cls1 = vec![-80i8; n1];
    let mut reg1 = vec![-20i8; 64 * n1];
    let mut cls2 = vec![-80i8; n2];
    let mut reg2 = vec![-20i8; 64 * n2];
    for i in [500, 501, 502] {
        cls0[i] = 40;
        reg0[i] = 60;
    }
    cls1[200] = 55;
    reg1[200] = 60;
    cls2[70] = 60;
    reg2[70] = 60;

    let raw_heads = [
        RawTensor { data: RawData::Int8(&reg0, 0.1), shape: [1, 64, 72, 128] },
        RawTensor { data: RawData::Int8(&cls0, 0.05), shape: [1, 1, 72, 128] },
        RawTensor { data: RawData::Int8(&reg1, 0.1), shape: [1, 64, 18, 32] },
        RawTensor { data: RawData::Int8(&cls1, 0.05), shape: [1, 1, 18, 32] },
        RawTensor { data: RawData::Int8(&reg2, 0.1), shape: [1, 64, 9, 16] },
        RawTensor { data: RawData::Int8(&cls2, 0.05), shape: [1, 1, 9, 16] },
    ];
    bench("decode_raw6_int8_9936", || {
        parse_yolov8_raw_heads_into(black_box(&raw_heads), 512, 288, 1, 0.5, &mut dets);
        black_box(&dets);
    });

    println!(
        "sanity bucket={:?} raw6_hits={}",
        detect_bucket(&frame, 640, 360, PlanarFormat::I422, 1000),
        dets.len()
    );
}
