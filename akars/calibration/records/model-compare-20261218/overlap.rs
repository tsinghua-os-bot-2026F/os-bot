// File replay of the P0 ball and HSV paths. No device besides the TPU.
use akars::{
    bucket::{BucketVision, FrameView},
    camera::{CameraFrame, PlanarFormat},
    tpu::{open_model, InferenceConfig},
};
use std::{
    env,
    error::Error,
    fs::File,
    io::{BufReader, Read},
    path::Path,
    time::Instant,
};
fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = env::args().collect();
    let cfg = akars::config::checked(Path::new(&args[1]))?;
    let mut model = open_model(&args[2])?;
    let mut input = BufReader::new(File::open(&args[3])?);
    let count: usize = args[4].parse()?;
    let mut frame = CameraFrame {
        width: 640,
        height: 360,
        pixels: vec![0u8; 640 * 360 * 2],
    };
    let mut vision = BucketVision::default();
    let mut buckets = Vec::with_capacity(6);
    let mut out = Vec::with_capacity(64);
    let settings = InferenceConfig {
        confidence_threshold: 0.25,
        ..Default::default()
    };
    for i in 0..count {
        input.read_exact(&mut frame.pixels)?;
        let view = FrameView {
            pixels: &frame.pixels,
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        };
        if i == 0 {
            for _ in 0..4 {
                model.infer_timed_into(&frame, settings, None, &mut out)?;
                vision.detect_all(view, &cfg.bucket, &mut buckets);
            }
        }
        let mut previous = None;
        for rep in 0..2 {
            let parallel = (i + rep) % 2 == 1;
            let start = Instant::now();
            let job = if parallel {
                Some(model.start_forward_async(&frame)?)
            } else {
                model.infer_timed_into(&frame, settings, None, &mut out)?;
                None
            };
            let first = start.elapsed().as_micros();
            vision.detect_all(view, &cfg.bucket, &mut buckets);
            let second = start.elapsed().as_micros();
            if let Some(task) = job {
                model.wait_forward_async_into(task, settings, None, &mut out)?;
            }
            let total = start.elapsed().as_micros();
            let fingerprint: Vec<_> = out
                .iter()
                .map(|d| {
                    (
                        d.cls,
                        d.score.to_bits(),
                        d.bbox.x.to_bits(),
                        d.bbox.y.to_bits(),
                        d.bbox.w.to_bits(),
                        d.bbox.h.to_bits(),
                    )
                })
                .collect();
            let current = (fingerprint, buckets.clone());
            if let Some(p) = previous {
                if p != current {
                    return Err("different detections".into());
                }
            }
            previous = Some(current);
            println!(
                "pair,{i},{rep},{parallel},{first},{},{},{total},{},{}",
                second - first,
                total - second,
                out.len(),
                buckets.len()
            );
        }
    }
    println!("matched {count}");
    Ok(())
}
