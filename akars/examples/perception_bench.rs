use akars::camera::{CameraFrame, UsbCamera};
use akars::config::Config;
use akars::frame_feed::{Latest, Stamp};
use akars::tpu::{open_model, InferTiming, InferenceConfig};
use std::error::Error;
use std::time::{Duration, Instant};

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if let [command, path, fixtures @ ..] = args.as_slice() {
        if command == "compare" {
            let mut model = open_model(path)?;
            let mut boxes = 0;
            for fixture in fixtures {
                let frame = CameraFrame { pixels: std::fs::read(fixture)?, width: 640, height: 360 };
                if frame.pixels.len() != 640 * 360 * 2 {
                    return Err("expected a 640x360 I422 fixture".into());
                }
                let settings = InferenceConfig::default();
                let mut reference = Vec::new();
                model.infer_timed_into(&frame, settings, None, &mut reference)?;
                for _ in 0..3 {
                    let task = model.start_forward_async(&frame)?;
                    let mut actual = Vec::new();
                    model.wait_forward_async_into(task, settings, None, &mut actual)?;
                    let key = |item: &akars::detector::Detection| (item.cls, item.batch_idx,
                        [item.score, item.bbox.x, item.bbox.y, item.bbox.w, item.bbox.h].map(f32::to_bits));
                    if !reference.iter().map(key).eq(actual.iter().map(key)) {
                        return Err(format!("sync/async mismatch: {fixture}").into());
                    }
                }
                println!("matched fixture={fixture} boxes={}", reference.len());
                boxes += reference.len();
            }
            if boxes == 0 {
                return Err("no positive detections in replay".into());
            }
            return Ok(());
        }
    }
    let [model_path, profile, mode, seconds] = args.as_slice() else {
        return Err("usage: perception_bench MODEL PROFILE sync|latest|async|both|mmap SECONDS".into());
    };
    if !matches!(mode.as_str(), "sync" | "latest" | "async" | "both" | "mmap") {
        return Err("unknown mode".into());
    }
    let seconds: u64 = seconds.parse()?;
    if !(1..=300).contains(&seconds) {
        return Err("expected 1..300 seconds".into());
    }
    let mut cfg: Config = toml::from_str(&std::fs::read_to_string(profile)?)?;
    cfg.chassis.camera_mmap = mode == "mmap";
    let mut camera = UsbCamera::open("/dev/cvi-usb-camera0")?;
    camera.prepare(&cfg.chassis)?;
    if mode == "mmap" && !camera.mapped() {
        return Err("mmap unavailable".into());
    }
    let before = camera.try_get_diag()?;
    let mut model = open_model(model_path)?;
    eprintln!("mode={mode} {}", model.summary());
    let mut camera = Some(camera);
    let latest = if matches!(mode.as_str(), "latest" | "both") {
        Some(Latest::open(camera.take().unwrap())?)
    } else {
        None
    };
    let mut buffer = CameraFrame::default();
    let mut detections = Vec::with_capacity(64);
    let mut samples = Vec::with_capacity(seconds as usize * 100);
    let started = Instant::now();
    let limit = Duration::from_secs(seconds);
    let mut previous = None;
    let mut sequence = 0;
    let mut ball_frames = 0usize;
    let mut luma_sum = 0u64;
    let mut luma_count = 0u64;
    while started.elapsed() < limit {
        let requested = Instant::now();
        let (stamp, frame) = match latest.as_ref() {
            Some(feed) => {
                let stamp = feed.receive(&mut buffer, started, Duration::from_millis(500))?;
                (stamp, buffer.view())
            }
            None => {
                let frame = camera.as_mut().unwrap().frame_view(&mut buffer)?;
                (Stamp { sequence: sequence + 1, requested, delivered: Instant::now() }, frame)
            }
        };
        let acquired = Instant::now();
        let mut timing = InferTiming::default();
        let inference = InferenceConfig::default();
        if matches!(mode.as_str(), "async" | "both") {
            let job = model.start_forward_async(&frame)?;
            std::thread::yield_now();
            model.wait_forward_async_into(job, inference, Some(&mut timing), &mut detections)?;
        } else {
            model.infer_timed_into(&frame, inference, Some(&mut timing), &mut detections)?;
        }
        let ready = Instant::now();
        ball_frames += usize::from(detections.iter().any(|item| item.cls == 0));
        if samples.len() % 30 == 0 {
            let luma = &frame.pixels[..usize::from(frame.width) * usize::from(frame.height)];
            for &pixel in luma.iter().step_by(251) {
                luma_sum += u64::from(pixel);
                luma_count += 1;
            }
        }
        samples.push((
            stamp.sequence, stamp.sequence - sequence - 1,
            (acquired - requested).as_micros(), timing.preprocess_us,
            timing.forward_us, timing.postprocess_us,
            (ready - stamp.delivered).as_micros(), (ready - stamp.requested).as_micros(),
            previous.map(|end| ready.duration_since(end).as_micros()).unwrap_or(0),
        ));
        sequence = stamp.sequence;
        previous = Some(ready);
    }
    if let Some(camera) = camera.as_ref() {
        if mode == "mmap" && !camera.mapped() {
            return Err("mmap fell back during capture".into());
        }
        if let (Some(start), Some(end)) = (before, camera.try_get_diag()?) {
            eprintln!("camera_delta={:?}", end.since(start));
        }
    }
    eprintln!("quality frames={} ball_frames={ball_frames} mean_y={:.1}",
        samples.len(), luma_sum as f64 / luma_count.max(1) as f64);
    println!("seq,skipped,capture_us,pre_us,forward_us,post_us,delivered_ready_us,request_ready_us,result_interval_us");
    for (seq, skipped, capture, pre, forward, post, delivered, request, interval) in samples {
        println!("{seq},{skipped},{capture},{pre},{forward},{post},{delivered},{request},{interval}");
    }
    Ok(())
}
