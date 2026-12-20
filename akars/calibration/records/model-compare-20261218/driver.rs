// File replay on SG2002. No camera, actuator or serial ports.
use akars::camera::CameraFrame;
use akars::tpu::{open_model, InferTiming, InferenceConfig};
use std::{
    env,
    error::Error,
    fs::File,
    io::{BufReader, Read},
    time::Instant,
};

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = env::args().collect();
    let mut model = open_model(&args[1])?;
    println!("model {}", model.summary());
    let (w, h) = if args[3] == "crop" {
        (384, 224)
    } else {
        (640, 360)
    };
    let bytes = (w * h * 2) as usize;
    let frames: usize = args[4].parse()?;
    let mut input = BufReader::new(File::open(&args[2])?);
    let mut frame = CameraFrame {
        width: w as u16,
        height: h as u16,
        pixels: vec![0u8; bytes],
    };
    let settings = InferenceConfig {
        confidence_threshold: 0.25,
        ..Default::default()
    };
    let mut out = Vec::with_capacity(64);
    for i in 0..frames {
        input.read_exact(&mut frame.pixels)?;
        let mut t = InferTiming::default();
        if i == 0 {
            for _ in 0..5 {
                model.infer_timed_into(&frame, settings, None, &mut out)?;
            }
        }
        for repeat in 0..2 {
            let start = Instant::now();
            model.infer_timed_into(&frame, settings, Some(&mut t), &mut out)?;
            let elapsed = start.elapsed().as_micros();
            print!(
                "sample,{i},{repeat},{},{},{},{elapsed},{}",
                t.preprocess_us,
                t.forward_us,
                t.postprocess_us,
                out.len()
            );
            for d in &out {
                let b = d.bbox;
                print!(
                    ",{:.6},{:.2},{:.2},{:.2},{:.2}",
                    d.score, b.x, b.y, b.w, b.h
                );
            }
            println!();
        }
    }
    println!("done {frames}");
    Ok(())
}
