use akars::{
    bucket::{BucketVision, FrameView},
    camera::PlanarFormat,
    config,
    detector::Box2d,
    geometry::{Kind, Pose},
};
use std::{env, error::Error, path::Path};

fn byte(value: f32) -> u8 {
    value.round().clamp(0., 255.) as u8
}

fn convert(image: &image::RgbImage) -> Vec<u8> {
    let size = image.len() / 3;
    let mut pixels = vec![0; size * 2];
    for (index, pair) in image.as_raw().as_chunks::<6>().0.iter().enumerate() {
        let mut chroma = [0.; 2];
        for (offset, pixel) in pair.as_chunks::<3>().0.iter().enumerate() {
            let [red, green, blue] = [pixel[0], pixel[1], pixel[2]].map(f32::from);
            pixels[2 * index + offset] = byte(0.299 * red + 0.587 * green + 0.114 * blue);
            chroma[0] += -0.168736 * red - 0.331264 * green + 0.5 * blue;
            chroma[1] += 0.5 * red - 0.418688 * green - 0.081312 * blue;
        }
        pixels[size + index] = byte(128. + chroma[0] * 0.5);
        pixels[size + size / 2 + index] = byte(128. + chroma[1] * 0.5);
    }
    pixels
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = env::args().skip(1);
    let profile = args.next().ok_or("provide profile.toml and images")?;
    let cfg = config::checked(Path::new(&profile))?;
    let mut vision = BucketVision::default();
    let mut buckets = Vec::new();
    let mut count = 0;
    for path in args {
        count += 1;
        let image = image::open(&path)?.into_rgb8();
        let (width, height) = (image.width() as i32, image.height() as i32);
        if width % 2 != 0 || height % 2 != 0 {
            return Err("expected an even image resolution".into());
        }
        let pixels = convert(&image);
        let frame = FrameView {
            pixels: &pixels,
            width,
            height,
            planar: PlanarFormat::I422,
        };
        vision.detect_all(frame, &cfg.bucket, &mut buckets);
        println!("{path} buckets={}", buckets.len());
        for bucket in &buckets {
            let bounds = Box2d {
                x: bucket.cx as f32,
                y: bucket.cy as f32,
                w: bucket.w as f32,
                h: bucket.h as f32,
            };
            let projection = cfg
                .camera
                .map_measurement(Kind::Bucket, bounds, width, height, 0.95);
            let estimate = projection
                .map(|measurement| {
                    let (distance, bearing) = Pose::default().relative(measurement.local);
                    format!(
                        "distance_mm={distance:.1} bearing_deg={:.1}",
                        bearing.to_degrees()
                    )
                })
                .unwrap_or_else(|| "map_rejected".to_string());
            println!(
                "  center=({},{}) size={}x{} area={:.3} {estimate}",
                bucket.cx, bucket.cy, bucket.w, bucket.h, bucket.area_ratio
            );
        }
    }
    if count == 0 {
        return Err("provide at least one image".into());
    }
    Ok(())
}
