use akars::{
    bucket::BucketVision,
    camera::PlanarFormat,
    config::{self, BucketColor, Config},
};
#[test]
fn red_buckets_keep_identity_when_a_larger_red_distractor_arrives() {
    let mut cfg = Config::default();
    cfg.bucket.bucket_color = BucketColor::Red;
    config::init(cfg);
    let mut frame = vec![128; 640 * 360 * 2];
    let paint = |frame: &mut [u8], start: usize, width: usize| {
        for row in 60..260 {
            for column in start..start + width {
                frame[row * 640 + column] = 76;
                let pos = row * 320 + column / 2;
                frame[640 * 360 + pos] = 85;
                frame[640 * 360 * 3 / 2 + pos] = 255;
            }
        }
    };
    paint(&mut frame, 10, 64);
    let mut vision = BucketVision::default();
    let mut detect = |frame: &[u8], previous| {
        vision
            .detect(frame, 640, 360, PlanarFormat::I422, 1000, previous)
            .unwrap()
    };
    let original = detect(&frame, None);
    assert_eq!(original.cx, 42);
    paint(&mut frame, 360, 250);
    assert_eq!(detect(&frame, None).cx, 485);
    assert_eq!(detect(&frame, Some(original)).cx, 42);
}
