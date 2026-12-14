use std::{
    fs::OpenOptions,
    io::{self, BufWriter, Write},
    path::Path,
    sync::mpsc::{sync_channel, SyncSender},
    thread::JoinHandle,
    time::Instant,
};

struct Sample {
    elapsed_us: u128,
    sequence: u64,
    state: &'static str,
    capture_us: i64,
    forward_us: i64,
    age_us: u128,
    area: f32,
    lost: u64,
}
pub(crate) struct Trace {
    start: Instant,
    sender: Option<SyncSender<Sample>>,
    writer: Option<JoinHandle<io::Result<()>>>,
    lost: u64,
}
impl Trace {
    pub(crate) fn from_env() -> Option<Self> {
        let path = std::env::var_os("AKARS_TRACE")?;
        match Self::open(Path::new(&path)) {
            Ok(trace) => Some(trace),
            Err(err) => {
                eprintln!("[trace] {err}");
                None
            }
        }
    }
    fn open(path: &Path) -> io::Result<Self> {
        let mut file = BufWriter::new(OpenOptions::new().write(true).create_new(true).open(path)?);
        writeln!(
            file,
            "elapsed_us,sequence,state,capture_us,forward_us,age_us,area,dropped_rows"
        )?;
        let (sender, receiver) = sync_channel::<Sample>(128);
        let writer = std::thread::Builder::new()
            .name("trace".into())
            .spawn(move || {
                let mut previous = "";
                for row in receiver {
                    writeln!(
                        file,
                        "{},{},{},{},{},{},{:.5},{}",
                        row.elapsed_us,
                        row.sequence,
                        row.state,
                        row.capture_us,
                        row.forward_us,
                        row.age_us,
                        row.area,
                        row.lost
                    )?;
                    if row.state != previous {
                        file.flush()?;
                        previous = row.state;
                    }
                }
                file.flush()
            })?;
        Ok(Self {
            start: Instant::now(),
            sender: Some(sender),
            writer: Some(writer),
            lost: 0,
        })
    }
    pub(crate) fn sample(
        &mut self,
        sequence: u64,
        state: &'static str,
        capture_us: i64,
        forward_us: i64,
        age_us: u128,
        area: f32,
    ) {
        let sample = Sample {
            elapsed_us: self.start.elapsed().as_micros(),
            sequence,
            state,
            capture_us,
            forward_us,
            age_us,
            area,
            lost: self.lost,
        };
        if self.sender.as_ref().unwrap().try_send(sample).is_err() {
            self.lost = self.lost.saturating_add(1);
        }
    }
}
impl Drop for Trace {
    fn drop(&mut self) {
        self.sender.take();
        if let Some(writer) = self.writer.take() {
            if !matches!(writer.join(), Ok(Ok(()))) {
                eprintln!("[trace] writer failed");
            }
        }
        if self.lost > 0 {
            eprintln!("[trace] dropped rows {}", self.lost);
        }
    }
}
use crate::{
    config::Config, geometry::Pose, navigation::Spatial, odometry::Alignment, world_map::WorldMap,
};

#[derive(Clone, Copy, Default)]
pub(crate) struct FrameTiming {
    pub capture_us: u128,
    pub encoder_us: u128,
    pub encoder_gap_us: u128,
    pub inference: crate::tpu::InferTiming,
    pub bucket_us: u128,
    pub age_us: u128,
}

impl FrameTiming {
    fn append(&self, writer: &mut impl Write, alignment: Alignment) -> io::Result<()> {
        writeln!(
            writer,
            ",{alignment:?},{},{},{},{},{},{},{},{}",
            self.capture_us,
            self.encoder_us,
            self.encoder_gap_us,
            self.inference.preprocess_us,
            self.inference.forward_us,
            self.inference.postprocess_us,
            self.bucket_us,
            self.age_us
        )
    }
}

pub(crate) struct FieldSamples {
    writer: BufWriter<std::fs::File>,
    pending_frames: u8,
}

impl FieldSamples {
    pub(crate) fn from_env() -> io::Result<Option<Self>> {
        let Some(path) = std::env::var_os("AKARS_MAP_SAMPLES") else {
            return Ok(None);
        };
        let mut file = BufWriter::new(OpenOptions::new().create_new(true).write(true).open(path)?);
        writeln!(file,"sequence,left_ticks,right_ticks,image_width,image_height,kind,source,cx,cy,width,height,score,id,range_mm,bearing_deg,forward_mm,left_mm,alignment,capture_us,encoder_us,encoder_gap_us,preprocess_us,forward_us,postprocess_us,bucket_us,age_us")?;
        Ok(Some(Self {
            writer: file,
            pending_frames: 0,
        }))
    }

    pub(crate) fn encoder_error(
        &mut self,
        sequence: u64,
        width: i32,
        height: i32,
        timing: FrameTiming,
    ) -> io::Result<()> {
        write!(
            self.writer,
            "{sequence},,,{width},{height},EncoderError,,,,,,,,,,,"
        )?;
        timing.append(&mut self.writer, Alignment::EncoderError)?;
        self.pending_frames = 0;
        self.writer.flush()
    }

    pub(crate) fn record(
        &mut self,
        input: &crate::navigation::Sightings<'_>,
        ticks: (i32, i32),
        spatial: &Spatial,
        cfg: &Config,
        timing: FrameTiming,
    ) -> io::Result<()> {
        use crate::{detector::Box2d, geometry::Kind};
        let (width, height) = (input.frame.width, input.frame.height);
        let sequence = input.stamp.sequence;
        let mut count = 0;
        let mut sample = |kind: Kind, source: usize, bounds: Box2d, score: f32| -> io::Result<()> {
            count += 1;
            let id = spatial
                .world
                .objects()
                .find(|item| item.kind == kind && item.source == Some(source))
                .map_or(0, |item| item.id);
            write!(self.writer,"{sequence},{},{},{width},{height},{kind:?},{source},{:.2},{:.2},{:.2},{:.2},{score:.3},{id},",ticks.0,ticks.1,bounds.x,bounds.y,bounds.w,bounds.h)?;
            if let Some(measurement) = cfg
                .camera
                .map_measurement(kind, bounds, width, height, score)
            {
                let (range, bearing) = Pose::default().relative(measurement.local);
                write!(
                    self.writer,
                    "{range:.2},{:.2},{:.2},{:.2}",
                    bearing.to_degrees(),
                    measurement.local.forward,
                    measurement.local.left
                )
            } else {
                write!(self.writer, ",,,")
            }?;
            timing.append(&mut self.writer, spatial.alignment)
        };
        for (index, item) in input.balls.unwrap_or_default().iter().enumerate() {
            if item.cls == 0 && item.score >= input.ball_conf {
                sample(Kind::Ball, index, item.bbox, item.score)?;
            }
        }
        for (index, item) in input.buckets.unwrap_or_default().iter().enumerate() {
            sample(Kind::Bucket, index, item.bounds(), 0.95)?;
        }
        if count == 0 {
            write!(
                self.writer,
                "{sequence},{},{},{width},{height},None,,,,,,,,,,,",
                ticks.0, ticks.1
            )?;
            timing.append(&mut self.writer, spatial.alignment)?;
        }
        self.pending_frames = self.pending_frames.saturating_add(1);
        if self.pending_frames >= 16 {
            self.pending_frames = 0;
            self.writer.flush()?;
        }
        Ok(())
    }
}

impl Drop for FieldSamples {
    fn drop(&mut self) {
        let _ = self.writer.flush();
    }
}

#[derive(Clone, Copy)]
struct Snapshot {
    elapsed: u128,
    phase: &'static str,
    pose: Pose,
    quality: crate::odometry::Quality,
    alignment: Alignment,
    path: f32,
    reset: u32,
    world: WorldMap,
    target: u32,
    reason: &'static str,
    direction: f32,
    fov: f32,
    camera_yaw: f32,
    error: f32,
    switches: u32,
    misses: u32,
    drops: u32,
    covered: u32,
    guidance: crate::navigation::Guidance,
    lost: u64,
    frames: u64,
    corrections: u32,
    pending: u32,
    carried: u32,
}

pub(crate) struct MapTrace {
    start: Instant,
    last: Option<(
        Instant,
        &'static str,
        u32,
        crate::odometry::Quality,
        Alignment,
    )>,
    sender: Option<SyncSender<Snapshot>>,
    worker: Option<JoinHandle<io::Result<()>>>,
    lost: u64,
}

impl MapTrace {
    pub(crate) fn from_env() -> Option<Self> {
        let path = std::env::var_os("AKARS_MAP_TRACE")?;
        Self::open(Path::new(&path))
            .map_err(|error| eprintln!("[map] trace unavailable {error}"))
            .ok()
    }

    fn open(path: &Path) -> io::Result<Self> {
        let mut file = BufWriter::new(OpenOptions::new().create_new(true).write(true).open(path)?);
        writeln!(file,"ms,phase,x,y,heading,quality,path_mm,epoch,target,reason,bearing,fov,yaw,error_mm,switches,misses,drops,releases,sectors,guidance,lost,frames,corrections,pending,carried,alignment,objects")?;
        let (sender, receiver) = sync_channel::<Snapshot>(12);
        let worker=std::thread::Builder::new().name("world-log".into()).spawn(move||{
            let mut buffered = 0u8;
            let mut last_flush = Instant::now();
            for row in receiver {
                write!(file,"{},{},{:.1},{:.1},{:.2},{:?},{:.1},{},{},{},{:.2},{:.2},{:.2},{:.1},{},{},{},{},{},{},{},",
                    row.elapsed,row.phase,row.pose.position.forward,row.pose.position.left,row.pose.heading.to_degrees(),row.quality,
                    row.path,row.reset,row.target,row.reason,row.direction,row.fov,row.camera_yaw,row.error,row.switches,row.misses,row.drops,
                    row.world.releases,row.covered,row.guidance,row.lost)?;
                write!(file,"{},{},{},{},{:?},",row.frames,row.corrections,row.pending,row.carried,row.alignment)?;
                for object in row.world.objects(){
                    let (range,angle)=row.pose.relative(object.position);
                    write!(file,"{}:{:?}:{:.1}:{:.1}:{:.2}:{:?}:{:.1}:{:.1}:{}:{:.1}|",object.id,object.kind,object.position.forward,
                        object.position.left,object.confidence,object.state,range,angle.to_degrees(),u8::from(object.visible()),object.error_mm)?;
                }
                writeln!(file)?;
                buffered = buffered.saturating_add(1);
                if buffered >= 10
                    || last_flush.elapsed() >= std::time::Duration::from_millis(800)
                {
                    file.flush()?;
                    buffered = 0;
                    last_flush = Instant::now();
                }
            }
            file.flush()?;
            Ok(())
        })?;
        Ok(Self {
            start: Instant::now(),
            last: None,
            sender: Some(sender),
            worker: Some(worker),
            lost: 0,
        })
    }

    pub(crate) fn record(&mut self, phase: &'static str, spatial: &Spatial, cfg: &Config) {
        let now = Instant::now();
        let target = spatial.target.map_or(0, |target| target.id);
        if self
            .last
            .is_some_and(|(time, old, id, quality, alignment)| {
                old == phase
                    && id == target
                    && quality == spatial.quality
                    && alignment == spatial.alignment
                    && now.duration_since(time).as_millis() < 90
            })
        {
            return;
        }
        self.last = Some((now, phase, target, spatial.quality, spatial.alignment));
        let row = self.snapshot(phase, spatial, cfg);
        if self.sender.as_ref().unwrap().try_send(row).is_err() {
            self.lost += 1;
        }
    }

    fn snapshot(&self, phase: &'static str, spatial: &Spatial, cfg: &Config) -> Snapshot {
        let camera = cfg.camera;
        let pose = spatial.local.odom.pose();
        Snapshot {
            elapsed: self.start.elapsed().as_millis(),
            phase,
            pose,
            quality: spatial.quality,
            alignment: spatial.alignment,
            path: spatial.local.path_mm,
            reset: spatial.local.resets,
            world: spatial.world,
            target: spatial.target.map_or(0, |target| target.id),
            reason: spatial.reason,
            direction: spatial
                .target
                .map_or(0., |target| pose.relative(target.position).1.to_degrees()),
            fov: 2. * (camera.image_width * 0.5 / camera.fx).atan().to_degrees(),
            frames: spatial.frames,
            corrections: spatial.corrections,
            pending: spatial.pending.unwrap_or(0),
            carried: spatial.world.carried.unwrap_or(0),
            camera_yaw: camera.yaw_deg,
            error: spatial.local.error_mm,
            switches: spatial.plan.switches,
            misses: spatial.misses,
            drops: spatial.drops,
            covered: spatial.nav.covered,
            guidance: spatial.guidance,
            lost: self.lost,
        }
    }

    pub(crate) fn finish(
        &mut self,
        phase: &'static str,
        spatial: &Spatial,
        cfg: &Config,
    ) -> io::Result<()> {
        if let Some(sender) = self.sender.take() {
            sender
                .send(self.snapshot(phase, spatial, cfg))
                .map_err(|_| io::Error::other("trace worker disconnected"))?;
        }
        if let Some(worker) = self.worker.take() {
            worker
                .join()
                .map_err(|_| io::Error::other("trace worker stopped"))??;
        }
        if self.lost > 0 {
            eprintln!("[map] trace dropped {} samples", self.lost);
        }
        Ok(())
    }
}

impl Drop for MapTrace {
    fn drop(&mut self) {
        self.sender.take();
        if let Some(worker) = self.worker.take() {
            if !matches!(worker.join(), Ok(Ok(()))) {
                eprintln!("[map] trace write failed");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn empty_scene_keeps_encoder_readings_and_sample_columns() {
        use crate::{
            bucket::FrameView,
            camera::PlanarFormat,
            detector::{Box2d, Detection},
            frame_feed::Stamp,
            navigation::Sightings,
        };
        let path = std::env::temp_dir().join(format!("akars-field-{}.csv", std::process::id()));
        let file = OpenOptions::new()
            .create_new(true)
            .write(true)
            .open(&path)
            .unwrap();
        let mut samples = FieldSamples {
            writer: BufWriter::new(file),
            pending_frames: 0,
        };
        let now = Instant::now();
        let frame = FrameView {
            pixels: &[],
            width: 640,
            height: 360,
            planar: PlanarFormat::I422,
        };
        let items = [Detection {
            bbox: Box2d {
                x: 320.,
                y: 160.,
                w: 33.,
                h: 33.,
            },
            score: 0.95,
            ..Default::default()
        }];
        for balls in [None, Some(items.as_slice())] {
            let input = Sightings {
                stamp: Stamp {
                    requested: now,
                    delivered: now,
                    sequence: 11,
                },
                frame,
                balls,
                buckets: None,
                ball_conf: 0.5,
                carrying: false,
            };
            samples
                .record(
                    &input,
                    (-740, 2),
                    &Spatial::default(),
                    &Config::default(),
                    FrameTiming::default(),
                )
                .unwrap();
        }
        samples
            .encoder_error(
                12,
                640,
                360,
                FrameTiming {
                    encoder_us: 15021,
                    ..Default::default()
                },
            )
            .unwrap();
        drop(samples);
        let text = std::fs::read_to_string(&path).unwrap();
        assert_eq!(text.lines().count(), 3);
        assert!(text.lines().all(|line| line.split(',').count() == 26));
        assert!(text
            .lines()
            .take(2)
            .all(|line| line.starts_with("11,-740,2,640,360,")));
        assert_eq!(
            text.lines().last().unwrap(),
            "12,,,640,360,EncoderError,,,,,,,,,,,,EncoderError,0,15021,0,0,0,0,0,0"
        );
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn map_writer_keeps_distinct_ids_and_flushes_on_exit() {
        use crate::{
            geometry::{Kind, Measurement, Point},
            world_map::Observation,
        };
        let path = std::env::temp_dir().join(format!("akars-map-{}.csv", std::process::id()));
        let cfg = Config::default();
        let mut spatial = Spatial::default();
        let mut trace = MapTrace::open(&path).unwrap();
        let now = Instant::now();
        for kind in [Kind::Ball, Kind::Bucket] {
            spatial.world.observe(
                kind,
                &[Observation {
                    measurement: Measurement {
                        local: Point::polar(750., 0.2),
                        confidence: 0.96,
                        error_mm: 18.,
                    },
                    width: 55.,
                    source: 0,
                }],
                Pose::default(),
                now,
                &cfg,
            );
        }
        trace.record("chase", &spatial, &cfg);
        spatial.reject_frame(crate::odometry::Alignment::StaleImage, now, &cfg);
        trace.record("chase", &spatial, &cfg);
        trace.lost = 2;
        trace.finish("stopped", &spatial, &cfg).unwrap();
        let data = std::fs::read_to_string(&path).unwrap();
        let mut lines = data.lines();
        let columns = lines.next().unwrap().split(',').count();
        let sample = lines.next().unwrap();
        assert_eq!(sample.split(',').count(), columns);
        assert!(sample.contains("1:Ball:") && sample.contains("2:Bucket:"));
        assert!(lines.next().unwrap().contains(",StaleImage,"));
        let end = lines.next().unwrap();
        assert!(end.contains(",stopped,"));
        assert_eq!(end.split(',').nth(20), Some("2"));
        assert!(MapTrace::open(&path).is_err());
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn trace_flushes_and_preserves_previous_run() {
        let path =
            std::env::temp_dir().join(format!("akars-trace-test-{}.csv", std::process::id()));
        let mut trace = Trace::open(&path).unwrap();
        trace.sample(17, "brake", 12, 19, 40, 0.5);
        drop(trace);
        assert!(std::fs::read_to_string(&path)
            .unwrap()
            .contains(",17,brake,12,19,40,0.50000,0"));
        assert!(Trace::open(&path).is_err());
        std::fs::remove_file(path).unwrap();
    }
}
