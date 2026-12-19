//! Finals only. One bounded queue, no filesystem access in motion callbacks.
//! Each CSV line is followed by exactly n bytes of planar I422, if present.
use super::{phase_label, RobotState};
use crate::camera::CameraFrame;
use std::{
    fs::{self, File},
    io::{self, Write},
    path::Path,
    sync::mpsc::{sync_channel, SyncSender},
    thread::JoinHandle,
    time::Instant,
};

type View<'a> = CameraFrame<&'a [u8]>;
struct Event {
    ms: u128,
    seq: u64,
    kind: &'static str,
    phase: &'static str,
    count: u32,
    misses: u32,
    drops: u32,
    lost: u32,
    offset: Option<i32>,
    area: f32,
    pixels: Vec<u8>,
}

fn thumbnail(frame: &View<'_>) -> Vec<u8> {
    let mut out = Vec::new();
    if (frame.width, frame.height) == (640, 360) && frame.pixels.len() >= 640 * 360 * 2 {
        out.reserve_exact(28800);
        for (start, stride) in [(0, 640), (640 * 360, 320), (640 * 540, 320)] {
            for row in frame.pixels[start..start + 360 * stride]
                .chunks_exact(stride)
                .step_by(4)
            {
                out.extend(row.iter().step_by(4));
            }
        }
    }
    out
}

fn writer(
    mut file: File,
    rx: std::sync::mpsc::Receiver<Event>,
    v3: bool,
    v4: bool,
) -> io::Result<()> {
    let mut warned = false;
    let mut pending = Vec::new();
    for e in rx {
        let started = Instant::now();
        let offset = e.offset.map(|n| n.to_string()).unwrap_or_default();
        let line = format!(
            "{},{},{},{},{},{},{},{},{},{:.5},{}\n",
            e.ms,
            e.seq,
            e.kind,
            e.phase,
            e.count,
            e.misses,
            e.drops,
            e.lost,
            offset,
            e.area,
            e.pixels.len()
        );
        // Keep initial stale-frame evidence off the first control frames. A
        // subsequent event, or shutdown, drains the bounded prefix in order.
        if v4
            && (matches!(e.kind, "start" | "first_frame")
                || (e.kind == "stale_frame" && e.seq <= 2 && pending.len() < 1024))
        {
            pending.extend_from_slice(line.as_bytes());
            pending.extend_from_slice(&e.pixels);
            continue;
        }
        // Retain one framed photo in RAM during transport. The next checkpoint
        // (normally stopped at the bucket), any fault, or shutdown drains it in order.
        if !pending.is_empty() {
            file.write_all(&pending)?;
            pending.clear();
        }
        if v3 && e.kind == "after" && e.phase.starts_with("bucket_") {
            pending.extend_from_slice(line.as_bytes());
            pending.extend_from_slice(&e.pixels);
            continue;
        }
        file.write_all(line.as_bytes())?;
        file.write_all(&e.pixels)?;
        // Emit the compact held record immediately but do not force a filesystem
        // barrier in the first moving encoder cycle. Final sync covers deposit_limit.
        if v3 && matches!(e.kind, "held" | "deposit_limit" | "deposit") {
            continue;
        }
        // start and the verified outcome already have durable checkpoints.
        // Avoid a second consecutive flush on first capture / transport onset.
        if !matches!(
            e.kind,
            "stage"
                | "cancel"
                | "reacquire"
                | "align"
                | "arc"
                | "creep"
                | "retreat"
                | "first_frame"
                | "after"
        ) {
            if let Err(err) = file.sync_data() {
                if !warned {
                    eprintln!("[journal] sync {err}");
                    warned = true;
                }
            }
        }
        let elapsed = started.elapsed().as_millis();
        if elapsed >= 25 {
            eprintln!(
                "[journal] slow event={} seq={} write_ms={elapsed}",
                e.kind, e.seq
            );
        }
    }
    file.write_all(&pending)?;
    file.sync_data()
}

#[derive(Default)]
pub(super) struct Journal {
    tx: Option<SyncSender<Event>>,
    worker: Option<JoinHandle<()>>,
    start: Option<Instant>,
    last_error: Option<Instant>,
    lost: u32,
    photos: u32,
    faults: u32,
    misses: u32,
    drops: u32,
    waiting: bool,
    next: Option<&'static str>,
    events: u32,
}
impl Journal {
    pub fn finals(start: Instant, v3: bool, v4: bool) -> Self {
        if !Path::new("/root/aka00-race-10").is_file() || std::env::var_os("AKARS_TRACE").is_none()
        {
            return Self::default();
        }
        Self::open(Path::new("/root"), start, v3, v4).unwrap_or_else(|err| {
            eprintln!("[journal] disabled {err}");
            Self::default()
        })
    }
    fn open(dir: &Path, start: Instant, v3: bool, v4: bool) -> io::Result<Self> {
        let path = dir.join("round.bin");
        let tmp = dir.join("round.new");
        let mut f = File::create(&tmp)?;
        let id = start.elapsed().as_nanos();
        writeln!(f, "AKA10v1,{id}")?;
        if path.exists() {
            fs::rename(&path, dir.join("round.prev.bin"))?;
        }
        fs::rename(tmp, path)?;
        eprintln!("[journal] id={id}");
        let (tx, rx) = sync_channel(16);
        let worker = std::thread::Builder::new()
            .name("journal".into())
            .spawn(move || {
                if let Err(err) = writer(f, rx, v3, v4) {
                    eprintln!("[journal] write {err}");
                }
            })?;
        Ok(Self {
            tx: Some(tx),
            worker: Some(worker),
            start: Some(start),
            ..Default::default()
        })
    }
    pub fn event(
        &mut self,
        kind: &'static str,
        seq: u64,
        r: &RobotState,
        count: u32,
        offset: Option<i32>,
        frame: Option<&View<'_>>,
    ) {
        let Some(tx) = &self.tx else { return };
        if self.events >= 2048
            && matches!(
                kind,
                "stage" | "cancel" | "reacquire" | "align" | "arc" | "creep" | "retreat"
            )
        {
            self.lost += 1;
            return;
        }
        let pixels = frame
            .filter(|_| self.photos < 42)
            .map(thumbnail)
            .unwrap_or_default();
        let photo = !pixels.is_empty();
        let e = Event {
            ms: self.start.unwrap().elapsed().as_millis(),
            seq,
            kind,
            phase: phase_label(r),
            count,
            misses: r.spatial.misses,
            drops: r.spatial.drops,
            lost: self.lost,
            offset,
            area: r.last_ball_area,
            pixels,
        };
        if tx.try_send(e).is_err() {
            self.lost += 1;
        } else {
            self.photos += photo as u32;
            self.events += 1;
        }
    }
    pub fn fault(
        &mut self,
        kind: &'static str,
        seq: u64,
        r: &RobotState,
        count: u32,
        frame: Option<&View<'_>>,
    ) {
        if self.tx.is_none() || self.last_error.is_some_and(|t| t.elapsed().as_secs() < 3) {
            return;
        }
        self.last_error = Some(Instant::now());
        let shot = frame.filter(|_| self.faults < 2);
        self.faults += shot.is_some() as u32;
        self.event(kind, seq, r, count, None, shot);
    }
    pub fn observe(&mut self, seq: u64, r: &RobotState, count: u32) {
        if self.tx.is_none() {
            return;
        }
        let result = if r.spatial.misses != self.misses {
            "miss"
        } else if r.spatial.drops != self.drops {
            "drop"
        } else if self.waiting && r.bucket.is_active() && r.pending_lift_verify.is_none() {
            "held"
        } else {
            return;
        };
        self.misses = r.spatial.misses;
        self.drops = r.spatial.drops;
        self.waiting = false;
        self.next = Some("after");
        self.event(result, seq, r, count, None, None);
    }
    pub fn fresh(&mut self, seq: u64, r: &RobotState, count: u32, frame: &View<'_>) {
        if let Some(kind) = self.next.take() {
            self.event(kind, seq, r, count, None, Some(frame));
        }
    }
    pub fn pickup(
        &mut self,
        seq: u64,
        r: &RobotState,
        count: u32,
        offset: Option<i32>,
        frame: &View<'_>,
    ) {
        if self.tx.is_none() {
            return;
        }
        match r.action {
            "confirm" => {
                self.waiting = true;
                self.event("confirm", seq, r, count, offset, Some(frame));
            }
            "stage" | "cancel" | "reacquire" | "abort" | "align" | "arc" | "creep" | "retreat" => {
                self.event(r.action, seq, r, count, offset, None)
            }
            _ => {}
        }
    }
}
impl Drop for Journal {
    fn drop(&mut self) {
        self.tx.take();
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rotate_and_drain() {
        let dir = std::env::temp_dir().join(format!("aka10-test-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let mut r = RobotState::default();
        let p = vec![37; 640 * 360 * 2];
        let frame = CameraFrame {
            pixels: p.as_slice(),
            width: 640,
            height: 360,
        };
        for _ in 0..3 {
            let mut j = Journal::open(&dir, Instant::now(), true, true).unwrap();
            j.event("start", 0, &r, 0, None, None);
            j.fault("stale_frame", 1, &r, 0, Some(&frame));
            r.action = "confirm";
            j.pickup(1, &r, 0, Some(-3), &frame);
            r.spatial.misses = 1;
            j.observe(1, &r, 0);
            j.fresh(2, &r, 0, &frame);
            r.spatial.misses = 0;
        }
        for name in ["round.bin", "round.prev.bin"] {
            let data = fs::read(dir.join(name)).unwrap();
            assert_eq!(data.iter().filter(|&&v| v == 37).count(), 86400);
            assert!(data.windows(13).any(|s| s == b",stale_frame,"));
            assert!(data.windows(6).any(|s| s == b",miss,"));
            fs::remove_file(dir.join(name)).unwrap();
        }
        fs::remove_dir(dir).unwrap();
    }
}
