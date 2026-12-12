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
#[cfg(test)]
mod tests {
    use super::*;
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
