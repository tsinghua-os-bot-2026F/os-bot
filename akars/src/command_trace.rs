use crate::frame_feed::Stamp;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::time::Instant;

pub(crate) struct CommandTrace {
    file: File,
    start: Instant,
    frame: Option<Stamp>,
    rows: Vec<(Instant, u8, Option<Stamp>)>,
    lost: usize,
}

impl CommandTrace {
    pub(crate) fn from_env() -> io::Result<Option<Self>> {
        let Some(path) = std::env::var_os("AKARS_COMMAND_TRACE") else {
            return Ok(None);
        };
        Ok(Some(Self {
            file: File::create_new(path)?,
            start: Instant::now(),
            frame: None,
            rows: Vec::with_capacity(8192),
            lost: 0,
        }))
    }

    pub(crate) fn frame(&mut self, stamp: Option<Stamp>) {
        self.frame = stamp;
    }

    pub(crate) fn record(&mut self, command: u8) {
        if self.rows.len() == self.rows.capacity() {
            self.lost += 1;
        } else {
            self.rows.push((Instant::now(), command, self.frame));
        }
    }

    fn export(&self) -> io::Result<()> {
        let mut file = BufWriter::new(&self.file);
        writeln!(file, "write_us,cmd,seq,requested_us,delivered_us")?;
        for (at, cmd, frame) in &self.rows {
            let at = at.duration_since(self.start).as_micros();
            if let Some(stamp) = frame {
                writeln!(file, "{at},{cmd},{},{},{}", stamp.sequence,
                    stamp.requested.duration_since(self.start).as_micros(),
                    stamp.delivered.duration_since(self.start).as_micros())?;
            } else {
                writeln!(file, "{at},{cmd},,,")?;
            }
        }
        file.flush()
    }
}

impl Drop for CommandTrace {
    fn drop(&mut self) {
        if let Err(err) = self.export() {
            eprintln!("[command-trace] export failed: {err}");
        }
        eprintln!("[command-trace] rows={} lost={}", self.rows.len(), self.lost);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn writes_use_the_current_frame_and_keep_untagged_commands() {
        let path = std::env::temp_dir().join(format!("command-trace-{}.csv", std::process::id()));
        let start = Instant::now();
        let mut trace = CommandTrace {
            file: File::create_new(&path).unwrap(),
            start, frame: None, rows: Vec::with_capacity(2), lost: 0,
        };
        trace.frame(Some(Stamp { sequence: 17, requested: start, delivered: start + Duration::ZERO }));
        trace.record(16);
        trace.frame(None);
        trace.record(18);
        trace.record(17);
        assert_eq!(trace.lost, 1);
        drop(trace);
        let data = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        let rows: Vec<_> = data.lines().skip(1).collect();
        assert_eq!(rows.len(), 2);
        assert!(rows[0].ends_with(",16,17,0,0"));
        assert!(rows[1].ends_with(",18,,,"));
    }
}
