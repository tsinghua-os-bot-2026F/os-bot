use crate::camera::{CameraFrame, UsbCamera};
use std::{
    io,
    sync::{Arc, Condvar, Mutex},
    time::{Duration, Instant},
};

#[derive(Copy, Clone, Debug)]
pub struct Stamp {
    pub sequence: u64,
    pub requested: Instant,
    pub delivered: Instant,
}

// Demand-driven capture preserves the synchronous frame order, but a blocked
// device ioctl never owns the motor thread or a lock needed to brake.
pub(crate) const CONTROL_WAIT: Duration = Duration::from_millis(120);

pub(crate) struct Requested {
    request: std::sync::mpsc::SyncSender<CameraFrame>,
    reply: std::sync::mpsc::Receiver<io::Result<(CameraFrame, Instant)>>,
    failed: bool,
    outstanding: bool,
}

impl Requested {
    pub(crate) fn failed(&self) -> bool {
        self.failed
    }

    pub(crate) fn open(mut camera: UsbCamera) -> io::Result<Self> {
        Self::spawn(move |frame| camera.get_frame_into(frame))
    }

    pub(crate) fn spawn(
        mut read: impl FnMut(&mut CameraFrame) -> io::Result<()> + Send + 'static,
    ) -> io::Result<Self> {
        let (request, requests) = std::sync::mpsc::sync_channel(1);
        let (send, reply) = std::sync::mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("camera-request".into())
            .spawn(move || {
                while let Ok(mut frame) = requests.recv() {
                    let result = read(&mut frame).map(|()| (frame, Instant::now()));
                    if send.send(result).is_err() {
                        break;
                    }
                }
            })?;
        Ok(Self {
            request,
            reply,
            failed: false,
            outstanding: false,
        })
    }

    pub(crate) fn capture(
        &mut self,
        buffer: &mut CameraFrame,
        start: Instant,
    ) -> io::Result<Instant> {
        use std::sync::mpsc::RecvTimeoutError;
        // A missed deadline poisons the stream until an explicit stationary drain.
        if self.failed {
            return Err(io::ErrorKind::TimedOut.into());
        }
        self.failed = true;
        self.request
            .try_send(std::mem::take(buffer))
            .map_err(|_| io::ErrorKind::BrokenPipe)?;
        self.outstanding = true;
        let result = self
            .reply
            .recv_timeout(CONTROL_WAIT.saturating_sub(start.elapsed()));
        self.outstanding = result.is_err();
        // Check elapsed time as well: a delayed scheduler may wake up with an
        // already populated channel even though the deadline has expired.
        if start.elapsed() >= CONTROL_WAIT {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let reply = result.map_err(|error| match error {
            RecvTimeoutError::Timeout => io::ErrorKind::TimedOut,
            RecvTimeoutError::Disconnected => io::ErrorKind::BrokenPipe,
        })?;
        self.failed = false;
        let (frame, delivered) = reply?;
        *buffer = frame;
        Ok(delivered)
    }

    /// Called only after braking. Discard the one outstanding reply, even if it
    /// was a successful frame. Never spawn another reader against a blocked ioctl.
    pub(crate) fn drain_late(&mut self) -> io::Result<()> {
        if self.outstanding {
            match self.reply.recv_timeout(CONTROL_WAIT) {
                Ok(_) => self.outstanding = false,
                Err(std::sync::mpsc::RecvTimeoutError::Timeout) => return Err(io::ErrorKind::TimedOut.into()),
                Err(_) => return Err(io::ErrorKind::BrokenPipe.into()),
            }
        }
        self.failed = false;
        Ok(())
    }
}

struct Slot {
    frame: CameraFrame,
    event: Option<Stamp>,
    failure: Option<(Instant, io::Error)>,
    consecutive_ok: u32,
    closed: bool,
}

type Shared = Arc<(Mutex<Slot>, Condvar)>;

pub struct Latest {
    shared: Shared,
}

impl Latest {
    pub fn open(mut camera: UsbCamera) -> io::Result<Self> {
        if camera.mapped() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "mmap requires synchronous capture",
            ));
        }
        Self::spawn(move |frame| camera.get_frame_into(frame))
    }

    fn spawn(
        mut read: impl FnMut(&mut CameraFrame) -> io::Result<()> + Send + 'static,
    ) -> io::Result<Self> {
        let shared = Arc::new((
            Mutex::new(Slot {
                frame: Default::default(),
                event: None,
                failure: None,
                consecutive_ok: 0,
                closed: false,
            }),
            Condvar::new(),
        ));
        let worker = shared.clone();
        std::thread::Builder::new()
            .name("capture".into())
            .spawn(move || {
                let mut frame = CameraFrame::default();
                let mut sequence = 0u64;
                loop {
                    if worker.0.lock().unwrap().closed {
                        break;
                    }
                    let requested = Instant::now();
                    let result = read(&mut frame);
                    let delivered = Instant::now();
                    sequence = sequence.saturating_add(1);
                    let failed = result.is_err();
                    let mut slot = worker.0.lock().unwrap();
                    if slot.closed {
                        break;
                    }
                    match result {
                        Ok(()) => {
                            std::mem::swap(&mut frame, &mut slot.frame);
                            slot.event = Some(Stamp {
                                sequence,
                                requested,
                                delivered,
                            });
                            slot.consecutive_ok = slot.consecutive_ok.saturating_add(1);
                            // Two consecutive healthy frames supersede any earlier transient
                            // error accumulated while the consumer was busy/blocking.
                            if slot.consecutive_ok >= 2 {
                                slot.failure = None;
                            }
                        }
                        Err(err) => {
                            slot.consecutive_ok = 0;
                            slot.event = None;
                            slot.failure = Some((delivered, err));
                        }
                    }
                    worker.1.notify_one();
                    drop(slot);
                    if failed {
                        std::thread::sleep(Duration::from_millis(15));
                    }
                }
            })?;
        Ok(Self { shared })
    }

    pub fn receive(
        &self,
        out: &mut CameraFrame,
        after: Instant,
        timeout: Duration,
    ) -> io::Result<Stamp> {
        let deadline = Instant::now() + timeout;
        let mut slot = self.shared.0.lock().unwrap();
        loop {
            if let Some((failed_at, err)) = slot.failure.take() {
                if failed_at >= after {
                    return Err(err);
                }
                // Discard stale errors that happened before `after` (e.g. during a blocking turn/backoff).
            }
            if let Some(stamp) = slot.event.take() {
                if stamp.requested >= after && stamp.delivered.elapsed() <= timeout {
                    std::mem::swap(out, &mut slot.frame);
                    return Ok(stamp);
                }
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "camera frame deadline",
                ));
            }
            slot = self.shared.1.wait_timeout(slot, left).unwrap().0;
        }
    }
}

impl Drop for Latest {
    fn drop(&mut self) {
        self.shared.0.lock().unwrap().closed = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unread_failure_survives_a_later_success() {
        let (send, recv) = std::sync::mpsc::channel::<io::Result<()>>();
        let (ready, request) = std::sync::mpsc::channel();
        let start = Instant::now();
        let feed = Latest::spawn(move |_| {
            ready.send(()).ok();
            recv.recv().map_err(|_| io::ErrorKind::BrokenPipe)?
        })
        .unwrap();
        request.recv().unwrap();
        send.send(Err(io::ErrorKind::InvalidData.into())).unwrap();
        request.recv().unwrap();
        send.send(Ok(())).unwrap();
        request.recv().unwrap();
        let mut frame = CameraFrame::default();
        assert_eq!(
            feed.receive(&mut frame, start, Duration::from_secs(1))
                .err()
                .unwrap()
                .kind(),
            io::ErrorKind::InvalidData
        );
        assert_eq!(
            feed.receive(&mut frame, start, Duration::from_secs(1))
                .unwrap()
                .sequence,
            2
        );
    }

    #[test]
    fn stale_failure_before_after_or_superseded_by_two_frames_is_cleared() {
        let (send, recv) = std::sync::mpsc::channel::<io::Result<()>>();
        let (ready, request) = std::sync::mpsc::channel();
        let start = Instant::now();
        let feed = Latest::spawn(move |frame| {
            ready.send(()).ok();
            let res = recv.recv().map_err(|_| io::ErrorKind::BrokenPipe)?;
            if res.is_ok() {
                frame.pixels.resize(1, 7);
            }
            res
        })
        .unwrap();
        request.recv().unwrap();
        send.send(Err(io::ErrorKind::InvalidData.into())).unwrap();
        request.recv().unwrap();
        send.send(Ok(())).unwrap();
        request.recv().unwrap();
        send.send(Ok(())).unwrap();
        request.recv().unwrap();
        // Two healthy frames arrived after the error: stale failure must be cleared.
        let mut frame = CameraFrame::default();
        assert_eq!(
            feed.receive(&mut frame, start, Duration::from_secs(1))
                .unwrap()
                .sequence,
            3
        );

        // Also test a failure recorded strictly before `after` (with only 1 ok frame after,
        // so `consecutive_ok < 2` does not clear it — only `failed_at < after` discards it).
        send.send(Err(io::ErrorKind::InvalidData.into())).unwrap();
        // Worker records `failed_at` immediately, then sleeps 15ms before requesting seq #5.
        std::thread::sleep(Duration::from_millis(5));
        let after = Instant::now();
        request.recv().unwrap();
        send.send(Ok(())).unwrap();
        request.recv().unwrap();
        assert_eq!(
            feed.receive(&mut frame, after, Duration::from_secs(1))
                .unwrap()
                .sequence,
            5
        );
    }

    #[test]
    fn capture_overwrites_old_frames_and_has_a_deadline() {
        let (tx, rx) = std::sync::mpsc::channel();
        let (ack, ready) = std::sync::mpsc::channel();
        let start = Instant::now();
        let source = Latest::spawn(move |frame| {
            ack.send(()).ok();
            let byte = rx.recv().map_err(|_| io::ErrorKind::BrokenPipe)?;
            frame.pixels.resize(1, byte);
            frame.pixels[0] = byte;
            Ok(())
        })
        .unwrap();
        for byte in 1..=3 {
            ready.recv().unwrap();
            tx.send(byte).unwrap();
        }
        ready.recv().unwrap();
        let mut frame = CameraFrame::default();
        assert_eq!(
            source
                .receive(&mut frame, start, Duration::from_secs(1))
                .unwrap()
                .sequence,
            3
        );
        assert_eq!(frame.pixels, [3]);
        assert!(source
            .receive(&mut frame, start, Duration::from_millis(3))
            .is_err());
        drop(source);
        drop(tx);
    }
}
