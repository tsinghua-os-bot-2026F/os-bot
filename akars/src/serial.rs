use crate::linux;
use std::fs::File;
use std::io::{self, Read, Write};
use std::mem::MaybeUninit;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;
use std::time::{Duration, Instant};

pub struct SerialPort {
    file: File,
    rx_buf: [u8; 64],
    rx_pos: usize,
    rx_len: usize,
}

impl SerialPort {
    pub fn open<P: AsRef<Path>>(path: P, baudrate: i32, nonblocking: bool) -> io::Result<Self> {
        let mut flags = linux::O_NOCTTY;
        if nonblocking {
            flags |= linux::O_NONBLOCK;
        }
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(flags)
            .open(path)?;
        configure(file.as_raw_fd(), baudrate)?;
        Ok(Self::from_file(file))
    }

    pub(crate) fn from_file(file: File) -> Self {
        Self {
            file,
            rx_buf: [0u8; 64],
            rx_pos: 0,
            rx_len: 0,
        }
    }

    /// Write bytes directly to the UART TX FIFO without waiting for physical wire drain.
    pub fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        self.file.write_all(data)
    }

    pub fn write_all_drain(&mut self, data: &[u8]) -> io::Result<()> {
        self.file.write_all(data)?;
        let ret = unsafe { linux::tcdrain(self.file.as_raw_fd()) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    pub fn read_byte(&mut self, timeout: Duration) -> io::Result<Option<u8>> {
        self.read_byte_until(Instant::now() + timeout)
    }

    pub(crate) fn read_byte_until(&mut self, deadline: Instant) -> io::Result<Option<u8>> {
        if self.rx_pos < self.rx_len {
            let b = self.rx_buf[self.rx_pos];
            self.rx_pos += 1;
            return Ok(Some(b));
        }

        loop {
            match self.file.read(&mut self.rx_buf) {
                Ok(n) if n > 0 => {
                    self.rx_pos = 1;
                    self.rx_len = n;
                    return Ok(Some(self.rx_buf[0]));
                }
                Ok(_) => {}
                Err(err) if err.kind() == io::ErrorKind::Interrupted => {}
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => {}
                Err(err) => return Err(err),
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Ok(None);
            }
            let wait_ms = remaining.as_millis().clamp(1, 50) as std::os::raw::c_int;
            let mut pfd = linux::PollFd {
                fd: self.file.as_raw_fd(),
                events: linux::POLLIN,
                revents: 0,
            };
            let rc = unsafe { linux::poll(&mut pfd, 1, wait_ms) };
            if rc < 0 {
                let err = io::Error::last_os_error();
                if err.kind() != io::ErrorKind::Interrupted {
                    return Err(err);
                }
            } else if rc > 0 && pfd.revents & linux::POLLIN == 0 {
                return Err(io::Error::other(format!(
                    "serial poll revents={:#x}",
                    pfd.revents
                )));
            }
        }
    }

    /// Discard only unread RX bytes (kernel RX FIFO + local buffer) without touching TX FIFO.
    pub fn flush_rx(&mut self) {
        self.rx_pos = 0;
        self.rx_len = 0;
        unsafe {
            linux::tcflush(self.file.as_raw_fd(), linux::TCIFLUSH);
        }
    }

    /// Non-blockingly discard stale RX bytes up to `max_bytes`.
    /// Required on StarryOS where `tcflush(TCIFLUSH)` returns `ENOTTY` (no-op).
    pub fn drain_rx(&mut self, max_bytes: usize) -> io::Result<usize> {
        self.flush_rx();
        let mut discarded = 0usize;
        while discarded < max_bytes {
            let chunk = (max_bytes - discarded).min(self.rx_buf.len());
            match self.file.read(&mut self.rx_buf[..chunk]) {
                Ok(0) => break,
                Ok(n) => discarded += n,
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => break,
                Err(err) if err.kind() == io::ErrorKind::Interrupted => continue,
                Err(err) => return Err(err),
            }
        }
        self.rx_pos = 0;
        self.rx_len = 0;
        Ok(discarded)
    }

    /// Discard both RX and TX FIFOs. Use ONLY during initial port open/reset, never after async TX writes.
    pub fn flush_io(&mut self) {
        self.rx_pos = 0;
        self.rx_len = 0;
        unsafe {
            linux::tcflush(self.file.as_raw_fd(), linux::TCIOFLUSH);
        }
    }
}

fn configure(fd: i32, baudrate: i32) -> io::Result<()> {
    let mut termios = MaybeUninit::<linux::Termios>::uninit();
    let ret = unsafe { linux::tcgetattr(fd, termios.as_mut_ptr()) };
    if ret < 0 {
        return Err(io::Error::last_os_error());
    }
    let mut tty = unsafe { termios.assume_init() };

    let speed = baud_to_speed(baudrate);
    if unsafe { linux::cfsetispeed(&mut tty, speed) } < 0 {
        return Err(io::Error::last_os_error());
    }
    if unsafe { linux::cfsetospeed(&mut tty, speed) } < 0 {
        return Err(io::Error::last_os_error());
    }

    tty.c_cflag &= !linux::PARENB;
    tty.c_cflag &= !linux::PARODD;
    tty.c_cflag &= !linux::CSTOPB;
    tty.c_cflag &= !linux::CSIZE;
    tty.c_cflag |= linux::CS8;
    tty.c_cflag &= !linux::CRTSCTS;
    tty.c_cflag |= linux::CLOCAL | linux::CREAD;

    tty.c_iflag &= !(linux::IXON
        | linux::IXOFF
        | linux::IXANY
        | linux::IGNBRK
        | linux::BRKINT
        | linux::PARMRK
        | linux::ISTRIP
        | linux::INLCR
        | linux::IGNCR
        | linux::ICRNL);
    tty.c_oflag &= !linux::OPOST;
    tty.c_lflag = 0;
    tty.c_cc[6] = 0;
    tty.c_cc[5] = 0;

    unsafe {
        linux::tcflush(fd, linux::TCIOFLUSH);
    }
    if unsafe { linux::tcsetattr(fd, linux::TCSANOW, &tty) } < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

fn baud_to_speed(baudrate: i32) -> linux::speed_t {
    match baudrate {
        9600 => linux::B9600,
        57600 => linux::B57600,
        230400 => linux::B230400,
        _ => linux::B115200,
    }
}
