//! Bounded capture of kernel log records for userspace diagnostics.

use ax_kspin::SpinNoIrq;

/// Maximum bytes retained from the console log.
pub const CAPACITY: usize = 128 * 1024;

struct LogRing<const N: usize> {
    bytes: [u8; N],
    next: usize,
    len: usize,
}

impl<const N: usize> LogRing<N> {
    fn append(&mut self, data: &[u8]) {
        let data = &data[data.len().saturating_sub(N)..];
        let first = data.len().min(N - self.next);
        self.bytes[self.next..self.next + first].copy_from_slice(&data[..first]);
        self.bytes[..data.len() - first].copy_from_slice(&data[first..]);
        self.next = (self.next + data.len()) % N;
        self.len = (self.len + data.len()).min(N);
    }

    fn read(&mut self, out: &mut [u8], consume: bool, clear: bool) -> usize {
        let count = out.len().min(self.len);
        let start = (self.next + N - self.len) % N;
        let first = count.min(N - start);
        out[..first].copy_from_slice(&self.bytes[start..start + first]);
        out[first..count].copy_from_slice(&self.bytes[..count - first]);
        if clear {
            self.len = 0;
        } else if consume {
            self.len -= count;
        }
        count
    }
}

static LOG: SpinNoIrq<LogRing<CAPACITY>> = SpinNoIrq::new(LogRing {
    bytes: [0; CAPACITY],
    next: 0,
    len: 0,
});

pub(super) fn append(data: &[u8]) {
    LOG.lock().append(data);
}

/// Reads the buffered log without holding the lock across a userspace copy.
pub fn read(out: &mut [u8], consume: bool, clear: bool) -> usize {
    LOG.lock().read(out, consume, clear)
}

/// Returns the count of bytes currently buffered.
pub fn len() -> usize {
    LOG.lock().len
}

/// Discards all buffered log bytes.
pub fn clear() {
    LOG.lock().len = 0;
}

#[cfg(test)]
mod tests {
    use super::LogRing;

    #[test]
    fn overwrite_read_and_clear() {
        let mut ring = LogRing {
            bytes: [0; 6],
            next: 0,
            len: 0,
        };
        ring.append(b"first\n");
        ring.append(b"log\n");
        let mut out = [0; 6];
        assert_eq!(ring.read(&mut out, false, false), 6);
        assert_eq!(&out, b"t\nlog\n");
        assert_eq!(ring.read(&mut out[..2], true, false), 2);
        assert_eq!(ring.read(&mut out, false, true), 4);
        assert_eq!(&out[..4], b"log\n");
        assert_eq!(ring.read(&mut out, false, false), 0);
    }
}
