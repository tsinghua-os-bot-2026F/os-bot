use alloc::vec::Vec;

#[derive(Default)]
pub(super) struct Records<const SIZE: usize> {
    bytes: Vec<u8>,
    start: usize,
}

impl<const SIZE: usize> Records<SIZE> {
    pub(super) fn get<Error>(
        &mut self,
        offset: usize,
        end: usize,
        read: impl FnOnce(&mut [u8], u64) -> Result<usize, Error>,
        invalid: Error,
    ) -> Result<&[u8], Error> {
        let remaining = end.saturating_sub(offset);
        if remaining < SIZE {
            return Err(invalid);
        }
        if offset < self.start || self.bytes.len().saturating_sub(offset - self.start) < SIZE {
            let count = remaining.min(128 * SIZE);
            self.bytes.resize(count, 0);
            match read(&mut self.bytes, offset as u64) {
                Ok(length) if length == count => self.start = offset,
                result => {
                    self.bytes.clear();
                    return Err(result.err().unwrap_or(invalid));
                }
            }
        }
        let index = offset - self.start;
        Ok(&self.bytes[index..index + SIZE])
    }
}

pub(super) fn table_end(offset: usize, size: usize, stride: usize, limit: usize) -> Option<usize> {
    if stride == 0 || !size.is_multiple_of(stride) {
        return None;
    }
    offset.checked_add(size).filter(|end| *end <= limit)
}
