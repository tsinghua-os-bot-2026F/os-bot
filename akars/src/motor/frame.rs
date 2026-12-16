use super::{checksum, SerialPort, CMD_GET_ENCODER, FRAME_SOF0, FRAME_SOF1, RSP_ACK, RSP_NACK};
use std::{io, time::Instant};

type Frame = (u8, [u8; 64], usize);

// Only ESP32 replies are valid on RX. Keep the longest possible reply on the stack.
#[derive(Default)]
struct Decoder {
    bytes: [u8; 13],
    used: usize,
}

impl Decoder {
    fn push(&mut self, byte: u8) -> Option<Frame> {
        self.bytes[self.used] = byte;
        self.used += 1;
        while self.used != 0 {
            let [first, second, code, length, ..] = self.bytes;
            let n = usize::from(length);
            let valid = first == FRAME_SOF0
                && (self.used < 2 || second == FRAME_SOF1)
                && (self.used < 4
                    || matches!((code, n), (CMD_GET_ENCODER | RSP_ACK | RSP_NACK, 0..=8)));
            if valid {
                if self.used < 4 || self.used < 5 + n {
                    return None;
                }
                let data = &self.bytes[4..4 + n];
                if checksum(code, length, data) == self.bytes[4 + n] {
                    let mut payload = [0; 64];
                    payload[..n].copy_from_slice(data);
                    self.used = 0;
                    return Some((code, payload, n));
                }
            }
            // AA AA 55 and a truncated frame followed by a valid one both need overlap.
            self.bytes.copy_within(1..self.used, 0);
            self.used -= 1;
        }
        None
    }
}

pub(super) fn read_until(port: &mut SerialPort, deadline: Instant) -> io::Result<Option<Frame>> {
    let mut decoder = Decoder::default();
    while Instant::now() < deadline {
        let Some(byte) = port.read_byte_until(deadline)? else {
            break;
        };
        if let Some(frame) = decoder.push(byte) {
            return Ok((Instant::now() < deadline).then_some(frame));
        }
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encode(code: u8, data: &[u8]) -> Vec<u8> {
        let n = data.len() as u8;
        let mut bytes = vec![FRAME_SOF0, FRAME_SOF1, code, n];
        bytes.extend_from_slice(data);
        bytes.push(checksum(code, n, data));
        bytes
    }

    #[test]
    fn every_split_inside_a_reply_preserves_counts_and_embedded_sync() {
        let data = [0x80, 0, 0xaa, 0x55, 0x22, 8, 0xff, 1];
        let msg = encode(CMD_GET_ENCODER, &data);
        for split in 0..msg.len() {
            let mut rx = Decoder::default();
            assert!(msg[..split].iter().all(|&b| rx.push(b).is_none()));
            let (code, payload, n) = msg[split..].iter().find_map(|&b| rx.push(b)).unwrap();
            assert_eq!(code, CMD_GET_ENCODER);
            assert_eq!(payload[..n], data);
        }
    }

    #[test]
    fn resyncs_after_overlap_bad_length_bad_checksum_and_truncation() {
        let msg = encode(CMD_GET_ENCODER, &[1, 2, 3, 4, 5, 6, 7, 8]);
        let mut corrupt = msg.clone();
        corrupt[12] ^= 1;
        for noise in [
            &[1, 0xaa][..],
            &[0xaa, 0x55, 0x22, 64],
            &corrupt,
            &msg[..9],
            &msg[..12],
        ] {
            let mut rx = Decoder::default();
            let frames: Vec<_> = noise
                .iter()
                .chain(&msg)
                .filter_map(|&b| rx.push(b))
                .collect();
            assert_eq!(frames.len(), 1);
            assert_eq!(&frames[0].1[..8], &msg[4..12]);
        }
    }
}
