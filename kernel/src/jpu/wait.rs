//! Deadline policy for a complete, single-buffer JPEG. No platform clock in the BSP.

use core::time::Duration;

const EMPTY_BUDGET: Duration = Duration::from_millis(16);
const HARD_BUDGET: Duration = Duration::from_millis(64);
const CLOCK_INTERVAL: u32 = 32;
const MAX_POLLS: u32 = 500_000; // Also terminate if the supplied clock stops.

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Status {
    pub raw: u32,
    pub done: bool,
    pub error: bool,
    pub empty: bool,
}

#[derive(Debug, PartialEq)]
pub enum DecodeError {
    Setup(&'static str),
    Hardware(u32),
    Timeout {
        status: u32,
        polls: u32,
        elapsed_us: u64,
        empty: bool,
    },
    ResetPending,
}

impl From<&'static str> for DecodeError {
    fn from(value: &'static str) -> Self {
        Self::Setup(value)
    }
}

/// Check a single status snapshot after each clock sample, including at the deadline.
/// A transient empty indication is not a failure. Never treat ERROR as valid output.
pub(super) fn poll(
    mut read: impl FnMut() -> Status,
    mut now: impl FnMut() -> Duration,
    mut pause: impl FnMut(),
) -> Result<u32, DecodeError> {
    let start = now();
    let mut empty_since = None;
    let mut polls = 0;
    loop {
        let check_time = polls % CLOCK_INTERVAL == 0 || polls == MAX_POLLS;
        let timestamp = check_time.then(&mut now);
        let status = read();
        if status.error {
            return Err(DecodeError::Hardware(status.raw));
        }
        if status.done {
            return Ok(status.raw);
        }
        if !status.empty {
            empty_since = None;
        }
        if let Some(t) = timestamp {
            let elapsed = t.saturating_sub(start);
            let starved =
                status.empty && t.saturating_sub(*empty_since.get_or_insert(t)) >= EMPTY_BUDGET;
            if starved || elapsed >= HARD_BUDGET || polls == MAX_POLLS {
                return Err(DecodeError::Timeout {
                    status: status.raw,
                    polls,
                    elapsed_us: elapsed.as_micros() as u64,
                    empty: starved,
                });
            }
        }
        pause();
        polls += 1;
    }
}

#[cfg(test)]
mod tests {
    use core::cell::Cell;

    use super::*;

    const EMPTY: Status = Status {
        raw: 4,
        empty: true,
        done: false,
        error: false,
    };
    const DONE: Status = Status {
        raw: 1,
        done: true,
        empty: false,
        error: false,
    };

    fn simulate(read: impl Fn(u64) -> Status) -> Result<u32, DecodeError> {
        let us = Cell::new(0);
        poll(
            || read(us.get()),
            || Duration::from_micros(us.get()),
            || us.set(us.get() + 4),
        )
    }

    #[test]
    fn stuck_empty_is_bounded() {
        let Err(DecodeError::Timeout {
            status: 4,
            elapsed_us,
            empty: true,
            ..
        }) = simulate(|_| EMPTY)
        else {
            panic!("expected a starvation timeout")
        };
        assert!((16_000..=16_128).contains(&elapsed_us));
    }

    #[test]
    fn done_at_deadline_wins() {
        assert_eq!(simulate(|us| if us < 16_000 { EMPTY } else { DONE }), Ok(1));
    }

    #[test]
    fn one_nonempty_poll_restarts_the_grace_period() {
        assert_eq!(
            simulate(|us| match us {
                8_004 => Status::default(),
                20_000.. => DONE,
                _ => EMPTY,
            }),
            Ok(1)
        );
    }

    #[test]
    fn no_progress_has_a_separate_deadline() {
        assert!(matches!(
            simulate(|_| Status::default()),
            Err(DecodeError::Timeout {
                elapsed_us: 64_000,
                empty: false,
                ..
            })
        ));
    }

    #[test]
    fn error_is_not_a_completed_frame() {
        assert_eq!(
            simulate(|_| Status {
                error: true,
                raw: 3,
                ..DONE
            }),
            Err(DecodeError::Hardware(3))
        );
    }

    #[test]
    fn stopped_clock_does_not_hang() {
        assert!(matches!(
            poll(|| EMPTY, || Duration::ZERO, || {}),
            Err(DecodeError::Timeout {
                polls: MAX_POLLS,
                ..
            })
        ));
    }
}
