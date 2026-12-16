extern crate alloc;

#[path = "../src/elf/records.rs"]
mod records;

use records::{Records, table_end};

#[test]
fn sequential_batches_do_not_cross_table_end() {
    let start = 712;
    let end = start + 300 * 24;
    let payload: Vec<u8> = (0..end).map(|index| (index % 251) as u8).collect();
    let mut calls = Vec::new();
    let mut records = Records::<24>::default();
    for offset in (start..end).step_by(24) {
        let bytes = records
            .get(
                offset,
                end,
                |buffer, position| {
                    let position = position as usize;
                    calls.push((position, buffer.len()));
                    buffer.copy_from_slice(&payload[position..position + buffer.len()]);
                    Ok(buffer.len())
                },
                "invalid",
            )
            .unwrap();
        assert_eq!(bytes, &payload[offset..offset + 24]);
    }
    assert_eq!(calls, [(712, 3072), (3784, 3072), (6856, 1056)]);
}

#[test]
fn dynamic_reads_are_bounded_and_can_seek_backwards() {
    let mut records = Records::<16>::default();
    let mut calls = Vec::new();
    for offset in [2048, 2064, 0, 2032, 2048] {
        records
            .get(
                offset,
                4096,
                |buffer, position| {
                    calls.push(position);
                    assert_eq!(buffer.len(), 2048);
                    Ok(buffer.len())
                },
                (),
            )
            .unwrap();
    }
    assert_eq!(calls, [2048, 0, 2048]);
}

#[test]
fn rejects_partial_records_even_on_cache_hit() {
    let mut records = Records::<24>::default();
    records
        .get(0, 48, |buffer, _| Ok(buffer.len()), ())
        .unwrap();
    for (offset, end) in [(24, 47), (48, 48), (49, 48), (usize::MAX, 48)] {
        assert_eq!(records.get(offset, end, |_, _| panic!(), ()), Err(()));
    }
}

#[test]
fn short_read_invalidates_previous_data_and_preserves_io_errors() {
    let mut records = Records::<24>::default();
    records
        .get(0, 24, |buffer, _| Ok(buffer.len()), "invalid")
        .unwrap();
    assert_eq!(
        records.get(24, 48, |_, _| Ok(23), "invalid"),
        Err("invalid")
    );
    assert_eq!(records.get(0, 24, |_, _| Err("io"), "invalid"), Err("io"));
    let data = records
        .get(
            0,
            24,
            |buffer, _| {
                buffer.fill(18);
                Ok(buffer.len())
            },
            "invalid",
        )
        .unwrap();
    assert_eq!(data, &[18; 24]);
}

#[test]
fn rejects_overflow_and_misaligned_tables() {
    assert_eq!(table_end(20, 24, 24, 44), Some(44));
    assert_eq!(table_end(20, 24, 24, 43), None);
    assert_eq!(table_end(20, 23, 24, 44), None);
    assert_eq!(table_end(20, 24, 0, 44), None);
    assert_eq!(table_end(usize::MAX - 8, 16, 16, usize::MAX), None);
}
