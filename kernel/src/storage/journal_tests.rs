// Included in the upstream blockdev::journal::tests module, never in the image.
use crate::checksum::jbd2_update_superblock_checksum;
use crate::endian::DiskFormat;
use crate::jbd2::jbdstruct::{
    JBD2_CRC32C_CHKSUM, JBD2_FEATURE_INCOMPAT_64BIT as WIDE, JBD2_FEATURE_INCOMPAT_CSUM_V3 as V3,
    JBD2_MAGIC,
};

type Dev = Jbd2Dev<MemBlockDev>;
const JOURNAL: usize = 128;

fn block(n: usize) -> AbsoluteBN {
    AbsoluteBN::new(n as u64)
}

fn journal(features: u32) -> JournalSuperBllockS {
    let mut sb = JournalSuperBllockS {
        s_maxlen: 64,
        s_feature_incompat: features,
        s_uuid: [0x42; 16],
        ..Default::default()
    };
    if features & V3 != 0 {
        sb.s_checksum_type = JBD2_CRC32C_CHKSUM;
        jbd2_update_superblock_checksum(&mut sb);
    }
    sb
}

fn device(features: u32) -> Dev {
    let mut dev = Dev::initial_jbd2dev(0, MemBlockDev::new(256), true);
    dev.set_journal_superblock(journal(features), block(JOURNAL));
    dev
}

#[test]
fn two_inode_updates_in_one_table_block_survive_checkpoint() {
    let mut dev = device(0);
    let mut buf = [0; BLOCK_SIZE];
    for (offset, byte) in [(0, 0xab), (256, 0xcd)] {
        // Match InodeCache's separate read-modify-write cycles.
        dev.read_blocks(&mut buf, block(5), 1).unwrap();
        buf[offset..offset + 256].fill(byte);
        dev.write_blocks(&buf, block(5), 1, true).unwrap();
    }
    assert_eq!(dev.system.as_ref().unwrap().commit_queue.len(), 1);
    dev.umount_commit().unwrap();
    dev.read_blocks(&mut buf, block(5), 1).unwrap();
    assert_eq!(buf[..256], [0xab; 256]);
    assert_eq!(buf[256..512], [0xcd; 256]);
}

#[test]
fn mixed_reads_merge_pending_blocks_in_disk_order() {
    let mut dev = device(0);
    for i in 1..=5 {
        dev.write_blocks(&[i as u8; BLOCK_SIZE], block(i), 1, false)
            .unwrap();
    }
    for i in [4, 2] {
        dev.write_blocks(&[9; BLOCK_SIZE], block(i), 1, true)
            .unwrap();
    }
    let mut bytes = vec![0xa5; BLOCK_SIZE * 5 + 1];
    assert!(
        dev.read_blocks(&mut bytes[..BLOCK_SIZE], block(1), 5)
            .is_err()
    );
    dev.read_blocks(&mut bytes, block(1), 5).unwrap();
    for (buf, expected) in bytes.chunks_exact(BLOCK_SIZE).zip([1, 9, 3, 9, 5]) {
        assert_eq!(buf, [expected; BLOCK_SIZE]);
    }
    assert_eq!(bytes[5 * BLOCK_SIZE], 0xa5);
}

#[test]
fn full_queue_follows_fragmented_journal_inode() {
    let mut dev = device(0);
    let map: Vec<_> = (0..64).map(|n| block(JOURNAL + n * 2)).collect();
    dev.set_journal_superblock_with_mapping(journal(0), map)
        .unwrap();
    let count = JBD2_BUFFER_MAX + 1;
    dev.write_blocks(&vec![7; BLOCK_SIZE * count], block(1), count as u32, true)
        .unwrap();
    let data = dev.into_inner().data;
    assert_eq!(
        data[(JOURNAL + 1) * BLOCK_SIZE..(JOURNAL + 2) * BLOCK_SIZE],
        [0; BLOCK_SIZE]
    );
    assert_eq!(
        data[(JOURNAL + 2) * BLOCK_SIZE..][..4],
        JBD2_MAGIC.to_be_bytes()
    );
    assert_eq!(data[(JOURNAL + 4) * BLOCK_SIZE], 7);
}

fn interrupted(features: u32) -> MemBlockDev {
    interrupt_before_home(journal(features), 3, 7)
}

fn interrupt_before_home(sb: JournalSuperBllockS, a: usize, b: usize) -> MemBlockDev {
    let mut dev = device(0);
    dev.set_journal_superblock(sb, block(JOURNAL));
    let mut first = [0x54; BLOCK_SIZE];
    first[..4].copy_from_slice(&JBD2_MAGIC.to_be_bytes());
    dev.write_blocks(&first, block(a), 1, true).unwrap();
    dev.write_blocks(&[0x63; BLOCK_SIZE], block(b), 1, true)
        .unwrap();
    let raw = dev.inner.device_mut();
    raw.stop_before = Some(block(a));
    assert!(
        dev.system
            .as_mut()
            .unwrap()
            .commit_transaction(raw)
            .is_err()
    );
    raw.stop_before = None;
    dev.into_inner()
}

fn recover(raw: MemBlockDev) -> (ReplayStatus, MemBlockDev) {
    let sb = JournalSuperBllockS::from_disk_bytes(&raw.data[JOURNAL * BLOCK_SIZE..]);
    assert_eq!(sb.s_start, 1);
    let mut dev = Dev::initial_jbd2dev(0, raw, true);
    dev.set_journal_superblock(sb, block(JOURNAL));
    (dev.journal_replay_checked(), dev.into_inner())
}

#[test]
fn journal_round_trip_after_commit_before_checkpoint() {
    for (features, len) in [(0, 8), (WIDE, 12), (V3, 16), (V3 | WIDE, 16)] {
        let raw = interrupted(features);
        let desc = &raw.data[(JOURNAL + 1) * BLOCK_SIZE..];
        assert_eq!(desc[12..16], 3u32.to_be_bytes());
        assert_eq!(desc[12 + len..28 + len], [0x42; 16]);
        assert_eq!(desc[28 + len..32 + len], 7u32.to_be_bytes());
        assert_eq!(desc[BLOCK_SIZE..BLOCK_SIZE + 4], [0; 4]);
        let (status, raw) = recover(raw);
        assert_eq!(status, ReplayStatus::Complete);
        assert_eq!(raw.data[3 * BLOCK_SIZE..][..4], JBD2_MAGIC.to_be_bytes());
        assert_eq!(raw.data[3 * BLOCK_SIZE + 4], 0x54);
        assert_eq!(raw.data[7 * BLOCK_SIZE..][..BLOCK_SIZE], [0x63; BLOCK_SIZE]);
    }
}

#[test]
fn damaged_csum_v3_transaction_never_updates_home_blocks() {
    for (rel, off) in [(0, 0xfc), (1, 20), (2, 5), (3, 4040), (4, 16)] {
        let mut raw = interrupted(V3 | WIDE);
        raw.data[(JOURNAL + rel) * BLOCK_SIZE + off] ^= 1;
        let (status, raw) = recover(raw);
        assert_eq!(status, ReplayStatus::Incomplete);
        assert_eq!(raw.data[3 * BLOCK_SIZE..][..BLOCK_SIZE], [0; BLOCK_SIZE]);
        assert_eq!(raw.data[7 * BLOCK_SIZE..][..BLOCK_SIZE], [0; BLOCK_SIZE]);
    }
}

#[test]
fn unsupported_journal_never_receives_legacy_tags() {
    let mut dev = device(0);
    for feature in [8, 0x20, 0x8000_0000] {
        assert!(
            dev.set_journal_superblock_with_mapping(journal(feature), vec![block(JOURNAL)])
                .is_err()
        );
    }
    dev.set_journal_superblock(journal(8), block(JOURNAL));
    dev.write_blocks(&[1; BLOCK_SIZE], block(9), 1, true)
        .unwrap();
    assert!(
        dev.system
            .as_mut()
            .unwrap()
            .commit_transaction(dev.inner.device_mut())
            .is_err()
    );
    assert!(dev.into_inner().data.iter().all(|&b| b == 0));
}

// Optional interoperability fixture for check-storage.sh. Export only the
// five synthetic journal blocks, never a device or a user filesystem.
#[test]
#[ignore = "requires a temporary image created by check-storage.sh"]
fn export_v3_for_e2fsck() {
    let dir = std::path::PathBuf::from(std::env::var_os("JBD2_TEST_DIR").unwrap());
    let template = std::fs::read(dir.join("super.bin")).unwrap();
    let mut sb = JournalSuperBllockS::from_disk_bytes(&template);
    sb.s_feature_incompat = V3 | WIDE;
    sb.s_checksum_type = JBD2_CRC32C_CHKSUM;
    jbd2_update_superblock_checksum(&mut sb);
    let a = std::env::var("JBD2_TEST_A").unwrap().parse().unwrap();
    let b = std::env::var("JBD2_TEST_B").unwrap().parse().unwrap();
    let raw = interrupt_before_home(sb, a, b);
    std::fs::write(
        dir.join("log.bin"),
        &raw.data[JOURNAL * BLOCK_SIZE..(JOURNAL + 5) * BLOCK_SIZE],
    )
    .unwrap();
}
