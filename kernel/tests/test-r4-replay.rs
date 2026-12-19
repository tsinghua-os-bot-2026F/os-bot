// Host-only experiment. File is opened read-only. Every simulated write stays in RAM.
// HOME is a synthetic 4 KiB marker, unrelated to any actual application file.
use rsext4::{BlockDevice, Ext4Error, Ext4Result, Ext4Timestamp, Jbd2Dev, bmalloc::AbsoluteBN};
use std::io::{Read, Seek, SeekFrom};
use std::{cell::Cell, rc::Rc};
const N: usize = 4096;
const HOME: usize = 25599;
const SB: usize = 20 * N;
fn field(v: &[u8], off: usize) -> u32 {
    u32::from_be_bytes(v[off..off + 4].try_into().unwrap())
}
fn recover(v: &[u8]) -> bool {
    v[1024 + 96] & 4 != 0
}
struct Ram {
    data: Vec<u8>,
    snapshot: Option<Vec<u8>>,
    armed: bool,
    fail: Rc<Cell<bool>>,
}
impl BlockDevice for Ram {
    fn read(&mut self, v: &mut [u8], b: AbsoluteBN, _: u32) -> Ext4Result<()> {
        let i = b.as_usize()? * N;
        v.copy_from_slice(&self.data[i..i + v.len()]);
        Ok(())
    }
    fn write(&mut self, v: &[u8], b: AbsoluteBN, _: u32) -> Ext4Result<()> {
        let i = b.as_usize()? * N;
        if self.fail.get() && i == SB {
            return Err(Ext4Error::io());
        }
        if self.armed && i == HOME * N && self.snapshot.is_none() {
            self.snapshot = Some(self.data.clone())
        }
        self.data[i..i + v.len()].copy_from_slice(v);
        Ok(())
    }
    fn open(&mut self) -> Ext4Result<()> {
        Ok(())
    }
    fn close(&mut self) -> Ext4Result<()> {
        Ok(())
    }
    fn block_size(&self) -> u32 {
        N as u32
    }
    fn total_blocks(&self) -> u64 {
        (self.data.len() / N) as u64
    }
    fn current_time(&self) -> Ext4Result<Ext4Timestamp> {
        Ok(Ext4Timestamp::new(0, 0))
    }
}
fn boot(ram: Ram, sync: bool) -> Jbd2Dev<Ram> {
    let mut dev = Jbd2Dev::initial_jbd2dev(0, ram, true);
    let mut fs = rsext4::mount(&mut dev).unwrap();
    assert_eq!(fs.journal_sb_block_start.unwrap().raw(), 20);
    assert!(dev.is_use_journal());
    if sync {
        // Same order as axfs-ng/src/fs/ext4/rsext4/fs.rs::sync_to_disk, not umount().
        fs.datablock_cache.flush_all(&mut dev).unwrap();
        fs.bitmap_cache.flush_all(&mut dev).unwrap();
        fs.inodetable_cache.flush_all(&mut dev).unwrap();
        fs.sync_superblock(&mut dev).unwrap();
        fs.sync_group_descriptors(&mut dev).unwrap();
        dev.umount_commit().unwrap();
        dev.cantflush().unwrap();
    }
    dev
}
fn main() {
    let mut f = std::fs::File::open(std::env::args_os().nth(1).unwrap()).unwrap();
    assert_eq!(f.metadata().unwrap().len(), 171966464);
    f.seek(SeekFrom::Start(124928 * 512)).unwrap();
    let mut base = vec![0; 25600 * N];
    f.read_exact(&mut base).unwrap();
    assert!(!recover(&base));
    assert_eq!(field(&base, SB), 0xc03b3998);
    assert_eq!(field(&base, SB + 28), 0);
    let fail = Rc::new(Cell::new(false));
    let fresh = || Ram {
        data: base.clone(),
        snapshot: None,
        armed: true,
        fail: fail.clone(),
    };
    let marker = [0x39; N];
    assert_ne!(&base[HOME * N..], &marker[..]);
    for sync in [false, true] {
        for mounts in [1, 2, 3] {
            let mut ram = fresh();
            let mut bits = vec![recover(&ram.data)];
            for _ in 0..mounts - 1 {
                ram = boot(ram, sync).into_inner();
                bits.push(recover(&ram.data));
            }
            let mut dev = boot(ram, sync);
            dev.write_blocks(&marker, AbsoluteBN::new(HOME as _), 1, true)
                .unwrap();
            // Capture a simulated power cut between the commit flush and the first
            // checkpoint write. Then mount only the saved pre-checkpoint image.
            dev.umount_commit().unwrap();
            let mut ram = dev.into_inner();
            ram.data = ram.snapshot.take().unwrap();
            ram.armed = false;
            bits.push(recover(&ram.data));
            assert_eq!(field(&ram.data, SB + 28), 1);
            assert_eq!(field(&ram.data, SB + N + 4), 1);
            assert_eq!(field(&ram.data, SB + N + 12), HOME as u32);
            assert_eq!(&ram.data[SB + 2 * N..SB + 3 * N], &marker[..]);
            assert_eq!(field(&ram.data, SB + 3 * N), 0xc03b3998);
            assert_eq!(field(&ram.data, SB + 3 * N + 4), 2);
            assert_eq!(field(&ram.data, SB + 3 * N + 8), field(&ram.data, SB + 24));
            assert_ne!(&ram.data[HOME * N..], &marker[..]);
            let after = boot(ram, sync).into_inner();
            assert!(bits[1..].iter().all(|b| *b));
            assert!(recover(&after.data));
            assert_eq!(&after.data[HOME * N..], &marker[..]);
            println!(
                "sync={sync} mounts={mounts} RECOVER={bits:?} valid_commit=true replayed={} next_s_start={} next_recover={}",
                &after.data[HOME * N..] == &marker[..],
                field(&after.data, SB + 28),
                recover(&after.data)
            );
        }
    }
    let mut failed = boot(fresh(), false).into_inner();
    assert!(recover(&failed.data));
    failed.data[SB + 28..SB + 32].copy_from_slice(&1024u32.to_be_bytes());
    let mut bad = Jbd2Dev::initial_jbd2dev(0, failed, true);
    let result = rsext4::mount(&mut bad);
    println!(
        "inconsistent s_start=1024 / s_maxlen=1024 rw_mount_ok={}",
        result.is_ok()
    );
    assert!(result.is_err());
    let mut dev = boot(fresh(), false);
    dev.write_blocks(&marker, AbsoluteBN::new(HOME as _), 1, true)
        .unwrap();
    fail.set(true);
    assert!(dev.umount_commit().is_err());
    println!("journal superblock EIO propagated");
    fail.set(false);
    dev.umount_commit().unwrap();
    let disk = dev.into_inner();
    assert_eq!(&disk.data[HOME * N..], &marker[..]);
    println!("retry after first superblock write failure succeeded");
}
