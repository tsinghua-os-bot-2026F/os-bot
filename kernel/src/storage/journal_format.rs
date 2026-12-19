//! JBD2 descriptor layout and raw CRC32C, shared by commit and recovery.
//! Checksums cover the actual on-disk bytes (including escaped payloads).

use super::jbdstruct::*;
use crate::{
    checksum::jbd2_superblock_csum32,
    config::{BLOCK_SIZE, BLOCK_SIZE_U32},
    crc32c::{crc32c_append, crc32c_init},
    endian::DiskFormat,
    error::{Ext4Error, Ext4Result},
};

const REVOKE: u32 = 1;
const SUPPORTED: u32 = REVOKE | JBD2_FEATURE_INCOMPAT_64BIT | JBD2_FEATURE_INCOMPAT_CSUM_V3;
pub(super) const TAIL: usize = BLOCK_SIZE - 4;
pub(super) const COMMIT_CRC: usize = 16;

impl JournalSuperBllockS {
    /// Do not silently emit legacy records for an incompatible journal.
    pub(crate) fn check_format(&self) -> Ext4Result<()> {
        if self.s_header.h_magic != JBD2_MAGIC
            || self.s_header.h_blocktype != JBD2_BLOCKTYPE_SUPERBLOCK_V2
            || self.s_blocksize != BLOCK_SIZE_U32
            || self.s_first == 0
            || self.s_first >= self.s_maxlen
            || (self.s_start != 0 && !(self.s_first..self.s_maxlen).contains(&self.s_start))
        {
            return Err(Ext4Error::bad_superblock());
        }
        if self.s_feature_incompat & !SUPPORTED != 0
            || self.s_feature_compat != 0
            || self.s_feature_ro_compat != 0
            || (self.v3_seed().is_some() && self.s_checksum_type != JBD2_CRC32C_CHKSUM)
        {
            return Err(Ext4Error::unsupported());
        }
        Ok(())
    }

    pub(crate) fn check_disk_format(&self) -> Ext4Result<()> {
        self.check_format()?;
        if self.v3_seed().is_some() && self.s_checksum != jbd2_superblock_csum32(self) {
            return Err(Ext4Error::checksum());
        }
        Ok(())
    }

    pub(super) fn v3_seed(&self) -> Option<u32> {
        (self.s_feature_incompat & JBD2_FEATURE_INCOMPAT_CSUM_V3 != 0)
            .then(|| crc32c_append(crc32c_init(), &self.s_uuid))
    }
}

/// The checksum field itself is treated as zero, without mutating the input.
fn metadata_crc(seed: u32, block: &[u8], offset: usize) -> u32 {
    let crc = crc32c_append(seed, &block[..offset]);
    let crc = crc32c_append(crc, &[0; 4]);
    crc32c_append(crc, &block[offset + 4..])
}

pub(super) fn seal(seed: u32, block: &mut [u8], offset: usize) {
    let crc = metadata_crc(seed, block, offset);
    block[offset..offset + 4].copy_from_slice(&crc.to_be_bytes());
}

pub(super) fn verify(seed: u32, block: &[u8], offset: usize) -> bool {
    block[offset..offset + 4] == metadata_crc(seed, block, offset).to_be_bytes()
}

pub(super) fn payload_crc(seed: u32, tid: u32, block: &[u8]) -> u32 {
    crc32c_append(crc32c_append(seed, &tid.to_be_bytes()), block)
}

impl JBD2DEVSYSTEM {
    /// The first tag carries the journal UUID. Later tags elide it.
    pub(super) fn encode_tags(&self, desc: &mut [u8], tid: u32) -> Ext4Result<()> {
        let sb = &self.jbd2_super_block;
        sb.check_format()?;
        let seed = sb.v3_seed();
        let wide = sb.s_feature_incompat & JBD2_FEATURE_INCOMPAT_64BIT != 0;
        let len = match (seed, wide) {
            (Some(_), _) => JBD2_TAG3_SIZE,
            (None, true) => JBD2_TAG_SIZE + JBD2_TAG_BLOCKNR_HIGH_SIZE,
            (None, false) => JBD2_TAG_SIZE,
        };
        let limit = if seed.is_some() { TAIL } else { BLOCK_SIZE };
        let mut off = JBD2_DESCRIPTOR_HEADER_SIZE;
        if self.commit_queue.len() > (limit - off - JBD2_UUID_SIZE) / len {
            return Err(Ext4Error::no_space());
        }
        for (idx, update) in self.commit_queue.iter().enumerate() {
            let high = (update.0.raw() >> 32) as u32;
            let low = if wide {
                update.0.raw() as u32
            } else {
                update.0.to_u32()?
            };
            let escape = update.1.starts_with(&JBD2_MAGIC.to_be_bytes());
            let mut flags = if escape { JOURNAL_ESCAPE } else { 0 };
            if idx != 0 {
                flags |= JBD2_FLAG_SAME_UUID;
            }
            if idx + 1 == self.commit_queue.len() {
                flags |= JBD2_FLAG_LAST_TAG;
            }
            let dst = &mut desc[off..off + len];
            if let Some(seed) = seed {
                let checksum = if escape {
                    let prefix = crc32c_append(seed, &tid.to_be_bytes());
                    crc32c_append(crc32c_append(prefix, &[0; 4]), &update.1[4..])
                } else {
                    payload_crc(seed, tid, &update.1[..])
                };
                JournalBlockTag3S {
                    t_blocknr: low,
                    t_flags: u32::from(flags),
                    t_blocknr_high: high,
                    t_checksum: checksum,
                }
                .to_disk_bytes(dst);
            } else {
                JournalBlockTagS {
                    t_blocknr: low,
                    t_flags: flags,
                    t_checksum: 0,
                }
                .to_disk_bytes(&mut dst[..JBD2_TAG_SIZE]);
                if wide {
                    dst[JBD2_TAG_SIZE..].copy_from_slice(&high.to_be_bytes());
                }
            }
            off += len;
            if idx == 0 {
                desc[off..off + JBD2_UUID_SIZE].copy_from_slice(&sb.s_uuid);
                off += JBD2_UUID_SIZE;
            }
        }
        if let Some(seed) = seed {
            seal(seed, desc, TAIL);
        }
        Ok(())
    }
}
