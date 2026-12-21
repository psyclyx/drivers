//! Non-user eMMC areas. The boot and GP images are sparse, keyed by
//! the physical partition and sector. RPMB observes the actual CMD23,
//! CMD25 and CMD18 traffic from the host.
use super::{Card, CardConfig, DataOp, R1_ILLEGAL_COMMAND, R1_SWITCH_ERROR, Reply, Resp};
use rpmb::Geometry;
use rpmb_model::{ModelConfig, Target};
use std::{collections::BTreeMap, time::Duration};

#[derive(Debug, Clone)]
pub(super) struct Partitions {
    sectors: BTreeMap<(u8, u64), [u8; 512]>,
    target: Option<Target>,
    reject_restore: bool,
    pub(super) reliable: bool,
    pending: Option<(usize, bool)>,
}
impl Partitions {
    pub(super) fn new(cfg: &CardConfig) -> Self {
        let target = (cfg.mmc_rpmb_mult != 0).then(|| {
            Target::new(ModelConfig {
                geometry: Geometry::emmc(cfg.mmc_rpmb_mult, cfg.mmc_enhanced_rpmb),
                counter: 0,
            })
        });
        Self {
            sectors: BTreeMap::new(),
            target,
            reject_restore: false,
            reliable: false,
            pending: None,
        }
    }
    pub(super) fn reset(&mut self) {
        if let Some(t) = self.target.as_mut() {
            t.reset();
        }
        self.pending = None;
        self.reliable = false;
    }
}
impl Card {
    /// Simulated RPMB region, including the persistent write count.
    #[must_use]
    pub const fn rpmb(&self) -> Option<&Target> {
        self.partitions.target.as_ref()
    }
    /// Attach a model tag function or inject a fault.
    pub fn rpmb_mut(&mut self) -> Option<&mut Target> {
        self.partitions.target.as_mut()
    }

    /// Reject switches back to user mode while a non-user area is active.
    pub fn reject_partition_restore(&mut self, reject: bool) {
        self.partitions.reject_restore = reject;
    }

    /// Preload a boot (1, 2) or general-purpose (4..=7) sector.
    pub fn load_sector(&mut self, area: u8, lba: u64, contents: [u8; 512]) -> bool {
        if !matches!(area, 1 | 2 | 4..=7) || lba >= self.area_size(area) / 512 {
            return false;
        }
        self.partitions.sectors.insert((area, lba), contents);
        true
    }
    pub(super) fn active_area(&self) -> u8 {
        if self.cfg.is_sd() {
            0
        } else {
            self.ext_csd[179] & 7
        }
    }
    pub(super) fn area_size(&self, area: u8) -> u64 {
        match area {
            0 => self.storage.len() as u64,
            1 | 2 => u64::from(self.cfg.mmc_boot_mult) << 17,
            3 => u64::from(self.cfg.mmc_rpmb_mult) << 17,
            4..=7 => {
                (u64::from(self.cfg.mmc_gp_mult[usize::from(area) - 4])
                    * u64::from(self.cfg.mmc_erase_units))
                    << 19
            }
            _ => 0,
        }
    }
    pub(super) fn select_partition(&mut self, value: u8) {
        let area = value & 7;
        if (area == 0 && self.active_area() != 0 && self.partitions.reject_restore)
            || (area != 0 && self.area_size(area) == 0)
            || self.ext_csd[15] != 0
            || (self.ext_csd[179] ^ value) & !7 != 0
        {
            self.pending_err |= R1_SWITCH_ERROR;
        } else {
            self.ext_csd[179] = value;
            self.partitions.reset();
        }
    }
    pub(super) fn rpmb_command(&mut self, op: u8, arg: u32) -> Reply {
        let count = self.block_count.take().unwrap_or(0) as usize;
        let reliable = core::mem::take(&mut self.partitions.reliable);
        let bytes = count * 512;
        if arg == 0 && count > 0 && self.ext_csd[15] == 0 {
            if op == 25 {
                self.partitions.pending = Some((bytes, reliable));
                self.prg_polls = self.cfg.prg_polls_after_write;
                return Reply {
                    resp: Resp::Short(self.status()),
                    data: DataOp::Write(0),
                    busy: self.cfg.write_busy,
                };
            }
            if op == 18 && !reliable {
                let mut data = vec![0; bytes];
                if self.rpmb_mut().is_some_and(|t| t.receive(&mut data)) {
                    return Reply {
                        resp: Resp::Short(self.status()),
                        data: DataOp::Send(data),
                        busy: Duration::ZERO,
                    };
                }
            }
        }
        self.pending_err |= R1_ILLEGAL_COMMAND;
        Reply::short(self.status())
    }

    pub(super) fn read_area(&self, offset: u64, len: usize) -> Vec<u8> {
        let area = self.active_area();
        let mut dst = vec![0; len];
        for (i, chunk) in dst.chunks_mut(512).enumerate() {
            let key = (area, offset / 512 + i as u64);
            if let Some(data) = self.partitions.sectors.get(&key) {
                chunk.copy_from_slice(&data[..chunk.len()]);
            }
        }
        dst
    }
    pub(super) fn write_area(&mut self, offset: u64, bytes: &[u8]) {
        let area = self.active_area();
        if area == 3 {
            let pending = self.partitions.pending.take();
            if !pending.is_some_and(|(len, reliable)| {
                len == bytes.len() && self.rpmb_mut().is_some_and(|t| t.send(bytes, reliable))
            }) {
                self.pending_err |= R1_ILLEGAL_COMMAND;
            }
        } else {
            for (i, chunk) in bytes.chunks(512).enumerate() {
                let key = (area, offset / 512 + i as u64);
                let block = self.partitions.sectors.entry(key).or_insert([0; 512]);
                block[..chunk.len()].copy_from_slice(chunk);
            }
        }
    }
}
