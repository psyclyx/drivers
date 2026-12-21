//! Checked remoteproc resource table v1 and Trusty queue geometry.
//! linux: trusty_parse_device_descr, trusty_virtio_add_device and _find_vq.
use super::wire;
use crate::{
    DeviceStatus, Features,
    error::{Error, Fault, Invalid, Result, Unsupported},
    ring::layout::{SplitLayout, valid_queue_size},
};
use hw::{ByteSource, DmaBuffer};
use trusty::{Id, PAGE};
/// Resource table format in include/linux/remoteproc.h.
pub const VERSION: u32 = 1;
/// Remoteproc resource type RSC_VDEV.
pub const VDEV: u32 = 3;
/// Offset of the first vring in a resource record, including the type.
pub const RINGS: usize = 28;
/// Size of a fw_rsc_vdev_vring.
pub const VRING: usize = 20;
/// First vendor byte after two queue records.
pub const CONFIG: usize = RINGS + 2 * VRING;
pub(crate) const BAD: Error = Error::Device(Fault::TrustyTable);
/// A validated split queue layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ring {
    /// Number of descriptors.
    pub count: u16,
    /// Required alignment of the used ring.
    pub align: u32,
    /// Firmware notification token.
    pub notify: u32,
}
impl Ring {
    /// Required bytes, rounded up to an FF-A granule.
    pub const fn bytes(self) -> Option<usize> {
        if !valid_queue_size(self.count) || !self.align.is_power_of_two() || self.align < 4 {
            return None;
        }
        let n = SplitLayout::size(self.count, self.align as usize);
        Some((n + PAGE as usize - 1) & !(PAGE as usize - 1))
    }
    fn read(b: &impl ByteSource, base: usize) -> Result<Self> {
        let q = Self {
            count: u16::try_from(b.u32_at(base + 8)).map_err(|_| BAD)?,
            align: b.u32_at(base + 4),
            notify: b.u32_at(base + 12),
        };
        q.bytes().ok_or(BAD)?;
        Ok(q)
    }
}
/// A validated Trusty IPC resource. Geometry is copied before publication
/// so device writes cannot redirect host accesses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    pub(super) base: usize,
    end: usize,
    pub(super) notify: u32,
    pub(super) features: Features,
    pub(super) config: wire::Config,
    pub(super) rx: Ring,
    pub(super) tx: Ring,
}
impl Info {
    /// Device notify ID, distinct from the ring tokens.
    pub const fn notify(self) -> u32 {
        self.notify
    }
    /// Negotiated ring features. ACCESS_PLATFORM is implicit in this ABI.
    pub const fn features(self) -> Features {
        self.features
    }
    /// Device configuration including the optional instance name.
    pub const fn config(self) -> wire::Config {
        self.config
    }
    /// First vring.
    pub const fn rx(self) -> Ring {
        self.rx
    }
    /// Second vring.
    pub const fn tx(self) -> Ring {
        self.tx
    }
    /// Minimum size of an allocation used for a single message.
    pub const fn message_bytes(self) -> usize {
        let n = self.config.size as usize;
        (n + PAGE as usize - 1) & !(PAGE as usize - 1)
    }
    pub(super) fn publish(self, d: &mut impl DmaBuffer, rx: Id, tx: Id) {
        let status = DeviceStatus::RESET
            .with(DeviceStatus::ACKNOWLEDGE, 1)
            .with(DeviceStatus::DRIVER, 1);
        d.write_u8(self.base + 24, status.0);
        d.write_u32_le(self.base + 16, self.features.low32());
        for (off, id) in [(self.base + RINGS, rx), (self.base + RINGS + VRING, tx)] {
            d.write_u32_le(off, id.0 as u32);
            d.write_u32_le(off + 16, (id.0 >> 32) as u32);
        }
        d.write_u8(self.base + 24, status.with(DeviceStatus::DRIVER_OK, 1).0);
        d.sync_for_device(self.base, CONFIG);
    }
}
/// Check every extent before accessing a variable-length record.
pub const fn extent(off: usize, bytes: usize, limit: usize) -> bool {
    off <= limit && bytes <= limit - off
}
/// Parse the returned prefix of a DMA page. Unsupported resource and
/// device types are skipped. `N` limits the number of IPC devices.
pub fn parse<const N: usize>(b: &impl ByteSource, used: usize) -> Result<[Option<Info>; N]> {
    if used > b.len()
        || used > PAGE as usize
        || used < 16
        || b.u32_at(0) != VERSION
        || b.u64_at(8) != 0
    {
        return Err(BAD);
    }
    let n = b.u32_at(4) as usize;
    if n > (used - 16) / 4 {
        return Err(BAD);
    }
    let header = 16 + n * 4;
    let mut devices: [Option<Info>; N] = [None; N];
    let mut count = 0;
    for i in 0..n {
        let base = b.u32_at(16 + 4 * i) as usize;
        if base < header || !extent(base, 4, used) {
            return Err(BAD);
        }
        if b.u32_at(base) != VDEV {
            continue;
        }
        if !extent(base, RINGS, used) {
            return Err(BAD);
        }
        let rings = b.u8_at(base + 25) as usize;
        let cfg_len = b.u32_at(base + 20) as usize;
        let cfg_base = base + RINGS + rings * VRING;
        if !extent(cfg_base, cfg_len, used) {
            return Err(BAD);
        }
        if b.u32_at(base + 4) != wire::DEVICE_ID {
            continue;
        }
        if rings != 2 || b.u16_at(base + 26) != 0 {
            return Err(BAD);
        }
        let end = cfg_base + cfg_len;
        let notify = b.u32_at(base + 8);
        if devices[..count]
            .iter()
            .flatten()
            .any(|d| d.notify == notify || base < d.end && d.base < end)
        {
            return Err(BAD);
        }
        let features = Features(u64::from(b.u32_at(base + 12)))
            .and(Features::RING_EVENT_IDX | Features::RING_INDIRECT_DESC);
        let config = if cfg_len >= wire::CONFIG {
            wire::Config::read(&b.array_at(cfg_base))
        } else {
            wire::Config::empty(PAGE)
        };
        if config.size < (wire::HEADER + wire::MAX_CONTROL) as u32
            || config.size > wire::MAX_FRAME as u32
            || !(config.alignment == 0 || config.alignment.is_power_of_two())
        {
            return Err(BAD);
        }
        let rx = Ring::read(b, base + RINGS)?;
        let tx = Ring::read(b, base + RINGS + VRING)?;
        if rx.notify == tx.notify {
            return Err(BAD);
        }
        let slot = devices
            .get_mut(count)
            .ok_or(Error::Invalid(Invalid::TrustyLimit))?;
        *slot = Some(Info {
            base,
            end,
            notify,
            features,
            config,
            rx,
            tx,
        });
        count += 1;
    }
    if count == 0 {
        return Err(Error::Unsupported(Unsupported::TrustyDevice));
    }
    Ok(devices)
}
