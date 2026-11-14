//! The modern (VIRTIO 1.0+) PCI transport: `struct virtio_pci_common_cfg`
//! and friends (`include/uapi/linux/virtio_pci.h`; Linux
//! `virtio_pci_modern_dev.c`).
//!
//! The four structures a device exposes through its capabilities arrive as
//! four [`Mmio`] windows the caller mapped; nothing here knows which BAR
//! they came from. Per-queue registers are reached by writing
//! `queue_select` first, every time, exactly as `vp_modern_*` do.

use pure_hw::{Mmio, Reg};

use crate::error::{Error, Invalid};
use crate::features::Features;
use crate::pci::cap::{COMMON_CFG_MIN_LEN, Layout, VirtioCap};
use crate::pci::{DeviceStatus, Isr, Kind, Transport};
use crate::ring::{NotifyReg, QueueAddrs};

/// `struct virtio_pci_common_cfg` / `struct virtio_pci_modern_common_cfg`
/// register offsets (`VIRTIO_PCI_COMMON_*`).
pub mod regs {
    use super::{DeviceStatus, Reg};

    /// `device_feature_select` (rw).
    pub const DEVICE_FEATURE_SELECT: Reg<u32> = Reg::new(0);
    /// `device_feature` (ro).
    pub const DEVICE_FEATURE: Reg<u32> = Reg::new(4);
    /// `guest_feature_select` (rw).
    pub const GUEST_FEATURE_SELECT: Reg<u32> = Reg::new(8);
    /// `guest_feature` (rw).
    pub const GUEST_FEATURE: Reg<u32> = Reg::new(12);
    /// `msix_config` (rw).
    pub const MSIX_CONFIG: Reg<u16> = Reg::new(16);
    /// `num_queues` (ro).
    pub const NUM_QUEUES: Reg<u16> = Reg::new(18);
    /// `device_status` (rw).
    pub const DEVICE_STATUS: Reg<DeviceStatus> = Reg::new(20);
    /// `config_generation` (ro).
    pub const CONFIG_GENERATION: Reg<u8> = Reg::new(21);
    /// `queue_select` (rw).
    pub const QUEUE_SELECT: Reg<u16> = Reg::new(22);
    /// `queue_size` (rw, power of 2).
    pub const QUEUE_SIZE: Reg<u16> = Reg::new(24);
    /// `queue_msix_vector` (rw).
    pub const QUEUE_MSIX_VECTOR: Reg<u16> = Reg::new(26);
    /// `queue_enable` (rw).
    pub const QUEUE_ENABLE: Reg<u16> = Reg::new(28);
    /// `queue_notify_off` (ro).
    pub const QUEUE_NOTIFY_OFF: Reg<u16> = Reg::new(30);
    /// `queue_desc_lo` (rw).
    pub const QUEUE_DESC_LO: Reg<u32> = Reg::new(32);
    /// `queue_desc_hi` (rw).
    pub const QUEUE_DESC_HI: Reg<u32> = Reg::new(36);
    /// `queue_avail_lo` (rw).
    pub const QUEUE_AVAIL_LO: Reg<u32> = Reg::new(40);
    /// `queue_avail_hi` (rw).
    pub const QUEUE_AVAIL_HI: Reg<u32> = Reg::new(44);
    /// `queue_used_lo` (rw).
    pub const QUEUE_USED_LO: Reg<u32> = Reg::new(48);
    /// `queue_used_hi` (rw).
    pub const QUEUE_USED_HI: Reg<u32> = Reg::new(52);
    /// `queue_notify_data` (rw, `VIRTIO_F_NOTIF_CONFIG_DATA`).
    pub const QUEUE_NOTIFY_DATA: Reg<u16> = Reg::new(56);
    /// `queue_reset` (rw, `VIRTIO_F_RING_RESET`).
    pub const QUEUE_RESET: Reg<u16> = Reg::new(58);
    /// `admin_queue_index` (ro).
    pub const ADMIN_QUEUE_INDEX: Reg<u16> = Reg::new(60);
    /// `admin_queue_num` (ro).
    pub const ADMIN_QUEUE_NUM: Reg<u16> = Reg::new(62);
    /// `offsetofend(struct virtio_pci_modern_common_cfg, queue_reset)`:
    /// the common length `VIRTIO_F_RING_RESET` needs.
    pub const COMMON_LEN_QUEUE_RESET: usize = 60;
    /// `offsetofend(.., admin_queue_num)`: the most Linux maps.
    pub const COMMON_LEN_FULL: usize = 64;
}

/// The modern transport over four caller-mapped windows.
#[derive(Debug, Clone)]
pub struct Modern<M> {
    common: M,
    common_len: usize,
    notify: M,
    notify_len: usize,
    notify_off_multiplier: u32,
    isr: M,
    device: Option<M>,
    device_len: usize,
}

impl<M: Mmio + Clone> Modern<M> {
    /// Assemble from the windows the caller mapped for each capability:
    /// `common` of `common_len` bytes, `notify` of `notify_len`, the ISR
    /// byte, and the device configuration of `device_len` if any.
    pub fn new(
        common: M,
        common_len: usize,
        notify: M,
        notify_len: usize,
        notify_off_multiplier: u32,
        isr: M,
        device: Option<(M, usize)>,
    ) -> Result<Self, Invalid> {
        if common_len < COMMON_CFG_MIN_LEN as usize {
            return Err(Invalid::Capability("common cfg window too short"));
        }
        if notify_len < 2 {
            return Err(Invalid::Capability("notify window too short"));
        }
        let (device, device_len) = match device {
            Some((m, l)) => (Some(m), l),
            None => (None, 0),
        };
        Ok(Self {
            common,
            common_len,
            notify,
            notify_len,
            notify_off_multiplier,
            isr,
            device,
            device_len,
        })
    }

    /// Assemble from a discovered [`Layout`], mapping each capability
    /// through `map` (which turns `(bar, offset, length)` into a window).
    /// Linux maps the common structure up to `admin_queue_num` and the
    /// notify and device structures up to a page; this maps what the
    /// capability says.
    pub fn map(layout: &Layout, mut map: impl FnMut(&VirtioCap) -> M) -> Result<Self, Invalid> {
        let device = layout.device.as_ref().map(|d| (map(d), d.length as usize));
        Self::new(
            map(&layout.common),
            layout.common.length as usize,
            map(&layout.notify),
            layout.notify.length as usize,
            layout.notify_off_multiplier,
            map(&layout.isr),
            device,
        )
    }

    /// `notify_off_multiplier`.
    #[must_use]
    pub const fn notify_off_multiplier(&self) -> u32 {
        self.notify_off_multiplier
    }
    /// Bytes of common configuration mapped.
    #[must_use]
    pub const fn common_len(&self) -> usize {
        self.common_len
    }
    /// The notify window.
    pub fn notify_window(&self) -> &M {
        &self.notify
    }
    /// The ISR window.
    pub fn isr_window(&self) -> &M {
        &self.isr
    }
    /// The device configuration window.
    pub fn device_window(&self) -> Option<&M> {
        self.device.as_ref()
    }

    #[inline]
    fn select(&self, index: u16) {
        self.common.write(regs::QUEUE_SELECT, index);
    }

    #[inline]
    fn write64(&self, lo: Reg<u32>, hi: Reg<u32>, v: u64) {
        // vp_iowrite64_twopart
        self.common.write(lo, v as u32);
        self.common.write(hi, (v >> 32) as u32);
    }

    fn device_at(&self, off: usize, len: usize) -> &M {
        debug_assert!(
            off + len <= self.device_len,
            "device config access out of range"
        );
        self.device
            .as_ref()
            .expect("device has no configuration space")
    }
}

impl<M: Mmio + Clone> Transport for Modern<M> {
    type Mmio = M;

    fn kind(&self) -> Kind {
        Kind::Modern
    }
    fn mmio(&self) -> &M {
        &self.common
    }
    fn is_gone(&self) -> bool {
        self.common.read(regs::NUM_QUEUES) == u16::MAX
            && self.common.read(regs::DEVICE_STATUS).0 == u8::MAX
    }

    #[inline]
    fn status(&self) -> DeviceStatus {
        self.common.read(regs::DEVICE_STATUS)
    }
    #[inline]
    fn set_status(&self, s: DeviceStatus) {
        self.common.write(regs::DEVICE_STATUS, s);
    }

    /// `vp_modern_get_extended_features()` for the two 32-bit halves.
    fn device_features(&self) -> Features {
        let mut f = 0u64;
        for i in 0..2u32 {
            self.common.write(regs::DEVICE_FEATURE_SELECT, i);
            f |= u64::from(self.common.read(regs::DEVICE_FEATURE)) << (32 * i);
        }
        Features(f)
    }
    fn driver_features(&self) -> Features {
        let mut f = 0u64;
        for i in 0..2u32 {
            self.common.write(regs::GUEST_FEATURE_SELECT, i);
            f |= u64::from(self.common.read(regs::GUEST_FEATURE)) << (32 * i);
        }
        Features(f)
    }
    /// `vp_modern_set_extended_features()`.
    fn set_driver_features(&self, f: Features) {
        for i in 0..2u32 {
            self.common.write(regs::GUEST_FEATURE_SELECT, i);
            self.common
                .write(regs::GUEST_FEATURE, (f.0 >> (32 * i)) as u32);
        }
    }

    fn num_queues(&self) -> Option<u16> {
        Some(self.common.read(regs::NUM_QUEUES))
    }
    fn queue_max_size(&self, index: u16) -> u16 {
        self.select(index);
        self.common.read(regs::QUEUE_SIZE)
    }
    fn queue_enabled(&self, index: u16) -> bool {
        self.select(index);
        self.common.read(regs::QUEUE_ENABLE) != 0
    }
    /// `vp_active_vq()`: size, then the three addresses
    /// (`vp_modern_set_queue_size()`, `vp_modern_queue_address()`).
    fn activate_queue(&self, index: u16, size: u16, addrs: &QueueAddrs) -> Result<(), Error> {
        self.select(index);
        self.common.write(regs::QUEUE_SIZE, size);
        self.write64(regs::QUEUE_DESC_LO, regs::QUEUE_DESC_HI, addrs.desc.0);
        self.write64(regs::QUEUE_AVAIL_LO, regs::QUEUE_AVAIL_HI, addrs.driver.0);
        self.write64(regs::QUEUE_USED_LO, regs::QUEUE_USED_HI, addrs.device.0);
        Ok(())
    }
    fn enable_queue(&self, index: u16) {
        self.select(index);
        self.common.write(regs::QUEUE_ENABLE, 1);
    }
    fn deactivate_queue(&self, _index: u16) {}
    /// `vp_modern_map_vq_notify()`: `queue_notify_off * multiplier` into
    /// the notify window, which must have room for the 16-bit store.
    fn notifier(&self, index: u16, with_data: bool) -> Result<NotifyReg<M>, Error> {
        self.select(index);
        let off = u64::from(self.common.read(regs::QUEUE_NOTIFY_OFF))
            * u64::from(self.notify_off_multiplier);
        if off + 2 > self.notify_len as u64 {
            return Err(Invalid::Capability("bad notification offset").into());
        }
        Ok(NotifyReg::new(
            self.notify.clone(),
            off as usize,
            index,
            with_data,
        ))
    }

    /// `vp_modern_queue_vector()`.
    fn set_queue_vector(&self, index: u16, vector: u16) -> u16 {
        self.select(index);
        self.common.write(regs::QUEUE_MSIX_VECTOR, vector);
        // Flush the write out to device
        self.common.read(regs::QUEUE_MSIX_VECTOR)
    }
    /// `vp_modern_config_vector()`.
    fn set_config_vector(&self, vector: u16) -> u16 {
        self.common.write(regs::MSIX_CONFIG, vector);
        self.common.read(regs::MSIX_CONFIG)
    }
    #[inline]
    fn isr(&self) -> Isr {
        Isr(self.isr.read8(0))
    }

    fn config_generation(&self) -> u8 {
        self.common.read(regs::CONFIG_GENERATION)
    }
    fn config_len(&self) -> usize {
        self.device_len
    }
    #[inline]
    fn config_read8(&self, off: usize) -> u8 {
        self.device_at(off, 1).read8(off)
    }
    #[inline]
    fn config_read16(&self, off: usize) -> u16 {
        self.device_at(off, 2).read16(off)
    }
    #[inline]
    fn config_read32(&self, off: usize) -> u32 {
        self.device_at(off, 4).read32(off)
    }
    fn config_write8(&self, off: usize, v: u8) {
        self.device_at(off, 1).write8(off, v);
    }
    fn config_write16(&self, off: usize, v: u16) {
        self.device_at(off, 2).write16(off, v);
    }
    fn config_write32(&self, off: usize, v: u32) {
        self.device_at(off, 4).write32(off, v);
    }

    fn has_queue_reset(&self) -> bool {
        self.common_len >= regs::COMMON_LEN_QUEUE_RESET
    }
    fn queue_reset_start(&self, index: u16) -> Result<(), Error> {
        if !self.has_queue_reset() {
            return Err(Invalid::Capability("common cfg size does not reach queue_reset").into());
        }
        self.select(index);
        self.common.write(regs::QUEUE_RESET, 1);
        Ok(())
    }
    fn queue_reset_pending(&self, index: u16) -> bool {
        self.select(index);
        self.common.read(regs::QUEUE_RESET) != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::{ArrayMmio, BusAddr, Window};

    type W<'a> = Window<&'a ArrayMmio<0x1000>>;

    fn modern(bar: &ArrayMmio<0x1000>) -> Modern<W<'_>> {
        Modern::new(
            bar.window(0),
            64,
            bar.window(0x3000),
            0x1000,
            4,
            bar.window(0x1000),
            Some((bar.window(0x2000), 0x100)),
        )
        .unwrap()
    }

    #[test]
    fn register_offsets_match_the_header() {
        assert_eq!(regs::DEVICE_STATUS.offset, 20);
        assert_eq!(regs::QUEUE_NOTIFY_OFF.offset, 30);
        assert_eq!(regs::QUEUE_USED_HI.offset, 52);
        assert_eq!(regs::QUEUE_RESET.offset, 58);
        assert_eq!(regs::ADMIN_QUEUE_NUM.offset, 62);
    }

    #[test]
    fn features_go_through_select() {
        let bar = ArrayMmio::<0x1000>::new();
        let m = modern(&bar);
        // A model answering the select: we fake it by pre-setting the
        // device_feature register and reading twice (both halves equal).
        bar.set_word(4, 0x0000_0001);
        assert_eq!(m.device_features(), Features(0x1_0000_0001));
        assert_eq!(bar.word(0), 1, "last select was 1");
        m.set_driver_features(Features(0x0000_0003_0000_0007));
        assert_eq!(bar.word(8), 1);
        assert_eq!(bar.word(12), 3, "high half written last");
        assert_eq!(m.kind(), Kind::Modern);
        assert!(!m.is_gone());
        bar.set_word(16, 0xffff_ffff);
        bar.set_word(20, 0xffff_ffff);
        assert!(m.is_gone());
    }

    #[test]
    fn queue_programming_and_notify() {
        let bar = ArrayMmio::<0x1000>::new();
        let m = modern(&bar);
        let addrs = QueueAddrs {
            desc: BusAddr(0x1_2345_6000),
            driver: BusAddr(0x1_2345_7000),
            device: BusAddr(0x1_2345_8000),
        };
        m.activate_queue(3, 256, &addrs).unwrap();
        assert_eq!(bar.word(20) >> 16, 3, "queue_select = 3");
        assert_eq!(bar.word(24) & 0xffff, 256);
        assert_eq!(bar.word(32), 0x2345_6000);
        assert_eq!(bar.word(36), 1);
        assert_eq!(bar.word(48), 0x2345_8000);
        m.enable_queue(3);
        assert_eq!(bar.word(28) & 0xffff, 1);
        assert!(m.queue_enabled(3));
        // notify_off is whatever the register says (ArrayMmio echoes writes: 0).
        bar.set_word(28, 7 << 16); // queue_notify_off = 7 at offset 30
        let n = m.notifier(3, false).unwrap();
        assert_eq!(n.offset(), 28);
        n.notify(0);
        assert_eq!(bar.word(0x3000 + 28) & 0xffff, 3);
        bar.set_word(28, 0x400 << 16);
        assert!(matches!(
            m.notifier(3, false),
            Err(Error::Invalid(Invalid::Capability(_)))
        ));
        // Vectors read back what was written on this fake.
        assert_eq!(m.set_queue_vector(3, 5), 5);
        assert_eq!(m.set_config_vector(1), 1);
        // ISR and device config windows.
        bar.set_word(0x1000, 3);
        assert_eq!(m.isr().0, 3);
        bar.set_word(0x2000, 0x1122_3344);
        assert_eq!(m.config_read8(1), 0x33);
        assert_eq!(m.config_read16(2), 0x1122);
        assert_eq!(m.config_read32(0), 0x1122_3344);
        bar.set_word(0x2004, 0x5566_7788);
        assert_eq!(m.config_read64(0), 0x5566_7788_1122_3344);
        m.config_write16(2, 0xabcd);
        assert_eq!(bar.word(0x2000), 0xabcd_3344);
        assert_eq!(m.config_len(), 0x100);
        assert!(m.has_queue_reset());
        m.queue_reset_start(2).unwrap();
        assert!(m.queue_reset_pending(2));
        assert_eq!(m.config_generation(), 0);
        assert_eq!(m.num_queues(), Some(0));
    }
}
