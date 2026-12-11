//! The legacy (pre-1.0) PCI transport: the fixed I/O register block
//! (`VIRTIO_PCI_*` in `include/uapi/linux/virtio_pci.h`; Linux
//! `virtio_pci_legacy_dev.c`, `virtio_pci_legacy.c`).
//!
//! Thirty-two feature bits, a 16-bit read-only queue size per queue, and a
//! single 32-bit page-frame number for the queue's memory, which fixes the
//! ring to the contiguous `vring_init()` layout aligned to 4 KiB
//! (`VIRTIO_PCI_VRING_ALIGN`). The device-specific configuration follows
//! the block at offset 20, or 24 when MSI-X is enabled on the function
//! (`VIRTIO_PCI_CONFIG_OFF()`).

use hw::Mmio;

use crate::error::{Error, Invalid, Unsupported};
use crate::features::Features;
use crate::pci::{DeviceStatus, IrqHandle, Isr, Kind, Transport};
use crate::ring::layout::{LEGACY_ALIGN, SplitLayout};
use crate::ring::{NotifyReg, QueueAddrs};

/// The legacy register block (`VIRTIO_PCI_*`).
pub mod regs {
    use super::{DeviceStatus, Isr};

    hw::regs! {
        /// The legacy I/O register block (`VIRTIO_PCI_*`, `VIRTIO_MSI_*`).
        /// The device configuration follows at
        /// [`config_off`]`(msix_enabled)`.
        pub map VIRTIO_PCI_LEGACY {
            /// 32-bit ro: the device's features.
            VIRTIO_PCI_HOST_FEATURES: u32 = 0;
            /// 32-bit rw: the driver's features.
            VIRTIO_PCI_GUEST_FEATURES: u32 = 4;
            /// 32-bit rw: page frame of the selected queue.
            VIRTIO_PCI_QUEUE_PFN: u32 = 8;
            /// 16-bit ro: the selected queue's size.
            VIRTIO_PCI_QUEUE_NUM: u16 = 12;
            /// 16-bit rw: the queue selector (publishes nothing).
            VIRTIO_PCI_QUEUE_SEL: u16 = 14, unordered;
            /// 16-bit wo: the doorbell (a store publishes the ring).
            VIRTIO_PCI_QUEUE_NOTIFY: u16 = 16;
            /// 8-bit rw: `device_status`.
            VIRTIO_PCI_STATUS: DeviceStatus = 18;
            /// 8-bit, read to clear.
            VIRTIO_PCI_ISR: Isr = 19, unordered;
            /// 16-bit rw (MSI-X only): the configuration vector.
            VIRTIO_MSI_CONFIG_VECTOR: u16 = 20;
            /// 16-bit rw (MSI-X only): the selected queue's vector.
            VIRTIO_MSI_QUEUE_VECTOR: u16 = 22;
        }
    }

    /// `VIRTIO_PCI_CONFIG_OFF(msix_enabled)`.
    #[must_use]
    pub const fn config_off(msix_enabled: bool) -> usize {
        if msix_enabled { 24 } else { 20 }
    }
    /// `VIRTIO_PCI_QUEUE_ADDR_SHIFT`.
    pub const VIRTIO_PCI_QUEUE_ADDR_SHIFT: u32 = 12;
}

/// The legacy transport over the caller's I/O BAR window.
#[derive(Debug, Clone)]
pub struct Legacy<M> {
    bar: M,
    msix_enabled: bool,
}

impl<M: Mmio + Clone> Legacy<M> {
    /// Over BAR0. `msix_enabled` says whether the caller enabled MSI-X in
    /// the function's capability, which moves the device configuration
    /// (`VIRTIO_PCI_CONFIG_OFF`).
    pub const fn new(bar: M, msix_enabled: bool) -> Self {
        Self { bar, msix_enabled }
    }
    /// Is the device configuration at 24 (MSI-X) or 20?
    #[must_use]
    pub const fn msix_enabled(&self) -> bool {
        self.msix_enabled
    }
    #[inline]
    fn select(&self, index: u16) {
        self.bar.write(regs::VIRTIO_PCI_QUEUE_SEL, index);
    }
    #[inline]
    fn cfg(&self, off: usize) -> usize {
        regs::config_off(self.msix_enabled) + off
    }
}

/// The page frame a legacy queue is programmed with, or `None` if the
/// address is misaligned or does not fit 32 bits of PFN (`setup_vq()`:
/// "platform bug: legacy virtio-pci must not be used with RAM above ...").
#[must_use]
pub const fn queue_pfn(desc: u64) -> Option<u32> {
    if desc & (LEGACY_ALIGN as u64 - 1) != 0 {
        return None;
    }
    let pfn = desc >> regs::VIRTIO_PCI_QUEUE_ADDR_SHIFT;
    if pfn >> 32 != 0 {
        None
    } else {
        Some(pfn as u32)
    }
}

/// Do `addrs` describe the contiguous `vring_init(num, p, 4096)` layout
/// starting at `desc` that the legacy transport assumes?
#[must_use]
pub fn is_legacy_layout(size: u16, addrs: &QueueAddrs) -> bool {
    let l = SplitLayout::new(size, LEGACY_ALIGN);
    addrs.driver.0 == addrs.desc.0 + l.avail as u64
        && addrs.device.0 == addrs.desc.0 + l.used as u64
}

impl<M: Mmio + Clone> Transport for Legacy<M> {
    type Mmio = M;

    fn kind(&self) -> Kind {
        Kind::Legacy
    }
    fn mmio(&self) -> &M {
        &self.bar
    }
    fn is_gone(&self) -> bool {
        self.bar.read(regs::VIRTIO_PCI_HOST_FEATURES) == u32::MAX
            && self.bar.read(regs::VIRTIO_PCI_STATUS).0 == u8::MAX
    }
    #[inline]
    fn status(&self) -> DeviceStatus {
        self.bar.read(regs::VIRTIO_PCI_STATUS)
    }
    #[inline]
    fn set_status(&self, s: DeviceStatus) {
        self.bar.write(regs::VIRTIO_PCI_STATUS, s);
    }
    fn device_features(&self) -> Features {
        Features(u64::from(self.bar.read(regs::VIRTIO_PCI_HOST_FEATURES)))
    }
    fn driver_features(&self) -> Features {
        Features(u64::from(self.bar.read(regs::VIRTIO_PCI_GUEST_FEATURES)))
    }
    /// Only the low 32 bits exist (`vp_finalize_features()`: "Make sure we
    /// don't have any features > 32 bits!").
    fn set_driver_features(&self, f: Features) {
        self.bar.write(regs::VIRTIO_PCI_GUEST_FEATURES, f.low32());
    }
    fn num_queues(&self) -> Option<u16> {
        None
    }
    fn queue_max_size(&self, index: u16) -> u16 {
        self.select(index);
        self.bar.read(regs::VIRTIO_PCI_QUEUE_NUM)
    }
    fn queue_enabled(&self, index: u16) -> bool {
        self.select(index);
        self.bar.read(regs::VIRTIO_PCI_QUEUE_PFN) != 0
    }
    /// `setup_vq()` (legacy): the size must be the device's, the ring must
    /// be the contiguous 4 KiB-aligned layout, and its PFN must fit.
    fn activate_queue(&self, index: u16, size: u16, addrs: &QueueAddrs) -> Result<(), Error> {
        if size != self.queue_max_size(index) {
            return Err(Invalid::QueueSize(size).into());
        }
        if !is_legacy_layout(size, addrs) {
            return Err(Invalid::LegacyLayout.into());
        }
        let Some(pfn) = queue_pfn(addrs.desc.0) else {
            return Err(if addrs.desc.is_aligned(LEGACY_ALIGN as u64) {
                Invalid::PfnOutOfRange.into()
            } else {
                Invalid::BufferMisaligned {
                    align: LEGACY_ALIGN as u64,
                }
                .into()
            });
        };
        self.select(index);
        self.bar.write(regs::VIRTIO_PCI_QUEUE_PFN, pfn);
        Ok(())
    }
    fn enable_queue(&self, _index: u16) {}
    fn deactivate_queue(&self, index: u16) {
        self.select(index);
        self.bar.write(regs::VIRTIO_PCI_QUEUE_PFN, 0);
    }
    fn notifier(&self, index: u16, _with_data: bool) -> Result<NotifyReg<M>, Error> {
        Ok(NotifyReg::new(
            self.bar.clone(),
            regs::VIRTIO_PCI_QUEUE_NOTIFY.offset,
            index,
            false,
        ))
    }
    fn set_queue_vector(&self, index: u16, vector: u16) -> u16 {
        self.select(index);
        self.bar.write(regs::VIRTIO_MSI_QUEUE_VECTOR, vector);
        self.bar.read(regs::VIRTIO_MSI_QUEUE_VECTOR)
    }
    fn set_config_vector(&self, vector: u16) -> u16 {
        self.bar.write(regs::VIRTIO_MSI_CONFIG_VECTOR, vector);
        self.bar.read(regs::VIRTIO_MSI_CONFIG_VECTOR)
    }
    /// `VIRTIO_PCI_ISR`, read to clear (`vp_interrupt()`).
    fn irq_handle(&self) -> IrqHandle<M> {
        IrqHandle::read_to_clear(self.bar.clone(), regs::VIRTIO_PCI_ISR)
    }
    fn config_generation(&self) -> u8 {
        0
    }
    fn config_len(&self) -> usize {
        usize::MAX
    }
    /// Legacy configuration is accessed bytewise (`vp_get()`).
    fn config_read8(&self, off: usize) -> u8 {
        self.bar.read8(self.cfg(off))
    }
    fn config_read16(&self, off: usize) -> u16 {
        u16::from_le_bytes([self.config_read8(off), self.config_read8(off + 1)])
    }
    fn config_read32(&self, off: usize) -> u32 {
        u32::from(self.config_read16(off)) | (u32::from(self.config_read16(off + 2)) << 16)
    }
    fn config_write8(&self, off: usize, v: u8) {
        self.bar.write8(self.cfg(off), v);
    }
    fn config_write16(&self, off: usize, v: u16) {
        for (i, b) in v.to_le_bytes().iter().enumerate() {
            self.config_write8(off + i, *b);
        }
    }
    fn config_write32(&self, off: usize, v: u32) {
        for (i, b) in v.to_le_bytes().iter().enumerate() {
            self.config_write8(off + i, *b);
        }
    }
    fn has_queue_reset(&self) -> bool {
        false
    }
    fn queue_reset_start(&self, _index: u16) -> Result<(), Error> {
        Err(Unsupported::QueueReset.into())
    }
    fn queue_reset_pending(&self, _index: u16) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::{ArrayMmio, BusAddr};

    #[test]
    fn pfn_and_layout_rules() {
        assert_eq!(queue_pfn(0x1000), Some(1));
        assert_eq!(queue_pfn(0x1001), None);
        assert_eq!(queue_pfn(0x1_0000_0000_0000), None);
        assert_eq!(queue_pfn(0x0fff_ffff_f000), Some(0xffff_ffff));
        assert_eq!(queue_pfn(0x1fff_ffff_f000), None);
        let l = SplitLayout::new(8, LEGACY_ALIGN);
        let good = QueueAddrs {
            desc: BusAddr(0x4000),
            driver: BusAddr(0x4000 + l.avail as u64),
            device: BusAddr(0x4000 + l.used as u64),
        };
        assert!(is_legacy_layout(8, &good));
        assert!(!is_legacy_layout(16, &good));
    }

    #[test]
    fn registers_and_config_offsets() {
        let bar = ArrayMmio::<16>::new();
        let t = Legacy::new(&bar, false);
        assert_eq!(t.kind(), Kind::Legacy);
        bar.set_word(0, 0x1234_5678);
        assert_eq!(t.device_features(), Features(0x1234_5678));
        t.set_driver_features(Features(0xffff_ffff_0000_0003));
        assert_eq!(bar.word(4), 3);
        bar.set_word(12, 0x0000_0100); // QUEUE_NUM = 256
        assert_eq!(t.queue_max_size(0), 256);
        assert_eq!(t.num_queues(), None);
        let l = SplitLayout::new(256, LEGACY_ALIGN);
        let addrs = QueueAddrs {
            desc: BusAddr(0x20_0000),
            driver: BusAddr(0x20_0000 + l.avail as u64),
            device: BusAddr(0x20_0000 + l.used as u64),
        };
        assert_eq!(
            t.activate_queue(0, 128, &addrs),
            Err(Error::Invalid(Invalid::QueueSize(128)))
        );
        t.activate_queue(0, 256, &addrs).unwrap();
        assert_eq!(bar.word(8), 0x200);
        assert!(t.queue_enabled(0));
        t.deactivate_queue(0);
        assert!(!t.queue_enabled(0));
        let bad = QueueAddrs {
            desc: BusAddr(0x20_0000),
            driver: BusAddr(0x20_1000),
            device: BusAddr(0x20_1000),
        };
        assert_eq!(
            t.activate_queue(0, 256, &bad),
            Err(Error::Invalid(Invalid::LegacyLayout))
        );
        let n = t.notifier(2, true).unwrap();
        n.notify(0xdead_0002);
        assert_eq!(bar.word(16) & 0xffff, 2, "legacy ignores notification data");
        // Config at 20 without MSI-X, 24 with.
        bar.set_word(20, 0xaabb_ccdd);
        bar.set_word(24, 0x1122_3344);
        assert_eq!(t.config_read8(0), 0xdd);
        assert_eq!(t.config_read16(2), 0xaabb);
        assert_eq!(t.config_read32(4), 0x1122_3344);
        let tm = Legacy::new(&bar, true);
        assert_eq!(tm.config_read32(0), 0x1122_3344);
        tm.config_write16(0, 0x5566);
        assert_eq!(bar.word(24), 0x1122_5566);
        assert_eq!(t.config_generation(), 0);
        assert!(!t.has_queue_reset());
        assert!(matches!(
            t.queue_reset_start(0),
            Err(Error::Unsupported(Unsupported::QueueReset))
        ));
        bar.set_word(0, u32::MAX);
        bar.set_word(16, 0x00ff_0000);
        assert!(t.is_gone());
    }
}
