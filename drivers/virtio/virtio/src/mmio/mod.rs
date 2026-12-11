//! The virtio-mmio transport (VIRTIO 1.2 §4.2; Linux
//! `drivers/virtio/virtio_mmio.c`, `include/uapi/linux/virtio_mmio.h`).
//!
//! One register block of 32-bit registers (`readl`/`writel` throughout;
//! QEMU rejects narrower accesses), located by the platform: a device-tree
//! node `virtio,mmio`, ACPI `LNRO0005`, or the `virtio_mmio.device=`
//! parameter. QEMU's `-M virt` exposes 32 slots at `0x0a00_0000 +
//! 0x200 * n`. Two layouts share the block: **version 1** (legacy) programs
//! a queue with a page frame number after telling the device the guest's
//! page size, and **version 2** (VIRTIO 1.0+) with the three 64-bit
//! addresses and a `QueueReady` bit; version 3 (VIRTIO 1.3) adds the reset
//! read-back. [`MmioTransport`] implements [`Transport`] for all three;
//! which one it found is [`Kind::Mmio`]`{ version }`.
//!
//! The caller maps the region as an [`Mmio`] window and hands it to
//! [`MmioTransport::attach`], which reads the identification registers and
//! writes nothing. [`crate::Config::for_mmio`] takes the same [`MmioInfo`].

use hw::{Mmio, Reg};

use crate::error::{Error, Invalid, Unsupported};
use crate::features::Features;
use crate::pci::legacy::{is_legacy_layout, queue_pfn};
use crate::pci::{DeviceStatus, IrqHandle, Kind, Transport};
use crate::quirks::DeviceType;
use crate::ring::layout::LEGACY_ALIGN;
use crate::ring::{NotifyMode, NotifyReg, QueueAddrs};

/// The register block (`VIRTIO_MMIO_*`). Every register is 32 bits wide.
pub mod regs {
    hw::regs! {
        /// The virtio-mmio register block (`VIRTIO_MMIO_*`).
        pub map VIRTIO_MMIO {
            /// ro: `"virt"`.
            VIRTIO_MMIO_MAGIC_VALUE: u32 = 0x000;
            /// ro: 1, 2 or 3.
            VIRTIO_MMIO_VERSION: u32 = 0x004;
            /// ro: the virtio device type, 0 for a placeholder.
            VIRTIO_MMIO_DEVICE_ID: u32 = 0x008;
            /// ro.
            VIRTIO_MMIO_VENDOR_ID: u32 = 0x00c;
            /// ro: 32 bits of the selected feature set.
            VIRTIO_MMIO_DEVICE_FEATURES: u32 = 0x010;
            /// wo.
            VIRTIO_MMIO_DEVICE_FEATURES_SEL: u32 = 0x014, unordered;
            /// wo.
            VIRTIO_MMIO_DRIVER_FEATURES: u32 = 0x020;
            /// wo.
            VIRTIO_MMIO_DRIVER_FEATURES_SEL: u32 = 0x024, unordered;
            /// wo, version 1 only.
            VIRTIO_MMIO_GUEST_PAGE_SIZE: u32 = 0x028;
            /// wo.
            VIRTIO_MMIO_QUEUE_SEL: u32 = 0x030, unordered;
            /// ro: 0 means the queue does not exist.
            VIRTIO_MMIO_QUEUE_NUM_MAX: u32 = 0x034;
            /// wo.
            VIRTIO_MMIO_QUEUE_NUM: u32 = 0x038;
            /// wo, version 1 only.
            VIRTIO_MMIO_QUEUE_ALIGN: u32 = 0x03c;
            /// rw, version 1 only.
            VIRTIO_MMIO_QUEUE_PFN: u32 = 0x040;
            /// rw, version 2+.
            VIRTIO_MMIO_QUEUE_READY: u32 = 0x044;
            /// wo: the doorbell (a store publishes the ring).
            VIRTIO_MMIO_QUEUE_NOTIFY: u32 = 0x050;
            /// ro.
            VIRTIO_MMIO_INTERRUPT_STATUS: u32 = 0x060, unordered;
            /// wo: never publishes memory.
            VIRTIO_MMIO_INTERRUPT_ACK: u32 = 0x064, unordered;
            /// rw: `device_status` in the low byte.
            VIRTIO_MMIO_STATUS: u32 = 0x070;
            /// wo, version 2+.
            VIRTIO_MMIO_QUEUE_DESC_LOW: u32 = 0x080;
            /// wo, version 2+.
            VIRTIO_MMIO_QUEUE_DESC_HIGH: u32 = 0x084;
            /// wo, version 2+.
            VIRTIO_MMIO_QUEUE_AVAIL_LOW: u32 = 0x090;
            /// wo, version 2+.
            VIRTIO_MMIO_QUEUE_AVAIL_HIGH: u32 = 0x094;
            /// wo, version 2+.
            VIRTIO_MMIO_QUEUE_USED_LOW: u32 = 0x0a0;
            /// wo, version 2+.
            VIRTIO_MMIO_QUEUE_USED_HIGH: u32 = 0x0a4;
            /// wo.
            VIRTIO_MMIO_SHM_SEL: u32 = 0x0ac, unordered;
            /// ro.
            VIRTIO_MMIO_SHM_LEN_LOW: u32 = 0x0b0;
            /// ro.
            VIRTIO_MMIO_SHM_LEN_HIGH: u32 = 0x0b4;
            /// ro.
            VIRTIO_MMIO_SHM_BASE_LOW: u32 = 0x0b8;
            /// ro.
            VIRTIO_MMIO_SHM_BASE_HIGH: u32 = 0x0bc;
            /// ro, version 2+.
            VIRTIO_MMIO_CONFIG_GENERATION: u32 = 0x0fc;
            /// The device-specific configuration starts here (natural
            /// widths on version 2+, bytes on version 1).
            VIRTIO_MMIO_CONFIG: u32 = 0x100, region, unordered;
        }
    }

    /// `VIRTIO_MMIO_INT_VRING`.
    pub const VIRTIO_MMIO_INT_VRING: u32 = 1 << 0;
    /// `VIRTIO_MMIO_INT_CONFIG`.
    pub const VIRTIO_MMIO_INT_CONFIG: u32 = 1 << 1;
}

/// `('v' | 'i' << 8 | 'r' << 16 | 't' << 24)`: what `MagicValue` reads.
pub const MAGIC: u32 = u32::from_le_bytes(*b"virt");
/// Lowest `Version` Linux binds.
pub const MIN_VERSION: u32 = 1;
/// Highest `Version` Linux binds.
pub const MAX_VERSION: u32 = 3;
/// `VIRTIO_MMIO_VRING_ALIGN` (`PAGE_SIZE`): the used-ring alignment a
/// version-1 device is told, which fixes the `vring_init` layout exactly
/// as the legacy PCI transport does.
pub const VRING_ALIGN: usize = LEGACY_ALIGN;
/// The guest page size written to `GuestPageSize` on version 1.
pub const GUEST_PAGE_SIZE: u32 = 4096;
/// Bytes one register block spans on QEMU's `virt` machine (the slot
/// stride: `0x0a00_0000 + 0x200 * n`).
pub const QEMU_VIRT_SLOT_LEN: usize = 0x200;
/// First slot on QEMU's `virt` machine (`hw/arm/virt.c` `VIRT_MMIO`).
pub const QEMU_VIRT_BASE: u64 = 0x0a00_0000;
/// Slots on QEMU's `virt` machine (`NUM_VIRTIO_TRANSPORTS`).
pub const QEMU_VIRT_SLOTS: usize = 32;

/// The four identification registers (`virtio_mmio_probe()` reads them in
/// this order).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MmioInfo {
    /// `MagicValue`.
    pub magic: u32,
    /// `Version`.
    pub version: u32,
    /// `DeviceID`: the virtio device type.
    pub device_id: u32,
    /// `VendorID`.
    pub vendor_id: u32,
}

impl MmioInfo {
    /// Read the identification registers (no writes).
    pub fn read<M: Mmio>(mmio: &M) -> Self {
        Self {
            magic: mmio.read(regs::VIRTIO_MMIO_MAGIC_VALUE),
            version: mmio.read(regs::VIRTIO_MMIO_VERSION),
            device_id: mmio.read(regs::VIRTIO_MMIO_DEVICE_ID),
            vendor_id: mmio.read(regs::VIRTIO_MMIO_VENDOR_ID),
        }
    }
    /// Does the region read as absent? Any identification register
    /// reading all ones says so (none does on a present device: the magic
    /// is fixed, versions are 1..=3, device ids are small).
    #[must_use]
    pub const fn is_gone(&self) -> bool {
        self.magic == u32::MAX || self.version == u32::MAX || self.device_id == u32::MAX
    }
    /// `virtio_mmio_probe()`'s checks: the magic, a version in
    /// `1..=3`, a non-zero device id.
    pub const fn check(&self) -> Result<(), Error> {
        if self.is_gone() {
            return Err(Error::Gone);
        }
        if self.magic != MAGIC {
            return Err(Error::Invalid(Invalid::MmioMagic(self.magic)));
        }
        if self.version < MIN_VERSION || self.version > MAX_VERSION {
            return Err(Error::Unsupported(Unsupported::MmioVersion(self.version)));
        }
        if self.device_id == 0 {
            return Err(Error::Invalid(Invalid::MmioPlaceholder));
        }
        Ok(())
    }
    /// The device type (`VIRTIO_ID_*`).
    #[must_use]
    pub const fn device_type(&self) -> DeviceType {
        DeviceType::from_id(self.device_id as u16)
    }
}

/// The virtio-mmio transport over the caller's register window.
#[derive(Debug, Clone)]
pub struct MmioTransport<M> {
    mmio: M,
    info: MmioInfo,
}

impl<M: Mmio + Clone> MmioTransport<M> {
    /// `virtio_mmio_probe()`: read and check the identification registers.
    /// Writes nothing (Linux writes `GuestPageSize` here on version 1; this
    /// transport writes it before each `QueuePFN`, where it is needed).
    pub fn attach(mmio: M) -> Result<Self, Error> {
        let info = MmioInfo::read(&mmio);
        info.check()?;
        Ok(Self { mmio, info })
    }
    /// What the identification registers read at `attach`.
    #[must_use]
    pub const fn info(&self) -> &MmioInfo {
        &self.info
    }
    /// `Version`.
    #[must_use]
    pub const fn version(&self) -> u32 {
        self.info.version
    }
    /// `vm_get_shm_region()`: the shared memory region `id`, as `(base,
    /// len)`, or `None` when its length reads all ones.
    pub fn shm_region(&self, id: u8) -> Option<(u64, u64)> {
        self.mmio.write(regs::VIRTIO_MMIO_SHM_SEL, u32::from(id));
        let len = u64::from(self.mmio.read(regs::VIRTIO_MMIO_SHM_LEN_LOW))
            | (u64::from(self.mmio.read(regs::VIRTIO_MMIO_SHM_LEN_HIGH)) << 32);
        if len == u64::MAX {
            return None;
        }
        let base = u64::from(self.mmio.read(regs::VIRTIO_MMIO_SHM_BASE_LOW))
            | (u64::from(self.mmio.read(regs::VIRTIO_MMIO_SHM_BASE_HIGH)) << 32);
        Some((base, len))
    }

    #[inline]
    fn select(&self, index: u16) {
        self.mmio
            .write(regs::VIRTIO_MMIO_QUEUE_SEL, u32::from(index));
    }
    #[inline]
    fn write64(&self, lo: Reg<u32>, hi: Reg<u32>, v: u64) {
        self.mmio.write(lo, v as u32);
        self.mmio.write(hi, (v >> 32) as u32);
    }
    #[inline]
    const fn legacy(&self) -> bool {
        self.info.version == 1
    }
}

impl<M: Mmio + Clone> Transport for MmioTransport<M> {
    type Mmio = M;

    fn kind(&self) -> Kind {
        Kind::Mmio {
            version: self.info.version,
        }
    }
    fn mmio(&self) -> &M {
        &self.mmio
    }
    fn is_gone(&self) -> bool {
        self.mmio.read(regs::VIRTIO_MMIO_MAGIC_VALUE) == u32::MAX
    }

    /// `vm_get_status()`: the low byte of the 32-bit register.
    #[inline]
    fn status(&self) -> DeviceStatus {
        DeviceStatus(self.mmio.read(regs::VIRTIO_MMIO_STATUS) as u8)
    }
    #[inline]
    fn set_status(&self, s: DeviceStatus) {
        self.mmio.write(regs::VIRTIO_MMIO_STATUS, u32::from(s.0));
    }

    /// `vm_get_features()`: the high half (select 1) then the low (select 0).
    fn device_features(&self) -> Features {
        self.mmio.write(regs::VIRTIO_MMIO_DEVICE_FEATURES_SEL, 1);
        let hi = u64::from(self.mmio.read(regs::VIRTIO_MMIO_DEVICE_FEATURES));
        self.mmio.write(regs::VIRTIO_MMIO_DEVICE_FEATURES_SEL, 0);
        let lo = u64::from(self.mmio.read(regs::VIRTIO_MMIO_DEVICE_FEATURES));
        Features(hi << 32 | lo)
    }
    /// `DriverFeatures` is write-only on this transport; the controller
    /// keeps the negotiated set.
    fn driver_features(&self) -> Features {
        Features::NONE
    }
    /// `vm_finalize_features()`: both halves, high first, on every version.
    fn set_driver_features(&self, f: Features) {
        self.mmio.write(regs::VIRTIO_MMIO_DRIVER_FEATURES_SEL, 1);
        self.mmio
            .write(regs::VIRTIO_MMIO_DRIVER_FEATURES, (f.0 >> 32) as u32);
        self.mmio.write(regs::VIRTIO_MMIO_DRIVER_FEATURES_SEL, 0);
        self.mmio
            .write(regs::VIRTIO_MMIO_DRIVER_FEATURES, f.0 as u32);
    }

    /// No such register: probe `QueueNumMax` until it reads zero.
    fn num_queues(&self) -> Option<u16> {
        None
    }
    fn queue_max_size(&self, index: u16) -> u16 {
        self.select(index);
        self.mmio
            .read(regs::VIRTIO_MMIO_QUEUE_NUM_MAX)
            .min(u32::from(u16::MAX)) as u16
    }
    /// `vm_setup_vq()`'s "Queue shouldn't already be set up": `QueuePFN`
    /// (version 1) or `QueueReady` non-zero.
    fn queue_enabled(&self, index: u16) -> bool {
        self.select(index);
        if self.legacy() {
            self.mmio.read(regs::VIRTIO_MMIO_QUEUE_PFN) != 0
        } else {
            self.mmio.read(regs::VIRTIO_MMIO_QUEUE_READY) != 0
        }
    }
    /// `vm_setup_vq()`: `QueueNum`, then on version 1 `GuestPageSize`,
    /// `QueueAlign` and the page frame (which must fit 32 bits: "platform
    /// bug: legacy virtio-mmio must not be used with RAM above ..."), on
    /// version 2+ the three addresses. `QueueReady` is left to
    /// [`enable_queue`](Transport::enable_queue).
    fn activate_queue(&self, index: u16, size: u16, addrs: &QueueAddrs) -> Result<(), Error> {
        if self.legacy() {
            if !is_legacy_layout(size, addrs) {
                return Err(Invalid::LegacyLayout.into());
            }
            let Some(pfn) = queue_pfn(addrs.desc.0) else {
                return Err(if addrs.desc.is_aligned(VRING_ALIGN as u64) {
                    Invalid::PfnOutOfRange.into()
                } else {
                    Invalid::BufferMisaligned {
                        align: VRING_ALIGN as u64,
                    }
                    .into()
                });
            };
            self.mmio
                .write(regs::VIRTIO_MMIO_GUEST_PAGE_SIZE, GUEST_PAGE_SIZE);
            self.select(index);
            self.mmio
                .write(regs::VIRTIO_MMIO_QUEUE_NUM, u32::from(size));
            self.mmio
                .write(regs::VIRTIO_MMIO_QUEUE_ALIGN, VRING_ALIGN as u32);
            self.mmio.write(regs::VIRTIO_MMIO_QUEUE_PFN, pfn);
        } else {
            self.select(index);
            self.mmio
                .write(regs::VIRTIO_MMIO_QUEUE_NUM, u32::from(size));
            self.write64(
                regs::VIRTIO_MMIO_QUEUE_DESC_LOW,
                regs::VIRTIO_MMIO_QUEUE_DESC_HIGH,
                addrs.desc.0,
            );
            self.write64(
                regs::VIRTIO_MMIO_QUEUE_AVAIL_LOW,
                regs::VIRTIO_MMIO_QUEUE_AVAIL_HIGH,
                addrs.driver.0,
            );
            self.write64(
                regs::VIRTIO_MMIO_QUEUE_USED_LOW,
                regs::VIRTIO_MMIO_QUEUE_USED_HIGH,
                addrs.device.0,
            );
        }
        Ok(())
    }
    /// `QueueReady = 1` (version 2+; version 1 was enabled by the PFN).
    fn enable_queue(&self, index: u16) {
        if !self.legacy() {
            self.select(index);
            self.mmio.write(regs::VIRTIO_MMIO_QUEUE_READY, 1);
        }
    }
    /// `vm_del_vq()`: `QueuePFN = 0` or `QueueReady = 0`.
    fn deactivate_queue(&self, index: u16) {
        self.select(index);
        if self.legacy() {
            self.mmio.write(regs::VIRTIO_MMIO_QUEUE_PFN, 0);
        } else {
            self.mmio.write(regs::VIRTIO_MMIO_QUEUE_READY, 0);
        }
    }
    /// `vm_notify()` / `vm_notify_with_data()`: a 32-bit store to
    /// `QueueNotify`.
    fn notifier(&self, index: u16, with_data: bool) -> Result<NotifyReg<M>, Error> {
        Ok(NotifyReg::with_mode(
            self.mmio.clone(),
            regs::VIRTIO_MMIO_QUEUE_NOTIFY.offset,
            index,
            if with_data {
                NotifyMode::Data32
            } else {
                NotifyMode::Index32
            },
        ))
    }

    /// No MSI on this transport: one interrupt line, so the vector is
    /// accepted as given.
    fn set_queue_vector(&self, _index: u16, vector: u16) -> u16 {
        vector
    }
    fn set_config_vector(&self, vector: u16) -> u16 {
        vector
    }
    /// `vm_interrupt()`: read `InterruptStatus` and acknowledge exactly
    /// those bits.
    fn irq_handle(&self) -> IrqHandle<M> {
        IrqHandle::status_ack(
            self.mmio.clone(),
            regs::VIRTIO_MMIO_INTERRUPT_STATUS,
            regs::VIRTIO_MMIO_INTERRUPT_ACK,
        )
    }

    /// `vm_generation()`: 0 on version 1.
    fn config_generation(&self) -> u8 {
        if self.legacy() {
            0
        } else {
            self.mmio.read(regs::VIRTIO_MMIO_CONFIG_GENERATION) as u8
        }
    }
    fn config_len(&self) -> usize {
        usize::MAX
    }
    /// `vm_get()`: bytewise on version 1, natural width otherwise.
    #[inline]
    fn config_read8(&self, off: usize) -> u8 {
        self.mmio.read8(regs::VIRTIO_MMIO_CONFIG.offset + off)
    }
    #[inline]
    fn config_read16(&self, off: usize) -> u16 {
        if self.legacy() {
            u16::from_le_bytes([self.config_read8(off), self.config_read8(off + 1)])
        } else {
            self.mmio.read16(regs::VIRTIO_MMIO_CONFIG.offset + off)
        }
    }
    #[inline]
    fn config_read32(&self, off: usize) -> u32 {
        if self.legacy() {
            u32::from(self.config_read16(off)) | (u32::from(self.config_read16(off + 2)) << 16)
        } else {
            self.mmio.read32(regs::VIRTIO_MMIO_CONFIG.offset + off)
        }
    }
    fn config_write8(&self, off: usize, v: u8) {
        self.mmio.write8(regs::VIRTIO_MMIO_CONFIG.offset + off, v);
    }
    fn config_write16(&self, off: usize, v: u16) {
        if self.legacy() {
            for (i, b) in v.to_le_bytes().iter().enumerate() {
                self.config_write8(off + i, *b);
            }
        } else {
            self.mmio.write16(regs::VIRTIO_MMIO_CONFIG.offset + off, v);
        }
    }
    fn config_write32(&self, off: usize, v: u32) {
        if self.legacy() {
            for (i, b) in v.to_le_bytes().iter().enumerate() {
                self.config_write8(off + i, *b);
            }
        } else {
            self.mmio.write32(regs::VIRTIO_MMIO_CONFIG.offset + off, v);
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
    use crate::ring::layout::SplitLayout;
    use hw::{ArrayMmio, BusAddr};

    type Bar = ArrayMmio<0x80>;

    fn ident(bar: &Bar, version: u32, device: u32) {
        bar.set_word(0x000, MAGIC);
        bar.set_word(0x004, version);
        bar.set_word(0x008, device);
        bar.set_word(0x00c, 0x554d_4551);
    }

    #[test]
    fn register_offsets_match_the_header() {
        assert_eq!(regs::VIRTIO_MMIO_DEVICE_FEATURES_SEL.offset, 0x14);
        assert_eq!(regs::VIRTIO_MMIO_DRIVER_FEATURES.offset, 0x20);
        assert_eq!(regs::VIRTIO_MMIO_QUEUE_NUM_MAX.offset, 0x34);
        assert_eq!(regs::VIRTIO_MMIO_QUEUE_READY.offset, 0x44);
        assert_eq!(regs::VIRTIO_MMIO_QUEUE_NOTIFY.offset, 0x50);
        assert_eq!(regs::VIRTIO_MMIO_INTERRUPT_ACK.offset, 0x64);
        assert_eq!(regs::VIRTIO_MMIO_STATUS.offset, 0x70);
        assert_eq!(regs::VIRTIO_MMIO_QUEUE_USED_HIGH.offset, 0xa4);
        assert_eq!(regs::VIRTIO_MMIO_SHM_BASE_HIGH.offset, 0xbc);
        assert_eq!(regs::VIRTIO_MMIO_CONFIG_GENERATION.offset, 0xfc);
        assert_eq!(regs::VIRTIO_MMIO_CONFIG.offset, 0x100);
        assert_eq!(MAGIC, 0x7472_6976);
        assert_eq!(
            QEMU_VIRT_BASE + (QEMU_VIRT_SLOT_LEN * 3) as u64,
            0x0a00_0600
        );
    }

    #[test]
    fn probe_checks_follow_virtio_mmio_probe() {
        let bar = Bar::new();
        assert_eq!(
            MmioTransport::attach(&bar).err(),
            Some(Error::Invalid(Invalid::MmioMagic(0)))
        );
        ident(&bar, 2, 0);
        assert_eq!(
            MmioTransport::attach(&bar).err(),
            Some(Error::Invalid(Invalid::MmioPlaceholder))
        );
        ident(&bar, 4, 2);
        assert_eq!(
            MmioTransport::attach(&bar).err(),
            Some(Error::Unsupported(Unsupported::MmioVersion(4)))
        );
        ident(&bar, 2, 2);
        let t = MmioTransport::attach(&bar).unwrap();
        assert_eq!(t.kind(), Kind::Mmio { version: 2 });
        assert_eq!(t.info().device_type(), DeviceType::Block);
        assert_eq!(t.info().vendor_id, 0x554d_4551);
        assert!(!t.is_gone());
        bar.set_word(0, u32::MAX);
        assert!(t.is_gone());
        assert_eq!(MmioInfo::read(&bar).check(), Err(Error::Gone));
        // Probe writes nothing: every register below CONFIG that we did not
        // set is still zero.
        let bar = Bar::new();
        ident(&bar, 2, 4);
        let _ = MmioTransport::attach(&bar).unwrap();
        for off in (0x10..0x100).step_by(4) {
            assert_eq!(bar.word(off), 0, "register {off:#x} written by probe");
        }
    }

    #[test]
    fn features_status_and_isr() {
        let bar = Bar::new();
        ident(&bar, 2, 1);
        let t = MmioTransport::attach(&bar).unwrap();
        bar.set_word(0x10, 0x8000_0001);
        assert_eq!(t.device_features(), Features(0x8000_0001_8000_0001));
        assert_eq!(bar.word(0x14), 0, "low half selected last");
        t.set_driver_features(Features(0x0000_0003_0000_0007));
        assert_eq!(bar.word(0x24), 0, "low half selected last");
        assert_eq!(bar.word(0x20), 7);
        assert_eq!(t.driver_features(), Features::NONE);
        t.set_status(DeviceStatus(0x0f));
        assert_eq!(bar.word(0x70), 0x0f);
        bar.set_word(0x70, 0xffff_ff8f);
        assert_eq!(t.status().0, 0x8f, "low byte only");
        bar.set_word(0x60, 3);
        assert_eq!(t.irq_handle().take_irq().0.0, 3);
        assert_eq!(bar.word(0x64), 3, "acknowledged exactly the bits read");
        assert_eq!(t.set_queue_vector(2, 5), 5);
        assert_eq!(t.set_config_vector(1), 1);
        assert_eq!(t.num_queues(), None);
        assert!(!t.has_queue_reset());
        assert!(matches!(
            t.queue_reset_start(0),
            Err(Error::Unsupported(Unsupported::QueueReset))
        ));
        assert!(!t.queue_reset_pending(0));
        bar.set_word(0xfc, 0x1_0005);
        assert_eq!(t.config_generation(), 5);
        // Shared memory: length all ones means absent.
        bar.set_word(0xb0, u32::MAX);
        bar.set_word(0xb4, u32::MAX);
        assert_eq!(t.shm_region(1), None);
        bar.set_word(0xb0, 0x1000);
        bar.set_word(0xb4, 0);
        bar.set_word(0xb8, 0x8000_0000);
        bar.set_word(0xbc, 1);
        assert_eq!(t.shm_region(1), Some((0x1_8000_0000, 0x1000)));
        assert_eq!(bar.word(0xac), 1);
    }

    #[test]
    fn version_2_queue_programming() {
        let bar = Bar::new();
        ident(&bar, 2, 2);
        let t = MmioTransport::attach(&bar).unwrap();
        bar.set_word(0x34, 1024);
        assert_eq!(t.queue_max_size(3), 1024);
        assert_eq!(bar.word(0x30), 3);
        assert!(!t.queue_enabled(3));
        let addrs = QueueAddrs {
            desc: BusAddr(0x1_2345_6000),
            driver: BusAddr(0x1_2345_7000),
            device: BusAddr(0x1_2345_8000),
        };
        t.activate_queue(3, 256, &addrs).unwrap();
        assert_eq!(bar.word(0x38), 256);
        assert_eq!(bar.word(0x80), 0x2345_6000);
        assert_eq!(bar.word(0x84), 1);
        assert_eq!(bar.word(0x90), 0x2345_7000);
        assert_eq!(bar.word(0xa0), 0x2345_8000);
        assert_eq!(bar.word(0xa4), 1);
        assert_eq!(bar.word(0x44), 0, "QueueReady is enable_queue's");
        assert_eq!(bar.word(0x28), 0, "no GuestPageSize on version 2");
        t.enable_queue(3);
        assert_eq!(bar.word(0x44), 1);
        assert!(t.queue_enabled(3));
        t.deactivate_queue(3);
        assert!(!t.queue_enabled(3));
        let n = t.notifier(3, false).unwrap();
        assert_eq!(n.mode(), NotifyMode::Index32);
        n.notify(0xdead_0003);
        assert_eq!(bar.word(0x50), 3, "32-bit store of the index");
        let n = t.notifier(3, true).unwrap();
        assert_eq!(n.mode(), NotifyMode::Data32);
        n.notify(0x0008_0003);
        assert_eq!(bar.word(0x50), 0x0008_0003);
        // Config at 0x100, natural widths.
        bar.set_word(0x100, 0x1122_3344);
        bar.set_word(0x104, 0x5566_7788);
        assert_eq!(t.config_read8(1), 0x33);
        assert_eq!(t.config_read16(2), 0x1122);
        assert_eq!(t.config_read32(4), 0x5566_7788);
        assert_eq!(t.config_read64(0), 0x5566_7788_1122_3344);
        t.config_write16(2, 0xabcd);
        t.config_write32(4, 1);
        t.config_write8(0, 9);
        assert_eq!(bar.word(0x100), 0xabcd_3309);
        assert_eq!(bar.word(0x104), 1);
        assert_eq!(t.config_len(), usize::MAX);
    }

    #[test]
    fn version_1_queue_programming() {
        let bar = Bar::new();
        ident(&bar, 1, 2);
        let t = MmioTransport::attach(&bar).unwrap();
        assert_eq!(t.kind(), Kind::Mmio { version: 1 });
        assert!(t.kind().is_legacy());
        bar.set_word(0x34, 128);
        assert_eq!(t.queue_max_size(0), 128);
        let l = SplitLayout::new(128, VRING_ALIGN);
        let addrs = QueueAddrs {
            desc: BusAddr(0x20_0000),
            driver: BusAddr(0x20_0000 + l.avail as u64),
            device: BusAddr(0x20_0000 + l.used as u64),
        };
        t.activate_queue(0, 128, &addrs).unwrap();
        assert_eq!(bar.word(0x28), 4096, "GuestPageSize before the PFN");
        assert_eq!(bar.word(0x38), 128);
        assert_eq!(bar.word(0x3c), 4096);
        assert_eq!(bar.word(0x40), 0x200);
        assert!(t.queue_enabled(0));
        t.enable_queue(0);
        assert_eq!(bar.word(0x44), 0, "no QueueReady on version 1");
        t.deactivate_queue(0);
        assert_eq!(bar.word(0x40), 0);
        let bad = QueueAddrs {
            desc: BusAddr(0x20_0000),
            driver: BusAddr(0x20_1000),
            device: BusAddr(0x20_1000),
        };
        assert_eq!(
            t.activate_queue(0, 128, &bad),
            Err(Error::Invalid(Invalid::LegacyLayout))
        );
        let far = QueueAddrs {
            desc: BusAddr(0x1_0000_0000_0000),
            driver: BusAddr(0x1_0000_0000_0000 + l.avail as u64),
            device: BusAddr(0x1_0000_0000_0000 + l.used as u64),
        };
        assert_eq!(
            t.activate_queue(0, 128, &far),
            Err(Error::Invalid(Invalid::PfnOutOfRange))
        );
        assert_eq!(t.config_generation(), 0);
        // Bytewise configuration access.
        bar.set_word(0x100, 0xaabb_ccdd);
        bar.set_word(0x104, 0x1122_3344);
        assert_eq!(t.config_read16(2), 0xaabb);
        assert_eq!(t.config_read32(4), 0x1122_3344);
        t.config_write32(0, 0x0102_0304);
        assert_eq!(bar.word(0x100), 0x0102_0304);
        t.config_write16(4, 0x5566);
        assert_eq!(bar.word(0x104), 0x1122_5566);
    }
}
