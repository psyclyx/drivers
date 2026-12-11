//! The virtio-mmio register block of the model (versions 1 and 2), the way
//! QEMU's `hw/virtio/virtio-mmio.c` implements it: every register is
//! 32 bits and a narrower access to the register area is a guest error
//! (counted, ignored); the device configuration from `0x100` takes any
//! width.

use sim::{Bus, Width};
use virtio::mmio::MAGIC;
use virtio::pci::MSI_NO_VECTOR;
use virtio::ring::layout::SplitLayout;

use crate::{TransportKind, VirtioModel};

/// The virtio-mmio register offsets, from the driver's map.
mod off {
    use virtio::mmio::regs as r;
    crate::offsets!(r:
        VIRTIO_MMIO_MAGIC_VALUE, VIRTIO_MMIO_VERSION, VIRTIO_MMIO_DEVICE_ID, VIRTIO_MMIO_VENDOR_ID,
        VIRTIO_MMIO_DEVICE_FEATURES, VIRTIO_MMIO_DEVICE_FEATURES_SEL, VIRTIO_MMIO_DRIVER_FEATURES,
        VIRTIO_MMIO_DRIVER_FEATURES_SEL, VIRTIO_MMIO_GUEST_PAGE_SIZE, VIRTIO_MMIO_QUEUE_SEL,
        VIRTIO_MMIO_QUEUE_NUM_MAX, VIRTIO_MMIO_QUEUE_NUM, VIRTIO_MMIO_QUEUE_ALIGN,
        VIRTIO_MMIO_QUEUE_PFN, VIRTIO_MMIO_QUEUE_READY, VIRTIO_MMIO_QUEUE_NOTIFY,
        VIRTIO_MMIO_INTERRUPT_STATUS, VIRTIO_MMIO_INTERRUPT_ACK, VIRTIO_MMIO_STATUS,
        VIRTIO_MMIO_QUEUE_DESC_LOW, VIRTIO_MMIO_QUEUE_DESC_HIGH, VIRTIO_MMIO_QUEUE_AVAIL_LOW,
        VIRTIO_MMIO_QUEUE_AVAIL_HIGH, VIRTIO_MMIO_QUEUE_USED_LOW, VIRTIO_MMIO_QUEUE_USED_HIGH,
        VIRTIO_MMIO_SHM_LEN_LOW, VIRTIO_MMIO_SHM_LEN_HIGH, VIRTIO_MMIO_CONFIG_GENERATION,
        VIRTIO_MMIO_CONFIG,
    );
}
#[allow(clippy::wildcard_imports)] // the offsets are the register names
use off::*;

/// QEMU's vendor id for its virtio-mmio transports (`"QEMU"`).
pub const QEMU_VENDOR_ID: u32 = 0x554d_4551;

impl VirtioModel {
    fn mmio_version(&self) -> u32 {
        match self.cfg.transport {
            TransportKind::Mmio { version } => version,
            _ => 2,
        }
    }

    pub(crate) fn mmio_reg_read(&mut self, offset: usize, width: Width) -> u64 {
        if offset >= VIRTIO_MMIO_CONFIG {
            let img = self.device_config_image();
            return Self::read_bytes_image(&img, offset - VIRTIO_MMIO_CONFIG, width);
        }
        if width != Width::W32 {
            self.mmio_bad_width += 1;
            return 0;
        }
        let v1 = self.mmio_version() == 1;
        let sel = self.queue_select as usize;
        let sel_ok = sel < self.queues.len();
        let q = self.queues.get(sel);
        let v: u32 = match offset {
            VIRTIO_MMIO_MAGIC_VALUE => MAGIC,
            VIRTIO_MMIO_VERSION => self.mmio_version(),
            VIRTIO_MMIO_DEVICE_ID => u32::from(self.cfg.backend.device_type_id()),
            VIRTIO_MMIO_VENDOR_ID => QEMU_VENDOR_ID,
            VIRTIO_MMIO_DEVICE_FEATURES => {
                if self.dev_feat_sel < 2 {
                    (self.cfg.device_features.0 >> (32 * self.dev_feat_sel)) as u32
                } else {
                    0
                }
            }
            VIRTIO_MMIO_QUEUE_NUM_MAX => {
                if sel_ok {
                    u32::from(self.cfg.queue_size)
                } else {
                    0
                }
            }
            VIRTIO_MMIO_QUEUE_PFN if v1 => q.map_or(0, |q| (q.info.desc >> 12) as u32),
            VIRTIO_MMIO_QUEUE_READY if !v1 => q.is_some_and(|q| q.info.enabled).into(),
            VIRTIO_MMIO_INTERRUPT_STATUS => u32::from(self.isr),
            VIRTIO_MMIO_STATUS => u32::from(self.status),
            VIRTIO_MMIO_QUEUE_DESC_LOW if !v1 => q.map_or(0, |q| q.info.desc as u32),
            VIRTIO_MMIO_QUEUE_DESC_HIGH if !v1 => q.map_or(0, |q| (q.info.desc >> 32) as u32),
            VIRTIO_MMIO_QUEUE_AVAIL_LOW if !v1 => q.map_or(0, |q| q.info.driver as u32),
            VIRTIO_MMIO_QUEUE_AVAIL_HIGH if !v1 => q.map_or(0, |q| (q.info.driver >> 32) as u32),
            VIRTIO_MMIO_QUEUE_USED_LOW if !v1 => q.map_or(0, |q| q.info.device as u32),
            VIRTIO_MMIO_QUEUE_USED_HIGH if !v1 => q.map_or(0, |q| (q.info.device >> 32) as u32),
            VIRTIO_MMIO_SHM_LEN_LOW | VIRTIO_MMIO_SHM_LEN_HIGH => u32::MAX, // no shared memory regions
            VIRTIO_MMIO_CONFIG_GENERATION if !v1 => {
                if self.generation_storm > 0 {
                    self.generation_storm -= 1;
                    self.generation = self.generation.wrapping_add(1);
                }
                u32::from(self.generation)
            }
            _ => 0,
        };
        u64::from(v)
    }

    pub(crate) fn mmio_reg_write(
        &mut self,
        bus: &mut Bus,
        offset: usize,
        width: Width,
        value: u64,
    ) {
        if offset >= VIRTIO_MMIO_CONFIG {
            self.device_config_write(offset - VIRTIO_MMIO_CONFIG, width, value);
            return;
        }
        if width != Width::W32 {
            self.mmio_bad_width += 1;
            return;
        }
        let v1 = self.mmio_version() == 1;
        let value = value as u32;
        let sel = self.queue_select as usize;
        let sel_ok = sel < self.queues.len();
        match offset {
            VIRTIO_MMIO_DEVICE_FEATURES_SEL => self.dev_feat_sel = value,
            VIRTIO_MMIO_DRIVER_FEATURES => {
                if self.drv_feat_sel < 2 {
                    let shift = 32 * self.drv_feat_sel;
                    self.driver_features = (self.driver_features & !(0xffff_ffffu64 << shift))
                        | (u64::from(value) << shift);
                }
            }
            VIRTIO_MMIO_DRIVER_FEATURES_SEL => self.drv_feat_sel = value,
            VIRTIO_MMIO_GUEST_PAGE_SIZE if v1 => self.mmio_guest_page_size = value,
            VIRTIO_MMIO_QUEUE_SEL => self.queue_select = value as u16,
            VIRTIO_MMIO_QUEUE_NUM if sel_ok => {
                let v = value as u16;
                if v != 0 && v.is_power_of_two() && v <= self.cfg.queue_size {
                    self.queues[sel].info.size = v;
                }
            }
            VIRTIO_MMIO_QUEUE_ALIGN if v1 && sel_ok => self.mmio_queue_align = value,
            VIRTIO_MMIO_QUEUE_PFN if v1 && sel_ok => {
                let q = &mut self.queues[sel];
                if value == 0 {
                    q.info.enabled = false;
                    q.info.desc = 0;
                } else {
                    let desc = u64::from(value) * u64::from(self.mmio_guest_page_size.max(1));
                    let l = SplitLayout::new(q.info.size, self.mmio_queue_align.max(4) as usize);
                    q.info.desc = desc;
                    q.info.driver = desc + l.avail as u64;
                    q.info.device = desc + l.used as u64;
                    q.info.enabled = true;
                    q.info.vector = MSI_NO_VECTOR;
                    q.last_avail_idx = 0;
                    q.used_idx = 0;
                    q.in_flight.clear();
                }
            }
            VIRTIO_MMIO_QUEUE_READY if !v1 && sel_ok => {
                let on = value & 1 != 0;
                let q = &mut self.queues[sel];
                q.info.enabled = on;
                if on {
                    q.last_avail_idx = 0;
                    q.used_idx = 0;
                    q.avail_idx = 0;
                    q.avail_wrap = true;
                    q.used_pos = 0;
                    q.used_wrap = true;
                    q.in_flight.clear();
                }
            }
            VIRTIO_MMIO_QUEUE_NOTIFY => {
                // With NOTIFICATION_DATA the low 16 bits are the index.
                self.notify(bus, value as u16);
            }
            VIRTIO_MMIO_INTERRUPT_ACK => self.isr &= !(value as u8),
            VIRTIO_MMIO_STATUS => {
                let was_live = self.live();
                self.set_status(value as u8);
                if !was_live && self.live() {
                    self.init_suppression(bus);
                    self.process_all(bus);
                }
            }
            VIRTIO_MMIO_QUEUE_DESC_LOW if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.desc = (q.desc & !0xffff_ffff) | u64::from(value);
            }
            VIRTIO_MMIO_QUEUE_DESC_HIGH if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.desc = (q.desc & 0xffff_ffff) | (u64::from(value) << 32);
            }
            VIRTIO_MMIO_QUEUE_AVAIL_LOW if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.driver = (q.driver & !0xffff_ffff) | u64::from(value);
            }
            VIRTIO_MMIO_QUEUE_AVAIL_HIGH if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.driver = (q.driver & 0xffff_ffff) | (u64::from(value) << 32);
            }
            VIRTIO_MMIO_QUEUE_USED_LOW if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.device = (q.device & !0xffff_ffff) | u64::from(value);
            }
            VIRTIO_MMIO_QUEUE_USED_HIGH if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.device = (q.device & 0xffff_ffff) | (u64::from(value) << 32);
            }
            _ => {}
        }
    }
}
