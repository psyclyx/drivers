//! The virtio-mmio register block of the model (versions 1 and 2), the way
//! QEMU's `hw/virtio/virtio-mmio.c` implements it: every register is
//! 32 bits and a narrower access to the register area is a guest error
//! (counted, ignored); the device configuration from `0x100` takes any
//! width.

use pure_sim::{Bus, Width};
use pure_virtio::mmio::{MAGIC, regs};
use pure_virtio::pci::MSI_NO_VECTOR;
use pure_virtio::ring::layout::SplitLayout;

use crate::{TransportKind, VirtioModel};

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
        if offset >= regs::CONFIG {
            let img = self.device_config_image();
            return Self::read_bytes_image(&img, offset - regs::CONFIG, width);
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
            0x000 => MAGIC,
            0x004 => self.mmio_version(),
            0x008 => u32::from(self.cfg.backend.device_type_id()),
            0x00c => QEMU_VENDOR_ID,
            0x010 => {
                if self.dev_feat_sel < 2 {
                    (self.cfg.device_features.0 >> (32 * self.dev_feat_sel)) as u32
                } else {
                    0
                }
            }
            0x034 => {
                if sel_ok {
                    u32::from(self.cfg.queue_size)
                } else {
                    0
                }
            }
            0x040 if v1 => q.map_or(0, |q| (q.info.desc >> 12) as u32),
            0x044 if !v1 => q.is_some_and(|q| q.info.enabled).into(),
            0x060 => u32::from(self.isr),
            0x070 => u32::from(self.status),
            0x080 if !v1 => q.map_or(0, |q| q.info.desc as u32),
            0x084 if !v1 => q.map_or(0, |q| (q.info.desc >> 32) as u32),
            0x090 if !v1 => q.map_or(0, |q| q.info.driver as u32),
            0x094 if !v1 => q.map_or(0, |q| (q.info.driver >> 32) as u32),
            0x0a0 if !v1 => q.map_or(0, |q| q.info.device as u32),
            0x0a4 if !v1 => q.map_or(0, |q| (q.info.device >> 32) as u32),
            0x0b0 | 0x0b4 => u32::MAX, // no shared memory regions
            0x0fc if !v1 => {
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
        if offset >= regs::CONFIG {
            self.device_config_write(offset - regs::CONFIG, width, value);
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
            0x014 => self.dev_feat_sel = value,
            0x020 => {
                if self.drv_feat_sel < 2 {
                    let shift = 32 * self.drv_feat_sel;
                    self.driver_features = (self.driver_features & !(0xffff_ffffu64 << shift))
                        | (u64::from(value) << shift);
                }
            }
            0x024 => self.drv_feat_sel = value,
            0x028 if v1 => self.mmio_guest_page_size = value,
            0x030 => self.queue_select = value as u16,
            0x038 if sel_ok => {
                let v = value as u16;
                if v != 0 && v.is_power_of_two() && v <= self.cfg.queue_size {
                    self.queues[sel].info.size = v;
                }
            }
            0x03c if v1 && sel_ok => self.mmio_queue_align = value,
            0x040 if v1 && sel_ok => {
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
            0x044 if !v1 && sel_ok => {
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
            0x050 => {
                // With NOTIFICATION_DATA the low 16 bits are the index.
                self.notify(bus, value as u16);
            }
            0x064 => self.isr &= !(value as u8),
            0x070 => {
                let was_live = self.live();
                self.set_status(value as u8);
                if !was_live && self.live() {
                    self.init_suppression(bus);
                    self.process_all(bus);
                }
            }
            0x080 if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.desc = (q.desc & !0xffff_ffff) | u64::from(value);
            }
            0x084 if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.desc = (q.desc & 0xffff_ffff) | (u64::from(value) << 32);
            }
            0x090 if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.driver = (q.driver & !0xffff_ffff) | u64::from(value);
            }
            0x094 if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.driver = (q.driver & 0xffff_ffff) | (u64::from(value) << 32);
            }
            0x0a0 if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.device = (q.device & !0xffff_ffff) | u64::from(value);
            }
            0x0a4 if !v1 && sel_ok => {
                let q = &mut self.queues[sel].info;
                q.device = (q.device & 0xffff_ffff) | (u64::from(value) << 32);
            }
            _ => {}
        }
    }
}
