//! A trace NoC: control register, flush and generated packets.
#![forbid(unsafe_code)]
use coresight_trace_noc::{
    Layout,
    regs::{CTRL, FLUSH_DONE, FLUSH_REQUEST, FREQVAL, PORT_ENABLE, SYNCR, XLD},
};
use hw::AmbaId;
use sim::{Ctx, Device, Presence, Width};

/// A frequency packet as it leaves the link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    /// Trace ID.
    pub id: u8,
    /// Reported frequency.
    pub frequency: u32,
    /// Whether it carries a time stamp.
    pub time: bool,
}
/// Registers and state of one NoC.
pub struct Model {
    presence: Presence,
    layout: Layout,
    id: AmbaId,
    regs: [u32; 9],
    /// Control bits that are stuck at zero.
    pub stuck: u32,
    /// Flushes started.
    pub flushes: usize,
    /// Packets sent.
    pub packets: Vec<Packet>,
}
impl Model {
    /// Control fields as in `layout`, everything else zero.
    pub const fn new(layout: Layout) -> Self {
        Self {
            presence: Presence::new(4096),
            layout,
            id: AmbaId(0x000f_0c00),
            regs: [0; 9],
            stuck: 0,
            flushes: 0,
            packets: Vec::new(),
        }
    }
    /// Report another identity.
    #[must_use]
    pub const fn with_id(mut self, id: AmbaId) -> Self {
        self.id = id;
        self
    }
    /// Remove the component.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Lose all registers.
    pub fn power_loss(&mut self) {
        self.regs = [0; 9];
    }
    /// Current value of a register.
    pub fn word(&self, r: hw::Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    /// Change a register behind the driver.
    pub fn set(&mut self, r: hw::Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    /// Whether trace gets through.
    pub fn passes(&self) -> bool {
        self.word(CTRL) & PORT_ENABLE != 0
    }
    /// The flush reaches the end of the link.
    pub fn finish_flush(&mut self) {
        self.regs[CTRL.offset / 4] |= FLUSH_DONE;
    }
    fn control(&mut self, v: u32) {
        let request = self.layout.frequency_request();
        let mut v = v & !self.stuck;
        if v & FLUSH_REQUEST != 0 {
            self.flushes += 1;
            v &= !FLUSH_DONE;
        }
        if v & request != 0 {
            self.packets.push(Packet {
                id: self.word(XLD) as u8,
                frequency: self.word(FREQVAL),
                time: v & self.layout.frequency_type() != 0,
            });
        }
        // Request bits stay readable, the less friendly case for the driver.
        self.regs[CTRL.offset / 4] = v;
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence.guard(o, w).unwrap_or_else(|| match o {
            0xfe0..0xff0 => u64::from(self.id.0 >> ((o - 0xfe0) * 2) & 0xff),
            0xff0..0x1000 => u64::from(0xb105_900d_u32 >> ((o - 0xff0) * 2) & 0xff),
            _ => u64::from(self.regs.get(o / 4).copied().unwrap_or(0)),
        })
    }
    fn mmio_write(&mut self, _: &mut Ctx, o: usize, w: Width, v: u64) {
        if !self.presence.accepts(o, w) {
            return;
        }
        let v = v as u32;
        if o == CTRL.offset {
            self.control(v);
        } else if [XLD.offset, FREQVAL.offset, SYNCR.offset].contains(&o) {
            self.regs[o / 4] = v;
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
