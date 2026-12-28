//! Write master model of the TFE 1080 and VFE lite 108x: double-buffered
//! addresses, line and frame writes with a stride, size checks and the
//! violation interrupt. Packing is the caller's: [`Tfe1080Model::write`]
//! takes the bytes of each line as they should lie in memory.

use hw::{BusAddr, Instant};
use qcom_tfe1080::{Port, Variant, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated aperture, large enough for either variant.
pub const SIZE: usize = 0x2_0000;

/// What became of an image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// In memory; hand these bits to the decoder's buffer-done word.
    Done(u32),
    /// The write master is off or has no address. The image is lost.
    Dropped,
    /// The image had another size. Nothing is reported as done.
    Mismatch,
}

#[derive(Debug, Default, Clone, Copy)]
struct Shadow {
    addr: u64,
    armed: bool,
}

/// Front end.
pub struct Tfe1080Model {
    presence: Presence,
    variant: Variant,
    regs: Vec<u32>,
    /// Addresses in use, by write master.
    active: [Shadow; 28],
}
impl Tfe1080Model {
    /// Reset state.
    #[must_use]
    pub fn new(variant: Variant, version: u32) -> Self {
        let mut regs = vec![0; SIZE / 4];
        regs[variant.top().version.offset / 4] = version;
        Self {
            presence: Presence::new(SIZE),
            variant,
            regs,
            active: [Shadow::default(); 28],
        }
    }
    /// Disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Any register.
    #[must_use]
    pub fn word(&self, reg: hw::Reg<u32>) -> u32 {
        self.regs[reg.offset / 4]
    }
    fn wm(&self, n: u8, reg: hw::Reg<u32>) -> u32 {
        self.word(self.variant.wm(n, reg))
    }
    fn raise(&mut self, bits: u32, reg: hw::Reg<u32>, wm: u32) {
        let v = self.variant;
        self.regs[v.at(r::BUS_STATUS).offset / 4] |= bits;
        self.regs[v.at(reg).offset / 4] = wm;
    }
    /// Raise a bus error for a set of write masters.
    pub fn overrun(&mut self, masters: u32) {
        self.raise(r::BUS_CCIF, r::CCIF_VIOLATION, masters);
    }
    /// Refuse the setup of a write master for these reasons.
    pub fn refuse(&mut self, wm: u8, reasons: u32) {
        self.raise(r::BUS_CONSTRAINT, r::SIZE_VIOLATION, 0);
        self.regs[self.variant.wm(wm, r::WM_DEBUG_STATUS).offset / 4] = reasons;
    }
    /// Raise a pixel pipeline violation.
    pub fn violate(&mut self, bits: u32) {
        self.regs[self.variant.top().irq[0].offset / 4] |= bits;
    }

    /// The decoder applied a register update with the addresses.
    pub fn take_over(&mut self) {
        for n in 0..28u8 {
            let addr = u64::from(self.wm(n, r::WM_ADDR)) << 8
                | u64::from(self.wm(n, r::WM_ADDR_LOW) & 0xff);
            self.active[usize::from(n)] = Shadow {
                addr,
                armed: self.wm(n, r::WM_CFG) & 1 != 0,
            };
        }
    }

    /// One image arrives at an output. `lines` are its bytes line by line; a
    /// blob is one line.
    pub fn write(&mut self, cx: &mut Ctx, port: Port, lines: &[&[u8]]) -> Outcome {
        let Some(row) = self.variant.row(port) else {
            return Outcome::Dropped;
        };
        let wm = row.wm;
        let shadow = self.active[usize::from(wm)];
        let cfg = self.wm(wm, r::WM_CFG);
        if !shadow.armed || cfg & 1 == 0 || shadow.addr == 0 || !self.presence.is_present() {
            return Outcome::Dropped;
        }
        let size = self.wm(wm, r::WM_SIZE);
        let stride = u64::from(self.wm(wm, r::WM_STRIDE));
        // The increment is in units of 256 bytes and rounds down, as in
        // Linux `cam_vfe_bus_ver3_config_wm` with 36-bit addresses.
        let room = u64::from(self.wm(wm, r::WM_INCREMENT)) << 8;
        let framed = cfg >> 16 & 3 == 1;
        // Bytes a line of the programmed width takes in each format.
        let width = u64::from(size & 0xffff);
        let line = match self.wm(wm, r::WM_PACKER) & 0x1f {
            0 => width * 16,
            12 => width * 5 / 4,
            13 => width * 3 / 2,
            14 => width * 7 / 4,
            _ => width * 2,
        };
        let fits = if framed {
            lines.len() == 1
        } else {
            lines.len() as u32 == size >> 16
                && lines
                    .iter()
                    .all(|l| l.len() as u64 <= line && l.len() as u64 + 32 > line)
        };
        if !fits {
            self.raise(r::BUS_SIZE, r::SIZE_VIOLATION, 1 << wm);
            return Outcome::Mismatch;
        }
        for (n, bytes) in lines.iter().enumerate() {
            let at = if framed { 0 } else { n as u64 * stride };
            assert!(
                at + bytes.len() as u64 <= room + 256,
                "write past the frame"
            );
            if cx.try_write(BusAddr(shadow.addr + at), bytes).is_err() {
                return Outcome::Dropped;
            }
        }
        let done = self.variant.wm(wm, r::WM_DONE_ADDR);
        self.regs[done.offset / 4] = (shadow.addr >> 8) as u32;
        Outcome::Done(row.done & row.done.wrapping_neg())
    }

    fn top(&self) -> u32 {
        let v = self.variant;
        let bus = self.word(v.at(r::BUS_STATUS)) & self.word(v.at(r::BUS_MASK));
        self.word(v.top().irq[0]) | u32::from(bus != 0)
    }
}
impl DwordRegs for Tfe1080Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if off == self.variant.top().irq[0].offset {
            return self.top();
        }
        self.regs[off / 4]
    }
    fn write_dword(&mut self, _: &mut Ctx, off: usize, v: u32) {
        let top = self.variant.top();
        let bus = |reg| self.variant.at(reg).offset;
        let fixed = [
            top.version.offset,
            top.irq[0].offset,
            bus(r::BUS_STATUS),
            bus(r::CCIF_VIOLATION),
            bus(r::SIZE_VIOLATION),
        ];
        if fixed.contains(&off) {
            return;
        }
        self.regs[off / 4] = v;
        for (cmd, clear, status) in [
            (top.irq[3].offset, top.irq[2].offset, top.irq[0].offset),
            (bus(r::BUS_IRQ_CMD), bus(r::BUS_CLEAR), bus(r::BUS_STATUS)),
        ] {
            if off == cmd && v & 1 != 0 {
                let bits = core::mem::take(&mut self.regs[clear / 4]);
                self.regs[status / 4] &= !bits;
            }
        }
    }
}
impl Device for Tfe1080Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, _: &mut Ctx) -> Option<Instant> {
        None
    }
    fn irq_asserted(&self) -> bool {
        let mask = self.word(self.variant.top().irq[1]);
        self.presence.is_present() && self.top() & mask != 0
    }
}
