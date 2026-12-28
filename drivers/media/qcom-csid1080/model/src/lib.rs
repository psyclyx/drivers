//! CSID 10.8.0 model: resets, packet filters, register update, the staged
//! interrupt tree and split timestamps. It decodes the path registers by
//! itself, so a wrong driver word shows as a wrong or missing stream.

use core::time::Duration;
use csi2::PacketId;
use hw::{Instant, Reg};
use qcom_csid1080::{Path, Variant, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated aperture, large enough for either variant.
pub const SIZE: usize = 0x5e80;

/// One frame of packets of one kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// Channel and type.
    pub packet: PacketId,
    /// Samples per line.
    pub width: u16,
    /// Lines.
    pub height: u16,
    /// Start and end in timestamp ticks.
    pub ticks: [u64; 2],
}

/// What a path forwarded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Forwarded {
    /// The path.
    pub path: Path,
    /// Samples per line after the crop.
    pub width: u32,
    /// Lines after the crop.
    pub height: u32,
    /// Bits per decoded sample, zero for raw payload.
    pub bits: u8,
    /// CSI-2 packing kept.
    pub packed: bool,
    /// Samples sit at the top of their container.
    pub high: bool,
}

/// Decoder.
pub struct Csid1080Model {
    presence: Presence,
    variant: Variant,
    regs: Vec<u32>,
    reset: Option<(Instant, u32)>,
    delay: Duration,
    stuck: bool,
    /// Paths whose settings wait for a frame boundary, as update bits.
    pending: u32,
    updates: u32,
}
impl Csid1080Model {
    /// Reset state, resets take `delay`.
    #[must_use]
    pub fn new(variant: Variant, version: u32, delay: Duration) -> Self {
        let mut regs = vec![0; SIZE / 4];
        regs[0] = version;
        Self {
            presence: Presence::new(SIZE),
            variant,
            regs,
            reset: None,
            delay,
            stuck: false,
            pending: 0,
            updates: 0,
        }
    }
    /// Disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Resets never finish.
    pub fn stick(&mut self, stuck: bool) {
        self.stuck = stuck;
    }
    /// Any register.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs[reg.offset / 4]
    }
    /// Register updates applied so far.
    #[must_use]
    pub const fn updates(&self) -> u32 {
        self.updates
    }
    fn set(&mut self, off: usize, bits: u32) {
        self.regs[off / 4] |= bits;
    }

    /// The write masters finished these groups.
    pub fn buffers_done(&mut self, groups: u32) {
        self.set(r::DONE_STATUS.offset, groups);
    }
    /// Raise receiver status bits.
    pub fn receiver(&mut self, bits: u32) {
        self.set(r::RX_STATUS.offset, bits);
        if bits & r::RX_CRC_ERROR != 0 {
            self.regs[r::RX_CRC.offset / 4] += 1;
        }
    }
    /// Raise status bits of a path.
    pub fn path_status(&mut self, p: Path, bits: u32) {
        if let Some(row) = self.variant.row(p) {
            self.set(row.irq, bits);
        }
    }
    /// Raise second summary bits.
    pub fn vote_error(&mut self, bits: u32) {
        self.set(r::TOP2_STATUS.offset, bits);
    }

    fn matches(&self, base: usize, id: PacketId) -> Option<u8> {
        let at = |off: usize| self.regs[(base + off) / 4];
        let (cfg0, t0, t1) = (at(0x80), at(0x90), at(0x84));
        let (vc, dt) = (u32::from(id.vc()), u32::from(id.dt().bits()));
        let bits = |f: u32| [6, 8, 10, 12, 14, 16, 20].get(f as usize & 15).copied();
        if (cfg0 >> 22) & 0x1f == vc && (cfg0 >> 16) & 0x3f == dt {
            return bits(cfg0 >> 12);
        }
        if t0 & 1 != 0 && (t0 >> 2) & 0x1f == vc && (t0 >> 7) & 0x3f == dt {
            return bits(t0 >> 16);
        }
        for (at, f) in [(8, t1), (16, t1 >> 4)] {
            if t1 != 0 && (cfg0 >> 22) & 0x1f == vc && (t1 >> at) & 0x3f == dt {
                return bits(f);
            }
        }
        None
    }

    /// Run a frame through the decoder and list what came out.
    pub fn frame(&mut self, f: Frame) -> Vec<Forwarded> {
        let mut out = Vec::new();
        if self.word(r::RX_CFG0) == 0 || !self.presence.is_present() {
            return out;
        }
        self.regs[r::RX_PACKETS.offset / 4] += u32::from(f.height) + 2;
        for path in Path::ALL {
            let Some(row) = self.variant.row(path) else {
                continue;
            };
            let at = |s: &Self, off: usize| s.regs[(row.base + off) / 4];
            if at(self, 0x80) >> 31 == 0 || at(self, 0x88) & 1 == 0 {
                continue;
            }
            let Some(bits) = self.matches(row.base, f.packet) else {
                continue;
            };
            let raw = path.is_raw();
            let cfg1 = if raw { at(self, 0x94) } else { 0 };
            let span = |on: bool, reg: usize, len: u16| {
                if !on {
                    return u32::from(len);
                }
                let v = at(self, reg);
                (v >> 16).min(u32::from(len) - 1) + 1 - (v & 0xffff)
            };
            out.push(Forwarded {
                path,
                width: span(cfg1 & 1 << 7 != 0, 0xdc, f.width),
                height: span(cfg1 & 1 << 8 != 0, 0xe0, f.height),
                bits,
                packed: raw && cfg1 & 1 << 15 != 0,
                high: raw && cfg1 & 1 << 11 != 0,
            });
            let first = if raw { 0x124 } else { 0x0e0 };
            for (n, t) in f.ticks.into_iter().enumerate() {
                let base = (row.base + first + 0x10 * n) / 4;
                self.regs[base + 2] = self.regs[base];
                self.regs[base + 3] = self.regs[base + 1];
                self.regs[base] = t as u32;
                self.regs[base + 1] = (t >> 32) as u32;
            }
            let mut status = r::SOF | r::EPOCH0 | r::EOF;
            if self.pending & row.update != 0 {
                self.pending &= !row.update;
                self.updates += 1;
                status |= r::RUP_DONE;
            }
            self.set(row.irq, status);
        }
        if out.is_empty() {
            self.receiver(r::RX_UNMAPPED);
        }
        out
    }

    /// The summary shows a leaf while its enabled bits are pending.
    fn top(&self) -> u32 {
        let live = |s: Reg<u32>, m: Reg<u32>| self.word(s) & self.word(m) != 0;
        let mut top = self.word(r::TOP_STATUS);
        if live(r::TOP2_STATUS, r::TOP2_MASK) {
            top |= r::TOP_TOP2;
        }
        if live(r::RX_STATUS, r::RX_MASK) {
            top |= r::TOP_RX;
        }
        if live(r::DONE_STATUS, r::DONE_MASK) {
            top |= r::TOP_DONE;
        }
        for row in Path::ALL.into_iter().filter_map(|p| self.variant.row(p)) {
            if live(row.irq(0), row.irq(1)) {
                top |= row.top;
            }
        }
        top
    }

    fn acknowledge(&mut self) {
        let mut pairs = vec![
            (r::TOP_STATUS, r::TOP_CLEAR),
            (r::TOP2_STATUS, r::TOP2_CLEAR),
            (r::RX_STATUS, r::RX_CLEAR),
            (r::RX2_STATUS, r::RX2_CLEAR),
            (r::DONE_STATUS, r::DONE_CLEAR),
        ];
        pairs.extend(
            Path::ALL
                .into_iter()
                .filter_map(|p| self.variant.row(p))
                .map(|row| (row.irq(0), row.irq(2))),
        );
        for (status, clear) in pairs {
            let bits = core::mem::take(&mut self.regs[clear.offset / 4]);
            self.regs[status.offset / 4] &= !bits;
        }
    }

    fn finish(&mut self, cmd: u32) {
        let whole = self.word(r::RESET_CFG) & r::RESET_ALL != 0;
        if cmd & r::RESET_SOFTWARE != 0 && whole {
            let keep = [r::HW_VERSION, r::TOP_MASK].map(|reg| (reg, self.word(reg)));
            self.regs.fill(0);
            for (reg, v) in keep {
                self.regs[reg.offset / 4] = v;
            }
        } else {
            for row in Path::ALL.into_iter().filter_map(|p| self.variant.row(p)) {
                self.regs[row.reg(r::CTRL).offset / 4] = 0;
            }
        }
        self.pending = 0;
        self.set(r::TOP_STATUS.offset, r::RESET_DONE);
    }
}
impl DwordRegs for Csid1080Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if off == r::TOP_STATUS.offset {
            return self.top();
        }
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let status = [
            r::HW_VERSION,
            r::TOP_STATUS,
            r::TOP2_STATUS,
            r::RX_STATUS,
            r::RX2_STATUS,
            r::DONE_STATUS,
        ];
        if status.iter().any(|reg| reg.offset == off) {
            return;
        }
        self.regs[off / 4] = v;
        if off == r::IRQ_CMD.offset && v & 1 != 0 {
            self.acknowledge();
        } else if off == r::RUP_AUP_CMD.offset && v & 1 != 0 {
            self.pending |= self.word(r::RUP_CMD);
        } else if off == r::RESET_CMD.offset {
            if v & r::RESET_IRQ != 0 {
                for reg in [r::TOP_STATUS, r::RX_STATUS, r::DONE_STATUS] {
                    self.regs[reg.offset / 4] = 0;
                }
            } else if v != 0 && !self.stuck {
                self.reset = Some((cx.now() + self.delay, v));
            }
        }
    }
}
impl Device for Csid1080Model {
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
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let (at, cmd) = self.reset?;
        if !self.presence.is_present() {
            return None;
        }
        if cx.now() < at {
            return Some(at);
        }
        self.reset = None;
        self.finish(cmd);
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.top() & self.word(r::TOP_MASK) != 0
    }
}
