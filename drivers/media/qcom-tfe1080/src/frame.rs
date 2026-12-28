//! Frame slots: who owns which plane, and how a finished address retires it.

use crate::irq::read;
use crate::regs as r;
use crate::wire::{Plane, Port, Ports, frame_words};
use crate::{Controller, Fault, Invalid, Result, State};
use cdm::{Builder, Command};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Reg, Segment};

/// A leased frame slot. Only the issuing controller can use it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    serial: u64,
    base: u64,
    tag: u8,
    ports: Ports,
}
impl Frame {
    /// Counts up with every submit.
    #[must_use]
    pub const fn sequence(self) -> u64 {
        self.serial
    }
    /// The slot.
    #[must_use]
    pub const fn tag(self) -> u8 {
        self.tag
    }
    /// The outputs written together.
    #[must_use]
    pub const fn ports(self) -> Ports {
        self.ports
    }
}

/// Serial zero marks a free slot.
#[derive(Debug, Default, Clone, Copy)]
struct Lease {
    serial: u64,
    pending: Ports,
}

#[derive(Debug, Default)]
pub(crate) struct Frames {
    leases: [Lease; 8],
    serial: u64,
}
impl Frames {
    /// Forget every lease; serials stay unique.
    pub(crate) fn reset(&mut self) {
        self.leases = [Lease::default(); 8];
    }
}

/// Frames whose last plane finished, bit n for slot n.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Finished(pub u8);
impl Finished {
    /// The frame is complete.
    #[must_use]
    pub const fn has(self, f: Frame) -> bool {
        self.0 & 1 << f.tag != 0
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    fn bus(&self, tag: u8, p: Plane) -> u64 {
        self.base + (usize::from(tag) * self.layout.slot + p.offset) as u64
    }
    fn at(&self, f: Frame, p: Plane) -> usize {
        usize::from(f.tag) * self.layout.slot + p.offset
    }

    fn reserve(&mut self, ports: Ports) -> Result<Frame> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if ports.is_empty() || !self.layout.ports().contains(ports) {
            return Err(Invalid::Ports(ports.0).into());
        }
        let slots = usize::from(self.cfg.slots);
        let leases = &mut self.frames.leases[..slots];
        // An output holds the frame it writes and the one it takes next.
        let deep = Port::ALL
            .into_iter()
            .any(|p| ports.has(p) && leases.iter().filter(|l| l.pending.has(p)).count() >= 2);
        let tag = leases.iter().position(|l| l.serial == 0);
        let (Some(tag), false) = (tag, deep) else {
            return Err(Invalid::Full.into());
        };
        self.frames.serial += 1;
        leases[tag] = Lease {
            serial: self.frames.serial,
            pending: ports,
        };
        Ok(Frame {
            serial: self.frames.serial,
            base: self.base,
            tag: tag as u8,
            ports,
        })
    }

    /// Visit the register writes of a frame.
    fn words(&self, f: Frame, mut write: impl FnMut(Reg<u32>, u32)) {
        let v = self.cfg.variant;
        let banked = self
            .layout
            .planes()
            .any(|p| f.ports.has(p.port) && p.row.contexts);
        if banked {
            write(v.at(r::CONTEXT), u32::from(self.cfg.context));
        }
        for p in self.layout.planes().filter(|p| f.ports.has(p.port)) {
            for (reg, value) in frame_words(v, p, self.bus(f.tag, p)) {
                write(reg, value);
            }
        }
    }

    fn publish<B: Barrier + ?Sized>(&self, b: &B, f: Frame) {
        for p in self.layout.planes().filter(|p| f.ports.has(p.port)) {
            self.buf
                .sync_for_device(self.at(f, p), p.words.bytes as usize);
        }
        b.fence(Fence::DmaWrite);
    }

    /// Queue a frame on `ports`. The front end writes it once the decoder
    /// applied a register update that includes the addresses.
    #[inline]
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, ports: Ports) -> Result<Frame> {
        let f = self.reserve(ports)?;
        self.publish(b, f);
        self.words(f, |reg, v| self.regs.write(reg, v));
        Ok(f)
    }

    /// Queue a frame through a camera command list. `base` is the front
    /// end's byte offset in the camera register space.
    ///
    /// `dispatch` must fail only when it published nothing; the slot is then
    /// free again. The dispatcher's own completion says nothing about the
    /// frame.
    pub fn submit_cdm<B: Barrier + ?Sized, T, E>(
        &mut self,
        b: &B,
        ports: Ports,
        base: u32,
        words: &mut [u32],
        dispatch: impl FnOnce(&[u32]) -> core::result::Result<T, E>,
    ) -> Result<core::result::Result<(Frame, T), E>> {
        if base >= 1 << 24 {
            return Err(Invalid::Commands.into());
        }
        let f = self.reserve(ports)?;
        let mut pairs = [[0; 2]; 1 + 7 * 17];
        let mut len = 0;
        self.words(f, |reg, v| {
            pairs[len] = [reg.offset as u32, v];
            len += 1;
        });
        let mut out = Builder::new(words);
        let built = out.extend(&[Command::Base(base), Command::Random(&pairs[..len])]);
        if built.is_err() {
            self.frames.leases[usize::from(f.tag)] = Lease::default();
            return Err(Invalid::Commands.into());
        }
        self.publish(b, f);
        Ok(match dispatch(out.finish()) {
            Ok(t) => Ok((f, t)),
            Err(e) => {
                self.frames.leases[usize::from(f.tag)] = Lease::default();
                Err(e)
            }
        })
    }

    /// Take the decoder's buffer-done word, read the address each finished
    /// write master reports and retire that frame with everything older on
    /// the same output.
    // linux: cam_vfe_bus_ver3_out_done_top_half_util()
    #[inline]
    pub fn on_done(&mut self, done: u32) -> Result<Finished> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let mut finished = Finished::default();
        let v = self.cfg.variant;
        for p in Port::ALL {
            let Some(p) = self.layout.plane(p) else {
                continue;
            };
            let waits = self.frames.leases.iter().any(|l| l.pending.has(p.port));
            if done & p.row.done == 0 || !waits {
                continue;
            }
            if p.row.contexts {
                // Read back from the context that finished.
                let context = u32::from(self.cfg.context);
                self.regs.write(v.at(r::CONTEXT), context << 5 | context);
            }
            let addr = read(&self.regs, v.wm(p.row.wm, r::WM_DONE_ADDR))
                .inspect_err(|_| self.state = State::Gone)?;
            finished.0 |= self.retire(p, addr)?.0;
        }
        Ok(finished)
    }

    fn retire(&mut self, p: Plane, addr: u32) -> Result<Finished> {
        // The register holds the address over 256. A group shares its done
        // bit, so a master may still show the frame before, or nothing.
        let slot = (0..self.cfg.slots).find(|t| (self.bus(*t, p) >> 8) as u32 == addr);
        let Some(slot) = slot else {
            if addr == 0 {
                return Ok(Finished::default());
            }
            return Err(Fault::Address { wm: p.row.wm, addr }.into());
        };
        let lease = self.frames.leases[usize::from(slot)];
        let mut finished = Finished::default();
        if !lease.pending.has(p.port) {
            return Ok(finished);
        }
        for (i, l) in self.frames.leases.iter_mut().enumerate() {
            if l.serial <= lease.serial && l.pending.has(p.port) {
                l.pending = l.pending.without(p.port);
                if l.pending.is_empty() {
                    finished.0 |= 1 << i;
                }
            }
        }
        Ok(finished)
    }

    fn lease(&self, f: Frame) -> Result<Lease> {
        let l = self.frames.leases[usize::from(f.tag & 7)];
        if f.base != self.base || l.serial != f.serial || f.serial == 0 {
            return Err(Invalid::Frame.into());
        }
        Ok(l)
    }
    /// Outputs the hardware still owns.
    pub fn pending(&self, f: Frame) -> Result<Ports> {
        Ok(self.lease(f)?.pending)
    }
    /// Give a finished slot back.
    pub fn release(&mut self, f: Frame) -> Result<()> {
        if !self.lease(f)?.pending.is_empty() {
            return Err(Invalid::Busy.into());
        }
        self.frames.leases[usize::from(f.tag)] = Lease::default();
        Ok(())
    }

    fn owned(&self, f: Frame, port: Port) -> Result<Plane> {
        let l = self.lease(f)?;
        let p = self.layout.plane(port).filter(|_| f.ports.has(port));
        let p = p.ok_or(Invalid::Ports(port.flag().0))?;
        if l.pending.has(port) {
            return Err(Invalid::Busy.into());
        }
        Ok(p)
    }
    /// Where a finished plane lies, for a device that reads it next.
    pub fn plane(&self, f: Frame, port: Port) -> Result<Segment> {
        let p = self.owned(f, port)?;
        Ok(Segment::new(BusAddr(self.bus(f.tag, p)), p.words.bytes))
    }
    /// Copy from a finished plane.
    pub fn read<B: Barrier + ?Sized>(
        &self,
        b: &B,
        f: Frame,
        port: Port,
        offset: usize,
        dst: &mut [u8],
    ) -> Result<()> {
        let p = self.owned(f, port)?;
        let end = offset.checked_add(dst.len());
        if end.is_none_or(|end| end > p.words.bytes as usize) {
            return Err(Invalid::Size.into());
        }
        let at = self.at(f, p) + offset;
        b.fence(Fence::DmaRead);
        self.buf.sync_for_cpu(at, dst.len());
        self.buf.read_bytes(at, dst);
        Ok(())
    }
}
