//! Bounded double buffering, consumption and arena ownership.
//!
//! Linux `cam_tfe_bus_update_wm` builds register pairs and
//! `cam_tfe_top_get_reg_update` emits the update strobe. Mainline
//! `vfe_queue_buffer_v2` limits each active path to two hardware buffers.
//! Other frame leases can remain with the caller for processing.
use crate::arena::{Arena, Bases};
use crate::{
    Controller, Fault, Invalid, Layout, Outputs, Paths, Plane, Port, Result, regs as r, tuning,
};
use cdm::{Builder, Command};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Reg, Segment, TagSet, dma::View};

/// Exclusive frame lease. Only the issuing controller can interpret it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    serial: u64,
    arena: Bases,
    tag: u8,
    outputs: Outputs,
}
impl Frame {
    /// Software sequence, stable across tag reuse.
    #[must_use]
    pub const fn sequence(self) -> u64 {
        self.serial
    }
    /// Frame arena slot.
    #[must_use]
    pub const fn tag(self) -> u8 {
        self.tag
    }
    /// Outputs captured together.
    #[must_use]
    pub const fn outputs(self) -> Outputs {
        self.outputs
    }
}

#[derive(Debug, Default, Clone, Copy)]
struct Lease {
    serial: u64,
    pending: Outputs,
}
pub(crate) struct Frames {
    tags: TagSet<u8>,
    leases: [Lease; 8],
    serial: u64,
}
impl Frames {
    pub(crate) fn new(slots: u8) -> Self {
        Self {
            tags: TagSet::with_count(u32::from(slots)),
            leases: [Lease::default(); 8],
            serial: 0,
        }
    }
    pub(crate) fn reset(&mut self) {
        self.tags.release_mask(u8::MAX);
        self.leases = [Lease::default(); 8];
    }
    pub(crate) fn reserve(&mut self, f: Frame) -> Result<()> {
        if !self.tags.reserve_tag(f.tag) {
            return Err(Invalid::Full.into());
        }
        self.serial = f.serial;
        self.leases[f.tag as usize] = Lease {
            serial: f.serial,
            pending: f.outputs,
        };
        Ok(())
    }
    pub(crate) fn release(&mut self, tag: u8) {
        self.tags.release(tag);
        self.leases[tag as usize] = Lease::default();
    }
    #[inline]
    fn depth(&self, p: Port) -> u8 {
        self.leases
            .iter()
            .filter(|l| l.pending.contains(p.flag()))
            .count() as u8
    }
}

/// As much of an address as the hardware reports.
#[inline]
pub(crate) const fn grain(addr: u32) -> u32 {
    addr - addr % Layout::GRAIN as u32
}

impl<M: Mmio, D> Controller<M, D> {
    /// No write master has a pending frame. Completed CPU-owned leases
    /// need not have been released yet.
    #[must_use]
    #[inline]
    pub fn idle(&self) -> bool {
        self.frames.leases.iter().all(|l| l.pending.is_empty())
    }
    /// Software leases currently held, including completed frames.
    #[must_use]
    #[inline]
    pub fn held(&self) -> u8 {
        self.frames.tags.len() as u8
    }
    /// Number of submitted frames awaiting this port, at most two.
    #[must_use]
    #[inline]
    pub fn outstanding(&self, p: Port) -> u8 {
        self.frames.depth(p)
    }

    #[inline]
    pub(crate) fn next(&self, paths: Paths) -> Result<(Frame, u32)> {
        self.ready()?;
        let (outputs, update) = self.layout.selection(paths)?;
        if self.frames.tags.is_full()
            || self
                .layout
                .planes()
                .any(|p| outputs.contains(p.port.flag()) && self.frames.depth(p.port) >= 2)
        {
            return Err(Invalid::Full.into());
        }
        let serial = self
            .frames
            .serial
            .checked_add(1)
            .ok_or(Invalid::Exhausted)?;
        Ok((
            Frame {
                serial,
                arena: self.base,
                tag: self.frames.tags.free().trailing_zeros() as u8,
                outputs,
            },
            update,
        ))
    }
    #[inline]
    pub(crate) fn offset(&self, tag: u8, p: Plane) -> usize {
        tag as usize * self.layout.stride(p.port) + p.offset
    }
    #[inline]
    pub(crate) fn updates(&self, f: Frame, update: u32, mut write: impl FnMut(Reg<u32>, u32)) {
        for p in self.layout.planes() {
            let port = p.port;
            if f.outputs.contains(port.flag()) {
                let g = p.geometry;
                let address = self.base.at(port) + self.offset(f.tag, p) as u32;
                write(port.reg(r::WM_IMAGE_CFG_0), g.size);
                write(port.reg(r::WM_IMAGE_CFG_1), g.start);
                write(port.reg(r::WM_IMAGE_CFG_2), g.stride);
                write(port.reg(r::WM_IMAGE_ADDR), address);
                write(port.reg(r::WM_FRAME_INCR), g.bytes);
                write(port.reg(r::WM_CFG), g.config);
            }
        }
        write(r::REG_UPDATE_CMD, update);
    }
    #[inline]
    pub(crate) fn append(
        &self,
        f: Frame,
        update: u32,
        base: u32,
        params: &[[u32; 2]],
        out: &mut Builder<'_>,
    ) -> Result<()> {
        if base > 0x00ff_b000 {
            return Err(Invalid::Commands.into());
        }
        tuning::validate(params)?;
        // Three geometry registers, address, increment and enable per
        // client, then one register update for the whole selection.
        let mut pairs = [[0; 2]; 6 * 10 + 1];
        let mut len = 0;
        self.updates(f, update, |reg, v| {
            pairs[len] = [reg.offset as u32, v];
            len += 1;
        });
        let list = Command::Random(&pairs[..len]);
        if params.is_empty() {
            out.extend(&[Command::Base(base), list])
        } else {
            out.extend(&[Command::Base(base), Command::Random(params), list])
        }
        .map_err(|_| Invalid::Commands.into())
    }
    #[inline]
    fn lease(&self, f: Frame) -> Result<Lease> {
        self.ready()?;
        let lease = self.frames.leases[f.tag as usize];
        if f.arena != self.base || lease.serial != f.serial {
            return Err(Invalid::Frame.into());
        }
        Ok(lease)
    }
    /// Which outputs are still owned by hardware.
    #[inline]
    pub fn pending(&self, f: Frame) -> Result<Outputs> {
        Ok(self.lease(f)?.pending)
    }
    /// All requested planes are available.
    #[inline]
    pub fn completed(&self, f: Frame) -> Result<bool> {
        Ok(self.pending(f)?.is_empty())
    }

    /// What the hardware reports for this plane of the first slot.
    #[inline]
    pub(crate) fn first(&self, p: Plane) -> u32 {
        grain(self.base.at(p.port) + p.offset as u32)
    }
    /// Mark the last consumed address and any coalesced predecessors.
    /// The status belongs to this write master only, and says no more than
    /// which [`Layout::GRAIN`] the buffer began in.
    #[inline]
    pub(crate) fn retire(&mut self, p: Plane, addr: u32) -> Result<u8> {
        let fault = Fault::Address {
            wm: p.port.wm() as u8,
            addr,
        };
        let first = self.first(p);
        let relative = grain(addr).checked_sub(first).ok_or(fault)? as usize;
        let stride = self.layout.stride(p.port);
        if !relative.is_multiple_of(stride) || relative / stride >= usize::from(self.cfg.slots) {
            return Err(fault.into());
        }
        let lease = self.frames.leases[relative / stride];
        let flag = p.port.flag();
        if !lease.pending.contains(flag) {
            return Err(fault.into());
        }
        let mut ready = 0;
        for (i, older) in self.frames.leases.iter_mut().enumerate() {
            if older.serial <= lease.serial && older.pending.contains(flag) {
                older.pending = older.pending.without(flag);
                if older.pending.is_empty() {
                    ready |= 1 << i;
                }
            }
        }
        Ok(ready)
    }
    #[inline]
    pub(crate) fn owned(&self, f: Frame, port: Port) -> Result<(Port, usize, u32)> {
        let lease = self.lease(f)?;
        if !f.outputs.contains(port.flag()) {
            return Err(Invalid::Port.into());
        }
        if lease.pending.contains(port.flag()) {
            return Err(Invalid::Busy.into());
        }
        let p = self.layout.plane(port).ok_or(Invalid::Port)?;
        Ok((port, self.offset(f.tag, p), p.geometry.bytes))
    }
    /// Recycle a fully completed lease. End any external access first.
    #[inline]
    pub fn release(&mut self, f: Frame) -> Result<()> {
        if !self.completed(f)? {
            return Err(Invalid::Busy.into());
        }
        self.frames.release(f.tag);
        Ok(())
    }
}

impl<M: Mmio, D: Arena> Controller<M, D> {
    #[inline]
    fn cpu_mapping(&self, port: Port) -> Option<&D::Mapped> {
        if self.layout.protected(port) {
            None
        } else {
            self.arena.mapped()
        }
    }
    #[inline]
    pub(crate) fn publish_plane(&self, p: Plane, at: usize) {
        if let Some(d) = self.cpu_mapping(p.port) {
            d.sync_for_device(at, p.geometry.bytes as usize);
        }
    }
    #[inline]
    pub(crate) fn publish<B: Barrier + ?Sized>(&self, b: &B, f: Frame) {
        for p in self.layout.planes() {
            if f.outputs.contains(p.port.flag()) {
                self.publish_plane(p, self.offset(f.tag, p));
            }
        }
        b.fence(Fence::DmaWrite);
    }
    /// Queue one frame via direct MMIO. A request includes every output
    /// on its selected inputs. Serialize with any dispatcher updates.
    #[inline]
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, paths: Paths) -> Result<Frame> {
        let (f, update) = self.next(paths)?;
        self.frames.reserve(f)?;
        self.publish(b, f);
        self.updates(f, update, |reg, v| self.regs.write(reg, v));
        Ok(f)
    }
    /// Submit via an external camera dispatcher. `base` is the camera-
    /// relative TFE byte offset. Optional IQ parameters are programmed
    /// before the address registers and the final update strobe.
    ///
    /// The dispatch callback must return `Err` only if no command was
    /// published. That releases the provisional lease. On success, retain
    /// ownership until a **TFE** completion, even when the dispatcher
    /// already executed the command list.
    #[inline]
    pub fn submit_cdm<B: Barrier + ?Sized, T, E>(
        &mut self,
        b: &B,
        paths: Paths,
        base: u32,
        params: &[[u32; 2]],
        words: &mut [u32],
        dispatch: impl FnOnce(&[u32]) -> core::result::Result<T, E>,
    ) -> Result<core::result::Result<(Frame, T), E>> {
        let (f, update) = self.next(paths)?;
        if !params.is_empty() && !paths.contains(Paths::CAMIF) {
            return Err(Invalid::Paths.into());
        }
        let mut out = Builder::new(words);
        self.append(f, update, base, params, &mut out)?;
        self.frames.reserve(f)?;
        self.publish(b, f);
        Ok(match dispatch(out.finish()) {
            Ok(t) => Ok((f, t)),
            Err(e) => {
                self.frames.release(f.tag);
                Err(e)
            }
        })
    }

    /// Synchronize an entire completed plane for a zero-copy consumer.
    /// Keep the frame leased through all accesses to the returned range.
    #[inline]
    pub fn plane<B: Barrier + ?Sized>(&self, b: &B, f: Frame, port: Port) -> Result<Segment> {
        Ok(self.plane_at(b, self.owned(f, port)?))
    }
    #[inline]
    pub(crate) fn plane_at(
        &self,
        b: &(impl Barrier + ?Sized),
        (port, at, bytes): (Port, usize, u32),
    ) -> Segment {
        b.fence(Fence::DmaRead);
        if let Some(d) = self.cpu_mapping(port) {
            d.sync_for_cpu(at, bytes as usize);
        }
        Segment::new(BusAddr(u64::from(self.base.at(port)) + at as u64), bytes)
    }
    /// Borrow a completed device-only image as downstream DMA input.
    /// Stop the consumer before ending the borrow, including on timeout.
    /// The physical window must be authorized for both devices.
    pub fn protected_view(
        &mut self,
        b: &(impl Barrier + ?Sized),
        f: Frame,
        port: Port,
    ) -> Result<hw::dma::memory::Protected<&Self>> {
        if !self.layout.protected(port) {
            return Err(Invalid::Protection.into());
        }
        let span = self.plane(b, f, port)?;
        Ok(hw::dma::memory::Protected::new(self, span))
    }
    /// Lend a completed CPU-mapped plane to a downstream DMA buffer owner without
    /// copying it. This borrows the arena until the view is dropped.
    /// Quiesce the consumer first, including on failure or cancellation.
    #[inline]
    pub fn view(
        &mut self,
        b: &(impl Barrier + ?Sized),
        f: Frame,
        port: Port,
    ) -> Result<View<'_, D::Mapped>> {
        let range = self.owned(f, port)?;
        self.view_at(b, range)
    }
    #[inline]
    pub(crate) fn view_at(
        &mut self,
        b: &(impl Barrier + ?Sized),
        (port, at, bytes): (Port, usize, u32),
    ) -> Result<View<'_, D::Mapped>> {
        if self.layout.protected(port) {
            return Err(Invalid::Protection.into());
        }
        let mapped = self.arena.mapped_mut().ok_or(Invalid::Protection)?;
        let view = View::new(mapped, at, bytes as usize).ok_or(Invalid::Buffer)?;
        b.fence(Fence::DmaRead);
        view.sync_for_cpu(0, bytes as usize);
        Ok(view)
    }
    /// Copy a range from a completed CPU-mapped plane. Includes row padding if
    /// requested. For variable-length statistics read only valid bytes.
    #[inline]
    pub fn read<B: Barrier + ?Sized>(
        &self,
        b: &B,
        f: Frame,
        port: Port,
        offset: usize,
        dst: &mut [u8],
    ) -> Result<()> {
        self.read_at(b, self.owned(f, port)?, offset, dst)
    }
    #[inline]
    pub(crate) fn read_at(
        &self,
        b: &(impl Barrier + ?Sized),
        (port, at, bytes): (Port, usize, u32),
        offset: usize,
        dst: &mut [u8],
    ) -> Result<()> {
        if offset
            .checked_add(dst.len())
            .is_none_or(|end| end > bytes as usize)
        {
            return Err(Invalid::Buffer.into());
        }
        let d = self.cpu_mapping(port).ok_or(Invalid::Protection)?;
        b.fence(Fence::DmaRead);
        d.sync_for_cpu(at + offset, dst.len());
        d.read_bytes(at + offset, dst);
        Ok(())
    }
}
