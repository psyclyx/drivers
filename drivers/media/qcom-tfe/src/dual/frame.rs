//! Shared writeback leases and paired dispatch. Linux
//! `cam_tfe_bus_update_wm`, `cam_isp_add_reg_update`.
use super::{Controller, Side};
use crate::arena::Arena;
use crate::{Frame, Invalid, Outputs, Paths, Port, Result};
use cdm::Builder;
use hw::{Barrier, Mmio, Segment, dma::View};

impl<L: Mmio, R: Mmio, D: Arena> Controller<L, R, D> {
    /// Held leases including completed frames retained by the client.
    #[must_use]
    pub fn held(&self) -> u8 {
        self.left.held()
    }

    #[inline]
    fn publish(&mut self, b: &(impl Barrier + ?Sized), f: Frame) -> Result<()> {
        self.left.frames.reserve(f)?;
        // Pixel stripes share a whole plane. Only the secondary statistics
        // need additional cache maintenance before the common DMA fence.
        for p in self.right.layout.planes().filter(|p| p.port.statistics()) {
            self.left.publish_plane(p, self.right.offset(f.tag(), p));
        }
        self.left.publish(b, f);
        Ok(())
    }
    /// Queue one capture, arming the externally synchronized peer first.
    #[inline]
    pub fn submit(&mut self, b: &(impl Barrier + ?Sized)) -> Result<Frame> {
        self.ready()?;
        let (frame, update) = self.left.next(Paths::CAMIF)?;
        self.publish(b, frame)?;
        self.right
            .updates(frame, update, |reg, v| self.right.regs.write(reg, v));
        self.left
            .updates(frame, update, |reg, v| self.left.regs.write(reg, v));
        Ok(frame)
    }
    /// Issue both stripe programs in one command list. Camera-relative
    /// bases and IQ programs are supplied in left, right order. Validate
    /// the whole batch before reserving the frame. Return `Err` from
    /// `dispatch` only if the entire list was rejected before publication.
    /// Retain the frame after successful dispatch until *both* TFEs retire.
    #[inline]
    pub fn submit_cdm<T, E>(
        &mut self,
        b: &(impl Barrier + ?Sized),
        base: [u32; 2],
        params: [&[[u32; 2]]; 2],
        words: &mut [u32],
        dispatch: impl FnOnce(&[u32]) -> core::result::Result<T, E>,
    ) -> Result<core::result::Result<(Frame, T), E>> {
        self.ready()?;
        if base[0].abs_diff(base[1]) < 0x5000 {
            return Err(Invalid::Commands.into());
        }
        let (frame, update) = self.left.next(Paths::CAMIF)?;
        let mut out = Builder::new(words);
        self.right
            .append(frame, update, base[1], params[1], &mut out)?;
        self.left
            .append(frame, update, base[0], params[0], &mut out)?;
        self.publish(b, frame)?;
        Ok(match dispatch(out.finish()) {
            Ok(ticket) => Ok((frame, ticket)),
            Err(e) => {
                self.left.frames.release(frame.tag());
                Err(e)
            }
        })
    }
    /// Outstanding outputs. A port retires only after a matching pair
    /// of last-consumed addresses at a composite interrupt.
    #[inline]
    pub fn pending(&self, f: Frame) -> Result<Outputs> {
        self.ready()?;
        self.left.pending(f)
    }
    fn owned(&self, f: Frame, port: Port, side: Side) -> Result<(Port, usize, u32)> {
        self.ready()?;
        let primary = self.left.owned(f, port)?;
        if port.statistics() && side == Side::Right {
            let p = self.right.layout.plane(port).ok_or(Invalid::Port)?;
            Ok((port, self.right.offset(f.tag(), p), p.geometry.bytes))
        } else {
            Ok(primary)
        }
    }
    /// Synchronize one completed allocation. `side` selects the statistics
    /// buffer. Image outputs return the same full-width plane for either
    /// side. Keep the lease until every consumer is finished.
    #[inline]
    pub fn plane(
        &self,
        b: &(impl Barrier + ?Sized),
        f: Frame,
        port: Port,
        side: Side,
    ) -> Result<Segment> {
        Ok(self.left.plane_at(b, self.owned(f, port, side)?))
    }
    /// Lend one complete device-only image as protected downstream input.
    /// Both stripes share this window. Confirm downstream quiescence
    /// before ending the loan.
    pub fn protected_view(
        &mut self,
        b: &(impl Barrier + ?Sized),
        f: Frame,
        port: Port,
    ) -> Result<hw::dma::memory::Protected<&Self>> {
        if !self.left.layout.protected(port) {
            return Err(Invalid::Protection.into());
        }
        let span = self.plane(b, f, port, Side::Left)?;
        Ok(hw::dma::memory::Protected::new(self, span))
    }
    /// Borrow a CPU-mapped shared image or one side's statistics as a
    /// contiguous DMA buffer. End all downstream accesses before dropping
    /// the view, including after a transfer timeout.
    #[inline]
    pub fn view(
        &mut self,
        b: &(impl Barrier + ?Sized),
        f: Frame,
        port: Port,
        side: Side,
    ) -> Result<View<'_, D::Mapped>> {
        let range = self.owned(f, port, side)?;
        self.left.view_at(b, range)
    }
    /// Copy part of a CPU-mapped shared image or one side's statistics.
    /// Exclude uninitialized stride padding and unused capacity.
    #[inline]
    pub fn read(
        &self,
        b: &(impl Barrier + ?Sized),
        f: Frame,
        port: Port,
        side: Side,
        offset: usize,
        dst: &mut [u8],
    ) -> Result<()> {
        self.left
            .read_at(b, self.owned(f, port, side)?, offset, dst)
    }
    /// Release all outputs after both sides and downstream users are done.
    pub fn release(&mut self, f: Frame) -> Result<()> {
        self.ready()?;
        self.left.release(f)
    }
}
