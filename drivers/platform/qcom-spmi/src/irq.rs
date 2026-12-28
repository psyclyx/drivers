//! Split the arbiter PIC hard IRQ from PMIC-side SPMI transactions.
use crate::{
    Controller, Error, Fault, Invalid, Result,
    ctrl::read,
    regs::qpnp,
    regs::{ACC_ENABLE, IRQ_CLEAR, IRQ_STATUS, OWNER_ACC_STATUS},
    wire::{self, Layout},
};
use gpio::Trigger;
use hw::{Diag, Mmio, Sleep};
use spmi::Peripheral;

/// One registered interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Source {
    /// SPMI page.
    pub page: Peripheral,
    /// Peripheral bit, zero to seven.
    pub bit: u8,
}
impl Source {
    fn mask(self) -> Result<u8> {
        1u8.checked_shl(self.bit.into())
            .ok_or(Error::Invalid(Invalid::Irq))
    }
}
/// The arbiter has acknowledged this source. The worker must clear
/// its peripheral latch after servicing the underlying cause.
#[derive(Debug, PartialEq, Eq)]
#[must_use = "clear the PMIC latch in the worker"]
pub struct Irq {
    src: Source,
    generation: u64,
}
impl Irq {
    /// Source that fired.
    pub const fn source(&self) -> Source {
        self.src
    }
}
impl<M: Mmio, const C: usize> Controller<M, C> {
    // Serialize topology changes with the parent interrupt. A registration
    // left in this state by a failed operation blocks teardown and cannot
    // be published, even if the final enable actually reached the PMIC.
    fn begin(&mut self, src: Source) -> Result<(u16, u8)> {
        let mask = src.mask()?;
        let apid = self.route(src.page, true, true)?;
        self.generation = self
            .generation
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::State))?;
        self.reserved[usize::from(apid)] |= mask;
        self.armed[usize::from(apid)] &= !mask;
        Ok((apid, mask))
    }
    async fn mask_line(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        page: Peripheral,
        mask: u8,
    ) -> Result<()> {
        page.write(self, h, qpnp::EN_CLR, &[mask]).await?;
        if page.byte(self, h, qpnp::EN_SET).await? & mask != 0 {
            return Err(Error::Device(Fault::IrqConfig));
        }
        Ok(())
    }
    /// Mask before changing polarity. Clear the latch and unmask in one
    /// extended write. linux: qpnpint_irq_domain_activate, qpnpint_irq_unmask.
    /// Synchronize the parent and drain all queued events before changing
    /// registrations. On error or cancellation drain any outstanding
    /// command, then disable the source before reusing it.
    pub async fn enable(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        src: Source,
        trigger: Trigger,
    ) -> Result<()> {
        let (apid, mask) = self.begin(src)?;
        let page = src.page;
        self.mask_line(h, page, mask).await?;
        let mut old = [0; 3];
        page.read(self, h, qpnp::SET_TYPE, &mut old).await?;
        let requested = wire::sense(old, src.bit, trigger);
        page.write(self, h, qpnp::SET_TYPE, &requested).await?;
        page.read(self, h, qpnp::SET_TYPE, &mut old).await?;
        if old != requested {
            return Err(Error::Device(Fault::IrqConfig));
        }
        let m = self.pic_window(apid);
        m.write(IRQ_CLEAR, u32::from(mask));
        m.write(ACC_ENABLE, 1);
        if read(&m, ACC_ENABLE)? & 1 == 0 {
            return Err(Error::Device(Fault::IrqConfig));
        }
        page.write(self, h, qpnp::LATCHED_CLR, &[mask, mask])
            .await?;
        if page.byte(self, h, qpnp::EN_SET).await? & mask == 0 {
            return Err(Error::Device(Fault::IrqConfig));
        }
        self.armed[usize::from(apid)] |= mask;
        Ok(())
    }
    /// Mask and clear only this source. Leave the shared APID enabled.
    /// Synchronize the parent as for [`Self::enable`]. Retry after draining
    /// a cancelled command, even if the line had not yet been enabled.
    pub async fn disable(&mut self, h: &(impl Sleep + Diag + ?Sized), src: Source) -> Result<()> {
        let (apid, mask) = self.begin(src)?;
        self.mask_line(h, src.page, mask).await?;
        self.pic_window(apid).write(IRQ_CLEAR, mask.into());
        src.page.write(self, h, qpnp::LATCHED_CLR, &[mask]).await?;
        self.reserved[usize::from(apid)] &= !mask;
        Ok(())
    }
    /// Clear a latched PMIC interrupt in the bus worker. After a timeout
    /// or cancellation, [`Self::recover`] completes the same clear. A
    /// terminal bus error leaves the line reserved for explicit disable.
    pub async fn on_irq(&mut self, h: &(impl Sleep + Diag + ?Sized), event: Irq) -> Result<()> {
        if event.generation != self.generation {
            return Err(Error::Invalid(Invalid::State));
        }
        let src = event.src;
        let apid = self.check_irq(src)?;
        let mask = src.mask()?;
        self.armed[usize::from(apid)] &= !mask;
        self.ack = Some((apid, mask));
        src.page.write(self, h, qpnp::LATCHED_CLR, &[mask]).await
    }
    fn check_irq(&self, src: Source) -> Result<u16> {
        let apid = self.route(src.page, true, true)?;
        if self.armed[usize::from(apid)] & src.mask()? == 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(apid)
    }
    /// Obtain the read/ack view for one enabled source. Discard all handles
    /// before the next registration change.
    pub fn irq_handle(&self, src: Source) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        let apid = self.check_irq(src)?;
        let mut one = Pic::empty(self);
        one.push(self.base + apid, src.page, src.mask()?)?;
        Ok(IrqHandle(one))
    }
    /// Snapshot all enabled sources for the parent handler. Choose `N`
    /// for the maximum number of peripheral pages, up to eight lines each.
    /// This does no MMIO. Recreate the view after every registration change.
    pub fn pic<const N: usize>(&self) -> Result<Pic<M, N>>
    where
        M: Clone,
    {
        self.ready()?;
        let mut pic = Pic::empty(self);
        for (i, entry) in self.routes[..usize::from(self.count)].iter().enumerate() {
            let mask = self.reserved[i];
            if mask != self.armed[i] {
                return Err(Error::Invalid(Invalid::State));
            }
            if mask != 0 {
                let page = entry.ok_or(Error::Invalid(Invalid::State))?.page;
                pic.push(self.base + i as u16, page, mask)?;
            }
        }
        Ok(pic)
    }
}
/// MMIO only. One acknowledger per line.
#[derive(Clone)]
pub struct IrqHandle<M>(Pic<M, 1>);
impl<M: Mmio> IrqHandle<M> {
    /// Test and acknowledge a single registered bit at the PIC.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        Ok(self.0.take_irq()?.next())
    }
}

#[derive(Clone, Copy)]
struct Route {
    apid: u16,
    page: Peripheral,
    mask: u8,
}
/// Read and acknowledge all registered lines on the chained PIC.
/// Own one handler per parent and mask the parent until the worker has
/// serviced every returned line. No SPMI transaction on this path.
#[derive(Clone)]
pub struct Pic<M, const N: usize> {
    chnls: M,
    intr: M,
    ee: u8,
    layout: Layout,
    base: u16,
    generation: u64,
    routes: [Option<Route>; N],
    len: usize,
}
impl<M: Mmio, const N: usize> Pic<M, N> {
    fn empty<const C: usize>(c: &Controller<M, C>) -> Self
    where
        M: Clone,
    {
        Self {
            chnls: c.regs.chnls.clone(),
            intr: c.regs.intr.clone(),
            ee: c.cfg.ee,
            layout: c.layout,
            base: c.base,
            generation: c.generation,
            routes: [None; N],
            len: 0,
        }
    }
    fn push(&mut self, apid: u16, page: Peripheral, mask: u8) -> Result<()> {
        let slot = self
            .routes
            .get_mut(self.len)
            .ok_or(Error::Invalid(Invalid::Capacity))?;
        *slot = Some(Route { apid, page, mask });
        self.len += 1;
        Ok(())
    }
    #[inline]
    fn window(&self, apid: u16) -> hw::Window<&M> {
        self.chnls.window(self.layout.offset(apid, self.ee, false))
    }
    /// Number of peripheral pages in this registration.
    #[must_use]
    pub const fn pages(&self) -> usize {
        self.len
    }

    /// Read each registered group's summary once. If no registered APID
    /// was reported, check the individual status words too. Some arbiters
    /// assert the parent before publishing a summary bit. Stage the complete
    /// result before clearing any PIC status, so a read error never consumes
    /// a partial batch. linux: pmic_arb_chained_irq, periph_interrupt.
    #[inline]
    pub fn take_irq(&self) -> Result<Batch<N>> {
        let mut listed = [false; N];
        let mut group = None;
        let mut reported = false;
        let routes = || self.routes[..self.len].iter().flatten();
        for (r, listed) in routes().zip(&mut listed) {
            let (index, select) = wire::bus_summary(r.apid, self.base);
            let status = match group {
                Some((i, status)) if i == index => status,
                // All 32 bits are valid here. ACC_ENABLE and IRQ_STATUS
                // have reserved bits and disambiguate surprise removal.
                _ => self.intr.read(
                    OWNER_ACC_STATUS
                        .at(index, 4)
                        .at(usize::from(self.ee), self.layout.summary_ee),
                ),
            };
            group = Some((index, status));
            *listed = status & select != 0;
            reported |= *listed;
        }
        let mut batch = Batch {
            pages: [None; N],
            index: 0,
            generation: self.generation,
        };
        let mut used = 0;
        for (r, listed) in routes().zip(listed) {
            if reported && !listed {
                continue;
            }
            let m = self.window(r.apid);
            if read(&m, ACC_ENABLE)? & 1 == 0 {
                continue;
            }
            let mask = read(&m, IRQ_STATUS)? as u8 & r.mask;
            if mask != 0 {
                batch.pages[used] = Some(Route { mask, ..*r });
                used += 1;
            }
        }
        for r in batch.pages[..used].iter().flatten() {
            self.window(r.apid).write(IRQ_CLEAR, u32::from(r.mask));
        }
        Ok(batch)
    }
}
/// Owned PIC acknowledgements in ascending APID then bit order.
#[must_use = "service each source and clear its PMIC latch"]
pub struct Batch<const N: usize> {
    pages: [Option<Route>; N],
    index: usize,
    generation: u64,
}
impl<const N: usize> Iterator for Batch<N> {
    type Item = Irq;
    #[inline]
    fn next(&mut self) -> Option<Irq> {
        let r = self.pages.get_mut(self.index)?.as_mut()?;
        let (bit, more) = wire::pop(r.mask)?;
        r.mask = more;
        self.index += usize::from(r.mask == 0);
        Some(Irq {
            src: Source { page: r.page, bit },
            generation: self.generation,
        })
    }
}
impl<const N: usize> core::iter::FusedIterator for Batch<N> {}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn batch_matches_linear_scan(masks in any::<[u8;5]>(),generation in any::<u64>()) {
            let mut batch=Batch::<5>{pages:[None;5],index:0,generation};
            let mut next=0;

            for (i,mask) in masks.into_iter().enumerate(){
                if mask==0{continue;}
                let page=Peripheral::new(1,i as u8).unwrap();
                batch.pages[next]=Some(Route{apid:i as u16,page,mask});
                next+=1;
            }
            for (i,mask) in masks.into_iter().enumerate(){
                let page=Peripheral::new(1,i as u8).unwrap();
                for bit in 0..8{
                    if mask & (1<<bit)!=0 {
                        let src=Source{page,bit};
                        prop_assert_eq!(batch.next(),Some(Irq{src,generation}));
                    }
                }
            }
            prop_assert!(batch.next().is_none());
            prop_assert!(batch.next().is_none());
        }
    }
}
