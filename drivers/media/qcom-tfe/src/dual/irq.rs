//! One completion owner with two independent error sources. Linux
//! `cam_tfe_bus_start_comp_grp` and `cam_tfe_bus_get_last_consumed_addr`.
use super::{Controller, Side, ctrl::Identity};
use crate::arena::Arena;
use crate::frame::grain;
use crate::{Events, Fault, Frame, Invalid, Outputs, Result, Wait, irq};
use hw::{Diag, Mmio, Sleep, wait};

/// Both frontends sampled under a common master group mask. Each side
/// preserves its own removal and error status, even if its peer fails.
#[derive(Debug)]
pub struct Irq {
    owner: Identity,
    left: Result<irq::Irq>,
    right: Result<irq::Irq>,
}

impl Irq {
    fn claim(self, owner: Identity) -> Result<(Result<irq::Irq>, Result<irq::Irq>)> {
        if self.owner != owner {
            return Err(Invalid::Frame.into());
        }
        Ok((checked(self.left), checked(self.right)))
    }
    fn sample(owner: Identity, left: &impl Mmio, right: &impl Mmio) -> Self {
        let left = irq::take(left, owner.outputs);
        let right = irq::take(right, Outputs::NONE).and_then(|mut status| {
            // The slave masks its own composite-done IRQ. A master done
            // bit selects the address status register on both frontends.
            let groups = left.as_ref().map_or(0, irq::Irq::groups);
            status.bus[0] = (status.bus[0] & !0xff00) | (u32::from(groups) << 8);
            if groups != 0 && !status.fatal() {
                irq::addresses(right, owner.outputs, &mut status)?;
            }
            Ok(status)
        });
        Self { owner, left, right }
    }
    /// Snapshot including any removal error for one side. Slave status
    /// carries the effective group mask from the primary.
    pub const fn side(&self, side: Side) -> Result<irq::Irq> {
        match side {
            Side::Left => self.left,
            Side::Right => self.right,
        }
    }
    /// Nothing latched and no failure on either side.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.left.is_ok_and(|i| i.is_empty()) && self.right.is_ok_and(|i| i.is_empty())
    }
}

/// Acknowledge both apertures from one serialized interrupt handler.
#[derive(Debug, Clone)]
pub struct IrqHandle<L, R> {
    owner: Identity,
    left: L,
    right: R,
}
impl<L: Mmio, R: Mmio> IrqHandle<L, R> {
    /// Take both latches and last-consumed addresses without sleeping.
    /// Forward every nonempty snapshot, including removal, to the owner.
    #[inline]
    #[must_use]
    pub fn take_irq(&self) -> Irq {
        Irq::sample(self.owner, &self.left, &self.right)
    }
}

#[inline]
pub(super) fn synchronized(left: u32, right: u32, offsets: [usize; 2]) -> bool {
    match (
        (left as usize).checked_sub(offsets[0]),
        (right as usize).checked_sub(offsets[1]),
    ) {
        (Some(a), Some(b)) => a == b,
        _ => false,
    }
}

fn checked(status: Result<irq::Irq>) -> Result<irq::Irq> {
    let irq = status?;
    irq.check()?;
    Ok(irq)
}

impl<L: Mmio, R: Mmio, D: Arena> Controller<L, R, D> {
    /// Acquire a new handle after every successful start or recovery.
    /// Serialize both physical IRQs against the same handle.
    pub fn irq_handle(&self) -> Result<IrqHandle<L, R>>
    where
        L: Clone,
        R: Clone,
    {
        self.ready()?;
        Ok(IrqHandle {
            owner: self.identity(),
            left: self.left.regs.clone(),
            right: self.right.regs.clone(),
        })
    }
    #[inline]
    fn verify(&self, left: &irq::Irq, right: &irq::Irq) -> Result<()> {
        for p in self.left.layout.planes() {
            let Some(a) = left.consumed(p.port) else {
                continue;
            };
            let b = right.consumed(p.port).ok_or(Invalid::Pair)?;
            let other = self.right.layout.plane(p.port).ok_or(Invalid::Pair)?;
            let first = [self.left.first(p), self.right.first(other)];
            if !synchronized(grain(a), grain(b), first.map(|n| n as usize)) {
                return Err(Fault::Skew {
                    wm: p.port.wm() as u8,
                    left: a,
                    right: b,
                }
                .into());
            }
        }
        Ok(())
    }
    /// Check both error channels and validate the two consumed addresses
    /// of every signaled client before retiring anything. Any disagreement
    /// quarantines both sides until a reset.
    #[inline]
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), snapshot: Irq) -> Result<Events> {
        self.ready()?;
        let (left, right) = match snapshot.claim(self.identity())? {
            (Ok(l), Ok(r)) => (l, r),
            (l, r) => {
                return Err(self.fault(
                    h,
                    l.err().unwrap_or_else(|| Fault::Peer.into()),
                    r.err().unwrap_or_else(|| Fault::Peer.into()),
                ));
            }
        };
        self.verify(&left, &right)
            .map_err(|e| self.fault(h, e, e))?;
        self.left.on_irq(h, left).map_err(|e| self.right.fail(h, e))
    }
    /// Acknowledge and process both sources on the owner.
    #[inline]
    pub fn poll(&mut self, h: &(impl Diag + ?Sized)) -> Result<Events> {
        self.ready()?;
        self.on_irq(
            h,
            Irq::sample(self.identity(), &self.left.regs, &self.right.regs),
        )
    }
    /// Bound a paired frame wait by the primary's watchdog. A timeout or
    /// cancelled future preserves all outstanding buffers.
    pub async fn wait(&mut self, h: &(impl Sleep + Diag + ?Sized), f: Frame) -> Result<()> {
        if self.pending(f)?.is_empty() {
            return Ok(());
        }
        wait::until(h, Wait::Frame, self.left.cfg.timeouts.frame, || match self
            .poll(h)
            .and_then(|_| self.pending(f))
        {
            Ok(remaining) if !remaining.is_empty() => None,
            Ok(_) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await?
    }
}
