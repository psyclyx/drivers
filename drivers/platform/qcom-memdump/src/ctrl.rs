//! Publishing a validated crash area to IMEM and holding its secure
//! bridge until all users retire. linux: init_memory_dump, mem_dump_alloc.
use crate::{
    Error, Fault, Invalid, Record, Result, Slot,
    regs::{SIZE_HI, SIZE_LO, TABLE, WINDOW},
    wire,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Kind, Mmio, dma::View, lifecycle::enter};
use scm::memory::Region;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Private reservation.
    Attached,
    /// Table ready for configuration.
    Prepared,
    /// Bridge registration in progress or uncertain.
    Sharing,
    /// IMEM may hold the pointer or size.
    Publishing,
    /// Published table and held bridge.
    Running,
    /// Pointer withdrawn and bridge release pending.
    Retiring,
    /// Firmware and provider have retired access.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Prepared => Configured,
        Sharing => Handoff,
        Publishing => Handoff,
        Running => Running,
        Retiring => Handoff,
        Stopped => Stopped,
    }
}
/// One IMEM window and a caller-owned list of crash records.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Mapped bytes starting at the eight-byte IMEM pointer.
    pub imem_bytes: usize,
    /// Ordered output areas. Allocate [`wire::required`] bytes in total.
    pub records: &'a [Record<'a>],
}
/// An idempotent QTEE shared-memory request for this reservation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Exact physical range.
    pub region: Region,
    /// Establish or retire the host and firmware read/write lease.
    pub share: bool,
}

/// One V2 table. Retain the reservation across interruption or lost
/// responses until [`Self::stop`] succeeds or all peer access ends.
pub struct Controller<'a, M, D> {
    m: M,
    buf: D,
    records: &'a [Record<'a>],
    region: Region,
    state: State,
}
impl<'a, M: Mmio, D: DmaBuffer> Controller<'a, M, D> {
    /// Check geometry without accessing the device or changing memory.
    pub fn new(m: M, buf: D, cfg: Config<'a>) -> core::result::Result<Self, (Error, D)> {
        let validate = || -> Result<Region> {
            if cfg.imem_bytes < WINDOW {
                return Err(Invalid::Window.into());
            }
            let size = wire::required(cfg.records)?;
            if buf.len() != size {
                return Err(Invalid::Capacity.into());
            }
            let base = buf.bus_addr();
            wire::address(base, size)?;
            Ok(Region {
                base: base.0,
                size: size as u64,
            })
        };
        match validate() {
            Ok(region) => Ok(Self {
                m,
                buf,
                records: cfg.records,
                region,
                state: State::Attached,
            }),
            Err(e) => Err((e, buf)),
        }
    }
    /// Current ownership state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Exact shared-memory bridge range.
    pub const fn region(&self) -> Region {
        self.region
    }
    /// Locate an authorized output record by its table index.
    pub fn slot(&self, index: usize) -> Result<Slot<'a>> {
        wire::slot(self.records, self.buf.bus_addr(), index)
    }
    /// Borrow only the selected payload while private. Use this for
    /// prepopulated data or a CPU subsystem register capture plan.
    pub fn payload(&mut self, index: usize) -> Result<View<'_, D>> {
        if self.state != State::Prepared {
            return Err(Invalid::State.into());
        }
        let slot = self.slot(index)?;
        View::new(&mut self.buf, slot.offset, slot.payload.len as usize)
            .ok_or_else(|| Invalid::Size.into())
    }
    /// Clear the reservation and install the root, apps and record
    /// tables. Existing crash data must be consumed before this call.
    pub fn prepare(&mut self, h: &impl Diag) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.vacant()?;
        wire::prepare(&mut self.buf, self.records, self.region.size as usize);
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    fn pointer(&self) -> Result<u64> {
        match self.m.read(TABLE) {
            u64::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    fn size(&self) -> Result<u64> {
        let lo = self.m.read(SIZE_LO);
        let hi = self.m.read(SIZE_HI);
        if lo == u32::MAX || hi == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(u64::from(lo) | u64::from(hi) << 32)
    }
    fn vacant(&self) -> Result<()> {
        if self.pointer()? != 0 {
            return Err(Fault::Busy.into());
        }
        Ok(())
    }
    fn write_size(&self, n: u64) -> Result<()> {
        self.m.write(SIZE_LO, n as u32);
        self.m.write(SIZE_HI, (n >> 32) as u32);
        if self.size()? != n {
            return Err(Fault::Readback.into());
        }
        Ok(())
    }
    async fn share(
        &self,
        op: &mut impl AsyncFnMut(Request) -> core::result::Result<(), Kind>,
        share: bool,
    ) -> Result<()> {
        op(Request {
            region: self.region,
            share,
        })
        .await
        .map_err(|kind| match kind {
            Kind::Gone => Error::Gone,
            k => Fault::Bridge(k).into(),
        })
    }
    /// Publish under a bridge lease. The provider must reconcile
    /// ambiguous requests before confirming the requested state.
    /// Retry interrupted operations with [`Self::stop`].
    pub async fn start(
        &mut self,
        h: &(impl Barrier + Diag),
        op: &mut impl AsyncFnMut(Request) -> core::result::Result<(), Kind>,
    ) -> Result<()> {
        if self.state != State::Prepared {
            return Err(Invalid::State.into());
        }
        self.vacant()?;
        self.buf.sync_for_device(0, self.region.size as usize);
        h.fence(Fence::DmaWrite);
        enter(h, &mut self.state, State::Sharing);
        self.share(op, true).await?;
        self.vacant()?;
        enter(h, &mut self.state, State::Publishing);
        self.write_size(self.region.size)?;
        h.fence(Fence::Full);
        self.m.write(TABLE, self.region.base);
        h.fence(Fence::Full);
        if self.pointer()? != self.region.base {
            return Err(Fault::Readback.into());
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Disable publication after synchronizing with crash consumers.
    /// A lost write or callback keeps the reservation pinned for retry.
    pub async fn stop(
        &mut self,
        h: &(impl Barrier + Diag),
        op: &mut impl AsyncFnMut(Request) -> core::result::Result<(), Kind>,
    ) -> Result<()> {
        if matches!(self.state, State::Running | State::Publishing) {
            let old = self.pointer()?;
            if old != 0 && old != self.region.base {
                return Err(Fault::Changed.into());
            }
            if old != 0 {
                self.m.write(TABLE, 0);
                h.fence(Fence::Full);
                if self.pointer()? != 0 {
                    return Err(Fault::Readback.into());
                }
            }
            self.write_size(0)?;
            h.fence(Fence::Full);
        }
        if !self.private() {
            enter(h, &mut self.state, State::Retiring);
            self.share(op, false).await?;
            self.acquire(h);
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn acquire(&self, h: &impl Barrier) {
        h.fence(Fence::Full);
        self.buf.sync_for_cpu(0, self.region.size as usize);
    }
    /// Confirm an external reset invalidated the IMEM publication,
    /// retired every consumer and reset the bridge provider.
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag)) {
        self.acquire(h);
        enter(h, &mut self.state, State::Stopped);
    }
    const fn private(&self) -> bool {
        matches!(
            self.state,
            State::Attached | State::Prepared | State::Stopped
        )
    }
    /// Recover a private allocation, including any retained capture.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.private() {
            Ok(self.buf)
        } else {
            Err(self)
        }
    }
}
