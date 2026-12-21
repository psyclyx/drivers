//! CPUCP L3 vote slots. linux: cpucp-l3.c.
use crate::{
    Error, Fault, Inputs, Invalid, Point, Result, State, Table,
    regs::read,
    regs::{L3_DOMAIN1, L3_DOMAIN2, L3_SHARED},
    table::{ROWS, floor},
};
use clock::{Demand, Provider};
use hw::{Diag, Mmio, Sleep, lifecycle::enter, mmio::Reg};
/// Holi CPUCP interconnect target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// One of eight application processors.
    Cpu(u8),
    /// Cluster-independent vote.
    Shared,
}

impl Target {
    /// Decode a CPUCP slave binding. Zero is the master.
    pub const fn binding(id: u8) -> Option<Self> {
        match id {
            1..=8 => Some(Self::Cpu(id - 1)),
            9 => Some(Self::Shared),
            _ => None,
        }
    }
    /// Per-domain L3 vote register.
    #[inline]
    pub const fn register(self) -> Option<Reg<u32>> {
        match self {
            Self::Shared => Some(L3_SHARED),
            Self::Cpu(i @ 0..=5) => Some(L3_DOMAIN1.at(i as usize, 4)),
            Self::Cpu(i @ 6..=7) => Some(L3_DOMAIN2.at(i as usize - 6, 4)),
            Self::Cpu(_) => None,
        }
    }
    fn slot(self) -> Result<(Reg<u32>, usize)> {
        let i = match self {
            Self::Cpu(i) => i,
            Self::Shared => 8,
        };
        self.register()
            .map(|r| (r, i as usize))
            .ok_or(Error::Invalid(Invalid::Core(i)))
    }
}
/// Nine L3 peak-rate consumers sharing a firmware table.
pub struct L3<M> {
    m: M,
    inputs: Inputs,
    state: State,
    table: Table,
    boot: [u32; 9],
    changed: u16,
}
impl<M: Mmio> L3<M> {
    /// Attach to the CPUCP base.
    pub const fn new(m: M, inputs: Inputs) -> Self {
        Self {
            m,
            inputs,
            state: State::Attached,
            table: Table::empty(),
            boot: [0; 9],
            changed: 0,
        }
    }
    /// Controller state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Read the rate table. Boot votes are adopted lazily per target.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state == State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.table.load(&self.m, self.inputs, ROWS as u8, 0);
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    /// Firmware CPUCP table.
    pub fn table(&self) -> Result<&Table> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(&self.table)
    }
    fn write(&self, r: Reg<u32>, index: u32) -> Result<()> {
        self.m.write(r, index);
        let got = read(&self.m, r)?;
        if got != index {
            return Err(Error::Device(Fault::Readback(got)));
        }
        Ok(())
    }
    /// linux: qcom_icc_l3_cpu_set. Zero releases the peak vote.
    #[inline]
    pub fn vote(&mut self, target: Target, hz: u64) -> Result<Point> {
        let (r, i) = target.slot()?;
        let p = self.table()?.select(hz, false)?;
        if self.changed & (1 << i) == 0 {
            let boot = read(&self.m, r)?;
            if boot >= ROWS as u32 {
                return Err(Error::Device(Fault::Index(boot)));
            }
            self.boot[i] = boot;
            self.changed |= 1 << i;
        }
        self.write(r, u32::from(p.index))?;
        Ok(p)
    }
    /// Return only the modified slots to firmware.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.table()?;
        while self.changed != 0 {
            let i = self.changed.trailing_zeros() as usize;
            let t = if i < 8 {
                Target::Cpu(i as u8)
            } else {
                Target::Shared
            };
            self.write(t.slot()?.0, self.boot[i])?;
            self.changed &= !(1 << i);
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<M: Mmio> Provider for L3<M> {
    type Id = Target;
    type Error = Error;
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        id: Target,
        demand: Demand,
    ) -> impl core::future::Future<Output = Result<()>> {
        core::future::ready(floor(demand).and_then(|hz| self.vote(id, hz)).map(|_| ()))
    }
}
