//! Ring lifecycle from `votfitf_create_link`, `votfitf_destroy_link`
//! and `camerapp_hw_votf_wrapper_reset`. All clients of a ring must
//! use the same owner to avoid concurrent selector and gate updates.
use crate::{Config, Error, Fault, Invalid, Result, Wait, link::Leases, regs as r};
use hw::{Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// Controller phase, including cancellable operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Configured in software.
    Attached,
    /// Checking ownership and starting the local ring clocks.
    Starting,
    /// Ready for service programming.
    Running,
    /// Waiting for one or more live endpoints to drain.
    Draining,
    /// Pulsing reset and restoring the local ring.
    Resetting,
    /// Closing gates after quiescence.
    Stopping,
    /// Local ring gates are released.
    Stopped,
    /// Startup or a service update needs cleanup.
    Failed,
    /// Lost MMIO access. The integration must isolate all endpoints.
    Gone,
}
hw::staged! {State{
 Attached=>Attached, Starting=>Handoff, Running=>Running,Draining=>Configured,
 Resetting=>Reset,Stopping=>Reset,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        raw => Ok(raw),
    }
}
pub(crate) fn verify(m: &impl Mmio, reg: Reg<u32>, v: u32) -> Result<()> {
    if read(m, reg)? != v {
        return Err(Fault::Readback(reg.offset).into());
    }
    Ok(())
}
pub(crate) fn set(m: &impl Mmio, reg: Reg<u32>, v: u32) -> Result<()> {
    m.write(reg, v);
    verify(m, reg, v)
}

/// One local ring, with at most sixteen caller-chosen apertures.
pub struct Controller<M, const N: usize> {
    pub(crate) maps: [M; N],
    pub(crate) cfg: Config<N>,
    pub(crate) leases: [Leases; N],
    pub(crate) state: State,
    owned: bool,
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    /// Validate the mapping description without accessing hardware.
    pub fn new(maps: [M; N], cfg: Config<N>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            maps,
            cfg,
            leases: [Leases::EMPTY; N],
            state: State::Attached,
            owned: false,
        })
    }
    /// Mapping order and timing policy.
    pub const fn config(&self) -> &Config<N> {
        &self.cfg
    }
    /// Current control phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Return mappings after stop or external isolation.
    pub fn into_inner(self) -> [M; N] {
        self.maps
    }

    pub(crate) fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        enter(
            h,
            &mut self.state,
            if e == Error::Gone {
                State::Gone
            } else {
                State::Failed
            },
        );
        e
    }
    pub(crate) fn online(&self, index: usize) -> Result<()> {
        let m = &self.maps[index];
        let ip = self.cfg.nodes[index].ip;
        if read(m, r::RING)? != 1 || read(m, r::CLOCK)? != 1 || read(m, r::LOCAL)? != u32::from(ip)
        {
            return Err(Fault::Ring(ip).into());
        }
        Ok(())
    }
    fn available(&self) -> Result<()> {
        for (m, node) in self.maps.iter().zip(&self.cfg.nodes) {
            if read(m, r::CLOCK)? != 0 || read(m, r::RING)? != 0 {
                return Err(Fault::InUse(node.ip).into());
            }
        }
        Ok(())
    }
    fn disable(&self, index: usize) -> Result<()> {
        let m = &self.maps[index];
        let module = self.cfg.nodes[index].module;
        for id in 0..16 {
            if let Some(p) = module.writer(id) {
                set(m, p.0, 0)?;
            }
            if let Some(p) = module.reader(id) {
                set(m, p.0, 0)?;
            }
        }
        Ok(())
    }
    async fn create<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        for (i, node) in self.cfg.nodes.iter().enumerate() {
            let m = &self.maps[i];
            if node.wrapper {
                m.write(r::WRAPPER, 0x11);
                wait::field(
                    h,
                    Wait::Wrapper,
                    m,
                    r::WRAPPER,
                    Field::new(0, 5),
                    0,
                    self.cfg.timeouts.reset,
                )
                .await?;
            }
            set(m, r::LOCAL, u32::from(node.ip))?;
            set(m, r::CLOCK, 1)?;
            set(m, r::RING, 1)?;
            set(m, r::MODE, 1)?;
            set(m, r::SELECT, 1)?;
            self.disable(i)?;
        }
        Ok(())
    }
    /// Acquire all disabled nodes, pulse any requested wrapper reset and
    /// create the ring. The producer clocks must be under caller control.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        enter(h, &mut self.state, State::Starting);
        self.available().map_err(|e| self.fail(h, e))?;
        self.owned = true;
        self.create(h).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn close<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        for (i, m) in self.maps.iter().enumerate() {
            // Linux destroys the ring and pulses SW_RESET on the last release.
            // An interrupted wrapper reset must settle before APB access.
            if self.cfg.nodes[i].wrapper {
                wait::field(
                    h,
                    Wait::Wrapper,
                    m,
                    r::WRAPPER,
                    Field::new(0, 5),
                    0,
                    self.cfg.timeouts.reset,
                )
                .await?;
            }
            set(m, r::CLOCK, 0)?;
            set(m, r::RING, 0)?;
            m.write(r::RESET, 1);
            wait::bit(
                h,
                Wait::Reset,
                m,
                r::RESET,
                Field::bit(0),
                false,
                self.cfg.timeouts.reset,
            )
            .await?;
            verify(m, r::RING, 0)?;
        }
        Ok(())
    }
    /// Full recovery after externally stopping traffic. This invalidates
    /// all routes and hardware flow-control reservations on the ring.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if !self.owned {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Resetting);
        self.close(h).await.map_err(|e| self.fail(h, e))?;
        self.leases.fill(Leases::EMPTY);
        self.create(h).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Flush the core while preserving APB and ring gates. Disable every
    /// service after the pulse and drop all routes and flow-control claims.
    /// Linux `votfitf_reset` uses the same pulse for a connected pair.
    pub async fn reset_core<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        enter(h, &mut self.state, State::Resetting);
        for m in &self.maps {
            m.write(r::CORE_RESET, 1);
        }
        for i in 0..N {
            wait::bit(
                h,
                Wait::Reset,
                &self.maps[i],
                r::CORE_RESET,
                Field::bit(0),
                false,
                self.cfg.timeouts.reset,
            )
            .await
            .map_err(|e| self.fail(h, e.into()))?;
            self.online(i)
                .and_then(|()| self.disable(i))
                .map_err(|e| self.fail(h, e))?;
        }
        self.leases.fill(Leases::EMPTY);
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Drain live routes, disable the gates and reset the local nodes.
    /// A prior failure or cancelled transition requires external quiescence.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state == State::Running {
            while let Some(route) = self.first_route() {
                self.disconnect(h, route).await?;
            }
        }
        enter(h, &mut self.state, State::Stopping);
        if self.owned {
            self.close(h).await.map_err(|e| self.fail(h, e))?;
            self.leases.fill(Leases::EMPTY);
            self.owned = false;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
