//! The events of the system.
use crate::{Error, Fault, Handler, Info, Invalid, Result, Status, Unsupported, call};
use hw::{Diag, lifecycle::enter};
use smccc::{Monitor, Version};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Not started.
    Attached,
    /// Events can come.
    Running,
    /// The firmware has no events of this system.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
    }
}
#[derive(Clone, Copy, Debug)]
struct Event {
    id: u32,
    info: Info,
    handler: Handler,
    // CPUs that have it. A shared event uses all bits.
    cpus: u64,
    // CPUs whose handler still ran when it was taken back.
    leaving: u64,
    // Have it on CPUs that start.
    wanted: bool,
    enabled: bool,
}
/// Up to `N` events.
#[derive(Debug)]
pub struct Controller<const N: usize> {
    state: State,
    events: [Option<Event>; N],
}
impl<const N: usize> Default for Controller<N> {
    fn default() -> Self {
        Self::new()
    }
}
const fn bit(cpu: u8) -> Result<u64> {
    if cpu < 64 {
        Ok(1 << cpu)
    } else {
        Err(Error::Invalid(Invalid::Cpu(cpu)))
    }
}
impl<const N: usize> Controller<N> {
    /// No events.
    pub const fn new() -> Self {
        Self {
            state: State::Attached,
            events: [None; N],
        }
    }
    #[cfg(kani)]
    pub(crate) const fn running_for_proofs() -> Self {
        Self {
            state: State::Running,
            events: [None; N],
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Check the version and remove the shared events of an earlier system.
    /// Every CPU calls [`call::reset_cpu`] before and [`call::unmask`]
    /// after it. linux: `sdei_probe()`.
    pub fn start<M: Monitor + ?Sized>(
        &mut self,
        h: &(impl Diag + ?Sized),
        m: &mut M,
    ) -> Result<Version> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        let v = call::version(m)?;
        if v.major != 1 {
            return Err(Unsupported::Version(v.major).into());
        }
        call::reset_shared(m)?;
        self.events = [None; N];
        enter(h, &mut self.state, State::Running);
        Ok(v)
    }
    /// Remove all shared events. Every CPU calls [`call::reset_cpu`] too.
    pub fn stop<M: Monitor + ?Sized>(&mut self, h: &(impl Diag + ?Sized), m: &mut M) -> Result<()> {
        self.running()?;
        call::reset_shared(m)?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    fn find(&mut self, id: u32) -> Result<&mut Event> {
        self.running()?;
        let mut all = self.events.iter_mut().flatten();
        Ok(all.find(|e| e.id == id).ok_or(Invalid::Event(id))?)
    }
    /// What an event is, by its number.
    pub fn info(&self, id: u32) -> Option<Info> {
        let mut all = self.events.iter().flatten();
        all.find(|e| e.id == id).map(|e| e.info)
    }
    /// Add an event. It has no handler in the firmware yet. All CPUs share
    /// the value of `handler`, so its argument should name the event.
    pub fn add<M: Monitor + ?Sized>(
        &mut self,
        m: &mut M,
        id: u32,
        handler: Handler,
    ) -> Result<Info> {
        self.running()?;
        if self.info(id).is_some() {
            return Err(Invalid::Event(id).into());
        }
        let free = self.events.iter_mut().find(|e| e.is_none());
        let place = free.ok_or(Invalid::Full)?;
        let info = call::info(m, id)?;
        *place = Some(Event {
            id,
            info,
            handler,
            cpus: 0,
            leaving: 0,
            wanted: false,
            enabled: false,
        });
        Ok(info)
    }
    /// Give the handler to the firmware. For a private event every CPU has
    /// to do this, for a shared one a single CPU.
    pub fn register<M: Monitor + ?Sized>(&mut self, m: &mut M, cpu: u8, id: u32) -> Result<()> {
        let bit = bit(cpu)?;
        let e = self.find(id)?;
        let bits = if e.info.shared { u64::MAX } else { bit };
        if e.cpus & bits != 0 {
            return Err(Invalid::Event(id).into());
        }
        call::register(m, id, e.handler)?;
        e.cpus |= bits;
        e.leaving &= !bits;
        e.wanted = true;
        Ok(())
    }
    /// Let an event come, on the same CPUs as [`Controller::register`].
    /// The first call is remembered for CPUs that start later.
    pub fn enable<M: Monitor + ?Sized>(&mut self, m: &mut M, cpu: u8, id: u32) -> Result<()> {
        let bit = bit(cpu)?;
        let e = self.find(id)?;
        if e.cpus & bit == 0 {
            return Err(Invalid::Event(id).into());
        }
        call::enable(m, id)?;
        e.enabled = true;
        Ok(())
    }
    /// Hold an event back, on the same CPUs.
    pub fn disable<M: Monitor + ?Sized>(&mut self, m: &mut M, cpu: u8, id: u32) -> Result<()> {
        let bit = bit(cpu)?;
        let e = self.find(id)?;
        if e.cpus & bit == 0 {
            return Err(Invalid::Event(id).into());
        }
        e.enabled = false;
        call::disable(m, id)
    }
    /// Take the handler back, on the same CPUs. [`Status::Pending`] means
    /// that it still runs. Its memory has to stay until another call
    /// succeeds.
    pub fn unregister<M: Monitor + ?Sized>(&mut self, m: &mut M, cpu: u8, id: u32) -> Result<()> {
        let bit = bit(cpu)?;
        let e = self.find(id)?;
        let bits = if e.info.shared { u64::MAX } else { bit };
        if e.cpus & bits == 0 {
            return Err(Invalid::Event(id).into());
        }
        e.wanted = false;
        e.enabled = false;
        let left = match call::unregister(m, id) {
            // The firmware removed it when the handler ended.
            Err(Error::Device(Fault::Refused(Status::Denied))) if e.leaving & bits != 0 => Ok(()),
            r => r,
        };
        match left {
            Ok(()) => {
                e.cpus &= !bits;
                e.leaving &= !bits;
            }
            Err(Error::Device(Fault::Refused(Status::Pending))) => e.leaving |= bits,
            Err(_) => (),
        }
        left
    }
    /// Forget an event that no CPU has any more.
    pub fn remove(&mut self, id: u32) -> Result<()> {
        if self.find(id)?.cpus != 0 {
            return Err(Invalid::Event(id).into());
        }
        for e in &mut self.events {
            if e.is_some_and(|e| e.id == id) {
                *e = None;
            }
        }
        Ok(())
    }
    /// A CPU starts: give it the private events that others have, and let
    /// events come. Linux only logs a failure here. This tries everything
    /// and returns the first one.
    pub fn cpu_up<M: Monitor + ?Sized>(&mut self, m: &mut M, cpu: u8) -> Result<()> {
        self.running()?;
        let bit = bit(cpu)?;
        let mut first = Ok(());
        for e in self.events.iter_mut().flatten() {
            if e.info.shared || e.cpus & bit != 0 || !e.wanted {
                continue;
            }
            let r = call::register(m, e.id, e.handler).and_then(|()| {
                e.cpus |= bit;
                if e.enabled {
                    call::enable(m, e.id)
                } else {
                    Ok(())
                }
            });
            first = first.and(r);
        }
        first.and(call::unmask(m))
    }
    /// A CPU stops: take its private events and hold everything back.
    /// linux: `sdei_cpuhp_down()`.
    pub fn cpu_down<M: Monitor + ?Sized>(&mut self, m: &mut M, cpu: u8) -> Result<()> {
        self.running()?;
        let bit = bit(cpu)?;
        let mut first = Ok(());
        for e in self.events.iter_mut().flatten() {
            if e.info.shared || e.cpus & bit == 0 {
                continue;
            }
            let r = call::unregister(m, e.id);
            if matches!(
                r,
                Ok(()) | Err(Error::Device(Fault::Refused(Status::Pending)))
            ) {
                e.cpus &= !bit;
            }
            first = first.and(r);
        }
        first.and(call::mask(m))
    }
}
