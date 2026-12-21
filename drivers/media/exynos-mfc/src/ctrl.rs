//! Core ownership, firmware capabilities and context registration.
use crate::{
    Completion, Counts, Error, Features, Feed, Firmware, Id, Instance, Invalid, Phase,
    QueueBuffers, Result, Route, Token, Tuning, nal,
    queue::Engine,
    session::{Pending, mapping, separate},
    wire,
};
use hw::{
    Bound, Diag, DmaBuffer, Mmio, Reg,
    lifecycle::enter,
    time::{ms, us},
};
use video::Memory;
use video::{Arena, Client, Mode, Port, Session};

/// Wait policy. The Linux MFC_INT_TIMEOUT and MFC_BW_TIMEOUT limits
/// come from mfc_common.h. The embedding chooses the polling interval.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Firmware command, boot or frame completion.
    pub command: Bound,
    /// Bus reset, idle and ready bits.
    pub bus: Bound,
}
impl Timeouts {
    /// Four seconds for commands, half a second for bus handshakes.
    pub const LINUX: Self = Self {
        command: Bound::new(ms(4000), us(50)),
        bus: Bound::new(ms(500), us(10)),
    };
}

/// Immutable integration parameters. Feature floors and tuning values
/// are supplied externally and may be empty.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// Expected IP version reported by SYS_INIT.
    pub ip: u32,
    /// Use the separate normal-world RISC base register.
    pub nonsecure_base: bool,
    /// Capability bits from the embedding.
    pub features: Features,
    /// Firmware date floors for subsets of the capability mask.
    pub floors: &'a [(Features, u32)],
    /// Checked encoder defaults, applied before each sequence.
    pub tuning: &'a [Tuning],
    /// Controller clock in kHz. Zero selects the firmware default timeout.
    pub frequency: u32,
    /// Time limits.
    pub timeouts: Timeouts,
}
impl Config<'_> {
    /// MFC 16.6, separate non-secure firmware base and no tuning overrides.
    pub const fn new(features: Features) -> Self {
        Self {
            ip: wire::IP_16_6,
            nonsecure_base: true,
            features,
            floors: &[],
            tuning: &[],
            frequency: 0,
            timeouts: Timeouts::LINUX,
        }
    }
    fn check(self) -> Result<()> {
        if self.ip == 0 || self.ip == u32::MAX {
            return Err(Invalid::Parameters.into());
        }
        for b in [self.timeouts.command, self.timeouts.bus] {
            if !b.is_paced() {
                return Err(Invalid::Interval.into());
            }
        }
        wire::frame_timeout(self.frequency)?;
        Tuning::check(self.tuning)
    }
}

/// Core buffers. Firmware code and device context remain device-owned
/// until a completed reset or orderly stop.
pub struct Buffers<D: Memory> {
    /// Externally authenticated firmware image mapping.
    pub firmware: D,
    /// System context mapping.
    pub system: D,
    /// Optional normal-world firmware rings. Protected mappings cannot supply the CPU descriptor type.
    pub queue: Option<QueueBuffers<D::Mapping>>,
}
impl<D: Memory> Buffers<D> {
    /// Core for direct commands only.
    pub const fn direct(firmware: D, system: D) -> Self {
        Self {
            firmware,
            system,
            queue: None,
        }
    }
}

/// Serialized core lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Validated mappings, no hardware access.
    Attached,
    /// Quiescing the bus or resetting the core.
    Reset,
    /// Boot or wakeup sequence.
    Booting,
    /// Direct commands.
    Running,
    /// Firmware consumes NAL descriptors.
    Queue,
    /// Draining pending queue replies before acknowledging stop.
    QueueStopping,
    /// Firmware has saved state, core powered down.
    Sleeping,
    /// All DMA stopped.
    Stopped,
    /// Recovery required before reuse.
    Failed,
    /// Inaccessible register aperture.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Reset=>Reset,Booting=>Configured,Running=>Running,Queue=>Running,
    QueueStopping=>Running,Sleeping=>Stopped,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// Single MFC core with `S` firmware instances and `N` frame slots per
/// port. The queue path can track `N` concurrent commands across instances.
pub struct Controller<'a, M, D: Memory, const S: usize = 1, const N: usize = 16> {
    pub(crate) regs: M,
    pub(crate) config: Config<'a>,
    pub(crate) code: D,
    pub(crate) system: D,
    pub(crate) engine: Option<Engine<D::Mapping, N>>,
    pub(crate) secure: Option<crate::security::Secure>,
    pub(crate) instances: [Option<Instance<D, N>>; S],
    pub(crate) state: State,
    pub(crate) features: Features,
    pub(crate) firmware: Option<Firmware>,
    pub(crate) route: Option<Route<M>>,
    pub(crate) frequency: u32,
    pub(crate) scaling: bool,
    pub(crate) serial: u64,
    pub(crate) direct: Option<Pending>,
    pub(crate) result: Option<Completion>,
    pub(crate) last: Option<Error>,
    pub(crate) loaded: bool,
    pub(crate) cancelled: u32,
    areas: [Option<Arena>; 4],
    registrations: u64,
}

/// Restricted access to a registered instance. Moving the DMA mappings
/// out of the controller requires a successful close and detach.
pub struct SessionView<'s, D, const N: usize>(&'s mut Instance<D, N>);
impl<D: Memory, const N: usize> Session<N> for SessionView<'_, D, N> {
    type Buffer = D;
    fn mode(&self) -> Mode {
        self.0.mode()
    }
    fn frames(&mut self, port: Port) -> Client<'_, D, N> {
        self.0.frames(port)
    }
}

/// Core and context mappings returned to the embedding at teardown.
pub struct Released<D: Memory, const S: usize, const N: usize> {
    /// Original core allocations.
    pub buffers: Buffers<D>,
    /// Still attached contexts in table order.
    pub instances: [Option<Instance<D, N>>; S],
}

pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

fn check_instance<D, const N: usize>(slots: &[Option<Instance<D, N>>], id: Id) -> Result<usize> {
    if slots
        .get(id.slot)
        .and_then(Option::as_ref)
        .is_none_or(|i| i.generation != id.generation)
    {
        return Err(Invalid::Session.into());
    }
    Ok(id.slot)
}

impl<'a, M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'a, M, D, S, N> {
    /// Take ownership without accessing the hardware.
    pub fn new(regs: M, buffers: Buffers<D>, config: Config<'a>) -> Result<Self>
    where
        D: DmaBuffer,
    {
        Self::attach(regs, buffers, config, None)
    }

    pub(crate) fn attach(
        regs: M,
        buffers: Buffers<D>,
        config: Config<'a>,
        secure: Option<crate::security::Secure>,
    ) -> Result<Self> {
        config.check()?;
        if S == 0 || S > wire::MAX_INSTANCES || N == 0 || N > 64 {
            return Err(Invalid::Capacity.into());
        }
        let code = mapping(&buffers.firmware, 4096, wire::FIRMWARE_BYTES)?;
        let system = mapping(&buffers.system, 4096, wire::SYSTEM_BYTES)?;
        if system.base() < code.base() {
            return Err(Invalid::Buffer.into());
        }
        let q = buffers.queue.as_ref();
        let areas = [
            Some(code),
            Some(system),
            q.map(|q| mapping(&q.input, 512, nal::BUFFER as u32))
                .transpose()?,
            q.map(|q| mapping(&q.output, 512, nal::BUFFER as u32))
                .transpose()?,
        ];
        separate(&areas)?;
        let engine = buffers.queue.map(Engine::new).transpose()?;
        Ok(Self {
            regs,
            config,
            code: buffers.firmware,
            system: buffers.system,
            engine,
            secure,
            instances: core::array::from_fn(|_| None),
            state: State::Attached,
            features: config.features,
            firmware: None,
            route: None,
            frequency: config.frequency,
            scaling: false,
            serial: 0,
            direct: None,
            result: None,
            last: None,
            loaded: false,
            cancelled: 0,
            areas,
            registrations: 0,
        })
    }

    /// Install the optional MFC-side HWFC / vOTF mapping before start.
    pub fn with_route(mut self, route: Route<M>) -> Result<Self> {
        if self.secure.is_some() {
            return Err(Invalid::Security.into());
        }
        if self.state != State::Attached || self.route.is_some() {
            return Err(Invalid::State.into());
        }
        self.route = Some(route);
        Ok(self)
    }

    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Firmware identification after SYS_INIT.
    pub const fn firmware(&self) -> Option<Firmware> {
        self.firmware
    }
    /// Capabilities after applying firmware date floors.
    pub const fn features(&self) -> Features {
        self.features
    }
    /// Immutable timing and capability policy.
    pub const fn config(&self) -> &Config<'a> {
        &self.config
    }
    /// Last core failure. Per-command warnings appear in completions.
    pub const fn last_error(&self) -> Option<Error> {
        self.last
    }
    /// Outstanding direct command, including an interrupted wait.
    pub fn pending(&self) -> Option<Token> {
        self.direct.map(|p| p.token)
    }
    /// Most recent completion.
    pub const fn last_completion(&self) -> Option<Completion> {
        self.result
    }
    /// Current NAL counts, when queue storage exists.
    pub fn counts(&self) -> Option<Counts> {
        self.engine.as_ref().map(|e| e.counts)
    }
    /// Outstanding queued tokens, in no particular order.
    pub fn queued(&self) -> impl Iterator<Item = Token> + '_ {
        self.engine
            .iter()
            .flat_map(|e| e.pending().map(|p| p.token))
    }
    /// Number of unexecuted jobs withdrawn by the last queue stop.
    pub const fn cancelled(&self) -> u32 {
        self.cancelled
    }

    /// Update the frequency used to calculate the firmware watchdog.
    /// Change the hardware clock externally while idle. After an
    /// interrupted scale this also releases the submission hold. Only
    /// do so after restoring the resource votes and reading back the
    /// actual clock. Use `restore_scale` for managed recovery.
    pub fn set_frequency(&mut self, khz: u32) -> Result<()> {
        self.clock_idle()?;
        if self.scaling && khz == 0 {
            return Err(Invalid::Frequency.into());
        }
        wire::frame_timeout(khz)?;
        self.frequency = khz;
        self.scaling = false;
        Ok(())
    }

    /// Return mappings after successful stop or external DMA isolation.
    pub fn into_buffers(self) -> Released<D, S, N>
    where
        D: DmaBuffer,
    {
        self.release()
    }

    pub(crate) fn release(self) -> Released<D, S, N> {
        Released {
            buffers: Buffers {
                firmware: self.code,
                system: self.system,
                queue: self.engine.map(Engine::into_buffers),
            },
            instances: self.instances,
        }
    }

    fn check_area(&self, area: Arena) -> Result<()> {
        if self
            .areas
            .iter()
            .flatten()
            .chain(
                self.instances
                    .iter()
                    .flatten()
                    .flat_map(|i| i.areas.iter().flatten()),
            )
            .any(|&a| a.overlaps(area))
        {
            return Err(Invalid::Overlap.into());
        }
        Ok(())
    }

    /// Attach a validated context. Storage does not become visible to
    /// firmware until OPEN_INSTANCE. Disjointness includes every live
    /// mapping in other contexts and both queue rings.
    pub fn register(&mut self, mut instance: Instance<D, N>) -> Result<Id> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if instance.phase != Phase::Attached {
            return Err(Invalid::State.into());
        }
        for &area in instance.areas.iter().flatten() {
            self.check_area(area)?;
        }
        instance.setup.check(self.features)?;
        let feed = instance.setup.feed();
        if feed != Feed::Memory {
            if self.route.as_ref().is_none_or(|r| r.feed() != feed) {
                return Err(Invalid::Operation.into());
            }
            if self
                .instances
                .iter()
                .flatten()
                .any(|i| i.setup.feed() != Feed::Memory)
            {
                return Err(Invalid::Busy.into());
            }
        }
        let slot = self
            .instances
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Capacity)?;
        let generation = self
            .registrations
            .checked_add(1)
            .ok_or(Invalid::Exhausted)?;
        instance.generation = generation;
        self.instances[slot] = Some(instance);
        self.registrations = generation;
        Ok(Id { slot, generation })
    }

    /// Remove a closed session without affecting other contexts.
    pub fn detach(&mut self, id: Id) -> Result<Instance<D, N>> {
        let inst = self.instance(id)?;
        if inst.phase != Phase::Attached || inst.active != 0 {
            return Err(Invalid::Busy.into());
        }
        self.instances[id.slot]
            .take()
            .ok_or_else(|| Invalid::Session.into())
    }
    /// Inspect a context and its queue state.
    pub fn instance(&self, id: Id) -> Result<&Instance<D, N>> {
        self.instances[check_instance(&self.instances, id)?]
            .as_ref()
            .ok_or_else(|| Invalid::Session.into())
    }
    pub(crate) fn index(&self, id: Id) -> Result<usize> {
        check_instance(&self.instances, id)
    }
    pub(crate) fn instance_mut(&mut self, id: Id) -> Result<&mut Instance<D, N>> {
        let i = self.index(id)?;
        self.instances[i]
            .as_mut()
            .ok_or_else(|| Invalid::Session.into())
    }
    /// Borrow the client operations of the frame queues.
    pub fn session(&mut self, id: Id) -> Result<SessionView<'_, D, N>> {
        Ok(SessionView(self.instance_mut(id)?))
    }

    /// Replace a codec workspace before initialization. On success
    /// `replacement` contains the old mapping.
    pub fn replace_workspace(&mut self, id: Id, replacement: &mut D) -> Result<()> {
        self.idle()?;
        let area = mapping(replacement, 256, 256)?;
        self.check_area(area)?;
        let i = self.instance_mut(id)?;
        if !matches!(
            i.phase,
            Phase::Parsed | Phase::Resizing | Phase::Open | Phase::Attached
        ) {
            return Err(Invalid::State.into());
        }
        core::mem::swap(&mut i.workspace, replacement);
        i.areas[1] = Some(area);
        Ok(())
    }

    /// Accept a decoder's inter-frame scratch and DPB size change.
    /// The next direct frame sends the updated layout.
    pub fn reconfigure(&mut self, id: Id) -> Result<()> {
        self.idle()?;
        let features = self.features;
        let i = self.instance_mut(id)?;
        if i.phase != Phase::Resizing {
            return Err(Invalid::State.into());
        }
        let layout = i.plan(i.setup.format(), features)?;
        i.check_capacity(layout)?;
        i.layout = Some(layout);
        i.resize = true;
        i.phase = Phase::Streaming;
        Ok(())
    }

    pub(crate) fn idle(&self) -> Result<()> {
        self.clock_idle()?;
        if self.scaling {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }

    pub(crate) fn clock_idle(&self) -> Result<()> {
        match self.state {
            State::Gone => Err(Error::Gone),
            State::Running if self.direct.is_none() => Ok(()),
            State::Running | State::Queue | State::QueueStopping => Err(Invalid::Busy.into()),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn token(&self) -> Result<Token> {
        self.serial
            .checked_add(1)
            .map(Token)
            .ok_or_else(|| Invalid::Exhausted.into())
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        self.last = Some(e);
        let next = if e == Error::Gone {
            State::Gone
        } else {
            State::Failed
        };
        if self.state != next {
            enter(h, &mut self.state, next);
        }
        e
    }
}
