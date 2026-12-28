//! Controller identity, admission and shared state.
use crate::{
    Buffers, Error, Id, Instance, Invalid, Phase, Policy, Resources, Result, SessionView, Vote,
    Window, power::Held, transport::Transport,
};
use core::time::Duration;
use hw::{
    Bound, Diag, DmaBuffer, Mmio, Reg,
    lifecycle::enter,
    time::{ms, us},
};

/// Bounded waits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Firmware start handshake.
    pub boot: Bound,
    /// Reply to a command.
    pub response: Bound,
    /// Power-collapse handshake.
    pub collapse: Bound,
    /// Codec engines idle before power-off.
    pub idle: Bound,
    /// Network-on-chip handshakes and the debug bridge.
    pub noc: Bound,
    /// Pause between two low-power requests.
    pub retry: Duration,
    /// Low-power requests before giving up.
    pub attempts: u16,
    /// Length of the bus resets after power-off.
    pub reset: Duration,
}
impl Timeouts {
    /// The waits of `msm_vidc_iris4.c` and the one-second reply limit of the
    /// canoe platform.
    pub const LINUX: Self = Self {
        boot: Bound::new(ms(100), us(50)),
        response: Bound::new(ms(1000), us(50)),
        collapse: Bound::new(us(2500), us(250)),
        idle: Bound::new(us(20_000), us(2000)),
        noc: Bound::new(us(2000), us(200)),
        retry: us(10),
        attempts: 1000,
        reset: us(400),
    };
}

/// Compression parameters of the memory controller, shared with the display.
/// linux: `UBWC_CONFIG` of the platform table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ubwc {
    /// Memory channels.
    pub channels: u32,
    /// Minimum access length in bytes.
    pub access: u32,
    /// Highest bank address bit.
    pub bank_bit: u32,
    /// Bank swizzle for levels one to three.
    pub swizzle: [bool; 3],
    /// Bank spreading.
    pub spreading: bool,
}
impl Ubwc {
    /// Values for canoe with LPDDR5X.
    pub const CANOE: Self = Self {
        channels: 8,
        access: 32,
        bank_bit: 16,
        swizzle: [false, true, true],
        spreading: true,
    };
}
/// System cache slice granted to the core.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slice {
    /// Purpose, `enum hfi_buffer_subcache_type`.
    pub kind: SliceKind,
    /// Slice number.
    pub id: u32,
    /// Bytes.
    pub bytes: u32,
}
/// What the firmware keeps in a cache slice.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum SliceKind {
    /// Line buffers.
    Line = 1,
    /// Bitstream engine.
    Bitstream = 2,
    /// Firmware memory.
    Firmware = 3,
    /// Decoder references.
    Decode = 4,
    /// Professional video engine.
    Apv = 5,
}

/// Hardware policy and platform data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config<'a> {
    /// Clock levels and bandwidth.
    pub policy: Policy<'a>,
    /// Pixel pipes, one or two.
    pub pipes: u8,
    /// Expected wrapper revision, if it is to be checked.
    pub product: Option<u32>,
    /// Register writes after each power-up.
    pub presets: &'a [(u32, u32)],
    /// Register ranges mapped for the firmware.
    pub windows: &'a [Window],
    /// Cache slices. The provider activates them on [`crate::Step::Cache`].
    pub slices: &'a [Slice],
    /// Memory layout of compressed pictures.
    pub ubwc: Ubwc,
    /// Word the firmware reads from the spare register at boot.
    pub spare: u32,
    /// Log level bits, zero for the firmware default.
    pub log: u32,
    /// Let the firmware remove codec power between frames.
    pub collapse: bool,
    /// Waits.
    pub timeouts: Timeouts,
}
impl Config<'_> {
    /// Second canoe revision with the presets of its platform table.
    /// linux: `msm_vidc_canoe.c`, `__boot_firmware_iris4`.
    pub const fn canoe_v2(peak: u64) -> Self {
        Self {
            policy: Policy {
                levels: &crate::power::CANOE_V2_LEVELS,
                peak,
            },
            pipes: 2,
            product: None,
            presets: &crate::regs::CANOE_PRESETS,
            windows: &[],
            slices: &[],
            ubwc: Ubwc::CANOE,
            spare: 1,
            log: 0,
            collapse: true,
            timeouts: Timeouts::LINUX,
        }
    }
    fn check(self) -> Result<()> {
        self.policy.check()?;
        let t = &self.timeouts;
        if !(1..=2).contains(&self.pipes)
            || self.product == Some(u32::MAX)
            || self
                .slices
                .iter()
                .enumerate()
                .any(|(i, s)| s.bytes == 0 || self.slices[..i].iter().any(|o| o.id == s.id))
            || [t.boot, t.response, t.collapse, t.idle, t.noc]
                .iter()
                .any(|b| b.poll.is_zero())
        {
            return Err(Invalid::Config.into());
        }
        Ok(())
    }
}

/// Core lifecycle, independent of the sessions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No hardware access yet.
    Attached,
    /// Power or boot handshake under way.
    Starting,
    /// System initialization sent.
    Initializing,
    /// Accepting commands.
    Running,
    /// Clock or bandwidth vote changing.
    Scaling,
    /// Power-collapse handshake under way.
    Suspending,
    /// Firmware state kept, power removed.
    Sleeping,
    /// Restoring power and queues.
    Resuming,
    /// Halting the firmware and returning resources.
    Stopping,
    /// All access revoked.
    Stopped,
    /// Only [`Controller::stop`] helps.
    Failed,
    /// Hardware has disappeared.
    Gone,
}
hw::staged! {State {
    Attached => Attached, Starting => Reset, Initializing => Configured, Running => Running,
    Scaling => Running, Suspending => Running, Sleeping => Stopped, Resuming => Configured,
    Stopping => Reset, Stopped => Stopped, Failed => Failed, Gone => Failed,
}}

/// Memory returned by a dismantled controller.
pub struct Released<'a, D, const S: usize, const N: usize> {
    /// Queues and scratch.
    pub buffers: Buffers<'a, D>,
    /// Sessions that were still registered.
    pub instances: [Option<Instance<D, N>>; S],
}
/// One core with `S` sessions and `N` buffers per queue.
pub struct Controller<'a, M, D, const S: usize = 1, const N: usize = 32> {
    pub(crate) regs: M,
    pub(crate) cfg: Config<'a>,
    pub(crate) transport: Transport<'a, D>,
    pub(crate) instances: [Option<Instance<D, N>>; S],
    pub(crate) state: State,
    pub(crate) held: Held,
    pub(crate) product: Option<u32>,
    pub(crate) version: Option<[u8; 128]>,
    pub(crate) last: Option<Error>,
    pub(crate) accessible: bool,
    pub(crate) removed: bool,
    // First command packet of the held message not yet reported.
    pub(crate) cursor: Option<crate::reply::Cursor>,
    next: u32,
}
#[inline]
pub(crate) fn read(regs: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match regs.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<'a, M: Mmio, D: DmaBuffer, const S: usize, const N: usize> Controller<'a, M, D, S, N> {
    /// Check policy and memory. Neither registers nor DMA memory change.
    pub fn new(regs: M, buffers: Buffers<'a, D>, cfg: Config<'a>) -> Result<Self> {
        cfg.check()?;
        if !(1..=16).contains(&S) || !(1..=64).contains(&N) {
            return Err(Invalid::Capacity.into());
        }
        Ok(Self {
            regs,
            transport: Transport::new(buffers, cfg.windows)?,
            cfg,
            instances: core::array::from_fn(|_| None),
            state: State::Attached,
            held: Held::default(),
            product: None,
            version: None,
            last: None,
            accessible: false,
            removed: false,
            cursor: None,
            next: 0,
        })
    }
    /// Integration policy.
    pub const fn config(&self) -> &Config<'a> {
        &self.cfg
    }
    /// Core lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Latest controller failure.
    pub const fn last_error(&self) -> Option<Error> {
        self.last
    }
    /// Wrapper revision read at the last power-up.
    pub const fn product(&self) -> Option<u32> {
        self.product
    }
    /// Firmware version text, padded with zeros.
    pub const fn version(&self) -> Option<&[u8; 128]> {
        self.version.as_ref()
    }
    /// Applied level and bandwidth.
    pub const fn vote(&self) -> Vote {
        self.held.vote
    }
    /// Hand back the memory. Stop the controller first, since nothing here
    /// ends DMA.
    pub fn into_buffers(self) -> Released<'a, D, S, N> {
        Released {
            buffers: self.transport.into_buffers(),
            instances: self.instances,
        }
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.removed {
            return Err(Error::Gone);
        }
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        self.removed |= e == Error::Gone;
        self.last = Some(e);
        let target = if self.removed {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, target);
        e
    }
    pub(crate) fn index(&self, id: Id) -> Result<usize> {
        self.instances
            .iter()
            .position(|s| s.as_ref().is_some_and(|i| i.id == id))
            .ok_or(Invalid::Session.into())
    }
    /// Take a session from the caller. On rejection it stays in the slot.
    /// The firmware learns of it with [`crate::Operation::Open`].
    pub fn register(&mut self, pending: &mut Option<Instance<D, N>>) -> Result<Id> {
        let instance = pending.as_ref().ok_or(Invalid::Session)?;
        if self.removed {
            return Err(Error::Gone);
        }
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Running
        ) || instance.phase != Phase::Attached
        {
            return Err(Invalid::State.into());
        }
        if instance.pipes != self.cfg.pipes {
            return Err(Invalid::Config.into());
        }
        for area in instance.areas() {
            if area.overlaps(self.transport.arena)
                || self
                    .instances
                    .iter()
                    .flatten()
                    .any(|i| i.areas().iter().any(|a| area.overlaps(*a)))
            {
                return Err(Invalid::Overlap.into());
            }
        }
        let next = self.next.checked_add(1).ok_or(Invalid::Capacity)?;
        let slot = self
            .instances
            .iter_mut()
            .find(|slot| slot.is_none())
            .ok_or(Invalid::Capacity)?;
        let mut instance = pending.take().ok_or(Invalid::Session)?;
        self.next = next;
        instance.id = Id(next);
        *slot = Some(instance);
        Ok(Id(next))
    }
    /// Return a session the firmware does not know, or no longer knows.
    pub fn unregister(&mut self, id: Id) -> Result<Instance<D, N>> {
        let index = self.index(id)?;
        let i = self.instances[index].as_ref().ok_or(Invalid::Session)?;
        if !matches!(i.phase, Phase::Attached | Phase::Closed) {
            return Err(Invalid::Busy.into());
        }
        let mut i = self.instances[index].take().ok_or(Invalid::Session)?;
        i.phase = Phase::Attached;
        Ok(i)
    }
    /// Session state.
    pub fn instance(&self, id: Id) -> Result<&Instance<D, N>> {
        self.instances[self.index(id)?]
            .as_ref()
            .ok_or(Invalid::Session.into())
    }
    /// Buffer access for the client of one session.
    pub fn session(&mut self, id: Id) -> Result<SessionView<'_, D, N>> {
        let index = self.index(id)?;
        self.instances[index]
            .as_mut()
            .map(SessionView)
            .ok_or(Invalid::Session.into())
    }
    /// Change clock level and bandwidth. The caller estimates the load.
    pub async fn scale<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        vote: Vote,
    ) -> Result<()> {
        self.running()?;
        self.cfg.policy.rates(vote)?;
        enter(h, &mut self.state, State::Scaling);
        self.held
            .scale(p, self.cfg.policy, vote)
            .await
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
