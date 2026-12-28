//! Controller identity, admission and shared state.
use crate::{
    Buffers, Error, Id, Instance, Invalid, Phase, Policy, Resources, Result, Vote,
    boot::MAX_SLICES, power::Held, transport::Transport,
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
    /// Engine power switch turning off under hardware control.
    pub handoff: Bound,
    /// Engines idle before power-off.
    pub idle: Bound,
    /// Network-on-chip reset handshake.
    pub noc: Bound,
    /// Debug bridge handshake.
    pub bridge: Bound,
    /// Pause after a withdrawn low-power request.
    pub withdraw: Duration,
    /// Pause after a repeated low-power request.
    pub retry: Duration,
    /// Low-power requests before giving up.
    pub attempts: u16,
    /// Forced clock before the interconnect gates work.
    pub settle: Duration,
    /// Length of the pulse that releases the interconnect.
    pub pulse: Duration,
}
impl Timeouts {
    /// The waits of `cvp_hfi.c` and `cvp_kaanapali_hal.c`, and the
    /// two-second reply limit of the canoe platform.
    pub const LINUX: Self = Self {
        boot: Bound::new(ms(500), us(100)),
        response: Bound::new(ms(2000), us(50)),
        collapse: Bound::new(us(22_500), us(150)),
        handoff: Bound::new(us(1000), us(100)),
        idle: Bound::new(ms(10), ms(1)),
        noc: Bound::new(ms(10), ms(1)),
        bridge: Bound::new(ms(50), us(50)),
        withdraw: us(10),
        retry: ms(1),
        attempts: 2000,
        settle: us(5),
        pulse: us(50),
    };
}

/// Compression parameters of the memory controller, shared with the display.
/// linux: `kona_ubwc_data` in `msm_cvp_platform.c`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ubwc {
    /// Memory channels.
    pub channels: u32,
    /// Minimum access length in bytes.
    pub access: u32,
    /// Highest bank address bit.
    pub bank_bit: u32,
}
/// System cache slice granted to the core.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slice {
    /// Block that uses it.
    pub user: SliceUser,
    /// Slice number.
    pub id: u32,
}
/// Block behind a cache slice, `enum HFI_SYSCACHE_TARGET_TYPE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum SliceUser {
    /// Firmware processor.
    Processor = 0,
    /// Feature and descriptor engine.
    Fdu = 1,
    /// Motion engine.
    Mpu = 2,
}

/// Hardware policy and platform data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config<'a> {
    /// Clock levels and bandwidth.
    pub policy: Policy<'a>,
    /// Chip identity from the top-level control registers, passed to the
    /// firmware as it is.
    pub chip: u32,
    /// Chip revision for the firmware, major number in the upper half.
    pub revision: u32,
    /// Expected firmware interface version, if it is to be checked.
    pub interface: Option<u32>,
    /// Quality-of-service writes after each power-up.
    pub qos: &'a [(u32, u32)],
    /// Device address of the inter-processor fence registers, zero when the
    /// caller did not map them.
    pub fences: u32,
    /// Cache slices. The provider activates them on [`crate::Step::Cache`].
    pub slices: &'a [Slice],
    /// Memory layout of compressed pictures.
    pub ubwc: Ubwc,
    /// Log level bits, `HFI_DEBUG_MSG_*`.
    pub log: u32,
    /// Let the hardware remove engine power between frames.
    pub collapse: bool,
    /// Waits.
    pub timeouts: Timeouts,
}
impl Config<'_> {
    /// Second canoe revision. `chip` is the word at offset 0x88000 of the
    /// top-level control registers.
    /// linux: `sm8850_data` in `msm_cvp_platform.c`, `__iris_power_on`.
    pub const fn canoe_v2(peak: u64, chip: u32) -> Self {
        Self {
            policy: Policy {
                levels: &crate::power::CANOE_LEVELS,
                peak,
            },
            chip,
            revision: 0x2_0000,
            interface: None,
            qos: &crate::regs::CANOE_QOS,
            fences: 0,
            slices: &[],
            ubwc: Ubwc {
                channels: 8,
                access: 32,
                bank_bit: 16,
            },
            log: 0x1_0018,
            collapse: true,
            timeouts: Timeouts::LINUX,
        }
    }
    fn check(self) -> Result<()> {
        self.policy.check()?;
        let t = &self.timeouts;
        if self.slices.len() > MAX_SLICES
            || self
                .slices
                .iter()
                .enumerate()
                .any(|(i, s)| self.slices[..i].iter().any(|o| o.user == s.user))
            || [
                t.boot, t.response, t.collapse, t.handoff, t.idle, t.noc, t.bridge,
            ]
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
/// One core with `S` sessions, each with `N` buffers in use at a time.
pub struct Controller<'a, M, D, const S: usize = 1, const N: usize = 64> {
    pub(crate) regs: M,
    pub(crate) cfg: Config<'a>,
    pub(crate) transport: Transport<'a, D>,
    pub(crate) instances: [Option<Instance<D, N>>; S],
    pub(crate) state: State,
    pub(crate) held: Held,
    pub(crate) interface: Option<u32>,
    pub(crate) version: Option<[u8; 128]>,
    pub(crate) last: Option<Error>,
    pub(crate) removed: bool,
    // Submissions and sessions so far.
    pub(crate) jobs: u64,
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
        if !(1..=16).contains(&S) || N == 0 {
            return Err(Invalid::Capacity.into());
        }
        Ok(Self {
            regs,
            transport: Transport::new(buffers)?,
            cfg,
            instances: core::array::from_fn(|_| None),
            state: State::Attached,
            held: Held::default(),
            interface: None,
            version: None,
            last: None,
            removed: false,
            jobs: 0,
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
    /// Firmware interface version read at the last start.
    pub const fn interface(&self) -> Option<u32> {
        self.interface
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
        // The numbers stay in one range of 64 Ki.
        if self.next > 0xffff {
            return Err(Invalid::Capacity.into());
        }
        let slot = self
            .instances
            .iter_mut()
            .find(|slot| slot.is_none())
            .ok_or(Invalid::Capacity)?;
        let mut instance = pending.take().ok_or(Invalid::Session)?;
        let id = Id::new(self.next);
        self.next += 1;
        instance.id = id;
        *slot = Some(instance);
        Ok(id)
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
    /// Session state with access to its data.
    pub fn instance_mut(&mut self, id: Id) -> Result<&mut Instance<D, N>> {
        let index = self.index(id)?;
        self.instances[index]
            .as_mut()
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
        self.cfg.policy.rate(vote)?;
        enter(h, &mut self.state, State::Scaling);
        self.held
            .scale(p, self.cfg.policy, vote)
            .await
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
