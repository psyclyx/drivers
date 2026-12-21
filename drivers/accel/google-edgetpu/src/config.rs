//! Immutable resources, timeout policy and register views.
use crate::{CREDITS, Invalid, Result, error::route, regs};
use core::time::Duration;
use gcip_mailbox::{Config as Mailbox, Port};
use gs_ssmt::{Config as Routes, Mode, Policy, Rule, Setting};
use hw::{
    Bound, Window,
    time::{ms, us},
};
/// Independently mapped register windows.
pub struct Registers<M> {
    /// Processor register aperture.
    pub processor: M,
    /// Shareability system registers.
    pub shareability: M,
    /// Read and write routing tables for the two processing blocks.
    pub routes: [M; 2],
    /// Kernel control mailbox.
    pub control: M,
    /// User submission mailbox.
    pub user: M,
    /// The three direct DSP contexts, ordered by hardware index.
    pub peers: [Option<M>; regs::NUM_EXT_MAILBOXES],
}

/// Platform ports retained by the caller. Keep the same ports through
/// final cleanup. The loader needs its power and wake references held.
pub struct Services<'a, P, L, A> {
    /// Resource provider for this processor and its domains.
    pub resources: &'a mut P,
    /// Serialized security mailbox loader.
    pub loader: &'a mut L,
    /// Manager channel bound to this processor.
    pub manager: &'a mut A,
}
impl<M: hw::Mmio + Clone> Registers<Window<M>> {
    /// Derive all views from a full TPU_TOP aperture, a SYSREG view and
    /// two SSMT views. The mask uses low bits 0 to 2 for external queues.
    pub fn from_top(top: M, sysreg: M, routes: [M; 2], peers: u8) -> Result<Self> {
        Self::split_inner(
            top.clone(),
            regs::EXTERNAL,
            Window::new(top.clone(), regs::MBOX_BASE),
            Window::new(top, regs::MBOX_BASE + regs::MBOX_CSRS_SIZE),
            sysreg,
            routes,
            peers,
        )
    }
    /// Platforms with separate KCI and VII apertures supply a processor
    /// window beginning at the first external mailbox.
    pub fn split(
        external: M,
        control: M,
        user: M,
        sysreg: M,
        routes: [M; 2],
        peers: u8,
    ) -> Result<Self> {
        Self::split_inner(
            external,
            0,
            Window::new(control, 0),
            Window::new(user, 0),
            sysreg,
            routes,
            peers,
        )
    }
    fn split_inner(
        base: M,
        offset: usize,
        control: Window<M>,
        user: Window<M>,
        sysreg: M,
        routes: [M; 2],
        peers: u8,
    ) -> Result<Self> {
        if peers >= 1 << regs::NUM_EXT_MAILBOXES {
            return Err(Invalid::Peer.into());
        }
        let views = core::array::from_fn(|i| {
            (peers & (1 << i) != 0)
                .then(|| Window::new(base.clone(), offset + i * regs::MBOX_CSRS_SIZE))
        });
        Ok(Self {
            processor: Window::new(base, offset + regs::CPUNS - regs::EXTERNAL),
            shareability: Window::new(sysreg, 0),
            routes: routes.map(|bank| Window::new(bank, 0)),
            control,
            user,
            peers: views,
        })
    }
}

/// Local power manager revision selected before MMIO is enabled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Silicon {
    /// Corrected local sequencer.
    Native,
    /// Apply the Rio handshake, FRC, DVFS and clock delay corrections.
    Rio,
}
/// Platform-independent timing in mobile-soc-gsx01.c and edgetpu-sw-watchdog.h.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Completion of each local power state machine.
    pub power: Bound,
    /// Time to reach gated state after shutdown.
    pub shutdown: Bound,
    /// Heartbeat period with active clients.
    pub active: Duration,
    /// Heartbeat period without clients.
    pub dormant: Duration,
}
impl Timeouts {
    /// Linux polling and software watchdog defaults.
    pub const LINUX: Self = Self {
        power: Bound::new(ms(30), us(5)),
        shutdown: Bound::new(ms(4), us(200)),
        active: ms(15_000),
        dormant: ms(60_000),
    };
}
/// Local retry policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Number of processor restarts after a failed shutdown request.
    pub shutdown: u8,
}
impl Retries {
    /// One CPU restart and repeated shutdown as in edgetpu_mobile_firmware_down.
    pub const LINUX: Self = Self { shutdown: 1 };
}

/// Fixed policy chosen by the embedding platform.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Applicable sequencer corrections.
    pub silicon: Silicon,
    /// Initial clock floor, in kHz.
    pub rate: u32,
    /// Allowed nonzero hardware PASIDs.
    pub clients: u16,
    /// Allowed virtual context identities.
    pub contexts: u16,
    /// Subset of PASIDs permitted to request first-party privileges.
    pub privileged: u16,
    /// SSMT apertures, stream identities and partition grants.
    pub routes: Routes,
    /// Optional cache partition and allocation policy.
    pub cache: Policy,
    /// KCI queue assignment.
    pub control: Mailbox,
    /// In-kernel VII queue assignment.
    pub user: Mailbox,
    /// Timing policy.
    pub timeouts: Timeouts,
    /// Processor recovery policy.
    pub retries: Retries,
}
impl Config {
    /// Defaults for exclusive access to Rio's 64 stream entries. Narrow
    /// `routes` for a partitioned controller. All clients are ordinary.
    pub const fn rio(silicon: Silicon, clients: u16) -> Self {
        Self {
            silicon,
            rate: crate::wire::Rate::Minimum as u32,
            clients,
            contexts: u16::MAX,
            privileged: 0,
            routes: Routes::full(u64::MAX as u128, clients as u128 | 1, 0),
            cache: Policy::KEEP,
            control: Mailbox::tpu_kci(),
            user: Mailbox::vii(16),
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    pub(crate) fn initial(self) -> [Rule; 2] {
        [
            Rule::new(self.routes.streams, Policy::identity(Setting::Fixed(0))),
            Rule::new(self.routes.streams, self.cache),
        ]
    }
    pub(crate) fn count(self) -> usize {
        if self.cache == Policy::KEEP { 1 } else { 2 }
    }
    pub(crate) fn validate(self, clients: usize, jobs: usize, refs: usize) -> Result<()> {
        let times = self.timeouts;
        if clients == 0
            || clients > 15
            || jobs == 0
            || jobs > clients * CREDITS
            || refs > 2 * gcip::vii::FENCES
            || self.rate == 0
            || self.clients == 0
            || self.clients & 1 != 0
            || self.contexts == 0
            || self.privileged & !self.clients != 0
            || u128::from(self.clients) & !(self.routes.streams & self.routes.vids) != 0
            || self.routes.streams >> 64 != 0
            || self.cache.read_vid != Setting::Keep
            || self.cache.write_vid != Setting::Keep
            || self.control.port != Port::TpuKci
            || self.user.port != Port::Vii
            || times.power.poll.is_zero()
            || times.shutdown.poll.is_zero()
            || times.active.is_zero()
            || times.dormant.is_zero()
        {
            return Err(Invalid::Config.into());
        }
        self.routes
            .check(Some(Mode::Client), &self.initial()[..self.count()])
            .map_err(route)?;
        Ok(())
    }
}
