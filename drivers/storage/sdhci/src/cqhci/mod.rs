//! JEDEC command queueing on SDCC v5 with optional [`ice`].
//! Linux `drivers/mmc/host/{cqhci.c,cqhci-crypto-qti.c,sdhci-msm.c}`.
//!
//! [`Queue`] owns the selected card and the SDHCI host while CQHCI runs,
//! excluding overlapping legacy commands. Caller memory holds both the
//! task list and a private transfer array per tag, sized by [`Layout`].
//! The caller owns payload segments, performs their cache maintenance and
//! keeps them mapped until completion or successful recovery. Drain queued
//! requests before stopping. A timed-out halt retains ownership of all tags.

mod control;
mod io;
pub mod regs;

pub use crate::wire::cqhci::{Flags, Layout};
use crate::{
    Controller, Error, Fault, Invalid, Result, Unsupported, Wait,
    card::Card,
    msm::{Msm, Resources},
};
use hw::{
    Bound, DmaBuffer, Mmio, Reg,
    time::{ms, s, us},
};
pub use io::{Completion, Irq, IrqHandle, Request};
use qcom_ice as ice;

/// Queue-specific wait bounds.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Halt acknowledgement or release.
    pub halt: Bound,
    /// Discard all host tasks.
    pub clear: Bound,
    /// Software timeout when waiting for a completion.
    pub task: Bound,
    /// CMD12, DAT0 and CMD48 timeout in milliseconds.
    pub recovery_ms: u32,
}

impl Timeouts {
    /// Linux CQHCI_START_HALT_TIMEOUT, CQHCI_CLEAR_TIMEOUT, the SDHCI
    /// software watchdog and MMC_CQE_RECOVERY_TIMEOUT.
    pub const LINUX: Self = Self {
        halt: Bound::new(ms(500), us(10)),
        clear: Bound::new(ms(20), us(10)),
        task: Bound::new(s(10), us(10)),
        recovery_ms: 1000,
    };
}

/// Resources reserved per tag and time bounds.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Maximum number of transfer descriptors per tag after splitting.
    pub per_tag: u8,
    /// Command and control watchdogs.
    pub timeouts: Timeouts,
}
impl Config {
    /// Linux SDHCI_MAX_SEGS and command queue timeouts.
    pub const LINUX: Self = Self {
        per_tag: crate::regs::MAX_SEGS as u8,
        timeouts: Timeouts::LINUX,
    };
}

/// Queue lifecycle, separate from the underlying SDHCI host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Legacy operation, no queue resources active.
    Disabled,
    /// The card and host accept tasks.
    Running,
    /// Halted with the card still in queue mode.
    Halted,
    /// Do not reuse any pending slot before recovery.
    Recovery,
    /// MMIO has disappeared. Revoke mappings after external DMA isolation.
    Gone,
}

hw::staged! {
    State{
        Disabled=>Stopped,
        Running=>Running,
        Halted=>Configured,
        Recovery=>Failed,
        Gone=>Failed,
    }
}

/// Resources returned after disabling queue mode.
pub struct Parts<M: Mmio, D: DmaBuffer, R: Resources, Q: Mmio> {
    /// SDHCI host and its ordinary ADMA table.
    pub host: Controller<M, D, Msm<R>>,
    /// Selected eMMC.
    pub card: Card,
    /// CQHCI register interface.
    pub mmio: Q,
    /// Task and transfer descriptor allocation.
    pub table: D,
    /// Inline engine, if supplied.
    pub ice: Option<ice::Engine<Q>>,
}

/// One command queue. It takes over the host's IRQ until [`Self::stop`].
pub struct Queue<M: Mmio, D: DmaBuffer, R: Resources, Q: Mmio> {
    parts: Parts<M, D, R, Q>,
    cfg: Config,
    layout: Layout,
    depth: u8,
    state: State,
    profile: Option<ice::Profile>,
    slots: ice::keys::Slots,
    card_enabled: bool,
    active: u32,
    reads: u32,
}

impl<M: Mmio, D: DmaBuffer, R: Resources, Q: Mmio> Queue<M, D, R, Q> {
    /// Take the host and selected card by value. `mmio` starts at CQVER.
    /// `table` is aligned to [`crate::wire::cqhci::ALIGN`] and must fit
    /// [`Layout::bytes`]. [`Self::start`] validates before enabling DMA.
    pub fn new(
        host: Controller<M, D, Msm<R>>,
        card: Card,
        mmio: Q,
        table: D,
        ice: Option<ice::Engine<Q>>,
        cfg: Config,
    ) -> Self {
        let layout = Layout::new(host.info().dma64, ice.is_some(), cfg.per_tag);
        let depth = card
            .ext_csd
            .as_ref()
            .filter(|ext| ext.cmdq_support)
            .map_or(0, |ext| ext.cmdq_depth.min(crate::wire::cqhci::DIRECT));
        Self {
            parts: Parts {
                host,
                card,
                mmio,
                table,
                ice,
            },
            cfg,
            layout,
            depth,
            state: State::Disabled,
            profile: None,
            slots: ice::keys::Slots::external(),
            card_enabled: false,
            active: 0,
            reads: 0,
        }
    }
    /// Recover the host and buffers only after disabling queue mode.
    /// A removed controller requires external DMA isolation first.
    #[allow(
        clippy::result_large_err,
        reason = "preserve ownership without allocation on a premature release"
    )]
    pub fn into_parts(self) -> core::result::Result<Parts<M, D, R, Q>, Self> {
        if self.state == State::Disabled || (self.state == State::Gone && self.profile.is_none()) {
            Ok(self.parts)
        } else {
            Err(self)
        }
    }
    /// Current control state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// The card's usable queue depth, capped at 31 for the direct slot.
    pub const fn depth(&self) -> u8 {
        self.depth
    }
    /// Bitmask of occupied tags including slot 31.
    pub const fn active(&self) -> u32 {
        self.active
    }
    /// Descriptor layout this queue will use.
    pub const fn layout(&self) -> Layout {
        self.layout
    }
    /// Selected card for geometry and mode queries.
    pub const fn card(&self) -> &Card {
        &self.parts.card
    }
    /// Provisioning capabilities while the queue is active.
    pub const fn profile(&self) -> Option<ice::Profile> {
        self.profile
    }
    /// The optional engine, for cloning its independent IRQ handle.
    pub fn ice(&self) -> Option<&ice::Engine<Q>> {
        self.parts.ice.as_ref()
    }

    fn idle_ice(&self) -> Result<ice::Profile> {
        self.running()?;
        if self.active != 0 {
            return Err(Invalid::Busy.into());
        }
        self.profile.ok_or_else(|| Unsupported::Crypto.into())
    }

    /// Slot requiring reconciliation after an interrupted key change.
    pub const fn ice_pending(&self) -> Option<u8> {
        self.slots.pending()
    }

    /// Select managed checks and discard prior acknowledgements on a
    /// drained host. This does not revoke keys in hardware.
    pub fn invalidate_ice(&mut self) -> Result<()> {
        self.idle_ice()?;
        self.slots.invalidate();
        Ok(())
    }

    /// Install or evict a wrapped key via the caller's secure service
    /// on a drained queue. The first update selects managed checks.
    /// Re-provision after controller reset, recovery or a full restart.
    /// A retained halt preserves acknowledged bindings.
    pub async fn update_ice<H: hw::Hal + ?Sized, K: ice::keys::Manager>(
        &mut self,
        h: &H,
        manager: &mut K,
        change: ice::keys::Update<K::Wrapped<'_>>,
    ) -> Result<()> {
        let profile = self.idle_ice()?;
        self.slots
            .update(h, &profile, manager, change)
            .await
            .map_err(ice_error)
    }

    fn fail<T>(&mut self, result: Result<T>) -> Result<T> {
        if matches!(result, Err(Error::Gone)) {
            self.state = State::Gone;
            self.parts.host.state = crate::State::Gone;
        } else if result.is_err() {
            self.state = State::Recovery;
        }
        result
    }
}

fn read<Q: Mmio>(q: &Q, reg: Reg<u32>) -> Result<u32> {
    match q.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

fn ice_error(e: ice::Error) -> Error {
    match e {
        ice::Error::Gone => Error::Gone,
        ice::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Ice,
            timeout,
        },
        ice::Error::Unsupported(e) => Unsupported::Ice(e).into(),
        ice::Error::Invalid(e) => Invalid::Ice(e).into(),
        ice::Error::Device(e) => Fault::Ice(e).into(),
    }
}
