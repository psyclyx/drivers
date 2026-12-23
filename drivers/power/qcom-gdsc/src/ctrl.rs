//! Firmware handoff and bounded power transitions.
use crate::{
    Error, Fault, Graphics, Invalid, Layout, Result, Wait,
    regs::{
        CLK_DIS_WAIT, GDSCR, HW_CONTROL, PWR_ON, RETAIN_FF_ENABLE, SW_COLLAPSE, WORD, takeover,
    },
};
use core::time::Duration;
use hw::{
    Bound, Diag, Field, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
    wait::delay,
};
/// Domain transition deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Poll PWR_ON after a software transition.
    pub power: Bound,
    /// Minimum delay after a register flush.
    pub post: Duration,
    /// Enable stabilization.
    pub settle: Duration,
    /// Settle after withdrawing a shared power vote.
    pub vote_release: Duration,
    /// Graphics block resets held. They cross three sleep clock cells.
    pub block_reset: Duration,
    /// Graphics memory reset held.
    pub memory_reset: Duration,
    /// Physical collapse of a shared domain.
    pub collapse: Bound,
}

impl Timeouts {
    /// gdsc_enable, gdsc_disable and poll_gdsc_status. The collapse bound
    /// is kgsl's __disable_cx_regulator_wait.
    pub const LINUX: Self = Self {
        power: Bound::new(us(100), us(1)),
        post: us(1),
        settle: us(2),
        vote_release: us(100),
        block_reset: us(100),
        memory_reset: us(1),
        collapse: Bound::new(ms(200), us(100)),
    };
}
/// Domain capabilities and timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Allow hardware control while on.
    pub trigger: bool,
    /// Other masters may retain power on release.
    pub voted: bool,
    /// Enable retained flip-flops when powered.
    pub retain: bool,
    /// Optional clock disable cycles.
    pub clock_wait: Option<u8>,
    /// Transition limits.
    pub timeouts: Timeouts,
    /// Register offsets.
    pub layout: Layout,
}

impl Config {
    /// Software-controlled domain.
    pub const DIRECT: Self = Self {
        trigger: false,
        voted: false,
        retain: false,
        clock_wait: None,
        timeouts: Timeouts::LINUX,
        layout: Layout::SINGLE,
    };
    /// Shared vote domain with extended on timeout.
    pub const VOTED: Self = Self {
        voted: true,
        timeouts: Timeouts {
            power: Bound::new(us(500), us(1)),
            ..Timeouts::LINUX
        },
        ..Self::DIRECT
    };
    /// Holi's GPU_CX domain in the graphics clock controller's window.
    /// Masters outside this controller may hold it too, so
    /// release does not wait for a collapse. Use [`Controller::collapsed`].
    /// Linux polls the 500 us enable bound twice before giving up.
    /// linux: gdsc-regulator.c with the holi tree's gdsc@599106c.
    pub const HOLI_GPU_CX: Self = Self {
        clock_wait: Some(8),
        timeouts: Timeouts {
            power: Bound::new(us(1000), us(1)),
            ..Timeouts::LINUX
        },
        layout: Layout {
            gdscr: 0x106c,
            status: Some(0x1540),
            graphics: None,
        },
        ..Self::VOTED
    };
    /// Holi's GPU_GX domain in the graphics clock controller's window.
    /// linux: gdsc-regulator.c with the holi tree's gdsc@599100c.
    pub const HOLI_GPU_GX: Self = Self {
        layout: Layout {
            gdscr: 0x100c,
            status: None,
            graphics: Some(Graphics {
                sw_reset: 0x1008,
                acd_reset: 0x1160,
                acd_misc_reset: 0x8004,
                domain: 0x1508,
            }),
        },
        ..Self::DIRECT
    };
}
/// Live hardware status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Observed PWR_ON.
    pub powered: bool,
    /// Software vote asserted.
    pub requested: bool,
    /// Hardware selects the power state.
    pub hardware: bool,
    /// Flip-flop retention set.
    pub retained: bool,
    /// Clock disable delay.
    pub clock_wait: u8,
}

impl Status {
    /// Extract independent status and request fields.
    pub const fn decode(value: u32) -> Self {
        Self {
            powered: value & PWR_ON != 0,
            requested: value & SW_COLLAPSE == 0,
            hardware: value & HW_CONTROL != 0,
            retained: value & RETAIN_FF_ENABLE != 0,
            clock_wait: ((value & CLK_DIS_WAIT) >> 12) as u8,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No register accesses.
    Attached,
    /// Adopting the initial software vote.
    Starting,
    /// Local software vote removed.
    Idle,
    /// Switching or waiting.
    Changing,
    /// Software holds power.
    On,
    /// Hardware controls idle collapse.
    Automatic,
    /// Released.
    Stopped,
    /// Reconcile before reuse.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Idle => Configured,
        Changing => Configured,
        On => Running,
        Automatic => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
#[derive(Default, Clone, Copy)]
struct Votes {
    clients: u16,
    boot: bool,
    automatic: bool,
}
impl Votes {
    fn enabled(self) -> bool {
        self.clients != 0 || self.boot
    }
    fn state(self) -> State {
        if self.automatic {
            State::Automatic
        } else if self.enabled() {
            State::On
        } else {
            State::Idle
        }
    }
}
/// One GDSCR and its local owners.
pub struct Controller<M> {
    pub(crate) mmio: M,
    pub(crate) cfg: Config,
    state: State,
    votes: Votes,
    adopted: bool,
    retain: bool,
    pub(crate) settling: wait::Delay,
}
impl<M: Mmio> Controller<M> {
    /// Construct without MMIO access.
    pub fn new(mmio: M, cfg: Config) -> Result<Self> {
        if cfg.clock_wait.is_some_and(|x| x > 15) {
            return Err(Error::Invalid(Invalid::ClockWait));
        }
        Ok(Self {
            mmio,
            cfg,
            state: State::Attached,
            votes: Votes::default(),
            adopted: false,
            retain: cfg.retain,
            settling: wait::Delay::new(),
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Explicit references, excluding firmware.
    pub const fn users(&self) -> u16 {
        self.votes.clients
    }
    /// True if firmware left a vote that has not yet been released.
    pub const fn inherited(&self) -> bool {
        self.votes.boot
    }
    fn gdscr(&self) -> Reg<u32> {
        GDSCR.at(self.cfg.layout.gdscr, 1)
    }
    fn raw(&self) -> Result<u32> {
        self.word(self.gdscr())
    }
    /// Sample the local request and physical state.
    pub fn status(&self) -> Result<Status> {
        let mut status = Status::decode(self.raw()?);
        if let Some(o) = self.cfg.layout.status {
            status.powered = self.word(WORD.at(o, 1))? & PWR_ON != 0;
        }
        Ok(status)
    }
    // Keep the absolute deadline on the controller. It survives a
    // cancelled future and a failed read following an accepted write.
    async fn flush(
        &mut self,
        h: &(impl Sleep + ?Sized),
        value: u32,
        mask: u32,
        hold: Duration,
    ) -> Result<()> {
        self.mmio.write(self.gdscr(), value);
        let seen = self.raw();
        self.settling.arm(h.now(), hold);
        let seen = seen?;
        if (seen ^ value) & mask != 0 {
            return Err(Error::Device(Fault::Readback(seen)));
        }
        self.settling.finish(h).await;
        Ok(())
    }
    async fn power(&mut self, h: &(impl Sleep + Diag + ?Sized), on: bool) -> Result<()> {
        if !on && self.cfg.voted {
            let seen = self.raw()?;
            if seen & SW_COLLAPSE == 0 {
                return Err(Error::Device(Fault::Readback(seen)));
            }
        } else {
            let label = if on { Wait::On } else { Wait::Off };
            let status = match self.cfg.layout.status {
                Some(o) => WORD.at(o, 1),
                None => self.gdscr(),
            };
            wait::bit(
                h,
                label,
                &self.mmio,
                status,
                Field::bit(31),
                on,
                self.cfg.timeouts.power,
            )
            .await?;
        }
        if on {
            self.settling.arm(h.now(), self.cfg.timeouts.settle);
            if self.retain {
                let v = self.raw()?;
                if v & RETAIN_FF_ENABLE == 0 {
                    // Not every domain implements it, and Linux does not
                    // look.
                    return self
                        .flush(h, v | RETAIN_FF_ENABLE, 0, self.cfg.timeouts.settle)
                        .await;
                }
            }
            self.settling.finish(h).await;
        }
        Ok(())
    }
    async fn program(&mut self, h: &(impl Sleep + Diag + ?Sized), votes: Votes) -> Result<()> {
        let mut raw = self.raw()?;
        if raw & HW_CONTROL != 0 {
            self.flush(h, raw & !HW_CONTROL, HW_CONTROL, self.cfg.timeouts.post)
                .await?;
            if raw & SW_COLLAPSE == 0 {
                self.power(h, true).await?;
            }
            raw = self.raw()?;
        }
        if !votes.enabled() {
            return self.collapse(h, raw).await;
        }
        // Firmware may hand over a running core. Leave that alone.
        if let Some(g) = self.cfg.layout.graphics
            && !self.opened(g)?
        {
            if raw & SW_COLLAPSE == 0 || raw & PWR_ON != 0 {
                self.collapse(h, raw).await?;
            }
            self.prepare(h, g).await?;
            raw = self.raw()?;
        }
        self.request(h, raw, true, self.cfg.timeouts.post).await?;
        self.power(h, true).await?;
        if votes.automatic {
            self.flush(
                h,
                self.raw()? | HW_CONTROL,
                HW_CONTROL,
                self.cfg.timeouts.post,
            )
            .await?;
        }
        Ok(())
    }
    /// Write the software vote with hardware control off. Only those two
    /// have to hold: the wait count and the override may not exist, and
    /// Linux compares neither.
    async fn request(
        &mut self,
        h: &(impl Sleep + ?Sized),
        raw: u32,
        on: bool,
        hold: Duration,
    ) -> Result<()> {
        let initial =
            takeover(raw, self.cfg.clock_wait).ok_or(Error::Invalid(Invalid::ClockWait))?;
        let value = if on {
            initial & !SW_COLLAPSE
        } else {
            initial | SW_COLLAPSE
        };
        self.flush(h, value, SW_COLLAPSE | HW_CONTROL, hold).await
    }
    async fn collapse(&mut self, h: &(impl Sleep + Diag + ?Sized), raw: u32) -> Result<()> {
        let t = self.cfg.timeouts;
        delay(h, t.post).await;
        let graphics = self.cfg.layout.graphics;
        if let Some(g) = graphics {
            self.hold_acd(g)?;
        }
        let hold = if self.cfg.voted {
            t.post.saturating_add(t.vote_release)
        } else {
            t.post
        };
        self.request(h, raw, false, hold).await?;
        let off = self.power(h, false).await;
        // Isolate even if the switch never confirmed, as Linux does.
        if let Some(g) = graphics {
            self.isolate(g)?;
        }
        off
    }
    pub(crate) fn ready(&self) -> Result<()> {
        if matches!(self.state, State::Idle | State::On | State::Automatic) {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    async fn change(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        next: Votes,
        force: bool,
    ) -> Result<()> {
        if force || next.state() != self.votes.state() {
            enter(
                h,
                &mut self.state,
                if self.adopted {
                    State::Changing
                } else {
                    State::Starting
                },
            );
            if let Err(e) = self.program(h, next).await {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
            enter(h, &mut self.state, next.state());
        }
        self.votes = next;
        self.adopted = true;
        Ok(())
    }
    /// Take software control and retain a firmware request until sync.
    pub async fn start(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        let initial = self.status()?;
        self.adopted = false;
        self.change(
            h,
            Votes {
                boot: initial.requested,
                ..Votes::default()
            },
            true,
        )
        .await
    }
    /// Take an explicit reference, enabling power on the first request.
    pub async fn acquire(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.ready()?;
        let clients = self
            .votes
            .clients
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::Count))?;
        self.change(
            h,
            Votes {
                clients,
                ..self.votes
            },
            false,
        )
        .await
    }
    /// Release one reference. Return to software control before collapse.
    pub async fn release(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.ready()?;
        let clients = self
            .votes
            .clients
            .checked_sub(1)
            .ok_or(Error::Invalid(Invalid::Count))?;
        let automatic = self.votes.automatic && (clients != 0 || self.votes.boot);
        self.change(
            h,
            Votes {
                clients,
                automatic,
                ..self.votes
            },
            false,
        )
        .await
    }
    /// Drop the independent firmware handoff vote.
    pub async fn sync(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.ready()?;
        self.change(
            h,
            Votes {
                boot: false,
                automatic: self.votes.automatic && self.votes.clients != 0,
                ..self.votes
            },
            false,
        )
        .await
    }
    /// Permit or prohibit automatic collapse. Wait for power when returning
    /// to software mode.
    pub async fn hardware(&mut self, h: &(impl Sleep + Diag + ?Sized), enable: bool) -> Result<()> {
        self.ready()?;
        if !self.cfg.trigger || !self.votes.enabled() {
            return Err(Error::Invalid(Invalid::Trigger));
        }
        self.change(
            h,
            Votes {
                automatic: enable,
                ..self.votes
            },
            false,
        )
        .await
    }
    /// Keep the domain's flip-flops through a collapse, or stop doing so.
    /// The choice is remembered and applied again at each power on. The
    /// graphics driver sets it before it powers the shader block down.
    ///
    /// Flushed but not compared, like Linux.
    /// [`Status::retained`] tells what the register holds.
    /// linux: a6xx_holi_gmu_sptprac_disable().
    pub fn retain(&mut self, on: bool) -> Result<()> {
        self.ready()?;
        self.retain = on;
        let old = self.raw()?;
        let new = if on {
            old | RETAIN_FF_ENABLE
        } else {
            old & !RETAIN_FF_ENABLE
        };
        if new != old {
            self.mmio.write(self.gdscr(), new);
            self.raw()?;
        }
        Ok(())
    }
    /// Wait for a released domain to collapse physically. Another master
    /// can hold a shared domain up for good, so a timeout says that rather
    /// than that this controller failed, and leaves it usable.
    ///
    /// This watches the control word even where a separate status word
    /// reports enables. linux: kgsl __disable_cx_regulator_wait().
    pub async fn collapsed(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Idle | State::Stopped) {
            return Err(Error::Invalid(if self.votes.enabled() {
                Invalid::InUse
            } else {
                Invalid::State
            }));
        }
        wait::bit(
            h,
            Wait::Collapse,
            &self.mmio,
            self.gdscr(),
            Field::bit(31),
            false,
            self.cfg.timeouts.collapse,
        )
        .await?;
        Ok(())
    }
    /// Restore a lost control register or finish a cancelled transition.
    /// The graphics core's contents are lost if its collapse had begun.
    pub async fn restore(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.settling.finish(h).await;
        let votes = if self.adopted {
            self.votes
        } else {
            Votes {
                boot: self.status()?.requested,
                ..Votes::default()
            }
        };
        self.change(h, votes, true).await
    }
    /// Release the handoff and stop when no clients remain.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.ready()?;
        if self.users() != 0 {
            return Err(Error::Invalid(Invalid::InUse));
        }
        self.sync(h).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
