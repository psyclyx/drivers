//! Firmware handoff and bounded power transitions.
use crate::{
    Error, Fault, Graphics, Invalid, Layout, Result, Wait,
    regs::{
        CFG_GDSCR, CLK_DIS_WAIT, GDSCR, HW_CONTROL, POWER_DOWN_COMPLETE, POWER_UP_COMPLETE, PWR_ON,
        RETAIN_FF_ENABLE, SW_COLLAPSE, WORD, ramp, takeover,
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
    /// The SM8850 kernel's gdsc.c, in both polling and settling.
    pub const CANOE: Self = Self {
        power: Bound::new(us(2000), us(1)),
        settle: us(1),
        vote_release: us(500),
        ..Self::LINUX
    };
}
/// What makes a domain count as handed over by firmware.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Handoff {
    /// This controller's own vote holds it.
    #[default]
    Vote,
    /// It is powered, whoever holds it. The controller then votes too.
    /// linux: gdsc.c gdsc_init().
    Power,
}
/// Who moves the switch.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Control {
    /// This controller, both ways.
    #[default]
    Software,
    /// This controller turns it on and never off. The last release leaves
    /// the switch and its hardware trigger alone.
    /// linux: gdsc.h SKIP_DIS.
    Sticky,
    /// The graphics management firmware turns it on, so acquiring only
    /// counts. The last release turns off what a crash may have left on.
    /// linux: gdsc_gx_do_nothing_enable().
    Firmware,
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
    /// Optional cycles to wait for the rest and for the few switches when
    /// powering up, as powers of two.
    pub ramp: Option<[u8; 2]>,
    /// Firmware state taken over at start.
    pub handoff: Handoff,
    /// Who moves the switch.
    pub control: Control,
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
        ramp: None,
        handoff: Handoff::Vote,
        control: Control::Software,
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
            ..Layout::SINGLE
        },
        ..Self::VOTED
    };
    /// Holi's GPU_GX domain in the graphics clock controller's window.
    /// linux: gdsc-regulator.c with the holi tree's gdsc@599100c.
    pub const HOLI_GPU_GX: Self = Self {
        layout: Layout {
            gdscr: 0x100c,
            graphics: Some(Graphics {
                sw_reset: 0x1008,
                acd_reset: 0x1160,
                acd_misc_reset: 0x8004,
                domain: 0x1508,
            }),
            ..Layout::SINGLE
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
        let ramp = cfg.ramp.unwrap_or_default();
        if cfg.clock_wait.into_iter().chain(ramp).any(|x| x > 15) {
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
    /// Does this controller vote for power?
    fn wanted(&self, raw: u32) -> Result<bool> {
        Ok(match self.cfg.layout.vote {
            Some(v) => self.word(WORD.at(v.offset, 1))? & v.mask == 0,
            None => raw & SW_COLLAPSE == 0,
        })
    }
    /// Sample the local request and physical state.
    pub fn status(&self) -> Result<Status> {
        let raw = self.raw()?;
        let mut status = Status::decode(raw);
        status.requested = self.wanted(raw)?;
        let (reg, bit, _) = self.indication(true);
        if reg.offset != self.gdscr().offset {
            status.powered = self.word(reg)? & (1 << bit) != 0;
        }
        Ok(status)
    }
    /// The register, bit and value that show a finished transition.
    /// linux: gdsc_check_status().
    fn indication(&self, on: bool) -> (Reg<u32>, u32, bool) {
        let layout = self.cfg.layout;
        if layout.complete {
            let done = if on {
                POWER_UP_COMPLETE
            } else {
                POWER_DOWN_COMPLETE
            };
            return (CFG_GDSCR.at(layout.gdscr, 1), done.trailing_zeros(), true);
        }
        let reg = layout.status.map_or(self.gdscr(), |o| WORD.at(o, 1));
        (reg, PWR_ON.trailing_zeros(), on)
    }
    // Keep the absolute deadline on the controller. It survives a
    // cancelled future and a failed read following an accepted write.
    async fn flush(
        &mut self,
        h: &(impl Sleep + ?Sized),
        reg: Reg<u32>,
        value: u32,
        mask: u32,
        hold: Duration,
    ) -> Result<()> {
        self.mmio.write(reg, value);
        let seen = self.word(reg);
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
            if self.wanted(seen)? {
                return Err(Error::Device(Fault::Readback(seen)));
            }
        } else {
            let label = if on { Wait::On } else { Wait::Off };
            let (reg, bit, level) = self.indication(on);
            wait::bit(
                h,
                label,
                &self.mmio,
                reg,
                Field::bit(bit),
                level,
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
                        .flush(
                            h,
                            self.gdscr(),
                            v | RETAIN_FF_ENABLE,
                            0,
                            self.cfg.timeouts.settle,
                        )
                        .await;
                }
            }
            self.settling.finish(h).await;
        }
        Ok(())
    }
    async fn program(&mut self, h: &(impl Sleep + Diag + ?Sized), votes: Votes) -> Result<()> {
        let firmware = self.cfg.control == Control::Firmware;
        if firmware && votes.enabled() {
            return self.count(h).await;
        }
        if self.cfg.control == Control::Sticky && !votes.enabled() && self.adopted {
            return Ok(());
        }
        let mut raw = self.raw()?;
        if raw & HW_CONTROL != 0 && !firmware {
            let value = raw & !HW_CONTROL;
            let post = self.cfg.timeouts.post;
            self.flush(h, self.gdscr(), value, HW_CONTROL, post).await?;
            if self.wanted(raw)? {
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
                self.gdscr(),
                self.raw()? | HW_CONTROL,
                HW_CONTROL,
                self.cfg.timeouts.post,
            )
            .await?;
        }
        Ok(())
    }
    /// Set up a switch that firmware turns on, without moving it.
    async fn count(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        if self.adopted {
            return Ok(());
        }
        let mut value = self.initial(self.raw()?)?;
        if self.retain && self.status()?.powered {
            value |= RETAIN_FF_ENABLE;
        }
        let post = self.cfg.timeouts.post;
        self.flush(h, self.gdscr(), value, HW_CONTROL, post).await
    }
    /// The control word with software in control and its wait counts.
    fn initial(&self, raw: u32) -> Result<u32> {
        let value = takeover(raw, self.cfg.clock_wait);
        let value = match self.cfg.ramp {
            Some(cycles) => value.and_then(|v| ramp(v, cycles)),
            None => value,
        };
        value.ok_or(Error::Invalid(Invalid::ClockWait))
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
        let initial = self.initial(raw)?;
        let (reg, old, mask) = match self.cfg.layout.vote {
            Some(v) => {
                if initial != raw {
                    let post = self.cfg.timeouts.post;
                    self.flush(h, self.gdscr(), initial, HW_CONTROL, post)
                        .await?;
                }
                let reg = WORD.at(v.offset, 1);
                (reg, self.word(reg)?, v.mask)
            }
            None => (self.gdscr(), initial, SW_COLLAPSE),
        };
        let value = if on { old & !mask } else { old | mask };
        let mask = if self.cfg.layout.vote.is_some() {
            mask
        } else {
            mask | HW_CONTROL
        };
        self.flush(h, reg, value, mask, hold).await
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
    fn inherits(&self, seen: Status) -> bool {
        match self.cfg.handoff {
            Handoff::Vote => seen.requested,
            // A trigger may have it off at this moment.
            Handoff::Power => seen.powered || seen.requested && seen.hardware,
        }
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
                boot: self.inherits(initial),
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
        let (reg, bit, level) = if self.cfg.layout.complete {
            self.indication(false)
        } else {
            (self.gdscr(), PWR_ON.trailing_zeros(), false)
        };
        wait::bit(
            h,
            Wait::Collapse,
            &self.mmio,
            reg,
            Field::bit(bit),
            level,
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
                boot: self.inherits(self.status()?),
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
