//! Finite GPIO and provider sequences, kept in the owner across waits.
//! linux: modem_ctrl_s5100.c gpio_power_*, power_*, register_pcie,
//! start_normal_boot, start_dump_boot_partial and s5100_power*pcie.
use super::{
    Boot, Controller, Flags as F, Function, Link, Operation, Request as R, Reset, Resources, State,
    timing::Delay as D,
};
use crate::{Invalid, Result, Signal as S, Speed, Unsupported, Wait};

const STEPS: usize = 40;

#[derive(Clone, Copy)]
pub(super) enum Step {
    Set(S, bool, D),
    Delay(D),
    Call(R),
    Wait(Wait),
    SampleWarm,
    Toggle,
    Untoggle,
    CheckActive,
    KeepLink,
    SampleWake,
    RequestWake,
}
use Step::{Call, Delay, Set};

pub(super) struct Plan {
    pub operation: Operation,
    pub target: State,
    pub pending: Option<R>,
    pub deadline: Option<hw::Instant>,
    pub sampled: bool,
    pub changed: bool,
    pub active: Option<bool>,
    pub ack: bool,
    commands: [Step; STEPS],
    pc: u8,
    len: u8,
}
impl Plan {
    fn new(operation: Operation, target: State) -> Self {
        Self {
            operation,
            target,
            pending: None,
            deadline: None,
            sampled: false,
            changed: false,
            active: None,
            ack: false,
            commands: [Delay(D::None); STEPS],
            pc: 0,
            len: 0,
        }
    }
    fn push(&mut self, step: Step) -> Result<()> {
        *self
            .commands
            .get_mut(usize::from(self.len))
            .ok_or(Invalid::Sequence)? = step;
        self.len += 1;
        Ok(())
    }
    fn add(&mut self, steps: &[Step]) -> Result<()> {
        for step in steps {
            self.push(*step)?;
        }
        Ok(())
    }
    pub(super) fn current(&self) -> Option<Step> {
        (self.pc < self.len).then(|| self.commands[usize::from(self.pc)])
    }
    pub(super) fn advance(&mut self) {
        self.pc += 1;
        self.deadline = None;
        self.sampled = false;
    }
    pub(super) fn finish(&mut self) {
        self.pc = self.len;
    }

    fn off(&mut self, warm: bool, clock: bool) -> Result<()> {
        if !warm {
            return self.add(&[
                Set(S::Reset, true, D::Simple),
                Set(S::Power, false, D::None),
            ]);
        }
        self.add(&[
            Set(S::Wake, true, D::Kick),
            Set(S::Wake, false, D::None),
            Set(S::Reset, true, D::None),
        ])?;
        if clock {
            self.push(Call(R::ClockRestart))?;
        }
        self.add(&[
            Set(S::Warm, true, D::None),
            Set(S::Power, false, D::Hold),
            Set(S::Pmic, true, D::Off),
        ])
    }
    fn cycle(&mut self, warm: bool, clock: bool) -> Result<()> {
        self.off(warm, clock)?;
        if warm {
            self.add(&[
                Set(S::Pmic, false, D::Rise),
                Set(S::Power, true, D::Rise),
                Set(S::Reset, false, D::Rise),
                Set(S::Warm, false, D::None),
            ])
        } else {
            self.add(&[
                Delay(D::Gap),
                Set(S::Power, true, D::Simple),
                Set(S::Reset, false, D::Simple),
            ])
        }
    }
    fn dump(&mut self, flags: F, silent: bool) -> Result<()> {
        if flags.contains(F::DUMP_TOGGLE) {
            self.add(&[
                Set(S::Dump, true, D::Announce),
                Step::Toggle,
                Step::Untoggle,
            ])
        } else {
            self.push(Set(S::Dump, !silent, D::None))
        }
    }
    fn warm_reset(&mut self) -> Result<()> {
        self.add(&[
            Step::SampleWarm,
            Set(S::Pmic, false, D::Pmic),
            Set(S::Warm, true, D::None),
            Delay(D::Asserted),
            Step::Wait(Wait::Warm),
            Set(S::Pmic, true, D::Pmic),
            Set(S::Warm, false, D::Warm),
        ])
    }
    fn save(&mut self, held: Resources, lost: bool) -> Result<()> {
        if held.vectors {
            self.push(Call(R::Vectors(false)))?;
        }
        if held.l1 && !lost {
            self.push(Call(R::L1(false)))?;
        }
        if held.live {
            self.push(Call(R::Function(if lost {
                Function::Contain
            } else {
                Function::Suspend
            })))?;
        }
        Ok(())
    }
    fn down(&mut self) -> Result<()> {
        self.add(&[Set(S::Wake, false, D::Link), Call(R::Root(None))])
    }
    fn quiesce(&mut self, held: Resources, lost: bool) -> Result<()> {
        self.save(held, lost)?;
        if held.root.is_some() {
            self.down()?;
        }
        Ok(())
    }
    fn register(&mut self, held: Resources) -> Result<()> {
        if !held.access {
            self.push(Call(R::Access(true)))?;
        }
        self.push(Delay(D::Register))?;
        self.up(
            Link::Rom,
            if held.assigned {
                Function::RestoreBoot
            } else {
                Function::Attach
            },
            false,
            false,
        )
    }
    fn up(&mut self, link: Link, function: Function, l1: bool, ack: bool) -> Result<()> {
        if link != Link::Rom {
            self.push(Set(S::Wake, true, D::Link))?;
        }
        self.add(&[Call(R::Root(Some(link))), Call(R::Function(function))])?;
        if l1 {
            self.push(Call(R::L1(true)))?;
        }
        self.push(Call(R::Vectors(true)))?;
        if ack {
            self.push(Call(R::LinkAck))?;
        }
        Ok(())
    }
    fn activity(&mut self, active: bool) -> Result<()> {
        self.add(&[Call(R::Time), Set(S::Active, active, D::None)])
    }
    fn active(&mut self, partial: bool) -> Result<()> {
        self.add(&[Set(S::Active, true, D::None), Set(S::Dump, false, D::None)])?;
        if partial {
            self.push(Set(S::Partial, false, D::None))?;
        }
        Ok(())
    }
}
impl<P: Copy + Eq> Controller<P> {
    fn reset_plan(&self, p: &mut Plan, reset: Reset) -> Result<()> {
        let flags = self.cfg.flags;
        if matches!(reset, Reset::Warm | Reset::Cold) {
            p.push(Delay(D::Reset))?;
        }
        p.quiesce(self.held, self.lost)?;
        if let Reset::Dump { silent, .. } = reset {
            p.dump(flags, silent)?;
        } else {
            p.push(Set(S::Dump, false, D::None))?;
        }
        let warm = self.cfg.pins.warm.is_some();
        match reset {
            Reset::Partial => {
                if self.cfg.pins.partial.is_none() {
                    return Err(Unsupported::Signal(S::Partial).into());
                }
                if !self.held.assigned {
                    return Err(Invalid::State.into());
                }
                p.add(&[
                    Set(S::Partial, true, D::Partial),
                    Set(S::Partial, false, D::Partial),
                ])?;
            }
            Reset::Cold | Reset::Dump { cold: true, .. } => {
                p.cycle(warm, self.ever && flags.contains(F::DCXO))?;
            }
            Reset::Warm | Reset::Dump { cold: false, .. } => {
                if !warm {
                    return Err(Unsupported::Signal(S::Warm).into());
                }
                p.warm_reset()?;
            }
        }
        if matches!(reset, Reset::Warm | Reset::Dump { .. }) && flags.contains(F::PMIC) {
            p.push(Call(R::PmicReset))?;
        }
        p.push(Set(S::Active, true, D::None))?;
        p.target = State::Powered;
        Ok(())
    }
    fn boot_plan(&self, p: &mut Plan, boot: Boot) -> Result<()> {
        match self.state {
            State::Rom if boot != Boot::Partial => {
                // A peer already awake after the drain interval keeps
                // the existing link (s5100_poweroff_pcie force_off=false).
                p.add(&[Delay(D::Drain), Step::KeepLink])?;
                p.quiesce(self.held, false)?;
                p.push(Step::Wait(Wait::Wake))?;
                p.up(
                    Link::Runtime(Speed::Maximum),
                    Function::RestoreRuntime,
                    false,
                    boot == Boot::Normal,
                )?;
            }
            State::Powered if boot == Boot::Partial && self.partial => {
                p.push(Step::Wait(Wait::Wake))?;
                p.up(
                    Link::Runtime(Speed::Maximum),
                    Function::RestoreRuntime,
                    false,
                    true,
                )?;
            }
            State::Powered if boot != Boot::Partial && !self.partial => {
                // External image delivery (e.g. SPI) precedes PCI registration.
                p.push(Step::Wait(Wait::Wake))?;
                p.register(self.held)?;
            }
            _ => return Err(Invalid::State.into()),
        }
        p.target = if boot == Boot::Normal {
            State::Booting
        } else {
            State::Dump
        };
        Ok(())
    }
    fn stop_plan(&self, p: &mut Plan, shutdown: bool) -> Result<()> {
        let flags = self.cfg.flags;
        if shutdown {
            p.push(Step::Wait(Wait::Active))?;
        }
        p.save(self.held, self.lost)?;
        if shutdown && flags.contains(F::DCXO) {
            p.add(&[Set(S::Reset, true, D::Off), Call(R::ClockShutdown)])?;
        }
        let link_first = !shutdown || flags.contains(F::LINK_FIRST);
        if self.held.root.is_some() && link_first {
            p.down()?;
        }
        p.off(self.cfg.pins.warm.is_some(), false)?;
        if self.held.root.is_some() && !link_first {
            p.down()?;
        }
        if self.held.assigned {
            p.push(Call(R::Function(Function::Detach)))?;
        }
        if self.held.access {
            p.push(Call(R::Access(false)))?;
        }
        p.add(&[Set(S::Dump, false, D::None), Set(S::Active, false, D::None)])?;
        p.target = State::Stopped;
        Ok(())
    }
    pub(super) fn plan(&self, op: Operation) -> Result<Plan> {
        let flags = self.cfg.flags;
        let state = self.state;
        let running = matches!(state, State::Asleep | State::Online);
        let off = matches!(state, State::New | State::Stopped);
        if self.runtime.suspended && !matches!(op, Operation::SystemResume | Operation::Stop) {
            return Err(Invalid::State.into());
        }
        let mut p = Plan::new(op, state);
        match op {
            Operation::Start if off => {
                p.active(self.cfg.pins.partial.is_some())?;
                p.cycle(
                    self.cfg.pins.warm.is_some(),
                    self.ever && flags.contains(F::DCXO),
                )?;
                p.target = State::Powered;
            }
            Operation::Reset(kind) if !off => self.reset_plan(&mut p, kind)?,
            Operation::Rom if state == State::Powered && !self.partial => {
                p.register(self.held)?;
                p.target = State::Rom;
            }
            Operation::Boot(boot) => self.boot_plan(&mut p, boot)?,
            Operation::Wake if state == State::Asleep => self.wake_plan(&mut p, false)?,
            Operation::Recover if state == State::Lost => self.wake_plan(&mut p, true)?,
            Operation::Sleep if state == State::Online => {
                p.quiesce(self.held, false)?;
                p.target = State::Asleep;
            }
            Operation::Speed(speed) if state == State::Online => {
                if self.held.root.map(Link::speed) != Some(speed) {
                    p.push(Call(R::Speed(speed)))?;
                }
            }
            Operation::L1(on) if running => {
                if on && flags.contains(F::NO_L1) {
                    return Err(Unsupported::Policy.into());
                }
                if state == State::Online && self.held.l1 != on {
                    p.push(Call(R::L1(on)))?;
                }
            }
            Operation::Suspend if running => {
                if !flags.contains(F::DISPLAY) {
                    p.activity(false)?;
                }
            }
            Operation::SystemResume if running && self.runtime.suspended => {
                p.push(Call(R::RestoreAccess))?;
                if !flags.contains(F::DISPLAY) {
                    p.activity(true)?;
                }
                p.push(Step::SampleWake)?;
            }
            Operation::Display(on) if running && flags.contains(F::DISPLAY) => p.activity(on)?,
            Operation::AnnounceDump if running => {
                p.push(Step::CheckActive)?;
                p.dump(flags, false)?;
            }
            Operation::Shutdown if !off => self.stop_plan(&mut p, true)?,
            Operation::Stop => self.stop_plan(&mut p, false)?,
            _ => return Err(Invalid::State.into()),
        }
        Ok(p)
    }
    fn wake_plan(&self, p: &mut Plan, recover: bool) -> Result<()> {
        if recover {
            p.quiesce(self.held, true)?;
            p.push(Step::RequestWake)?;
        }
        let speed = if self.cfg.flags.contains(F::ADAPTIVE) {
            Speed::Minimum
        } else {
            Speed::Maximum
        };
        p.push(Step::Wait(Wait::Wake))?;
        p.up(
            Link::Runtime(speed),
            Function::RestoreRuntime,
            self.l1_allowed(),
            true,
        )?;
        p.target = State::Online;
        Ok(())
    }
}
