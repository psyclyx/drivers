//! External supply control. Linux `slg51002_i2c_probe`,
//! `slg51002_power_on`, `slg51002_power_off` and the idle timer.
use crate::{
    Controller, Error, Fault, Invalid, Patch, Result, State,
    regs::{GPIO1_CTRL, SYSCTL_MATRIX_CONF_A},
};
use core::time::Duration;
use gpio::{Gpio, Input, Line, Output, output::Local};
use hw::{Diag, Instant, Sleep, lifecycle::enter};
use i2c::I2c;
use regulator::Settle;

/// External signals supplied by the caller. Logical true means enabled.
#[derive(Debug, Clone, Copy)]
pub struct PowerLines<P> {
    /// Optional upstream buck-boost converter.
    pub buck_boost: Option<Line<P>>,
    /// Optional upstream buck.
    pub buck: Option<Line<P>>,
    /// Chip select.
    pub select: Line<P>,
    /// Optional power-up request.
    pub power_up: Option<Line<P>>,
}

// Order follows slg51002_i2c_probe and slg51002_i2c_remove.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Gate {
    Boost,
    Buck,
    Select,
    Up,
}
impl Gate {
    fn bit(self) -> u8 {
        1 << (self as u8)
    }
    fn delay(self, t: crate::Timeouts, on: bool) -> Duration {
        match self {
            Self::Select => t.select,
            Self::Boost | Self::Buck if on => t.supply,
            _ => t.settle,
        }
    }
}

impl<P: Copy> PowerLines<P> {
    fn line(self, gate: Gate) -> Option<Line<P>> {
        match gate {
            Gate::Boost => self.buck_boost,
            Gate::Buck => self.buck,
            Gate::Select => Some(self.select),
            Gate::Up => self.power_up,
        }
    }
}

#[derive(Default)]
pub(crate) struct Power {
    // None for a caller-powered device. After the first managed GPIO
    // access, retain even uncertain writes until a confirmed release.
    held: Option<u8>,
    wait: Settle,
    raised: u8,
    releasing: Option<Gate>,
    addressed: bool,
}

impl Power {
    pub(crate) async fn external<H: Sleep + ?Sized>(&mut self, h: &H, select: Duration) {
        self.wait.finish(h).await;
        self.held = None;
        self.releasing = None;
        self.raised = 0;
        self.addressed = true;
        self.wait.arm(select);
        self.wait.finish(h).await;
    }
}

const STEPS: [Gate; 4] = [Gate::Boost, Gate::Buck, Gate::Select, Gate::Up];

impl Controller {
    /// Deadline for the next inactivity check. The caller owns scheduling
    /// and may keep the part powered indefinitely.
    #[must_use]
    pub fn idle_deadline(&self) -> Option<Instant> {
        (self.state == State::Ready).then(|| self.last + self.cfg.timeouts.idle)
    }

    async fn outputs_idle<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        if self.byte(b, h, SYSCTL_MATRIX_CONF_A).await? != 0 {
            return Ok(false);
        }
        if self.cfg.mode.has_switches() {
            let outputs: [u8; 4] = self.read(b, h, GPIO1_CTRL).await?;
            if outputs != [0; 4] {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Verify no resource is active. The check itself starts another
    /// inactivity interval if the device stays powered.
    pub async fn can_suspend<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        self.ready()?;
        self.outputs_idle(b, h).await
    }

    /// Close any interrupted protected access and check all outputs
    /// before releasing the adapter. Physical lines are unchanged.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.power.wait.finish(h).await;
        match self.state {
            State::Attached | State::Stopped => {}
            State::Gone => return Err(Error::Gone),
            _ if !self.power.addressed => {}
            _ => {
                self.normalize(b, h).await?;
                if !self.outputs_idle(b, h).await? {
                    return Err(Invalid::Busy.into());
                }
            }
        }
        self.power.addressed = false;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Lend a separate bus and GPIO provider for power sequencing.
    /// Configure the pins for GPIO output before the first call. Keep
    /// the same wiring across a suspend, interrupted operation or retry.
    pub fn power_port<'a, R: ?Sized, G, P: Copy>(
        &'a mut self,
        bus: &'a mut R,
        pins: &'a mut G,
        lines: PowerLines<P>,
    ) -> Port<'a, P, R, G>
    where
        G: Input<R, Pin = P> + Output<R, Pin = P> + ?Sized,
    {
        Port {
            ctrl: self,
            bus,
            pins,
            lines,
        }
    }
    /// Enable available upstream converters, assert CS, initialize
    /// protected fields, assert PU and discover voltage limits. On
    /// failure the caller retains the asserted lines for recovery.
    pub async fn power_on<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
        lines: PowerLines<G::Pin>,
        init: &[Patch],
    ) -> Result<()> {
        self.power_port(&mut (), &mut Local(g), lines)
            .power_on(b, h, init)
            .await
    }

    /// Stop idle outputs and release the optional upstream lines, keeping
    /// CS asserted. Resume with [power_on](Self::power_on) and the same
    /// wiring. A cancelled suspend can be retried or fully powered off.
    // linux: slg51002_power_off
    pub async fn suspend<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
        lines: PowerLines<G::Pin>,
    ) -> Result<()> {
        self.power_port(&mut (), &mut Local(g), lines)
            .suspend(b, h)
            .await
    }

    /// Confirm the matrix and GPIOs are idle, then power down in reverse
    /// order. On host removal, leave the power decision to the caller.
    pub async fn power_off<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
        lines: PowerLines<G::Pin>,
    ) -> Result<()> {
        self.power_port(&mut (), &mut Local(g), lines)
            .power_off(b, h)
            .await
    }
}

/// Power control with a bus-backed provider. Use [Controller::power_port].
/// The controller retains supply progress when this borrow ends.
pub struct Port<'a, P, R: ?Sized, G: ?Sized> {
    ctrl: &'a mut Controller,
    bus: &'a mut R,
    pins: &'a mut G,
    lines: PowerLines<P>,
}

impl<P: Copy, R: ?Sized, G: ?Sized> Port<'_, P, R, G>
where
    G: Input<R, Pin = P> + Output<R, Pin = P>,
{
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        gate: Gate,
        high: bool,
    ) -> Result<()> {
        let bit = gate.bit();
        let mask = self.ctrl.power.held.unwrap_or(0);
        if !high && mask & bit == 0 {
            return Ok(());
        }
        let Some(line) = self.lines.line(gate) else {
            if mask & bit != 0 {
                return Err(Invalid::State.into());
            }
            return Ok(());
        };
        // Recheck previously accepted outputs. A lost supply during
        // idle requires a new assertion and the cold-start interval.
        if high && self.ctrl.power.raised & bit != 0 {
            let live = line
                .sense(self.pins, self.bus, h)
                .await
                .map_err(|_| Fault::Gpio.into());
            if self.ctrl.observe(h, live)? {
                return Ok(());
            }
        }
        if high || self.ctrl.power.releasing != Some(gate) {
            // A failed or interrupted GPIO write might have reached
            // the pad. Reserve its interval before lending the bus.
            self.ctrl.power.held = Some(mask | bit);
            self.ctrl.power.raised &= !bit;
            self.ctrl
                .power
                .wait
                .arm(gate.delay(self.ctrl.cfg.timeouts, high));
            let r = line
                .drive(self.pins, self.bus, h, high)
                .await
                .map_err(|_| Fault::Gpio.into());
            self.ctrl.observe(h, r)?;
            if high {
                self.ctrl.power.raised |= bit;
            }
            self.ctrl.power.releasing = (!high).then_some(gate);
            self.ctrl.power.wait.finish(h).await;
        }
        self.ctrl.power.releasing = None;
        let level = line
            .sense(self.pins, self.bus, h)
            .await
            .map_err(|_| Fault::Gpio.into());
        if self.ctrl.observe(h, level)? != high {
            return self.ctrl.observe(h, Err(Fault::Gpio.into()));
        }
        if !high {
            self.ctrl.power.held = Some(mask & !bit);
        }
        Ok(())
    }
    /// Enable available upstream converters, assert CS, initialize
    /// protected fields, assert PU and discover voltage limits. On
    /// failure the caller retains the asserted lines for recovery.
    pub async fn power_on<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        init: &[Patch],
    ) -> Result<()> {
        self.ctrl.begin(h)?;
        self.ctrl.power.wait.finish(h).await;
        self.ctrl.power.releasing = None;
        for gate in [Gate::Boost, Gate::Buck, Gate::Select] {
            self.drive(h, gate, true).await?;
        }
        self.ctrl.power.addressed = true;
        let revision = self.ctrl.identify(b, h, init).await?;
        self.drive(h, Gate::Up, true).await?;
        self.ctrl.discover(b, h, revision).await
    }
    /// Stop idle outputs and release the optional upstream lines, keeping
    /// CS asserted. Resume with [power_on](Self::power_on) and the same
    /// wiring. A cancelled suspend can be retried or fully powered off.
    // linux: slg51002_power_off
    pub async fn suspend<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        match self.ctrl.state {
            State::Suspended => return Ok(()),
            State::Ready | State::Suspending => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        self.ctrl.stop(b, h).await?;
        enter(h, &mut self.ctrl.state, State::Suspending);
        self.release(h, true).await?;
        enter(h, &mut self.ctrl.state, State::Suspended);
        Ok(())
    }

    async fn release<H: Sleep + Diag + ?Sized>(&mut self, h: &H, keep_select: bool) -> Result<()> {
        // A caller that drove the lines before start_with can hand them
        // to us for shutdown. Managed power_on already recorded its steps.
        self.ctrl.power.held.get_or_insert_with(|| {
            STEPS
                .into_iter()
                .filter(|&gate| self.lines.line(gate).is_some())
                .fold(0, |m, gate| m | gate.bit())
        });
        // A full shutdown can follow a cancelled idle transition.
        // Verify its last write before releasing any other line.
        if let Some(gate) = self.ctrl.power.releasing {
            self.drive(h, gate, false).await?;
        }
        for gate in STEPS.into_iter().rev() {
            if keep_select && matches!(gate, Gate::Select) {
                continue;
            }
            self.drive(h, gate, false).await?;
        }
        Ok(())
    }

    /// Confirm the matrix and GPIOs are idle, then power down in reverse
    /// order. On host removal, leave the power decision to the caller.
    pub async fn power_off<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.ctrl.state == State::Attached {
            return Err(Invalid::State.into());
        }
        self.ctrl.stop(b, h).await?;
        self.release(h, false).await
    }
}
