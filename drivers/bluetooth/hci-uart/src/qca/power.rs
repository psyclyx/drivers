//! Bluetooth supply votes and WCN3990 UART power pulses.
//!
//! linux: btpower.c, bt_vreg_info_wcn399x, bluetooth_power,
//! bt_power_vreg_set. The pulses and GPIO sequencing follow hci_qca.c,
//! qca_send_power_pulse, qca_regulator_init and qca_power_off.
//! Wi-Fi may still own the physical rails after Bluetooth unvotes them.
use crate::{
    Fault, Invalid, Result, Wait,
    ctrl::{drain, output},
    error::{gpio, serial},
};
use ::gpio::{Direction, Gpio, Line};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    error::BusError,
    lifecycle::{Votes, enter},
    time::{ms, us},
    wait,
};
use regulator::demand::Demand;
use uart::{Flow, Line as Serial, Uart};

hw::flags! {
    /// Named supplies in power-on order.
    pub struct Supply(u8){
        /// Optional shared switcher.
        SMPS=0,"bt-vdd-smps";
        /// Digital I/O.
        IO=1,"bt-vdd-io";
        /// Digital core.
        CORE=2,"bt-vdd-core";
        /// RF power amplifier.
        PA=3,"bt-vdd-pa";
        /// Crystal.
        XTAL=4,"bt-vdd-xtal";
        /// Optional external clock.
        CLOCK=5,"bt-chip-clock";
    }
}
/// Request to the platform's reference-counted resource owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    /// Release Bluetooth's vote.
    Off,
    /// Platform-defined retention level.
    Retention,
    /// Normal voltage and load.
    Active,
}
impl Level {
    /// Translate a `btpower` regulator level using the platform's active
    /// voltage range in µV and load in µA. Submit the result to the
    /// Bluetooth client's [`regulator::demand::Consumer`] on this supply.
    /// Retention leaves the supply enabled and the maximum voltage in
    /// force. Use `None` for unsupported constraints. Route `CLOCK` to
    /// its clock provider separately.
    ///
    /// linux: btpower.c bt_vreg_enable_retention, bt_vreg_disable.
    pub const fn demand(self, voltage: Option<(u32, u32)>, load_ua: Option<u32>) -> Demand {
        let active = Demand {
            enabled: true,
            voltage,
            load_ua,
        };
        match self {
            Self::Off => Demand::OFF,
            Self::Active => active,
            Self::Retention => active.relaxed(),
        }
    }
}
/// Caller-supplied regulator and GPIO wiring.
#[derive(Debug, Clone, Copy)]
pub struct Plan<P> {
    /// Present rails and optional clock.
    pub present: Supply,
    /// Which votes may be relaxed while in-band sleep is confirmed.
    pub retention: Supply,
    /// Optional push-pull radio enable with immediate level readback.
    pub enable: Option<Line<P>>,
    /// Optional SW_CTRL power-good input.
    pub status: Option<Line<P>>,
}
/// Power timings.
#[derive(Debug, Clone, Copy)]
pub struct PowerTiming {
    /// Pulse transmission and drain bound.
    pub transfer: Bound,
    /// SW_CTRL observation deadline.
    pub ready: Bound,
    /// Settling after the power off pulse.
    pub off: Duration,
    /// Firmware startup after the power on pulse.
    pub on: Duration,
    /// BT_EN level hold.
    pub enable: Duration,
}
impl PowerTiming {
    /// qca_send_power_pulse and qca_regulator_init. Optional status
    /// verification uses a second CMD_TRANS_TIMEOUT.
    pub const LINUX: Self = Self {
        transfer: Bound::new(ms(100), us(10)),
        ready: Bound::new(ms(100), us(100)),
        off: ms(1),
        on: ms(100),
        enable: ms(50),
    };
}
/// Radio power state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerState {
    /// Validated plan.
    Attached,
    /// Acquiring votes or asserting the radio.
    Starting,
    /// Firmware running.
    On,
    /// Updating retention levels.
    Changing,
    /// Votes relaxed.
    Retained,
    /// Driving outputs off or releasing votes.
    Stopping,
    /// No resources held.
    Off,
    /// A power or serial operation failed.
    Failed,
}
hw::staged! {PowerState{
    Attached=>Attached,Starting=>Reset,On=>Running,Changing=>Configured,Retained=>Stopped,
    Stopping=>Running,Off=>Stopped,Failed=>Failed
}}
/// Power owner. Vote callbacks are bounded, idempotent requests for
/// this client. A cancelled callback may already have taken effect.
pub struct Power<P> {
    plan: Plan<P>,
    time: PowerTiming,
    state: PowerState,
    owed: Supply,
    retained: Votes,
    pulse: bool,
}
impl<P: Copy + Eq> Power<P> {
    /// Validate the regulator mask and line ownership.
    pub fn new(plan: Plan<P>, time: PowerTiming) -> Result<Self> {
        if !time.ready.is_paced()
            || !time.transfer.is_paced()
            || plan.present.0 & !0x3f != 0
            || !plan.present.without(Supply::CLOCK).contains(plan.retention)
        {
            return Err(Invalid::Policy.into());
        }
        if let (Some(a), Some(b)) = (plan.enable, plan.status)
            && a.pin == b.pin
        {
            return Err(Invalid::Wake.into());
        }
        Ok(Self {
            plan,
            time,
            state: PowerState::Attached,
            owed: Supply::NONE,
            retained: Votes::new(),
            pulse: false,
        })
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> PowerState {
        self.state
    }
    /// Supplies requiring explicit release, including an interrupted vote.
    #[must_use]
    pub const fn held(&self) -> Supply {
        self.owed
    }
    async fn send<U: Uart + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        u: &mut U,
        h: &H,
        on: bool,
    ) -> Result<()> {
        let (baud, byte, delay) = if on {
            (115_200, 0xfc, self.time.on)
        } else {
            (2400, 0xc0, self.time.off)
        };
        u.set_line(h, Serial::new(baud, Flow::Hold))
            .await
            .map_err(serial)?;
        output(u, h, &[byte], self.time.transfer).await?;
        drain(u, h, self.time.transfer).await?;
        u.set_line(h, Serial::new(baud, Flow::RtsCts))
            .await
            .map_err(serial)?;
        wait::delay(h, delay).await;
        Ok(())
    }
    /// Prepare optional SW_CTRL and enable pins after the host has
    /// selected GPIO mode. A host that has already prepared the pins can
    /// proceed directly to [`Self::start`]. Retry partial failures while
    /// keeping power off.
    /// linux: btpower.c bluetooth_power and bt_configure_gpios.
    pub fn claim(&self, g: &mut (impl Direction<Pin = P, Error: BusError> + ?Sized)) -> Result<()> {
        if !matches!(self.state, PowerState::Attached | PowerState::Off) {
            return Err(Invalid::State.into());
        }
        if let Some(pin) = self.plan.status {
            pin.set_direction(g, None).map_err(gpio)?;
        }
        if let Some(pin) = self.plan.enable {
            pin.output_checked(g, false).map_err(gpio)?;
        }
        Ok(())
    }
    /// Acquire supplies, force an off pulse and power on at 115200.
    /// On error or cancellation, call [`Self::stop`] before retrying.
    pub async fn start<U: Uart + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        g: &mut G,
        vote: &mut impl AsyncFnMut(Supply, Level) -> bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, PowerState::Attached | PowerState::Off) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, PowerState::Starting);
        let r = self.enable(u, h, g, vote).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                PowerState::On
            } else {
                PowerState::Failed
            },
        );
        r
    }
    async fn enable<U: Uart + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        g: &mut G,
        vote: &mut impl AsyncFnMut(Supply, Level) -> bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        for &(rail, ..) in Supply::ALL {
            if self.plan.present.contains(rail) {
                self.owed = self.owed.with(rail);
                if !vote(rail, Level::Active).await {
                    self.owed = self.owed.without(rail);
                    return Err(Fault::Power.into());
                }
            }
        }
        self.pulse = true;
        self.send(u, h, false).await?;
        if let Some(pin) = self.plan.enable {
            pin.write_checked(g, false).map_err(gpio)?;
            wait::delay(h, self.time.enable).await;
            pin.write_checked(g, true).map_err(gpio)?;
            wait::delay(h, self.time.enable).await;
        }
        self.send(u, h, true).await?;
        if let Some(pin) = self.plan.status {
            wait::until(h, Wait::Power, self.time.ready, || match pin.read(g) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(gpio(e))),
            })
            .await??;
        }
        Ok(())
    }
    /// Relax or restore eligible votes with the radio quiesced. A
    /// cancelled or failed change can be retried in either direction.
    pub async fn retention(
        &mut self,
        h: &(impl Diag + ?Sized),
        enable: bool,
        vote: &mut impl AsyncFnMut(Supply, Level) -> bool,
    ) -> Result<()> {
        if !matches!(
            self.state,
            PowerState::On | PowerState::Retained | PowerState::Changing
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, PowerState::Changing);
        let level = if enable {
            Level::Retention
        } else {
            Level::Active
        };
        for &(rail, ..) in Supply::ALL {
            // Each flag is a distinct single-bit mask no larger than 32.
            if self.plan.retention.contains(rail)
                && !self
                    .retained
                    .set(rail.0, enable, async || vote(rail, level).await)
                    .await
            {
                return Err(Fault::Power.into());
            }
        }
        enter(
            h,
            &mut self.state,
            if enable {
                PowerState::Retained
            } else {
                PowerState::On
            },
        );
        Ok(())
    }
    /// Send the 2400-baud off pulse and release resources in reverse.
    /// Recover the UART first if a line change was interrupted.
    pub async fn stop<U: Uart + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        g: &mut G,
        vote: &mut impl AsyncFnMut(Supply, Level) -> bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if matches!(self.state, PowerState::Retained | PowerState::Changing) {
            self.retention(h, false, vote).await?;
        }
        enter(h, &mut self.state, PowerState::Stopping);
        if self.pulse {
            self.send(u, h, false).await?;
            if let Some(pin) = self.plan.enable {
                pin.write_checked(g, false).map_err(gpio)?;
            }
            self.pulse = false;
        }
        self.release(h, vote).await
    }
    /// Release remaining votes after an independently confirmed hardware
    /// power-off, e.g. recovery from loss of the serial engine.
    pub async fn after_power_off(
        &mut self,
        h: &(impl Diag + ?Sized),
        vote: &mut impl AsyncFnMut(Supply, Level) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, PowerState::Stopping);
        self.pulse = false;
        self.release(h, vote).await
    }
    async fn release(
        &mut self,
        h: &(impl Diag + ?Sized),
        vote: &mut impl AsyncFnMut(Supply, Level) -> bool,
    ) -> Result<()> {
        for &(rail, ..) in Supply::ALL.iter().rev() {
            if self.owed.contains(rail) {
                if !vote(rail, Level::Off).await {
                    return Err(Fault::Power.into());
                }
                self.owed = self.owed.without(rail);
            }
        }
        self.retained = Votes::new();
        enter(h, &mut self.state, PowerState::Off);
        Ok(())
    }
}
