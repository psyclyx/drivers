//! Power history, identity and PMIC interrupt masks.
use crate::error::bus;
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    bank::{METER, PM, TOP},
};
use core::time::Duration;
use hw::{Bound, Diag, Sleep};
use hw::{
    lifecycle::enter,
    time::{ms, us},
};
use i2c::{Client, I2c};

// Only for stable read/write controls. Keep the adapter's atomic ACPM
// update when available. Some registers are shared with other rails.
pub(crate) async fn field<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    bank: Client,
    reg: u8,
    mask: u8,
    bits: u8,
) -> Result<()> {
    if mask == u8::MAX {
        bank.write_reg8(b, h, reg, bits).await.map_err(bus)?;
    } else {
        b.write_masked8(h, bank.addr, reg, mask, bits)
            .await
            .map_err(bus)?;
    }
    if bank.read_reg8(b, h, reg).await.map_err(bus)? & mask != bits & mask {
        return Err(Fault::Readback(reg).into());
    }
    Ok(())
}

const CHIPID: u8 = 0x0b;
const IBIM1: u8 = 0x0f;
const METER_INT1M: u8 = 4;
/// Register layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chip {
    /// Main PMIC with RTC.
    S2mpg14,
    /// Secondary PMIC with NTC inputs.
    S2mpg15,
}

impl Chip {
    pub(crate) const fn main(self) -> bool {
        matches!(self, Self::S2mpg14)
    }
    pub(crate) const fn groups(self) -> (usize, usize) {
        if self.main() { (5, 2) } else { (4, 4) }
    }
    /// All implemented interrupt bits, first PMIC then meter, in register order.
    pub const fn sources(self) -> u64 {
        match self {
            Self::S2mpg14 => 0x003f_fd61_ff8f_ffff,
            Self::S2mpg15 => 0xffff_3fff_ffff_e8fb,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before probe.
    Attached,
    /// Programming interrupt delivery.
    Starting,
    /// Thermistor setup or a reset temporarily owns the shared ODPM meter.
    Thermistors,
    /// Bus available.
    Running,
    /// Inherited masks restored.
    Stopped,
    /// Reprobe required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Thermistors => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// PMIC latch, reset and thermistor timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum inactive RTC update pulse.
    pub rtc_clear: Duration,
    /// Time for the RTC transfer into or out of shadow registers.
    pub rtc_latch: Duration,
    /// Gap between resetting the meter and re-enabling it.
    pub meter_reset: Duration,
    /// Inter-write delay during thermistor configuration.
    pub ntc_step: Duration,
    /// Settling time after enabling the thermistor channels.
    pub ntc_enable: Duration,
    /// One shared budget for the first conversion on every active channel.
    pub ntc_ready: Bound,
    /// Readback budget for retained battery protection flags.
    pub retained: Bound,
}
impl Timeouts {
    /// linux: s2mpg14-rtc, ODPM meter and s2mpg15_spmic_set_ntc_channels.
    pub const LINUX: Self = Self {
        rtc_clear: us(50),
        rtc_latch: ms(1),
        meter_reset: us(2),
        ntc_step: us(100),
        ntc_enable: ms(50),
        ntc_ready: Bound::new(ms(64_000), ms(50)),
        // linux: write_ocp_timeout_flag, five observations at 5 ms spacing.
        retained: Bound::new(ms(20), ms(5)),
    };
}

/// PMIC identification, interrupt routing and timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Register layout.
    pub chip: Chip,
    /// Require this exact CHIPID byte if supplied.
    pub expected_revision: Option<u8>,
    /// Active high interrupt enables as in [`Chip::sources`].
    pub enabled: u64,
    /// Timing of child functions.
    pub timeouts: Timeouts,
}

/// Latched power transition causes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct History {
    /// PWRONSRC on the main PMIC.
    pub on: Option<u8>,
    /// OFFSRC1 and OFFSRC2.
    pub off: u16,
}

#[derive(Clone, Copy)]
struct Masks {
    sources: u64,
    top: u8,
}
impl Masks {
    fn for_chip(chip: Chip, enabled: u64) -> Self {
        let pm = (1u64 << (8 * chip.groups().0)) - 1;
        Self {
            sources: !enabled,
            top: u8::from(enabled & pm == 0) | (u8::from(enabled & !pm == 0) << 1),
        }
    }
}
/// The exclusive owner of the PMIC's interrupt masks.
pub struct Controller {
    cfg: Config,
    pub(crate) state: State,
    pub(crate) meter_recovery: Option<crate::ntc::Recovery>,
    inherited: Option<Masks>,
    pub(crate) settle: regulator::Settle,
    pub(crate) pending: u64,
}
impl Controller {
    /// Attach without device access.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            inherited: None,
            settle: regulator::Settle::new(),
            pending: 0,
            meter_recovery: None,
        }
    }
    /// Timing selected at attach.
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// Selected variant.
    pub const fn chip(&self) -> Chip {
        self.cfg.chip
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active high interrupt enables.
    pub const fn enabled(&self) -> u64 {
        self.cfg.enabled
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    fn validate(&self, enabled: u64) -> Result<()> {
        if enabled & !self.chip().sources() == 0 {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::Mask))
        }
    }
    /// Identify and save masks before taking over interrupt delivery.
    /// No rail, pin, clock or watchdog programming is implicit.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.validate(self.enabled())?;
        self.settle.finish(h).await;
        self.recover_ntc(b, h).await?;
        enter(h, &mut self.state, State::Starting);
        let result = self.probe(b, h).await;
        self.finish(h, result.is_ok(), State::Running);
        result
    }
    async fn probe<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        let rev = TOP.read_reg8(b, h, CHIPID).await.map_err(bus)?;
        if self.cfg.expected_revision.is_some_and(|x| x != rev) {
            return Err(Error::Unsupported(Unsupported::Id(rev)));
        }
        if self.inherited.is_none() {
            self.inherited = Some(self.masks(b, h).await?);
        }
        self.apply(b, h, Masks::for_chip(self.chip(), self.enabled()))
            .await?;
        Ok(rev)
    }
    async fn masks<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Masks> {
        let top = TOP.read_reg8(b, h, IBIM1).await.map_err(bus)?;
        let mut bytes = [0; 8];
        let (pm, meter) = self.chip().groups();
        PM.write_read(b, h, &[pm as u8], &mut bytes[..pm])
            .await
            .map_err(bus)?;
        METER
            .write_read(b, h, &[METER_INT1M], &mut bytes[pm..pm + meter])
            .await
            .map_err(bus)?;
        Ok(Masks {
            top,
            sources: u64::from_le_bytes(bytes),
        })
    }
    async fn apply<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        masks: Masks,
    ) -> Result<()> {
        // Gate both regions before touching their individual masks.
        b.write_masked8(h, TOP.addr, IBIM1, 3, 3)
            .await
            .map_err(bus)?;
        if TOP.read_reg8(b, h, IBIM1).await.map_err(bus)? & 3 != 3 {
            return Err(Fault::Readback(IBIM1).into());
        }
        let (pm, meter) = self.chip().groups();
        let src = masks.sources.to_le_bytes();
        let mut buf = [0; 6];
        buf[0] = pm as u8;
        buf[1..=pm].copy_from_slice(&src[..pm]);
        PM.send(b, h, &buf[..=pm]).await.map_err(bus)?;
        buf[0] = METER_INT1M;
        buf[1..=meter].copy_from_slice(&src[pm..pm + meter]);
        METER.send(b, h, &buf[..=meter]).await.map_err(bus)?;
        // Verify implemented sources before reopening either parent.
        // Reserved bits need not retain the written values.
        let readback = self.masks(b, h).await?;
        let changed = (readback.sources ^ masks.sources) & self.chip().sources();
        if changed != 0 {
            let group = changed.trailing_zeros() as usize / 8;
            let reg = if group < pm {
                pm + group
            } else {
                usize::from(METER_INT1M) + group - pm
            };
            return Err(Fault::Readback(reg as u8).into());
        }
        if readback.top & 3 != 3 {
            return Err(Fault::Readback(IBIM1).into());
        }
        if masks.top & 3 != 3 {
            b.write_masked8(h, TOP.addr, IBIM1, 3, masks.top & 3)
                .await
                .map_err(bus)?;
            if TOP.read_reg8(b, h, IBIM1).await.map_err(bus)? & 3 != masks.top & 3 {
                return Err(Fault::Readback(IBIM1).into());
            }
        }
        Ok(())
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized), ok: bool, next: State) {
        enter(h, &mut self.state, if ok { next } else { State::Failed });
    }
    /// Change the run or wake mask. Recover from a failed or cancelled
    /// update with [`Self::start`]. The last successful mask is retained.
    pub async fn set_interrupts<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: u64,
    ) -> Result<()> {
        self.running()?;
        self.validate(enabled)?;
        enter(h, &mut self.state, State::Starting);
        let result = self
            .apply(b, h, Masks::for_chip(self.chip(), enabled))
            .await;
        if result.is_ok() {
            self.cfg.enabled = enabled;
        }
        self.finish(h, result.is_ok(), State::Running);
        result
    }
    /// Restore inherited masks, leaving supplies and timekeeping alone.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.settle.finish(h).await;
        self.recover_ntc(b, h).await?;
        let Some(inherited) = self.inherited else {
            enter(h, &mut self.state, State::Stopped);
            return Ok(());
        };
        enter(h, &mut self.state, State::Starting);
        let result = self.apply(b, h, inherited).await;
        if result.is_ok() {
            self.inherited = None;
            self.pending = 0;
        }
        self.finish(h, result.is_ok(), State::Stopped);
        result
    }
    /// Snapshot the PMIC's power on and off history.
    pub async fn history<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<History> {
        self.running()?;
        let mut bytes = [0; 3];
        let main = self.chip().main();
        let (offset, start) = if main { (0x0c, 0) } else { (0x09, 1) };
        PM.write_read(b, h, &[offset], &mut bytes[start..])
            .await
            .map_err(bus)?;
        Ok(History {
            on: main.then_some(bytes[0]),
            off: u16::from_le_bytes([bytes[1], bytes[2]]),
        })
    }
}
