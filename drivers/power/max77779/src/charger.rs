//! Buck and input-path control. linux: max77779_charger.c.
//! The host supplies thermal policy, charge-pump arbitration, COP limits,
//! source contract and external paths. Do not enable until all agree.
use crate::{Error, Fault, Invalid, Result, Unsupported, error::bus};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::{Addr, Client, I2c};

const INT: u8 = 0xb0;
pub(crate) const MASK: u8 = 0xb3;
const INT_OK: u8 = 0xb6;
pub(crate) const MODE: u8 = 0xbc;
pub(crate) const CURRENT: u8 = 0xbe;
const VOLTAGE: u8 = 0xc0;
pub(crate) const CHGIN: u8 = 0xc5;
pub(crate) const WCIN: u8 = 0xc6;
pub(crate) const SELECT: u8 = 0xc8;
pub(crate) const BUCK: u8 = 4;
pub(crate) const CHARGE: u8 = 5;
/// Power input, selected after the external path has been established.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input {
    /// CHGIN.
    Wired,
    /// WCIN.
    Wireless,
}
impl Input {
    pub(crate) const fn select(self) -> u8 {
        match self {
            Self::Wired => 0x20,
            Self::Wireless => 0x40,
        }
    }
}
/// Maximum negotiated rates. Codes are rounded down.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Active input.
    pub input: Input,
    /// Input current, 100000..=3200000 µA.
    pub input_ua: u32,
    /// Charge current, 200000..=4000000 µA.
    pub charge_ua: u32,
    /// Constant voltage, 3800000..=4550000 µV.
    pub voltage_uv: u32,
}
/// REG04 charge-voltage code.
pub const fn voltage(uv: u32) -> Option<u8> {
    match uv {
        3_800_000..=3_999_999 => Some(0x38 + ((uv - 3_800_000) / 100_000) as u8),
        4_000_000..=4_550_000 => Some(((uv - 4_000_000) / 10_000) as u8),
        _ => None,
    }
}
/// Lowest supported fast charge threshold in microamps.
pub const MIN_CURRENT_UA: u32 = 200_000;
/// REG02 charge-current code.
pub const fn current(ua: u32) -> Option<u8> {
    match ua {
        MIN_CURRENT_UA..=3_999_999 => Some(3 + ((ua - MIN_CURRENT_UA) / 66_670) as u8),
        4_000_000 => Some(60),
        _ => None,
    }
}
/// REG09/10 input current limit, excluding the automatic control flag.
pub const fn input(ua: u32) -> Option<u8> {
    match ua {
        100_000..=124_999 => Some(1),
        125_000..=3_200_000 => Some(4 + ((ua - 125_000) / 25_000) as u8),
        _ => None,
    }
}
type Fields = [(u8, u8, u8); 4];
impl Limits {
    pub(crate) fn fields(self) -> Option<Fields> {
        let ilim = input(self.input_ua)?;
        let cc = current(self.charge_ua)?;
        let cv = voltage(self.voltage_uv)?;
        let src = match self.input {
            Input::Wired => (CHGIN, 0xff, 0x80 | ilim),
            Input::Wireless => (WCIN, 0x7f, ilim),
        };
        Some([
            src,
            (VOLTAGE, 0x3f, cv),
            (CURRENT, 0x3f, cc),
            (SELECT, 0x60, self.input.select()),
        ])
    }
}
/// Decoded CHG_DTLS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Dead-battery charge.
    Precharge,
    /// Fast charge, constant current.
    Current,
    /// Fast charge, constant voltage.
    Voltage,
    /// Top-off.
    TopOff,
    /// Charge done.
    Done,
    /// Charge disabled.
    Off,
    /// Timer, thermal, JEITA, watchdog or other status code.
    Fault(u8),
}
/// INT_OK and DETAILS_00/01.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// INT_OK bits.
    pub ok: u8,
    /// External CHGIN path online.
    pub wired: bool,
    /// WCIN path online.
    pub wireless: bool,
    /// Die thermal regulation.
    pub thermal: bool,
    /// BAT_DTLS code.
    pub battery: u8,
    /// Charger phase.
    pub phase: Phase,
}
impl Status {
    /// Read the validity and FET fields together.
    pub const fn decode([ok, path, details]: [u8; 3]) -> Self {
        let phase = match details & 15 {
            0 => Phase::Precharge,
            1 => Phase::Current,
            2 => Phase::Voltage,
            3 => Phase::TopOff,
            4 => Phase::Done,
            8 => Phase::Off,
            v => Phase::Fault(v),
        };
        Self {
            ok,
            wired: path & 0x40 != 0,
            wireless: path & 0x10 != 0,
            thermal: path & 1 != 0,
            battery: (details >> 4) & 7,
            phase,
        }
    }
    /// Sample the live BAT_DTLS overcurrent indication after an OILO interrupt.
    pub const fn overload(self) -> bool {
        self.battery == 6
    }
    /// Verify power and protection indications before applying a load.
    pub(crate) fn ready(self, input: Option<Input>) -> bool {
        !self.overload()
            && !self.thermal
            && !matches!(self.phase, Phase::Fault(_))
            && input.is_none_or(|src| self.available(src))
    }
    /// Both the validity indication and the corresponding OK bit.
    pub const fn available(self, source: Input) -> bool {
        match source {
            Input::Wired => self.wired && self.ok & 0x40 != 0,
            Input::Wireless => self.wireless && self.ok & 0x20 != 0,
        }
    }
}
/// ADC window on the charger target. Consult the source validity bits
/// in [`Status`] and discard samples outside the active input mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Measurements {
    /// CHGIN current in microamps.
    pub wired_ua: u32,
    /// CHGIN voltage ADC code.
    pub wired_raw: u16,
    /// WCIN current in microamps.
    pub wireless_ua: u32,
    /// WCIN voltage in microvolts.
    pub wireless_uv: u32,
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum ChargeState {
    /// Awaiting charge policy.
    Attached,
    /// Programming or verifying the buck path.
    Programming,
    /// Limits verified.
    Ready,
    /// Buck with charging requested.
    Charging,
    /// Power and GPIOs controlled by the path router.
    Routed,
    /// Charging disabled.
    Stopped,
    /// Needs fresh programming.
    Failed,
}
hw::staged! {
    ChargeState {
        Attached => Attached,
        Programming => Handoff,
        Ready => Configured,
        Charging => Running,
        Routed => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Exclusive owner of the charger target.
pub struct Charger {
    pub(crate) c: Client,
    pub(crate) state: ChargeState,
    pub(crate) limits: Option<Limits>,
}
impl Charger {
    /// No mode or limit is changed until configuration.
    pub const fn new(addr: Addr) -> Self {
        Self {
            c: Client::new(addr),
            state: ChargeState::Attached,
            limits: None,
        }
    }
    /// Last lifecycle transition.
    pub const fn state(&self) -> ChargeState {
        self.state
    }
    /// Read both IRQ banks. Service children before acknowledging.
    pub async fn pending<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        self.c.read_reg16_le(b, h, INT).await.map_err(bus)
    }
    /// Replace both IRQ masks. Low byte INT, high byte INT2. Use
    /// [`Self::set_interrupts`] for changes to a subset of the lines.
    pub async fn mask<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mask: u16,
    ) -> Result<()> {
        self.c.write_reg16_le(b, h, MASK, mask).await.map_err(bus)?;
        let mismatch = self.c.read_reg16_le(b, h, MASK).await.map_err(bus)? ^ mask;
        if mismatch != 0 {
            return Err(Fault::Mismatch(MASK + u8::from(mismatch.to_le_bytes()[0] == 0)).into());
        }
        Ok(())
    }
    /// Acknowledge the handled INT/INT2 bits.
    pub async fn ack<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        handled: u16,
    ) -> Result<()> {
        self.c.write_reg16_le(b, h, INT, handled).await.map_err(bus)
    }
    /// Sample current and voltage in one auto-incrementing read.
    /// linux: max77779_{chgin,wcin}_current_now, max77779_read_wcin.
    pub async fn measurements<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Measurements> {
        let mut bytes = [0; 8];
        self.c
            .write_read(b, h, &[0], &mut bytes)
            .await
            .map_err(bus)?;
        let [il, ih, vl, vh, wl, wh, ul, uh] = bytes;
        Ok(Measurements {
            wired_ua: u32::from(u16::from_le_bytes([il, ih])) * 166,
            wired_raw: u16::from_le_bytes([vl, vh]),
            wireless_ua: u32::from(u16::from_le_bytes([wl, wh])) * 166,
            wireless_uv: u32::from(u16::from_le_bytes([ul, uh])) * 625,
        })
    }
    /// Read both inputs and the current charging phase.
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        let mut data = [0; 3];
        self.c
            .write_read(b, h, &[INT_OK], &mut data)
            .await
            .map_err(bus)?;
        Ok(Status::decode(data))
    }
    pub(crate) async fn mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        let m = self.c.read_reg8(b, h, MODE).await.map_err(bus)?;
        if m & 0x20 != 0 || !matches!(m & 15, 0 | BUCK | CHARGE) {
            return Err(Error::Unsupported(Unsupported::Mode(m)));
        }
        Ok(m & 0x1f)
    }
    async fn set_mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        old: u8,
        new: u8,
    ) -> Result<()> {
        self.c
            .write_reg8(b, h, MODE, (old & 0x10) | new)
            .await
            .map_err(bus)?;
        if self.mode(b, h).await? & 15 != new {
            return Err(Error::Device(Fault::Mismatch(MODE)));
        }
        Ok(())
    }
    /// Disable battery charging while retaining system power from the
    /// buck regulator. A disabled power path remains disabled.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.limits = None;
        enter(h, &mut self.state, ChargeState::Programming);
        let result = async {
            let old = self.mode(b, h).await?;
            if old & 15 == CHARGE {
                self.set_mode(b, h, old, BUCK).await?;
            }
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                ChargeState::Stopped
            } else {
                ChargeState::Failed
            },
        );
        result
    }
    pub(crate) async fn verify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        fields: Fields,
    ) -> Result<()> {
        for (reg, mask, bits) in fields {
            if self.c.read_reg8(b, h, reg).await.map_err(bus)? & mask != bits {
                return Err(Error::Device(Fault::Mismatch(reg)));
            }
        }
        Ok(())
    }
    /// Validate, enter buck-only operation, then program the selected
    /// input, CC and CV fields before switching inputs.
    pub async fn configure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        limits: Limits,
    ) -> Result<()> {
        let fields = limits.fields().ok_or(Error::Invalid(Invalid::Limits))?;
        self.limits = None;
        enter(h, &mut self.state, ChargeState::Programming);
        let result = async {
            let old = self.mode(b, h).await?;
            if old & 15 == CHARGE {
                self.set_mode(b, h, old, BUCK).await?;
            }
            for (reg, mask, bits) in fields {
                self.c
                    .update_reg8(b, h, reg, mask, bits)
                    .await
                    .map_err(bus)?;
            }
            self.verify(b, h, fields).await?;
            if old.trailing_zeros() >= 4 {
                self.set_mode(b, h, old, BUCK).await?;
            }
            self.limits = Some(limits);
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                ChargeState::Ready
            } else {
                ChargeState::Failed
            },
        );
        result
    }
    /// Recheck limits and power state before entering CHGR_BUCK_ON.
    pub async fn enable<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != ChargeState::Ready {
            return Err(Error::Invalid(Invalid::State));
        }
        let limits = self.limits.ok_or(Error::Invalid(Invalid::State))?;
        enter(h, &mut self.state, ChargeState::Programming);
        let result = async {
            self.verify(
                b,
                h,
                limits.fields().ok_or(Error::Invalid(Invalid::Limits))?,
            )
            .await?;
            let s = self.status(b, h).await?;
            if !s.ready(Some(limits.input)) {
                return Err(Error::Device(Fault::Source));
            }
            self.check_current(b, h, limits.charge_ua).await?;
            let m = self.mode(b, h).await?;
            if m & 15 != BUCK {
                return Err(Error::Device(Fault::Mismatch(MODE)));
            }
            self.set_mode(b, h, m, CHARGE).await
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                ChargeState::Charging
            } else {
                ChargeState::Failed
            },
        );
        result
    }
    /// Service the charging watchdog when required by the platform.
    pub async fn kick<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let m = self.mode(b, h).await?;
        self.c.write_reg8(b, h, MODE, m | 0x40).await.map_err(bus)
    }
}
