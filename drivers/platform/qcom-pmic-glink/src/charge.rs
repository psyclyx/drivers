//! Checked controls of the ordinary buck charger behind the firmware.
//! `oplus_hal_adsp.c`, SoCCP property path.
use crate::{
    Error, Fault, Invalid, MAX_CELL_UV, Property, Protection, Result, Telemetry, Trip, VoocStatus,
    Wait,
    events::{code, exact},
    link::{Client, Role},
    wire::{Frame, HEADER, Header, op, owner, word},
};
use hw::{Diag, Sleep};
use ipc::Packet;

/// Limits of the wired buck path, from the device tree and the battery
/// profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChargeLimits {
    /// Highest input current in uA.
    pub input_ua: u32,
    /// Highest charge current in uA.
    pub charge_ua: u32,
    /// Lowest float voltage per cell in mV.
    pub min_float_mv: u32,
    /// Highest float voltage per cell in mV.
    pub max_float_mv: u32,
    /// Cells in series.
    pub cells: u32,
    /// Highest fixed PD voltage in mV.
    pub fixed_mv: u32,
    /// Battery limits for [`Charger::supervise`].
    pub battery: Protection,
}
/// Firmware snapshot, AP_OPCODE_READ_BUFFER.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    /// Battery temperature in 0.1 degrees Celsius.
    pub temperature: i32,
    /// Battery current in uA, signed.
    pub ua: i32,
    /// Highest cell voltage in uV.
    pub cell_uv: u32,
    /// State of charge in 0.01 percent.
    pub soc: u32,
    /// Remaining capacity.
    pub remaining: u32,
    /// Learned capacity.
    pub full: u32,
    /// Charge cycles.
    pub cycles: u32,
    /// State of health in percent.
    pub health: u32,
    /// Lowest cell voltage in mV.
    pub min_cell_mv: u32,
}
/// Words in the snapshot and PPS buffers.
const WORDS: usize = 128;

impl<P: Packet + ?Sized> Client<'_, '_, P> {
    /// Read battery voltage, current and temperature from the gauge.
    /// The buffered [`Self::snapshot`] can be older.
    pub async fn telemetry<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Telemetry> {
        Ok(Telemetry {
            cell_uv: self.get(h, Property::VOLTAGE).await?,
            ua: self.get(h, Property::CURRENT).await?.cast_signed(),
            temperature: self.get(h, Property::TEMPERATURE).await?.cast_signed(),
        })
    }
    /// Read a word buffer of `{header, u32[128], byte count}`.
    pub(crate) async fn buffer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        opcode: u32,
    ) -> Result<&[u8]> {
        self.require(Role::Router)?;
        let size = (WORDS * 4) as u32;
        let f = Frame::<16>::words(Header::request(owner::BATTERY, opcode), &[size]);
        let bound = self.timeouts().buffer;
        let b = self
            .request(h, f.bytes(), None, Wait::Buffer, bound)
            .await?;
        let b = exact(b, WORDS * 4 + 4)?;
        let used = word(b, WORDS).map_or(0, |n| n as usize);
        if used == 0 || used > WORDS * 4 {
            return Err(Fault::Response.into());
        }
        Ok(&b[..used])
    }
    /// Read the firmware's periodic snapshot.
    pub async fn snapshot<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Snapshot> {
        let b = self.buffer(h, op::OEM_BUFFER).await?;
        let w = |i| word(b, i).ok_or(Error::Device(Fault::Response));
        Ok(Snapshot {
            temperature: w(0)?.cast_signed(),
            ua: w(1)?.cast_signed(),
            cell_uv: w(2)?,
            soc: w(3)?,
            remaining: w(4)?,
            full: w(6)?,
            cycles: w(7)?,
            health: w(8)?,
            min_cell_mv: w(13)?,
        })
    }
    /// The source capabilities of the PD adapter, raw power objects, zero if absent.
    /// `oplus_get_pps_info_from_adsp`: words 0 and 1 are the firmware's own maxima.
    pub async fn source_objects<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<[u32; 7]> {
        let b = self.buffer(h, op::PPS_BUFFER).await?;
        Ok(core::array::from_fn(|i| word(b, i + 2).unwrap_or(0)))
    }
    /// Prepare ship mode. The battery disconnects after the next power-off.
    pub async fn arm_ship_mode<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.put(h, Property::SHIP_MODE, 1).await
    }
    /// Tell the firmware that the host is about to power off.
    pub async fn announce_shutdown<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.require(Role::Router)?;
        let f = Frame::<HEADER>::new(Header::request(owner::BATTERY, op::SHUTDOWN));
        let bound = self.timeouts().property;
        self.request(h, f.bytes(), None, Wait::Property, bound)
            .await
            .map(|_| ())
    }
}

/// What [`Charger::service`] acted on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Serviced {
    /// The input was suspended for a VBUS measurement.
    pub suspended: bool,
    /// New VOOC status, when it changed.
    pub vooc: Option<VoocStatus>,
}
/// Checked setpoints for one battery.
#[derive(Clone, Copy, Debug)]
pub struct Charger {
    limits: ChargeLimits,
}
impl Charger {
    /// Validate the limits.
    pub fn new(limits: ChargeLimits) -> Result<Self> {
        limits.battery.validate()?;
        let cells = limits.max_float_mv.checked_mul(limits.cells);
        if limits.input_ua == 0
            || limits.charge_ua == 0
            || limits.min_float_mv == 0
            || limits.min_float_mv > limits.max_float_mv
            || limits.max_float_mv > MAX_CELL_UV / 1000
            || limits.cells == 0
            || cells.is_none()
        {
            return Err(Invalid::Limits.into());
        }
        Ok(Self { limits })
    }
    /// Validated limits.
    pub const fn limits(&self) -> ChargeLimits {
        self.limits
    }
    fn setpoint(mv: u32, ua: u32) -> Error {
        Invalid::Setpoint { mv, ma: ua / 1000 }.into()
    }
    /// Limit the input current. Use [`Self::suspend`] to stop drawing.
    pub async fn set_input<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        ua: u32,
    ) -> Result<()> {
        if ua == 0 || ua > self.limits.input_ua {
            return Err(Self::setpoint(0, ua));
        }
        c.put(h, Property::USB_LIMIT, ua).await
    }
    /// Limit the battery charge current. Zero is allowed.
    pub async fn set_current<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        ua: u32,
    ) -> Result<()> {
        if ua > self.limits.charge_ua {
            return Err(Self::setpoint(0, ua));
        }
        c.put(h, Property::FCC, ua).await
    }
    /// Set the float voltage in mV per cell. The firmware takes the pack
    /// value.
    pub async fn set_float<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        mv: u32,
    ) -> Result<()> {
        let l = &self.limits;
        if mv < l.min_float_mv || mv > l.max_float_mv {
            return Err(Self::setpoint(mv, 0));
        }
        c.put(h, Property::FLOAT_VOLTAGE, mv * l.cells).await
    }
    /// Ask a PD source for 5, 9 or 12 V.
    pub async fn request_fixed<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        mv: u32,
    ) -> Result<()> {
        if !matches!(mv, 5000 | 9000 | 12_000) || mv > self.limits.fixed_mv {
            return Err(Self::setpoint(mv, 0));
        }
        c.put(h, Property::FIXED_PDO, mv).await
    }
    /// Suspend or resume the USB input.
    pub async fn suspend<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        suspend: bool,
    ) -> Result<()> {
        if suspend {
            c.put_off(h, Property::USB_LIMIT, 0).await
        } else {
            c.put(h, Property::USB_LIMIT, u32::MAX).await
        }
    }
    /// Stop battery charging, or allow it after a check of the battery.
    pub async fn enable<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        on: bool,
    ) -> Result<()> {
        if on {
            self.supervise(c, h).await?;
            c.put(h, Property::CHARGING, 1).await
        } else {
            c.put_off(h, Property::CHARGING, 0).await
        }
    }
    /// Let the firmware run VOOC, or stop it.
    pub async fn vooc<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        on: bool,
    ) -> Result<()> {
        if on {
            self.supervise(c, h).await?;
            c.put(h, Property::VOOC_ENABLE, 1).await
        } else {
            c.put_off(h, Property::VOOC_ENABLE, 0).await
        }
    }
    /// Disable VOOC and charging and suspend the input. All three writes
    /// are attempted, and any failure is [`Fault::Unconfirmed`].
    pub async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<()> {
        let mut result = Ok(());
        for (p, v) in [
            (Property::VOOC_ENABLE, 0),
            (Property::CHARGING, 0),
            (Property::USB_LIMIT, 0),
        ] {
            match c.put_off(h, p, v).await {
                Err(Error::Gone) => return Err(Error::Gone),
                Err(_) => result = Err(Fault::Unconfirmed.into()),
                Ok(()) => (),
            }
        }
        result
    }
    /// Read the battery and stop everything when it leaves the limits or
    /// does not answer. Call it periodically while charging.
    pub async fn supervise<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<Telemetry> {
        let trip = match c.telemetry(h).await {
            Err(Error::Gone) => return Err(Error::Gone),
            Err(_) => Trip::Telemetry,
            Ok(t) => match self.limits.battery.check(t) {
                Ok(()) => return Ok(t),
                Err(trip) => trip,
            },
        };
        self.stop(c, h).await?;
        Err(Fault::Tripped(trip).into())
    }
    /// Act on notifications that need an immediate response. The VBUS ADC
    /// notice stops charging and suspends the input, and VOOC protection
    /// events disable VOOC.
    pub async fn service<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<Serviced> {
        c.poll(h)?;
        let mut done = Serviced::default();
        if c.events().contains(code::VBUS_ADC) {
            self.stop(c, h).await?;
            c.events().remove(code::VBUS_ADC);
            done.suspended = true;
        }
        if c.events().contains(code::VOOC) {
            let status = c.get(h, Property::VOOC_STATUS).await.map(VoocStatus);
            if !status.is_ok_and(VoocStatus::may_continue) {
                self.vooc(c, h, false).await?;
            }
            c.events().remove(code::VOOC);
            done.vooc = Some(status?);
        }
        Ok(done)
    }
}
