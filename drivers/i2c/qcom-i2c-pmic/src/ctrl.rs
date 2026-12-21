//! Bridge between the peripheral page API and ordinary I²C messages.
use crate::{Error, Invalid, Result, error::bus, wire};
use core::time::Duration;
use hw::{Diag, Sleep};
use i2c::{Addr, Client, I2c};
use spmi::{Data, Peripheral, Spmi};
/// Fixed delays for summary pin training.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Duration of each high or low phase.
    pub pulse: Duration,
}

impl Timeouts {
    /// linux: i2c_pmic_toggle_stat.
    pub const LINUX: Self = Self {
        pulse: hw::time::ms(5),
    };
}
/// Transfer and initialization counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Additional attempts on initial address NAK.
    pub probe: u8,
    /// Number of test pulses when the STAT quirk is selected.
    pub pulses: u8,
}

impl Retries {
    /// linux: MAX_I2C_RETRIES and i2c_pmic_toggle_stat.
    pub const LINUX: Self = Self {
        probe: 3,
        pulses: 5,
    };
}
/// Slave ID to bus address map.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<const N: usize> {
    /// I²C addresses indexed by logical slave ID.
    pub addresses: [Addr; N],
}

/// A borrowed or owned adapter, with a fixed address map.
pub struct Controller<B, const N: usize> {
    bus: B,
    cfg: Config<N>,
}
impl<B, const N: usize> Controller<B, N> {
    /// Validate the routes without touching hardware.
    pub fn new(bus: B, cfg: Config<N>) -> Result<Self> {
        if !(1..=16).contains(&N)
            || cfg.addresses.iter().enumerate().any(|(i, &a)| {
                a.is_ten_bit() || !a.is_valid_strict() || cfg.addresses[..i].contains(&a)
            })
        {
            return Err(Invalid::Address.into());
        }
        Ok(Self { bus, cfg })
    }
    /// Release the adapter.
    pub fn into_bus(self) -> B {
        self.bus
    }
    /// Borrow the underlying adapter, e.g. for recovery.
    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.bus
    }
    /// Original address map.
    pub const fn config(&self) -> &Config<N> {
        &self.cfg
    }
}
impl<B: I2c, const N: usize> Spmi for Controller<B, N> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Peripheral,
        offset: u8,
        data: Data<'_>,
    ) -> Result<()> {
        let addr = *self
            .cfg
            .addresses
            .get(usize::from(p.sid()))
            .ok_or(Invalid::Address)?;
        let client = Client::new(addr);
        let reg = p.address(offset);
        match data {
            Data::Read(buf) => {
                if !spmi::fits(offset, buf.len()) {
                    return Err(Invalid::Span.into());
                }
                client
                    .write_read(&mut self.bus, h, &reg.to_be_bytes(), buf)
                    .await
                    .map_err(bus)
            }
            Data::Write(buf) => {
                let mut frame = [0; spmi::MAX_BYTES + 2];
                let bytes = wire::write_frame(&mut frame, reg, buf).ok_or(Invalid::Span)?;
                client.send(&mut self.bus, h, bytes).await.map_err(bus)
            }
        }
    }
}
