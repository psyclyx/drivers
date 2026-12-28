//! PMIC GPIOs. All operations need the SPMI worker.
use crate::{Error, Invalid, Result, Unsupported, error::bus};
mod config;
pub use config::{Function, Pull, Settings, Snapshot};
use gpio::Bias;
use hw::{Diag, Sleep};
use spmi::{Peripheral, Spmi};
/// Address of a contiguous set of PMIC GPIOs. Firmware supplies
/// the first page and the PMIC variant determines the pin count.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bank {
    /// Page containing GPIO1.
    pub first: Peripheral,
    /// Number of GPIOs in this block.
    pub count: u8,
}
impl Bank {
    /// Translate a one-based DT pin number on this slave. Never roll
    /// over to another PMIC.
    pub const fn page(self, pin: u8) -> Option<Peripheral> {
        if pin == 0 || pin > self.count {
            return None;
        }
        let Some(page) = self.first.page().checked_add(pin - 1) else {
            return None;
        };
        Peripheral::new(self.first.sid(), page)
    }
}
/// PMICs with GPIOs on SM8850 phones. linux: pmic_gpio_of_match.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pmic {
    /// PMK8850, eight pins from page 0xb8.
    Pmk8850,
    /// PMH0101, 18 pins.
    Pmh0101,
    /// PMH0104, eight pins.
    Pmh0104,
    /// PMH0110, 14 pins.
    Pmh0110,
    /// PMIH0102 and PMIH0104, 18 pins.
    Pmih010x,
    /// PMD8021 and PMD8028, four pins.
    Pmd802x,
    /// PMR735D, two pins.
    Pmr735d,
}
impl Pmic {
    /// GPIO bank of this PMIC at the slave address `sid`.
    pub const fn gpios(self, sid: u8) -> Option<Bank> {
        let (page, count) = match self {
            Self::Pmk8850 => (0xb8, 8),
            Self::Pmh0101 | Self::Pmih010x => (0x88, 18),
            Self::Pmh0110 => (0x88, 14),
            Self::Pmh0104 => (0x88, 8),
            Self::Pmd802x => (0x88, 4),
            Self::Pmr735d => (0x88, 2),
        };
        match Peripheral::new(sid, page) {
            Some(first) => Some(Bank { first, count }),
            None => None,
        }
    }
}
/// GPIO direction and initial output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Digital input.
    Input,
    /// Digital output.
    Output(bool),
    /// Have the input buffer follow the output line.
    Bidirectional(bool),
    /// LV or MV analog pass-through on ATEST1 through ATEST4.
    Analog(u8),
}
/// Output buffer type.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Buffer {
    /// CMOS buffer.
    PushPull,
    /// NMOS.
    OpenDrain,
    /// PMOS.
    OpenSource,
}
/// Electrical settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pad {
    /// VIN selector.
    pub source: u8,
    /// Bias.
    pub bias: Bias,
    /// Output buffer.
    pub buffer: Buffer,
    /// Strength, 0 through 3.
    pub strength: u8,
}
/// One verified PMIC pin.
pub struct Pin {
    page: Peripheral,
    modern: bool,
    sources: u8,
    buffer: bool,
}
impl Pin {
    /// linux: pinctrl-spmi-gpio.c pmic_gpio_populate.
    pub async fn probe<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        bank: Bank,
        pin: u8,
    ) -> Result<Self> {
        let page = bank.page(pin).ok_or(Error::Invalid(Invalid::Pin))?;
        let mut id = [0; 2];
        page.read(b, h, 4, &mut id).await.map_err(bus)?;
        let (sources, buffer, modern) = match id {
            [0x10, sub @ (1 | 5)] => (4, sub == 1, false),
            [0x10, sub @ (9 | 13)] => (8, sub == 9, false),
            [0x10, 0x10] => (1, true, true),
            // LV_VIN2 and MV_VIN3 also come in a clock-capable version.
            [0x10, 0x11 | 0x12 | 0x14] => (2, true, true),
            [0x10, 0x13 | 0x15] => (3, true, true),
            _ => return Err(Error::Unsupported(Unsupported::Page(id[1]))),
        };
        Ok(Self {
            page,
            modern,
            sources,
            buffer,
        })
    }
    /// Peripheral for the IRQ route. GPIO uses line zero.
    pub const fn page(&self) -> Peripheral {
        self.page
    }
    /// Set electrical parameters, normal function and direction.
    pub async fn configure<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Mode,
        pad: Pad,
    ) -> Result<()> {
        self.apply(
            b,
            h,
            Settings {
                mode: Some(mode),
                function: Some(Function::Normal),
                pull: Some(Pull::Bias(pad.bias)),
                source: Some(pad.source),
                buffer: Some(pad.buffer),
                strength: Some(pad.strength),
                test_buffer: Some(0),
                enabled: Some(true),
            },
        )
        .await
    }

    /// Capture all writable pad fields before changing pin ownership.
    pub async fn save<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Snapshot> {
        let mut fields = self.layout();
        for entry in &mut fields {
            if entry.mask != 0 {
                entry.bits = self.page.byte(b, h, entry.offset).await.map_err(bus)? & entry.mask;
            }
        }
        Ok(Snapshot {
            page: self.page,
            sources: self.sources,
            buffer: self.buffer,
            fields,
        })
    }
    /// Reapply a saved state to its original peripheral. Keep the same
    /// PMIC and register layout across suspend and recovery.
    pub async fn restore<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        snapshot: Snapshot,
    ) -> Result<()> {
        if snapshot.page != self.page
            || snapshot.sources != self.sources
            || snapshot.buffer != self.buffer
        {
            return Err(Invalid::Pin.into());
        }
        self.program(b, h, snapshot.fields).await
    }
    /// Validate the whole request before I/O, then verify each field.
    /// An interrupted sequence can leave some fields changed. Repeat the
    /// request or restore a saved image before handing the pin back.
    pub async fn apply<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        settings: Settings,
    ) -> Result<()> {
        self.program(b, h, self.fields(settings)?).await
    }
    async fn program<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mut fields: [config::Field; 8],
    ) -> Result<()> {
        if fields[7].mask != 0 && fields[7].bits == 0 {
            fields.rotate_right(1);
        }
        for entry in fields {
            if entry.mask != 0 {
                self.update(b, h, entry.offset, entry.mask, entry.bits)
                    .await?;
            }
        }
        Ok(())
    }
    async fn update<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        offset: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        if self
            .page
            .update_checked(b, h, offset, mask, value)
            .await
            .map_err(bus)?
        {
            Ok(())
        } else {
            Err(crate::Fault::Pin(offset).into())
        }
    }
    /// Sample the physical input.
    pub async fn get<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        Ok(self.page.byte(b, h, 0x10).await.map_err(bus)? & 1 != 0)
    }
    /// Change the level of a configured digital output.
    pub async fn set<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        high: bool,
    ) -> Result<()> {
        let mode = self.page.byte(b, h, 0x40).await.map_err(bus)?;
        let (dir, function, offset, mask) = if self.modern {
            (
                mode & 3,
                self.page.byte(b, h, 0x44).await.map_err(bus)? & 15,
                0x44,
                128,
            )
        } else {
            ((mode >> 4) & 7, (mode >> 1) & 7, 0x40, 1)
        };
        if !matches!(dir, 1 | 2)
            || function != 0
            || self.page.byte(b, h, 0x46).await.map_err(bus)? & 128 == 0
        {
            return Err(Invalid::State.into());
        }
        self.update(b, h, offset, mask, if high { mask } else { 0 })
            .await
    }
    /// High impedance.
    pub async fn disable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.update(b, h, 0x46, 128, 0).await
    }
}

/// A probed GPIO can be lent directly to a bus-backed input client.
impl<B: Spmi + ?Sized> gpio::Input<B> for Pin {
    type Error = Error;
    type Pin = ();
    async fn sense<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H, (): ()) -> Result<bool> {
        self.get(b, h).await
    }
}
impl<B: Spmi + ?Sized> gpio::Output<B> for Pin {
    type Error = Error;
    type Pin = ();
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        (): (),
        high: bool,
    ) -> Result<()> {
        self.set(b, h, high).await
    }
}
