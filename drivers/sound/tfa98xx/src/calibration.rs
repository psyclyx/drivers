//! Speaker resistance and resonance.
//!
//! The TFA9873 and TFA9874 keep both in a small nonvolatile memory. The
//! TFA986x has none: the caller keeps the values. In both cases the
//! protection algorithm in the host DSP needs them.
use crate::{
    Controller, Error, Fault, Invalid, Result, State, Unsupported, Variant, Wait,
    bus::Port,
    ctrl::unlock,
    regs::{self, CUSTINFO, MTP0, MTPEX, MTPOTC, R25C},
};
use hw::{Diag, Sleep, wait::Paced};
use i2c::I2c;

/// A speaker's measured values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Calibration {
    /// Coil resistance at 25 °C in milliohms.
    pub resistance: u16,
    /// Resonance in hertz, 302 to 1322 in steps of 2.
    pub resonance: Option<u16>,
}
impl Calibration {
    /// The resonance code, or zero for none.
    /// linux: tfa98xxSetFresFrequency.
    pub const fn code(self) -> Option<u16> {
        match self.resonance {
            None => Some(0),
            Some(f @ 302..=1322) => Some((f - 300) / 2),
            Some(_) => None,
        }
    }
    /// From the two registers. `None` until a calibration was stored.
    pub const fn decode(flags: u16, resistance: u16) -> Option<Self> {
        if flags & MTPEX == 0 {
            return None;
        }
        let code = CUSTINFO.get(flags);
        Some(Self {
            resistance,
            resonance: if code == 0 {
                None
            } else {
                Some(300 + code * 2)
            },
        })
    }
}
/// The host DSP message that sets the resistances of the first and second
/// speaker, in 16.16 ohms. Repeat the value on a board with one speaker.
/// linux: tfa98xx_adsp_send_calib_values.
pub const fn resistance_message(milliohms: [u16; 2]) -> [u8; 9] {
    // At most 0x41_8937, so 24 bits hold it.
    let a = (milliohms[0] as u32 * 65536 / 1000).to_be_bytes();
    let b = (milliohms[1] as u32 * 65536 / 1000).to_be_bytes();
    [0x00, 0x81, 0x05, a[1], a[2], a[3], b[1], b[2], b[3]]
}
/// The host DSP message that sets the resonance, in units of 1/2048 Hz.
/// linux: tfa98xx_adsp_send_calib_values.
pub const fn resonance_message(hertz: u16) -> [u8; 6] {
    let f = (hertz as u32 * 2048).to_be_bytes();
    [0x00, 0x81, 0x1c, f[1], f[2], f[3]]
}

impl Controller {
    /// Read the stored calibration.
    pub async fn calibration<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<Option<Calibration>> {
        let (_, mut port) = self.memory(bus, hal)?;
        let flags = port.read(MTP0).await?;
        let resistance = port.read(R25C).await?;
        Ok(Calibration::decode(flags, resistance))
    }
    fn memory<'a, B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &'a mut B,
        hal: &'a H,
    ) -> Result<(Variant, Port<'a, B, H>)> {
        match self.detected() {
            Some(d) if d.variant != Variant::Tfa986x => Ok((d.variant, self.port(bus, hal))),
            Some(_) => Err(Error::Unsupported(Unsupported::CalibrationMemory)),
            None => Err(Error::Invalid(Invalid::State)),
        }
    }
    /// Store a calibration, replacing an earlier one. The amplifier must
    /// be running, since the memory needs the clock. The memory wears:
    /// this writes three rows, or none if the values are already there.
    ///
    /// The valid flag goes first and comes back last, so an interrupted
    /// call leaves no calibration rather than a wrong one.
    /// linux: tfa98xx_write_re25, tfa98xx_set_mtp_v6, tfa_dev_mtp_set.
    pub async fn store<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        value: Calibration,
    ) -> Result<()> {
        let code = value
            .code()
            .filter(|_| value.resistance != 0)
            .ok_or(Error::Invalid(Invalid::Calibration))?;
        if self.state() != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let t = *self.timeouts();
        let (variant, mut port) = self.memory(bus, hal)?;
        if port.get(variant.map().clocks).await? == 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        let old = port.read(MTP0).await?;
        let new = CUSTINFO.set(old, code) | MTPOTC | MTPEX;
        if old == new && port.read(R25C).await? == value.resistance {
            return Ok(());
        }
        let mut m = Memory {
            port,
            variant,
            limit: t.memory,
        };
        unlock(&mut m.port, variant, true).await?;
        let r = async {
            m.flags(old & !(MTPOTC | MTPEX)).await?;
            let keep = m.port.read(0xf4).await?;
            m.copy(2, value.resistance, keep).await?;
            m.port.write(R25C, value.resistance).await?;
            m.flags(new).await?;
            for (address, want) in [(R25C, value.resistance), (MTP0, new)] {
                if m.port.read(address).await? != want {
                    return Err(Error::Device(Fault::Readback(address)));
                }
            }
            Ok(())
        }
        .await;
        if r != Err(Error::Gone) {
            m.protect(true).await?;
            unlock(&mut m.port, variant, false).await?;
        }
        r
    }
}
struct Memory<'a, B: ?Sized, H: ?Sized> {
    port: Port<'a, B, H>,
    variant: Variant,
    limit: hw::wait::Bound,
}
impl<B: I2c + ?Sized, H: Sleep + Diag + ?Sized> Memory<'_, B, H> {
    async fn protect(&mut self, on: bool) -> Result<()> {
        match self.variant.map().open_memory {
            Some(f) => self.port.force(f, u16::from(!on)).await,
            None => Ok(()),
        }
    }
    async fn flags(&mut self, value: u16) -> Result<()> {
        self.port.write(MTP0, value).await?;
        let high = self.port.read(0xf1).await?;
        self.copy(0, high, value).await
    }
    /// Program one row. linux: tfa2_manual_mtp_cpy.
    async fn copy(&mut self, row: u16, high: u16, low: u16) -> Result<()> {
        self.protect(false).await?;
        self.port.write(regs::COPY_HIGH, high).await?;
        self.port.write(regs::COPY_LOW, low).await?;
        self.port.write(regs::COPY, regs::COPY_START | row).await?;
        let mut w = Paced::start(self.port.hal, Wait::Memory, self.limit);
        // Linux waits one interval before the first look, too.
        loop {
            w.not_yet_unread().await?;
            if let Some(f) = self.variant.map().memory_busy
                && self.port.get(f).await? == 0
            {
                break;
            }
        }
        w.ready(());
        self.protect(true).await
    }
}
