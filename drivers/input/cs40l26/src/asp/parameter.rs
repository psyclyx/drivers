//! Live haptic audio controls. linux: cs40l26-codec.c mixer controls
//! cs40l26_svc_en_get through cs40l26_boost_disable_delay_put.
use crate::{
    Controller, Error, Fault, Result, Revision, State,
    ctrl::{BAD_CONTROL, BAD_STATE, Program, live, set},
    regs::SPKMON_VMON_DEC_OUT_DATA,
    wire::algorithm::A2H,
};
use cirrus_dsp::{Register, Transport};
use hw::{Diag, Sleep};

/// A single XM word or field with a known streaming protocol. Firmware
/// metadata determines each address, including RAM extension relocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parameter {
    /// SVC enable, zero or one.
    Svc,
    /// Invert streaming data, zero or one. A later effect may replace it.
    Invert,
    /// Firmware boost disable delay.
    BoostDelay,
    /// I²S attenuation.
    Attenuation,
    /// Audio-to-haptics volume.
    Level,
    /// Audio-to-haptics delay in samples.
    Delay,
}
impl Parameter {
    /// Inclusive writable range in firmware units.
    pub const fn bounds(self) -> (u32, u32) {
        match self {
            Self::Svc | Self::Invert => (0, 1),
            Self::BoostDelay => (0, 0x0080_0000),
            Self::Attenuation => (0, 0x001f_ffff),
            Self::Level => (1, 0x007f_ffff),
            Self::Delay => (0, 400),
        }
    }
    /// Check the firmware range without rounding or clipping.
    pub const fn valid(self, value: u32) -> bool {
        let (min, max) = self.bounds();
        min <= value && value <= max
    }
    fn address(self, p: Program<'_>, write: bool) -> Result<Register> {
        let ext = p.info.extension();
        let (algorithm, name): (u32, &[u8]) = match self {
            Self::Svc => (ext, b"FLAGS"),
            Self::Invert => (ext, b"SOURCE_INVERT"),
            Self::BoostDelay => (ext, b"BOOST_DISABLE_DELAY"),
            Self::Attenuation => (p.info.id, b"I2S_ATTENUATION"),
            Self::Level => (A2H, b"VOLUMELEVEL"),
            Self::Delay => (A2H, b"LRADELAYSAMPS"),
        };
        p.word(algorithm, name, write)
    }
    fn decode(self, raw: u32) -> u32 {
        match self {
            Self::Svc => raw & 1,
            Self::Invert => u32::from(raw != 0),
            _ => raw,
        }
    }
    fn encode(self, old: u32, value: u32) -> u32 {
        if self == Self::Svc {
            (old & !1) | value
        } else {
            value
        }
    }
    pub(super) async fn apply<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        io: &mut T,
        h: &H,
        p: Program<'_>,
        value: u32,
    ) -> Result<()> {
        if !self.valid(value) {
            return Err(BAD_CONTROL);
        }
        let reg = self.address(p, true)?;
        let old = live(io.read(h, reg).await?)?;
        let word = self.encode(old, value);
        if word != old {
            set(io, h, reg, word).await?;
        }
        Ok(())
    }
}
impl Controller<'_> {
    /// Sample the current control while holding the firmware PM lock.
    /// Values from firmware are reported as read, even before a first
    /// write initializes an algorithm.
    pub async fn stream_parameter<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &self,
        io: &mut T,
        h: &H,
        parameter: Parameter,
    ) -> Result<u32> {
        let reg = parameter.address(self.active()?.program, false)?;
        Ok(parameter.decode(live(io.read(h, reg).await?)?))
    }
    /// Update one readable and writable control while idle or streaming.
    /// During B2 playback the mandatory SVC flag belongs to the stream
    /// when the RAM extension and root share the same FLAGS word.
    ///
    /// A cancelled bus transfer or a readback error leaves the hardware
    /// value uncertain. Quiesce the transport and sample it before retry.
    /// No cached setting is advanced on a partial transfer.
    pub async fn set_stream_parameter<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        io: &mut T,
        h: &H,
        parameter: Parameter,
        value: u32,
    ) -> Result<()> {
        let p = self.active()?.program;
        if !matches!(self.state, State::Ready | State::Streaming)
            || self.gpio_playing
            || (self.state == State::Streaming
                && parameter == Parameter::Svc
                && p.info.extension() == p.info.id
                && self.part.ok_or(BAD_STATE)?.revision == Revision::B2)
        {
            return Err(BAD_STATE);
        }
        parameter.apply(io, h, p, value).await
    }
    /// Raw 24-bit voltage monitor decimator output. An overflowed sample
    /// returns [`Fault::Monitor`] and a disconnected port returns [`Error::Gone`].
    pub async fn voltage_monitor<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<u32> {
        self.active()?;
        let raw = live(io.read(h, SPKMON_VMON_DEC_OUT_DATA).await?)?;
        if raw & (1 << 31) != 0 {
            return Err(Error::Device(Fault::Monitor));
        }
        Ok(raw & 0x00ff_ffff)
    }
}

#[cfg(kani)]
#[kani::proof]
fn control_words() {
    let raw: u32 = kani::any();
    let value: u32 = kani::any();
    let parameter = match kani::any::<u8>() {
        0 => Parameter::Svc,
        1 => Parameter::Invert,
        2 => Parameter::BoostDelay,
        3 => Parameter::Attenuation,
        4 => Parameter::Level,
        _ => Parameter::Delay,
    };
    if parameter.valid(value) {
        let word = parameter.encode(raw, value);
        assert!(parameter.decode(word) == value);
        if parameter == Parameter::Svc {
            assert!((word ^ raw) & !1 == 0);
        } else {
            assert!(word < 1 << 24);
        }
    }
}
