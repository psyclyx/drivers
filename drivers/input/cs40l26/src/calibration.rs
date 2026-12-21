//! Runtime load calibration and compensated playback. linux: cs40l26-sysfs.c
//! f0_offset_store, trigger_calibration_store, f0_and_q_cal_time_ms_show,
//! redc_cal_time_ms_show and cs40l26.c cs40l26_svc_le_estimate.
//!
//! Store the selected coefficients outside the driver. Firmware reload
//! restores the values in the boot configuration. After interrupting a
//! multiword write, reset before using the amplifier again.
pub mod load;
use crate::{
    Config, Controller, Error, Fault, Result, Revision, State, Unsupported, Wait,
    ctrl::{BAD_CONTROL, BAD_STATE, Program, live, mailbox, set},
    error::image,
    irq,
    wire::{
        self, CALIBRATION, Trim,
        algorithm::{DVL, F0_EST, SVC, VIBEGEN},
    },
};
use cirrus_dsp::{Register, Space, Transport};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::ms,
    wait::{Paced, delay},
};

const FAILED: Error = Error::Device(Fault::Calibration);
const OFFSET: &[u8] = b"F0_OFFSET";
const COMPENSATION: &[u8] = b"COMPENSATION_ENABLE";
const STORED: [&[u8]; 3] = [b"F0_OTP_STORED", b"REDC_OTP_STORED", b"Q_STORED"];
const DATA_MASK: u32 = 0x00ff_ffff;
/// Two status samples beginning 8 ms after the mailbox ACK.
pub const INDUCTANCE: Bound = Bound::new(ms(16), ms(8));

/// Signed resonance shift in units of 1/16384 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Offset(i32);
impl Offset {
    /// Construct from signed Q14 units within ±100 Hz.
    pub const fn q14(value: i32) -> Option<Self> {
        if value.unsigned_abs() > 100 << 14 {
            None
        } else {
            Some(Self(value))
        }
    }
    /// Construct from an integral shift in hertz.
    pub const fn hz(value: i16) -> Option<Self> {
        Self::q14((value as i32) << 14)
    }
    /// Decode a 24-bit two's-complement firmware value.
    pub const fn from_word(word: u32) -> Option<Self> {
        if word > DATA_MASK {
            return None;
        }
        Self::q14((word << 8).cast_signed() >> 8)
    }
    /// Firmware register representation.
    pub const fn word(self) -> u32 {
        self.0.cast_unsigned() & DATA_MASK
    }
    /// Signed Q14 units.
    pub const fn units(self) -> i32 {
        self.0
    }
}
/// VIBEGEN runtime compensation enables.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Compensation {
    /// Use the resonant frequency calibration.
    pub frequency: bool,
    /// Use the DC resistance calibration.
    pub resistance: bool,
}
impl Compensation {
    const fn bits(self) -> u32 {
        self.frequency as u32 | ((self.resistance as u32) << 1)
    }
    const fn decode(bits: u32) -> Self {
        Self {
            frequency: bits & 1 != 0,
            resistance: bits & 2 != 0,
        }
    }
}

/// Firmware setup for a fixed-duration tone or a swept resonance test.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resonance {
    /// Nonzero programmed duration in milliseconds.
    Tone(u32),
    /// Sweep width and center frequency in Q10.14 hertz.
    Chirp {
        /// Sweep width.
        span: u32,
        /// Sweep center.
        center: u32,
    },
}
impl Resonance {
    /// Nominal duration excluding host overhead. Fixed tones saturate
    /// between 100 and 1800 ms. Firmware shifts both chirp frequencies
    /// to whole hertz before computing the ratio.
    pub const fn duration(self) -> Option<Duration> {
        let time = match self {
            Self::Tone(0) => return None,
            Self::Tone(n) if n > DATA_MASK => return None,
            Self::Tone(n) if n < 100 => 100,
            Self::Tone(n) if n > 1800 => 1800,
            Self::Tone(n) => n,
            Self::Chirp { span, center } => {
                if span < 20 << 14 || span > 120 << 14 || center < 50 << 14 || center > 511 << 14 {
                    return None;
                }
                3750 * (span >> 14) / (center >> 14)
            }
        };
        Some(ms(time as u64))
    }
}

fn trim_values(trim: Trim) -> [Option<u32>; 3] {
    [trim.f0, trim.redc, trim.q]
}
fn trim_registers(p: Program<'_>, values: [Option<u32>; 3]) -> Result<[Option<Register>; 3]> {
    let mut regs = [None; 3];
    for (i, name) in STORED.into_iter().enumerate() {
        if values[i].is_some() {
            let reg = p.word(VIBEGEN, name, true)?;
            if regs[..i].contains(&Some(reg)) {
                return Err(BAD_CONTROL);
            }
            regs[i] = Some(reg);
        }
    }
    Ok(regs)
}
async fn write_trim<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    regs: [Option<Register>; 3],
    values: [Option<u32>; 3],
) -> Result<()> {
    for (r, v) in regs.into_iter().zip(values) {
        if let (Some(reg), Some(value)) = (r, v) {
            set(io, h, reg, value).await?;
        }
    }
    Ok(())
}
async fn compensation<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    p: Program<'_>,
    value: Compensation,
) -> Result<()> {
    let reg = p.word(VIBEGEN, COMPENSATION, true)?;
    let old = live(io.read(h, reg).await?)?;
    set(io, h, reg, (old & !3) | value.bits()).await
}
pub(crate) async fn configure<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    c: &Config,
    p: Program<'_>,
) -> Result<()> {
    let values = trim_values(c.trim);
    write_trim(io, h, trim_registers(p, values)?, values).await?;
    if p.info.id != CALIBRATION {
        compensation(
            io,
            h,
            p,
            Compensation {
                frequency: c.compensate_f0,
                resistance: c.compensate_redc,
            },
        )
        .await?;
    }
    Ok(())
}
fn status(p: Program<'_>, name: &[u8]) -> Result<Register> {
    let symbol = p
        .dir
        .symbol(p.metadata, SVC, Space::Y, name)
        .map_err(image)?;
    if !symbol.control.readable(4) {
        return Err(BAD_CONTROL);
    }
    Ok(symbol.register)
}
async fn sample<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    reg: Register,
) -> Result<u32> {
    let raw = live(io.read(h, reg).await?)?;
    if raw > DATA_MASK {
        return Err(FAILED);
    }
    Ok(raw)
}

impl<'a> Controller<'a> {
    fn haptics(&self) -> Result<Program<'a>> {
        let p = self.ready()?.program;
        if p.info.id != wire::HAPTICS {
            return Err(Error::Unsupported(Unsupported::Feature));
        }
        Ok(p)
    }
    fn calibration_program(&self) -> Result<Program<'a>> {
        let p = self.ready()?.program;
        if p.info.id != CALIBRATION {
            return Err(Error::Unsupported(Unsupported::Calibration));
        }
        Ok(p)
    }
    /// Read the current two's-complement resonance offset while idle.
    pub async fn frequency_offset<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Offset> {
        let reg = self.haptics()?.word(VIBEGEN, OFFSET, false)?;
        Offset::from_word(live(io.read(h, reg).await?)?).ok_or(FAILED)
    }
    /// Set the idle resonance offset. After cancellation, quiesce the
    /// bus and read back before playback. A zero offset restores nominal F0.
    pub async fn set_frequency_offset<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        io: &mut T,
        h: &H,
        offset: Offset,
    ) -> Result<()> {
        let reg = self.haptics()?.word(VIBEGEN, OFFSET, true)?;
        set(io, h, reg, offset.word()).await
    }
    /// Read the firmware's compensation enable bits while idle.
    pub async fn compensation<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Compensation> {
        let reg = self.haptics()?.word(VIBEGEN, COMPENSATION, false)?;
        Ok(Compensation::decode(live(io.read(h, reg).await?)?))
    }
    /// Update both compensation bits, preserving other flags. Quiesce
    /// the bus and reread after cancellation.
    pub async fn set_compensation<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        io: &mut T,
        h: &H,
        value: Compensation,
    ) -> Result<()> {
        compensation(io, h, self.haptics()?, value).await
    }
    /// Read runtime VIBEGEN calibration words. Zero F0 or resistance
    /// means uninitialized. B2 devices omit Q.
    pub async fn stored<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Trim> {
        let p = self.ready()?.program;
        let mut values = [None; 3];
        for (i, name) in STORED.into_iter().enumerate() {
            if i == 2 && self.part.ok_or(BAD_STATE)?.revision == Revision::B2 {
                break;
            }
            let v = sample(io, h, p.word(VIBEGEN, name, false)?).await?;
            if v != 0 || i == 2 {
                values[i] = Some(v);
            }
        }
        let trim = Trim {
            f0: values[0],
            redc: values[1],
            q: values[2],
        };
        if !trim.valid() {
            return Err(FAILED);
        }
        Ok(trim)
    }
    /// Apply selected persisted values while idle. Resolve every
    /// destination and check ranges and silicon support before the first
    /// write. Interrupted multiword updates require reset.
    pub async fn set_trim<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        trim: Trim,
    ) -> Result<()> {
        let p = self.ready()?.program;
        if !trim.valid() || trim == Trim::default() {
            return Err(BAD_CONTROL);
        }
        if trim.q.is_some() && self.part.ok_or(BAD_STATE)?.revision == Revision::B2 {
            return Err(Error::Unsupported(Unsupported::Feature));
        }
        let values = trim_values(trim);
        let regs = trim_registers(p, values)?;
        enter(h, &mut self.state, State::Starting);
        let r = write_trim(io, h, regs, values).await;
        self.finish(h, State::Ready, r)
    }
    /// Programmed tone or swept test. Use `duration` for nominal time
    /// and a separate host deadline for `Controller::wait`.
    pub async fn resonance<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Resonance> {
        let p = self.calibration_program()?;
        let ms = sample(io, h, p.word(F0_EST, b"TONE_DURATION_MS", false)?).await?;
        let test = if ms == 0 {
            let span = sample(io, h, p.word(F0_EST, b"FREQ_SPAN", false)?).await?;
            let center = sample(io, h, p.word(F0_EST, b"FREQ_CENTRE", false)?).await?;
            Resonance::Chirp { span, center }
        } else {
            Resonance::Tone(ms)
        };
        test.duration().ok_or(FAILED)?;
        Ok(test)
    }
    /// Programmed resistance measurement plus 6 ms SVC initialization
    /// and the firmware's 10 ms buffer.
    pub async fn resistance_duration<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Duration> {
        let p = self.calibration_program()?;
        let time = sample(io, h, p.word(p.info.id, b"REDC_PLAYTIME_MS", false)?).await?;
        Ok(ms(u64::from(time) + 16))
    }
    /// Read the last inductance measurement after the completion event.
    /// Zero means no estimate. Units and tuning selection are firmware specific.
    pub async fn inductance<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Option<u32>> {
        let reg = status(self.ready()?.program, b"LE_EST_STATUS")?;
        let value = sample(io, h, reg).await?;
        Ok((value != 0).then_some(value))
    }
    /// Measure using the maintenance haptics firmware's status path.
    /// The first read is delayed by one poll interval. Use [`INDUCTANCE`]
    /// for Linux timing. A timeout or interrupted measurement needs reset.
    pub async fn maintenance_inductance<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        io: &mut T,
        h: &H,
        bound: Bound,
    ) -> Result<u32> {
        let p = self.haptics()?;
        if p.info.revision >> 16 != 0x27 {
            return Err(Error::Unsupported(Unsupported::Feature));
        }
        if bound.poll.is_zero() || bound.poll > bound.limit {
            return Err(BAD_CONTROL);
        }
        let reg = status(p, b"LE_EST_STATUS")?;
        irq::protection(io, h).await?;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            mailbox(io, h, 0x0700_0004, self.cfg.timeouts.mailbox).await?;
            delay(h, bound.poll).await;
            let mut pace = Paced::start(
                h,
                Wait::Inductance,
                bound.with_limit(bound.limit.saturating_sub(bound.poll)),
            );
            loop {
                let value = sample(io, h, reg).await?;
                if value != 0 {
                    return pace.ready(Ok(value));
                }
                pace.not_yet(value).await?;
            }
        }
        .await;
        self.finish(h, State::Ready, r)
    }
    /// Read all six DVL equalizer words in hardware order.
    pub async fn peq<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<[u32; 6]> {
        let p = self.ready()?.program;
        let reg = p.array(DVL, b"PEQ_COEF1_X", 6, false)?;
        let mut values = [0; 6];
        for (i, v) in values.iter_mut().enumerate() {
            *v = sample(io, h, reg.at(i, 4)).await?;
        }
        Ok(values)
    }
    /// Apply six trusted DVL equalizer words while idle. Firmware can
    /// name the first word of the coefficient array. Check the full
    /// extent against the algorithm's memory and verify every write.
    pub async fn set_peq<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        values: [u32; 6],
    ) -> Result<()> {
        let p = self.ready()?.program;
        let reg = p.array(DVL, b"PEQ_COEF1_X", 6, true)?;
        if values.iter().any(|&v| v > DATA_MASK) {
            return Err(BAD_CONTROL);
        }
        enter(h, &mut self.state, State::Starting);
        let r = async {
            for (i, value) in values.into_iter().enumerate() {
                set(io, h, reg.at(i, 4), value).await?;
            }
            Ok(())
        }
        .await;
        self.finish(h, State::Ready, r)
    }
}
#[cfg(kani)]
#[kani::proof]
fn offsets() {
    let units: i32 = kani::any();
    if let Some(value) = Offset::q14(units) {
        assert!(units.unsigned_abs() <= 100 << 14);
        assert_eq!(Offset::from_word(value.word()), Some(value));
    } else {
        assert!(units.unsigned_abs() > 100 << 14);
    }
    let raw: u32 = kani::any();
    if let Some(value) = Offset::from_word(raw) {
        assert!(raw <= DATA_MASK && value.word() == raw);
        assert!(raw <= 0x0019_0000 || raw >= 0x00e7_0000);
    }
}
