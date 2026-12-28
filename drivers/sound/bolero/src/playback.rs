//! Receive interpolators. linux: rx_macro_set_interpolator_rate,
//! rx_macro_enable_interp_clk, rx_macro_enable_{main,mix}_path,
//! rx_macro_enable_rx_path_clk and rx_macro_event_handler.
use crate::{
    Controller, Error, Family, Iir, Result, Unsupported, Version, Windows,
    ctrl::gain,
    error::{BUSY, CONFLICT, INPUT, LINK, PATH_ERROR, RATE, STATE},
    rate_code,
    regs::{
        PATH, RX_COMPANDER0_CTL0, RX_COMPANDER0_CTL7, RX_COMPANDER0_CTL10, RX_INP_MUX_RX_INT0_CFG0,
        RX_INP_MUX_RX_INT0_CFG1, RX_INP_MUX_SIDETONE_SRC_CFG0, RX_RX0_RX_PATH_CFG0,
        RX_RX0_RX_PATH_CFG1, RX_RX0_RX_PATH_CFG2, RX_RX0_RX_PATH_CFG3, RX_RX0_RX_PATH_CTL,
        RX_RX0_RX_PATH_DSM_CTL, RX_RX0_RX_PATH_MIX_CTL, RX_RX0_RX_PATH_SEC1, RX_RX0_RX_PATH_SEC3,
        RX_RX0_RX_PATH_SEC7, RX_RX0_RX_VOL_CTL, RX_RX0_RX_VOL_MIX_CTL, RX_RX2_RX_PATH_DSM_CTL,
        RX_RX2_RX_PATH_SEC7, RX_SIDETONE_SRC0_ST_SRC_PATH_CTL,
    },
};
use hw::{Diag, Mmio, Reg};
mod processing;
pub use processing::{Aux, Headphone, impedance_gain};
/// Physical interpolator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    /// First headphone or earpiece.
    Left,
    /// Second headphone.
    Right,
    /// Auxiliary.
    Aux,
}

impl Channel {
    pub(crate) const ALL: [Self; 3] = [Self::Left, Self::Right, Self::Aux];
    pub(crate) const fn index(self) -> usize {
        self as usize
    }
}
/// Destination and associated processing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    /// Left headphone or earpiece.
    Left(Headphone),
    /// Right headphone.
    Right(Headphone),
    /// Auxiliary output.
    Aux(Aux),
}

impl Output {
    /// Interpolator to configure.
    pub const fn channel(self) -> Channel {
        match self {
            Self::Left(_) => Channel::Left,
            Self::Right(_) => Channel::Right,
            Self::Aux(_) => Channel::Aux,
        }
    }
    fn headphone(self) -> Option<Headphone> {
        match self {
            Self::Left(h) | Self::Right(h) => Some(h),
            Self::Aux(_) => None,
        }
    }
}
/// Primary mixer source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Disconnected input.
    Zero,
    /// TX decimator 0 or 1.
    Tx(u8),
    /// Filtered audio.
    Iir(Iir),
    /// LPASS receive input 0 to 5.
    Receive(u8),
}

impl Source {
    /// Main path mux encoding.
    pub const fn code(self) -> Result<u8> {
        match self {
            Self::Zero => Ok(0),
            Self::Tx(n) if n < 2 => Ok(n + 1),
            Self::Iir(id) => Ok(3 + id as u8),
            Self::Receive(n) if n < 6 => Ok(5 + n),
            _ => Err(INPUT),
        }
    }
}
/// Convert an RX0 to RX5 source into its codec DMA port number and
/// one-bit channel mask. linux: rx_macro_get_channel_map.
pub const fn dma_input(n: u8) -> Result<(u8, u8)> {
    match n {
        0..=3 => Ok((n / 2, 1 << (n % 2))),
        4..=5 => Ok((n - 2, 1)),
        _ => Err(INPUT),
    }
}
/// Sidetone sample rate converter selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sidetone {
    /// No sidetone.
    Off,
    /// IIR0 through SRC0.
    First,
    /// IIR1 through SRC1.
    Second,
    /// Add both converted streams.
    Sum,
}

impl Sidetone {
    fn uses(self, id: Iir) -> bool {
        self as u8 & (1 << id.index()) != 0
    }
}
/// Additional single-input mixer path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mix {
    /// Receive input 0 through 5.
    pub input: u8,
    /// Sample rate in Hz.
    pub rate: u32,
    /// PCM width in bits.
    pub width: u8,
    /// Digital gain, -84 to +40.
    pub gain: i8,
}

/// One receive path, including both mixer branches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Playback {
    /// Destination and processing.
    pub output: Output,
    /// Primary input selectors.
    pub main: [Source; 3],
    /// Main path rate in Hz.
    pub rate: u32,
    /// PCM width in bits.
    pub width: u8,
    /// Main digital gain, -84 to +40.
    pub gain: i8,
    /// Secondary mixer branch.
    pub mix: Option<Mix>,
    /// Optional converted sidetone.
    pub sidetone: Sidetone,
}

fn format(rate: u32, width: u8, family: Family) -> Result<u8> {
    let (code, clock) = rate_code(rate)?;
    if family != clock || !matches!(width, 16 | 24 | 32) {
        return Err(RATE);
    }
    Ok(code)
}
impl Playback {
    pub(crate) fn uses(self, id: Iir) -> bool {
        self.sidetone.uses(id) || self.main.contains(&Source::Iir(id))
    }
    pub(crate) fn port(self, n: u8) -> Option<(u32, u8)> {
        if self.main.contains(&Source::Receive(n)) {
            Some((self.rate, self.width))
        } else {
            self.mix.filter(|m| m.input == n).map(|m| (m.rate, m.width))
        }
    }
    /// Validate route shape and compute the two mux bytes in register order.
    pub fn mux(self, family: Family) -> Result<[u8; 2]> {
        let [a, b, c] = self.main;
        let first = a.code()? | (b.code()? << 4);
        let mut second = c.code()? << 4;
        format(self.rate, self.width, family)?;
        gain(self.gain)?;
        if let Some(m) = self.mix {
            dma_input(m.input)?;
            format(m.rate, m.width, family)?;
            gain(m.gain)?;
            if self.port(m.input) != Some((m.rate, m.width)) {
                return Err(CONFLICT);
            }
            second |= m.input + 1;
        }
        if first == 0 && second == 0 && self.sidetone == Sidetone::Off {
            return Err(INPUT);
        }
        Ok([first, second])
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Active {
    pub(crate) settings: Playback,
    muted: bool,
    pending: bool,
    derate: bool,
    impedance: Option<u16>,
}
impl Active {
    fn channel(self) -> Channel {
        self.settings.output.channel()
    }
    fn gains(self) -> (i8, i8, bool) {
        let s = self.settings;
        let (trim, half) = self.impedance.map_or((0, false), impedance_gain);
        let mut gain = s.gain;
        let mut mix = s.mix.map_or(0, |m| m.gain);
        if trim < 0 {
            gain = gain.min(trim);
            mix = mix.min(trim);
        }
        if self.derate && gain >= 0 {
            gain -= 6;
        }
        (gain, mix, half)
    }
}
pub(crate) struct Regs {
    control: Reg<u32>,
    mix: Reg<u32>,
    cfg: Reg<u32>,
    cfg1: Reg<u32>,
    cfg2: Reg<u32>,
    pub(crate) cfg3: Reg<u32>,
    volume: Reg<u32>,
    mix_volume: Reg<u32>,
    half: Reg<u32>,
    harmonic: Reg<u32>,
    pub(crate) sec7: Reg<u32>,
    dsm: Reg<u32>,
    mux: Reg<u32>,
    mux1: Reg<u32>,
    compander: Reg<u32>,
    delay: Reg<u32>,
    zones: Option<Reg<u32>>,
}
impl Regs {
    pub(crate) fn new(ch: Channel, version: Version) -> Self {
        let i = ch.index();
        let path = version.interpolator();
        let (sec7, dsm) = if ch == Channel::Aux {
            let shift = 2 * (path - PATH);
            (
                RX_RX2_RX_PATH_SEC7.at(1, shift),
                RX_RX2_RX_PATH_DSM_CTL.at(1, shift),
            )
        } else {
            (
                RX_RX0_RX_PATH_SEC7.at(i, path),
                RX_RX0_RX_PATH_DSM_CTL.at(i, path),
            )
        };
        Self {
            control: RX_RX0_RX_PATH_CTL.at(i, path),
            mix: RX_RX0_RX_PATH_MIX_CTL.at(i, path),
            cfg: RX_RX0_RX_PATH_CFG0.at(i, path),
            cfg1: RX_RX0_RX_PATH_CFG1.at(i, path),
            cfg2: RX_RX0_RX_PATH_CFG2.at(i, path),
            cfg3: RX_RX0_RX_PATH_CFG3.at(i, path),
            volume: RX_RX0_RX_VOL_CTL.at(i, path),
            mix_volume: RX_RX0_RX_VOL_MIX_CTL.at(i, path),
            half: RX_RX0_RX_PATH_SEC1.at(i, path),
            harmonic: RX_RX0_RX_PATH_SEC3.at(i, path),
            sec7,
            dsm,
            compander: RX_COMPANDER0_CTL0.at(i, version.compander()),
            delay: RX_COMPANDER0_CTL7.at(i, version.compander()),
            zones: (version == Version::V2p8)
                .then(|| RX_COMPANDER0_CTL10.at(i, version.compander())),
            mux: RX_INP_MUX_RX_INT0_CFG0.at(i, 8),
            mux1: RX_INP_MUX_RX_INT0_CFG1.at(i, 8),
        }
    }
}
impl<M: Mmio> Windows<M> {
    fn check_gains(&self, a: Active, r: &Regs) -> Result<()> {
        let (main, mix, half) = a.gains();
        self.expect(r.volume, 0xff, main.cast_unsigned())?;
        if a.settings.mix.is_some() {
            self.expect(r.mix_volume, 0xff, mix.cast_unsigned())?;
        }
        if a.channel() != Channel::Aux {
            self.expect(r.half, 1, u8::from(half))?;
        }
        Ok(())
    }
    fn verify_output(&self, a: Active, r: &Regs) -> Result<()> {
        self.expect(r.control, 0x20, 0x20)?;
        self.expect(r.mix, 0x20, if a.settings.mix.is_some() { 0x20 } else { 0 })?;
        self.check_gains(a, r)
    }
    fn gains(&self, a: Active, r: &Regs) -> Result<()> {
        let (main, mix, half) = a.gains();
        self.write(r.volume, main.cast_unsigned());
        if a.settings.mix.is_some() {
            self.write(r.mix_volume, mix.cast_unsigned());
        }
        if a.channel() != Channel::Aux {
            self.bits(r.half, 1, half)?;
        }
        self.check_gains(a, r)
    }
    fn quiet(&self, r: &Regs, on: bool) -> Result<()> {
        // Attempt both mute gates even if one bank rejects the
        // write. A failed unmute must not open the second branch.
        let update = |reg| self.latch(reg, 0x10, if on { 0x10 } else { 0 });
        let primary = update(r.control);
        if primary == Err(Error::Gone) || (!on && primary.is_err()) {
            return primary;
        }
        let secondary = update(r.mix);
        if secondary == Err(Error::Gone) {
            return secondary;
        }
        primary.and(secondary)
    }
    fn route(&self, s: Playback, r: &Regs, mux: [u8; 2]) -> Result<()> {
        self.write(r.mux, mux[0]);
        self.write(r.mux1, mux[1]);
        let shift = 2 + 2 * s.output.channel().index();
        self.set(
            RX_INP_MUX_SIDETONE_SRC_CFG0,
            3 << shift,
            (s.sidetone as u8) << shift,
        )?;
        self.set(r.control, 15, rate_code(s.rate)?.0)?;
        if let Some(m) = s.mix {
            self.set(r.mix, 15, rate_code(m.rate)?.0)?;
        }
        self.quiet(r, true)?;
        self.bits(r.dsm, 1, true)?;
        self.set(r.cfg2, 3, 3)
    }
    fn reset_interpolator(&self, r: &Regs, mix: bool) -> Result<()> {
        self.quiet(r, true)?;
        if mix {
            self.bits(r.mix, 0x20, false)?;
        }
        self.steps(&[
            (r.dsm, 1, 0),
            (r.control, 0x20, 0),
            (r.control, 0x40, 0x40),
            (r.control, 0x40, 0),
            (r.control, 15, 4),
            (r.cfg2, 3, 0),
        ])?;
        if mix {
            self.steps(&[(r.mix, 0x40, 0x40), (r.mix, 0x40, 0)])?;
        }
        Ok(())
    }
}
impl<M: Mmio> Controller<M> {
    fn regs(&self, ch: Channel) -> Result<Regs> {
        Ok(Regs::new(ch, self.chip.ok_or(STATE)?.version))
    }
    /// Feed the headphones PCM instead of delta-sigma data, for an analog
    /// codec 2.8 that takes both. The headphone options for the compander,
    /// harmonic correction and idle detection then have no effect. Change
    /// it while nothing plays.
    pub fn set_pcm(&mut self, on: bool) -> Result<()> {
        if self.running()?.version != Version::V2p8 {
            return Err(Error::Unsupported(Unsupported::Extension));
        }
        if self.playback.iter().any(Option::is_some) {
            return Err(BUSY);
        }
        self.pcm = on;
        Ok(())
    }
    fn verify(&self, s: Playback) -> Result<[u8; 2]> {
        self.running()?;
        let mux = s.mux(self.demand.rx.ok_or(LINK)?)?;
        if self.playback[s.output.channel().index()].is_some() {
            return Err(BUSY);
        }
        if matches!(s.output, Output::Aux(Aux { limiter: true, .. })) && self.cfg.bcl.is_none() {
            return Err(INPUT);
        }
        for src in s.main {
            if let Source::Tx(n) = src {
                self.tx_source(n)?;
            }
        }
        for id in Iir::BOTH {
            if s.uses(id) && !self.filters.active(id) {
                return Err(INPUT);
            }
        }
        for other in self.playback.iter().flatten() {
            let prev = other.settings;
            if let (Some(a), Some(b)) = (prev.output.headphone(), s.output.headphone())
                && a.ear != b.ear
            {
                return Err(CONFLICT);
            }
            for n in 0..6 {
                if let (Some(a), Some(b)) = (prev.port(n), s.port(n))
                    && a != b
                {
                    return Err(CONFLICT);
                }
            }
        }
        Ok(mux)
    }
    fn sidetone(&self, r: &Regs, route: Sidetone, on: bool) -> Result<()> {
        for id in Iir::BOTH {
            if route.uses(id)
                && !self
                    .playback
                    .iter()
                    .flatten()
                    .any(|a| a.settings.sidetone.uses(id))
            {
                self.io.bits(
                    RX_SIDETONE_SRC0_ST_SRC_PATH_CTL.at(id.index(), 0x10),
                    0x10,
                    on,
                )?;
            }
        }
        self.io.bits(r.cfg1, 0x10, on)
    }
    fn enable(&mut self, s: Playback, mux: [u8; 2]) -> Result<()> {
        let a = Active {
            settings: s,
            muted: true,
            pending: false,
            derate: false,
            impedance: None,
        };
        let ch = a.channel();
        let r = self.regs(ch)?;
        self.io.route(s, &r, mux)?;
        self.processing(s, &r, true)?;
        self.verify_power(s, &r)?;
        if s.sidetone != Sidetone::Off {
            self.sidetone(&r, s.sidetone, true)?;
        }
        self.io.bits(r.control, 0x20, true)?;
        self.io.bits(r.mix, 0x20, s.mix.is_some())?;
        self.io.gains(a, &r)?;
        self.playback[ch.index()] = Some(a);
        Ok(())
    }
    /// Configure an idle interpolator, pulse resets and start it muted.
    /// Unmute after the corresponding analog path has settled.
    pub fn play<H: Diag + ?Sized>(&mut self, h: &H, s: Playback) -> Result<()> {
        let mux = self.verify(s)?;
        self.begin(h);
        let res = self.enable(s, mux);
        self.finish(h, res)
    }
    fn active(&self, ch: Channel) -> Result<Active> {
        self.running()?;
        self.playback[ch.index()].ok_or(PATH_ERROR)
    }
    /// Requested settings and last confirmed mute state. While
    /// `playback_pending` is true, false means silence is unconfirmed.
    pub fn playing(&self, ch: Channel) -> Option<(Playback, bool)> {
        self.playback[ch.index()].map(|a| (a.settings, a.muted))
    }
    /// Whether the last mute or gain change needs recovery. On an
    /// uncertain write, the requested gains and protection are retained
    /// and both mute gates are asserted where possible.
    pub fn playback_pending(&self, ch: Channel) -> bool {
        self.playback[ch.index()].is_some_and(|a| a.pending)
    }
    fn commit_output(&mut self, mut a: Active, result: Result<()>) -> Result<()> {
        let ch = a.channel();
        let mut outcome = result;
        a.pending = result.is_err();
        if a.pending {
            let quiet = if result == Err(Error::Gone) {
                result
            } else {
                self.regs(ch).and_then(|r| self.io.quiet(&r, true))
            };
            a.muted = quiet.is_ok();
            if quiet == Err(Error::Gone) {
                outcome = quiet;
            }
        }
        self.playback[ch.index()] = Some(a);
        outcome
    }
    fn change_gains(&mut self, a: Active) -> Result<()> {
        if a.pending {
            return Err(BUSY);
        }
        let result = self.io.gains(a, &self.regs(a.channel())?);
        self.commit_output(a, result)
    }
    /// Apply the analog codec mute event to both mixer branches.
    /// After a failed update, use `mute(ch,true)` to confirm silence
    /// and restore the requested gains before unmuting again.
    pub fn mute(&mut self, ch: Channel, mute: bool) -> Result<()> {
        let mut a = self.active(ch)?;
        if a.pending && !mute {
            return Err(BUSY);
        }
        let r = self.regs(ch)?;
        a.muted = mute;
        let result = if mute {
            self.io.quiet(&r, true).and_then(|()| {
                if a.pending {
                    self.io.gains(a, &r)
                } else {
                    Ok(())
                }
            })
        } else {
            self.io
                .verify_output(a, &r)
                .and_then(|()| self.verify_power(a.settings, &r))
                .and_then(|()| self.io.quiet(&r, false))
        };
        self.commit_output(a, result)
    }
    /// Set the main and optional secondary gains. Specify a second
    /// gain exactly when the secondary mixer is active.
    pub fn volume(&mut self, ch: Channel, main: i8, mix: Option<i8>) -> Result<()> {
        let mut a = self.active(ch)?;
        gain(main)?;
        a.settings.gain = main;
        match (&mut a.settings.mix, mix) {
            (Some(m), Some(v)) => {
                gain(v)?;
                m.gain = v;
            }
            (None, None) => {}
            _ => return Err(INPUT),
        }
        self.change_gains(a)
    }
    /// Apply temporary PA attenuation and a measured low-impedance
    /// limit without losing the configured gains. Use `None` to clear
    /// the impedance correction.
    pub fn protect(&mut self, ch: Channel, derate: bool, ohms: Option<u16>) -> Result<()> {
        let mut a = self.active(ch)?;
        if ch == Channel::Aux {
            return Err(INPUT);
        }
        a.derate = derate;
        a.impedance = ohms;
        self.change_gains(a)
    }
    /// Re-latch the compander on the codec soft reset event.
    pub fn reset_compander(&mut self, ch: Channel) -> Result<()> {
        let a = self.active(ch)?;
        if !a.settings.output.headphone().is_some_and(|h| h.compander) {
            return Err(INPUT);
        }
        let r = self.regs(ch)?.compander;
        self.io.write(r, self.io.read(r)?);
        Ok(())
    }
    fn disable(&mut self, s: Playback) -> Result<()> {
        let ch = s.output.channel();
        let r = self.regs(ch)?;
        self.playback[ch.index()] = None;
        if s.sidetone != Sidetone::Off {
            self.sidetone(&r, s.sidetone, false)?;
        }
        self.io.reset_interpolator(&r, s.mix.is_some())?;
        self.processing(s, &r, false)?;
        self.io.write(r.mux, 0);
        self.io.write(r.mux1, 0);
        self.io
            .set(RX_INP_MUX_SIDETONE_SRC_CFG0, 3 << (2 + 2 * ch.index()), 0)
    }
    /// Mute, disable, reset and disconnect an interpolator. Release
    /// any echo routes consuming it first.
    pub fn stop_playing<H: Diag + ?Sized>(&mut self, h: &H, ch: Channel) -> Result<()> {
        let a = self.active(ch)?;
        if self.filters.reflects(ch) {
            return Err(BUSY);
        }
        self.begin(h);
        let res = self.disable(a.settings);
        self.finish(h, res)
    }
}
