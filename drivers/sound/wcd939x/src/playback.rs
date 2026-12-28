//! Receive paths, companders, converters and output amplifiers.
//! linux: wcd939x_rx_mux, wcd939x_codec_hphl_dac_event,
//! wcd939x_codec_enable_hphl_pa and the right and earpiece paths.
use crate::{
    Controller, Error, Events, Fault, Invalid, Result, Routes, Signals, Timeouts,
    error::{BUSY, GAIN, STATE, bus},
    io::Io,
    regs as r,
    route::detached,
};
use hw::{Diag, Sleep, lifecycle::enter, wait::delay};
use soundwire::{Bus, Direction, Manager, Schedule};
/// Headphone supply mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Class H high fidelity.
    HHiFi,
    /// Class H low power.
    HLp,
    /// Class AB.
    Ab,
    /// Class H reduced-power high fidelity.
    HLoHiFi,
    /// Class H ultra-low power.
    HUlp,
    /// Class AB high fidelity.
    AbHiFi,
    /// Class AB low power.
    AbLp,
    /// Class AB reduced-power high fidelity.
    AbLoHiFi,
}
impl Mode {
    /// Class H tracking requires a separate transport channel.
    pub const fn tracking(self) -> bool {
        matches!(self, Self::HHiFi | Self::HLp | Self::HLoHiFi | Self::HUlp)
    }
    pub(crate) const fn hifi(self) -> bool {
        matches!(
            self,
            Self::HHiFi | Self::HLoHiFi | Self::AbHiFi | Self::AbLoHiFi
        )
    }
    /// linux: wcd_clsh_set_hph_mode.
    pub(crate) const fn level(self) -> u8 {
        match self {
            Self::HHiFi | Self::AbHiFi => 8,
            Self::HLoHiFi | Self::HLp | Self::AbLp | Self::AbLoHiFi => 4,
            Self::HUlp | Self::Ab => 12,
        }
    }
    const fn filtered(self) -> bool {
        matches!(self, Self::HLp | Self::HLoHiFi | Self::HUlp)
    }
}
/// Receive clock family, from the receive macro's clock notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Clock {
    /// 9.6 MHz.
    Mhz9p6 = 0,
    /// 12.288 MHz.
    Mhz12p288 = 1,
    /// 11.2896 MHz, for multiples of 44.1 kHz.
    Mhz11p2896 = 2,
}
impl Clock {
    /// Droop filter for this family. 12.288 MHz keeps the reset value.
    const fn droop(self) -> Option<u8> {
        match self {
            Self::Mhz9p6 => Some(3),
            Self::Mhz12p288 => None,
            Self::Mhz11p2896 => Some(2),
        }
    }
}
/// How the receive macro sends headphone samples.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stream {
    /// Modulated by the macro, companded over separate channels.
    Density,
    /// Pulse code samples. The codec interpolates and compands.
    Pcm(Clock),
}
/// One enabled headphone channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Headphone {
    /// Attenuation from 0 (+6 dB) to 24 (−30 dB) in 1.5 dB steps. The
    /// compander overrides it.
    pub gain: u8,
    /// Enable the matching compander channel.
    pub compander: bool,
}
/// Crosstalk cancellation of one channel, from impedance calibration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crosstalk {
    /// Coefficient mantissa.
    pub alpha: u8,
    /// Coefficient scale, 0 to 31.
    pub scale: u8,
}
/// Headphone output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Headphones {
    /// Left channel.
    pub left: Option<Headphone>,
    /// Right channel.
    pub right: Option<Headphone>,
    /// Class H or AB mode.
    pub mode: Mode,
    /// Sample transport.
    pub stream: Stream,
    /// Cancellation for left and right. Needs both channels.
    pub crosstalk: Option<[Crosstalk; 2]>,
}
impl Headphones {
    const fn sides(self) -> [Option<Headphone>; 2] {
        [self.left, self.right]
    }
    fn active(self) -> impl Iterator<Item = (usize, Headphone)> {
        self.sides()
            .into_iter()
            .enumerate()
            .filter_map(|(i, p)| Some((i, p?)))
    }
    /// Amplifier enable bits, left in bit 7.
    const fn enables(self) -> u8 {
        ((self.left.is_some() as u8) << 7) | ((self.right.is_some() as u8) << 6)
    }
    fn settle(self, t: &Timeouts) -> core::time::Duration {
        if self.active().any(|(_, p)| !p.compander) {
            t.headphone
        } else {
            t.compressed
        }
    }
    fn signals(self) -> Result<Signals> {
        if self.active().any(|(_, p)| p.gain > 24) {
            return Err(GAIN);
        }
        if self.enables() == 0 {
            return Err(Error::Invalid(Invalid::Outputs));
        }
        if let Some(c) = self.crosstalk {
            if self.enables() != 0xc0 {
                return Err(Error::Invalid(Invalid::Outputs));
            }
            if c.iter().any(|c| c.scale > 31) {
                return Err(Error::Invalid(Invalid::Crosstalk));
            }
        }
        let mut s = if self.mode.tracking() {
            Signals::CLASS_H
        } else {
            Signals::NONE
        };
        for (i, p) in self.active() {
            match self.stream {
                Stream::Pcm(_) => s |= [Signals::PCM_L, Signals::PCM_R][i],
                Stream::Density => {
                    s |= [Signals::LEFT, Signals::RIGHT][i];
                    if p.compander {
                        s |= [Signals::COMP_L, Signals::COMP_R][i];
                    }
                }
            }
        }
        Ok(s)
    }
}
/// Earpiece receive mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EarSource {
    /// Third receive channel.
    Third = 0,
    /// First receive channel.
    First = 1,
}
/// Earpiece output, always in class AB high fidelity mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ear {
    /// Receive mux.
    pub source: EarSource,
    /// Gain index from 0 (+6 dB) to 16 (−18 dB).
    pub gain: u8,
}
/// The output to run. Linux leaves supply settings of a combined
/// headphone and earpiece path unprogrammed, so they are exclusive here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Playback {
    /// Headphones.
    Headphones(Headphones),
    /// Earpiece.
    Ear(Ear),
}
impl Playback {
    /// Determine the exact set of carrier, compander and tracking channels.
    pub fn signals(self) -> Result<Signals> {
        match self {
            Self::Headphones(p) => p.signals(),
            Self::Ear(e) if e.gain > 16 => Err(GAIN),
            Self::Ear(e) => Ok(match e.source {
                EarSource::Third => Signals::EAR,
                EarSource::First => Signals::LEFT,
            }),
        }
    }
    /// Watchdogs exist for pulse density paths only.
    fn watchdogs(self) -> Events {
        match self {
            Self::Ear(_) => Events::EAR_WATCHDOG,
            Self::Headphones(p) if p.stream == Stream::Density => {
                let mut events = Events::NONE;
                for (i, _) in p.active() {
                    events |= [Events::LEFT_WATCHDOG, Events::RIGHT_WATCHDOG][i];
                }
                events
            }
            Self::Headphones(_) => Events::NONE,
        }
    }
}
/// Compander zone levels and path gain, for low power and other modes.
/// linux: wcd939x_config_power_mode.
const ZONES: [([u8; 4], u8); 2] = [
    ([0x1e, 0x2a, 0x36, 0x3c], 0),
    ([0x21, 0x30, 0x3f, 0x48], 0x0c),
];
impl<B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'_, B, H> {
    async fn rx_clocks(&mut self, on: bool) -> Result<()> {
        if on {
            self.steps(&[
                (r::RX_SUPPLIES, 1, 1),
                (r::CDC_ANA_CLK_CTL, 1, 1),
                (r::CDC_ANA_CLK_CTL, 2, 2),
                (r::CDC_ANA_CLK_CTL, 4, 4),
                (r::CDC_DIG_CLK_CTL, 1, 1),
                (r::CDC_DIG_CLK_CTL, 2, 2),
                (r::CDC_DIG_CLK_CTL, 4, 4),
            ])
            .await
        } else {
            self.steps(&[
                (r::RX_SUPPLIES, 0x40, 0),
                (r::RX_SUPPLIES, 0x80, 0),
                (r::CDC_DIG_CLK_CTL, 4, 0),
                (r::CDC_DIG_CLK_CTL, 2, 0),
                (r::CDC_DIG_CLK_CTL, 1, 0),
                (r::CDC_ANA_CLK_CTL, 4, 0),
                (r::CDC_ANA_CLK_CTL, 2, 0),
                (r::CDC_ANA_CLK_CTL, 1, 0),
                (r::RX_SUPPLIES, 1, 0),
            ])
            .await
        }
    }
    /// Compander inside the codec, for pulse code streams.
    async fn compander(&mut self, i: usize, mode: Mode, t: &Timeouts) -> Result<()> {
        let (zones, gain) = ZONES[usize::from(mode == Mode::HUlp)];
        for (n, v) in zones.into_iter().enumerate() {
            let zone = r::COMP_CTL12.at(i, 0x20).at(n, 1);
            self.set(zone, 0x7f, v).await?;
        }
        self.set(r::COMP_CTL17.at(i, 0x20), 0x3f, gain).await?;
        let ctl = r::COMP_CTL0.at(i, 0x20);
        self.steps(&[
            (r::HPH_L_EN.at(i, 3), 0x20, 0),
            (r::COMP_CTL7.at(i, 0x20), 0x1e, 0),
            (ctl, 1, 1),
        ])
        .await?;
        delay(self.h, t.compander_clock).await;
        let enable = 2 >> i;
        self.steps(&[
            (ctl, 2, 2),
            (ctl, 2, 0),
            (r::CDC_COMP_CTL_0, enable, enable),
        ])
        .await
    }
    async fn receive(&mut self, out: Headphones, t: &Timeouts) -> Result<()> {
        if let Stream::Pcm(_) = out.stream
            && out.mode == Mode::HUlp
        {
            self.set(r::REFBUFF_UHQA_CTL, 0x0f, 0x05).await?;
        }
        for (i, p) in out.active() {
            if !p.compander {
                self.latch(r::PA_GAIN_CTL_L.at(i, 3), 0x1f, p.gain).await?;
                self.set(r::HPH_L_EN.at(i, 3), 0x20, 0x20).await?;
            } else if out.stream != Stream::Density {
                self.compander(i, out.mode, t).await?;
            }
            if let Some(c) = out.crosstalk {
                self.steps(&[
                    (r::HPHL_RX_PATH_SEC1.at(i, 4), 0xff, c[i].alpha),
                    (r::HPHL_RX_PATH_SEC0.at(i, 4), 0x1f, c[i].scale),
                    (r::HPHL_RX_PATH_SEC3.at(i, 4), 0xff, 0x4f),
                    (r::HPHL_RX_PATH_SEC2.at(i, 4), 0x1f, 0x11),
                ])
                .await?;
            }
        }
        if out.crosstalk.is_some() {
            self.set(r::RX_PATH_CFG2, 0x0f, 0x0f).await?;
        }
        if let Stream::Pcm(clock) = out.stream {
            let hifi = matches!(out.mode, Mode::HHiFi | Mode::AbHiFi);
            self.set(r::TOP_CLK_CFG, 0x06, (clock as u8) << 1).await?;
            self.bits(r::TOP_CFG0, 2, hifi).await?;
            for (i, _) in out.active() {
                if let Some(droop) = clock.droop() {
                    self.set(r::HPHL_RX_PATH_CFG1.at(i, 2), 3, droop).await?;
                }
                let cfg = r::HPHL_RX_PATH_CFG0.at(i, 2);
                self.set(cfg, 1 << i, 1 << i).await?;
                self.set(cfg, 2 << i, 2 << i).await?;
            }
        }
        Ok(())
    }
    async fn converters(&mut self, out: Headphones, t: &Timeouts) -> Result<()> {
        let density = out.stream == Stream::Density;
        if density {
            self.set(r::RDAC_CLK_CTL1, 0x80, 0).await?;
        }
        let mut compander = false;
        for (i, p) in out.active() {
            self.set(r::CDC_HPH_GAIN_CTL, 4 << i, 4 << i).await?;
            self.set(r::RDAC_HD2_CTL_L.at(i, 1), 0x3f, 0x1d).await?;
            if density {
                self.bits(r::CDC_COMP_CTL_0, 2 >> i, p.compander).await?;
                compander |= p.compander;
            }
        }
        if compander {
            delay(self.h, t.compander).await;
        }
        if density {
            if compander {
                self.set(r::HPH_TIMER1, 2, 0).await?;
            }
            return Ok(());
        }
        self.set(r::HPH_TIMER1, 2, 0).await?;
        self.write(r::VNEG_CTRL_1, 0xeb).await?;
        let bias = if out.mode == Mode::HLoHiFi {
            0x52
        } else {
            0x64
        };
        self.write(r::RDAC_BIAS_LOHIFI, bias).await
    }
    async fn amplifiers(&mut self, out: Headphones, t: &Timeouts) -> Result<()> {
        let density = out.stream == Stream::Density;
        let bypass = density && out.mode.filtered();
        self.power_up(out.mode, t).await?;
        if bypass {
            self.set(r::REFBUFF_LP_CTL, 1, 1).await?;
        }
        if out.mode == Mode::HLoHiFi {
            self.set(r::HPH, 0x0c, 0).await?;
        }
        self.set(r::VNEG_CTRL_4, 0xf0, 0xd0).await?;
        self.set(r::HPH, 0x30, out.enables() >> 2).await?;
        delay(self.h, t.reference).await;
        if density {
            for (i, _) in out.active() {
                self.latch(r::PDM_WD_CTL0.at(i, 1), 7, 3).await?;
            }
        }
        self.latch(r::HPH, 0xc0, out.enables()).await?;
        delay(self.h, out.settle(t)).await;
        if bypass {
            self.set(r::REFBUFF_LP_CTL, 1, 0).await?;
        }
        self.set(r::HPH_TIMER1, 2, 2).await?;
        if !out.mode.tracking() {
            self.set(r::RX_SUPPLIES, 2, 2).await?;
        }
        Ok(())
    }
    async fn earpiece(&mut self, ear: Ear, t: &Timeouts) -> Result<()> {
        self.steps(&[
            (r::CDC_EAR_PATH_CTL, 1, ear.source as u8),
            (r::CDC_EAR_GAIN_CTL, 1, 1),
            (r::EAR_DAC_CON, 0x80, 0),
        ])
        .await?;
        delay(self.h, t.compander).await;
        self.power_up(Mode::AbHiFi, t).await?;
        self.set(r::VNEG_CTRL_4, 0xf0, 0xd0).await
    }
    async fn earpiece_on(&mut self, ear: Ear, t: &Timeouts) -> Result<()> {
        // Linux arms the first watchdog for the earpiece as well.
        self.latch(r::PDM_WD_CTL0, 7, 3).await?;
        self.set(r::RX_SUPPLIES, 2, 2).await?;
        self.latch(r::EAR_COMPANDER_CTL, 0xfc, 0x80 | ear.gain << 2)
            .await?;
        self.latch(r::EAR, 0x80, 0x80).await?;
        delay(self.h, t.ear_start).await;
        Ok(())
    }
    async fn silence(&mut self) -> Result<()> {
        let mut outcome = Ok(());
        for (reg, mask) in [(r::HPH, 0xc0), (r::EAR, 0x80)] {
            match self.latch(reg, mask, 0).await {
                // The link is still responding. Shut down the other
                // amplifier before reporting a stuck one.
                Err(e @ Error::Device(Fault::Readback(_))) => outcome = Err(e),
                Err(e) => return Err(e),
                Ok(()) => {}
            }
        }
        outcome
    }
    async fn amplifiers_off(&mut self, path: Playback, t: &Timeouts) -> Result<()> {
        match path {
            Playback::Headphones(out) => {
                delay(self.h, out.settle(t)).await;
                self.silence().await?;
                delay(self.h, out.settle(t)).await;
                self.set(r::HPH, 0x30, 0).await?;
                for i in 0..2 {
                    self.set(r::PDM_WD_CTL0.at(i, 1), 7, 0).await?;
                }
                self.power_down(t).await?;
                for (i, _) in out.active() {
                    self.set(r::RDAC_HD2_CTL_L.at(i, 1), 0x3f, 1).await?;
                    self.set(r::CDC_HPH_GAIN_CTL, 4 << i, 0).await?;
                }
            }
            Playback::Ear(_) => {
                self.silence().await?;
                self.set(r::EAR_COMPANDER_CTL, 0x80, 0).await?;
                delay(self.h, t.ear_stop).await;
                self.set(r::PDM_WD_CTL0, 7, 0).await?;
                self.power_down(t).await?;
                self.set(r::EAR_DAC_CON, 0x80, 0x80).await?;
            }
        }
        Ok(())
    }
    async fn receive_off(&mut self, path: Playback, t: &Timeouts) -> Result<()> {
        if let Playback::Headphones(out) = path {
            if out.crosstalk.is_some() {
                self.set(r::RX_PATH_CFG2, 0x0f, 0).await?;
            }
            self.set(r::CDC_COMP_CTL_0, 3, 0).await?;
            for i in 0..2 {
                self.set(r::PA_GAIN_CTL_L.at(i, 3), 0x1f, UNITY).await?;
                self.set(r::HPH_L_EN.at(i, 3), 0x20, 0x20).await?;
            }
            if out.stream != Stream::Density {
                for (i, _) in out.active().filter(|(_, p)| p.compander) {
                    self.set(r::COMP_CTL0.at(i, 0x20), 3, 2).await?;
                }
                if out.mode == Mode::HUlp {
                    self.set(r::REFBUFF_UHQA_CTL, 0x0f, 0).await?;
                }
            }
        } else {
            delay(self.h, t.ear_start).await;
        }
        self.rx_clocks(false).await
    }
}
/// 0 dB.
const UNITY: u8 = 4;
impl Controller {
    /// Enable playback. The caller supplies external buck power and keeps
    /// the receive macro muted until this returns successfully.
    pub async fn play<T: Bus + ?Sized, R: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut T,
        rx: &mut R,
        h: &H,
        path: Playback,
        routes: Routes<'_>,
    ) -> Result<()> {
        let links = self.running()?;
        if self.playing.is_some() {
            return Err(BUSY);
        }
        routes.check(links.rx, Direction::Playback, path.signals()?)?;
        self.bind_links(tx, rx, h)?;
        self.begin(tx, h)?;
        let result = async {
            let t = self.cfg.timeouts;
            let mut io = Io::new(tx, h, links.tx);
            io.rx_clocks(true).await?;
            match path {
                Playback::Headphones(out) => {
                    io.receive(out, &t).await?;
                    io.converters(out, &t).await?;
                }
                Playback::Ear(ear) => io.earpiece(ear, &t).await?,
            }
            rx.configure(h, routes.schedule).await.map_err(bus)?;
            match path {
                Playback::Headphones(out) => io.amplifiers(out, &t).await?,
                Playback::Ear(ear) => io.earpiece_on(ear, &t).await?,
            }
            self.mask(&mut io, self.events | path.watchdogs()).await?;
            self.playing = Some(path);
            Ok(())
        }
        .await;
        self.finish_output(tx, h, result).await
    }
    async fn finish_output<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        result: Result<()>,
    ) -> Result<()> {
        if matches!(result, Err(Error::Device(Fault::Readback(_)))) {
            self.emergency_stop(tx, h).await?;
            return result;
        }
        self.finish(h, result)
    }
    /// Change the analog attenuation of an active headphone channel
    /// without a compander, 0 (+6 dB) to 24 (−30 dB). Zero is left. Mute
    /// the digital source to avoid a step.
    pub async fn headphone_gain<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        side: usize,
        gain: u8,
    ) -> Result<()> {
        if gain > 24 {
            return Err(GAIN);
        }
        let mut path = self.playing.ok_or(STATE)?;
        let Playback::Headphones(out) = &mut path else {
            return Err(STATE);
        };
        match [&mut out.left, &mut out.right].into_iter().nth(side) {
            Some(Some(p)) if p.compander => return Err(BUSY),
            Some(Some(p)) => p.gain = gain,
            _ => return Err(STATE),
        }
        let links = self.begin(tx, h)?;
        let result = Io::new(tx, h, links.tx)
            .latch(r::PA_GAIN_CTL_L.at(side, 3), 0x1f, gain)
            .await;
        self.finish_output(tx, h, result).await?;
        self.playing = Some(path);
        Ok(())
    }
    /// Power down muted outputs, disconnect the playback channels and
    /// gate receive clocks. The caller may then release external buck power.
    pub async fn stop_playback<T: Bus + ?Sized, R: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut T,
        rx: &mut R,
        h: &H,
        schedule: Schedule<'_>,
    ) -> Result<()> {
        let path = self.playing.ok_or(STATE)?;
        let links = self.running()?;
        detached(schedule, links.rx)?;
        self.bind_links(tx, rx, h)?;
        self.begin(tx, h)?;
        let result = async {
            let t = self.cfg.timeouts;
            let mut io = Io::new(tx, h, links.tx);
            self.mask(&mut io, self.events.without(Events::WATCHDOGS))
                .await?;
            io.amplifiers_off(path, &t).await?;
            rx.configure(h, schedule).await.map_err(bus)?;
            io.receive_off(path, &t).await?;
            self.playing = None;
            Ok(())
        }
        .await;
        self.finish(h, result)
    }
    /// Immediately disable all output drivers before a DSP restart
    /// or on a fault. The TX link must still be available. Reset and
    /// re-enumerate before resuming normal operation.
    pub async fn emergency_stop<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<()> {
        let links = self.check_tx(tx, h)?;
        enter(h, &mut self.state, crate::State::Failed);
        Io::new(tx, h, links.tx).silence().await
    }
}
