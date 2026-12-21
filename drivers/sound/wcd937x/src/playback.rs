//! Receive DACs, output amplifiers and PDM watchdogs.
//! linux: wcd937x_rx_clk_enable, wcd937x_codec_hphl_dac_event,
//! wcd937x_codec_enable_hphl_pa and corresponding right, ear and AUX paths.
use crate::{
    Controller, Error, Events, Invalid, Result, Routes, Signals, Timeouts,
    error::{BUSY, STATE, bus},
    io::Io,
    regs::{
        ANA_EAR, ANA_EAR_COMPANDER_CTL, ANA_HPH, ANA_RX_SUPPLIES, AUX_AUXPA,
        DIGITAL_CDC_ANA_CLK_CTL, DIGITAL_CDC_AUX_GAIN_CTL, DIGITAL_CDC_COMP_CTL_0,
        DIGITAL_CDC_DIG_CLK_CTL, DIGITAL_CDC_EAR_PATH_CTL, DIGITAL_CDC_HPH_GAIN_CTL,
        DIGITAL_CDC_RX0_CTL, DIGITAL_PDM_WD_CTL0, EAR_EAR_EN_REG, FLYBACK_EN, HPH_L_EN,
        HPH_NEW_INT_HPH_TIMER1, HPH_NEW_INT_RDAC_HD2_CTL_L, HPH_NEW_INT_RDAC_HD2_CTL_R, HPH_R_EN,
        HPH_RDAC_CLK_CTL1, RX_BIAS_HPH_LOWPOWER,
    },
    route::detached,
};
use hw::{Diag, Sleep, lifecycle::enter, wait::delay};
use soundwire::{Bus, Direction, Manager, Schedule};
/// Shared output supply mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Class H high fidelity.
    HHiFi = 1,
    /// Class H low power.
    HLp = 2,
    /// Class AB.
    Ab = 3,
    /// Class H reduced-power high fidelity.
    HLoHiFi = 4,
    /// Class H ultra-low power.
    HUlp = 5,
    /// Class AB high fidelity.
    AbHiFi = 6,
}

impl Mode {
    /// Class H tracking requires a separate transport channel.
    pub const fn tracking(self) -> bool {
        !matches!(self, Self::Ab | Self::AbHiFi)
    }
    pub(crate) const fn hifi(self) -> bool {
        matches!(self, Self::HHiFi | Self::HLoHiFi | Self::AbHiFi)
    }
    pub(crate) const fn hph(self) -> u8 {
        match self {
            Self::HHiFi | Self::AbHiFi => 8,
            Self::HLoHiFi | Self::HLp => 4,
            Self::HUlp | Self::Ab => 12,
        }
    }
    const fn hd2(self) -> Option<u8> {
        match self {
            Self::HHiFi | Self::AbHiFi => Some(2),
            Self::HLoHiFi => Some(6),
            _ => None,
        }
    }
}
/// One enabled headphone channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Headphone {
    /// Volume index from 0 to 20, 20 is loudest.
    pub gain: u8,
    /// Enable the matching compander channel.
    pub compander: bool,
}

/// Earpiece receive mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EarSource {
    /// Receive channel one.
    Left,
    /// Receive channel three.
    Aux,
}

/// Earpiece output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ear {
    /// Receive mux.
    pub source: EarSource,
    /// Gain index from 0 (+6 dB) to 16 (−18 dB).
    pub gain: u8,
    /// Share the left compander when sourced from RX1.
    pub compander: bool,
}

/// A group of outputs that start and stop together.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Playback {
    /// Left headphone settings.
    pub left: Option<Headphone>,
    /// Right headphone settings.
    pub right: Option<Headphone>,
    /// Earpiece settings.
    pub ear: Option<Ear>,
    /// Auxiliary output.
    pub aux: bool,
    /// Class H or AB mode.
    pub mode: Mode,
}

impl Playback {
    /// Determine the exact set of carrier, compander and tracking channels.
    pub fn signals(self) -> Result<Signals> {
        let mut s = Signals::NONE;
        if self.left.into_iter().chain(self.right).any(|p| p.gain > 20)
            || self.ear.is_some_and(|e| e.gain > 16)
        {
            return Err(Error::Invalid(Invalid::Gain));
        }
        if self.ear.is_some() && self.aux && self.hp() != 0 {
            return Err(Error::Invalid(Invalid::Outputs));
        }
        if let Some(p) = self.left {
            s |= Signals::LEFT;
            if p.compander {
                s |= Signals::COMP_L;
            }
        }
        if let Some(p) = self.right {
            s |= Signals::RIGHT;
            if p.compander {
                s |= Signals::COMP_R;
            }
        }
        if self.aux {
            s |= Signals::AUX;
        }
        if let Some(e) = self.ear {
            if e.source == EarSource::Aux {
                if e.compander {
                    return Err(Error::Invalid(Invalid::Outputs));
                }
                s |= Signals::AUX;
            } else {
                if self.left.is_some_and(|l| l.compander != e.compander) {
                    return Err(Error::Invalid(Invalid::Outputs));
                }
                s |= Signals::LEFT;
                if e.compander {
                    s |= Signals::COMP_L;
                }
            }
        }
        if s.is_empty() {
            return Err(Error::Invalid(Invalid::Outputs));
        }
        if self.mode.tracking() {
            s |= Signals::CLASS_H;
        }
        Ok(s)
    }
    const fn hp(self) -> u8 {
        ((self.left.is_some() as u8) << 7) | ((self.right.is_some() as u8) << 6)
    }
    pub(crate) const fn aux_only(self) -> bool {
        self.hp() == 0 && self.ear.is_none()
    }
    fn settle(self, t: &Timeouts) -> core::time::Duration {
        if self
            .left
            .into_iter()
            .chain(self.right)
            .any(|p| !p.compander)
        {
            t.headphone
        } else {
            t.compressed
        }
    }
}
const PATHS: [Signals; 3] = [Signals::LEFT, Signals::RIGHT, Signals::AUX];
fn watchdogs(signals: Signals) -> Events {
    let mut events = Events::NONE;
    for (i, s) in PATHS.into_iter().enumerate() {
        if signals.contains(s) {
            events |= [
                Events::LEFT_WATCHDOG,
                Events::RIGHT_WATCHDOG,
                Events::AUX_WATCHDOG,
            ][i];
        }
    }
    events
}
impl<B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'_, B, H> {
    async fn rx_clocks(&mut self) -> Result<()> {
        self.steps(&[
            (DIGITAL_CDC_DIG_CLK_CTL, 8, 8),
            (DIGITAL_CDC_ANA_CLK_CTL, 1, 1),
            (ANA_RX_SUPPLIES, 1, 1),
        ])
        .await?;
        for i in 0..3 {
            self.set(DIGITAL_CDC_RX0_CTL.at(i, 1), 0x40, 0).await?;
        }
        self.set(DIGITAL_CDC_ANA_CLK_CTL, 2, 2).await
    }
    async fn dacs(
        &mut self,
        path: Playback,
        signals: Signals,
        process: u8,
        t: &Timeouts,
    ) -> Result<()> {
        self.rx_clocks().await?;
        let mut compander = false;
        for (i, headphone) in [path.left, path.right].into_iter().enumerate() {
            if headphone.is_none() && (i != 0 || path.ear.is_none()) {
                continue;
            }
            let clk = 1 << i;
            self.set(DIGITAL_CDC_DIG_CLK_CTL, clk, clk).await?;
            self.set(DIGITAL_CDC_HPH_GAIN_CTL, clk << 2, clk << 2)
                .await?;
            if headphone.is_some() {
                self.set(HPH_RDAC_CLK_CTL1, 0x80, 0).await?;
                if process == 2 && self.read(ANA_HPH).await? & 0x0c == 0x0c {
                    self.set(RX_BIAS_HPH_LOWPOWER, 0xf0, 0x90).await?;
                }
            }
            if let Some(hd2) = path.mode.hd2() {
                self.set(
                    [HPH_NEW_INT_RDAC_HD2_CTL_L, HPH_NEW_INT_RDAC_HD2_CTL_R][i],
                    0x0f,
                    hd2,
                )
                .await?;
            }
            let comp = signals.contains([Signals::COMP_L, Signals::COMP_R][i]);
            self.bits(DIGITAL_CDC_COMP_CTL_0, 2 >> i, comp).await?;
            compander |= comp;
            if let Some(p) = headphone {
                self.latch(
                    [HPH_L_EN, HPH_R_EN][i],
                    0x3f,
                    (20 - p.gain) | if comp { 0 } else { 0x20 },
                )
                .await?;
            }
        }
        if compander || path.ear.is_some() {
            delay(self.h, t.compander).await;
        }
        if path.hp() != 0 {
            self.set(HPH_NEW_INT_HPH_TIMER1, 2, 0).await?;
        }
        if let Some(e) = path.ear {
            self.bits(DIGITAL_CDC_EAR_PATH_CTL, 1, e.source == EarSource::Aux)
                .await?;
            self.set(FLYBACK_EN, 4, 0).await?;
            if !e.compander {
                self.latch(ANA_EAR_COMPANDER_CTL, 0x7c, e.gain << 2).await?;
            }
        }
        if path.aux {
            self.steps(&[
                (DIGITAL_CDC_ANA_CLK_CTL, 4, 4),
                (DIGITAL_CDC_DIG_CLK_CTL, 4, 4),
                (DIGITAL_CDC_AUX_GAIN_CTL, 1, 1),
            ])
            .await?;
        }
        Ok(())
    }
    async fn watchdogs(&mut self, signals: Signals, on: bool) -> Result<()> {
        for (i, s) in PATHS.into_iter().enumerate() {
            if !signals.contains(s) {
                continue;
            }
            let (mask, value) = if i == 2 { (5, 5) } else { (0x17, 0x13) };
            self.latch(
                DIGITAL_PDM_WD_CTL0.at(i, 1),
                mask,
                if on { value } else { 0 },
            )
            .await?;
        }
        Ok(())
    }
    async fn amplifiers(&mut self, path: Playback, signals: Signals, t: &Timeouts) -> Result<()> {
        if path.hp() != 0 {
            self.set(ANA_HPH, 0x30, path.hp() >> 2).await?;
            delay(self.h, t.flyback).await;
        }
        self.watchdogs(signals, true).await?;
        if let Some(e) = path.ear {
            self.latch(
                ANA_EAR_COMPANDER_CTL,
                0x80,
                if e.compander { 0 } else { 0x80 },
            )
            .await?;
        }
        if path.hp() != 0 {
            self.latch(ANA_HPH, 0xc0, path.hp()).await?;
        }
        if path.ear.is_some() {
            self.latch(ANA_EAR, 0x80, 0x80).await?;
        }
        if path.aux {
            self.latch(AUX_AUXPA, 0x80, 0x80).await?;
        }
        if path.hp() != 0 {
            delay(self.h, path.settle(t)).await;
            self.set(HPH_NEW_INT_HPH_TIMER1, 2, 2).await?;
        }
        if path.ear.is_some() {
            delay(self.h, t.ear_start).await;
        }
        if path.aux {
            delay(self.h, t.aux_start).await;
        }
        if !path.mode.tracking() {
            self.set(ANA_RX_SUPPLIES, 2, 2).await?;
        }
        Ok(())
    }
    async fn silence(&mut self) -> Result<()> {
        let mut outcome = Ok(());
        for (reg, mask) in [(ANA_HPH, 0xc0), (ANA_EAR, 0x80), (AUX_AUXPA, 0x80)] {
            match self.latch(reg, mask, 0).await {
                // The link is still responding. Shut down the remaining
                // independent amplifiers before reporting a stuck PA.
                Err(e @ Error::Device(crate::Fault::Readback(_))) => outcome = Err(e),
                Err(e) => return Err(e),
                Ok(()) => {}
            }
        }
        outcome
    }
    async fn disable_outputs(
        &mut self,
        path: Playback,
        signals: Signals,
        t: &Timeouts,
    ) -> Result<()> {
        self.silence().await?;
        if path.hp() != 0 {
            delay(self.h, path.settle(t)).await;
        }
        if path.ear.is_some() {
            self.set(ANA_EAR_COMPANDER_CTL, 0x80, 0).await?;
            delay(self.h, t.ear_stop).await;
        }
        if path.aux {
            delay(self.h, t.aux_stop).await;
        }
        self.watchdogs(signals, false).await?;
        if path.hp() != 0 {
            self.set(ANA_HPH, 0x30, 0).await?;
        }
        self.power_down(path, t).await?;
        if path.ear.is_some() {
            self.set(FLYBACK_EN, 4, 4).await?;
            delay(self.h, t.ear_discharge).await;
            // Latch discharge settings with the earpiece PA isolated.
            self.latch(EAR_EAR_EN_REG, 2, 0).await?;
            self.latch(ANA_EAR, 0x80, 0x80).await?;
            self.latch(ANA_EAR, 0x80, 0).await?;
            self.latch(EAR_EAR_EN_REG, 2, 2).await?;
        }
        if path.left.is_some() || path.ear.is_some() {
            self.set(HPH_NEW_INT_RDAC_HD2_CTL_L, 0xf, 1).await?;
        }
        if path.right.is_some() {
            self.set(HPH_NEW_INT_RDAC_HD2_CTL_R, 0xf, 1).await?;
        }
        self.set(DIGITAL_CDC_COMP_CTL_0, 3, 0).await?;
        if path.aux {
            self.set(DIGITAL_CDC_ANA_CLK_CTL, 4, 0).await?;
        }
        Ok(())
    }
}
pub(crate) struct Prepared<'a> {
    path: Playback,
    routes: Routes<'a>,
    links: crate::Links,
    process: u8,
    signals: Signals,
}
impl Controller {
    /// Enable playback. The caller supplies external buck power and keeps
    /// the RX macro muted until this returns successfully.
    pub async fn play<T: Bus + ?Sized, R: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut T,
        rx: &mut R,
        h: &H,
        path: Playback,
        routes: Routes<'_>,
    ) -> Result<()> {
        let prepared = self.prepare_playback(path, routes)?;
        self.enable_playback(tx, rx, h, prepared, true).await
    }
    pub(crate) fn prepare_playback<'a>(
        &self,
        path: Playback,
        routes: Routes<'a>,
    ) -> Result<Prepared<'a>> {
        let links = self.running()?;
        if self.playing.is_some() {
            return Err(BUSY);
        }
        let process = self.silicon.ok_or(STATE)?.process;
        let signals = path.signals()?;
        routes.check(links.rx, Direction::Playback, signals)?;
        Ok(Prepared {
            path,
            routes,
            links,
            process,
            signals,
        })
    }
    pub(crate) async fn enable_playback<
        T: Bus + ?Sized,
        R: Manager + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        tx: &mut T,
        rx: &mut R,
        h: &H,
        prepared: Prepared<'_>,
        settle: bool,
    ) -> Result<()> {
        let Prepared {
            path,
            routes,
            links,
            process,
            signals,
        } = prepared;
        self.bind_links(tx, rx, h)?;
        self.begin(tx, h)?;
        let result = async {
            let t = self.cfg.timeouts;
            if settle {
                delay(h, t.supply).await;
            }
            let mut io = Io::new(tx, h, links.tx);
            io.dacs(path, signals, process, &t).await?;
            let pre_dac = path.ear.is_some() || path.aux;
            if pre_dac {
                io.power_up(path, &t).await?;
            }
            rx.configure(h, routes.schedule).await.map_err(bus)?;
            if !pre_dac {
                io.power_up(path, &t).await?;
            }
            io.amplifiers(path, signals, &t).await?;
            self.mask(&mut io, self.events | watchdogs(signals)).await?;
            self.ocp = [path.left, path.right].map(|out| {
                if out.is_some() {
                    self.cfg.ocp_retries
                } else {
                    0
                }
            });
            self.delivery.stop_playback();
            self.playing = Some(path);
            Ok(())
        }
        .await;
        self.finish_output(tx, h, result).await
    }
    pub(crate) async fn finish_output<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        result: Result<()>,
    ) -> Result<()> {
        if matches!(result, Err(Error::Device(crate::Fault::Readback(_)))) {
            self.emergency_stop(tx, h).await?;
            return result;
        }
        self.finish(h, result)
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
            let signals = path.signals()?;
            let t = self.cfg.timeouts;
            let mut io = Io::new(tx, h, links.tx);
            self.mask(&mut io, self.events.without(Events::WATCHDOGS))
                .await?;
            io.disable_outputs(path, signals, &t).await?;
            rx.configure(h, schedule).await.map_err(bus)?;
            if signals.contains(Signals::AUX) {
                delay(h, t.aux_clock).await;
            }
            io.steps(&[
                (ANA_RX_SUPPLIES, 1, 0),
                (DIGITAL_CDC_ANA_CLK_CTL, 2, 0),
                (DIGITAL_CDC_ANA_CLK_CTL, 1, 0),
                (DIGITAL_CDC_DIG_CLK_CTL, 0x0f, 0),
            ])
            .await?;
            self.delivery.stop_playback();
            self.playing = None;
            self.ocp = [0; 2];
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
